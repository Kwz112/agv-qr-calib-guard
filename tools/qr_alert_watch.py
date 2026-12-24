#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[6/6] AGV-QR-Guard 安全告警与定位假死看门狗 (v3.0)

相比 v2.4 关键修复：
  1. 拐角/端点码不再写死 {1,10,11,20} —— 自动从当前生效的 vda5050_map 动态推导（支持 扩展走廊及任意新地图，地图更新后自动重载）；
  2. 新增 P0 硬件假死告警 qr_loc_hang（检测 br100 停更>=15s 且无帧活动，低 CPU 卡死和读头断连也能发现）；
  3. 严格基于真实 speed_measured 判断行驶中漏码；
  4. 保留热开关式 6 模式自动脱困熔断监督器（默认关闭，需 ENABLE_RD_AUTO_RECOVER 文件开启）。
"""

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime

from agv_common import (
    ACTIVE_VDA_MAP,
    BR100_LOG,
    OUT_DIR,
    VEHICLE_LOG,
    append_log,
    check_qr_loc_health,
    exclusive_lock,
    fetch_status,
    infer_map_topology,
    iter_barcodes,
    load_vda_nodes_and_edges,
    read_br100_last_ts,
    read_log_tail,
    real_speed_mmps,
    write_json_atomic,
)

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
ALERT_LOG = os.path.join(OUT_DIR, "alerts.log")
STATE_FILE = os.path.join(OUT_DIR, "alert_state.json")
ENABLE_AUTO_RECOVER_FLAG = os.path.join(OUT_DIR, "ENABLE_RD_AUTO_RECOVER")
TRIPPED_AUTO_RECOVER_FLAG = os.path.join(OUT_DIR, "AUTO_RECOVER_TRIPPED")
RECOVER_SCRIPT = os.path.join(TOOLS_DIR, "qr_safe_recover.py")
MQTT_HOST = os.environ.get("AGV_MQTT_HOST", "127.0.0.1")
MQTT_TOPIC = os.environ.get("AGV_MQTT_TOPIC", "agv/qr_guard/alert")

FOV_WARN_MM = 35.0
FOV_CRIT_MM = 45.0
MOVING_NO_BARCODE_S = 4.5
# v3.5: vehicle 日志 50Hz×10行=500行/秒，2400行覆盖 ~4.8s（>2.0s 轮询周期），彻底消除 400行(0.8s) 1.2s 盲区假告警
VEHICLE_LOG_TAIL_LINES = 2400
VEHICLE_LOG_TAIL_BYTES = 512 * 1024


def now_str():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


class DynamicCornerCache(object):
    """按 vda5050_map mtime 自动刷新拐角/端点码集合，适配任意地图扩展。"""

    def __init__(self, vda_path=ACTIVE_VDA_MAP):
        self.vda_path = vda_path
        self._mtime = None
        self._corners = set()

    def get_corners(self):
        try:
            info = os.stat(self.vda_path)
            mt = (info.st_ino, info.st_size, info.st_mtime_ns)
            if mt != self._mtime:
                nodes, edges = load_vda_nodes_and_edges(self.vda_path)
                topo = infer_map_topology(nodes, edges)
                corners = {int(t) for t in topo["corner_tags"]}
                # 转弯邻码也放宽横向告警，避免 11/20 等真实转弯点被误报。
                corners.update(int(t) for t in topo["turn_neighbors"] if str(t).isdecimal())
                self._corners = corners
                self._mtime = mt
        except (OSError, ValueError, TypeError, OverflowError, RecursionError):
            # 切图期间不复用旧图的拐角豁免，按直道从严检查。
            self._mtime, self._corners = None, set()
        return self._corners


def inspect_recent_barcodes(lines, now_ts, window_s=10.0, corner_tags=None):
    """对拐角/端点码用 min(|bx|,|by|) 避免 90° 进出假告警，直行码严格监控 |bx|。"""
    last_bc_ts = worst_tag = None
    max_abs_lat = 0.0
    warn_frames = crit_frames = 0
    corners = corner_tags or ()
    for ts, tag, bx, by in iter_barcodes(lines, now_ts):
        if bx is None or by is None:
            continue
        last_bc_ts = max(last_bc_ts or ts, ts)
        if now_ts - ts > window_s:
            continue
        lat_mm = min(abs(bx), abs(by)) if tag in corners else abs(bx)
        if lat_mm > max_abs_lat:
            max_abs_lat, worst_tag = lat_mm, tag
        warn_frames += lat_mm >= FOV_WARN_MM
        crit_frames += lat_mm >= FOV_CRIT_MM
    return {
        "last_bc_ts": last_bc_ts,
        "max_abs_bx": round(max_abs_lat, 1),
        "worst_tag": worst_tag,
        "warn_frames": warn_frames,
        "crit_frames": crit_frames,
    }


def read_barcode_health(log_path=VEHICLE_LOG, corner_tags=None, br100_path=None):
    """
    v3.5: 读取 vehicle 日志尾 2400 行（~4.8s，消除旧版 400 行=0.8s 盲区导致的 119 次假 moving_no_barcode），
    并与 br100 日志最近读码时间戳交叉取最新值（br100 每行均为有效读码，不受 50Hz 日志滚出影响）。
    """
    now_ts = time.time()
    try:
        lines = read_log_tail(log_path, VEHICLE_LOG_TAIL_LINES, limit=VEHICLE_LOG_TAIL_BYTES)
    except OSError:
        lines = None
    health = inspect_recent_barcodes(lines, now_ts, corner_tags=corner_tags) if lines is not None else None
    eff_br100 = BR100_LOG if (br100_path is None and log_path == VEHICLE_LOG) else br100_path
    br_ts = read_br100_last_ts(eff_br100, now_ts=now_ts) if eff_br100 else None
    if br_ts is not None:
        if health is None:
            health = {
                "last_bc_ts": br_ts,
                "max_abs_bx": 0.0,
                "worst_tag": None,
                "warn_frames": 0,
                "crit_frames": 0,
            }
        elif health["last_bc_ts"] is None or br_ts > health["last_bc_ts"]:
            health["last_bc_ts"] = br_ts
    return health


def evaluate(st, bc_health=None, loc_health=None, now_ts=None, missing_s=0.0):
    alerts = []
    if isinstance(loc_health, dict) and loc_health.get("suspected_hang"):
        alerts.append(("qr_loc_hang", loc_health.get("note", "定位进程疑似假死，请整车断电复位")))
    elif isinstance(loc_health, dict) and loc_health.get("decode_degraded"):
        alerts.append(("qr_decode_degraded", loc_health.get("note", "高速读码退化预警")))
    elif isinstance(loc_health, dict) and loc_health.get("state") == "unverified":
        alerts.append(("qr_loc_unverified", loc_health.get("note", "无法确认定位进程状态")))
    if not isinstance(st, dict) or not st or not isinstance(st.get("position"), dict):
        alerts.append(("no_telemetry", "读不到车辆状态"))
        return alerts
    if st.get("emergency_stop_word"):
        alerts.append(("estop", "急停触发 (estop=%s)" % st.get("emergency_stop_word")))
    if st.get("outside_safety_zone"):
        alerts.append(("outside_safety", "超出安全区"))
    pos = st.get("position") or {}
    if not pos.get("valid"):
        alerts.append(("lost_position", "定位丢失 (valid=0)"))
    qs = st.get("quick_stop_word") or 0
    if qs:
        alerts.append(("quick_stop", "快停 (qstop=%s)" % qs))

    if isinstance(bc_health, dict):
        if bc_health.get("crit_frames", 0) >= 2:
            alerts.append((
                "lateral_fov_critical",
                "高危横向偏移接近视野边缘：码 %s |bx|=%.1fmm（硬边界约55mm）"
                % (bc_health.get("worst_tag"), bc_health.get("max_abs_bx", 0.0)),
            ))
        elif bc_health.get("warn_frames", 0) >= 3:
            alerts.append((
                "lateral_fov_warn",
                "横向偏移偏大预警：码 %s |bx|=%.1fmm"
                % (bc_health.get("worst_tag"), bc_health.get("max_abs_bx", 0.0)),
            ))
        last_bc = bc_health.get("last_bc_ts")
        if last_bc is not None:
            missing_s = (time.time() if now_ts is None else now_ts) - last_bc
    speed_mag, _ = real_speed_mmps(st)
    if speed_mag is not None and speed_mag > 100.0 and missing_s > MOVING_NO_BARCODE_S:
        alerts.append(("moving_no_barcode", "行驶中连续 %.1f 秒未读码（疑似漏码或读头假死）" % missing_s))
    return alerts


def publish(text):
    try:
        subprocess.run(["mosquitto_pub", "-h", MQTT_HOST, "-t", MQTT_TOPIC, "-m", text],
                       timeout=5, capture_output=True)
    except Exception:
        pass


def log_line(msg):
    try:
        append_log(ALERT_LOG, "[%s] %s" % (now_str(), msg))
    except OSError:
        pass


def write_state(active, st, bc_health=None, loc_health=None, supervisor_state=None, corners=None):
    try:
        data = {
            "updated_at": now_str(),
            "active": [{"code": c, "text": t} for c, t in active],
            "position": (st or {}).get("position"),
            "qstop": (st or {}).get("quick_stop_word"),
            "soc": (st or {}).get("battery_soc"),
            "barcode_health": bc_health,
            "loc_health": loc_health,
            "dynamic_corner_tags": sorted(corners or ()),
            "auto_recover": supervisor_state,
        }
        write_json_atomic(STATE_FILE, data)
    except (OSError, ValueError, TypeError, RecursionError):
        pass


class AutoRecoverSupervisor:
    """研发测试期自动脱困熔断状态机（默认关闭，需 ENABLE_RD_AUTO_RECOVER 热开关文件开启）。"""

    def __init__(self,
                 enable_flag=ENABLE_AUTO_RECOVER_FLAG,
                 tripped_flag=TRIPPED_AUTO_RECOVER_FLAG,
                 recover_script=RECOVER_SCRIPT,
                 debounce_ticks=2,
                 relapse_window_s=90.0,
                 base_cooldown_s=120.0,
                 max_per_hour=3,
                 runner_fn=None,
                 notify_fn=None):
        self.enable_flag = enable_flag
        self.tripped_flag = tripped_flag
        self.recover_script = recover_script
        self.debounce_ticks = debounce_ticks
        self.relapse_window_s = relapse_window_s
        self.base_cooldown_s = base_cooldown_s
        self.max_per_hour = max_per_hour
        self.runner_fn = runner_fn or self._default_runner
        self.notify_fn = notify_fn or self._default_notify
        self.state = "DISABLED"
        self.consec_outside = 0
        self.attempts_ts = []
        self.last_success_ts = 0.0
        self.cooldown_until = 0.0
        self.tripped_reason = ""
        self.trip_write_failed = False
        self.last_rc = None

    @staticmethod
    def _default_notify(msg):
        log_line(msg)
        publish(msg)
        print(msg, flush=True)

    def _default_runner(self):
        cmd = [
            sys.executable, self.recover_script,
            "--enable-rd-auto-recover",
            "--resume-sched-on-success",
            "--allow-safe-restart",
        ]
        try:
            # run(timeout) 会直接 SIGKILL，跳过回码程序 finally 刹停和解锁。
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, errors="replace") as proc:
                try:
                    out, _ = proc.communicate(timeout=150)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:
                        proc.communicate(timeout=30)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.communicate()
                    return -1, "自动回码超时"
                return proc.returncode, " | ".join(out.strip().splitlines()[-3:])[-600:]
        except Exception as e:
            return -1, repr(e)

    def _trip(self, reason):
        self.state = "OPEN_TRIPPED"
        self.tripped_reason = reason
        try:
            os.makedirs(os.path.dirname(self.tripped_flag), exist_ok=True)
            with open(self.tripped_flag, "w", encoding="utf-8") as f:
                f.write("[%s] %s\n" % (now_str(), reason))
        except OSError:
            # 无法落盘也不可在下一轮自动复位。
            self.trip_write_failed = True
        self.notify_fn("🔴 [auto_recover] 熔断跳闸（排查后删除 %s 复位）: %s"
                       % (os.path.basename(self.tripped_flag), reason))

    def snapshot(self, now_ts=None):
        t = time.monotonic() if now_ts is None else now_ts
        recent = [x for x in self.attempts_ts if t - x < 3600.0]
        return {
            "enabled": os.path.exists(self.enable_flag),
            "state": self.state,
            "consec_outside": self.consec_outside,
            "attempts_1h": len(recent),
            "cooldown_left_s": round(max(0.0, self.cooldown_until - t), 1),
            "tripped": self.trip_write_failed or os.path.exists(self.tripped_flag),
            "tripped_reason": self.tripped_reason,
            "last_rc": self.last_rc,
        }

    def step(self, st, loc_health=None, now_ts=None):
        t = time.monotonic() if now_ts is None else now_ts
        if not os.path.exists(self.enable_flag):
            self.state = "DISABLED"
            self.consec_outside = 0
            return self.state
        if self.trip_write_failed or os.path.exists(self.tripped_flag):
            self.state = "OPEN_TRIPPED"
            self.consec_outside = 0
            return self.state

        self.attempts_ts = [x for x in self.attempts_ts if t - x < 3600.0]
        if (not isinstance(st, dict) or st.get("emergency_stop_word") != 0
                or st.get("operation_mode") != 7):
            self.consec_outside = 0
            self.state = "COOLDOWN" if t < self.cooldown_until else "CLOSED"
            return self.state
        # 定位进程假死时不盲目启动自动寻码（读不到码必失败）
        if isinstance(loc_health, dict) and (
                loc_health.get("suspected_hang") or loc_health.get("state") in ("unverified", "starting")):
            self.consec_outside = 0
            return self.state
        if st.get("outside_safety_zone") is not True:
            self.consec_outside = 0
            self.state = "COOLDOWN" if t < self.cooldown_until else "CLOSED"
            return self.state

        if self.last_success_ts > 0 and (t - self.last_success_ts) < self.relapse_window_s:
            self._trip("上次自动回码后仅 %.0fs 再次越界（<%.0fs 复发门限）"
                       % (t - self.last_success_ts, self.relapse_window_s))
            return self.state
        if t < self.cooldown_until:
            self.state = "COOLDOWN"
            return self.state
        self.consec_outside += 1
        if self.consec_outside < self.debounce_ticks:
            self.state = "DEBOUNCING"
            return self.state
        if len(self.attempts_ts) >= self.max_per_hour:
            self._trip("1 小时内自动回码已达上限 %d 次" % self.max_per_hour)
            return self.state

        self.state = "RECOVERING"
        self.consec_outside = 0
        self.attempts_ts.append(t)
        attempt_no = len(self.attempts_ts)
        self.notify_fn("🟡 [auto_recover] 启动第 %d/%d 次 6 模式自动回码 ..." % (attempt_no, self.max_per_hour))
        if not os.path.exists(self.enable_flag) or os.path.exists(self.tripped_flag):
            self.state = "DISABLED"
            return self.state
        rc, detail = self.runner_fn()
        if now_ts is None:
            t = time.monotonic()  # 复发/冷却窗口从回码完成时算起
        self.last_rc = rc
        if rc == 0:
            self.last_success_ts = t
            cd = self.base_cooldown_s * (2 ** (attempt_no - 1))
            self.cooldown_until = t + cd
            self.state = "COOLDOWN"
            self.notify_fn("✅ [auto_recover] 自动回码成功（冷却 %.0fs）: %s" % (cd, detail))
        elif rc in (14, 15):
            self.cooldown_until = t + self.base_cooldown_s
            self.state = "COOLDOWN"
            self.notify_fn("ℹ️ [auto_recover] 保护门禁跳过 (rc=%d): %s" % (rc, detail))
        else:
            self._trip("自动回码失败 (rc=%d): %s" % (rc, detail))
        return self.state


def _monitor():
    os.makedirs(OUT_DIR, exist_ok=True)
    prev = set()
    corner_cache = DynamicCornerCache()
    supervisor = AutoRecoverSupervisor()
    last_loc_check = -6.0
    last_read = time.monotonic()
    loc_health = None
    log_line("告警监控启动 (v3.5 2400行+br100无盲区监控 + 动态地图拐角识别 + 边缘残帧分离 + 自动脱困熔断监督器)")
    while True:
        st = fetch_status()
        corners = corner_cache.get_corners()
        bc = read_barcode_health(corner_tags=corners)
        now = time.monotonic()
        if now - last_loc_check >= 6.0:
            loc_health = check_qr_loc_health(vehicle_status=st)
            last_loc_check = now
        # 若读码确实已滚出 4.8s vehicle 窗口且 br100 也无更新，连续无读码仍须报警。
        speed, _ = real_speed_mmps(st)
        if speed is None or speed <= 100.0:
            last_read = now
        elif bc and bc["last_bc_ts"] is not None:
            last_read = now - max(0, time.time() - bc["last_bc_ts"])
        active = evaluate(st, bc, loc_health=loc_health, missing_s=now - last_read)
        cur = set(c for c, _ in active)
        for code, text in active:
            if code not in prev:
                line = "⚠️ 新告警 [%s] %s" % (code, text)
                log_line(line)
                publish(line)
                print(line, flush=True)
        recovered = prev - cur if "no_telemetry" not in cur else ()
        for code in recovered:
            line = "✅ 已恢复 [%s]" % code
            log_line(line)
            publish(line)
            print(line, flush=True)
        prev = prev | cur if "no_telemetry" in cur else cur
        supervisor.step(st, loc_health=loc_health)
        write_state(active, st, bc, loc_health, supervisor.snapshot(), corners=corners)
        time.sleep(2.0)


def _print_alert_status(state_file=None):
    path = STATE_FILE if state_file is None else state_file
    if not os.path.isfile(path):
        print("暂无告警状态快照: %s" % path)
        return 0
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read().strip()
    try:
        data = json.loads(text)
        print(json.dumps(data, ensure_ascii=False, indent=2))
    except ValueError:
        print(text)
    return 0


def _print_alert_tail(n_lines, alert_log=None):
    path = ALERT_LOG if alert_log is None else alert_log
    n = max(1, min(500, int(n_lines)))
    if not os.path.isfile(path):
        print("暂无告警日志: %s" % path)
        return 0
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        lines = f.readlines()[-n:]
    for line in lines:
        print(line.rstrip())
    return 0


def main(argv=None):
    # v3.6: 先解析命令行，--help / --status / --tail 严格只读且不抢后台守护锁，
    # 彻底消除 agv-qr-alert 运行中执行 --help 报 BlockingIOError 的问题。
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 安全告警与定位假死看门狗 (v3.6)", allow_abbrev=False)
    ap.add_argument("--status", action="store_true", help="只读打印当前告警状态快照 (alert_state.json)，不抢守护锁")
    ap.add_argument("--tail", type=int, default=0, metavar="N", help="只读打印最近 N 行告警日志 (alerts.log)，不抢守护锁")
    args = ap.parse_args(argv)
    if args.status or args.tail > 0:
        if args.status:
            _print_alert_status()
        if args.tail > 0:
            if args.status:
                print("--- alerts.log (last %d) ---" % args.tail)
            _print_alert_tail(args.tail)
        return 0
    with exclusive_lock("/run/agv-qr-alert.lock"):
        _monitor()
    return 0


if __name__ == "__main__":
    sys.exit(main())
