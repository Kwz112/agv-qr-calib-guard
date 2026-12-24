#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[5/6] AGV-QR-Guard 研发测试期自动脱困回码模块（v3.0 — 动态地图围栏 + 定位假死拦截 + 仅限空旷封闭测试场）

v3.0 关键修复：
  - 电子围栏改用 agv_common.check_geofence（支持 auto_from_vda_map 动态跟随 扩展走廊及任意扩展地图）；
  - 启动前检查 qr_code_location 是否假死（避免读头死机时盲跑）；
  - 码上回切后调用 qr_safe_restart.py --no-resume；不绕过空订单与在码门禁。

设计依据（学术与工业界调研融合）：
  1. 逆向优先差速逼近 + Park & Kuipers (ICRA 2011) / Aicardi (IEEE RAM 1995) 极坐标平滑律：
     - 目标码位于车后方（|alpha| > 90°）时优先小幅对准并低速倒车返回，减少旋转与里程计漂移；
     - 低速平滑趋近最近二维码坐标，避免差速轮急转打滑。
  2. 视野匹配型走廊偏置方螺搜索（FOV-Matched Corridor-Biased Expanding Box Sweep）：
     - 针对 AGV-QR-Guard 下视相机半视野 R_fov = 55 mm，搜索间距严格满足 Δr <= 1.4 * R_fov（默认 65 mm），
       保证无盲区全覆盖，且仅由“纯直行 + 原地低速 90° 转向”构成，消除阿基米德小半径螺线的差速搓胎误差；
     - 优先沿垂直走廊方向（横向）展开搜索，精准匹配 AGV-QR-Guard 越界 90% 为横向偏移的实测失效模式。
  3. 实时读码即刹 + 脱困数据隔离：
     - 全程高频监听 vehicle 日志最新 barcode 行，一旦任一有效二维码进入视野立即 3 连发 (0, 0) 刹停；
     - 自动将脱困时间窗记录到 /var/lib/agv-qr-guard/samples/recovery_windows.jsonl，供标定脚本剔除手动挪车样本。
  4. 严格安全护栏（默认禁用，研发完成后删除本文件即可零侵入剥离）：
     - 必须显式传入 --enable-rd-auto-recover 才会实际发控车指令；
     - 车未停稳时不做任何动作；停稳后才暂停调度、处理订单，确认空闲后才允许换图，最后切 6 模式；
      - --rollback-map-id 仅限人工使用（AI 入口白名单已移除），不再读取旧工具遗留的 autotune_state.json；
        换图对调度全局生效：执行前须确认所有任务已暂停、停稳、空订单，且目标只能是策略基线 mapId；
     - 快停字不为 0 时，只有现场确认过含义、写进 profile 的 safety.clearable_quick_stop_words 才会自动解除；
     - 严禁在急停状态、超距离（>1.2m）或超出每小时次数上限时运行；
     - 任何异常 / Ctrl-C / 超时都在 finally 中 3 连发零速刹停；
     - 通过外置 web_control_profile.json 对接车端 6/7 模式切换、清故障与手动速度接口。

用法示例：
  # 1. 配置模板仅能写入新文件，禁止覆盖实测配置
  python3 qr_safe_recover.py --init-profile web_control_profile.example.json

  # 2. 在无实车环境运行内置 2D 差速运动学仿真，验证回码与 65mm 方螺寻码算法
  python3 qr_safe_recover.py --simulate

  # 3. 车端只读规划预览（不切模式、不发速度，只计算最近码与动作方案）
  python3 qr_safe_recover.py --dry-run

  # 4. 车端验证 6 模式看门狗急停（仅发 0.2 秒极低速后停止发送，人工核对断联刹停）
  python3 qr_safe_recover.py --test-watchdog --enable-rd-auto-recover

  # 5. 正式执行一次研发测试期自动脱困回码（必须显式开启开关）
  python3 qr_safe_recover.py --enable-rd-auto-recover

  # 6. 仅人工：脱困前把地图切回策略基线（全局换图，AI 入口不可用）
  python3 qr_safe_recover.py --enable-rd-auto-recover --rollback-map-id <policy基线mapId>
"""

import argparse
import io
import json
import math
import os
import signal
import subprocess
import sys
import time
from datetime import datetime

import qr_safe_restart

from agv_common import (
    ACTIVE_VDA_MAP, NAV_LOG, OUT_DIR, SCHED_URL, TOOLS_DIR,
    active_order_info, append_log, check_geofence, check_qr_loc_health,
    exclusive_lock, fetch_status, finite_number, http_req, is_stopped,
    load_rd_closed_config, load_task_scope, load_vda_nodes_and_edges, own_running_tasks, parse_scheduled_tasks, read_recent_barcode, read_log_tail,
    real_speed_mmps, wrap_rad, write_json_atomic,
)
RECOVER_LOG = os.path.join(OUT_DIR, "recover.log")
RECOVER_HISTORY = os.path.join(OUT_DIR, "recover_history.json")
RECOVER_WINDOWS = os.path.join(OUT_DIR, "recovery_windows.jsonl")
DEFAULT_PROFILE = os.path.join(TOOLS_DIR, "web_control_profile.json")

# 物理与视野参数（基于典型工业读头 AGV-QR-Guard 实测）
CAMERA_FOV_HALF_MM = 55.0
SEARCH_PITCH_MM = 65.0          # <= 1.4 * 55 mm = 77 mm，保证无盲区覆盖
MAX_LINEAR_MPS = 0.06           # 60 mm/s 龟速上限
MAX_ANGULAR_RPS = 0.18          # ~10.3 deg/s 低速转向
FINE_LINEAR_MPS = 0.03          # 进视野后微调速度
CONTROL_HZ = 15.0               # 控制与心跳频率（67 ms/周期）
STABLE_LOCK_SEC = 2.0           # 切回 7 模式前连续在码稳态时间


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def log_msg(msg, log_path=RECOVER_LOG):
    line = "[%s] %s" % (datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    print(line, flush=True)
    try:
        append_log(log_path, line)
    except OSError:
        pass


def read_last_nav_pose(nav_path=NAV_LOG):
    """离线预览兜底；控制中不使用可能过期的日志位姿。"""
    try:
        lines = read_log_tail(nav_path, 50)
    except OSError:
        return None
    for line in reversed(lines):
        cols = line.strip().split()
        # 19 列格式中最后 6 列通常为 pos_x pos_y pos_angle inc_x inc_y inc_angle
        if len(cols) >= 16:
            try:
                px = float(cols[13])
                py = float(cols[14])
                pa = float(cols[15])
                if math.isfinite(px) and math.isfinite(py) and math.isfinite(pa):
                    # 若 pa 明显为角度（|pa| > 6.5），转为弧度
                    if abs(pa) > 6.5:
                        pa = math.radians(pa)
                    return px, py, wrap_rad(pa)
            except ValueError:
                continue
    return None


def extract_pose_from_status(st, fallback_nav=None):
    """AGV-QR-Guard 的 x/y 为毫米，原点附近也不能按数值大小切成米。"""
    pos = st.get("position") if isinstance(st, dict) else None
    if not isinstance(pos, dict) or not all(finite_number(pos.get(k)) for k in ("x", "y")):
        return None
    for k in ("angle_deg", "yaw_deg", "theta_deg", "angle", "theta", "yaw", "phi", "rad"):
        if k in pos:
            val = pos[k]
            if not finite_number(val):
                return None
            yaw = math.radians(val) if k.endswith("_deg") or abs(val) > 6.5 else val
            return float(pos["x"]), float(pos["y"]), wrap_rad(yaw), pos.get("valid") == 1
    if fallback_nav and finite_number(fallback_nav[2]):
        return float(pos["x"]), float(pos["y"]), wrap_rad(fallback_nav[2]), False
    return None


def load_vda_nodes_mm(vda_path=ACTIVE_VDA_MAP):
    return load_vda_nodes_and_edges(vda_path, default_theta=0.0)[0]


def find_nearest_node(x_mm, y_mm, nodes):
    best = None
    best_d = 1e18
    for n in nodes:
        d = math.hypot(n["x_mm"] - x_mm, n["y_mm"] - y_mm)
        if d < best_d:
            best_d = d
            best = n
    return best, best_d


def infer_corridor_heading(target_node, nodes):
    """根据目标码的最近邻居推断走廊主方向（弧度），用于走廊偏置搜索。"""
    best_d = 1e18
    best_ang = 0.0
    for n in nodes:
        if n["id"] == target_node["id"]:
            continue
        dx = n["x_mm"] - target_node["x_mm"]
        dy = n["y_mm"] - target_node["y_mm"]
        d = math.hypot(dx, dy)
        if 200.0 <= d < best_d:
            best_d = d
            best_ang = math.atan2(dy, dx)
    return wrap_rad(best_ang)


def is_human_manual_mode(st):
    mode = st.get("operation_mode") if isinstance(st, dict) else None
    return mode != 7, mode


def compute_polar_lyapunov_cmd(x_mm, y_mm, yaw_rad, tx_mm, ty_mm,
                               v_max=MAX_LINEAR_MPS, w_max=MAX_ANGULAR_RPS,
                               allow_reverse=True, discrete_keys=False,
                               turning_state=False, w_est_rps=0.0,
                               brake_lead_sec=0.20):
    """
    逆向优先的 Park-Kuipers / Aicardi 极坐标平滑控制律（单步输出 vx_mps, w_rps, dist_mm, reverse, next_turning）：
    - 当目标在车后方（|alpha| > 90°）且 allow_reverse=True 时自动选择倒车逼近，显著减小转向角与漂移；
    - 连续速度通道（http）：偏差 > 25° 时原地低速对准，<= 25° 平滑极坐标逼近；
    - 离散按键通道（keys，含实测 0.24s 刹车延迟）：采用施密特滞回带（>7° 进转向，预测角 <=2.5° 出转向）
      + 0.20s 刹车提前量预测（alpha_pred = alpha - w_est * t_lead），彻底消除 Bang-Bang 来回振荡。
    """
    dx_m = (tx_mm - x_mm) / 1000.0
    dy_m = (ty_mm - y_mm) / 1000.0
    r_m = math.hypot(dx_m, dy_m)
    if r_m < 0.008:
        return 0.0, 0.0, r_m * 1000.0, False, False

    los = math.atan2(dy_m, dx_m)
    alpha_fwd = wrap_rad(los - yaw_rad)
    reverse = False
    alpha = alpha_fwd
    if allow_reverse and abs(alpha_fwd) > (math.pi * 0.52):
        reverse = True
        alpha = wrap_rad(alpha_fwd + math.pi)

    if discrete_keys:
        # 预测刹车滞后角：若当前在转，提前 brake_lead_sec 判到位，避免 0.24s 惯性过冲
        alpha_pred = wrap_rad(alpha - w_est_rps * brake_lead_sec) if turning_state else alpha
        enter_rad = math.radians(7.0)
        exit_rad = math.radians(2.5)
        need_turn = (abs(alpha_pred) > exit_rad and (alpha * alpha_pred > 0)) if turning_state else (abs(alpha) > enter_rad)
        if need_turn:
            w = clamp(1.2 * alpha, -w_max, w_max)
            if abs(w) < 0.05:
                w = math.copysign(0.05, alpha)
            return 0.0, w, r_m * 1000.0, reverse, True
        v_mag = clamp(0.8 * r_m * math.cos(alpha), 0.025, v_max)
        vx = -v_mag if reverse else v_mag
        return vx, 0.0, r_m * 1000.0, reverse, False

    if abs(alpha) > math.radians(25.0):
        w = clamp(1.2 * alpha, -w_max, w_max)
        if abs(w) < 0.05:
            w = math.copysign(0.05, alpha)
        return 0.0, w, r_m * 1000.0, reverse, True

    v_mag = clamp(0.8 * r_m * math.cos(alpha), 0.025, v_max)
    vx = -v_mag if reverse else v_mag
    sinc = math.sin(alpha) / alpha if abs(alpha) > 1e-4 else 1.0
    w = clamp(1.5 * alpha + 0.4 * v_mag * sinc * math.cos(alpha), -w_max, w_max)
    return vx, w, r_m * 1000.0, reverse, False


def generate_corridor_box_waypoints(cx_mm, cy_mm, corridor_rad,
                                    pitch_mm=SEARCH_PITCH_MM,
                                    max_rings=3):
    """
    生成走廊偏置的 FOV 无盲区方螺搜索路点列表 [(x_mm, y_mm), ...]：
      - 轴 u = 沿走廊方向；轴 v = 垂直走廊（横向，最易偏出的方向）
      - 第 1 步先横向正负扫（v = +pitch, -pitch），再按方螺逐圈扩展至 max_rings * pitch（默认 ±195 mm）
      - 相邻航迹间距 = pitch_mm = 65 mm <= 1.4 * 55 mm（无遗漏覆盖）
    """
    cu, su = math.cos(corridor_rad), math.sin(corridor_rad)
    cv, sv = -su, cu  # 横向单位向量

    def to_world(u, v):
        return (cx_mm + u * cu + v * cv, cy_mm + u * su + v * sv)

    pts = []
    # 方螺（横向优先）：(0, +p) -> (+p, +p) -> (+p, -p) -> (-p, -p) -> (-p, +2p) -> ...
    u, v = 0.0, 0.0
    step = 1
    # 方向序：先横向 +v，再纵向 +u，再横向 -v，再纵向 -u
    dirs = [(0, 1), (1, 0), (0, -1), (-1, 0)]
    d_idx = 0
    limit = max_rings * pitch_mm
    while True:
        du, dv = dirs[d_idx % 4]
        for _ in range(step):
            u += du * pitch_mm
            v += dv * pitch_mm
            if abs(u) > limit + 1e-6 or abs(v) > limit + 1e-6:
                return pts
            pts.append(to_world(u, v))
        d_idx += 1
        if d_idx % 2 == 0:
            step += 1


def profile_template():
    """沿用随包实测按键和围栏，仅重置模板的两项验证标志。"""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web_control_profile.json")
    with open(path, encoding="utf-8") as f:
        profile = json.load(f)
    return dict(profile, verified=False, watchdog_tested=False)


class WebControlAdapter:
    """车端网页控制适配器：基于外置 JSON 配置调用 6/7 模式切换、清故障与手动速度接口。"""

    def __init__(self, profile):
        self.profile = profile
        self.base = profile.get("base_url", "http://127.0.0.1").rstrip("/")
        self.headers = dict(profile.get("headers") or {})
        self._active_keys = set()
        self._release_failed = False
        self._lock_held = False
        self._last_lock_ts = 0.0

    # ---- 控制锁（网页端 /api/control/lock 为遥控前置条件，需每 2~3 秒续锁） ----
    def acquire_lock(self, force=False):
        if self._release_failed:
            return False
        now = time.monotonic()
        if self._lock_held and not force and (now - self._last_lock_ts) < 2.0:
            return True
        st, resp = http_req("POST", self.base + "/api/control/lock", None, self.headers, timeout=1.0)
        ok = 200 <= st < 300
        if ok:
            self._lock_held = True
            self._last_lock_ts = now
        if not force:
            log_msg("获取遥控控制权: HTTP %d %s" % (st, resp[:120]))
        return ok

    def release_lock(self):
        if not self._lock_held:
            return not self._release_failed
        try:
            self.release_all_keys()
            code, _ = http_req("POST", self.base + "/api/control/unlock", None, self.headers, timeout=1.0)
            return 200 <= code < 300 and not self._release_failed
        finally:
            self._lock_held = False
            self._last_lock_ts = 0.0

    def release_all_keys(self):
        cfg = self.profile.get("velocity_cmd") or {}
        path = cfg.get("path", "/api/control")
        keys_cfg = cfg.get("keys") or {}
        all_keys = set(self._active_keys) | {
            keys_cfg.get("forward", "8"),
            keys_cfg.get("back", "2"),
            keys_cfg.get("left", "4"),
            keys_cfg.get("right", "6"),
            keys_cfg.get("deadman", "0"),
        }
        for k in sorted(all_keys):
            try:
                code, _ = http_req("POST", self.base + path,
                                   {"key": k, "pressed": False,
                                    "speed": int(cfg.get("speed_percent", 10))},
                                   self.headers, timeout=0.8)
                if not 200 <= code < 300:
                    self._release_failed = True
            except Exception:
                self._release_failed = True
        self._active_keys.clear()

    def is_ready(self):
        if self.profile.get("verified") is not True:
            return False, "profile.verified 仍为 false（尚未填写真实 AGV-QR-Guard 网页接口）"
        for sec in ("mode_switch", "velocity_cmd"):
            p = (self.profile.get(sec) or {}).get("path", "")
            if not p or "REPLACE_ME" in p:
                return False, "%s.path 仍包含占位符 REPLACE_ME" % sec
        return True, "ok"

    def set_mode(self, mode_num):
        cfg = self.profile["mode_switch"]
        body = cfg["mode6_body"] if mode_num == 6 else cfg["mode7_body"]
        if not self.acquire_lock():
            return False
        st, resp = http_req(cfg.get("method", "POST"), self.base + cfg["path"], body, self.headers)
        ok = 200 <= st < 300
        log_msg("切换模式 -> %d: HTTP %d %s" % (mode_num, st, resp[:160]))
        return ok

    def clear_fault(self):
        cfg = self.profile.get("clear_fault") or {}
        if not cfg.get("enabled", True):
            return True
        if "REPLACE_ME" in cfg.get("path", "") or not self.acquire_lock():
            return False
        st, resp = http_req(cfg.get("method", "POST"), self.base + cfg["path"], cfg.get("body", {}), self.headers)
        log_msg("清除告警/故障: HTTP %d %s" % (st, resp[:160]))
        return 200 <= st < 300

    def send_vel(self, vx_mps, w_rps):
        cfg = self.profile["velocity_cmd"]
        if cfg.get("transport") != "keys" or not all(map(finite_number, (vx_mps, w_rps))):
            return False
        return self._send_vel_keys(vx_mps, w_rps, cfg)

    def _send_vel_keys(self, vx_mps, w_rps, cfg):
        """方案 A：把期望 (vx, w) 折算成网页遥控的离散按键位。

        AGV-QR-Guard 网页只接受 {key, pressed, speed}，没有连续速度通道，因此：
          · 线速度符号 -> 前进(8) / 后退(2)
          · 角速度符号 -> 左转(4) / 右转(6)（ROS 约定 +w 为逆时针/左）
          · 同时按下 -> 弧线（前进+左转 等）
          · 必带防呆键(0)
          · 速度用百分比表达，按 mps_per_percent 标定系数换算
          · 空闲时发 numlock 心跳，避免 Go 端 350ms 看门狗误清零
        """
        # 续锁失败时不得继续按键；释放和停车永远不要求重新拿锁。
        if (vx_mps or w_rps) and not self.acquire_lock():
            return False
        path = cfg.get("path", "/api/control")
        keys = cfg.get("keys") or {}
        k_fwd = keys.get("forward", "8")
        k_back = keys.get("back", "2")
        k_left = keys.get("left", "4")
        k_right = keys.get("right", "6")
        k_dead = keys.get("deadman", "0")
        use_deadman = bool(cfg.get("deadman", True))
        heartbeat_key = cfg.get("heartbeat_key", "numlock")

        lin_th = float(cfg.get("linear_threshold_mps", 0.004))
        ang_th = float(cfg.get("angular_threshold_rps", 0.008))
        pct_per_mps = float(cfg.get("percent_per_mps", 100.0))
        pct_per_rps = float(cfg.get("percent_per_rps", 60.0))
        pct_min = int(cfg.get("percent_min", 3))
        pct_max = int(cfg.get("percent_max", 100))

        target = set()
        lin_pct = 0.0
        ang_pct = 0.0
        if vx_mps > lin_th:
            target.add(k_fwd)
            lin_pct = vx_mps * pct_per_mps
        elif vx_mps < -lin_th:
            target.add(k_back)
            lin_pct = -vx_mps * pct_per_mps
        if w_rps > ang_th:
            target.add(k_left)
            ang_pct = w_rps * pct_per_rps
        elif w_rps < -ang_th:
            target.add(k_right)
            ang_pct = -w_rps * pct_per_rps

        if target and use_deadman:
            target.add(k_dead)

        # 网页遥控链路只有一个共享 speed 字段：两轴同时按时必须取较小百分比，
        # 否则按较大的角速度需求下发会把线速度推过安全上限（实测 14% ≈ 0.134 m/s）。
        # 两轴各自的百分比下限仍保证最小可动速度，且对应量低于配置的线/角安全上限。
        demands = [p for p in (lin_pct, ang_pct) if p > 0.0]
        percent = min(demands) if demands else 0.0
        speed = int(round(min(pct_max, max(pct_min, percent)))) if target else 0

        # 释放不再需要的键
        for k in list(self._active_keys - target):
            st, _ = http_req("POST", self.base + path,
                             {"key": k, "pressed": False, "speed": speed},
                             self.headers, timeout=0.8)
            if not 200 <= st < 300:
                return False
            self._active_keys.discard(k)
        # 按下新键 + 对已按下的键保活
        for k in sorted(target):
            st, _ = http_req("POST", self.base + path,
                             {"key": k, "pressed": True, "speed": speed},
                             self.headers, timeout=0.8)
            if not 200 <= st < 300:
                return False
            self._active_keys.add(k)
        # 空闲心跳（保证链路与看门狗存活）
        if not target:
            http_req("POST", self.base + path,
                     {"key": heartbeat_key, "pressed": False, "speed": 0},
                     self.headers, timeout=0.8)
        return True

    def stop_burst(self, count=3):
        cfg = self.profile.get("velocity_cmd") or {}
        if cfg.get("transport") == "keys":
            for _ in range(count):
                try:
                    self.release_all_keys()
                    self._send_vel_keys(0.0, 0.0, cfg)
                except Exception:
                    pass
                time.sleep(0.05)
            return
        for _ in range(count):
            try:
                self.send_vel(0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.05)


def record_recovery_window(t_start, t_end, result, target_tag, found_tag, path=RECOVER_WINDOWS):
    """写入脱困时间窗，供离线/车端标定脚本自动剔除 6 模式手动挪车样本。"""
    rec = {
        "t_start": round(t_start, 3),
        "t_end": round(t_end, 3),
        "result": result,
        "target_tag": target_tag,
        "found_tag": found_tag,
        "ts_iso": datetime.now().isoformat(timespec="seconds"),
    }
    try:
        append_log(path, json.dumps(rec, ensure_ascii=False), max_bytes=4 * 1024 * 1024)
    except OSError as exc:
        log_msg("脱困时间窗记录失败，标定须人工排除此时段：%s" % exc)


def check_and_bump_budget(max_per_hour, history_path=RECOVER_HISTORY, commit=False):
    """调用方持有 /run/agv-qr-recover.lock；记录损坏或写入失败均禁止运动。"""
    now = time.time()
    try:
        with io.open(history_path, "r", encoding="utf-8") as f:
            history = json.load(f) if os.fstat(f.fileno()).st_size <= 4096 else None
    except FileNotFoundError:
        history = []
    except (OSError, ValueError, RecursionError):
        return False, -1
    if not isinstance(history, list) or any(
            type(x) not in (int, float) or not (0 < x <= now) for x in history):
        return False, -1
    recent = [x for x in history if now - x < 3600.0]
    if len(recent) >= max_per_hour:
        return False, len(recent)
    if commit:
        try:
            os.makedirs(os.path.dirname(history_path) or ".", exist_ok=True)
            recent.append(now)
            write_json_atomic(history_path, recent)
        except OSError:
            return False, -1
    return True, len(recent)


def pause_scheduled_tasks():
    st, body = http_req("GET", SCHED_URL + "/page?MaxResultCount=20")
    items = parse_scheduled_tasks(body) if st == 200 else None
    if items is None:
        raise RuntimeError("调度任务列表未知或不完整")
    try:
        running = own_running_tasks(items, load_task_scope())
    except ValueError as exc:
        raise RuntimeError(str(exc)) from exc
    paused = []
    for task in running:
        tid = task["id"]
        code, _ = http_req("PUT", "%s/pause/%s" % (SCHED_URL, tid))
        log_msg("暂停调度任务 %s: HTTP %d" % (tid, code))
        if not 200 <= code < 300:
            raise RuntimeError("无法确认任务暂停")
        paused.append(tid)
    return paused


def resume_scheduled_tasks(task_ids):
    for tid in task_ids:
        code, _ = http_req("PUT", "%s/start/%s" % (SCHED_URL, tid))
        log_msg("恢复调度定时任务 %s: HTTP %d" % (tid, code))
        if not 200 <= code < 300:
            raise RuntimeError("恢复任务失败，停止后续恢复，请人工核对调度")


def cancel_faulted_orders(st):
    """只处理明确属于本车、在故障/越界期间卡住的订单，不能按状态批量取消。"""
    order = active_order_info(st)
    if not order["has_active"]:
        return
    oid = order["order_id"]
    if (not order["known"] or not (st.get("quick_stop_word") or st.get("outside_safety_zone"))
            or type(oid) not in (str, int) or not str(oid).replace("-", "").replace("_", "").isalnum()):
        raise RuntimeError("无法确认本车异常订单，拒绝自动取消")
    base = SCHED_URL.rsplit("/api/", 1)[0] + "/api/task"
    code, body = http_req("GET", base + "/get?MaxResultCount=10")
    data = json.loads(body) if code == 200 else None
    items = data.get("items") if isinstance(data, dict) else data
    if not isinstance(items, list) or not all(isinstance(t, dict) for t in items):
        raise RuntimeError("查询异常订单失败")
    matches = [t for t in items if str(t.get("id") or t.get("taskId") or "") == str(oid)]
    if len(matches) != 1:
        raise RuntimeError("调度订单与车端订单不能唯一匹配")
    task = matches[0]
    status = task.get("taskStatus") or task.get("status") or task.get("state")
    if not ((type(status) is int and status in (1, 2, 4, 5)) or
            (isinstance(status, str) and any(s in status for s in ("故障", "异常", "执行", "运行", "FAULT", "ERROR", "RUNNING")))):
        raise RuntimeError("订单状态不满足自动取消条件")
    code, _ = http_req("DELETE", "%s/cancel/%s" % (base, oid))
    if not 200 <= code < 300:
        raise RuntimeError("取消本车异常订单失败")


def rollback_map_if_specified(rollback_map_id):
    """仅人工使用：脱困前按策略基线换图。

    调用方须已确认停稳、空订单、本车任务已暂停，并持有脱困锁与重启锁。换图对调度全局
    生效，所以这里仍调用 qr_map_push.assert_vehicle_idle() 再确认所有车任务已暂停、连续
    停稳、空订单；此时锁已在调用方手里，不能再进 map_write_session 重复加锁。
    目标只能是策略基线对应的服务端 mapId，且必须已存在于服务端地图列表，避免先写
    map_history 再激活失败。
    """
    if not rollback_map_id:
        log_msg("未指定回滚地图，沿用当前地图。")
        return
    try:
        import qr_map_push
        target = str(rollback_map_id)
        # 全局空闲复核：不重新加锁（调用方已持有 recover/restart 锁）。
        qr_map_push.assert_vehicle_idle()
        baseline = qr_map_push.baseline_map_id()
        if isinstance(baseline, dict):
            baseline = baseline.get("id")
        if not isinstance(baseline, str) or not baseline.strip():
            raise RuntimeError("策略基线未对应到唯一服务端 mapId，拒绝换图")
        if target != baseline:
            raise RuntimeError("--rollback-map-id 仅允许策略基线 mapId (%s)，拒绝切换到 %s" % (baseline, target))
        items = qr_map_push.map_items()
        if not any(isinstance(m, dict) and m.get("id") == target for m in items):
            raise RuntimeError("目标地图 %s 不在服务端地图列表中，拒绝先写历史再激活" % target)
        active = qr_map_push.get_active_map(items)
        if not active:
            raise RuntimeError("无法唯一确定当前激活地图")
        if active["id"] != target:
            # 目标确认后、真正切图前再做一次全局空闲复核，缩小检查与生效之间的竞态窗口。
            qr_map_push.assert_vehicle_idle()
            qr_map_push.switch_map(active["id"], target, "recover-rollback")
        if qr_map_push.force_push("DEMO-AGV-01") != 0:
            raise RuntimeError("回滚地图强制推送失败")
        log_msg("已回滚并推送策略基线地图: %s" % target)
    except (OSError, ValueError, RuntimeError, RecursionError, ImportError, AttributeError, TypeError) as exc:
        raise RuntimeError("回滚指定地图失败: %s" % exc) from exc


def quick_stop_allowlist(cfg):
    """现场确认过、允许自动解除的快停字（按完整数值精确匹配）。未配置时一律不自动解除。"""
    words = cfg.get("clearable_quick_stop_words", [])
    if not isinstance(words, list) or any(type(w) is not int or w <= 0 for w in words):
        raise ValueError("safety.clearable_quick_stop_words 应为正整数列表")
    return frozenset(words)


def wait_vehicle_idle(timeout_sec=15.0, samples=3):
    """连续多次确认自动模式、停稳且订单已清空。取消订单后车端需要时间同步，超时即中止。"""
    deadline = time.monotonic() + timeout_sec
    streak = 0
    while True:
        st = fetch_status(timeout=1.5)
        if st and (st.get("operation_mode") != 7 or st.get("emergency_stop_word") != 0):
            raise RuntimeError("等待停稳期间模式或急停状态变化")
        streak = streak + 1 if is_stopped(st) and not active_order_info(st)["has_active"] else 0
        if streak >= samples:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("未能连续确认停稳且订单清空")
        time.sleep(0.5)


def run_open_loop_slanted_sweep(adapter, get_barcode_fn, get_status_fn, cfg,
                                sleep_fn=time.sleep, t0=None):
    """
    v3.4 研发封闭场专属：定位冻结(pose_frozen)时的“小角斜切横向扫线”兜底搜索。
    解决 暴露的痛点：车横向甩出码带 >55mm 且里程计冻结时，纯前后盲拉永远平行错开码带。
    采用 ±30° 交叉斜切短行程（严格按积分位移 <= open_loop_max_travel_mm 封顶，15Hz 死人开关，
    任意一帧读到二维码立即 3 连发刹停并回中）。仅在 rd_closed_site 启用。
    """
    dt = 1.0 / float(cfg.get("heartbeat_hz", CONTROL_HZ))
    v_sweep = min(float(cfg.get("max_linear_mps", MAX_LINEAR_MPS)), 0.05)
    w_sweep = min(float(cfg.get("max_angular_rps", MAX_ANGULAR_RPS)), 0.16)
    max_open_mm = min(float(cfg.get("open_loop_max_travel_mm", 1600.0)), 2000.0)
    timeout_sec = float(cfg.get("timeout_sec", 60.0))
    start_t = time.monotonic() if t0 is None else t0
    open_travel_mm = 0.0
    # 动作序列: (kind, amount) -> ("turn", rad) 或 ("move", mm)
    # 垂直走廊梳状横扫（90° 横切 ±180mm，再沿走廊步进 ±90mm 补扫，确保 ±55mm 视野无盲区覆盖横向 ±180mm × 纵向 ±140mm）
    qturn = math.pi / 2.0
    plan = [
        ("turn", +qturn),
        ("move", +180.0),
        ("move", -360.0),
        ("move", +180.0),
        ("turn", -qturn),
        ("move", +90.0),
        ("turn", +qturn),
        ("move", +180.0),
        ("move", -360.0),
        ("move", +180.0),
        ("turn", -qturn),
        ("move", -180.0),
        ("turn", +qturn),
        ("move", +180.0),
        ("move", -360.0),
    ]

    def _check_alive():
        st = get_status_fn()
        if not isinstance(st, dict) or st.get("emergency_stop_word") != 0 or st.get("operation_mode") != 6:
            raise RuntimeError("status_unavailable_or_control_lost")

    def _hit_check(last_vx):
        bc = get_barcode_fn()
        if bc is None:
            return None
        adapter.stop_burst(3)
        post = get_barcode_fn() or bc
        return {
            "ok": True,
            "reason": "barcode_locked_open_loop_slanted",
            "found": post,
            "travel_mm": open_travel_mm,
            "elapsed_sec": time.monotonic() - start_t,
            "stage": "OPEN_LOOP_SLANTED_SWEEP",
            "last_vx": last_vx,
        }

    for kind, amount in plan:
        if kind == "turn":
            steps = max(1, int(round(abs(amount) / (w_sweep * dt))))
            w_cmd = math.copysign(w_sweep, amount)
            for _ in range(steps):
                if time.monotonic() - start_t >= timeout_sec:
                    adapter.stop_burst(3)
                    return {"ok": False, "reason": "open_loop_timeout", "travel_mm": open_travel_mm,
                            "stage": "OPEN_LOOP_SLANTED_SWEEP"}
                hit = _hit_check(0.0)
                if hit:
                    return hit
                _check_alive()
                if not adapter.send_vel(0.0, w_cmd):
                    raise RuntimeError("command_failed_or_timeout")
                sleep_fn(dt)
            adapter.stop_burst(2)
            sleep_fn(min(0.20, dt * 3))
        else:
            step_mm = v_sweep * dt * 1000.0
            steps = max(1, int(round(abs(amount) / max(1e-6, step_mm))))
            vx_cmd = math.copysign(v_sweep, amount)
            for _ in range(steps):
                if open_travel_mm >= max_open_mm:
                    adapter.stop_burst(3)
                    return {"ok": False, "reason": "open_loop_max_travel_exceeded",
                            "travel_mm": open_travel_mm, "stage": "OPEN_LOOP_SLANTED_SWEEP"}
                if time.monotonic() - start_t >= timeout_sec:
                    adapter.stop_burst(3)
                    return {"ok": False, "reason": "open_loop_timeout", "travel_mm": open_travel_mm,
                            "stage": "OPEN_LOOP_SLANTED_SWEEP"}
                hit = _hit_check(vx_cmd)
                if hit:
                    return hit
                _check_alive()
                if not adapter.send_vel(vx_cmd, 0.0):
                    raise RuntimeError("command_failed_or_timeout")
                open_travel_mm += step_mm
                sleep_fn(dt)
            adapter.stop_burst(2)
            sleep_fn(min(0.15, dt * 2))
    adapter.stop_burst(3)
    hit = _hit_check(0.0)
    if hit:
        return hit
    return {"ok": False, "reason": "open_loop_slanted_exhausted",
            "travel_mm": open_travel_mm, "stage": "OPEN_LOOP_SLANTED_SWEEP"}


def run_recovery_loop(adapter, get_pose_fn, get_barcode_fn, get_status_fn,
                      target_node, corridor_rad, cfg, nodes=None, sleep_fn=time.sleep):
    """
    核心脱困闭环控制机（实车与 2D 物理仿真共用同一套算法）：
      Stage 1: 逆向优先极坐标平滑趋近目标二维码估计坐标
      Stage 2: 若到达估计点未扫到码，执行 65mm 间距走廊偏置方螺无盲区寻码
      全程任意时刻扫到有效 barcode 立即刹停！
    """
    dt = 1.0 / float(cfg.get("heartbeat_hz", CONTROL_HZ))
    v_max = float(cfg.get("max_linear_mps", MAX_LINEAR_MPS))
    w_max = float(cfg.get("max_angular_rps", MAX_ANGULAR_RPS))
    max_travel_mm = float(cfg.get("max_travel_mm", 1800.0))
    timeout_sec = float(cfg.get("timeout_sec", 35.0))

    t0 = time.monotonic()
    travel_mm = 0.0
    prev_xy = None
    waypoints = [(target_node["x_mm"], target_node["y_mm"])]
    sweep_wps = generate_corridor_box_waypoints(
        target_node["x_mm"], target_node["y_mm"], corridor_rad,
        pitch_mm=SEARCH_PITCH_MM, max_rings=3
    )
    waypoints.extend(sweep_wps)
    wp_idx = 0
    stage = "APPROACH_ESTIMATED_QR"
    last_vx = 0.0
    turning_state = False
    prev_yaw = None
    prev_pose_t = None
    brake_lead_sec = float(cfg.get("brake_lead_sec", 0.20))
    # ── 位姿冻结看门狗（2026-12-11 事故修复）─────────────────────────
    # 车偏离码带读不到码时定位会冻结；此时按位姿累加的 travel_mm 不再增长，
    # 只有 timeout 兜底，可能盲行很久。这里用"位置+航向 3 秒几乎不变"判定冻结并立即中止。
    POSE_FREEZE_SEC = 3.0
    POSE_FREEZE_MM = 20.0
    POSE_FREEZE_YAW = 0.02
    freeze_ref = None

    def checked_pose():
        nonlocal prev_xy, travel_mm
        st = get_status_fn()
        if not isinstance(st, dict) or st.get("emergency_stop_word") != 0 or st.get("operation_mode") != 6:
            raise RuntimeError("status_unavailable_or_control_lost")
        pose = get_pose_fn()
        if pose is None or not all(finite_number(v) for v in pose[:3]):
            raise RuntimeError("pose_unavailable")
        x, y, yaw = pose[:3]
        if nodes is not None or isinstance(adapter, WebControlAdapter):
            ok, reason = check_geofence(x, y, cfg, nodes=nodes)
            if not ok:
                raise RuntimeError(reason)
        if prev_xy is not None:
            travel_mm += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)
        if travel_mm >= max_travel_mm:
            raise RuntimeError("max_travel_exceeded")
        return x, y, yaw

    def send(vx, w):
        if time.monotonic() - t0 >= timeout_sec or not adapter.send_vel(vx, w):
            raise RuntimeError("command_failed_or_timeout")
        sleep_fn(dt)

    def _chord_center_in_fov(entry_bc, entry_vx):
        """
        进视野后沿入场方向做极低速“弦中点下降”精停（不依赖相机坐标系正负号约定）：
          - 仅观察标量 r_cam = hypot(bx, by)；只要 r_cam 持续下降就以 0.025 m/s 微进至 <=22 mm 或极小值处立即刹停；
          - 避免停在 ±55 mm FOV 最边缘（54 mm 处）因 1~2 mm 溜车再次脱码。
        """
        if entry_bc.get("bx") is None or entry_bc.get("by") is None or abs(entry_vx) < 1e-4:
            return entry_bc
        r0 = math.hypot(entry_bc["bx"], entry_bc["by"])
        if r0 <= 25.0:
            return entry_bc
        creep_vx = math.copysign(min(FINE_LINEAR_MPS, 0.025), entry_vx)
        min_r = r0
        best_bc = entry_bc
        t_c0 = time.monotonic()
        max_steps = int(round(2.8 / dt))
        for _ in range(max_steps):
            if time.monotonic() - t_c0 > 3.0:
                break
            checked_pose()
            send(creep_vx, 0.0)
            bc_c = get_barcode_fn()
            if bc_c is None:
                # 极少数含 0.24s 惯性溜车斜擦角点滑出情况：轻退回直到重新扫到码后立即刹停
                for _ in range(10):
                    checked_pose()
                    send(-creep_vx, 0.0)
                    if get_barcode_fn() is not None:
                        break
                break
            if bc_c.get("bx") is None or bc_c.get("by") is None:
                break
            rc = math.hypot(bc_c["bx"], bc_c["by"])
            if rc < min_r:
                min_r = rc
                best_bc = bc_c
            # 已深入视野中心（<=22 mm）或已过最近点开始回升（+1.5 mm）立即刹停
            if rc <= 22.0 or rc > min_r + 1.5:
                break
        adapter.stop_burst(3)
        return best_bc

    try:
        while True:
            elapsed = time.monotonic() - t0
            if elapsed > timeout_sec:
                return {"ok": False, "reason": "timeout_%.1fs" % elapsed, "travel_mm": travel_mm, "stage": stage}

            bc = get_barcode_fn()
            if bc is not None:
                adapter.stop_burst(3)
                checked_pose()
                _chord_center_in_fov(bc, last_vx)
                # 刹停后二次确认仍在码上（防 0.24s 惯性滑出视野角点导致假成功）；若滑出则继续搜索！
                post_bc = get_barcode_fn()
                if post_bc is None:
                    last_vx = 0.0
                    continue
                return {
                    "ok": True,
                    "reason": "barcode_locked",
                    "found": post_bc,
                    "travel_mm": travel_mm,
                    "elapsed_sec": elapsed,
                    "stage": stage,
                    "wp_idx": wp_idx,
                }

            x_mm, y_mm, yaw_rad = checked_pose()

            # 位姿冻结看门狗：3 秒内位置与航向几乎不变 => 定位已冻结，立即中止防盲行
            if freeze_ref is None:
                freeze_ref = (time.monotonic(), x_mm, y_mm, yaw_rad)
            else:
                ft, fx, fy, fyaw = freeze_ref
                if (time.monotonic() - ft) >= POSE_FREEZE_SEC:
                    dxy = math.hypot(x_mm - fx, y_mm - fy)
                    dyaw = abs(wrap_rad(yaw_rad - fyaw))
                    if dxy < POSE_FREEZE_MM and dyaw < POSE_FREEZE_YAW:
                        adapter.stop_burst(3)
                        if cfg.get("allow_open_loop_slanted_sweep") is True:
                            res_ol = run_open_loop_slanted_sweep(
                                adapter, get_barcode_fn, get_status_fn, cfg,
                                sleep_fn=sleep_fn, t0=t0)
                            res_ol["travel_mm"] = travel_mm + res_ol.get("travel_mm", 0.0)
                            return res_ol
                        return {"ok": False, "reason": "pose_frozen_no_progress",
                                "travel_mm": travel_mm, "stage": stage}
                    freeze_ref = (time.monotonic(), x_mm, y_mm, yaw_rad)

            # 到达当前路点（< 22 mm）则切下一个搜索路点
            while wp_idx < len(waypoints):
                tx, ty = waypoints[wp_idx]
                if math.hypot(tx - x_mm, ty - y_mm) < 22.0:
                    wp_idx += 1
                    if wp_idx == 1:
                        stage = "CORRIDOR_BOX_SWEEP_65MM"
                else:
                    break
            if wp_idx >= len(waypoints):
                return {"ok": False, "reason": "search_pattern_exhausted", "travel_mm": travel_mm, "stage": stage}

            tx, ty = waypoints[wp_idx]
            if nodes is not None:
                ok, reason = check_geofence(tx, ty, cfg, nodes=nodes)
                if not ok:
                    raise RuntimeError(reason)
            is_keys = (getattr(adapter, "profile", None) or {}).get("velocity_cmd", {}).get("transport") == "keys"
            now_p = time.monotonic()
            w_est = 0.0
            if prev_yaw is not None and prev_pose_t is not None and (now_p - prev_pose_t) > 1e-3:
                w_est = wrap_rad(yaw_rad - prev_yaw) / (now_p - prev_pose_t)
            prev_yaw, prev_pose_t = yaw_rad, now_p
            was_turning = turning_state
            vx, w, _, _, turning_state = compute_polar_lyapunov_cmd(
                x_mm, y_mm, yaw_rad, tx, ty, v_max=v_max, w_max=w_max,
                allow_reverse=True, discrete_keys=is_keys,
                turning_state=turning_state, w_est_rps=w_est,
                brake_lead_sec=brake_lead_sec,
            )
            # 离散按键从转向切直行前先短暂刹停 0.25s，彻底消除 0.24s 转向惯性带歪直线
            if is_keys and was_turning and not turning_state:
                adapter.stop_burst(2)
                sleep_fn(0.20)
                last_vx = 0.0
                continue  # 刹停后重新读取急停、位姿和围栏
            if abs(vx) > 1e-4:
                last_vx = vx
            else:
                last_vx = 0.0
            send(vx, w)
    except (RuntimeError, OSError, ValueError, TypeError, OverflowError) as exc:
        return {"ok": False, "reason": str(exc), "travel_mm": travel_mm, "stage": stage}
    finally:
        adapter.stop_burst(3)


# ======================= 内置 2D 差速运动学仿真器 =======================

class _SimWorld:
    """带里程计偏置、实测 0.24s 刹车惯性滞后与 ±55mm 下视相机视野的 2D 差速车仿真器。"""

    def __init__(self, true_x, true_y, true_yaw, odom_bias_x, odom_bias_y, odom_bias_yaw,
                 tag_x, tag_y, tag_id="18", fov_half=CAMERA_FOV_HALF_MM, dt=0.05, brake_lag_sec=0.0):
        self.tx, self.ty, self.tyaw = true_x, true_y, true_yaw
        self.bx, self.by, self.byaw = odom_bias_x, odom_bias_y, odom_bias_yaw
        self.tag_x, self.tag_y, self.tag_id = tag_x, tag_y, tag_id
        self.fov_half = fov_half
        self.dt = dt
        self.brake_lag_sec = brake_lag_sec
        self.cur_vx = 0.0
        self.cur_w = 0.0
        self.steps = 0
        self.stopped_calls = 0

    def get_pose(self):
        return (self.tx + self.bx, self.ty + self.by, wrap_rad(self.tyaw + self.byaw))

    def get_status(self):
        return {"emergency_stop_word": 0, "outside_safety_zone": True, "operation_mode": 6}

    def get_barcode(self):
        dx = self.tx - self.tag_x
        dy = self.ty - self.tag_y
        # 转换到车体相机坐标检查是否在 ±55mm 正方形 FOV 内
        c, s = math.cos(-self.tyaw), math.sin(-self.tyaw)
        cam_x = dx * c - dy * s
        cam_y = dx * s + dy * c
        if abs(cam_x) <= self.fov_half and abs(cam_y) <= self.fov_half:
            # FOV 在车体相机系判定，输出则在二维码系（RefRad=90°）。
            return {"tag": int(self.tag_id), "ts": time.time(), "bx": round(dy, 1), "by": round(-dx, 1)}
        return None

    def _step_kinematics(self, vx_cmd, w_cmd):
        if self.brake_lag_sec > 1e-4:
            alpha = min(1.0, self.dt / (self.brake_lag_sec * 0.5))
            self.cur_vx += (vx_cmd - self.cur_vx) * alpha
            self.cur_w += (w_cmd - self.cur_w) * alpha
        else:
            self.cur_vx, self.cur_w = vx_cmd, w_cmd
        self.tx += self.cur_vx * 1000.0 * self.dt * math.cos(self.tyaw)
        self.ty += self.cur_vx * 1000.0 * self.dt * math.sin(self.tyaw)
        self.tyaw = wrap_rad(self.tyaw + self.cur_w * self.dt)

    def send_vel(self, vx_mps, w_rps):
        self.steps += 1
        self._step_kinematics(vx_mps, w_rps)
        return True

    def stop_burst(self, count=3):
        self.stopped_calls += count
        for _ in range(count):
            self._step_kinematics(0.0, 0.0)


def run_builtin_simulations():
    """在本地瞬时执行 5 类真实 AGV-QR-Guard 越界工况仿真，验证 100% 寻码命中与安全刹停。"""
    cases = [
        # (名称, 真实初始位姿 x,y,yaw_deg, 里程计误差 dx,dy,dyaw_deg, 目标码 x,y)
        ("工况1_直行轻度横向越界(y+95mm,无漂移)", 6298 + 180, 462 + 95, 2.0, 0, 0, 0.0, 6298, 462),
        ("工况2_越界+里程计横向漂移80mm(触发65mm方螺)", 6298 + 260, 462 + 120, -4.0, -35, -80, 3.0, 6298, 462),
        ("工况3_越界+里程计对角漂移110mm(倒车+方螺)", 6298 + 310, 462 - 140, 6.0, 75, 85, -4.0, 6298, 462),
        ("工况4_车头背离目标码在正前方+斜漂", 6298 - 220, 462 + 110, 175.0, 60, -70, 5.0, 6298, 462),
        ("工况5_大角度偏出+130mm偏移(考验无盲区覆盖)", 6298 + 140, 462 - 165, -28.0, -90, 95, 6.0, 6298, 462),
    ]
    print("=== AGV-QR-Guard qr_safe_recover 2D 差速运动学 + ±55mm FOV 仿真验证 ===")
    all_ok = True
    for name, x0, y0, yaw_deg, bx, by, byaw_deg, tx, ty in cases:
        sim = _SimWorld(x0, y0, math.radians(yaw_deg), bx, by, math.radians(byaw_deg), tx, ty)
        res = run_recovery_loop(
            adapter=sim, sleep_fn=lambda _: None,
            get_pose_fn=sim.get_pose,
            get_barcode_fn=sim.get_barcode,
            get_status_fn=sim.get_status,
            target_node={"id": "18", "x_mm": tx, "y_mm": ty, "theta_rad": math.pi / 2},
            corridor_rad=0.0,
            cfg={"heartbeat_hz": 20.0, "max_linear_mps": 0.06, "max_angular_rps": 0.18,
                 "max_travel_mm": 1800.0, "timeout_sec": 35.0},
        )
        ok = bool(res.get("ok")) and sim.stopped_calls >= 3
        all_ok = all_ok and ok
        bc = res.get("found") or {}
        print("  [%s] %s -> stage=%s, travel=%.0fmm, steps=%d, locked_tag=%s (bx=%s, by=%s), stop_burst=%d" % (
            "PASS" if ok else "FAIL", name, res.get("stage"), res.get("travel_mm", 0),
            sim.steps, bc.get("tag"), bc.get("bx"), bc.get("by"), sim.stopped_calls
        ))
    print("=== 仿真汇总: %s ===" % ("ALL PASS" if all_ok else "FAILED"))
    return 0 if all_ok else 1


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 研发测试期 6 模式自动脱困回码脚本（v3.0）", allow_abbrev=False)
    ap.add_argument("--enable-rd-auto-recover", action="store_true",
                    help="必须显式传入此开关才允许实际切 6 模式并发控车速度（仅限空旷封闭研发场）")
    ap.add_argument("--dry-run", action="store_true", help="仅读取当前位姿与最近二维码并打印规划，不控车")
    ap.add_argument("--simulate", action="store_true", help="运行内置 2D 差速物理仿真自测")
    ap.add_argument("--init-profile", default="", help="写出 web_control_profile.json 配置模板到指定路径")
    ap.add_argument("--test-watchdog", action="store_true",
                    help="测试 6 模式断联急停看门狗（发 0.2s 极低速后停止发送，人工核对刹停）")
    ap.add_argument("--profile", default=DEFAULT_PROFILE, help="车端网页控制接口配置文件路径")
    ap.add_argument("--vda-map", default=ACTIVE_VDA_MAP, help="VDA 地图文件路径")
    ap.add_argument("--rollback-map-id", default="",
                    help="仅人工、全局换图：脱困前切到策略基线对应的服务端 mapId（要求所有任务暂停；AI 入口已禁用；不传则不换图）")
    ap.add_argument("--no-rollback", action="store_true", help="兼容旧命令：忽略 --rollback-map-id，不换图")
    ap.add_argument("--max-dist-mm", type=float, default=1200.0, help="允许自动回码的最大目标距离（mm）")
    ap.add_argument("--resume-sched-on-success", action="store_true",
                    help="切回 7 模式且校验 valid=1、qstop=0、在安全区内后，自动恢复原先暂停的调度定时任务")
    ap.add_argument("--allow-safe-restart", action="store_true",
                    help="若稳停码上切回 7 模式后 valid/qstop 仍未自清，允许调用 qr_safe_restart.py 刷新 main")
    args = ap.parse_args()

    if args.simulate:
        return run_builtin_simulations()
    if not math.isfinite(args.max_dist_mm) or not 0 < args.max_dist_mm <= 1200:
        ap.error("--max-dist-mm 必须在 0 到 1200 mm 之间")
    if args.init_profile:
        try:
            template = profile_template()
            os.makedirs(os.path.dirname(os.path.abspath(args.init_profile)), exist_ok=True)
            with io.open(args.init_profile, "x", encoding="utf-8") as f:
                json.dump(template, f, ensure_ascii=False, indent=2)
            print("已生成车端网页控制接口模板: %s" % args.init_profile)
            return 0
        except (OSError, ValueError, TypeError, RecursionError) as exc:
            print("无法新建模板（禁止覆盖已有配置）: %s" % exc)
            return 8

    def _on_sig(_sig, _frame):
        raise KeyboardInterrupt("收到终止信号")

    try:
        if args.dry_run or not args.enable_rd_auto_recover:
            return _run(args)
        signal.signal(signal.SIGINT, _on_sig)
        signal.signal(signal.SIGTERM, _on_sig)
        if hasattr(signal, "SIGHUP"):
            # SSH 断线时尽量走 finally 的 3 连发刹停与解锁，而不是直接失去控制。
            signal.signal(signal.SIGHUP, _on_sig)
        # 与安装脚本按同一顺序加锁，禁止寻码途中被独立重启打断。
        with exclusive_lock("/run/agv-qr-recover.lock"), exclusive_lock("/run/agv-qr-restart.lock"):
            return _run(args)
    except (OSError, ValueError, TypeError, AttributeError, KeyError, OverflowError,
            RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as exc:
        log_msg("回码中止，需人工核验车辆与任务状态：%s" % exc)
        return 11


def _run(args):
    st = fetch_status()
    if not st or real_speed_mmps(st)[0] is None or "outside_safety_zone" not in st:
        log_msg("车端实时状态缺失或异常，中止")
        return 2
    if st.get("emergency_stop_word") != 0:
        log_msg("急停状态异常或未知，拒绝自动回码")
        return 3
    cur_bc = read_recent_barcode(seconds=1.5, strict=True)
    if cur_bc and not st["outside_safety_zone"] and st["position"]["valid"]:
        log_msg("车辆已在二维码 %s 上且位于安全区内，无需脱困。" % cur_bc["tag"])
        return 0
    pose = extract_pose_from_status(st, read_last_nav_pose() if args.dry_run else None)
    if pose is None:
        log_msg("实时位姿不可用，请人工介入")
        return 4
    x_mm, y_mm, yaw_rad, pos_valid = pose

    try:
        nodes = load_vda_nodes_mm(args.vda_map)
    except Exception as e:
        log_msg("读取 VDA 地图失败 %s: %s" % (args.vda_map, e))
        return 5
    target, dist_mm = find_nearest_node(x_mm, y_mm, nodes)
    if target is None:
        log_msg("VDA 地图无有效节点，中止")
        return 5

    corridor_rad = infer_corridor_heading(target, nodes)
    vx0, w0, _, rev0, _ = compute_polar_lyapunov_cmd(x_mm, y_mm, yaw_rad, target["x_mm"], target["y_mm"])
    log_msg(
        "当前位姿=(%.1f, %.1f)mm yaw=%.1f° valid=%s outside=%s | 最近码=%s (%.1f, %.1f)mm 距离=%.1fmm | "
        "首步建议 vx=%.3fm/s w=%.3frad/s 倒车优先=%s | 走廊方向=%.1f°"
        % (x_mm, y_mm, math.degrees(yaw_rad), pos_valid, st.get("outside_safety_zone"),
           target["id"], target["x_mm"], target["y_mm"], dist_mm, vx0, w0, rev0, math.degrees(corridor_rad))
    )

    if not args.dry_run and not args.enable_rd_auto_recover:
        if dist_mm > args.max_dist_mm:
            log_msg("距最近二维码 %.1f mm > 上限 %.1f mm，超出自动寻码安全范围，中止并请人工介入" % (dist_mm, args.max_dist_mm))
            return 6
        log_msg("拒绝控车：本脚本为研发测试辅助功能，必须显式传入 --enable-rd-auto-recover 才会下发速度！")
        return 7

    if not os.path.isfile(args.profile):
        if dist_mm > args.max_dist_mm:
            log_msg("距最近二维码 %.1f mm > 上限 %.1f mm，超出自动寻码安全范围，中止并请人工介入" % (dist_mm, args.max_dist_mm))
            return 6
        log_msg("缺少网页控制配置文件 %s，请核对随包的实测配置" % args.profile)
        return 8

    with io.open(args.profile, "r", encoding="utf-8") as f:
        profile = json.load(f)
    adapter = WebControlAdapter(profile)
    ready, reason = adapter.is_ready()
    if not ready:
        log_msg("网页控制配置未就绪：%s" % reason)
        return 8

    if not args.test_watchdog and profile.get("watchdog_tested") is not True:
        log_msg("尚未完成断联看门狗实测，拒绝控车")
        return 8
    cfg = profile["safety"]
    rd_cfg = load_rd_closed_config()
    rd_site = (profile.get("rd_closed_site") is True and rd_cfg["enabled"])
    if profile.get("rd_closed_site") is True and not rd_cfg["enabled"]:
        raise ValueError("profile 启用了 rd_closed_site，但 map_push_policy.json 未开启 rd_closed_mode，拒绝放宽安全参数")
    if rd_site:
        limits = {"max_distance_mm": 1800, "max_travel_mm": 3500, "timeout_sec": 60,
                  "max_recoveries_per_hour": 12, "heartbeat_hz": CONTROL_HZ,
                  "max_linear_mps": 0.08, "max_angular_rps": 0.22}
    else:
        limits = {"max_distance_mm": 1200, "max_travel_mm": 1800, "timeout_sec": 35,
                  "max_recoveries_per_hour": 3, "heartbeat_hz": CONTROL_HZ,
                  "max_linear_mps": MAX_LINEAR_MPS, "max_angular_rps": MAX_ANGULAR_RPS}
    if (any(not finite_number(cfg.get(k)) or not 0 < cfg[k] <= cap for k, cap in limits.items())
            or type(cfg["max_recoveries_per_hour"]) is not int
            or cfg["heartbeat_hz"] != CONTROL_HZ
            or not finite_number(cfg.get("brake_lead_sec"))
            or profile["velocity_cmd"].get("transport") != "keys"):
        raise ValueError("按键协议或安全参数异常")
    if not rd_site and cfg.get("allow_open_loop_slanted_sweep"):
        raise ValueError("严格模式禁止启用 allow_open_loop_slanted_sweep")
    zones = cfg.get("exclude_zones_mm")
    if cfg["arena_bounds_mm"].get("mode") != "auto_from_vda_map" or not isinstance(zones, list) or not zones:
        log_msg("动态电子围栏或禁区配置缺失")
        return 15
    if not rd_site and not {"narrow_aisle_21_to_36", "charging_dock"}.issubset(z.get("name") for z in zones):
        log_msg("动态电子围栏或窄通道/充电桩禁区缺失")
        return 15
    max_dist = min(args.max_dist_mm if not rd_site else max(args.max_dist_mm, cfg["max_distance_mm"]), cfg["max_distance_mm"])
    if dist_mm > max_dist:
        return 6
    for x, y in ((x_mm, y_mm), (target["x_mm"], target["y_mm"])):
        ok, reason = check_geofence(x, y, cfg, nodes=nodes)
        if not ok:
            log_msg("电子围栏拦截：%s" % reason)
            return 15
    if args.dry_run:
        wps = generate_corridor_box_waypoints(target["x_mm"], target["y_mm"], corridor_rad)
        log_msg("[DRY-RUN] 起点与目标通过围栏检查，候选搜索路点 %d 个，未控车" % len(wps))
        return 0
    if is_human_manual_mode(st)[0]:
        log_msg("当前不是自动导引模式，拒绝抢占控制权")
        return 14
    loc = check_qr_loc_health()
    if loc.get("suspected_hang") is not False or loc.get("state") in ("unverified", "starting"):
        log_msg("定位健康检查未通过：%s" % loc.get("note"))
        return 17
    # 以下检查全部在暂停任务、取消订单、换图之前完成；不通过就不产生任何动作。
    allowed_words = {0} | quick_stop_allowlist(cfg)
    for i in range(3):
        if i:
            time.sleep(0.3)
            st = fetch_status(timeout=1.5)
        if not is_stopped(st) or st.get("operation_mode") != 7 or st.get("emergency_stop_word") != 0:
            log_msg("车辆未停稳或状态变化，不执行脱困")
            return 14
    if st.get("quick_stop_word") not in allowed_words:
        log_msg("快停字 %s 未经现场确认可自动解除，请人工查明原因" % st.get("quick_stop_word"))
        return 18
    if args.test_watchdog and active_order_info(st)["has_active"]:
        raise RuntimeError("看门狗测试要求无活动订单")
    ok, count = check_and_bump_budget(cfg["max_recoveries_per_hour"], commit=True)
    if not ok:
        log_msg("每小时次数已满或记录异常（%d），拒绝回码" % count)
        return 10

    paused_ids = []
    if not args.test_watchdog:
        paused_ids = pause_scheduled_tasks()
        cancel_faulted_orders(st)
        wait_vehicle_idle()
        if not args.no_rollback:
            rollback_map_if_specified(args.rollback_map_id)

    def map_version():
        info = os.stat(args.vda_map)
        return info.st_ino, info.st_mtime_ns, info.st_size

    version = map_version()
    nodes = load_vda_nodes_mm(args.vda_map)
    live_pose = None

    def live_status(mode=6):
        nonlocal live_pose
        sample = fetch_status(timeout=1.5)
        if (not sample or sample.get("operation_mode") != mode or sample.get("emergency_stop_word") != 0
                or real_speed_mmps(sample)[0] is None or active_order_info(sample)["has_active"]
                or map_version() != version):
            raise RuntimeError("实时状态、模式、订单或地图发生异常")
        if sample.get("quick_stop_word") not in allowed_words:
            raise RuntimeError("出现未确认的快停 %s，停止脱困" % sample.get("quick_stop_word"))
        live_pose = extract_pose_from_status(sample)
        if live_pose is None or not check_geofence(*live_pose[:2], cfg, nodes=nodes)[0]:
            raise RuntimeError("实时位姿无效或进入禁区")
        return sample

    def release_quick_stop(mode):
        """解除前重新读取快停字。为 0 时不发解除指令，避免误清刚触发的新快停。"""
        return live_status(mode)["quick_stop_word"] == 0 or adapter.clear_fault()

    def stopped_on_code(mode, tag):
        sample = live_status(mode)
        bc = read_recent_barcode(seconds=1.2, strict=True)
        if not is_stopped(sample) or not bc or bc["tag"] != tag:
            raise RuntimeError("未稳停在同一码上")
        return sample

    t_start = time.time()
    found_tag, outcome = None, "failed"
    try:
        if not is_stopped(live_status(7)):
            raise RuntimeError("未停稳，禁止接管")
        if not adapter.acquire_lock() or not release_quick_stop(7) or not adapter.set_mode(6):
            log_msg("获取控制权、清故障或切 6 模式失败")
            return 9
        deadline = time.monotonic() + 3.5
        while not is_stopped(live_status()):
            if time.monotonic() >= deadline:
                raise RuntimeError("切 6 模式后未停稳")
            time.sleep(0.15)
        target, distance = find_nearest_node(*live_pose[:2], nodes)
        if not target or distance > max_dist or not check_geofence(
                target["x_mm"], target["y_mm"], cfg, nodes=nodes)[0]:
            raise RuntimeError("停稳后的目标码超距或处于禁区")

        if args.test_watchdog:
            end = time.monotonic() + 0.2
            while time.monotonic() < end:
                live_status()
                if time.monotonic() >= end:
                    raise RuntimeError("看门狗测试状态读取超时")
                if not adapter.send_vel(0.03, 0.0):
                    raise RuntimeError("看门狗测试发键失败")
                time.sleep(0.06)
            time.sleep(1.5)
            stopped = is_stopped(live_status())
            adapter.stop_burst(3)
            if not stopped or not adapter.set_mode(7):
                raise RuntimeError("未确认看门狗刹停或回切失败")
            if not adapter.release_lock():
                raise RuntimeError("看门狗测试解锁失败")
            live_status(7)
            outcome = "watchdog_test"
            return 0

        result = run_recovery_loop(
            adapter, lambda: live_pose, lambda: read_recent_barcode(seconds=0.8, strict=True),
            live_status, target, infer_corridor_heading(target, nodes), cfg, nodes=nodes)
        log_msg("寻码阶段结束: %s" % json.dumps(result, ensure_ascii=False))
        if not result.get("ok"):
            outcome = "failed:" + str(result.get("reason"))
            return 11
        found_tag = result["found"]["tag"]
        end = time.monotonic() + STABLE_LOCK_SEC
        while time.monotonic() < end:
            stopped_on_code(6, found_tag)
            time.sleep(0.25)
        stopped_on_code(6, found_tag)
        if not release_quick_stop(6) or not adapter.set_mode(7):
            log_msg("切回 7 模式失败，请人工确认")
            return 13
        if not adapter.release_lock():
            raise RuntimeError("解锁失败，禁止自动恢复调度")
        time.sleep(1.5)

        def green():
            after = stopped_on_code(7, found_tag)
            return (after["position"]["valid"] == 1 and after.get("quick_stop_word") == 0
                    and after.get("outside_safety_zone") == 0)

        if not green():
            if not args.allow_safe_restart:
                log_msg("切回 7 模式后状态仍未全绿，不恢复调度")
                return 16
            if qr_safe_restart.restart(no_resume=True) != 0 or not green():
                return 16
        if args.resume_sched_on_success and paused_ids:
            resume_scheduled_tasks(paused_ids)
        outcome = "success"
        return 0
    finally:
        if adapter._lock_held:
            try:
                adapter.stop_burst(3)
            finally:
                adapter.release_lock()
        record_recovery_window(t_start, time.time(), outcome, target["id"] if target else None, found_tag)


if __name__ == "__main__":
    sys.exit(main())
