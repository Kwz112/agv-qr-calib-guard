#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard v3.0 极简铁笼版 — 共享底层工具模块（单一事实源）

把 长期现场实测积累的全部血泪教训固化在公共函数里，供 6 个核心脚本统一调用：
  1. 速度永远只读 speed_measured（绝不读恒为 0 的 speed 字段）
  2. 订单检查统一读 vda_path.order_id 与未遍历节点
  3. 动态从当前 vda5050_map 推导电子围栏与拐角/端点码（绝不写死 x_min=-500 或 {1,10,11,20}）
  4. 二维码 (bx, by) 转世界位移统一按码自身 RefRad 旋转（RefRad=90° 时 dy=+bx，与车头 0°/180° 无关）
  5. 内置 qr_code_location 假死检测（br100 停更且日志里没有帧活动，不以 CPU 高低为前提）
"""

import io
import itertools
import http.client
from contextlib import contextmanager
from tempfile import NamedTemporaryFile
import json
import math
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request

# Ensure CLI output containing Unicode symbols never crashes on Windows GBK consoles.
for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        try:
            _stream.reconfigure(errors="replace")
        except Exception:
            pass

STATUS_URL = os.environ.get("AGV_STATUS_URL", "http://127.0.0.1/api/realtime/status")
SCHED_BASE = os.environ.get("AGV_FLEET_BASE_URL", "http://127.0.0.1:5002")
SCHED_URL = os.environ.get("AGV_SCHED_URL", SCHED_BASE + "/api/scheduled")
VEHICLE_LOG = os.environ.get("AGV_VEHICLE_LOG", "/var/log/agv/vehicle/vehicle")
NAV_LOG = os.environ.get("AGV_NAV_LOG", "/var/log/agv/navigator/vehicle_navigator")
ACTIVE_VDA_MAP = os.environ.get("AGV_VDA_MAP", "/var/log/agv/vda5050/vda5050_map")
BR100_LOG = os.environ.get("AGV_BARCODE_LOG", "/var/log/agv/localization/qr_code/barcode.log")
OUT_DIR = os.environ.get("AGV_DATA_DIR", "/var/lib/agv-qr-guard/samples")
TOOLS_DIR = os.environ.get("AGV_TOOLS_DIR", "/opt/agv-qr-guard/tools")
TASK_SCOPE_FILE = TOOLS_DIR + "/vehicle_tasks.json"


def wrap_rad(a):
    if not math.isfinite(a):
        raise ValueError("角度不是有限数")
    angle = math.remainder(a, 2.0 * math.pi)
    return math.pi if angle == -math.pi else angle


def append_log(path, line, max_bytes=2 * 1024 * 1024):
    """单写入者日志保留当前文件及一份备份。"""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    data = (line + "\n").encode("utf-8", "replace")[:max_bytes]
    if os.path.isfile(path) and os.path.getsize(path) + len(data) > max_bytes:
        os.replace(path, path + ".1")
    with open(path, "ab") as f:
        f.write(data)


def _unique_fields(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("JSON 含重复字段")
    return obj


def rejected_response(body):
    """兼容空响应与纯文本，拒绝错误页、截断 JSON 和明确的失败响应。"""
    text = body.strip()
    if not text:
        return False
    if text[0] == "<" or text.lower() in ("false", "null", "error", "failed"):
        return True
    if text[0] in '{["':
        try:
            obj = json.loads(text, object_pairs_hook=_unique_fields)
        except (ValueError, RecursionError):
            return True
        if isinstance(obj, dict):
            return bool(obj.get("error")) or any(k in obj and obj[k] != 1 for k in ("success", "ok"))
    return False


def http_req(method, url, payload=None, headers=None, timeout=6.0):
    """只尝试一次，控制请求在断联时可能已执行，绝不自动重发。"""
    try:
        data = payload
        hdrs = dict(headers or {})
        if isinstance(payload, (dict, list)):
            data = json.dumps(payload, allow_nan=False).encode("utf-8")
            hdrs.setdefault("Content-Type", "application/json")
        elif isinstance(payload, str):
            data = payload.encode("utf-8")
        req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
        deadline = time.monotonic() + timeout
        try:
            response = urllib.request.urlopen(req, timeout=timeout)
        except urllib.error.HTTPError as err:
            response = err
        with response as r:
            limit = 4 * 1024 * 1024
            raw = bytearray()
            read = getattr(r, "read1", r.read)
            while len(raw) <= limit:
                chunk = read(min(65536, limit + 1 - len(raw)))
                if time.monotonic() >= deadline:
                    return 0, "HTTP 响应超时"
                if not chunk:
                    break
                raw.extend(chunk)
            if len(raw) > limit or getattr(r, "length", 0):
                return 0, "HTTP 响应过大或不完整"
            code, body = r.getcode(), raw.decode("utf-8-sig")
            if method != "GET" and 200 <= code < 300 and rejected_response(body):
                return 0, "控制请求未返回有效成功响应"
            return code, body
    except (OSError, http.client.HTTPException, ValueError, TypeError, OverflowError, RecursionError) as e:
        return 0, repr(e)


def finite_number(value):
    return type(value) in (int, float) and abs(value) <= sys.float_info.max


def fetch_status(url=STATUS_URL, timeout=4.0):
    code, body = http_req("GET", url, timeout=timeout)
    if code != 200:
        return None
    try:
        st = json.loads(body, object_pairs_hook=_unique_fields)
    except (ValueError, TypeError, RecursionError):
        return None
    if not isinstance(st, dict) or not isinstance(st.get("position"), dict):
        return None
    pos = st["position"]
    if pos.get("valid") not in (0, 1) or any(
            k in pos and not finite_number(pos[k]) for k in ("x", "y", "angle_deg")):
        return None
    if any(k in st and st[k] not in (0, 1) for k in ("moving", "outside_safety_zone")):
        return None
    if any(k in st and type(st[k]) is not int
           for k in ("operation_mode", "quick_stop_word", "emergency_stop_word")):
        return None
    if "speed_measured" in st and real_speed_mmps(st)[0] is None:
        return None
    return st


def parse_scheduled_tasks(body):
    """区分空任务列表与未知状态，截断分页时禁止继续。"""
    try:
        page = json.loads(body, object_pairs_hook=_unique_fields)
    except (ValueError, TypeError, RecursionError):
        return None
    items = page.get("items") if isinstance(page, dict) else None
    if not isinstance(items, list):
        return None
    total = page.get("totalCount", len(items) if len(items) < 20 else None)
    if type(total) is not int or total != len(items):
        return None
    seen = set()
    for task in items:
        if not isinstance(task, dict) or type(task.get("scheduleStatus")) is not int:
            return None
        tid = task.get("id")
        if type(tid) not in (str, int) or not str(tid).replace("-", "").replace("_", "").isalnum() or str(tid) in seen:
            return None
        seen.add(str(tid))
    return items


def load_task_scope(path=None):
    """
    读取“哪些定时任务属于本车”的人工声明；没有文件返回 None。格式二选一：
      {"single_vehicle": true}                                          调度上只有这一台车
      {"own_task_ids": ["任务1"], "other_task_ids": ["任务2"]}            多台车，逐个写明归属
    """
    try:
        with open(TASK_SCOPE_FILE if path is None else path, encoding="utf-8-sig") as f:
            raw = json.load(f, object_pairs_hook=_unique_fields)
    except FileNotFoundError:
        return None
    if raw == {"single_vehicle": True}:
        return {"single": True, "own": frozenset(), "other": frozenset()}
    own, other = (raw.get(k) if isinstance(raw, dict) else None for k in ("own_task_ids", "other_task_ids"))
    if (not isinstance(own, list) or not own or not isinstance(other, list) or raw.get("single_vehicle", False) is not False
            or any(type(t) not in (str, int) or not str(t).strip() for t in own + other)):
        raise ValueError("任务归属配置无效: %s" % (path or TASK_SCOPE_FILE))
    own, other = frozenset(map(str, own)), frozenset(map(str, other))
    if own & other:
        raise ValueError("任务同时写在本车和他车名单里: %s" % sorted(own & other))
    return {"single": False, "own": own, "other": other}


def own_running_tasks(tasks, scope):
    """返回运行中且属于本车的任务。只要有一个运行中任务归属不明就报错，绝不擅自暂停或忽略。"""
    running = [t for t in tasks if t["scheduleStatus"] == 2]
    if not running or (scope and scope["single"]):
        return running
    known = scope["own"] | scope["other"] if scope else frozenset()
    unknown = [str(t["id"]) for t in running if str(t["id"]) not in known]
    if unknown:
        raise ValueError("运行中的定时任务归属不明: %s。请在调度页面手动暂停本车任务，或由人工在 %s 写明归属"
                         % (unknown[:10], TASK_SCOPE_FILE))
    return [t for t in running if str(t["id"]) in scope["own"]]


def real_speed_mmps(st):
    """
    返回真实车速标量（mm/s）与分量 (vx, vy, w_rad_or_deg)。
    铁律：只读 speed_measured，严禁读取 AGV-QR-Guard 恒为 0 的 speed 字段！
    """
    spd = st.get("speed_measured") if isinstance(st, dict) else None
    if not isinstance(spd, dict) or not all(finite_number(spd.get(k)) for k in ("x", "y")):
        return None, (0.0, 0.0, 0.0)
    # 现场接口的角速度字段名为 angular，部分测试/固件用 w；两者都兼容。
    w_raw = spd.get("angular", spd.get("w"))
    if not finite_number(w_raw):
        return None, (0.0, 0.0, 0.0)
    try:
        vx, vy, w = float(spd["x"]), float(spd["y"]), float(w_raw)
        mag = math.hypot(vx, vy)
        if math.isfinite(mag):
            return mag, (vx, vy, w)
    except OverflowError:
        pass
    return None, (0.0, 0.0, 0.0)


def is_stopped(st, speed_tol_mmps=5.0, w_tol=0.05):
    """基于真实 speed_measured 与 moving 字段判断车辆是否静止。"""
    if not isinstance(st, dict):
        return False
    mag, (_, _, w) = real_speed_mmps(st)
    if mag is None:
        return False
    if st.get("moving") != 0:
        return False
    return mag < speed_tol_mmps and abs(w) < w_tol


def active_order_info(st):
    """提取车端当前活跃订单信息；现场无订单时 vda_path 明确为 null。"""
    od = st.get("vda_path") if isinstance(st, dict) else None
    if isinstance(st, dict) and "vda_path" in st and od is None:
        return {"order_id": None, "total_nodes": 0, "remaining_nodes": 0,
                "has_active": False, "known": True, "nodes": []}
    if not isinstance(od, dict):
        od = {}
    order_id = od.get("order_id")
    nodes = od.get("nodes")
    known = "order_id" in od and isinstance(nodes, list)
    if not isinstance(nodes, list):
        nodes = []
    remaining = sum(not isinstance(n, dict) or n.get("traversed") != 1 for n in nodes)
    return {
        "order_id": order_id,
        "total_nodes": len(nodes),
        "remaining_nodes": remaining,
        "has_active": not known or order_id not in (None, "") or remaining > 0,
        "known": known,
        "nodes": nodes,
    }


def iter_barcodes(lines, now_ts):
    """只解析有效的 barcode 行，忽略未来帧和失去时间基准的记录。"""
    last_state_ts = None
    for line in lines:
        c = line.strip().split()
        if not c:
            continue
        if c[0] == "state":
            last_state_ts = None
            try:
                last_state_ts = float(c[1])
            except (ValueError, IndexError):
                pass
        elif c[0] == "barcode" and len(c) >= 4:
            try:
                tag = float(c[2])
                ms = float(c[3])
                bx = float(c[4]) if len(c) >= 5 else None
                by = float(c[5]) if len(c) >= 6 else None
            except ValueError:
                continue
            if not tag.is_integer() or tag <= 0 or not ms.is_integer() or ms < 0:
                continue
            if any(v is not None and not math.isfinite(v) for v in (bx, by)):
                continue
            ts = ms / 1000.0 if ms > 1_000_000_000_000 else last_state_ts
            if ts is not None and 0 < ts <= now_ts:
                yield ts, int(tag), bx, by


def parse_recent_barcode_lines(lines, now_ts, seconds=3.0):
    best = None
    for ts, tag, bx, by in iter_barcodes(lines, now_ts):
        if now_ts - ts <= seconds and (not best or ts >= best["ts"]):
            best = {"tag": tag, "ts": ts, "age_s": round(now_ts - ts, 2), "bx": bx, "by": by}
    return best


def read_log_tail(path, count, limit=256 * 1024):
    """高频轮询时不派生 tail 进程，限制字节和行数，丢弃首尾残行。"""
    with open(path, "rb") as f:
        start = max(0, f.seek(0, os.SEEK_END) - limit)
        f.seek(start)
        data = f.read(limit)
    if start:
        data = data.partition(b"\n")[2]
    return data.rpartition(b"\n")[0].decode("utf-8", "replace").splitlines()[-count:]


_BR100_TS_RE = re.compile(r"^barcode\s+(\d+(?:\.\d+)?)\b")


def parse_br100_last_ts(lines, now_ts):
    """解析 br100 日志中最近一条有效读码时间戳（秒），忽略未来时间戳。"""
    best = None
    for line in lines:
        m = _BR100_TS_RE.match(line.strip())
        if not m:
            continue
        try:
            ts = float(m.group(1))
        except ValueError:
            continue
        if math.isfinite(ts) and 0 < ts <= now_ts + 1.0:
            if best is None or ts > best:
                best = ts
    return best


def read_br100_last_ts(br100_path=BR100_LOG, now_ts=None):
    """读取 br100 尾部最近一次有效读码时间戳（每行均为有效读码，无 50Hz 刷屏盲区）。"""
    try:
        lines = read_log_tail(br100_path, 120, limit=64 * 1024)
    except OSError:
        return None
    return parse_br100_last_ts(lines, time.time() if now_ts is None else now_ts)


def read_recent_barcode(seconds=3.0, log_path=VEHICLE_LOG, strict=False):
    # v3.5: vehicle 日志 50Hz 约 500 行/秒，取 1800 行（~3.6s）覆盖默认 3s 窗口，消除 160 行仅 0.32s 的漏检盲区
    try:
        lines = read_log_tail(log_path, 1800, limit=256 * 1024)
    except OSError as exc:
        if strict:
            raise OSError("无法读取 vehicle 日志") from exc
        return None
    return parse_recent_barcode_lines(lines, time.time(), seconds=seconds)


_AUTO_JOURNAL = object()
# journalctl 自己打印的提示行（如无日志时的 "-- No entries --"），不是定位进程的输出。
_JOURNALCTL_NOTICE = re.compile(r"-- .* --|-- (Logs|Journal) begin.*")
MIN_ALIVE_FRAMES = 10      # 正常约 100fps，15 秒内不足 10 帧即视为没有帧活动
STARTUP_GRACE_SEC = 30.0   # 定位进程刚启动时日志未满一个窗口，不据此判假死


_FAIL_ROI_COORD_RE = re.compile(r"_c(-?\d+)x(-?\d+)_r(\d+)\b")
CAMERA_IMG_W = 1280
CAMERA_IMG_H = 800
BORDER_CLIPPED_DOMINANT_PCT = 85.0
INFRAME_FAIL_DEGRADED_PER_MIN = 15.0


def parse_qr_loc_journal_lines(lines, window_sec=15.0, img_w=CAMERA_IMG_W, img_h=CAMERA_IMG_H):
    """
    解析 agv-qr-localization journal 输出（v3.5 区分边缘半截残帧与完整入画真失败）：
      - 空白地面 100fps 正常搜索（Contour circle Fail. / DataReceivedCallback 活跃）
      - 进程真假死（高 CPU 或低 CPU 但 journal 完全静默无帧活动）
      - FailRoiDump 坐标解析（_c<cx>x<cy>_r<r>）：实测 95.0%~96.5% 的 FailRoiDump
        为二维码进出上下画面边缘（cy<r 或 cy>800-r）的正常半截残帧，v3.5 单列完整入画失败率
        inframe_fail_per_min，避免 0 漏码健康跑法被假退化误报
    """
    total = contour_fail = rx_cb = fail_dmtx = fail_preprocess = clear_cross = fail_roi = tcp_reconn = 0
    roi_parsed = roi_border = roi_inframe = 0
    for line in lines:
        s = line.strip()
        if not s or _JOURNALCTL_NOTICE.fullmatch(s):
            continue
        total += 1
        if "Contour circle Fail" in s:
            contour_fail += 1
        elif "DataReceivedCallback" in s:
            rx_cb += 1
        if "fail_dmtx" in s or "Find next region failed" in s or "Decode failed!" in s:
            fail_dmtx += 1
        if "fail_preprocess" in s:
            fail_preprocess += 1
        if "CLEAR_CROSS_MAX_COUNT" in s:
            clear_cross += 1
        if "FailRoiDump:" in s:
            fail_roi += 1
            m = _FAIL_ROI_COORD_RE.search(s)
            if m:
                roi_parsed += 1
                cx, cy, rad = int(m.group(1)), int(m.group(2)), int(m.group(3))
                if cy < rad or cy > (img_h - rad) or cx < rad or cx > (img_w - rad):
                    roi_border += 1
                else:
                    roi_inframe += 1
        if "New connection from:" in s:
            tcp_reconn += 1
    scale = 60.0 / max(float(window_sec), 1.0)
    border_pct = round(100.0 * roi_border / roi_parsed, 1) if roi_parsed > 0 else None
    inframe_per_min = round(roi_inframe * scale, 1) if roi_parsed > 0 else None
    return {
        "window_sec": float(window_sec),
        "total_lines": total,
        "contour_fail": contour_fail,
        "rx_cb": rx_cb,
        "fail_dmtx": fail_dmtx,
        "fail_preprocess": fail_preprocess,
        "clear_cross": clear_cross,
        "fail_roi_dump": fail_roi,
        "fail_roi_parsed": roi_parsed,
        "fail_roi_border_clipped": roi_border,
        "fail_roi_inframe": roi_inframe,
        "fail_roi_border_pct": border_pct,
        "inframe_fail_per_min": inframe_per_min,
        "tcp_reconn": tcp_reconn,
        "decode_fail_per_min": round((fail_dmtx + fail_preprocess) * scale, 1),
        "clear_cross_per_min": round(clear_cross * scale, 1),
        "fail_roi_per_min": round(fail_roi * scale, 1),
    }


def inspect_qr_loc_journal(window_sec=15.0):
    """查询最近 window_sec 秒 agv-qr-localization 的日志活跃度与解码失败率。"""
    try:
        r = subprocess.run(
            ["journalctl", "-u", "agv-qr-localization",
             "--since", "-%d sec" % max(1, int(round(window_sec))),
             "--no-pager", "-q", "-o", "cat"],
            capture_output=True, text=True, timeout=2.5,
        )
        if r.returncode != 0:
            return None
        return parse_qr_loc_journal_lines(r.stdout.splitlines(), window_sec=window_sec)
    except Exception:
        return None


def _read_proc_ticks(pid):
    """返回 (已用 CPU 时钟数, 启动时刻时钟数)。进程名可能含空格或括号，从最后一个右括号后切分。"""
    with open("/proc/%d/stat" % pid, encoding="utf-8", errors="replace") as f:
        fields = f.read().rpartition(")")[2].split()
    return int(fields[11]) + int(fields[12]), int(fields[19])


def sample_process(pids, interval=0.5):
    """
    实测最近 interval 秒的 CPU 占用，返回其中最忙进程的 (pid, cpu_pct, 已运行秒数)；读不到返回 None。
    不用 ps 的 pcpu：那是启动以来的平均值，跑了几天的进程卡死后数值几乎不变。
    """
    def snapshot():
        result = {}
        for pid in pids:
            try:
                result[pid] = _read_proc_ticks(pid)
            except (OSError, ValueError, IndexError):
                continue
        return result
    try:
        hz = os.sysconf("SC_CLK_TCK")
        before, t0 = snapshot(), time.monotonic()
        if not before:
            return None
        time.sleep(interval)
        after, elapsed = snapshot(), time.monotonic() - t0
        with open("/proc/uptime", encoding="ascii") as f:
            uptime = float(f.read().split()[0])
        usage = [(100.0 * (after[p][0] - before[p][0]) / hz / elapsed, p) for p in after
                 if p in before and after[p][1] == before[p][1]]
        if not usage or elapsed <= 0:
            return None
        cpu, pid = max(usage)
        return pid, round(cpu, 1), max(0.0, uptime - after[pid][1] / hz)
    except (AttributeError, OSError, ValueError, IndexError, ZeroDivisionError):
        return None


def check_qr_loc_health(br100_path=BR100_LOG, cpu_hang_pct=75.0, stale_sec=15.0,
                        vehicle_status=None, journal_stats=_AUTO_JOURNAL):
    """
    v3.1 定位健康诊断（彻底消除 停码外空白地板 100fps 找圆轮廓导致的 qr_loc_hang 误报）：
      - service != active -> suspected_hang=True (service_down)
      - 车停码外空白地板且 journal 显示 Contour circle Fail / DataReceivedCallback 仍在高频运行：
        state="off_code_floor_search", suspected_hang=False（非进程假死，无需断电！）
      - 高速运行出现高频 fail_dmtx / CLEAR_CROSS_MAX_COUNT：
        state="decode_degraded", decode_degraded=True（提前预警连续漏码风险！）
      - br100 停更，且 journal 里没有帧活动（v3.2：不论 CPU 高低，低 CPU 卡死或读头断连同样算）：
        state="suspected_hang", suspected_hang=True
      - 进程启动不足 30 秒且还没有帧活动：state="starting"
      - br100 停更但读不到 journal，且 CPU 不高：state="unverified"，不能当作正常
    """
    info = {
        "service": "unknown",
        "pid": None,
        "cpu_pct": None,
        "br100_age_s": None,
        "state": "ok",
        "suspected_hang": False,
        "decode_degraded": False,
        "journal": None,
        "note": "ok",
    }
    try:
        r = subprocess.run(
            ["systemctl", "is-active", "agv-qr-localization"],
            capture_output=True, text=True, timeout=3,
        )
        info["service"] = r.stdout.strip() or "inactive"
    except Exception:
        pass

    uptime_s = None
    try:
        r = subprocess.run(["pgrep", "-f", "qr_code_location"], capture_output=True, text=True, timeout=3)
        pids = [int(x) for x in r.stdout.split() if x.isdigit()]
        sample = sample_process(pids) if pids else None
        if sample:
            info["pid"], info["cpu_pct"], uptime_s = sample
        elif pids:
            info["pid"] = pids[0]
            pr = subprocess.run(
                ["ps", "-o", "pcpu=", "-p", str(pids[0])],
                capture_output=True, text=True, timeout=3,
            )
            val = pr.stdout.strip()
            if val:
                info["cpu_pct"] = float(val)
    except Exception:
        pass

    try:
        if os.path.exists(br100_path):
            age = max(0.0, time.time() - os.path.getmtime(br100_path))
            info["br100_age_s"] = round(age, 1)
    except OSError:
        pass

    if info["service"] != "active":
        info["state"] = "service_down"
        info["suspected_hang"] = True
        info["note"] = "定位服务非活跃(%s)" % info["service"]
        return info

    jstats = inspect_qr_loc_journal(15.0) if journal_stats is _AUTO_JOURNAL else journal_stats
    if isinstance(jstats, dict):
        info["journal"] = jstats

    cpu = info["cpu_pct"]
    age = info["br100_age_s"]
    pos_valid = bool(((vehicle_status or {}).get("position") or {}).get("valid") == 1) if isinstance(vehicle_status, dict) else None
    stopped_now = is_stopped(vehicle_status) if isinstance(vehicle_status, dict) else None
    stale = age is None or age >= stale_sec
    starting = uptime_s is not None and uptime_s < STARTUP_GRACE_SEC
    off_code_stopped = (stopped_now is True) and (pos_valid is False or (age is not None and age >= stale_sec))

    # 1. 有 journal 实时证据：优先区分“活着的空白地板 100fps 搜索”与“真死锁静默”
    if isinstance(jstats, dict):
        frames = sum(jstats.get(k, 0) for k in ("contour_fail", "rx_cb", "fail_dmtx", "fail_preprocess"))
        if frames >= MIN_ALIVE_FRAMES:
            border_dominant = (
                jstats.get("fail_roi_parsed", 0) >= 5
                and jstats.get("fail_roi_border_pct") is not None
                and jstats["fail_roi_border_pct"] >= BORDER_CLIPPED_DOMINANT_PCT
            )
            if border_dominant:
                degraded = (jstats.get("inframe_fail_per_min") or 0.0) >= INFRAME_FAIL_DEGRADED_PER_MIN
            else:
                degraded = (jstats.get("decode_fail_per_min", 0.0) >= 30.0
                            or jstats.get("clear_cross_per_min", 0.0) >= 20.0)
            if degraded:
                info["state"] = "decode_degraded"
                info["decode_degraded"] = True
                if border_dominant:
                    info["note"] = (
                        "读码退化预警(完整入画失败=%.0f/分, 原始fail=%.0f/分, 边缘残帧=%.1f%%，高风险连漏丢定位)"
                        % (jstats.get("inframe_fail_per_min", 0.0),
                           jstats.get("decode_fail_per_min", 0.0),
                           jstats.get("fail_roi_border_pct", 0.0))
                    )
                else:
                    info["note"] = (
                        "读码退化预警(fail=%.0f/分, CLEAR_CROSS=%.0f/分, FailRoiDump=%.0f/分，高风险连漏丢定位)"
                        % (jstats.get("decode_fail_per_min", 0.0),
                           jstats.get("clear_cross_per_min", 0.0),
                           jstats.get("fail_roi_per_min", 0.0))
                    )
                return info
            if off_code_stopped or (jstats.get("contour_fail", 0) >= 50 and (age is None or age >= stale_sec)):
                info["state"] = "off_code_floor_search"
                info["suspected_hang"] = False
                info["note"] = (
                    "车底无码(定位进程正以高频搜索空白地板: CPU=%s%%, contour_fail=%d/15s，非假死，无需断电)"
                    % (cpu, jstats.get("contour_fail", 0))
                )
                return info
        elif stale and starting:
            info["state"] = "starting"
            info["note"] = "定位进程刚启动 %.0f 秒，尚无帧活动，请稍后再查" % uptime_s
        elif stale:
            info["state"] = "suspected_hang"
            info["suspected_hang"] = True
            advice = ("建议整车断电复位" if cpu is not None and cpu >= cpu_hang_pct
                      else "CPU 不高，可能是进程卡住或读头断连，请人工检查读头连接与供电，必要时整车断电复位")
            info["note"] = "qr_code_location 疑似假死(CPU=%s%%, br100停更=%ss, 近15秒仅%d帧/%d行日志)，%s" % (
                cpu, age, frames, jstats.get("total_lines", 0), advice)
        return info

    # 2. 无 journal 时的保守兜底（保持与旧测试兼容）
    if stale and cpu is not None and cpu >= cpu_hang_pct:
        info["state"] = "suspected_hang"
        info["suspected_hang"] = True
        info["note"] = "qr_code_location 疑似假死(CPU=%.1f%%, br100停更=%ss)，重启服务多无效，建议整车断电复位" % (cpu, age)
    elif stale:
        info["state"] = "unverified"
        info["note"] = "br100停更=%ss，且读不到定位日志，无法确认定位进程是否正常，请人工核查" % age
    return info


def loc_health_label(loc):
    """给人看的一句话结论。只有 state 明确为 ok 才显示“正常”，未知状态一律按异常提示。"""
    state = loc.get("state")
    note = loc.get("note") or "状态未知"
    if state == "off_code_floor_search" and not loc.get("suspected_hang"):
        return "ℹ️ " + note
    if state == "ok" and not loc.get("suspected_hang") and not loc.get("decode_degraded"):
        return "正常"
    return "⚠️ " + note


def load_vda_nodes_and_edges(vda_path=ACTIVE_VDA_MAP, default_theta=math.pi / 2):
    """按整幅地图统一转换为 mm，避免毫米图近原点的单个节点被放大千倍。"""
    with io.open(vda_path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f, object_pairs_hook=_unique_fields)
    nodes_src = raw.get("nodes") if isinstance(raw, dict) else raw
    edges_src = raw.get("edges", []) if isinstance(raw, dict) else []
    if not isinstance(nodes_src, list) or not nodes_src or not isinstance(edges_src, list):
        raise ValueError("VDA 节点或边列表无效")
    nodes, seen = [], set()
    for n in nodes_src:
        if not isinstance(n, dict):
            raise ValueError("VDA 节点无效")
        nid = jtd_id(n.get("nodeId", n.get("id")))
        if nid in seen:
            raise ValueError("VDA 节点重复: %s" % nid)
        seen.add(nid)
        values = (n.get("x"), n.get("y"), n.get("theta", default_theta))
        try:
            x, y, theta = map(float, values)
            if any(isinstance(v, bool) for v in values) or not all(map(math.isfinite, (x, y, theta))):
                raise ValueError
        except (TypeError, ValueError, OverflowError):
            raise ValueError("VDA 节点 %s 位姿无效" % nid) from None
        nodes.append({"id": nid, "x_mm": x, "y_mm": y, "theta_rad": wrap_rad(theta)})
    if all(max(abs(n["x_mm"]), abs(n["y_mm"])) < 100.0 for n in nodes):
        for n in nodes:
            n["x_mm"] *= 1000.0
            n["y_mm"] *= 1000.0
    edges = []
    for e in edges_src:
        if not isinstance(e, dict):
            raise ValueError("VDA 边无效")
        u = jtd_id(e.get("startNodeId", e.get("StartNodeID")))
        v = jtd_id(e.get("endNodeId", e.get("EndNodeID")))
        if u not in seen or v not in seen or u == v:
            raise ValueError("VDA 边引用未知或相同节点")
        edges.append((u, v))
    return nodes, edges


def load_jtd_nodes_and_edges(jtd_path):
    with io.open(jtd_path, "r", encoding="utf-8-sig") as f:
        return parse_jtd(json.load(f))


def jtd_id(value):
    if type(value) not in (str, int) or not str(value).strip():
        raise ValueError("JTD 节点标识缺失或无效")
    key = str(value).strip()
    return str(int(key)) if key.isdecimal() else key


def parse_jtd(raw):
    """审计、推送与标定使用同一份节点/边校验，拒绝歧义，保留非节点元数据。"""
    if not isinstance(raw, list) or any(not isinstance(o, dict) for o in raw):
        raise ValueError("JTD 应为对象数组")
    ids, nodes = {}, {}
    for o in raw:
        if not any(k in o for k in ("RefRad", "LocationX", "LocationY")):
            continue
        jid, tag = jtd_id(o.get("Id")), jtd_id(o.get("IdN"))
        if jid in ids or tag in nodes:
            raise ValueError("JTD 重复 Id=%s 或 IdN=%s" % (jid, tag))
        n = {"id": tag, "jtd_id": jid}
        for k, dest in (("LocationX", "x_mm"), ("LocationY", "y_mm"), ("RefRad", "theta_rad")):
            try:
                v = float(o[k])
                if isinstance(o[k], bool) or not math.isfinite(v):
                    raise ValueError
            except (KeyError, TypeError, ValueError, OverflowError):
                raise ValueError("码 %s 的 %s 缺失或无效" % (tag, k)) from None
            n[dest] = v
        ids[jid], nodes[tag] = tag, n
    if not nodes:
        raise ValueError("JTD 没有二维码节点")
    edges = []
    for o in raw:
        if "StartNodeID" in o or "EndNodeID" in o:
            u, v = (ids.get(jtd_id(o.get(k))) for k in ("StartNodeID", "EndNodeID"))
            if not u or not v or u == v:
                raise ValueError("JTD 边引用未知或相同节点")
            edges.append((u, v))
    return list(nodes.values()), edges


def nearby_edges(nodes, radius=1500.0):
    """用相对邻域补充几何邻接。网格分桶限制搜索范围，排除跨过中间码的捷径。"""
    cells, distances = {}, {}
    for n in nodes:
        u, x, y = n["id"], n["x_mm"], n["y_mm"]
        ix, iy = math.floor(x / radius), math.floor(y / radius)
        distances[u] = {}
        for i in (ix - 1, ix, ix + 1):
            for j in (iy - 1, iy, iy + 1):
                for v, vx, vy in cells.get((i, j), ()):
                    d = math.hypot(x - vx, y - vy)
                    if 150 <= d <= radius:
                        distances[u][v] = distances[v][u] = d
        cells.setdefault((ix, iy), []).append((u, x, y))
    for u, nbrs in distances.items():
        for v, d in nbrs.items():
            if u < v and not any(d2 < d and distances[v].get(w, math.inf) < d for w, d2 in nbrs.items()):
                yield u, v


def infer_map_topology(nodes, edges=None, max_neighbor_mm=1500.0):
    """沿连边追踪直廊（含斜廊）。端点、转弯、岔道分段，缺边时不跨断点拼接。"""
    xy = {n["id"]: (n["x_mm"], n["y_mm"]) for n in nodes}
    if len(xy) != len(nodes):
        raise ValueError("重复节点 id")
    adj = {t: set() for t in xy}
    for u, v in edges or nearby_edges(nodes, max_neighbor_mm):
        if u in adj and v in adj and u != v:
            adj[u].add(v)
            adj[v].add(u)

    # 两侧连线接近反向共线，才认定为直行内部码。允许带侧向支路的
    # 直通节点（如梯子图的横/纵干道节点），但四岔及多向交叉不猜方向。
    offsets, through = {}, {}
    for t, nbrs in adj.items():
        if len(nbrs) < 2:
            continue
        x, y = xy[t]
        candidates = []
        for u, v in itertools.combinations(nbrs, 2):
            a, b = xy[u][0] - x, xy[u][1] - y
            c, d = xy[v][0] - x, xy[v][1] - y
            dot = a * c + b * d
            if dot < 0 and abs(a * d - b * c) <= -dot * math.tan(math.radians(5)):
                candidates.append((u, v, abs(a * d - b * c) / math.hypot(a - c, b - d)))
        if len(candidates) == 1:
            u, v, offset = candidates[0]
            through[t] = (u, v)
            offsets[t] = offset
    straight = set(offsets)
    corners = set(xy) - straight
    turn_neighbors = {v for u in corners if len(adj[u]) >= 2 for v in adj[u]}
    corridors, visited = [], set()
    for start in sorted(corners, key=xy.get):
        for nxt in sorted(adj[start], key=xy.get):
            prev, chain = start, []
            while nxt in straight and nxt not in visited:
                pair = through[nxt]
                if prev == pair[0]:
                    forward = pair[1]
                elif prev == pair[1]:
                    forward = pair[0]
                else:
                    break  # 从侧向支路到达，不能把该节点当作这条走廊的直行延续
                visited.add(nxt)
                chain.append(nxt)
                prev, nxt = nxt, forward
            if len(chain) >= 2:
                corridors.append(chain)
    return {
        "corner_tags": {int(t) for t in corners if t.isdecimal()},
        "corner_ids": corners,
        "straight_ids": straight,
        "turn_neighbors": turn_neighbors,
        "corridors": corridors,
        "neighbors": adj,
        "offsets_mm": offsets,
    }


def _in_box(x_mm, y_mm, box):
    left, right, bottom, top = (box[k] for k in ("x_min", "x_max", "y_min", "y_max"))
    if not all(map(finite_number, (left, right, bottom, top, x_mm, y_mm))) or left > right or bottom > top:
        raise ValueError("围栏坐标无效")
    return left <= x_mm <= right and bottom <= y_mm <= top


def compute_dynamic_geofence(nodes, safety_cfg):
    """只用非禁区节点推算动态围栏，无法推算时禁止退回静态框。"""
    bounds = safety_cfg["arena_bounds_mm"]
    if not isinstance(bounds, dict) or bounds.get("enabled") is not True:
        return None
    if bounds.get("mode", "static") == "static":
        return bounds
    margin = bounds.get("margin_mm")
    if bounds["mode"] != "auto_from_vda_map" or not nodes or not finite_number(margin) or margin < 0:
        return None
    excludes = safety_cfg["exclude_zones_mm"]
    valid = [(n["x_mm"], n["y_mm"]) for n in nodes
             if not any(_in_box(n["x_mm"], n["y_mm"], z) for z in excludes)]
    if not valid:
        return None
    xs, ys = zip(*valid)
    return {"enabled": True, "mode": bounds["mode"],
            "x_min": min(xs) - margin, "x_max": max(xs) + margin,
            "y_min": min(ys) - margin, "y_max": max(ys) + margin}


def check_geofence(x_mm, y_mm, safety_cfg, nodes=None):
    """先校验禁区，再校验围栏。未知状态一律拒绝。"""
    try:
        excludes = safety_cfg["exclude_zones_mm"]
        if not isinstance(excludes, list) or not excludes:
            return False, "禁区配置缺失"
        for z in excludes:
            if _in_box(x_mm, y_mm, z):
                return False, "位姿 (%.0f, %.0f) 处于禁区 [%s] 内" % (x_mm, y_mm, z.get("name", "unnamed"))
        bounds = compute_dynamic_geofence(nodes, safety_cfg)
        if not bounds:
            return False, "无法确定有效电子围栏"
        if not _in_box(x_mm, y_mm, bounds):
            return False, "位姿 (%.0f, %.0f) 超出电子围栏" % (x_mm, y_mm)
    except (KeyError, TypeError, ValueError, OverflowError):
        return False, "位姿、禁区或围栏数据无效"
    return True, "ok"


def tag_frame_to_world_dxy(bx, by, ref_rad=math.pi / 2.0):
    """
    AGV-QR-Guard 相机读码 (bx, by) 转世界坐标位移 (dx, dy) = (pos_x - tag_x, pos_y - tag_y)。
    经 66,340 帧实车数据 100% 证实：
      (bx, by) 位于地面二维码自身坐标系中，与车头朝向 0°/180° 无关！
      对标准走廊码 RefRad = +90° (pi/2): dx = -by, dy = +bx。
    """
    c = math.cos(ref_rad)
    s = math.sin(ref_rad)
    dx = bx * c - by * s
    dy = bx * s + by * c
    return dx, dy


@contextmanager
def exclusive_lock(path):
    """车端非阻塞单例锁，进程退出即释放；保留文件以免发生 inode 竞态。"""
    try:
        import fcntl
    except ImportError:
        raise OSError("实车操作需要 Linux 文件锁")
    with open(path, "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def write_json_atomic(path, data):
    """同目录临时文件替换，失败保留上一次完整状态。"""
    tmp = NamedTemporaryFile(dir=os.path.dirname(path) or ".", mode="w", encoding="utf-8", delete=False)
    try:
        with tmp:
            json.dump(data, tmp, ensure_ascii=False, allow_nan=False)
        os.replace(tmp.name, path)
    except BaseException:
        os.unlink(tmp.name)
        raise


DEFAULT_POLICY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_push_policy.json")


def load_rd_closed_config(policy_path=None):
    """读取 v3.4 研发封闭空旷场模式配置；缺失或 enabled!=True 时返回严格模式默认禁用态（fail-closed）。"""
    disabled = {
        "enabled": False,
        "auto_approve_ai_gate": False,
        "allow_task_control": False,
        "allow_segmented_speed": False,
        "allow_reset_tags_to_baseline": False,
        "max_single_push_tags": 3,
        "max_consecutive_same_sign_tags": 2,
        "min_consecutive_same_sign_deg": 1.0,
        "max_window3_sum_deg": 2.5,
        "camera_window_ratio": (0.5, 2.0),
        "camera_step_ratio": 0.25,
        "camera_strobe_window": 300.0,
        "camera_strobe_step": 100.0,
        "quick_min_passes": 200,
        "journal_warn_only": False,
        "trip_gap_sec": 5.0,
        "route_segments": [],
    }
    path = DEFAULT_POLICY_FILE if policy_path is None else policy_path
    try:
        with open(path, "r", encoding="utf-8-sig") as f:
            raw = json.load(f)
    except (OSError, ValueError, TypeError):
        return disabled
    cfg = raw.get("rd_closed_mode") if isinstance(raw, dict) else None
    if not isinstance(cfg, dict) or cfg.get("enabled") is not True:
        return disabled

    def _num(key, default, lo, hi):
        v = cfg.get(key, default)
        if not finite_number(v) or not (lo <= float(v) <= hi):
            raise ValueError("rd_closed_mode.%s 超出安全范围 [%s, %s]" % (key, lo, hi))
        return float(v)

    def _int(key, default, lo, hi):
        v = cfg.get(key, default)
        if type(v) is not int or not (lo <= v <= hi):
            raise ValueError("rd_closed_mode.%s 必须为 [%d, %d] 内整数" % (key, lo, hi))
        return v

    win = cfg.get("camera_window_ratio", [0.2, 4.0])
    if (not isinstance(win, list) or len(win) != 2
            or not all(finite_number(x) for x in win)
            or not (0.1 <= float(win[0]) <= 1.0 <= float(win[1]) <= 6.0)):
        raise ValueError("rd_closed_mode.camera_window_ratio 无效")

    raw_segs = cfg.get("route_segments", [])
    if not isinstance(raw_segs, list):
        raise ValueError("rd_closed_mode.route_segments 必须是列表")
    segments = []
    for seg in raw_segs:
        if not isinstance(seg, dict):
            raise ValueError("route_segments 含无效项")
        name = str(seg.get("name") or "").strip()
        tags = seg.get("tags")
        spacing = seg.get("spacing_mm", 800.0)
        excl = seg.get("exclude_lat_tags", [])
        if (not name or not isinstance(tags, list) or len(tags) < 2
                or not finite_number(spacing) or not (200.0 <= float(spacing) <= 5000.0)
                or not isinstance(excl, list)):
            raise ValueError("route_segments[%s] 配置无效" % name)
        norm_tags = [jtd_id(x) for x in tags]
        if len(set(norm_tags)) != len(norm_tags):
            raise ValueError("route_segments[%s] 含重复码" % name)
        segments.append({
            "name": name,
            "tags": norm_tags,
            "spacing_mm": float(spacing),
            "exclude_lat_tags": {jtd_id(x) for x in excl},
        })

    return {
        "enabled": True,
        "site_note": str(cfg.get("site_note") or "研发封闭测试场"),
        "auto_approve_ai_gate": bool(cfg.get("auto_approve_ai_gate", False)),
        "allow_task_control": bool(cfg.get("allow_task_control", False)),
        "allow_segmented_speed": bool(cfg.get("allow_segmented_speed", False)),
        "allow_reset_tags_to_baseline": bool(cfg.get("allow_reset_tags_to_baseline", False)),
        "max_single_push_tags": _int("max_single_push_tags", 8, 1, 12),
        "max_consecutive_same_sign_tags": _int("max_consecutive_same_sign_tags", 2, 1, 4),
        "min_consecutive_same_sign_deg": _num("min_consecutive_same_sign_deg", 1.0, 0.3, 1.5),
        "max_window3_sum_deg": _num("max_window3_sum_deg", 2.5, 1.0, 4.0),
        "camera_window_ratio": (float(win[0]), float(win[1])),
        "camera_step_ratio": _num("camera_step_ratio", 1.0, 0.1, 2.0),
        "camera_strobe_window": _num("camera_strobe_window", 1000.0, 100.0, 2000.0),
        "camera_strobe_step": _num("camera_strobe_step", 400.0, 50.0, 1000.0),
        "quick_min_passes": _int("quick_min_passes", 60, 20, 400),
        "journal_warn_only": bool(cfg.get("journal_warn_only", True)),
        "trip_gap_sec": _num("trip_gap_sec", 12.0, 5.0, 30.0),
        "route_segments": segments,
    }
