#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[7/8] AGV-QR-Guard 读头亮度/曝光受控调整工具（v3.0 受控扩展）

用途：查看读头 runtime 参数、保存基线、在车辆安全待命时单步修改读头参数、按基线恢复。
安全门禁：mode 7、真实速度停稳、订单已知为空、位置有效、最近在码、定位未假死、本车无运行中定时任务。
所有实际写入必须显式传 --apply；修改前必须有已保存的 camera_baseline.json。

v3.2：
  - set 只能在基线附近小步调整，写入后必须仍能稳定读到同一个码，否则自动改回原值；
  - restore 只要求停稳、空订单、本车任务已暂停：参数调坏到读不了码时也必须能恢复；
  - baseline 不接受由本工具刚写入的试验值，避免把试验参数存成“基线”。
"""

import argparse
import json
import math
import os
import shutil
import sys
import time
from contextlib import contextmanager
from datetime import datetime

from agv_common import (
    OUT_DIR, SCHED_URL, active_order_info, check_qr_loc_health, exclusive_lock,
    fetch_status, http_req, is_stopped, load_rd_closed_config, load_task_scope,
    own_running_tasks, parse_scheduled_tasks, read_recent_barcode, write_json_atomic,
)

RUNTIME_URL = os.environ.get("AGV_CAMERA_RUNTIME_URL", "http://127.0.0.1/api/camera/runtime")
BASELINE_FILE = os.path.join(OUT_DIR, "camera_baseline.json")
HISTORY_FILE = os.path.join(OUT_DIR, "camera_history.jsonl")
TUNE_KEYS = ("gain", "brightness", "strobe_shift", "exposure_time")
# 设备接口能接受的范围，只用来判断读数是否合法；允许写入的范围见下方 tune_window。
LIMITS = {
    "gain": (16, 248),
    "brightness": (0, 1000),
    "strobe_shift": (-2325, 2325),
    "exposure_time": (1, 1000),
}

# 相对基线的允许窗口与单步上限。没有厂家安全范围，这里取保守值；要放宽先做读码率专项验证。
WINDOW_RATIO = (0.5, 2.0)
STEP_RATIO = 0.25
MIN_STEP = 10.0
STROBE_WINDOW = 300.0      # 频闪偏移的基线可能是 0，不能按比例，改用绝对值
STROBE_STEP = 100.0
VERIFY_SEC = 4.0           # 写入后观察读码的时长
VERIFY_MIN_FRAMES = 5      # 这段时间内至少要有的不同读码帧


def tune_window(key, base, policy_path=None):
    """返回 (下限, 上限, 单步上限)。v3.4 研发封闭场模式放宽探索窗口，仍严守硬件 LIMITS 与回读自动回滚。"""
    lo, hi = LIMITS[key]
    rd = load_rd_closed_config(policy_path)
    if rd["enabled"]:
        win_lo, win_hi = rd["camera_window_ratio"]
        step_ratio = rd["camera_step_ratio"]
        strobe_win = rd["camera_strobe_window"]
        strobe_step = rd["camera_strobe_step"]
    else:
        win_lo, win_hi = WINDOW_RATIO
        step_ratio = STEP_RATIO
        strobe_win = STROBE_WINDOW
        strobe_step = STROBE_STEP
    if key == "strobe_shift":
        return max(lo, base - strobe_win), min(hi, base + strobe_win), strobe_step
    return max(lo, base * win_lo), min(hi, base * win_hi), max(MIN_STEP, base * step_ratio)


def check_tune(baseline, current, target, policy_path=None):
    """只检查真正要改的参数。"""
    for key in TUNE_KEYS:
        if target[key] == current[key]:
            continue
        lo, hi, step = tune_window(key, baseline[key], policy_path=policy_path)
        if not lo <= target[key] <= hi:
            raise ValueError("%s=%g 超出基线 %g 附近的允许范围 %g..%g" % (key, target[key], baseline[key], lo, hi))
        if abs(target[key] - current[key]) > step + 1e-9:
            raise ValueError("%s 单次最多调 %g（当前 %g，目标 %g），请分步调整并逐步确认读码"
                             % (key, step, current[key], target[key]))


def _valid_value(key, value):
    lo, hi = LIMITS[key]
    if key == "gain":
        return type(value) is int and lo <= value <= hi
    return type(value) in (int, float) and math.isfinite(value) and lo <= value <= hi


def runtime_values(cfg):
    if not isinstance(cfg, dict):
        raise RuntimeError("相机 runtime 响应不是 JSON 对象")
    values = {k: cfg.get(k) for k in TUNE_KEYS}
    bad = [k for k, v in values.items() if not _valid_value(k, v)]
    if bad:
        raise RuntimeError("相机当前参数缺失或超出范围: %s" % ", ".join(bad))
    return values


def get_runtime():
    code, body = http_req("GET", RUNTIME_URL, timeout=5.0)
    if code != 200:
        raise RuntimeError("读取相机参数失败: HTTP %s %s" % (code, body[:160]))
    try:
        cfg = json.loads(body)
    except (ValueError, TypeError, RecursionError) as exc:
        raise RuntimeError("相机参数响应不是合法 JSON: %s" % exc) from exc
    if not isinstance(cfg, dict):
        raise RuntimeError("相机 runtime 响应不是 JSON 对象")
    return cfg


@contextmanager
def camera_write_lock():
    """与重启、脱困、换图、安装互斥。"""
    try:
        with exclusive_lock("/run/agv-qr-recover.lock"), exclusive_lock("/run/agv-qr-restart.lock"):
            yield
    except BlockingIOError as exc:
        raise RuntimeError("安装、脱困、重启或换图正在运行，请稍后再试") from exc


def idle_gate():
    """任何相机写入的最低要求：停稳、订单为空、本车没有运行中的定时任务。"""
    st = fetch_status()
    if st is None:
        raise RuntimeError("无法读取车端实时状态")
    if not is_stopped(st):
        raise RuntimeError("车辆未停稳，拒绝调整读头参数")
    order = active_order_info(st)
    if not order["known"] or order["has_active"]:
        raise RuntimeError("订单未确认清空，拒绝调整读头参数")
    code, body = http_req("GET", SCHED_URL + "/page?MaxResultCount=20", timeout=8.0)
    tasks = parse_scheduled_tasks(body) if code == 200 else None
    if tasks is None:
        raise RuntimeError("无法确认完整定时任务列表")
    if own_running_tasks(tasks, load_task_scope()):
        raise RuntimeError("本车仍有运行中的定时任务，先暂停并等待停稳")
    return st


def safe_gate():
    """返回当前在码的码号；不满足调参安全条件时抛 RuntimeError。"""
    st = idle_gate()
    if st.get("operation_mode") != 7:
        raise RuntimeError("仅允许在自动模式 7 下调整读头参数")
    if st.get("emergency_stop_word") != 0 or st.get("quick_stop_word") != 0:
        raise RuntimeError("存在急停/快停状态，拒绝调整读头参数")
    pos = st.get("position")
    if not isinstance(pos, dict) or pos.get("valid") != 1:
        raise RuntimeError("位置无效，拒绝调整读头参数")
    bc = read_recent_barcode(seconds=3.0)
    if bc is None:
        raise RuntimeError("最近 3 秒未读到二维码，请把车停在码上")
    loc = check_qr_loc_health()
    if loc.get("suspected_hang"):
        raise RuntimeError("定位健康检查未通过: %s" % loc.get("note"))
    return bc["tag"]


def verify_reading(tag, since_ts):
    """写入参数后确认仍能稳定读到同一个码：只认写入之后的新帧，且观察结束时仍在读。"""
    seen = set()
    end = time.monotonic() + VERIFY_SEC
    while time.monotonic() < end:
        time.sleep(0.1)
        bc = read_recent_barcode(seconds=1.0)
        if bc and bc["ts"] > since_ts:
            if bc["tag"] != tag:
                raise RuntimeError("写入后读到的码由 %s 变为 %s" % (tag, bc["tag"]))
            seen.add(bc["ts"])
    last = read_recent_barcode(seconds=1.0)
    if len(seen) < VERIFY_MIN_FRAMES or not last or last["tag"] != tag or last["ts"] <= since_ts:
        raise RuntimeError("写入后读码不稳定（%.0f 秒内仅 %d 帧）" % (VERIFY_SEC, len(seen)))


def build_payload(cfg, values):
    return {
        "gain": values["gain"],
        "brightness": values["brightness"],
        "strobe_shift": values["strobe_shift"],
        "exposure_time": values["exposure_time"],
        "video_udp_host2": cfg.get("video_udp_host2", ""),
        "video_udp_port2": int(cfg.get("video_udp_port2") or 8889),
        "decode_mode": cfg.get("decode_mode", "single"),
    }


def apply_values(values):
    cfg = get_runtime()
    payload = build_payload(cfg, values)
    code, body = http_req("POST", RUNTIME_URL, payload, timeout=6.0)
    if not 200 <= code < 300:
        raise RuntimeError("写入相机参数失败: HTTP %s %s" % (code, body[:160]))
    now = runtime_values(get_runtime())
    mismatch = [k for k in TUNE_KEYS if now[k] != values[k]]
    if mismatch:
        raise RuntimeError("相机参数回读不一致: %s" % ", ".join(mismatch))
    return cfg, payload


def append_history(record):
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(HISTORY_FILE, "a", encoding="utf-8") as f:
        f.write(json.dumps(record, ensure_ascii=False) + "\n")
        f.flush()
        os.fsync(f.fileno())


def load_baseline():
    with open(BASELINE_FILE, "r", encoding="utf-8") as f:
        data = json.load(f)
    values = data.get("values") if isinstance(data, dict) else None
    if not isinstance(values, dict):
        raise RuntimeError("相机基线文件无效: %s" % BASELINE_FILE)
    values = {k: values.get(k) for k in TUNE_KEYS}
    bad = [k for k, v in values.items() if not _valid_value(k, v)]
    if bad:
        raise RuntimeError("相机基线参数缺失或超出范围: %s" % ", ".join(bad))
    return values


def cmd_show(_args):
    cfg = get_runtime()
    print(json.dumps(cfg, ensure_ascii=False, indent=2, sort_keys=True))
    if os.path.isfile(BASELINE_FILE):
        print("基线文件: %s" % BASELINE_FILE)
        print(json.dumps(load_baseline(), ensure_ascii=False, indent=2, sort_keys=True))
    else:
        print("尚未保存基线文件: %s" % BASELINE_FILE)
    return 0


def last_trial_values():
    """历史里最近一次由本工具写入的试验值；最后一次是恢复基线则返回 None。"""
    last = None
    try:
        with open(HISTORY_FILE, encoding="utf-8") as f:
            for line in f:
                if line.strip():
                    last = json.loads(line)
    except FileNotFoundError:
        return None
    if not isinstance(last, dict):
        raise RuntimeError("相机历史记录损坏: %s" % HISTORY_FILE)
    return last.get("after") if last.get("action") == "set" else None


def cmd_baseline(args):
    if os.path.exists(BASELINE_FILE) and not args.force:
        raise RuntimeError("基线已存在；确认要覆盖请加 --force: %s" % BASELINE_FILE)
    safe_gate()
    cfg = get_runtime()
    values = runtime_values(cfg)
    if not args.force and last_trial_values() == values:
        raise RuntimeError("当前参数是本工具写入的试验值，不能直接当基线；确认已验证合格再由人工加 --force")
    if os.path.exists(BASELINE_FILE):
        shutil.copy2(BASELINE_FILE, BASELINE_FILE + datetime.now().strftime(".%Y%m%d-%H%M%S.bak"))
    data = {"created_at": datetime.now().isoformat(timespec="seconds"),
            "values": values, "runtime": cfg}
    write_json_atomic(BASELINE_FILE, data)
    print("已保存相机基线: %s" % BASELINE_FILE)
    print(json.dumps(values, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


def _changed_values(args, current):
    updates = {}
    for key, attr in (("gain", "gain"), ("brightness", "brightness"),
                      ("strobe_shift", "strobe_shift"), ("exposure_time", "exposure")):
        value = getattr(args, attr, None)
        if value is not None:
            if not _valid_value(key, value):
                lo, hi = LIMITS[key]
                raise ValueError("%s 必须在 %s..%s" % (key, lo, hi))
            updates[key] = value
    if not updates:
        raise ValueError("至少指定 gain/brightness/strobe-shift/exposure 之一")
    target = dict(current)
    target.update(updates)
    return updates, target


def _apply_with_rollback(old, target, action, tag):
    """写入并确认仍能读码；任何失败（含 Ctrl-C）都改回原值。"""
    try:
        _cfg, payload = apply_values(target)
        verify_reading(tag, time.time())
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as exc:
        # 写入可能已部分生效；尝试恢复旧值，再报告失败。
        restore_error = None
        try:
            apply_values(old)
        except (OSError, ValueError, RuntimeError) as rollback_exc:
            restore_error = rollback_exc
        msg = "%s 失败: %s" % (action, str(exc) or "被中断")
        if restore_error is not None:
            msg += "；恢复旧值也失败: %s。请勿运行车辆，并执行 restore --apply" % restore_error
        else:
            msg += "；已改回原值"
        raise RuntimeError(msg) from exc
    return payload


def cmd_set(args):
    if args.apply:
        with camera_write_lock():
            return _set(args)
    return _set(args)


def _set(args):
    if not os.path.isfile(BASELINE_FILE):
        raise RuntimeError("没有相机基线文件；先运行 qr_camera.py baseline")
    baseline = load_baseline()
    tag = safe_gate()
    current = runtime_values(get_runtime())
    _updates, target = _changed_values(args, current)
    check_tune(baseline, current, target)
    print("当前: %s" % json.dumps(current, ensure_ascii=False, sort_keys=True))
    print("目标: %s" % json.dumps(target, ensure_ascii=False, sort_keys=True))
    if not args.apply:
        print("[DRY-RUN] 未写入；确认后加 --apply")
        return 0
    if target == current:
        print("目标与当前一致，无需写入")
        return 0
    payload = _apply_with_rollback(current, target, "写入相机参数", tag)
    append_history({"ts": datetime.now().isoformat(timespec="seconds"),
                    "action": "set", "before": current, "after": target,
                    "payload": payload})
    print("✅ 已写入，参数回读一致，且仍能稳定读到码 %s。静止能读不代表行驶中读码率合格" % tag)
    return 0


def cmd_restore(args):
    if args.apply:
        with camera_write_lock():
            return _restore(args)
    return _restore(args)


def _restore(args):
    if not os.path.isfile(BASELINE_FILE):
        raise RuntimeError("没有相机基线文件: %s" % BASELINE_FILE)
    baseline = load_baseline()
    idle_gate()  # 不要求在码或定位有效：参数调坏后正是读不到码的时候
    cfg = get_runtime()
    current = {k: cfg.get(k) for k in TUNE_KEYS}  # 当前值超限也要能恢复
    print("当前: %s" % json.dumps(current, ensure_ascii=False, sort_keys=True))
    print("基线: %s" % json.dumps(baseline, ensure_ascii=False, sort_keys=True))
    if not args.apply:
        print("[DRY-RUN] 未恢复；确认后加 --apply")
        return 0
    if current == baseline:
        print("当前已是基线，无需恢复")
        return 0
    _cfg, payload = apply_values(baseline)  # 失败就报错重试，不再改回出问题的值
    append_history({"ts": datetime.now().isoformat(timespec="seconds"),
                    "action": "restore", "before": current, "after": baseline,
                    "payload": payload})
    print("✅ 已恢复并回读校验相机基线")
    if read_recent_barcode(seconds=3.0) is None:
        print("⚠️ 目前没有读到码。若车停在码上，请检查读头后再运行")
    return 0


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 读头亮度/曝光受控调整 (v3.0 扩展)", allow_abbrev=False)
    sub = ap.add_subparsers(dest="cmd")
    p_show = sub.add_parser("show", help="只读查看相机 runtime 参数和已存基线")
    p_base = sub.add_parser("baseline", help="把当前相机参数保存为基线")
    p_base.add_argument("--force", action="store_true", help="人工确认后覆盖已有基线，或把已验证的试验值定为基线（旧基线自动备份）")
    p_set = sub.add_parser("set", help="修改相机参数；不加 --apply 只预览")
    p_set.add_argument("--gain", type=int)
    p_set.add_argument("--brightness", type=float)
    p_set.add_argument("--strobe-shift", type=float)
    p_set.add_argument("--exposure", type=float)
    p_set.add_argument("--apply", action="store_true", help="实际写入并回读校验")
    p_restore = sub.add_parser("restore", help="按基线恢复；不加 --apply 只预览")
    p_restore.add_argument("--apply", action="store_true", help="实际恢复并回读校验")
    args = ap.parse_args()
    try:
        if args.cmd == "show":
            return cmd_show(args)
        if args.cmd == "baseline":
            return cmd_baseline(args)
        if args.cmd == "set":
            return cmd_set(args)
        if args.cmd == "restore":
            return cmd_restore(args)
        ap.print_help()
        return 1
    except (OSError, ValueError, RuntimeError, TypeError, RecursionError) as exc:
        print("❌ 相机操作中止: %s" % exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
