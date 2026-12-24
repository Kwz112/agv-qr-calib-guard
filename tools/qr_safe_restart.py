#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[2/6] AGV-QR-Guard 硬门禁安全重启工具 (v3.0)

彻底修复 暴露的 3 个问题：
  1. 默认重启后【不自动恢复】定时任务（彻底杜绝“只想重启却直接开跑”逼 AI 裸调 systemctl）；
     如需恢复，必须显式传 --resume（兼容保留 --no-resume）。
  2. 硬性校验真实速度 speed_measured 连续 3 次停稳且活跃订单 vda_path 为空。
  3. 硬性校验最近 3 秒确实读到有效二维码，检测到 qr_code_location 假死时拒绝重启。

  4. v3.2：只暂停/恢复本车的定时任务（归属由人工写在 vehicle_tasks.json）；归属不明时拒绝，不影响其他车。

用法：
  python3 qr_safe_restart.py --dry-run          # 只读预检，不暂停任务、不重启
  python3 qr_safe_restart.py                    # 安全重启，重启后保持任务暂停（最安全默认）
  python3 qr_safe_restart.py --resume           # 安全重启，校验 valid=1 后自动恢复原定时任务
  python3 qr_safe_restart.py --no-resume        # 同默认（不恢复任务）
"""

import argparse
import math
import os
import subprocess
import sys
import time
from datetime import datetime

from agv_common import (
    OUT_DIR,
    SCHED_URL,
    active_order_info,
    append_log,
    check_qr_loc_health,
    exclusive_lock,
    fetch_status,
    finite_number,
    http_req,
    is_stopped,
    load_task_scope,
    own_running_tasks,
    parse_scheduled_tasks,
    read_recent_barcode,
)

LOG_PATH = os.path.join(OUT_DIR, "safe_restart.log")


def log(msg):
    line = "[%s] %s" % (datetime.now().strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    try:
        append_log(LOG_PATH, line)
    except OSError:
        pass


def scheduled_tasks():
    st, body = http_req("GET", SCHED_URL + "/page?MaxResultCount=20", timeout=8.0)
    return parse_scheduled_tasks(body) if st == 200 else None


def own_running(tasks):
    """本车运行中的任务；归属不明或配置损坏时返回 None，调用方必须拒绝重启。"""
    try:
        return own_running_tasks(tasks, load_task_scope())
    except (OSError, ValueError) as exc:
        log("无法确定要暂停哪些任务: %s" % exc)
        return None


def set_task(task, action):
    code, _ = http_req("PUT", "%s/%s/%s" % (SCHED_URL, action, task["id"]), timeout=8.0)
    log("定时任务 %s %s -> HTTP %d" % (task["id"], action, code))
    return 200 <= code < 300


def check_preflight(st, bc_hit):
    """纯函数校验，方便单元测试与实车共用。返回 (ok, reasons)。"""
    reasons = []
    if not st:
        return False, ["无法读取车端实时状态"]
    if not is_stopped(st):
        reasons.append("车辆未停稳（speed_measured 非零或 moving=True）")
    order = active_order_info(st)
    if not order["known"]:
        reasons.append("车端订单状态不完整")
    elif order["has_active"]:
        reasons.append("车端仍有未完成订单 (order_id=%s, remaining=%d)" % (
            order["order_id"], order["remaining_nodes"]))
    if not (isinstance(bc_hit, dict) and type(bc_hit.get("tag")) is int and bc_hit["tag"] > 0
            and finite_number(bc_hit.get("age_s")) and 0 <= bc_hit["age_s"] <= 3):
        reasons.append("最近 3 秒无有效二维码读码（不在码上）")
    return len(reasons) == 0, reasons


def loc_health_blocks_restart(loc):
    """定位健康门禁：suspected_hang 或 state 为 unverified/starting 均拒绝重启。

    旧测试/旧调用只提供 suspected_hang 而没有 state 时，按旧语义只判断 suspected_hang，
    不因缺少 state 误拒。
    """
    if not isinstance(loc, dict):
        return True
    return bool(loc.get("suspected_hang")) or loc.get("state") in ("unverified", "starting")


def loc_block_reason(loc):
    """给出定位健康未通过的清晰原因。"""
    if not isinstance(loc, dict):
        return "定位健康信息缺失"
    if loc.get("suspected_hang"):
        return loc.get("note") or "qr_code_location 疑似假死"
    state = loc.get("state")
    if state in ("unverified", "starting"):
        return "定位健康状态=%s（%s），未确认正常，拒绝重启" % (state, loc.get("note") or "无法确认")
    return ""


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 硬门禁安全重启 (v3.0)", allow_abbrev=False)
    ap.add_argument("--dry-run", action="store_true", help="仅检查不重启")
    ap.add_argument("--resume", action="store_true", help="重启且 valid=1 后自动恢复原先运行中的定时任务（默认不自动恢复）")
    ap.add_argument("--no-resume", action="store_true", help="明确不恢复定时任务（v3.0 已是默认行为）")
    ap.add_argument("--stop-timeout", type=float, default=180.0, help="等待停稳与订单清空的最长时间（秒）")
    ap.add_argument("--on-code-timeout", type=float, default=20.0, help="确认读码的最长时间（秒）")
    args = ap.parse_args()

    if not all(math.isfinite(t) and t > 0 for t in (args.stop_timeout, args.on_code_timeout)):
        ap.error("超时时间必须是正有限数")
    try:
        with exclusive_lock("/run/agv-qr-restart.lock"):
            return restart(**vars(args))
    except (OSError, subprocess.SubprocessError) as exc:
        log("重启流程中止，请核查服务及调度状态: %s" % exc)
        return 2


def restart(*, dry_run=False, resume=False, no_resume=False, stop_timeout=180.0, on_code_timeout=20.0):
    """独立入口与脱困共用全部校验，调用方在整个流程中持有重启锁。"""
    want_resume = resume and not no_resume
    loc = check_qr_loc_health()
    if loc_health_blocks_restart(loc):
        log("拒绝重启: %s" % loc_block_reason(loc))
        return 1
    if loc.get("decode_degraded"):
        log("⚠️ 定位读码已退化（%s）：允许重启不代表可以继续跑，重启后请先降速/停测并核查读头与日志" % loc.get("note"))
    tasks = scheduled_tasks()
    if tasks is None:
        log("无法确认完整定时任务列表，拒绝重启")
        return 1
    running = own_running(tasks)
    if running is None:
        log("未暂停任何任务，拒绝重启")
        return 1
    if running and dry_run:
        log("[DRY-RUN] 尚有 %d 项定时任务运行，未暂停、未重启" % len(running))
        return 1
    if not all(set_task(t, "pause") for t in running):
        log("暂停任务失败，请检查调度状态，拒绝重启")
        return 1

    # 任何一次采样中断均重新计数。等待读码期间继续检查，防止沿用旧的停稳状态。
    deadline = time.monotonic() + stop_timeout
    streak = 0
    while time.monotonic() < deadline:
        st = fetch_status()
        streak = streak + 1 if is_stopped(st) and not active_order_info(st)["has_active"] else 0
        if streak >= 3:
            break
        time.sleep(1)
    if streak < 3 or time.monotonic() >= deadline:
        log("未能连续 3 次确认停稳且空订单，拒绝重启")
        return 1

    tasks = scheduled_tasks()
    loc = check_qr_loc_health()
    loc_blocked = loc_health_blocks_restart(loc)
    if tasks is None or own_running(tasks) != [] or loc_blocked:
        log("调度暂停状态或定位健康复核未通过，拒绝重启%s" % (
            "：%s" % loc_block_reason(loc) if loc_blocked else ""))
        return 1
    deadline = time.monotonic() + on_code_timeout
    while True:
        st = fetch_status()
        bc = read_recent_barcode(seconds=3.0)
        ok, reasons = check_preflight(st, bc)
        if ok and time.monotonic() < deadline:
            break
        if bc is not None or not is_stopped(st) or active_order_info(st)["has_active"] or time.monotonic() >= deadline:
            log("拒绝重启: %s" % ("，".join(reasons) or "在码确认超时"))
            return 1
        time.sleep(1)
    if dry_run:
        log("[DRY-RUN] 预检通过，未重启")
        return 0

    log("门禁通过，执行 systemctl restart agv-controller")
    r = subprocess.run(["systemctl", "restart", "agv-controller"],
                       capture_output=True, text=True, errors="replace", timeout=60)
    if r.returncode != 0:
        log("重启命令失败: %s" % (r.stderr or r.stdout)[:160])
        return 2

    time.sleep(12)
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        st = fetch_status()
        pos = st.get("position") if st else None
        if isinstance(pos, dict) and pos.get("valid") == 1 and all(
                finite_number(pos.get(k)) for k in ("x", "y", "angle_deg")):
            break
        time.sleep(2)
    else:
        log("重启后定位未恢复，保持暂停，请人工检查")
        return 3

    if want_resume and running:
        if (not check_preflight(st, read_recent_barcode())[0] or st.get("operation_mode") != 7
                or any(st.get(k) != 0 for k in ("outside_safety_zone", "quick_stop_word", "emergency_stop_word"))):
            log("重启后安全状态未确认，保持暂停")
            return 3
        for i, task in enumerate(running):
            if not set_task(task, "start"):
                # 请求超时时最后一项也可能已启动。
                for attempted in running[:i + 1]:
                    set_task(attempted, "pause")
                log("任务恢复失败，已尝试重新暂停，请核查调度状态")
                return 4
    else:
        log("安全重启完成，未自动恢复任务")
    return 0


if __name__ == "__main__":
    sys.exit(main())
