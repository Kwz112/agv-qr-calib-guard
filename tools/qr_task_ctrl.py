#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[9/9] AGV-QR-Guard 单车定时任务受控启停工具（v3.6 研发封闭场专属）

用途：在研发空旷封闭测试场（单车，map_push_policy.json 明确开启 rd_closed_mode.allow_task_control=true）下，
允许 AI 经受控入口完成“暂停本车任务 → 等停稳清空订单 → 换图/安全重启 → 预检通过后恢复任务”的无人闭环。

安全硬门禁：
  1. 严格模式（allow_task_control!=true）下 pause/start 一律拒绝（仅 status 只读可用）；
  2. 严格按 /opt/agv-qr-guard/tools/vehicle_tasks.json 归属过滤，绝不触碰他车或归属不明的任务；
  3. v3.6 防误启多调度硬契约：pause 自动记录被暂停的任务快照；start 默认仅恢复刚被暂停的那组任务
     （若无快照且本车存在 >=2 个已暂停调度，拒绝一键全启，必须显式 --task <id/名称> 或 --all）；
  4. start 前必须全检：mode=7、valid=1、急停/快停/出安全区均为 0、最近 3 秒在码、定位未假死；
  5. 与重启、脱困、换图共享同一文件锁，全部动作写入 /var/lib/agv-qr-guard/samples/task_ctrl.log。
"""

import argparse
import json
import os
import sys
import time
from datetime import datetime

from agv_common import (
    DEFAULT_POLICY_FILE,
    OUT_DIR,
    SCHED_URL,
    active_order_info,
    append_log,
    check_qr_loc_health,
    exclusive_lock,
    fetch_status,
    http_req,
    is_stopped,
    load_rd_closed_config,
    load_task_scope,
    own_running_tasks,
    parse_scheduled_tasks,
    read_recent_barcode,
    write_json_atomic,
)

LOG_PATH = os.path.join(OUT_DIR, "task_ctrl.log")
LAST_PAUSED_FILE = os.path.join(OUT_DIR, "last_paused_tasks.json")
POLICY_FILE = DEFAULT_POLICY_FILE


def log(msg):
    line = "[%s] %s" % (datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    print(line, flush=True)
    try:
        append_log(LOG_PATH, line)
    except OSError:
        pass


def _fetch_tasks():
    code, body = http_req("GET", SCHED_URL + "/page?MaxResultCount=20", timeout=8.0)
    tasks = parse_scheduled_tasks(body) if code == 200 else None
    if tasks is None:
        raise RuntimeError("无法读取完整定时任务列表 (HTTP %s)" % code)
    return tasks


def _own_all_tasks(tasks, scope):
    """返回归属本车的全部任务（含运行中与已暂停）；归属不明时抛 ValueError。"""
    if not scope:
        if not tasks:
            return []
        raise ValueError("缺少车辆任务归属配置 vehicle_tasks.json，无法确认任务归属")
    if scope.get("single"):
        return list(tasks)
    own = scope.get("own") or frozenset()
    other = scope.get("other") or frozenset()
    unknown = [str(t["id"]) for t in tasks if str(t["id"]) not in own and str(t["id"]) not in other]
    if unknown:
        raise ValueError("存在未在 vehicle_tasks.json 声明归属的定时任务: %s" % unknown[:8])
    return [t for t in tasks if str(t["id"]) in own]


def _set_task(task, action):
    code, body = http_req("PUT", "%s/%s/%s" % (SCHED_URL, action, task["id"]), timeout=8.0)
    ok = 200 <= code < 300
    log("定时任务 %s (%s) %s -> HTTP %d %s" % (
        task["id"], task.get("name", ""), action, code, (body or "")[:80]))
    return ok


def _require_rd_task_control():
    rd = load_rd_closed_config(POLICY_FILE)
    if not (rd["enabled"] and rd["allow_task_control"]):
        raise RuntimeError("当前未开启研发封闭场任务控制权限（需 rd_closed_mode.enabled & allow_task_control=true）")


def _wait_idle(timeout_sec=180.0):
    deadline = time.monotonic() + timeout_sec
    streak = 0
    while time.monotonic() < deadline:
        st = fetch_status()
        order = active_order_info(st) if st else {"known": False, "has_active": True}
        if st and is_stopped(st) and order["known"] and not order["has_active"]:
            streak += 1
            if streak >= 3:
                return True
        else:
            streak = 0
        time.sleep(1.0)
    return False


def _save_paused_snapshot(paused_tasks):
    try:
        write_json_atomic(LAST_PAUSED_FILE, {
            "ts": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "task_ids": [str(t["id"]) for t in paused_tasks],
            "task_names": [str(t.get("name", "")) for t in paused_tasks],
        })
    except OSError:
        pass


def _load_paused_snapshot():
    try:
        with open(LAST_PAUSED_FILE, "r", encoding="utf-8") as f:
            raw = json.load(f)
        ids = raw.get("task_ids") if isinstance(raw, dict) else None
        if isinstance(ids, list) and all(isinstance(x, str) and x for x in ids):
            return list(ids)
    except (OSError, ValueError, TypeError):
        pass
    return []


def _clear_paused_snapshot():
    try:
        if os.path.exists(LAST_PAUSED_FILE):
            os.remove(LAST_PAUSED_FILE)
    except OSError:
        pass


def _select_by_spec(tasks, task_specs):
    """按 ID 或任务名精确匹配；任一指定项未找到则报错，严禁静默忽略。"""
    selected = []
    seen = set()
    for spec in task_specs:
        s = str(spec).strip()
        matches = [t for t in tasks if str(t["id"]) == s or str(t.get("name", "")) == s]
        if not matches:
            avail = ["%s(%s)" % (t["id"], t.get("name", "")) for t in tasks]
            raise ValueError("未在本车归属任务中找到指定任务 %r（可选: %s）" % (s, ", ".join(avail) or "无"))
        if len(matches) > 1:
            raise ValueError("任务名 %r 匹配到多个任务，请改用唯一 ID: %s" % (s, [str(t["id"]) for t in matches]))
        tid = str(matches[0]["id"])
        if tid not in seen:
            seen.add(tid)
            selected.append(matches[0])
    return selected


def cmd_status():
    tasks = _fetch_tasks()
    scope = load_task_scope()
    own = _own_all_tasks(tasks, scope)
    rd = load_rd_closed_config(POLICY_FILE)
    snap = _load_paused_snapshot()
    print("=== AGV-QR-Guard 定时任务状态 (v3.6 | rd_task_ctrl=%s) ===" % (
        "ON" if (rd["enabled"] and rd["allow_task_control"]) else "OFF"))
    for t in own:
        st_lbl = {2: "运行中", 1: "已暂停", 0: "停用"}.get(t.get("scheduleStatus"), str(t.get("scheduleStatus")))
        mark = " [待恢复快照]" if str(t["id"]) in snap else ""
        print("  - id=%s | status=%s | name=%s%s" % (t["id"], st_lbl, t.get("name", ""), mark))
    if not own:
        print("  (当前无归属本车的定时任务)")
    return 0


def cmd_pause(wait_idle=False, timeout_sec=180.0, task_specs=None):
    _require_rd_task_control()
    with exclusive_lock("/run/agv-qr-recover.lock"), exclusive_lock("/run/agv-qr-restart.lock"):
        tasks = _fetch_tasks()
        running = own_running_tasks(tasks, load_task_scope())
        if task_specs:
            running = _select_by_spec(running, task_specs)
        if not running:
            log("本车当前无运行中定时任务")
        else:
            paused = []
            for t in running:
                if not _set_task(t, "pause"):
                    raise RuntimeError("暂停任务 %s 失败" % t["id"])
                paused.append(t)
            _save_paused_snapshot(paused)
            log("已记录暂停快照 (%d 项): %s" % (len(paused), [t.get("name") or t["id"] for t in paused]))
        if wait_idle:
            log("等待车辆自然完成当前订单并连续 3 次停稳...")
            if not _wait_idle(timeout_sec=timeout_sec):
                raise RuntimeError("等待车辆停稳及订单清空超时（%.0fs）" % timeout_sec)
            log("✅ 车辆已停稳且订单已清空，可安全换图或重启")
    return 0


def cmd_start(task_specs=None, start_all=False):
    _require_rd_task_control()
    if task_specs and start_all:
        raise ValueError("--task 与 --all 互斥")
    with exclusive_lock("/run/agv-qr-recover.lock"), exclusive_lock("/run/agv-qr-restart.lock"):
        st = fetch_status()
        if not st:
            raise RuntimeError("无法读取车端实时状态，拒绝启动任务")
        if st.get("operation_mode") != 7:
            raise RuntimeError("当前不是自动模式 7（mode=%s），拒绝启动任务" % st.get("operation_mode"))
        for k in ("emergency_stop_word", "quick_stop_word", "outside_safety_zone"):
            if st.get(k) != 0:
                raise RuntimeError("安全状态异常 (%s=%s)，拒绝启动任务" % (k, st.get(k)))
        pos = st.get("position")
        if not isinstance(pos, dict) or pos.get("valid") != 1:
            raise RuntimeError("定位无效 (valid!=1)，拒绝启动任务")
        if not is_stopped(st):
            raise RuntimeError("车辆未停稳，拒绝启动任务")
        if read_recent_barcode(seconds=3.0) is None:
            raise RuntimeError("最近 3 秒未读到二维码（不在码上），拒绝启动任务")
        loc = check_qr_loc_health()
        if loc.get("suspected_hang") or loc.get("state") in ("unverified", "starting"):
            raise RuntimeError("定位进程健康检查未通过: %s" % loc.get("note"))
        tasks = _fetch_tasks()
        own = _own_all_tasks(tasks, load_task_scope())
        if task_specs:
            target_own = _select_by_spec(own, task_specs)
            used_snapshot = False
        elif start_all:
            target_own = list(own)
            used_snapshot = False
        else:
            snap_ids = set(_load_paused_snapshot())
            snap_matches = [t for t in own if str(t["id"]) in snap_ids]
            if snap_matches:
                target_own = snap_matches
                used_snapshot = True
                log("按上次 pause 快照仅恢复 %d 个任务: %s" % (
                    len(target_own), [t.get("name") or t["id"] for t in target_own]))
            else:
                paused_all = [t for t in own if t.get("scheduleStatus") != 2]
                if len(paused_all) > 1:
                    listing = ", ".join("%s(%s)" % (t["id"], t.get("name", "")) for t in paused_all)
                    raise RuntimeError(
                        "本车存在 %d 个已暂停调度且无上次 pause 快照，拒绝一键全启以防多调度冲突 [%s]；"
                        "请显式指定 --task <任务ID或名称>（或在 vehicle_tasks.json 仅保留目标任务到 own_task_ids）"
                        % (len(paused_all), listing))
                target_own = list(own)
                used_snapshot = False
        to_start = [t for t in target_own if t.get("scheduleStatus") != 2]
        if not to_start:
            log("目标定时任务已在运行中（共 %d 项）" % len(target_own))
            if used_snapshot:
                _clear_paused_snapshot()
            return 0
        started = []
        for t in to_start:
            if not _set_task(t, "start"):
                for prev in started:
                    _set_task(prev, "pause")
                raise RuntimeError("启动任务 %s 失败，已尝试回滚暂停" % t["id"])
            started.append(t)
        if used_snapshot:
            _clear_paused_snapshot()
        log("✅ 已启动本车定时任务 %d 项: %s" % (len(started), [t.get("name") or t["id"] for t in started]))
    return 0


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 单车定时任务受控启停工具 (v3.6)", allow_abbrev=False)
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("status", help="只读查看本车定时任务状态")
    p_pause = sub.add_parser("pause", help="暂停本车运行中的定时任务（研发封闭场模式）")
    p_pause.add_argument("--wait-idle", action="store_true", help="暂停后等待订单自然清空并连续 3 次停稳")
    p_pause.add_argument("--timeout", type=float, default=180.0, help="等待停稳最长秒数（默认 180s）")
    p_pause.add_argument("--task", action="append", default=[], help="仅暂停指定任务 ID 或名称（可重复）")
    p_start = sub.add_parser("start", help="安全预检通过后启动/恢复本车定时任务（研发封闭场模式）")
    p_start.add_argument("--task", action="append", default=[], help="仅启动指定任务 ID 或名称（可重复；多调度下强烈推荐）")
    p_start.add_argument("--all", action="store_true", dest="start_all", help="显式启动全部归属本车的已暂停任务（慎用）")
    args = ap.parse_args()
    try:
        if args.cmd == "status":
            return cmd_status()
        if args.cmd == "pause":
            return cmd_pause(wait_idle=args.wait_idle, timeout_sec=args.timeout, task_specs=args.task)
        if args.cmd == "start":
            return cmd_start(task_specs=args.task, start_all=args.start_all)
        ap.print_help()
        return 1
    except (OSError, ValueError, RuntimeError, TypeError) as exc:
        print("❌ 任务控制中止: %s" % exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
