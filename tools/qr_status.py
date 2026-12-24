#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[1/6] AGV-QR-Guard 唯一状态真值与重启前硬门禁检查工具 (v3.3)

替代旧版分散的 show_status.sh / loc_state.sh / qr_pre_restart_check.sh / qr_monitor.py。
修复 重大缺陷：
  - 永远读取真实速度 speed_measured（绝不读恒为 0 的假字段 speed）
  - 检查车端 vda_path 活跃订单是否真正为空
  - 检查最近 3 秒是否真正在二维码上方读码
  - 内置 qr_code_location 假死诊断（br100 停更且无帧活动），读码退化与无法确认时明确提示

用法：
  python3 qr_status.py                  # 一屏查看全部车端真值状态
  python3 qr_status.py --check-restart  # 执行重启前 5 项硬门禁检查（全 PASS 返回 0，否则返回 1）
  python3 qr_status.py --json           # 机器可读 JSON 输出
"""

import argparse
import json
import sys
import time

from agv_common import (
    active_order_info,
    check_qr_loc_health,
    fetch_status,
    finite_number,
    is_stopped,
    loc_health_label,
    read_recent_barcode,
    real_speed_mmps,
)


def collect_snapshot(check_stop_twice=False):
    st = fetch_status()
    if st is None:
        return {"ok": False, "error": "无法读取 /api/realtime/status"}

    stopped1 = is_stopped(st)
    if check_stop_twice:
        time.sleep(2.0)
        st = fetch_status()
        if st is None:
            return {"ok": False, "error": "第二次停稳采样断联"}
    pos = st.get("position")
    if not isinstance(pos, dict) or not all(finite_number(pos.get(k)) for k in ("x", "y", "angle_deg")):
        return {"ok": False, "error": "位姿数据不完整"}
    spd_mag, (vx, vy, w) = real_speed_mmps(st)
    if spd_mag is None:
        return {"ok": False, "error": "speed_measured 缺失或无效"}
    order = active_order_info(st)
    loc = check_qr_loc_health(vehicle_status=st)
    bc = read_recent_barcode(seconds=3.0)

    return {
        "ok": True,
        "position": {
            "x": pos.get("x"),
            "y": pos.get("y"),
            "angle_deg": pos.get("angle_deg"),
            "valid": int(pos.get("valid") == 1),
        },
        "mode": st.get("operation_mode"),
        "speed_measured": {
            "mag_mmps": round(spd_mag, 1) if spd_mag is not None else None,
            "vx": round(vx, 1),
            "vy": round(vy, 1),
            "w": round(w, 3),
        },
        "moving": st.get("moving"),
        "stopped": stopped1 and is_stopped(st),
        "outside_safety_zone": st.get("outside_safety_zone"),
        "quick_stop_word": st.get("quick_stop_word"),
        "emergency_stop_word": st.get("emergency_stop_word"),
        "battery_soc": st.get("battery_soc"),
        "order": {
            "order_id": order["order_id"],
            "total_nodes": order["total_nodes"],
            "remaining_nodes": order["remaining_nodes"],
            "has_active": order["has_active"],
            "known": order["known"],
        },
        "recent_barcode": bc,
        "localization": loc,
    }


def evaluate_restart_gate(snap):
    """5 项重启前硬门禁，任何一项 FAIL 均返回 False。

    v3.3：定位健康除 suspected_hang 外，state 为 unverified/starting 也视为未通过
    （不得把“无法确认/启动中”当作正常）；decode_degraded 仍允许重启，仅打印警告。
    """
    if not snap.get("ok"):
        return False, [("telemetry", False, snap.get("error", "状态不可达"))]

    pos = snap["position"]
    spd = snap["speed_measured"]
    order = snap["order"]
    bc = snap["recent_barcode"]
    loc = snap["localization"]
    loc_state = loc.get("state") if isinstance(loc, dict) else None
    loc_reason = ""
    if not isinstance(loc, dict):
        loc_reason = "定位健康信息缺失"
    elif loc.get("suspected_hang"):
        loc_reason = "qr_code_location 疑似假死"
    elif loc_state in ("unverified", "starting"):
        loc_reason = "定位健康状态=%s（未确认正常，不得当作正常）" % loc_state
    loc_detail = "service=%s cpu=%s%% br100_age=%ss (%s)" % (
        loc.get("service") if isinstance(loc, dict) else None,
        loc.get("cpu_pct") if isinstance(loc, dict) else None,
        loc.get("br100_age_s") if isinstance(loc, dict) else None,
        loc.get("note") if isinstance(loc, dict) else None)
    if loc_reason:
        loc_detail += "；%s，拒绝重启" % loc_reason

    checks = [
        ("valid", pos["valid"] == 1,
         "valid=%s (位姿=%.0f, %.0f, %.1f°)" % (pos["valid"], pos["x"] or 0, pos["y"] or 0, pos["angle_deg"] or 0)),
        ("speed_measured", snap["stopped"],
         "真实速度=%.1f mm/s (vx=%.1f vy=%.1f w=%.3f moving=%s)" % (
             spd["mag_mmps"] if spd["mag_mmps"] is not None else -1,
             spd["vx"], spd["vy"], spd["w"], snap["moving"])),
        ("empty_order", not order["has_active"],
         "order_id=%s 剩余节点=%d" % (order["order_id"], order["remaining_nodes"])
         if order["known"] else "订单状态不完整"),
        ("on_barcode", bc is not None,
         ("在码 %d 上 (%.1fs 前, bx=%s, by=%s)" % (bc["tag"], bc["age_s"], bc["bx"], bc["by"]))
         if bc else "最近 3 秒无有效读码（不在码上或读头假死）"),
        ("loc_health", not loc_reason, loc_detail),
    ]
    return all(ok for _, ok, _ in checks), checks


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 状态真值与重启前检查 (v3.3)")
    ap.add_argument("--check-restart", action="store_true", help="执行重启前 5 项硬门禁检查（含 2 秒连续静止确认）")
    ap.add_argument("--json", action="store_true", help="输出 JSON 格式")
    args = ap.parse_args()

    snap = collect_snapshot(check_stop_twice=args.check_restart)
    if args.json:
        if args.check_restart:
            passed, checks = evaluate_restart_gate(snap)
            snap["restart_gate"] = {
                "passed": passed,
                "checks": [{"name": n, "pass": ok, "detail": d} for n, ok, d in checks],
            }
            print(json.dumps(snap, ensure_ascii=False, indent=2))
            return 0 if passed else 1
        print(json.dumps(snap, ensure_ascii=False, indent=2))
        return 0 if snap.get("ok") else 1

    if not snap.get("ok"):
        print("❌ %s" % snap.get("error"))
        return 2

    pos = snap["position"]
    spd = snap["speed_measured"]
    od = snap["order"]
    bc = snap["recent_barcode"]
    loc = snap["localization"]

    print("=== AGV-QR-Guard 实时真值状态 ===")
    print("位姿: (%.1f, %.1f) %.1f° | valid=%d | 模式=%s | 电量=%s%%" % (
        pos["x"] or 0, pos["y"] or 0, pos["angle_deg"] or 0,
        pos["valid"], snap["mode"], snap["battery_soc"]))
    print("真实速度(speed_measured): %.1f mm/s (vx=%.1f, vy=%.1f, w=%.3f) | moving=%s" % (
        spd["mag_mmps"] if spd["mag_mmps"] is not None else -1,
        spd["vx"], spd["vy"], spd["w"], snap["moving"]))
    print("安全状态: outside=%s | qstop=%s | estop=%s" % (
        snap["outside_safety_zone"], snap["quick_stop_word"], snap["emergency_stop_word"]))
    print("活跃订单: order_id=%s | 节点=%d (未完成=%d)" % (
        od["order_id"], od["total_nodes"], od["remaining_nodes"]))
    if bc:
        print("最近读码: 码 %d (%.1fs 前, bx=%s, by=%s)" % (bc["tag"], bc["age_s"], bc["bx"], bc["by"]))
    else:
        print("最近读码: 无（最近 3 秒未读到有效二维码）")
    print("定位进程: service=%s | pid=%s | cpu=%s%% | br100停更=%ss | %s" % (
        loc["service"], loc["pid"], loc["cpu_pct"], loc["br100_age_s"], loc_health_label(loc)))

    if args.check_restart:
        passed, checks = evaluate_restart_gate(snap)
        print("\n=== 重启前 5 项硬门禁检查 ===")
        for name, ok, detail in checks:
            print("  [%s] %-14s %s" % ("PASS" if ok else "FAIL", name, detail))
        print("结论: %s" % ("✅ 允许安全重启" if passed else "❌ 拒绝重启（存在未通过项）"))
        if passed and loc.get("decode_degraded"):
            print("⚠️ 读码已退化：允许重启不代表可以继续跑，请先降速或停测")
        return 0 if passed else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
