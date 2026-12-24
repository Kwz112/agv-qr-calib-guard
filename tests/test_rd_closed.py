#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AGV-QR-Guard v3.4 研发封闭场模式 + 实测防回归全量测试。"""

import io
import json
import math
import os
import sys
import tempfile
import unittest
from contextlib import contextmanager, redirect_stdout
from types import SimpleNamespace
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
MAP54 = os.path.join(ROOT, "maps", "demo_track_54.jtd")
RD_POLICY = os.path.join(TOOLS, "map_push_policy.rd_closed.json")
RD_PROFILE = os.path.join(TOOLS, "web_control_profile.rd_closed.json")
STRICT_POLICY = os.path.join(TOOLS, "map_push_policy.json")
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

import qr_ai_gate
import qr_calibrate
import qr_camera
import qr_map_push
import qr_safe_recover
import qr_speed_map
import qr_task_ctrl
import agv_common


def load_map():
    with open(MAP54, encoding="utf-8-sig") as f:
        return json.load(f)


def set_tags_delta(data, tag_deltas):
    for o in data:
        t = str(o.get("IdN", ""))
        if t in tag_deltas and "RefRad" in o:
            o["RefRad"] = str(float(o["RefRad"]) + math.radians(tag_deltas[t]))


@contextmanager
def dummy_lock(_path):
    yield


class TestV34RdClosed(unittest.TestCase):
    def test_01_rd_policy_preset_valid_and_strict_unchanged(self):
        strict = agv_common.load_rd_closed_config(STRICT_POLICY)
        self.assertFalse(strict["enabled"])
        rd = agv_common.load_rd_closed_config(RD_POLICY)
        self.assertTrue(rd["enabled"])
        self.assertTrue(rd["auto_approve_ai_gate"])
        self.assertTrue(rd["allow_task_control"])
        self.assertTrue(rd["allow_segmented_speed"])
        self.assertEqual(len(rd["route_segments"]), 2)
        seg_by = {s["name"]: s for s in rd["route_segments"]}
        self.assertEqual(seg_by["charging_1100mm"]["spacing_mm"], 1100.0)
        self.assertEqual(seg_by["main_800mm"]["spacing_mm"], 800.0)
        rules = qr_map_push.load_angle_rules(RD_POLICY)
        self.assertEqual(rules["max_single_push_tags"], 8)
        self.assertIn("23", rules["allowed_tags"])
        self.assertNotIn("21", rules["allowed_tags"])  # 90°拐角仍受保护

    def test_02_anti_whip_blocks_1217_bb172_consecutive_stack(self):
        """连续叠角甩尾场景复现：51/52/53 连续 3 个 -1.49° 叠角必须被硬拦截。"""
        base = load_map()
        bad = load_map()
        set_tags_delta(bad, {"49": -1.49, "51": -1.49, "52": -1.49, "53": -1.49})
        nodes, edges = agv_common.parse_jtd(bad)
        ok, errors, _ = qr_map_push.audit_jtd_safety(
            bad, baseline_data=base,
            protected_tags=qr_map_push.protected_tags_for(nodes, edges),
            max_cumulative_tags=32, allowed_tags=qr_map_push.load_angle_rules(RD_POLICY)["allowed_tags"])
        self.assertFalse(ok)
        self.assertTrue(any("甩尾" in e or "连续 3" in e for e in errors), errors)

        # 小幅平缓调整不应误拦截
        mild = load_map()
        set_tags_delta(mild, {"51": -0.5, "52": -0.5, "53": -0.5})
        ok2, errors2, _ = qr_map_push.audit_jtd_safety(
            mild, baseline_data=base,
            protected_tags=qr_map_push.protected_tags_for(nodes, edges),
            max_cumulative_tags=32, allowed_tags=qr_map_push.load_angle_rules(RD_POLICY)["allowed_tags"])
        self.assertTrue(ok2, errors2)

    def test_03_selective_reset_tag_cleans_bad_angles_and_keeps_good_ones(self):
        base = load_map()
        dirty = load_map()
        # 38 号保留，49/51/52/53 需要一次性定向重置回基线
        set_tags_delta(dirty, {"38": -0.6, "49": -1.49, "51": -1.49, "52": -1.49, "53": -1.49})
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "dirty.jtd")
            out = os.path.join(td, "cleaned.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(dirty, f)
            # 严格模式下拒绝 --reset-tag
            argv = ["push", "--dry-run", "--src", src, "--baseline", MAP54, "--out", out, "--reset-tag", "49"]
            with mock.patch.object(sys, "argv", argv), mock.patch.object(qr_map_push, "POLICY_FILE", STRICT_POLICY):
                with self.assertRaises(SystemExit):
                    with redirect_stdout(io.StringIO()):
                        qr_map_push.main()
            # 研发封闭场模式下一次性重置 4 码回基线并保留 38 号改角
            argv_rd = ["push", "--dry-run", "--src", src, "--baseline", MAP54, "--out", out,
                       "--reset-tag", "49", "--reset-tag", "51", "--reset-tag", "52", "--reset-tag", "53"]
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", argv_rd), \
                    mock.patch.object(qr_map_push, "POLICY_FILE", RD_POLICY), redirect_stdout(buf):
                rc = qr_map_push.main()
            self.assertEqual(rc, 0, buf.getvalue())
            with open(out, encoding="utf-8") as f:
                res = json.load(f)
            ch = qr_map_push.angle_changes(res, base)
            self.assertEqual([c["tag"] for c in ch], ["38"])
            self.assertAlmostEqual(ch[0]["delta_deg"], -0.6, places=2)

    def test_04_segmented_speed_map_generation_and_strict_block(self):
        src_data = load_map()
        set_tags_delta(src_data, {"38": -0.6})
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "src.jtd")
            out = os.path.join(td, "seg.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(src_data, f)
            argv = ["spd", "--baseline", MAP54, "--src", src, "--speed", "2.5",
                    "--segment", "30-21=1.0", "--segment", "21-20=0.5", "--segment", "52-54=1.5", "--out", out]
            # 严格模式拒绝 --segment
            buf_s = io.StringIO()
            with mock.patch.object(sys, "argv", argv), \
                    mock.patch.object(qr_speed_map, "POLICY_FILE", STRICT_POLICY), \
                    mock.patch.object(qr_map_push, "POLICY_FILE", STRICT_POLICY), redirect_stdout(buf_s):
                rc_s = qr_speed_map.main()
            self.assertNotEqual(rc_s, 0)
            # 研发封闭场模式正常生成分段图且保留 38 号角
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", argv), \
                    mock.patch.object(qr_speed_map, "POLICY_FILE", RD_POLICY), \
                    mock.patch.object(qr_map_push, "POLICY_FILE", RD_POLICY), redirect_stdout(buf):
                rc = qr_speed_map.main()
            self.assertEqual(rc, 0, buf.getvalue())
            with open(out, encoding="utf-8") as f:
                got = json.load(f)
            id2t = {str(o["Id"]): str(o["IdN"]) for o in got if isinstance(o, dict) and "RefRad" in o}
            es = {(id2t[str(o["StartNodeID"])], id2t[str(o["EndNodeID"])]): str(o["Speed"])
                  for o in got if isinstance(o, dict) and "StartNodeID" in o}
            self.assertEqual(es[("30", "29")], "1")
            self.assertEqual(es[("22", "21")], "1")
            self.assertEqual(es[("21", "20")], "0.5")
            self.assertEqual(es[("20", "21")], "0.5")
            self.assertEqual(es[("38", "39")], "2.5")
            self.assertEqual(es[("52", "53")], "1.5")
            self.assertEqual(es[("54", "53")], "1.5")
            self.assertEqual([c["tag"] for c in qr_map_push.angle_changes(got, load_map())], ["38"])

    def test_05_speed_gate_90deg_turn_fix_and_dual_tier_all_segments(self):
        """复现 20/21 90°慢转(>5s) + 拐角58mm噪声 + CLEAR_CROSS高告警双档判定。"""
        rd = agv_common.load_rd_closed_config(RD_POLICY)
        chg = rd["route_segments"][0]["tags"]   # 30..21
        main = rd["route_segments"][1]["tags"]  # 20..54
        full = chg + main
        rows = []
        t = 1797480000.0
        for lap in range(4):
            seq = full if lap % 2 == 0 else list(reversed(full))
            for i, tag in enumerate(seq):
                # 20<->21 90度转弯耗时 7.5s 且 bx=58mm（真实实测拐角噪声）
                is_corner = tag in ("20", "21", "30", "54")
                if i > 0 and {seq[i - 1], tag} == {"20", "21"}:
                    t += 7.5
                else:
                    t += 0.45 if tag in main else 1.0
                spd = 2500.0 if tag in main else 1100.0
                rows.append({
                    "tag": tag, "t0": t, "t1": t + 0.05, "n": 3, "dwell": False,
                    "spd_max": spd, "bx_max_abs": 58.0 if is_corner else 18.0,
                })
            t += 2.0

        # 旧默认参数 (trip_gap=5s, 不剔除拐角) 会把 20/21 切成中断趟且 Max=58mm
        old_res = qr_calibrate.evaluate_speed_gate(
            rows, full, target_speed_mps=2.5, min_passes=60)
        self.assertFalse(old_res["passed"])
        self.assertGreater(old_res["metrics"]["broken_trips"], 0)
        self.assertEqual(old_res["metrics"]["lat_max_mm"], 58.0)

        # 新 v3.4 拆段参数 + 高 CLEAR_CROSS 日志 + 快检模式 -> 严格 Production-Acceptance 不通过，但研发摸底放行
        jstats = {"decode_fail_per_min": 85.0, "clear_cross_per_min": 65.0, "fail_roi_per_min": 40.0}
        res_main = qr_calibrate.evaluate_speed_gate(
            rows, main, spacing_mm=800.0, target_speed_mps=2.5, min_passes=60,
            trip_gap_sec=12.0, exclude_lat_tags={"20", "54"},
            journal_stats=jstats, journal_warn_only=True, quick_mode=True)
        self.assertEqual(res_main["metrics"]["broken_trips"], 0)
        self.assertEqual(res_main["metrics"]["max_consec_missed"], 0)
        self.assertEqual(res_main["metrics"]["lat_max_mm"], 18.0)
        self.assertEqual(res_main["metrics"]["k_fatal"], 3)
        self.assertFalse(res_main["passed"])     # Production-Acceptance 正式交付仍被 journal / 统计上界拦截
        self.assertTrue(res_main["rd_passed"], res_main["rd_reasons"])   # 研发摸底放行

        res_chg = qr_calibrate.evaluate_speed_gate(
            rows, chg, spacing_mm=1100.0, target_speed_mps=1.1, min_passes=30,
            trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
            journal_stats=jstats, journal_warn_only=True, quick_mode=True)
        self.assertEqual(res_chg["metrics"]["k_fatal"], 2)  # 1100mm 间距致死门限 k=2
        self.assertTrue(res_chg["rd_passed"], res_chg["rd_reasons"])

    def test_06_ai_gate_auto_approve_only_in_rd_closed_mode(self):
        with tempfile.TemporaryDirectory() as td:
            jtd = os.path.join(td, "a.jtd").replace("\\", "/")
            new_jtd = os.path.join(td, "new.jtd").replace("\\", "/")
            with open(jtd, "w", encoding="utf-8") as f:
                f.write("[]")
            with mock.patch.object(qr_ai_gate, "READ_DIRS", (td,)), \
                    mock.patch.object(qr_ai_gate, "WORK_DIR", td.replace("\\", "/")):
                # 严格模式：重启/任务暂停/推送都要审批
                with mock.patch.object(qr_ai_gate, "POLICY_FILE", STRICT_POLICY):
                    _, app1, _ = qr_ai_gate.parse_command("qr_safe_restart.py")
                    _, app2, _ = qr_ai_gate.parse_command("qr_task_ctrl.py pause --wait-idle")
                    _, app3, _ = qr_ai_gate.parse_command("qr_task_ctrl.py status")
                    self.assertTrue(app1)
                    self.assertTrue(app2)
                    self.assertFalse(app3)
                # 研发封闭场模式：白名单全免审批，但非法参数仍被硬拦截
                with mock.patch.object(qr_ai_gate, "POLICY_FILE", RD_POLICY):
                    _, app1, _ = qr_ai_gate.parse_command("qr_safe_restart.py")
                    _, app2, _ = qr_ai_gate.parse_command("qr_task_ctrl.py pause --wait-idle")
                    _, app3, _ = qr_ai_gate.parse_command(
                        "qr_speed_map.py --baseline %s --src %s --speed 2.5 --segment 30-21=1.0 --segment 20-54=2.5 --out %s"
                        % (jtd, jtd, new_jtd))
                    self.assertFalse(app1)
                    self.assertFalse(app2)
                    self.assertFalse(app3)
                    with self.assertRaises(qr_ai_gate.Denied):
                        qr_ai_gate.parse_command("qr_camera.py baseline --force")
                    with self.assertRaises(qr_ai_gate.Denied):
                        qr_ai_gate.parse_command("qr_calibrate.py speed-gate --samples %s --speed 2.5 --segment a --segment b" % jtd)

    def test_07_task_ctrl_strict_refuse_and_rd_preflight_guard(self):
        with mock.patch.object(qr_task_ctrl, "POLICY_FILE", STRICT_POLICY):
            with self.assertRaises(RuntimeError):
                qr_task_ctrl.cmd_pause()
            with self.assertRaises(RuntimeError):
                qr_task_ctrl.cmd_start()

        # 研发封闭场下：valid=0 必须拒绝 start；正常停稳在码才允许 start
        bad_st = {"operation_mode": 7, "emergency_stop_word": 0, "quick_stop_word": 0,
                  "outside_safety_zone": 0, "position": {"valid": 0},
                  "speed_measured": {"x": 0.0, "y": 0.0, "angular": 0.0}, "moving": 0}
        good_st = {"operation_mode": 7, "emergency_stop_word": 0, "quick_stop_word": 0,
                   "outside_safety_zone": 0, "position": {"valid": 1},
                   "speed_measured": {"x": 0.0, "y": 0.0, "angular": 0.0}, "moving": 0}
        tasks_json = json.dumps({"items": [
            {"id": "t1", "name": "charge-loop", "scheduleStatus": 1},
            {"id": "t2", "name": "other-agv", "scheduleStatus": 1},
        ], "totalCount": 2})
        scope_multi = {"single": False, "own": frozenset(["t1"]), "other": frozenset(["t2"])}
        with mock.patch.object(qr_task_ctrl, "POLICY_FILE", RD_POLICY), \
                mock.patch.object(qr_task_ctrl, "exclusive_lock", dummy_lock), \
                mock.patch.object(qr_task_ctrl, "load_task_scope", return_value=scope_multi), \
                mock.patch.object(qr_task_ctrl, "read_recent_barcode", return_value={"tag": 20, "age_s": 0.2}), \
                mock.patch.object(qr_task_ctrl, "check_qr_loc_health", return_value={"suspected_hang": False, "state": "ok"}):
            with mock.patch.object(qr_task_ctrl, "fetch_status", return_value=bad_st):
                with self.assertRaises(RuntimeError):
                    qr_task_ctrl.cmd_start()
            calls = []
            def fake_http(method, url, *_a, **_kw):
                calls.append((method, url))
                if method == "GET":
                    return 200, tasks_json
                return 200, "{}"
            with mock.patch.object(qr_task_ctrl, "fetch_status", return_value=good_st), \
                    mock.patch.object(qr_task_ctrl, "http_req", side_effect=fake_http):
                self.assertEqual(qr_task_ctrl.cmd_start(), 0)
            self.assertTrue(any(m == "PUT" and "/start/t1" in u for m, u in calls), calls)
            self.assertFalse(any("/start/t2" in u for _, u in calls), calls)

    def test_08_camera_rd_expanded_window_still_bounded(self):
        base = {"gain": 80, "brightness": 35, "strobe_shift": 100, "exposure_time": 80}
        cur = dict(base)
        target_mid = dict(base, exposure_time=150)
        # 严格模式单步 >25%(20) 拒绝
        with self.assertRaises(ValueError):
            qr_camera.check_tune(base, cur, target_mid, policy_path=STRICT_POLICY)
        # 研发模式允许单步 <=100% 且范围 0.2x~4x
        qr_camera.check_tune(base, cur, target_mid, policy_path=RD_POLICY)
        # 超 4x 仍拒绝
        with self.assertRaises(ValueError):
            qr_camera.check_tune(base, cur, dict(base, exposure_time=400), policy_path=RD_POLICY)

    def test_09_rd_recovery_unlocks_charging_corridor_and_slanted_sweep_catches_frozen_pose(self):
        # 1) 验证 rd_closed profile 放通充电走廊 (10500, 1600) 但仍拦截充电桩末端 (18200, 1600)
        with open(RD_PROFILE, encoding="utf-8") as f:
            prof = json.load(f)
        nodes, _ = agv_common.parse_jtd(load_map())
        ok_chg, msg_chg = agv_common.check_geofence(10500.0, 1600.0, prof["safety"], nodes=nodes)
        self.assertTrue(ok_chg, msg_chg)
        ok_end, _ = agv_common.check_geofence(18200.0, 1600.0, prof["safety"], nodes=nodes)
        self.assertFalse(ok_end)

        # 2) 2D 物理仿真：车在 Tag 28 (x=14900, y=1600) 横偏 +115mm 处丢定位且位姿完全冻结！
        # 验证 run_open_loop_slanted_sweep 以 ±30° 斜切横穿走廊线并成功扫到码并刹停！
        true_state = {"x": 14900.0, "y": 1600.0 + 115.0, "yaw": 0.0, "stops": 0}
        tag_xy = (14900.0, 1600.0)
        dt = 1.0 / 15.0

        class FakeAdapter:
            def send_vel(self, vx, w):
                true_state["yaw"] += w * dt
                true_state["x"] += vx * math.cos(true_state["yaw"]) * dt * 1000.0
                true_state["y"] += vx * math.sin(true_state["yaw"]) * dt * 1000.0
                return True
            def stop_burst(self, n=3):
                true_state["stops"] += n

        def fake_bc():
            dx = true_state["x"] - tag_xy[0]
            dy = true_state["y"] - tag_xy[1]
            if abs(dx) <= 55.0 and abs(dy) <= 55.0:
                return {"tag": 28, "bx": dy, "by": -dx}
            return None

        def fake_status():
            return {"operation_mode": 6, "emergency_stop_word": 0}

        res = qr_safe_recover.run_open_loop_slanted_sweep(
            FakeAdapter(), fake_bc, fake_status, prof["safety"], sleep_fn=lambda _s: None)
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["found"]["tag"], 28)
        self.assertGreaterEqual(true_state["stops"], 3)
        self.assertLessEqual(res["travel_mm"], prof["safety"]["open_loop_max_travel_mm"])


if __name__ == "__main__":
    unittest.main()
