#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""v3.3 角度迭代策略：20–54 长直线允许 13–18 / 37–53 累计优化，单次仍≤3、单码累计≤1.5°。"""

import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
MAP54 = os.path.join(ROOT, "maps", "demo_track_54.jtd")
ROUTE = [str(x) for x in ([20, 19, 18, 17, 16, 15, 14, 13, 12, 11] + list(range(37, 55)))]
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

import qr_map_push
import qr_ai_gate
import qr_calibrate
import qr_speed_map
import agv_common


def load_map():
    with open(MAP54, encoding="utf-8-sig") as f:
        return json.load(f)


def change_angles(data, tags, delta_deg=0.1):
    for o in data:
        if str(o.get("IdN")) in {str(t) for t in tags}:
            o["RefRad"] = str(float(o["RefRad"]) + delta_deg * 3.141592653589793 / 180.0)


class TestV33AnglePolicy(unittest.TestCase):
    def test_ai_gate_allows_route_and_baseline_for_angles(self):
        rules = qr_ai_gate.RULES["qr_calibrate.py"]["angles"]
        self.assertIn("--route", rules)
        self.assertIn("--baseline", rules)

    def test_angle_output_rounds_to_gate_number_precision(self):
        value = qr_calibrate._format_angle(90.97375000000049)
        self.assertEqual(value, "90.97375")
        self.assertEqual(qr_ai_gate.TAG("15=" + value), "15=" + value)
        self.assertEqual(qr_calibrate._format_angle(-0.0), "0")

    def test_policy_allows_23_straight_tags(self):
        rules = qr_map_push.load_angle_rules(os.path.join(TOOLS, "map_push_policy.json"))
        self.assertEqual(rules["max_single_push_tags"], 3)
        self.assertEqual(rules["max_cumulative_changed_tags"], 23)
        self.assertAlmostEqual(rules["max_angle_delta_deg"], 1.5)
        expected = {str(x) for x in list(range(13, 19)) + list(range(37, 54))}
        self.assertEqual(rules["allowed_tags"], expected)
        self.assertEqual(len(rules["allowed_tags"]), 23)
        self.assertFalse(rules["allowed_tags"] & qr_map_push.load_policy_protected_tags())
        for tag in ("11", "12", "19", "20", "54"):
            self.assertNotIn(tag, rules["allowed_tags"])

    def test_old_policy_without_angle_policy_keeps_cumulative_3(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "old.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"protected_tags": [1], "speed_test": {"baseline_sha256": "a" * 64}}, f)
            rules = qr_map_push.load_angle_rules(path)
            self.assertTrue(rules["legacy"])
            self.assertEqual(rules["max_cumulative_changed_tags"], 3)
            self.assertIsNone(rules["allowed_tags"])

    def test_four_allowed_tags_pass_only_under_cumulative_policy(self):
        base = load_map()
        data = load_map()
        change_angles(data, [13, 14, 15, 16])
        nodes, edges = agv_common.parse_jtd(data)
        protected = qr_map_push.protected_tags_for(nodes, edges)
        allowed = qr_map_push.load_angle_rules()["allowed_tags"]
        ok, errors, _ = qr_map_push.audit_jtd_safety(
            data, baseline_data=base, protected_tags=protected,
            max_cumulative_tags=23, allowed_tags=allowed)
        self.assertTrue(ok, errors)
        ok_default, errors_default, _ = qr_map_push.audit_jtd_safety(
            data, baseline_data=base, protected_tags=protected)
        self.assertFalse(ok_default)
        self.assertTrue(any("累计" in e for e in errors_default), errors_default)

    def test_tag_outside_allowed_is_rejected(self):
        base = load_map()
        data = load_map()
        change_angles(data, [3])
        allowed = qr_map_push.load_angle_rules()["allowed_tags"]
        ok, errors, _ = qr_map_push.audit_jtd_safety(
            data, baseline_data=base, max_cumulative_tags=23, allowed_tags=allowed)
        self.assertFalse(ok)
        self.assertTrue(any("allowed_tags" in e for e in errors), errors)

    def test_dry_run_cli_accepts_four_cumulative_allowed_tags(self):
        base = load_map()
        data = load_map()
        change_angles(data, [37, 38, 39, 40])
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "src.jtd")
            out = os.path.join(td, "out.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(data, f)
            argv = ["push", "--dry-run", "--src", src, "--baseline", MAP54, "--out", out]
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", argv), redirect_stdout(buf):
                rc = qr_map_push.main()
            self.assertEqual(rc, 0, buf.getvalue())
            self.assertTrue(os.path.isfile(out))
            self.assertIn("已通过本次地图安全审计", buf.getvalue())

    def test_speed_map_from_latest_map_preserves_angles(self):
        data = load_map()
        change_angles(data, [37, 38, 39, 53], 0.2)
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "angle_latest.jtd")
            out = os.path.join(td, "speed_1p5.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(data, f)
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", ["speed", "--baseline", MAP54, "--src", src,
                                                 "--speed", "1.5", "--out", out]), redirect_stdout(buf):
                rc = qr_speed_map.main()
            self.assertEqual(rc, 0, buf.getvalue())
            with open(out, encoding="utf-8") as f:
                got = json.load(f)
            by_tag = {str(o.get("IdN")): o for o in got if "IdN" in o}
            for tag in ("37", "38", "39", "53"):
                self.assertAlmostEqual(float(by_tag[tag]["RefRad"]), float(data[[str(o.get("IdN")) for o in data].index(tag)]["RefRad"]), places=9)
            speeds = {o.get("Speed") for o in got if "StartNodeID" in o and "Speed" in o}
            self.assertIn("1.5", speeds)

    def test_prebuilt_src_is_rejected_before_upload(self):
        base = load_map()
        prebuilt = load_map()
        change_angles(prebuilt, [13, 14, 15, 16], 0.2)
        args = SimpleNamespace(name="prebuilt-test", no_push=False, device_id="DEMO-AGV-01")
        with tempfile.TemporaryDirectory() as td, \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "active"}, {"id": "clean"}]), \
                mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "active"}), \
                mock.patch.object(qr_map_push, "_load_history_records", return_value=[]), \
                mock.patch.object(qr_map_push, "baseline_map_id", return_value="clean"), \
                mock.patch.object(qr_map_push, "upload_file") as upload:
            with self.assertRaisesRegex(ValueError, "角度指纹"):
                qr_map_push.publish_map(
                    args, prebuilt, os.path.join(td, "out.jtd"), [],
                    "f" * 64,
                    base_angle_sha=qr_map_push.angle_signature(base),
                    src_angle_sha=qr_map_push.angle_signature(prebuilt),
                    angle_sha=qr_map_push.angle_signature(prebuilt), step_changes=[])
        upload.assert_not_called()

    def test_clean_src_is_rejected_when_active_has_angles(self):
        base = load_map()
        angle_map = load_map()
        change_angles(angle_map, [13, 14, 15, 16], 0.2)
        angle_sig = qr_map_push.angle_signature(angle_map)
        records = [{"action": "push", "new_id": "angle-map", "angle_sha256": angle_sig,
                    "source_sha256": "a" * 64, "changes": []}]
        args = SimpleNamespace(name="clean-reset-test", no_push=False, device_id="DEMO-AGV-01")
        with tempfile.TemporaryDirectory() as td, \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "angle-map"}]), \
                mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "angle-map"}), \
                mock.patch.object(qr_map_push, "_load_history_records", return_value=records), \
                mock.patch.object(qr_map_push, "upload_file") as upload:
            with self.assertRaisesRegex(ValueError, "角度优化"):
                qr_map_push.publish_map(
                    args, base, os.path.join(td, "out.jtd"), [], "e" * 64,
                    base_angle_sha=qr_map_push.angle_signature(base),
                    src_angle_sha=qr_map_push.angle_signature(base),
                    angle_sha=qr_map_push.angle_signature(base), step_changes=[])
        upload.assert_not_called()

    def test_unknown_active_only_allows_clean_baseline_first_upload(self):
        base = load_map()
        angle_map = load_map()
        change_angles(angle_map, [13, 14, 15], 0.2)
        args = SimpleNamespace(name="skip-baseline-test", no_push=False, device_id="DEMO-AGV-01")
        with tempfile.TemporaryDirectory() as td, \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "old46"}, {"id": "clean"}]), \
                mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "old46"}), \
                mock.patch.object(qr_map_push, "_load_history_records", return_value=[]), \
                mock.patch.object(qr_map_push, "baseline_map_id", return_value="clean"), \
                mock.patch.object(qr_map_push, "upload_file") as upload:
            with self.assertRaisesRegex(ValueError, "首次上传只允许"):
                qr_map_push.publish_map(
                    args, angle_map, os.path.join(td, "out.jtd"), [], "e" * 64,
                    base_angle_sha=qr_map_push.angle_signature(base),
                    src_angle_sha=qr_map_push.angle_signature(base),
                    angle_sha=qr_map_push.angle_signature(angle_map), step_changes=[], data_is_baseline=False)
        upload.assert_not_called()

    def test_speed_map_accepts_previous_stage_speed_src(self):
        base = load_map()
        angle_map = load_map()
        change_angles(angle_map, [37, 38, 39, 53], 0.2)
        base_sha = qr_map_push._policy_baseline_sha()
        src_data, _ = qr_speed_map.generate_speed_map(
            angle_map, ROUTE, [1.0, 1.5], 1.5, baseline_data=base,
            max_cumulative_tags=23,
            allowed_tags={str(x) for x in list(range(13, 19)) + list(range(37, 54))})
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "speed_1p5_angles.jtd")
            out = os.path.join(td, "speed_2p0.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(src_data, f)
            buf = io.StringIO()
            with mock.patch.object(qr_speed_map, "load_policy", return_value=(base_sha, ROUTE, [2.0, 2.5])), \
                    mock.patch.object(sys, "argv", ["speed", "--baseline", MAP54, "--src", src,
                                                    "--speed", "2.0", "--out", out]), \
                    redirect_stdout(buf):
                rc = qr_speed_map.main()
            self.assertEqual(rc, 0, buf.getvalue())
            with open(out, encoding="utf-8") as f:
                got = json.load(f)
            route_speeds = {str(o.get("Speed")) for o in got
                            if "StartNodeID" in o and "Speed" in o}
            self.assertIn("2", route_speeds)
            angle_out = {str(o.get("IdN")): o for o in got if "IdN" in o}
            angle_src = {str(o.get("IdN")): o for o in src_data if "IdN" in o}
            for tag in ("37", "38", "39", "53"):
                self.assertAlmostEqual(float(angle_out[tag]["RefRad"]), float(angle_src[tag]["RefRad"]), places=9)

    def test_rollback_refuses_clean_baseline_to_old_map(self):
        base_sha = qr_map_push._policy_baseline_sha()
        self.assertEqual(len(base_sha), 64)
        with tempfile.TemporaryDirectory() as td:
            hist = os.path.join(td, "map_history.jsonl")
            with open(hist, "w", encoding="utf-8") as f:
                f.write(json.dumps({"action": "push", "prev_id": "old46", "new_id": "clean54",
                                    "changes": [], "source_sha256": base_sha}) + "\n")
            with mock.patch.object(qr_map_push, "HISTORY_FILE", hist), \
                    mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "clean54"}), \
                    mock.patch.object(qr_map_push, "activate") as act:
                with self.assertRaisesRegex(ValueError, "策略基线"):
                    qr_map_push.rollback_last()
        act.assert_not_called()

    def test_set_tag_37_matches_vda_tag_not_internal_jtd_id(self):
        # 54 码图里 37 号节点内部 Id=236；允许集合按 VDA 码号管理，必须能改 37。
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "out.jtd")
            argv = ["push", "--dry-run", "--src", MAP54, "--baseline", MAP54,
                    "--set-tag", "37=89.7", "--out", out]
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", argv), redirect_stdout(buf):
                rc = qr_map_push.main()
            self.assertEqual(rc, 0, buf.getvalue())
            self.assertIn("VDA码 37", buf.getvalue())

    def test_set_tag_outside_allowed_is_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "out.jtd")
            argv = ["push", "--dry-run", "--src", MAP54, "--baseline", MAP54,
                    "--set-tag", "3=90.1", "--out", out]
            buf = io.StringIO()
            with mock.patch.object(sys, "argv", argv), redirect_stdout(buf):
                rc = qr_map_push.main()
            self.assertNotEqual(rc, 0)
            self.assertIn("allowed_tags", buf.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
