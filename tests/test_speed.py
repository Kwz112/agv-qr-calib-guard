#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""v3.3 分级限速与 speed-gate 阶段门禁回归测试（离线）。"""

import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from datetime import datetime
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

import qr_calibrate
import qr_map_push
import qr_speed_map

REPO_POLICY = os.path.join(TOOLS, "map_push_policy.json")
ROUTE = [str(x) for x in range(11, 21)]
BASE_SHA = "a" * 64


def make_stages():
    return {
        "S1": {"label": "1.0/1.5 基线", "max_speed_mps": 1.5, "allowed_speeds": [1.0, 1.5],
               "min_passes": 200, "require_journal": False, "require_journal_timestamps": False},
        "S2": {"label": "2.0/2.5", "max_speed_mps": 2.5, "allowed_speeds": [2.0, 2.5],
               "min_passes": 400, "require_journal": True, "require_journal_timestamps": True},
        "S3": {"label": "3.0", "max_speed_mps": 3.0, "allowed_speeds": [3.0],
               "min_passes": 600, "require_journal": True, "require_journal_timestamps": True},
        "S4": {"label": "3.5/4.0", "max_speed_mps": 4.0, "allowed_speeds": [3.5, 4.0],
               "min_passes": 800, "require_journal": True, "require_journal_timestamps": True},
    }


def make_policy(current="S1", sha=BASE_SHA, route=None, stages=None):
    return {
        "protected_tags": [],
        "speed_test": {
            "baseline_sha256": sha,
            "route_tags": list(route or ROUTE),
            "stage_policy": {
                "stage_order": ["S1", "S2", "S3", "S4"],
                "current_stage": current,
                "stages": stages or make_stages(),
            },
        },
    }


def stage_record(stage, speed, passed=True, sha=BASE_SHA, route=None):
    return {"stage": stage, "speed": float(speed), "passed": passed,
            "baseline_sha256": sha, "route_tags": list(route or ROUTE),
            "ts": "12:00:00"}


def make_rows(trips=30, speed=1500.0, route=None):
    tags = list(route or ROUTE)
    rows, t = [], 1797300000.0
    for trip in range(trips):
        seq = tags if trip % 2 == 0 else list(reversed(tags))
        for tag in seq:
            rows.append({"tag": tag, "t0": t, "t1": t + 0.04, "n": 3, "spd_max": speed,
                         "bx_max_abs": 10.0, "dwell": False})
            t += 0.53
        t += 6.0
    return rows


def write_jsonl(path, rows):
    with open(path, "w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")


class TestV33StagePolicy(unittest.TestCase):
    def setUp(self):
        self.td = tempfile.TemporaryDirectory()
        self.addCleanup(self.td.cleanup)
        self.policy = os.path.join(self.td.name, "policy.json")
        self.hist = os.path.join(self.td.name, "speed_gate_history.jsonl")
        self.patches = [
            mock.patch.object(qr_map_push, "POLICY_FILE", self.policy),
            mock.patch.object(qr_map_push, "STAGE_HISTORY_FILE", self.hist),
        ]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)

    def write_policy(self, current="S1", **kw):
        with open(self.policy, "w", encoding="utf-8") as f:
            json.dump(make_policy(current, **kw), f)

    def write_history(self, records):
        write_jsonl(self.hist, records)

    def test_repo_policy_defaults_to_s1_1p0_1p5(self):
        ctx = qr_map_push.load_stage_context(REPO_POLICY)
        self.assertEqual(ctx["stage_id"], "S1")
        self.assertEqual(ctx["stage"]["allowed_speeds"], [1.0, 1.5])
        self.assertEqual(ctx["stage"]["max_speed_mps"], 1.5)
        self.assertEqual(ctx["stage"]["min_passes"], 200)
        self.assertEqual(qr_speed_map.load_policy(REPO_POLICY)[2], [1.0, 1.5])
        self.assertEqual(qr_map_push.load_speed_rules(REPO_POLICY)[1], [1.0, 1.5])

    def test_stage_policy_rejects_fast_ceiling_and_mismatch(self):
        stages = make_stages()
        stages["S4"]["max_speed_mps"] = 4.5
        stages["S4"]["allowed_speeds"] = [4.5]
        self.write_policy(stages=stages)
        with self.assertRaises(ValueError):
            qr_map_push.load_stage_context()
        stages = make_stages()
        stages["S1"]["max_speed_mps"] = 2.0  # allowed max 1.5 != max
        self.write_policy(stages=stages)
        with self.assertRaises(ValueError):
            qr_map_push.load_stage_context()

    def test_s2_requires_both_s1_speeds(self):
        self.write_policy("S2")
        with self.assertRaisesRegex(ValueError, "S1@1, S1@1.5"):
            qr_map_push.load_stage_context()
        self.write_history([stage_record("S1", 1.0), stage_record("S1", 1.5)])
        ctx = qr_map_push.load_stage_context()
        self.assertEqual(ctx["stage_id"], "S2")
        self.assertEqual(ctx["stage"]["allowed_speeds"], [2.0, 2.5])
        self.assertEqual(qr_map_push.load_speed_rules()[1], [2.0, 2.5])

    def test_latest_failure_invalidates_previous_pass(self):
        self.write_policy("S2")
        self.write_history([stage_record("S1", 1.0), stage_record("S1", 1.5),
                            stage_record("S1", 1.5, passed=False)])
        with self.assertRaisesRegex(ValueError, "S1@1.5"):
            qr_map_push.load_stage_context()

    def test_s4_requires_all_prior_stages(self):
        self.write_policy("S4")
        records = [stage_record("S1", 1.0), stage_record("S1", 1.5),
                   stage_record("S2", 2.0), stage_record("S2", 2.5),
                   stage_record("S3", 3.0)]
        self.write_history(records)
        self.assertEqual(qr_map_push.load_stage_context()["stage_id"], "S4")
        self.write_history(records[:4])
        with self.assertRaisesRegex(ValueError, "S3@3"):
            qr_map_push.load_stage_context()

    def test_old_baseline_records_do_not_unlock_new_baseline(self):
        self.write_policy("S2", sha="b" * 64)
        self.write_history([stage_record("S1", 1.0), stage_record("S1", 1.5)])
        with self.assertRaises(ValueError):
            qr_map_push.load_stage_context()

    def test_corrupt_history_fails_closed(self):
        self.write_policy("S2")
        with open(self.hist, "w", encoding="utf-8") as f:
            f.write("{broken\n")
        with self.assertRaises(ValueError):
            qr_map_push.load_stage_context()

    def test_old_policy_still_capped_to_legacy_1p5(self):
        with open(self.policy, "w", encoding="utf-8") as f:
            json.dump({"speed_test": {"baseline_sha256": BASE_SHA, "route_tags": [1, 2],
                                      "allowed_speeds": [1.5, 2.0, 2.5]}}, f)
        self.assertEqual(qr_map_push.load_speed_rules()[1], [1.5])
        with self.assertRaises(ValueError):
            qr_speed_map.load_policy(self.policy)


class TestV33SpeedGateCli(unittest.TestCase):
    def setUp(self):
        self.td = tempfile.TemporaryDirectory()
        self.addCleanup(self.td.cleanup)
        self.policy = os.path.join(self.td.name, "policy.json")
        self.hist = os.path.join(self.td.name, "speed_gate_history.jsonl")
        self.samples = os.path.join(self.td.name, "samples.jsonl")
        self.journal = os.path.join(self.td.name, "qr_loc.log")
        self.patches = [
            mock.patch.object(qr_map_push, "POLICY_FILE", self.policy),
            mock.patch.object(qr_map_push, "STAGE_HISTORY_FILE", self.hist),
        ]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)

    def write_policy(self, current="S1"):
        with open(self.policy, "w", encoding="utf-8") as f:
            json.dump(make_policy(current), f, ensure_ascii=False)

    def write_samples(self, trips=30, speed=1500.0):
        write_jsonl(self.samples, make_rows(trips=trips, speed=speed))

    def write_journal(self, text):
        with open(self.journal, "w", encoding="utf-8") as f:
            f.write(text)

    def run_gate(self, *extra):
        argv = ["cal", "speed-gate", "--samples", self.samples] + list(extra)
        out = io.StringIO()
        with mock.patch.object(sys, "argv", argv), redirect_stdout(out):
            rc = qr_calibrate.main()
        return rc, out.getvalue()

    def history(self):
        if not os.path.exists(self.hist):
            return []
        with open(self.hist, encoding="utf-8") as f:
            return [json.loads(line) for line in f if line.strip()]

    def s1_records(self):
        write_jsonl(self.hist, [stage_record("S1", 1.0), stage_record("S1", 1.5)])

    def test_s1_pass_records_history_without_journal(self):
        self.write_policy("S1")
        self.write_samples(trips=30)
        rc, out = self.run_gate("--speed", "1.5")
        self.assertEqual(rc, 0, out)
        recs = self.history()
        self.assertEqual(len(recs), 1)
        self.assertTrue(recs[0]["passed"])
        self.assertEqual(recs[0]["stage"], "S1")
        self.assertEqual(recs[0]["speed"], 1.5)
        self.assertEqual(recs[0]["route_tags"], ROUTE)
        self.assertIn("samples_sha256", recs[0])
        self.assertIn("未提供 --qr-journal", out)

    def test_s1_rejects_speed_above_stage(self):
        self.write_policy("S1")
        self.write_samples(trips=30)
        rc, out = self.run_gate("--speed", "2.0")
        self.assertNotEqual(rc, 0)
        self.assertIn("不属于当前阶段", out)
        self.assertEqual(self.history(), [])

    def test_route_must_match_policy_exactly(self):
        self.write_policy("S1")
        self.write_samples(trips=30)
        rc, out = self.run_gate("--speed", "1.5", "--route", "11,12,13,14")
        self.assertNotEqual(rc, 0)
        self.assertIn("完全一致", out)
        self.assertEqual(self.history(), [])

    def test_s2_requires_prior_records_then_journal(self):
        self.write_policy("S2")
        self.write_samples(trips=40, speed=2000.0)
        rc, out = self.run_gate("--speed", "2.0")
        self.assertNotEqual(rc, 0)
        self.assertIn("S1@1, S1@1.5", out)
        self.s1_records()
        rc, out = self.run_gate("--speed", "2.0")
        self.assertNotEqual(rc, 0)
        self.assertIn("强制要求 --qr-journal", out)
        self.write_journal(
            "2026-12-15T10:00:00+0800 DataReceivedCallback : frame\n"
            "2026-12-15T10:07:00+0800 DataReceivedCallback : frame\n")
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertEqual(rc, 0, out)
        recs = self.history()
        self.assertEqual(recs[-1]["stage"], "S2")
        self.assertEqual(recs[-1]["journal_seconds"], 420.0)

    def test_s2_journal_requires_timestamps(self):
        self.write_policy("S2")
        self.s1_records()
        self.write_samples(trips=40, speed=2000.0)
        self.write_journal("DataReceivedCallback : no timestamp\n")
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertNotEqual(rc, 0)
        self.assertIn("时间戳", out)

    def test_s2_actual_span_prevents_minutes_dilution(self):
        self.write_policy("S2")
        self.s1_records()
        self.write_samples(trips=40, speed=2000.0)
        lines = ["2026-12-15T10:00:00+0800 CLEAR_CROSS_MAX_COUNT\n"]
        lines += ["2026-12-15T10:05:00+0800 CLEAR_CROSS_MAX_COUNT\n"] * 200
        lines.append("2026-12-15T10:07:00+0800 CLEAR_CROSS_MAX_COUNT\n")
        self.write_journal("".join(lines))
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal,
                                "--journal-minutes", "10000")
        self.assertNotEqual(rc, 0)
        self.assertIn("CLEAR_CROSS", out)
        self.assertEqual(self.history()[-1]["passed"], False)
        self.assertEqual(self.history()[-1]["journal_seconds"], 420.0)

    def test_journal_outside_sample_window_cannot_dilute_or_pass(self):
        self.write_policy("S2")
        self.s1_records()
        self.write_samples(trips=40, speed=2000.0)
        self.write_journal(
            "2026-12-16T12:00:00+0800 CLEAR_CROSS_MAX_COUNT\n"
            + "2026-12-16T12:05:00+0800 CLEAR_CROSS_MAX_COUNT\n" * 200
            + "2026-12-16T23:59:00+0800 CLEAR_CROSS_MAX_COUNT\n")
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertNotEqual(rc, 0)
        self.assertIn("时间戳", out)

    def test_short_fragments_do_not_demand_journal_coverage(self):
        self.write_policy("S2")
        self.s1_records()
        rows = make_rows(trips=40, speed=2000.0)
        late = 1797300000.0 + 1200.0
        rows += [{"tag": "20", "t0": late, "t1": late + 0.04, "n": 3, "spd_max": 500.0,
                  "bx_max_abs": 10.0, "dwell": False},
                 {"tag": "19", "t0": late + 0.5, "t1": late + 0.54, "n": 3, "spd_max": 500.0,
                  "bx_max_abs": 10.0, "dwell": False},
                 {"tag": "20", "t0": late + 1.0, "t1": late + 1.04, "n": 3, "spd_max": 500.0,
                  "bx_max_abs": 10.0, "dwell": False},
                 {"tag": "19", "t0": late + 1.5, "t1": late + 1.54, "n": 3, "spd_max": 500.0,
                  "bx_max_abs": 10.0, "dwell": False}]
        write_jsonl(self.samples, rows)
        self.write_journal(
            "2026-12-15T10:00:00+0800 frame\n2026-12-15T10:07:00+0800 frame\n")
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertEqual(rc, 0, out)
        self.assertEqual(self.history()[-1]["passed"], True)

    def test_multiple_sample_sessions_are_evaluated_separately(self):
        self.write_policy("S2")
        self.s1_records()
        first = make_rows(trips=40, speed=2000.0)
        second = make_rows(trips=40, speed=2000.0)
        for row in second:
            row["t0"] += 6 * 3600
            row["t1"] += 6 * 3600
        write_jsonl(self.samples, first + second)
        lines = ["2026-12-15T10:00:00+0800 frame\n",
                 "2026-12-15T16:00:00+0800 frame\n"]
        lines += ["2026-12-15T16:05:00+0800 CLEAR_CROSS_MAX_COUNT\n"] * 200
        lines.append("2026-12-15T16:07:00+0800 frame\n")
        self.write_journal("".join(lines))
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertEqual(rc, 2, out)
        self.assertIn("CLEAR_CROSS", out)

    def test_cross_midnight_sample_window_is_not_diluted(self):
        self.write_policy("S2")
        self.s1_records()
        start = datetime(2026, 12, 15, 23, 56, 0, tzinfo=qr_calibrate.TZ8).timestamp()
        rows = make_rows(trips=40, speed=2000.0)
        for row in rows:
            row["t0"] += start - 1797300000.0
            row["t1"] += start - 1797300000.0
        write_jsonl(self.samples, rows)
        lines = ["2026-12-15T23:57:00+0800 frame\n"]
        lines += ["2026-12-15T23:58:00+0800 CLEAR_CROSS_MAX_COUNT\n"] * 200
        lines.append("2026-12-16T00:03:00+0800 frame\n")
        self.write_journal("".join(lines))
        for extra in ([], ["--since", "23:50"], ["--until", "00:10"],
                      ["--since", "23:50", "--until", "00:10"]):
            rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal, *extra)
            self.assertEqual(rc, 2, (extra, out))
            self.assertIn("CLEAR_CROSS", out, extra)

    def test_s2_failure_records_and_blocks_pass_reuse(self):
        self.write_policy("S2")
        self.s1_records()
        self.write_samples(trips=10, speed=2000.0)  # 100 次不够 400
        self.write_journal(
            "2026-12-15T10:00:00+0800 frame\n2026-12-15T10:01:00+0800 frame\n")
        rc, out = self.run_gate("--speed", "2.0", "--qr-journal", self.journal)
        self.assertEqual(rc, 2)
        recs = self.history()
        self.assertEqual(recs[-1]["stage"], "S2")
        self.assertFalse(recs[-1]["passed"])
        self.assertIn("400", out)

    def test_min_passes_comes_from_stage(self):
        self.write_policy("S1")
        self.write_samples(trips=15)  # 150 < 200
        rc, out = self.run_gate("--speed", "1.5")
        self.assertEqual(rc, 2)
        self.assertIn("150 < 200", out)


if __name__ == "__main__":
    unittest.main(verbosity=2)
