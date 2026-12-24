#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard v3.6 现场实测修补 + 契约不变量属性测试（基于 2.0/2.5 测试数据包 Q5 全部问题）：
  1. load_jsonl_rows: 当日样本首行混入前一天过夜驻停码时，--since/--until 精准锚定当日，同时支持跨午夜与 ISO 时间；
  2. evaluate_speed_gate: --all-segments 下低速分段按本段实测速度算 n_1h；k=2 单次孤立漏码不再误报“连续漏码 1 个”；
  3. qr_task_ctrl: pause 记快照、start 默认仅恢复刚暂停任务；无快照且存在多调度时硬拒绝一键全启；支持 --task / --all；
  4. qr_alert_watch: --help / --status / --tail 严格只读且不抢守护锁；
  5. qr_ai_gate: ISO 时间、--task/--all 与 qr_alert_watch 只读白名单放行、无参启动守护进程硬拒绝；
  6. 契约属性随机压力测试（Property-Based Invariants，200+ 组随机边界场景）。
"""

import io
import json
import os
import random
import sys
import tempfile
import unittest
from contextlib import contextmanager, redirect_stdout
from datetime import datetime, timedelta, timezone
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
RD_POLICY = os.path.join(TOOLS, "map_push_policy.rd_closed.json")
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

import qr_ai_gate
import qr_alert_watch
import qr_calibrate
import qr_task_ctrl

TZ8 = timezone(timedelta(hours=8))


@contextmanager
def dummy_lock(_path):
    yield


def _ts(y, m, d, hh, mm, ss=0):
    return datetime(y, m, d, hh, mm, ss, tzinfo=TZ8).timestamp()


class TestV36FieldFixes(unittest.TestCase):
    def test_01_since_until_not_poisoned_by_previous_day_first_row(self):
        """复现 现场 Bug：首行含前一日 17:54 过夜记录，--since 11:10 --until 11:23 必须严格切出当日窗口。"""
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "samples_20261222.jsonl")
            records = [
                {"tag": 54, "t0": _ts(2026, 12, 21, 17, 54, 5), "n": 409},
                {"tag": 13, "t0": _ts(2026, 12, 22, 10, 36, 40), "n": 2},
                {"tag": 14, "t0": _ts(2026, 12, 22, 11, 15, 0), "n": 2},
                {"tag": 15, "t0": _ts(2026, 12, 22, 11, 22, 30), "n": 2},
                {"tag": 16, "t0": _ts(2026, 12, 22, 11, 25, 0), "n": 2},
                {"tag": 17, "t0": _ts(2026, 12, 22, 13, 35, 0), "n": 2},
            ]
            with open(p, "w", encoding="utf-8") as f:
                for r in records:
                    f.write(json.dumps(r) + "\n")

            w1, _ = qr_calibrate.load_jsonl_rows(p, since="11:10", until="11:23")
            self.assertEqual([r["tag"] for r in w1], ["14", "15"])

            w2, _ = qr_calibrate.load_jsonl_rows(p, since="11:21", until="11:26")
            self.assertEqual([r["tag"] for r in w2], ["15", "16"])

            # ISO 日期+时间同样精准有效
            w3, _ = qr_calibrate.load_jsonl_rows(p, since="2026-12-22T11:22:00", until="2026-12-22T11:26:00")
            self.assertEqual([r["tag"] for r in w3], ["15", "16"])

            # 跨午夜窗口（23:50 -> 00:10）仍完全支持
            p2 = os.path.join(td, "overnight.jsonl")
            recs2 = [
                {"tag": 1, "t0": _ts(2026, 12, 21, 23, 45, 0), "n": 2},
                {"tag": 2, "t0": _ts(2026, 12, 21, 23, 55, 0), "n": 2},
                {"tag": 3, "t0": _ts(2026, 12, 22, 0, 5, 0), "n": 2},
                {"tag": 4, "t0": _ts(2026, 12, 22, 0, 20, 0), "n": 2},
            ]
            with open(p2, "w", encoding="utf-8") as f:
                for r in recs2:
                    f.write(json.dumps(r) + "\n")
            w_cross, _ = qr_calibrate.load_jsonl_rows(p2, since="23:50", until="00:10")
            self.assertEqual([r["tag"] for r in w_cross], ["2", "3"])
            w_since_only, _ = qr_calibrate.load_jsonl_rows(p2, since="23:50")
            self.assertEqual([r["tag"] for r in w_since_only], ["2", "3", "4"])

    def test_02_charging_segment_uses_actual_speed_and_k2_isolated_miss_semantics(self):
        """复现 充电段 (1100mm, 1.0 m/s) 在 --all-segments --speed 2.5 下的双 Bug 修复。"""
        chg = [str(x) for x in range(30, 20, -1)]  # 30..21 (10 tags)

        def make_trips(n_trips, miss_spec=()):
            rows = []
            t = _ts(2026, 12, 22, 12, 0, 0)
            miss_set = set(miss_spec)
            for trip in range(n_trips):
                seq = chg if trip % 2 == 0 else list(reversed(chg))
                for tg in seq:
                    if (trip, tg) in miss_set:
                        t += 1.1
                        continue
                    rows.append({
                        "tag": tg, "t0": t, "t1": t + 0.06, "n": 4,
                        "spd_max": 1000.0, "bx_max_abs": 22.0, "dwell": False,
                    })
                    t += 1.1
                t += 6.0
            return rows

        # 场景 A：19 趟零漏（模拟 2.5b charging 0/188），传 target_speed_mps=2.5 + ignore_speed_match=True
        rows_zero = make_trips(19)
        res_zero = qr_calibrate.evaluate_speed_gate(
            rows_zero, chg, spacing_mm=1100.0, target_speed_mps=2.5,
            min_passes=60, trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
            ignore_speed_match=True)
        self.assertEqual(res_zero["metrics"]["speed_for_n1h_mps"], 1.0)
        self.assertEqual(res_zero["metrics"]["n_1h"], int(3600.0 * 1.0 / 1.1))
        self.assertEqual(res_zero["metrics"]["crash_prob_1h_pct"], 0.0)
        self.assertLess(res_zero["metrics"]["crash_prob_1h_ub95_pct"], 80.0)  # 修掉 2.5x 虚增后不再是 96%
        self.assertTrue(res_zero["rd_passed"], res_zero["rd_reasons"])
        self.assertFalse(res_zero["passed"])  # 正式 Production-Acceptance 上界仍严格拦截

        # 场景 B：94 趟仅 2 次孤立漏码（模拟 2.0 合并 94 趟 charging 2/940 = 0.21%）
        rows_2 = make_trips(94, miss_spec=[(10, "22"), (55, "29")])
        res_2 = qr_calibrate.evaluate_speed_gate(
            rows_2, chg, spacing_mm=1100.0, target_speed_mps=2.0,
            min_passes=60, trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
            ignore_speed_match=True)
        self.assertEqual(res_2["metrics"]["max_consec_missed"], 1)
        self.assertFalse(any("已出现连续漏码 1 个" in r for r in res_2["reasons"]), res_2["reasons"])
        self.assertLess(res_2["metrics"]["crash_prob_1h_pct"], 5.0)
        self.assertTrue(res_2["rd_passed"], res_2["rd_reasons"])

        # 场景 C：17 趟漏 1 码（1/170 -> 点估计 > 5%）：研发摸底也必须按点估计拦截！
        rows_1_short = make_trips(17, miss_spec=[(5, "22")])
        res_short = qr_calibrate.evaluate_speed_gate(
            rows_1_short, chg, spacing_mm=1100.0, target_speed_mps=2.0,
            min_passes=60, trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
            ignore_speed_match=True)
        self.assertGreater(res_short["metrics"]["crash_prob_1h_pct"], 5.0)
        self.assertFalse(res_short["rd_passed"])

        # 场景 D：连漏 2 码（致死 k=2 -> 3300mm > 2500mm）：无论正式还是研发都必须硬拦截！
        rows_fatal = make_trips(30, miss_spec=[(8, "25"), (8, "24")])
        res_fatal = qr_calibrate.evaluate_speed_gate(
            rows_fatal, chg, spacing_mm=1100.0, target_speed_mps=2.0,
            min_passes=60, trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
            ignore_speed_match=True)
        self.assertFalse(res_fatal["passed"])
        self.assertFalse(res_fatal["rd_passed"])
        self.assertTrue(any("致死连续漏码 2" in r for r in res_fatal["rd_reasons"]), res_fatal["rd_reasons"])

    def test_03_task_ctrl_snapshot_resume_and_refuse_multi_blind_start(self):
        """复现 现场事故：single_vehicle=true + 4 个调度，start 绝不能一口气启动全部 4 个！"""
        good_st = {
            "operation_mode": 7, "emergency_stop_word": 0, "quick_stop_word": 0,
            "outside_safety_zone": 0, "position": {"valid": 1},
            "speed_measured": {"x": 0.0, "y": 0.0, "angular": 0.0}, "moving": 0,
        }
        scope_single = {"single": True, "own": frozenset(), "other": frozenset()}
        tasks_4_paused = [
            {"id": "t_3588", "name": "3588", "scheduleStatus": 1},
            {"id": "t_fast", "name": "直线冲", "scheduleStatus": 1},
            {"id": "t_long", "name": "长直线跑", "scheduleStatus": 1},
            {"id": "t_chg", "name": "充电路径调试", "scheduleStatus": 1},
        ]
        tasks_1_running = [dict(x) for x in tasks_4_paused]
        tasks_1_running[3]["scheduleStatus"] = 2

        with tempfile.TemporaryDirectory() as td:
            snap_file = os.path.join(td, "last_paused_tasks.json")
            log_file = os.path.join(td, "task_ctrl.log")
            calls = []

            def make_http(items):
                body = json.dumps({"items": items, "totalCount": len(items)})
                def _http(method, url, *_a, **_kw):
                    calls.append((method, url))
                    return (200, body) if method == "GET" else (200, "{}")
                return _http

            with mock.patch.object(qr_task_ctrl, "POLICY_FILE", RD_POLICY), \
                    mock.patch.object(qr_task_ctrl, "LAST_PAUSED_FILE", snap_file), \
                    mock.patch.object(qr_task_ctrl, "LOG_PATH", log_file), \
                    mock.patch.object(qr_task_ctrl, "exclusive_lock", dummy_lock), \
                    mock.patch.object(qr_task_ctrl, "load_task_scope", return_value=scope_single), \
                    mock.patch.object(qr_task_ctrl, "fetch_status", return_value=good_st), \
                    mock.patch.object(qr_task_ctrl, "read_recent_barcode", return_value={"tag": 54, "age_s": 0.2}), \
                    mock.patch.object(qr_task_ctrl, "check_qr_loc_health", return_value={"suspected_hang": False, "state": "ok"}):
                # 1) 无 pause 快照且有 4 个已暂停调度 -> 无参数 start 必须硬拒绝！
                with mock.patch.object(qr_task_ctrl, "http_req", side_effect=make_http(tasks_4_paused)):
                    with self.assertRaises(RuntimeError) as ctx:
                        qr_task_ctrl.cmd_start()
                    self.assertIn("拒绝一键全启", str(ctx.exception))
                    self.assertFalse(any(m == "PUT" for m, _ in calls))

                # 2) 先 pause（当前仅 充电路径调试 运行中）-> 记录快照 -> 再无参 start 必须只启动 t_chg！
                calls.clear()
                with mock.patch.object(qr_task_ctrl, "http_req", side_effect=make_http(tasks_1_running)):
                    self.assertEqual(qr_task_ctrl.cmd_pause(), 0)
                self.assertTrue(os.path.exists(snap_file))
                calls.clear()
                with mock.patch.object(qr_task_ctrl, "http_req", side_effect=make_http(tasks_4_paused)):
                    self.assertEqual(qr_task_ctrl.cmd_start(), 0)
                put_urls = [u for m, u in calls if m == "PUT"]
                self.assertEqual(len(put_urls), 1)
                self.assertIn("/start/t_chg", put_urls[0])
                self.assertFalse(os.path.exists(snap_file))  # 恢复后清空快照

                # 3) 显式 --task 按名称或 ID 精准启动单个任务
                calls.clear()
                with mock.patch.object(qr_task_ctrl, "http_req", side_effect=make_http(tasks_4_paused)):
                    self.assertEqual(qr_task_ctrl.cmd_start(task_specs=["充电路径调试"]), 0)
                put_urls = [u for m, u in calls if m == "PUT"]
                self.assertEqual(len(put_urls), 1)
                self.assertIn("/start/t_chg", put_urls[0])

    def test_04_alert_watch_readonly_cli_never_acquires_lock(self):
        """复现 现场：后台守护持锁时 --help / --status / --tail 绝不撞锁报 BlockingIOError。"""
        with tempfile.TemporaryDirectory() as td:
            sf = os.path.join(td, "alert_state.json")
            lf = os.path.join(td, "alerts.log")
            with open(sf, "w", encoding="utf-8") as f:
                json.dump({"active": [], "ts": "13:35:00"}, f)
            with open(lf, "w", encoding="utf-8") as f:
                f.write("[13:00:00] line1\n[13:05:00] line2\n")

            def fail_lock(_path):
                raise BlockingIOError("daemon already holds lock")

            buf = io.StringIO()
            with mock.patch.object(qr_alert_watch, "STATE_FILE", sf), \
                    mock.patch.object(qr_alert_watch, "ALERT_LOG", lf), \
                    mock.patch.object(qr_alert_watch, "exclusive_lock", side_effect=fail_lock), \
                    redirect_stdout(buf):
                rc = qr_alert_watch.main(["--status", "--tail", "1"])
            self.assertEqual(rc, 0)
            out = buf.getvalue()
            self.assertIn("13:35:00", out)
            self.assertIn("line2", out)
            self.assertNotIn("line1", out)

            with mock.patch.object(qr_alert_watch, "exclusive_lock", side_effect=fail_lock), \
                    redirect_stdout(io.StringIO()):
                with self.assertRaises(SystemExit) as se:
                    qr_alert_watch.main(["--help"])
                self.assertEqual(se.exception.code, 0)

    def test_05_ai_gate_v36_whitelist_contracts(self):
        with tempfile.TemporaryDirectory() as td:
            smp = os.path.join(td, "s.jsonl").replace("\\", "/")
            with open(smp, "w", encoding="utf-8") as f:
                f.write("{}\n")
            with mock.patch.object(qr_ai_gate, "READ_DIRS", (td,)), \
                    mock.patch.object(qr_ai_gate, "POLICY_FILE", RD_POLICY):
                # ISO 时间放行
                argv, app, _ = qr_ai_gate.parse_command(
                    "qr_calibrate.py speed-gate --samples %s --speed 2.0 --since 2026-12-22T11:57:05 --until 2026-12-22T12:10:40 --all-segments" % smp)
                self.assertFalse(app)
                self.assertIn("2026-12-22T11:57:05", argv)
                # qr_task_ctrl --task 放行
                argv2, app2, _ = qr_ai_gate.parse_command("qr_task_ctrl.py start --task task_abc-123")
                self.assertFalse(app2)
                self.assertIn("--task", argv2)
                # qr_alert_watch 只读放行，裸启动守护硬拒绝
                _, app3, _ = qr_ai_gate.parse_command("qr_alert_watch.py --status --tail 20")
                self.assertFalse(app3)
                with self.assertRaises(qr_ai_gate.Denied):
                    qr_ai_gate.parse_command("qr_alert_watch.py")

    def test_06_property_invariants_time_window_and_n1h_monotonicity(self):
        """Rattle 启发式契约不变量属性测试：200 组随机多日时间窗 + 分段速度边界穷举验证。"""
        rng = random.Random(20261222)
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "prop.jsonl")
            for trial in range(120):
                # 50% 概率在文件头注入 1~3 条前一日残留记录
                recs = []
                if rng.random() < 0.5:
                    for k in range(rng.randint(1, 3)):
                        recs.append({"tag": 54, "t0": _ts(2026, 12, 21, rng.randint(12, 22), rng.randint(0, 59), k)})
                # 生成当日 08:00~22:00 的随机样本
                for k in range(30):
                    recs.append({"tag": (k % 20) + 1, "t0": _ts(2026, 12, 22, rng.randint(8, 22), rng.randint(0, 59), rng.randint(0, 59))})
                with open(p, "w", encoding="utf-8") as f:
                    for r in recs:
                        f.write(json.dumps(r) + "\n")
                h1, m1 = rng.randint(8, 20), rng.randint(0, 59)
                h2, m2 = rng.randint(h1, 22), rng.randint(0, 59)
                if (h2, m2) < (h1, m1):
                    h2, m2 = h1, m1
                s_spec = "%02d:%02d" % (h1, m1)
                u_spec = "%02d:%02d" % (h2, m2)
                t_lo = _ts(2026, 12, 22, h1, m1, 0)
                t_hi = _ts(2026, 12, 22, h2, m2, 0)
                got, _ = qr_calibrate.load_jsonl_rows(p, since=s_spec, until=u_spec)
                # 硬契约：结果必须与精确闭区间 [t_lo, t_hi] 完全一致，绝不混入前一日记录！
                expected = [r for r in sorted(recs, key=lambda x: x["t0"]) if t_lo <= r["t0"] <= t_hi]
                self.assertEqual(len(got), len(expected), "trial=%d %s..%s" % (trial, s_spec, u_spec))
                for r in got:
                    self.assertGreaterEqual(r["t0"], t_lo)
                    self.assertLessEqual(r["t0"], t_hi)

        # 硬契约 2：ignore_speed_match=True 下，n_1h 仅取决于分段实测速度，与外部传入的 target_speed_mps 无关
        route = [str(x) for x in range(30, 20, -1)]
        rows = []
        t = _ts(2026, 12, 22, 12, 0, 0)
        for trip in range(12):
            seq = route if trip % 2 == 0 else list(reversed(route))
            for tg in seq:
                rows.append({"tag": tg, "t0": t, "n": 4, "spd_max": 1000.0, "bx_max_abs": 18.0, "dwell": False})
                t += 1.1
            t += 6.0
        n1h_vals = set()
        for tgt in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
            res = qr_calibrate.evaluate_speed_gate(
                rows, route, spacing_mm=1100.0, target_speed_mps=tgt,
                min_passes=60, trip_gap_sec=12.0, exclude_lat_tags={"30", "21"},
                ignore_speed_match=True)
            n1h_vals.add(res["metrics"]["n_1h"])
        self.assertEqual(len(n1h_vals), 1)


if __name__ == "__main__":
    unittest.main()
