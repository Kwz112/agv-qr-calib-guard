#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard v3.0 极简铁笼版 — 离线自动化门禁与回归测试套件

逐条验证 长期现场实测积累的暴露的所有真实 Bug 均已被代码彻底封死：
  1. 绝不误读恒为 0 的 speed 字段（只读 speed_measured）
  2. 订单未清空 / 不在码上时强硬拒绝重启
  3. 动态电子围栏 auto_from_vda_map 自动放行 37~46 扩展走廊并拦截窄通道/充电桩
  4. 动态地图拓扑自动识别端点 46 及全部拐角码（不写死 {1,10,11,20}）
  5. RefRad=90° 时 bx/by 真符号转换 dy=+bx（与车头 0°/180° 无关）
  6. 地图硬锁拦截：锯齿 Y（如 38=473->37=452->11=470）、基线 Y 篡改、RefRad 清零、改角 >1.5°、批量 >3 码
  7. qr_code_location 假死告警触发且禁止自动回码盲跑
  8. v3.0 qr_collector 同时产出 dev_med 与 bx_med/by_med
  9. qr_safe_recover 内置 5 工况 2D 物理仿真全 PASS
"""

import hashlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import nullcontext, redirect_stdout
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
sys.path.insert(0, TOOLS)

import qr_ai_approve
import qr_ai_gate
import qr_alert_watch
import qr_calibrate
import qr_camera
import qr_collector
import qr_map_push
import qr_speed_map
import qr_safe_recover
import qr_safe_restart
import qr_status
import agv_common


class TestRestart(unittest.TestCase):
    def test_busy_restart_lock_blocks_recovery_and_missing_health_blocks_restart(self):
        from contextlib import nullcontext
        r = qr_safe_recover
        with mock.patch.object(sys, "argv", ["recover", "--enable-rd-auto-recover"]), \
                mock.patch.object(r, "log_msg"), mock.patch.object(r.signal, "signal"), \
                mock.patch.object(r, "exclusive_lock", side_effect=[nullcontext(), BlockingIOError()]) as lock, \
                mock.patch.object(r, "_run") as control:
            self.assertNotEqual(r.main(), 0)
            self.assertEqual(lock.call_args.args[0], "/run/agv-qr-restart.lock")
            control.assert_not_called()
        with mock.patch("subprocess.run", side_effect=OSError()):
            self.assertTrue(agv_common.check_qr_loc_health()["suspected_hang"])
        with mock.patch.object(qr_status, "fetch_status", return_value=dict(position=self.st["position"])):
            self.assertFalse(qr_status.collect_snapshot()["ok"])

    def setUp(self):
        self.st = {"moving": False, "speed_measured": dict(x=0, y=0, w=0),
                   "position": dict(x=5, y=2, angle_deg=180, valid=1),
                   "vda_path": dict(order_id=None, nodes=[]), "operation_mode": 7,
                   "outside_safety_zone": False, "quick_stop_word": 0, "emergency_stop_word": 0}
        self.bc = {"tag": 18, "age_s": 0.1}
        self.running = (200, '{"items":[{"id":"a","scheduleStatus":2}]}')
        self.empty = (200, '{"items":[]}')

    def run_restart(self, replies, samples, *args, hang=False):
        from contextlib import ExitStack, nullcontext
        with ExitStack() as ctx:
            def patch(name, **kw):
                return ctx.enter_context(mock.patch.object(qr_safe_restart, name, **kw))
            ctx.enter_context(mock.patch.object(sys, "argv", ["restart", *args]))
            ctx.enter_context(mock.patch("time.sleep"))
            patch("log")
            patch("exclusive_lock", return_value=nullcontext())
            patch("check_qr_loc_health", return_value=dict(suspected_hang=hang, note="hang"))
            patch("load_task_scope", return_value={"single": True, "own": frozenset(), "other": frozenset()})
            patch("read_recent_barcode", return_value=self.bc)
            patch("fetch_status", side_effect=samples)
            self.http = patch("http_req", side_effect=replies)
            self.restart_cmd = ctx.enter_context(mock.patch("subprocess.run"))
            self.restart_cmd.return_value.returncode = 0
            return qr_safe_restart.main()

    def test_no_restart_on_unknown_tasks_pause_failure_hang_or_stale_code(self):
        for replies in ([(0, "")], [(200, "[]")], [self.running, (500, "")]):
            self.assertNotEqual(self.run_restart(replies, []), 0)
            self.restart_cmd.assert_not_called()
        self.assertNotEqual(self.run_restart([], [], hang=True), 0)
        self.http.assert_not_called()
        self.assertFalse(qr_safe_restart.check_preflight(self.st, dict(self.bc, age_s=3.01))[0])
        self.assertNotEqual(self.run_restart([self.running], [], "--dry-run"), 0)
        self.http.assert_called_once()

    def test_interruption_resets_streak_and_rechecks_before_restart(self):
        moving = dict(self.st, moving=True)
        samples = [self.st, self.st, None, self.st, self.st, self.st, moving]
        self.assertNotEqual(self.run_restart([self.empty, self.empty], samples), 0)
        self.restart_cmd.assert_not_called()
        with mock.patch.object(qr_status, "fetch_status", side_effect=[self.st, None]), mock.patch("time.sleep"):
            self.assertFalse(qr_status.collect_snapshot(True)["ok"])

    def test_never_resume_by_default_or_after_unsafe_status(self):
        replies = [self.running, (204, ""), self.empty]
        self.assertEqual(self.run_restart(replies, [self.st] * 5), 0)
        self.restart_cmd.assert_called_once()
        unsafe = dict(self.st, emergency_stop_word=1)
        self.assertEqual(self.run_restart(replies, [self.st] * 4 + [unsafe], "--resume"), 3)
        self.assertEqual(self.run_restart(replies + [(204, "")], [self.st] * 5, "--resume"), 0)
        self.assertTrue(self.http.call_args.args[1].endswith("/start/a"))


class TestCollector(unittest.TestCase):
    def test_dwell_bounded_while_preserving_count(self):
        out = []
        parser = qr_collector.Parser(out.append)
        for i in range(1000):
            parser.feed_line("state %.3f" % (100 + i * 0.02))
            parser.feed_line("guidance 0 0 0 0 0 4656 462 90 0 0 0.45")
            parser.feed_line("barcode 1 16 0 -18.0 5.0")
        self.assertLessEqual(len(parser.pass_obj.devs), qr_collector.DWELL_BLOCKS + 1)
        parser.close()
        self.assertEqual(out[0]["n"], 1000)
        self.assertTrue(out[0]["dwell"])
        self.assertFalse(out[0]["straight"])

    def test_corrupt_state_overlong_and_partial_lines(self):
        with tempfile.TemporaryDirectory() as td, mock.patch.object(qr_collector, "OUT_DIR", td):
            with open(os.path.join(td, "state.json"), "w") as f:
                f.write('{"bad":{"offset":-1},"worse":[]}')
            state = qr_collector.load_state()
            self.assertEqual(state, {})
            path = os.path.join(td, "vehicle")
            with open(path, "wb") as f:
                f.write(b"x" * 65536 + b"state 99\nstate nan\nbarcode 1 inf 0\nstate 123")
            parser = qr_collector.Parser(lambda row: None)
            with mock.patch.object(qr_collector, "log_files", return_value=[path]):
                qr_collector.scan_once(state, parser, False)
                self.assertIsNone(parser.cur_ts)
                with open(path, "ab") as f:
                    f.write(b".5\n")
                qr_collector.scan_once(state, parser, False)
                self.assertEqual(parser.cur_ts, 123.5)


class TestTelemetry(unittest.TestCase):
    def test_measured_profile_unchanged_and_template_disabled(self):
        import hashlib
        with open(os.path.join(TOOLS, "web_control_profile.json"), "rb") as f:
            raw = f.read()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),
                         "65340b73df1a1f7b39ee562065f37412253175b2320d776b3ebdc12eb3375905")
        self.assertEqual(qr_safe_recover.profile_template(),
                         dict(json.loads(raw), verified=False, watchdog_tested=False))

    def test_false_success_oversized_body_and_duplicate_keys(self):
        import io
        for data in (b'{"ok":false}', b'{"ok":', b'<html>', b'\xff', b'x' * (4 * 1024 * 1024 + 1)):
            response = io.BytesIO(data)
            response.getcode = lambda: 200
            with mock.patch("urllib.request.urlopen", return_value=response):
                self.assertEqual(agv_common.http_req("POST", "http://localhost/")[0], 0)
            self.assertTrue(response.closed)
        body = '{"position":{"valid":1},"moving":true,"moving":false}'
        with mock.patch.object(agv_common, "http_req", return_value=(200, body)):
            self.assertIsNone(agv_common.fetch_status())

    def test_vda_units_invalid_pose_and_duplicate_nodes(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "map")
            a = {"nodeId": "01", "x": 20, "y": 10}
            for b in (dict(a, nodeId=1), dict(a, nodeId=2, theta="inf"), dict(a, nodeId=2, x=None)):
                with open(path, "w") as f:
                    json.dump([a, b], f)
                with self.assertRaises(ValueError):
                    agv_common.load_vda_nodes_and_edges(path)
            with open(path, "w") as f:
                json.dump([a, dict(a, nodeId=2, x=820)], f)
            nodes, _ = agv_common.load_vda_nodes_and_edges(path)
            self.assertEqual(nodes[0]["x_mm"], 20)
        self.assertTrue(math.isfinite(agv_common.wrap_rad(1e300)))

    def test_unavailable_fence_fails_closed(self):
        with open(os.path.join(TOOLS, "web_control_profile.json"), encoding="utf-8") as f:
            cfg = json.load(f)["safety"]
        for nodes in (None, [], [{}], [{"x_mm": 9000, "y_mm": 1000}], [{"x_mm": float("nan"), "y_mm": 1}]):
            self.assertFalse(agv_common.check_geofence(0, 0, cfg, nodes)[0])
        nodes = [{"x_mm": 0, "y_mm": 0}]
        for bad in (None, {}, dict(cfg, exclude_zones_mm=[]), dict(cfg, arena_bounds_mm={"enabled": False})):
            self.assertFalse(agv_common.check_geofence(0, 0, bad, nodes)[0])

    def test_invalid_speed_or_unknown_order_cannot_pass(self):
        for speed in ({}, {"x": 0, "y": 0}, {"x": False, "y": 0, "w": 0},
                      {"x": 0, "y": [], "w": 0}, {"x": 0, "y": 0, "w": float("nan")}):
            self.assertFalse(agv_common.is_stopped({"moving": False, "speed_measured": speed}))
        for path in ({}, [], {"order_id": None}, {"nodes": []},
                     {"order_id": None, "nodes": [None]}, {"order_id": "", "nodes": [{"traversed": "false"}]}):
            self.assertTrue(agv_common.active_order_info({"vda_path": path})["has_active"])

    def test_status_bad_json_and_invalid_nested_fields(self):
        for body in ("[", "[]", "null", '{"position":[]}', '{"position":{"valid":"0"}}',
                     '{"position":{"valid":1,"x":NaN}}', '{"position":{"valid":1},"quick_stop_word":"0"}'):
            with mock.patch.object(agv_common, "http_req", return_value=(200, body)):
                self.assertIsNone(agv_common.fetch_status())

    def test_network_failure_closes_response(self):
        import io
        import urllib.error
        url = "http://localhost/"
        for error in (TimeoutError(), ConnectionResetError(), urllib.error.URLError("offline")):
            with mock.patch("urllib.request.urlopen", side_effect=error) as request:
                self.assertEqual(agv_common.http_req("PUT", url)[0], 0)
                request.assert_called_once()
        fp = io.BytesIO(b"broken")
        err = urllib.error.HTTPError(url, 503, "offline", {}, fp)
        with mock.patch("urllib.request.urlopen", side_effect=err):
            self.assertEqual(agv_common.http_req("GET", url), (503, "broken"))
        self.assertTrue(fp.closed)

    def test_reply_drained_and_truncated_content_length_rejected(self):
        import http.client
        import io
        for length, expected in ((2, 200), (3, 0)):
            sock = mock.Mock()
            sock.makefile.return_value = io.BytesIO(
                b"HTTP/1.1 200 OK\r\nContent-Length: %d\r\n\r\n{}" % length)
            response = http.client.HTTPResponse(sock)
            response.begin()
            with mock.patch("urllib.request.urlopen", return_value=response):
                self.assertEqual(agv_common.http_req("GET", "http://localhost/")[0], expected)
            self.assertTrue(sock.makefile.return_value.closed)

    def test_schedules_require_complete_list(self):
        self.assertEqual(agv_common.parse_scheduled_tasks('{"items":[]}'), [])
        for body in ("", "[]", "{}", '{"items":[null]}', '{"items":[],"totalCount":1}',
                     '{"items":[{"id":"a","scheduleStatus":"2"}]}'):
            self.assertIsNone(agv_common.parse_scheduled_tasks(body))

    def test_malformed_or_stale_barcode_does_not_unlock(self):
        lines = ["state 100", "barcode 1 inf 0", "barcode 1 16 0 NaN 1",
                 "barcode 1 16 0 ? 1", "state bad", "barcode 1 16 0 1 2"]
        self.assertIsNone(agv_common.parse_recent_barcode_lines(lines, 100))
        self.assertIsNone(agv_common.parse_recent_barcode_lines(["state 96", "barcode 1 1 0"], 100))
        with mock.patch.object(agv_common, "read_log_tail", side_effect=OSError()):
            self.assertIsNone(agv_common.read_recent_barcode())
            with self.assertRaises(OSError):
                agv_common.read_recent_barcode(strict=True)

    def test_log_rotation_partial_line_and_empty_barcode_window(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "alerts.log")
            for i in range(10):
                agv_common.append_log(path, "1234567", max_bytes=16)
            self.assertCountEqual(os.listdir(td), ["alerts.log", "alerts.log.1"])
            self.assertLessEqual(os.path.getsize(path), 16)
            with open(path, "wb") as f:
                f.write(b"x" * 300000 + b"\nstate 100\nbarcode 1 18 0 5 2")
            self.assertEqual(agv_common.read_log_tail(path, 400), ["state 100"])
        st = {"position": {"valid": 1}, "speed_measured": dict(x=500, y=0, w=0)}
        health = qr_alert_watch.inspect_recent_barcodes([], 100)
        self.assertIn("moving_no_barcode", dict(qr_alert_watch.evaluate(st, health, missing_s=5)))
        self.assertNotIn("moving_no_barcode", dict(qr_alert_watch.evaluate(st, health, missing_s=2)))


class TestRecovery(unittest.TestCase):
    def test_invalid_barcode_and_lost_telemetry(self):
        bc = qr_alert_watch.inspect_recent_barcodes([
            "state 100", "barcode 1 inf 0 42 3", "barcode 1 3 0 nan -4",
            "state 300", "barcode 1 3 0 55 1", "state broken", "barcode 1 3 0 55 1",
        ], 101)
        self.assertIsNone(bc["last_bc_ts"])
        self.assertEqual(bc["crit_frames"], 0)
        self.assertEqual(qr_alert_watch.evaluate({"position": []})[0][0], "no_telemetry")

    def test_trip_latched_if_disk_write_fails(self):
        with tempfile.TemporaryDirectory() as td:
            enable = os.path.join(td, "enable")
            open(enable, "w").close()
            calls = []
            sup = qr_alert_watch.AutoRecoverSupervisor(
                enable_flag=enable, tripped_flag=os.path.join(enable, "unwritable"),
                debounce_ticks=1, runner_fn=lambda: (calls.append(1) or (11, "aborted")),
                notify_fn=lambda _: None)
            st = {"outside_safety_zone": True, "emergency_stop_word": 0}
            for mode in (None, 6, "7", 7, 7, 7):
                sup.step(dict(st, operation_mode=mode), now_ts=100)
            self.assertEqual(calls, [1])
            self.assertTrue(sup.snapshot(100)["tripped"])

    def test_atomic_json_preserves_previous_state(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "state.json")
            agv_common.write_json_atomic(path, {"valid": True})
            with self.assertRaises(ValueError):
                agv_common.write_json_atomic(path, {"value": float("nan")})
            self.assertEqual(os.listdir(td), ["state.json"])
            with open(path, encoding="utf-8") as f:
                self.assertEqual(json.load(f), {"valid": True})

    def test_recovery_lock_exclusive_and_released(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "lock")
            if os.name == "nt":
                with self.assertRaises(OSError), agv_common.exclusive_lock(path):
                    self.fail("无 flock 支持不能启动实车控制")
                return
            with agv_common.exclusive_lock(path):
                with self.assertRaises(BlockingIOError), agv_common.exclusive_lock(path):
                    self.fail("第二进程不可获得同一把锁")
            with agv_common.exclusive_lock(path):
                pass


    def test_recovery_history_fail_closed(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "history")
            bump = qr_safe_recover.check_and_bump_budget
            self.assertEqual(bump(1, path, True), (True, 1))
            self.assertEqual(bump(1, path, True), (False, 1))
            for bad in ("[", "{}", "[NaN]", "[1e500]", "[true]"):
                with open(path, "w") as f:
                    f.write(bad)
                self.assertFalse(bump(1, path, True)[0])
            self.assertFalse(bump(1, td, True)[0])

    def test_failed_lock_or_release_never_presses_new_key(self):
        from unittest.mock import patch
        with open(os.path.join(TOOLS, "web_control_profile.json"), encoding="utf-8") as f:
            ctrl = qr_safe_recover.WebControlAdapter(json.load(f))
        with patch.object(qr_safe_recover, "log_msg"), patch.object(
                qr_safe_recover, "http_req", return_value=(0, "timeout")) as req:
            self.assertFalse(ctrl.send_vel(0.03, 0.0))
            req.assert_called_once()
            self.assertTrue(req.call_args.args[1].endswith("/lock"))
            ctrl._active_keys.add("2")
            with patch.object(ctrl, "acquire_lock", return_value=True):
                self.assertFalse(ctrl.send_vel(0.03, 0.0))
            self.assertEqual(req.call_count, 2)
            self.assertFalse(req.call_args.args[2]["pressed"])


    def test_loop_aborts_before_move_on_status_loss_or_fence(self):
        from unittest.mock import Mock
        with open(os.path.join(TOOLS, "web_control_profile.json"), encoding="utf-8") as f:
            cfg = json.load(f)["safety"]
        target = {"x_mm": 6000, "y_mm": 462}
        normal = {"operation_mode": 6, "emergency_stop_word": 0}
        for st, x, y, sends in ((None, 6200, 462, 0), ({}, 6200, 462, 0),
                                (dict(normal, operation_mode=7), 6200, 462, 0),
                                (normal, 8100, 910, 0), (normal, 6200, 462, 1)):
            ctrl = Mock(profile={})
            ctrl.send_vel.return_value = False
            result = qr_safe_recover.run_recovery_loop(
                ctrl, lambda: (x, y, 0), lambda: None, lambda: st, target, 0, cfg, nodes=[target])
            self.assertFalse(result["ok"])
            self.assertEqual(ctrl.send_vel.call_count, sends)
            ctrl.stop_burst.assert_called_with(3)

    def test_simulated_reader_uses_tag_frame(self):
        for yaw in (0, math.pi):
            sim = qr_safe_recover._SimWorld(12, -27, yaw, 0, 0, 0, 0, 0)
            bc = sim.get_barcode()
            self.assertEqual((bc["bx"], bc["by"]), (-27, -12))


    def test_pause_or_order_failure_aborts_without_cancelling_other_vehicles(self):
        from unittest.mock import patch
        st = {"outside_safety_zone": True, "vda_path": {"order_id": "own", "nodes": []}}
        with patch.object(qr_safe_recover, "log_msg"), patch.object(
                qr_safe_recover, "http_req") as req:
            req.side_effect = [(200, '[]'), (200, '{"items":[{"id":"x","scheduleStatus":2}]}'),
                               (0, "timeout"), (200, '[{"id":"other","taskStatus":2}]')]
            with patch.object(qr_safe_recover, "load_task_scope",
                              return_value={"single": True, "own": frozenset(), "other": frozenset()}):
                for _ in range(2):
                    with self.assertRaises(RuntimeError):
                        qr_safe_recover.pause_scheduled_tasks()
            with self.assertRaises(RuntimeError):
                qr_safe_recover.cancel_faulted_orders(st)
            self.assertNotIn("DELETE", [call.args[0] for call in req.call_args_list])


    def test_watchdog_respects_geofence_and_does_not_take_control(self):
        from argparse import Namespace
        from unittest.mock import patch
        args = Namespace(dry_run=False, enable_rd_auto_recover=True, max_dist_mm=1200,
                         test_watchdog=True, vda_map="unused",
                         profile=os.path.join(TOOLS, "web_control_profile.json"))
        st = {"operation_mode": 7, "emergency_stop_word": 0, "outside_safety_zone": True,
              "speed_measured": {"x": 0, "y": 0, "w": 0},
              "position": {"x": 8000, "y": 1500, "angle_deg": 90, "valid": 0}}
        nodes = [{"id": "12", "x_mm": 7200, "y_mm": 800}]
        r = qr_safe_recover
        with patch.object(r, "log_msg"), patch.object(r, "fetch_status", return_value=st), \
                patch.object(r, "load_vda_nodes_mm", return_value=nodes), \
                patch.object(r, "read_recent_barcode", return_value=None), \
                patch.object(r, "check_qr_loc_health", return_value={"suspected_hang": False}), \
                patch.object(r, "http_req") as req:
            self.assertEqual(r._run(args), 15)
            args.dry_run = True
            self.assertEqual(r._run(args), 15)
            req.assert_not_called()


    def test_control_cleanup_after_status_loss_and_success(self):
        from argparse import Namespace
        from unittest.mock import patch
        r = qr_safe_recover
        args = Namespace(dry_run=False, enable_rd_auto_recover=True, max_dist_mm=1200,
                         test_watchdog=False, no_rollback=True, allow_safe_restart=False,
                         resume_sched_on_success=True, vda_map=__file__,
                         profile=os.path.join(TOOLS, "web_control_profile.json"))
        st = {"operation_mode": 7, "emergency_stop_word": 0, "outside_safety_zone": True,
              "quick_stop_word": 0, "moving": False, "vda_path": {"order_id": None, "nodes": []},
              "speed_measured": {"x": 0, "y": 0, "w": 0},
              "position": {"x": 6000, "y": 462, "angle_deg": 0, "valid": 1}}
        manual = dict(st, operation_mode=6)
        nodes = [{"id": "18", "x_mm": 6000, "y_mm": 462}]
        for lost in (True, False):
            # 启动检查 3 次 + 等待空闲 3 次 + 接管前 1 次 + 解除快停前 1 次
            samples = [st] * 8 + ([None] if lost else [manual] * 4 + [dict(st, outside_safety_zone=False)])
            with patch.object(r, "log_msg"), patch.object(r, "fetch_status", side_effect=samples), \
                    patch.object(r, "load_vda_nodes_mm", return_value=nodes), \
                    patch.object(r, "read_recent_barcode", return_value={"tag": 18}), \
                    patch.object(r, "check_qr_loc_health", return_value={"suspected_hang": False}), \
                    patch.object(r, "check_and_bump_budget", return_value=(True, 1)), \
                    patch.object(r, "pause_scheduled_tasks", return_value=["paused"]), \
                    patch.object(r, "record_recovery_window") as window, \
                    patch.object(r, "STABLE_LOCK_SEC", 0), patch.object(r.time, "sleep"), \
                    patch.object(r, "http_req", return_value=(200, "")) as req:
                if lost:
                    with self.assertRaises(RuntimeError):
                        r._run(args)
                else:
                    self.assertEqual(r._run(args), 0)
                urls = [c.args[1] for c in req.call_args_list]
                self.assertEqual(sum(u.endswith("/unlock") for u in urls), 1)
                self.assertTrue(any(u.endswith("/api/control") for u in urls))
                self.assertEqual(any("/start/" in u for u in urls), not lost)
                self.assertEqual(window.call_args.args[2], "failed" if lost else "success")


    def test_key_speed_mixing_uses_conservative_shared_percent(self):
        with open(os.path.join(TOOLS, "web_control_profile.json"), "r", encoding="utf-8") as f:
            profile = json.load(f)
        adapter = qr_safe_recover.WebControlAdapter(profile)
        with mock.patch.object(adapter, "acquire_lock", return_value=True), \
                mock.patch.object(qr_safe_recover, "http_req", return_value=(200, "")) as req:
            self.assertTrue(adapter.send_vel(0.04, 0.08))
        speeds = {}
        for call in req.call_args_list:
            payload = call.args[2]
            if payload.get("pressed"):
                speeds[payload["key"]] = payload["speed"]
        self.assertEqual(speeds["8"], 4)
        self.assertEqual(speeds["4"], 4)
        self.assertLessEqual(speeds["8"] / profile["velocity_cmd"]["percent_per_mps"] + 1e-9,
                             profile["safety"]["max_linear_mps"])
        adapter2 = qr_safe_recover.WebControlAdapter(profile)
        with mock.patch.object(adapter2, "acquire_lock", return_value=True), \
                mock.patch.object(qr_safe_recover, "http_req", return_value=(200, "")) as req2:
            self.assertTrue(adapter2.send_vel(0.0, 0.08))
        speeds2 = {c.args[2]["key"]: c.args[2]["speed"] for c in req2.call_args_list
                   if c.args[2].get("pressed")}
        self.assertEqual(speeds2["4"], 14)

    def test_recovery_rollback_uses_verified_activation(self):
        with mock.patch.object(qr_safe_recover, "log_msg"), \
                mock.patch.object(qr_map_push, "assert_vehicle_idle") as idle, \
                mock.patch.object(qr_map_push, "baseline_map_id", return_value="map-1"), \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "map-1"}, {"id": "bad"}]), \
                mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "bad"}), \
                mock.patch.object(qr_map_push, "record_history") as hist, \
                mock.patch.object(qr_map_push, "activate") as act, \
                mock.patch.object(qr_map_push, "force_push", return_value=0) as push:
            qr_safe_recover.rollback_map_if_specified("map-1")
            qr_safe_recover.rollback_map_if_specified("")
        self.assertEqual(idle.call_count, 2)  # 换图前 + 目标确认后、切换前
        act.assert_called_once_with("map-1")
        self.assertEqual(hist.call_args.args[:2], ("bad", "map-1"))
        self.assertEqual(hist.call_args.kwargs["action"], "rollback")
        push.assert_called_once_with("DEMO-AGV-01")
        with mock.patch.object(qr_safe_recover, "log_msg"), \
                mock.patch.object(qr_map_push, "assert_vehicle_idle"), \
                mock.patch.object(qr_map_push, "baseline_map_id", return_value="map-1"), \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "map-1"}]), \
                mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "map-1"}), \
                mock.patch.object(qr_map_push, "switch_map"), \
                mock.patch.object(qr_map_push, "activate"), \
                mock.patch.object(qr_map_push, "force_push", return_value=1):
            with self.assertRaises(RuntimeError):
                qr_safe_recover.rollback_map_if_specified("map-1")

    def test_recovery_rollback_rejects_non_baseline_target(self):
        with mock.patch.object(qr_safe_recover, "log_msg"), \
                mock.patch.object(qr_map_push, "assert_vehicle_idle"), \
                mock.patch.object(qr_map_push, "baseline_map_id", return_value="baseline-id"), \
                mock.patch.object(qr_map_push, "map_items", return_value=[{"id": "baseline-id"}, {"id": "other"}]), \
                mock.patch.object(qr_map_push, "switch_map") as switch:
            with self.assertRaises(RuntimeError):
                qr_safe_recover.rollback_map_if_specified("other")
        switch.assert_not_called()

def make_corridor_jtd(y_overrides=None, rad_overrides=None):
    """构造含 46..37..11..20、1..10 环线及 21..36 窄通道/充电桩的仿真 .jtd 地图。"""
    y_overrides = y_overrides or {}
    rad_overrides = rad_overrides or {}
    items = []

    def add_node(jid, tag, x, y):
        items.append({
            "Id": str(jid),
            "IdN": str(tag),
            "LocationX": str(x),
            "LocationY": str(y_overrides.get(tag, y)),
            "RefRad": str(rad_overrides.get(tag, math.pi / 2.0)),
        })

    # 扩展走廊 46..37 (X=-7456..-256, Y=462)
    for i, tag in enumerate(range(46, 36, -1)):
        add_node(247 - i, tag, -7456 + i * 800, 462)
    # 主直道 11..20 (X=656..7856, Y=462)
    for i, tag in enumerate(range(11, 21)):
        add_node(tag, tag, 656 + i * 800, 462)
    # 南侧直道 旁路环线 (X=656..7856, Y=-338, jtdId=1..10)
    for i, tag in enumerate(range(10, 0, -1)):
        add_node(i + 1, tag, 656 + i * 800, -338)
    # 窄通道与充电桩节点 (X=8300..17100, Y=1600..4900)
    add_node(157, 22, 8300, 1600)
    add_node(158, 24, 10500, 1600)
    add_node(168, 33, 17100, 4900)

    # 连边（46..37..11..20，11-10，20-1，旁路环线）
    id_by_tag = {int(o["IdN"]): o["Id"] for o in items}

    def add_edge(t1, t2):
        items.append({
            "StartNodeID": id_by_tag[t1],
            "EndNodeID": id_by_tag[t2],
            "Speed": "2.0",
        })

    top = list(range(46, 36, -1)) + list(range(11, 21))
    for a, b in zip(top, top[1:]):
        add_edge(a, b)
    bot = list(range(10, 0, -1))
    for a, b in zip(bot, bot[1:]):
        add_edge(a, b)
    add_edge(11, 10)
    add_edge(20, 1)
    return items


class TestMaps(unittest.TestCase):
    def test_null_baseline_never_behaves_as_omitted(self):
        with tempfile.TemporaryDirectory() as td:
            baseline = os.path.join(td, "baseline.jtd")
            with open(baseline, "w", encoding="utf-8") as f:
                f.write("null")
            with self.assertRaises(ValueError):
                qr_map_push.load_jtd(baseline)

    def test_map_negative_ack_and_conflicting_coordinates(self):
        with mock.patch("builtins.print"):
            for body in ('{"success":false}', '{"ok":false}', '{"error":"abort"}', "false", "<html>", "{"):
                with mock.patch.object(qr_map_push, "http", return_value=(200, body)):
                    self.assertNotEqual(qr_map_push.force_push("test"), 0)
            with mock.patch.object(qr_map_push, "http", return_value=(204, "")):
                self.assertEqual(qr_map_push.force_push("test"), 0)

    def test_map_activation_polls_after_activate(self):
        with mock.patch("builtins.print"), \
                mock.patch.object(qr_map_push, "http", return_value=(200, "true")), \
                mock.patch.object(qr_map_push, "get_active_map", side_effect=[None, {"id": "m1"}]), \
                mock.patch.object(qr_map_push, "remote_active_map", return_value=None), \
                mock.patch.object(qr_map_push.time, "sleep"):
            qr_map_push.activate("m1")
        with tempfile.TemporaryDirectory() as td:
            vda = os.path.join(td, "vda.json")
            with open(vda, "w", encoding="utf-8") as f:
                json.dump({"nodes": [{"nodeId": "18", "x": 0.656, "y": 0.462}]}, f)
            with self.assertRaises(ValueError):
                qr_map_push.resolve_tag_to_jtd_id(make_corridor_jtd(), "18", vda)

    def test_long_corridor_solver_matches_original_dense_system(self):
        import qr_calibrate
        delta, bias = qr_calibrate.solve_corridor_prior(
            list("abcdef"), dict(zip("abcdef", [1, -0.1, 0.6, 1.1, -0.35, 0.01])))
        self.assertAlmostEqual(bias, 0.2865811421928359, places=10)
        expected = [0.06261204812, -0.27387945557, -0.03037094874, 0.68884079911, 0.07805254856, -0.11029366313]
        for t, value in zip("abcdef", expected):
            self.assertAlmostEqual(delta[t], value, places=9)
        tags = range(2000)
        delta, bias = qr_calibrate.solve_corridor_prior(tags, dict.fromkeys(tags, 0.2))
        self.assertAlmostEqual(bias, 0.2)
        self.assertLess(max(map(abs, delta.values())), 1e-8)
        _, risk = qr_calibrate.lateral_risk_mm(["a"], {"a": 1.5}, {"a": 1200.0})
        self.assertGreater(risk, 25)

    def test_calibration_rotated_windows_bad_rows_and_disconnected_samples(self):
        import qr_calibrate
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            path, samples, src = (os.path.join(td, name) for name in ("windows", "samples", "src.jtd"))
            for suffix, ts in ((".1", 1), ("", 11)):
                with open(path + suffix, "w", encoding="utf-8") as f:
                    json.dump({"t_start": ts, "t_end": ts + 1}, f)
            with open(src, "w", encoding="utf-8") as f:
                json.dump(make_corridor_jtd(), f)
            with open(samples, "w", encoding="utf-8") as f:
                f.write('null\n{bad\n{"t":null}\n{"t":3,"tag":10}\n{"t":11,"tag":10}\n')
                for t in (13, 14, 16, 17):
                    for _ in range(8):
                        f.write(json.dumps({"t": 60, "tag": t, "dev_med": 0.2, "straight": True}) + "\n")
            windows = qr_calibrate.load_exclude_windows(path)
            rows, excluded = qr_calibrate.load_jsonl_rows(samples, exclude_windows=windows)
            self.assertEqual((len(rows), excluded), (32, 2))
            argv = ["cal", "angles", "--samples", samples, "--jtd", src, "--exclude-windows", path]
            for extra in ([], ["--max-step", "nan"], ["--corridors", "13,14,16"]):
                with patch.object(sys, "argv", argv + extra), patch("builtins.print"), \
                        patch.object(qr_calibrate, "solve_corridor_prior") as solver:
                    self.assertNotEqual(qr_calibrate.main(), 0)
                    solver.assert_not_called()

    def test_map_cli_locks_and_offline_modes(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td, patch.object(qr_map_push, "http") as http:
            src, out = (os.path.join(td, f) for f in ("src.jtd", "out.jtd"))
            with open(src, "w", encoding="utf-8") as f:
                json.dump(make_corridor_jtd(), f)
            for opts in (["--set-tag", "18=nan"], ["--set-tag", "18=89", "--set-tag", "018=88"],
                         ["--set-tag", "11=89"], ["--set-tag", "19=89"], ["--out", src],
                         ["--max-angle-delta", "2"], ["--max-tags", "4"], ["--allow-y-kink"],
                         ["--override-angle-cap"], ["--rollback"], ["--activate", "x"], ["--force-push", "x"],
                          ["--set-speed", "2.0"], ["--set-tag", "12=89"]):
                argv = ["push", "--dry-run", "--src", src, "--out", out, "--vda-map", ""] + opts
                with patch.object(sys, "argv", argv), patch("builtins.print"), patch("sys.stderr"):
                    try:
                        rc = qr_map_push.main()
                    except SystemExit as exc:
                        rc = exc.code
                    self.assertNotEqual(rc, 0, opts)
                    self.assertFalse(os.path.exists(out))
            http.assert_not_called()

    def test_map_network_failures_and_invalid_json(self):
        from unittest.mock import patch
        for body in ("invalid", "null", '{"items":[null]}', '{"items":[{"id":"x","isActive":"false"}]}'):
            with patch.object(qr_map_push, "http", return_value=(200, body)):
                self.assertIsNone(qr_map_push.get_active_map())
                self.assertIsNone(qr_map_push.find_map("a"))
        before = {"id": "old", "isActive": True}
        new = {"id": "new", "name": "checked"}
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "src.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(make_corridor_jtd(), f)
            argv = ["push", "--src", src, "--name", "checked", "--baseline", src]
            listing = lambda *maps: (200, json.dumps({"items": maps}))
            replies = [listing(before), (200, '"/a.jtd"'), (204, ""), listing(before, new),
                       (200, ""), listing(dict(new, status=1)), (0, "timeout")]
            history = os.path.join(td, "history")
            with open(src, "rb") as f:
                sha = hashlib.sha256(f.read()).hexdigest()
            with patch.object(sys, "argv", argv), patch.object(qr_map_push, "HISTORY_FILE", history), \
                    patch.object(qr_map_push, "_policy_baseline_sha", return_value=sha), \
                    patch.object(qr_map_push, "exclusive_lock", side_effect=lambda _p: nullcontext()), \
                    patch.object(qr_map_push, "assert_vehicle_idle") as idle, \
                    patch.object(qr_map_push, "http", side_effect=replies) as http, patch("builtins.print"):
                self.assertNotEqual(qr_map_push.main(), 0)
                self.assertEqual(http.call_count, len(replies))
                self.assertEqual(idle.call_count, 2)  # 上传前、激活前各一次
            with open(history, encoding="utf-8") as f:
                self.assertEqual(json.load(f)["prev_id"], "old")

    def test_duplicate_dangling_and_nonfinite_jtd(self):
        for key, value in (("Id", "246"), ("IdN", "045"), ("LocationY", "nan"),
                           ("RefRad", float("inf")), ("LocationX", None)):
            data = make_corridor_jtd()
            data[0][key] = value
            self.assertFalse(qr_map_push.audit_jtd_safety(data)[0], key)
            with self.assertRaises(ValueError):
                agv_common.parse_jtd(data)
        data = make_corridor_jtd()
        data[-1]["StartNodeID"] = "missing"
        for invalid in (None, {}, [], data, [{"IdN": 1, "LocationX": 2}]):
            self.assertFalse(qr_map_push.audit_jtd_safety(invalid)[0])
        clean = make_corridor_jtd()
        self.assertFalse(qr_map_push.audit_jtd_safety(clean, make_corridor_jtd({38: 463}))[0])

    def test_oblique_corridor_and_missing_edges(self):
        line = [{"Id": str(i), "IdN": str(i), "LocationX": 600 * i,
                 "LocationY": -600 * i, "RefRad": math.pi / 2} for i in range(7)]
        edges = [{"StartNodeID": str(i), "EndNodeID": str(i + 1)} for i in range(6)]
        for data in (line, line + edges):
            topo = agv_common.infer_map_topology(*agv_common.parse_jtd(data))
            self.assertEqual(topo["corridors"], [["1", "2", "3", "4", "5"]])
            self.assertEqual(topo["corner_tags"], {0, 6})
            self.assertTrue(qr_map_push.audit_jtd_safety(data)[0])
        line[3]["LocationY"] += 25
        self.assertFalse(qr_map_push.audit_jtd_safety(line + edges)[0])
        for i, n in enumerate(line):
            n["LocationY"] = 20 if i == 0 else 0
        for data in (line, line + edges[1:]):
            ok, errors, _ = qr_map_push.audit_jtd_safety(data)
            self.assertFalse(ok)
            self.assertIn("锯齿 Y", str(errors))


    def test_branch_through_nodes_are_straight_and_unprotected_when_internal(self):
        items = []
        # 上干道 A-B-C-D-E-F（C 为内部带支路节点），C 向下接 H-I-J
        xy = {"A": (0, 0), "B": (1000, 0), "C": (2000, 0), "D": (3000, 0),
              "E": (4000, 0), "F": (5000, 0), "H": (2000, -1000),
              "I": (2000, -2000), "J": (2000, -3000)}
        for i, tag in enumerate(xy):
            x, y = xy[tag]
            items.append({"Id": str(i + 1), "IdN": tag, "LocationX": x,
                          "LocationY": y, "RefRad": math.pi / 2})
        ids = {o["IdN"]: o["Id"] for o in items}
        for a, b in (("A", "B"), ("B", "C"), ("C", "D"), ("D", "E"), ("E", "F"),
                     ("C", "H"), ("H", "I"), ("I", "J")):
            items.append({"StartNodeID": ids[a], "EndNodeID": ids[b], "Speed": "1"})
        nodes, edges = agv_common.parse_jtd(items)
        topo = agv_common.infer_map_topology(nodes, edges)
        protected = topo["corner_ids"] | topo["turn_neighbors"]
        self.assertIn("C", topo["straight_ids"])
        self.assertNotIn("C", topo["corner_ids"])
        self.assertNotIn("C", protected)
        self.assertIn(["B", "C", "D", "E"], topo["corridors"])

    def test_audit_angle_lock_vs_baseline_and_write_requires_baseline(self):
        from unittest.mock import patch
        clean = make_corridor_jtd()
        within = make_corridor_jtd(rad_overrides={18: math.radians(89.0)})
        ok, errs, _ = qr_map_push.audit_jtd_safety(within, baseline_data=clean)
        self.assertTrue(ok, errs)
        bad = make_corridor_jtd(rad_overrides={18: math.radians(84.0)})
        ok, errs, _ = qr_map_push.audit_jtd_safety(bad, baseline_data=clean)
        self.assertFalse(ok)
        self.assertTrue(any("RefRad" in e for e in errs))
        four = make_corridor_jtd(rad_overrides={t: math.radians(89.0) for t in (15, 16, 17, 18)})
        ok, errs, _ = qr_map_push.audit_jtd_safety(four, baseline_data=clean)
        self.assertFalse(ok)
        self.assertTrue(any("码数" in e for e in errs))
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "src.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(clean, f)
            with patch.object(sys, "argv", ["push", "--src", src, "--name", "no-base"]), \
                    patch.object(qr_map_push, "http") as http, patch("builtins.print"), \
                    patch("sys.stderr"):
                with self.assertRaises(SystemExit):
                    qr_map_push.main()
                http.assert_not_called()

    def test_active_map_accepts_live_status_two(self):
        only = {"id": "live", "name": "live", "status": 2}
        self.assertEqual(qr_map_push.get_active_map([only]), only)
        self.assertEqual(qr_map_push.get_active_map([{"id": "old", "isActive": True}]),
                         {"id": "old", "isActive": True})
        self.assertIsNone(qr_map_push.get_active_map([only, dict(only, id="other")]))

class TestV3Guardrails(unittest.TestCase):
    def test_camera_ranges_payload_and_safe_gate(self):
        cfg = {"gain": 80, "brightness": 35, "strobe_shift": 0, "exposure_time": 80,
               "video_udp_host2": "", "video_udp_port2": 8889, "decode_mode": "single"}
        self.assertEqual(qr_camera.runtime_values(cfg),
                         {"gain": 80, "brightness": 35, "strobe_shift": 0, "exposure_time": 80})
        self.assertTrue(qr_camera._valid_value("gain", 80))
        self.assertFalse(qr_camera._valid_value("gain", 8))
        self.assertFalse(qr_camera._valid_value("brightness", float("nan")))
        payload = qr_camera.build_payload(cfg, qr_camera.runtime_values(cfg))
        self.assertEqual(payload["video_udp_port2"], 8889)
        self.assertEqual(payload["decode_mode"], "single")
        st = {"operation_mode": 7, "moving": False,
              "speed_measured": {"x": 0, "y": 0, "angular": 0}, "vda_path": None,
              "position": {"valid": 1}, "emergency_stop_word": 0, "quick_stop_word": 0}
        page = json.dumps({"items": [], "totalCount": 0})
        with mock.patch.object(qr_camera, "fetch_status", return_value=st), \
                mock.patch.object(qr_camera, "read_recent_barcode", return_value={"tag": 20, "age_s": 0.1}), \
                mock.patch.object(qr_camera, "check_qr_loc_health", return_value={"suspected_hang": False}), \
                mock.patch.object(qr_camera, "http_req", return_value=(200, page)):
            self.assertTrue(qr_camera.safe_gate())
        moving = dict(st, speed_measured={"x": 100, "y": 0, "angular": 0})
        with mock.patch.object(qr_camera, "fetch_status", return_value=moving), \
                mock.patch.object(qr_camera, "read_recent_barcode", return_value={"tag": 20, "age_s": 0.1}), \
                mock.patch.object(qr_camera, "check_qr_loc_health", return_value={"suspected_hang": False}), \
                mock.patch.object(qr_camera, "http_req", return_value=(200, page)):
            with self.assertRaises(RuntimeError):
                qr_camera.safe_gate()

    def test_speed_map_changes_only_route_edge_speed(self):
        def add_edge(items, ids, a, b, speed):
            for x, y in ((a, b), (b, a)):
                items.append({"StartNodeID": ids[x], "EndNodeID": ids[y], "Speed": speed})
        items = []
        xy = {"A": (0, 0), "B": (1000, 0), "C": (2000, 0), "D": (1000, -1000)}
        for i, tag in enumerate(xy):
            x, y = xy[tag]
            items.append({"Id": str(i + 1), "IdN": tag, "LocationX": x,
                          "LocationY": y, "RefRad": math.pi / 2})
        ids = {o["IdN"]: o["Id"] for o in items}
        add_edge(items, ids, "A", "B", "1")
        add_edge(items, ids, "B", "C", "1")
        add_edge(items, ids, "B", "D", "0.5")
        new, changed = qr_speed_map.generate_speed_map(items, ["A", "B", "C"], [1.0, 1.5], 1.5)
        self.assertEqual(changed, 4)
        by_tag = {o["IdN"]: o for o in new if "IdN" in o}
        for tag in ("A", "B", "C"):
            self.assertEqual(by_tag[tag]["RefRad"], math.pi / 2)
        route_speeds = []
        branch_speeds = []
        for o in new:
            if "StartNodeID" not in o:
                continue
            pair = tuple(sorted((o["StartNodeID"], o["EndNodeID"])))
            if pair in (("1", "2"), ("2", "3")):
                route_speeds.append(o["Speed"])
            elif pair == ("2", "4"):
                branch_speeds.append(o["Speed"])
        self.assertEqual(route_speeds, ["1.5"] * 4)
        self.assertEqual(branch_speeds, ["0.5", "0.5"])
        with self.assertRaises(ValueError):
            qr_speed_map.generate_speed_map(items, ["A", "B", "C"], [1.0, 1.5], 1.4)
        with self.assertRaises(ValueError):
            qr_speed_map.generate_speed_map(items, ["A", "B", "Z"], [1.0, 1.5], 1.5)

    def test_speed_policy_rejects_speed_above_cap(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "policy.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"speed_test": {"baseline_sha256": "a" * 64,
                                         "route_tags": [1, 2], "allowed_speeds": [3.0]}}, f)
            with self.assertRaises(ValueError):
                qr_speed_map.load_policy(path)

    def test_00_live_speed_measurement_accepts_angular_field(self):
        st = {"speed_measured": {"x": 250.0, "y": 10.0, "angular": 0.2}}
        mag, (vx, vy, w) = agv_common.real_speed_mmps(st)
        self.assertAlmostEqual(mag, math.hypot(250.0, 10.0))
        self.assertAlmostEqual(w, 0.2)
        self.assertIsNone(agv_common.real_speed_mmps({"speed_measured": {"x": 0, "y": 0}})[0])
        self.assertAlmostEqual(
            agv_common.real_speed_mmps({"speed_measured": {"x": 0, "y": 0, "w": 0.05}})[1][2],
            0.05)

    def test_00b_live_null_vda_path_is_known_empty_order(self):
        info = agv_common.active_order_info({"vda_path": None})
        self.assertTrue(info["known"])
        self.assertFalse(info["has_active"])
        missing = agv_common.active_order_info({})
        self.assertFalse(missing["known"])
        self.assertTrue(missing["has_active"])

    def test_01_never_trusts_dead_speed_field(self):
        # 复现 重大 Bug："speed": 0 但真实 "speed_measured.x": 2500 mm/s！
        flying_st = {
            "speed": 0,
            "speed_measured": {"x": 2500.0, "y": 10.0, "w": 0.0},
            "moving": True,
            "position": {"x": 4000, "y": 462, "angle_deg": 0.0, "valid": 1},
            "vda_path": {"order_id": None, "nodes": []},
        }
        mag, _ = agv_common.real_speed_mmps(flying_st)
        self.assertGreater(mag, 2400.0)
        self.assertFalse(agv_common.is_stopped(flying_st))
        ok, reasons = qr_safe_restart.check_preflight(flying_st, {"tag": 16, "age_s": 0.2})
        self.assertFalse(ok)
        self.assertTrue(any("speed_measured" in r for r in reasons))

    def test_02_restart_blocks_active_order_and_off_code(self):
        stopped_with_order = {
            "speed": 0,
            "speed_measured": {"x": 0.0, "y": 0.0, "w": 0.0},
            "moving": False,
            "position": {"x": 7856, "y": 462, "angle_deg": 0.0, "valid": 1},
            "vda_path": {"order_id": "ord-999", "nodes": [{"id": "20", "traversed": False}]},
        }
        ok, reasons = qr_safe_restart.check_preflight(stopped_with_order, {"tag": 20, "age_s": 0.5})
        self.assertFalse(ok)
        self.assertTrue(any("未完成订单" in r for r in reasons))

        # 订单清空但不在码上 -> 仍拒绝
        stopped_no_order = dict(stopped_with_order)
        stopped_no_order["vda_path"] = {"order_id": None, "nodes": []}
        ok2, reasons2 = qr_safe_restart.check_preflight(stopped_no_order, None)
        self.assertFalse(ok2)
        self.assertTrue(any("不在码上" in r for r in reasons2))

        # 全部满足 -> 放行
        ok3, _ = qr_safe_restart.check_preflight(stopped_no_order, {"tag": 20, "age_s": 0.5})
        self.assertTrue(ok3)

    def test_03_dynamic_geofence_covers_37_to_46_and_blocks_aisle(self):
        with open(os.path.join(TOOLS, "web_control_profile.json"), "r", encoding="utf-8") as f:
            prof = json.load(f)
        safety_cfg = prof["safety"]
        with tempfile.NamedTemporaryFile("w", suffix=".jtd", delete=False, encoding="utf-8") as tf:
            json.dump(make_corridor_jtd(), tf)
            jtd_path = tf.name
        try:
            nodes, _ = agv_common.load_jtd_nodes_and_edges(jtd_path)
        finally:
            os.remove(jtd_path)

        # 新扩展走廊 46 (-7456, 462) 与 38 (-1056, 462) 必须放行！
        ok46, msg46 = agv_common.check_geofence(-7456.0, 462.0, safety_cfg, nodes=nodes)
        self.assertTrue(ok46, msg46)
        ok38, msg38 = agv_common.check_geofence(-1056.0, 462.0, safety_cfg, nodes=nodes)
        self.assertTrue(ok38, msg38)

        # 窄通道与充电桩必须硬拦截！
        ok_aisle, _ = agv_common.check_geofence(10500.0, 1600.0, safety_cfg, nodes=nodes)
        self.assertFalse(ok_aisle)
        ok_dock, _ = agv_common.check_geofence(17009.0, 4515.0, safety_cfg, nodes=nodes)
        self.assertFalse(ok_dock)

    def test_04_dynamic_topology_detects_endpoint_46_and_corners(self):
        with tempfile.NamedTemporaryFile("w", suffix=".jtd", delete=False, encoding="utf-8") as tf:
            json.dump(make_corridor_jtd(), tf)
            jtd_path = tf.name
        try:
            nodes, edges = agv_common.load_jtd_nodes_and_edges(jtd_path)
        finally:
            os.remove(jtd_path)
        topo = agv_common.infer_map_topology(nodes, edges)
        # 端点 46 与真正转弯 1, 10, 20 必须全自动识别；11 是带下支路的直通路口
        for expected in (1, 10, 20, 46):
            self.assertIn(expected, topo["corner_tags"])
        self.assertIn("11", topo["straight_ids"])
        self.assertIn("11", topo["turn_neighbors"])
        # 直行内部码 15, 38 不应在拐角集合里
        self.assertNotIn(15, topo["corner_tags"])
        self.assertNotIn(38, topo["corner_tags"])
        self.assertGreaterEqual(len(topo["corridors"]), 2)

    def test_05_true_sign_tag_frame_to_world_dxy(self):
        # 经 66,340 帧证实：RefRad=90° 时 dx=-by, dy=+bx（与 0°/180° 无关）
        dx, dy = agv_common.tag_frame_to_world_dxy(-27.5, -10.0, math.pi / 2.0)
        self.assertAlmostEqual(dx, 10.0, places=4)
        self.assertAlmostEqual(dy, -27.5, places=4)

    def test_06_map_push_hard_locks(self):
        clean = make_corridor_jtd()
        ok, errs, _ = qr_map_push.audit_jtd_safety(clean, baseline_data=clean)
        self.assertTrue(ok, errs)

        # (a) 复现 锯齿 Y 事故：38=473 -> 37=452 -> 11=470 与 15=448 -> 16=467 -> 18=444
        sawtooth = make_corridor_jtd(y_overrides={38: 473, 37: 452, 11: 470, 15: 448, 16: 467, 18: 444})
        ok_saw, errs_saw, _ = qr_map_push.audit_jtd_safety(sawtooth)
        self.assertFalse(ok_saw)
        self.assertTrue(any("锯齿 Y" in e for e in errs_saw))

        # (b) 复现基线 Y 篡改（即使单码改 5mm 也拦截）
        y_mod = make_corridor_jtd(y_overrides={16: 468})
        ok_y, errs_y, _ = qr_map_push.audit_jtd_safety(y_mod, baseline_data=clean)
        self.assertFalse(ok_y)
        self.assertTrue(any("LocationY" in e for e in errs_y))

        # (c) 复现现场地图编辑器清零 RefRad Bug
        zeroed = make_corridor_jtd(rad_overrides={18: 0.0})
        ok_z, errs_z, _ = qr_map_push.audit_jtd_safety(zeroed)
        self.assertFalse(ok_z)
        self.assertTrue(any("RefRad" in e for e in errs_z))

        # (d) CLI 硬锁：单码改角 >1.5° 与批量 >3 码均拒绝
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "clean.jtd")
            out = os.path.join(td, "out.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(clean, f)
            r_big = subprocess.run(
                [sys.executable, os.path.join(TOOLS, "qr_map_push.py"),
                 "--src", src, "--out", out, "--set-tag", "18=87.0", "--dry-run"],
                capture_output=True, text=True,
            )
            self.assertNotEqual(r_big.returncode, 0)

            r_many = subprocess.run(
                [sys.executable, os.path.join(TOOLS, "qr_map_push.py"),
                 "--src", src, "--out", out,
                 "--set-tag", "15=89.5", "--set-tag", "16=89.5",
                 "--set-tag", "17=89.5", "--set-tag", "18=89.5", "--dry-run"],
                capture_output=True, text=True,
            )
            self.assertNotEqual(r_many.returncode, 0)

            r_ok = subprocess.run(
                [sys.executable, os.path.join(TOOLS, "qr_map_push.py"),
                 "--src", src, "--out", out, "--baseline", src,
                 "--set-tag", "18=89.0", "--dry-run"],
                capture_output=True, text=True,
            )
            self.assertEqual(r_ok.returncode, 0, r_ok.stdout + r_ok.stderr)

    def test_07_qr_loc_hang_alert_and_supervisor_block(self):
        st = {
            "position": {"x": 4000, "y": 462, "valid": 1},
            "outside_safety_zone": True,
            "quick_stop_word": 0,
            "emergency_stop_word": 0,
            "operation_mode": 7,
            "speed_measured": {"x": 0, "y": 0, "w": 0},
        }
        hang = {"service": "active", "cpu_pct": 118.0, "br100_age_s": 42.0,
                "suspected_hang": True, "note": "qr_code_location 疑似假死"}
        alerts = qr_alert_watch.evaluate(st, None, loc_health=hang)
        codes = [c for c, _ in alerts]
        self.assertIn("qr_loc_hang", codes)

        with tempfile.TemporaryDirectory() as td:
            ef = os.path.join(td, "ENABLE")
            tf = os.path.join(td, "TRIPPED")
            open(ef, "w").close()
            called = []
            sup = qr_alert_watch.AutoRecoverSupervisor(
                enable_flag=ef, tripped_flag=tf,
                runner_fn=lambda: (called.append(1) or (0, "ok")),
                notify_fn=lambda _m: None,
            )
            sup.step(st, loc_health=hang, now_ts=100.0)
            sup.step(st, loc_health=hang, now_ts=102.0)
            sup.step(st, loc_health=hang, now_ts=104.0)
            self.assertEqual(len(called), 0, "定位进程假死时严禁盲目启动 6 模式自动寻码")

    def test_08_unified_collector_captures_dev_and_bx_by(self):
        out = []
        p = qr_collector.Parser(out.append)
        for i in range(4):
            t = 1797300000.0 + i * 0.02
            p.feed_line("state %.3f" % t)
            p.feed_line("guidance 0 0 0 0 0 4656 462 90 0 0 0.45")
            p.feed_line("LeftWheel 0 0 0 0 1500")
            p.feed_line("RightWheel 0 0 0 0 1510")
            p.feed_line("barcode 1 16 %d -18.0 5.0" % int(t * 1000))
        p.feed_line("state %.3f" % (1797300000.0 + 1.0))
        p.close()
        self.assertEqual(len(out), 1)
        rec = out[0]
        self.assertEqual(rec["tag"], 16)
        self.assertTrue(rec["straight"])
        self.assertAlmostEqual(rec["dev_med"], 0.45, places=2)
        self.assertAlmostEqual(rec["bx_med"], -18.0, places=1)
        self.assertAlmostEqual(rec["by_med"], 5.0, places=1)

    def test_09_recover_builtin_kinematics_simulation(self):
        rc = qr_safe_recover.run_builtin_simulations()
        self.assertEqual(rc, 0)


class TestInstaller(unittest.TestCase):
    def test_preflight_rollback_and_second_install(self):
        """把所有目标定向到临时目录。仅模拟权限、flock 和 systemd，真实执行文件替换。"""
        import shutil
        from pathlib import Path

        if os.name == "nt":
            self.skipTest("install.sh 为车端 Linux 脚本，Windows 下跳过（在车端 Linux 全量执行）")
        bash = shutil.which("bash")
        if not bash or not os.path.isfile(bash):
            self.skipTest("需要 Bash")
        script = Path(TOOLS, "install.sh")
        body = script.read_text(encoding="utf-8").replace("EUID", "TEST_UID")
        for path in ("/opt", "/etc", "/root", "/run", "/var"):
            body = body.replace(path, "$PWD" + path)
        body = body.replace("/usr/bin/python3", '"$TEST_PY"')
        self.assertNotRegex(body, r"(?<!\$PWD)/(opt|etc|root|run|var)\b")
        mock_system = r"""
TEST_UID=0
if [[ $FAIL == root ]]; then TEST_UID=1; fi
flock() { [[ $FAIL != busy && ( $FAIL != restart || $2 != 8 ) ]]; }
sleep() { :; }
stat() {
    if [[ $FAIL == perms || ( $FAIL == samples && $3 == */samples ) ]]; then echo 0:0:777
    elif [[ -d $3 ]]; then echo 0:0:775
    elif [[ $3 == *.py ]]; then echo 0:0:755
    else echo 0:0:644; fi
}
install() { shift 4; command install "$@"; }
systemctl() {
    local cmd=$1 u
    shift
    case $cmd in
        show)
            [[ $FAIL != bus ]] || return 1
            [[ -f $units/$1 ]] || { echo LoadState=not-found; return 1; }
            echo LoadState=loaded
            [[ -f $1.active ]] && echo ActiveState=active || echo ActiveState=inactive
            [[ -f $1.enabled ]] && echo UnitFileState=enabled || echo UnitFileState=disabled ;;
        start|stop|enable|disable)
            echo "$cmd $*" >> operations
            for u in "$@"; do
                case $cmd in
                    start) > "$u.active" ;; stop) rm -f "$u.active" ;;
                    enable) > "$u.enabled" ;; disable) rm -f "$u.enabled" ;;
                esac
            done ;;
        is-active) [[ -f $2.active && ( $FAIL != alert || $2 != agv-qr-alert.service ) ]] ;;
        is-enabled) [[ -f $2.enabled ]] ;;
        daemon-reload) : ;;
        *) return 99 ;;
    esac
}
"""
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            units, dst = root / "etc/systemd/system", root / "opt/agv-qr-guard/tools"
            for d in (units, dst, root / "root", root / "run", root / "var/lib/agv-qr-guard/samples"):
                d.mkdir(parents=True)
            old, collector, alert = ("agv-qr-%s.service" % name for name in ("legacy-xy", "collector", "alert"))
            profile = dst / "web_control_profile.json"
            for f in (units / old, units / collector, profile, dst / "other.json", root / (old + ".active"),
                      root / (old + ".enabled"), root / (collector + ".active")):
                f.write_bytes(b"old")

            def run(fail="", *args):
                result = subprocess.run([bash, "--noprofile", "--norc", "-c", mock_system + body, script.as_posix(), *args],
                                        cwd=td, env=dict(os.environ, TEST_UID="0", FAIL=fail, TEST_PY=Path(sys.executable).as_posix()),
                                        capture_output=True, timeout=30)
                self.assertEqual(result.returncode == 0, not fail, (result.stdout, result.stderr))

            for reason in ("root", "busy", "restart", "perms", "samples", "bus"):
                run(reason)
                self.assertFalse((root / "operations").exists())
            flag = root / "var/lib/agv-qr-guard/samples/ENABLE_RD_AUTO_RECOVER"
            flag.write_text("enable\n", encoding="utf-8")
            run("alert")
            self.assertIn("start " + collector, (root / "operations").read_text())
            self.assertEqual(profile.read_bytes(), b"old")
            self.assertEqual((units / collector).read_bytes(), b"old")
            self.assertFalse((units / alert).exists())
            self.assertTrue(flag.exists())
            self.assertEqual(list(flag.parent.glob("ENABLE_RD_AUTO_RECOVER.disabled.*")), [])
            self.assertCountEqual([p.name for p in root.glob("*.active")], [old + ".active", collector + ".active"])
            self.assertEqual(list(root.glob("*.enabled")), [root / (old + ".enabled")])
            run()
            self.assertEqual(profile.read_bytes(), b"old")
            self.assertEqual((dst / "map_push_policy.json").read_bytes(),
                             Path(TOOLS, "map_push_policy.json").read_bytes())
            self.assertFalse(flag.exists())
            disabled = list(flag.parent.glob("ENABLE_RD_AUTO_RECOVER.disabled.*"))
            self.assertEqual(len(disabled), 1)
            self.assertEqual(disabled[0].read_text(encoding="utf-8"), "enable\n")
            self.assertEqual((dst / "other.json").read_bytes(), b"old")
            self.assertFalse((root / (old + ".active")).exists())
            self.assertFalse((root / (old + ".enabled")).exists())
            before = (root / "operations").read_bytes()
            run()
            self.assertEqual((root / "operations").read_bytes(), before)
            run("", "--replace-profile")
            self.assertEqual(profile.read_bytes(), Path(TOOLS, profile.name).read_bytes())
            before = (root / "operations").read_bytes()
            run()
            self.assertEqual((root / "operations").read_bytes(), before)
            # 只有热开关存在、无其他文件/服务变更时也必须进入安装流程并禁用它。
            flag.write_text("enable-again\n", encoding="utf-8")
            run()
            self.assertFalse(flag.exists())
            self.assertEqual(len(list(flag.parent.glob("ENABLE_RD_AUTO_RECOVER.disabled.*"))), 2)


class TestV31Upgrades(unittest.TestCase):
    def setUp(self):
        import time as _time
        import qr_calibrate as _qr_cal
        self._time = _time
        self._qr_cal = _qr_cal

    def test_v31_off_code_floor_search_vs_true_hang_and_decode_degraded(self):
        time = self._time
        st_off = {
            "moving": False,
            "speed_measured": {"x": 0.0, "y": 0.0, "angular": 0.0},
            "position": {"x": 3198, "y": 444, "angle_deg": 180.0, "valid": 0},
            "outside_safety_zone": False,
            "quick_stop_word": 4,
            "emergency_stop_word": 0,
        }
        # 复现 16:28 空白地板 100fps 正常找轮廓（绝不可误报 qr_loc_hang！）
        floor_lines = ["Contour circle Fail."] * 1500 + ["DataReceivedCallback :"] * 750
        j_floor = agv_common.parse_qr_loc_journal_lines(floor_lines, window_sec=15.0)
        with mock.patch("subprocess.run", side_effect=[
            mock.Mock(returncode=0, stdout="active\n"),
            mock.Mock(returncode=0, stdout="10027\n"),
            mock.Mock(returncode=0, stdout="94.1\n"),
        ]), mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.path.getmtime", return_value=time.time() - 25.0):
            h = agv_common.check_qr_loc_health(vehicle_status=st_off, journal_stats=j_floor)
        self.assertEqual(h["state"], "off_code_floor_search")
        self.assertFalse(h["suspected_hang"])

        # 真假死：高 CPU + br100 停更 + journal 静默 0 行 -> 必须判 suspected_hang=True
        j_dead = agv_common.parse_qr_loc_journal_lines([], window_sec=15.0)
        with mock.patch("subprocess.run", side_effect=[
            mock.Mock(returncode=0, stdout="active\n"),
            mock.Mock(returncode=0, stdout="10027\n"),
            mock.Mock(returncode=0, stdout="98.0\n"),
        ]), mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.path.getmtime", return_value=time.time() - 30.0):
            h_dead = agv_common.check_qr_loc_health(vehicle_status=st_off, journal_stats=j_dead)
        self.assertEqual(h_dead["state"], "suspected_hang")
        self.assertTrue(h_dead["suspected_hang"])

        # 高速读码退化预警（复现 2.0 m/s fail_dmtx + CLEAR_CROSS）
        deg_lines = (["Contour circle Fail."] * 600 + ["DataReceivedCallback :"] * 700
                     + ["Find next region failed. find_ms=15.05"] * 12
                     + ["Error: clearing grid black num: 33 > CLEAR_CROSS_MAX_COUNT."] * 16)
        j_deg = agv_common.parse_qr_loc_journal_lines(deg_lines, window_sec=15.0)
        with mock.patch("subprocess.run", side_effect=[
            mock.Mock(returncode=0, stdout="active\n"),
            mock.Mock(returncode=0, stdout="10027\n"),
            mock.Mock(returncode=0, stdout="88.0\n"),
        ]), mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.path.getmtime", return_value=time.time() - 0.5):
            h_deg = agv_common.check_qr_loc_health(vehicle_status=st_off, journal_stats=j_deg)
        self.assertTrue(h_deg["decode_degraded"])
        self.assertFalse(h_deg["suspected_hang"])
        alerts = qr_alert_watch.evaluate(st_off, None, loc_health=h_deg)
        self.assertIn("qr_decode_degraded", [c for c, _ in alerts])

    def test_v31_bidirectional_solver_recovers_true_dipole_and_biases(self):
        qr_calibrate = self._qr_cal
        tags = ["43", "42", "41", "40", "39", "38", "37"]
        true_d = {"43": 0.0, "42": 0.0, "41": 0.0, "40": 0.0, "39": 0.0, "38": -1.0, "37": 0.0}
        b_f, b_b = -0.60, -0.45
        fwd = {tags[k]: (true_d[tags[k]] - true_d[tags[k - 1]]) + b_f for k in range(1, len(tags))}
        bwd = {tags[k]: (true_d[tags[k]] - true_d[tags[k + 1]]) + b_b for k in range(len(tags) - 1)}
        sol, est_f, est_b = qr_calibrate.solve_corridor_bidirectional(tags, fwd, bwd, prior_lambda=0.08)
        self.assertAlmostEqual(est_f, b_f, delta=0.05)
        self.assertAlmostEqual(est_b, b_b, delta=0.05)
        # 精准抠出真歪码 38（~ -1.0°），邻码 39/37 保持近零，绝不误指 39！
        self.assertAlmostEqual(sol["38"], -1.0, delta=0.15)
        self.assertLess(abs(sol["39"]), 0.15)
        self.assertLess(abs(sol["37"]), 0.15)

    def test_v31_speed_gate_markov_and_verdicts(self):
        qr_calibrate = self._qr_cal
        self.assertEqual(qr_calibrate.consecutive_miss_prob(0.0, 3, 7200), 0.0)
        self.assertEqual(qr_calibrate.consecutive_miss_prob(1.0, 3, 7200), 1.0)
        p5 = qr_calibrate.consecutive_miss_prob(0.05, 3, 7200)
        self.assertTrue(0.50 < p5 < 0.65, "p=5%% 1h 3连漏概率应约 59%%, got %.3f" % p5)

        route = [str(x) for x in range(11, 21)]
        # (a) 干净 1.5 m/s：30 趟零漏码、|bx|<=20mm -> PASS（100 次过码不足以证明 1 小时风险 ≤5%）
        clean_rows = []
        t = 1797300000.0
        for trip in range(30):
            seq = route if trip % 2 == 0 else list(reversed(route))
            for tag in seq:
                clean_rows.append({"tag": tag, "t0": t, "n": 3, "spd_max": 1500.0, "bx_max_abs": 18.0, "dwell": False})
                t += 0.53
            t += 6.0
        res_ok = qr_calibrate.evaluate_speed_gate(clean_rows, route, target_speed_mps=1.5)
        self.assertTrue(res_ok["passed"], res_ok["reasons"])

        # (b) 2.0 m/s 漏码严重（每趟漏 2 个连续码）-> 必须 FAIL
        bad_rows = [r for r in clean_rows if r["tag"] not in ("14", "15")]
        res_bad = qr_calibrate.evaluate_speed_gate(bad_rows, route, target_speed_mps=1.5)
        self.assertFalse(res_bad["passed"])
        self.assertGreaterEqual(res_bad["metrics"]["max_consec_missed"], 2)

        # (c) 样本零漏码但 qr_loc 日志报 46/分 fail_dmtx -> 仍必须 FAIL
        j_bad = {"decode_fail_per_min": 46.0, "clear_cross_per_min": 64.0, "fail_roi_per_min": 70.0}
        res_jbad = qr_calibrate.evaluate_speed_gate(clean_rows, route, journal_stats=j_bad, target_speed_mps=1.5)
        self.assertFalse(res_jbad["passed"])

    def test_v31_high_speed_collector_n1_policy(self):
        # 低速 n=1 仍过滤；高速(2000mm/s)带完整 bx/by 的 n=1 必须保留
        out = []
        p = qr_collector.Parser(out.append)
        # 低速单块
        p.feed_line("state 100.000")
        p.feed_line("guidance 0 0 0 0 0 4656 462 90 0 0 0.2")
        p.feed_line("LeftWheel 0 0 0 0 500")
        p.feed_line("RightWheel 0 0 0 0 500")
        p.feed_line("barcode 1 16 100000 -10.0 4.0")
        p.feed_line("state 101.000")
        # 高速单块
        p.feed_line("state 102.000")
        p.feed_line("guidance 0 0 0 0 0 5456 462 90 0 0 -0.3")
        p.feed_line("LeftWheel 0 0 0 0 2000")
        p.feed_line("RightWheel 0 0 0 0 2010")
        p.feed_line("barcode 1 17 102000 -12.0 3.0")
        p.feed_line("state 103.000")
        p.close()
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0]["tag"], 17)
        self.assertTrue(out[0].get("single_block_hs"))
        self.assertEqual(out[0]["n"], 1)

    def test_v31_rollback_to_baseline_and_history_audit(self):
        base_sha = "a" * 64
        with tempfile.TemporaryDirectory() as td:
            hist = os.path.join(td, "map_history.jsonl")
            pol = os.path.join(td, "policy.json")
            with open(pol, "w", encoding="utf-8") as f:
                json.dump({"protected_tags": [1], "speed_test": {"baseline_sha256": base_sha}}, f)
            with open(hist, "w", encoding="utf-8") as f:
                f.write(json.dumps({"action": "push", "prev_id": "old-0", "new_id": "clean-id",
                                    "name": "clean-cal3", "changes": [], "source_sha256": base_sha}) + "\n")
                f.write(json.dumps({"action": "push", "prev_id": "clean-id", "new_id": "spd-1p5",
                                    "name": "speed1p5", "changes": [], "source_sha256": "b" * 64}) + "\n")
                f.write(json.dumps({"action": "push", "prev_id": "spd-1p5", "new_id": "spd-2p0",
                                    "name": "speed2p0", "changes": [], "source_sha256": "c" * 64}) + "\n")
            items = [
                {"id": "clean-id", "name": "clean-cal3", "status": 0},
                {"id": "spd-1p5", "name": "speed1p5", "status": 0},
                {"id": "spd-2p0", "name": "speed2p0", "status": 2},
            ]
            with mock.patch.object(qr_map_push, "HISTORY_FILE", hist), \
                    mock.patch.object(qr_map_push, "POLICY_FILE", pol), \
                    mock.patch.object(qr_map_push, "map_items", return_value=items), \
                    mock.patch.object(qr_map_push, "activate") as m_act, \
                    mock.patch.object(qr_map_push, "force_push", return_value=0) as m_fp:
                rc = qr_map_push.rollback_to_baseline("DEMO-AGV-01")
            self.assertEqual(rc, 0)
            m_act.assert_called_once_with("clean-id")
            m_fp.assert_called_once_with("DEMO-AGV-01")
            with open(hist, encoding="utf-8") as f:
                recs = [json.loads(l) for l in f if l.strip()]
            self.assertEqual(recs[-1]["action"], "rollback")
            self.assertEqual(recs[-1]["new_id"], "clean-id")


class TestV32MapPush(unittest.TestCase):
    """v3.2：回滚可重试、换图前确认车辆空闲、硬锁不可绕过。"""

    def rollback_env(self, records, active, push_rc=0):
        state = {"id": active}
        td = tempfile.mkdtemp()
        hist = os.path.join(td, "h.jsonl")
        with open(hist, "w", encoding="utf-8") as f:
            f.writelines(json.dumps(r) + "\n" for r in records)
        patches = [mock.patch.object(qr_map_push, "HISTORY_FILE", hist),
                   mock.patch.object(qr_map_push, "get_active_map", side_effect=lambda *_: dict(state)),
                   mock.patch.object(qr_map_push, "activate", side_effect=lambda i: state.update(id=i)),
                   mock.patch.object(qr_map_push, "force_push", return_value=push_rc), mock.patch("builtins.print")]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        return state

    def test_repeated_rollback_never_returns_to_bad_map(self):
        state = self.rollback_env([dict(action="push", prev_id="good", new_id="bad", source_sha256="x")], "bad", push_rc=1)
        for _ in range(3):
            self.assertEqual(qr_map_push.rollback_last(), 1)  # 推送一直失败，AI 反复重试
            self.assertEqual(state["id"], "good")
        self.assertEqual(qr_map_push.force_push.call_count, 3)

    def test_rollback_retries_forward_when_activation_was_lost(self):
        state = self.rollback_env([dict(action="rollback", prev_id="bad", new_id="good")], "bad")
        self.assertEqual(qr_map_push.rollback_last(), 0)
        self.assertEqual(state["id"], "good")
        state["id"] = "someone-elses"
        with self.assertRaises(ValueError):
            qr_map_push.rollback_last()

    def test_rollback_to_baseline_repushes_and_never_guesses(self):
        sha = "a" * 64
        items = [{"id": "sawtooth"}, {"id": "tag18"}, {"id": "clean"}]
        first = dict(action="push", prev_id="sawtooth", new_id="tag18", changes=[{"tag": "18"}], source_sha256=sha)
        state = self.rollback_env([first], "tag18")
        with mock.patch.object(qr_map_push, "map_items", return_value=items), \
                mock.patch.object(qr_map_push, "_policy_baseline_sha", return_value=sha):
            with self.assertRaises(ValueError):
                qr_map_push.rollback_to_baseline()
            self.assertEqual(state["id"], "tag18")
            qr_map_push.record_history("tag18", "clean", "clean", [], sha)
            state["id"] = "clean"
            self.assertEqual(qr_map_push.rollback_to_baseline(), 0)
            qr_map_push.force_push.assert_called_once()

    def test_map_change_requires_idle_vehicle(self):
        idle = {"moving": False, "speed_measured": dict(x=0, y=0, w=0), "vda_path": None}
        tasks = lambda status: (200, json.dumps({"items": [{"id": 1, "scheduleStatus": status}], "totalCount": 1}))
        cases = [(tasks(1), [idle] * 3, True), (tasks(2), [idle] * 3, False), ((0, ""), [idle] * 3, False),
                 (tasks(1), [idle, idle, dict(idle, moving=True)], False), (tasks(1), [None], False),
                 (tasks(1), [dict(idle, vda_path={"order_id": "A", "nodes": []})], False)]
        for reply, samples, ok in cases:
            with mock.patch.object(qr_map_push, "http", return_value=reply), mock.patch("time.sleep"), \
                    mock.patch.object(qr_map_push, "fetch_status", side_effect=samples):
                if ok:
                    qr_map_push.assert_vehicle_idle()
                else:
                    with self.assertRaises(ValueError):
                        qr_map_push.assert_vehicle_idle()
        for flag in ("--rollback", "--rollback-to-baseline"):
            with mock.patch.object(sys, "argv", ["push", flag]), mock.patch("builtins.print"), \
                    mock.patch.object(qr_map_push, "exclusive_lock", side_effect=lambda _p: nullcontext()), \
                    mock.patch.object(qr_map_push, "assert_vehicle_idle", side_effect=ValueError("busy")), \
                    mock.patch.object(qr_map_push, "http") as http:
                self.assertEqual(qr_map_push.main(), 1)
                http.assert_not_called()

    def test_audit_rejects_speed_protected_and_hidden_field_changes(self):
        clean = make_corridor_jtd()
        route = qr_map_push.route_edges(["14", "15", "16"])

        def audit(change, **kw):
            data = make_corridor_jtd()
            change(data)
            return qr_map_push.audit_jtd_safety(data, baseline_data=clean, **kw)[0]

        tag_id = {o["Id"]: o["IdN"] for o in clean if "IdN" in o}

        def speed(pair, value):
            def change(data):
                for o in data:
                    if "Speed" in o and (tag_id[o["StartNodeID"]], tag_id[o["EndNodeID"]]) == pair:
                        o["Speed"] = value
            return change
        rules = dict(speed_rules=(route, [1.0, 1.5]))
        self.assertFalse(audit(speed(("14", "15"), "9.9")))
        self.assertFalse(audit(speed(("14", "15"), "1.5")))            # 默认不允许改速
        self.assertTrue(audit(speed(("14", "15"), "1.5"), **rules))
        for value in ("9.9", "2.5", "nan", None, True):
            self.assertFalse(audit(speed(("14", "15"), value), **rules), value)
        self.assertFalse(audit(speed(("17", "18"), "1.5"), **rules))     # 非测试路线
        self.assertFalse(audit(lambda d: d[0].update(Extra=1), **rules))
        self.assertFalse(audit(lambda d: d.append({"Meta": 1}), **rules))
        self.assertFalse(audit(lambda d: next(o for o in d if "Speed" in o).pop("Speed"), **rules))
        self.assertTrue(audit(lambda d: d.reverse(), **rules))
        turn = lambda d: next(o for o in d if o.get("IdN") == "12").update(RefRad=math.radians(89))
        self.assertFalse(audit(turn, protected_tags={"12"}))
        with tempfile.TemporaryDirectory() as td:                       # 走真实 CLI：--src 里直接夹带
            paths = [os.path.join(td, n) for n in ("src.jtd", "base.jtd")]
            dirty = make_corridor_jtd()
            turn(dirty)
            for path, data in zip(paths, (dirty, clean)):
                with open(path, "w", encoding="utf-8") as f:
                    json.dump(data, f)
            with mock.patch.object(sys, "argv", ["push", "--audit-only", "--src", paths[0], "--baseline", paths[1]]), \
                    mock.patch("builtins.print"):
                self.assertEqual(qr_map_push.main(), 3)

    def test_push_requires_approved_baseline_and_code_speed_cap(self):
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, "drifted.jtd")
            with open(src, "w", encoding="utf-8") as f:
                json.dump(make_corridor_jtd(), f)
            with mock.patch.object(sys, "argv", ["push", "--src", src, "--baseline", src]), \
                    mock.patch("builtins.print") as out, mock.patch.object(qr_map_push, "http") as http, \
                    mock.patch.object(qr_map_push, "exclusive_lock") as lock:
                self.assertEqual(qr_map_push.main(), 1)
                http.assert_not_called()
                lock.assert_not_called()
                self.assertIn("不是策略文件批准", str(out.call_args))
            old = os.path.join(td, "old_policy.json")                   # 车端残留的旧策略
            with open(old, "w", encoding="utf-8") as f:
                json.dump({"speed_test": {"baseline_sha256": "a" * 64, "route_tags": [1, 2],
                                          "allowed_speeds": [1.5, 2.0, 2.5]}}, f)
            self.assertEqual(qr_map_push.load_speed_rules(old)[1], [1.5])
            with self.assertRaises(ValueError):
                qr_speed_map.load_policy(old)
        self.assertEqual(qr_speed_map.load_policy()[2], [1.0, 1.5])


class TestV32SpeedGate(unittest.TestCase):
    route = [str(x) for x in range(11, 21)]

    def rows(self, trips=30, upto=10, speed=1500.0, **extra):
        out, t = [], 1797300000.0
        for trip in range(trips):
            seq = self.route if trip % 2 == 0 else self.route[::-1]
            for tag in seq[:upto]:
                out.append(dict({"tag": tag, "t0": t, "t1": t + 0.04, "n": 3, "spd_max": speed, "bx_max_abs": 10.0}, **extra))
                t += 0.53
            t += 6.0
        return out

    def gate(self, rows, target=1.5):
        return qr_calibrate.evaluate_speed_gate(rows, self.route, target_speed_mps=target)

    def test_insufficient_evidence_never_passes(self):
        self.assertTrue(self.gate(self.rows())["passed"], self.gate(self.rows())["reasons"])
        for name, rows, target in (
                ("样本太少", self.rows(trips=6), 1.5), ("中途丢定位", self.rows(trips=60, upto=6), 1.5),
                ("最后一趟丢定位", self.rows()[:-4], 1.5), ("无横向", self.rows(bx_max_abs=None), 1.5),
                ("低速冒充", self.rows(speed=600.0), 1.5), ("极低速", self.rows(speed=300.0), 1.5),
                ("未指定速度", self.rows(), None), ("无样本", [], 1.5)):
            self.assertFalse(self.gate(rows, target)["passed"], name)

    def test_each_gate_reports_its_own_reason(self):
        self.assertTrue(any("总数不足" in x for x in self.gate(self.rows(trips=6))["reasons"]))
        half = [dict(r, bx_max_abs=None) if i % 2 else r for i, r in enumerate(self.rows())]
        reasons = self.gate(half)["reasons"]
        self.assertEqual(len(reasons), 1, reasons)
        self.assertIn("横向数据不足", reasons[0])
        # 600 次过码零散漏 8 次：点估计约 2% 看似达标，95% 上界超限，必须拦下
        rows = self.rows(trips=60)
        for i in range(8):
            del rows[565 - 70 * i]
        res = self.gate(rows)
        self.assertLess(res["metrics"]["crash_prob_1h_pct"], 5.0)
        self.assertEqual(len(res["reasons"]), 1, res["reasons"])
        self.assertIn("95%上界", res["reasons"][0])

    def test_missing_start_code_counts_and_endpoint_dwell_is_coverage(self):
        rows = self.rows()
        del rows[20]  # 第三趟起点码漏读
        self.assertEqual(self.gate(rows)["metrics"]["total_missed"], 1)
        dwell = [dict(r, dwell=True, t1=r["t0"] + 6) if r["tag"] in ("11", "20") else r for r in self.rows()]
        self.assertTrue(self.gate(dwell)["passed"], self.gate(dwell)["reasons"])

    def test_cli_cannot_loosen_thresholds(self):
        for extra in (["--max-miss-rate", "0.5"], ["--max-marker-dist-mm", "9000"], ["--spacing-mm", "100"]):
            argv = ["cal", "speed-gate", "--samples", "missing", "--speed", "1.5"] + extra
            with mock.patch.object(sys, "argv", argv), mock.patch("builtins.print"), \
                    mock.patch.object(qr_calibrate, "load_jsonl_rows") as load:
                self.assertEqual(qr_calibrate.main(), 1)
                load.assert_not_called()


class TestV32Recovery(unittest.TestCase):
    def recover(self, samples, words=None, **over):
        """返回 (结果, 有副作用的动作列表)。"""
        from argparse import Namespace
        r, events = qr_safe_recover, []
        with open(os.path.join(TOOLS, "web_control_profile.json"), encoding="utf-8") as f:
            profile = json.load(f)
        if words is not None:
            profile["safety"]["clearable_quick_stop_words"] = words
        samples = list(samples)

        def status(**_):
            return dict(samples.pop(0) if len(samples) > 1 else samples[0])

        def http(method, url, *_a, **_k):
            if method != "GET":
                events.append(url.rsplit("/api/", 1)[1])
            return 200, ""
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "p.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump(profile, f)
            args = Namespace(**dict(dict(dry_run=False, enable_rd_auto_recover=True, max_dist_mm=1200, test_watchdog=False,
                                         no_rollback=False, rollback_map_id="safe-map", allow_safe_restart=False,
                                         resume_sched_on_success=False, vda_map=__file__, profile=path), **over))
            with mock.patch.object(r, "log_msg"), mock.patch.object(r, "fetch_status", side_effect=status), \
                    mock.patch.object(r, "load_vda_nodes_mm", return_value=[{"id": "18", "x_mm": 6000, "y_mm": 462}]), \
                    mock.patch.object(r, "read_recent_barcode", return_value=None), \
                    mock.patch.object(r, "check_qr_loc_health", return_value={"suspected_hang": False}), \
                    mock.patch.object(r, "check_and_bump_budget", return_value=(True, 1)), \
                    mock.patch.object(r, "pause_scheduled_tasks", side_effect=lambda: events.append("pause") or []), \
                    mock.patch.object(r, "cancel_faulted_orders", side_effect=lambda _s: events.append("cancel")), \
                    mock.patch.object(r, "rollback_map_if_specified", side_effect=lambda i: events.append("map:" + i)), \
                    mock.patch.object(r, "record_recovery_window"), mock.patch.object(r.time, "sleep"), \
                    mock.patch.object(r.time, "monotonic", side_effect=iter(range(10 ** 6))), \
                    mock.patch.object(r, "http_req", side_effect=http):
                try:
                    return r._run(args), events
                except RuntimeError as exc:
                    return str(exc), events

    st = {"operation_mode": 7, "emergency_stop_word": 0, "outside_safety_zone": True, "quick_stop_word": 0,
          "moving": False, "vda_path": None, "speed_measured": {"x": 0, "y": 0, "w": 0},
          "position": {"x": 6100, "y": 462, "angle_deg": 0, "valid": 0}}

    def test_moving_vehicle_causes_no_side_effects(self):
        moving = dict(self.st, moving=True, speed_measured={"x": 1000, "y": 0, "w": 0})
        self.assertEqual(self.recover([moving]), (14, []))
        self.assertEqual(self.recover([self.st, self.st, moving]), (14, []))

    def test_unknown_quick_stop_needs_human(self):
        for words in (None, [], [8]):
            self.assertEqual(self.recover([dict(self.st, quick_stop_word=4)], words), (18, []))
        unknown = {k: v for k, v in self.st.items() if k != "quick_stop_word"}
        self.assertEqual(self.recover([unknown]), (18, []))
        _, events = self.recover([dict(self.st, quick_stop_word=4)], [4])
        self.assertIn("control/stop/release", events)
        with self.assertRaises(ValueError):
            self.recover([self.st], [0])

    def test_no_release_when_no_quick_stop(self):
        _, events = self.recover([self.st])
        self.assertIn("control/mode", events)
        self.assertNotIn("control/stop/release", events)

    def test_new_quick_stop_aborts_before_takeover(self):
        result, events = self.recover([self.st] * 6 + [dict(self.st, quick_stop_word=2)])
        self.assertIn("快停", result)
        self.assertNotIn("control/mode", events)

    def test_map_switch_waits_for_order_to_clear(self):
        busy = dict(self.st, vda_path={"order_id": "A1", "nodes": [{"traversed": 0}]})
        _, events = self.recover([busy] * 6 + [self.st])
        self.assertEqual(events[:3], ["pause", "cancel", "map:safe-map"])
        result, events = self.recover([busy])
        self.assertEqual(events, ["pause", "cancel"])
        self.assertIn("订单", result)

    def test_stale_autotune_state_is_never_read(self):
        with open(os.path.join(TOOLS, "qr_safe_recover.py"), encoding="utf-8") as f:
            self.assertNotIn("AUTOTUNE_STATE", f.read())


class TestV32AiGate(unittest.TestCase):
    def setUp(self):
        g = qr_ai_gate
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = os.path.realpath(tmp.name)
        self.dirs = {n: os.path.join(root, n) for n in ("samples", "maps", "work", "approvals")}
        for d in self.dirs.values():
            os.mkdir(d)
        self.src = self.dirs["maps"] + "/a.jtd"
        self.secret = os.path.join(root, "shadow.jtd")
        for path in (self.src, self.secret):
            with open(path, "w") as f:
                f.write("[]")
        self.ran = []
        for name, value in (("WORK_DIR", self.dirs["work"]), ("APPROVAL_DIR", self.dirs["approvals"]),
                            ("READ_DIRS", (self.dirs["samples"], self.dirs["maps"], self.dirs["work"])),
                            ("execute", lambda argv: self.ran.append(argv) or 0)):
            p = mock.patch.object(g, name, value)
            p.start()
            self.addCleanup(p.stop)

    def send(self, *words):
        import shlex
        with redirect_stdout(io.StringIO()) as out:
            rc = qr_ai_gate.handle(shlex.join(words))
        return rc, out.getvalue()

    def request(self, *words):
        import re
        rc, out = self.send(*words)
        self.assertEqual((rc, self.ran), (3, []))
        return re.search(r"审批号: ([0-9a-f]{8})", out).group(1)

    def approve(self, req_id, typed=None):
        with redirect_stdout(io.StringIO()):
            return qr_ai_approve.approve(req_id, ask=lambda _p: req_id if typed is None else typed)

    def test_whitelist_rejects_everything_else(self):
        out = self.dirs["work"] + "/o.jtd"
        for words in (["bash"], ["qr_status.py;reboot"], ["qr_status.py", "--json", "&&", "reboot"], ["python3", "-c", "1"],
                      ["systemctl", "restart", "agv-controller"], ["/tmp/qr_status.py"], ["../qr_status.py"],
                      ["/opt/agv-qr-guard/tools/../x/qr_status.py"], ["qr_ai_approve.py", "x"], ["qr_alert_watch.py"],
                      ["qr_safe_recover.py", "--profile", self.src], ["qr_safe_recover.py", "--test-watchdog"],
                      ["qr_safe_recover.py", "--init-profile", "/etc/x"], ["qr_camera.py", "baseline", "--force"],
                      ["qr_map_push.py", "--device-id", "AGV-002"], ["qr_map_push.py", "--src=" + self.src],
                      ["qr_map_push.py", "--src", self.secret], ["qr_map_push.py", "--src", self.dirs["maps"] + "/../shadow.jtd"],
                      ["qr_map_push.py", "--out", "/etc/cron.d/x.jtd"], ["qr_map_push.py", "--out", self.dirs["work"] + "/../x.jtd"],
                      ["qr_map_push.py", "--name", "--rollback"], ["qr_map_push.py", "--src"], []):
            with self.assertRaises(qr_ai_gate.Denied, msg=words):
                self.send(*words)
        for raw in ("qr_status.py 'x", "qr_status.py\nreboot"):
            with self.assertRaises(qr_ai_gate.Denied):
                qr_ai_gate.handle(raw)
        self.assertEqual(self.ran, [])
        self.assertEqual(self.send("python3", "/opt/agv-qr-guard/tools/qr_map_push.py", "--src", self.src, "--out", out, "--dry-run")[0], 0)

    def test_read_runs_and_dangerous_waits(self):
        for words in (["qr_status.py", "--check-restart"], ["qr_safe_restart.py", "--dry-run"], ["qr_camera.py", "show"],
                      ["qr_camera.py", "set", "--brightness", "40"], ["qr_safe_recover.py", "--dry-run"]):
            self.assertEqual(self.send(*words)[0], 0, words)
        self.assertEqual(len(self.ran), 5)
        self.ran.clear()
        for words in (["qr_safe_restart.py"], ["qr_safe_restart.py", "--resume"], ["qr_map_push.py", "--rollback"],
                      ["qr_map_push.py", "--rollback", "--dry-run"], ["qr_map_push.py", "--rollback-to-baseline"],
                      ["qr_map_push.py", "--src", self.src, "--baseline", self.src,
                       "--out", self.dirs["work"] + "/approve.jtd"], ["qr_camera.py", "baseline"],
                      ["qr_camera.py", "set", "--brightness", "40", "--apply"], ["qr_camera.py", "restore", "--apply"],
                      ["qr_safe_recover.py", "--enable-rd-auto-recover", "--dry-run"]):
            self.request(*words)

    def test_approval_is_bound_single_use_and_expires(self):
        g = qr_ai_gate
        push = ["qr_map_push.py", "--src", self.src, "--baseline", self.src,
                "--out", self.dirs["work"] + "/approve.jtd"]
        rid = self.request(*push)
        with self.assertRaises(g.Denied):
            self.send("run", rid)                                     # 没批准
        self.assertEqual(self.approve(rid, typed="y"), 1)
        with self.assertRaises(g.Denied):
            self.send("run", rid)
        self.assertEqual(self.approve(rid), 0)
        with self.assertRaises(g.Denied):
            self.approve(rid)                                         # 不能重复批准续期
        self.assertEqual(self.send("run", rid)[0], 0)
        self.assertEqual(len(self.ran), 1)
        with self.assertRaises(g.Denied):
            self.send("run", rid)                                     # 只能用一次
        self.ran.clear()
        rid = self.request(*push)
        self.approve(rid)
        with open(self.src, "w") as f:
            f.write("[1]")
        with self.assertRaises(g.Denied):
            self.send("run", rid)                                     # 文件被改
        rid = self.request("qr_safe_restart.py")
        self.approve(rid)
        req = g.load_request(rid)
        g.save_request(dict(req, approved_at=req["approved_at"] - g.APPROVED_TTL - 1))
        for bad in (rid, "../../etc", "ffffffff"):
            with self.assertRaises(g.Denied):
                self.send("run", bad)
        self.assertEqual(self.ran, [])

    def test_generated_maps_are_write_once(self):
        out = self.dirs["work"] + "/speed.jtd"
        cmd = ["qr_speed_map.py", "--baseline", self.src, "--speed", "1.5", "--out", out]
        self.assertEqual(self.send(*cmd)[0], 0)
        open(out, "w").close()
        with self.assertRaises(qr_ai_gate.Denied):
            self.send(*cmd)


class TestV32LocHealth(unittest.TestCase):
    """定位假死不得漏报；状态显示不得把异常写成“正常”。"""
    RX = ["DataReceivedCallback :"] * 750

    def health(self, lines, age=600.0, cpu=2.0, uptime=9e5, proc=True):
        """lines=None 表示读不到 journal；proc=False 表示 /proc 不可用、退回 ps。"""
        import time
        def run(cmd, **_):
            if cmd[0] == "journalctl":
                if lines is None:
                    raise OSError("no journal")
                return mock.Mock(returncode=0, stdout="\n".join(lines) + "\n")
            return mock.Mock(returncode=0, stdout={"systemctl": "active\n", "pgrep": "41\n77\n", "ps": "%s\n" % cpu}[cmd[0]])
        with mock.patch("subprocess.run", side_effect=run), \
                mock.patch.object(agv_common, "sample_process", return_value=(77, cpu, uptime) if proc else None), \
                mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.path.getmtime", return_value=time.time() - age):
            return agv_common.check_qr_loc_health()

    def test_silent_process_is_hang_at_any_cpu(self):
        for proc in (True, False):
            for cpu in (0.0, 2.0, 40.0, 98.0):
                for lines in ([], ["-- No entries --"], ["-- Logs begin at Mon, end at Tue. --"],
                              ["New connection from: 10.0.0.1"] * 20, ["Contour circle Fail."] * 3):
                    h = self.health(lines, cpu=cpu, proc=proc)
                    self.assertTrue(h["suspected_hang"], (proc, cpu, lines[:1]))
                    self.assertTrue(agv_common.loc_health_label(h).startswith("⚠️"))
        self.assertEqual(self.health(["-- No entries --"])["journal"]["total_lines"], 0)
        self.assertIn("读头连接", self.health([])["note"])
        self.assertNotIn("读头连接", self.health([], cpu=98.0)["note"])

    def test_healthy_or_warming_up_is_not_hang(self):
        self.assertEqual(self.health(self.RX, age=0.2)["state"], "ok")
        self.assertEqual(self.health(self.RX, age=0.2, cpu=110.0)["state"], "ok")
        self.assertEqual(self.health([], age=0.2)["state"], "ok")  # br100 仍在更新
        self.assertEqual(self.health(["Contour circle Fail."] * 1500 + self.RX, cpu=95.0)["state"], "off_code_floor_search")
        h = self.health([], uptime=5.0)
        self.assertEqual((h["state"], h["suspected_hang"]), ("starting", False))

    def test_unreadable_journal_is_not_reported_normal(self):
        h = self.health(None)
        self.assertEqual((h["state"], h["suspected_hang"]), ("unverified", False))
        self.assertIn("qr_loc_unverified", [c for c, _ in qr_alert_watch.evaluate({}, None, loc_health=h)])
        self.assertTrue(self.health(None, cpu=98.0)["suspected_hang"])
        self.assertEqual(self.health(None, age=0.2)["state"], "ok")

    def test_unverified_never_starts_recovery(self):
        st = dict(TestV32Recovery.st)
        with tempfile.TemporaryDirectory() as td:
            enable = os.path.join(td, "enable")
            open(enable, "w").close()
            runner = mock.Mock(return_value=(0, ""))
            sup = qr_alert_watch.AutoRecoverSupervisor(enable_flag=enable, tripped_flag=os.path.join(td, "t"),
                                                       debounce_ticks=1, runner_fn=runner, notify_fn=lambda _: None)
            for state in ("unverified", "starting"):
                sup.step(st, loc_health={"suspected_hang": False, "state": state}, now_ts=100)
            runner.assert_not_called()
            sup.step(st, loc_health={"suspected_hang": False, "state": "ok"}, now_ts=100)
            runner.assert_called_once()
        r = qr_safe_recover
        from argparse import Namespace
        args = Namespace(dry_run=False, enable_rd_auto_recover=True, max_dist_mm=1200, test_watchdog=False,
                         vda_map="unused", profile=os.path.join(TOOLS, "web_control_profile.json"))
        for state in ("unverified", "starting"):
            with mock.patch.object(r, "log_msg"), mock.patch.object(r, "fetch_status", return_value=st), \
                    mock.patch.object(r, "load_vda_nodes_mm", return_value=[{"id": "18", "x_mm": 6000, "y_mm": 462}]), \
                    mock.patch.object(r, "read_recent_barcode", return_value=None), \
                    mock.patch.object(r, "check_qr_loc_health", return_value={"suspected_hang": False, "state": state}), \
                    mock.patch.object(r, "http_req") as req:
                self.assertEqual(r._run(args), 17)
                req.assert_not_called()

    def test_process_sampling_uses_recent_cpu_not_lifetime_average(self):
        def stat(ticks, start=100):
            return "77 (qr code) (x) R " + " ".join(["0"] * 10 + [str(ticks), "0"] + ["0"] * 6 + [str(start)] + ["0"] * 5)
        files = {"/proc/41/stat": [stat(5000), stat(5000)], "/proc/77/stat": [stat(1000), stat(1045)],
                 "/proc/uptime": ["1001.0 5.0"]}
        with mock.patch("builtins.open", side_effect=lambda p, **_: io.StringIO(files[p].pop(0))), \
                mock.patch("os.sysconf", return_value=100, create=True), mock.patch("time.sleep"), \
                mock.patch("time.monotonic", side_effect=[10.0, 10.5]):
            self.assertEqual(agv_common.sample_process([41, 77]), (77, 90.0, 1000.0))
        with mock.patch("builtins.open", side_effect=FileNotFoundError()), \
                mock.patch("os.sysconf", return_value=100, create=True):
            self.assertIsNone(agv_common.sample_process([41]))

    def test_status_text_never_says_normal_when_abnormal(self):
        base = {"service": "active", "pid": 1, "cpu_pct": 90, "br100_age_s": 1, "note": "具体原因", "suspected_hang": False}
        snap = {"ok": True, "position": dict(x=0, y=0, angle_deg=0, valid=1), "mode": 7, "moving": 0, "stopped": True,
                "speed_measured": dict(mag_mmps=0, vx=0, vy=0, w=0), "outside_safety_zone": 0, "quick_stop_word": 0,
                "emergency_stop_word": 0, "battery_soc": 50, "recent_barcode": dict(tag=18, age_s=0.1, bx=0, by=0),
                "order": dict(order_id=None, total_nodes=0, remaining_nodes=0, has_active=False, known=True)}
        cases = {"ok": {}, "decode_degraded": {"decode_degraded": True}, "suspected_hang": {"suspected_hang": True},
                 "unverified": {}, "starting": {}, "off_code_floor_search": {}, "service_down": {"suspected_hang": True}, "新状态": {}}
        for state, extra in cases.items():
            loc = dict(base, state=state, **extra)
            with mock.patch.object(qr_status, "collect_snapshot", return_value=dict(snap, localization=loc)), \
                    mock.patch.object(sys, "argv", ["status", "--check-restart"]), redirect_stdout(io.StringIO()) as out:
                qr_status.main()
            line = next(s for s in out.getvalue().splitlines() if s.startswith("定位进程"))
            self.assertEqual(line.endswith("正常"), state == "ok", line)
            self.assertEqual("具体原因" in line, state != "ok", line)
            self.assertEqual("不代表可以继续跑" in out.getvalue(), state == "decode_degraded")


class TestV32TaskScope(unittest.TestCase):
    """重启/脱困只动本车任务；归属不明时一个都不动。"""
    MULTI = {"single": False, "own": frozenset(["a", "7"]), "other": frozenset(["b"])}

    @staticmethod
    def tasks(**status):
        return [{"id": k, "scheduleStatus": v} for k, v in status.items()]

    def test_scope_file_is_strict(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "t.json")
            self.assertIsNone(agv_common.load_task_scope(path))
            for raw, ok in (('{"single_vehicle": true}', True), ('{"own_task_ids": ["a", 7], "other_task_ids": ["b"]}', True),
                            ('{"own_task_ids": ["a"], "other_task_ids": []}', True), ('{"single_vehicle": "yes"}', False),
                            ('{"single_vehicle": true, "own_task_ids": ["a"], "other_task_ids": []}', False), ("{}", False),
                            ("null", False), ("[]", False), ('{"own_task_ids": [], "other_task_ids": ["b"]}', False),
                            ('{"own_task_ids": ["a"]}', False), ('{"own_task_ids": ["a"], "other_task_ids": ["a"]}', False),
                            ('{"own_task_ids": "ab", "other_task_ids": []}', False)):
                with open(path, "w") as f:
                    f.write(raw)
                if ok:
                    self.assertTrue(agv_common.load_task_scope(path), raw)
                else:
                    with self.assertRaises(ValueError, msg=raw):
                        agv_common.load_task_scope(path)

    def test_own_running_tasks(self):
        own = lambda tasks, scope: [t["id"] for t in agv_common.own_running_tasks(tasks, scope)]
        self.assertEqual(own(self.tasks(a=2, b=2), self.MULTI), ["a"])
        self.assertEqual(own([{"id": 7, "scheduleStatus": 2}], self.MULTI), [7])
        self.assertEqual(own(self.tasks(a=1, zzz=1), None), [])                 # 已全部暂停时不需要配置
        self.assertEqual(own(self.tasks(x=2), {"single": True, "own": (), "other": ()}), ["x"])
        for scope in (None, self.MULTI):
            with self.assertRaises(ValueError):
                own(self.tasks(a=2, zzz=2), scope)

    def restart(self, scope, *args, stuck=False):
        st = {"moving": False, "speed_measured": dict(x=0, y=0, w=0), "position": dict(x=5, y=2, angle_deg=180, valid=1),
              "vda_path": None, "operation_mode": 7, "outside_safety_zone": False, "quick_stop_word": 0, "emergency_stop_word": 0}
        state, puts = {"a": 2, "b": 2}, []

        def http(method, url, **_):
            if method == "PUT":
                action, tid = url.split("/")[-2:]
                puts.append((action, tid))
                if not stuck:
                    state[tid] = 2 if action == "start" else 1
                return 204, ""
            return 200, json.dumps({"items": self.tasks(**state), "totalCount": 2})
        r = qr_safe_restart
        with mock.patch.object(sys, "argv", ["restart", *args]), mock.patch("time.sleep"), mock.patch.object(r, "log"), \
                mock.patch.object(r, "exclusive_lock", return_value=nullcontext()), \
                mock.patch.object(r, "check_qr_loc_health", return_value=dict(suspected_hang=False)), \
                mock.patch.object(r, "read_recent_barcode", return_value={"tag": 18, "age_s": 0.1}), \
                mock.patch.object(r, "fetch_status", return_value=st), mock.patch.object(r, "http_req", side_effect=http), \
                mock.patch.object(r, "load_task_scope", **scope), mock.patch("subprocess.run") as cmd:
            cmd.return_value.returncode = 0
            return r.main(), puts, cmd.called

    def test_restart_leaves_other_vehicles_running(self):
        self.assertEqual(self.restart(dict(return_value=self.MULTI), "--resume"), (0, [("pause", "a"), ("start", "a")], True))
        # 调度回复成功但任务其实没停下来：复核必须拦住
        self.assertEqual(self.restart(dict(return_value=self.MULTI), stuck=True), (1, [("pause", "a")], False))
        for scope in (dict(return_value=None), dict(side_effect=ValueError("坏配置")),
                      dict(return_value=dict(self.MULTI, other=frozenset()))):
            self.assertEqual(self.restart(scope), (1, [], False))

    def test_recovery_pauses_only_own_tasks(self):
        r = qr_safe_recover
        page = (200, json.dumps({"items": self.tasks(a=2, b=2), "totalCount": 2}))
        with mock.patch.object(r, "log_msg"), mock.patch.object(r, "http_req", side_effect=[page, (204, "")]), \
                mock.patch.object(r, "load_task_scope", return_value=self.MULTI):
            self.assertEqual(r.pause_scheduled_tasks(), ["a"])
        with mock.patch.object(r, "log_msg"), mock.patch.object(r, "http_req", side_effect=[page]), \
                mock.patch.object(r, "load_task_scope", return_value=None):
            with self.assertRaises(RuntimeError):
                r.pause_scheduled_tasks()


class FakeCamera:
    """模拟相机接口与读码：亮度超出可读范围就读不到码。"""

    def __init__(self, values, readable=(20, 75), tag=18):
        self.values, self.readable, self.tag = dict(values), readable, tag
        self.clock, self.writes, self.st = 1000.0, [], {
            "operation_mode": 7, "moving": False, "speed_measured": {"x": 0, "y": 0, "angular": 0}, "vda_path": None,
            "position": {"valid": 1}, "emergency_stop_word": 0, "quick_stop_word": 0}
        self.tasks = []

    def http(self, method, url, payload=None, **_):
        if "scheduled" in url:
            return 200, json.dumps({"items": self.tasks, "totalCount": len(self.tasks)})
        if method == "POST":
            self.values = {k: payload[k] for k in qr_camera.TUNE_KEYS}
            self.writes.append(payload["brightness"])
            return 200, ""
        return 200, json.dumps(self.values)

    def barcode(self, seconds=3.0, **_):
        lo, hi = self.readable
        brightness = self.values["brightness"]
        if not isinstance(brightness, (int, float)) or not lo <= brightness <= hi:
            return None
        return {"tag": self.tag, "ts": self.clock, "age_s": 0.0}

    def sleep(self, sec):
        self.clock += sec


class TestV32Camera(unittest.TestCase):
    BASE = {"gain": 80, "brightness": 40, "strobe_shift": 0, "exposure_time": 80}

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.baseline, self.history = (os.path.join(tmp.name, n) for n in ("base.json", "hist.jsonl"))
        self.dir = tmp.name
        with open(self.baseline, "w") as f:
            json.dump({"values": self.BASE}, f)

    def run_cam(self, cam, *argv):
        c = qr_camera
        with mock.patch.multiple(c, BASELINE_FILE=self.baseline, HISTORY_FILE=self.history, OUT_DIR=self.dir,
                                 http_req=cam.http, fetch_status=lambda: cam.st, read_recent_barcode=cam.barcode,
                                 check_qr_loc_health=lambda: {"suspected_hang": False}, load_task_scope=lambda: None,
                                 exclusive_lock=lambda _p: nullcontext()), \
                mock.patch.object(c.time, "sleep", cam.sleep), mock.patch.object(c.time, "monotonic", lambda: cam.clock), \
                mock.patch.object(c.time, "time", lambda: cam.clock), \
                mock.patch.object(sys, "argv", ["cam", *argv]), redirect_stdout(io.StringIO()) as out:
            return c.main(), out.getvalue()

    def test_set_is_limited_to_small_steps_near_baseline(self):
        for args in (["--brightness", "0"], ["--brightness", "1000"], ["--brightness", "55"], ["--brightness", "15"],
                     ["--gain", "200"], ["--exposure", "1"], ["--strobe-shift", "400"], ["--strobe-shift", "-150"]):
            cam = FakeCamera(self.BASE)
            self.assertEqual(self.run_cam(cam, "set", *args, "--apply")[0], 1, args)
            self.assertEqual(cam.writes, [], args)
        cam = FakeCamera(dict(self.BASE, brightness=75))                        # 单步不大，但已超出基线窗口
        cam.readable = (0, 999)
        self.assertEqual(self.run_cam(cam, "set", "--brightness", "84", "--apply")[0], 1)
        self.assertEqual(cam.writes, [])
        cam = FakeCamera(self.BASE)
        self.assertEqual(self.run_cam(cam, "set", "--brightness", "50")[0], 0)  # 预览不写入
        self.assertEqual(cam.writes, [])
        self.assertEqual(self.run_cam(cam, "set", "--brightness", "50", "--exposure", "90", "--apply")[0], 0)
        self.assertEqual((cam.writes, cam.values["exposure_time"]), ([50], 90))

    def test_unreadable_after_write_is_reverted(self):
        cam = FakeCamera(self.BASE, readable=(20, 45))
        rc, out = self.run_cam(cam, "set", "--brightness", "50", "--apply")
        self.assertEqual((rc, cam.writes), (1, [50, 40]))
        self.assertIn("已改回原值", out)
        self.assertFalse(os.path.exists(self.history))

    def test_stale_or_different_code_does_not_count(self):
        for fault in ("frozen", "other", "dropout", "blink", "late"):
            cam = FakeCamera(self.BASE)
            good = cam.barcode

            def bad(seconds=3.0, fault=fault, cam=cam, good=good, **_):
                bc = good()
                if not cam.writes:
                    return bc
                if fault == "frozen":
                    return dict(bc, ts=999.0)
                if fault == "other":
                    return dict(bc, tag=19)
                if fault == "blink":                                              # 中途短暂读成别的码
                    return dict(bc, tag=19 if 1001.0 < cam.clock < 1001.3 else 18)
                if fault == "late":                                               # 大多是写入前的旧帧
                    return bc if cam.clock > 1003.7 else dict(bc, ts=cam.clock - 500.0)
                return bc if cam.clock < 1002.0 else None
            cam.barcode = bad
            self.assertEqual(self.run_cam(cam, "set", "--brightness", "50", "--apply")[0], 1, fault)
            self.assertEqual(cam.writes, [50, 40], fault)

    def test_restore_works_when_nothing_can_be_read(self):
        for brightness in (0, 300, 99999, None):                                 # 包括超出接口范围的异常值
            cam = FakeCamera(dict(self.BASE, brightness=brightness))
            cam.st = dict(cam.st, operation_mode=6, position={"valid": 0}, quick_stop_word=4)
            self.assertEqual(self.run_cam(cam, "restore")[0], 0)
            self.assertEqual(cam.writes, [])
            self.assertEqual(self.run_cam(cam, "restore", "--apply")[0], 0, brightness)
            self.assertEqual(cam.values, self.BASE)
        for change in ({"moving": True}, {"vda_path": {"order_id": "A", "nodes": []}}):
            cam = FakeCamera(dict(self.BASE, brightness=70))
            cam.st = dict(cam.st, **change)
            self.assertEqual(self.run_cam(cam, "restore", "--apply")[0], 1)
            self.assertEqual(cam.writes, [])
        cam = FakeCamera(dict(self.BASE, brightness=70))
        cam.tasks = [{"id": "x", "scheduleStatus": 2}]
        self.assertEqual(self.run_cam(cam, "restore", "--apply")[0], 1)
        self.assertEqual(cam.writes, [])

    def test_trial_values_do_not_become_baseline(self):
        cam = FakeCamera(self.BASE)
        self.assertEqual(self.run_cam(cam, "set", "--brightness", "50", "--apply")[0], 0)
        self.assertEqual(self.run_cam(cam, "baseline")[0], 1)                   # 已有基线
        os.rename(self.baseline, self.baseline + ".lost")
        self.assertEqual(self.run_cam(cam, "baseline")[0], 1)                   # 基线丢了，也不能拿试验值顶替
        self.assertFalse(os.path.exists(self.baseline))
        os.rename(self.baseline + ".lost", self.baseline)
        self.assertEqual(self.run_cam(cam, "baseline", "--force")[0], 0)        # 人工确认
        self.assertEqual(len([n for n in os.listdir(self.dir) if n.endswith(".bak")]), 1)
        os.remove(self.baseline)
        cam.readable = (0, 1)
        self.assertEqual(self.run_cam(cam, "baseline", "--force")[0], 1)        # 读不到码时不能存基线


if __name__ == "__main__":
    unittest.main(verbosity=2)
