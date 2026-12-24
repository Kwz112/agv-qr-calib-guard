#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard v3.3 门禁回归测试（对应 DESIGN_v3.3.md 第 4 节）。

覆盖：
  1. AI gate：qr_map_push 的 --dry-run 与真实推送必须显式带 --out，缺 --out 在
     parse_command 阶段即拒绝；带 --out 通过；--out 仍限制在 ai_work 且写一次；
     --rollback/--rollback-to-baseline/--audit-only 可免 --out；旧审批重放不能绕过新规则。
  2. AI gate：qr_safe_recover 白名单移除 --rollback-map-id（--no-rollback 也不放行）。
  3. 脱困换图（仅人工）：执行前必须 assert_vehicle_idle() 全局空闲；只允许策略基线 mapId；
     目标必须已在服务端 map_items 中存在；不重复获取 map_write_session 锁。
  4. qr_status.evaluate_restart_gate 与 qr_safe_restart.restart：unverified/starting
     拒绝重启；suspected_hang 仍拒绝；decode_degraded 仍允许并保留 warning 语义；缺 state
     的旧 mock 不误拒。
  5. SIGHUP：启用路径在有该信号时注册 SIGHUP，断线信号走 KeyboardInterrupt 中止路径并释放
     锁；dry-run 不注册信号、语义不变；无 SIGHUP 的平台不崩溃。

全部离线运行，不依赖 /var/lib/agv-qr-guard，不连接车端或调度。
"""

import io
import json
import os
import shlex
import sys
import tempfile
import time
import unittest
from contextlib import ExitStack, contextmanager, nullcontext, redirect_stdout
from types import SimpleNamespace
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
sys.path.insert(0, TOOLS)

import qr_ai_gate
import qr_map_push
import qr_safe_recover
import qr_safe_restart
import qr_status


class TestAiGateV33(unittest.TestCase):
    """AI gate：--out 必填、--rollback-map-id 禁入白名单。"""

    def setUp(self):
        g = qr_ai_gate
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = os.path.realpath(tmp.name)
        self.dirs = {n: os.path.join(root, n) for n in ("samples", "maps", "work", "approvals")}
        for d in self.dirs.values():
            os.mkdir(d)
        self.src = os.path.join(self.dirs["maps"], "a.jtd")
        self.secret = os.path.join(root, "shadow.jtd")
        for path in (self.src, self.secret):
            with open(path, "w", encoding="utf-8") as f:
                f.write("[]")
        self.ran = []
        for name, value in (("WORK_DIR", self.dirs["work"]), ("APPROVAL_DIR", self.dirs["approvals"]),
                            ("READ_DIRS", (self.dirs["samples"], self.dirs["maps"], self.dirs["work"])),
                            ("execute", lambda argv: self.ran.append(argv) or 0)):
            p = mock.patch.object(g, name, value)
            p.start()
            self.addCleanup(p.stop)

    def send(self, *words):
        with redirect_stdout(io.StringIO()) as out:
            return qr_ai_gate.handle(shlex.join(words)), out.getvalue()

    def request(self, *words):
        import re
        rc, out = self.send(*words)
        self.assertEqual((rc, self.ran), (3, []))
        return re.search(r"审批号: ([0-9a-f]{8})", out).group(1)

    def test_map_push_without_out_is_denied_at_parse_stage(self):
        cases = [
            ["qr_map_push.py", "--src", self.src, "--dry-run"],
            ["qr_map_push.py", "--src", self.src, "--baseline", self.src],
            ["qr_map_push.py", "--src", self.src, "--baseline", self.src, "--dry-run"],
            ["qr_map_push.py", "--src", self.src, "--set-tag", "18=88.5"],
            ["python3", "/opt/agv-qr-guard/tools/qr_map_push.py", "--src", self.src],
        ]
        for words in cases:
            with self.assertRaises(qr_ai_gate.Denied, msg=words) as cm:
                self.send(*words)
            self.assertIn("--out", str(cm.exception))
            with self.assertRaises(qr_ai_gate.Denied, msg=words):
                qr_ai_gate.parse_command(shlex.join(words))
        # 在 parse_command 阶段拒绝：不生成审批申请、不执行
        self.assertEqual(os.listdir(self.dirs["approvals"]), [])
        self.assertEqual(self.ran, [])

    def test_map_push_with_out_passes_and_exempt_modes_stay_available(self):
        out = os.path.join(self.dirs["work"], "next.jtd")
        argv, approval, inputs = qr_ai_gate.parse_command(
            shlex.join(["qr_map_push.py", "--src", self.src, "--out", out, "--dry-run"]))
        self.assertEqual(argv[0], "qr_map_push.py")
        self.assertIn("--out", argv)
        self.assertEqual(inputs, [os.path.realpath(self.src)])
        self.assertFalse(approval)  # 带 --out 的预览可直接执行
        _, approval, _ = qr_ai_gate.parse_command(
            shlex.join(["qr_map_push.py", "--src", self.src, "--baseline", self.src, "--out", out]))
        self.assertTrue(approval)   # 带 --out 的真实推送仍需人工审批
        for words, expect in (
                (["qr_map_push.py", "--src", self.src, "--out", out, "--dry-run"], False),
                (["qr_map_push.py", "--audit-only", "--src", self.src], False),
                (["qr_map_push.py", "--rollback"], True),
                (["qr_map_push.py", "--rollback-to-baseline"], True),
                (["qr_map_push.py", "--rollback-to-baseline", "--baseline", self.src], True)):
            _, approval, _ = qr_ai_gate.parse_command(shlex.join(words))
            self.assertEqual(approval, expect, words)
        # 带 --out 的预览可直接执行
        self.assertEqual(self.send("python3", "/opt/agv-qr-guard/tools/qr_map_push.py",
                                   "--src", self.src, "--out", out, "--dry-run")[0], 0)
        self.assertEqual(len(self.ran), 1)
        # 带 --out 的真实推送：返回审批号，未执行
        self.ran.clear()
        rid = self.request("qr_map_push.py", "--src", self.src, "--baseline", self.src, "--out", out)
        self.assertRegex(rid, r"^[0-9a-f]{8}$")

    def test_out_path_still_restricted_and_write_once(self):
        out = os.path.join(self.dirs["work"], "next.jtd")
        for bad in ("/etc/cron.d/x.jtd", self.dirs["work"] + "/../x.jtd", self.src,
                    os.path.join(self.dirs["work"], "noext")):
            with self.assertRaises(qr_ai_gate.Denied, msg=bad):
                qr_ai_gate.parse_command(
                    shlex.join(["qr_map_push.py", "--src", self.src, "--out", bad, "--dry-run"]))
        with open(out, "w", encoding="utf-8") as f:
            f.write("[]")
        with self.assertRaises(qr_ai_gate.Denied):
            qr_ai_gate.parse_command(
                shlex.join(["qr_map_push.py", "--src", self.src, "--out", out, "--dry-run"]))
        self.assertEqual(self.ran, [])

    def test_recover_rollback_map_id_is_not_in_ai_whitelist(self):
        for words, bad_flag in (
                (["qr_safe_recover.py", "--dry-run", "--rollback-map-id", "map-1"], "--rollback-map-id"),
                (["qr_safe_recover.py", "--enable-rd-auto-recover", "--rollback-map-id", "map-1"],
                 "--rollback-map-id"),
                (["qr_safe_recover.py", "--enable-rd-auto-recover", "--allow-safe-restart",
                  "--rollback-map-id", "map-1"], "--rollback-map-id"),
                (["qr_safe_recover.py", "--dry-run", "--no-rollback"], "--no-rollback")):
            with self.assertRaises(qr_ai_gate.Denied, msg=words) as cm:
                self.send(*words)
            self.assertIn(bad_flag, str(cm.exception))
        self.assertEqual(self.ran, [])
        # dry-run 仍免审批直接执行；启用脱困仍需人工审批
        self.assertEqual(self.send("qr_safe_recover.py", "--dry-run")[0], 0)
        self.assertEqual(len(self.ran), 1)
        self.ran.clear()
        self.request("qr_safe_recover.py", "--enable-rd-auto-recover", "--allow-safe-restart")

    def test_old_approved_requests_cannot_bypass_new_rules(self):
        now = time.time()
        cases = [
            ("deadbeef", ["qr_map_push.py", "--src", self.src, "--baseline", self.src]),
            ("cafebabe", ["qr_safe_recover.py", "--enable-rd-auto-recover", "--rollback-map-id", "map-1"]),
        ]
        for rid, argv in cases:
            req = {"id": rid, "argv": argv, "hashes": {}, "requested_at": now,
                   "status": "approved", "approved_at": now}
            with open(os.path.join(self.dirs["approvals"], rid + ".json"), "w", encoding="utf-8") as f:
                json.dump(req, f)
            with self.assertRaises(qr_ai_gate.Denied, msg=argv):
                self.send("run", rid)
        self.assertEqual(self.ran, [])
        # 执行前按新规则复核失败：申请未被标记为已用
        self.assertEqual(sorted(os.listdir(self.dirs["approvals"])),
                         ["cafebabe.json", "deadbeef.json"])


class TestRecoverRollbackGates(unittest.TestCase):
    """仅人工脱困换图：全局空闲 + 仅基线 mapId + 服务端存在；不重复拿写图锁。"""

    def env(self, *, baseline="base-map", items=None, active=None, idle_error=None,
            baseline_error=None, force_rc=0):
        if items is None:
            items = [{"id": "base-map", "name": "base"}, {"id": "bad-map", "name": "bad"}]
        stack = ExitStack()
        self.addCleanup(stack.close)
        log = stack.enter_context(mock.patch.object(qr_safe_recover, "log_msg"))
        idle = stack.enter_context(mock.patch.object(
            qr_map_push, "assert_vehicle_idle", side_effect=idle_error))
        if baseline_error is None:
            base = stack.enter_context(mock.patch.object(
                qr_map_push, "baseline_map_id", return_value=baseline, create=True))
        else:
            base = stack.enter_context(mock.patch.object(
                qr_map_push, "baseline_map_id", side_effect=baseline_error, create=True))
        items_mock = stack.enter_context(mock.patch.object(
            qr_map_push, "map_items", return_value=items))
        active_mock = stack.enter_context(mock.patch.object(
            qr_map_push, "get_active_map", return_value=active))
        switch = stack.enter_context(mock.patch.object(qr_map_push, "switch_map"))
        push = stack.enter_context(mock.patch.object(
            qr_map_push, "force_push", return_value=force_rc))
        # 调用方已持有 recover/restart 锁：这里不得再进入写图会话或重新加锁
        session = stack.enter_context(mock.patch.object(qr_map_push, "map_write_session"))
        lock = stack.enter_context(mock.patch.object(qr_map_push, "exclusive_lock"))
        return SimpleNamespace(log=log, idle=idle, base=base, items=items_mock, active=active_mock,
                               switch=switch, push=push, session=session, lock=lock)

    def test_no_map_id_does_not_touch_map(self):
        env = self.env()
        qr_safe_recover.rollback_map_if_specified("")
        env.idle.assert_not_called()
        env.base.assert_not_called()
        env.switch.assert_not_called()
        env.push.assert_not_called()

    def test_requires_global_idle(self):
        env = self.env(active={"id": "bad-map"},
                       idle_error=ValueError("仍有运行中的定时任务，请先在调度页面暂停，再换图"))
        with self.assertRaises(RuntimeError) as cm:
            qr_safe_recover.rollback_map_if_specified("base-map")
        self.assertIn("仍有运行中的定时任务", str(cm.exception))
        env.idle.assert_called_once_with()
        env.switch.assert_not_called()
        env.push.assert_not_called()
        env.session.assert_not_called()
        env.lock.assert_not_called()

    def test_only_policy_baseline_map_id_allowed(self):
        env = self.env(active={"id": "bad-map"})
        with self.assertRaises(RuntimeError) as cm:
            qr_safe_recover.rollback_map_if_specified("bad-map")
        self.assertIn("仅允许策略基线", str(cm.exception))
        env.idle.assert_called_once_with()
        env.base.assert_called_once_with()
        env.switch.assert_not_called()
        env.push.assert_not_called()

    def test_target_must_exist_on_server(self):
        env = self.env(baseline="base-map", items=[{"id": "bad-map"}], active={"id": "bad-map"})
        with self.assertRaises(RuntimeError) as cm:
            qr_safe_recover.rollback_map_if_specified("base-map")
        self.assertIn("不在服务端地图列表", str(cm.exception))
        env.switch.assert_not_called()
        env.push.assert_not_called()

    def test_baseline_switch_and_push(self):
        env = self.env(baseline="base-map", active={"id": "bad-map"})
        qr_safe_recover.rollback_map_if_specified("base-map")
        self.assertEqual(env.idle.call_count, 2)  # 换图前 + 切换前
        env.base.assert_called_once_with()
        env.switch.assert_called_once_with("bad-map", "base-map", "recover-rollback")
        env.push.assert_called_once_with("DEMO-AGV-01")
        env.session.assert_not_called()
        env.lock.assert_not_called()

    def test_already_on_baseline_only_repushes(self):
        env = self.env(baseline="base-map", active={"id": "base-map"})
        qr_safe_recover.rollback_map_if_specified("base-map")
        env.switch.assert_not_called()
        env.push.assert_called_once_with("DEMO-AGV-01")

    def test_missing_server_baseline_rejected(self):
        env = self.env(baseline_error=ValueError(
            "历史记录中未找到匹配干净基线 SHA(ae305ac0...)的服务端地图"))
        with self.assertRaises(RuntimeError) as cm:
            qr_safe_recover.rollback_map_if_specified("base-map")
        self.assertIn("回滚指定地图失败", str(cm.exception))
        self.assertIn("干净基线", str(cm.exception))
        env.switch.assert_not_called()
        env.push.assert_not_called()

    def test_integrates_with_real_baseline_map_id(self):
        """不 mock baseline_map_id：验证与 task-4 真实实现的接口契约（基线 SHA→mapId）。"""
        sha = "a" * 64
        with tempfile.TemporaryDirectory() as td:
            hist = os.path.join(td, "map_history.jsonl")
            pol = os.path.join(td, "policy.json")
            with open(hist, "w", encoding="utf-8") as f:
                f.write(json.dumps({"action": "push", "source_sha256": sha,
                                    "changes": [], "new_id": "base-map"}) + "\n")
            with open(pol, "w", encoding="utf-8") as f:
                json.dump({"speed_test": {"baseline_sha256": sha}}, f)
            items = [{"id": "base-map", "name": "base"}, {"id": "bad-map", "name": "bad"}]
            with mock.patch.object(qr_safe_recover, "log_msg"), \
                    mock.patch.object(qr_map_push, "HISTORY_FILE", hist), \
                    mock.patch.object(qr_map_push, "POLICY_FILE", pol), \
                    mock.patch.object(qr_map_push, "assert_vehicle_idle") as idle, \
                    mock.patch.object(qr_map_push, "map_items", return_value=items), \
                    mock.patch.object(qr_map_push, "get_active_map", return_value={"id": "bad-map"}), \
                    mock.patch.object(qr_map_push, "switch_map") as switch, \
                    mock.patch.object(qr_map_push, "force_push", return_value=0) as push:
                with self.assertRaises(RuntimeError) as cm:
                    qr_safe_recover.rollback_map_if_specified("bad-map")
                self.assertIn("仅允许策略基线", str(cm.exception))
                switch.assert_not_called()
                qr_safe_recover.rollback_map_if_specified("base-map")
                self.assertEqual(idle.call_count, 3)  # 非基线拒绝前 1 次 + 正常切换前 2 次
                switch.assert_called_once_with("bad-map", "base-map", "recover-rollback")
                push.assert_called_once_with("DEMO-AGV-01")


class TestRestartLocStateGate(unittest.TestCase):
    """unverified/starting 视为定位健康未通过；suspected_hang 仍拒绝；缺 state 不误拒。"""

    st = {"moving": False, "speed_measured": dict(x=0, y=0, w=0),
          "position": dict(x=5, y=2, angle_deg=180, valid=1),
          "vda_path": dict(order_id=None, nodes=[]), "operation_mode": 7,
          "outside_safety_zone": False, "quick_stop_word": 0, "emergency_stop_word": 0}
    bc = {"tag": 18, "age_s": 0.1}
    running = (200, '{"items":[{"id":"a","scheduleStatus":2}]}')
    empty = (200, '{"items":[]}')
    loc = {"service": "active", "pid": 1, "cpu_pct": 5, "br100_age_s": 1, "note": "ok",
           "suspected_hang": False, "state": "ok"}

    def snap(self, loc):
        return {"ok": True, "position": dict(x=0, y=0, angle_deg=0, valid=1), "mode": 7,
                "moving": 0, "stopped": True, "speed_measured": dict(mag_mmps=0, vx=0, vy=0, w=0),
                "outside_safety_zone": 0, "quick_stop_word": 0, "emergency_stop_word": 0,
                "battery_soc": 50, "recent_barcode": dict(tag=18, age_s=0.1, bx=0, by=0),
                "order": dict(order_id=None, total_nodes=0, remaining_nodes=0, has_active=False, known=True),
                "localization": loc}

    def run_restart(self, locs, replies, samples, *args):
        with ExitStack() as ctx:
            def patch(name, **kw):
                return ctx.enter_context(mock.patch.object(qr_safe_restart, name, **kw))
            ctx.enter_context(mock.patch.object(sys, "argv", ["restart", *args]))
            ctx.enter_context(mock.patch("time.sleep"))
            patch("log")
            patch("exclusive_lock", return_value=nullcontext())
            patch("check_qr_loc_health", side_effect=list(locs))
            patch("load_task_scope", return_value={"single": True, "own": frozenset(), "other": frozenset()})
            patch("read_recent_barcode", return_value=self.bc)
            patch("fetch_status", side_effect=samples)
            http = patch("http_req", side_effect=replies)
            cmd = ctx.enter_context(mock.patch("subprocess.run"))
            cmd.return_value.returncode = 0
            return qr_safe_restart.main(), cmd, http

    def test_status_gate_rejects_unverified_and_starting(self):
        for state in ("unverified", "starting"):
            passed, checks = qr_status.evaluate_restart_gate(
                self.snap(dict(self.loc, state=state, note="无法确认")))
            self.assertFalse(passed, state)
            ok, detail = {n: (ok, d) for n, ok, d in checks}["loc_health"]
            self.assertFalse(ok, state)
            self.assertIn(state, detail)
            self.assertIn("拒绝重启", detail)

    def test_status_gate_still_rejects_hang(self):
        for loc in (dict(self.loc, suspected_hang=True, note="br100 停更"),
                    {"service": "active", "pid": 1, "cpu_pct": 90, "br100_age_s": 1,
                     "note": "br100 停更", "suspected_hang": True}):
            passed, checks = qr_status.evaluate_restart_gate(self.snap(loc))
            self.assertFalse(passed)
            ok, detail = {n: (ok, d) for n, ok, d in checks}["loc_health"]
            self.assertFalse(ok)
            self.assertIn("假死", detail)

    def test_status_gate_allows_ok_decode_degraded_and_legacy_mock(self):
        for loc in (dict(self.loc),
                    dict(self.loc, state="decode_degraded", decode_degraded=True),
                    dict(self.loc, state="off_code_floor_search"),
                    {k: v for k, v in self.loc.items() if k != "state"}):
            passed, checks = qr_status.evaluate_restart_gate(self.snap(loc))
            self.assertTrue(passed, loc)
            self.assertTrue({n: ok for n, ok, _ in checks}["loc_health"])

    def test_status_main_decode_degraded_warns_and_unverified_fails(self):
        degraded = dict(self.loc, state="decode_degraded", decode_degraded=True)
        with mock.patch.object(qr_status, "collect_snapshot", return_value=self.snap(degraded)), \
                mock.patch.object(sys, "argv", ["status", "--check-restart"]), \
                redirect_stdout(io.StringIO()) as out:
            rc = qr_status.main()
        self.assertEqual(rc, 0)
        self.assertIn("不代表可以继续跑", out.getvalue())
        with mock.patch.object(qr_status, "collect_snapshot",
                               return_value=self.snap(dict(self.loc, state="unverified", note="无法确认"))), \
                mock.patch.object(sys, "argv", ["status", "--check-restart"]), \
                redirect_stdout(io.StringIO()) as out:
            rc = qr_status.main()
        self.assertEqual(rc, 1)
        self.assertIn("unverified", out.getvalue())
        self.assertIn("拒绝重启", out.getvalue())

    def test_restart_rejects_unverified_and_starting_before_tasks(self):
        for state in ("unverified", "starting"):
            rc, cmd, http = self.run_restart(
                [dict(self.loc, state=state, note="无法确认")], [], [])
            self.assertEqual(rc, 1, state)
            http.assert_not_called()
            cmd.assert_not_called()

    def test_restart_rejects_unverified_on_recheck_after_pause(self):
        rc, cmd, _ = self.run_restart(
            [dict(self.loc), dict(self.loc, state="unverified")],
            [self.running, (204, ""), self.empty], [self.st] * 4)
        self.assertEqual(rc, 1)
        cmd.assert_not_called()

    def test_restart_rejects_hang_even_without_state(self):
        for loc in ({"suspected_hang": True, "note": "hang"},
                    dict(self.loc, suspected_hang=True, state="ok", note="hang")):
            rc, cmd, http = self.run_restart([loc], [], [])
            self.assertEqual(rc, 1)
            http.assert_not_called()
            cmd.assert_not_called()

    def test_restart_accepts_ok_decode_degraded_and_legacy_mock(self):
        for loc in (dict(self.loc),
                    dict(self.loc, state="decode_degraded", decode_degraded=True),
                    {"suspected_hang": False}):
            rc, cmd, http = self.run_restart(
                [loc, loc], [self.running, (204, ""), self.empty], [self.st] * 5)
            self.assertEqual(rc, 0, loc)
            cmd.assert_called_once()


class TestRecoverSighup(unittest.TestCase):
    """启用路径 SIGHUP 走 finally 刹停/解锁；dry-run 语义不变。"""

    def test_enabled_path_registers_sighup_and_dry_run_does_not(self):
        r = qr_safe_recover
        handlers = {}
        fake = SimpleNamespace(SIGINT=2, SIGTERM=15, SIGHUP=1,
                               signal=mock.Mock(side_effect=lambda sig, h: handlers.__setitem__(sig, h)))
        ran = []
        with mock.patch.object(sys, "argv", ["recover", "--enable-rd-auto-recover"]), \
                mock.patch.object(r, "signal", fake), \
                mock.patch.object(r, "exclusive_lock", side_effect=[nullcontext(), nullcontext()]), \
                mock.patch.object(r, "_run", side_effect=lambda args: ran.append(args) or 0):
            rc = r.main()
        self.assertEqual(rc, 0)
        self.assertEqual(len(ran), 1)
        self.assertEqual([c.args[0] for c in fake.signal.call_args_list], [2, 15, 1])
        for sig in (2, 15, 1):
            with self.assertRaises(KeyboardInterrupt):
                handlers[sig](sig, None)
        # dry-run 不注册信号、不拿锁，语义不变
        fake.signal.reset_mock()
        with mock.patch.object(sys, "argv", ["recover", "--dry-run"]), \
                mock.patch.object(r, "signal", fake), \
                mock.patch.object(r, "exclusive_lock") as lock, \
                mock.patch.object(r, "_run", return_value=0) as run:
            self.assertEqual(r.main(), 0)
        fake.signal.assert_not_called()
        lock.assert_not_called()
        run.assert_called_once()

    def test_sighup_aborts_through_cleanup_and_releases_locks(self):
        r = qr_safe_recover
        events = []
        handlers = {}
        fake = SimpleNamespace(SIGINT=2, SIGTERM=15, SIGHUP=1,
                               signal=mock.Mock(side_effect=lambda sig, h: handlers.__setitem__(sig, h)))

        @contextmanager
        def fake_lock(path):
            events.append("+" + path)
            try:
                yield
            finally:
                events.append("-" + path)

        def interrupted(_args):
            events.append("run")
            handlers[1](1, None)  # 模拟 SSH 断线 SIGHUP
            return 0

        with mock.patch.object(sys, "argv", ["recover", "--enable-rd-auto-recover"]), \
                mock.patch.object(r, "log_msg") as log, \
                mock.patch.object(r, "signal", fake), \
                mock.patch.object(r, "exclusive_lock", side_effect=fake_lock), \
                mock.patch.object(r, "_run", side_effect=interrupted):
            rc = r.main()
        self.assertEqual(rc, 11)
        self.assertEqual(events, ["+/run/agv-qr-recover.lock", "+/run/agv-qr-restart.lock", "run",
                                  "-/run/agv-qr-restart.lock", "-/run/agv-qr-recover.lock"])
        self.assertTrue(any("回码中止" in str(c.args[0]) for c in log.call_args_list))

    def test_platform_without_sighup_still_works(self):
        r = qr_safe_recover
        fake = SimpleNamespace(SIGINT=2, SIGTERM=15, signal=mock.Mock())
        with mock.patch.object(sys, "argv", ["recover", "--enable-rd-auto-recover"]), \
                mock.patch.object(r, "signal", fake), \
                mock.patch.object(r, "exclusive_lock", side_effect=[nullcontext(), nullcontext()]), \
                mock.patch.object(r, "_run", return_value=0):
            self.assertEqual(r.main(), 0)
        self.assertEqual([c.args[0] for c in fake.signal.call_args_list], [2, 15])


if __name__ == "__main__":
    unittest.main()
