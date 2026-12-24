#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard v3.5 现场实测修补回归测试（基于 0.5->2.0 m/s 298 趟耐力审计）：
  1. qr_alert_watch: 2400 行 vehicle 日志 + br100 交叉时间戳，彻底消除 0.8s 盲区假 moving_no_barcode；
  2. agv_common + qr_calibrate: FailRoiDump 上下边缘半截残帧 (cy<r 或 cy>800-r) 与完整入画真失败分离；
  3. qr_calibrate: 非本路线合法绕行（如 0.5 m/s 经下层环线 旁路环线）自动切段，免误计 37%/maxC=27 假漏码，
     同时保持直道真实漏码 100% 严格拦截；
  4. qr_calibrate: 单码贴纸突发污损/划伤断崖检测（如单码占 86.6% 漏码或后半段断崖退化）。
"""

import os
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
sys.path.insert(0, TOOLS)

import qr_alert_watch
import qr_calibrate
import agv_common


class TestV35FieldFixes(unittest.TestCase):
    def test_01_alert_watch_no_blind_spot_2400_lines_and_br100(self):
        """复现 0.5m/s 充电段：读码距今 2.1s（已滚出旧 400 行/0.8s 窗口），v3.5 必须不误报。"""
        now = 1797840000.0
        bc_ts = now - 2.1
        with tempfile.TemporaryDirectory() as td:
            veh_log = os.path.join(td, "vehicle")
            br_log = os.path.join(td, "br100")
            # 写一条 2.1s 前的 barcode，再追加 1050 行空状态行（约 2.1s × 500行/s，远超旧 400 行上限）
            lines = [
                "state %.3f 1 7 0 0 0 0 0 0 1" % bc_ts,
                "barcode 0.000 23 %d 5 -10 900" % int(bc_ts * 1000),
            ]
            for i in range(1050):
                t = bc_ts + 0.002 * (i + 1)
                lines.append("state %.3f 1 7 0 0 0 0 0 0 1" % t)
            with open(veh_log, "w", encoding="utf-8") as f:
                f.write("\n".join(lines) + "\n")
            with open(br_log, "w", encoding="utf-8") as f:
                f.write("barcode %.3f x_:50 y_:-100 angle_:900 tag_:23 \n" % bc_ts)

            with mock.patch("qr_alert_watch.time.time", return_value=now):
                h = qr_alert_watch.read_barcode_health(log_path=veh_log, br100_path=br_log)
            self.assertIsNotNone(h)
            self.assertAlmostEqual(h["last_bc_ts"], bc_ts, delta=0.05)

            st_moving = {
                "moving": True,
                "speed_measured": {"x": 500.0, "y": 0.0, "angular": 0.0},
                "position": {"x": 9400, "y": 1600, "angle_deg": 0.0, "valid": 1},
                "outside_safety_zone": False,
                "quick_stop_word": 0,
                "emergency_stop_word": 0,
            }
            alerts = dict(qr_alert_watch.evaluate(st_moving, h, now_ts=now, missing_s=5.0))
            self.assertNotIn("moving_no_barcode", alerts)

            # 若 vehicle 滚出超过 4.8s 但 br100 仍有 1.5s 前的读码，br100 交叉兜底也不误报
            br_fresh_ts = now - 1.5
            with open(br_log, "a", encoding="utf-8") as f:
                f.write("barcode %.3f x_:10 y_:20 angle_:900 tag_:24 \n" % br_fresh_ts)
            with open(veh_log, "w", encoding="utf-8") as f:
                for i in range(2600):
                    f.write("state %.3f 1 7 0 0 0 0 0 0 1\n" % (now - 0.001 * (2600 - i)))
            with mock.patch("qr_alert_watch.time.time", return_value=now):
                h2 = qr_alert_watch.read_barcode_health(log_path=veh_log, br100_path=br_log)
            self.assertAlmostEqual(h2["last_bc_ts"], br_fresh_ts, delta=0.05)

            # 真正超过 4.5s 未读码（vehicle 与 br100 均停更 5.2s）必须继续准确报警
            stale_ts = now - 5.2
            with open(br_log, "w", encoding="utf-8") as f:
                f.write("barcode %.3f x_:10 y_:20 angle_:900 tag_:24 \n" % stale_ts)
            with mock.patch("qr_alert_watch.time.time", return_value=now):
                h3 = qr_alert_watch.read_barcode_health(log_path=veh_log, br100_path=br_log)
            alerts3 = dict(qr_alert_watch.evaluate(st_moving, h3, now_ts=now))
            self.assertIn("moving_no_barcode", alerts3)

    def test_02_border_clipped_fail_roi_separation(self):
        """复现 1.0/2.0 m/s 健康运行：95% FailRoiDump 为上下边缘半截残帧，不误报退化/拦门禁。"""
        # 构造 1 分钟日志：75 帧上下边缘截断 (cy=10 / cy=720, r=138) + 2 帧完整入画失败 (cy=400, cx=640)
        lines = ["DataReceivedCallback :"] * 500
        for i in range(75):
            cy = 10 if i % 2 == 0 else 720
            lines.append("FailRoiDump: /var/log/agv/localization/qr_code/fail_roi/fail_dmtx_%d_img%d_c600x%d_r138.png" % (i, 1000 + i, cy))
            lines.append("Error: clearing grid black num: 33 > CLEAR_CROSS_MAX_COUNT.")
        for i in range(2):
            lines.append("FailRoiDump: /var/log/agv/localization/qr_code/fail_roi/fail_dmtx_%d_img%d_c640x400_r138.png" % (900 + i, 5000 + i))

        j = agv_common.parse_qr_loc_journal_lines(lines, window_sec=60.0)
        self.assertEqual(j["fail_roi_parsed"], 77)
        self.assertEqual(j["fail_roi_border_clipped"], 75)
        self.assertEqual(j["fail_roi_inframe"], 2)
        self.assertGreater(j["fail_roi_border_pct"], 95.0)
        self.assertEqual(j["inframe_fail_per_min"], 2.0)

        # check_qr_loc_health 不应误报 decode_degraded
        st_run = {
            "moving": True,
            "speed_measured": {"x": 2000.0, "y": 0.0, "angular": 0.0},
            "position": {"x": 0, "y": 462, "angle_deg": 0.0, "valid": 1},
        }
        with mock.patch("subprocess.run", side_effect=[
            mock.Mock(returncode=0, stdout="active\n"),
            mock.Mock(returncode=0, stdout="10010\n"),
            mock.Mock(returncode=0, stdout="45.0\n"),
        ]), mock.patch("os.path.exists", return_value=True), \
                mock.patch("os.path.getmtime", return_value=time.time() - 0.5):
            h = agv_common.check_qr_loc_health(vehicle_status=st_run, journal_stats=j)
        self.assertEqual(h["state"], "ok")
        self.assertFalse(h["decode_degraded"])

        # speed-gate 在零漏码样本 + 97% 边缘残帧日志下应通过
        route = [str(x) for x in range(11, 21)]
        rows = []
        t = 1797840000.0
        for trip in range(24):
            seq = route if trip % 2 == 0 else list(reversed(route))
            for tag in seq:
                rows.append({"tag": tag, "t0": t, "n": 3, "spd_max": 2000.0, "bx_max_abs": 16.0, "dwell": False})
                t += 0.4
            t += 6.0
        res_ok = qr_calibrate.evaluate_speed_gate(rows, route, journal_stats=j, target_speed_mps=2.0)
        self.assertTrue(res_ok["passed"], res_ok["reasons"])

        # 但若完整入画失败率飙升 (>=15/分，如高速真漏码或贴纸大面积污损)，仍必须严格拦截！
        bad_lines = ["DataReceivedCallback :"] * 500
        for i in range(25):
            bad_lines.append("FailRoiDump: /var/log/agv/localization/qr_code/fail_roi/fail_dmtx_%d_img%d_c620x380_r138.png" % (i, 7000 + i))
        j_bad = agv_common.parse_qr_loc_journal_lines(bad_lines, window_sec=60.0)
        self.assertEqual(j_bad["inframe_fail_per_min"], 25.0)
        res_bad = qr_calibrate.evaluate_speed_gate(rows, route, journal_stats=j_bad, target_speed_mps=2.0)
        self.assertFalse(res_bad["passed"])

    def test_03_detour_auto_split_no_phantom_miss_while_real_miss_caught(self):
        """复现 0.5 m/s 绕行下层环线 旁路环线：不误报 37%/maxC=27；直道真漏码仍严格拦截。"""
        route = ["54", "53", "52", "51", "50", "49", "48", "47", "37", "11", "12", "13", "14", "15", "20", "21", "22", "23", "24", "25"]
        rows = []
        t = 1797840000.0
        # 实际路径绕过 12..15，经下层环线 10->9->8->7->6->5->4->3->2->1 衔接 11->20
        actual_seq = ["54", "53", "52", "51", "50", "49", "48", "47", "37", "11",
                      "10", "9", "8", "7", "6", "5", "4", "3", "2", "1",
                      "20", "21", "22", "23", "24", "25"]
        for trip in range(4):
            seq = actual_seq if trip % 2 == 0 else list(reversed(actual_seq))
            for tag in seq:
                rows.append({"tag": tag, "t0": t, "n": 8, "spd_max": 510.0, "bx_max_abs": 18.0, "dwell": False})
                t += 1.5
            t += 6.0

        res = qr_calibrate.evaluate_speed_gate(
            rows, route, target_speed_mps=0.5, min_passes=40, trip_gap_sec=12.0)
        self.assertEqual(res["metrics"]["total_missed"], 0, res)
        self.assertEqual(res["metrics"]["max_consec_missed"], 0)
        self.assertEqual(res["metrics"]["broken_trips"], 0)
        self.assertEqual(res["metrics"]["detour_splits"], 4)

        # 对照：没有非路线码，直道真的连续漏掉 49、48 -> 必须严格报漏码
        real_miss_rows = [r for r in rows if r["tag"] not in ("49", "48")]
        res_real = qr_calibrate.evaluate_speed_gate(
            real_miss_rows, route, target_speed_mps=0.5, min_passes=40, trip_gap_sec=12.0)
        self.assertGreaterEqual(res_real["metrics"]["max_consec_missed"], 2)
        self.assertGreater(res_real["metrics"]["total_missed"], 0)
        self.assertFalse(res_real["passed"])

    def test_04_single_tag_sticker_damage_cliff_detector(self):
        """复现 单码贴纸突发污损/划伤断崖：自动识别异常单码并给出扣除后净漏读率。"""
        route = [str(x) for x in range(45, 55)]
        rows = []
        t = 1797840000.0
        for trip in range(40):
            seq = route if trip % 2 == 0 else list(reversed(route))
            for tag in seq:
                # 前 20 趟全部 100% 命中；后 20 趟 53 号码突发 60% 漏读（模拟贴纸划伤）
                if tag == "53" and trip >= 20 and trip % 5 in (0, 1, 2):
                    t += 0.4
                    continue
                rows.append({"tag": tag, "t0": t, "n": 3, "spd_max": 2000.0, "bx_max_abs": 18.0, "dwell": False})
                t += 0.4
            t += 6.0

        res = qr_calibrate.evaluate_speed_gate(rows, route, target_speed_mps=2.0)
        anoms = res["sticker_anomalies"]
        self.assertEqual(len(anoms), 1)
        self.assertEqual(anoms[0]["tag"], "53")
        self.assertTrue(anoms[0]["cliff"])
        self.assertTrue(anoms[0]["dominant"])
        self.assertEqual(anoms[0]["first_half_miss_pct"], 0.0)
        self.assertGreaterEqual(anoms[0]["second_half_miss_pct"], 50.0)
        self.assertEqual(res["metrics"]["miss_rate_excl_anomalies_pct"], 0.0)

    def test_05_stale_echo_frame_does_not_split_healthy_trip(self):
        """复现 2.0 m/s 偶发 1 帧滞后旧码回声（48->47->[0.06s旧48]->46）：不误拆行程/不造假漏码。"""
        route = [str(x) for x in range(44, 51)]
        rows = []
        t = 1797840000.0
        for trip in range(32):
            seq = route if trip % 2 == 0 else list(reversed(route))
            for tag in seq:
                rows.append({"tag": tag, "t0": t, "t1": t + 0.04, "n": 2, "spd_max": 2000.0, "bx_max_abs": 16.0, "dwell": False})
                # 在第 5 趟倒行 (50->44) 经过 47 后 0.06s 插入 1 条滞后旧帧 48
                if trip == 5 and tag == "47":
                    rows.append({"tag": "48", "t0": t + 0.10, "t1": t + 0.10, "n": 1, "spd_max": 2000.0, "bx_max_abs": 18.0, "dwell": False})
                t += 0.40
            t += 6.0

        res = qr_calibrate.evaluate_speed_gate(rows, route, target_speed_mps=2.0)
        self.assertEqual(res["metrics"]["stale_echoes"], 1)
        self.assertEqual(res["metrics"]["broken_trips"], 0)
        self.assertEqual(res["metrics"]["total_missed"], 0)
        self.assertTrue(res["passed"], res["reasons"])


if __name__ == "__main__":
    unittest.main()
