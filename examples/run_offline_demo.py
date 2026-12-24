#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
End-to-end offline demonstration for agv-qr-calib-guard (no physical AGV required).

Demonstrates:
  1. Generating synthetic bidirectional AGV pass telemetry on maps/demo_track_54.jtd
     with an intentionally crooked floor sticker (Tag 42 skewed by +1.2 deg) and
     a simulated mid-run damaged sticker cliff (Tag 50 missing 60% in the second half).
  2. Running the L1-IRLS de-biased corridor angle solver (`qr_calibrate.solve_corridor_bidirectional`).
  3. Running the Markov reliability & sticker-damage cliff detector (`qr_calibrate.evaluate_speed_gate`).
  4. Running the anti-whip map safety auditor (`qr_map_push.audit_jtd_safety`).
"""

import json
import math
import os
import random
import statistics
import sys
from datetime import datetime, timedelta, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
DEMO_MAP = os.path.join(ROOT, "maps", "demo_track_54.jtd")
RD_POLICY = os.path.join(TOOLS, "map_push_policy.rd_closed.json")
sys.path.insert(0, TOOLS)

import agv_common
import qr_calibrate
import qr_map_push

TZ8 = timezone(timedelta(hours=8))


def generate_synthetic_runs():
    main_route = [str(x) for x in [20, 19, 18, 17, 16, 15, 14, 13, 12, 11] + list(range(37, 55))]
    rng = random.Random(42)
    rows = []
    t = datetime(2026, 6, 1, 10, 0, 0, tzinfo=TZ8).timestamp()

    # Physical ground truth:
    # - Small constant camera mount bias: -0.12 deg (healthy, below 0.40 deg hardware threshold)
    # - Tag 42 floor sticker physically rotated by +1.20 deg
    # - Tag 50 suffers sudden physical scuff/damage after trip 12 (60% miss rate in 2nd half)
    true_tag_err = {"42": 1.20}
    mount_bias = -0.12

    for trip in range(24):
        seq = main_route if trip % 2 == 0 else list(reversed(main_route))
        prev_err = 0.0
        for idx, tag in enumerate(seq):
            if tag == "50" and trip >= 12 and rng.random() < 0.60:
                t += 0.40
                continue
            cur_err = true_tag_err.get(tag, 0.0)
            # In vehicle navigation: reading a crooked tag rotated by +cur_err causes a +cur_err heading jump on entry,
            # and exiting to the next healthy tag produces the opposite -prev_err residual, plus constant mount_bias.
            dev = (cur_err - prev_err) + mount_bias + rng.gauss(0.0, 0.03)
            prev_err = cur_err
            rows.append({
                "tag": tag,
                "t0": round(t, 3),
                "t1": round(t + 0.04, 3),
                "n": 3,
                "dev_med": round(dev, 3),
                "dev_sd": 0.04,
                "spd_max": 2000.0,
                "rot_med": 5.0,
                "straight": idx > 0 and idx < len(seq) - 1,
                "dwell": False,
                "bx_med": round(rng.gauss(0.0, 8.0), 1),
                "bx_max_abs": round(abs(rng.gauss(12.0, 4.0)), 1),
                "by_med": round(rng.gauss(0.0, 10.0), 1),
            })
            t += 0.40
        t += 6.0
    return main_route, rows


def main():
    print("=== [1/4] Synthetic Telemetry Generation (demo_track_54.jtd) ===")
    main_route, rows = generate_synthetic_runs()
    print("Generated %d passes across 24 bidirectional trips (Tag 42 skewed +1.20 deg, mount bias -0.12 deg, Tag 50 damaged after trip 12)." % len(rows))

    print("\n=== [2/4] De-Biased L1-IRLS Bidirectional Corridor Angle Solver ===")
    corridor = [str(x) for x in range(37, 54)]
    fwd_raw, bwd_raw = qr_calibrate.extract_directed_corridor_devs(rows, corridor, max_dt=3.0)
    fwd_med = {t: statistics.median(v) for t, v in fwd_raw.items() if v}
    bwd_med = {t: statistics.median(v) for t, v in bwd_raw.items() if v}
    sol, b_fwd, b_bwd = qr_calibrate.solve_corridor_bidirectional(corridor, fwd_med, bwd_med)
    b_sym = 0.5 * (b_fwd + b_bwd)
    print("Estimated common mount bias: %+.3f deg (ground truth: -0.120 deg)" % b_sym)
    print("Solved Tag 42 correction   : %+.3f deg (magnitude matches 1.20 deg skew)" % sol["42"])
    assert abs(abs(sol["42"]) - 1.20) < 0.25, "Angle solver failed to isolate Tag 42 skew: %s" % sol["42"]
    assert abs(b_sym - (-0.12)) < 0.10, "Angle solver failed to isolate mount bias: %s" % b_sym

    print("\n=== [3/4] Markov Speed-Gate & Sticker-Damage Cliff Detector ===")
    res = qr_calibrate.evaluate_speed_gate(
        rows, main_route, spacing_mm=800.0, target_speed_mps=2.0,
        min_passes=200, trip_gap_sec=12.0, exclude_lat_tags={"20", "54"},
    )
    m = res["metrics"]
    print("Trips=%d | Expected=%d | Seen=%d | Missed=%d (%.2f%%) | Lat P95=%.1fmm" % (
        m["trips"], m["total_expected"], m["total_seen"], m["total_missed"],
        m["miss_rate_pct"], m["lat_p95_mm"]))
    for a in res["sticker_anomalies"]:
        print("  -> Detected damaged sticker: Tag %s (missed %d/%d = %.1f%%, 1st-half %.1f%% -> 2nd-half %.1f%%)" % (
            a["tag"], a["missed"], a["expected"], a["miss_rate_pct"],
            a["first_half_miss_pct"], a["second_half_miss_pct"]))
    print("  -> Net miss rate excluding damaged Tag 50: %.2f%%" % m["miss_rate_excl_anomalies_pct"])
    assert any(a["tag"] == "50" and a["cliff"] for a in res["sticker_anomalies"]), "Expected Tag 50 cliff detection!"

    print("\n=== [4/4] Anti-Whip Map Audit Verification ===")
    with open(DEMO_MAP, encoding="utf-8") as f:
        base_map = json.load(f)
    bad_map = json.loads(json.dumps(base_map))
    for obj in bad_map:
        if str(obj.get("IdN", "")) in ("51", "52", "53") and "RefRad" in obj:
            obj["RefRad"] = str(float(obj["RefRad"]) + math.radians(-1.45))
    nodes, edges = agv_common.parse_jtd(bad_map)
    ok_bad, errs_bad, _ = qr_map_push.audit_jtd_safety(
        bad_map, baseline_data=base_map,
        protected_tags=qr_map_push.protected_tags_for(nodes, edges),
        max_cumulative_tags=32,
        allowed_tags=qr_map_push.load_angle_rules(RD_POLICY)["allowed_tags"],
    )
    print("3-tag consecutive -1.45 deg stack audit -> passed=%s | blocked reason: %s" % (ok_bad, errs_bad[0] if errs_bad else "none"))
    assert not ok_bad, "Anti-whip audit must block 3-tag consecutive large stack!"
    print("\nALL OFFLINE DEMO CHECKS PASSED!")


if __name__ == "__main__":
    main()
