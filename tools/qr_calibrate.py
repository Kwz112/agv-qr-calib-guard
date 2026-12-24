#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[3/6] AGV-QR-Guard 统一只读标定分析与地图审计工具 (v3.3)

合并旧版 qr_solve / qr_solve_linear / qr_verify / qr_report / audit_all_maps，
严格只读分析（不直接改地图、不推送；改图统一走带硬锁的 qr_map_push.py）：

  1. angles     — 双向/单向去偏置 L1-IRLS 走廊角度求解（自动区分东/西行相邻差分，
                  杜绝双向直线冲误指邻码；自动剔除脱困窗并保留 0.4° 硬件偏置门禁）
  2. lateral    — 真符号横向偏移只读诊断（dy = +bx，严禁改 Y）
  3. audit      — 检查 .jtd 地图是否存在 RefRad 清零或锯齿 Y 坐标
  4. speed-gate — 速度档位可靠性硬验收（Markov 连续漏码概率 + MaxMarkerDistance 风险 +
                  横向 P95/Max + 可选 qr_loc 解码失败率审计）

用法：
  python3 qr_calibrate.py angles  --samples /var/lib/agv-qr-guard/samples/samples_YYYYMMDD.jsonl --jtd 当前.jtd [--since 09:30]
  python3 qr_calibrate.py lateral --samples /var/lib/agv-qr-guard/samples/samples_YYYYMMDD.jsonl [--since 09:30]
  python3 qr_calibrate.py audit   --jtd 当前.jtd [--baseline demo_track_54.jtd]
"""

import argparse
import collections
from itertools import groupby
import hashlib
import shlex
import json
import math
import os
import re
import statistics
import sys
from datetime import datetime, timedelta, timezone

from qr_map_push import (POLICY_FILE, audit_jtd_safety, load_angle_rules, load_jtd,
                         load_policy_protected_tags, load_speed_rules, load_stage_context,
                         protected_tags_for, record_stage_result)
from agv_common import (BORDER_CLIPPED_DOMINANT_PCT, INFRAME_FAIL_DEGRADED_PER_MIN, OUT_DIR,
                          finite_number, infer_map_topology, jtd_id, load_jtd_nodes_and_edges,
                          load_rd_closed_config, parse_jtd, parse_qr_loc_journal_lines,
                          tag_frame_to_world_dxy)

TZ8 = timezone(timedelta(hours=8))
DEFAULT_RECOVERY_WINDOWS = os.path.join(OUT_DIR, "recovery_windows.jsonl")
DEFAULT_SPACING_MM = 800.0
SAFE_LATERAL_BUDGET_MM = 25.0
# 速度验收门限。命令行只能收紧，不能放宽。
MAX_MARKER_DIST_MM = 2500.0
MAX_MISS_RATE = 0.02
MIN_GATE_PASSES = 200       # 零漏码时约需 200 次过码，95% 上界才可能证明 1 小时风险 ≤5%
MIN_LATERAL_COVERAGE = 0.9
SPEED_TOLERANCE = 0.1
_JOURNAL_TS_RE = re.compile(
    r"^(\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}:\d{2})(?:[.,]\d+)?(?:Z|[+-]\d{2}:?\d{2})?")


def _journal_ts(line):
    """解析 journalctl short-iso / 'YYYY-MM-DD HH:MM:SS' 行首时间戳；无则返回 None。"""
    m = _JOURNAL_TS_RE.match(line.strip())
    if not m:
        return None
    try:
        return datetime.strptime(m.group(1).replace("T", " "), "%Y-%m-%d %H:%M:%S")
    except ValueError:
        return None


def _hms_seconds(spec):
    parts = str(spec).split(":")
    if len(parts) not in (2, 3):
        raise ValueError("时间格式应为 HH:MM 或 HH:MM:SS: %s" % spec)
    vals = []
    for part in parts:
        if not part.isdigit():
            raise ValueError("时间格式应为 HH:MM 或 HH:MM:SS: %s" % spec)
        vals.append(int(part))
    if not (0 <= vals[0] <= 23 and 0 <= vals[1] <= 59 and (len(vals) == 2 or 0 <= vals[2] <= 59)):
        raise ValueError("时间超出范围: %s" % spec)
    return vals[0] * 3600 + vals[1] * 60 + (vals[2] if len(vals) == 3 else 0)


def _sample_time_window(rows):
    """从样本 t0/t1 推导测试时间窗（当日秒数）；跨午夜或缺失返回 None。"""
    stamps = []
    for row in rows:
        for key in ("t0", "t1"):
            if finite_number(row.get(key)):
                stamps.append(float(row[key]))
    if not stamps:
        return None
    start = datetime.fromtimestamp(min(stamps), TZ8)
    end = datetime.fromtimestamp(max(stamps), TZ8)
    if start.date() != end.date():
        return None
    lo = start.hour * 3600 + start.minute * 60 + start.second
    hi = end.hour * 3600 + end.minute * 60 + end.second
    return (lo, hi) if lo <= hi else None


def _sample_sessions(rows, gap_s=60.0, route_tags=None, min_tags=4):
    """把参与评估的路线样本按时间断档分成测试时段（完整 datetime，支持跨午夜/多时段）。"""
    spans = []
    for row in rows:
        if route_tags is not None and row.get("tag") not in route_tags:
            continue
        t0 = row.get("t0")
        t1 = row.get("t1")
        if not finite_number(t0):
            continue
        t0 = float(t0)
        end = float(t1) if finite_number(t1) and float(t1) >= t0 else t0
        spans.append((t0, end, str(row.get("tag"))))
    if not spans:
        return []
    spans.sort()
    merged = []
    for start, end, tag in spans:
        if merged and start <= merged[-1][1] + gap_s:
            merged[-1] = (merged[-1][0], max(merged[-1][1], end), merged[-1][2] | {tag})
        else:
            merged.append((start, end, {tag}))
    return [(datetime.fromtimestamp(s, TZ8).replace(tzinfo=None),
             datetime.fromtimestamp(e, TZ8).replace(tzinfo=None))
            for s, e, tags in merged if len(tags) >= min_tags]


def _read_journal_sessions(path, sessions):
    """按样本时段（完整 datetime，含跨午夜）筛选带时间戳的 journal；返回 (每时段行, 无时间戳行, 全部行)。

    --since/--until 已用于过滤样本；journal 只按样本实际时段绑定，不再按当日秒数二次过滤，
    避免跨午夜时把样本时段内的失败日志误删。
    """
    per = [[] for _ in sessions]
    unparsed, all_lines = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            all_lines.append(line)
            dt = _journal_ts(line)
            if dt is None:
                unparsed.append(line)
                continue
            for i, (a, b) in enumerate(sessions):
                if a <= dt <= b:
                    per[i].append((dt, line))
    return per, unparsed, all_lines


def _rows_in_sessions(rows, sessions):
    """只保留落在有效测试时段内的样本，剔除测试后挪车/短片段对评估的干扰。"""
    if not sessions:
        return list(rows)
    out = []
    for row in rows:
        t0 = row.get("t0")
        if not finite_number(t0):
            continue
        dt = datetime.fromtimestamp(float(t0), TZ8).replace(tzinfo=None)
        if any(a <= dt <= b for a, b in sessions):
            out.append(row)
    return out


def _aggregate_journal_stats(per):
    """每个样本时段单独算失败率，取最差时段（不跨时段平均，避免空闲时段稀释）；v3.5 保留边缘残帧与完整入画统计。"""
    stats, total_lines, windows = [], 0, 0.0
    roi_parsed = roi_border = roi_inframe = 0
    inframe_rates = []
    for entries in per:
        if not entries:
            continue
        stamps = [e[0] for e in entries]
        span = (max(stamps) - min(stamps)).total_seconds()
        window = max(60.0, span)
        st = parse_qr_loc_journal_lines([e[1] for e in entries], window_sec=window)
        stats.append(st)
        total_lines += st.get("total_lines", 0)
        windows += window
        roi_parsed += st.get("fail_roi_parsed", 0)
        roi_border += st.get("fail_roi_border_clipped", 0)
        roi_inframe += st.get("fail_roi_inframe", 0)
        if st.get("inframe_fail_per_min") is not None:
            inframe_rates.append(st["inframe_fail_per_min"])
    if not stats:
        return None, None
    agg = {
        "sessions": len(stats),
        "total_lines": total_lines,
        "decode_fail_per_min": max(s["decode_fail_per_min"] for s in stats),
        "clear_cross_per_min": max(s["clear_cross_per_min"] for s in stats),
        "fail_roi_per_min": max(s["fail_roi_per_min"] for s in stats),
        "fail_roi_parsed": roi_parsed,
        "fail_roi_border_clipped": roi_border,
        "fail_roi_inframe": roi_inframe,
        "fail_roi_border_pct": round(100.0 * roi_border / roi_parsed, 1) if roi_parsed > 0 else None,
        "inframe_fail_per_min": max(inframe_rates) if inframe_rates else None,
    }
    return agg, round(windows, 1)


def _read_journal_window(path, since="", until="", sample_hms=None):
    """读取 journal 并按时间窗过滤；返回 (lines, 时间戳跨度秒或 None)。

    v3.3：除 --since/--until 外，还按样本实际 t0/t1 时间窗裁剪 journal，防止把
    测试窗口外的大量失败/正常日志混入分母（或把测试窗口内的失败稀释掉）。
    """
    since_s = _hms_seconds(since) if since else None
    until_s = _hms_seconds(until) if until else None
    lines, stamps = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            dt = _journal_ts(line)
            if dt is not None:
                sec = dt.hour * 3600 + dt.minute * 60 + dt.second
                if sample_hms is not None and not (sample_hms[0] <= sec <= sample_hms[1]):
                    continue
                if since_s is not None and sec < since_s:
                    continue
                if until_s is not None and sec > until_s:
                    continue
                stamps.append(dt)
                lines.append(line)
                continue
            # 兼容无时间戳的旧导出格式：沿用 v3.2 的粗略位置过滤。
            if since_s is not None and len(line) >= 12 and line[7:12] < since[:5]:
                continue
            if until_s is not None and len(line) >= 12 and line[7:12] > until[:5]:
                continue
            lines.append(line)
    span = (max(stamps) - min(stamps)).total_seconds() if len(stamps) >= 2 else None
    return lines, span


def _sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _format_angle(value):
    """角度按最多 6 位小数输出，保证 AI gate 的 NUMBER/TAG 白名单可直接接受。"""
    text = ("%.6f" % float(value)).rstrip("0").rstrip(".")
    return text if text not in ("", "-0") else "0"


def load_exclude_windows(path):
    windows = []
    if not path:
        return windows
    for name in (path, str(path) + ".1"):
        try:
            with open(name, encoding="utf-8-sig") as f:
                for line in f:
                    if not line.strip():
                        continue
                    r = json.loads(line)
                    if not isinstance(r, dict) or not all(finite_number(r.get(k)) for k in ("t_start", "t_end")):
                        raise ValueError("脱困时间窗记录无效")
                    if r["t_start"] > r["t_end"]:
                        raise ValueError("脱困时间窗起止颠倒")
                    windows.append((r["t_start"] - 1.0, r["t_end"] + 5.0))
        except FileNotFoundError:
            continue
    return windows


def _parse_time_bound(spec, ref_ts):
    if not spec:
        return None
    s = str(spec).strip()
    m_iso = re.fullmatch(r"(\d{4})-(\d{2})-(\d{2})[T ](\d{2}):(\d{2})(?::(\d{2}))?", s)
    if m_iso:
        yy, mo, dd, hh, mm = (int(m_iso.group(i)) for i in range(1, 6))
        ss = int(m_iso.group(6)) if m_iso.group(6) is not None else 0
        return datetime(yy, mo, dd, hh, mm, ss, tzinfo=TZ8).timestamp()
    if ":" in s:
        parts = s.split(":")
        if len(parts) not in (2, 3) or not all(p.isdigit() for p in parts):
            raise ValueError("时间边界参数格式无效: %s" % spec)
        hh, mm = int(parts[0]), int(parts[1])
        ss = int(parts[2]) if len(parts) == 3 else 0
        if not (0 <= hh <= 23 and 0 <= mm <= 59 and 0 <= ss <= 59):
            raise ValueError("时间边界参数超出范围: %s" % spec)
        base_dt = datetime.fromtimestamp(ref_ts, TZ8)
        return base_dt.replace(hour=hh, minute=mm, second=ss, microsecond=0).timestamp()
    val = float(s)
    if not math.isfinite(val):
        raise ValueError("时间边界参数无效")
    return val


def _is_bare_hms(spec):
    return bool(spec) and bool(re.fullmatch(r"\d{1,2}:\d{2}(?::\d{2})?", str(spec).strip()))


def load_jsonl_rows(path, since=None, exclude_windows=None, until=None):
    samples = []
    with open(path, encoding="utf-8-sig", errors="replace") as f:
        for line in f:
            try:
                r = json.loads(line)
                if not isinstance(r, dict):
                    continue
                ts = r.get("t0", r.get("t"))
                if not finite_number(ts):
                    continue
                tag = r.get("tag")
                r["tag"] = jtd_id(int(tag) if isinstance(tag, float) and tag.is_integer() else tag)
                samples.append((ts, r))
            except (ValueError, RecursionError):
                continue
    samples.sort(key=lambda pair: pair[0])
    cutoff = -math.inf
    end_ts = math.inf
    if samples:
        # v3.6 修复（实测复现）：
        # 当日样本文件第 1 行常含前一天过夜驻停码的刷盘记录（如 17:54 混在 samples_20261222.jsonl 开头），
        # 旧版把 --since 锚定到 samples[0][0] 会把 11:10 错锚到前一天 11:10 导致过滤彻底失效。
        # 新契约：纯 HH:MM 默认均锚定到最后样本日期（当日）；仅当确实跨午夜（since_hms > until_hms，
        # 或仅传 since 且锚定到末日后反而晚于最后样本）时，才把 since 自动回拨 1 天到前一日。
        last_ts = samples[-1][0]
        if until:
            end_ts = _parse_time_bound(until, last_ts)
        if since:
            if _is_bare_hms(since):
                anchor_ts = end_ts if math.isfinite(end_ts) else last_ts
                cutoff = _parse_time_bound(since, anchor_ts)
                if until and _is_bare_hms(until) and _hms_seconds(since) > _hms_seconds(until):
                    cutoff -= 86400.0
                elif (not until) and cutoff > last_ts and samples[0][0] < (cutoff - 43200.0):
                    # 典型跨午夜仅传 --since 23:50、末样本在次日 00:10
                    cutoff -= 86400.0
            else:
                cutoff = _parse_time_bound(since, last_ts)
        if since and until and cutoff > end_ts:
            raise ValueError("--since (%s) 晚于 --until (%s)，请检查时间窗或改用 YYYY-MM-DDTHH:MM:SS" % (since, until))

    rows, excluded = [], 0
    windows = iter(sorted(exclude_windows or []))
    win = next(windows, None)
    for ts, r in samples:
        if ts < cutoff or ts > end_ts:
            continue
        while win and win[1] < ts:
            win = next(windows, None)
        if win and win[0] <= ts:
            excluded += 1
        else:
            rows.append(r)
    return rows, excluded


def solve_corridor_prior(tags, devs, prior_lambda=0.12, iters=15):
    """原 L1-IRLS 正规方程。利用相邻差分的三对角结构，每轮时间和空间均为 O(n)。"""
    m = len(tags)
    if m < 3:
        return {t: 0.0 for t in tags}, 0.0
    obs = [devs[t] for t in tags[1:]]
    weights = [prior_lambda] * m
    for _ in range(iters):
        # [T c; c' m-1+ε]。同步求解 T·x=差分右端、T·z=c，再消去全局偏置。
        diag = [w + 2.0 for w in weights]
        diag[0] -= 1.0
        diag[-1] -= 1.0
        x = [-obs[0]] + [a - b for a, b in zip(obs, obs[1:])] + [obs[-1]]
        z = [-1.0] + [0.0] * (m - 2) + [1.0]
        for i in range(1, m):
            diag[i] -= 1.0 / diag[i - 1]
            x[i] += x[i - 1] / diag[i - 1]
            z[i] += z[i - 1] / diag[i - 1]
        for i in reversed(range(m)):
            if diag[i] < 1e-12:
                raise ValueError("求解矩阵奇异")
            x[i] = (x[i] + (x[i + 1] if i + 1 < m else 0.0)) / diag[i]
            z[i] = (z[i] + (z[i + 1] if i + 1 < m else 0.0)) / diag[i]
        bias = (sum(obs) - x[-1] + x[0]) / (m - 1 + 1e-9 - z[-1] + z[0])
        sol = [a - bias * b for a, b in zip(x, z)]
        if not math.isfinite(bias) or not all(map(math.isfinite, sol)):
            raise ValueError("样本超出数值范围")
        weights = [prior_lambda / max(abs(v), 0.15) for v in sol]
    return dict(zip(tags, sol)), bias


def _solve_dense_linear(A, b):
    n = len(b)
    M = [row[:] + [rhs] for row, rhs in zip(A, b)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            raise ValueError("双向求解矩阵奇异")
        M[col], M[piv] = M[piv], M[col]
        diag = M[col][col]
        for j in range(col, n + 1):
            M[col][j] /= diag
        for r in range(n):
            if r != col and M[r][col] != 0.0:
                fac = M[r][col]
                for j in range(col, n + 1):
                    M[r][j] -= fac * M[col][j]
    return [M[i][n] for i in range(n)]


def solve_corridor_bidirectional(tags, fwd_devs, bwd_devs, prior_lambda=0.12, iters=15):
    """
    双向 L1-IRLS 因子图角度求解器（v3.1 — 经 39 号码 +0.676° 受控扰动实测验证）：
      - 正向相邻过码 (k-1 -> k): (Δ[k] - Δ[k-1]) + b_fwd ≈ dev_fwd[k]
      - 反向相邻过码 (k+1 -> k): (Δ[k] - Δ[k+1]) + b_bwd ≈ dev_bwd[k]
      - 彻底消除双向直线冲混算中位数导致的邻码错判（如 38 歪斜被误算到 39），并分离：
          b_sym  = (b_fwd + b_bwd) / 2（硬件安装角 / 整走廊几何偏斜）
          b_asym = (b_fwd - b_bwd) / 2（双向不对称 / Y弯耦合）
    """
    m = len(tags)
    if m < 3:
        return {t: 0.0 for t in tags}, 0.0, 0.0
    fwd_factors = [(k - 1, k, float(fwd_devs[tags[k]])) for k in range(1, m) if tags[k] in fwd_devs]
    bwd_factors = [(k + 1, k, float(bwd_devs[tags[k]])) for k in range(0, m - 1) if tags[k] in bwd_devs]
    if not fwd_factors or not bwd_factors:
        raise ValueError("双向求解需要正/反两个方向均存在有效观测")

    n_var = m + 2  # 0..m-1: Δ_i, m: b_fwd, m+1: b_bwd
    weights = [prior_lambda] * m
    sol = [0.0] * n_var
    for _ in range(iters):
        A = [[0.0] * n_var for _ in range(n_var)]
        rhs = [0.0] * n_var
        for prev_i, cur_i, y in fwd_factors:
            coeffs = ((prev_i, -1.0), (cur_i, 1.0), (m, 1.0))
            for r_i, c_i in coeffs:
                rhs[r_i] += c_i * y
                for r_j, c_j in coeffs:
                    A[r_i][r_j] += c_i * c_j
        for prev_i, cur_i, y in bwd_factors:
            coeffs = ((prev_i, -1.0), (cur_i, 1.0), (m + 1, 1.0))
            for r_i, c_i in coeffs:
                rhs[r_i] += c_i * y
                for r_j, c_j in coeffs:
                    A[r_i][r_j] += c_i * c_j
        for i in range(m):
            A[i][i] += weights[i]
        A[m][m] += 1e-9
        A[m + 1][m + 1] += 1e-9
        sol = _solve_dense_linear(A, rhs)
        if not all(map(math.isfinite, sol)):
            raise ValueError("双向求解超出数值范围")
        weights = [prior_lambda / max(abs(sol[i]), 0.15) for i in range(m)]
    return dict(zip(tags, sol[:m])), sol[m], sol[m + 1]


def extract_directed_corridor_devs(rows, seq, max_dt=3.0):
    """按时间先后识别沿走廊 seq 的正向 (k-1->k) 与反向 (k+1->k) 直行观测。"""
    pos = {t: i for i, t in enumerate(seq)}
    fwd = collections.defaultdict(list)
    bwd = collections.defaultdict(list)
    prev_t = None
    prev_ts = None
    for r in rows:
        t = r.get("tag")
        ts = r.get("t0", r.get("t"))
        if t not in pos or not finite_number(ts):
            prev_t = None
            prev_ts = None
            continue
        if prev_t is not None and prev_ts is not None and 0.0 < (ts - prev_ts) <= max_dt:
            if r.get("straight") is True and finite_number(r.get("dev_med")):
                step = pos[t] - pos[prev_t]
                if step == 1:
                    fwd[t].append(float(r["dev_med"]))
                elif step == -1:
                    bwd[t].append(float(r["dev_med"]))
        prev_t = t
        prev_ts = ts
    return fwd, bwd


def lateral_risk_mm(tags, deltas, spacing_mm=DEFAULT_SPACING_MM):
    worst_seg = 0.0
    worst_run = 0.0
    cur_run = 0.0
    prev_sign = 0
    for t in tags:
        d = deltas.get(t, 0.0)
        spacing = spacing_mm[t] if isinstance(spacing_mm, dict) else spacing_mm
        seg = spacing * math.sin(math.radians(abs(d)))
        worst_seg = max(worst_seg, seg)
        sgn = 1 if d > 0.0 else (-1 if d < 0.0 else 0)
        if sgn != 0 and sgn == prev_sign:
            cur_run += seg
        elif sgn != 0:
            cur_run = seg
        else:
            cur_run = 0.0
        prev_sign = sgn
        worst_run = max(worst_run, cur_run)
    return worst_seg, worst_run


def cmd_angles(args):
    if not (1 <= args.max_tags <= 3 and 0 < args.max_step <= 1.5 and args.min_passes > 0
            and 0 < args.min_change < math.inf and 0 < args.prior_lambda < math.inf):
        raise ValueError("求解参数无效，单次至多 3 码、单码至多 1.5°")
    excl = load_exclude_windows(args.exclude_windows)
    rows, excl_cnt = load_jsonl_rows(args.samples, args.since or None, excl, until=getattr(args, "until", "") or None)
    if excl_cnt:
        print("ℹ️ 已自动剔除 6 模式脱困时间窗样本 %d 条" % excl_cnt)
    tot_cnt = collections.Counter(r["tag"] for r in rows)
    vals_by_tag = collections.defaultdict(list)
    for r in rows:
        if r.get("straight") is True and finite_number(r.get("dev_med")):
            vals_by_tag[r["tag"]].append(float(r["dev_med"]))
    straight_count = sum(map(len, vals_by_tag.values()))
    if straight_count < 20:
        print("直行样本不足: %d 条（至少需要 20 条）" % straight_count)
        return 1

    data = load_jtd(args.jtd)
    ok, errors, _ = audit_jtd_safety(data)
    if not ok:
        raise ValueError("地图审计失败: " + "；".join(errors[:3]))
    nodes, edges = parse_jtd(data)
    node_map = {n["id"]: n for n in nodes}
    topo = infer_map_topology(nodes, edges)
    corridors = topo["corridors"]
    if args.corridors:
        corridors = [[jtd_id(x) for x in part.split(",")] for part in args.corridors.split(";") if part.strip()]
        used = set()
        for seq in corridors:
            for prev, t in zip([None] + seq, seq):
                if t in used or t not in topo["straight_ids"] or (prev and prev not in topo["neighbors"][t]):
                    raise ValueError("手动走廊存在重复码、非直行码或断边")
                used.add(t)

    # 剔除出弯首码。采样缺口必须断开求解，不能让间隔多个节点的观测成为相邻差分。
    eligible = {t for t, vs in vals_by_tag.items() if len(vs) >= args.min_passes
                and len(vs) * 2 >= tot_cnt[t]} - topo["turn_neighbors"] - load_policy_protected_tags()
    angle_rules = load_angle_rules()
    if angle_rules["allowed_tags"] is not None:
        eligible &= angle_rules["allowed_tags"]
        print("策略允许改角码: %s" % ", ".join(sorted(angle_rules["allowed_tags"], key=lambda x: (not x.isdigit(), int(x) if x.isdigit() else x))))
    base_theta = None
    if getattr(args, "baseline", ""):
        with open(args.baseline, "rb") as f:
            base_bytes = f.read()
        try:
            ctx = load_stage_context()
        except ValueError as exc:
            if "缺少 speed_test.stage_policy" not in str(exc):
                raise
            ctx = None
            print("⚠️ 旧策略缺少 stage_policy：--baseline 仅用于输出命令，不校验 SHA/累计裁剪；请尽快 --replace-policy")
        if ctx is not None:
            if hashlib.sha256(base_bytes).hexdigest().lower() != ctx["baseline_sha256"]:
                raise ValueError("--baseline 不是 policy 批准的干净基线（SHA-256 不符）")
            base_data = json.loads(base_bytes.decode("utf-8-sig"))
            base_nodes, _ = parse_jtd(base_data)
            base_theta = {n["id"]: n["theta_rad"] for n in base_nodes}
            cur_nodes, cur_edges = parse_jtd(data)
            ok, base_errors, _ = audit_jtd_safety(
                data, baseline_data=base_data,
                protected_tags=protected_tags_for(cur_nodes, cur_edges),
                speed_rules=load_speed_rules(),
                max_angle_delta=angle_rules["max_angle_delta_deg"],
                max_tags=angle_rules["max_single_push_tags"],
                max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
                allowed_tags=angle_rules["allowed_tags"])
            if not ok:
                raise ValueError("当前图相对干净基线审计失败（请先核对 --jtd 与 --baseline）: " + "；".join(base_errors[:4]))
    focus_route = [jtd_id(x) for x in getattr(args, "route", "").split(",") if x.strip()]
    if focus_route:
        if len(focus_route) < 2:
            raise ValueError("--route 至少需要两个码")
        eligible &= set(focus_route)
        print("聚焦路线: %s（仍受固定禁改/几何保护与采样条件约束）" % " -> ".join(focus_route))
    segments = [list(group) for seq in corridors
                for valid, group in groupby(seq, eligible.__contains__) if valid]
    segments = [segment for segment in segments if len(segment) >= 3]
    print("样本总计 %d 条（直行 %d 条）| 可解走廊段 %d 条\n" % (len(rows), straight_count, len(segments)))
    if not segments:
        print("未找到连续 3 个满足采样条件的直行码，无法判断是否需要改图")
        return 1

    proposed = {}
    bias_blocked = []
    for ci, usable in enumerate(segments, 1):
        devs = {t: statistics.median(vals_by_tag[t]) for t in usable}
        fwd_raw, bwd_raw = extract_directed_corridor_devs(rows, usable)
        min_dir_n = max(3, args.min_passes // 3)
        fwd_meds = {t: statistics.median(vs) for t, vs in fwd_raw.items() if len(vs) >= min_dir_n}
        bwd_meds = {t: statistics.median(vs) for t, vs in bwd_raw.items() if len(vs) >= min_dir_n}
        use_bidir = (len(fwd_meds) >= 2 and len(bwd_meds) >= 2)
        if use_bidir:
            raw_deltas, b_fwd, b_bwd = solve_corridor_bidirectional(
                usable, fwd_meds, bwd_meds, prior_lambda=args.prior_lambda)
            b_sym = 0.5 * (b_fwd + b_bwd)
            b_asym = 0.5 * (b_fwd - b_bwd)
            bias_for_gate = max(abs(b_fwd), abs(b_bwd))
        else:
            raw_deltas, bias = solve_corridor_prior(usable, devs, prior_lambda=args.prior_lambda)
            b_fwd = b_bwd = b_sym = bias
            b_asym = 0.0
            bias_for_gate = abs(bias)

        peak = max(abs(v) for v in raw_deltas.values()) if raw_deltas else 0.0
        scale = (args.max_step / peak) if peak > args.max_step else 1.0
        scaled = {t: raw_deltas[t] * scale for t in usable}
        filtered = {t: (v if abs(v) >= args.min_change else 0.0) for t, v in scaled.items()}
        if base_theta:
            # 不输出会让单码相对干净基线累计超过 1.5° 的建议；剩余额度不足时直接收敛/截断。
            limit = angle_rules["max_angle_delta_deg"]
            for t in usable:
                if abs(filtered[t]) < 1e-12 or t not in base_theta:
                    continue
                base_delta = math.degrees((node_map[t]["theta_rad"] - base_theta[t] + math.pi) % (2 * math.pi) - math.pi)
                target = base_delta + filtered[t]
                clipped = max(-limit, min(limit, target))
                step = clipped - base_delta
                filtered[t] = step if abs(step) >= args.min_change else 0.0

        mode_label = "双向图优化" if use_bidir else "单向图优化"
        print("=== 走廊 %d（%s）：%s ===" % (ci, mode_label, " -> ".join(usable)))
        if use_bidir:
            print("  双向偏置: 正向 b_fwd=%+.3f° | 反向 b_bwd=%+.3f° | 共同偏置 b_sym=%+.3f° | 不对称 b_asym=%+.3f°%s" % (
                b_fwd, b_bwd, b_sym, b_asym,
                "（⚠️ 偏大，优先查读头安装角或走廊整体几何偏斜，勿靠改地图抵消！）" if bias_for_gate >= 0.4 else ""))
        else:
            print("  整走廊常值偏置估计 b = %+.3f°%s" % (
                b_sym, "（⚠️ 偏大，优先查读头安装角，勿靠改地图抵消！）" if bias_for_gate >= 0.4 else ""))
        if bias_for_gate >= 0.4:
            bias_blocked.append(ci)
        if use_bidir:
            print("  %-5s %6s %8s %8s %8s %9s %9s" % ("码号", "直行n", "当前°", "正向dev", "反向dev", "原始解Δ", "建议Δ"))
            for t in usable:
                cur_deg = math.degrees(node_map[t]["theta_rad"])
                mark = " ★" if abs(filtered[t]) >= args.min_change else ""
                fs = ("%+8.3f" % fwd_meds[t]) if t in fwd_meds else "      --"
                bs = ("%+8.3f" % bwd_meds[t]) if t in bwd_meds else "      --"
                print("  %-5s %6d %8.3f %s %s %+9.3f %+9.3f%s" % (
                    t, len(vals_by_tag[t]), cur_deg, fs, bs, raw_deltas[t], filtered[t], mark))
                if abs(filtered[t]) >= args.min_change:
                    proposed[t] = (filtered[t], cur_deg + filtered[t])
        else:
            print("  %-5s %6s %8s %9s %9s %9s" % ("码号", "直行n", "当前°", "观测dev", "原始解Δ", "建议Δ"))
            for t in usable:
                cur_deg = math.degrees(node_map[t]["theta_rad"])
                mark = " ★" if abs(filtered[t]) >= args.min_change else ""
                print("  %-5s %6d %8.3f %+9.3f %+9.3f %+9.3f%s" % (
                    t, len(vals_by_tag[t]), cur_deg, devs[t], raw_deltas[t], filtered[t], mark))
                if abs(filtered[t]) >= args.min_change:
                    proposed[t] = (filtered[t], cur_deg + filtered[t])
        print()

    if bias_blocked:
        print("❌ 走廊 %s 的整走廊常值偏置 >=0.4°，本轮不输出改图命令；请先核查读头安装角/BRCalibration，或用 --corridors 人工指定单条走廊复核。"
              % bias_blocked)
        return 2

    # 限制单轮最多推荐 --max-tags 个码（默认 1 个最稳妥）
    selected = dict(proposed)
    if args.max_tags > 0 and len(selected) > args.max_tags:
        top = sorted(selected, key=lambda t: abs(selected[t][0]), reverse=True)[:args.max_tags]
        selected = {t: selected[t] for t in top}
        print("安全限制 --max-tags=%d：本轮仅推荐改幅最显著的码 %s" % (args.max_tags, top))

    for ci, usable in enumerate(topo["corridors"], 1):
        applied = {t: (selected[t][0] if t in selected else 0.0) for t in usable}
        spacing = {}
        for t in usable:
            n = node_map[t]
            spacing[t] = max(DEFAULT_SPACING_MM, max(math.hypot(n["x_mm"] - node_map[v]["x_mm"], n["y_mm"] - node_map[v]["y_mm"])
                             for v in topo["neighbors"][t]))
        _, w_run = lateral_risk_mm(usable, applied, spacing)
        if w_run > SAFE_LATERAL_BUDGET_MM:
            print("❌ 视野安全拦截：走廊 %d 连续同向改角横向推偏 %.1fmm > %.0fmm" % (ci, w_run, SAFE_LATERAL_BUDGET_MM))
            return 2

    if not selected:
        print("=== 结论：已求解的直行码均在阈值 %.2f° 内，本轮无需改地图 ===" % args.min_change)
        return 0

    set_flags = " ".join("--set-tag " + shlex.quote("%s=%s" % (t, _format_angle(selected[t][1]))) for t in sorted(selected))
    print("=== 结论：建议用 qr_map_push.py 执行以下单步安全改图 ===")
    baseline = getattr(args, "baseline", "") or args.jtd
    print("  python3 /opt/agv-qr-guard/tools/qr_map_push.py --src %s --baseline %s --out /var/lib/agv-qr-guard/work/next_%s.jtd %s --dry-run" % (
        shlex.quote(args.jtd), shlex.quote(baseline), datetime.now().strftime("%m%d%H%M%S"), set_flags))
    print("  （--src 应为本轮最新图；--baseline 必须是 policy 批准的 54 码干净基线，并先核对 SHA；若相同请人工确认）")
    return 0


def cmd_lateral(args):
    """
    只读横向偏移诊断（同时兼容 samples_*.jsonl 与 xy_samples_*.jsonl）。
    真符号物理结论（66,340 帧验证）：
      RefRad = 90° 时世界横向偏移 dy = pos_y - tag_y = +bx，与车头 0°/180° 无关！
      绝不对 180° 反号！
    """
    excl = load_exclude_windows(args.exclude_windows)
    rows, excl_cnt = load_jsonl_rows(args.samples, args.since or None, excl, until=getattr(args, "until", "") or None)
    if excl_cnt:
        print("ℹ️ 已自动剔除 6 模式脱困时间窗样本 %d 条" % excl_cnt)

    # 若传了 --jtd，按每个码的实际 RefRad 计算精确世界 dy；否则按标准 90° (dy = +bx)
    ref_by_tag = {}
    if args.jtd:
        nodes, _ = load_jtd_nodes_and_edges(args.jtd)
        ref_by_tag = {n["id"]: n["theta_rad"] for n in nodes}

    by_tag = collections.defaultdict(list)
    abs_all = []
    for r in rows:
        t_str = r["tag"]
        bx, by = r.get("bx", r.get("bx_med")), r.get("by", r.get("by_med"))
        if not finite_number(bx) or (by is not None and not finite_number(by)):
            continue
        if ref_by_tag and t_str not in ref_by_tag:
            continue
        ref_rad = ref_by_tag.get(t_str, math.pi / 2.0)
        if by is None and abs(math.cos(ref_rad)) > 1e-10:
            continue
        _, dy = tag_frame_to_world_dxy(bx, by or 0.0, ref_rad)
        if not math.isfinite(dy):
            continue
        by_tag[t_str].append(dy)
        abs_all.append(abs(dy))

    if not abs_all:
        print("未找到包含 bx / bx_med 字段的样本（请确认使用 v3.0 qr_collector.py 或 xy_samples 文件）")
        return 1

    abs_sorted = sorted(abs_all)
    p95 = abs_sorted[int(0.95 * (len(abs_sorted) - 1))]
    print("=== 横向偏移只读诊断（真符号 dy = +bx @ RefRad=90°，不区分 0°/180°）===")
    print("总样本: %d 条 | 全局 |dy| P95=%.1fmm | Max=%.1fmm | >=40mm 帧数=%d\n" % (
        len(abs_all), p95, max(abs_all), sum(1 for v in abs_all if v >= 40.0)))
    print("  %-5s %6s %9s %7s %8s %7s" % ("码号", "样本", "dy中位mm", "σ(mm)", "P95|dy|", "Max|dy|"))
    for t in sorted(by_tag, key=lambda s: (int(s) if s.isdigit() else 999999, s)):
        vs = by_tag[t]
        if len(vs) < args.min_samples:
            continue
        med = statistics.median(vs)
        sd = statistics.pstdev(vs) if len(vs) > 1 else 0.0
        av = sorted(abs(x) for x in vs)
        tp95 = av[int(0.95 * (len(av) - 1))]
        flag = " ⚠️接近视野硬边界" if av[-1] >= 40.0 else ""
        print("  %-5s %6d %+9.1f %7.1f %8.1f %7.1f%s" % (t, len(vs), med, sd, tp95, av[-1], flag))
    print("\n⚠️ 铁律提示：本命令仅供诊断，严禁直接按 dy 批量修改地图 Y 坐标（会挖出高速锯齿坑）！")
    return 0


def consecutive_miss_prob(p, k, n_trials):
    """
    精确 Markov 链计算：在单码漏读概率 p 下，连续 n_trials 次过码中
    至少出现一次连续 >= k 码漏读（触发 MaxMarkerDistance 丢定位）的概率。
    """
    p = max(0.0, min(1.0, float(p)))
    k = int(k)
    n_trials = int(n_trials)
    if k <= 0:
        return 1.0
    if p <= 0.0 or n_trials < k:
        return 0.0
    if p >= 1.0:
        return 1.0
    # (k+1) 状态转移矩阵，状态 k 为吸收态（已触发连续 k 漏码）
    sz = k + 1
    T = [[0.0] * sz for _ in range(sz)]
    for s in range(k):
        T[s][0] = 1.0 - p
        T[s][s + 1] = p
    T[k][k] = 1.0

    def matmul(X, Y):
        out = [[0.0] * sz for _ in range(sz)]
        for i in range(sz):
            xi = X[i]
            oi = out[i]
            for m in range(sz):
                v = xi[m]
                if v:
                    ym = Y[m]
                    for j in range(sz):
                        oi[j] += v * ym[j]
        return out

    res = [[1.0 if i == j else 0.0 for j in range(sz)] for i in range(sz)]
    base = T
    e = n_trials
    while e > 0:
        if e & 1:
            res = matmul(res, base)
        base = matmul(base, base)
        e >>= 1
    return min(1.0, max(0.0, res[0][k]))


def wilson_upper(k_miss, n_total, z=1.96):
    if n_total <= 0:
        return 1.0
    phat = k_miss / float(n_total)
    denom = 1.0 + z * z / n_total
    center = phat + z * z / (2.0 * n_total)
    margin = z * math.sqrt((phat * (1.0 - phat) + z * z / (4.0 * n_total)) / n_total)
    return min(1.0, (center + margin) / denom)


def _load_default_speed_route(policy_path=POLICY_FILE):
    try:
        with open(policy_path, encoding="utf-8-sig") as f:
            raw = json.load(f)
        rt = (raw.get("speed_test") or {}).get("route_tags") or []
        return [jtd_id(x) for x in rt]
    except (OSError, ValueError, TypeError):
        return []


def _end_time(r):
    """停在码上时 t0 是刚到的时间，断档要从离开（t1）算起。"""
    return r["t1"] if finite_number(r.get("t1")) and r["t1"] >= r["t0"] else r["t0"]


def evaluate_speed_gate(rows, route_tags, spacing_mm=DEFAULT_SPACING_MM, max_marker_dist_mm=MAX_MARKER_DIST_MM,
                        max_miss_rate=MAX_MISS_RATE, max_crash_1h=0.05, max_lat_p95=25.0, max_lat_max=40.0,
                        journal_stats=None, target_speed_mps=None, min_passes=MIN_GATE_PASSES,
                        trip_gap_sec=5.0, exclude_lat_tags=(), journal_warn_only=False,
                        ignore_speed_match=False, quick_mode=False):
    """
    基于实测过码序列 + Markov 连续漏码风险 + 视野横向偏移 + qr_loc 解码失败率，
    对目标速度档位给出 PASS/FAIL 准入评估。证据不足（样本少、缺横向、速度不符、中途断档）一律不通过。
    v3.5（在 v3.4 双档结论基础上新增 3 项 实测审计修补）：
      - 自动识别非本路线绕行（如 0.5 m/s 经下层环线 旁路环线 衔接 11↔20，连续出现 >=2 个不同非路线码时自动切段，
        彻底消除 37%/maxC=27 绕行假漏码）；
      - 分离上下边缘半截残帧与完整入画失败（FailRoiDump >=85% 为边缘残帧时按 inframe_fail_per_min 门禁）；
      - 新增单码贴纸突发污损/划伤断崖检测（如 单码 独揽 >=40% 漏码或后半段断崖退化，直接警示检查贴纸）。
    """
    pos = {t: i for i, t in enumerate(route_tags)}
    excl_lat = {jtd_id(t) for t in exclude_lat_tags}
    last_idx = len(route_tags) - 1
    ordered = [r for r in rows if finite_number(r.get("t0"))]
    if not any(r.get("tag") in pos for r in ordered):
        return {"passed": False, "rd_passed": False, "reasons": ["目标路线内无有效运行样本"],
                "rd_reasons": ["目标路线内无有效运行样本"], "journal_warnings": [],
                "sticker_anomalies": [], "metrics": {}}

    # v3.5: 过滤物理不可能的过时单帧回声（如 2.0m/s 直行 48->47->[0.06s滞后旧帧48]->46，
    # 100kg 车体不可能在 <1.5s 内瞬移倒退 800mm 再前进 1600mm；避免把健康直行腰斩成伪 broken_trips 与假漏码）
    in_route_positions = [i for i, r in enumerate(ordered) if r.get("tag") in pos]
    stale_drop = set()
    for p_k in range(1, len(in_route_positions) - 1):
        i_prev, i_cur, i_next = in_route_positions[p_k - 1], in_route_positions[p_k], in_route_positions[p_k + 1]
        r_prev, r_cur, r_next = ordered[i_prev], ordered[i_cur], ordered[i_next]
        idx_prev, idx_cur, idx_next = pos[r_prev["tag"]], pos[r_cur["tag"]], pos[r_next["tag"]]
        span_pn = idx_next - idx_prev
        if span_pn == 0 or abs(span_pn) > 3:
            continue
        sgn_pn = 1 if span_pn > 0 else -1
        step_pc = idx_cur - idx_prev
        dt_pn = r_next["t0"] - _end_time(r_prev)
        n_cur = r_cur.get("n")
        if (step_pc * sgn_pn < 0 and dt_pn < 1.5
                and (not finite_number(n_cur) or int(n_cur) <= 2)):
            stale_drop.add(i_cur)
    if stale_drop:
        ordered = [r for i, r in enumerate(ordered) if i not in stale_drop]
    stale_echoes = len(stale_drop)

    # 按时间断档(>trip_gap_sec)、非本路线合法绕行(>=2 个不同非路线码)或方向折返切分单趟行程
    # 每趟保存 {"items": [...], "start_detour": bool, "end_detour": bool}
    trips = []
    cur = []
    cur_dir = 0
    cur_start_detour = False
    off_route_between = set()
    detour_splits = 0
    for r in ordered:
        tag = r.get("tag")
        if tag not in pos:
            if cur and tag is not None:
                off_route_between.add(tag)
            continue
        idx = pos[tag]
        if not cur:
            cur = [(_end_time(r), idx, r)]
            cur_dir = 0
            cur_start_detour = False
            off_route_between.clear()
            continue
        prev_t, prev_i, _ = cur[-1]
        dt = r["t0"] - prev_t
        is_detour = len(off_route_between) >= 2
        off_route_between.clear()
        if is_detour:
            detour_splits += 1
            trips.append({"items": cur, "start_detour": cur_start_detour, "end_detour": True})
            cur = [(_end_time(r), idx, r)]
            cur_dir = 0
            cur_start_detour = True
            continue
        if dt > trip_gap_sec:
            trips.append({"items": cur, "start_detour": cur_start_detour, "end_detour": False})
            cur = [(_end_time(r), idx, r)]
            cur_dir = 0
            cur_start_detour = False
            continue
        step = idx - prev_i
        if step == 0:
            cur[-1] = (max(prev_t, _end_time(r)), prev_i, cur[-1][2])
            continue
        sgn = 1 if step > 0 else -1
        if cur_dir != 0 and sgn != cur_dir:
            trips.append({"items": cur, "start_detour": cur_start_detour, "end_detour": False})
            cur = [(prev_t, prev_i, cur[-1][2]), (_end_time(r), idx, r)]
            cur_dir = sgn
            cur_start_detour = False
        else:
            cur_dir = sgn
            cur.append((_end_time(r), idx, r))
    if cur:
        trips.append({"items": cur, "start_detour": cur_start_detour, "end_detour": False})

    total_expected = 0
    total_seen = 0
    max_consec_missed = 0
    tag_expected = collections.Counter()
    tag_seen = collections.Counter()
    tag_history = collections.defaultdict(list)
    spds = []
    abs_lat = []
    n_vals = []
    valid_trips = 0
    moving_passes = 0
    broken = []

    for n_trip, trip_info in enumerate(trips):
        tr = trip_info["items"]
        start_detour = trip_info["start_detour"]
        end_detour = trip_info["end_detour"]
        idxs = [x[1] for x in tr]
        lo, hi = min(idxs), max(idxs)
        # 除第一趟（可能被 --since 从中间截断）及合法绕行切段外，起点一侧没读到的码也算漏码。
        if n_trip and not start_detour and idxs[-1] > idxs[0]:
            lo = 0
        elif n_trip and not start_detour and idxs[-1] < idxs[0]:
            hi = last_idx
        span = hi - lo + 1
        if span < 4:
            # 不足 4 码的短片段（如测试后挪车/手动挪车）不参与评估，也不按“中途丢定位”误报；
            # 真正的长趟中断仍由下面的 broken 检查拦截。
            continue
        # 没到路线端点且非合法绕行切段：可能正是丢定位停车，后面的码没读到也不会出现在样本里。
        if not end_detour and idxs[-1] not in (0, last_idx):
            broken.append(route_tags[idxs[-1]])
        valid_trips += 1
        seen_set = set(idxs)
        total_expected += span
        total_seen += len(seen_set)
        consec = 0
        for i in range(lo, hi + 1):
            t_id = route_tags[i]
            tag_expected[t_id] += 1
            hit = i in seen_set
            tag_history[t_id].append(hit)
            if hit:
                tag_seen[t_id] += 1
                consec = 0
            else:
                consec += 1
                if consec > max_consec_missed:
                    max_consec_missed = consec
        for _, _, r in tr:
            if r.get("dwell"):
                continue
            if finite_number(r.get("spd_max")) and r["spd_max"] > 500:
                spds.append(float(r["spd_max"]))
            if finite_number(r.get("n")):
                n_vals.append(int(r["n"]))
            if r.get("tag") in excl_lat:
                continue
            moving_passes += 1
            lat = r.get("bx_max_abs", r.get("bx_med", r.get("bx")))
            if finite_number(lat):
                abs_lat.append(abs(float(lat)))

    total_missed = max(0, total_expected - total_seen)
    p_miss = (total_missed / float(total_expected)) if total_expected > 0 else 1.0
    p_ub = wilson_upper(total_missed, total_expected) if total_expected > 0 else 1.0
    k_fatal = max(1, int(max_marker_dist_mm // spacing_mm))
    v_mps = (statistics.median(spds) / 1000.0) if spds else 0.0
    # v3.6 修复：--all-segments（ignore_speed_match=True）评估低速分段（如 1.0 m/s 充电段）时，
    # 必须按该分段实测速度 v_mps 计算 1 小时过码数 n_1h，严禁把主线目标速度 2.0/2.5 错代入低速段。
    if ignore_speed_match and v_mps > 0:
        v_for_n1h = v_mps
    else:
        v_for_n1h = max(v_mps, target_speed_mps or 0.0)
    n_1h = min(15000, max(100, int(3600.0 * v_for_n1h / (spacing_mm / 1000.0))))
    p_crash_1h = consecutive_miss_prob(p_miss, k_fatal, n_1h)
    p_crash_1h_ub = consecutive_miss_prob(p_ub, k_fatal, n_1h)

    lat_sorted = sorted(abs_lat)
    lat_p95 = lat_sorted[int(0.95 * (len(lat_sorted) - 1))] if lat_sorted else 0.0
    lat_max = lat_sorted[-1] if lat_sorted else 0.0
    n_med = statistics.median(n_vals) if n_vals else 0.0

    worst_tags = []
    sticker_anomalies = []
    for t_id, exp_c in tag_expected.items():
        if exp_c >= 5:
            ms_c = exp_c - tag_seen[t_id]
            m_rate = ms_c / float(exp_c)
            if m_rate > 0:
                worst_tags.append((m_rate, t_id, ms_c, exp_c))
            hist = tag_history[t_id]
            half = len(hist) // 2
            first_miss = (sum(1 for h in hist[:half] if not h) / float(half)) if half >= 6 else None
            second_miss = (sum(1 for h in hist[half:] if not h) / float(len(hist) - half)) if half >= 6 else None
            share = (ms_c / float(total_missed)) if total_missed > 0 else 0.0
            is_dominant = (total_missed >= 5 and ms_c >= 5 and share >= 0.40 and m_rate >= 0.10)
            is_cliff = (first_miss is not None and second_miss is not None
                        and first_miss <= 0.05 and second_miss >= 0.30 and ms_c >= 4)
            if is_dominant or is_cliff:
                sticker_anomalies.append({
                    "tag": t_id,
                    "missed": ms_c,
                    "expected": exp_c,
                    "miss_rate_pct": round(m_rate * 100.0, 1),
                    "share_of_total_pct": round(share * 100.0, 1),
                    "first_half_miss_pct": round(first_miss * 100.0, 1) if first_miss is not None else None,
                    "second_half_miss_pct": round(second_miss * 100.0, 1) if second_miss is not None else None,
                    "cliff": bool(is_cliff),
                    "dominant": bool(is_dominant),
                })
    worst_tags.sort(reverse=True)
    sticker_anomalies.sort(key=lambda a: a["missed"], reverse=True)
    anomaly_tags = {a["tag"] for a in sticker_anomalies}
    if anomaly_tags:
        excl_exp = sum(c for t, c in tag_expected.items() if t not in anomaly_tags)
        excl_ms = sum(tag_expected[t] - tag_seen[t] for t in tag_expected if t not in anomaly_tags)
        miss_excl_anom_pct = round(100.0 * excl_ms / excl_exp, 2) if excl_exp > 0 else 0.0
    else:
        miss_excl_anom_pct = None

    core_reasons = []
    if not ignore_speed_match:
        if not finite_number(target_speed_mps) or target_speed_mps <= 0:
            core_reasons.append("未指定要验收的目标速度")
        elif abs(v_mps - target_speed_mps) > SPEED_TOLERANCE * target_speed_mps:
            core_reasons.append("样本速度中位 %.2f m/s 与目标 %.2f m/s 不符，不能用来验收该档" % (v_mps, target_speed_mps))
    if total_expected < min_passes:
        core_reasons.append("有效行程过码总数不足 (%d < %d)" % (total_expected, min_passes))
    if broken:
        core_reasons.append("%d 趟没跑到路线端点就中断，最后读到的码: %s（先排查是否丢定位；若只是截取时间不当，请用 --since/--until 取完整行程）"
                            % (len(broken), broken[:8]))
    if len(abs_lat) < MIN_LATERAL_COVERAGE * moving_passes or not abs_lat:
        core_reasons.append("横向数据不足 (%d/%d 次过码有 bx)，无法判断横向安全" % (len(abs_lat), moving_passes))
    k2_warnings = []
    if max_consec_missed >= k_fatal:
        core_reasons.append("已达致死连续漏码 %d 个 (致死门限 k=%d / MaxMarkerDistance=%.0fmm)" % (
            max_consec_missed, k_fatal, max_marker_dist_mm))
    elif k_fatal >= 3 and max_consec_missed >= k_fatal - 1:
        core_reasons.append("已出现连续漏码 %d 个 (致死门限 k=%d / MaxMarkerDistance=%.0fmm)" % (
            max_consec_missed, k_fatal, max_marker_dist_mm))
    elif k_fatal == 2 and max_consec_missed == 1:
        # 1100mm 宽码距段：漏 1 码盲走 2200mm < 2500mm，属单次孤立漏码而非连续漏码；
        # 仍通过下方漏读率与 Markov 概率门禁把关，但不再误报为“已出现连续漏码 1 个”。
        k2_warnings.append("宽码距段(k=2) 出现单次孤立漏码 (最大跨距 %.0fmm < %.0fmm，未达连续 2 码致死线)" % (
            (max_consec_missed + 1) * spacing_mm, max_marker_dist_mm))
    if p_miss > max_miss_rate:
        core_reasons.append("单码漏读率 %.2f%% > 门禁 %.2f%%" % (p_miss * 100.0, max_miss_rate * 100.0))
    ub_reasons = []
    if p_crash_1h_ub > max_crash_1h:
        ub_reasons.append("1 小时连续漏码丢定位概率 95%%上界 %.1f%% > 门禁 %.1f%%（漏码偏多或样本不够）"
                          % (p_crash_1h_ub * 100.0, max_crash_1h * 100.0))
    # v3.6: 无论是否 quick，当点估计本身已超红线（如 k=2 短窗 1/165 -> 点估计 11.3%）时均拦截；
    # 对 k=2 宽码距段在研发摸底（rd_passed）下用点估计把关，避免 0/188 或 2/940 也被 k=2 极苛刻上界误杀
    # （Production-Acceptance 正式交付 passed 仍严格要求 95% 上界 <= 5%）。
    pt_reasons = []
    if p_crash_1h > max_crash_1h:
        pt_reasons.append("1 小时连续漏码丢定位概率点估计 %.1f%% > 门禁 %.1f%%"
                          % (p_crash_1h * 100.0, max_crash_1h * 100.0))
    if quick_mode and pt_reasons:
        core_reasons.extend(pt_reasons)
    if lat_p95 > max_lat_p95:
        core_reasons.append("横向 |dy| P95=%.1fmm > %.1fmm" % (lat_p95, max_lat_p95))
    if lat_max >= max_lat_max:
        core_reasons.append("横向 |dy| Max=%.1fmm >= %.1fmm（逼近视野硬边界）" % (lat_max, max_lat_max))

    journal_reasons = []
    if isinstance(journal_stats, dict):
        border_dominant = (
            journal_stats.get("fail_roi_parsed", 0) >= 10
            and journal_stats.get("fail_roi_border_pct") is not None
            and journal_stats["fail_roi_border_pct"] >= BORDER_CLIPPED_DOMINANT_PCT
        )
        if border_dominant:
            inf_rate = journal_stats.get("inframe_fail_per_min") or 0.0
            if inf_rate >= INFRAME_FAIL_DEGRADED_PER_MIN:
                journal_reasons.append(
                    "qr_loc 完整入画解码失败率 %.1f/分 >= %.0f/分（已排除 %.1f%% 边缘半截残帧）"
                    % (inf_rate, INFRAME_FAIL_DEGRADED_PER_MIN, journal_stats["fail_roi_border_pct"]))
        else:
            if journal_stats.get("decode_fail_per_min", 0.0) >= 20.0:
                journal_reasons.append("qr_loc 解码失败率 %.1f/分 >= 20/分 (fail_dmtx/preproc 过高)" % journal_stats["decode_fail_per_min"])
            if journal_stats.get("clear_cross_per_min", 0.0) >= 15.0:
                journal_reasons.append("CLEAR_CROSS_MAX_COUNT %.1f/分 >= 15/分（疑似补光过曝/反光）" % journal_stats["clear_cross_per_min"])

    reasons = core_reasons + ub_reasons + journal_reasons
    use_pt_for_rd = quick_mode or (k_fatal == 2 and ignore_speed_match)
    rd_prob_reasons = ([] if quick_mode else pt_reasons) if use_pt_for_rd else ub_reasons
    rd_reasons = list(core_reasons) + rd_prob_reasons + ([] if journal_warn_only else journal_reasons)
    return {
        "passed": len(reasons) == 0,
        "rd_passed": len(rd_reasons) == 0,
        "reasons": reasons,
        "rd_reasons": rd_reasons,
        "journal_warnings": journal_reasons + k2_warnings,
        "sticker_anomalies": sticker_anomalies,
        "metrics": {
            "trips": valid_trips,
            "broken_trips": len(broken),
            "detour_splits": detour_splits,
            "stale_echoes": stale_echoes,
            "total_expected": total_expected,
            "total_seen": total_seen,
            "total_missed": total_missed,
            "miss_rate_pct": round(p_miss * 100.0, 2),
            "miss_rate_ub95_pct": round(p_ub * 100.0, 2),
            "miss_rate_excl_anomalies_pct": miss_excl_anom_pct,
            "max_consec_missed": max_consec_missed,
            "max_gap_mm": round((max_consec_missed + 1) * spacing_mm, 0),
            "k_fatal": k_fatal,
            "spacing_mm": spacing_mm,
            "speed_med_mps": round(v_mps, 2),
            "speed_for_n1h_mps": round(v_for_n1h, 2),
            "n_1h": n_1h,
            "n_med": n_med,
            "crash_prob_1h_pct": round(p_crash_1h * 100.0, 2),
            "crash_prob_1h_ub95_pct": round(p_crash_1h_ub * 100.0, 2),
            "lat_p95_mm": round(lat_p95, 1),
            "lat_max_mm": round(lat_max, 1),
            "worst_tags": worst_tags[:5],
            "sticker_anomalies": sticker_anomalies,
            "journal": journal_stats,
        },
    }


def cmd_speed_gate(args):
    if not (0 < args.max_miss_rate <= MAX_MISS_RATE and 0 < args.max_marker_dist_mm <= MAX_MARKER_DIST_MM
            and DEFAULT_SPACING_MM <= args.spacing_mm < math.inf and 0 < args.speed < math.inf):
        raise ValueError("验收门限只能收紧，不能放宽")
    rd = load_rd_closed_config(POLICY_FILE)
    quick = bool(getattr(args, "quick", False))
    seg_name = str(getattr(args, "segment", "") or "").strip()
    all_segs = bool(getattr(args, "all_segments", False))
    if (quick or seg_name or all_segs) and not rd["enabled"]:
        raise ValueError("--quick / --segment / --all-segments 仅在研发封闭场模式（rd_closed_mode.enabled=true）下可用")
    if seg_name and all_segs:
        raise ValueError("--segment 与 --all-segments 互斥")

    ctx = load_stage_context()
    stage = ctx["stage"]
    target = float(args.speed)
    if (target > stage["max_speed_mps"] + 1e-9
            or not any(abs(target - s) < 1e-9 for s in stage["allowed_speeds"])):
        raise ValueError(
            "目标速度 %.3f m/s 不属于当前阶段 %s 的允许档位 %s（阶段上限 %.2f m/s）；"
            "请先完成前序阶段验收并由人工改策略解锁，不得跳档"
            % (target, ctx["stage_id"], stage["allowed_speeds"], stage["max_speed_mps"]))
    route = list(ctx["route"])
    if args.route:
        requested = [jtd_id(x) for x in args.route.split(",") if x.strip()]
        if requested != route:
            raise ValueError("--route 必须与 policy speed_test.route_tags 完全一致，禁止只选子路线")

    eval_units = []
    if all_segs:
        if not rd["route_segments"]:
            raise ValueError("策略未配置 rd_closed_mode.route_segments，无法使用 --all-segments")
        for seg in rd["route_segments"]:
            eval_units.append({
                "name": seg["name"], "tags": list(seg["tags"]),
                "spacing_mm": seg["spacing_mm"], "exclude_lat_tags": set(seg["exclude_lat_tags"]),
                "ignore_speed_match": True,
            })
    elif seg_name:
        seg = next((s for s in rd["route_segments"] if s["name"] == seg_name), None)
        if not seg:
            avail = [s["name"] for s in rd["route_segments"]]
            raise ValueError("未找到分段 %s（可选: %s）" % (seg_name, avail))
        eval_units.append({
            "name": seg["name"], "tags": list(seg["tags"]),
            "spacing_mm": seg["spacing_mm"], "exclude_lat_tags": set(seg["exclude_lat_tags"]),
            "ignore_speed_match": False,
        })
    else:
        union_excl = set()
        if rd["enabled"]:
            for seg in rd["route_segments"]:
                union_excl |= set(seg["exclude_lat_tags"])
        eval_units.append({
            "name": "full_route", "tags": route,
            "spacing_mm": args.spacing_mm, "exclude_lat_tags": union_excl,
            "ignore_speed_match": False,
        })

    excl = load_exclude_windows(args.exclude_windows)
    rows, excl_cnt = load_jsonl_rows(args.samples, args.since or None, excl, until=args.until or None)
    if excl_cnt:
        print("ℹ️ 已自动剔除 6 模式脱困时间窗样本 %d 条" % excl_cnt)
    route_union = {t for u in eval_units for t in u["tags"]}
    sessions = _sample_sessions(rows, route_tags=route_union, min_tags=4)
    rows = _rows_in_sessions(rows, sessions)

    jstats, journal_seconds = None, None
    if args.qr_journal:
        per, unparsed, _all_lines = _read_journal_sessions(args.qr_journal, sessions)
        stamped = sum(len(x) for x in per)
        if stage["require_journal_timestamps"]:
            bad_lines = [l.strip() for l in unparsed
                         if l.strip() and not re.fullmatch(r"-- .* --|-- (Logs|Journal) begin.*", l.strip())]
            if bad_lines:
                raise ValueError(
                    "当前阶段 %s 要求日志每行带可解析时间戳（如 journalctl -o short-iso），"
                    "发现无时间戳行: %s" % (ctx["stage_id"], bad_lines[:2]))
            if not sessions:
                raise ValueError("没有可用样本时段，无法把 journal 与测试窗口绑定")
            missing = [i + 1 for i, entries in enumerate(per) if not entries]
            if stamped == 0 or missing:
                raise ValueError(
                    "journal 未覆盖全部测试时段（缺失时段 %s；或日志时间戳不在样本时段内）；"
                    "请导出同期带时间戳日志（journalctl -o short-iso）" % (missing or "全部"))
            jstats, journal_seconds = _aggregate_journal_stats(per)
            if args.journal_minutes and abs(float(args.journal_minutes) * 60.0 - (journal_seconds or 0.0)) > max(60.0, 0.1 * (journal_seconds or 0.0)):
                print("ℹ️ --journal-minutes 与样本时段总时长不一致，已按样本时段单独计算（取最差时段）")
        else:
            if stamped:
                jstats, journal_seconds = _aggregate_journal_stats(per)
                if any(not entries for entries in per):
                    print("⚠️ 部分测试时段没有同期 journal 样本；当前阶段可选，但建议人工核对")
            else:
                lines, span = _read_journal_window(args.qr_journal, args.since, args.until)
                if span is not None:
                    journal_seconds = max(60.0, span)
                else:
                    journal_seconds = max(60.0, float(args.journal_minutes) * 60.0)
                    print("⚠️ journal 行无时间戳，按 --journal-minutes=%.1f 计算；当前阶段允许，请人工核对"
                          % float(args.journal_minutes))
                jstats = parse_qr_loc_journal_lines(lines, window_sec=journal_seconds)
    elif stage["require_journal"]:
        raise ValueError("当前阶段 %s 强制要求 --qr-journal（需带时间戳；S2+ 不可省略）" % ctx["stage_id"])

    trip_gap = rd["trip_gap_sec"] if rd["enabled"] else 5.0
    strict_min_passes = stage["min_passes"]
    rd_min_passes = rd["quick_min_passes"] if (rd["enabled"] and quick) else strict_min_passes
    journal_warn_only = bool(rd["enabled"] and rd["journal_warn_only"])

    unit_results = []
    for u in eval_units:
        # 研发快检允许低样本快速否决（至少约 6 趟），但严格 Production-Acceptance 结论仍要求完整 min_passes
        u_rd_min = min(rd_min_passes, max(40, len(u["tags"]) * 6)) if (rd["enabled"] and quick) else (
            min(strict_min_passes, max(60, len(u["tags"]) * 6)) if all_segs else strict_min_passes)
        res_u = evaluate_speed_gate(
            rows, u["tags"],
            spacing_mm=u["spacing_mm"],
            max_marker_dist_mm=args.max_marker_dist_mm,
            max_miss_rate=args.max_miss_rate,
            journal_stats=jstats,
            target_speed_mps=target,
            min_passes=u_rd_min,
            trip_gap_sec=trip_gap,
            exclude_lat_tags=u["exclude_lat_tags"],
            journal_warn_only=journal_warn_only,
            ignore_speed_match=u["ignore_speed_match"],
            quick_mode=quick,
        )
        # 快速摸底永远不能算 Production-Acceptance 正式通过
        if quick:
            res_u["passed"] = False
            res_u["reasons"] = list(res_u["reasons"]) + ["快速摸底档 (--quick) 不替代 Production-Acceptance 正式交付硬验收"]
        unit_results.append((u, res_u))

    print("=== AGV-QR-Guard 速度档位可靠性验收（Markov 连续漏码模型 v3.6）===")
    print("模式: %s | 阶段: %s (%s) | 目标: %.2f m/s | 切段间隙: %.0fs | journal: %s" % (
        "研发封闭场(rd_closed)" + (" [快检]" if quick else "") if rd["enabled"] else "严格生产模式",
        ctx["stage_id"], stage["label"], target, trip_gap,
        "已提供" if args.qr_journal else "未提供"))
    if quick:
        print("⚠️ 快速初筛 (--quick) 仅用于极速否决，不可作为升速通过依据（建议 2.5 m/s 至少 ≥20 趟 / ≥550 过码）")
    for u, res_u in unit_results:
        m = res_u["metrics"]
        if len(unit_results) > 1 or u["name"] != "full_route":
            print("\n--- 区段 [%s] (码距 %.0fmm, %d 码, 剔除拐角/端点横向=%s) ---" % (
                u["name"], u["spacing_mm"], len(u["tags"]), sorted(u["exclude_lat_tags"]) or "无"))
        if m:
            print("行程数: %d 趟 | 预期过码: %d | 实测读到: %d | 漏码: %d (漏读率 %.2f%%, 95%%上界 %.2f%%)" % (
                m["trips"], m["total_expected"], m["total_seen"], m["total_missed"],
                m["miss_rate_pct"], m["miss_rate_ub95_pct"]))
            if m.get("detour_splits"):
                print("ℹ️ 检测到 %d 次非本路线绕行（如经下层环线 旁路环线），已自动切段免误计为漏码" % m["detour_splits"])
            print("速度中位: %.2f m/s (Markov 计算速度 %.2f m/s, n_1h=%d) | 每码块数 n 中位: %.1f | 最大连续漏码: %d 码 (跨距 %.0fmm / 致死门限 %d 码)" % (
                m["speed_med_mps"], m.get("speed_for_n1h_mps", m["speed_med_mps"]), m.get("n_1h", 0),
                m["n_med"], m["max_consec_missed"], m["max_gap_mm"], m["k_fatal"]))
            print("1 小时丢定位风险(Markov): 点估计 %.2f%% | 95%%保守上界 %.2f%%" % (
                m["crash_prob_1h_pct"], m["crash_prob_1h_ub95_pct"]))
            if m["k_fatal"] == 2 and m["crash_prob_1h_ub95_pct"] > 5.0 and m["crash_prob_1h_pct"] <= 5.0:
                print("ℹ️ 宽码距段 (k=2) 正式 95%%上界 ≤5%% 需连续 ~985 码零漏（约 100 趟）；研发摸底按点估计 %.2f%% 把关" % m["crash_prob_1h_pct"])
            print("横向安全: |dy| P95=%.1fmm | Max=%.1fmm" % (m["lat_p95_mm"], m["lat_max_mm"]))
            if m["worst_tags"]:
                top_s = ", ".join("码%s(漏%d/%d=%.0f%%)" % (t, ms, ex, r * 100) for r, t, ms, ex in m["worst_tags"])
                print("最易漏码 Top5: %s" % top_s)
            if m.get("sticker_anomalies"):
                for a in m["sticker_anomalies"]:
                    half_txt = (
                        "，前半段 %.1f%%→后半段 %.1f%%" % (a["first_half_miss_pct"], a["second_half_miss_pct"])
                        if a["first_half_miss_pct"] is not None else ""
                    )
                    print("⚠️ 疑似单码地面贴纸突发污损/划伤/反光：码 %s（漏 %d/%d=%.1f%%，占总漏码 %.1f%%%s）— 请优先现场核验/更换贴纸，勿盲调地图角度！"
                          % (a["tag"], a["missed"], a["expected"], a["miss_rate_pct"], a["share_of_total_pct"], half_txt))
                if m.get("miss_rate_excl_anomalies_pct") is not None:
                    print("ℹ️ 扣除上述疑似损坏贴纸码后，其余码漏读率: %.2f%%" % m["miss_rate_excl_anomalies_pct"])
            if isinstance(jstats, dict):
                if jstats.get("fail_roi_parsed", 0) > 0 and jstats.get("fail_roi_border_pct") is not None:
                    print("qr_loc 解码健康: 完整入画失败=%.1f/分 | 原始 fail=%.1f/分 | CLEAR=%.1f/分 | FailRoiDump=%.1f/分 (其中 %.1f%% 为上下边缘半截残帧)" % (
                        jstats.get("inframe_fail_per_min") or 0.0,
                        jstats["decode_fail_per_min"], jstats["clear_cross_per_min"],
                        jstats["fail_roi_per_min"], jstats["fail_roi_border_pct"]))
                else:
                    print("qr_loc 解码健康: fail=%.1f/分 | CLEAR_CROSS=%.1f/分 | FailRoiDump=%.1f/分" % (
                        jstats["decode_fail_per_min"], jstats["clear_cross_per_min"], jstats["fail_roi_per_min"]))

    strict_passed = all(r["passed"] for _, r in unit_results)
    rd_passed = all(r["rd_passed"] for _, r in unit_results)
    primary_res = unit_results[0][1]
    all_strict_reasons = [("[%s] %s" % (u["name"], x) if len(unit_results) > 1 else x)
                          for u, r in unit_results for x in r["reasons"]]
    all_rd_reasons = [("[%s] %s" % (u["name"], x) if len(unit_results) > 1 else x)
                      for u, r in unit_results for x in r["rd_reasons"]]

    record = {
        "ts": datetime.now(TZ8).strftime("%Y-%m-%d %H:%M:%S"),
        "stage": ctx["stage_id"],
        "stage_label": stage["label"],
        "mode": "rd_closed" if rd["enabled"] else "strict",
        "quick": quick,
        "segment": seg_name or ("all_segments" if all_segs else "full_route"),
        "speed": target,
        "passed": bool(strict_passed),
        "rd_passed": bool(rd_passed),
        "baseline_sha256": ctx["baseline_sha256"],
        "route_tags": route,
        "min_passes": rd_min_passes,
        "metrics": primary_res["metrics"] if len(unit_results) == 1 else {u["name"]: r["metrics"] for u, r in unit_results},
        "reasons": all_strict_reasons,
        "rd_reasons": all_rd_reasons,
        "samples": os.path.abspath(args.samples),
        "samples_sha256": _sha256_file(args.samples),
        "journal": os.path.abspath(args.qr_journal) if args.qr_journal else "",
        "journal_seconds": round(journal_seconds, 1) if journal_seconds is not None else None,
        "journal_sha256": _sha256_file(args.qr_journal) if args.qr_journal else None,
    }
    try:
        record_stage_result(record)
    except OSError as exc:
        print("\n❌ 验收结果写入阶段历史失败，按未通过处理: %s" % exc)
        return 2
    print("\n阶段记录已写入: %s" % ctx["history_path"])

    if strict_passed:
        if jstats is None:
            print("⚠️ 未提供 --qr-journal，解码失败率与 CLEAR_CROSS 未核验，请人工补查")
        print("\n✅ 结论：阶段 %s 的 %.1f m/s 通过【Production-Acceptance 正式交付硬验收】（仅代表本次样本，重启/换图/换参数后须重测）"
              % (ctx["stage_id"], target))
        return 0
    if rd["enabled"] and rd_passed:
        print("\n🟡 双档结论：")
        print("  - 研发封闭场摸底：【放行，可继续调优/升速探索】")
        print("  - Production-Acceptance 正式交付：【尚未达标】，待解决项：")
        for r in all_strict_reasons:
            print("    * %s" % r)
        return 0
    print("\n❌ 结论：该速度档位【不通过】验收！拦截项：")
    for r in (all_rd_reasons if rd["enabled"] else all_strict_reasons):
        print("  - %s" % r)
    return 2


def cmd_audit(args):
    data = load_jtd(args.jtd)
    base = load_jtd(args.baseline) if args.baseline else None
    rd = load_rd_closed_config(POLICY_FILE)
    angle_rules = load_angle_rules()
    single_cap = rd["max_single_push_tags"] if rd["enabled"] else 3
    ok, errors, warnings = audit_jtd_safety(
        data, baseline_data=base,
        protected_tags=protected_tags_for(*parse_jtd(data)) if base else (),
        speed_rules=load_speed_rules() if base else None,
        max_tags=angle_rules["max_single_push_tags"],
        max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
        allowed_tags=angle_rules["allowed_tags"],
        single_push_cap=single_cap,
        max_same_sign_tags=angle_rules["max_consecutive_same_sign_tags"],
        min_same_sign_deg=angle_rules["min_consecutive_same_sign_deg"],
        max_window3_sum_deg=angle_rules["max_window3_sum_deg"])
    print("=== 地图安全审计: %s ===" % args.jtd)
    for w in warnings:
        print("  [WARN] %s" % w)
    for e in errors:
        print("  [FAIL] %s" % e)
    if ok:
        print("  [PASS] 已通过本次地图安全审计")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 统一只读标定分析与地图审计工具 (v3.3)")
    sub = ap.add_subparsers(dest="cmd")

    p_ang = sub.add_parser("angles", help="双向/单向走廊角度去偏置 L1-IRLS 求解（只读，输出 qr_map_push 命令）")
    p_ang.add_argument("--samples", required=True)
    p_ang.add_argument("--jtd", required=True)
    p_ang.add_argument("--since", default="")
    p_ang.add_argument("--until", default="")
    p_ang.add_argument("--corridors", default="", help="手动指定走廊（分号分隔）；留空自动从地图拓扑推导")
    p_ang.add_argument("--min-passes", type=int, default=8)
    p_ang.add_argument("--prior-lambda", type=float, default=0.12)
    p_ang.add_argument("--max-step", type=float, default=1.5)
    p_ang.add_argument("--min-change", type=float, default=0.6)
    p_ang.add_argument("--max-tags", type=int, default=1)
    p_ang.add_argument("--route", default="", help="可选：只优化该路线内的直行码，如 20,19,...,11,37,...,54；仍受保护码限制")
    p_ang.add_argument("--baseline", default="", help="可选：输出 map_push 命令使用的策略干净基线；默认同 --jtd")
    p_ang.add_argument("--exclude-windows", default=DEFAULT_RECOVERY_WINDOWS)

    p_lat = sub.add_parser("lateral", help="真符号横向偏移只读诊断（dy=+bx，严禁改 Y）")
    p_lat.add_argument("--samples", required=True)
    p_lat.add_argument("--jtd", default="", help="可选：提供 .jtd 以按节点实际 RefRad 旋转")
    p_lat.add_argument("--since", default="")
    p_lat.add_argument("--until", default="")
    p_lat.add_argument("--min-samples", type=int, default=3)
    p_lat.add_argument("--exclude-windows", default=DEFAULT_RECOVERY_WINDOWS)

    p_aud = sub.add_parser("audit", help="审计 .jtd 是否存在 RefRad 清零或锯齿 Y")
    p_aud.add_argument("--jtd", required=True)
    p_aud.add_argument("--baseline", default="")

    p_spd = sub.add_parser("speed-gate", help="速度档位可靠性验收（v3.4 双档结论：研发摸底 + Production-Acceptance 正式门禁）")
    p_spd.add_argument("--samples", required=True)
    p_spd.add_argument("--speed", type=float, required=True, help="要验收的目标速度 m/s，样本实际速度须在 ±10%% 内")
    p_spd.add_argument("--route", default="", help="必须与 map_push_policy.json 的 route_tags 完全一致；建议留空")
    p_spd.add_argument("--since", default="")
    p_spd.add_argument("--until", default="")
    p_spd.add_argument("--spacing-mm", type=float, default=DEFAULT_SPACING_MM)
    p_spd.add_argument("--max-marker-dist-mm", type=float, default=MAX_MARKER_DIST_MM)
    p_spd.add_argument("--max-miss-rate", type=float, default=MAX_MISS_RATE)
    p_spd.add_argument("--qr-journal", default="", help="同期 agv-qr-localization journal；S2+ 必填且需带时间戳（journalctl -o short-iso）")
    p_spd.add_argument("--journal-minutes", type=float, default=10.0, help="journal 无时间戳时的兼容分母；带时间戳日志自动按实际跨度")
    p_spd.add_argument("--quick", action="store_true", help="v3.4 研发封闭场快检档（低样本快速反馈，不替代 Production-Acceptance 正式验收）")
    p_spd.add_argument("--segment", default="", help="v3.4 研发封闭场按单个走廊区段独立评估（如 main_800mm / charging_1100mm）")
    p_spd.add_argument("--all-segments", action="store_true", help="v3.4 研发封闭场按各码距区段同时独立评估")
    p_spd.add_argument("--exclude-windows", default=DEFAULT_RECOVERY_WINDOWS)

    args = ap.parse_args()
    if args.cmd:
        try:
            return {"angles": cmd_angles, "lateral": cmd_lateral, "audit": cmd_audit,
                    "speed-gate": cmd_speed_gate}[args.cmd](args)
        except (OSError, ValueError, ArithmeticError, RecursionError) as exc:
            print("❌ 标定中止: %s" % exc)
            return 1
    ap.print_help()
    return 1


if __name__ == "__main__":
    sys.exit(main())
