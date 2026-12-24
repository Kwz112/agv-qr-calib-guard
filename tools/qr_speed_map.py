#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[8/8] AGV-QR-Guard 直线冲固定路线速度图生成器（v3.3 受控扩展）

读取本地当前最新图（--src，默认干净基线）与干净基线 .jtd，只修改 policy route_tags
连续边（双向）的 Speed 字段；保留 --src 中已经收敛的角度，不改 X/Y、角度、边集，不联网、不上传、不控车。
生成结果仍必须交给 qr_map_push.py 做基线审计、上传、激活和记录历史。
"""

import argparse
import copy
import hashlib
import json
import math
import os
import sys
import time

from qr_map_push import (ABSOLUTE_MAX_SPEED_MPS, MAX_SPEED_MPS, POLICY_FILE, audit_jtd_safety,
                         load_angle_rules, load_jtd, load_speed_rules, load_stage_context,
                         protected_tags_for, route_edges)
from agv_common import jtd_id, load_rd_closed_config, parse_jtd, write_json_atomic


def load_policy(path=None):
    path = POLICY_FILE if path is None else path
    with open(path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f)
    speed_test = raw.get("speed_test") if isinstance(raw, dict) else None
    if not isinstance(speed_test, dict):
        raise ValueError("地图策略缺少 speed_test 配置")
    if isinstance(speed_test.get("stage_policy"), dict):
        # v3.3：当前阶段档位 + 前序阶段通过记录由 load_stage_context 统一校验。
        ctx = load_stage_context(path)
        return ctx["baseline_sha256"], ctx["route"], list(ctx["stage"]["allowed_speeds"])
    # 旧策略兼容：仍按 1.5 上限处理；>1.5 的旧策略必须 --replace-policy 迁移。
    baseline_sha = str(speed_test.get("baseline_sha256") or "").lower()
    if len(baseline_sha) != 64 or any(ch not in "0123456789abcdef" for ch in baseline_sha):
        raise ValueError("speed_test.baseline_sha256 无效")
    route = speed_test.get("route_tags")
    if not isinstance(route, list) or len(route) < 2:
        raise ValueError("speed_test.route_tags 至少需要两个码")
    route = [jtd_id(v) for v in route]
    if len(set(route)) != len(route):
        raise ValueError("speed_test.route_tags 不允许重复码")
    allowed = speed_test.get("allowed_speeds")
    if not isinstance(allowed, list) or not allowed:
        raise ValueError("speed_test.allowed_speeds 缺失")
    for value in allowed:
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError("speed_test.allowed_speeds 含无效值")
    if max(allowed) > MAX_SPEED_MPS + 1e-9:
        raise ValueError("speed_test.allowed_speeds 超过当前硬上限 %.1f m/s，请更新车端策略文件（install.sh --replace-policy）" % MAX_SPEED_MPS)
    return baseline_sha, route, [float(v) for v in allowed]


def _strip_edge_speed(obj):
    if isinstance(obj, dict):
        if "StartNodeID" in obj or "EndNodeID" in obj:
            return {k: _strip_edge_speed(v) for k, v in obj.items() if k != "Speed"}
        return {k: _strip_edge_speed(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_strip_edge_speed(v) for v in obj]
    return obj


def _format_speed(value):
    return str(int(value)) if float(value).is_integer() else str(value)


def _raw_id_to_tag(data):
    mapping = {}
    for o in data:
        if isinstance(o, dict) and "RefRad" in o and "Id" in o and "IdN" in o:
            mapping[jtd_id(o["Id"])] = jtd_id(o["IdN"])
    return mapping


def parse_segment_specs(specs, route, allowed_speeds, default_speed=None):
    """
    解析 v3.4 分段速度配方（格式: A-B=SPEED，如 30-21=1.0, 21-20=0.5, 20-54=2.5）。
    后写的区段覆盖前写区段，支持任意起止顺序（自动按 route 切片覆盖双向边）。
    返回 {(u, v): float_speed}。
    """
    pos = {t: i for i, t in enumerate(route)}
    edge_speeds = {}
    if default_speed is not None:
        if type(default_speed) not in (int, float) or not math.isfinite(default_speed):
            raise ValueError("默认速度不是有限数")
        if not any(abs(float(default_speed) - a) < 1e-9 for a in allowed_speeds):
            raise ValueError("默认速度 %.3f 不在允许档位 %s 中" % (default_speed, allowed_speeds))
        if float(default_speed) > ABSOLUTE_MAX_SPEED_MPS + 1e-9:
            raise ValueError("默认速度超过候选最高档 %.1f m/s" % ABSOLUTE_MAX_SPEED_MPS)
        for a, b in zip(route, route[1:]):
            edge_speeds[(a, b)] = float(default_speed)
            edge_speeds[(b, a)] = float(default_speed)
    for spec in specs:
        if "=" not in spec or "-" not in spec.split("=", 1)[0]:
            raise ValueError("分段速度格式错误（应为 起点码-终点码=速度，如 30-21=1.0）: %s" % spec)
        span_s, spd_s = spec.split("=", 1)
        a_s, b_s = span_s.split("-", 1)
        a_id, b_id = jtd_id(a_s), jtd_id(b_s)
        if a_id not in pos or b_id not in pos:
            raise ValueError("分段 %s 中的码号不在当前路线 route_tags 内" % spec)
        if a_id == b_id:
            raise ValueError("分段起止码不能相同: %s" % spec)
        spd = float(spd_s)
        if not math.isfinite(spd) or not any(abs(spd - a) < 1e-9 for a in allowed_speeds):
            raise ValueError("分段 %s 的速度 %.3f 不在允许档位 %s 中" % (spec, spd, allowed_speeds))
        if spd > ABSOLUTE_MAX_SPEED_MPS + 1e-9:
            raise ValueError("分段 %s 速度超过候选最高档 %.1f m/s" % (spec, ABSOLUTE_MAX_SPEED_MPS))
        i0, i1 = sorted((pos[a_id], pos[b_id]))
        seg_nodes = route[i0:i1 + 1]
        for u, v in zip(seg_nodes, seg_nodes[1:]):
            edge_speeds[(u, v)] = spd
            edge_speeds[(v, u)] = spd
    if not edge_speeds:
        raise ValueError("请指定 --speed 或至少一条 --segment")
    return edge_speeds


def generate_segmented_speed_map(source_data, route, allowed_speeds, edge_speeds, *,
                                 baseline_data=None, max_cumulative_tags=None, allowed_tags=None,
                                 single_push_cap=None):
    """按边级速度表修改 route 连续边（双向）的 Speed，严格保留 X/Y、角度与非路线边。"""
    if not isinstance(route, list) or len(route) < 2 or len(set(route)) != len(route):
        raise ValueError("路线无效")
    nodes, edges = parse_jtd(source_data)
    node_ids = {n["id"] for n in nodes}
    missing_nodes = [t for t in route if t not in node_ids]
    if missing_nodes:
        raise ValueError("路线码不在基线地图中: %s" % missing_nodes)
    edge_set = {(u, v) for u, v in edges}
    required = set(edge_speeds.keys())
    all_route_pairs = route_edges(route)
    if not required or not required.issubset(all_route_pairs):
        raise ValueError("分段边不在路线连续边集合内")
    for a, b in required:
        if (a, b) not in edge_set:
            raise ValueError("路线边 %s-%s 在基线地图中不存在" % (a, b))
    id_to_tag = _raw_id_to_tag(source_data)
    data = copy.deepcopy(source_data)
    matched = set()
    for old, new in zip(source_data, data):
        if not isinstance(old, dict) or ("StartNodeID" not in old and "EndNodeID" not in old):
            continue
        a = id_to_tag.get(jtd_id(old.get("StartNodeID")))
        b = id_to_tag.get(jtd_id(old.get("EndNodeID")))
        if (a, b) in edge_speeds:
            new["Speed"] = _format_speed(edge_speeds[(a, b)])
            matched.add((a, b))
    missing_edges = sorted(required - matched)
    if missing_edges:
        raise ValueError("未找到路线边记录: %s" % missing_edges[:8])
    if _strip_edge_speed(data) != _strip_edge_speed(source_data):
        raise ValueError("除路线 Speed 外发生其他地图变更，拒绝生成")
    ref = baseline_data if baseline_data is not None else source_data
    used_speeds = sorted({float(v) for v in edge_speeds.values()} | {float(v) for v in allowed_speeds})
    audit_kw = dict(
        baseline_data=ref,
        speed_rules=(all_route_pairs, used_speeds),
        max_cumulative_tags=max_cumulative_tags,
        allowed_tags=allowed_tags,
    )
    if single_push_cap is not None:
        audit_kw["single_push_cap"] = single_push_cap
    ok, errors, _ = audit_jtd_safety(data, **audit_kw)
    if not ok:
        raise ValueError("生成后的地图审计失败: %s" % "; ".join(errors[:4]))
    return data, len(matched)


def generate_speed_map(source_data, route, allowed_speeds, speed, *,
                       baseline_data=None, max_cumulative_tags=None, allowed_tags=None):
    """返回只改动 route 连续边 Speed 的深拷贝；保留 source_data 的现有角度。"""
    if type(speed) not in (int, float) or not math.isfinite(speed):
        raise ValueError("速度不是有限数")
    if not any(abs(float(speed) - allowed) < 1e-9 for allowed in allowed_speeds):
        raise ValueError("速度 %.3f 不在允许档位 %s 中" % (speed, allowed_speeds))
    if float(speed) > ABSOLUTE_MAX_SPEED_MPS + 1e-9:
        raise ValueError("速度超过候选最高档 %.1f m/s" % ABSOLUTE_MAX_SPEED_MPS)
    if not isinstance(route, list) or len(route) < 2 or len(set(route)) != len(route):
        raise ValueError("路线无效")
    nodes, edges = parse_jtd(source_data)
    node_ids = {n["id"] for n in nodes}
    missing_nodes = [t for t in route if t not in node_ids]
    if missing_nodes:
        raise ValueError("路线码不在基线地图中: %s" % missing_nodes)
    edge_set = {(u, v) for u, v in edges}
    required = set()
    for a, b in zip(route, route[1:]):
        if (a, b) not in edge_set or (b, a) not in edge_set:
            raise ValueError("路线边 %s-%s 在基线地图中不是双向完整边" % (a, b))
        required.add((a, b))
        required.add((b, a))
    edge_speeds = {pair: float(speed) for pair in required}
    return generate_segmented_speed_map(
        source_data, route, [float(speed)], edge_speeds,
        baseline_data=baseline_data, max_cumulative_tags=max_cumulative_tags, allowed_tags=allowed_tags)


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 路线速度图生成器（v3.4 支持研发封闭场分段限速，不联网）", allow_abbrev=False)
    ap.add_argument("--baseline", required=True, help="干净基线 .jtd（SHA-256 必须与策略一致）")
    ap.add_argument("--src", default="", help="可选：当前最新图（保留已收敛角度）；默认同 --baseline")
    ap.add_argument("--speed", type=float, default=None, help="整线默认目标速度 m/s（可与 --segment 组合使用）")
    ap.add_argument("--segment", action="append", default=[],
                    help="v3.4 分段速度配方，格式 起点码-终点码=速度，如 --segment 30-21=1.0 --segment 21-20=0.5 --segment 20-54=2.5（可多次，后写覆盖前写）")
    ap.add_argument("--out", required=True, help="新速度图输出路径（不得覆盖基线）")
    args = ap.parse_args()
    try:
        if args.speed is None and not args.segment:
            raise ValueError("请指定 --speed 或 --segment")
        rd = load_rd_closed_config(POLICY_FILE)
        if args.segment and not (rd["enabled"] and rd["allow_segmented_speed"]):
            raise ValueError("--segment 分段速度图仅在研发封闭场模式（rd_closed_mode.allow_segmented_speed=true）下可用")
        with open(args.baseline, "rb") as f:
            baseline_bytes = f.read()
        baseline_sha = hashlib.sha256(baseline_bytes).hexdigest()
        expected_sha, route, allowed = load_policy()
        if baseline_sha != expected_sha:
            raise ValueError("基线 SHA-256 与策略不一致，拒绝生成速度图")
        src_path = args.src or args.baseline
        if os.path.exists(args.out) and any(os.path.samefile(p, args.out) for p in (args.baseline, src_path)):
            raise ValueError("输出路径不能覆盖基线或源图文件")
        baseline_data = load_jtd(args.baseline)
        src_data = load_jtd(src_path)
        angle_rules = load_angle_rules()
        single_cap = rd["max_single_push_tags"] if rd["enabled"] else 3
        src_nodes, src_edges = parse_jtd(src_data)
        ok, src_errors, _ = audit_jtd_safety(
            src_data, baseline_data=baseline_data,
            protected_tags=protected_tags_for(src_nodes, src_edges),
            speed_rules=load_speed_rules(all_stages=True),
            max_angle_delta=angle_rules["max_angle_delta_deg"],
            max_tags=angle_rules["max_single_push_tags"],
            max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
            allowed_tags=angle_rules["allowed_tags"],
            single_push_cap=single_cap,
            max_same_sign_tags=angle_rules["max_consecutive_same_sign_tags"],
            min_same_sign_deg=angle_rules["min_consecutive_same_sign_deg"],
            max_window3_sum_deg=angle_rules["max_window3_sum_deg"])
        if not ok:
            raise ValueError("--src 相对干净基线审计失败: %s" % "; ".join(src_errors[:4]))
        if args.segment:
            edge_speeds = parse_segment_specs(args.segment, route, allowed, default_speed=args.speed)
            data, changed = generate_segmented_speed_map(
                src_data, route, allowed, edge_speeds, baseline_data=baseline_data,
                max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
                allowed_tags=angle_rules["allowed_tags"],
                single_push_cap=single_cap)
            speed_desc = "分段配方(%s)" % ", ".join(args.segment)
            tag_label = "seg"
        else:
            data, changed = generate_speed_map(
                src_data, route, allowed, args.speed, baseline_data=baseline_data,
                max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
                allowed_tags=angle_rules["allowed_tags"])
            speed_desc = "Speed=%s" % _format_speed(args.speed)
            tag_label = _format_speed(args.speed)
        write_json_atomic(args.out, data)
        with open(args.out, "rb") as f:
            out_sha = hashlib.sha256(f.read()).hexdigest()
        print("速度图已写出: %s (sha256=%s)" % (args.out, out_sha))
        print("路线码: %s" % " -> ".join(route))
        print("源图: %s（保留源图已收敛的角度）" % src_path)
        print("改动路线有向边 %d 条 -> %s" % (changed, speed_desc))
        print("未改动源图 X/Y、角度、节点、边集、非路线边速度。")
        print("下一步必须走 qr_map_push.py 审计/上传/激活/历史，并且先暂停定时任务:")
        print("  python3 /opt/agv-qr-guard/tools/qr_map_push.py --src %s --baseline %s --out /var/lib/agv-qr-guard/work/speed_upload_%s.jtd --name speed-%s" % (
            args.out, args.baseline, time.strftime("%m%d%H%M%S"), tag_label))
        return 0
    except (OSError, ValueError, RuntimeError, TypeError, RecursionError) as exc:
        print("❌ 速度图生成中止: %s" % exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
