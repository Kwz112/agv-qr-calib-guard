#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[4/6] AGV-QR-Guard 硬锁版地图编辑与推送工具 (v3.3)

将 长期现场实测积累的全部地图事故锁死在代码层，无法被失忆 AI 绕过：
  1. 严禁修改节点 LocationY（根本不提供改 Y 参数）；
  2. 推送前自动执行 5 项硬校验：
       a) 相对 --baseline 的单码改角幅度 <= 1.5°（参数只能收紧）
       b) 相对 --baseline 单次最多修改 3 个码（默认 --max-tags 3）
       c) RefRad 清零拦截：检测到走廊码 |RefRad| < 0.05 rad (~2.9°) 立刻拒绝推送（拦截现场地图编辑器清零 Bug）
       d) Y 坐标、Id 与边集完整性拦截：若相对 --baseline 有任何变化，或同走廊相邻节点 Y 跳变 > 12mm，直接拒绝推送！
       e) 实际写图必须提供 --baseline（只审计/预览除外）；本工具不再提供 --activate/--force-push/--set-speed 旁路。
  3. 自动从 vda5050_map 坐标或 .jtd IdN 精确映射任意码号（自动支持 扩展走廊及任意未来扩展地图）；
  4. 每次推送自动记录旧/新 mapId 到 /var/lib/agv-qr-guard/samples/map_history.jsonl，支持一键 --rollback；
  5. 固定禁改名单 tools/map_push_policy.json 按订单路线人工维护并叠加在几何保护之上；文件缺失或格式错误一律拒绝写图。
    6. v3.2：推送与回滚前必须确认车辆停稳、订单为空、定时任务已暂停，并与重启/脱困互斥；
       --baseline 必须是策略文件批准的那一张图（SHA-256），防止拿上一轮结果当基线逐轮累加；
      除允许的改角与路线限速外，任何字段变化都拒绝；重复执行 --rollback 不会再切回坏图。
   7. v3.3：速度按 stage_policy.current_stage 分级解锁；角度按 angle_policy 只允许 20–54 的
      非保护直行码（13–18、37–53）累计优化，单次 ≤3 码、单码累计 ≤1.5°、累计 ≤23 码；
      --src 用当前最新图，--baseline 始终用 54 码干净基线。

用法：
  # 改角并预览（不上传）
  python3 qr_map_push.py --src demo_track_54.jtd --baseline demo_track_54.jtd --out new.jtd --set-tag 18=88.5 --dry-run

  # 改角 + 安全校验 + 上传 + 激活 + force-push
  python3 qr_map_push.py --src demo_track_54.jtd --baseline demo_track_54.jtd --out new.jtd --set-tag 18=88.5 --name "tag18-88p5"

  # 仅校验外部 .jtd（防锯齿 Y / RefRad 清零）
  python3 qr_map_push.py --src 待检.jtd --baseline demo_track_54.jtd --audit-only

  # 一键回滚到上一个激活地图
  python3 qr_map_push.py --rollback
"""

import argparse
import hashlib
import json
import math
import mimetypes
import os
import sys
import time
import uuid
from collections import Counter
from contextlib import contextmanager

from agv_common import (
    ACTIVE_VDA_MAP, OUT_DIR, SCHED_BASE, active_order_info, exclusive_lock, fetch_status, http_req,
    infer_map_topology, is_stopped, jtd_id, load_rd_closed_config, load_vda_nodes_and_edges, nearby_edges, parse_jtd,
    parse_scheduled_tasks, rejected_response, wrap_rad, write_json_atomic,
)

HISTORY_FILE = os.path.join(OUT_DIR, "map_history.jsonl")
POLICY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_push_policy.json")
DEFAULT_MAX_ANGLE_DELTA = 1.5
DEFAULT_MAX_TAGS = 3
DEFAULT_MAX_Y_KINK_MM = 12.0
DEFAULT_MAX_Y_DIFF_MM = 0.0
# v3.3：新策略由 map_push_policy.json 的 stage_policy.current_stage 决定当前档位上限；
# 这里是绝对候选上限和旧策略兼容上限。4.0 只是候选最高档，必须逐级通过 speed-gate 才可解锁。
ABSOLUTE_MAX_SPEED_MPS = 4.0
LEGACY_MAX_SPEED_MPS = 1.5
MAX_SPEED_MPS = LEGACY_MAX_SPEED_MPS  # 兼容旧引用：仅用于无 stage_policy 的旧策略
STAGE_MIN_PASSES = 200
STAGE_HISTORY_FILE = os.path.join(OUT_DIR, "speed_gate_history.jsonl")


def http(method, path, data=None, headers=None, timeout=30):
    return http_req(method, SCHED_BASE + path, data, headers, timeout)


def post_json(path, obj):
    return http("POST", path, json.dumps(obj).encode("utf-8"), {"Content-Type": "application/json"})


def upload_file(path, content):
    boundary = "----qrboundary" + uuid.uuid4().hex
    filename = os.path.basename(path)
    ctype = mimetypes.guess_type(filename)[0] or "application/octet-stream"
    parts = [
        ("--" + boundary).encode(),
        ('Content-Disposition: form-data; name="files"; filename="%s"' % filename).encode("utf-8"),
        ("Content-Type: " + ctype).encode(),
        b"",
        content,
        ("--" + boundary + "--").encode(),
    ]
    body = b"\r\n".join(parts)
    return http("POST", "/api/map/upload", body,
                {"Content-Type": "multipart/form-data; boundary=" + boundary}, timeout=120)


def assert_vehicle_idle(samples=3, interval=1.0):
    """换图前置条件：定时任务全部暂停，且连续多次确认停稳、订单明确为空。未知状态一律拒绝。"""
    code, body = http("GET", "/api/scheduled/page?MaxResultCount=20", timeout=8)
    tasks = parse_scheduled_tasks(body) if code == 200 else None
    if tasks is None:
        raise ValueError("无法确认完整定时任务列表，拒绝换图")
    if any(t["scheduleStatus"] == 2 for t in tasks):  # 激活地图对调度全局生效，所以要求所有车的任务都暂停
        raise ValueError("仍有运行中的定时任务，请先在调度页面暂停，再换图")
    for i in range(samples):
        if i:
            time.sleep(interval)
        st = fetch_status()
        if not is_stopped(st):
            raise ValueError("车辆未停稳或状态不可读，拒绝换图")
        order = active_order_info(st)
        if not order["known"] or order["has_active"]:
            raise ValueError("车端订单未确认清空，拒绝换图")


@contextmanager
def map_write_session():
    """换图全程持有脱困锁与重启锁（加锁顺序与安装、脱困一致），进入前确认车辆空闲。"""
    try:
        with exclusive_lock("/run/agv-qr-recover.lock"), exclusive_lock("/run/agv-qr-restart.lock"):
            assert_vehicle_idle()
            yield
    except BlockingIOError as exc:
        raise ValueError("安装、脱困、重启或另一次换图正在运行，请稍后再试") from exc


def load_jtd(path):
    with open(path, "r", encoding="utf-8-sig") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError("JTD 基线或源文件应为对象数组")
    return data


def load_policy_protected_tags(path=POLICY_FILE):
    """读取按订单路线人工维护的固定禁改码号（VDA tag），缺失或格式错误时拒绝写图。"""
    with open(path, "r", encoding="utf-8-sig") as f:
        data = json.load(f)
    tags = data.get("protected_tags") if isinstance(data, dict) else None
    if not isinstance(tags, list):
        raise ValueError("固定禁改名单文件无效: %s" % path)
    protected = set()
    for value in tags:
        tag = jtd_id(value)
        if tag in protected:
            raise ValueError("固定禁改名单含重复码: %s" % tag)
        protected.add(tag)
    return protected


def load_speed_rules(path=None, all_stages=False):
    """返回 (允许改速的有向边集合, 允许档位)。

    v3.3 新策略从 stage_policy.current_stage 取允许档位，并校验前序阶段通过记录；
    旧策略保持 v3.2 的兼容行为：只放行 <=1.5 的档位，避免旧策略重新打开 2.0/2.5。
    all_stages=True 用于 qr_speed_map 的 --src 输入审计：上一档速度图可作为源图，
    输出图仍由当前阶段目标档位审计。
    """
    with open(POLICY_FILE if path is None else path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f)
    cfg = raw.get("speed_test") if isinstance(raw, dict) else None
    if isinstance(cfg, dict) and isinstance(cfg.get("stage_policy"), dict):
        ctx = load_stage_context(path)
        if all_stages:
            speeds = sorted({float(v) for sid in ctx["stage_order"]
                             for v in ctx["stages"][sid]["allowed_speeds"]})
            return route_edges(ctx["route"]), speeds
        return route_edges(ctx["route"]), list(ctx["stage"]["allowed_speeds"])
    route = cfg.get("route_tags") if isinstance(cfg, dict) else None
    speeds = cfg.get("allowed_speeds") if isinstance(cfg, dict) else None
    if not isinstance(route, list) or not isinstance(speeds, list):
        return set(), []
    return route_edges([jtd_id(t) for t in route]), [
        float(v) for v in speeds if type(v) in (int, float) and 0 < v <= MAX_SPEED_MPS]


def load_angle_rules(path=None):
    """读取 v3.3/v3.4 角度迭代策略；旧策略回退到 v3.2 的“累计 ≤3 码”。"""
    policy_path = POLICY_FILE if path is None else path
    with open(policy_path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f)
    rd = load_rd_closed_config(policy_path)
    ap = raw.get("angle_policy") if isinstance(raw, dict) else None
    if ap is None:
        return {"max_single_push_tags": DEFAULT_MAX_TAGS, "max_cumulative_changed_tags": DEFAULT_MAX_TAGS,
                "max_angle_delta_deg": DEFAULT_MAX_ANGLE_DELTA, "allowed_tags": None, "legacy": True,
                "max_consecutive_same_sign_tags": rd["max_consecutive_same_sign_tags"],
                "min_consecutive_same_sign_deg": rd["min_consecutive_same_sign_deg"],
                "max_window3_sum_deg": rd["max_window3_sum_deg"]}
    if not isinstance(ap, dict):
        raise ValueError("angle_policy 配置不是对象")
    single_cap = rd["max_single_push_tags"] if rd["enabled"] else DEFAULT_MAX_TAGS
    single = ap.get("max_single_push_tags", DEFAULT_MAX_TAGS)
    cumulative = ap.get("max_cumulative_changed_tags", single)
    delta = ap.get("max_angle_delta_deg", DEFAULT_MAX_ANGLE_DELTA)
    allowed = ap.get("allowed_tags")
    if (type(single) is not int or not 1 <= single <= single_cap
            or type(cumulative) is not int or cumulative < single
            or not _speed_number(delta) or not 0 < float(delta) <= DEFAULT_MAX_ANGLE_DELTA):
        raise ValueError("angle_policy 的码数/角度上限无效（单次≤%d、累计≥单次、单码≤%.1f°）"
                         % (single_cap, DEFAULT_MAX_ANGLE_DELTA))
    allowed_ids = None
    if allowed is not None:
        if not isinstance(allowed, list) or not allowed:
            raise ValueError("angle_policy.allowed_tags 必须是非空码号列表")
        allowed_ids = [jtd_id(x) for x in allowed]
        if len(set(allowed_ids)) != len(allowed_ids):
            raise ValueError("angle_policy.allowed_tags 含重复码")
        if set(allowed_ids) & load_policy_protected_tags(policy_path):
            raise ValueError("angle_policy.allowed_tags 与 protected_tags 冲突")
    return {"max_single_push_tags": single, "max_cumulative_changed_tags": cumulative,
            "max_angle_delta_deg": float(delta), "allowed_tags": set(allowed_ids) if allowed_ids else None,
            "legacy": False,
            "max_consecutive_same_sign_tags": rd["max_consecutive_same_sign_tags"],
            "min_consecutive_same_sign_deg": rd["min_consecutive_same_sign_deg"],
            "max_window3_sum_deg": rd["max_window3_sum_deg"]}


def route_edges(route):
    return {pair for a, b in zip(route, route[1:]) for pair in ((a, b), (b, a))}


def _speed_number(value):
    return type(value) in (int, float) and math.isfinite(float(value))


def _route_tags(value, label="route_tags"):
    if not isinstance(value, list) or len(value) < 2:
        raise ValueError("%s 至少需要两个码" % label)
    tags = [jtd_id(v) for v in value]
    if len(set(tags)) != len(tags):
        raise ValueError("%s 不允许重复码" % label)
    return tags


def _stage_speeds(value, max_speed, stage_id):
    if not isinstance(value, list) or not value:
        raise ValueError("阶段 %s 的 allowed_speeds 缺失" % stage_id)
    speeds = []
    for v in value:
        if not _speed_number(v) or float(v) <= 0:
            raise ValueError("阶段 %s 的 allowed_speeds 含无效值" % stage_id)
        if float(v) > max_speed + 1e-9:
            raise ValueError("阶段 %s 的 allowed_speeds 超过 max_speed_mps" % stage_id)
        if any(abs(float(v) - x) < 1e-9 for x in speeds):
            raise ValueError("阶段 %s 的 allowed_speeds 含重复档位" % stage_id)
        speeds.append(float(v))
    if abs(max(speeds) - max_speed) > 1e-9:
        raise ValueError("阶段 %s 的 max_speed_mps 必须等于 allowed_speeds 的最大档位" % stage_id)
    return sorted(speeds)


def _load_stage_history(history_path=None):
    path = STAGE_HISTORY_FILE if history_path is None else history_path
    try:
        with open(path, "r", encoding="utf-8") as f:
            records = []
            for lineno, line in enumerate(f, 1):
                if not line.strip():
                    continue
                try:
                    rec = json.loads(line)
                except ValueError as exc:
                    raise ValueError("速度阶段历史损坏: %s 第 %d 行" % (path, lineno)) from exc
                if not isinstance(rec, dict):
                    raise ValueError("速度阶段历史损坏: %s 第 %d 行不是对象" % (path, lineno))
                records.append(rec)
            return records
    except FileNotFoundError:
        return []


def _missing_stage_prereqs(order, stages, current, baseline_sha, route, history_path=None):
    """当前阶段要求所有前序阶段的每个允许档位都有最近一次 PASS 记录。"""
    idx = order.index(current)
    if idx == 0:
        return []
    latest = {}
    for rec in _load_stage_history(history_path):
        if str(rec.get("baseline_sha256", "")).strip().lower() != baseline_sha:
            continue
        try:
            rec_route = _route_tags(rec.get("route_tags"), "历史记录 route_tags")
        except ValueError:
            continue
        if rec_route != route:
            continue
        sid, speed = rec.get("stage"), rec.get("speed")
        if sid not in stages or not _speed_number(speed):
            continue
        latest[(sid, round(float(speed), 6))] = rec
    missing = []
    for sid in order[:idx]:
        for speed in stages[sid]["allowed_speeds"]:
            rec = latest.get((sid, round(float(speed), 6)))
            if not rec or rec.get("passed") is not True:
                missing.append("%s@%g" % (sid, speed))
    return missing


def load_stage_context(path=None, history_path=None):
    """读取并校验 v3.3 分级策略；缺失/格式错误/前置未通过一律报错（fail-closed）。"""
    with open(POLICY_FILE if path is None else path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f)
    speed_test = raw.get("speed_test") if isinstance(raw, dict) else None
    if not isinstance(speed_test, dict):
        raise ValueError("地图策略缺少 speed_test 配置")
    stage_cfg = speed_test.get("stage_policy")
    if not isinstance(stage_cfg, dict):
        raise ValueError("策略缺少 speed_test.stage_policy（v3.3 需分级策略），请用 install.sh --replace-policy 更新")
    baseline_sha = str(speed_test.get("baseline_sha256") or "").strip().lower()
    if len(baseline_sha) != 64 or any(ch not in "0123456789abcdef" for ch in baseline_sha):
        raise ValueError("speed_test.baseline_sha256 无效")
    route = _route_tags(speed_test.get("route_tags"), "speed_test.route_tags")
    order = stage_cfg.get("stage_order")
    current = stage_cfg.get("current_stage")
    raw_stages = stage_cfg.get("stages")
    if (not isinstance(order, list) or not order or any(not isinstance(x, str) or not x for x in order)
            or len(set(order)) != len(order) or not isinstance(raw_stages, dict)
            or set(order) != set(raw_stages.keys()) or not isinstance(current, str) or current not in raw_stages):
        raise ValueError("stage_policy 的 stage_order/current_stage/stages 不一致")
    stages = {}
    for sid in order:
        stage = raw_stages[sid]
        if not isinstance(stage, dict):
            raise ValueError("阶段 %s 配置不是对象" % sid)
        max_speed = stage.get("max_speed_mps")
        if not _speed_number(max_speed) or not 0 < float(max_speed) <= ABSOLUTE_MAX_SPEED_MPS + 1e-9:
            raise ValueError("阶段 %s 的 max_speed_mps 无效或超过绝对候选上限 %.1f" % (sid, ABSOLUTE_MAX_SPEED_MPS))
        max_speed = float(max_speed)
        allowed = _stage_speeds(stage.get("allowed_speeds"), max_speed, sid)
        min_passes = stage.get("min_passes", STAGE_MIN_PASSES)
        if type(min_passes) is not int or min_passes < STAGE_MIN_PASSES:
            raise ValueError("阶段 %s 的 min_passes 必须为 >=%d 的整数" % (sid, STAGE_MIN_PASSES))
        require_journal = stage.get("require_journal", False)
        require_ts = stage.get("require_journal_timestamps", False)
        if type(require_journal) is not bool or type(require_ts) is not bool or (require_ts and not require_journal):
            raise ValueError("阶段 %s 的 journal 配置无效" % sid)
        soak = stage.get("recommended_soak_min", 0)
        if not _speed_number(soak) or float(soak) < 0:
            raise ValueError("阶段 %s 的 recommended_soak_min 无效" % sid)
        stages[sid] = {
            "id": sid,
            "label": str(stage.get("label") or sid),
            "max_speed_mps": max_speed,
            "allowed_speeds": allowed,
            "min_passes": min_passes,
            "require_journal": require_journal,
            "require_journal_timestamps": require_ts,
            "recommended_soak_min": float(soak),
        }
    missing = _missing_stage_prereqs(order, stages, current, baseline_sha, route, history_path)
    if missing:
        raise ValueError(
            "当前阶段 %s 的前置 speed-gate 通过记录不完整，缺少: %s（请先完成前序阶段各档验收；历史文件 %s）"
            % (current, ", ".join(missing), STAGE_HISTORY_FILE if history_path is None else history_path))
    return {
        "stage_id": current,
        "stage": stages[current],
        "stages": stages,
        "stage_order": list(order),
        "baseline_sha256": baseline_sha,
        "route": route,
        "history_path": STAGE_HISTORY_FILE if history_path is None else history_path,
    }


def record_stage_result(record, history_path=None):
    """追加一条 speed-gate 验收记录（通过/失败都写，fail-closed 由调用方处理写失败）。"""
    if not isinstance(record, dict):
        raise ValueError("阶段验收记录必须是对象")
    path = STAGE_HISTORY_FILE if history_path is None else history_path
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
        f.flush()
        os.fsync(f.fileno())


def protected_tags_for(nodes, edges):
    """几何端点/拐角/出弯邻码 + 人工维护的固定禁改码。"""
    topo = infer_map_topology(nodes, edges)
    return topo["corner_ids"] | topo["turn_neighbors"] | load_policy_protected_tags()


def _split_records(data):
    """把地图拆成“不许变的内容”和“每条边的 Speed”，用于与基线逐字段比较。"""
    fixed, speeds = Counter(), {}
    for o in data:
        drop = set()
        if any(k in o for k in ("RefRad", "LocationX", "LocationY")):
            drop.add("RefRad")  # 角度另按改幅上限校验
        is_edge = "StartNodeID" in o or "EndNodeID" in o
        if is_edge:
            drop.add("Speed")
        key = json.dumps({k: v for k, v in o.items() if k not in drop}, sort_keys=True, ensure_ascii=False)
        fixed[key] += 1
        if is_edge:
            speeds.setdefault(key, (o, Counter()))[1][json.dumps(o.get("Speed"))] += 1
    return fixed, speeds


def _speed_value(text):
    value = json.loads(text)
    if isinstance(value, bool):
        return math.nan
    try:
        return float(value)
    except (TypeError, ValueError, OverflowError):
        return math.nan


def audit_fields(data, baseline_data, speed_rules=None):
    """除 RefRad 与策略允许的路线 Speed 外，任何字段都必须与基线完全一致。"""
    errors, warnings = [], []
    fixed, speeds = _split_records(data)
    base_fixed, base_speeds = _split_records(baseline_data)
    if fixed != base_fixed:
        errors.append("除角度和路线限速外还有其他字段与基线不一致")
    allowed_edges, allowed_speeds = speed_rules or (set(), [])
    max_allowed = max(allowed_speeds) if allowed_speeds else MAX_SPEED_MPS
    tag_of = {n["jtd_id"]: n["id"] for n in parse_jtd(data)[0]}
    bad, fast = [], []
    for key, (edge, values) in speeds.items():
        pair = tuple(tag_of.get(jtd_id(edge[k])) for k in ("StartNodeID", "EndNodeID"))
        before = base_speeds.get(key, (None, Counter()))[1]
        for text in values - before:
            speed = _speed_value(text)
            if pair not in allowed_edges or not any(abs(speed - v) < 1e-9 for v in allowed_speeds):
                bad.append("%s→%s=%s" % (pair[0], pair[1], text))
        fast += ["%s→%s" % pair for text in values & before if _speed_value(text) > max_allowed + 1e-9]
    if bad:
        errors.append("边速度改动未获策略允许（仅限测试路线，档位 %s）: %s" % (allowed_speeds, bad[:8]))
    if fast:
        warnings.append("基线自带 %d 条边速度高于当前阶段 %.1f m/s，请人工确认: %s" % (len(fast), max_allowed, fast[:8]))
    return errors, warnings

def resolve_tag_to_jtd_id(data, tag_id, vda_map_path=ACTIVE_VDA_MAP, nodes=None):
    """坐标匹配须唯一，且不能与 JTD 码号冲突。"""
    tag = jtd_id(tag_id)
    if nodes is None:
        nodes, _ = parse_jtd(data)
    by_tag = next((n["jtd_id"] for n in nodes if tag == n["id"]), None)
    if vda_map_path and os.path.isfile(vda_map_path):
        vda, _ = load_vda_nodes_and_edges(vda_map_path)
        matches = [n for n in vda if jtd_id(n["id"]) == tag]
        if len(matches) > 1:
            raise ValueError("VDA 码号重复: %s" % tag)
        if matches:
            m = matches[0]
            near = [n["jtd_id"] for n in nodes
                    if math.hypot(n["x_mm"] - m["x_mm"], n["y_mm"] - m["y_mm"]) < 80.0]
            if len(near) != 1 or (by_tag and by_tag != near[0]):
                raise ValueError("码 %s 的 VDA 坐标与 JTD 匹配不唯一或不一致" % tag)
            return near[0], "vda5050_map坐标匹配"
    return by_tag, "JTD IdN精确匹配"


def set_angle(data, node_id, deg, cap=DEFAULT_MAX_ANGLE_DELTA):
    for o in data:
        if "RefRad" in o and jtd_id(o.get("Id")) == node_id:
            old = math.degrees(float(o["RefRad"]))
            if not math.isfinite(deg) or not abs(deg - old) <= min(DEFAULT_MAX_ANGLE_DELTA, cap):
                raise ValueError("节点 %s 的改角无效或超过 ±%.2f°" % (node_id, cap))
            o["RefRad"] = math.radians(deg)
            return old, deg, (float(o["LocationX"]), float(o["LocationY"]))
    raise ValueError("找不到节点 %s" % node_id)



def check_consecutive_angle_stack(nodes_by_id, base_by_id, edges,
                                  max_same_sign_tags=2, min_same_sign_deg=1.0, max_window3_sum_deg=2.5):
    """
    v3.4 物理防甩尾护栏（anti-whip-case 事故修复）：
    禁止在同一直道走廊的连续 3+ 个相邻码上叠加同向大改角（|Δθ| >= min_same_sign_deg），
    或连续 3 个相邻码的相对基线角度变化之和 |ΣΔθ| > max_window3_sum_deg。
    """
    topo = infer_map_topology(list(nodes_by_id.values()), edges)
    corridors = topo.get("corridors") or []
    deltas = {}
    for t in nodes_by_id.keys() & base_by_id.keys():
        deltas[t] = math.degrees(wrap_rad(nodes_by_id[t]["theta_rad"] - base_by_id[t]["theta_rad"]))
    errors = []
    for corr in corridors:
        if len(corr) < 3:
            continue
        # 1) 连续同向大角计数
        run_tags = []
        run_sign = 0
        for t in corr:
            d = deltas.get(t, 0.0)
            if abs(d) >= min_same_sign_deg - 1e-6:
                s = 1 if d > 0 else -1
                if s == run_sign:
                    run_tags.append((t, d))
                else:
                    run_tags = [(t, d)]
                    run_sign = s
                if len(run_tags) > max_same_sign_tags:
                    desc = ", ".join("%s(%+.2f°)" % (tid, val) for tid, val in run_tags)
                    errors.append("连续 %d 个相邻直道码同向大改角(>=%.1f°)，存在高速甩尾风险: %s"
                                  % (len(run_tags), min_same_sign_deg, desc))
                    break
            else:
                run_tags = []
                run_sign = 0
        # 2) 连续 3 码滑动窗口累计偏角和上限
        for i in range(len(corr) - 2):
            win = corr[i:i + 3]
            ds = [deltas.get(t, 0.0) for t in win]
            s_val = sum(ds)
            if abs(s_val) > max_window3_sum_deg + 1e-6:
                desc = ", ".join("%s(%+.2f°)" % (t, d) for t, d in zip(win, ds))
                errors.append("连续 3 码角度叠加总偏置 %+.2f° 超过防甩尾上限 ±%.2f°: %s"
                              % (s_val, max_window3_sum_deg, desc))
                break
    return errors


def audit_jtd_safety(data, baseline_data=None, max_y_diff_mm=DEFAULT_MAX_Y_DIFF_MM,
                     max_y_kink_mm=DEFAULT_MAX_Y_KINK_MM,
                     max_angle_delta=DEFAULT_MAX_ANGLE_DELTA, max_tags=DEFAULT_MAX_TAGS,
                     protected_tags=(), speed_rules=None, max_cumulative_tags=None, allowed_tags=None,
                     single_push_cap=DEFAULT_MAX_TAGS,
                     max_same_sign_tags=2, min_same_sign_deg=1.0, max_window3_sum_deg=2.5):
    """比较完整节点、边、全部字段与 RefRad；单次上限只能收紧；v3.4 新增防连续同向叠角甩尾硬检。"""
    errors, warnings = [], []
    try:
        angle_limit = min(DEFAULT_MAX_ANGLE_DELTA, float(max_angle_delta))
        push_limit = min(int(single_push_cap), int(max_tags))
        cumulative_limit = push_limit if max_cumulative_tags is None else int(max_cumulative_tags)
        if (not math.isfinite(angle_limit) or angle_limit <= 0 or push_limit < 1
                or cumulative_limit < push_limit or cumulative_limit > 200):
            raise ValueError
    except (TypeError, ValueError, OverflowError):
        return False, ["角度、单次或累计改码数上限参数无效"], warnings
    try:
        allowed_set = None if allowed_tags is None else {str(t) for t in allowed_tags}
    except TypeError:
        return False, ["允许改角码集合参数无效"], warnings
    try:
        records, edges = parse_jtd(data)
        if baseline_data is not None:
            base, base_edges = parse_jtd(baseline_data)
    except ValueError as exc:
        return False, [str(exc)], warnings
    nodes = {n["id"]: n for n in records}
    zeroed = [t for t, n in nodes.items() if abs(n["theta_rad"]) < 0.05]
    if zeroed:
        errors.append("检测到 RefRad 疑似被清零（|RefRad|<0.05rad）: 码 %s" % zeroed[:12])

    if baseline_data is None:
        warnings.append("未提供 --baseline，无法核对外部地图的原始坐标与 RefRad")
    else:
        original = {n["id"]: n for n in base}
        if nodes.keys() != original.keys() or Counter(edges) != Counter(base_edges):
            errors.append("节点码号或边集与基线不一致")
        changed_angles = []
        for t in nodes.keys() & original.keys():
            n, b = nodes[t], original[t]
            if n["jtd_id"] != b["jtd_id"] or n["x_mm"] != b["x_mm"] or n["y_mm"] != b["y_mm"]:
                errors.append("码 %s 的 Id 或 LocationX/LocationY 与基线不一致（严禁改 Y）" % t)
            delta_deg = math.degrees(wrap_rad(n["theta_rad"] - b["theta_rad"]))
            if abs(delta_deg) > 1e-6:
                changed_angles.append((t, delta_deg))
                if abs(delta_deg) > angle_limit + 1e-9:
                    errors.append("码 %s 的 RefRad 相对基线改幅 %+.3f° 超过 ±%.2f°（严禁超限改角）" % (
                        t, delta_deg, angle_limit))
        if len(changed_angles) > cumulative_limit:
            errors.append("相对干净基线累计改角码数 %d 超过上限 %d（单次 --set-tag 仍 ≤%d）: %s" % (
                len(changed_angles), cumulative_limit, push_limit, [t for t, _ in changed_angles][:12]))
        if allowed_set is not None:
            outside = sorted(t for t, _ in changed_angles if t not in allowed_set)
            if outside:
                errors.append("改角码不在 angle_policy.allowed_tags 内（仅允许非保护直行码）: %s" % outside[:12])
        locked = sorted(t for t, _ in changed_angles if t in protected_tags)
        if locked:
            errors.append("端点/拐角/出弯邻码或固定禁改码的角度与基线不一致: %s" % locked[:12])
        if max_same_sign_tags is not None and max_window3_sum_deg is not None:
            errors += check_consecutive_angle_stack(
                nodes, original, edges,
                max_same_sign_tags=max_same_sign_tags,
                min_same_sign_deg=min_same_sign_deg,
                max_window3_sum_deg=max_window3_sum_deg)
        field_errors, field_warnings = audit_fields(data, baseline_data, speed_rules)
        errors += field_errors
        warnings += field_warnings

    # 只靠边表会漏掉缺边处；只看内部走廊又会漏掉两端。
    pairs = {tuple(sorted(e)) for e in edges}
    inferred = set(nearby_edges(records))
    if not edges or inferred - pairs:
        warnings.append("缺少部分或全部几何相邻边，已额外按坐标检查锯齿 Y")
    limit = min(DEFAULT_MAX_Y_KINK_MM, max_y_kink_mm)
    kinks = []
    for u, v in pairs | inferred:
        dx = abs(nodes[u]["x_mm"] - nodes[v]["x_mm"])
        dy = abs(nodes[u]["y_mm"] - nodes[v]["y_mm"])
        if dx >= 500.0 and limit < dy < 250.0:
            kinks.append("码%s↔码%s 落差%.1fmm" % (u, v, dy))
    # 斜廊不能用绝对 Y 落差判定，补查近共线三点的中码离弦距离。
    for links in (pairs, inferred):
        if links:
            for t, offset in infer_map_topology(records, links)["offsets_mm"].items():
                if offset > limit:
                    kinks.append("码%s 偏折%.1fmm" % (t, offset))
    if kinks:
        errors.append("检测到直道锯齿 Y 或斜廊偏折 (>%.0fmm): %s" % (limit, "; ".join(sorted(set(kinks))[:8])))
    return not errors, errors, warnings


def angle_signature(data):
    """节点角度指纹（tag→角度的稳定哈希）；用于校验 --src 是否当前激活图/干净基线。"""
    nodes, _ = parse_jtd(data)
    def key(n):
        t = str(n["id"])
        return (0, int(t)) if t.isdigit() else (1, t)
    payload = [[n["id"], round(math.degrees(n["theta_rad"]), 6)] for n in sorted(nodes, key=key)]
    return hashlib.sha256(json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")).hexdigest()


def angle_changes(data, baseline_data):
    """返回 data 相对 baseline_data 的所有角度改动（供历史与审计透明）。"""
    nodes, _ = parse_jtd(data)
    base, _ = parse_jtd(baseline_data)
    base_by = {n["id"]: n for n in base}
    out = []
    for n in nodes:
        b = base_by.get(n["id"])
        if not b:
            continue
        delta = math.degrees(wrap_rad(n["theta_rad"] - b["theta_rad"]))
        if abs(delta) > 1e-6:
            out.append({"tag": n["id"], "jtd_id": n["jtd_id"],
                        "old_deg": round(math.degrees(b["theta_rad"]), 4),
                        "new_deg": round(math.degrees(n["theta_rad"]), 4),
                        "delta_deg": round(delta, 4)})
    out.sort(key=lambda x: (not str(x["tag"]).isdigit(), int(x["tag"]) if str(x["tag"]).isdigit() else str(x["tag"])))
    return out


def map_items():
    st, body = http("GET", "/api/map/getList?MaxResultCount=300")
    if st == 200:
        try:
            obj = json.loads(body)
            items = obj.get("items") if isinstance(obj, dict) else None
            if isinstance(items, list) and obj.get("totalCount", len(items)) == len(items) and all(isinstance(m, dict) and
                    isinstance(m.get("id"), str) and m["id"].strip() for m in items):
                return items if len({m["id"] for m in items}) == len(items) else []
        except (ValueError, RecursionError):
            pass
    return []


def get_active_map(items=None):
    items = map_items() if items is None else items
    active = []
    for m in items:
        flag = m.get("isActive")
        if flag is None:
            flag = m.get("status")
        if flag in (1, 2, True):  # 现场接口用 status=2 表示当前激活
            active.append(m)
    return active[0] if len(active) == 1 else None


def find_map(name, items=None):
    items = map_items() if items is None else items
    matches = [m for m in items if m.get("name") == name]
    return matches[0] if len(matches) == 1 else None


def record_history(prev_id, new_id, name, changes, source_sha, action="push",
                   angle_sha256=None, new_sha256=None, step_changes=None):
    # 激活超时也可能已在服务端生效。先落盘，回滚时核对实际激活 ID。
    os.makedirs(os.path.dirname(HISTORY_FILE), exist_ok=True)
    rec = dict(ts=time.strftime("%Y-%m-%d %H:%M:%S"), action=action, prev_id=prev_id, new_id=new_id,
               name=name, changes=changes, source_sha256=source_sha)
    if angle_sha256:
        rec["angle_sha256"] = angle_sha256
    if new_sha256:
        rec["new_sha256"] = new_sha256
    if step_changes is not None:
        rec["step_changes"] = step_changes
    with open(HISTORY_FILE, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        f.flush()
        os.fsync(f.fileno())


def force_push(device_id):
    st, body = http("PUT", "/api/sync-map/force-push/" + device_id)
    print("force-push %s: HTTP %d %s" % (device_id, st, body[:160]))
    return 0 if 200 <= st < 300 and not rejected_response(body) else 1


def remote_active_map():
    st, body = http("GET", "/api/map/activated")
    if st != 200:
        return None
    try:
        obj = json.loads(body)
    except (ValueError, RecursionError):
        return None
    if isinstance(obj, dict) and isinstance(obj.get("id"), str) and obj["id"].strip():
        return obj
    return None


def activate(map_id):
    st, body = http("POST", "/api/map/activate/" + map_id)
    print("激活: HTTP %d %s" % (st, body[:160]))
    if st != 200 or rejected_response(body):
        raise ValueError("激活请求失败，已停止后续推送，请核对当前地图")
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if (get_active_map() or {}).get("id") == map_id:
            return
        if (remote_active_map() or {}).get("id") == map_id:
            return
        time.sleep(0.5)
    raise ValueError("无法确认激活结果，已停止后续推送，请核对当前地图")


def _load_history_records(path=None):
    records = []
    with open(HISTORY_FILE if path is None else path, encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if not s:
                continue
            rec = json.loads(s)
            if isinstance(rec, dict):
                records.append(rec)
    return records


def _active_angle_signature(active, items, records, base_angle_sha):
    """当前激活图的角度指纹：优先取历史记录；激活图若就是 policy 基线则用基线指纹。"""
    if not isinstance(active, dict) or not active.get("id"):
        return None
    for rec in reversed(records):
        if rec.get("new_id") == active["id"] and rec.get("angle_sha256"):
            return rec["angle_sha256"]
    if base_angle_sha:
        try:
            if active["id"] == baseline_map_id(items):
                return base_angle_sha
        except (ValueError, OSError):
            pass
    return None


def switch_map(prev_id, target_id, name, source_sha=""):
    """先落盘再激活：确认超时后重试仍知道目标是哪张图，不会把方向弄反。"""
    record_history(prev_id, target_id, name, [], source_sha, action="rollback")
    activate(target_id)


def rollback_last(device_id="DEMO-AGV-01"):
    """
    回到最近一次推送之前的地图。可安全重试：
    已经回滚过时只重新下发当前地图，绝不沿着回滚记录再切回出问题的那张。
    """
    active = get_active_map()
    if not active:
        raise ValueError("无法唯一确定当前激活地图")
    records = _load_history_records()
    if not records:
        raise ValueError("地图历史记录为空")
    rec = records[-1]
    if (rec.get("new_id") == active["id"] and not rec.get("changes")
            and str(rec.get("source_sha256", "")).lower() == _policy_baseline_sha()):
        raise ValueError("当前激活图就是策略基线；--rollback 不会回退到基线前的旧图（例如旧 46 码 2.0 图）；"
                         "如需重推基线请用 --rollback-to-baseline，或人工确认后再切换")
    if rec.get("action") == "rollback":
        if active["id"] == rec.get("new_id"):
            print("已处于回滚后的地图 %s，不再切换，仅重新推送。要继续回退请用 --rollback-to-baseline" % active["id"])
            return force_push(device_id)
        if active["id"] == rec.get("prev_id") and isinstance(rec.get("new_id"), str) and rec["new_id"].strip():
            print("上次回滚未生效，重试切换到 %s" % rec["new_id"])
            activate(rec["new_id"])
            return force_push(device_id)
    if rec.get("new_id") != active["id"]:
        raise ValueError("最近一条记录与当前地图不匹配，拒绝回滚")
    prev_id = rec.get("prev_id")
    if not isinstance(prev_id, str) or not prev_id.strip() or prev_id == active["id"]:
        raise ValueError("历史记录缺少有效 prev_id")
    switch_map(active["id"], prev_id, "rollback")
    return force_push(device_id)


def _policy_baseline_sha(policy_path=None):
    policy_path = POLICY_FILE if policy_path is None else policy_path
    try:
        with open(policy_path, encoding="utf-8-sig") as f:
            raw = json.load(f)
        sha = ((raw.get("speed_test") or {}).get("baseline_sha256") or "").strip().lower()
        return sha if len(sha) == 64 else ""
    except (OSError, ValueError, TypeError):
        return ""


def baseline_map_id(items=None):
    """返回 policy 基线 SHA 对应的服务端 mapId；找不到就报错（不猜、不返回 None）。"""
    items = map_items() if items is None else items
    server_ids = {m["id"]: m for m in items if isinstance(m, dict) and isinstance(m.get("id"), str)}
    base_sha = _policy_baseline_sha()
    if not base_sha:
        raise ValueError("策略文件缺少 speed_test.baseline_sha256，无法确定干净基线")
    try:
        records = _load_history_records()
    except (OSError, ValueError) as exc:
        raise ValueError("地图历史不可读，无法确认基线地图: %s" % exc) from exc
    for rec in reversed(records):
        if (rec.get("action", "push") == "push"
                and str(rec.get("source_sha256", "")).lower() == base_sha
                and not rec.get("changes")
                and isinstance(rec.get("new_id"), str)
                and rec.get("new_id") in server_ids):
            return rec["new_id"]
    raise ValueError("历史记录中未找到匹配干净基线 SHA(%s...)的服务端地图，请先重新上传干净图"
                     % base_sha[:12])


def rollback_to_baseline(device_id="DEMO-AGV-01", baseline_path=None):
    """直接一键回滚到干净基线地图（按基线 SHA-256 在 map_history 中追溯，不再局限于回退一步）。"""
    items = map_items()
    active = get_active_map(items)
    if not active:
        raise ValueError("无法唯一确定当前激活地图")
    base_sha = _policy_baseline_sha()
    if not base_sha:
        raise ValueError("策略文件缺少 speed_test.baseline_sha256，无法确定干净基线")
    if baseline_path:
        with open(baseline_path, "rb") as f:
            if hashlib.sha256(f.read()).hexdigest().lower() != base_sha:
                raise ValueError("--baseline 不是策略文件批准的干净基线（SHA-256 不符）")

    # 不再猜“首次推送前的那张图就是基线”：那张图可能正是要换掉的坏图。
    target_id = baseline_map_id(items)
    server_ids = {m["id"]: m for m in items}
    if target_id == active["id"]:
        print("当前激活地图已是干净基线 (%s / %s)，不再切换，仅重新推送" % (target_id, server_ids[target_id].get("name")))
        return force_push(device_id)
    print("一键回滚到干净基线地图: %s (%s) ← 替换 %s" % (
        target_id, server_ids[target_id].get("name"), active["id"]))
    switch_map(active["id"], target_id, "rollback-to-baseline", base_sha)
    return force_push(device_id)


def run():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 硬锁版地图编辑与推送工具 (v3.4)", allow_abbrev=False)
    ap.add_argument("--src", help="源 .jtd 文件")
    ap.add_argument("--out", help="输出 .jtd 文件")
    ap.add_argument("--baseline", help="写图必填：用于 X/Y、边集与 RefRad 改幅校验的干净基线 .jtd")
    ap.add_argument("--set-tag", action="append", default=[], help="按 VDA 码号改角度，如 18=88.5（可多次）")
    ap.add_argument("--reset-tag", action="append", default=[], help="v3.4：将指定码号的角度定向重置回干净基线值（保留其他已收敛码，可多次）")
    ap.add_argument("--vda-map", default=ACTIVE_VDA_MAP, help="用于码号匹配的 vda5050_map 路径")
    ap.add_argument("--name", help="上传后的地图名称")
    ap.add_argument("--max-angle-delta", type=float, default=DEFAULT_MAX_ANGLE_DELTA,
                    help="单码最大允许角度改幅（度，默认 1.5°）")
    ap.add_argument("--max-tags", type=int, default=0,
                    help="单次最多允许改动的码数（默认取策略上限；严格模式≤3，研发模式按策略≤8）")
    ap.add_argument("--audit-only", action="store_true", help="只做安全审计，不写文件不上传")
    ap.add_argument("--dry-run", action="store_true", help="改文件并审计，但不上传")
    ap.add_argument("--rollback", action="store_true", help="一键回滚到上一次推送前的激活地图（推荐的回滚入口）")
    ap.add_argument("--rollback-to-baseline", action="store_true", help="直接一键回滚到干净基线地图（跨多步直达基线）")
    ap.add_argument("--device-id", default="DEMO-AGV-01", help="目标车辆 deviceId（默认 DEMO-AGV-01）")
    ap.add_argument("--no-push", action="store_true", help="上传并激活，但不 force-push")
    args = ap.parse_args()

    if args.rollback and args.rollback_to_baseline:
        ap.error("--rollback 与 --rollback-to-baseline 互斥")
    if args.rollback:
        if (args.dry_run or args.audit_only or args.no_push or args.src or args.out
                or args.baseline or args.set_tag or args.reset_tag):
            ap.error("回滚与预览、审计、编辑参数互斥")
        with map_write_session():
            return rollback_last(args.device_id)
    if args.rollback_to_baseline:
        if (args.dry_run or args.audit_only or args.no_push or args.src or args.out
                or args.set_tag or args.reset_tag):
            ap.error("回滚基线与预览、审计、编辑参数互斥（可选仅传 --baseline）")
        with map_write_session():
            return rollback_to_baseline(args.device_id, baseline_path=args.baseline)
    if not args.src:
        ap.error("需要 --src，或用 --rollback")
    rd = load_rd_closed_config(POLICY_FILE)
    angle_rules = load_angle_rules()
    single_cap = rd["max_single_push_tags"] if rd["enabled"] else DEFAULT_MAX_TAGS
    req_max_tags = angle_rules["max_single_push_tags"] if args.max_tags == 0 else args.max_tags
    if not 0 < args.max_angle_delta <= DEFAULT_MAX_ANGLE_DELTA or not 1 <= req_max_tags <= single_cap:
        ap.error("上限只能收紧，单码 ≤1.5° 且单次 ≤%d 码" % single_cap)
    if args.reset_tag and not (rd["enabled"] and rd["allow_reset_tags_to_baseline"]):
        ap.error("--reset-tag 仅在研发封闭场模式（rd_closed_mode.allow_reset_tags_to_baseline=true）下可用")
    if args.reset_tag and not args.baseline:
        ap.error("--reset-tag 必须提供 --baseline 干净基线")
    if not args.audit_only and not args.dry_run and not args.baseline:
        ap.error("实际写图/推送必须提供 --baseline 干净基线；只审计请加 --audit-only")
    max_push = min(req_max_tags, angle_rules["max_single_push_tags"])
    max_delta = min(args.max_angle_delta, angle_rules["max_angle_delta_deg"])
    if len(args.set_tag) > max_push:
        ap.error("超过单次改码上限（当前策略单次 ≤%d 码）" % max_push)

    with open(args.src, "rb") as f:
        source = f.read()
    data = json.loads(source.decode("utf-8-sig"))
    source_data = json.loads(source.decode("utf-8-sig"))
    base_data = None
    if args.baseline:
        with open(args.baseline, "rb") as f:
            base_bytes = f.read()
        base_data = json.loads(base_bytes.decode("utf-8-sig"))
        if not isinstance(base_data, list):
            raise ValueError("JTD 基线应为对象数组")
        approved = _policy_baseline_sha()
        if not approved or hashlib.sha256(base_bytes).hexdigest() != approved:
            if not args.audit_only and not args.dry_run:
                raise ValueError("--baseline 不是策略文件批准的干净基线（SHA-256 不符），拒绝推送")
            print("⚠️ 警告: --baseline 不是策略文件批准的干净基线，正式推送会被拒绝")
    nodes, edges = parse_jtd(data)
    protected_tags = protected_tags_for(nodes, edges)
    protected = {n["jtd_id"] for n in nodes if n["id"] in protected_tags}
    changes = []
    reset_tags_norm = set()
    if args.reset_tag:
        base_nodes_by_id = {n["id"]: n for n in parse_jtd(base_data)[0]}
        for tag_s in args.reset_tag:
            tag_norm = jtd_id(tag_s)
            if tag_norm in reset_tags_norm:
                raise ValueError("--reset-tag 包含重复码: %s" % tag_s)
            if tag_norm not in base_nodes_by_id:
                raise ValueError("--reset-tag 码 %s 不在干净基线中" % tag_s)
            nid, how = resolve_tag_to_jtd_id(data, tag_s, args.vda_map, nodes)
            if nid is None:
                raise ValueError("--reset-tag 码 %s 未匹配" % tag_s)
            base_deg = math.degrees(base_nodes_by_id[tag_norm]["theta_rad"])
            old_deg, new_deg, xy = set_angle(data, nid, base_deg, DEFAULT_MAX_ANGLE_DELTA)
            reset_tags_norm.add(tag_norm)
            changes.append({"tag": tag_norm, "jtd_id": nid, "old_deg": old_deg, "new_deg": new_deg, "reset": True})
            print("[RESET→基线] VDA码 %-4s -> jtd Id=%-3s (%s, X=%.0f Y=%.0f) 角度 %.3f° → %.3f° (%+.3f°)"
                  % (tag_norm, nid, how, xy[0], xy[1], old_deg, new_deg, new_deg - old_deg))
    for item in args.set_tag:
        tag_s, deg_s = item.split("=", 1)
        nid, how = resolve_tag_to_jtd_id(data, tag_s, args.vda_map, nodes)
        tag_norm = jtd_id(tag_s)
        if (nid is None or nid in protected or any(c["jtd_id"] == nid for c in changes)
                or (angle_rules["allowed_tags"] is not None and tag_norm not in angle_rules["allowed_tags"])):
            raise ValueError("码 %s 未匹配、重复、不在 angle_policy.allowed_tags 或属于保护码，拒绝修改" % tag_s)
        old_deg, new_deg, xy = set_angle(data, nid, float(deg_s), max_delta)
        changes.append({"tag": tag_s, "jtd_id": nid, "old_deg": old_deg, "new_deg": new_deg})
        print("VDA码 %-4s -> jtd Id=%-3s (%s, X=%.0f Y=%.0f) 角度 %.3f° → %.3f° (%+.3f°)"
              % (tag_s, nid, how, xy[0], xy[1], old_deg, new_deg, new_deg - old_deg))

    ok, errors, warnings = audit_jtd_safety(
        data, baseline_data=base_data,
        max_angle_delta=max_delta, max_tags=max_push,
        protected_tags=protected_tags, speed_rules=load_speed_rules(),
        max_cumulative_tags=angle_rules["max_cumulative_changed_tags"],
        allowed_tags=angle_rules["allowed_tags"],
        single_push_cap=single_cap,
        max_same_sign_tags=angle_rules["max_consecutive_same_sign_tags"],
        min_same_sign_deg=angle_rules["min_consecutive_same_sign_deg"],
        max_window3_sum_deg=angle_rules["max_window3_sum_deg"])
    for w in warnings:
        print("⚠️ 警告: %s" % w)
    if not ok:
        for e in errors:
            print("❌ 安全审计未通过: %s" % e)
        return 3
    print("✅ 已通过本次地图安全审计")
    source_angle_sha = angle_signature(source_data)
    base_angle_sha = angle_signature(base_data) if base_data is not None else None
    new_angle_sha = angle_signature(data)
    step_changes = angle_changes(data, source_data)
    non_reset_steps = [c for c in step_changes if jtd_id(c["tag"]) not in reset_tags_norm]
    if len(non_reset_steps) > max_push:
        print("❌ 本次相对 --src 实际改角 %d 码，超过单次上限 %d；预构建批量改角不允许直接推送"
              % (len(non_reset_steps), max_push))
        return 3
    cumulative_changes = angle_changes(data, base_data) if base_data is not None else changes
    data_is_baseline = base_data is not None and data == base_data
    if args.audit_only:
        return 0

    out = args.out or (os.path.splitext(args.src)[0] + "_v3mod.jtd")
    if not out.lower().endswith(".jtd"):
        raise ValueError("输出文件须为 .jtd")
    if os.path.exists(out) and any(p and os.path.samefile(out, p) for p in (args.src, args.baseline)):
        raise ValueError("禁止覆盖源文件或基线地图")
    write_json_atomic(out, data)
    print("已写出: %s (%d 字节)" % (out, os.path.getsize(out)))
    if args.dry_run:
        return 0
    with map_write_session():
        return publish_map(args, data, out, cumulative_changes, hashlib.sha256(source).hexdigest(),
                           base_angle_sha=base_angle_sha, src_angle_sha=source_angle_sha,
                           angle_sha=new_angle_sha, step_changes=step_changes,
                           data_is_baseline=data_is_baseline)


def publish_map(args, data, out, changes, source_sha, *,
                base_angle_sha=None, src_angle_sha=None, angle_sha=None, step_changes=None,
                data_is_baseline=False):
    """上传并激活已审计的数据。调用方持有换图会话。"""
    before = map_items()
    prev_map = get_active_map(before)
    if not prev_map:
        raise ValueError("无法唯一确定当前激活地图，无法建立回滚记录")
    prev_id = prev_map["id"]
    try:
        prior_records = _load_history_records()
    except FileNotFoundError:
        prior_records = []
    active_sig = _active_angle_signature(prev_map, before, prior_records, base_angle_sha)
    if not src_angle_sha:
        raise ValueError(
            "--src 的角度指纹既不是 policy 干净基线，也不是当前激活图；拒绝用未审批预构建/未知来源地图直接推送"
            "（请从当前最新图逐轮改角；速度图从当前最新图生成后也会保留角度指纹）")
    if active_sig is not None and active_sig != base_angle_sha:
        # 当前激活图已有角度优化：只允许从当前最新图（角度指纹相同）生成下一张图，
        # 防止误用干净基线 --src 把已收敛的 23 码角度静默清空。
        if src_angle_sha != active_sig:
            raise ValueError(
                "当前激活图已有角度优化；--src 必须是当前最新图（角度指纹需与激活图一致）；"
                "拒绝用干净基线/未知来源图覆盖角度；如需重置基线请人工使用 --rollback-to-baseline")
    elif src_angle_sha != base_angle_sha and src_angle_sha != active_sig:
        raise ValueError(
            "--src 的角度指纹既不是 policy 干净基线，也不是当前激活图；拒绝用未审批预构建/未知来源地图直接推送"
            "（请从当前最新图逐轮改角；速度图从当前最新图生成后也会保留角度指纹）")
    if active_sig is None and not data_is_baseline:
        raise ValueError(
            "当前激活图未确认是 54 码干净基线（无 angle_sha 历史）；首次上传只允许直接上传 clean 54 基线本身；"
            "请先上传/激活 54 码干净基线并确认 map_history，再做角度或速度图上传")
    name = args.name or ("v3-" + time.strftime("%m%d-%H%M%S"))
    if any(m.get("name") == name for m in before):
        raise ValueError("地图名称已存在，请指定唯一名称")

    # 使用刚审计的数据，避免输出文件在审计与上传之间被替换。
    upload_bytes = json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8")
    new_sha = hashlib.sha256(upload_bytes).hexdigest()
    st, body = upload_file(out, upload_bytes)
    print("上传: HTTP %d %s" % (st, body[:200]))
    if st != 200:
        return 1
    file_path = body.strip()
    if file_path.startswith('"'):
        file_path = json.loads(file_path)
    if (not file_path.strip() or file_path[0] in "{[<" or rejected_response(file_path)
            or file_path == "true" or any(c in file_path for c in "\r\n\0")):
        raise ValueError("上传未返回有效路径")
    st, body = post_json("/api/map/save", {"name": name, "filePath": file_path})
    if st not in (200, 201, 204) or rejected_response(body):
        print("保存失败: HTTP %d %s" % (st, body[:200]))
        return 1

    after = map_items()
    m = find_map(name, after)
    if (not m or any(x["id"] == m["id"] for x in before)
            or (get_active_map(after) or {}).get("id") != prev_id):
        raise ValueError("无法唯一确定新地图或当前地图已切换，拒绝激活")
    assert_vehicle_idle(samples=1)  # 上传期间可能又有人下发了任务，激活前再核对一次
    record_history(prev_id, m["id"], name, changes, source_sha,
                   angle_sha256=angle_sha, new_sha256=new_sha, step_changes=step_changes)
    activate(m["id"])
    if not args.no_push and force_push(args.device_id):
        print("❌ 新地图已激活，推送结果未确认，请核对并视情况回滚")
        return 1
    print("✅ 完成。新 mapId=%s | 旧 mapId=%s" % (m["id"], prev_id))
    return 0


def main():
    try:
        return run()
    except (OSError, ValueError, OverflowError, RecursionError) as exc:
        print("❌ 地图操作中止: %s" % exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
