#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV-QR-Guard 统一过码样本采集守护进程 (v3.0)

单守护进程同时记录角度偏差 (dev_med) 与相机读码偏移 (bx_med / by_med / bx_max_abs)，
合并原 qr_collector + qr_xy_collect，彻底省掉多余的守护进程和几百 MB 冗余文件。
保留 v2.4 MIN_BLOCKS=2 高速过码修复，适配 1.0~2.5 m/s。

输出：
  /var/lib/agv-qr-guard/samples/samples_YYYYMMDD.jsonl
  /var/lib/agv-qr-guard/samples/collector_status.json
"""

import argparse
import json
import math
import os
import re
import statistics
import sys
import time
from datetime import datetime

LOG_DIRS = [
    "/var/log/agv/vehicle",
    "/var/lib/agv-qr-guard/log/vehicle",
]
OUT_DIR = "/var/lib/agv-qr-guard/samples"
RETENTION_DAYS = 30

VEHICLE_RE = re.compile(r"^vehicle(?:\.(\d+))?$")
PASS_GAP = 0.6
MIN_BLOCKS = 2          # 低速过滤单块毛刺
HIGH_SPEED_MMPS = 1200  # >=1.2 m/s 高速过码时允许带完整 bx/by 的 n=1 有效过码入库，消除 2.0~2.5 m/s 采集截断
DWELL_BLOCKS = 60   # >1.2s 视为停在码上
STRAIGHT_ROT = 120
STRAIGHT_SD = 0.6


def log_files():
    out = []
    for d in LOG_DIRS:
        try:
            names = os.listdir(d)
        except OSError:
            continue
        for name in names:
            if VEHICLE_RE.match(name):
                out.append(os.path.join(d, name))
    out.sort(key=lambda p: (0 if re.search(r"\.\d+$", p) else 1, p))
    return out


def load_state():
    try:
        with open(os.path.join(OUT_DIR, "state.json"), "r", encoding="utf-8") as f:
            state = json.load(f)
        if not isinstance(state, dict):
            return {}
        return {key: rec for key, rec in state.items() if isinstance(rec, dict)
                and type(rec.get("offset")) is int and rec["offset"] >= 0
                and type(rec.get("at", 0)) in (int, float)}
    except (OSError, ValueError, RecursionError):
        return {}


def save_state(state):
    tmp = os.path.join(OUT_DIR, "state.json.tmp")
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(state, f)
        os.replace(tmp, os.path.join(OUT_DIR, "state.json"))
    except OSError:
        pass


class Pass(object):
    __slots__ = ("tag", "t0", "t1", "devs", "spds", "rots", "bxs", "bys", "x", "y", "ang", "n")

    def __init__(self, tag, ts):
        self.tag = tag
        self.t0 = ts
        self.t1 = ts
        self.devs = []
        self.spds = []
        self.rots = []
        self.bxs = []
        self.bys = []
        self.x = self.y = self.ang = None
        self.n = 0

    def to_dict(self):
        if not self.devs:
            return None
        dev_med = statistics.median(self.devs)
        dev_sd = statistics.pstdev(self.devs) if len(self.devs) > 1 else 0.0
        rot_med = statistics.median(self.rots) if self.rots else 0.0
        dwell = self.n > DWELL_BLOCKS
        straight = (not dwell) and rot_med < STRAIGHT_ROT and dev_sd < STRAIGHT_SD and abs(dev_med) < 8.0
        rec = {
            "tag": self.tag,
            "t0": round(self.t0, 3),
            "t1": round(self.t1, 3),
            "n": self.n,
            "dev_med": round(dev_med, 3),
            "dev_sd": round(dev_sd, 3),
            "spd_max": round(max(self.spds), 1) if self.spds else 0.0,
            "rot_med": round(rot_med, 1),
            "straight": straight,
            "dwell": dwell,
            "x": self.x,
            "y": self.y,
            "ang": self.ang,
        }
        if self.bxs:
            rec["bx_med"] = round(statistics.median(self.bxs), 1)
            rec["bx_max_abs"] = round(max(abs(v) for v in self.bxs), 1)
        if self.bys:
            rec["by_med"] = round(statistics.median(self.bys), 1)
        if self.n == 1:
            rec["single_block_hs"] = True
        return rec


def _number(text):
    value = float(text)
    if not math.isfinite(value):
        raise ValueError("非有限采集字段")
    return value


class Parser(object):
    def __init__(self, on_pass):
        self.on_pass = on_pass
        self.reset()

    def reset(self):
        self.cur_ts = None
        self.guid = None
        self.ls = 0.0
        self.rs = 0.0
        self.tag = 0
        self.bx = None
        self.by = None
        self.pass_obj = None

    def feed_line(self, line):
        c = line.strip().split()
        if not c:
            return
        k = c[0]
        if k == "state":
            self._flush_block()
            self.guid = None
            self.ls = self.rs = 0.0
            self.tag = 0
            self.bx = self.by = None
            self.cur_ts = None
            if len(c) > 1:
                try:
                    self.cur_ts = _number(c[1])
                except ValueError:
                    pass
        elif k == "guidance" and len(c) >= 12:
            try:
                self.guid = tuple(_number(c[i]) for i in (11, 6, 7, 8))
            except ValueError:
                self.guid = None
        elif k == "LeftWheel" and len(c) >= 6:
            try:
                self.ls = _number(c[5])
            except ValueError:
                self.cur_ts = None
        elif k == "RightWheel" and len(c) >= 6:
            try:
                self.rs = _number(c[5])
            except ValueError:
                self.cur_ts = None
        elif k == "barcode" and len(c) >= 3:
            try:
                t = _number(c[2])
                if t > 0 and t.is_integer():
                    bx = _number(c[4]) if len(c) >= 5 else None
                    by = _number(c[5]) if len(c) >= 6 else None
                    self.tag, self.bx, self.by = int(t), bx, by
            except ValueError:
                pass

    def _flush_block(self):
        if not self.tag or self.cur_ts is None:
            return
        ts = self.cur_ts
        p = self.pass_obj
        if p is not None and (p.tag != self.tag or not 0 <= ts - p.t1 <= PASS_GAP):
            self._close_pass()
            p = None
        if p is None:
            p = Pass(self.tag, ts)
            self.pass_obj = p
        p.t1 = ts
        p.n += 1
        if p.n > DWELL_BLOCKS + 1:
            # 已确定为停留样本，只更新时长与帧数，避免长时间停车积累无限帧。
            return
        p.spds.append(abs((self.ls + self.rs) / 2.0))
        p.rots.append(abs(self.ls - self.rs))
        if self.bx is not None:
            p.bxs.append(self.bx)
        if self.by is not None:
            p.bys.append(self.by)
        if self.guid is not None:
            dev, x, y, ang = self.guid
            p.devs.append(dev)
            p.x, p.y, p.ang = x, y, ang

    def _close_pass(self):
        p = self.pass_obj
        self.pass_obj = None
        if p is None or not p.devs:
            return
        spd_max = max(p.spds) if p.spds else 0.0
        high_speed_single = (p.n == 1 and spd_max >= HIGH_SPEED_MMPS and bool(p.bxs) and bool(p.bys))
        if p.n < MIN_BLOCKS and not high_speed_single:
            return
        d = p.to_dict()
        if d:
            self.on_pass(d)

    def close(self):
        self._flush_block()
        self._close_pass()
        self.reset()


def make_writer():
    state = {"path": None, "count": 0, "seen": {}, "order": []}

    def write(rec):
        k = (rec["tag"], round(rec["t0"], 2))
        if k in state["seen"]:
            return
        state["seen"][k] = True
        state["order"].append(k)
        if len(state["order"]) > 5000:
            state["seen"].pop(state["order"].pop(0), None)
        path = os.path.join(OUT_DIR, "samples_%s.jsonl" % datetime.now().strftime("%Y%m%d"))
        if state["path"] != path:
            state["path"] = path
            state["count"] = 0
        try:
            with open(path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            state["count"] += 1
        except OSError as exc:
            sys.stderr.write("write error: %r\n" % (exc,))

    write.state = state
    return write


def cleanup_old(days=RETENTION_DAYS):
    cutoff = time.time() - days * 86400
    try:
        for name in os.listdir(OUT_DIR):
            if re.fullmatch(r"samples_\d{8}\.jsonl", name):
                p = os.path.join(OUT_DIR, name)
                try:
                    if os.path.getmtime(p) < cutoff:
                        os.remove(p)
                except OSError:
                    pass
    except OSError:
        pass


def scan_once(state, parser, tail_from_end):
    total = 0
    for path in log_files():
        try:
            st = os.stat(path)
        except OSError:
            continue
        key = str(st.st_ino)
        rec = state.get(key) or {}
        if not rec:
            offset = st.st_size if (not re.search(r"\.\d+$", path) and tail_from_end) else 0
            rec = {"inode": st.st_ino, "offset": offset, "name": os.path.basename(path)}
        offset = rec.get("offset", 0)
        if st.st_size < offset:
            offset = 0
            rec.pop("skip", None)
        if st.st_size == offset:
            rec["at"] = time.time()
            state[key] = rec
            continue
        try:
            with open(path, "rb") as f:
                if os.fstat(f.fileno()).st_ino != st.st_ino:
                    continue  # 轮转期间换了文件，下次按新 inode 扫描。
                f.seek(offset)
                while offset < st.st_size:
                    line = f.readline(min(65536, st.st_size - offset))
                    if not line or (len(line) < 65536 and not line.endswith(b"\n")):
                        break  # 半行留到下次读取
                    offset += len(line)
                    total += len(line)
                    if not line.endswith(b"\n"):
                        rec["skip"] = True
                    elif not rec.pop("skip", False):
                        parser.feed_line(line.decode("utf-8", "replace"))
        except OSError:
            continue
        rec["offset"] = offset
        rec["at"] = time.time()
        state[key] = rec
    if len(state) > 96:
        for k in sorted(state, key=lambda x: state[x].get("at", 0))[:len(state) - 96]:
            state.pop(k, None)
    return total


def write_status(started, bytes_total, writer, state):
    status = {
        "updated_at": datetime.now().isoformat(timespec="seconds"),
        "uptime_s": round(time.time() - started, 1),
        "records_today": writer.state["count"],
        "bytes_read": bytes_total,
        "tracked_files": len(state),
        "pid": os.getpid(),
        "version": "3.0",
    }
    try:
        tmp = os.path.join(OUT_DIR, "collector_status.json.tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(status, f, ensure_ascii=False)
        os.replace(tmp, os.path.join(OUT_DIR, "collector_status.json"))
    except OSError:
        pass


def main():
    ap = argparse.ArgumentParser(description="AGV-QR-Guard 统一过码样本采集器 (v3.0)")
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--duration", type=float, default=0)
    ap.add_argument("--once", action="store_true")
    args = ap.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    state = load_state()
    writer = make_writer()
    parser = Parser(writer)

    started = time.time()
    first = True
    last_status = 0.0
    last_cleanup = 0.0
    bytes_total = 0

    while True:
        try:
            bytes_total += scan_once(state, parser, first)
        except Exception as exc:
            sys.stderr.write("scan error: %r\n" % (exc,))
        first = False
        save_state(state)
        now = time.time()
        if now - last_status >= 10:
            last_status = now
            write_status(started, bytes_total, writer, state)
        if now - last_cleanup >= 3600:
            last_cleanup = now
            cleanup_old()
        if args.once or (args.duration and (now - started) >= args.duration):
            break
        time.sleep(args.interval)

    parser.close()
    save_state(state)


if __name__ == "__main__":
    main()
