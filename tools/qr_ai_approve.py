#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
人工审批 AI 申请（v3.2）。只能由人在车端以 root 在终端里运行，AI 账号无权调用。

  python3 /opt/agv-qr-guard/tools/qr_ai_approve.py              # 列出待审批
  python3 /opt/agv-qr-guard/tools/qr_ai_approve.py <审批号>      # 查看并批准
"""

import os
import shlex
import sys
import time

import qr_ai_gate as gate

AI_USER = "agv-ai"


def approve(req_id, ask=input):
    req = gate.load_request(req_id)
    if req.get("status") != "pending" or not gate.is_live(req):
        raise gate.Denied("申请已批准过或已过期")
    print("申请命令: %s" % " ".join(map(shlex.quote, req["argv"])))
    for path, sha in req["hashes"].items():
        print("输入文件: %s (sha256 %s...)" % (path, sha[:16]))
    print("批准前请到现场确认：车已停稳、周围无人、急停按钮随时可按。")
    if ask("确认执行请再输入一次审批号: ").strip() != req_id:
        print("未批准")
        return 1
    if gate.file_hashes(req["hashes"]) != req["hashes"]:
        raise gate.Denied("输入文件在申请后被改动")
    req.update(status="approved", approved_at=time.time())
    gate.audit("approve", id=req_id, argv=req["argv"], by=os.environ.get("SUDO_USER") or "root")
    gate.save_request(req)
    print("已批准，%d 分钟内可用一次。" % (gate.APPROVED_TTL // 60))
    return 0


def main():
    try:
        if os.geteuid() != 0 or not sys.stdin.isatty() or os.environ.get("SUDO_USER") == AI_USER:
            raise gate.Denied("只能由人工以 root 在终端中运行")
        os.umask(0o077)
        if len(sys.argv) == 2:
            return approve(sys.argv[1])
        for req in gate.live_requests():
            print("%s  %-8s %s" % (req["id"], req["status"], " ".join(map(shlex.quote, req["argv"]))))
        return 0
    except (gate.Denied, OSError, ValueError, KeyError, TypeError) as exc:
        print("❌ %s" % exc)
        return 2


if __name__ == "__main__":
    sys.exit(main())
