#!/usr/bin/python3 -I
# -*- coding: utf-8 -*-
"""
AI 低权限入口（v3.3）。AI 只能用专用账号经 SSH 强制命令进入这里，拿不到 root shell。

  - 只认下面白名单里的工具和参数，其余一律拒绝；
  - 只读与预览命令直接执行；重启、换图、写相机、脱困必须先由人工审批；
  - 审批按“完整命令 + 输入文件 SHA-256”绑定，10 分钟内有效，只能用一次。
  - v3.3：qr_map_push.py 的 --dry-run 与真实推送必须显式带 --out（--rollback、
    --rollback-to-baseline、--audit-only 除外），杜绝默认写出到 /var/lib/agv-qr-guard/work 之外；
    qr_safe_recover.py 不再接受 --rollback-map-id，AI 不得在脱困时顺带全局换图。

AI 侧用法（agv-ai 为专用账号，配置见《AI低权限账号配置.md》）：
  ssh agv-ai@车端 "qr_status.py"                      # 直接执行
  ssh agv-ai@车端 "qr_safe_restart.py"                # 返回审批号，不执行
  ssh agv-ai@车端 "run <审批号>"                       # 人工批准后执行
人工侧：root 登录车端后运行 python3 /opt/agv-qr-guard/tools/qr_ai_approve.py <审批号>
"""

import hashlib
import json
import os
import re
import secrets
import shlex
import subprocess
import sys
import time

TOOLS_DIR = "/opt/agv-qr-guard/tools"
SAMPLES_DIR = "/var/lib/agv-qr-guard/samples"
WORK_DIR = "/var/lib/agv-qr-guard/work"            # AI 生成的地图只能写到这里
APPROVAL_DIR = "/var/lib/agv-qr-guard/approvals"
POLICY_FILE = os.path.join(TOOLS_DIR, "map_push_policy.json")
READ_DIRS = (SAMPLES_DIR, "/root/maps", WORK_DIR)
READ_SUFFIXES = (".jtd", ".jsonl", ".log", ".txt")
PENDING_TTL = 1800
APPROVED_TTL = 600
MAX_PENDING = 20
ID_RE = re.compile(r"[0-9a-f]{8}")
NUMBER = r"-?\d{1,6}(\.\d{1,6})?"


class Denied(Exception):
    pass


def _pattern(regex):
    def check(value):
        if not re.fullmatch(regex, value, re.ASCII):
            raise Denied("参数值不合法: %s" % value)
        return value
    return check


def _read_path(value):
    real = os.path.realpath(value)
    if (not os.path.isabs(value) or not real.endswith(READ_SUFFIXES) or not os.path.isfile(real)
            or not any(os.path.commonpath([real, os.path.realpath(d)]) == os.path.realpath(d)
                       for d in READ_DIRS if os.path.splitdrive(real)[0] == os.path.splitdrive(os.path.realpath(d))[0])):
        raise Denied("只能读取 %s 下已有的地图、样本或日志: %s" % ("、".join(READ_DIRS), value))
    return real


def _out_path(value):
    folder, name = os.path.split(value)
    if folder != WORK_DIR or not re.fullmatch(r"\w[\w.-]{0,80}\.jtd", name):
        raise Denied("输出只能是 %s/文件名.jtd: %s" % (WORK_DIR, value))
    if os.path.lexists(value):
        raise Denied("输出文件已存在，请换个文件名（已生成的地图不允许覆盖，防止审批后被换内容）: %s" % value)
    return value


NUM = _pattern(NUMBER)
TIME = _pattern(r"(\d{4}-\d{2}-\d{2}T)?\d{2}:\d{2}(:\d{2})?")
TAG = _pattern(r"\d{1,5}=" + NUMBER)
TAG_ID = _pattern(r"\d{1,5}")
TAGS = _pattern(r"\d{1,5}(,\d{1,5}){1,200}")
NAME = _pattern(r"\w[\w.-]{0,60}")
TASK_ID = _pattern(r"[0-9A-Za-z_-]{1,64}")
SEG_SPEC = _pattern(r"\d{1,5}-\d{1,5}=" + NUMBER)

# 允许重复传参的标志
REPEATABLE_FLAGS = frozenset(("--set-tag", "--reset-tag", "--segment", "--task"))

# 工具 -> {子命令: {参数: 校验函数；None 表示开关}}。没列出的参数（如 --profile、--device-id、--force）一律拒绝。
RULES = {
    "qr_status.py": {"": {"--check-restart": None, "--json": None}},
    "qr_alert_watch.py": {"": {"--status": None, "--tail": TAG_ID}},
    "qr_safe_restart.py": {"": {"--dry-run": None, "--resume": None, "--no-resume": None}},
    "qr_task_ctrl.py": {
        "status": {},
        "pause": {"--wait-idle": None, "--task": TASK_ID},
        "start": {"--task": TASK_ID, "--all": None},
    },
    "qr_calibrate.py": {
        "angles": {"--samples": _read_path, "--jtd": _read_path, "--since": TIME, "--until": TIME,
                   "--max-tags": NUM, "--route": TAGS, "--baseline": _read_path},
        "lateral": {"--samples": _read_path, "--jtd": _read_path, "--since": TIME, "--until": TIME},
        "audit": {"--jtd": _read_path, "--baseline": _read_path},
        "speed-gate": {"--samples": _read_path, "--speed": NUM, "--route": TAGS, "--since": TIME, "--until": TIME,
                       "--qr-journal": _read_path, "--journal-minutes": NUM,
                       "--quick": None, "--segment": NAME, "--all-segments": None},
    },
    "qr_map_push.py": {"": {"--src": _read_path, "--baseline": _read_path, "--out": _out_path,
                            "--set-tag": TAG, "--reset-tag": TAG_ID,
                            "--name": NAME, "--dry-run": None, "--audit-only": None,
                            "--rollback": None, "--rollback-to-baseline": None}},
    "qr_speed_map.py": {"": {"--baseline": _read_path, "--src": _read_path, "--speed": NUM,
                             "--segment": SEG_SPEC, "--out": _out_path}},
    "qr_camera.py": {
        "show": {}, "baseline": {}, "restore": {"--apply": None},
        "set": {"--gain": NUM, "--brightness": NUM, "--strobe-shift": NUM, "--exposure": NUM, "--apply": None},
    },
    "qr_safe_recover.py": {"": {"--dry-run": None, "--enable-rd-auto-recover": None,
                                "--allow-safe-restart": None}},
}

# qr_map_push.py 这些模式不写输出地图；其余（--dry-run 与真实推送）都必须显式指定 --out。
MAP_PUSH_NO_OUT = frozenset(("--rollback", "--rollback-to-baseline", "--audit-only"))


def rd_auto_approve_enabled(policy_path=None):
    """仅当 root 维护的 map_push_policy.json 明确开启 rd_closed_mode.enabled 且 auto_approve_ai_gate=true 时免人工审批。"""
    path = POLICY_FILE if policy_path is None else policy_path
    try:
        with open(path, "r", encoding="utf-8-sig") as f:
            raw = json.load(f)
        rd = raw.get("rd_closed_mode") if isinstance(raw, dict) else None
        return isinstance(rd, dict) and rd.get("enabled") is True and rd.get("auto_approve_ai_gate") is True
    except (OSError, ValueError, TypeError):
        return False


def needs_approval(tool, sub, flags):
    """只有明确知道是只读/预览的组合才免审批；v3.4 研发封闭场模式经策略显式开启后对白名单命令免审批并记审计。"""
    if tool in ("qr_status.py", "qr_calibrate.py", "qr_speed_map.py"):
        return False
    if tool == "qr_alert_watch.py":
        if not (flags & {"--status", "--tail"}):
            raise Denied("qr_alert_watch.py 经 AI 入口仅允许只读参数 --status / --tail")
        return False
    if tool == "qr_task_ctrl.py" and sub == "status":
        return False
    if rd_auto_approve_enabled():
        return False
    if tool == "qr_camera.py":
        return not (sub == "show" or (sub in ("set", "restore") and "--apply" not in flags))
    if tool == "qr_safe_recover.py":
        return "--enable-rd-auto-recover" in flags or "--dry-run" not in flags
    if tool == "qr_map_push.py":
        preview = "--dry-run" in flags or "--audit-only" in flags
        return not preview or "--rollback" in flags or "--rollback-to-baseline" in flags
    return "--dry-run" not in flags


def parse_command(text):
    """返回 (argv, 是否需审批, 输入文件列表)。argv 中的路径已解析为真实路径。"""
    if len(text) > 4096 or any(ord(c) < 32 for c in text):
        raise Denied("命令过长或含控制字符")
    try:
        words = shlex.split(text)
    except ValueError as exc:
        raise Denied("命令引号不完整") from exc
    if words[:1] == ["python3"]:
        words = words[1:]
    if not words:
        raise Denied("空命令")
    tool = words[0][len(TOOLS_DIR) + 1:] if words[0].startswith(TOOLS_DIR + "/") else words[0]
    if tool not in RULES:
        raise Denied("不在白名单内: %s" % words[0])
    rest, subs, sub = words[1:], RULES[tool], ""
    argv = [tool]
    if "" not in subs:
        if not rest or rest[0] not in subs:
            raise Denied("%s 只允许子命令: %s" % (tool, " / ".join(subs)))
        sub = rest.pop(0)
        argv.append(sub)
    flags, inputs = set(), []
    while rest:
        flag = rest.pop(0)
        allow_repeat = flag in REPEATABLE_FLAGS and not (tool == "qr_calibrate.py" and flag == "--segment")
        if flag not in subs[sub] or (flag in flags and not allow_repeat):
            raise Denied("参数不允许或重复: %s" % flag)
        flags.add(flag)
        argv.append(flag)
        check = subs[sub][flag]
        if check is not None:
            if not rest:
                raise Denied("%s 缺少参数值" % flag)
            value = check(rest.pop(0))
            argv.append(value)
            if check is _read_path:
                inputs.append(value)
    if tool == "qr_map_push.py" and not (flags & MAP_PUSH_NO_OUT) and "--out" not in flags:
        raise Denied("qr_map_push.py 的 --dry-run 与真实推送必须显式带 --out（输出只能是 %s/文件名.jtd）；"
                     "--rollback、--rollback-to-baseline、--audit-only 除外" % WORK_DIR)
    return argv, needs_approval(tool, sub, flags), inputs


def file_hashes(paths):
    result = {}
    for path in paths:
        with open(path, "rb") as f:
            result[path] = hashlib.sha256(f.read()).hexdigest()
    return result


def request_path(req_id):
    if not ID_RE.fullmatch(req_id):
        raise Denied("审批号格式错误")
    return os.path.join(APPROVAL_DIR, req_id + ".json")


def load_request(req_id):
    try:
        with open(request_path(req_id), encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        raise Denied("审批号不存在、已使用或已过期") from None


def save_request(req):
    path = request_path(req["id"])
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(req, f, ensure_ascii=False)
    os.replace(tmp, path)


def audit(event, **fields):
    """审计写不进去就不执行。"""
    record = dict(ts=time.strftime("%Y-%m-%d %H:%M:%S"), event=event, **fields)
    with open(os.path.join(APPROVAL_DIR, "audit.jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps(record, ensure_ascii=False) + "\n")


def is_live(req, now=None):
    now = time.time() if now is None else now
    if req.get("status") == "approved":
        return 0 <= now - req["approved_at"] <= APPROVED_TTL
    return req.get("status") == "pending" and 0 <= now - req["requested_at"] <= PENDING_TTL


def live_requests():
    """列出有效申请，顺带清掉过期的。"""
    live = []
    for name in sorted(os.listdir(APPROVAL_DIR)):
        if re.fullmatch(r"[0-9a-f]{8}\.json", name):
            req = load_request(name[:8])
            if is_live(req):
                live.append(req)
            else:
                os.remove(request_path(name[:8]))
    return live


def submit(argv, inputs):
    if len(live_requests()) >= MAX_PENDING:
        raise Denied("待审批申请过多，请先处理")
    req = {"id": secrets.token_hex(4), "argv": argv, "hashes": file_hashes(inputs),
           "requested_at": time.time(), "status": "pending"}
    save_request(req)
    audit("request", id=req["id"], argv=argv)
    print("⏸ 此操作需要人工审批，尚未执行。审批号: %s" % req["id"])
    print("请用户在车端以 root 运行: python3 %s/qr_ai_approve.py %s" % (TOOLS_DIR, req["id"]))
    print("批准后 %d 分钟内发送: run %s" % (APPROVED_TTL // 60, req["id"]))
    return 3


def run_approved(req_id):
    req = load_request(req_id)
    if req.get("status") != "approved":
        raise Denied("尚未获得人工批准")
    if not is_live(req):
        raise Denied("批准已过期，请重新申请")
    if file_hashes(req["hashes"]) != req["hashes"]:
        raise Denied("输入文件在申请后被改动，请重新申请")
    argv, _, _ = parse_command(shlex.join(req["argv"]))  # 执行前按当前规则再校验一遍
    audit("run", id=req_id, argv=argv)
    try:
        os.rename(request_path(req_id), request_path(req_id) + ".used")  # 先作废再执行，并发时只有一个成功
    except OSError:
        raise Denied("审批号已被使用") from None
    return execute(argv)


def execute(argv):
    cmd = ["/usr/bin/python3", os.path.join(TOOLS_DIR, argv[0])] + argv[1:]
    env = {"PATH": "/usr/sbin:/usr/bin:/sbin:/bin", "LANG": "C.UTF-8", "PYTHONUTF8": "1", "PYTHONUNBUFFERED": "1"}
    sys.stdout.flush()
    return subprocess.run(cmd, cwd="/", env=env, stdin=subprocess.DEVNULL).returncode


def show_alerts():
    for name, count in (("alert_state.json", 200), ("alerts.log", 20)):
        path = os.path.join(SAMPLES_DIR, name)
        print("=== %s ===" % name)
        if os.path.isfile(path):
            with open(path, encoding="utf-8", errors="replace") as f:
                print("".join(f.readlines()[-count:]).rstrip())
    return 0


def handle(text):
    words = text.split()
    if words == ["alerts"]:
        return show_alerts()
    if len(words) == 2 and words[0] == "run":
        return run_approved(words[1])
    argv, approval, inputs = parse_command(text)
    if approval:
        return submit(argv, inputs)
    audit("rd_auto" if rd_auto_approve_enabled() else "read", argv=argv)
    return execute(argv)


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    try:
        if os.geteuid() != 0:
            raise Denied("须经 sudo 强制命令进入")
        if len(sys.argv) != 2:
            raise Denied("用法: \"<白名单命令>\" / \"alerts\" / \"run <审批号>\"")
        os.umask(0o077)
        os.makedirs(APPROVAL_DIR, mode=0o700, exist_ok=True)
        os.makedirs(WORK_DIR, mode=0o755, exist_ok=True)
        return handle(os.fsencode(sys.argv[1]).decode("utf-8"))
    except (Denied, OSError, ValueError, KeyError, TypeError) as exc:
        print("❌ 已拒绝: %s" % exc)
        return 2


if __name__ == "__main__":
    sys.exit(main())
