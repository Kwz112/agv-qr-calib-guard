# AI Agent Operating Manual (`agv-qr-calib-guard`)

> Read this manual together with your session `STATE.md`. Never run ad-hoc shell scripts on the vehicle — all actions go strictly through the 9 controlled tool entry points below.

## 1. Dual-Mode Policy Architecture

- **Strict Production Mode** (`install.sh --replace-policy --replace-profile`, default):
  - All state-changing commands (map push, restart, camera apply, recovery) require human one-time approval (`qr_ai_approve.py <req_id>`) bound to command arguments + input file SHA-256.
  - Stage-locked speed ramp (`S1 -> S2 -> S3 -> S4`), max 3 tags per push, task control disabled.
- **R&D Closed-Lab Mode** (`install.sh --rd-closed`, empty fenced test bay only):
  - Whitelisted commands auto-execute with full JSONL audit logging (`audit.jsonl`).
  - Enables segmented speed maps, selective tag reset (`--reset-tag`), snapshot-based single-task pause/resume, and dual-tier `speed-gate` verdicts (R&D Exploration vs. Production Acceptance).

## 2. Five Non-Negotiable Physical & Safety Rules

1. **Never modify map X/Y coordinates**: Only QR angles (`RefRad`), corridor speeds (`Speed`), and bounded camera parameters may be tuned.
2. **Anti-whip hard lock**: Never stack `>= 1.0°` same-sign angle changes across 3+ adjacent straight-corridor tags, and keep any 3-tag rolling sum `|ΣΔθ| <= 2.5°`.
3. **Never raw-restart the controller**: Always use `qr_safe_restart.py` (verifies real `speed_measured == 0`, empty active order, recent barcode `< 3s`, and healthy localization process).
4. **Never confuse hardware bias or damaged stickers with map angle errors**:
   - Corridor common bias `>= 0.4°` -> inspect camera mount angle first;
   - Single-tag sudden miss cliff (`⚠️ 疑似单码地面贴纸突发污损`) -> inspect/replace the physical sticker first.
5. **Respect wide-pitch corridors**: On `1100 mm` spacing with `MaxMarkerDistance = 2500 mm`, only 1 missed tag is survivable (`k_fatal = 2`); keep wide-pitch corridors conservative (`0.5–1.5 m/s`).

## 3. Controlled Entry Points (`/opt/agv-qr-guard/tools/`)

| # | Purpose | Command |
| --- | --- | --- |
| 1 | Live truth status / restart preflight | `qr_status.py [--check-restart] [--json]` |
| 2 | Snapshot-safe schedule pause / start | `qr_task_ctrl.py status \| pause --wait-idle \| start [--task <ID>]` |
| 3 | Preflight-gated controller restart | `qr_safe_restart.py [--dry-run \| --resume]` |
| 4 | Read-only angles / lateral / audit / speed-gate | `qr_calibrate.py angles \| lateral \| audit \| speed-gate ...` |
| 5 | Hard-locked map edit / reset / rollback | `qr_map_push.py --src ... --baseline ... --out ... [--set-tag ...] [--reset-tag ...]` |
| 6 | Segmented corridor speed-map generator | `qr_speed_map.py --baseline ... --src ... --speed 2.5 --segment 30-21=1.0 --out ...` |
| 7 | Bounded camera runtime tuning | `qr_camera.py show \| baseline \| set ... --apply \| restore --apply` |
| 8 | Geofenced turtle-speed recovery | `qr_safe_recover.py --dry-run \| --simulate \| --enable-rd-auto-recover` |
| 9 | Read-only watchdog alert inspection | `qr_alert_watch.py --status --tail 30` |

## 4. Deployment Example (Linux / systemd)

```bash
# 1. Copy tools/ to a staging directory on the vehicle (replace 192.0.2.10 with your AGV IP)
ssh root@192.0.2.10 "install -d -m 700 /root/agv_qr_guard_stage"
scp tools/*.py tools/*.service tools/*.json tools/install.sh root@192.0.2.10:/root/agv_qr_guard_stage/

# 2. Deploy in R&D closed-lab mode (or omit --rd-closed for strict production mode)
ssh root@192.0.2.10 "bash /root/agv_qr_guard_stage/install.sh --rd-closed"

# 3. Verify health & read-only alert view
ssh root@192.0.2.10 "python3 /opt/agv-qr-guard/tools/qr_status.py --check-restart"
ssh root@192.0.2.10 "python3 /opt/agv-qr-guard/tools/qr_alert_watch.py --status --tail 20"
```
