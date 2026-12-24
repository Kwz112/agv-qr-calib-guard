# AGV QR Calib Guard

**English** | [简体中文](./README.md)

[![Python 3.8+](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](#quick-start-no-hardware-required)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-stdlib%20only-brightgreen.svg)](#key-capabilities)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

> **A zero-dependency, safety-guarded Python toolkit for AI-assisted QR-code navigation calibration, Markov reliability gating, sticker-damage diagnostics, and autonomous geofenced recovery on industrial AGVs / AMRs.**

Designed so both field robotics engineers and AI coding agents (Claude Code, Gemini, Codex, etc.) can iteratively calibrate floor QR maps and run high-speed validation loops (`1.5–3.0 m/s`) **without ever risking unsafe motion, coordinate corruption, or unchecked multi-schedule launches**.

---

## Problems Solved

1. **Camera Mount-Angle Bias vs. Crooked Floor Stickers**: Bidirectional adjacent-difference `L1-IRLS` solver separates global corridor/mount bias from individual crooked QR stickers and refuses to bake hardware misalignment (`≥ 0.4°`) into the map.
2. **Quantifying High-Speed Reliability**: Replaces ad-hoc "it ran a few laps" checks with a **Markov consecutive-miss failure model** (point estimate + 95% Wilson upper bound) aware of tag pitch and `MaxMarkerDistance`, plus automatic detour splitting, stale-echo filtering, border-clipped ROI separation, and sudden single-tag sticker damage cliff detection.
3. **Safe Autonomous Recovery on Localization Loss**: Polar-coordinate reverse-first approach + FOV-matched `65 mm` corridor-biased expanding box sweep + open-loop slanted sweep fallback, protected by a `15 Hz` deadman heartbeat, dynamic map geofencing, and turtle speed limits (`≤ 0.04–0.08 m/s`).
4. **Hard Safety Gate for AI Agents**: Dual-mode policy engine (**Strict Production Mode** with SHA-256-bound human one-time approval vs. **R&D Closed-Lab Mode** with full JSONL auditing), hard locks banning X/Y edits and consecutive same-sign angle stacking (anti-whip), and snapshot-based task pause/resume.

---

## Architecture

```mermaid
flowchart LR
    A["Vehicle Telemetry & Logs<br/>qr_collector.py + qr_status.py"] --> B["Read-Only Analysis<br/>qr_calibrate.py<br/>(angles / lateral / speed-gate / audit)"]
    B --> C{"Hard Safety Audit<br/>Anti-whip / Baseline SHA / No XY Edits"}
    C -->|Pass| D["Map & Speed Push<br/>qr_speed_map.py + qr_map_push.py"]
    C -->|Block| E["Hardware / Sticker Action<br/>(Mount Bias / Damaged Tag Cliff)"]
    D --> F["Safe Restart & Task Ctrl<br/>qr_safe_restart.py + qr_task_ctrl.py"]
    G["24/7 Watchdog<br/>qr_alert_watch.py"] -->|Lost / Out-of-Bounds| H["Geofenced Turtle Recovery<br/>qr_safe_recover.py<br/>(15Hz Deadman + 65mm Sweep)"]
    I["AI Low-Privilege Gate<br/>qr_ai_gate.py + qr_ai_approve.py"] -.->|Whitelist / Approval / Audit| B
    I -.-> D
    I -.-> F
    I -.-> H
```

---

## Key Capabilities

- **`tools/qr_calibrate.py`**: Read-only `angles` (L1-IRLS de-biased solver), `lateral` (true-sign tag-frame to world transform), `audit` (zeroed `RefRad` / jagged-Y / anti-whip checks), and `speed-gate` (Markov reliability gate + sticker cliff detector).
- **`tools/qr_map_push.py` & `tools/qr_speed_map.py`**: Baseline SHA-256 pinned angle edits, selective tag reset to baseline, segmented corridor speed maps, and one-click rollback.
- **`tools/qr_safe_recover.py`**: Geofenced turtle-speed recovery with built-in 2D differential-drive kinematic simulator (`--simulate`).
- **`tools/qr_alert_watch.py` & `tools/qr_collector.py`**: Unified sample collector (`dev_med`, `bx/by`, high-speed single-block capture) and 24/7 watchdog with lock-free read-only CLI (`--status`, `--tail N`).
- **`tools/qr_safe_restart.py` & `tools/qr_task_ctrl.py`**: Preflight-gated controller restart (verified real `speed_measured == 0`, empty order, on-tag `< 3s`) and snapshot-aware schedule pause/resume.
- **`tools/qr_camera.py`**: Bounded camera parameter exploration (`gain`, `brightness`, `exposure_time`, `strobe_shift`) with live decode verification and automatic rollback on degradation.
- **`tools/qr_ai_gate.py` & `tools/qr_ai_approve.py`**: Forced-command SSH gateway with strict argument whitelisting and human approval workflow.

---

## Quick Start (No Hardware Required)

Zero external packages needed — Python `3.8+` stdlib only:

```bash
# 1. Run all 177 unit & property-based invariant tests
python3 -m unittest discover -s tests -p "test_*.py"

# 2. Run the built-in 2D differential-drive recovery simulator (5 scenarios)
python3 tools/qr_safe_recover.py --simulate

# 3. Run the end-to-end offline calibration & speed-gate demo on the synthetic map
python3 examples/run_offline_demo.py
```

---

## Adapting to Your AGV

All endpoints and paths are configurable via environment variables (`AGV_STATUS_URL`, `AGV_FLEET_BASE_URL`, `AGV_CAMERA_RUNTIME_URL`, `AGV_MQTT_HOST`, `AGV_VEHICLE_LOG`, `AGV_BARCODE_LOG`, `AGV_DATA_DIR`, `AGV_TOOLS_DIR`). See [tools/agv_common.py](./tools/agv_common.py) and [AGENTS.md](./AGENTS.md) for deployment instructions.

## Safety Notice

Automatic recovery and map pushing control physical industrial vehicles. Always use **Strict Production Mode** in live facilities, verify your geofence and watchdog (`--test-watchdog`) in person, and restrict `--rd-closed` strictly to empty, fenced R&D test bays.

## License

[MIT License](./LICENSE)
