# Synthetic Demo Map (`demo_track_54.jtd`)

This directory contains a **100% synthetic warehouse test-track map** (`54` QR nodes, `124` directed edges) generated solely for offline testing, simulation, and demonstration.

## Topology Overview

- **Lower return aisle (`10..1`)**: `800 mm` pitch at `y = 0`, `x = 0..7200`
- **Main high-speed corridor (`11..20` & `37..54`)**: `800 mm` pitch at `y = 800`, `x = -14400..7200`
- **90° corner junction (`20 <-> 21`)**: vertical transition into the charging spur
- **Wide-pitch charging spur (`21..30`)**: `1100 mm` pitch at `y = 1600`, `x = 7200..17100`
- **North dock bays (`31..36`)**: side bays off tags `29` and `30`

## Baseline Integrity

All guardrail tools pin the baseline map by SHA-256 (`maps/SHA256SUMS.txt`). Replace `maps/demo_track_54.jtd` and update `speed_test.baseline_sha256` in your policy file when adapting this toolkit to your own floor map.
