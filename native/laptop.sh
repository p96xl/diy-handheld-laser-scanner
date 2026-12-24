#!/bin/bash
# Laptop mode: the same scanner program as on the phone, on a Linux laptop/PC with the rig plugged into its USB.
#   native/laptop.sh                      live: cameras + Nano on this computer's USB   -> open http://localhost:8765
#   native/laptop.sh demo RAW_DIR         play back a recorded scan (no hardware needed)
#   native/laptop.sh [scanner options]    e.g. --lan (page reachable from a phone/tablet on the same Wi-Fi), --port 8800
# Scans go to runs/scans/. Uses config/calib/stereo_latest.yaml (run tools/stereocal.py first).
# Permissions: your user must be in the "video" group (cameras) and "dialout" (the Nano): sudo usermod -aG video,dialout $USER
set -euo pipefail
cd "$(dirname "$0")"
case $(uname -m) in x86_64) A=x86_64; T=x86;; aarch64|arm64) A=aarch64; T=arm;; *) echo "unsupported CPU $(uname -m)"; exit 1;; esac
[ -x bin/scanner-$A ] && [ bin/scanner-$A -nt scanner.cpp ] && [ bin/scanner-$A -nt track.hpp ] || ./build.sh $T
W=../runs/laptop; mkdir -p "$W/www" ../runs/scans
cp www/* ../scansim/live_static/{viewer.html,three.module.min.js,OrbitControls.js} "$W/www/"
# calibration: the in-app one (Calibrate page) is kept; a newer PC one (tools/stereocal.py) replaces it
if [ -f ../config/calib/stereo_latest.yaml ] && [ ! "$W/calib.txt" -nt ../config/calib/stereo_latest.yaml ]; then ../.venv/bin/python -c "import sys; sys.path[:0]=['.']; import features, pathlib; features.write_calib(pathlib.Path('$W/calib.txt'))"; fi
[ -f "$W/calib.txt" ] || echo "not calibrated yet: open http://localhost:8765/calibrate.html once it's running"
R=(); [ "${1:-}" = demo ] && { R=(--replay "$2" --pace 50); shift 2; }
echo "open http://localhost:8765 in a browser (Ctrl+C here to quit; a running scan is saved first)"
exec bin/scanner-$A --calib "$W/calib.txt" --www "$W/www" --scans ../runs/scans "${R[@]}" "$@"
