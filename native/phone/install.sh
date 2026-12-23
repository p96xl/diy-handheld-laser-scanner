#!/bin/bash
# The program + its app ("3D Scanner" in the app drawer), PC -> phone over adb (wireless debugging on, phone rooted):   native/phone/install.sh [demo RAW_DIR]
set -euo pipefail
cd "$(dirname "$0")/.."; ADB=$(command -v adb || echo "$HOME/.local/share/android-tools/platform-tools/adb")
D=$($ADB devices | awk -F'\t' '/\tdevice$/{print $1; exit}'); [ -n "$D" ] || { D=$($ADB mdns services | awk '/_adb-tls-connect/{print $3; exit}'); $ADB connect "$D"; }; A=("$ADB" -s "$D")
[ -f bin/scanner-aarch64 ] || ./build.sh arm; T=$(mktemp -d); trap 'rm -r "$T"' EXIT; mkdir "$T/www"
cp bin/scanner-aarch64 "$T/scanner"; cp phone/start.sh "$T/"; cp www/controls.js www/library.html ../scansim/live_static/{viewer.html,three.module.min.js,OrbitControls.js} "$T/www/"
../.venv/bin/python -c "
import sys; sys.argv=['x']; sys.path[:0]=['.']; import features; features.write_calib(sys.path and __import__('pathlib').Path('$T/calib.txt'))"
[ "${1:-}" = demo ] && cp -r "$2" "$T/demo"
"${A[@]}" shell 'mkdir -p /data/local/tmp/scanner_new'; "${A[@]}" push "$T/." /data/local/tmp/scanner_new/ | tail -1
"${A[@]}" shell "su -c 'mkdir -p /data/local/scanner && cp -r /data/local/tmp/scanner_new/. /data/local/scanner/ && chmod 755 /data/local/scanner /data/local/scanner/scanner && rm -r /data/local/tmp/scanner_new && ls -l /data/local/scanner'"
[ -f bin/scanner-app.apk ] || phone/app/build.sh; "${A[@]}" install -r bin/scanner-app.apk
