#!/bin/bash
# The app ("3D Scanner" in the app drawer) + this rig's calibration, PC -> phone over adb (USB or wireless debugging):   native/phone/install.sh
# Works on any phone: the app carries the scanner program and runs it without root. On a rooted phone it also installs the
# rooted copy in /data/local/scanner (kernel camera driver, USB sleep: a bit more efficient), which the app prefers there.
set -euo pipefail
cd "$(dirname "$0")/.."; ADB=$(command -v adb || echo "$HOME/.local/share/android-tools/platform-tools/adb")
D=$($ADB devices | awk -F'\t' '/\tdevice$/{print $1; exit}'); [ -n "$D" ] || { D=$($ADB mdns services | awk '/_adb-tls-connect/{print $3; exit}'); $ADB connect "$D"; }; A=("$ADB" -s "$D")
[ -f bin/scanner-aarch64 ] || ./build.sh arm; T=$(mktemp -d); trap 'rm -r "$T"' EXIT; mkdir "$T/www"
cp bin/scanner-aarch64 "$T/scanner"; cp phone/start.sh "$T/"; cp www/* ../scansim/live_static/{viewer.html,three.module.min.js,OrbitControls.js} "$T/www/"
Y=../config/calib/stereo_latest.yaml; PM=$("${A[@]}" shell 'su -c "stat -c %Y /data/local/scanner/calib.txt" 2>/dev/null || stat -c %Y /sdcard/Android/data/local.scanner3d/files/calib.txt 2>/dev/null' | tr -dc 0-9)
if [ -f $Y ] && [ "${PM:-0}" -lt "$(stat -c %Y $Y)" ]; then ../.venv/bin/python -c "
import sys; sys.argv=['x']; sys.path[:0]=['.']; import features; features.write_calib(sys.path and __import__('pathlib').Path('$T/calib.txt'))"; fi   # a PC calibration, if there is one (else: Calibrate in the app)
[ "${1:-}" = demo ] && cp -r "$2" "$T/demo"
phone/app/build.sh >/dev/null; "${A[@]}" install -r bin/scanner-app.apk                                     # always rebuilt: it carries the program
F=/sdcard/Android/data/local.scanner3d/files; [ -f "$T/calib.txt" ] && "${A[@]}" shell "mkdir -p $F" && "${A[@]}" push "$T/calib.txt" "$F/calib.txt" | tail -1   # PC calibration for the no-root mode
if [ "$("${A[@]}" shell 'su -c "echo rooted"' 2>/dev/null | tr -d '\r')" = rooted ]; then
  "${A[@]}" shell 'mkdir -p /data/local/tmp/scanner_new'; "${A[@]}" push "$T/." /data/local/tmp/scanner_new/ | tail -1
  "${A[@]}" shell "su -c 'mkdir -p /data/local/scanner && cp -r /data/local/tmp/scanner_new/. /data/local/scanner/ && chmod 755 /data/local/scanner /data/local/scanner/scanner && rm -r /data/local/tmp/scanner_new && ls -l /data/local/scanner'"
else echo "no root on this phone: the app runs the scanner without root"; fi
