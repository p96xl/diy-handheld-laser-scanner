#!/bin/bash
# Ready-to-run folder for another computer:   native/package.sh win|mac   -> native/bin/scanner-<system>.zip
# Contains the program, the scan pages, this rig's calibration (config/calib/stereo_latest.yaml) and start scripts.
# Windows and macOS support is WORK IN PROGRESS: see the README's "Windows and Mac" section.
set -euo pipefail
cd "$(dirname "$0")"
case ${1:-} in win) T=win; BIN=bin/scanner-x86_64.exe; EXE=scanner.exe;; mac) T=mac; BIN=bin/scanner-aarch64-macos; EXE=scanner;; *) echo "win or mac"; exit 2;; esac
./build.sh $T >/dev/null
D=$(mktemp -d); trap 'rm -r "$D"' EXIT; P=$D/scanner-$T; mkdir -p "$P/www" "$P/scans"
cp "$BIN" "$P/$EXE"; cp www/* ../scansim/live_static/{viewer.html,three.module.min.js,OrbitControls.js} "$P/www/"
../.venv/bin/python -c "import sys, pathlib; sys.path[:0]=['.']; import features; features.write_calib(pathlib.Path('$P/calib.txt'))"
if [ $T = win ]; then
  printf '@echo off\r\ncd /d "%%~dp0"\r\necho Hardware check: cameras, Nano, trigger (5 seconds)...\r\nscanner.exe --probe\r\npause\r\n' > "$P/1-check-hardware.bat"
  printf '@echo off\r\ncd /d "%%~dp0"\r\nstart "" http://localhost:8765\r\nscanner.exe --calib calib.txt --www www --scans scans %%*\r\npause\r\n' > "$P/2-start-scanner.bat"
  printf 'Windows test build (work in progress)\r\n\r\n1. Plug in the rig (both cameras + the Nano).\r\n2. Double-click 1-check-hardware.bat. It ends with a VERDICT line. Please send the whole text.\r\n3. If it says OK: double-click 2-start-scanner.bat. A browser opens the scan page.\r\n   Scans are saved in the scans folder. Close the black window (or Ctrl+C in it) to quit.\r\n\r\nIf Windows asks about network access: "private networks" is enough, or cancel (the page is only for this PC).\r\n' > "$P/READ ME.txt"
else
  printf '#!/bin/sh\ncd "$(dirname "$0")"\n./scanner --probe\n' > "$P/check-hardware.command"
  printf '#!/bin/sh\ncd "$(dirname "$0")"\nopen http://localhost:8765\n./scanner --calib calib.txt --www www --scans scans "$@"\n' > "$P/start-scanner.command"
  chmod +x "$P"/*.command "$P/scanner"
  printf 'macOS test build (work in progress): the Nano works, the cameras are not supported yet.\ncheck-hardware.command shows what is found. First run: right-click > Open (the program is not signed).\n' > "$P/READ ME.txt"
fi
rm -f "bin/scanner-$T.zip"; python3 -c "import shutil; shutil.make_archive('$PWD/bin/scanner-$T', 'zip', '$D', 'scanner-$T')"
echo "native/bin/scanner-$T.zip"
