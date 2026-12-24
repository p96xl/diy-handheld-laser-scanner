#!/bin/bash
# Builds the scanner:   ./build.sh arm|x86|win|mac   -> native/bin/      (PROG=replay ./build.sh ... for the other programs)
#   arm: phone / 64-bit Pi (static)   x86: Linux PC (static)   win: Windows x64 .exe (work in progress)   mac: macOS Apple silicon (work in progress)
# First run fetches the compiler (zig, via pip) and libjpeg-turbo into ~/.local/share/scanner-build (~400 MB).
set -euo pipefail
cd "$(dirname "$0")"; B=$HOME/.local/share/scanner-build; JV=3.1.0; mkdir -p "$B" bin
[ -x "$B/zig/ziglang/zig" ] || ../.venv/bin/python -m pip install -q --no-deps --target "$B/zig" ziglang
[ -x "$B/cm/bin/cmake" ] || ../.venv/bin/python -m pip install -q --target "$B/cm" cmake ninja
[ -d "$B/libjpeg-turbo-$JV" ] || curl -sSfL "https://github.com/libjpeg-turbo/libjpeg-turbo/releases/download/$JV/libjpeg-turbo-$JV.tar.gz" | tar xz -C "$B"
export ZIG_GLOBAL_CACHE_DIR=$B/cache ZIG_LOCAL_CACHE_DIR=$B/cache
case ${1:-arm} in
  arm) A=aarch64; T=aarch64-linux-musl; SYS=Linux; CPU=-mcpu=cortex_a76; SIMD=1; OUT=$A; LINK="-static";;
  x86) A=x86_64; T=x86_64-linux-musl; SYS=Linux; CPU=; SIMD=0; OUT=$A; LINK="-static";;
  win) A=x86_64; T=x86_64-windows-gnu; SYS=Windows; CPU=; SIMD=0; OUT=$A.exe; LINK="-static -lmfplat -lmf -lmfreadwrite -lole32 -luuid -lsetupapi -lcfgmgr32 -lws2_32";;
  mac) A=aarch64; T=aarch64-macos; SYS=Darwin; CPU=; SIMD=0; OUT=$A-macos; LINK="";;
  *) echo "arm, x86, win or mac"; exit 2;;
esac
J=$B/jpeg-$T
if [ ! -f "$J/libjpeg.a" ]; then
  mkdir -p "$J"; for t in "cc cc -target $T" "ar ar" "ranlib ranlib"; do set -- $t; n=$1; shift; printf '#!/bin/sh\nexec "%s" %s "$@"\n' "$B/zig/ziglang/zig" "$*" > "$J/z$n"; chmod +x "$J/z$n"; done
  (cd "$J"; PYTHONPATH=$B/cm "$B/cm/bin/cmake" -G Ninja -DCMAKE_MAKE_PROGRAM="$B/cm/bin/ninja" -DCMAKE_SYSTEM_NAME=$SYS -DCMAKE_SYSTEM_PROCESSOR=$A -DCMAKE_C_COMPILER="$PWD/zcc" -DCMAKE_AR="$PWD/zar" -DCMAKE_RANLIB="$PWD/zranlib" \
     -DCMAKE_INSTALL_PREFIX="$J/inst" -DCMAKE_BUILD_TYPE=Release -DENABLE_SHARED=0 -DWITH_TURBOJPEG=0 -DWITH_SIMD=$SIMD "../libjpeg-turbo-$JV" > log && PYTHONPATH=$B/cm "$B/cm/bin/ninja" jpeg-static >> log)
fi
P=${PROG:-scanner}
CV=""                                                              # OpenCV (calibration in the app): phone + Linux builds of the scanner
if [ "$P" = scanner ] && [ "$SYS" = Linux ]; then O=$B/opencv-$T/inst; [ -f "$O/lib/libopencv_core.a" ] || ./build-opencv.sh $T >/dev/null
  CV="-DHAVE_CALIB -I$O/include/opencv4 $O/lib/libopencv_objdetect.a $O/lib/libopencv_calib3d.a $O/lib/libopencv_features2d.a $O/lib/libopencv_flann.a $O/lib/libopencv_imgproc.a $O/lib/libopencv_core.a $O/lib/opencv4/3rdparty/libzlib.a"; fi
"$B/zig/ziglang/zig" c++ -target $T $CPU -s -std=c++20 -O3 -I"$B/libjpeg-turbo-$JV/src" -I"$J" "$P.cpp" "$J/libjpeg.a" $CV $LINK -o "bin/$P-$OUT"
echo "native/bin/$P-$OUT"
