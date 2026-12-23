#!/bin/bash
# Builds the static scanner for the phone / a 64-bit Pi (arm) or this PC (x86):   ./build.sh arm|x86 [program]   -> native/bin/
# First run fetches the compiler (zig, via pip) and libjpeg-turbo into ~/.local/share/scanner-build (~400 MB).
set -euo pipefail
cd "$(dirname "$0")"; B=$HOME/.local/share/scanner-build; JV=3.1.0; mkdir -p "$B" bin
[ -x "$B/zig/ziglang/zig" ] || ../.venv/bin/python -m pip install -q --no-deps --target "$B/zig" ziglang
[ -x "$B/cm/bin/cmake" ] || ../.venv/bin/python -m pip install -q --target "$B/cm" cmake ninja
[ -d "$B/libjpeg-turbo-$JV" ] || curl -sSfL "https://github.com/libjpeg-turbo/libjpeg-turbo/releases/download/$JV/libjpeg-turbo-$JV.tar.gz" | tar xz -C "$B"
export ZIG_GLOBAL_CACHE_DIR=$B/cache ZIG_LOCAL_CACHE_DIR=$B/cache
case ${1:-arm} in arm) A=aarch64; CPU=-mcpu=cortex_a76; SIMD=1;; x86) A=x86_64; CPU=; SIMD=0;; *) echo "arm or x86"; exit 2;; esac
if [ ! -f "$B/jpeg-$A/libjpeg.a" ]; then
  mkdir -p "$B/jpeg-$A"; for t in "cc cc -target $A-linux-musl" "ar ar" "ranlib ranlib"; do set -- $t; n=$1; shift; printf '#!/bin/sh\nexec "%s" %s "$@"\n' "$B/zig/ziglang/zig" "$*" > "$B/jpeg-$A/z$n"; chmod +x "$B/jpeg-$A/z$n"; done
  (cd "$B/jpeg-$A"; PYTHONPATH=$B/cm "$B/cm/bin/cmake" -G Ninja -DCMAKE_MAKE_PROGRAM="$B/cm/bin/ninja" -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=$A -DCMAKE_C_COMPILER="$PWD/zcc" -DCMAKE_AR="$PWD/zar" -DCMAKE_RANLIB="$PWD/zranlib" \
     -DCMAKE_BUILD_TYPE=Release -DENABLE_SHARED=0 -DWITH_TURBOJPEG=0 -DWITH_SIMD=$SIMD "../libjpeg-turbo-$JV" > log && PYTHONPATH=$B/cm "$B/cm/bin/ninja" jpeg-static >> log)
fi
P=${PROG:-scanner}
"$B/zig/ziglang/zig" c++ -target $A-linux-musl $CPU -static -s -std=c++20 -O3 -I"$B/libjpeg-turbo-$JV/src" -I"$B/jpeg-$A" "$P.cpp" "$B/jpeg-$A/libjpeg.a" -o "bin/$P-$A"
echo "native/bin/$P-$A"
