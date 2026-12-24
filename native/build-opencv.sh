#!/bin/bash
# OpenCV for the in-app calibration (board detection + stereo calibration), static, only what's needed:
#   native/build-opencv.sh aarch64-linux-musl|x86_64-linux-musl|x86_64-windows-gnu   -> ~/.local/share/scanner-build/opencv-<triple>/
# build.sh runs this the first time; it takes a few minutes per target.
set -euo pipefail
T=$1; B=$HOME/.local/share/scanner-build; V=4.10.0; O=$B/opencv-$T; mkdir -p "$O/build"
[ -d "$B/opencv-$V" ] || curl -sSfL "https://github.com/opencv/opencv/archive/refs/tags/$V.tar.gz" | tar xz -C "$B"
export ZIG_GLOBAL_CACHE_DIR=$B/cache ZIG_LOCAL_CACHE_DIR=$B/cache
for t in "cc cc" "cxx c++" "ar ar" "ranlib ranlib"; do set -- $t; printf '#!/bin/sh\nexec "%s" %s -target %s "$@"\n' "$B/zig/ziglang/zig" "$2" "$T" > "$O/z$1"; chmod +x "$O/z$1"; done
printf '#!/bin/sh\nexec "%s" ar "$@"\n' "$B/zig/ziglang/zig" > "$O/zar"; printf '#!/bin/sh\nexec "%s" ranlib "$@"\n' "$B/zig/ziglang/zig" > "$O/zranlib"
case $T in *linux*) SYS=Linux;; *windows*) SYS=Windows;; *macos*) SYS=Darwin;; esac; case $T in aarch64*) P=aarch64;; *) P=x86_64;; esac
cd "$O/build"; PYTHONPATH=$B/cm "$B/cm/bin/cmake" -G Ninja -DCMAKE_MAKE_PROGRAM="$B/cm/bin/ninja" -DCMAKE_SYSTEM_NAME=$SYS -DCMAKE_SYSTEM_PROCESSOR=$P \
  -DCMAKE_C_COMPILER="$O/zcc" -DCMAKE_CXX_COMPILER="$O/zcxx" -DCMAKE_AR="$O/zar" -DCMAKE_RANLIB="$O/zranlib" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$O/inst" \
  -DBUILD_SHARED_LIBS=OFF -DBUILD_LIST=core,imgproc,calib3d,features2d,flann,objdetect -DBUILD_opencv_apps=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCS=OFF \
  -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_python_bindings_generator=OFF -DBUILD_opencv_java_bindings_generator=OFF -DBUILD_opencv_js_bindings_generator=OFF -DBUILD_opencv_objc_bindings_generator=OFF \
  -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_OPENCLAMDFFT=OFF -DWITH_OPENCLAMDBLAS=OFF -DWITH_VA=OFF -DWITH_VA_INTEL=OFF -DWITH_EIGEN=OFF -DWITH_LAPACK=OFF -DWITH_PROTOBUF=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF \
  -DWITH_V4L=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_JPEG=OFF -DWITH_PNG=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF -DWITH_OPENEXR=OFF -DWITH_IMGCODEC_HDR=OFF -DWITH_ADE=OFF \
  -DWITH_TBB=OFF -DWITH_OPENMP=OFF -DWITH_PTHREADS_PF=ON -DWITH_ZLIB=OFF -DBUILD_ZLIB=OFF -DOPENCV_GENERATE_PKGCONFIG=OFF -DCV_TRACE=OFF -DOPENCV_ENABLE_NONFREE=OFF -DWITH_CAROTENE=OFF -DWITH_KLEIDICV=OFF \
  "$B/opencv-$V" > "$O/cmake.log" 2>&1 || { tail -30 "$O/cmake.log"; exit 1; }
PYTHONPATH=$B/cm "$B/cm/bin/ninja" -j${JOBS:-8} install > "$O/build.log" 2>&1 || { grep -E "error" "$O/build.log" | head -20; exit 1; }
echo "$O/inst"
