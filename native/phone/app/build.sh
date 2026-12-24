#!/bin/bash
# Builds the phone app -> native/bin/scanner-app.apk. First run fetches a JDK and the Android build tools into ~/.local/share/scanner-build (~700 MB).
set -euo pipefail
cd "$(dirname "$0")"; B=$HOME/.local/share/scanner-build; BT=$B/sdk/bt/android-14; J=$B/sdk/plat/android-34/android.jar; mkdir -p "$B" ../../bin; T=$(mktemp -d); trap 'rm -r "$T"' EXIT
[ -x "$B/jdk/bin/javac" ] || { mkdir -p "$B/jdk"; curl -sSfL "https://api.adoptium.net/v3/binary/latest/17/ga/linux/x64/jdk/hotspot/normal/eclipse" | tar xz -C "$B/jdk" --strip-components=1; }
[ -x "$BT/aapt2" ] || { curl -sSfL -o "$T/bt.zip" https://dl.google.com/android/repository/build-tools_r34-linux.zip; unzip -qo "$T/bt.zip" -d "$B/sdk/bt"; }
[ -f "$J" ] || { curl -sSfL -o "$T/pl.zip" https://dl.google.com/android/repository/platform-34-ext7_r03.zip; unzip -qo "$T/pl.zip" '*/android.jar' -d "$B/sdk/plat"; }
export JAVA_HOME=$B/jdk PATH=$B/jdk/bin:$PATH
# the scanner program (runs without root as the app's child) + its pages
[ -f ../../bin/scanner-aarch64 ] || ../../build.sh arm >/dev/null; mkdir -p "$T/assets/www" "$T/lib/arm64-v8a"; cp ../../www/* ../../../scansim/live_static/{viewer.html,three.module.min.js,OrbitControls.js} "$T/assets/www/"; cp ../../bin/scanner-aarch64 "$T/lib/arm64-v8a/libscanner.so"
"$BT/aapt2" compile --dir res -o "$T/res.zip"; "$BT/aapt2" link -I "$J" --manifest AndroidManifest.xml -A "$T/assets" -o "$T/a.apk" "$T/res.zip"
javac -nowarn -source 11 -target 11 -Xlint:-options -classpath "$J" -d "$T/c" $(find src -name '*.java'); "$BT/d8" --release --min-api 29 --lib "$J" --output "$T" $(find "$T/c" -name '*.class')
(cd "$T"; "$B/jdk/bin/jar" uf a.apk classes.dex lib/arm64-v8a/libscanner.so); "$BT/zipalign" -f 4 "$T/a.apk" "$T/b.apk"
K=$B/app.keystore; [ -f "$K" ] || keytool -genkeypair -keystore "$K" -storepass scanner3d -alias app -keyalg RSA -keysize 2048 -validity 20000 -dname CN=scanner3d >/dev/null 2>&1      # keep this file: updates must be signed with the same key
"$BT/apksigner" sign --ks "$K" --ks-pass pass:scanner3d --out ../../bin/scanner-app.apk "$T/b.apk"; rm -f ../../bin/scanner-app.apk.idsig; echo native/bin/scanner-app.apk
