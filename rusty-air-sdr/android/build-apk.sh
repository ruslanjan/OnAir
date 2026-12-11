#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Builds the Android app of RustyAirSDR: rusty-air-sdr/android/build/rustyairsdr-<version>.apk
#
#   rusty-air-sdr/android/build-apk.sh
#
# The app is a native library and one small Java class (android/java: the activity with the file
# picker), so the script needs no Gradle: it compiles the Rust library for each ABI with the NDK's
# clang, compiles the Java class with javac and d8, links the manifest and the resources with
# aapt2, adds the libraries and the code, and aligns and signs the file. See rusty-air-sdr/docs/ANDROID.md.
#
# Needs: the Android SDK (ANDROID_HOME) with one "platforms/android-NN" and one "build-tools/NN",
# the NDK (ANDROID_NDK_HOME, or the newest under $ANDROID_HOME/ndk), Rust with the targets of the
# ABIs (rustup target add aarch64-linux-android), a JDK 11 or later (javac, keytool) and zip.
#
# Environment:
#   ABIS            the ABIs, separated by spaces (default "arm64-v8a"; also armeabi-v7a, x86_64)
#   PROFILE         the Cargo profile (default "release"; CI uses "ci", which has no LTO)
#   LITE=1          the small build: only the "lite" mode groups (docs/BUILD_FEATURES.md)
#   VERSION_NAME    the version (default: the version of the workspace); a leading "v" is removed
#   VERSION_CODE    the version number of Android (default: made from VERSION_NAME)
#   ANDROID_KEYSTORE, ANDROID_KEYSTORE_PASSWORD, ANDROID_KEY_ALIAS, ANDROID_KEY_PASSWORD
#                   the signing key. Without ANDROID_KEYSTORE the script makes a debug key in
#                   android/build/ and signs with it: such an APK installs, but an APK with
#                   another key cannot update it.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
RS="$(cd "$HERE/.." && pwd)"
OUT="$HERE/build"
MIN_SDK=26        # Android 8.0: adaptive icons, AAudio
TARGET_SDK=34     # Android 14; 35 draws under the system bars, which the app does not do yet
ABIS="${ABIS:-arm64-v8a}"
PROFILE="${PROFILE:-release}"
FEATURES=(); [ "${LITE:-0}" = 1 ] && FEATURES=(--no-default-features --features lite)

die() { echo "build-apk: $*" >&2; exit 1; }

SDK="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-}}"
[ -n "$SDK" ] && [ -d "$SDK" ] || die "set ANDROID_HOME to the Android SDK"
NDK="${ANDROID_NDK_HOME:-${ANDROID_NDK_LATEST_HOME:-${ANDROID_NDK:-}}}"
if [ -z "$NDK" ] && [ -d "$SDK/ndk" ]; then NDK="$(ls -d "$SDK"/ndk/* | sort -V | tail -1)"; fi
[ -n "$NDK" ] && [ -d "$NDK" ] || die "set ANDROID_NDK_HOME to the Android NDK"
BT="$(ls -d "$SDK"/build-tools/* 2>/dev/null | sort -V | tail -1)"
[ -n "$BT" ] || die "no build-tools in $SDK (sdkmanager \"build-tools;35.0.0\")"
JAR="$(ls -d "$SDK"/platforms/android-* 2>/dev/null | sort -V | tail -1)/android.jar"
[ -f "$JAR" ] || die "no platform in $SDK (sdkmanager \"platforms;android-35\")"

case "$(uname -s)" in
    Linux)  HOST=linux-x86_64;  EXT="" ;;
    Darwin) HOST=darwin-x86_64; EXT="" ;;
    *)      HOST=windows-x86_64; EXT=".cmd" ;;
esac
TC="$NDK/toolchains/llvm/prebuilt/$HOST/bin"
[ -d "$TC" ] || die "no NDK toolchain in $TC"

# the version: the workspace's, or the tag of a release
if [ -z "${VERSION_NAME:-}" ]; then
    VERSION_NAME="$(sed -n '/^\[workspace.package\]/,/^\[/s/^version *= *"\(.*\)"/\1/p' "$RS/Cargo.toml" | head -1)"
fi
VERSION_NAME="${VERSION_NAME#v}"
if [ -z "${VERSION_CODE:-}" ]; then
    # 1.2.3 -> 1020300; Android only installs an update with a larger number
    IFS=. read -r MA MI PA _ <<<"${VERSION_NAME%%[-+]*}.0.0"
    VERSION_CODE=$(( 10#${MA:-0} * 1000000 + 10#${MI:-0} * 10000 + 10#${PA:-0} * 100 ))
    [ "$VERSION_CODE" -gt 0 ] || VERSION_CODE=1
fi
echo "RustyAirSDR $VERSION_NAME (version code $VERSION_CODE), ABIs: $ABIS, profile: $PROFILE"
echo "SDK $SDK, build-tools $(basename "$BT"), NDK $(basename "$NDK")"

rm -rf "$OUT/apk" "$OUT/res.zip" "$OUT/classes"
mkdir -p "$OUT/apk"

# ---- the native library, for each ABI
for ABI in $ABIS; do
    case "$ABI" in
        arm64-v8a)   TRIPLE=aarch64-linux-android;    CLANG=aarch64-linux-android ;;
        armeabi-v7a) TRIPLE=armv7-linux-androideabi;  CLANG=armv7a-linux-androideabi ;;
        x86_64)      TRIPLE=x86_64-linux-android;     CLANG=x86_64-linux-android ;;
        *) die "unknown ABI $ABI" ;;
    esac
    CC="$TC/${CLANG}${MIN_SDK}-clang$EXT"
    [ -e "$CC" ] || die "no compiler $CC"
    LOW="${TRIPLE//-/_}"
    UP="$(echo "$LOW" | tr '[:lower:]' '[:upper:]')"
    export "CC_$LOW=$CC" "CXX_$LOW=$TC/${CLANG}${MIN_SDK}-clang++$EXT" "AR_$LOW=$TC/llvm-ar"
    export "CARGO_TARGET_${UP}_LINKER=$CC"
    # 16 KB pages: Android 15 phones need libraries that are aligned for them
    export "CARGO_TARGET_${UP}_RUSTFLAGS=-C link-arg=-Wl,-z,max-page-size=16384"
    (cd "$RS" && cargo build --locked --profile "$PROFILE" -p rusty-air-sdr-android --target "$TRIPLE" "${FEATURES[@]}")
    DIR="$PROFILE"; [ "$PROFILE" = dev ] && DIR=debug
    SO="$RS/target/$TRIPLE/$DIR/librustyairsdr_android.so"
    [ -f "$SO" ] || die "the build made no $SO"
    mkdir -p "$OUT/apk/lib/$ABI"
    "$TC/llvm-strip" --strip-unneeded -o "$OUT/apk/lib/$ABI/librustyairsdr_android.so" "$SO"
    # the entry point that NativeActivity calls must be in the library
    # (grep reads all of the list: "grep -q" stops early, and "pipefail" then reports the broken pipe of llvm-nm)
    "$TC/llvm-nm" -D --defined-only "$OUT/apk/lib/$ABI/librustyairsdr_android.so" | grep ANativeActivity_onCreate >/dev/null \
        || die "librustyairsdr_android.so ($ABI) has no ANativeActivity_onCreate"
    ls -l "$OUT/apk/lib/$ABI/librustyairsdr_android.so"
done

# ---- the manifest and the resources
"$BT/aapt2" compile --dir "$HERE/res" -o "$OUT/res.zip"
"$BT/aapt2" link -o "$OUT/unaligned.apk" --manifest "$HERE/AndroidManifest.xml" -I "$JAR" \
    --min-sdk-version "$MIN_SDK" --target-sdk-version "$TARGET_SDK" \
    --version-code "$VERSION_CODE" --version-name "$VERSION_NAME" "$OUT/res.zip"

# ---- the Java class (the activity): javac, then d8 makes classes.dex
rm -rf "$OUT/classes" "$OUT/apk/classes.dex"
mkdir -p "$OUT/classes"
find "$HERE/java" -name '*.java' >"$OUT/java-sources.txt"
javac -source 11 -target 11 -Xlint:-options -classpath "$JAR" -d "$OUT/classes" @"$OUT/java-sources.txt"
find "$OUT/classes" -name '*.class' >"$OUT/java-classes.txt"
"$BT/d8" --release --min-api "$MIN_SDK" --lib "$JAR" --output "$OUT/apk" @"$OUT/java-classes.txt"
[ -f "$OUT/apk/classes.dex" ] || die "d8 made no classes.dex"
(cd "$OUT/apk" && zip -q -r -9 "$OUT/unaligned.apk" lib classes.dex)

# ---- align and sign
APK="$OUT/rustyairsdr-$VERSION_NAME.apk"
"$BT/zipalign" -f 4 "$OUT/unaligned.apk" "$OUT/aligned.apk"
if [ -n "${ANDROID_KEYSTORE:-}" ]; then
    [ -f "$ANDROID_KEYSTORE" ] || die "no keystore $ANDROID_KEYSTORE"
    KS="$ANDROID_KEYSTORE"
    export KS_PASS="${ANDROID_KEYSTORE_PASSWORD:?set ANDROID_KEYSTORE_PASSWORD}"
    export KEY_PASS="${ANDROID_KEY_PASSWORD:-$KS_PASS}"
    ALIAS="${ANDROID_KEY_ALIAS:-rustyairsdr}"
else
    KS="$OUT/debug.keystore"; export KS_PASS=android KEY_PASS=android; ALIAS=androiddebugkey
    if [ ! -f "$KS" ]; then
        keytool -genkeypair -keystore "$KS" -storepass "$KS_PASS" -keypass "$KEY_PASS" -alias "$ALIAS" \
            -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=RustyAirSDR debug, O=RustyAirSDR" >/dev/null
    fi
    echo "note: signed with a debug key ($KS); set ANDROID_KEYSTORE for a release key"
fi
"$BT/apksigner" sign --ks "$KS" --ks-key-alias "$ALIAS" --ks-pass env:KS_PASS --key-pass env:KEY_PASS --out "$APK" "$OUT/aligned.apk"
"$BT/apksigner" verify "$APK"
rm -f "$OUT/unaligned.apk" "$OUT/aligned.apk" "$APK.idsig"
ls -l "$APK"
