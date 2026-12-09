#!/usr/bin/env bash
# Build only: this script never invokes adb or installs/starts an application.
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
OUTPUT_DIR=${1:-"$ROOT/dist"}
: "${OCULUS_MOBILE_SDK:?Set OCULUS_MOBILE_SDK to the extracted Mobile SDK 1.50.0}"
: "${ANDROID_NDK_HOME:?Set ANDROID_NDK_HOME to the extracted NDK r21e}"
: "${ANDROID_BUILD_TOOLS:?Set ANDROID_BUILD_TOOLS to Android build-tools 29.0.2}"
: "${ANDROID_PLATFORM_JAR:?Set ANDROID_PLATFORM_JAR to Android API 26 android.jar}"
: "${JAVA_HOME:?Set JAVA_HOME to a JDK 11 installation}"
export PATH="$JAVA_HOME/bin:$PATH"

for required in "$OCULUS_MOBILE_SDK/VrApi/Include/VrApi.h" \
    "$OCULUS_MOBILE_SDK/SampleFramework/Projects/Android/jni/Android.mk" \
    "$ANDROID_NDK_HOME/ndk-build" "$ANDROID_PLATFORM_JAR" \
    "$JAVA_HOME/bin/javac"; do
    [[ -f "$required" ]] || { echo "Missing build dependency: $required" >&2; exit 1; }
done
for tool in aapt dx zipalign apksigner; do
    [[ -x "$ANDROID_BUILD_TOOLS/$tool" ]] || {
        echo "Missing Android build tool: $ANDROID_BUILD_TOOLS/$tool" >&2; exit 1;
    }
done

WORK_DIR=$(mktemp -d "${TMPDIR:-/tmp}/bar-quest-headset-build.XXXXXX")
trap 'rm -rf -- "$WORK_DIR"' EXIT
mkdir -p "$WORK_DIR/sdk/oculus_reader" "$WORK_DIR/apk/classes" "$WORK_DIR/apk/gen" "$OUTPUT_DIR"
# Stage a private SDK copy: source/toolchain inputs remain unchanged.
for path in 1stParty 3rdParty SampleCommon SampleFramework VrApi cflags.mk Application.mk; do
    cp -a -- "$OCULUS_MOBILE_SDK/$path" "$WORK_DIR/sdk/"
done
cp -a -- "$ROOT/app_source" "$WORK_DIR/sdk/oculus_reader/"
APP="$WORK_DIR/sdk/oculus_reader/app_source"
(
    cd "$APP/Projects/Android"
    "$ANDROID_NDK_HOME/ndk-build" "-j${BUILD_JOBS:-6}" \
        APP_ABI=arm64-v8a APP_PLATFORM=android-24 APP_STL=c++_static \
        NDK_DEBUG=1 OVR_DEBUG=1 USE_ASAN=0
)

"$ANDROID_BUILD_TOOLS/aapt" package -f --debug-mode \
    -M "$APP/Projects/Android/AndroidManifest.xml" -S "$APP/res" -A "$APP/assets" \
    -I "$ANDROID_PLATFORM_JAR" --min-sdk-version 24 --target-sdk-version 25 \
    -J "$WORK_DIR/apk/gen" -F "$WORK_DIR/apk/resources.ap_"
"$JAVA_HOME/bin/javac" -source 8 -target 8 -bootclasspath "$ANDROID_PLATFORM_JAR" \
    -d "$WORK_DIR/apk/classes" "$APP/java/com/rail/oculus/teleop/MainActivity.java"
"$ANDROID_BUILD_TOOLS/dx" --dex --output="$WORK_DIR/apk/classes.dex" "$WORK_DIR/apk/classes"
python3 - "$WORK_DIR" <<'PY'
import sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

root = Path(sys.argv[1])
stage = root / "apk"
with ZipFile(stage / "resources.ap_") as resources, ZipFile(
    stage / "unsigned.apk", "w", ZIP_DEFLATED
) as result:
    for item in resources.infolist():
        result.writestr(item, resources.read(item.filename))
    result.write(stage / "classes.dex", "classes.dex")
    libraries = root / "sdk/oculus_reader/app_source/Projects/Android/libs/arm64-v8a"
    for library in sorted(libraries.glob("*.so")):
        result.write(library, "lib/arm64-v8a/" + library.name)
PY
"$ANDROID_BUILD_TOOLS/zipalign" -f 4 "$WORK_DIR/apk/unsigned.apk" "$WORK_DIR/apk/aligned.apk"
"$ANDROID_BUILD_TOOLS/apksigner" sign \
    --ks "$APP/Projects/Android/android.debug.keystore" --ks-key-alias androiddebugkey \
    --ks-pass pass:android --key-pass pass:android \
    --out "$OUTPUT_DIR/teleop-head-debug.apk" "$WORK_DIR/apk/aligned.apk"
"$ANDROID_BUILD_TOOLS/apksigner" verify --verbose "$OUTPUT_DIR/teleop-head-debug.apk"
"$ANDROID_BUILD_TOOLS/zipalign" -c 4 "$OUTPUT_DIR/teleop-head-debug.apk"
sha256sum "$OUTPUT_DIR/teleop-head-debug.apk"
echo "Built: $OUTPUT_DIR/teleop-head-debug.apk"
echo "No headset has been connected, installed, or started by this script."
