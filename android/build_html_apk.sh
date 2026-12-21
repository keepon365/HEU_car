#!/bin/bash
# 构建 HEU_car 手机端 WebView 壳 APK（不依赖 Gradle）
# 用法: bash android/build_html_apk.sh
# 可选环境变量:
#   OUT=/path/to/out.apk   输出路径（默认 仓库根目录/HEU_car_arm_web.apk）
#   VCODE=1 VNAME=1.0      覆盖版本号（默认读取 AndroidManifest.xml）
set -e

SDK="${ANDROID_SDK:-/c/Users/zwm/AppData/Local/Android/Sdk}"
BT="$SDK/build-tools/35.0.0"
AJAR="$SDK/platforms/android-35/android.jar"
# d8（build-tools 35）不支持高版本 JDK 的 class 文件（如 JDK 25 = major 69），默认固定用 JDK 17
JDK="${HEU_JDK:-/c/Program Files/Java/jdk-17}/bin"

APP="$(cd "$(dirname "$0")/html_apk" && pwd)"
ANDROID_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$ANDROID_DIR/.." && pwd)"
B="$APP/build"
OUT="${OUT:-$ROOT/HEU_car_arm_web.apk}"
KS="$ANDROID_DIR/zyar.keystore"

# 手机端与电脑端共用同一份控制台页面，打包前从唯一来源同步
cp "$ROOT/pc-tools/track-tester/track.html" "$APP/assets/track.html"

VCODE="${VCODE:-$(grep -o 'android:versionCode="[0-9]*"' "$APP/AndroidManifest.xml" | grep -o '[0-9][0-9]*')}"
VNAME="${VNAME:-$(grep -o 'android:versionName="[^"]*"' "$APP/AndroidManifest.xml" | sed 's/.*="\(.*\)"/\1/')}"
VCODE="${VCODE:-1}"
VNAME="${VNAME:-1.0}"

rm -rf "$B"
mkdir -p "$B/classes" "$B/dex" "$B/gen"

echo "[1/5] 编译资源 (aapt2 compile)"
"$BT/aapt2.exe" compile --dir "$APP/res" -o "$B/res.zip"

echo "[2/5] 链接资源与清单 (aapt2 link)  versionCode=$VCODE  versionName=$VNAME"
# aapt2 不会覆盖清单里写死的版本号，这里用临时清单显式替换，避免打出的包版本号不对
MANIFEST_TMP="$B/AndroidManifest.xml"
python - "$APP/AndroidManifest.xml" "$MANIFEST_TMP" "$VCODE" "$VNAME" <<'PY'
import re, sys
src, dst, code, name = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
with open(src, encoding="utf-8") as f:
    t = f.read()
t = re.sub(r'android:versionCode\s*=\s*"\d+"', 'android:versionCode="%s"' % code, t, count=1)
t = re.sub(r'android:versionName\s*=\s*"[^"]*"', 'android:versionName="%s"' % name, t, count=1)
with open(dst, "w", encoding="utf-8", newline="\n") as f:
    f.write(t)
PY

"$BT/aapt2.exe" link \
  -o "$B/base.apk" \
  -I "$AJAR" \
  --manifest "$MANIFEST_TMP" \
  -R "$B/res.zip" \
  -A "$APP/assets" \
  --java "$B/gen" \
  --min-sdk-version 23 \
  --target-sdk-version 35 \
  --version-code "$VCODE" \
  --version-name "$VNAME" \
  --auto-add-overlay

echo "[3/5] 编译 Java (javac)"
find "$APP/src" -name "*.java" | while read -r f; do cygpath -w "$f"; done > "$B/sources.txt"
set +e
"$JDK/javac.exe" -J-Duser.language=en -J-Duser.country=US -encoding UTF-8 \
  -classpath "$AJAR" -d "$B/classes" @"$B/sources.txt" 2>&1 | grep -v "^Note:"
JC=${PIPESTATUS[0]}
set -e
if [ "$JC" -ne 0 ]; then
  echo "构建失败：javac exit $JC"
  exit 1
fi
MISSING=0
while read -r f; do
  cls="$(echo "$f" | sed 's|\\|/|g; s|.*/src/||; s|\.java$|.class|')"
  if [ ! -f "$B/classes/$cls" ]; then echo "缺少 $cls"; MISSING=1; fi
done < "$B/sources.txt"
if [ "$MISSING" -ne 0 ]; then
  echo "构建失败：有源文件未编译成 class"
  exit 1
fi

echo "[4/5] 转 dex (d8) 并打包"
find "$B/classes" -name "*.class" | while read -r f; do cygpath -w "$f"; done > "$B/classes.txt"
"$JDK/java.exe" -cp "$BT/lib/d8.jar" com.android.tools.r8.D8 \
  --lib "$AJAR" --min-api 23 --output "$B/dex" \
  $(cat "$B/classes.txt")

python - "$B/base.apk" "$B/dex/classes.dex" "$B/unsigned.apk" <<'PY'
import sys, zipfile, shutil
base, dex, out = sys.argv[1], sys.argv[2], sys.argv[3]
shutil.copyfile(base, out)
z = zipfile.ZipFile(out, 'a', zipfile.ZIP_DEFLATED)
z.write(dex, 'classes.dex')
z.close()
PY
"$BT/zipalign.exe" -f -p 4 "$B/unsigned.apk" "$B/aligned.apk"

echo "[5/5] 签名 (apksigner)"
if [ ! -f "$KS" ]; then
  echo "缺少签名密钥: $KS"
  exit 1
fi
mkdir -p "$(dirname "$OUT")"
"$BT/apksigner.bat" sign \
  --ks "$KS" --ks-key-alias zyar \
  --ks-pass pass:zyar1234 --key-pass pass:zyar1234 \
  --v1-signing-enabled true --v2-signing-enabled true --v4-signing-enabled false \
  --out "$OUT" "$B/aligned.apk"

BADGE="$("$BT/aapt2.exe" dump badging "$OUT" 2>/dev/null | head -1)"
echo "$BADGE"
case "$BADGE" in
  *"versionCode='$VCODE'"*"versionName='$VNAME'"*)
    echo "[OK] APK 版本号与构建参数一致" ;;
  *)
    echo "构建失败：APK 清单版本号与 VCODE=$VCODE / VNAME=$VNAME 不一致"
    exit 1 ;;
esac
ls -l "$OUT"
