$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/html_apk").Path
$sdk = 'C:\Users\zwm\AppData\Local\Android\Sdk'
$bt = Join-Path $sdk 'build-tools\35.0.0'
$androidJar = Join-Path $sdk 'platforms\android-35\android.jar'
$jdk = 'C:\Program Files\Java\jdk-17\bin'
$build = Join-Path $root 'build'
$out = Join-Path (Split-Path $PSScriptRoot -Parent) 'HEU_car_arm_web.apk'
if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force "$build\classes","$build\dex","$build\gen" | Out-Null
& "$bt\aapt2.exe" compile --dir "$root\res" -o "$build\res.zip"
& "$bt\aapt2.exe" link -o "$build\base.apk" -I $androidJar --manifest "$root\AndroidManifest.xml" -R "$build\res.zip" --java "$build\gen" --min-sdk-version 23 --target-sdk-version 35 --version-code 1 --version-name 1.0 --auto-add-overlay
& "$jdk\javac.exe" -encoding UTF-8 -classpath $androidJar -d "$build\classes" (Get-ChildItem -Recurse -Filter *.java "$root\src" | ForEach-Object { $_.FullName })
$classes = Get-ChildItem -Recurse -Filter *.class "$build\classes" | ForEach-Object { $_.FullName }
& "$jdk\java.exe" -cp "$bt\lib\d8.jar" com.android.tools.r8.D8 --lib $androidJar --min-api 23 --output "$build\dex" $classes
Copy-Item "$build\base.apk" "$build\unsigned.apk"
python -c "import sys,zipfile; out,dex,asset=sys.argv[1:]; z=zipfile.ZipFile(out,'a',zipfile.ZIP_DEFLATED); z.write(dex,'classes.dex'); z.write(asset,'assets/track.html'); z.close()" "$build\unsigned.apk" "$build\dex\classes.dex" "$root\assets\track.html"
& "$bt\zipalign.exe" -f -p 4 "$build\unsigned.apk" "$build\aligned.apk"
$ks = Join-Path $PSScriptRoot 'zyar.keystore'
& "$bt\apksigner.bat" sign --ks $ks --ks-key-alias zyar --ks-pass pass:zyar1234 --key-pass pass:zyar1234 --v1-signing-enabled true --v2-signing-enabled true --v4-signing-enabled false --out $out "$build\aligned.apk"
& "$bt\apksigner.bat" verify --print-certs $out
Write-Host "APK: $out"
