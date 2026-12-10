#!/usr/bin/env bash
# A scene built into a game a person installs: for Linux a folder with its launcher, packed as <name>-linux.tar.gz
# (bundle-linux.sh, from a build of its own in build-game-linux/), for Android a signed <name>.apk - installed and started
# when a phone is on adb, for Windows a folder with <name>.exe, packed as <name>-windows.zip. Run from anywhere:
#   packaging/build-game.sh linux|android|windows <scene.kscene> [<folder the game goes to, as well>]
# Windows is not compiled here (no compiler for it on Linux): it is the program CI built for Windows («Windows MSVC», the
# artifact kinetica-windows) of the newest green run of the branch (KE_BRANCH, default dev) - the pushed code, not the
# working tree; gh must be logged in. The program plays game.kscene lying next to it.
# The editor's game_build (the hammer over the triangle) runs it in its «Терминал». The scene and every file it names
# (models, textures) are packed first as kpkg packs them (plugins/io_formats/kpkg.py) into build-game/<name>/: game.kscene
# and files/. Android takes Qt's android_arm64_v8a kit beside gcc_64 (QT_DIR, default ~/Qt/6.7.3), an SDK with an NDK
# (ANDROID_SDK_ROOT, default ~/ANDROID/SDK), a JDK 17 (JAVA_HOME, default ~/jdk-17*) and signs with the debug key
# (~/.android/debug.keystore, made when missing).
set -euo pipefail
platform=${1:?linux, android or windows} scene=$(realpath "${2:?the scene file}") name=$(basename "$2" .kscene) into=${3:-}
cd "$(dirname "$0")/.."
qt=${QT_DIR:-$HOME/Qt/6.7.3} stage=build-game/$name
rm -rf "$stage" && mkdir -p "$stage"
python3 - "$scene" "$stage" <<'PY'
import importlib.util, os, sys, zipfile
spec = importlib.util.spec_from_file_location("kpkg", "plugins/io_formats/kpkg.py")
kpkg = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kpkg)
scene, stage = sys.argv[1:]
class Ed:
    def scene_get(self):
        with open(scene, encoding="utf-8") as f:
            return {"text": f.read(), "folder": os.path.dirname(scene)}
class Scene:
    ed = Ed()
packed = os.path.join(stage, "game.kpkg")
answer = kpkg.save(Scene(), packed)
print(answer["note"])
if answer["missing"]:
    sys.exit("the game would come without them")
with zipfile.ZipFile(packed) as z:
    z.extractall(stage)
os.remove(packed)
os.rename(os.path.join(stage, "scene.kscene"), os.path.join(stage, "game.kscene"))
PY
case "$platform" in
linux) # a build of its own, without the vision and inference plugins: a game carries none of OpenCV, TensorRT, OpenVINO
    out=build-game-linux
    cmake -S . -B "$out" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$qt/gcc_64" -DKE_TESTS=OFF -DKE_OPENCV=OFF \
        -DKE_TENSORRT=OFF -DKE_OPENVINO=OFF
    cmake --build "$out" -j --target kinetica kinetica-core
    GAME="$stage/game.kscene" NAME="$name" packaging/bundle-linux.sh "$out" "$qt/gcc_64/bin/qmake"
    made=("$out/$name-linux.tar.gz" "$out/$name")
    ;;
android)
    export JAVA_HOME=${JAVA_HOME:-$(ls -d "$HOME"/jdk-17* | head -1)} && export PATH="$JAVA_HOME/bin:$PATH"
    sdk=${ANDROID_SDK_ROOT:-$HOME/ANDROID/SDK}
    ndk=$(ls -d "$sdk"/ndk/* | sort -V | tail -1) tools=$(ls -d "$sdk"/build-tools/* | sort -V | tail -1) out=build-android
    "$qt/android_arm64_v8a/bin/qt-cmake" -S . -B "$out" -G Ninja -DCMAKE_BUILD_TYPE=Release -DQT_HOST_PATH="$qt/gcc_64" \
        -DANDROID_SDK_ROOT="$sdk" -DANDROID_NDK_ROOT="$ndk" -DQT_ANDROID_ABIS=arm64-v8a -DKE_TESTS=OFF -DKE_OPENCV=OFF \
        -DKE_TENSORRT=OFF -DKE_OPENVINO=OFF -DKE_GAME="$PWD/$stage/game.kscene"
    cmake --build "$out" -j
    rm -f "$out/android-build/kinetica.apk" && cmake --build "$out" --target apk # apart: a parallel build packs a half-copied library
    key=$HOME/.android/debug.keystore
    [ -f "$key" ] || keytool -genkeypair -keystore "$key" -storepass android -keypass android -alias androiddebugkey \
        -keyalg RSA -validity 10000 -dname "CN=Android Debug,O=Android,C=US"
    "$tools/zipalign" -f 4 "$out/android-build/kinetica.apk" "$out/aligned.apk"
    "$tools/apksigner" sign --ks "$key" --ks-pass pass:android --out "$out/$name.apk" "$out/aligned.apk"
    echo "$PWD/$out/$name.apk"
    made=("$out/$name.apk")
    adb=$sdk/platform-tools/adb
    if [ "$("$adb" get-state 2>/dev/null)" = device ]; then
        "$adb" install -r "$out/$name.apk" && "$adb" shell monkey -p org.kinetica.game -c android.intent.category.LAUNCHER 1 >/dev/null
        echo "installed and started on $("$adb" shell getprop ro.product.model)"
    fi
    ;;
windows)
    out=build-game-windows
    read -r run sha < <(gh run list --workflow ci.yml --branch "${KE_BRANCH:-dev}" --status success --limit 1 --json databaseId,headSha --jq '.[0] | "\(.databaseId) \(.headSha[:7])"')
    echo "the Windows program of CI run $run (commit $sha)"
    rm -rf "$out/$name" && mkdir -p "$out" && gh run download "$run" -n kinetica-windows -D "$out/$name"
    cd "$out/$name" # what the editor needs and a game does not: its examples, plugins, agent's tools and docs, kinetica-core
    rm -rf examples docs tools plugins/* kinetica-core.exe && mv kinetica.exe "$name.exe" && cp "../../$stage/game.kscene" .
    [ -d "../../$stage/files" ] && cp -r "../../$stage/files" .
    cd ../.. && rm -f "$out/$name-windows.zip" && (cd "$out" && zip -qr "$name-windows.zip" "$name")
    echo "$PWD/$out/$name-windows.zip"
    made=("$out/$name-windows.zip" "$out/$name")
    ;;
*) echo "linux, android or windows, not $platform" >&2; exit 2 ;;
esac
if [ -n "$into" ]; then # where the person keeps the games (the editor's «Папка собранных игр»)
    mkdir -p "$into" && rm -rf "${made[@]/#*\//$into/}" && cp -r "${made[@]}" "$into/"
    echo "copied to $into"
fi
