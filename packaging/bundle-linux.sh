#!/usr/bin/env bash
# Kinetica for Linux in one folder - the program, the windowless kinetica-core, Qt's libraries and plugins (linuxdeploy and its Qt plugin), the
# examples, the sensor models' tables, the console's Python package, the editor's own plugins, the agents' client and the licences - packed as kinetica-linux.tar.gz (tar
# keeps the right to run the program; a zip would lose it). Run from the repository's root after a Release build:
#   packaging/bundle-linux.sh <build dir> <qmake of the Qt the build used>
# A game instead (GAME=<scene.kscene>, NAME=<its name>, PLUGINS="<plugin folder>..."): the program, that scene and its files/ beside it
# (build-game.sh packs them), only those plugins, the sensor tables and the plugins' Python package, and a launcher named NAME (else
# after the scene) that plays it full screen (--game) - packed as <name>-linux.tar.gz.
# A program built on an older Ubuntu runs on newer ones, not the other way round (glibc): CI builds it on 22.04.
set -euo pipefail
build=$(realpath "${1:-build}")
qmake=${2:-qmake}
tools="$build/deploy-tools" out="$build/kinetica-linux"
mkdir -p "$tools"
fetch() { [ -x "$tools/$1" ] || { curl -fsSL -o "$tools/$1" "$2"; chmod +x "$tools/$1"; }; }
fetch linuxdeploy-x86_64.AppImage https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage
fetch linuxdeploy-plugin-qt-x86_64.AppImage https://github.com/linuxdeploy/linuxdeploy-plugin-qt/releases/download/continuous/linuxdeploy-plugin-qt-x86_64.AppImage
export APPIMAGE_EXTRACT_AND_RUN=1 QMAKE="$qmake" PATH="$tools:$PATH" # no FUSE needed
# Wayland beside X11 (a new desktop, WSLg), and the cursor library Qt's X11 plugin opens by name since 6.5 - linuxdeploy
# does not see it: a clean system without libxcb-cursor0 would start nothing.
export EXTRA_PLATFORM_PLUGINS="libqwayland-egl.so;libqwayland-generic.so"
cursor=$(ldconfig -p | grep -o "/[^ ]*libxcb-cursor.so.0$" | head -1)
rm -rf "$out"
linuxdeploy-x86_64.AppImage --appdir "$out" --executable "$build/kinetica" --executable "$build/kinetica-core" --desktop-file packaging/kinetica.desktop \
  --icon-file resources/icons/kinetica-256.png --icon-filename kinetica --plugin qt ${cursor:+--library "$cursor"}
# OpenGL on Wayland: the plugin of the EGL buffers - the qt plugin of linuxdeploy leaves it out, and without it no GL context
# opens (WSLg, a GNOME or KDE session on Wayland): the window stays black.
cp -r "$(dirname "$qmake")/../plugins/wayland-graphics-integration-client" "$out/usr/plugins/"
if [ -n "${GAME:-}" ]; then
    name=${NAME:-$(basename "$GAME" .kscene)} scene=$(basename "$GAME")
    game="$build/$name"
    mkdir -p "$out/usr/bin/plugins" && cp -r clients data "$out/usr/bin/" && cp "$GAME" "$out/usr/bin/"
    [ -d "$(dirname "$GAME")/files" ] && cp -r "$(dirname "$GAME")/files" "$out/usr/bin/"
    for d in ${PLUGINS:-}; do cp -r "$d" "$out/usr/bin/plugins/"; done
    find "$out/usr/bin/plugins" -name __pycache__ -prune -exec rm -rf {} +
    printf '#!/bin/sh\nhere="$(dirname "$(readlink -f "$0")")"\nexec "$here/usr/bin/kinetica" --game "$here/usr/bin/%s" "$@"\n' "$scene" > "$out/$name"
    chmod +x "$out/$name" && cp LICENSE THIRD_PARTY_NOTICES.md "$out/" && cp extern/box3d/LICENSE "$out/LICENSE-box3d.txt"
    rm -rf "$game" && mv "$out" "$game" && tar -czf "$game-linux.tar.gz" -C "$build" "$name"
    echo "$game-linux.tar.gz"; exit 0
fi
cp "$build/libkinetica_c.so" "$out/usr/bin/"
cp -r examples clients data "$out/usr/bin/" # the program looks next to itself for them
for p in plugins/*/plugin.py; do # the plugins that ship with the editor (plugins/urdf): its host scans the folder next to it
    mkdir -p "$out/usr/bin/plugins" && cp -r "$(dirname "$p")" "$out/usr/bin/plugins/"
done
mkdir -p "$out/usr/bin/tools" && cp tools/ke_editor.py tools/ke_editor_mcp.py "$out/usr/bin/tools/"
mkdir -p "$out/usr/bin/docs" && cp -r docs/agent-guide.md docs/agent "$out/usr/bin/docs/" # what the MCP server gives a model
cp LICENSE THIRD_PARTY_NOTICES.md README.md "$out/" && cp extern/box3d/LICENSE "$out/LICENSE-box3d.txt"
printf '#!/bin/sh\nexec "$(dirname "$(readlink -f "$0")")/usr/bin/kinetica" "$@"\n' > "$out/kinetica"
chmod +x "$out/kinetica"
tar -czf "$build/kinetica-linux.tar.gz" -C "$build" kinetica-linux
echo "$build/kinetica-linux.tar.gz"
