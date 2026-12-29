#!/usr/bin/env bash
# Launch the scene or verify a full take from a standalone checkout.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
mode="${1:---open}"
case "$mode" in
  --open|--check|--film|--setup) ;;
  *) echo "Usage: bash examples/ros2/depz_yard/run.sh [--open|--check|--film|--setup]" >&2; exit 2 ;;
esac
python3 -c 'import sys; sys.exit("Python 3.10+ required" if sys.version_info < (3, 10) else 0)'
python3 -B "$here/detour.py"
if [[ -z "${KE_ARENA:-}" ]]; then
    KE_ARENA="$(python3 -B "$here/fetch_controller.py")"
fi
export KE_ARENA
test -f "$KE_ARENA/judge.py" || { echo "Check KE_ARENA" >&2; exit 1; }
if [[ -z "${KE_EDITOR_BIN:-}" ]]; then
    for dep in box3d kinetica-physics libvterm; do
        if [[ ! -e "extern/$dep/.git" ]]; then
            git submodule update --init --depth 1 -- "extern/$dep"
        fi
        pinned="$(git ls-tree HEAD "extern/$dep" | cut -f1 | cut -d' ' -f3)"
        if [[ "$(git -C "extern/$dep" rev-parse HEAD)" != "$pinned" ]]; then
            echo "extern/$dep differs from the pinned commit. Use a clean checkout or set KE_EDITOR_BIN." >&2
            exit 1
        fi
    done
    build="${KE_BUILD_DIR:-$PWD/build/depz-terminal}"
    cmake -S . -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DKE_TESTS=OFF \
        -DCMAKE_PREFIX_PATH="${CMAKE_PREFIX_PATH:-$HOME/Qt/6.7.3/gcc_64}"
    cmake --build "$build" --target kinetica kinetica_c --parallel "${KE_BUILD_JOBS:-3}"
    KE_EDITOR_BIN="$build/kinetica"
fi
test -x "$KE_EDITOR_BIN" || { echo "Missing Kinetica executable: $KE_EDITOR_BIN" >&2; exit 1; }
export KE_EDITOR_BIN KE_PLUGINS="$PWD/examples/plugins" PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 KE_PHYSICS_THREADS=1 KP_THREADS=1
case "$mode" in
  --setup) echo "$KE_EDITOR_BIN" ;;
  --open) exec "$KE_EDITOR_BIN" --scene "$PWD/examples/scenes/DEPZ-Detour.kscene" ;;
  --check) exec python3 -B -u "$here/check.py" --detour ;;
  --film)
    command -v ffmpeg >/dev/null
    python3 -c 'import numpy, scipy'
    python3 -B -u "$here/check.py" --detour --film --fps 30
    python3 -B "$here/present.py" --detour
    if [[ -n "${KE_VOICE_MODEL:-}" ]]; then
        python3 -B "$here/narrate.py" --detour "$KE_VOICE_MODEL"
    fi
    ;;
esac
