#!/bin/bash
# Draws one scene of scenes.json and puts its labels on: render.sh <scene> <map.obj> <out folder>.
# BLENDER=<blender.exe> picks Blender, the one on the PATH by default, and PREVIEW=1 renders with
# few samples to check the frame. Git Bash.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
blender="${BLENDER:-blender}"
out="$(cygpath -w "$3")\\$1.png"
"$blender" -b --factory-startup -P "$(cygpath -w "$here/render.py")" -- "$(cygpath -w "$here/scenes.json")" "$1" "$(cygpath -w "$2")" "$out" ${PREVIEW:+preview} 2>&1 | grep -i "error\|traceback\|^Time:" || true
python "$(cygpath -w "$here/label.py")" "$out"
echo "$out"
