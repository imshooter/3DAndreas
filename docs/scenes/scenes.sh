#!/bin/bash
# Draws scenes of scenes.json into OUT, all of them or those named: scenes.sh [scene...].
# DB=<world.db> is the map and OUT=<folder> where the pictures go; the cut of the map each scene
# stands on is kept in OUT/maps. A scene's map is [x, y, radius] round a place, {"at": [x, y, radius],
# "names": true} for the faces by the name of their surface, {"model": id} for the collision of one
# model, or {} for none. PREVIEW=1 renders with few samples. Git Bash.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
db="${DB:?set DB to a world.db}"
out="${OUT:?set OUT to a folder for the pictures}"
mkdir -p "$out/maps"
names=("$@")
[ ${#names[@]} -eq 0 ] && mapfile -t names < <(python -c "import json,sys; print('\n'.join(json.load(open(sys.argv[1]))))" "$(cygpath -w "$here/scenes.json")" | tr -d '\r')
for name in "${names[@]}"; do
    read -r kind a b c < <(python -c "
import json, sys
m = json.load(open(sys.argv[1]))[sys.argv[2]]['map']
if isinstance(m, list):
    print('place', *m)
elif 'model' in m:
    print('model', m['model'], 0, 0)
elif 'at' in m:
    print('names', *m['at'])
else:
    print('none', 0, 0, 0)
" "$(cygpath -w "$here/scenes.json")" "$name" | tr -d '\r')
    map="$out/maps/${kind}_${a}_${b}_${c}.obj"
    if [ ! -f "$map" ]; then
        case "$kind" in
            place) python -I "$(cygpath -w "$here/worlddb.py")" "$(cygpath -w "$db")" "$a" "$b" "$c" "$(cygpath -w "$map")" ;;
            names) python -I "$(cygpath -w "$here/worlddb.py")" "$(cygpath -w "$db")" "$a" "$b" "$c" "$(cygpath -w "$map")" 0 names ;;
            model) python -I "$(cygpath -w "$here/worlddb.py")" "$(cygpath -w "$db")" --model "$a" "$(cygpath -w "$map")" ;;
            none) echo "# no map" > "$map" ;;
        esac
    fi
    echo "== $name"
    A3D_DB="$(cygpath -w "$db")" bash "$here/render.sh" "$name" "$map" "$out"
done
