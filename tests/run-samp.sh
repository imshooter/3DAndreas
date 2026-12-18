#!/bin/bash
# Builds a test script against the 3DAndreas include and the includes of SA-MP and runs it on an
# isolated copy of a SA-MP 0.3.7 server with the freshly built plugin: SAMP=<folder> WORLD=<folder>
# PAWNCC=<pawncc.exe> run-samp.sh [script] [timeout]. SAMP holds samp-server.exe, samp-npc.exe and
# the includes in include/, WORLD world.db and navmesh.db. PLUGIN=<path> runs another build, and
# FILTERSCRIPTS="<name> ..." builds tests/<name>.pwn as filterscripts the test may load, and
# CONFIG="<lines>" replaces the scriptfiles/3dandreas/config.cfg of the copy. The
# test's bot runs tests/a3didle.pwn. The copy binds 127.0.0.1 on a free port and ends when the
# script stops it or at the timeout. Git Bash.
set -u
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
samp="${SAMP:?set SAMP to the folder of a SA-MP server}"
world="${WORLD:?set WORLD to the folder of world.db and navmesh.db}"
pawncc="${PAWNCC:?set PAWNCC to pawncc.exe}"
name="${1:-samp}"
limit="${2:-120}"
plugin="${PLUGIN:-$root/build/samp/Release/3DAndreas.dll}"
run="$TEMP/a3d-samp-test"

case "$run" in
    */a3d-samp-test) ;;
    *) echo "BAD RUN DIR"; exit 1 ;;
esac

rm -rf "$run"
mkdir -p "$run/plugins" "$run/gamemodes" "$run/filterscripts" "$run/npcmodes" "$run/scriptfiles/3dandreas"
cp "$samp/samp-server.exe" "$samp/samp-npc.exe" "$run/" || exit 1
cp "$plugin" "$run/plugins/3DAndreas.dll" || { echo "NO PLUGIN"; exit 1; }
cp "$world/world.db" "$world/navmesh.db" "$run/scriptfiles/3dandreas/" || exit 1
[ -f "$root/scriptfiles/3dandreas/models.json" ] && cp "$root/scriptfiles/3dandreas/models.json" "$run/scriptfiles/3dandreas/"

"$pawncc" "$(cygpath -w "$here/$name.pwn")" "-i$(cygpath -w "$root/include")" "-i$(cygpath -w "$samp/include")" "-;+" "-(+" "-d2" "-o$(cygpath -w "$run/gamemodes/$name.amx")" > "$run/build.txt" 2>&1
[ -f "$run/gamemodes/$name.amx" ] || { echo "COMPILE FAILED"; grep -i "error\|warning" "$run/build.txt" | head; exit 1; }
grep -i "warning" "$run/build.txt" | head
for script in ${FILTERSCRIPTS:-}; do
    "$pawncc" "$(cygpath -w "$here/$script.pwn")" "-i$(cygpath -w "$root/include")" "-i$(cygpath -w "$samp/include")" "-;+" "-(+" "-d2" "-o$(cygpath -w "$run/filterscripts/$script.amx")" > "$run/fs-build.txt" 2>&1
    [ -f "$run/filterscripts/$script.amx" ] || { echo "FILTERSCRIPT COMPILE FAILED"; grep -i "error" "$run/fs-build.txt" | head; exit 1; }
done
"$pawncc" "$(cygpath -w "$here/a3didle.pwn")" "-i$(cygpath -w "$samp/include")" "-;+" "-(+" "-o$(cygpath -w "$run/npcmodes/a3didle.amx")" > "$run/npc-build.txt" 2>&1
[ -f "$run/npcmodes/a3didle.amx" ] || { echo "NPC COMPILE FAILED"; grep -i "error" "$run/npc-build.txt" | head; exit 1; }

port=$(powershell -NoProfile -Command '$u=[Net.Sockets.UdpClient]::new(0);$u.Client.LocalEndPoint.Port;$u.Close()' | tr -d '\r')
cat > "$run/server.cfg" <<EOF
echo Executing Server Config...
lanmode 0
rcon_password a3d-samp-test-local-only
maxplayers 8
maxnpc 2
port $port
bind 127.0.0.1
hostname 3dandreas samp test
gamemode0 $name 1
filterscripts
announce 0
query 0
plugins 3DAndreas.dll
EOF
cat > "$run/scriptfiles/3dandreas/config.cfg" <<EOF
${CONFIG:-threads 2}
EOF

cd "$run" && timeout "$limit" ./samp-server.exe > stdout.txt 2>&1
grep -a "\[$name\]\|3DAndreas\|rror\|crash\|Run time\|plugin" "$run/server_log.txt"
