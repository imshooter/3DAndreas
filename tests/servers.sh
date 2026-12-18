#!/bin/bash
# Runs tests/servers.pwn, the same script, on open.mp and on SA-MP 0.3.7 with the same map files and
# settings, RUNS times on each (3), one server at a time and taking turns, and prints every measure
# of every run as `<server> <run> <name> <value>`: OMP=<open.mp server> SAMP=<SA-MP folder>
# WORLD=<folder of world.db and navmesh.db> PAWNCC=<pawncc.exe> servers.sh. SAMP holds
# samp-server.exe and the includes in include/, and DLL=<path> and PLUGIN=<path> run other builds.
# Each copy binds 127.0.0.1 on a free port and ends by itself or at the timeout. Git Bash.
set -u
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
omp="${OMP:?set OMP to the folder of an open.mp server}"
samp="${SAMP:?set SAMP to the folder of a SA-MP server}"
world="${WORLD:?set WORLD to the folder of world.db and navmesh.db}"
pawncc="${PAWNCC:?set PAWNCC to pawncc.exe}"
dll="${DLL:-$root/build/Release/3DAndreas.dll}"
plugin="${PLUGIN:-$root/build/samp/Release/3DAndreas.dll}"
runs="${RUNS:-3}"
base="$TEMP/a3d-servers"

case "$base" in
    */a3d-servers) ;;
    *) echo "BAD RUN DIR"; exit 1 ;;
esac

rm -rf "$base"
mkdir -p "$base"

free_port() {
    powershell -NoProfile -Command '$u=[Net.Sockets.UdpClient]::new(0);$u.Client.LocalEndPoint.Port;$u.Close()' | tr -d '\r'
}

copy_world() {
    mkdir -p "$1/scriptfiles/3dandreas"
    cp "$world/world.db" "$world/navmesh.db" "$1/scriptfiles/3dandreas/" || exit 1
    [ -f "$root/scriptfiles/3dandreas/models.json" ] && cp "$root/scriptfiles/3dandreas/models.json" "$1/scriptfiles/3dandreas/"
}

measures() {
    local server="$1" run="$2" log="$3"
    grep -a "\[servers\] [a-z_]* " "$log" | sed 's/.*\[servers\] //' | grep -v "^sink " | while read -r name value; do
        echo "$server $run $name $value"
    done
    sed -n 's/.*read in \([0-9]*\) ms and built in \([0-9]*\) ms.*/\1 \2/p' "$log" | head -1 | while read -r read built; do
        echo "$server $run map_ms $((read + built))"
    done
    grep -aq "\[servers\] DONE" "$log" || echo "$server $run failed 1"
}

run_omp() {
    local run="$base/omp"
    rm -rf "$run"
    mkdir -p "$run/components" "$run/gamemodes"
    cp "$omp/omp-server.exe" "$run/" || exit 1
    for c in Actors Classes Console GangZones LegacyNetwork NPCs Objects Pawn Timers Variables Vehicles; do
        cp "$omp/components/$c.dll" "$run/components/" || exit 1
    done
    cp "$dll" "$run/components/3DAndreas.dll" || { echo "NO DLL"; exit 1; }
    copy_world "$run"
    "$pawncc" "$(cygpath -w "$here/servers.pwn")" "-i$(cygpath -w "$root/include")" "-i$(cygpath -w "$omp/qawno/include")" "-;+" "-(+" "-d2" "-o$(cygpath -w "$run/gamemodes/servers.amx")" > "$run/build.txt" 2>&1
    [ -f "$run/gamemodes/servers.amx" ] || { echo "COMPILE FAILED"; grep -i "error\|warning" "$run/build.txt" | head; exit 1; }
    local port
    port=$(free_port)
    cat > "$run/config.json" <<EOF
{
    "announce": false,
    "enable_query": false,
    "max_players": 8,
    "name": "3dandreas servers",
    "network": { "bind": "127.0.0.1", "port": $port },
    "pawn": { "legacy_plugins": [], "main_scripts": ["servers"], "side_scripts": [] },
    "rcon": { "enable": false, "password": "a3d-servers-local-only" },
    "logging": { "use_prefix": false, "use_timestamp": false },
    "3dandreas": { "threads": 2 }
}
EOF
    (cd "$run" && timeout 150 ./omp-server.exe > stdout.txt 2>&1)
    measures omp "$1" "$run/stdout.txt"
}

run_samp() {
    local run="$base/samp"
    rm -rf "$run"
    mkdir -p "$run/plugins" "$run/gamemodes" "$run/filterscripts"
    cp "$samp/samp-server.exe" "$run/" || exit 1
    cp "$plugin" "$run/plugins/3DAndreas.dll" || { echo "NO PLUGIN"; exit 1; }
    copy_world "$run"
    printf 'threads 2\n' > "$run/scriptfiles/3dandreas/config.cfg"
    "$pawncc" "$(cygpath -w "$here/servers.pwn")" "-i$(cygpath -w "$root/include")" "-i$(cygpath -w "$samp/include")" "-;+" "-(+" "-d2" "-o$(cygpath -w "$run/gamemodes/servers.amx")" > "$run/build.txt" 2>&1
    [ -f "$run/gamemodes/servers.amx" ] || { echo "COMPILE FAILED"; grep -i "error\|warning" "$run/build.txt" | head; exit 1; }
    local port
    port=$(free_port)
    cat > "$run/server.cfg" <<EOF
echo Executing Server Config...
lanmode 0
rcon_password a3d-servers-local-only
maxplayers 8
port $port
bind 127.0.0.1
hostname 3dandreas servers
gamemode0 servers 1
filterscripts
announce 0
query 0
plugins 3DAndreas.dll
EOF
    (cd "$run" && timeout 150 ./samp-server.exe > stdout.txt 2>&1)
    measures samp "$1" "$run/server_log.txt"
}

for run in $(seq 1 "$runs"); do
    run_omp "$run"
    run_samp "$run"
done
