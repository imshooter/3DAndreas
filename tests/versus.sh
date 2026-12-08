#!/bin/bash
# Runs tests/versus.pwn on 3DAndreas, ColAndreas, MapAndreas and a bare server,
# each on an isolated copy of the open.mp server in SERVER, ROUNDS times (3):
# SERVER=<folder> COLANDREAS=<folder> MAPANDREAS=<folder> versus.sh
# COLANDREAS holds ColAndreas.dll and colandreas.inc, MAPANDREAS holds
# mapandreas.dll and SAfull.hmap, and SERVER/scriptfiles/colandreas holds
# ColAndreas.cadb. DLL=<path> runs another 3DAndreas build, and TOOLS="3dandreas"
# only some of them; ColAndreas and MapAndreas need a 3DAndreas run before them.
# Prints how long each server took to be ready, its private memory once settled
# and the times of the queries; the heights each found are kept in
# $TEMP/a3d-versus/results. Each copy binds 127.0.0.1 on a free port and is
# stopped only by its own PID. Git Bash.
set -u
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
server="${SERVER:?set SERVER to the folder of an open.mp server}"
colandreas="${COLANDREAS:?set COLANDREAS to the folder of ColAndreas.dll and colandreas.inc}"
mapandreas="${MAPANDREAS:?set MAPANDREAS to the folder of mapandreas.dll and SAfull.hmap}"
dll="${DLL:-$root/build/Release/3DAndreas.dll}"
rounds="${ROUNDS:-3}"
tools="${TOOLS:-3dandreas colandreas mapandreas bare}"
base="$TEMP/a3d-versus"
results="$base/results"

case "$base" in
    */a3d-versus) ;;
    *) echo "BAD RUN DIR"; exit 1 ;;
esac

rm -rf "$base"
mkdir -p "$results"

run_tool() {
    local tool="$1" round="$2" define="" plugins="[]"
    local run="$base/$tool"

    rm -rf "$run"
    mkdir -p "$run/components" "$run/gamemodes" "$run/plugins" "$run/scriptfiles"
    cp "$server/omp-server.exe" "$run/"
    for c in Actors Classes Console GangZones LegacyNetwork NPCs Objects Pawn Timers Variables Vehicles; do
        cp "$server/components/$c.dll" "$run/components/" || exit 1
    done

    case "$tool" in
        3dandreas)
            cp "$dll" "$run/components/3DAndreas.dll" || exit 1
            mkdir -p "$run/scriptfiles/3dandreas"
            cp "$server/scriptfiles/3dandreas/world.db" "$run/scriptfiles/3dandreas/" || exit 1
            ;;
        colandreas)
            define="VERSUS_COLANDREAS=1"
            plugins='["ColAndreas"]'
            cp "$colandreas/ColAndreas.dll" "$run/plugins/" || exit 1
            mkdir -p "$run/scriptfiles/colandreas"
            cp "$server/scriptfiles/colandreas/ColAndreas.cadb" "$run/scriptfiles/colandreas/" || exit 1
            ;;
        mapandreas)
            define="VERSUS_MAPANDREAS=1"
            plugins='["mapandreas"]'
            cp "$mapandreas/mapandreas.dll" "$run/plugins/" || exit 1
            cp "$mapandreas/SAfull.hmap" "$run/scriptfiles/" || exit 1
            ;;
        bare)
            define="VERSUS_BARE=1"
            ;;
    esac

    [ "$tool" != 3dandreas ] && [ "$tool" != bare ] && { cp "$results/versus-3dandreas.bin" "$run/scriptfiles/" || exit 1; }

    "$server/qawno/pawncc.exe" "$(cygpath -w "$here/versus.pwn")" "-i$(cygpath -w "$root/include")" "-i$(cygpath -w "$colandreas")" "-i$(cygpath -w "$server/qawno/include")" "-;+" "-(+" "-d0" $define "-o$(cygpath -w "$run/gamemodes/versus.amx")" > "$run/build.txt" 2>&1
    [ -f "$run/gamemodes/versus.amx" ] || { echo "COMPILE FAILED"; grep -i "error\|warning" "$run/build.txt" | head; exit 1; }
    grep -i "warning" "$run/build.txt" | head

    local port
    port=$(powershell -NoProfile -Command '$u=[Net.Sockets.UdpClient]::new(0);$u.Client.LocalEndPoint.Port;$u.Close()' | tr -d '\r')
    cat > "$run/config.json" <<EOF
{
    "announce": false,
    "enable_query": false,
    "max_bots": 4,
    "max_players": 8,
    "name": "3dandreas versus",
    "network": { "bind": "127.0.0.1", "port": $port },
    "pawn": { "legacy_plugins": $plugins, "main_scripts": ["versus"], "side_scripts": [] },
    "rcon": { "enable": false, "password": "a3d-versus-local-only" },
    "logging": { "use_prefix": false, "use_timestamp": false }
}
EOF

    cd "$run" || exit 1
    local start ready="" memory="" pid
    start=$(date +%s%3N)
    ./omp-server.exe > stdout.txt 2>&1 &
    pid=$!

    for (( i = 0; i != 18000; ++i )); do
        if [ -z "$ready" ] && [ -f scriptfiles/versus-ready.txt ]; then
            ready=$(( $(date +%s%3N) - start ))
        fi
        if [ -z "$memory" ] && [ -f scriptfiles/versus-settled.txt ]; then
            memory=$(powershell -NoProfile -Command "\$p = Get-CimInstance Win32_Process -Filter \"Name='omp-server.exe'\" | Where-Object { \$_.ExecutablePath -like '*\\a3d-versus\\$tool\\*' }; [math]::Round((Get-Process -Id \$p.ProcessId).PrivateMemorySize64 / 1MB, 1)" | tr -d '\r')
        fi
        kill -0 "$pid" 2> /dev/null || break
        sleep 0.01
    done

    if kill -0 "$pid" 2> /dev/null; then
        echo "TIMEOUT, stopping the test server"
        kill "$pid"
    fi
    wait "$pid" 2> /dev/null
    cd "$here" || exit 1

    echo "[versus $tool] round $round ready $ready ms, memory $memory MB" | tee -a "$results/log.txt"
    grep -a "^\[versus" "$run/stdout.txt" | grep -v "\] done" | sed "s/^/round $round /" | tee -a "$results/log.txt"
    grep -a "rror\|could not" "$run/stdout.txt" | head -5
    cp "$run/scriptfiles/"versus-*.bin "$results/" 2> /dev/null
}

for (( round = 1; round <= rounds; ++round )); do
    for tool in $tools; do
        run_tool "$tool" "$round"
    done
done
