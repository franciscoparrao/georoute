#!/usr/bin/env bash
# Bring up the two OSRM reference servers the parity check compares against.
#
#   :5000  time-weighted     (stock car.lua)          — the default OSRM objective
#   :5001  distance-weighted (car.lua + weight_name)  — isolates topology from
#                                                       the speed profile
#
# Preprocessing (extract → partition → customize) is skipped when its output is
# already present, so re-running this is cheap. Pass --force to redo it.
#
# Usage:
#   scripts/osrm_setup.sh [--pbf data/santiago.osm.pbf] [--force] [--down]
set -euo pipefail

PBF="data/santiago.osm.pbf"
IMG="ghcr.io/project-osrm/osrm-backend:latest"
FORCE=0
DOWN=0
TIME_PORT=5000
DIST_PORT=5001
TIME_NAME=georoute-osrm-time
DIST_NAME=georoute-osrm-distance

while [ $# -gt 0 ]; do
    case "$1" in
        --pbf) PBF="$2"; shift 2 ;;
        --force) FORCE=1; shift ;;
        --down) DOWN=1; shift ;;
        -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

cd "$(dirname "$0")/.."

if [ "$DOWN" = 1 ]; then
    docker rm -f "$TIME_NAME" "$DIST_NAME" 2>/dev/null || true
    echo "OSRM servers stopped."
    exit 0
fi

[ -f "$PBF" ] || { echo "no such extract: $PBF" >&2; exit 1; }

# The distance-weighted profile is stock car.lua with the objective swapped.
# Generating it here (rather than shipping a fork) keeps it obviously equivalent
# to the reference profile except for the one line that matters.
DIST_LUA="data/car_distance.lua"
if [ ! -f "$DIST_LUA" ] || [ "$FORCE" = 1 ]; then
    echo "==> extracting stock car.lua from the image to derive the distance profile"
    docker run --rm --entrypoint cat "$IMG" /opt/car.lua > "$DIST_LUA"
    # Rewrite the *active* weight_name assignment, whatever it currently is.
    # car.lua ships several commented-out alternatives right below the live one
    # ('routability' at the time of writing, with 'duration' and 'distance'
    # commented); a naive substitution for 'duration' silently edits a comment
    # and leaves the real objective untouched.
    sed -i -E "/^[[:space:]]*--/! s/(weight_name[[:space:]]*=[[:space:]]*)'[a-z_]+'/\1'distance'/" "$DIST_LUA"

    # Verify the *assignment* only. `weight_name == '...'` comparisons appear
    # further down as ordinary profile logic and must not be counted (nor
    # rewritten) — matching them is what makes a loose check pass on a file
    # whose real objective was never changed.
    assign_re="weight_name[[:space:]]*=[[:space:]]*'[a-z_]+'"
    active=$(grep -E "$assign_re" "$DIST_LUA" | grep -vE "^[[:space:]]*--" || true)
    n_active=$(printf '%s' "$active" | grep -c . || true)
    n_distance=$(printf '%s' "$active" | grep -c "'distance'" || true)
    if [ "$n_active" -ne 1 ] || [ "$n_distance" -ne 1 ]; then
        echo "failed to patch car.lua — expected exactly one active weight_name" >&2
        echo "assignment set to 'distance', found $n_active active ($n_distance distance):" >&2
        printf '%s\n' "$active" >&2
        exit 1
    fi
    echo "    active objective:$(printf '%s' "$active" | tr -s ' ')"
fi

# --- preprocessing ----------------------------------------------------------
# $1 = output basename (no extension), $2 = profile path inside the container
prepare() {
    local base="$1" profile="$2" src="$3"
    if [ -f "data/${base}.osrm.fileIndex" ] && [ "$FORCE" = 0 ]; then
        echo "==> ${base}: preprocessing already present, skipping (use --force to redo)"
        return
    fi
    echo "==> ${base}: extract / partition / customize"
    docker run --rm -t -v "$PWD/data:/data" "$IMG" \
        osrm-extract -p "$profile" "/data/${src}"
    # osrm-extract names its output after the input; rename when they differ.
    local produced="${src%.osm.pbf}"
    if [ "$produced" != "$base" ]; then
        for f in data/"${produced}".osrm*; do
            mv "$f" "data/${base}${f#data/${produced}}"
        done
    fi
    docker run --rm -t -v "$PWD/data:/data" "$IMG" osrm-partition "/data/${base}.osrm"
    docker run --rm -t -v "$PWD/data:/data" "$IMG" osrm-customize "/data/${base}.osrm"
}

SRC="$(basename "$PBF")"
prepare "santiago"      "/opt/car.lua"          "$SRC"
prepare "santiago_dist" "/data/car_distance.lua" "$SRC"

# --- serve ------------------------------------------------------------------
serve() {
    local name="$1" base="$2" port="$3"
    docker rm -f "$name" >/dev/null 2>&1 || true
    docker run -d --name "$name" -p "${port}:5000" -v "$PWD/data:/data" "$IMG" \
        osrm-routed --algorithm mld "/data/${base}.osrm" >/dev/null
    for _ in $(seq 1 60); do
        if curl -sf "http://localhost:${port}/route/v1/driving/-70.65,-33.44;-70.64,-33.45?overview=false" >/dev/null 2>&1; then
            echo "==> ${name} ready on :${port}"
            return 0
        fi
        sleep 1
    done
    echo "${name} did not become ready on :${port}" >&2
    docker logs --tail 20 "$name" >&2
    return 1
}

serve "$TIME_NAME" "santiago"      "$TIME_PORT"
serve "$DIST_NAME" "santiago_dist" "$DIST_PORT"

cat <<EOF

Both reference servers are up. Run the parity check with:

  python3 scripts/osrm_parity.py --graph data/santiago-car.grt --pbf $PBF

Stop them with: scripts/osrm_setup.sh --down
EOF
