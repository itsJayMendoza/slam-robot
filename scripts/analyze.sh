#!/usr/bin/env bash
# Laptop: fetch survey sessions from the Pi, post-process them, draw heatmaps, get experiment numbers.
#
#   scripts/analyze.sh fetch survey_003                  copy ~/sessions/survey_003 from the Pi to runs/
#                                                        (ROBOT=robot@<ip> if slam.local does not resolve)
#   scripts/analyze.sh process runs/survey_003 ["Yumi 2.4G"]
#                                                        clean + IDW/Kriging (results in runs/store),
#                                                        heatmap PNGs for the network (default: strongest):
#                                                        IDW, and Kriging when it ran (20+ points)
#   scripts/analyze.sh dwell   runs/survey_003 runs/survey_004 ...      E2: spread within each dwell
#   scripts/analyze.sh repeat  runs/survey_003 runs/survey_004 ...      E3: spread across repeat runs
#   scripts/analyze.sh compare runs/survey_003 runs/walk_001            E4: robot vs walk test (RMSE)
#
# Cleaning and experiments run in the Humble Docker image (docker/run.sh) from the source tree, so no
# rebuild is needed after a pull; the PNG is drawn with the laptop's own Python (matplotlib).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
SRC="/ws/src/slam_robot_postprocess:/ws/src/slam_robot_waypoints"
in_docker() { docker/run.sh "export PYTHONPATH=$SRC:\$PYTHONPATH; $*"; }

cmd="${1:-}"; shift || true
case "$cmd" in
  fetch)
    [ $# -ge 1 ] || { echo "usage: $0 fetch <session name on the Pi>" >&2; exit 1; }
    for s in "$@"; do
      if [ -e "runs/$s" ]; then echo "runs/$s already exists; not overwriting" >&2; exit 1; fi
      scp -r "${ROBOT:-robot@slam.local}:~/sessions/$s" runs/
      echo "-> runs/$s"
    done
    ;;
  process)
    [ $# -ge 1 ] || { echo "usage: $0 process <session folder> [network]" >&2; exit 1; }
    S="${1%/}"; NET="${2:-}"
    MAP="$(ls "$S"/map/*.yaml 2>/dev/null | head -1)"
    [ -n "$MAP" ] || { echo "$S has no map/ folder; robot sessions carry one" >&2; exit 1; }
    in_docker "python3 -m slam_robot_postprocess.pipeline '$S' --store runs/store --map '$MAP'"
    SID="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['session_id'])" "$S/notification.json")"
    P="runs/store/sessions/$SID/processed"
    if [ -z "$NET" ]; then   # the network heard strongest on average
      NET="$(python3 - "$P/sets.json" <<'PY'
import json, statistics, sys
sets = json.load(open(sys.argv[1]))
print(max(sets, key=lambda n: (len(sets[n]), statistics.fmean(p["rssi"] for p in sets[n]))))
PY
)"
    fi
    for M in IDW Kriging; do
      PYTHONPATH="$ROOT/src/slam_robot_postprocess:$ROOT/src/slam_robot_waypoints" \
        python3 -W ignore -m slam_robot_postprocess.preview "$P" --map "$MAP" --network "$NET" \
        --method $M --out "$S/heatmap_${M}_${NET//[^A-Za-z0-9._-]/_}.png" \
        --title "Session $SID: $NET ($M)" 2>&1 | grep -v "^no Kriging result" || true
    done
    ;;
  dwell|repeat|compare)
    args=""; for a in "$@"; do args+=" '$a'"; done
    in_docker "python3 -m slam_robot_postprocess.experiments $cmd $args"
    ;;
  *)
    sed -n '2,15p' "$0"; exit 1 ;;
esac
