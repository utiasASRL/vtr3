#!/bin/bash
# Radar Teach & Repeat on recorded drives of a Clearpath Warthog: one teach and
# one or more repeats of the same 300 m loop, compared with the GNSS positions.
#
#   DATA    folder of the FoMo sessions (downloaded if missing, 0.9 GB each)
#   OUTPUT  folder of the pose graph, the logs and the tables
#   TEACH, REPEATS  sessions "<deployment>/<session>", REPEATS separated by spaces
#   CONFIG  /opt/vtr3/fomo_radar.yaml, or /opt/vtr3/repository.yaml for the settings
#           of navtech_warthog_default.yaml
#   STRICT  1: the exit code also covers the accuracy criterion (see verdict.py)
set -euo pipefail
DATA=${DATA:-/data}
OUTPUT=${OUTPUT:-/output}
TEACH=${TEACH:-2025-09-24/red_2025-09-24-10-45}
REPEATS=${REPEATS:-2025-11-03/red_2025-11-03-18-30}
CONFIG=${CONFIG:-/opt/vtr3/fomo_radar.yaml}
HERE=$(dirname "$(readlink -f "$0")")
read -ra repeats <<< "$REPEATS"

if [ "${FETCH:-1}" = 1 ]; then
  python3 "$HERE/fetch_fomo.py" "$DATA" "$TEACH" "${repeats[@]}"
fi

echo "[demo] teach: $TEACH"
python3 "$HERE/replay.py" teach "$DATA/$TEACH" "$OUTPUT" "$CONFIG"
python3 "$HERE/evaluate.py" "$OUTPUT" "$DATA/$TEACH" | tee "$OUTPUT/teach.json"

run=0
for session in "${repeats[@]}"; do
  run=$((run + 1))
  echo "[demo] repeat $run: $session"
  python3 "$HERE/replay.py" repeat "$DATA/$session" "$OUTPUT" "$CONFIG"
  python3 "$HERE/evaluate.py" "$OUTPUT" "$DATA/$TEACH" "$DATA/$session" \
    "$OUTPUT/repeat_$run.csv" | tee "$OUTPUT/repeat_$run.json"
done
python3 "$HERE/verdict.py" "$OUTPUT" "$run"
