#!/bin/bash
# One swept-sine latency session: logger + excitation + analysis, in order.
#
#   ros2 run laparo_twist_controller latency_session.sh --arm left
#   ros2 run laparo_twist_controller latency_session.sh --arm left --out ~/lat/run1
#   ros2 run laparo_twist_controller latency_session.sh --arm left --dry-run
#
# BEFORE RUNNING: bring the arm up WITHOUT the teleop, because this session is
# the teleop for its duration and two publishers do not blend -- the controller
# takes whichever message arrived last, so they alternate:
#
#   ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left teleop:=false
#
# latency_excite.py checks this itself and refuses to start otherwise, so a
# forgotten teleop costs you an error message rather than a bad measurement.
#
# ---------------------------------------------------------------------------
# THIS SCRIPT ONLY EVER SIGNALS PROCESSES IT STARTED ITSELF, BY PID.
# ---------------------------------------------------------------------------
# Never `pkill -f latency_logger` or anything like it. A pattern kill on this
# machine also matches the nodes a running `laparo_dual.launch.py` started, and
# touch_teleop_node/latency_excite both treat SIGTERM as "stop and park" -- so a
# stray pattern kill does not just stop a process, it commands the real arm to
# fly back to its activation pose. Kill by PID, and only PIDs from this script.
set -o pipefail

ARM=left
OUT=""
DRY=0
JAW=0
EXTRA=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --arm) ARM="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --dry-run) DRY=1; shift ;;
        --jaw) JAW=1; shift ;;
        -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
        *) EXTRA+=("$1"); shift ;;      # passed through to latency_excite.py
    esac
done

if [[ -z "$OUT" ]]; then
    OUT="$HOME/Rosota-FR3-Control/sim_validation/latency/sweep_${ARM}_$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$(dirname "$OUT")"
NPZ="${OUT}.npz"
JSON="${OUT}.json"
PNG="${OUT}.png"

# `ros2 run` puts the package's lib dir on PATH for us; fall back to this
# file's own directory so the script also works from a source checkout.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOGGER="$HERE/latency_logger.py"
EXCITE="$HERE/latency_excite.py"
ANALYZE="$HERE/latency_analyze.py"
for f in "$LOGGER" "$EXCITE" "$ANALYZE"; do
    [[ -x "$f" || -f "$f" ]] || { echo "missing: $f" >&2; exit 1; }
done

# The jaw channel is a separate measurement (UMI A3 gives arm 100 ms and gripper
# 120 ms as different numbers), and it needs the jaw node to accept a continuous
# command rather than the white button's on/off:
#
#   ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left \
#       teleop:=false jaws:=true jaw_topic_command:=true jaw_feedback_rate:=40
#
# 40 Hz matters: ~/jaw_measured is sampled at the feedback poll rate, so at the
# default 15 Hz the jaw latency is quantised to 67 ms bins.
# The jaw is roughly 10x faster than the arm (measured 2026-08-16: ~25 ms,
# essentially a pure delay), so it needs its OWN band. Swept at the arm's
# 0.2-1.0 Hz its gain stays above 0.98 and the fit cannot separate L from T.
# The amplitude falls as 1/f because jaw_touch_node's own travel ramp caps
# A*w at 1/travel_time; at 6 Hz that is ~7 % of travel, which is still ~24
# servo steps.
if [[ $JAW -eq 1 ]]; then
    EXTRA+=(--jaw-freqs 0.5 1.0 2.0 4.0 6.0)
fi

if [[ $DRY -eq 1 ]]; then
    echo "would write $NPZ / $JSON / $PNG"
    exec python3 "$EXCITE" --arm "$ARM" --dry-run "${EXTRA[@]}"
fi

LOGGER_PID=""
cleanup() {
    # SIGINT, not SIGKILL: the logger writes its .npz on the way out.
    if [[ -n "$LOGGER_PID" ]] && kill -0 "$LOGGER_PID" 2>/dev/null; then
        kill -INT "$LOGGER_PID" 2>/dev/null
        for _ in $(seq 1 60); do
            kill -0 "$LOGGER_PID" 2>/dev/null || break
            sleep 0.2
        done
    fi
}
trap cleanup EXIT

echo "=== logging -> $NPZ"
# --no-pen: a swept-sine run has no stylus. --pen-required is for the
# hand-driven session, where a silently missing pen means a wasted run.
python3 "$LOGGER" --arm "$ARM" --no-pen --out "$NPZ" \
    --note "swept sine, $(date -Is)" &
LOGGER_PID=$!
sleep 3

if ! kill -0 "$LOGGER_PID" 2>/dev/null; then
    echo "the logger exited immediately -- is the arm up? see its output above" >&2
    exit 1
fi

echo "=== sweeping (Ctrl-C once to stop early; the arm slides back to p0 first)"
python3 "$EXCITE" --arm "$ARM" --program "$JSON" "${EXTRA[@]}"
EXCITE_RC=$?

echo "=== stopping the logger"
cleanup
trap - EXIT

if [[ ! -f "$NPZ" ]]; then
    echo "no $NPZ was written; nothing to analyse" >&2
    exit 1
fi

echo "=== analysing"
python3 "$ANALYZE" "$NPZ" --program "$JSON" --plot "$PNG" --json "${OUT}_results.json"
echo
echo "npz     $NPZ"
echo "program $JSON"
echo "plot    $PNG"
exit $EXCITE_RC
