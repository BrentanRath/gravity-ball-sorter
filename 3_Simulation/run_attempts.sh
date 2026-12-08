#!/usr/bin/env bash
# ================================================================
#  Ball sorter - Mac / Linux version of run_attempts.bat
#  Runs a fixed number of independent attempts, each with a new random
#  seed (one random pour per attempt), and reports how many sorted all
#  15 balls correctly. Attempts are NOT stopped at the first good one.
#  Every attempt is saved in runs/. Errors are printed to the screen.
#
#     ./run_attempts.sh               (pour all 15 at once, 20 attempts)
#     ./run_attempts.sh all 100       (pour all at once, 100 attempts)
#     ./run_attempts.sh batch         (feed a few at a time instead)
#
#  If it says "permission denied", run it as:  bash run_attempts.sh
# ================================================================
cd "$(dirname "$0")"
STL="../2_STL_Files/v3_final"
ATTEMPTS="${2:-20}"
if [ "$1" = "batch" ]; then unset RELEASE; MODE="a few balls at a time"
else export RELEASE=all; MODE="all 15 balls poured in at once"; fi

# ---- find Python (a .venv next to this script is used if it exists) ----
if [ -x ".venv/bin/python" ]; then PY=".venv/bin/python"
elif command -v python3 >/dev/null; then PY=python3
elif command -v python >/dev/null; then PY=python
else echo "Python 3 was not found. See README.md, section Installing."; exit 1; fi

if ! "$PY" -c "import pybullet, trimesh, scipy, imageio, numpy" 2>/dev/null; then
  echo "Installing simulation libraries, this only happens once..."
  "$PY" -m pip install -r requirements.txt || {
    echo "Library install failed. If the error mentions a C/C++ compiler, see README.md,"
    echo "section Installing, step 3."; exit 1; }
fi

mkdir -p runs
echo; echo "Mode: $MODE   |   STLs: $STL   |   attempts: $ATTEMPTS"
echo "------------------------------------------------------------"
RAN=0; PERFECT=0; CRASHED=0; FIRST=""
for ((TRY=1; TRY<=ATTEMPTS; TRY++)); do
  SEED=$(( (RANDOM << 15) | RANDOM ))
  N=$(printf "%03d" "$TRY")
  DIR="runs/attempt_${N}_seed_${SEED}"
  mkdir -p "$DIR"
  echo; echo "Attempt $TRY of $ATTEMPTS  (random seed $SEED) - simulating, about 20-40 seconds..."
  # stdout goes to output.txt; errors (stderr) are NOT hidden and print on screen
  ATTEMPT="$N" SEED="$SEED" "$PY" sorter_sim.py "$STL" "$DIR" 1 > "$DIR/output.txt"
  RC=$?
  grep -v "pybullet build time" "$DIR/output.txt"
  rm -rf "$DIR/_vis"
  RAN=$((RAN+1))
  { echo "[$(date)] attempt $N  seed $SEED"; grep -v "pybullet build time" "$DIR/output.txt"; } >> runs/log.txt
  if ! grep -q "^RESULT seed" "$DIR/output.txt"; then
    CRASHED=$((CRASHED+1))
    echo "  The simulation did not finish. The error is shown above."
    echo "  CRASHED: did not finish" >> runs/log.txt
    continue
  fi
  if [ $RC -eq 0 ]; then
    PERFECT=$((PERFECT+1))
    [ -z "$FIRST" ] && FIRST="$DIR"
  fi
done

echo; echo "============================================================"
echo " Result: $PERFECT of $RAN attempts sorted all 15 balls correctly."
[ $CRASHED -gt 0 ] && echo " $CRASHED attempt(s) did not finish - the errors are shown above."
echo " Every attempt is counted above, not only the good ones."
echo "============================================================"
echo "[$(date)] $MODE: $PERFECT of $RAN attempts perfect ($CRASHED crashed)" >> runs/summary.txt
if [ -n "$FIRST" ]; then
  echo " First perfect attempt: $FIRST/replay_3d.html"
  echo " It is one example of a perfect pour, not a typical one."
  { open "$FIRST/replay_3d.html" || xdg-open "$FIRST/replay_3d.html"; } >/dev/null 2>&1 || true
fi
[ $PERFECT -gt 0 ] && exit 0 || exit 1
