#!/usr/bin/env bash
# run_matrix.sh
# =============
# Runs the characterisation across (world x sensor-config) combinations, then
# analyses each CSV. Each run is fully headless-able (set gui:=false below).
#
# Prereqs: workspace built + sourced (source devel/setup.bash), and
# characterization_commander.py + analyze_run.py in place.
#
#   chmod +x run_matrix.sh
#   ./run_matrix.sh
#
# Outputs land in $RUNDIR/<name>.csv and results/<name>/.
set -u

PKG=$(rospack find wheelchair_description)
RUNDIR=~/wheelchair_runs
mkdir -p "$RUNDIR"

# --- worlds to test ---------------------------------------------------------
declare -A WORLDS=(
  [test_room]="$PKG/worlds/test_room.world"
  [large_room]="$PKG/worlds/large_room.world"
)

# --- sensor configurations (name -> xacro arg overrides) --------------------
# 'baseline' is your current model. The others are the placement study.
declare -A CONFIGS=(
  [baseline]=""
  [lidar_low]="lidar_z:=0.20"
  [lidar_high]="lidar_z:=0.45"
  [tof_low]="tof_z:=0.06"
  [tof_side_back]="tof_side_x:=-0.15"
  [tof_rear_wide]="tof_rear_y:=0.24"
)

run_one () {
  local wname="$1" wpath="$2" cname="$3" cargs="$4"
  local name="${wname}__${cname}"
  local csv="$RUNDIR/${name}.csv"
  echo "=================================================================="
  echo ">>> RUN: $name    args: [$cargs]"
  echo "=================================================================="

  roslaunch wheelchair_description characterize.launch \
      world:="$wpath" gui:=false $cargs &
  local LP=$!
  sleep 12   # let Gazebo + spawn settle

  rosrun wheelchair_description characterization_commander.py \
      _out:="$csv" _tag:="$name"

  # tear down this run's ROS graph
  kill "$LP" 2>/dev/null
  # belt-and-braces: kill stragglers so the next run starts clean
  pkill -f gzserver 2>/dev/null
  pkill -f gzclient 2>/dev/null
  sleep 4

  python3 "$PKG/analysis/analyze_run.py" "$csv" --outdir "$RUNDIR/results/${name}"
}

for wname in "${!WORLDS[@]}"; do
  for cname in "${!CONFIGS[@]}"; do
    run_one "$wname" "${WORLDS[$wname]}" "$cname" "${CONFIGS[$cname]}"
  done
done

echo "ALL RUNS DONE. CSVs in $RUNDIR, analysis in $RUNDIR/results/"
