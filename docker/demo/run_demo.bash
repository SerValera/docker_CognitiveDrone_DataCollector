#!/usr/bin/env bash
# Headless CognitiveDrone data-collection demo: Gazebo 11 (gzserver, no GUI) in Xvfb,
# upstream recorder + benchmark loop on a few tasks per category, then checks the
# recorded episodes. Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
#
# Environment: DEMO_TASKS (see collect_demo.py), DEMO_BENCH=1|0, DEMO_TIMEOUT (s, default 1800),
#              DEMO_OUT (output directory; default: a new temporary directory)
set -o pipefail

# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /usr/share/gazebo-11/setup.bash
# shellcheck disable=SC1091
source "${HOME}/ardupilot_docker/catkin_ws/devel/setup.bash"

REPO="${HOME}/ardupilot_docker"
OUT="${DEMO_OUT:-$(mktemp -d)}"
mkdir -p "${OUT}/recorded_dataset" "${OUT}/tasks"
TIMEOUT="${DEMO_TIMEOUT:-1800}"
echo "[demo] output directory: ${OUT}"

# Paths hard-coded in the upstream scripts.
ln -sfn "${OUT}/recorded_dataset" "${REPO}/recorded_dataset"
ln -sfn "${OUT}/goal_reaching_log.csv" "${REPO}/goal_reaching_log.csv"
mkdir -p "${REPO}/droneVLA_dataset/Backgrounds"   # not in the repo; empty = no backgrounds
export GAZEBO_MODEL_DATABASE_URI=""                # no online model database lookups

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do kill -INT "${pid}" 2>/dev/null; done
  sleep 3
  for pid in "${PIDS[@]}"; do kill -KILL "${pid}" 2>/dev/null; done
}
trap cleanup EXIT

if [ -z "${DISPLAY:-}" ]; then
  Xvfb :55 -screen 0 640x480x24 -nolisten tcp > "${OUT}/xvfb.log" 2>&1 &
  PIDS+=($!)
  export DISPLAY=:55
  sleep 2
fi

# Gazebo world with the static 256x256 camera drone (iris_camera), no GUI client.
roslaunch drone_sim launch_world_drone.launch gui:=false \
  world_name:="${REPO}/catkin_ws/src/drone_sim/worlds/iris_arducopter_runway.world" \
  > "${OUT}/gazebo.log" 2>&1 &
PIDS+=($!)

DEMO_WORKDIR="${OUT}/tasks" timeout "${TIMEOUT}" python3 "${REPO}/docker/demo/collect_demo.py" 2>&1 \
  | grep -v -E 'Moved |Spawned |Deleted |Distance to goal' | tee "${OUT}/collect.log"
rc_collect=${PIPESTATUS[0]}
echo "[demo] collector exit code: ${rc_collect}"

expected=$(python3 - "${OUT}/tasks" <<'PY'
import glob, json, sys
print(sum(len(json.load(open(p))) for p in glob.glob(sys.argv[1] + '/*/*.json')))
PY
)
# Diagnostics (do not change the result): asset audit and labels lost while respawning.
python3 "${REPO}/docker/demo/audit_assets.py" "${REPO}/model_for_data_collection"
n_lost=$(grep -c 'Failed to get state for model label' "${OUT}/collect.log" || true)
n_loads=$(grep -c -E '^Total: ' "${OUT}/collect.log" || true)
echo "[demo] warning: label model missing after respawn in ${n_lost:-0} of ${n_loads:-0} scene loads (x3 labels)"

python3 "${REPO}/docker/demo/check_dataset.py" "${OUT}/recorded_dataset" --expect "${expected}"
rc_check=$?

rc_bench=0
if [ "${DEMO_BENCH:-1}" = "1" ]; then
  n_ok=$(grep -c '^SUCCESS' "${OUT}/goal_reaching_log.csv" 2>/dev/null || true)
  n_all=$(grep -c -E '^(SUCCESS|FAIL)' "${OUT}/goal_reaching_log.csv" 2>/dev/null || true)
  echo "[demo] benchmark loop: ${n_ok:-0}/${n_all:-0} SUCCESS (expected ${expected})"
  [ "${n_ok:-0}" = "${expected}" ] && [ "${n_all:-0}" = "${expected}" ] || rc_bench=1
fi

if [ "${rc_collect}" = "0" ] && [ "${rc_check}" = "0" ] && [ "${rc_bench}" = "0" ]; then
  echo "[demo] RESULT: PASS (${expected} episodes recorded and checked)"
  exit 0
fi
echo "[demo] RESULT: FAIL (collector=${rc_collect} check=${rc_check} bench=${rc_bench})"
exit 1
