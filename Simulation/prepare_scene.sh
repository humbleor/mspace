#!/usr/bin/env bash
# Prepare a forest scene from raw Mid-360/IMU data without starting flight.
set -eo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"

usage() {
  cat <<'HELP'
Usage: bash Simulation/prepare_scene.sh --bag PATH [options]
  --bag PATH           Input Mid-360 bag (required).
  --output PATH        New or empty output directory (default: unique artifacts/forest_lio/scene_*).
  --duration SECONDS   Replay duration from first raw sensor record (default: full bag).
  --rate NUMBER        Bag playback rate (default: 0.5).
  --map-window A B     Map/capture interval from bag start, seconds (default: full replay).
  --window A B         Reference route interval from bag start, seconds (default: full bag or map-window).
  --lidar-topic TOPIC  Livox CustomMsg topic (optional; forwarded to audit and replay).
  --imu-topic TOPIC    IMU topic (optional; forwarded to audit and replay).
  --trunk-min-observations N  Require a track with at least N observations (default 2).
  -h, --help           Show help without loading ROS.
One Fast-LIO2 replay writes replay/forest_map.pcd and trunks.csv.
Relative paths refer to the project root.
Environment: ROS_SETUP, LIVOX_WORKSPACE.
HELP
}
die() { printf 'Error: %s\n' "$*" >&2; exit 2; }
need_values() {
    local count="$1"; shift
    [[ $# -gt "$count" ]] || die "$1 needs $count value(s)"
    local value
    for value in "${@:2:$count}"; do
        [[ -n "$value" && "$value" != --* ]] || die "$1 needs $count value(s)"
    done
}
bag=""
output=""
duration=""
rate=.5
map_window=()
route_window=()
lidar_topic=""
imu_topic=""
trunk_min_observations=2
while [[ $# -gt 0 ]]; do
    case "$1" in
        --bag) need_values 1 "$@"; bag="$2"; shift 2 ;;
        --output) need_values 1 "$@"; output="$2"; shift 2 ;;
        --duration) need_values 1 "$@"; duration="$2"; shift 2 ;;
        --rate) need_values 1 "$@"; rate="$2"; shift 2 ;;
        --map-window) need_values 2 "$@"; map_window=("$2" "$3"); shift 3 ;;
        --window) need_values 2 "$@"; route_window=("$2" "$3"); shift 3 ;;
        --lidar-topic) need_values 1 "$@"; lidar_topic="$2"; shift 2 ;;
        --imu-topic) need_values 1 "$@"; imu_topic="$2"; shift 2 ;;
        --trunk-min-observations) need_values 1 "$@"; trunk_min_observations="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage; die "Unknown option: $1" ;;
    esac
done
[[ -n "$bag" ]] || { usage; die "Missing required --bag PATH"; }
[[ "$trunk_min_observations" =~ ^[1-9][0-9]*$ ]] || die "--trunk-min-observations must be a positive integer"
cd "$PROJECT_ROOT"
bag="$(realpath -m -- "$bag")"
output="$(realpath -m -- "${output:-artifacts/forest_lio/scene_$(date +%Y%m%d_%H%M%S)_$$}")"
[[ -f "$bag" ]] || die "Missing bag: $bag"
if [[ -e "$output" ]]; then
    [[ -d "$output" ]] || die "Output is not a directory: $output"
    [[ -z "$(find "$output" -mindepth 1 -maxdepth 1 -print -quit)" ]] || die "Output must be empty: $output"
fi
for setup in "${ROS_SETUP:-/opt/ros/noetic/setup.bash}" \
"${LIVOX_WORKSPACE:-$HOME/workspace/ws_livox}/devel/setup.bash" \
"$PROJECT_ROOT/devel/setup.bash"; do
    [[ -f "$setup" ]] || die "Missing environment: $setup. Build ROS/Livox/project dependencies first."
    source "$setup"
done
set -u
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=4
export DISABLE_ROS1_EOL_WARNINGS=1
python3 - "$duration" "$rate" "${map_window[0]:-}" "${map_window[1]:-}" "${route_window[0]:-}" "${route_window[1]:-}" <<'PY'
import math
import sys
dur_s, rate_s, ma_s, mb_s, ra_s, rb_s = sys.argv[1:7]
try:
    rate = float(rate_s)
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError("Require positive finite --rate")
    if dur_s:
        dur = float(dur_s)
        if not math.isfinite(dur) or dur <= 0:
            raise ValueError("Require positive finite --duration")
    ma = mb = ra = rb = None
    if ma_s or mb_s:
        ma, mb = float(ma_s), float(mb_s)
        if not (math.isfinite(ma) and math.isfinite(mb) and 0 <= ma < mb):
            raise ValueError("Require 0 <= map-start < map-end")
    if ra_s or rb_s:
        ra, rb = float(ra_s), float(rb_s)
        if not (math.isfinite(ra) and math.isfinite(rb) and 0 <= ra < rb):
            raise ValueError("Require 0 <= route-start < route-end")
    if ma is not None and ra is not None and not (ma <= ra < rb <= mb):
        raise ValueError("Require map-start <= route-start < route-end <= map-end")
except ValueError as exc:
    sys.exit(str(exc))
PY
read -r bag_start bag_duration <<EOF
$(python3 -c 'import rosbag,sys; b=rosbag.Bag(sys.argv[1]); s=b.get_start_time(); e=b.get_end_time(); b.close(); print(s, max(0.0, e-s))' "$bag")
EOF
if [[ ${#route_window[@]} -eq 0 ]]; then
    if [[ ${#map_window[@]} -eq 2 ]]; then
        route_window=("${map_window[0]}" "${map_window[1]}")
    elif [[ -n "${bag_duration:-}" ]]; then
        route_window=(0 "$bag_duration")
    fi
fi
printf 'Project: %s\nBag: %s\nOutput: %s\n' "$PROJECT_ROOT" "$bag" "$output"
run_step() {
    printf 'Command:'; printf ' %q' "$@"; printf '\n'
    "$@"
}
topic_args=()
[[ -n "$lidar_topic" ]] && topic_args+=(--lidar-topic "$lidar_topic")
[[ -n "$imu_topic" ]] && topic_args+=(--imu-topic "$imu_topic")
replay_args=(--output "$output/replay" --rate "$rate" --capture-clouds --trunk-dump "$output/trunks.csv")
[[ -n "$duration" ]] && replay_args+=(--duration "$duration")
[[ ${#map_window[@]} -eq 2 ]] && replay_args+=(--map-window "${map_window[@]}")
scene_args=(--replay "$output/replay" --coverage "$output/coverage/coverage.npz" --bag-start "$bag_start" --source-trunks "$output/trunks.csv" --output "$output/scene.json")
scene_args+=(--trunk-min-observations "$trunk_min_observations")
[[ ${#route_window[@]} -eq 2 ]] && scene_args+=(--window "${route_window[@]}")

run_step python3 "$PROJECT_ROOT/Simulation/run.py" audit "$bag" --output "$output/audit" "${topic_args[@]}"
run_step python3 "$PROJECT_ROOT/Simulation/run.py" replay "$bag" "${replay_args[@]}" "${topic_args[@]}"
# Fail before reconstructing coverage if the replay has no usable tracks.
run_step python3 "$PROJECT_ROOT/Simulation/forest_lio/scripts/trunk_snapshot.py" \
    "$output/trunks.csv" --trunk-min-observations "$trunk_min_observations"
run_step python3 "$PROJECT_ROOT/Simulation/run.py" coverage "$output/replay/observations.bag" --output "$output/coverage"
run_step python3 "$PROJECT_ROOT/Simulation/run.py" prepare-scene "${scene_args[@]}"
printf '\nScene: %s/scene.json\nNext (run from project root):\n' "$output"
printf 'bash Simulation/start.sh short --scene %q --template-bag %q' "$output/scene.json" "$bag"
[[ -z "$lidar_topic" ]] || printf ' --template-topic %q' "$lidar_topic"
[[ "$trunk_min_observations" == 2 ]] || printf ' --trunk-min-observations %q' "$trunk_min_observations"
printf '\n'
