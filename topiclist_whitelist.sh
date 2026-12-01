#!/bin/bash
# 实飞诊断录制白名单。在任务启动前运行，任务结束后按 Ctrl+C 收尾。

UAV_ID="${UAV_ID:-1}"
BAG_DIR="${BAG_DIR:-$HOME/data}"
PREFIX="${PREFIX:-flight_$(date +%Y%m%d-%H%M%S)}"
MAX_SIZE="${MAX_SIZE:-4096}"  # 分包阈值（MB）
MIN_SPACE="${MIN_SPACE:-5G}"

uav="/uav${UAV_ID}"
planner="/uav_${UAV_ID}_ego_planner_node"

# 默认涵盖两种 Livox IP。显式设置 LIVOX_IP 时只订阅该 IP 的一对话题。
livox_ips=(192.168.2.174 192.168.2.181)
if [[ -n "${LIVOX_IP:-}" ]]; then
    livox_ips=("$LIVOX_IP")
fi

topics=()
for ip in "${livox_ips[@]}"; do
    livox_suffix="${ip//./_}"
    topics+=("$uav/livox/lidar_$livox_suffix" "$uav/livox/imu_$livox_suffix")
done

topics+=(
    # 定位对照
    "$uav/drone_Odom_high_freq"
    "$uav/mavros/local_position/odom"
    "$uav/frame_ready"
    /tf_static

    # EGO 回放输入及任务状态
    "$uav/world/cloud"
    "$uav/world/odom"
    "$uav/planning/mission_start"
    "$uav/planning/mission_stop"
    "$uav/planning/mission_ready"
    "$uav/planning/mission_state"

    # 从样条到 MAVROS 的指令链
    "$uav/planning/bspline"
    "$uav/planning/ego/traj_cmd"
    "$uav/prometheus/swarm_command"
    "$uav/world/setpoint_raw/local"
    "$uav/mavros/setpoint_raw/local"

    # 飞控反馈、测距、对时和诊断
    "$uav/prometheus/drone_state"
    "$uav/mavros/state"
    "$uav/mavros/extended_state"
    "$uav/mavros/manual_control/control"
    "$uav/mavros/timesync_status"
    "$uav/mavros/distance_sensor/tfmini_down"
    /rosout
    /diagnostics

    # 实际航点、全局参考和局部候选
    "$planner/goal_point"
    "$planner/global_list"
    "$planner/init_list"
)

mkdir -p -- "$BAG_DIR"
cd -- "$BAG_DIR"
printf '录制 %s 的 %d 个诊断话题到 %s/%s_*.bag（Ctrl+C 结束）\n' \
    "$uav" "${#topics[@]}" "$PWD" "$PREFIX"
exec rosbag record -b 256 --lz4 --split --size="$MAX_SIZE" -L "$MIN_SPACE" -O "$PREFIX" "${topics[@]}"
