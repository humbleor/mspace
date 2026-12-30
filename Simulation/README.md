# Mspace 森林仿真

本目录提供森林数据准备、传感器/LIO 轻量闭环和单机/多机 PX4/Gazebo 物理闭环。森林飞行链路为：

```text
森林 PCD → 模拟 Mid-360 / IMU → Fast-LIO2 → 状态估计 / PX4 EKF
    → EGO 规划 → 控制模块 / MAVROS → PX4 / Gazebo → 新的传感器数据
```

## 1. 目录与数据

```text
~/workspace/
├── mspace/                         # 本项目
│   ├── Simulation/
│   │   ├── start.sh                # 一键构建、测试和启动
│   │   ├── prepare_scene.sh        # 一键准备森林场景
│   │   ├── run.py                  # Python 工具入口
│   │   ├── forest_lio/             # 数据准备、传感器与轻量闭环
│   │   └── px4_forest/             # PX4/Gazebo 物理闭环
│   └── artifacts/
│       ├── forest_lio/             # 本地地图、覆盖、场景及离线结果
│       └── px4_forest/
│           ├── PX4-Autopilot/      # 隔离的 PX4 源码与构建
│           ├── plant_build/       # 本项目 Gazebo 物理接口插件
│           └── <本次运行目录>/     # 飞行日志与报告
├── PX4_Firmware/                   # 构建时使用的外部 PX4 Git 仓库
└── ws_livox/                       # 已构建的 Livox 驱动工作区
```

`artifacts/` 默认由 Git 忽略。Mid-360 模板 bag 需自行准备（实机 `topiclistOS0.sh` 默认录包到 `~/data/`；`start.sh` 不传 `--template-bag` 时的示例回退路径为 `~/bagfiles/yxb_20260208-104116.bag`）。

## 2. 环境与构建

使用 Ubuntu 20.04、ROS Noetic、Gazebo Classic 11 和 PX4 v1.13.2。需先安装 MAVROS、项目依赖和外部 Livox 驱动；WSL 打开 Gazebo/RViz 需要 WSLg 或 X Server。项目依赖见 [根目录说明](../README.md)，PX4 详细构建要求见 [PX4 模块说明](px4_forest/README.md)。

以下命令均在 Ubuntu/WSL Bash 中执行。尚无 PX4 源仓库时先获取：

```bash
cd ~/workspace
git clone --branch v1.13.2 --recursive \
  https://github.com/PX4/PX4-Autopilot.git PX4_Firmware
# 尚未安装 PX4 工具链时执行：
bash ~/workspace/PX4_Firmware/Tools/setup/ubuntu.sh --no-nuttx
```

当前构建固定提交为 `46a12a09bf11c8cbafc5ad905996645b4fe1a9df`。已有仓库时先核对版本，无需重复 clone。

```bash
cd ~/workspace/mspace
source /opt/ros/noetic/setup.bash
source ~/workspace/ws_livox/devel/setup.bash
./compile.sh                     # 检查最终汇总无失败
source devel/setup.bash
bash Simulation/start.sh build   # 构建隔离 PX4 和物理插件
```

PX4 源目录不同可设置 `PX4_SOURCE`；Livox 工作区不同可设置 `LIVOX_WORKSPACE`。日常运行使用 `artifacts/px4_forest/` 下的构建产物，无需每次重建。

## 3. 首次准备森林场景

已有有效场景、地图和覆盖文件时可跳过。首次使用或更换森林数据时，需要先完成 bag 审计、Fast-LIO2 回放、覆盖分析和场景生成。

场景准备入口一次接收一个 bag，仓库的合并脚本会按消息时间排序，保留原始文件。

```bash
python3 Scripts/merge_bags.py \
  -o ~/data/flight_20261129-132024_merged.bag \
  ~/data/flight_20261129-132024_*.bag
```

使用 [prepare_scene.sh](prepare_scene.sh) 一键完成四步，脚本自动加载 ROS、Livox 和项目环境；任何一步失败即停止，并拒绝覆盖非空输出目录：

```bash
cd ~/workspace/mspace
BAG="$HOME/data/<你的录包>.bag"
DATA="artifacts/forest_lio/scene_$(date +%Y%m%d_%H%M%S)"
bash Simulation/prepare_scene.sh --bag "$BAG" --output "$DATA"
```

`--bag` 为必填参数；不传 `--output` 时自动创建带时间和 PID 的输出目录。不传时间窗口时默认回放整段 bag 并用完整区间建图与提取场景；如需截取指定飞行段或更换雷达/IMU 话题，可按需追加可选参数（全部选项见 `bash Simulation/prepare_scene.sh --help`）：

| 可选参数 | 说明 |
| --- | --- |
| `--duration SECONDS` | 从首条原始雷达/IMU 记录起回放的时长（默认整段 bag） |
| `--map-window A B` | 仅积累 bag 起点后 `A～B` 秒的地图与观测（默认整段回放） |
| `--window A B` | 从 bag 起点后 `A～B` 秒的估计轨迹提取场景坐标系和参考目标（默认跟随 `--map-window` 或整段 bag） |
| `--lidar-topic` / `--imu-topic` | 指定非默认雷达或 IMU 话题（如 `/uav1/livox/lidar_192_168_2_174`） |
| `--trunk-min-observations N` | 生成场景前检查至少一个树干 ID 有 N 批观测（默认 2），打印的启动命令沿用该阈值 |
| `--rate NUMBER` | 回放倍速（默认 `0.5`） |

完成后打印 `scene.json` 路径和短程启动命令，不自动启动飞行。

场景文件引用生成的地图、覆盖文件和树干 CSV，移动数据时需同步核对路径。换 bag 还需核对话题与坐标；PX4 传感器模板默认取模板 bag 的 `/livox/lidar_192_168_2_181` 话题和 40～120 秒窗口，其他话题后缀用 `--template-topic` 指定，并可用 `--template-window START END` 改窗口（真实飞行常见 `/uav1/livox/lidar_192_168_2_174`）。详细工具用法见 [森林数据与 LIO 说明](forest_lio/README.md)。

### 树干模型来源

`prepare_scene.sh` 只回放一次原始雷达和 IMU。回放程序用 Fast-LIO2 配准点云累积 `$DATA/replay/forest_map.pcd`，同时由 Fast-LIO2 的 `TrunkMapper` 更新 `$DATA/trunks.csv`。脚本把 CSV 路径写入 `$DATA/scene.json` 的 `source_trunks`。`--map-window` 只限制点云和覆盖数据的积累区间，树干跟踪覆盖整个回放区间。

单机、多机和 `python3 Simulation/run.py forest-geometry` 都从 Fast-LIO2 CSV 构建圆柱。启动仿真时复用这批文件，只从模板 bag 读取扫描模式。缺少树干文件时请用原 bag 重新准备场景。坐标变换、接地延伸和观测阈值见[树干模型说明](px4_forest/docs/trunk_extraction.md)。

只有表头或没有 ID 达到阈值时，场景准备会停止，保留回放数据。需要纳入单次观测时，可在准备场景和后续启动或导出时都传入 `--trunk-min-observations 1`。该阈值不会写入 `scene.json`。单机 `--dry-run` 会按本次启动参数校验快照和在线导出路径。

## 4. 启动仿真

### 单机 PX4 SITL

在项目根目录执行。从上一节取得 `DATA` 和 `BAG` 后，按需选择一个模式：

```bash
SCENE="$DATA/scene.json"
bash Simulation/start.sh short --scene "$SCENE" --template-bag "$BAG" # 起飞 + 场景首个目标，90 秒
bash Simulation/start.sh small --scene "$SCENE" --template-bag "$BAG" # 6 点网格，180 秒
bash Simulation/start.sh full  --scene "$SCENE" --template-bag "$BAG" # 16 点网格，600 秒
```

使用自定义雷达话题启动已有场景：

```bash
cd ~/workspace/mspace
SCENE="artifacts/forest_lio/<你的场景目录>/scene.json"
BAG="$HOME/data/<你的模板>.bag"

bash Simulation/start.sh full \
  --scene "$SCENE" \
  --template-bag "$BAG" \
  --template-topic /uav1/livox/lidar_192_168_2_174 \
  --speed 0.5
```

换终端后重新设置 `SCENE` 和 `BAG`。脚本会自动加载 ROS、Livox 和项目环境。可在单机命令末尾加 `--dry-run` 检查输入，不启动进程。不传场景和 bag 时才使用默认路径 `artifacts/forest_lio/route_125_155.json` 和 `~/bagfiles/yxb_20260208-104116.bag`，缺失时不会自动生成；省略模式等同于 `full`。

`full`、`small`、`short` 默认启用 `world-frame`，Python `px4 run --stage forest` 入口也默认开启；多机森林仿真始终使用该链路。起飞前等待坐标初始化就绪。`hover` 保持独立飞控测试，不启用 LIO 坐标适配。

默认打开 Gazebo + RViz，以 0.5 倍速运行；时限按仿真时间计算。成功后暂停并保留窗口，查看完成后关闭窗口或按 Ctrl+C，等待结果保存和进程清理。

其他常用命令：

```bash
bash Simulation/start.sh hover           # 仅 PX4/Gazebo 悬停诊断
bash Simulation/start.sh test            # 自动化检查
bash Simulation/start.sh full --headless # 无窗口运行，使用默认场景
bash Simulation/start.sh --help          # 查看全部选项
```

`--scene`、`--template-bag`、`--template-topic`、`--template-window` 可用于指定森林数据，`--speed` 调整倍速，`--output` 指定新的空输出目录。完整网格配置见 [grid_route.json](px4_forest/config/grid_route.json)。建议先通过短程和小网格，再运行完整任务。

完整历史测试需要本地 `tests/` 目录；仓库随代码提供的 PX4 检查，可在加载 ROS 和项目环境后用 `python3 Simulation/run.py px4 test` 运行。

### 多机 PX4 SITL

用上面设置的 `SCENE`、`BAG` 启动共享世界（`--fleet` 省略时默认使用 `Simulation/px4_forest/config/fleet_two.json`），再按需扩展机数：

```bash
bash Simulation/start.sh swarm \
  --scene "$SCENE" --template-bag "$BAG" \
  --output "artifacts/px4_forest/two_forest_$(date +%Y%m%d_%H%M%S)" --duration 180 --speed 0.25
```

加 `--use-bridge` 可使用 TCP 前驱链与 UDP 单机轨迹，不加则走 ROS 直连。每次运行的端口写入 `manifest.json`。

`--use-bridge` 用于 forest 阶段；hover 不启动 EGO，传入该组合会报错。桥只承载轨迹，状态/readiness 等仍使用本次共享 ROS Master 下的话题。

双机示例 [fleet_two.json](px4_forest/config/fleet_two.json) 起点为 `[-4, 0, 0, 0]` / `[-3.5, -1.5, 0, π/2]`（同区域交叉分层 `world` 网格，启用 `strict_grid_tracking: true`），三机示例 [fleet_three.json](px4_forest/config/fleet_three.json) 为 `[-2, 0, 0, 0]` / `[-2, 3, 0, 0]` / `[-2, -4, 0, 0]`（追加 `--fleet Simulation/px4_forest/config/fleet_three.json` 即可启动）。每机 `grid` 使用 `box_x / box_y / box_z`（向下兼容 `x / y / z`）与 `frame: "local"`（按 `initial` 平移，要求 `yaw = 0`）或 `"world"` 自动生成航点，也可改用显式 `goals`，两者二选一。

单机与多机森林模式启动时均会自动根据点云生成 CSF 视觉地形网格并向下延伸补齐 Mid-360 盲区内的接地树干段（`trunk_ground`，参与物理碰撞）；多机森林模式默认在各机 `z = 0` 出生点脚下清理 `r <= 0.55 m, z <= 0.35 m` 的低矮草皮点以防雷达被地面面元遮挡（不动 `z > 0.35 m` 障碍物，可用 `--no-clear-takeoff-pads` 关闭）。多机入口默认同时启动 RViz 和 Gazebo，可用 `--gui gazebo` / `--gui rviz` 只开一个窗口，或 `--gui none` 无窗口运行；每机独立雷达/IMU、LIO、MAVROS 和规划控制链。配置、坐标、速度、验收与验证边界见 [多机说明](px4_forest/docs/fleet.md)。

## 5. 查看结果

单机 PX4 仿真固定使用本机 ROS Master `127.0.0.1:41887`；端口被占用时启动会报错，不会切换端口或停止占用进程。多机仿真仍自动分配端口，以本次输出目录 `manifest.json` 的 `ports.ros` 为准。在同一台机器的另一终端查看单机话题，无需另开 `roscore`：

```bash
source ~/workspace/mspace/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:41887

rostopic list
```

启动终端会打印本次输出目录，默认位于 `artifacts/px4_forest/<模式>_<时间>_<PID>/`。运行结束后在本地查看：

| 文件 | 内容 |
| --- | --- |
| `result.json` | 本次状态、错误、目标到达和碰撞验收结果 |
| `report.md`、`flight.png` | 自动生成的报告和轨迹图 |
| `requested_waypoint_evidence.json` | 原请求航点的顺序到达检查 |
| `cleanup.json` | 进程清理结果 |
| `navigation.log`、`px4.log`、`mavros.log` | 定位、规划、控制和飞控日志 |

以本次 `result.json` 的 `status` 和 `errors` 判断是否通过，同时检查碰撞、接触和清理结果。历史导航通过记录不能替代当前配置的运行结果。

任务完成前 Ctrl+C 会记为中断失败。若需从另一终端清理指定实验，先把 `RUN` 设为该实验的实际输出目录，再执行：

```bash
python3 Simulation/run.py px4 stop --output "$RUN" --dry-run
python3 Simulation/run.py px4 stop --output "$RUN"
```

清理完成时，`cleanup.json` 应为 `status=complete`、`remaining=[]`。

## 进一步说明

- [森林数据、传感器与轻量闭环](forest_lio/README.md)
- [PX4 构建与运行参数](px4_forest/README.md)
- [验证结果与适用边界](px4_forest/docs/validation.md)
- [原模块接入方式](px4_forest/docs/module_alignment.md)
- [森林物理碰撞](px4_forest/docs/forest_physical_collision.md)

已提供配置驱动的多机 PX4 SITL 入口；具体机数、航线和协同能力须以当前运行结果验证。实体飞控 HIL 尚未验证。森林点云及简化碰撞几何受原始观测覆盖限制。
