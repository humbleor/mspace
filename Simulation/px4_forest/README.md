# PX4 森林闭环仿真

实跑结果、性能剖析和验证边界见 [验证报告](docs/validation.md)。

仿真地图按任务与规划余量自动生成；已验证的完整网格为 96×64×10 m。分辨率和膨胀参数沿用实机模板。见 [规划地图内存](docs/map_memory.md)。

森林入口包含 [独立距离验收](docs/collision_acceptance.md) 与 [森林物理碰撞](docs/forest_physical_collision.md)：名义距离读取 EGO 实际参数；拟合树干及通过支撑筛选的连接枝段接入 Iris 真实接触，接触即判失败。雷达仍使用完整 PCD，未拟合的几何仍是覆盖限制。

树干提取采用[多尺度覆盖补检](docs/trunk_extraction.md)，保留无地面证据但有实测支撑的树段，按稀疏程度调整法线筛选、跨尺度去重并记录候选诊断；支持倾斜、弯曲分段和有限地面补全，不输出独立短段。也可用在线 `TrunkMapper` 的树干参数生成碰撞几何：推荐真实 bag 回放 `--trunk-dump` 产 CSV，`geometry_from_trunks.py --transform-from-source` 转到场景系，再 `--forest-geometry` 或 `--trunk-params --trunk-from-source` 加载；具体见同一文档的“在线感知结果驱动”。森林阶段同时用纯 NumPy 布料模拟滤波（CSF）从局部 PCD 分割地面并生成纯视觉林地起伏地形网格（`forest_terrain_visual`，不参与物理碰撞、保留 `z=0` 物理起降平面），并对未接地的在线树干按 CSF 局部地面自动做有界接地延拓（`trunk_ground`，浅棕色半透明显示并启用物理接触保护，与深棕色实测段区分）。RViz 采用浅灰背景与 CloudCompare 风格 Height Ramp 高度渐变着色展示林下点云。

入口在 `Simulation/px4_forest/`，传感器渲染与森林场景数据继续复用 `Simulation/forest_lio/`。

链路：模拟 Mid-360/IMU → 原 Fast-LIO2 → 原 swarm_estimator → MAVROS 外部位姿 → PX4 EKF；PX4 里程计和 LIO 点云进入原 EGO，轨迹经原 traj_server、ego_traj_to_cmd 和 swarm_controller 发送给 MAVROS/PX4，Gazebo 更新真实模拟运动。复用 Modules 的实机 launch 模板及参数，接入细节见 [原模块接入约定](docs/module_alignment.md)。

单机森林仿真对 `box/step` 网格默认使用 EGO 连续全局穿点规划（`planGlobalTrajWaypoints`，中间航点不减速悬停，保留水平优先与 `[mission_z, 4.0m]` 有界向上避障）；Gazebo 真值按序复核各航点通过与终点 3 秒稳定悬停，结果写入 `continuous_waypoint_evidence.json`。如需旧版逐段停靠横截面验收可显式传入 `--scan-segments`（启用 `fsm/scan_segment_tracking`，结果写入 `scan_segment_evidence.json`）；普通预设路线使用 `fsm/strict_waypoint_tracking` 逐点验收。碰撞与净空继续单独验收。

这是 **PX4 SITL 软件飞控在环**。实体飞控硬件在环需要另接飞控并适配 HIL 通信，当前没有完成该部分。

## 一键运行

从任意目录执行项目内的 `Simulation/start.sh`，脚本自动切换到项目根目录并加载环境。默认完整网格：`bash Simulation/start.sh`；六点：`bash Simulation/start.sh small`；短程：`bash Simulation/start.sh short`。选项与离线准备流程见 [统一说明](../README.md)。

按 Ctrl+C 后入口会等待本次 PX4、RViz 和 ROS 后代进程清理，再保存报告；等到 Process cleanup: complete 和提示符返回。旧残留可用 python3 Simulation/run.py px4 stop --output "$RUN" 按目录清理，方法和验证见 [退出与清理](docs/process_cleanup.md)。

## 环境与构建

Ubuntu 20.04、ROS Noetic、Gazebo Classic 11。使用本机 PX4 v1.13.2 的兼容组合，不代表最新 PX4 推荐环境。构建脚本克隆已提交代码到项目 artifacts，原 PX4 工作区的未提交修改不会被复制或改变。

在项目根目录：

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/ws_livox/devel/setup.bash
source devel/setup.bash
python3 Simulation/run.py px4 build --source ~/workspace/PX4_Firmware
python3 Simulation/run.py px4 test
```

依赖包括 Gazebo 开发库、PX4 SITL 工具链、jinja2/empy/genmsg、ROS MAVROS、numpy/scipy/matplotlib/yaml。子模块缺少缓存时需网络下载。脚本默认并行 2 个编译任务，原生传感器插件以 1 个任务构建。

## 运行

输出目录必须为空，结束时只清理本次启动的进程。单机 ROS Master 固定为 `127.0.0.1:41887`，同一台机器不能同时启动两个单机实例；端口被占用时启动报错。Gazebo 和 MAVLink 端口仍自动分配，PX4 instance 默认 20。

先验证原生 PX4 悬停（该阶段保留 GPS，只验证飞控/动力学链路）：

```bash
python3 Simulation/run.py px4 run --stage hover \
  --output artifacts/px4_forest/my_hover --duration 40 --speed .5
```

森林阶段删除 GPS 插件，禁用 Gazebo 真值位姿 MAVLink 输出，设置 EKF2_AID_MASK=24（外部位置和航向）及 EKF2_HGT_MODE=3（外部高度）。导航输入来自 Fast-LIO2：

```bash
python3 Simulation/run.py px4 run --stage forest \
  --scene artifacts/forest_lio/route_125_155.json \
  --output artifacts/px4_forest/my_forest --speed .25 --duration 120 --keep-open
python3 Simulation/run.py px4 report artifacts/px4_forest/my_forest
```

### 公共坐标（world 模式）

森林阶段默认开启 `world-frame`（显式传入 `--world-frame` 仍兼容），把三个 Modules 入口绑定到 `swarm_frame_adapter`：Fast-LIO2 输出 `uav1/lio_init`，MAVROS 本地 frame 改为 `uav1/fcu_local`，控制器的 setpoint 经适配节点逆变换后下发。仿真地面站在 `/uav1/frame_ready` 为 true 前不发送起飞命令：

```bash
python3 Simulation/run.py px4 run --stage forest \
  --scene artifacts/forest_lio/route_125_155.json \
  --output artifacts/px4_forest/world_single --speed .5 --duration 90 --headless \
  --goals 1 --world-frame
```

运行目录额外生成 `world_frame_evidence.json`，校验四项不依赖适配节点自述证据的性质：固定变换刚性、初始锚点、world↔FCU 指令往返、world 点云对物理地图的对齐不劣于未变换点云。任一项不过（`passed=false`）则整次运行为 failed。森林阶段默认启用；hover 阶段不使用该适配链路。该设置影响三个 Modules 入口和生成的 MAVROS 配置；具体接线和实测结果见 [原模块接入约定](docs/module_alignment.md) 与 [WORLD_FRAME.md](../../Modules/swarm_control/WORLD_FRAME.md)。

### 按 generateWps 生成完整网格路线

使用 config/grid_route.json 配置 x/y/z 各自的 min、max、step。当前配置对应 x=0..32、y=0..16、z=2，step_X=8、step_Y=8、step_Z=2，waypointDistriFlag=0、grid_direction=0。生成 15 个目标，另加独立起飞点：

```bash
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=4
python3 Simulation/run.py px4 run --stage forest \
  --scene artifacts/forest_lio/route_125_155.json \
  --waypoints Simulation/px4_forest/config/grid_route.json \
  --output artifacts/px4_forest/my_grid_route \
  --duration 600 --speed .5 --keep-open
```

不传 --goals 就执行全部生成目标。duration 是仿真时间上限，不是墙钟秒数；目标距离较长时需为原模板 0.6 m/s 的规划速度与避障留出时间。倍速是时间推进速度，与无人机的规划飞行速度不同。0.1 倍速用于低负载复验，并非必须；更高倍速若传感器积压超过限度会如实失败。

这些坐标使用 RViz 的局部 world，z 是相对初始机体位置的高度，传入 2 就是 2 米，不再叠加 takeoff-height。scene 仍提供森林地图、覆盖证据及坐标变换；--waypoints 覆盖 scene 的参考轨迹目标。

网格任务使用原 EGO flight_type=3，原 C++ generateWps 负责生成和调度全部目标。waypoints.py 只用于配置校验、显示和结果对照，测试会编译原函数逐点对照。网格不接受 --goals；scene 路线使用原 PRESET_TARGET（flight_type=2），可用 --goals 做短程验证。

输出保存 waypoint_config.json、route_goals.json、module_alignment.json、module_params.json 和 graph.json。goals 保留原请求目标，accepted_goals 记录原 EGO 自身重定位标记；运行器不选择替代点。两者偏移会写入报告。当前 (24,0,2) 邻近地图障碍，整条路线能否通过以实跑结果为准。旧入口的通过记录不能作为本次接入的证据；当前严格模式六目标与 15 点网格双窗口实跑均通过，证据见 [验证报告](docs/validation.md)。

### 图形窗口

默认 `--gui both` 自动启动 Gazebo 和 RViz，使用本次 ROS / Gazebo Master 的独立端口。图形模式需要 DISPLAY 或 WAYLAND_DISPLAY；无显示环境使用 `--headless`（等同 `--gui none`）。也可单独选择 `--gui gazebo` 或 `--gui rviz`。

- Gazebo：官方 Iris 机体、电机响应、地面，以及默认启用的拟合树干/矮干/粗枝碰撞圆柱。--keep-contact-open 可在接触时暂停保留现场。
- RViz：森林静态地图、LIO 实时点云、EGO 轨迹和目标；蓝色物理轨迹、橙色 LIO 轨迹、绿色 PX4 估计轨迹，以及机体姿态和飞控模式。默认配置为 `config/forest.rviz`，Fixed Frame 为 `world`。
- `--keep-open`：任务成功后暂停物理并保留窗口，关闭窗口或 Ctrl+C 后保存结果并清理本次进程；失败仍立即退出。查看保留窗口期间，仿真时钟停止。

可视化由独立只读观察进程发布。静态地图展示最多 20 万点，雷达仍对完整森林几何做逐点射线查询；显示抽稀不改变传感器输入。真值轨迹只供显示和评估。关闭单个窗口不停止飞行；窗口异常退出会记录到 `result.json.visualization.failed_windows`。

`--goals 1` 只测试起飞及第一个森林目标。`--speed` 是仿真时间与墙钟时间比例，降速不会重复点云或使用陈旧遮挡结果。每条射线按该点时间的实际位姿查询静态世界 BVH；超过传感器积压限度直接判失败。机体 IMU 输出为物理比力、单位 g，与现有 Mid-360 Fast-LIO2 配置一致。

慢速仿真会拉长墙钟等待时间：0.1 倍速时，初始化等待 8 秒仿真时间约需 80 秒墙钟时间，再经过切换模式与解锁。运行器在输出目录生成独立 MAVROS 配置，心跳墙钟超时为 max(10, 3 / speed) 秒；实际值保存在 mavros_config.yaml。每次生成的 PX4 rcS 使用明确的 bc 小数精度，避免 0.1 × 0.5 被截为零，保持原有超时随倍速缩放的含义；COM_OF_LOSS_T 在验收时实际读取，零值会判失败。没有改动外部 PX4 工作区或关闭 OFFBOARD 保护。

仿真不连接遥控器，因此仅在本次运行的 PX4 参数副本中设置 COM_RC_IN_MODE=4、COM_RCL_EXCEPT=4，允许 OFFBOARD 不因遥控器缺席触发保护。OFFBOARD 指令超时保护与解锁前状态检查仍保留；这组设置不要直接复制到实机。

森林原始地图坐标依据 scene 的平移和旋转转换到导航局部坐标。起飞后进入原采集高度；物理真值仅用于生成传感器与离线评估。每次运行保留参数、状态变化、话题订阅审计、点云帧统计、物理/LIO/PX4 轨迹、IMU、PX4 ULog 和各进程日志。

## 验证边界

- 原始 PCD 影响雷达测量，拟合圆柱参与刚性接触；低支撑/未识别几何和部分枝叶仍没有实体碰撞，木材响应未标定。
- Iris 动力学和 IMU 尚未用你的机体、推力曲线、真实振动标定。
- 地图未观测区域不能作为已知自由空间，覆盖证据仍只用于评估。
- 当前入口为单机；不宣称多机闭环或实体飞控 HIL 已验证。`--world-frame` 只能证明单机 world 链路的固定变换、指令往返与点云一致性，不能证明两机坐标统一。
- `result.json` 状态为 ok 才代表该次验收通过；有日志不代表成功。

官方参考：[Gazebo SITL](https://docs.px4.io/v1.13/en/simulation/gazebo)、[外部位姿融合](https://docs.px4.io/v1.13/en/ros/external_position_estimation)、[MAVROS OFFBOARD](https://docs.px4.io/v1.13/en/ros/mavros_offboard_python)。


## 多机共享世界

新增 `python3 Simulation/run.py px4 swarm --fleet CONFIG --output RUN`，以及加载环境的 `bash Simulation/start.sh swarm ...`。配置驱动 N 个独立 PX4、模拟雷达/IMU 和导航链路，共享森林与时钟；双机/三机示例和验收限制见 [多机说明](docs/fleet.md)。原 `px4 run` 单机入口继续保留。

## OFFBOARD 任务交接

单机和多机运行器均使用实机共享的任务门控，控制与规划 launch 同时启用 `enable_mission_gate`。运行器保留原生自动 OFFBOARD 起飞，门控等待爬升稳定后捕获保持位姿，再显式启动 EGO；不再独立发布延时 `/traj_start_trigger`。任务航向仍按 EGO 轨迹前方生成。

单机结果的 `mission_handover_events`、多机各机结果的同名事件记录 waiting → holding → planning → running；blocked 会使验证失败。详见 [交接接口与中断行为](../../Modules/swarm_control/MISSION_HANDOVER.md)。自动起飞仿真不等于人工 Position 起飞交接或实机航向问题已验证。

等高网格的全局参考已采用“接管状态到首点减速、再接网格巡航”的两段拼接，详见上述交接说明。该行为来自共享规划模块，并非仿真专用高度修正，也不构成全程限高。
