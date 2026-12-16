# 共享森林中的多机 PX4 SITL

使用一个 Gazebo 世界、一个私有 ROS Master 和一个仿真时钟。每机独立运行 PX4、MAVROS、Mid-360/IMU、Fast-LIO2、公共坐标适配器、EGO 和控制模块。静态森林 PCD/BVH、树木碰撞几何与实验生命周期共享。

## 构建与启动

命令在项目根目录的 Ubuntu/WSL Bash 中执行。沿用既有 ROS/Livox/项目构建环境；修改物理插件后运行：

```bash
bash Simulation/start.sh build
```

先双机物理悬停，再执行森林网格任务：

```bash
bash Simulation/start.sh swarm \
  --fleet Simulation/px4_forest/config/fleet_two.json \
  --stage hover --duration 45 --speed .5 \
  --output "artifacts/px4_forest/two_hover_$(date +%Y%m%d_%H%M%S)"

bash Simulation/start.sh swarm \
  --fleet Simulation/px4_forest/config/fleet_two.json \
  --scene artifacts/forest_lio/flight_20261129-132024/original_start_grid/scene.json \
  --use-bridge --tree-drift-shadow --duration 300 --speed .25 \
  --output "artifacts/px4_forest/two_forest_$(date +%Y%m%d_%H%M%S)"
```

默认同时启动 RViz 和 Gazebo：RViz 显示共享森林、各机世界坐标里程计、点云及规划轨迹，Gazebo 显示物理世界。可用 `--gui gazebo` / `--gui rviz` 只开一个窗口，`--gui none` 无窗口运行；`--keep-open` 在任务稳定完成后暂停并保留窗口。多机入口自己生成 `report.md`，无需调用单机报告工具。

悬停模式保留 GPS，仅诊断双 PX4、MAVROS 与动力学，不启动 LIO/EGO，不代表 GNSS 拒止导航验收。森林模式移除 GPS，并禁止 Gazebo 向 PX4 注入真值外部位姿。

## 启动进度、缓存与 RViz 配置

终端会逐阶段打印 `[startup +Xs]`：模型/导航配置、PCD 读取、法向量/BVH、扫描模板、几何缓存/提取、ROS Master、PX4/Gazebo 后端、窗口、MAVROS 就绪、树木模型和导航启动。每阶段的墙钟耗时及失败状态写入本次输出目录的 `startup_timing.json`，结果报告也保留这些记录。`--speed` 只控制仿真倍率，不加速预处理。

树木几何默认缓存在 `artifacts/px4_forest/geometry_cache/`。缓存键包含变换后点云内容、提取参数、几何格式与提取算法源码哈希；不匹配或损坏会重新生成，写入使用原子替换。已有运行只有带匹配的 `geometry_cache.json` 来源证明（算法及几何内容哈希）时才自动复用；旧版没有来源证明的文件不自动导入。`--forest-geometry PATH` 仍可显式指定同地图几何，但不会把显式覆盖提升为默认缓存。当前运行的 `geometry_cache.json` 记录来源，`forest_geometry.json` 保留实际使用的几何。

RViz/Gazebo 窗口在后端进程启动后立即打开，早于 MAVROS 就绪检查、树木模型加载和导航启动，因此刚打开时可能暂时没有树木或飞机点云。地图/BVH/扫描模板等预处理仍在后端启动前完成。首次无可信缓存仍需提取几何，后续匹配运行跳过提取。

多机可视化默认直接加载固定 3 机配置 `Simulation/px4_forest/config/fleet.rviz`（运行 1～3 机时直接复用且不再覆写该文件，也不在输出目录生成冗余副本；仅当机数超出该配置涵盖范围如 4 机及以上时，才在 `<本次输出目录>/fleet.rviz` 动态生成完整显示配置）。RViz 进程已连接本次私有 ROS Master，另开 RViz 时也需使用该目录 `manifest.json` 中的 ROS Master 端口。

航点显示使用每机 `/sim/view/uavN/goals`（MarkerArray，锁存完整原请求航点）。UAV1 为黄色、UAV2 为蓝色，颜色与各机点云/里程计保持一致；显示副本不修改规划器目标。里程计 `Keep=1`，仅保留最新箭头，规划轨迹仍独立显示。

### 坐标就绪撤销

`frame alignment lost` 表示适配器将 `/uavN/frame_ready` 置为 false；具体原因看本机 `navigation.log` 的 `Frame alignment INVALID`。运行 `two_forest_20261102_015154` 在仿真时间 43.004 秒记录：LIO age=0.184s、FCU age=0.004s，时间戳 skew=-0.18s 超出 `max_source_skew=0.15s`，触发锁存失效。两路 source age 尚未超过 0.5s；该记录证明时间戳不同步，尚不能单凭它归因为坐标跳变或某个线程故障。保护阈值未放宽。降低倍率到 `.25` 可用于检查负载影响，但不能保证解决定位或航线问题。

### 物理接触报错

`physical contact at ...: A <-> B` 表示 Gazebo 报告了实体接触，程序保留失败并退出；不是普通启动异常。查看 `uavN/contacts.json` 可区分树木与机间接触，`pair_separation.json` 单独记录机间间距。

`two_forest_20261102_013846` 的首次接触为仿真时间 39.472 秒，UAV1 `rotor_0` 与 `trunk_0001` 接触，机间间距检查通过。该次 UAV1 的名义 PCD 径向净空检查通过，但真实转子/拟合树干接触失败，两者模型不同；不能据此把该网格视为可安全飞行。此次启动改进没有修改规划器、碰撞模型或该失败判定，森林路线闭环验证仍未通过。

## 三机及更多飞机

三机使用同一个命令，更换配置：

```bash
bash Simulation/start.sh swarm \
  --fleet Simulation/px4_forest/config/fleet_three.json \
  --duration 150 --speed .25 \
  --output artifacts/px4_forest/my_three_forest
```

也可仅生成资源检查编号和接口：

```bash
bash Simulation/start.sh swarm \
  --fleet Simulation/px4_forest/config/fleet_three.json \
  --output artifacts/px4_forest/my_three_prepared --prepare-only
```

配置中的每条记录形如：

```json
{
  "uav_id": 2,
  "instance": 21,
  "initial": [1.5, 2.0, 0.0, 0.0],
  "goals": [[2.5, 2.0, 1.5]]
}
```

- `uav_id`：当前 EGO 前序轨迹协议要求从 1 连续编号；最多接受 50 条配置，与坐标适配器编号范围一致。这是输入限制，不是已验证的运行规模。
- `instance`：每机唯一，范围 0..253。固定 PX4 v1.13.2 使用 `MAV_SYS_ID=instance+1`，MAVROS target_system 随之配置。
- `initial`：公共 forest world 下的 x/y/z/yaw，单位米和弧度。当前适配器要求 z=0、水平静止初始化；起始相对位置和航向视为已知配置。
- `goals`：公共 world 中的原请求航点，各机可不同；非空且高度至少 0.5 米。森林任务实际起飞高度为 1.2 米。
- `grid`：与 `goals` 二选一，按本机范围和步长自动生成网格，使用 EGO 原生 `flight_type=3 / generateWps`。两者同时填写会报错。每机最多 300 个网格航点，与原生 EGO 数组容量一致。
- 出生间距至少 1.2 米，且应满足 `--minimum-separation`；更换场景时必须重新选择出生点和航线。双机交叉航线示例使用上面命令中指定的森林场景。
- 增加飞机只需追加记录，无需复制运行器或改写按 UAV 编号分支的代码。CPU、内存和实际传感器积压决定可运行规模。

### 每机独立网格

双机示例 `fleet_two.json` 在同一区域布置两组蛇形扫描线。UAV1 从 `[-4, 0, 0, 0]` 起飞，沿 X 往返。UAV2 从 `[-3.5, -1.5, 0, 1.5707963267948966]` 起飞，沿 Y 往返。俯视图中横向和纵向各 3 条扫描线，共有 9 个设计交点。扫描高度相差 1.5 米，实际最小机间距离以 `pair_separation.json` 为准。

| 飞机 | grid_direction | X 范围 / 步长 (m) | Y 范围 / 步长 (m) | Z (m) | 网格航点 |
| --- | --- | --- | --- | --- | --- |
| UAV1 | 0 | -4 至 3 / 3.5 | 0 至 6 / 3 | 2 | 9 |
| UAV2 | 1 | -3.5 至 2.5 / 3 | -1.5 至 7.5 / 4.5 | 3.5 | 9 |

- 示例在每架飞机的 `grid` 同级设置 `"strict_grid_tracking": true`，启用 EGO 的 `strict_waypoint_tracking`。仍由原生网格生成器产生航点，按顺序逐点规划，减少在相邻扫描线之间提前转弯。验收分别检查定位和物理轨迹是否按序进入每个原始航点的 0.5 米范围。其他网格省略该字段时仍执行连续轨迹。
- `grid.frame="world"` 使用共享森林绝对坐标，网格边界不再叠加起点。初始偏航单位为弧度，控制机头朝向。只需改变扫描方向时，调整 `grid_direction` 即可。
- `grid.frame="local"` 只支持起点平移，要求初始偏航为零。EGO 按世界坐标轴生成网格。若需非零初始偏航，请给出 `world` 网格和绝对范围。
- `waypointDistriFlag` 仅支持 0。`grid_direction=0` 沿 X 折返、Y 推进，1 沿 Y 折返、X 推进。每轴要求有限的 `min<=max` 和 `step>0`，高度至少 0.5 米。非整除边界沿用原生生成器的顺序。
- 每机起飞至 1.2 米后触发网格。用 `--prepare-only` 检查 `uavN/route_goals.json` 和 launch。首个航点为起飞点，全程每机共 10 个航点。更换地图后需重新核对起点、航线和高度。运行上面的示例时显式指定 `--scene`，仿真器的默认场景路径不同。

## 坐标和传感器

森林 PCD 和碰撞几何使用同一个 forest world。Gazebo 物理坐标到 forest world 只有一个共享平移，由静止初始物理布置与配置的一致性检查确定。每机雷达从自己的物理位姿历史渲染，不能各自减去出生位置后去同一原点取样。

导航输入仅为每机模拟雷达/IMU及自身估计：
`/sim/uavN/mid360/lidar`、`/sim/uavN/mid360/imu`。
真值 `/sim/uavN/plant/odom` 仅用于传感器生成与独立评估。

每机 LIO 输出保留自己的 `uavN/lio_init`，MAVROS 使用 `uavN/fcu_local`；适配器将点云和状态转换到公共 `world`，并将 world 控制指令逆变换到 FCU。模型、TF、LIO 参数、日志和 PCD 输出均按飞机区分。

默认模式中，EGO 在同一个 ROS Master 内通过 `/broadcast_bspline` 与前序 `/uavN/planning/swarm_trajs` 直连。各机完成坐标初始化和起飞后，由现有 mission gate 分别触发规划。

### 可选 TCP/UDP 通信桥

森林阶段追加 `--use-bridge`：

```bash
bash Simulation/start.sh swarm \
  --fleet Simulation/px4_forest/config/fleet_two.json \
  --scene artifacts/forest_lio/flight_20261129-132024/original_start_grid/scene.json \
  --use-bridge --gui none --duration 300 --speed .25 \
  --output "artifacts/px4_forest/two_bridge_$(date +%Y%m%d_%H%M%S)"
```

- 每机仍运行同一套 PX4、MAVROS、LIO、坐标适配与控制器，仅切换 EGO 的轨迹收发；桥使用当前 MSB2 线格式，不是尚未实现的新 MSB/全互联协议。
- 自动分配每机独立的 TCP/UDP 端口，TCP 按 `1→2→...` 连接下一跳。UDP 发往所有其他机的本地端口，模拟同网段广播，不依赖 localhost 广播或共享 UDP 端口。配置机数不限于两机，实际容量仍须测试。
- `manifest.json` 保留开关和端口，`uavN/module_alignment.json` 保留 communication 配置，`uavN/modules.launch` 启动本机桥；桥日志随 `navigation.log` 保存。
- 每机诊断在 `/uavN/bridge/diagnostics`。另外终点审计将实际 RX 的每来源 UDP 条数及 TCP 前驱链条数写入 `graph.json/bridge_traffic`，与 EGO 是否接受区分。
- 图审计要求 TX/RX 发布者和订阅者正确，并拒绝 `/broadcast_bspline` 或原前驱话题的规划器直连旁路；不能仅凭端口存在通过验收。
- 可先加 `--prepare-only` 检查双机/三机生成配置；该模式不会启动飞行进程或证明收发成功。`--stage hover --use-bridge` 不支持，因为 hover 不启动规划链。
- 仍共享 ROS Master；桥只迁移轨迹，不迁移 DroneState/readiness、命令、TF 或树检测。原 EGO 0.25 s UDP 起始时间门限及失联动作未改，弱网、延迟和完整任务验收以本次结果为准。


### 双机树干漂移旁路评估

在双机森林阶段追加 `--tree-drift-shadow`。Fast-LIO2 提取的树干先按各机启动时的 TF 换算到规划坐标，再送入独立的树干匹配话题。旁路在邻机轨迹到达时取最近的有效变换，在相同仿真时刻比较原始和修正样条。自身位置采用同一时刻的 Gazebo 真值作为评分参考。

仅启用该旁路时，双机仿真为各机设置 `/uavN/tree_trunks/radial_tolerance_m=0.045`。森林 PCD 渲染的树干表面有起伏，原有 0.025 米阈值可能使圆柱内点比例过低。拟合 RMS 上限随容差调整为 0.027 米，单树仍要求至少 60% 内点，旁路仍要求每条轨迹至少有两批观测。实机和其他入口的默认阈值不变。放宽拟合可能产生重复或错误地标，不能把确认轨迹数当作真实树木数量。

配准默认按距离选取一对一树对，至少需要 4 对（在 3 顶点种子三角形外至少再有 1 棵独立树干佐证，构造三角形默认使用 `triangle_knn=7`）。Fast-LIO2 树干的 3D 轴向（`axis_x/y/z`）会随 `TreeDetection` 保留并按 TF/注入偏航同步旋转；配准在两机观测段的共同重叠高度处评估倾斜树干的 XY，避免分层飞行下 `z_base` 高度差引入系统偏移。首次发布和突变都需要两组配准结果相互确认，平移差上限 0.20 米，偏航差上限 3°。两机树干时间戳必须都向前推进，历史有效期为 6 秒。短时重叠或仅有 3 棵共视树时不会输出配准。

排查无配准时，先在 `tree_drift_shadow.json` 里看每机的 `fast_lio_trunk_inputs`。若 `snapshots` 大于零而 `max_cylinders` 为零，说明收到的圆柱数组一直为空。若有圆柱但 `max_confirmed` 为零，检查跨批关联。两机都有确认树干后，再检查 `tree_snapshots`、`accepted_registration_updates` 和 `paired_samples`。两机各有三棵树也未必是三棵共同观测的树。

```bash
bash Simulation/start.sh swarm --fleet Simulation/px4_forest/config/fleet_two.json \
  --scene "$SCENE" --output "$OUTPUT" --gui none --use-bridge \
  --tree-drift-shadow --duration 300 --speed .25
```

将 `SCENE` 指向已有的森林场景 JSON，将 `OUTPUT` 指向空的输出目录。零注入运行后，可用另一个空目录追加 `--tree-shadow-drift 0.2 0.1 3`，给 UAV2 的旁路树干与样条副本同时施加 XY 平移（米）和偏航（度）。

`tree_drift_shadow.json` 记录每个方向的配准覆盖率、成对误差 RMSE/P95/最大值、最小间距和危险接近漏报。阈值沿用本轮 `--minimum-separation`。`tree_drift_shadow.csv` 保存各评分时刻的原始和修正结果。只有同时有真值和有效配准的样本才参与成对比较，`partially_scored` 表示只有一个观察方向有成对样本。旁路结果用于离线评估，实际 EGO 继续读取原有轨迹话题。


## 仿真速度与资源

PX4 v1.13 的 Gazebo MAVLink 插件在每次模型 Load 时缩放全局物理频率。多机若均读取 .5 倍速，第二次初始化可能因频率不是 250 Hz 整数倍而终止。

多机运行器给 gzserver 单独设置 `PX4_SIM_SPEED_FACTOR=1`，待模型全部加载后，由第一架物理插件在首次更新时统一设置世界物理频率。PX4 进程仍使用请求倍率进行自身超时缩放。保留锁步与 0.004 秒物理步长，不修改上游 PX4 源码。

渲染器共享静态 BVH，轮流为每机处理一帧，默认每机 10 Hz；扫描相位/帧计数/位姿缓存独立。先从 .25 倍速验证，按每机 `sensor_timing.csv` 中的积压和处理时间决定是否提高倍率；不能只看总平均值。

## 验收和退出

本次实验目录包含：

- `manifest.json`：飞机配置、编号、端口、PX4 提交和共享物理原点。
- `uavN/`：每机独立 PX4 启动目录、日志、传感器统计、LIO/FCU/world/物理轨迹及 `result.json`。
- `uavN/requested_waypoint_evidence.json`：world 估计与物理轨迹对原请求航点的顺序到达检查；模块重定位后的 accepted_goals 单独记录。
- `graph.json`：唯一发布者、每机传感器订阅、当前轨迹直连/桥模式与真值隔离检查；桥模式另有实际收包统计。
- `pair_separation.json`：每一对飞机的最小距离，检查物理采样之间的分段线性轨迹，避免漏掉采样间交叉。
- `result.json`、`report.md`：所有飞机和公共检查的整体结果。
- `cleanup.json`：严格按本次 ROS_HOME 归属清理进程。

每机须保持 OFFBOARD/解锁、完成任务并稳定停留；任意一机进程退出、周期源断流、坐标就绪丢失或树木/机间接触均使整个实验失败。树木接触观察器按机体归属过滤，包含机间物理接触。关闭树木碰撞只能用于诊断，不具备森林验收通过资格。

退出前的 Gazebo/参数服务调用设有超时，审计失败不能无限阻止进程清理。Ctrl+C 会记录中断并清理整组；从其他终端清理时沿用：

```bash
python3 Simulation/run.py px4 stop --output artifacts/px4_forest/my_two_forest --dry-run
python3 Simulation/run.py px4 stop --output artifacts/px4_forest/my_two_forest
```

要求 `cleanup.json` 为 `status=complete`、`remaining=[]`，不会按进程名清理其他实验。

## 验证范围

动态无人机几何尚未加入 PCD 射线求交：雷达只产生静态森林回波，机间避碰输入来自规划轨迹通信。若要验证雷达机间检测，后续需实现另一机几何、遮挡、扫描期间运动与本机排除。

已知初始布置不代表在线机间定位；短程、分离航线通过也不等于交叉航线、通信故障或大规模协同飞行全部通过。实际运行结果和限制应以对应目录的报告为准。

## 自动化检查

`python3 Simulation/run.py px4 test` 首先运行随代码提供的 `checks/`，若存在本地历史 `tests/`，再运行该目录。新检查覆盖三机模型/launch 隔离、编号校验、非零坐标锚点、扫描帧序列化、共享传感器原点、采样间机间距离和服务调用超时。


### 本地验证记录

- 双机物理悬停：通过，最小机间距 2.989 米；输出 `artifacts/px4_forest/fleet_hover_two_v2_20261025/`。
- 双机森林短程、0.5 倍速：通过。两机原请求航点均完成，物理终点误差 0.0626 / 0.0852 米；点云、固定坐标变换、控制指令逆变换、树木接触、EGO 净空、轨迹广播连接、真值隔离和清理检查通过。输出 `artifacts/px4_forest/fleet_forest_two_v3_20261025/`。
- 三机森林短程、0.25 倍速：通过。第三架初始 yaw=0.4 rad；三机物理终点误差 0.0679 / 0.0932 / 0.0730 米，三对最小距离分别 2.484 / 1.565 / 3.955 米。三机均有 301 帧模拟雷达数据，坐标、任务、物理碰撞、图审计和清理检查通过。输出 `artifacts/px4_forest/fleet_forest_three/`。
- 三机 0.5 倍速尝试触发扫描积压保护，按失败保存，进程清理 complete；该倍率不作为当前机器的三机通过配置。
- 自动化检查：33 项森林/LIO 历史测试、16 项随仓库提供的新检查和 80 项 PX4 历史测试，共 129 项通过。
- 短程分离航线验证不代表交叉航线动态避碰已经验收。

- 原单机 `short`、0.5 倍速回归：通过，物理终点误差 0.0794 米，清理 complete；输出 `artifacts/px4_forest/single_fleet_regression_20261025/`。
