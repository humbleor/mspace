# Fast-LIO2 树干模型

从项目根目录运行 [场景准备脚本](../../prepare_scene.sh)。它在同一次回放里用原始雷达和 IMU 生成配准点云与树干快照。

```bash
BAG="$HOME/data/flight_20261129-132024_merged.bag"
DATA="artifacts/forest_lio/scene_$(date +%Y%m%d_%H%M%S)"
LIDAR=/uav1/livox/lidar_192_168_2_174
bash Simulation/prepare_scene.sh --bag "$BAG" --output "$DATA" \
  --lidar-topic "$LIDAR" --imu-topic /uav1/livox/imu_192_168_2_174 \
  --window 204.5 212.5
```

上面的时间窗口用于这份录包的参考航线。未指定 `--duration` 时回放全部原始传感器数据。

| 文件 | 用途 |
| --- | --- |
| `replay/forest_map.pcd` | 模拟 Mid-360、估计地形及检查飞行净空 |
| `trunks.csv` | Fast-LIO2 的树干轴线、底部位置、半径、高度及观测统计 |
| `coverage/coverage.npz` | 观测覆盖证据 |
| `scene.json` | 数据文件路径、原点、航向和参考目标 |

准备完成后可以重复运行仿真。模板 bag 只用于读取扫描模式。

```bash
bash Simulation/start.sh short --scene "$DATA/scene.json" \
  --template-bag "$BAG" --template-topic "$LIDAR"
```

## 从跟踪 ID 到 Gazebo 圆柱

[TrunkMapper](../../../Modules/fast_lio2/src/trunk_mapper.cpp) 负责拟合和跨批关联。[TrunkWorker](../../../Modules/fast_lio2/src/trunk_worker.cpp) 每批更新后覆盖写入最新快照，最多保留 512 个 ID。CSV 包含 `frame_id`、时间戳和下列字段。

```text
id,x,y,z_base,height,radius,axis_x,axis_y,axis_z,coverage,observations
```

单机、多机和离线导出都读取场景的 `source_trunks`。源坐标中的圆柱底点为 `(x, y, z_base)`，顶点由底点沿单位轴线移动 `height` 得到。两个端点与 PCD 使用相同的平移、绕 Z 旋转和高度基准。每个保留的 ID 生成一个主圆柱。默认要求至少两批观测，可用 `--trunk-min-observations 1` 纳入单次观测。不同 ID 可能指向同一棵实树。

地形模块根据局部地面和观测盲区添加有限的接地延伸，单独标记为 `trunk_ground`。深棕色表示观测圆柱，浅棕色表示推断的延伸。二者都参与碰撞。未观测的树木、枝叶等可能缺少碰撞体。

## 核对模型

```bash
python3 Simulation/run.py forest-geometry --scene "$DATA/scene.json" \
  --output "$DATA/geometry"
```

该命令导出 `geometry.json`、`forest_collisions.sdf` 和点云对照图。仿真实际加载的模型保存在运行目录的 `forest_geometry.json` 和 `forest_collisions.sdf`，其中 `parameters.trunk_file` 标明 CSV 来源。

单机显式指定其他 Fast-LIO2 快照时，原录包坐标使用 `--trunk-params PATH --trunk-from-source`。已变换到场景局部坐标的 `frame_id=world` 文件使用 `--trunk-assume-local-frame`。飞行中树干模型保持静态。

用 `--dump-trunk-params PATH` 保存模拟飞行中的在线感知结果时，启动器会检查 `PATH` 和写入用的 `PATH.tmp`。两者均不得指向场景的 `source_trunks` 或显式指定的 `--trunk-params`，即使使用了 `--no-tree-collision`。可先用 `--dry-run` 核对。
