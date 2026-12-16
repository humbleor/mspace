"""Bind Modules launch templates to simulated hardware and explicit mission settings."""

from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
import math
import numpy as np
from waypoints import normalize_grid


def task_map_layout(goals, grid, planner, advanced):
    """Bound the dense simulation map around all goals with planning headroom."""
    points = np.asarray(goals, dtype=float)
    if (
        points.ndim != 2
        or points.shape[1] != 3
        or not len(points)
        or not np.isfinite(points).all()
    ):
        raise ValueError("Finite nonempty Nx3 task goals required for map sizing")
    points = np.vstack([np.zeros(3), points])
    if grid:
        grid = normalize_grid(grid, extra_keys=("frame",))
        bounds = np.array(
            [[grid[k][b] for k in "xyz"] for b in ("min", "max")], dtype=float
        )
        if not np.isfinite(bounds).all() or np.any(bounds[0] > bounds[1]):
            raise ValueError("Invalid grid bounds for map sizing")
        points = np.vstack([points, bounds])
    parameters = {p.get("name"): p.get("value") for p in advanced.iter("param")}
    resolution = float(parameters["grid_map/resolution"])
    local = np.array(
        [float(parameters["grid_map/local_update_range_" + k]) for k in "xyz"]
    )
    margin = float(parameters["grid_map/local_map_margin"]) * resolution
    ground = float(parameters["grid_map/ground_height"])
    include = next(
        e
        for e in planner.findall("include")
        if "advanced_param_px4" in e.get("file", "")
    )
    include_args = {a.get("name"): a.get("value") for a in include.findall("arg")}
    horizon = float(include_args["planning_horizon"])
    original = {
        k: float(
            next(
                a.get("value", a.get("default"))
                for a in planner.findall("arg")
                if a.get("name") == "map_size_" + k
            )
        )
        for k in "xyz"
    }
    if (
        not all(
            np.isfinite(v) and v > 0
            for v in [resolution, horizon, *local, *original.values()]
        )
        or margin < 0
        or not np.isfinite(margin + ground)
    ):
        raise ValueError("Invalid planner map sizing parameters")
    if points[:, 2].min() < ground:
        raise ValueError("Task goal below unchanged planner ground_height")
    # Keep symmetric XY origin and include local range, map margin, horizon,
    # and 1 m headroom. Round in even voxel blocks; preserve template Z.
    block_voxels = max(2, 2 * int(math.ceil(8 / resolution / 2)))

    def round_size(value):
        cells = int(math.ceil(value / resolution))
        return math.ceil(cells / block_voxels) * block_voxels * resolution

    padding = local[:2] + margin + horizon + 1.0
    size = [
        round_size(max(32.0, 2 * (np.max(np.abs(points[:, i])) + padding[i])))
        for i in (0, 1)
    ]
    size.append(
        max(original["z"], round_size(points[:, 2].max() - ground + horizon + 1.0))
    )
    voxels = [int(math.ceil(v / resolution)) for v in size]
    original_voxels = [int(math.ceil(original[k] / resolution)) for k in "xyz"]
    return {
        "size_m": dict(zip("xyz", size)),
        "original_size_m": original,
        "resolution_m": resolution,
        "task_bounds_m": {
            "min": points.min(axis=0).tolist(),
            "max": points.max(axis=0).tolist(),
        },
        "xy_padding_m": padding.tolist(),
        "planning_horizon_m": horizon,
        "ground_height_m": ground,
        "voxel_count": math.prod(voxels),
        "dense_buffer_estimate_bytes": 15 * math.prod(voxels),
        "original_dense_buffer_estimate_bytes": 15 * math.prod(original_voxels),
        "estimate_scope": "GridMap six dense buffers only; excludes planner, LIO, renderer and GUI overhead",
        "z_policy": "Preserve template height, expand only if task goals need more headroom",
    }


def prepare_modules(
    root,
    out,
    goals,
    grid=None,
    world_frame=False,
    uav_id=1,
    swarm_num=1,
    initial=(0.0, 0.0, 0.0, 0.0),
    sensor_prefix="/sim",
    bridge=None,
    simulation_speed=None,
    trunk_dump=None,
    tree_drift_shadow=False,
    scan_segments=False,
    strict_grid_tracking=False,
):
    """Bind Modules templates; world_frame enables the per-UAV swarm_frame_adapter path."""
    root, out = Path(root), Path(out)
    wrapper = ET.Element("launch")
    ET.SubElement(wrapper, "param", name="use_sim_time", value="true")
    output_scope = (
        ET.SubElement(wrapper, "group", ns="uav%d" % uav_id) if world_frame else wrapper
    )
    ET.SubElement(output_scope, "param", name="output_root", value=str(out))
    cfg = yaml.safe_load((root / "Modules/fast_lio2/config/mid360.yaml").read_text())
    sensor_topic = {
        "lidar": sensor_prefix + "/mid360/lidar",
        "imu": sensor_prefix + "/mid360/imu",
    }
    if not world_frame:
        for original, simulation in [
            (cfg["common"]["lid_topic"], sensor_topic["lidar"]),
            (cfg["common"]["imu_topic"], sensor_topic["imu"]),
        ]:
            ET.SubElement(wrapper, "remap", attrib={"from": original, "to": simulation})
    lio = ET.SubElement(
        wrapper,
        "include",
        file=str(root / "Modules/fast_lio2/launch/mapping_mid360.launch"),
    )
    ET.SubElement(lio, "arg", name="uav_id", value=str(uav_id))
    ET.SubElement(lio, "arg", name="rviz", value="false")
    if trunk_dump is not None or tree_drift_shadow:
        ET.SubElement(lio, "arg", name="tree_trunks", value="true")
    if trunk_dump is not None:
        ET.SubElement(lio, "arg", name="tree_trunk_dump", value=str(trunk_dump))
    if world_frame:
        # World mode derives sensor topics from the namespace, so bind them directly.
        ET.SubElement(lio, "arg", name="enable_world_frame", value="true")
        ET.SubElement(lio, "arg", name="lidar_topic", value=sensor_topic["lidar"])
        ET.SubElement(lio, "arg", name="imu_topic", value=sensor_topic["imu"])
    if tree_drift_shadow:
        from tree_drift_shadow import MAX_SOURCE_AGE, MIN_TRUNK_OBSERVATIONS, NS

        if not world_frame or swarm_num != 2 or uav_id not in (1, 2):
            raise ValueError("Tree drift shadow requires world-frame UAVs 1 and 2")
        # Fixed-radius surfels produce rougher trunk returns than the default LIO fit allows.
        ET.SubElement(output_scope, "param", name="tree_trunks/radial_tolerance_m",
                      type="double", value="0.045")
        peer = 3 - uav_id
        shadow = ET.SubElement(
            wrapper, "include",
            file=str(root / "Modules/ego_planner_swarm/drone_detect_lidar/launch/drone_detect_lidar.launch"),
        )
        for name, value in {
            "drone_id": uav_id, "use_external_trunks": "true", "enable_relay": "false",
            "external_min_observations": MIN_TRUNK_OBSERVATIONS,
            "odom_topic": "world/odom", "neighbor_odom_topic": f"/uav{peer}/world/odom",
            "output_ns": f"{NS}/uav{uav_id}", "self_tree_topic": f"{NS}/uav{uav_id}/world_trees",
            "neighbor_tree_topic": f"{NS}/uav{peer}/world_trees", "max_source_age": MAX_SOURCE_AGE,
        }.items():
            ET.SubElement(shadow, "arg", name=name, value=str(value))
    control = ET.SubElement(
        wrapper,
        "include",
        file=str(root / "Modules/swarm_control/launch/ego_swarm_control.launch"),
    )
    control_args = {
        "uav_id": str(uav_id),
        "swarm_num": str(swarm_num),
        "use_bridge": str(bridge is not None).lower(),
        "input_source": "4",
        "enable_mission_gate": "true",
    }
    if world_frame:
        control_args.update(
            {
                "enable_world_frame": "true",
                **dict(
                    zip(
                        ("uav_init_x", "uav_init_y", "uav_init_z", "uav_init_yaw"),
                        map(str, initial),
                    )
                ),
            }
        )
    if world_frame and simulation_speed is not None:
        template = root / "Modules/swarm_control/launch/frame_adapter.yaml"
        adapter = yaml.safe_load(template.read_text())
        # Estimator state publication uses /clock; the adapter's receive watchdog uses wall time.
        adapter["receive_timeout"] = max(
            adapter["receive_timeout"], adapter["source_timeout"] / simulation_speed
        )
        config = out / "frame_adapter_sitl.yaml"
        config.write_text(yaml.safe_dump(adapter, sort_keys=False))
        control_args["frame_adapter_config"] = str(config)
        control_args["handover_feedback_receive_timeout"] = str(0.5 / simulation_speed)
    for k, v in control_args.items():
        ET.SubElement(control, "arg", name=k, value=v)
    # Keep the generated takeoff target consistent with the canonical launch key.
    ET.SubElement(
        wrapper,
        "param",
        name=f"/swarm_controller_uav_{uav_id}/takeoff_height",
        value="1.2",
        type="double",
    )
    planner = ET.parse(
        root / "Modules/ego_planner_swarm/plan_manage/launch_new/real_ego_run.launch"
    )
    for e in planner.getroot().findall("arg"):
        if e.get("name") == "uav_id":
            e.set("value", str(uav_id))
            e.attrib.pop("default", None)
    if bridge is not None:
        arg = planner.getroot().find("arg[@name='use_bridge']")
        arg.set("value", "true")
        arg.attrib.pop("default", None)
        connection = ET.SubElement(wrapper, "include", file=str(root / "Modules/ego_planner_swarm/swarm_conn_brige/launch/bridge.launch"))
        arguments = {
            "uav_id": uav_id, "swarm_num": swarm_num, "next_drone_ip": "127.0.0.1",
            "broadcast_ip": "127.0.0.1", "bind_ip": "127.0.0.1",
            "tcp_port": bridge["tcp_port"], "tcp_peer_port": bridge["tcp_peer_port"],
            "udp_port": bridge["udp_port"], "udp_peer_port": bridge["udp_port"],
            "udp_peer_ports": str(bridge["udp_peer_ports"]),
        }
        for key, value in arguments.items():
            ET.SubElement(connection, "arg", name=key, value=str(value))
    if world_frame:
        # Legacy visualization broadcasts global /base, /laser, /camera frames.
        # The per-aircraft adapter/MAVROS own all world-mode TF instead.
        for node in planner.getroot().findall("node"):
            if node.get("type") == "odom_visualization":
                node.find("param[@name='tf45']").set("value", "false")
    if world_frame:
        for e in planner.getroot().findall("arg"):
            if e.get("name") == "enable_world_frame":
                e.set("value", "true")
                e.attrib.pop("default", None)
    include = next(
        e
        for e in planner.getroot().findall("include")
        if "advanced_param_px4" in e.get("file", "")
    )
    advanced = ET.parse(
        root / "Modules/ego_planner_swarm/plan_manage/launch_new/advanced_param_px4.xml"
    ).getroot()
    layout = task_map_layout(goals, grid, planner.getroot(), advanced)
    for e in planner.getroot().findall("arg"):
        for axis in "xyz":
            if e.get("name") == "map_size_" + axis:
                e.set("value", str(layout["size_m"][axis]))
    overrides = {"flight_type": "3" if grid else "2"}
    if grid:
        grid = normalize_grid(grid, extra_keys=("frame",))
        for axis in ("x", "y", "z"):
            for boundary in ("min", "max"):
                overrides["box_" + boundary + "_" + axis] = str(grid[axis][boundary])
            overrides["step_" + axis.upper()] = str(grid[axis]["step"])
        overrides["waypointDistriFlag"] = str(grid.get("waypointDistriFlag", 0))
        overrides["grid_direction"] = str(grid.get("grid_direction", 0))
        if not any(e.get("name") == "grid_direction" for e in include.findall("arg")):
            ET.SubElement(
                include, "arg", name="grid_direction", value=overrides["grid_direction"]
            )
    for e in include.findall("arg"):
        if e.get("name") in overrides:
            e.set("value", overrides[e.get("name")])
    # SITL uses the existing hardware/RC trigger gate: do not start a
    # trajectory before the module controller has completed takeoff.
    scan_segments = bool(scan_segments)
    strict = (not grid or strict_grid_tracking) and not scan_segments
    ET.SubElement(
        planner.getroot(), "param",
        name=f"/uav_{uav_id}_ego_planner_node/fsm/scan_segment_tracking",
        value=str(scan_segments).lower(), type="bool",
    )
    ET.SubElement(
        planner.getroot(),
        "param",
        name=f"/uav_{uav_id}_ego_planner_node/fsm/realworld_experiment",
        value="true",
        type="bool",
    )
    ET.SubElement(
        planner.getroot(),
        "param",
        name=f"/uav_{uav_id}_ego_planner_node/fsm/strict_waypoint_tracking",
        value=str(strict).lower(),
        type="bool",
    )
    if not grid:
        # Scene-derived routes use the original PRESET_TARGET workflow.
        ET.SubElement(
            planner.getroot(),
            "param",
            name=f"/uav_{uav_id}_ego_planner_node/fsm/waypoint_num",
            value=str(len(goals) - 1),
            type="int",
        )
        for i, pos in enumerate(goals[1:]):
            for axis, value in zip("xyz", pos):
                ET.SubElement(
                    planner.getroot(),
                    "param",
                    name=f"/uav_{uav_id}_ego_planner_node/fsm/waypoint%d_%s"
                    % (i, axis),
                    value=str(float(value)),
                    type="double",
                )
    planner.write(out / "planner_modules.launch", encoding="unicode")
    ET.SubElement(wrapper, "include", file=str(out / "planner_modules.launch"))
    ET.ElementTree(wrapper).write(out / "modules.launch", encoding="unicode")
    return {
        "lio_template": "Modules/fast_lio2/launch/mapping_mid360.launch",
        "planner_template": "Modules/ego_planner_swarm/plan_manage/launch_new/real_ego_run.launch",
        "control_template": "Modules/swarm_control/launch/ego_swarm_control.launch",
        "communication": {"mode": "msb2_bridge" if bridge is not None else "ros_direct", "bridge": bridge},
        "flight_type": 3 if grid else 2,
        "control_takeoff_height": 1.2,
        "mission_handover": "shared_offboard_gate",
        "planner_odom": (
            f"/uav{uav_id}/world/odom"
            if world_frame
            else f"/uav{uav_id}/mavros/local_position/odom"
        ),
        "planner_cloud": (
            f"/uav{uav_id}/world/cloud"
            if world_frame
            else f"/uav{uav_id}/drone_cloud_registered"
        ),
        "traj_time_forward": 1.0,
        "frame_mode": "world" if world_frame else "legacy",
        "frame_owner": (
            {
                "world/odom": f"/swarm_frame_adapter_uav_{uav_id}",
                "world/cloud": f"/swarm_frame_adapter_uav_{uav_id}",
                "mavros/setpoint_raw/local": f"/swarm_frame_adapter_uav_{uav_id}",
            }
            if world_frame
            else {}
        ),
        "overrides": dict(
            overrides, realworld_experiment=True, mission_gate=True, strict_waypoint_tracking=strict, scan_segment_tracking=scan_segments
        ),
        "algorithms_modified": True,
        "simulation_map_layout": layout,
        "module_changes": [
            "Optional strict native mission scheduling with odometry arrivals; optimizer unchanged"
        ],
    }
