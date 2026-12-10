#!/usr/bin/env python3
"""Isolated PX4 SITL -> Iris dynamics -> forest lidar/IMU -> LIO/EGO -> MAVROS."""

import argparse, json, os, socket, subprocess, sys, time, threading, traceback, shutil, signal

# Noninteractive Bash backgrounds may inherit SIGINT ignored. Rearm before
# heavy imports, and route SIGTERM through the same finally-based shutdown.
if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "Simulation/forest_lio/scripts"))
from common import (
    POINT_DTYPE,
    save_trajectory,
    trajectory_comparison,
    write_json,
    summary,
)
from process_lifecycle import stop_owned, process_identity
from renderer import read_pcd
from bvh_renderer import BVHRenderer
from generate_mid360_bag import templates_from_bag
from scan_message import pack_scan
from scene import to_local, to_world, footprint_evidence
from coverage_map import CoverageMap
from runtime_model import prepare_model
from motion import lidar_motion
from waypoints import (
    load_wps,
    scan_section_reached,
    ordered_scan_sections,
    continuous_waypoint_reached,
    ordered_continuous_waypoints,
)
from module_launch import prepare_modules
from collision_evidence import collision_acceptance, ego_acceptance, validate_parameters
from forest_geometry import geometry_model
from forest_terrain import (
    fit_terrain_dem,
    ground_geometry,
    prepare_visual_cloud,
    terrain_roi,
    terrain_visual_model,
    write_terrain_stl,
)
from fleet_startup import cached_geometry
from contact_evidence import contact_records, contact_acceptance


class TreeContactDetected(RuntimeError):
    pass


def port(socktype=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, socktype) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def values(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    return (m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def _expand_targets(rows):
    return [
        {
            "stamp": r[0],
            "mask": r[1],
            "position": r[2:5],
            "velocity": r[5:8],
            "yaw": r[8],
            "frame_id": r[9],
        }
        for r in rows
    ]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stage", choices=["hover", "forest"], default="forest")
    ap.add_argument(
        "--px4", type=Path, default=ROOT / "artifacts/px4_forest/PX4-Autopilot"
    )
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--scene", type=Path)
    ap.add_argument(
        "--template-bag",
        type=Path,
        default=Path("/home/mspace/bagfiles/yxb_20260208-104116.bag"),
    )
    ap.add_argument(
        "--template-topic",
        default="/livox/lidar_192_168_2_181",
        help="Livox CustomMsg topic inside --template-bag used for scan patterns",
    )
    ap.add_argument(
        "--template-window",
        nargs=2,
        type=float,
        default=(40.0, 120.0),
        metavar=("START", "END"),
        help="Seconds after template bag start to sample scan patterns from",
    )
    ap.add_argument("--duration", type=float, default=100)
    ap.add_argument("--takeoff-height", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=0.25)
    ap.add_argument("--surface-model", choices=["fixed", "adaptive"], default="fixed")
    ap.add_argument(
        "--body-radius",
        type=float,
        default=0.4,
        help="Proxy mode only: conservative body/rotor sphere radius in metres",
    )
    ap.add_argument(
        "--collision-model",
        choices=["ego", "proxy"],
        default="ego",
        help="Default EGO recorded inflation clearance; proxy enables independent body sphere",
    )
    ap.add_argument(
        "--obstacle-radius",
        type=float,
        default=0.2,
        help="PCD obstacle proxy radius; at least 0.2 m to enclose sensor surfels",
    )
    ap.add_argument(
        "--max-truth-gap",
        type=float,
        default=0.05,
        help="Maximum physical truth interval for collision acceptance",
    )
    ap.add_argument(
        "--forest-geometry",
        type=Path,
        help="Pre-extracted geometry.json matching this local PCD hash",
    )
    ap.add_argument(
        "--trunk-params",
        type=Path,
        help="Online TrunkMapper CSV snapshot used instead of offline PCD extraction",
    )
    ap.add_argument(
        "--trunk-z-offset",
        type=float,
        default=0.0,
        help="Added to online trunk z to align the LIO origin with the scene local frame",
    )
    ap.add_argument(
        "--trunk-from-source",
        action="store_true",
        help="Online trunk CSV is in the source bag world and needs the scene transform",
    )
    ap.add_argument(
        "--trunk-assume-local-frame",
        action="store_true",
        help="Treat a frame_id=world trunk CSV as already in the scene local frame",
    )
    ap.add_argument(
        "--trunk-min-observations",
        type=int,
        default=2,
        help="Drop online tracks seen by fewer batches (default 2)",
    )
    ap.add_argument(
        "--dump-trunk-params",
        type=Path,
        help="Write online TrunkMapper CSV snapshots to this path during the run",
    )
    ap.add_argument(
        "--no-tree-collision",
        action="store_true",
        help="Explicit legacy comparison: disable physical tree collision",
    )
    ap.add_argument(
        "--world-frame",
        action="store_true",
        help="Enabled by default in forest stage; bind Modules to the swarm world adapter: uav1/lio_init and uav1/fcu_local map into a shared world",
    )
    ap.add_argument(
        "--keep-contact-open",
        action="store_true",
        help="Pause on tree contact and preserve active GUI windows",
    )
    ap.add_argument("--instance", type=int, default=20)
    ap.add_argument(
        "--waypoints",
        type=Path,
        help="generateWps grid JSON: x/y/z min,max,step; absolute local world heights",
    )
    ap.add_argument(
        "--scan-segments",
        action="store_true",
        help="Use legacy stop-at-each-leg scan_segment_tracking instead of continuous global waypoints",
    )
    ap.add_argument(
        "--goals",
        type=int,
        help="Limit route goals after takeoff for initial validation",
    )
    ap.add_argument(
        "--gui",
        choices=["both", "gazebo", "rviz", "none"],
        default="both",
        help="Default: open Gazebo and RViz on this run's private masters",
    )
    ap.add_argument(
        "--headless",
        dest="gui",
        action="store_const",
        const="none",
        help="Run without visualization windows",
    )
    ap.add_argument(
        "--keep-open",
        action="store_true",
        help="Pause after a successful mission for inspection; close windows or Ctrl+C to exit",
    )
    a = ap.parse_args()
    a.world_frame = a.world_frame or a.stage == "forest"
    try:
        validate_parameters(a.body_radius, a.obstacle_radius, a.max_truth_gap)
    except ValueError as exc:
        ap.error(str(exc))
    if a.collision_model == "proxy" and a.obstacle_radius < 0.2:
        ap.error("--obstacle-radius must enclose the 0.2 m sensor surfel support")
    if a.stage == "forest" and not a.scene:
        ap.error("forest requires --scene")
    if a.world_frame and a.stage != "forest":
        ap.error("--world-frame requires the forest stage")
    if a.waypoints and a.stage != "forest":
        ap.error("--waypoints requires forest stage")
    if a.goals is not None and a.goals < 1:
        ap.error("--goals must be positive")
    if a.waypoints and a.goals:
        ap.error("Native generateWps executes the full grid; omit --goals")
    if (
        a.duration <= 10
        or not 0 < a.speed <= 1
        or a.takeoff_height <= 0.5
        or not 0 <= a.instance < 254
    ):
        ap.error("Invalid limits")
    if a.gui != "none" and not (
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    ):
        ap.error(
            "No graphical display detected; enable WSLg/X11 or explicitly use --headless"
        )
    for program in (
        ["gzclient"]
        if a.gui == "gazebo"
        else (
            ["rviz"]
            if a.gui == "rviz"
            else ["gzclient", "rviz"] if a.gui == "both" else []
        )
    ):
        if not shutil.which(program):
            ap.error(program + " is not installed")
    out = a.output.resolve()
    px4 = a.px4.resolve()
    if out.exists() and any(out.iterdir()):
        ap.error("output must be empty")
    ports = {"ros": 41887}
    with socket.socket() as master_socket:
        master_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            master_socket.bind(("127.0.0.1", ports["ros"]))
        except OSError as exc:
            ap.error(f"Cannot bind ROS Master to 127.0.0.1:{ports['ros']}: {exc}")
        # Keep the fixed TCP port out of this run's dynamic port allocations.
        ports.update(
            gazebo=port(),
            sim=port(),
            px4=port(socket.SOCK_DGRAM),
            mavros=port(socket.SOCK_DGRAM),
            unused=port(socket.SOCK_DGRAM),
        )
    binary = px4 / "build/px4_sitl_default/bin/px4"
    plugin = ROOT / "artifacts/px4_forest/plant_build/libmspace_forest_plant.so"
    if not binary.exists() or not plugin.exists():
        raise ValueError("Build isolated PX4 and plant plugin first")
    for name in ("Log", "PCD", "ros_home"):
        (out / name).mkdir(parents=True, exist_ok=True)
    scene = json.loads(a.scene.read_text()) if a.scene else {}
    world_R = np.asarray(scene.get("rotation_world_from_local", np.eye(3)))
    map_origin = np.asarray(scene.get("origin_world", [0, 0, 0]), dtype=float)
    if a.stage == "forest":
        map_origin[2] -= a.takeoff_height
    goals = np.array(
        [[0, 0, 1.2 if a.stage == "forest" else a.takeoff_height]], dtype=float
    )
    scan_segments = bool(a.scan_segments)
    continuous_grid = False
    module_info = {}
    renderer = None
    templates = None
    coverage = None
    T = E = None
    geometry = None
    terrain_dem = None
    terrain_stl = None
    if a.stage == "forest":
        waypoint_config = None
        if a.waypoints:
            waypoint_config, route = load_wps(a.waypoints)
            write_json(out / "waypoint_config.json", waypoint_config)
        else:
            route = np.asarray(scene["goals_local"], dtype=float).copy()
            route[:, 2] += a.takeoff_height
        continuous_grid = bool(waypoint_config) and not scan_segments
        if a.goals:
            route = route[: a.goals]
        goals = np.vstack([goals, route])
        write_json(
            out / "route_goals.json",
            {
                "frame": "world",
                "height_origin": "initial body position",
                "generator": "generateWps" if a.waypoints else "scene",
                "goals": goals,
            },
        )
        local_map = to_local(read_pcd(scene["map"]), map_origin, world_R)
        renderer = BVHRenderer(local_map, threads=4, surface_model=a.surface_model)
        if not a.no_tree_collision:
            if a.forest_geometry and a.trunk_params:
                raise ValueError("Use either --forest-geometry or --trunk-params")
            if a.trunk_params:
                from geometry_from_trunks import geometry_from_trunks

                print(
                    "Using online trunk parameters: " + str(a.trunk_params),
                    flush=True,
                )
                geometry = geometry_from_trunks(
                    a.scene,
                    a.trunk_params,
                    local_map,
                    takeoff_height=a.takeoff_height,
                    z_offset=a.trunk_z_offset,
                    transform_from_source=a.trunk_from_source,
                    assume_local_frame=a.trunk_assume_local_frame,
                    min_observations=a.trunk_min_observations,
                )
            else:
                runs_dir = ROOT / "artifacts/px4_forest"
                geometry, cache_info = cached_geometry(
                    local_map, runs_dir / "geometry_cache",
                    previous_root=runs_dir, explicit=a.forest_geometry,
                )
                source_path = (cache_info.get("previous_path") or cache_info.get("cache_path")
                               or cache_info.get("path"))
                print(
                    f"Forest geometry source: {cache_info['source']} ({source_path})",
                    flush=True,
                )
                write_json(out / "geometry_cache.json", cache_info)
            terrain_dem = fit_terrain_dem(
                local_map,
                bounds=terrain_roi(local_map, geometry["colliders"], goals),
            )
            if terrain_dem is not None:
                geometry = ground_geometry(geometry, dem=terrain_dem)
            print("Forest geometry: " + json.dumps(geometry["counts"]), flush=True)
            write_json(out / "forest_geometry.json", geometry)
        else:
            terrain_dem = fit_terrain_dem(
                local_map, bounds=terrain_roi(local_map, None, goals)
            )
        if terrain_dem is not None:
            terrain_stl = out / "forest_terrain.stl"
            tri_count = write_terrain_stl(terrain_dem, terrain_stl)
            print(
                "Forest terrain CSF mesh: %d triangles (%d ground pts), z=[%.2f, %.2f] m"
                % (
                    tri_count,
                    terrain_dem["stats"]["classified_ground_points"],
                    terrain_dem["stats"]["z_min_m"],
                    terrain_dem["stats"]["z_max_m"],
                ),
                flush=True,
            )
        if a.gui in ("both", "rviz"):
            # ROI-focused display cloud; the sensor BVH retains the complete map.
            vis_bounds = terrain_roi(
                local_map,
                geometry["colliders"] if geometry else None,
                goals,
                margin=8.0,
            )
            np.save(
                out / "visual_map.npy",
                prepare_visual_cloud(local_map, bounds=vis_bounds),
            )
        templates = templates_from_bag(
            a.template_bag,
            a.template_topic,
            24,
            0.1,
            window=tuple(a.template_window),
        )
        cfg = yaml.safe_load(
            (ROOT / "Modules/fast_lio2/config/mid360.yaml").read_text()
        )
        T = np.asarray(cfg["mapping"]["extrinsic_T"])
        E = np.asarray(cfg["mapping"]["extrinsic_R"]).reshape(3, 3)
        coverage = CoverageMap.load(scene["coverage"])
    if a.stage == "forest":
        trunk_dump = None
        if a.dump_trunk_params:
            a.dump_trunk_params.parent.mkdir(parents=True, exist_ok=True)
            trunk_dump = a.dump_trunk_params.resolve()
        module_info = prepare_modules(
            ROOT,
            out,
            goals,
            waypoint_config,
            world_frame=a.world_frame,
            simulation_speed=a.speed,
            trunk_dump=trunk_dump,
            scan_segments=scan_segments,
        )
        write_json(out / "module_alignment.json", module_info)
    gazebo = prepare_model(
        px4,
        out,
        plugin,
        ports,
        a.instance,
        gps=a.stage == "hover",
        speed=a.speed,
        ground_visual=terrain_stl is None,
    )
    env = os.environ.copy()
    env["PATH"] = ":".join(
        p for p in env["PATH"].split(":") if not p.startswith("/mnt/")
    )
    env.update(
        ROS_MASTER_URI="http://127.0.0.1:%d" % ports["ros"],
        ROS_IP="127.0.0.1",
        ROS_HOME=str(out / "ros_home"),
        GAZEBO_MASTER_URI="http://127.0.0.1:%d" % ports["gazebo"],
        GAZEBO_MODEL_PATH=(
            (str(out / "models") + ":" if terrain_stl is not None else "")
            + str(gazebo / "models")
            + ":/usr/share/gazebo-11/models"
        ),
        GAZEBO_PLUGIN_PATH=str(px4 / "build/px4_sitl_default/build_gazebo")
        + ":/opt/ros/noetic/lib",
        PX4_SIM_MODEL="iris",
        PX4_ESTIMATOR="ekf2",
        PX4_SIM_SPEED_FACTOR=str(a.speed),
        PX4_SIM_HOST_ADDR="127.0.0.1",
    )
    env["PATH"] = str(binary.parent) + ":" + env["PATH"]
    env.pop("ROS_HOSTNAME", None)
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ.update(env)
    write_json(
        out / "manifest.json",
        {
            "parameters": {
                k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()
            },
            "ports": ports,
            "gps_enabled": a.stage == "hover",
            "gazebo_external_odometry_enabled": False,
            "map_origin_world": map_origin,
            "rotation_world_from_local": world_R,
            "goals_local": goals,
            "px4_commit": subprocess.check_output(
                ["git", "-C", str(px4), "rev-parse", "HEAD"], text=True
            ).strip(),
        },
    )
    procs = []
    required = []
    windows = []
    ui_errors = []
    handles = []
    truth = []
    lio = []
    fcu = []
    imu_rows = []
    frames = []
    render = []
    pipeline = []
    commands = []
    arrivals = []
    state_history = []
    lock = threading.Lock()
    high = []
    state = None
    cmd = None
    last_vision = -1
    initial = None
    active = -1
    last_goal = -1
    finished = None
    settle_origin = None
    accepted_goals = goals.copy()
    takeoff_sent = False
    trigger_sent = False
    station_id = 0
    started = time.monotonic()
    success = False
    errors = []
    param_checks = {}
    graph = {}
    armed_at = None
    frame = 0
    next_end = None
    start_sim = None
    collision = {
        "status": "not_applicable",
        "passed": False,
        "reason": "Hover has no forest geometry",
    }
    flight_end = None
    grid_params = None
    process_logs = {}
    world_evidence = None
    tree_enabled = a.stage == "forest" and not a.no_tree_collision
    contact_rows = []
    contact_frames = 0
    contact_times = []
    contact_event = threading.Event()

    def assess_collision(rows):
        if a.collision_model == "ego":
            if grid_params is None:
                raise ValueError("Actual EGO grid_map parameters unavailable")
            return ego_acceptance(
                local_map, rows, grid_params, a.max_truth_gap, tree=renderer.tree
            )
        return collision_acceptance(
            local_map,
            rows,
            a.body_radius,
            a.obstacle_radius,
            a.max_truth_gap,
            tree=renderer.tree,
        )

    try:

        def launch(args, name, cwd=out, critical=True):
            h = open(out / name, "w")
            handles.append(h)
            p = subprocess.Popen(
                [str(x) for x in args],
                cwd=cwd,
                env=env,
                stdout=h,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            procs.append(p)
            process_logs[p.pid] = name
            write_json(
                out / "processes.json",
                {
                    "controller": process_identity(os.getpid()),
                    "output": str(out),
                    "roots": [
                        dict(
                            process_identity(q.pid) or {"pid": q.pid},
                            log=process_logs[q.pid],
                        )
                        for q in procs
                    ],
                },
            )
            if critical:
                required.append(p)
            return p

        def check_required(phase):
            for p in required:
                code = p.poll()
                if code is not None:
                    name = process_logs.get(p.pid, "unknown")
                    raise RuntimeError(
                        "Required process exited %s: %s (pid %s, exit %s); log: %s"
                        % (phase, name, p.pid, code, out / name)
                    )

        master = launch(["roscore", "-p", ports["ros"]], "roscore.log")
        import xmlrpc.client

        proxy = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
        deadline = time.monotonic() + 30
        while True:
            try:
                code, _, pid = proxy.getPid("/forest_sitl")
                if code == 1:
                    # A different master may have bound the port after our probe.
                    identity = process_identity(pid)
                    if pid != master.pid and (identity or {}).get("ppid") != master.pid:
                        raise RuntimeError(f"ROS Master port {ports['ros']} is already in use")
                    break
            except OSError:
                pass
            if master.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"ROS Master startup failed on port {ports['ros']}; see roscore.log")
            time.sleep(0.1)
        import rospy
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, PointCloud2
        from geometry_msgs.msg import PoseStamped
        from quadrotor_msgs.msg import PositionCommand
        from livox_ros_driver2.msg import CustomMsg
        from mavros_msgs.msg import State, PositionTarget
        from mavros_msgs.srv import SetMode, CommandBool, ParamGet
        from std_msgs.msg import Header, Bool, String
        from prometheus_msgs.msg import SwarmCommand
        from visualization_msgs.msg import Marker
        from gazebo_msgs.msg import ContactsState

        rospy.set_param("/use_sim_time", True)
        rospy.init_node("forest_sitl", disable_signals=True)
        mavros_topic = "/uav1/mavros" if a.stage == "forest" else "/mavros"
        lio_topic = "/uav1/drone_Odometry"
        high_topic = "/uav1/drone_Odom_high_freq"
        traj_topic = "/uav1/planning/ego/traj_cmd"
        setpoint_pub = (
            rospy.Publisher(
                mavros_topic + "/setpoint_raw/local", PositionTarget, queue_size=10
            )
            if a.stage == "hover"
            else None
        )
        station_pub = (
            rospy.Publisher(
                "/uav1/prometheus/swarm_command", SwarmCommand, queue_size=10
            )
            if a.stage == "forest"
            else None
        )
        mission_events = []
        def mission_cb(m):
            nonlocal trigger_sent
            mission_events.append((rospy.Time.now().to_sec(), m.data))
            if m.data == "planning" and not trigger_sent:
                trigger_sent = True
                arrivals.append((0, rospy.Time.now().to_sec()))
                print("Shared OFFBOARD gate started the EGO task.", flush=True)
        mission_sub = rospy.Subscriber("/uav1/planning/mission_state", String, mission_cb)

        def station_command(mode, yaw=0):
            nonlocal station_id
            station_id += 1
            m = SwarmCommand(
                header=Header(stamp=rospy.Time.now()),
                Mode=mode,
                Command_ID=station_id,
                source="simulation_station",
                yaw_ref=yaw,
            )
            station_pub.publish(m)

        def accepted_goal_cb(m):
            # Observe the native module's yellow relocation markers; never
            # choose or modify a navigation goal from the simulator.
            i = m.id - 100 + 1
            if m.action == Marker.ADD and 1 <= i < len(accepted_goals):
                accepted_goals[i] = [
                    m.pose.position.x,
                    m.pose.position.y,
                    m.pose.position.z,
                ]

        lidar_pub = rospy.Publisher("/sim/mid360/lidar", CustomMsg, queue_size=10)

        def plant_cb(m):
            nonlocal initial
            row = values(m)
            with lock:
                truth.append(row)

        def state_cb(m):
            nonlocal state
            state = m
            state_history.append(
                (rospy.Time.now().to_sec(), m.connected, m.armed, m.mode)
            )

        def command_cb(m):
            nonlocal cmd
            cmd = m
            commands.append(
                (m.header.stamp.to_sec(), m.position.x, m.position.y, m.position.z)
            )

        def high_cb(m):
            high.append(values(m))

        def vision_cb(m):
            nonlocal last_vision
            last_vision = m.header.stamp.to_sec()

        def contact_cb(m):
            nonlocal contact_frames
            rows = contact_records(m)
            with lock:
                contact_frames += 1
                contact_times.append(m.header.stamp.to_sec())
                contact_rows.extend(rows)
            if rows:
                contact_event.set()

        rospy.Subscriber("/sim/plant/odom", Odometry, plant_cb, queue_size=5000)
        if tree_enabled:
            rospy.Subscriber(
                "/sim/plant/tree_contacts", ContactsState, contact_cb, queue_size=1000
            )
        rospy.Subscriber(mavros_topic + "/state", State, state_cb, queue_size=100)
        rospy.Subscriber(
            mavros_topic + "/local_position/odom",
            Odometry,
            lambda m: fcu.append(values(m)),
            queue_size=1000,
        )
        rospy.Subscriber(
            lio_topic, Odometry, lambda m: lio.append(values(m)), queue_size=1000
        )
        rospy.Subscriber(high_topic, Odometry, high_cb, queue_size=1000)
        rospy.Subscriber(traj_topic, PositionCommand, command_cb, queue_size=10)
        rospy.Subscriber(
            "/sim/mid360/imu",
            Imu,
            lambda m: imu_rows.append(
                (
                    m.header.stamp.to_sec(),
                    m.linear_acceleration.x,
                    m.linear_acceleration.y,
                    m.linear_acceleration.z,
                    m.angular_velocity.x,
                    m.angular_velocity.y,
                    m.angular_velocity.z,
                )
            ),
            queue_size=5000,
        )
        if a.stage == "forest":
            rospy.Subscriber(
                "/uav_1_ego_planner_node/goal_point",
                Marker,
                accepted_goal_cb,
                queue_size=100,
            )
            rospy.Subscriber(
                mavros_topic + "/vision_pose/pose", PoseStamped, vision_cb, queue_size=1
            )
        world_rows = []
        world_targets = []
        fcu_targets = []
        world_clouds = []
        lio_clouds = []
        ready_state = {"value": False, "first_sim": None}

        def world_cb(m):
            world_rows.append(values(m))

        def ready_cb(m):
            if m.data and ready_state["first_sim"] is None:
                ready_state["first_sim"] = rospy.Time.now().to_sec()
            ready_state["value"] = bool(m.data)

        def target_row(m, store):
            store.append(
                (
                    m.header.stamp.to_sec(),
                    int(m.type_mask),
                    m.position.x,
                    m.position.y,
                    m.position.z,
                    m.velocity.x,
                    m.velocity.y,
                    m.velocity.z,
                    float(m.yaw),
                    m.header.frame_id,
                )
            )

        def cloud_row(m):
            step = m.point_step
            count = m.width * m.height
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, step)[:count]
            xyz = np.empty((count, 3), dtype=float)
            for axis, name in enumerate(("x", "y", "z")):
                offset = next(f.offset for f in m.fields if f.name == name)
                xyz[:, axis] = (
                    np.ascontiguousarray(raw[:, offset : offset + 4])
                    .view("<f4")
                    .ravel()
                )
            return xyz[np.isfinite(xyz).all(axis=1)]

        def lio_cloud_cb(m):
            if ready_state["value"] and len(lio_clouds) < 2:
                lio_clouds.append(cloud_row(m))

        if a.world_frame:
            rospy.Subscriber("/uav1/world/odom", Odometry, world_cb, queue_size=2000)
            rospy.Subscriber(
                "/uav1/world/setpoint_raw/local",
                PositionTarget,
                lambda m: target_row(m, world_targets),
                queue_size=1000,
            )
            rospy.Subscriber(
                mavros_topic + "/setpoint_raw/local",
                PositionTarget,
                lambda m: target_row(m, fcu_targets),
                queue_size=1000,
            )
            rospy.Subscriber(
                "/uav1/world/cloud",
                PointCloud2,
                lambda m: (
                    world_clouds.append(cloud_row(m)) if len(world_clouds) < 2 else None
                ),
                queue_size=2,
            )
            rospy.Subscriber(
                "/uav1/drone_cloud_registered", PointCloud2, lio_cloud_cb, queue_size=2
            )
            rospy.Subscriber("/uav1/frame_ready", Bool, ready_cb, queue_size=10)
        flight = launch(
            [binary, "-i", a.instance, "-d", "-s", "etc/init.d-posix/rcS"], "px4.log"
        )
        physics = launch(
            [
                "gzserver",
                "--verbose",
                out / "forest.world",
                "-s",
                "/opt/ros/noetic/lib/libgazebo_ros_api_plugin.so",
            ],
            "gazebo.log",
        )
        # MAVROS measures connection loss in wall time; PX4 heartbeats follow
        # the slowed simulation clock. Keep a finite, speed-aware watchdog.
        import rospkg

        mavros_share = Path(rospkg.RosPack().get_path("mavros"))
        mavros_config = yaml.safe_load(
            (ROOT / "Experiment/mavros/launch/px4_config.yaml").read_text()
        )
        mavros_config["conn"]["timeout"] = max(10.0, 3.0 / a.speed)
        if a.world_frame:
            # Mirror Experiment/mavros/launch/px4_mavros_swarm_basic.launch world-mode frames.
            mavros_config["local_position"] = {
                "frame_id": "uav1/fcu_local",
                "tf": {
                    "send": True,
                    "frame_id": "uav1/fcu_local",
                    "child_frame_id": "uav1/base_link",
                    "send_fcu": False,
                },
            }
            mavros_config["imu"]["frame_id"] = "uav1/base_link"
        (out / "mavros_config.yaml").write_text(yaml.safe_dump(mavros_config))
        import xml.etree.ElementTree as ET

        mavros_launch = ET.Element("launch")
        mavros_group = (
            ET.SubElement(mavros_launch, "group", ns="uav1")
            if a.stage == "forest"
            else mavros_launch
        )
        include = ET.SubElement(
            mavros_group, "include", file=str(mavros_share / "launch/node.launch")
        )
        for key, value in {
            "pluginlists_yaml": str(
                ROOT / "Experiment/mavros/launch/px4_pluginlists.yaml"
            ),
            "config_yaml": str(out / "mavros_config.yaml"),
            "gcs_url": "",
            "tgt_component": "1",
            "fcu_url": "udp://127.0.0.1:%d@127.0.0.1:%d"
            % (ports["mavros"], ports["px4"]),
            "tgt_system": str(a.instance + 1),
        }.items():
            ET.SubElement(include, "arg", name=key, value=value)
        ET.ElementTree(mavros_launch).write(out / "mavros.launch", encoding="unicode")
        bridge = launch(["roslaunch", out / "mavros.launch"], "mavros.log")
        deadline = time.monotonic() + 80
        while not truth or truth[-1][0] < 2 or state is None or not state.connected:
            check_required("during startup")
            if time.monotonic() > deadline:
                raise RuntimeError("Physics/PX4/MAVROS startup timeout")
            time.sleep(0.05)
        with lock:
            initial = np.asarray(truth[-1][1:4])
        if terrain_stl is not None:
            # Visual-only undulating forest floor aligned to the settled physical origin.
            from gazebo_msgs.srv import SpawnModel
            from geometry_msgs.msg import Pose

            t_root = ET.Element("sdf", version="1.6")
            t_model = terrain_visual_model(terrain_stl, initial)
            t_root.append(t_model)
            t_xml = ET.tostring(t_root, encoding="unicode")
            (out / "forest_terrain.sdf").write_text(t_xml)
            world = ET.parse(out / "forest.world")
            world.getroot().find("world").append(t_model)
            world.write(out / "forest.world", encoding="unicode")
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
            pose = Pose()
            pose.orientation.w = 1
            spawned_terrain = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(
                "forest_terrain_visual", t_xml, "", pose, "world"
            )
            if not spawned_terrain.success:
                raise RuntimeError(
                    "Forest terrain visual spawn failed: "
                    + spawned_terrain.status_message
                )
        if tree_enabled:
            # Fit in navigation-local coordinates, spawn only after the actual
            # settled physical origin is known. Persist the exact same world.
            from gazebo_msgs.srv import SpawnModel
            from geometry_msgs.msg import Pose

            root = ET.Element("sdf", version="1.6")
            model = geometry_model(geometry, initial)
            root.append(model)
            xml = ET.tostring(root, encoding="unicode")
            (out / "forest_collisions.sdf").write_text(xml)
            world = ET.parse(out / "forest.world")
            world.getroot().find("world").append(model)
            world.write(out / "forest.world", encoding="unicode")
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
            pose = Pose()
            pose.orientation.w = 1
            spawned = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(
                "forest_collision_geometry", xml, "", pose, "world"
            )
            if not spawned.success:
                raise RuntimeError(
                    "Forest geometry spawn failed: " + spawned.status_message
                )
            from gazebo_msgs.srv import GetModelState

            deadline = time.monotonic() + 10
            while True:
                actual = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)(
                    "forest_collision_geometry", "world"
                )
                if actual.success:
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError("Spawned forest geometry not visible in physics")
                time.sleep(0.02)
            physical_offset = np.array(
                [actual.pose.position.x, actual.pose.position.y, actual.pose.position.z]
            )
            if np.linalg.norm(physical_offset - initial) > 1e-6:
                raise RuntimeError("Forest collision coordinate alignment failed")
            write_json(
                out / "forest_geometry_alignment.json",
                {
                    "frame": "world",
                    "gazebo_offset": initial,
                    "counts": geometry["counts"],
                    "verified_physical_offset": physical_offset,
                    "method": "PCD map to local world, then actual settled Gazebo initial translation",
                },
            )
        if a.stage == "forest":
            mapping = launch(["roslaunch", out / "modules.launch"], "navigation.log")
        if a.gui in ("both", "rviz"):
            write_json(
                out / "visual_scene.json",
                {
                    "initial": initial,
                    "goals": goals,
                    "lio_topic": high_topic,
                    "fcu_topic": mavros_topic + "/local_position/odom",
                    "state_topic": mavros_topic + "/state",
                },
            )
            launch(
                [
                    sys.executable,
                    ROOT / "Simulation/px4_forest/scripts/visualize_sitl.py",
                    out,
                ],
                "visualization.log",
            )
            windows.append(
                (
                    "rviz",
                    launch(
                        [
                            "rviz",
                            "-d",
                            ROOT / "Simulation/px4_forest/config/forest.rviz",
                        ],
                        "rviz.log",
                        critical=False,
                    ),
                )
            )
        if a.gui in ("both", "gazebo"):
            windows.append(
                ("gazebo", launch(["gzclient"], "gazebo_gui.log", critical=False))
            )
        start_sim = rospy.Time.now().to_sec()
        next_end = start_sim + 0.2
        last_setpoint = -1
        last_service = -10
        last_print = -10
        set_mode = rospy.ServiceProxy(mavros_topic + "/set_mode", SetMode)
        arm = rospy.ServiceProxy(mavros_topic + "/cmd/arming", CommandBool)
        get_param = rospy.ServiceProxy(mavros_topic + "/param/get", ParamGet)
        deadline = time.monotonic() + a.duration / a.speed + 180
        while rospy.Time.now().to_sec() - start_sim < a.duration:
            if contact_event.is_set():
                raise TreeContactDetected("Physical Iris/tree contact detected")
            if (
                tree_enabled
                and rospy.Time.now().to_sec() - start_sim > 8
                and not contact_frames
            ):
                raise RuntimeError(
                    "Tree contact observer unavailable; rebuild forest plant plugin"
                )
            check_required("during flight")
            if time.monotonic() > deadline:
                raise RuntimeError("SITL wall-clock timeout")
            for name, p in windows:
                if p.poll() not in (None, 0) and name not in ui_errors:
                    ui_errors.append(name)
                    print(
                        "Visualization failed: " + name + "; inspect GUI log",
                        flush=True,
                    )
            now = rospy.Time.now().to_sec()
            if a.stage == "forest" and truth[-1][0] >= next_end:
                with lock:
                    history = np.asarray(truth[-300:])
                if next_end - 0.1 < history[0, 0]:
                    raise RuntimeError("Sensor history underflow")
                if now - next_end > 0.4:
                    raise RuntimeError("PCD sensor fell behind physics by >0.4 s")
                rays, offsets, lines, refl = templates[frame % len(templates)]
                times = next_end - 0.1 + offsets * 1e-9
                cycle_began = time.monotonic()
                origins, directions = lidar_motion(history, times, initial, T, E, rays)
                interpolation_s = time.monotonic() - cycle_began
                began = time.monotonic()
                ranges = renderer.scan_world(directions, origins, 0.5)
                render.append(time.monotonic() - began)
                points = np.zeros(len(rays), dtype=POINT_DTYPE)
                points["offset_time"] = offsets
                points["xyz"] = rays * ranges[:, None]
                points["line"] = lines
                points["reflectivity"] = np.where(ranges > 0, refl, 0)
                transport_began = time.monotonic()
                lidar_pub.publish(pack_scan(frame, next_end - 0.1, points))
                pipeline.append(
                    (
                        next_end,
                        interpolation_s,
                        render[-1],
                        time.monotonic() - transport_began,
                        time.monotonic() - cycle_began,
                        rospy.Time.now().to_sec() - next_end,
                    )
                )
                frames.append((next_end, int((ranges > 0).sum()), len(rays)))
                frame += 1
                next_end += 0.1
            if a.stage == "hover" and now - last_setpoint >= 0.018:
                target = PositionTarget(
                    header=Header(stamp=rospy.Time.now(), frame_id="world")
                )
                target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
                target.type_mask = (
                    PositionTarget.IGNORE_AFX
                    | PositionTarget.IGNORE_AFY
                    | PositionTarget.IGNORE_AFZ
                    | PositionTarget.IGNORE_YAW_RATE
                )
                if a.stage == "hover":
                    target.position.z = a.takeoff_height
                setpoint_pub.publish(target)
                last_setpoint = now
            if a.stage == "forest" and mission_events and mission_events[-1][1] == "blocked":
                raise RuntimeError("Shared mission handover blocked; see navigation log")
            ready = (
                now - start_sim > 8
                and (a.stage == "hover" or len(lio) > 25)
                and (not a.world_frame or ready_state["value"])
            )
            if a.stage == "hover" and ready and time.monotonic() - last_service > 1:
                if state.mode != "OFFBOARD":
                    set_mode(custom_mode="OFFBOARD")
                elif not state.armed:
                    arm(value=True)
                last_service = time.monotonic()
            if a.stage == "forest" and ready and not trigger_sent:
                # Prestream the native controller's valid takeoff target before
                # ground-station mode/arm requests. Its legacy Idle (0x4000)
                # packet enables zero fields on PX4 1.13 and can falsely clear
                # landed before the actual takeoff request reaches the FCU.
                if (
                    not takeoff_sent
                    and station_pub.get_num_connections()
                    and (not a.world_frame or ready_state["value"])
                ):
                    station_command(SwarmCommand.Takeoff)
                    takeoff_sent = True
                    last_service = time.monotonic()
                elif takeoff_sent and time.monotonic() - last_service > 1:
                    if state.mode != "OFFBOARD":
                        set_mode(custom_mode="OFFBOARD")
                    elif not state.armed:
                        arm(value=True)
                    last_service = time.monotonic()
            if state.armed and state.mode == "OFFBOARD":
                if armed_at is None:
                    armed_at = now
                if a.stage == "hover":
                    if (
                        fcu
                        and abs(fcu[-1][3] - a.takeoff_height) < 0.2
                        and now - armed_at > 6
                    ):
                        if finished is None:
                            finished = now
                elif lio:
                    if trigger_sent:
                        index = len(arrivals)
                        position = np.asarray(lio[-1][1:4])
                        if index < len(goals) and (
                            scan_section_reached(goals[index-1], goals[index], position,
                                                 final=index == len(goals)-1, first=index == 1) if scan_segments else
                            continuous_waypoint_reached(goals[index-1], accepted_goals[index], position,
                                                        final=index == len(goals)-1, first=index == 1) if continuous_grid else
                            np.linalg.norm(position - accepted_goals[index]) < 0.5
                        ):
                            arrivals.append((index, now))
            if (
                a.stage == "forest"
                and len(arrivals) == len(goals)
                and finished is None
                and lio
                and (scan_section_reached(goals[-2], goals[-1], lio[-1][1:4], inset=0.15) if scan_segments else
                     np.linalg.norm(np.asarray(lio[-1][1:4]) - accepted_goals[-1]) < 0.2)
            ):
                finished = now
                settle_origin = np.asarray(lio[-1][1:4])
            if now - last_print > 5:
                status = "SITL %.1fs mode=%s armed=%s lidar=%d" % (
                    now - start_sim, state.mode, state.armed, frame
                )
                if a.stage != "forest" or waypoint_config is None or scan_segments or continuous_grid:
                    takeoff_count = int(a.stage == "forest")
                    status += (" legs=%d/%d" if scan_segments else " goals=%d/%d") % (
                        max(0, len(arrivals) - takeoff_count),
                        len(goals) - takeoff_count,
                    )
                print(status, flush=True)
                last_print = now
            if finished is not None:
                # A goal crossing is not a settled arrival with a physical plant.
                estimate = (
                    np.asarray(lio[-1][1:4])
                    if a.stage == "forest" and lio
                    else np.asarray(fcu[-1][1:4]) if fcu else None
                )
                if (
                    estimate is None
                    or (scan_segments and not scan_section_reached(goals[-2], goals[-1], estimate))
                    or np.linalg.norm(estimate - (settle_origin if scan_segments else accepted_goals[-1])) > 0.2
                ):
                    finished = None
                elif now - finished > 3:
                    break
            time.sleep(0.003)
        for name in (
            "EKF2_AID_MASK",
            "EKF2_HGT_MODE",
            "COM_ARM_WO_GPS",
            "COM_RCL_EXCEPT",
            "COM_OF_LOSS_T",
        ):
            response = get_param(param_id=name)
            param_checks[name] = (
                response.value.real
                if name == "COM_OF_LOSS_T"
                else response.value.integer
            )
        if param_checks["COM_OF_LOSS_T"] <= 0:
            raise RuntimeError("OFFBOARD watchdog was truncated to zero")
        status = proxy.getSystemState("/forest_sitl")[2]
        graph = {
            "publishers": dict(status[0]),
            "subscribers": dict(status[1]),
            "protected_truth_subscribers_in_navigation": [
                (t, n)
                for t, nodes in status[1]
                for n in nodes
                if t == "/sim/plant/odom"
                and (
                    "mapping" in n.lower()
                    or "ego" in n
                    or "swarm" in n
                    or n.endswith("/mavros")
                )
            ],
        }
        if a.stage == "forest":
            expected = {
                mavros_topic + "/setpoint_raw/local": "/swarm_controller_uav_1",
                mavros_topic + "/vision_pose/pose": "/swarm_estimator_uav_1",
                traj_topic: "/uav1_traj_server",
            }
            if a.world_frame:
                # The adapter owns the FCU-side boundary and the public world topics.
                expected = {
                    mavros_topic + "/setpoint_raw/local": "/swarm_frame_adapter_uav_1",
                    mavros_topic + "/vision_pose/pose": "/swarm_estimator_uav_1",
                    traj_topic: "/uav1_traj_server",
                    "/uav1/world/odom": "/swarm_frame_adapter_uav_1",
                    "/uav1/world/cloud": "/swarm_frame_adapter_uav_1",
                    "/uav1/prometheus/drone_state": "/swarm_frame_adapter_uav_1",
                }
            graph["module_publishers_valid"] = all(
                graph["publishers"].get(t) == [n] for t, n in expected.items()
            )
            if not graph["module_publishers_valid"]:
                raise RuntimeError("Native module publisher ownership audit failed")
        if graph["protected_truth_subscribers_in_navigation"]:
            raise RuntimeError("Truth leaked into navigation")
        if world_evidence is None and a.stage == "forest" and a.world_frame:
            from world_frame_evidence import assess as assess_world_frame

            try:
                world_evidence = assess_world_frame(
                    world_rows,
                    fcu,
                    _expand_targets(world_targets),
                    _expand_targets(fcu_targets),
                    world_clouds,
                    lio_clouds,
                    local_map,
                    ready_state["first_sim"],
                )
            except Exception as exc:
                world_evidence = {
                    "world_frame": True,
                    "passed": False,
                    "failures": ["world-frame evidence unavailable: " + str(exc)],
                }
            write_json(out / "world_frame_evidence.json", world_evidence)
        if a.stage == "forest":
            write_json(
                out / "module_params.json",
                {
                    k: rospy.get_param(k)
                    for k in (
                        "/uav_1_ego_planner_node",
                        "/swarm_controller_uav_1",
                        "/swarm_estimator_uav_1",
                        "/ego_traj_to_cmd_uav_1",
                        "/swarm_frame_adapter_uav_1",
                        "/mapping",
                        "/preprocess",
                        "/common",
                    )
                    if rospy.has_param(k)
                },
            )
        with lock:
            last_truth = np.asarray(truth[-1][1:4]) - initial
        success = (
            finished is not None
            and (scan_section_reached(goals[-2], goals[-1], last_truth) if scan_segments else
                 np.linalg.norm(last_truth - accepted_goals[-1]) < 0.3)
            and state.armed
            and state.mode == "OFFBOARD"
            and (world_evidence is None or world_evidence["passed"])
        )
        if world_evidence is not None and not world_evidence["passed"]:
            errors.extend(
                "World-frame evidence failed: " + f for f in world_evidence["failures"]
            )
        if a.stage == "forest" and (
            param_checks["EKF2_AID_MASK"] != 24 or param_checks["EKF2_HGT_MODE"] != 3
        ):
            raise RuntimeError("GNSS-denied EKF parameters not active")
        if not success:
            errors.append(
                "Scan did not finish and settle in the terminal section while armed in OFFBOARD"
                if scan_segments else "Mission did not settle within the goal tolerance while armed in OFFBOARD"
            )
        if a.stage == "forest":
            # Stop time before potentially expensive independent acceptance. No
            # truth-based feedback enters navigation or sensor timing.
            from std_srvs.srv import Empty

            rospy.ServiceProxy("/gazebo/pause_physics", Empty)()
            with lock:
                flight_end = truth[-1][0]
                collision_truth = np.asarray(truth).copy()
            collision_truth[:, 1:4] -= initial
            grid_params = rospy.get_param("/uav_1_ego_planner_node/grid_map")
            collision = assess_collision(collision_truth)
            write_json(out / "collision_evidence.json", collision)
            if not collision["passed"]:
                success = False
                errors.append(
                    "Forest collision acceptance failed: " + collision["status"]
                )
        if tree_enabled and contact_event.is_set():
            raise TreeContactDetected(
                "Physical Iris/tree contact detected during final audit"
            )
        if a.keep_open and success and any(p.poll() is None for _, p in windows):
            from std_srvs.srv import Empty

            rospy.ServiceProxy("/gazebo/pause_physics", Empty)()
            print(
                "Mission passed; physics paused for inspection. Close GUI windows or press Ctrl+C to finish.",
                flush=True,
            )
            try:
                while any(p.poll() is None for _, p in windows):
                    time.sleep(0.2)
            except KeyboardInterrupt:
                pass
    except TreeContactDetected as exc:
        errors.append(str(exc))
        success = False
        from std_srvs.srv import Empty

        try:
            rospy.ServiceProxy("/gazebo/pause_physics", Empty)()
            with lock:
                flight_end = max(
                    truth[-1][0] if truth else 0,
                    max((r["sim_time_s"] for r in contact_rows), default=0),
                )
            if a.keep_contact_open and any(p.poll() is None for _, p in windows):
                print(
                    "Tree contact: physics paused, task FAILED. Close windows or Ctrl+C to save evidence.",
                    flush=True,
                )
                try:
                    while any(p.poll() is None for _, p in windows):
                        time.sleep(0.2)
                except KeyboardInterrupt:
                    pass
        except Exception as pause_error:
            errors.append("Contact pause failed: " + str(pause_error))
    except KeyboardInterrupt:
        errors.append("Run interrupted")
    except Exception as exc:
        errors.append(type(exc).__name__ + ": " + str(exc))
        traceback.print_exc()
    finally:
        # One interrupt starts shutdown; repeats must not abort its finally block.
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        print(
            "Stopping this run's processes; waiting for cleanup before saving the report.",
            flush=True,
        )
        if a.stage == "forest" and grid_params is None and "rospy" in locals():
            try:
                grid_params = rospy.get_param("/uav_1_ego_planner_node/grid_map")
            except Exception:
                pass
        flight_end = (
            flight_end if flight_end is not None else truth[-1][0] if truth else None
        )
        # Include ROS descendants that created their own sessions. Keep clock
        # and master until navigation has exited, then shut down the rest.
        keep = [
            q.pid for q in procs if process_logs[q.pid] in ("gazebo.log", "roscore.log")
        ]
        cleanup = stop_owned(out, keep_alive=keep)
        for q in procs:
            if q.poll() is not None:
                q.wait()
        if cleanup["remaining"]:
            success = False
            errors.append("Process cleanup incomplete; inspect cleanup.json")
        print("Process cleanup: " + cleanup["status"], flush=True)
        if "rospy" in locals():
            rospy.signal_shutdown("SITL complete")
        for h in handles:
            h.close()
        save_trajectory(out / "plant_world.tum", truth)
        mission_truth = [
            r for r in truth if flight_end is not None and r[0] <= flight_end
        ]
        raw = np.asarray(mission_truth).reshape(-1, 8)
        lio = [r for r in lio if flight_end is not None and r[0] <= flight_end]
        fcu = [r for r in fcu if flight_end is not None and r[0] <= flight_end]
        high = [r for r in high if flight_end is not None and r[0] <= flight_end]
        imu_rows = [
            r for r in imu_rows if flight_end is not None and r[0] <= flight_end
        ]
        local = raw.copy()
        if initial is not None and len(local):
            local[:, 1:4] -= initial
        segment_evidence = None
        continuous_evidence = None
        if scan_segments:
            trigger_stamp = arrivals[0][1] if arrivals else float("inf")
            segment_evidence = ordered_scan_sections(local, goals, trigger_stamp)
            window = local[local[:, 0] >= local[-1, 0] - 3] if len(local) else local
            settled = (len(window) > 1 and window[-1, 0] - window[0, 0] >= 2.95 and
                       np.max(np.linalg.norm(window[:, 1:4] - window[0, 1:4], axis=1)) <= 0.2 and
                       all(scan_section_reached(goals[-2], goals[-1], point) for point in window[:, 1:4]))
            segment_evidence["settled_at_end"] = bool(settled)
            write_json(out / "scan_segment_evidence.json", segment_evidence)
            if not segment_evidence["complete"] or not settled:
                errors.append("Physics did not confirm ordered scan legs and settling in the terminal region")
                success = False
        elif continuous_grid:
            trigger_stamp = arrivals[0][1] if arrivals else float("inf")
            continuous_evidence = ordered_continuous_waypoints(local, accepted_goals, trigger_stamp)
            window = local[local[:, 0] >= local[-1, 0] - 3] if len(local) else local
            settled = (len(window) > 1 and window[-1, 0] - window[0, 0] >= 2.95 and
                       np.max(np.linalg.norm(window[:, 1:4] - accepted_goals[-1], axis=1)) <= 0.3)
            continuous_evidence["settled_at_end"] = bool(settled)
            write_json(out / "continuous_waypoint_evidence.json", continuous_evidence)
            if not continuous_evidence["complete"] or not settled:
                errors.append("Physics did not confirm ordered continuous waypoints and settling at the final goal")
                success = False
        if a.stage == "forest" and collision["status"] == "not_applicable":
            try:
                if initial is None:
                    raise ValueError("No initial physical origin")
                collision = assess_collision(local)
            except Exception as exc:
                collision = {
                    "status": "unavailable",
                    "passed": False,
                    "reason": str(exc),
                }
            if not collision["passed"]:
                success = False
                errors.append(
                    "Forest collision acceptance failed: " + collision["status"]
                )
        if a.stage == "forest":
            write_json(out / "collision_evidence.json", collision)
        contacts = [
            r
            for r in contact_rows
            if flight_end is not None and r["sim_time_s"] <= flight_end
        ]
        tree_contact = contact_acceptance(
            contacts,
            contact_frames,
            tree_enabled,
            contact_times,
            (float(raw[0, 0]), flight_end) if len(raw) else None,
        )
        write_json(out / "tree_contact_evidence.json", tree_contact)
        write_json(out / "tree_contacts.json", contacts)
        if tree_enabled and not tree_contact["passed"]:
            success = False
            errors.append(
                "Physical tree contact acceptance failed: " + tree_contact["status"]
            )
        save_trajectory(out / "truth.tum", local)
        est = save_trajectory(out / "lio.tum", lio)
        save_trajectory(out / "fcu.tum", fcu)
        save_trajectory(out / "lio_high_freq.tum", high)
        evidence = None
        if coverage is not None and len(local):
            sampled = local[::25]
            world = to_world(sampled[:, 1:4], map_origin, world_R)
            rows, evidence = footprint_evidence(coverage, world, 0.25)
            np.savetxt(
                out / "footprint_evidence.csv",
                np.column_stack([sampled[:, 0], rows]),
                delimiter=",",
                header="stamp,center_unknown,cells,unknown,endpoint",
            )
        np.savetxt(
            out / "imu.csv",
            np.asarray(imu_rows).reshape(-1, 7),
            delimiter=",",
            header="stamp,ax_g,ay_g,az_g,gx,gy,gz",
        )
        np.savetxt(
            out / "sensor_timing.csv",
            np.asarray(pipeline).reshape(-1, 6),
            delimiter=",",
            header="scan_end,interpolation_wall_s,render_wall_s,transport_wall_s,total_wall_s,published_lag_sim_s",
        )
        np.savetxt(
            out / "frames.csv",
            np.asarray(frames).reshape(-1, 3),
            delimiter=",",
            header="scan_end,hits,rays",
        )
        np.savetxt(
            out / "commands.csv",
            np.asarray(commands).reshape(-1, 4),
            delimiter=",",
            header="stamp,x,y,z",
        )
        write_json(out / "graph.json", graph)
        write_json(
            out / "result.json",
            {
                "status": "ok" if success and not errors else "failed",
                "errors": errors,
                "stage": a.stage,
                "cleanup": cleanup,
                "collision": collision,
                "tree_contact": tree_contact,
                "forest_geometry_counts": geometry["counts"] if geometry else {},
                "visualization": {"mode": a.gui, "failed_windows": ui_errors},
                "flight_end_sim_s": flight_end,
                "goals": goals,
                "accepted_goals": accepted_goals,
                "scan_segment_evidence": segment_evidence,
                "continuous_waypoint_evidence": continuous_evidence,
                "module_alignment": module_info,
                "native_trigger_sent": trigger_sent,
                "mission_handover_events": mission_events,
                "arrivals": arrivals,
                "armed_at_sim_s": armed_at,
                "state_history": state_history,
                "gps_enabled": a.stage == "hover",
                "parameter_checks": param_checks,
                "initial_gazebo_position": initial,
                "final_position": local[-1, 1:4] if len(local) else None,
                "world_frame": a.world_frame,
                "world_frame_evidence": world_evidence,
                "goal_error_m": (
                    float(np.linalg.norm(local[-1, 1:4] - accepted_goals[-1]))
                    if len(local)
                    else None
                ),
                "goal_min_lio_distance_m": (
                    [
                        float(np.min(np.linalg.norm(est[:, 1:4] - g, axis=1)))
                        for g in accepted_goals
                    ]
                    if len(est)
                    else []
                ),
                "requested_goal_min_lio_distance_m": (
                    [
                        float(np.min(np.linalg.norm(est[:, 1:4] - g, axis=1)))
                        for g in goals
                    ]
                    if len(est)
                    else []
                ),
                "lio_frames": len(est),
                "lidar_frames": frame,
                "high_freq_poses": len(high),
                "vision_last_stamp": last_vision,
                "render_wall_s": summary(render),
                "sensor_pipeline": {
                    key: summary(np.asarray(pipeline)[:, i])
                    for i, key in enumerate(
                        [
                            "scan_end",
                            "interpolation_wall_s",
                            "render_wall_s",
                            "transport_wall_s",
                            "total_wall_s",
                            "published_lag_sim_s",
                        ]
                    )
                    if i and pipeline
                },
                "wall_s": time.monotonic() - started,
                "footprint_evidence": evidence,
                "comparison": (
                    trajectory_comparison(est, local)
                    if len(est) > 1 and len(local) > 1
                    else {}
                ),
                "limits": [
                    "PX4 software flight stack on computer; no physical flight controller.",
                    (
                        "Gazebo Iris dynamics with fitted static trunk/coarse-branch shapes; unmodeled forest remains."
                        if tree_enabled
                        else "Physical forest collision explicitly disabled or not applicable."
                    ),
                    "ROS LIO IMU from actual physics specific force in g; PX4 uses standard simulated IMU.",
                    "LIO/world origin based on stable initial body position; truth used only for sensor rendering and evaluation.",
                    "This isolated single-UAV test does not validate swarm flight or measured sensor realism.",
                ]
                + (
                    [
                        "World mode proves a fixed uav1/lio_init->world and uav1/fcu_local->world transform, command inversion and map agreement for one UAV; it does not validate two-aircraft alignment."
                    ]
                    if a.world_frame
                    else []
                ),
            },
        )
        print(out / "result.json", flush=True)
    if not success or errors:
        raise SystemExit("SITL validation failed")


if __name__ == "__main__":
    main()
