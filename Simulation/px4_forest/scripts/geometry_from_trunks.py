"""Convert Fast-LIO2 TrunkMapper snapshots into scene-local Gazebo cylinders."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from forest_terrain import ground_geometry

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "forest_lio/scripts"))
from trunk_snapshot import load_trunk_snapshot, parse_trunks, parse_trunks_text


def transform_trees_to_local(trees, scene, takeoff_height):
    """Map trunk parameters from the source world into the scene local frame."""
    origin = np.asarray(scene["origin_world"], dtype=float)
    origin[2] -= takeoff_height
    rotation = np.asarray(scene["rotation_world_from_local"], dtype=float)
    trees = [tree.copy() for tree in trees]
    for tree in trees:
        tree["a"] = (np.asarray(tree["a"], dtype=float) - origin) @ rotation
        tree["b"] = (np.asarray(tree["b"], dtype=float) - origin) @ rotation
        tree["axis"] = np.asarray(tree["axis"], dtype=float) @ rotation
    return trees


def colliders_from_trunks(trees, z_offset=0.0):
    colliders = []
    for tree in trees:
        a = np.asarray(tree["a"], dtype=float).copy()
        b = np.asarray(tree["b"], dtype=float).copy()
        a[2] += z_offset
        b[2] += z_offset
        if not np.isfinite([*a, *b, tree["radius"]]).all():
            raise ValueError("Non-finite collider")
        colliders.append(
            {
                "kind": "trunk",
                "tree_id": int(tree["id"]),
                "a": a.tolist(),
                "b": b.tolist(),
                "radius": float(tree["radius"]),
                "coverage": float(tree["coverage"]),
                "observations": int(tree["observations"]),
                "ground_extension_m": 0.0,
            }
        )
    return colliders


def build_geometry(trees, local_map, source_trunks, frame_id=None, z_offset=0.0):
    local_map = np.asarray(local_map, dtype=float)
    colliders = colliders_from_trunks(trees, z_offset=z_offset)
    trees_count = len({collider["tree_id"] for collider in colliders})
    return {
        "schema_version": 3,
        "frame": "world",
        "source_points": len(local_map),
        "local_map_sha256": hashlib.sha256(
            np.ascontiguousarray(local_map, dtype="<f8").tobytes()
        ).hexdigest(),
        "parameters": {
            "source": "online_trunks",
            "trunk_file": str(source_trunks),
            "trunk_frame_id": frame_id,
            "z_offset_m": z_offset,
        },
        "colliders": colliders,
        "counts": {
            "trunk": len(colliders),
            "stem": 0,
            "branch": 0,
            "trees": trees_count,
            "grounded_trees": 0,
            "observed_only_trees": trees_count,
        },
        "extraction_statistics": {
            "source": "online_trunks",
            "observations": sum(collider["observations"] for collider in colliders),
        },
        "limits": [
            "Online trunk positions are expressed in the extractor's LIO frame; "
            "they must match the scene local frame before use.",
            "Only observed trunk segments are modeled; occluded or missed trunks and branches are unmodeled.",
            "Online coverage and observation counts are evidence, not verified unseen surface.",
        ],
    }


def _local_map_from_scene(scene, takeoff_height):
    from renderer import read_pcd
    from scene import to_local

    origin = np.asarray(scene["origin_world"], dtype=float)
    origin[2] -= takeoff_height
    return to_local(
        read_pcd(scene["map"]),
        origin,
        np.asarray(scene["rotation_world_from_local"]),
    )


def scene_trunk_path(scene_path, scene):
    value = scene.get("source_trunks")
    if isinstance(value, str) and value.strip():
        return (Path(scene_path).parent / value).resolve()
    return None


def validate_trunk_dump(scene_path, scene, trunks_path, dump_path):
    """Protect both inputs even when tree collision is disabled or overridden."""
    if dump_path is None:
        return
    dump = Path(dump_path).resolve()
    # TrunkWorker truncates this sibling before renaming it over the dump.
    outputs = (dump, Path(str(dump) + ".tmp").resolve())
    for source in (scene_trunk_path(scene_path, scene), trunks_path):
        if source is None:
            continue
        source = Path(source).resolve()
        for output in outputs:
            if output == source or (output.exists() and source.exists() and output.samefile(source)):
                raise ValueError(f"--dump-trunk-params would overwrite input trunk CSV: {source}")


def load_scene_trunks(scene_path, scene, trunks_path, min_observations,
                      transform_from_source, assume_local_frame):
    if trunks_path is None:
        if assume_local_frame:
            raise ValueError("Scene source_trunks must use the source bag frame")
        trunks_path = scene_trunk_path(scene_path, scene)
        if trunks_path is None:
            raise ValueError(f"Missing source_trunks in {scene_path}. Run bash Simulation/prepare_scene.sh with the source bag.")
        transform_from_source = True
    return load_trunk_snapshot(
        trunks_path, min_observations, transform_from_source=transform_from_source,
        assume_local_frame=assume_local_frame,
    )


def geometry_from_snapshot(scene_path, scene, snapshot, local_map, takeoff_height, z_offset):
    """Use the validated snapshot without rereading a potentially changing CSV."""
    trees = snapshot.trees
    if snapshot.transform_from_source:
        trees = transform_trees_to_local(trees, scene, takeoff_height)
    geometry = build_geometry(
        trees, local_map, snapshot.path, frame_id=snapshot.frame_id, z_offset=z_offset
    )
    geometry["parameters"].update(
        min_observations=snapshot.min_observations,
        transform_from_source=snapshot.transform_from_source,
        takeoff_height_m=takeoff_height,
        snapshot_stamp=snapshot.stamp,
        source_tracks=snapshot.source_tracks,
    )
    geometry["scene"] = str(Path(scene_path).resolve())
    return geometry


def geometry_from_trunks(
    scene_path,
    trunks_path,
    local_map,
    takeoff_height=1.5,
    z_offset=0.0,
    transform_from_source=False,
    assume_local_frame=False,
    min_observations=2,
    ground_trunks=True,
    max_ground_extension=2.2,
    scene=None,
    dump_path=None,
):
    if scene is None:
        scene = json.loads(Path(scene_path).read_text())
    validate_trunk_dump(scene_path, scene, trunks_path, dump_path)
    snapshot = load_scene_trunks(
        scene_path, scene, trunks_path, min_observations, transform_from_source,
        assume_local_frame,
    )
    if local_map is None:
        local_map = _local_map_from_scene(scene, takeoff_height)
    geometry = geometry_from_snapshot(
        scene_path, scene, snapshot, local_map, takeoff_height, z_offset
    )
    if ground_trunks:
        geometry = ground_geometry(
            geometry, local_map=local_map, max_extension=max_ground_extension
        )
    return geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--trunks", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--takeoff-height", type=float, default=1.5)
    parser.add_argument(
        "--z-offset",
        type=float,
        default=0.0,
        help="Added to a/b z to align the LIO origin with the scene local frame",
    )
    parser.add_argument(
        "--transform-from-source",
        action="store_true",
        help="Trunk CSV is in the source bag world; map it with the scene origin/rotation",
    )
    parser.add_argument(
        "--assume-local-frame",
        action="store_true",
        help="Treat a frame_id=world CSV as already in the scene local frame",
    )
    parser.add_argument(
        "--min-observations",
        type=int,
        default=2,
        help="Drop tracks seen by fewer batches (default 2)",
    )
    parser.add_argument(
        "--no-ground-trunks",
        action="store_true",
        help="Keep raw observed online trunk segments without terrain grounding",
    )
    parser.add_argument(
        "--max-ground-extension",
        type=float,
        default=2.2,
        help="Maximum downward trunk extension to local forest terrain in metres (default 2.2)",
    )
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Use a new output directory")
    if args.min_observations < 1:
        parser.error("--min-observations must be at least 1")
    geometry = geometry_from_trunks(
        args.scene,
        args.trunks,
        None,
        args.takeoff_height,
        args.z_offset,
        transform_from_source=args.transform_from_source,
        assume_local_frame=args.assume_local_frame,
        min_observations=args.min_observations,
        ground_trunks=not args.no_ground_trunks,
        max_ground_extension=args.max_ground_extension,
    )
    args.output.mkdir(parents=True)
    (args.output / "geometry.json").write_text(json.dumps(geometry, indent=2) + "\n")
    from forest_geometry import geometry_model

    root = ET.Element("sdf", version="1.6")
    root.append(geometry_model(geometry))
    ET.ElementTree(root).write(args.output / "forest_collisions.sdf", encoding="unicode")
    print(json.dumps(geometry["counts"]))
    print(args.output / "geometry.json")


if __name__ == "__main__":
    main()
