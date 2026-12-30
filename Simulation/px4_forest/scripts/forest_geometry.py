"""Export the Fast-LIO2 cylinders of a forest scene to Gazebo and plot them."""

import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from geometry_from_trunks import geometry_from_trunks


def geometry_model(geometry, offset=(0, 0, 0)):
    model = ET.Element("model", name="forest_collision_geometry")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, offset)) + " 0 0 0"
    for i, c in enumerate(geometry["colliders"]):
        a = np.asarray(c["a"], dtype=float)
        b = np.asarray(c["b"], dtype=float)
        d = b - a
        length = float(np.linalg.norm(d))
        if (
            not np.isfinite([*a, *b, c["radius"]]).all()
            or length <= 0
            or c["radius"] <= 0
        ):
            raise ValueError("Invalid collider")
        axis = d / length
        cross = np.cross([0, 0, 1], axis)
        sine = np.linalg.norm(cross)
        if sine < 1e-12:
            rotation = Rotation.from_rotvec([np.pi, 0, 0] if axis[2] < 0 else [0, 0, 0])
        else:
            rotation = Rotation.from_rotvec(cross / sine * np.arctan2(sine, axis[2]))
        pose = np.r_[(a + b) / 2, rotation.as_euler("xyz")]
        link = ET.SubElement(model, "link", name=f"{c['kind']}_{i:04d}")
        ET.SubElement(link, "pose").text = " ".join(map(str, pose))
        item = ET.SubElement(link, "collision", name="collision")
        cylinder = ET.SubElement(ET.SubElement(item, "geometry"), "cylinder")
        ET.SubElement(cylinder, "radius").text = str(c["radius"])
        ET.SubElement(cylinder, "length").text = str(length)
        surface = ET.SubElement(item, "surface")
        ode = ET.SubElement(ET.SubElement(surface, "contact"), "ode")
        for key, value in {
            "kp": 1e6,
            "kd": 100,
            "max_vel": 1,
            "min_depth": 0.0001,
        }.items():
            ET.SubElement(ode, key).text = str(value)
        visual = ET.SubElement(link, "visual", name="visual")
        ET.SubElement(visual, "geometry").append(
            ET.fromstring(ET.tostring(cylinder))
        )
        material = ET.SubElement(visual, "material")
        if c.get("kind") == "trunk_ground" or c.get("inferred_ground"):
            # Lighter warm-tan translucent bark distinguishes inferred ground
            # extensions from directly observed dark-brown trunk segments.
            ET.SubElement(material, "ambient").text = "0.48 0.35 0.20 0.78"
            ET.SubElement(material, "diffuse").text = "0.62 0.46 0.28 0.78"
        else:
            ET.SubElement(material, "ambient").text = "0.28 0.16 0.08 1"
            ET.SubElement(material, "diffuse").text = "0.38 0.23 0.12 1"
    return model


def plot_geometry(points, geometry, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    sampled = points[:: max(1, int(np.ceil(len(points) / 150000)))]
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    axes[0].scatter(sampled[:, 0], sampled[:, 1], s=0.3, c="gray", alpha=0.3)
    axes[1].scatter(sampled[:, 0], sampled[:, 2], s=0.3, c="gray", alpha=0.3)
    for c in geometry["colliders"]:
        a = np.asarray(c["a"])
        b = np.asarray(c["b"])
        color = "tan" if c["kind"] == "trunk_ground" else "brown"
        axes[0].add_patch(Circle(a[:2], c["radius"], fill=False, color=color, lw=1))
        axes[1].plot([a[0], b[0]], [a[2], b[2]], color=color, lw=1)
    axes[0].set(xlabel="local x (m)", ylabel="local y (m)")
    axes[0].set_aspect("equal")
    axes[1].set(xlabel="local x (m)", ylabel="local z (m)")
    for ax in axes:
        ax.grid(True)
    fig.suptitle(f"Fast-LIO2 tracks ({geometry['counts']['trunk']}) and terrain extensions")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_tree_details(points, geometry, path):
    """Orthogonal PCD/cylinder overlays for the three longest accepted trees."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    trees = [c for c in geometry["colliders"] if c["kind"] == "trunk"]
    trees.sort(key=lambda c: np.linalg.norm(np.subtract(c["b"], c["a"])), reverse=True)
    fig = plt.figure(figsize=(15, 6))
    for j, c in enumerate(trees[:3]):
        a, b = np.asarray(c["a"]), np.asarray(c["b"])
        center = (a + b) / 2
        mask = (
            (np.linalg.norm(points[:, :2] - center[:2], axis=1) < 1.5)
            & (points[:, 2] > a[2] - 0.4)
            & (points[:, 2] < b[2] + 0.6)
        )
        q = points[mask]
        q = q[:: max(1, int(np.ceil(len(q) / 16000)))]
        ax = fig.add_subplot(1, 3, j + 1)
        horizontal = int(np.argmax(abs(b[:2] - a[:2])))
        ax.scatter(q[:, horizontal], q[:, 2], s=0.6, c="gray", alpha=0.25)
        d = b - a
        normal = np.array([d[2], -d[horizontal]])
        offset = c["radius"] * normal / np.linalg.norm(normal)
        axis = np.array([a, b])[:, [horizontal, 2]]
        outline = np.vstack((axis + offset, axis[::-1] - offset, axis[0] + offset))
        ax.plot(*outline.T, color="saddlebrown", lw=1)
        ax.plot(*axis.T, c="red", lw=1)
        ax.set(
            xlabel="local " + ("x" if horizontal == 0 else "y") + " (m)",
            ylabel="local z (m)",
            title=f"Fast-LIO2 track {c['tree_id']}, {c['observations']} observations",
        )
        ax.set_aspect("equal")
        ax.grid(alpha=0.2)
    fig.suptitle(
        "Fast-LIO2 observed cylinders (brown), axes (red) and replayed point cloud (gray)"
    )
    fig.tight_layout(rect=[0, 0, 1, 0.88])
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--takeoff-height", type=float, default=1.5)
    p.add_argument("--trunk-min-observations", type=int, default=2)
    a = p.parse_args()
    if a.output.exists():
        p.error("Use a new output directory")
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "forest_lio/scripts"))
    from renderer import read_pcd
    from scene import to_local

    scene = json.loads(a.scene.read_text())
    origin = np.asarray(scene["origin_world"], dtype=float)
    origin[2] -= a.takeoff_height
    points = to_local(
        read_pcd(scene["map"]), origin, np.asarray(scene["rotation_world_from_local"])
    )
    geometry = geometry_from_trunks(
        a.scene, None, points, takeoff_height=a.takeoff_height, scene=scene,
        min_observations=a.trunk_min_observations,
    )
    geometry.update(scene=str(a.scene.resolve()), map_origin_world=origin.tolist())
    a.output.mkdir(parents=True)
    (a.output / "geometry.json").write_text(json.dumps(geometry, indent=2) + "\n")
    root = ET.Element("sdf", version="1.6")
    root.append(geometry_model(geometry))
    ET.ElementTree(root).write(a.output / "forest_collisions.sdf", encoding="unicode")
    plot_geometry(points, geometry, a.output / "geometry_overview.png")
    plot_tree_details(points, geometry, a.output / "tree_closeups.png")
    print(json.dumps(geometry["counts"]))
    print(a.output / "geometry.json")
    if not geometry["counts"]["trunk"]:
        raise SystemExit("No supported trunks found")


if __name__ == "__main__":
    main()
