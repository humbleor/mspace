"""CSF forest ground segmentation, visual terrain mesh, and trunk grounding.

Implements a zero-dependency vectorized Cloth Simulation Filter (CSF, Zhang
et al., 2016) to segment true forest ground points from under-canopy LiDAR maps,
exports a lightweight visual-only STL terrain mesh for Gazebo, extends
ungrounded trunk cylinders down to the CSF terrain surface, and prepares
ROI-focused CloudCompare-style height-ramp point clouds for RViz.
"""

import copy
import struct
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

# Zhang et al. (2016) internal spring move ratios indexed by rigidness (1..3).
_CSF_SINGLE_MOVE = (0.0, 0.30, 0.51, 0.657)
_CSF_DOUBLE_MOVE = (0.0, 0.30, 0.42, 0.468)


def terrain_roi(local_map, colliders=None, goals=None, margin=6.0):
    """Return (xmin, xmax, ymin, ymax) covering route/trees plus margin."""
    pts = np.asarray(local_map, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if not len(pts):
        return None
    xs = []
    ys = []
    if colliders:
        for c in colliders:
            xs.extend((float(c["a"][0]), float(c["b"][0])))
            ys.extend((float(c["a"][1]), float(c["b"][1])))
    if goals is not None and len(goals):
        g = np.asarray(goals, dtype=float).reshape(-1, 3)
        xs.extend(g[:, 0].tolist())
        ys.extend(g[:, 1].tolist())
    if xs and ys:
        xmin = max(float(pts[:, 0].min()), float(np.floor(min(xs)) - margin))
        xmax = min(float(pts[:, 0].max()), float(np.ceil(max(xs)) + margin))
        ymin = max(float(pts[:, 1].min()), float(np.floor(min(ys)) - margin))
        ymax = min(float(pts[:, 1].max()), float(np.ceil(max(ys)) + margin))
    else:
        xmin, xmax = float(pts[:, 0].min()), float(pts[:, 0].max())
        ymin, ymax = float(pts[:, 1].min()), float(pts[:, 1].max())
    if xmax - xmin < 1.0 or ymax - ymin < 1.0:
        return None
    return (xmin, xmax, ymin, ymax)


def csf_ground_filter(
    local_map,
    bounds=None,
    resolution=0.75,
    rigidness=2,
    time_step=0.65,
    class_threshold=0.45,
    iterations=300,
    max_slope=0.30,
    height_tol=0.35,
    support_radius=6.0,
    min_ground_cells=10,
):
    """Segment ground points and fit a terrain DEM via Cloth Simulation Filter.

    Returns (dem, ground_mask) where ground_mask is a boolean array over
    local_map, or (None, None) when terrain support is insufficient.
    """
    if resolution <= 0 or not np.isfinite(resolution):
        raise ValueError("Terrain resolution must be positive and finite")
    if rigidness not in (1, 2, 3):
        raise ValueError("CSF rigidness must be 1 (steep), 2 (relief), or 3 (flat)")
    pts = np.asarray(local_map, dtype=float).reshape(-1, 3)
    finite = np.isfinite(pts).all(axis=1)
    if int(finite.sum()) < min_ground_cells:
        return None, None
    if bounds is None:
        bounds = terrain_roi(pts[finite])
        if bounds is None:
            return None, None
    xmin, xmax, ymin, ymax = map(float, bounds)
    roi_mask = (
        finite
        & (pts[:, 0] >= xmin)
        & (pts[:, 0] <= xmax)
        & (pts[:, 1] >= ymin)
        & (pts[:, 1] <= ymax)
    )
    p = pts[roi_mask]
    if len(p) < min_ground_cells:
        return None, None

    nx = max(2, int(np.ceil((xmax - xmin) / resolution)) + 1)
    ny = max(2, int(np.ceil((ymax - ymin) / resolution)) + 1)

    # 1. Invert point cloud (z_inv = -z) and project per-particle terrain ceiling.
    ix = np.clip(np.rint((p[:, 0] - xmin) / resolution).astype(int), 0, nx - 1)
    iy = np.clip(np.rint((p[:, 1] - ymin) / resolution).astype(int), 0, ny - 1)
    h_inv = np.full((nx, ny), -np.inf, dtype=float)
    np.maximum.at(h_inv, (ix, iy), -p[:, 2])
    pop = np.isfinite(h_inv)
    raw_cells = int(pop.sum())
    if raw_cells < min_ground_cells:
        return None, None

    # Reject isolated below-ground multipath spikes (which invert to tall positive spikes).
    px, py = np.nonzero(pop)
    pcoords = np.column_stack([px * resolution, py * resolution])
    pvals = h_inv[pop]
    ptree = cKDTree(pcoords)
    for k_i, nb in enumerate(ptree.query_ball_point(pcoords, r=2.5)):
        if len(nb) >= 4 and pvals[k_i] > float(np.percentile(pvals[nb], 75)) + 0.6:
            h_inv[px[k_i], py[k_i]] = -np.inf
    if int(np.isfinite(h_inv).sum()) < min_ground_cells:
        return None, None

    # 2. Cloth simulation (Zhang et al., 2016 Algorithm 1: Gravity -> Springs -> Collision).
    single_move = _CSF_SINGLE_MOVE[rigidness]
    double_move = _CSF_DOUBLE_MOVE[rigidness]
    gravity_step = 0.2 * float(time_step) * float(time_step)
    damping = 0.01

    z_start = float(np.max(h_inv[np.isfinite(h_inv)])) + 0.5
    cloth = np.full((nx, ny), z_start, dtype=float)
    old_cloth = cloth.copy()
    movable = np.ones((nx, ny), dtype=bool)

    iters_used = 0
    for it in range(int(iterations)):
        iters_used = it + 1
        prev = cloth.copy()
        vel = (cloth - old_cloth) * (1.0 - damping)
        old_cloth = cloth.copy()
        cloth = np.where(movable, cloth + vel - gravity_step, cloth)

        for _ in range(rigidness):
            # 4-connected X neighbors
            diff = cloth[1:, :] - cloth[:-1, :]
            m0, m1 = movable[:-1, :], movable[1:, :]
            both = m0 & m1
            cloth[:-1, :] += np.where(
                both, diff * double_move, np.where(m0 & ~m1, diff * single_move, 0.0)
            )
            cloth[1:, :] += np.where(
                both, -diff * double_move, np.where(~m0 & m1, -diff * single_move, 0.0)
            )
            # 4-connected Y neighbors
            diff = cloth[:, 1:] - cloth[:, :-1]
            m0, m1 = movable[:, :-1], movable[:, 1:]
            both = m0 & m1
            cloth[:, :-1] += np.where(
                both, diff * double_move, np.where(m0 & ~m1, diff * single_move, 0.0)
            )
            cloth[:, 1:] += np.where(
                both, -diff * double_move, np.where(~m0 & m1, -diff * single_move, 0.0)
            )

        hit = cloth <= h_inv
        cloth = np.where(hit, h_inv, cloth)
        movable = movable & ~hit

        if it > 20 and float(np.max(np.abs(cloth - prev))) < 0.005:
            break

    # 3. Extract CSF-pinned ground anchors and filter rare sagging-border canopy pins.
    pinned = ~movable
    z_cloth = -cloth
    pi, pj = np.nonzero(pinned)
    if len(pi) < min_ground_cells:
        return None, None
    p_xy = np.column_stack([xmin + pi * resolution, ymin + pj * resolution])
    p_z = z_cloth[pinned]
    pt = cKDTree(p_xy)
    keep_pin = np.ones(len(p_z), dtype=bool)
    for k_i, nb in enumerate(pt.query_ball_point(p_xy, r=5.0)):
        if len(nb) >= 3:
            dists = np.linalg.norm(p_xy[nb] - p_xy[k_i], axis=1)
            if p_z[k_i] > float(np.min(p_z[nb] + max_slope * dists)) + height_tol:
                keep_pin[k_i] = False
    anchor_xy = p_xy[keep_pin]
    anchor_z = p_z[keep_pin]
    if len(anchor_z) < min_ground_cells:
        return None, None

    anchor_mask = np.zeros((nx, ny), dtype=bool)
    anchor_mask[pi[keep_pin], pj[keep_pin]] = True

    # 4. Zero-gravity harmonic spring fill bridges unpinned blind holes/borders without sag.
    xs = xmin + np.arange(nx, dtype=float) * resolution
    ys = ymin + np.arange(ny, dtype=float) * resolution
    vx, vy = np.meshgrid(xs, ys, indexing="ij")
    vxy = np.column_stack([vx.ravel(), vy.ravel()])
    atree = cKDTree(anchor_xy)
    dists, nn = atree.query(vxy, k=1)
    z_grid = np.where(anchor_mask, z_cloth, anchor_z[nn].reshape(nx, ny))
    for _ in range(40):
        pad = np.pad(z_grid, 1, mode="edge")
        avg = 0.25 * (pad[:-2, 1:-1] + pad[2:, 1:-1] + pad[1:-1, :-2] + pad[1:-1, 2:])
        z_grid = np.where(anchor_mask, z_grid, avg)
    if nx >= 3 and ny >= 3:
        pad = np.pad(z_grid, 1, mode="edge")
        nbr = (
            pad[:-2, :-2]
            + pad[:-2, 1:-1]
            + pad[:-2, 2:]
            + pad[1:-1, :-2]
            + pad[1:-1, 2:]
            + pad[2:, :-2]
            + pad[2:, 1:-1]
            + pad[2:, 2:]
        ) / 8.0
        z_grid = 0.65 * z_grid + 0.35 * nbr

    vertex_supported = (dists <= support_radius).reshape(nx, ny)
    quad_supported = (
        vertex_supported[:-1, :-1]
        & vertex_supported[1:, :-1]
        & vertex_supported[:-1, 1:]
        & vertex_supported[1:, 1:]
    )
    if not np.any(quad_supported):
        return None, None

    # 5. Classify ground points by vertical distance to the converged CSF surface.
    fx = np.clip((p[:, 0] - xmin) / resolution, 0.0, nx - 1.00001)
    fy = np.clip((p[:, 1] - ymin) / resolution, 0.0, ny - 1.00001)
    i0 = fx.astype(int)
    j0 = fy.astype(int)
    tx_f = fx - i0
    ty_f = fy - j0
    z_at_p = (
        (1.0 - tx_f) * (1.0 - ty_f) * z_grid[i0, j0]
        + tx_f * (1.0 - ty_f) * z_grid[i0 + 1, j0]
        + (1.0 - tx_f) * ty_f * z_grid[i0, j0 + 1]
        + tx_f * ty_f * z_grid[i0 + 1, j0 + 1]
    )
    roi_ground = quad_supported[i0, j0] & (np.abs(p[:, 2] - z_at_p) <= class_threshold)
    ground_mask = np.zeros(len(pts), dtype=bool)
    ground_mask[roi_mask] = roi_ground

    sup_z = z_grid[vertex_supported]
    dem = {
        "xmin": xmin,
        "xmax": float(xs[-1]),
        "ymin": ymin,
        "ymax": float(ys[-1]),
        "resolution": float(resolution),
        "support_radius": float(support_radius),
        "xs": xs,
        "ys": ys,
        "z_grid": z_grid,
        "vertex_supported": vertex_supported,
        "quad_supported": quad_supported,
        "ground_xy": anchor_xy,
        "ground_z": anchor_z,
        "stats": {
            "method": "csf",
            "rigidness": int(rigidness),
            "resolution_m": float(resolution),
            "csf_iterations": int(iters_used),
            "raw_cells": raw_cells,
            "ground_cells": int(len(anchor_z)),
            "classified_ground_points": int(roi_ground.sum()),
            "roi_points": int(len(p)),
            "supported_quads": int(quad_supported.sum()),
            "z_min_m": float(sup_z.min()),
            "z_median_m": float(np.median(sup_z)),
            "z_max_m": float(sup_z.max()),
        },
    }
    return dem, ground_mask


def fit_terrain_dem(
    local_map,
    bounds=None,
    resolution=0.75,
    max_slope=0.30,
    height_tol=0.35,
    support_radius=6.0,
    min_ground_cells=10,
    rigidness=2,
    class_threshold=0.45,
):
    """Fit a forest ground DEM via pure-NumPy CSF ground segmentation."""
    dem, _ = csf_ground_filter(
        local_map,
        bounds=bounds,
        resolution=resolution,
        rigidness=rigidness,
        class_threshold=class_threshold,
        max_slope=max_slope,
        height_tol=height_tol,
        support_radius=support_radius,
        min_ground_cells=min_ground_cells,
    )
    return dem


def query_terrain_height(dem, xy):
    """Query local terrain height at (x, y); return None if unsupported."""
    if dem is None:
        return None
    x, y = float(xy[0]), float(xy[1])
    res = dem["resolution"]
    xs, ys, z_grid = dem["xs"], dem["ys"], dem["z_grid"]
    fx = (x - dem["xmin"]) / res
    fy = (y - dem["ymin"]) / res
    ix = int(np.floor(fx))
    iy = int(np.floor(fy))
    if 0 <= ix < len(xs) - 1 and 0 <= iy < len(ys) - 1:
        if dem["quad_supported"][ix, iy]:
            tx = fx - ix
            ty = fy - iy
            z00 = z_grid[ix, iy]
            z10 = z_grid[ix + 1, iy]
            z01 = z_grid[ix, iy + 1]
            z11 = z_grid[ix + 1, iy + 1]
            return float(
                (1 - tx) * (1 - ty) * z00
                + tx * (1 - ty) * z10
                + (1 - tx) * ty * z01
                + tx * ty * z11
            )
    gtree = dem.get("_tree")
    if gtree is None:
        gtree = cKDTree(dem["ground_xy"])
        dem["_tree"] = gtree
    k = min(8, len(dem["ground_z"]))
    dists, idx = gtree.query([x, y], k=k)
    dists = np.atleast_1d(dists)
    idx = np.atleast_1d(idx)
    if float(dists[0]) > dem["support_radius"]:
        return None
    weights = 1.0 / np.maximum(dists, 0.25) ** 2
    return float(np.sum(weights * dem["ground_z"][idx]) / np.sum(weights))


def ground_geometry(
    geometry,
    local_map=None,
    dem=None,
    max_extension=2.2,
    embed_depth=0.15,
    bridge_gap=1.0,
):
    """Extend ungrounded trunk bases down to local CSF terrain as distinct colliders.

    Observed trunk colliders stay intact (kind='trunk'); inferred lower bases
    are appended as kind='trunk_ground' so physical tree contacts work in the
    LiDAR blind zone while Gazebo visuals clearly separate observed vs inferred.
    """
    result = copy.deepcopy(geometry)
    colliders = result.get("colliders", [])
    if not colliders:
        return result
    # Idempotent: skip if already grounded (either offline or via trunk_ground).
    if any(c.get("kind") == "trunk_ground" for c in colliders):
        return result
    if result.get("counts", {}).get("grounded_trees", 0) > 0:
        return result

    if dem is None:
        if local_map is None:
            return result
        dem = fit_terrain_dem(local_map, bounds=terrain_roi(local_map, colliders))
    if dem is None:
        return result

    trunks = [c for c in colliders if c.get("kind") == "trunk"]
    extensions = []
    grounded_tree_ids = set()
    bridged_count = 0

    for c in trunks:
        if c.get("ground_extension_m", 0.0) > 0.0:
            grounded_tree_ids.add(c.get("tree_id"))
            continue
        a = np.asarray(c["a"], dtype=float)
        b = np.asarray(c["b"], dtype=float)
        low, high = (a, b) if a[2] <= b[2] else (b, a)
        vec = high - low
        length = float(np.linalg.norm(vec))
        if length <= 1e-6:
            continue
        axis = vec / length
        if axis[2] < 0.5:
            continue

        # 1. If another trunk segment sits directly underneath, bridge cleanly to it.
        under_target = None
        best_gap = bridge_gap + 1e-9
        for other in trunks:
            if other is c:
                continue
            oa = np.asarray(other["a"], dtype=float)
            ob = np.asarray(other["b"], dtype=float)
            o_high = ob if ob[2] >= oa[2] else oa
            vgap = float(low[2] - o_high[2])
            if 0.02 < vgap <= best_gap:
                hdist = float(np.linalg.norm(low[:2] - o_high[:2]))
                if hdist <= float(c["radius"]) + float(other["radius"]) + 0.15:
                    best_gap = vgap
                    under_target = o_high
        if under_target is not None:
            c["ground_status"] = "bridged_segment"
            c["ground_extension_m"] = float(best_gap)
            grounded_tree_ids.add(c.get("tree_id"))
            bridged_count += 1
            extensions.append(
                {
                    "kind": "trunk_ground",
                    "tree_id": int(c.get("tree_id", 0)),
                    "a": under_target.tolist(),
                    "b": low.tolist(),
                    "radius": float(c["radius"]),
                    "coverage": float(c.get("coverage", 0.0)),
                    "observations": int(c.get("observations", 0)),
                    "fit_median_error_m": float(c.get("fit_median_error_m", 0.0)),
                    "ground_extension_m": float(best_gap),
                    "ground_status": "bridged_segment",
                    "inferred_ground": True,
                }
            )
            continue

        # 2. Otherwise anchor down to the CSF local terrain surface if within limit.
        ground_z = query_terrain_height(dem, low[:2])
        if ground_z is None:
            c["ground_status"] = "unobserved"
            continue
        dz = float(low[2] - ground_z)
        if dz <= 0.05:
            c["ground_status"] = "observed_to_ground"
            grounded_tree_ids.add(c.get("tree_id"))
            continue
        if dz > max_extension:
            c["ground_status"] = "extension_limit"
            continue

        target_z = ground_z - float(embed_depth)
        t_ext = (low[2] - target_z) / axis[2]
        ground_pt = low - t_ext * axis
        c["ground_status"] = "anchored"
        c["ground_extension_m"] = float(dz)
        c["ground_z_m"] = float(ground_z)
        grounded_tree_ids.add(c.get("tree_id"))
        extensions.append(
            {
                "kind": "trunk_ground",
                "tree_id": int(c.get("tree_id", 0)),
                "a": ground_pt.tolist(),
                "b": low.tolist(),
                "radius": float(c["radius"]),
                "coverage": float(c.get("coverage", 0.0)),
                "observations": int(c.get("observations", 0)),
                "fit_median_error_m": float(c.get("fit_median_error_m", 0.0)),
                "ground_extension_m": float(dz),
                "ground_z_m": float(ground_z),
                "ground_status": "inferred_extension",
                "inferred_ground": True,
            }
        )

    colliders.extend(extensions)
    all_tree_ids = {c.get("tree_id") for c in trunks}
    counts = dict(result.get("counts", {}))
    counts["trunk_ground"] = len(extensions)
    counts["grounded_trees"] = len(grounded_tree_ids)
    counts["observed_only_trees"] = max(0, len(all_tree_ids) - len(grounded_tree_ids))
    result["counts"] = counts
    params = dict(result.get("parameters", {}))
    params["ground_method"] = "csf"
    params["ground_max_extension_m"] = float(max_extension)
    params["ground_embed_depth_m"] = float(embed_depth)
    result["parameters"] = params
    stats = dict(result.get("extraction_statistics", {}))
    stats["terrain_dem"] = dem["stats"]
    stats["ground_extensions"] = len(extensions)
    stats["bridged_segments"] = bridged_count
    result["extraction_statistics"] = stats
    limits = list(result.get("limits", []))
    note = (
        "trunk_ground colliders extend observed trunk axes downward to the "
        "CSF-segmented forest terrain (up to %.1f m) to represent the LiDAR blind zone."
        % max_extension
    )
    if note not in limits:
        limits.append(note)
    result["limits"] = limits
    return result


def write_terrain_stl(dem, path):
    """Export the supported CSF DEM quads as a compact binary STL mesh."""
    path = Path(path)
    xs, ys, z_grid = dem["xs"], dem["ys"], dem["z_grid"]
    supported = dem["quad_supported"]
    ii, jj = np.nonzero(supported)
    n_quads = len(ii)
    if n_quads == 0:
        raise ValueError("Terrain DEM has no supported quads to export")

    p00 = np.column_stack([xs[ii], ys[jj], z_grid[ii, jj]])
    p10 = np.column_stack([xs[ii + 1], ys[jj], z_grid[ii + 1, jj]])
    p11 = np.column_stack([xs[ii + 1], ys[jj + 1], z_grid[ii + 1, jj + 1]])
    p01 = np.column_stack([xs[ii], ys[jj + 1], z_grid[ii, jj + 1]])

    v0 = np.vstack([p00, p00])
    v1 = np.vstack([p10, p11])
    v2 = np.vstack([p11, p01])
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(norms, 1e-12))

    n_tris = len(v0)
    stl_dtype = np.dtype(
        [
            ("normal", "<f4", (3,)),
            ("v0", "<f4", (3,)),
            ("v1", "<f4", (3,)),
            ("v2", "<f4", (3,)),
            ("attr", "<u2"),
        ]
    )
    records = np.zeros(n_tris, dtype=stl_dtype)
    records["normal"] = normals.astype("<f4")
    records["v0"] = v0.astype("<f4")
    records["v1"] = v1.astype("<f4")
    records["v2"] = v2.astype("<f4")

    header = b"Mspace CSF forest terrain visual mesh".ljust(80, b"\x00")[:80]
    with open(path, "wb") as handle:
        handle.write(header)
        handle.write(struct.pack("<I", n_tris))
        handle.write(records.tobytes())
    return n_tris


def terrain_visual_model(stl_path, offset=(0, 0, 0), name="forest_terrain_visual"):
    """Build a visual-only Gazebo SDF model (no collision) for the terrain mesh."""
    stl_path = Path(stl_path).resolve()
    model = ET.Element("model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, offset)) + " 0 0 0"
    link = ET.SubElement(model, "link", name="terrain_visual")
    visual = ET.SubElement(link, "visual", name="visual")
    ET.SubElement(visual, "cast_shadows").text = "false"
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = "file://" + str(stl_path)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.24 0.29 0.20 1"
    ET.SubElement(material, "diffuse").text = "0.34 0.40 0.27 1"
    ET.SubElement(material, "specular").text = "0.04 0.04 0.04 1"
    return model


def clear_takeoff_pads(local_map, centers, radius=0.55, max_z=0.35):
    """Clear low ground/turf points directly under Gazebo z=0 spawn pads.

    Real forest PCDs have undulating ground and grass that can sit 5-25 cm above
    Gazebo's flat z=0 spawn plane, burying stationary LiDARs inside the 0.5 m
    blind zone. Clearing only low points (z <= max_z) within a compact pad
    radius preserves all trunks, shrubs, branches, and canopy above max_z.
    """
    pts = np.asarray(local_map, dtype=float).reshape(-1, 3)
    radius = float(radius)
    max_z = float(max_z)
    keep = np.ones(len(pts), dtype=bool)
    pads = []
    low = pts[:, 2] <= max_z
    above = (pts[:, 2] > max_z) & (pts[:, 2] <= 1.5)
    for center in centers or ():
        cx, cy = float(center[0]), float(center[1])
        rxy2 = (pts[:, 0] - cx) ** 2 + (pts[:, 1] - cy) ** 2
        pad_mask = low & (rxy2 <= radius ** 2)
        removed = int(pad_mask.sum())
        keep &= ~pad_mask
        overhead_mask = above & (rxy2 <= 0.40 ** 2)
        overhead_count = int(overhead_mask.sum())
        overhead_min_rxy = (
            float(np.sqrt(rxy2[overhead_mask].min())) if overhead_count else None
        )
        pads.append(
            {
                "center": [cx, cy],
                "removed_points": removed,
                "overhead_points_above_pad": overhead_count,
                "overhead_min_rxy_m": overhead_min_rxy,
            }
        )
    cleared = np.ascontiguousarray(pts[keep])
    stats = {
        "radius_m": radius,
        "max_z_m": max_z,
        "total_removed_points": int((~keep).sum()),
        "pads": pads,
    }
    return cleared, stats


def prepare_visual_cloud(local_map, bounds=None, max_height=12.0, max_points=650000):
    """Select dense display points in the flight ROI without high-canopy clutter."""
    pts = np.asarray(local_map, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if not len(pts):
        return np.empty((0, 3), dtype="<f4")
    selected = pts
    if bounds is not None:
        xmin, xmax, ymin, ymax = map(float, bounds)
        in_roi = (
            (pts[:, 0] >= xmin)
            & (pts[:, 0] <= xmax)
            & (pts[:, 1] >= ymin)
            & (pts[:, 1] <= ymax)
        )
        if int(in_roi.sum()) >= 1000:
            selected = pts[in_roi]
    if max_height is not None:
        under = selected[:, 2] <= float(max_height)
        if int(under.sum()) >= 1000:
            selected = selected[under]
    step = max(1, int(np.ceil(len(selected) / int(max_points))))
    return np.ascontiguousarray(selected[::step], dtype="<f4")


def height_ramp_rgb(z, z_min=None, z_max=None):
    """Map elevation z to a clean CloudCompare-like Blue->Green height ramp.

    In CloudCompare's Default ramp over a tall forest cloud (up to ~40 m), the
    under-canopy and main canopy (0..12 m) occupy only the calm Blue->Green
    portion without distracting yellow/red glare.
    """
    z = np.asarray(z, dtype=float).ravel()
    if not len(z):
        return np.empty((0, 3), dtype=np.uint8)
    lo = float(np.percentile(z, 2)) if z_min is None else float(z_min)
    hi = float(np.percentile(z, 98)) if z_max is None else float(z_max)
    if not np.isfinite(lo) or not np.isfinite(hi) or hi - lo < 0.5:
        lo = float(np.nanmin(z))
        hi = max(lo + 1.0, float(np.nanmax(z)))
    t = np.clip((z - lo) / (hi - lo), 0.0, 1.0)
    stops = np.array([0.0, 0.45, 1.0], dtype=float)
    r = np.interp(t, stops, [30.0, 15.0, 25.0])
    g = np.interp(t, stops, [80.0, 165.0, 225.0])
    b = np.interp(t, stops, [235.0, 130.0, 35.0])
    return np.column_stack([r, g, b]).astype(np.uint8)
