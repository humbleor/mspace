"""generateWps grid order, matching EGO generateGridWaypoints."""

import copy
import json
from pathlib import Path
import numpy as np

EPS = 1e-4

AXIS_KEY_PAIRS = (("x", "box_x"), ("y", "box_y"), ("z", "box_z"))


def normalize_grid(config, extra_keys=()):
    """Normalize a grid dict accepting either box_x/box_y/box_z or legacy x/y/z."""
    if not isinstance(config, dict):
        raise ValueError("grid must be an object with box_x/box_y/box_z ranges")
    allowed = {"x", "y", "z", "box_x", "box_y", "box_z", "grid_direction", "waypointDistriFlag"} | set(extra_keys)
    unknown = set(config) - allowed
    if unknown:
        raise ValueError("unexpected grid keys: " + ", ".join(sorted(unknown)))
    normalized = {}
    for axis, box_key in AXIS_KEY_PAIRS:
        has_short = axis in config
        has_box = box_key in config
        if has_short == has_box:
            raise ValueError(f"grid requires exactly one of {box_key} or {axis}")
        normalized[axis] = copy.deepcopy(config[box_key if has_box else axis])
    normalized["waypointDistriFlag"] = config.get("waypointDistriFlag", 0)
    normalized["grid_direction"] = config.get("grid_direction", 0)
    for key in extra_keys:
        if key in config:
            normalized[key] = copy.deepcopy(config[key])
    return normalized


def generate_wps(config):
    config = normalize_grid(config, extra_keys=("frame",))
    if config.get("waypointDistriFlag", 0) != 0:
        raise ValueError("Grid min/max/step requires waypointDistriFlag=0")
    direction = config.get("grid_direction", 0)
    if direction not in (0, 1):
        raise ValueError("grid_direction must be 0 or 1")
    limits = {}
    for key in ("x", "y", "z"):
        spec = config[key]
        lo, hi, step = (float(spec[k]) for k in ("min", "max", "step"))
        if not np.isfinite([lo, hi, step]).all() or hi < lo or step <= 0:
            raise ValueError(key + ": finite min<=max and step>0 required")
        limits[key] = (lo, hi, step)
    # EGO always starts each layer's sweep at its minimum. Only the
    # progression direction changes between layers; reverse rows start at max.
    sweep, progress = ("x", "y") if direction == 0 else ("y", "x")

    def values(lo, hi, step, reverse=False):
        v = hi if reverse else lo
        while v >= lo - EPS if reverse else v <= hi + EPS:
            yield v
            if hi <= lo + EPS:
                break
            v += -step if reverse else step

    result = []

    def emit(p):
        if len(result) >= 2000:
            raise ValueError("Route exceeds 2000 goals")
        result.append([p["x"], p["y"], p["z"]])

    for layer, z in enumerate(values(*limits["z"])):
        lo, hi, step = limits[progress]
        backwards = layer % 2 == 1
        row = hi if backwards else lo
        while row >= lo - EPS if backwards else row <= hi + EPS:
            for v in values(*limits[sweep]):
                p = {"z": z, progress: row, sweep: v}
                emit(p)
            if hi <= lo + EPS:
                break
            next_row = row - step if backwards else row + step
            if next_row >= lo - EPS if backwards else next_row <= hi + EPS:
                for v in values(*limits[sweep], reverse=True):
                    p = {"z": z, progress: next_row, sweep: v}
                    emit(p)
            row += -2 * step if backwards else 2 * step
            if len(result) > 2000:
                raise ValueError("Route exceeds 2000 goals")
        if len(result) > 2000:
            raise ValueError("Route exceeds 2000 goals")
    return np.asarray(result, dtype=float).reshape(-1, 3)


def load_wps(path):
    config = normalize_grid(json.loads(Path(path).read_text()))
    return config, generate_wps(config)


def scan_section_reached(begin, end, position, final=True, ceiling=4.0, first=False, inset=0.0):
    """Cross the finite end section in the planning frame (same geometry as EGO)."""
    begin, end, position = map(np.asarray, (begin, end, position))
    delta = (end - begin)[:2]
    offset = (position - end)[:2]
    length = np.linalg.norm(delta)
    dz = position[2] - end[2]
    if dz < -0.35 + inset or position[2] > ceiling:
        return False
    if (final or abs(end[2] - begin[2]) >= 1e-4) and dz > 0.35 - inset:
        return False
    if length < 1e-4 or (first and length < 0.2):
        return np.linalg.norm(offset) <= 2.0 - inset
    direction = delta / length
    along = np.dot(offset, direction)
    return (inset - min(0.15, 0.1 * length) <= along <= 1.0 - inset and
            np.linalg.norm(offset - along * direction) <= 2.0 - inset)


def ordered_scan_sections(rows, goals, trigger_stamp, ceiling=4.0):
    crossings = []
    i = 1
    for row in rows:
        if i >= len(goals):
            break
        if row[0] >= trigger_stamp and scan_section_reached(
                goals[i-1], goals[i], row[1:4], final=i == len(goals)-1, ceiling=ceiling, first=i == 1):
            crossings.append({"leg": i, "stamp": float(row[0]), "position": row[1:4].tolist()})
            i += 1
    return {"complete": i == len(goals), "crossings": crossings, "total": len(goals)-1}


def continuous_waypoint_reached(begin, end, position, final=False, ceiling=4.0, first=False):
    """Verify smooth continuous-mode passage past a waypoint without stopping."""
    begin, end, position = map(np.asarray, (begin, end, position))
    if final:
        return bool(np.linalg.norm(position - end) < 0.5)
    dz = position[2] - end[2]
    if dz < -0.35 or position[2] > ceiling:
        return False
    delta = (end - begin)[:2]
    length = np.linalg.norm(delta)
    if first or abs(end[2] - begin[2]) >= 1e-4 or length < 0.2:
        return bool(dz <= 0.35 and np.linalg.norm((position - end)[:2]) <= 0.5)
    if scan_section_reached(begin, end, position, final=False, ceiling=ceiling):
        return True
    radius = min(2.5, 0.4 * length)
    return bool(np.linalg.norm((position - end)[:2]) <= radius)


def ordered_continuous_waypoints(rows, goals, trigger_stamp, ceiling=4.0):
    crossings = []
    i = 1
    for row in rows:
        if i >= len(goals):
            break
        if row[0] >= trigger_stamp and continuous_waypoint_reached(
                goals[i - 1], goals[i], row[1:4],
                final=i == len(goals) - 1, ceiling=ceiling, first=i == 1):
            crossings.append({"waypoint": i, "stamp": float(row[0]), "position": row[1:4].tolist()})
            i += 1
    return {"complete": i == len(goals), "crossings": crossings, "total": len(goals) - 1}
