"""Read and validate Fast-LIO2 TrunkWorker snapshots for scene preparation and simulation."""

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

REQUIRED = (
    "id",
    "x",
    "y",
    "z_base",
    "height",
    "radius",
    "axis_x",
    "axis_y",
    "axis_z",
    "coverage",
    "observations",
)


def _number(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("Invalid online trunk field %s: %r" % (key, row)) from exc


def parse_trunks_text(text):
    """Parse a TrunkWorker CSV snapshot; return (frame_id, stamp, trees)."""
    frame = None
    stamp = None
    header = None
    rows = []
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            if line.startswith("# frame_id="):
                frame = line.split("=", 1)[1].strip()
            elif line.startswith("# stamp="):
                stamp = float(line.split("=", 1)[1])
            continue
        cells = [cell.strip() for cell in line.split(",")]
        if header is None:
            header = cells
            missing = [key for key in REQUIRED if key not in header]
            if missing:
                raise ValueError("Online trunk CSV missing columns: " + str(missing))
            continue
        if len(cells) != len(header):
            raise ValueError("Online trunk CSV row width mismatch: " + line)
        rows.append(dict(zip(header, cells)))
    if header is None:
        raise ValueError("Online trunk CSV is empty")
    trees = []
    ids = set()
    for row in rows:
        values = {key: _number(row, key) for key in REQUIRED if key != "id"}
        values["id"] = int(row["id"])
        if values["id"] in ids:
            raise ValueError(f"Duplicate Fast-LIO2 trunk ID: {values['id']}")
        ids.add(values["id"])
        axis = np.array(
            [values["axis_x"], values["axis_y"], values["axis_z"]], dtype=float
        )
        norm = float(np.linalg.norm(axis))
        if not np.isfinite([*values.values()]).all() or norm < 1e-6:
            raise ValueError("Non-finite or zero-axis online trunk row: " + str(row))
        if values["radius"] <= 0 or values["height"] <= 0:
            raise ValueError("Non-positive radius/height in online trunk row: " + str(row))
        if values["observations"] < 1:
            raise ValueError("Online trunk row has no observations: " + str(row))
        axis /= norm
        a = np.array([values["x"], values["y"], values["z_base"]], dtype=float)
        trees.append(
            {
                "id": values["id"],
                "a": a,
                "b": a + values["height"] * axis,
                "radius": values["radius"],
                "axis": axis,
                "coverage": values["coverage"],
                "observations": values["observations"],
            }
        )
    return frame, stamp, trees


def parse_trunks(path):
    return parse_trunks_text(Path(path).read_text())


def validate_trunk_frame(frame_id, transform_from_source, assume_local_frame):
    if not frame_id:
        raise ValueError("Online trunk CSV is missing the '# frame_id=' header")
    if frame_id == "world" and not transform_from_source and not assume_local_frame:
        raise ValueError(
            "For frame_id=world specify --trunk-from-source or --trunk-assume-local-frame "
            "(standalone converter: --transform-from-source or --assume-local-frame)"
        )


def filter_trunks(trees, min_observations):
    if min_observations < 1:
        raise ValueError("min_observations must be at least 1")
    return [tree for tree in trees if tree["observations"] >= min_observations]


@dataclass
class TrunkSnapshot:
    path: Path
    frame_id: str
    stamp: Optional[float]
    transform_from_source: bool
    min_observations: int
    source_tracks: int
    trees: list


def load_trunk_snapshot(
    path, min_observations=2, *, transform_from_source=True, assume_local_frame=False
):
    """Validate before creating a scene or building a collision model."""
    path = Path(path).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Missing Fast-LIO2 trunk snapshot: {path}")
    if transform_from_source and assume_local_frame:
        raise ValueError("Choose either source or scene-local trunk coordinates")
    frame_id, stamp, trees = parse_trunks(path)
    validate_trunk_frame(frame_id, transform_from_source, assume_local_frame)
    accepted = filter_trunks(trees, min_observations)
    if not trees:
        raise ValueError(f"Fast-LIO2 trunk CSV contains no tracks: {path}")
    if not accepted:
        raise ValueError(
            f"No trunks with observations >= {min_observations} in {path} "
            f"(maximum {max(t['observations'] for t in trees):g}). "
            "Check the replay or explicitly lower --trunk-min-observations."
        )
    return TrunkSnapshot(
        path, frame_id, stamp, transform_from_source, min_observations, len(trees), accepted
    )


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--trunk-min-observations", type=int, default=2)
    args = parser.parse_args()
    try:
        snapshot = load_trunk_snapshot(args.csv, args.trunk_min_observations)
    except (OSError, ValueError) as exc:
        parser.error(f"{exc} Check replay/mapping.log.")
    print(f"Fast-LIO2 tracks accepted: {len(snapshot.trees)}/{snapshot.source_tracks}")
