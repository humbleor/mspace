import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from forest_geometry import geometry_model
from forest_terrain import (
    clear_takeoff_pads,
    csf_ground_filter,
    fit_terrain_dem,
    ground_geometry,
    height_ramp_rgb,
    prepare_visual_cloud,
    query_terrain_height,
    terrain_roi,
    terrain_visual_model,
    write_terrain_stl,
)
from runtime_model import _write_collision_only_ground_model


class ForestTerrainTests(unittest.TestCase):
    def _sloping_forest_pcd(self):
        # 20x20 m sloping terrain z = 0.08 * x + 0.04 * y with a 3x3 m canopy-only
        # blind hole around (8, 8) where only canopy points at z=4.5..6.0 exist.
        gx, gy = np.meshgrid(np.arange(-2, 18, 0.4), np.arange(-2, 18, 0.4))
        x = gx.ravel()
        y = gy.ravel()
        z = 0.08 * x + 0.04 * y
        hole = (np.abs(x - 8.0) < 1.5) & (np.abs(y - 8.0) < 1.5)
        ground = np.column_stack([x[~hole], y[~hole], z[~hole]])
        rng = np.random.default_rng(7)
        canopy = np.column_stack(
            [
                rng.uniform(6.5, 9.5, 400),
                rng.uniform(6.5, 9.5, 400),
                rng.uniform(4.2, 6.0, 400),
            ]
        )
        return np.vstack([ground, canopy])

    def test_fit_terrain_dem_rejects_canopy_blind_hole(self):
        pts = self._sloping_forest_pcd()
        dem, ground_mask = csf_ground_filter(pts, bounds=(-2, 18, -2, 18), resolution=0.75)
        self.assertIsNotNone(dem)
        self.assertEqual(dem["stats"]["method"], "csf")
        # Ground points must be classified while canopy points (z >= 4.2 m) are rejected.
        self.assertGreater(int(ground_mask.sum()), 1000)
        self.assertTrue(np.all(pts[ground_mask, 2] < 2.5))
        # Inside the canopy-only hole at (8, 8), true slope height is 0.08*8 + 0.04*8 = 0.96 m.
        est_hole = query_terrain_height(dem, (8.0, 8.0))
        self.assertIsNotNone(est_hole)
        self.assertAlmostEqual(est_hole, 0.96, delta=0.18)
        # Away from the hole at (2, 2), true height is 0.24 m.
        est_open = query_terrain_height(dem, (2.0, 2.0))
        self.assertAlmostEqual(est_open, 0.24, delta=0.12)
        # Canopy points at z>=4.2 m must never spike the terrain grid.
        self.assertLess(dem["stats"]["z_max_m"], 2.5)

    def test_ground_geometry_extends_trunks_bridges_upper_and_limits_canopy(self):
        pts = self._sloping_forest_pcd()
        dem = fit_terrain_dem(pts, bounds=(-2, 18, -2, 18), resolution=1.0)
        geom = {
            "schema_version": 3,
            "frame": "world",
            "counts": {
                "trunk": 4,
                "stem": 0,
                "branch": 0,
                "trees": 4,
                "grounded_trees": 0,
                "observed_only_trees": 4,
            },
            "colliders": [
                # Tree 1: floating 1.2 m above local ground (~0.48 m at (4,4)) -> anchored.
                {
                    "kind": "trunk",
                    "tree_id": 1,
                    "a": [4.0, 4.0, 1.68],
                    "b": [4.0, 4.0, 4.20],
                    "radius": 0.16,
                    "ground_extension_m": 0.0,
                },
                # Tree 2: lower trunk segment -> anchored.
                {
                    "kind": "trunk",
                    "tree_id": 2,
                    "a": [10.0, 4.0, 2.00],
                    "b": [10.0, 4.0, 3.60],
                    "radius": 0.15,
                    "ground_extension_m": 0.0,
                },
                # Tree 3: upper continuation right above Tree 2 (0.4 m gap) -> bridged.
                {
                    "kind": "trunk",
                    "tree_id": 3,
                    "a": [10.02, 4.01, 4.00],
                    "b": [10.02, 4.01, 6.00],
                    "radius": 0.14,
                    "ground_extension_m": 0.0,
                },
                # Tree 4: isolated canopy fragment at z=5.0..6.5 -> NOT extended.
                {
                    "kind": "trunk",
                    "tree_id": 4,
                    "a": [2.0, 12.0, 5.00],
                    "b": [2.0, 12.0, 6.50],
                    "radius": 0.12,
                    "ground_extension_m": 0.0,
                },
            ],
        }
        grounded = ground_geometry(geom, dem=dem, max_extension=2.2, embed_depth=0.15)
        self.assertEqual(grounded["counts"]["trunk"], 4)
        self.assertEqual(grounded["counts"]["trunk_ground"], 3)
        self.assertEqual(grounded["counts"]["grounded_trees"], 3)
        self.assertEqual(grounded["counts"]["observed_only_trees"], 1)

        exts = [c for c in grounded["colliders"] if c["kind"] == "trunk_ground"]
        self.assertEqual(len(exts), 3)
        ext_by_tree = {c["tree_id"]: c for c in exts}
        # Tree 1 extension reaches slightly below local terrain (~0.48 - 0.15 = 0.33 m).
        self.assertAlmostEqual(ext_by_tree[1]["a"][2], 0.48 - 0.15, delta=0.15)
        self.assertAlmostEqual(ext_by_tree[1]["b"][2], 1.68, places=6)
        # Tree 3 bridged cleanly down to Tree 2's top (z=3.60).
        self.assertEqual(ext_by_tree[3]["ground_status"], "bridged_segment")
        self.assertAlmostEqual(ext_by_tree[3]["a"][2], 3.60, places=6)
        self.assertAlmostEqual(ext_by_tree[3]["b"][2], 4.00, places=6)
        # Tree 4 not extended.
        self.assertNotIn(4, ext_by_tree)

        # Idempotent: grounding a second time must not duplicate extensions.
        again = ground_geometry(grounded, dem=dem)
        self.assertEqual(len(again["colliders"]), len(grounded["colliders"]))

        # Gazebo SDF distinguishes observed trunks vs inferred ground extensions visually
        # while keeping 1 visual and 1 collision per collider inside forest_collision_geometry.
        model = geometry_model(grounded)
        self.assertEqual(len(model.findall(".//visual")), len(grounded["colliders"]))
        self.assertEqual(len(model.findall(".//collision")), len(grounded["colliders"]))
        observed_colors = set()
        ground_colors = set()
        for link in model.findall("link"):
            diffuse = link.findtext("visual/material/diffuse")
            if link.get("name").startswith("trunk_ground_"):
                ground_colors.add(diffuse)
            else:
                observed_colors.add(diffuse)
        self.assertEqual(len(observed_colors), 1)
        self.assertEqual(len(ground_colors), 1)
        self.assertNotEqual(observed_colors, ground_colors)

    def test_write_terrain_stl_and_visual_only_sdf(self):
        pts = self._sloping_forest_pcd()
        roi = terrain_roi(pts, goals=[[0, 0, 1.2], [12, 12, 2.0]], margin=2.0)
        dem = fit_terrain_dem(pts, bounds=roi, resolution=1.0)
        with tempfile.TemporaryDirectory() as tmp:
            stl = Path(tmp) / "forest_terrain.stl"
            n_tris = write_terrain_stl(dem, stl)
            self.assertGreater(n_tris, 50)
            data = stl.read_bytes()
            self.assertEqual(len(data), 84 + 50 * n_tris)
            declared = struct.unpack_from("<I", data, 80)[0]
            self.assertEqual(declared, n_tris)
            # Every triangle normal must point upward (+Z).
            first_normal = struct.unpack_from("<fff", data, 84)
            self.assertGreater(first_normal[2], 0.8)

            model = terrain_visual_model(stl, offset=(0.0, 0.0, 0.05))
            self.assertEqual(model.get("name"), "forest_terrain_visual")
            self.assertEqual(model.findtext("static"), "true")
            self.assertEqual(model.findall(".//collision"), [])
            self.assertEqual(len(model.findall(".//visual")), 1)
            self.assertEqual(
                model.findtext("link/visual/geometry/mesh/uri"),
                "file://" + str(stl.resolve()),
            )

    def test_collision_only_ground_plane_has_no_visual(self):
        with tempfile.TemporaryDirectory() as tmp:
            model_dir = _write_collision_only_ground_model(Path(tmp) / "models")
            self.assertTrue((model_dir / "model.config").is_file())
            sdf = ET.parse(model_dir / "model.sdf").getroot()
            self.assertEqual(len(sdf.findall(".//collision")), 1)
            self.assertEqual(sdf.findall(".//visual"), [])

    def test_clear_takeoff_pads_removes_only_low_turf_and_reports_overhead(self):
        pts = np.array(
            [
                [0.0, 3.0, 0.10],   # low turf inside pad -> removed
                [0.4, 3.0, 0.34],   # low turf inside pad -> removed
                [0.0, 3.0, 0.80],   # overhead shrub/branch -> preserved + warned
                [1.0, 3.0, 0.10],   # outside pad radius -> preserved
                [0.0, 0.0, 0.05],   # inside pad 1 -> removed
            ],
            dtype=float,
        )
        cleared, stats = clear_takeoff_pads(pts, centers=[[0.0, 0.0], [0.0, 3.0]], radius=0.55, max_z=0.35)
        self.assertEqual(stats["total_removed_points"], 3)
        self.assertEqual(len(cleared), 2)
        self.assertEqual(stats["pads"][0]["removed_points"], 1)
        self.assertEqual(stats["pads"][0]["overhead_points_above_pad"], 0)
        self.assertEqual(stats["pads"][1]["removed_points"], 2)
        self.assertEqual(stats["pads"][1]["overhead_points_above_pad"], 1)
        self.assertAlmostEqual(stats["pads"][1]["overhead_min_rxy_m"], 0.0, places=6)

    def test_prepare_visual_cloud_and_height_ramp_rgb(self):
        rng = np.random.default_rng(11)
        roi_pts = np.column_stack(
            [rng.uniform(0, 10, 1500), rng.uniform(0, 10, 1500), rng.uniform(0, 8, 1500)]
        )
        far_high = np.column_stack(
            [rng.uniform(50, 80, 500), rng.uniform(50, 80, 500), rng.uniform(20, 40, 500)]
        )
        cloud = prepare_visual_cloud(
            np.vstack([roi_pts, far_high]), bounds=(0, 10, 0, 10), max_height=12.0, max_points=2000
        )
        self.assertEqual(len(cloud), 1500)
        self.assertLessEqual(float(cloud[:, 2].max()), 12.0)

        rgb = height_ramp_rgb([0.0, 4.5, 10.0], z_min=0.0, z_max=10.0)
        self.assertEqual(rgb.shape, (3, 3))
        self.assertEqual(rgb.dtype, np.uint8)
        # Clean CloudCompare-like Blue->Green transition without harsh red/yellow glare.
        self.assertGreater(int(rgb[0, 2]), int(rgb[0, 1]))
        self.assertGreater(int(rgb[2, 1]), int(rgb[2, 2]))
        self.assertTrue(np.all(rgb[:, 0] < 80))

    def test_rviz_configs_use_light_background_and_rgb8_cloud(self):
        import yaml

        root = Path(__file__).resolve().parents[1] / "config"
        for name in ("forest.rviz", "fleet.rviz"):
            cfg = yaml.safe_load((root / name).read_text())
            mgr = cfg["Visualization Manager"]
            bg = [int(v.strip()) for v in mgr["Global Options"]["Background Color"].split(";")]
            self.assertTrue(all(c >= 230 for c in bg), f"{name} background is not light")
            forest_disp = next(
                d for d in mgr["Displays"] if d.get("Topic") == "/sim/view/forest"
            )
            self.assertEqual(forest_disp["Color Transformer"], "RGB8")
            self.assertEqual(forest_disp["Size (Pixels)"], 2)
            self.assertEqual(forest_disp["Alpha"], 1)
            path_disps = [
                d
                for top in mgr["Displays"]
                for d in ([top] + list(top.get("Displays", [])))
                if d.get("Class") == "rviz/Path"
            ]
            self.assertTrue(path_disps, f"{name} has no rviz/Path displays")
            for pdisp in path_disps:
                self.assertEqual(pdisp.get("Line Style"), "Billboards")
                self.assertAlmostEqual(float(pdisp.get("Line Width")), 0.1, places=4)
            win = cfg["Window Geometry"]
            self.assertEqual((win["Width"], win["Height"]), (1300, 850))
            self.assertGreaterEqual(win["X"], 0)
            self.assertGreaterEqual(win["Y"], 0)


if __name__ == "__main__":
    unittest.main()
