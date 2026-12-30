"""All forest models must come from the Fast-LIO2 snapshot."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

SIMULATION = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIMULATION / "px4_forest/scripts"))
from geometry_from_trunks import geometry_from_trunks
from forest_geometry import geometry_model


class SceneTrunkTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.scene = self.root / "scene.json"
        self.csv = self.root / "trunks.csv"
        self.csv.write_text(
            "# frame_id=world\n# stamp=123.45\n"
            "id,x,y,z_base,height,radius,axis_x,axis_y,axis_z,coverage,observations\n"
            "5,11,22,3,4,0.2,0,0,1,1.5,3\n"
            "8,13,24,5,2,0.1,1,0,1,1.1,1\n"
        )
        self.config = {
            "source_trunks": "trunks.csv",
            "origin_world": [10, 20, 4],
            "rotation_world_from_local": [[0,-1,0], [1,0,0], [0,0,1]],
        }

    def load(self, trunks=None, **kwargs):
        self.scene.write_text(json.dumps(self.config))
        return geometry_from_trunks(
            self.scene, trunks, np.zeros((3, 3)), takeoff_height=1.5,
            ground_trunks=False, **kwargs,
        )

    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, str(SIMULATION / "run.py"), *map(str, args)],
            capture_output=True, text=True, timeout=15,
        )

    def run_single(self, *args):
        self.scene.write_text(json.dumps(self.config))
        output = self.root / "sitl"
        result = self.run_cli(
            "px4", "run", "--scene", self.scene, "--output", output, "--headless",
            "--px4", self.root / "no-build", *args,
        )
        self.assertFalse(output.exists())
        return result

    def test_scene_csv_is_transformed_once(self):
        geometry = self.load()
        self.assertEqual(geometry["parameters"]["source"], "online_trunks")
        self.assertEqual(geometry["parameters"]["trunk_file"], str(self.csv.resolve()))
        self.assertEqual(geometry["parameters"]["source_tracks"], 2)
        trunk, = geometry["colliders"]
        self.assertEqual(trunk["tree_id"], 5)
        np.testing.assert_allclose(trunk["a"], [2, -1, .5])
        np.testing.assert_allclose(trunk["b"], [2, -1, 4.5])
        model = geometry_model(geometry)
        self.assertEqual(len(model.findall(".//visual/geometry/cylinder")), 1)
        self.assertEqual(len(model.findall(".//collision/geometry/cylinder")), 1)
        geometry = self.load(min_observations=1)
        self.assertEqual(geometry["counts"]["trees"], 2)
        tilted = geometry["colliders"][1]
        np.testing.assert_allclose(np.subtract(tilted["b"], tilted["a"]),
                                   [0, -np.sqrt(2), np.sqrt(2)])

    def test_missing_scene_reference_fails_even_if_csv_is_nearby(self):
        self.config.pop("source_trunks")
        with self.assertRaisesRegex(ValueError, "source_trunks"):
            self.load()

    def test_missing_or_empty_csv_fails(self):
        self.csv.write_text("")
        with self.assertRaisesRegex(ValueError, "empty"):
            self.load()
        self.csv.unlink()
        with self.assertRaises(FileNotFoundError):
            self.load()

    def test_all_filtered_out_fails(self):
        with self.assertRaisesRegex(ValueError, "observations"):
            self.load(min_observations=4)

    def test_prepare_and_dry_run_reject_unusable_snapshots(self):
        lines = self.csv.read_text().splitlines(keepends=True)
        for rows, error in (([], "no tracks"), (lines[-1:], "observations >= 2")):
            with self.subTest(error=error):
                self.csv.write_text("".join(lines[:3] + rows))
                result = self.run_cli(
                    "prepare-scene", "--replay", self.root, "--coverage", self.root / "cov.npz",
                    "--source-trunks", self.csv, "--output", self.root / "prepared.json",
                )
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn(error, result.stderr)
                self.assertFalse((self.root / "prepared.json").exists())
                result = self.run_single("--dry-run")
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn(error, result.stderr)

    def test_dry_run_respects_explicit_observation_threshold(self):
        result = self.run_single("--dry-run", "--trunk-min-observations", 4)
        self.assertIn("observations >= 4", result.stderr)
        result = self.run_single("--dry-run", "--trunk-min-observations", 1)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_single_protects_scene_and_override_before_startup(self):
        override = self.root / "other.csv"
        override.write_text(self.csv.read_text())
        for flags, target in (
            (["--no-tree-collision"], self.csv),
            (["--trunk-params", override, "--trunk-from-source"], self.csv),
            (["--no-tree-collision", "--trunk-params", override], override),
        ):
            with self.subTest(flags=flags, target=target):
                result = self.run_single(*flags, "--dump-trunk-params", target)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("would overwrite input trunk CSV", result.stderr)

    def test_protects_aliases_and_worker_temporary_file(self):
        symlink = self.root / "alias.csv"
        symlink.symlink_to(self.csv)
        hardlink = self.root / "link.csv"
        os.link(self.csv, hardlink)
        (self.root / "online.csv.tmp").symlink_to(self.csv)
        for target in (symlink, hardlink, self.root / "online.csv"):
            with self.subTest(target=target), self.assertRaisesRegex(ValueError, "overwrite"):
                self.load(dump_path=target)

    def test_diagnostic_dump_does_not_require_scene_snapshot(self):
        self.config.pop("source_trunks")
        result = self.run_single(
            "--dry-run", "--no-tree-collision", "--dump-trunk-params", self.root / "new.csv"
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_duplicate_id_fails(self):
        self.csv.write_text(self.csv.read_text().replace("8,13,24", "5,13,24"))
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            self.load()

    def test_explicit_local_snapshot_does_not_apply_scene_offset(self):
        geometry = self.load(trunks=self.csv, assume_local_frame=True)
        np.testing.assert_allclose(geometry["colliders"][0]["a"], [11, 22, 3])

    def test_protect_replay_input_and_frame(self):
        with self.assertRaises(ValueError):
            self.load(dump_path=self.csv)
        with self.assertRaises(ValueError):
            self.load(assume_local_frame=True)
        with self.assertRaises(ValueError):
            self.load(trunks=self.csv, assume_local_frame=True, transform_from_source=True)


if __name__ == "__main__":
    unittest.main()
