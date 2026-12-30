import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "Simulation/px4_forest/scripts"))
from fleet_startup import StartupStages, open_windows, contact_message


class StartupTests(unittest.TestCase):
    def test_stages_print_elapsed_and_persist_failed_stage(self):
        with tempfile.TemporaryDirectory() as tmp, io.StringIO() as stream:
            timer = StartupStages(Path(tmp))
            with contextlib.redirect_stdout(stream):
                with timer.stage("Read map"):
                    pass
                with self.assertRaises(ValueError):
                    with timer.stage("Build renderer"):
                        raise ValueError("bad map")
            records = json.loads((Path(tmp) / "startup_timing.json").read_text())
            self.assertEqual([r["status"] for r in records], ["ok", "failed"])
            self.assertGreaterEqual(records[0]["wall_s"], 0)
            self.assertIn("Read map", stream.getvalue())
            self.assertIn("failed", stream.getvalue())

    def test_windows_launch_with_tracked_runner(self):
        calls = []
        def launch(args, log, critical=True):
            calls.append((list(map(str,args)), log, critical))
            return log
        windows = open_windows("both", Path("run/fleet.rviz"), launch)
        self.assertEqual(windows, ["rviz.log", "gazebo_gui.log"])
        self.assertEqual(calls, [(["rviz", "-d", "run/fleet.rviz"], "rviz.log", False),
                                 (["gzclient"], "gazebo_gui.log", False)])
        self.assertEqual(open_windows("none", Path("unused"), launch), [])

    def test_contact_message_identifies_tree_and_time(self):
        text = contact_message("uav1", {"sim_time_s":39.472,
                               "collision1":"iris::rotor_0", "collision2":"forest::trunk_0001"})
        self.assertIn("39.472", text)
        self.assertIn("iris::rotor_0", text)
        self.assertIn("forest::trunk_0001", text)


if __name__ == "__main__":
    unittest.main()
