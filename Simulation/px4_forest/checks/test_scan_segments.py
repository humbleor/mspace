import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import numpy as np

from waypoints import (
    continuous_waypoint_reached,
    ordered_continuous_waypoints,
    ordered_scan_sections,
    scan_section_reached,
)


class ScanProgress(unittest.TestCase):
    def test_ordered_cross_section(self):
        start, end = [0, 0, 2], [8, 0, 2]
        self.assertTrue(scan_section_reached(start, end, [8.1, 1.4, 2]))
        self.assertFalse(scan_section_reached(start, end, [7.38, 0, 2]))
        self.assertFalse(scan_section_reached(start, end, [8, 8, 2]))
        self.assertFalse(scan_section_reached(start, end, [8, 0, 3]))
        self.assertTrue(scan_section_reached(end, start, [-0.1, 1.4, 2]))
        self.assertFalse(scan_section_reached(end, start, [1, 0, 2]))
        self.assertTrue(scan_section_reached([0, 0, 1.2], start, [0.2, 0, 2]))

    def test_terminal_stop_leaves_space_for_tracking_error(self):
        start, end = [8, 0, 2], [16, 0, 2]
        self.assertTrue(scan_section_reached(start, end, [15.87, 1.76, 2]))
        self.assertFalse(scan_section_reached(start, end, [15.87, 1.76, 2], inset=0.15))
        self.assertTrue(scan_section_reached(start, end, [16.12, 1.76, 2], inset=0.15))

    def test_truth_requires_order_and_ignores_pretrigger_samples(self):
        goals = np.array([[0, 0, 2], [8, 0, 2], [16, 0, 2]])
        rows = np.array([[1, 8, 0, 2], [3, 16, 1, 2], [4, 8, 1, 2], [5, 16, 1, 2]])
        self.assertFalse(ordered_scan_sections(rows[:3], goals, 2)["complete"])
        evidence = ordered_scan_sections(rows, goals, 2)
        self.assertTrue(evidence["complete"])
        self.assertEqual([item["stamp"] for item in evidence["crossings"]], [4, 5])

    def test_custom_ceiling_is_enforced(self):
        start, end = [0, 0, 2], [8, 0, 2]
        self.assertTrue(scan_section_reached(start, end, [8.1, 0, 3.8], final=False, ceiling=4.0))
        self.assertFalse(scan_section_reached(start, end, [8.1, 0, 3.8], final=False, ceiling=3.5))
        goals = np.array([[0, 0, 2], [8, 0, 2], [16, 0, 2]])
        rows = np.array([[3, 8.1, 0, 3.8], [4, 16.1, 0, 2.0]])
        self.assertFalse(ordered_scan_sections(rows, goals, 2, ceiling=3.5)["complete"])
        self.assertTrue(ordered_scan_sections(rows, goals, 2, ceiling=4.0)["complete"])

    def test_continuous_waypoint_passage_allows_corners_and_upward_detour(self):
        begin, corner, end = [16, 0, 2], [24, 0, 2], [24, 8, 2]
        # Smooth corner rounding inside the 90-degree turn.
        self.assertTrue(continuous_waypoint_reached(begin, corner, [23.1, 0.9, 2.0], final=False))
        # Bounded upward detour over brush near intermediate waypoint.
        self.assertTrue(continuous_waypoint_reached(begin, corner, [24.0, 0.5, 3.6], final=False, ceiling=4.0))
        # Dipping below mission altitude or exceeding ceiling is rejected.
        self.assertFalse(continuous_waypoint_reached(begin, corner, [24.0, 0.0, 1.5], final=False))
        self.assertFalse(continuous_waypoint_reached(begin, corner, [24.0, 0.0, 4.2], final=False, ceiling=4.0))
        # Adjacent row or stalled mid-leg is rejected.
        self.assertFalse(continuous_waypoint_reached(begin, corner, [20.0, 0.0, 2.0], final=False))
        self.assertFalse(continuous_waypoint_reached(begin, corner, [24.0, 8.0, 2.0], final=False))
        # Final waypoint requires strict proximity.
        self.assertFalse(continuous_waypoint_reached(corner, end, [24.0, 7.0, 2.0], final=True))
        self.assertTrue(continuous_waypoint_reached(corner, end, [24.0, 7.8, 2.0], final=True))
        goals = np.array([[0, 0, 1.2], [0, 0, 2], [8, 0, 2], [16, 0, 2]])
        rows = np.array([
            [3, 0.0, 0.0, 2.0],
            [4, 7.4, 0.8, 3.2],
            [5, 15.9, 0.1, 2.0],
        ])
        evidence = ordered_continuous_waypoints(rows, goals, 2, ceiling=4.0)
        self.assertTrue(evidence["complete"])
        self.assertEqual([item["waypoint"] for item in evidence["crossings"]], [1, 2, 3])

    def test_sitl_telemetry_rows_use_gc_untracked_tuples(self):
        import gc
        from types import SimpleNamespace
        import run_sitl

        msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 12.5)),
            pose=SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=1.0, y=2.0, z=3.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            ),
        )
        row = run_sitl.values(msg)
        self.assertIsInstance(row, tuple)
        self.assertEqual(row, (12.5, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0))
        target = (12.5, 0x0F8, 1.0, 2.0, 3.0, 0.4, 0.0, 0.0, 0.1, "world")
        gc.collect(0)
        self.assertFalse(gc.is_tracked(row))
        self.assertFalse(gc.is_tracked(target))
        expanded = run_sitl._expand_targets([target])
        self.assertEqual(
            expanded,
            [
                {
                    "stamp": 12.5,
                    "mask": 0x0F8,
                    "position": (1.0, 2.0, 3.0),
                    "velocity": (0.4, 0.0, 0.0),
                    "yaw": 0.1,
                    "frame_id": "world",
                }
            ],
        )
