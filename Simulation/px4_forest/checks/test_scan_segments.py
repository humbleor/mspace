import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import numpy as np

from waypoints import ordered_scan_sections, scan_section_reached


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
