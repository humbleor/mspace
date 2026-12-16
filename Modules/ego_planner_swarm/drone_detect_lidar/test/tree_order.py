#!/usr/bin/env python3
"""Run with rostest drone_detect_lidar tree_order.test."""
import itertools
import math
import time
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry
from drone_detect_lidar.msg import Tree, TreeDetection, TreeRelativePose


class TreeOrderTest(unittest.TestCase):
    def connect(self, topic="/order_match/"):
        pubs = [rospy.Publisher(topic + side + "_" + suffix, kind, queue_size=1)
                for side in ("self", "neighbor")
                for suffix, kind in (("tree_detection", TreeDetection), ("odom", Odometry))]
        results = []
        sub = rospy.Subscriber(topic + "tree_relative_pose_msg", TreeRelativePose, results.append)
        deadline = time.monotonic() + 8
        while not all(p.get_num_connections() for p in pubs + [sub]):
            self.assertLess(time.monotonic(), deadline, "ROS topics did not connect")
            time.sleep(0.02)

        self.pubs = pubs
        self.results = results
        self.addCleanup(sub.unregister)
        for pub in pubs:
            self.addCleanup(pub.unregister)

    def publish(self, own, neighbor, peer_stamp=None, peer_id=2, own_stamp=None):
        stamp = own_stamp if own_stamp is not None else rospy.Time.now()
        for i, detections in enumerate((own, neighbor)):
            trees = TreeDetection(drone_id=peer_id if i else 1, trees=detections)
            trees.header.stamp = peer_stamp if i and peer_stamp is not None else stamp
            trees.header.frame_id = "world"
            odom = Odometry(header=trees.header)
            odom.pose.pose.position.x = 3. * i
            self.pubs[2*i].publish(trees)
            self.pubs[2*i+1].publish(odom)
        return stamp

    def match(self, own, neighbor, expected_stamp=None, **publish_kwargs):
        if not hasattr(self, "pubs"):
            self.connect()
        stamp = self.publish(own, neighbor, **publish_kwargs)
        want = expected_stamp if expected_stamp is not None else stamp
        # Only accept an estimate made from both new tree lists.
        deadline = time.monotonic() + 0.8
        while not self.results or self.results[-1].header.stamp != want:
            self.assertLess(time.monotonic(), deadline, "no match for current tree lists")
            time.sleep(0.01)
        return self.results[-1]

    def assert_no_match(self, own, neighbor, wait_s=0.16, **publish_kwargs):
        if not hasattr(self, "pubs"):
            self.connect()
        before = len(self.results)
        stamp = self.publish(own, neighbor, **publish_kwargs)
        peer_stamp = publish_kwargs.get("peer_stamp")
        targets = {stamp} if peer_stamp is None else {stamp, peer_stamp}
        time.sleep(wait_s)
        # Ignore any lingering timer tick emitted from a previous test's older stamp.
        new_matches = [r for r in self.results[before:] if r.header.stamp in targets]
        self.assertEqual(new_matches, [])

    def test_neighbor_permutations(self):
        points = [(0., 0.), (2., 0.), (0., 4.), (3.2, 2.5)]
        yaw = math.radians(3.)
        c, s = math.cos(yaw), math.sin(yaw)
        target = [(c*x - s*y + 0.2, s*x + c*y - 0.4) for x, y in points]
        for perm in itertools.permutations(range(len(points))):
            with self.subTest(order=perm):
                own = [Tree(id=j, x=x, y=y, confidence=1.)
                       for j, (x, y) in enumerate(points)]
                neighbor = [Tree(id=j, x=target[k][0], y=target[k][1], confidence=1.)
                            for j, k in enumerate(perm)]
                pose = self.match(own, neighbor)
                self.assertEqual(pose.num_matched_trees, 4)
                self.assertAlmostEqual(pose.dx, 0.2, places=5)
                self.assertAlmostEqual(pose.dy, -0.4, places=5)
                self.assertAlmostEqual(pose.yaw, yaw, places=5)

    @staticmethod
    def stem(idx, x, y=0., z=0., confidence=1., diameter=0.5):
        return Tree(id=idx, x=x, y=y, z_base=z, height=2., diameter=diameter,
                    confidence=confidence)

    def test_closest_pair_wins_over_earlier_competitor(self):
        own = [self.stem(1, 0.18, diameter=0.1), self.stem(2, 0., diameter=0.1),
               self.stem(3, 2.), self.stem(4, 0., 4.), self.stem(5, 3.2, 2.5)]
        pose = self.match(own, own[1:])
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.rms_residual, 0., places=5)
        self.assertAlmostEqual(pose.dx, 0., places=5)

    def test_three_tree_false_match_rejected_by_default(self):
        # Three congruent trees shifted by ~2.2 m with zero extra consensus must not register.
        own_tri = [(0., 0.), (2.1, 0.), (0., 4.0)]
        yaw = math.radians(-4.5)
        c, s = math.cos(yaw), math.sin(yaw)
        shifted = [(c*x - s*y + 0.1, s*x + c*y - 2.2) for x, y in own_tri]
        own = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(
            own_tri + [(5.5, 4.5), (-4.0, 3.0)])]
        peer = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(
            shifted + [(4.0, -5.0), (-5.0, -3.5)])]
        self.assert_no_match(own, peer)
        self.assert_no_match(own, peer)

        # Adding a fourth supporting tree unlocks the true transform.
        extra = (3.2, 2.5)
        own_ok = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(own_tri + [extra])]
        peer_ok = [self.stem(i+1, x + 0.2, y - 0.1, diameter=0.1)
                   for i, (x, y) in enumerate(own_tri + [extra])]
        pose = self.match(own_ok, peer_ok)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, 0.2, places=5)
        self.assertAlmostEqual(pose.dy, -0.1, places=5)

    def test_mirror_triangle_rejected(self):
        pts = [(-1.3, -1.6), (0.7, -1.6), (-1.3, 2.4), (1.9, 0.9)]
        own = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(pts)]
        mirrored = [self.stem(i+1, x, -y, diameter=0.1) for i, (x, y) in enumerate(pts)]
        self.assert_no_match(own, mirrored)

    def test_knn_recovers_wide_triangle_with_extra_local_trees(self):
        # Four shared corners surrounded outward by 4 unmatched peer trees each:
        # K=5 would form zero shared triangles, while default triangle_knn=7 recovers them.
        shared = [(0., 0.), (5.5, 0.), (0., 6.0), (5.8, 5.2)]
        extras = [
            (-1.0, -0.5), (-0.5, -1.2), (-1.5, -1.0), (-1.2, -1.6),
            (6.5, -0.5), (6.7, -1.2), (7.0, -1.0), (7.2, -1.6),
            (-0.5, 6.5), (-1.2, 6.7), (-1.0, 7.0), (-1.6, 7.2),
            (6.8, 5.7), (6.5, 6.4), (7.3, 6.2), (7.0, 6.8),
        ]
        yaw = math.radians(3.0)
        c, s = math.cos(yaw), math.sin(yaw)
        own = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(shared)]
        peer_pts = [(c*x - s*y + 0.2, s*x + c*y + 0.1) for x, y in shared + extras]
        peer = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(peer_pts)]
        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, 0.2, places=5)
        self.assertAlmostEqual(pose.dy, 0.1, places=5)
        self.assertAlmostEqual(pose.yaw, yaw, places=5)

    def test_duplicate_votes_cannot_outscore_five_distinct_pairs(self):
        # Translation (1.5, 1.3) aligns the triangle and sends all three extra
        # stems to peer tree 1. Six hits give just four distinct pairs.
        xy = [(0., 0.), (2., 0.), (0., 4.), (3.8, 2.5), (4.8, -1.)]
        own = [self.stem(i+1, x, y, diameter=0.1) for i, (x, y) in enumerate(
            xy + [(-1.5, -1.3), (-1.32, -1.3), (-1.5, -1.12)])]
        peer = own[:5] + [self.stem(i+6, x+1.5, y+1.3) for i, (x, y) in enumerate(xy[:3])]
        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 5)
        self.assertAlmostEqual(pose.dx, 0., places=5)
        self.assertAlmostEqual(pose.dy, 0., places=5)

    def test_temporal_consistency(self):
        self.connect("/temporal_match/")
        own = [self.stem(1, 0.), self.stem(2, 2.), self.stem(3, 0., 4.), self.stem(4, 3.2, 2.5)]

        def peer(dx, yaw=0.):
            c, s = math.cos(yaw), math.sin(yaw)
            return [self.stem(t.id, c*t.x - s*t.y + dx, s*t.x + c*t.y) for t in own]

        def suppressed(trees, **kwargs):
            before = len(self.results)
            stamp = self.publish(own, trees, **kwargs)
            time.sleep(0.16)  # Several timer ticks must not confirm a single frame.
            self.assertEqual(len(self.results), before)
            return stamp

        first = suppressed(peer(0.2))
        suppressed(peer(0.2), peer_stamp=first)
        suppressed(peer(0.2), peer_id=3)
        self.assertAlmostEqual(self.match(own, peer(0.21)).dx, 0.21, places=5)
        time.sleep(0.15)
        self.assertEqual(len(self.results), 1)
        suppressed(peer(0.2, 0.12))
        self.assertAlmostEqual(self.match(own, peer(0.20)).dx, 0.20, places=5)
        suppressed(peer(0.8))
        self.assertAlmostEqual(self.match(own, peer(0.81)).dx, 0.81, places=5)
        time.sleep(1.05)
        suppressed(peer(0.81))

    def test_fuse_each_side_before_registration(self):
        # Weighted centers (0,0) on our side and (2.2,-0.4) on the peer.
        own = [self.stem(1, -0.12, confidence=0.25), self.stem(2, 0.04, z=1., confidence=0.75),
               self.stem(3, 2.), self.stem(4, 0., 4.), self.stem(5, 3.2, 2.5)]
        peer = [self.stem(1, 0.2, -0.4), self.stem(2, 2.2, -0.46, confidence=0.75),
                self.stem(3, 2.2, -0.22, confidence=0.25), self.stem(4, 0.2, 3.6),
                self.stem(5, 3.4, 2.1)]
        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, 0.2, places=5)
        self.assertAlmostEqual(pose.dy, -0.4, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0., places=5)

    def test_separate_stems_and_nonoverlapping_segments_survive(self):
        trees = [self.stem(1, 0.), self.stem(2, 0.1, z=1.1),
                 self.stem(3, 0.35, diameter=0.8), self.stem(4, 2.), self.stem(5, 0., 4.)]
        self.assertEqual(self.match(trees, trees).num_matched_trees, 5)

    def test_duplicate_chain_does_not_collapse_distinct_endpoints(self):
        trees = [self.stem(1, 0.), self.stem(2, 0.2), self.stem(3, 0.4),
                 self.stem(4, 2.), self.stem(5, 0., 4.)]
        self.assertEqual(self.match(trees, trees).num_matched_trees, 4)

    def test_leaning_trunks_at_different_heights_align_without_bias(self):
        # Four leaning trunks observed at z_base ~1.5 m by own vs ~3.1 m by peer.
        # At z_base alone, the 1.6 m height offset shifts XY by 15-25 cm per trunk.
        specs = [
            # (x0_at_z0, y0_at_z0, slope_x, slope_y, z1, h1, z2, h2)
            (-5.5,  5.4, -0.11, -0.03, 1.3, 3.2, 3.0, 1.8),
            (-2.3,  6.1, -0.15,  0.04, 1.5, 3.0, 3.2, 2.2),
            ( 4.2,  4.9, -0.09,  0.03, 1.7, 2.9, 3.1, 1.9),
            ( 6.5,  3.7,  0.02, -0.10, 1.6, 3.1, 3.0, 1.8),
        ]
        yaw = math.radians(4.0)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = 0.2, -0.3
        own, peer = [], []
        for idx, (x0, y0, sx, sy, z1, h1, z2, h2) in enumerate(specs, start=1):
            norm = math.sqrt(sx*sx + sy*sy + 1.0)
            ax, ay, az = sx / norm, sy / norm, 1.0 / norm
            x1, y1 = x0 + sx * z1, y0 + sy * z1
            own.append(Tree(id=idx, x=x1, y=y1, z_base=z1, height=h1, diameter=0.4,
                            confidence=1.0, axis_x=ax, axis_y=ay, axis_z=az))
            x2_raw, y2_raw = x0 + sx * z2, y0 + sy * z2
            x2 = c * x2_raw - s * y2_raw + dx
            y2 = s * x2_raw + c * y2_raw + dy
            ax2 = c * ax - s * ay
            ay2 = s * ax + c * ay
            peer.append(Tree(id=idx, x=x2, y=y2, z_base=z2, height=h2, diameter=0.4,
                             confidence=1.0, axis_x=ax2, axis_y=ay2, axis_z=az))
        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, dx, places=5)
        self.assertAlmostEqual(pose.dy, dy, places=5)
        self.assertAlmostEqual(pose.yaw, yaw, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0.0, places=5)

    def test_leaning_duplicate_segments_fuse_without_bias(self):
        # Two overlapping tracks of the same leaning trunk at different z_base must
        # merge without introducing base-height bias.
        sx, sy = 0.15, -0.05
        norm = math.sqrt(sx*sx + sy*sy + 1.0)
        ax, ay, az = sx / norm, sy / norm, 1.0 / norm
        dup_a = Tree(id=1, x=0.0 + sx*0.5, y=0.0 + sy*0.5, z_base=0.5, height=3.0,
                     diameter=0.4, confidence=0.8, axis_x=ax, axis_y=ay, axis_z=az)
        dup_b = Tree(id=2, x=0.0 + sx*1.8, y=0.0 + sy*1.8, z_base=1.8, height=2.0,
                     diameter=0.4, confidence=0.4, axis_x=ax, axis_y=ay, axis_z=az)
        others = [self.stem(3, 2.0), self.stem(4, 0.0, 4.0), self.stem(5, 3.2, 2.5)]
        own = [dup_a, dup_b] + others
        peer = [Tree(id=1, x=0.0 + sx*2.4, y=0.0 + sy*2.4, z_base=2.4, height=2.0,
                     diameter=0.4, confidence=1.0, axis_x=ax, axis_y=ay, axis_z=az)] + others
        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, 0.0, places=5)
        self.assertAlmostEqual(pose.dy, 0.0, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0.0, places=5)

    def test_sloped_terrain_fallback_recovers_off_slice_leaning_trunk(self):
        # Three lower-slope vertical trunks set z_slice=3.0 m; the 4th uphill leaning
        # trunk sits on [5.0, 7.0] vs [6.2, 8.2], where clamping to z_slice leaves a
        # 0.36 m (> geom_verify_dist=0.30 m) XY gap unless voting falls back to pairEvalZ.
        yaw = math.radians(3.0)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = 0.25, -0.15
        low_pts = [(0.0, 0.0), (2.2, 0.0), (0.0, 4.0)]
        own, peer = [], []
        for idx, (x, y) in enumerate(low_pts, start=1):
            own.append(Tree(id=idx, x=x, y=y, z_base=1.0, height=3.0, diameter=0.4,
                            confidence=1.0, axis_x=0.0, axis_y=0.0, axis_z=1.0))
            peer.append(Tree(id=idx, x=c*x - s*y + dx, y=s*x + c*y + dy,
                             z_base=2.0, height=3.0, diameter=0.4,
                             confidence=1.0, axis_x=0.0, axis_y=0.0, axis_z=1.0))

        sx = 0.30
        norm = math.sqrt(sx*sx + 1.0)
        ax, ay, az = sx / norm, 0.0, 1.0 / norm
        z1, z2 = 5.0, 6.2
        x1, y1 = 3.2 + sx * (z1 - 6.0), 2.5
        x2_raw, y2_raw = 3.2 + sx * (z2 - 6.0), 2.5
        own.append(Tree(id=4, x=x1, y=y1, z_base=z1, height=2.0 / az, diameter=0.4,
                        confidence=1.0, axis_x=ax, axis_y=ay, axis_z=az))
        peer.append(Tree(id=4, x=c*x2_raw - s*y2_raw + dx, y=s*x2_raw + c*y2_raw + dy,
                         z_base=z2, height=2.0 / az, diameter=0.4, confidence=1.0,
                         axis_x=c*ax - s*ay, axis_y=s*ax + c*ay, axis_z=az))

        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, dx, places=5)
        self.assertAlmostEqual(pose.dy, dy, places=5)
        self.assertAlmostEqual(pose.yaw, yaw, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0.0, places=5)

    def test_disjoint_vertical_segments_clamp_without_extrapolation(self):
        # Disjoint vertical observations ([0.5, 2.0] vs [12.0, 13.5]) must clamp to
        # closest observed endpoints instead of extrapolating across the 10 m gap.
        base_pts = [(0.0, 0.0), (2.0, 0.0), (0.0, 4.0)]
        own = [Tree(id=i, x=x, y=y, z_base=1.0, height=2.0, diameter=0.4, confidence=1.0)
               for i, (x, y) in enumerate(base_pts, start=1)]
        peer = list(own)

        sx = 0.25
        norm = math.sqrt(sx*sx + 1.0)
        ax, ay, az = sx / norm, 0.0, 1.0 / norm
        # Own top at z=2.0 and peer base at z=12.0 both sit at (3.2, 2.5).
        own.append(Tree(id=4, x=3.2 - sx * 1.5, y=2.5, z_base=0.5, height=1.5 / az,
                        diameter=0.4, confidence=1.0, axis_x=ax, axis_y=ay, axis_z=az))
        peer.append(Tree(id=4, x=3.2, y=2.5, z_base=12.0, height=1.5 / az,
                         diameter=0.4, confidence=1.0, axis_x=ax, axis_y=ay, axis_z=az))

        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, 0.0, places=5)
        self.assertAlmostEqual(pose.dy, 0.0, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0.0, places=5)

    def test_inverted_invalid_and_nan_axes_handled_safely(self):
        # Inverted unit axis (axis_z < 0) flips upward; near-horizontal, NaN, and zero
        # axes degrade cleanly to vertical (0, 0, 1) without corrupting registration.
        yaw = math.radians(2.0)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = 0.15, -0.25

        sx, sy = 0.12, -0.08
        norm = math.sqrt(sx*sx + sy*sy + 1.0)
        ax, ay, az = sx / norm, sy / norm, 1.0 / norm
        z1, z2 = 1.0, 2.5
        t1_x1, t1_y1 = 0.0 + sx * z1, 0.0 + sy * z1
        t1_x2, t1_y2 = 0.0 + sx * z2, 0.0 + sy * z2

        own = [
            Tree(id=1, x=t1_x1, y=t1_y1, z_base=z1, height=3.0 / az, diameter=0.4,
                 confidence=1.0, axis_x=-ax, axis_y=-ay, axis_z=-az),
            Tree(id=2, x=2.2, y=0.0, z_base=0.5, height=3.0, diameter=0.4,
                 confidence=1.0, axis_x=0.8, axis_y=0.0, axis_z=0.6),
            Tree(id=3, x=0.0, y=4.0, z_base=0.5, height=3.0, diameter=0.4,
                 confidence=1.0, axis_x=float("nan"), axis_y=0.0, axis_z=1.0),
            Tree(id=4, x=3.2, y=2.5, z_base=0.5, height=3.0, diameter=0.4,
                 confidence=1.0, axis_x=0.0, axis_y=0.0, axis_z=0.0),
        ]
        peer_raw = [
            (1, t1_x2, t1_y2, z2, 2.0 / az, ax, ay, az),
            (2, 2.2, 0.0, 2.5, 2.0, 0.0, 0.0, 1.0),
            (3, 0.0, 4.0, 2.5, 2.0, 0.0, 0.0, 1.0),
            (4, 3.2, 2.5, 2.5, 2.0, 0.0, 0.0, 1.0),
        ]
        peer = [
            Tree(id=idx, x=c*x - s*y + dx, y=s*x + c*y + dy, z_base=zb, height=h,
                 diameter=0.4, confidence=1.0, axis_x=c*ux - s*uy, axis_y=s*ux + c*uy,
                 axis_z=uz)
            for idx, x, y, zb, h, ux, uy, uz in peer_raw
        ]

        pose = self.match(own, peer)
        self.assertEqual(pose.num_matched_trees, 4)
        self.assertAlmostEqual(pose.dx, dx, places=5)
        self.assertAlmostEqual(pose.dy, dy, places=5)
        self.assertAlmostEqual(pose.yaw, yaw, places=5)
        self.assertAlmostEqual(pose.rms_residual, 0.0, places=5)

    def test_clock_skew_tolerance_with_max_source_age(self):
        self.connect("/temporal_match/")
        own = [self.stem(1, 0.), self.stem(2, 2.), self.stem(3, 0., 4.), self.stem(4, 3.2, 2.5)]
        peer = [self.stem(t.id, t.x + 0.2, t.y) for t in own]

        # Small positive peer clock skew (+0.15 s <= max_clock_skew=0.5 s) is accepted.
        t1 = rospy.Time.now()
        self.assert_no_match(own, peer, own_stamp=t1,
                             peer_stamp=t1 + rospy.Duration(0.15), peer_id=4)
        t2 = rospy.Time.now()
        pose = self.match(own, peer, expected_stamp=t2, own_stamp=t2,
                          peer_stamp=t2 + rospy.Duration(0.15), peer_id=4)
        self.assertAlmostEqual(pose.dx, 0.2, places=5)

        # Excessive future skew (+1.5 s > max_clock_skew=0.5 s) is still rejected.
        for _ in range(2):
            t_bad = rospy.Time.now()
            self.assert_no_match(own, peer, own_stamp=t_bad,
                                 peer_stamp=t_bad + rospy.Duration(1.5), peer_id=5)

    def test_unsynced_host_clocks_work_when_max_source_age_is_zero(self):
        self.connect("/async_clock_match/")
        own = [self.stem(1, 0.), self.stem(2, 2.), self.stem(3, 0., 4.), self.stem(4, 3.2, 2.5)]
        peer = [self.stem(t.id, t.x + 0.2, t.y - 0.1) for t in own]

        # Peer host clock +120 s ahead of local host clock still confirms and stamps
        # output with own_stamp rather than leaking the remote clock offset.
        base = rospy.Time.now()
        self.assert_no_match(own, peer, own_stamp=base,
                             peer_stamp=base + rospy.Duration(120.0), peer_id=2)
        t2 = base + rospy.Duration(0.2)
        pose = self.match(own, peer, expected_stamp=t2, own_stamp=t2,
                          peer_stamp=t2 + rospy.Duration(120.0), peer_id=2)
        self.assertAlmostEqual(pose.dx, 0.2, places=5)
        self.assertAlmostEqual(pose.dy, -0.1, places=5)

        # Peer host clock -120 s behind local clock also works and respects temporal_window_s=0.8.
        t3 = t2 + rospy.Duration(0.2)
        self.assert_no_match(own, peer, own_stamp=t3,
                             peer_stamp=t3 - rospy.Duration(120.0), peer_id=6)
        t4 = t3 + rospy.Duration(0.2)
        pose_neg = self.match(own, peer, expected_stamp=t4, own_stamp=t4,
                              peer_stamp=t4 - rospy.Duration(120.0), peer_id=6)
        self.assertAlmostEqual(pose_neg.dx, 0.2, places=5)

        # A gap > temporal_window_s (0.8 s) expires history and requires re-confirmation.
        t5 = t4 + rospy.Duration(0.95)
        self.assert_no_match(own, peer, own_stamp=t5,
                             peer_stamp=t5 - rospy.Duration(120.0), peer_id=6)
        t6 = t5 + rospy.Duration(0.2)
        pose_re = self.match(own, peer, expected_stamp=t6, own_stamp=t6,
                             peer_stamp=t6 - rospy.Duration(120.0), peer_id=6)
        self.assertAlmostEqual(pose_re.dx, 0.2, places=5)


if __name__ == "__main__":
    rospy.init_node("tree_order_test")
    rostest.rosrun("drone_detect_lidar", "tree_order", TreeOrderTest)
