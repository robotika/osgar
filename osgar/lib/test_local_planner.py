import unittest
import math

import numpy as np

from osgar.lib.local_planner import LocalPlanner, LocalPlannerRef, LocalPlannerOpt, LocalPlannerNumpy


class SubTChallengeTest(unittest.TestCase):

    def test_usage(self):
        planner = LocalPlanner()
        scan = [0] * 270  # no obstacles
        planner.update(scan)
        self.assertEqual(planner.recommend(0), (1.0, 0.0))

        scan[135] = 1000
        scan[100] = 1000  # the direction from right to left
        planner.update(scan)
        good, direction = planner.recommend(0)
        self.assertAlmostEqual(good, 0.47525253623471064)
        self.assertAlmostEqual(direction, 1.3089969389957472)

        # extra obstacles should not influence the decision
        for i in range(135):
            scan[i] = 1000
        planner.update(scan)
        good, direction = planner.recommend(0)
        self.assertAlmostEqual(good, 0.47525253623471064)
        self.assertAlmostEqual(direction, 1.3089969389957472)

    def test_corner(self):
        planner = LocalPlannerOpt()
        # obstacle defined as line "x + y - 1 = 0", corner defined via abs()
        # ray defined as t*cos(angle), t*sin(angle)
        # solution for t = 1/(cos(angle) + sin(angle))
        angles = [abs(math.radians(i-135)) for i in range(271)]
        scan = [int(1400 / (math.cos(a) + math.sin(a))) for a in angles]
        planner.update(scan)
        self.assertEqual(planner.recommend(0), (0.18451952399298924, 2.0420352248333655))

        # now test also old planner
        planner_ref = LocalPlannerRef()
        planner_ref.update(scan)
        self.assertEqual(planner.recommend(0), planner_ref.recommend(0))

        # but why numpy is correct?
        planner = LocalPlannerNumpy()
        planner.update(scan)
        self.assertEqual(planner.recommend(0), (0.18451952399298924, -2.0420352248333655))

# vim: expandtab sw=4 ts=4

class GridmapTest(unittest.TestCase):
    @staticmethod
    def make_grid(cells, n=20):
        grid = np.zeros((n, n), dtype=np.int8)
        for i, j in cells:
            grid[n // 2 + i, n // 2 + j] = 1
        return grid.tolist()

    def test_empty_and_unknown(self):
        planner = LocalPlannerNumpy()
        planner.update_gridmap(self.make_grid([]), 0.2)
        self.assertEqual(planner.recommend(0), (1.0, 0.0))
        planner.update_gridmap(np.full((20, 20), -1), 0.2)
        self.assertEqual(planner.recommend(0), (1.0, 0.0))

    def test_obstacle_ahead(self):
        planner = LocalPlannerNumpy()
        planner.update_gridmap(self.make_grid([(5, 0)]), 0.2)  # 1 m in front
        good, direction = planner.recommend(0)
        self.assertLess(good, 0.5)
        self.assertNotAlmostEqual(direction, 0.0)

    def test_same_as_scan(self):
        scan = [0] * 360
        scan[180] = 1000  # straight ahead (full 360 degree scan)
        scanner = LocalPlannerNumpy(scan_start=math.radians(-180), scan_end=math.radians(179))
        scanner.update(scan)
        planner = LocalPlannerNumpy()
        planner.update_gridmap(self.make_grid([(5, 0)]), 0.2)
        self.assertAlmostEqual(planner.recommend(0)[0], scanner.recommend(0)[0])

    def test_yaw(self):
        # obstacle in the world +x direction, the robot looks to +y (yaw 90 deg), so it is on the right
        planner = LocalPlannerNumpy()
        planner.update_gridmap(self.make_grid([(5, 0)]), 0.2, yaw=math.pi / 2)
        direction_yaw = planner.recommend(0)
        planner.update_gridmap(self.make_grid([(0, -5)]), 0.2)  # the same obstacle in the robot frame
        self.assertEqual(direction_yaw, planner.recommend(0))
        self.assertGreater(direction_yaw[0], 0.9)  # not blocking the way ahead

    def test_far_obstacle_ignored(self):
        planner = LocalPlannerNumpy(max_obstacle_distance=1.5)
        planner.update_gridmap(self.make_grid([(9, 0)]), 0.2)  # 1.8 m
        self.assertEqual(planner.recommend(0), (1.0, 0.0))

