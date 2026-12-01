import math
import unittest

from raio_navigation2 import Amcl, NavFn


class NativeCores(unittest.TestCase):
    def test_amcl_accepts_first_laser_scan(self):
        # The upstream sensor model reads the laser model through LaserData.
        side = 32
        free_map = bytes([255]) * side**2
        odometry = (0.0, 0.0, 0.0)
        scan = ((3.0,) * 360, 0.0, 0.01745, 0.01, 5.0)
        with Amcl(free_map, side, side, 0.1, (0.0, 0.0),
                  (1.5, 1.5, 0.0), odometry) as amcl:
            self.assertTrue(amcl.observe(odometry, scan))
            self.assertTrue(all(map(math.isfinite, amcl.pose(odometry))))
            self.assertFalse(amcl.observe(odometry, scan))

    def test_navfn_detects_an_impassable_barrier(self):
        side = 32
        costs = bytearray(side**2)
        start, goal = (5, 7), (23, 16)
        path = NavFn(costs, side, side).plan(start, goal)
        self.assertEqual(path[0], start)
        self.assertGreater(len(path), 10)
        for y in range(side):
            costs[y * side + 16] = 254
        with self.assertRaises(ValueError):
            NavFn(costs, side, side).plan(start, goal)


if __name__ == "__main__":
    unittest.main()
