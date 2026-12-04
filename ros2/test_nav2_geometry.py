import math
import unittest

from ros2.nav2_geometry import local_xy, yaw_quaternion


class Nav2GeometryTests(unittest.TestCase):
    def test_local_xy_uses_east_north_map_axes(self):
        east, north = local_xy(-33.0, 151.001, -33.0, 151.0)
        self.assertGreater(east, 90)
        self.assertLess(east, 100)
        self.assertAlmostEqual(north, 0, places=6)

    def test_yaw_is_ros_enu_quaternion(self):
        x, y, z, w = yaw_quaternion(math.pi / 2)
        self.assertEqual((x, y), (0.0, 0.0))
        self.assertAlmostEqual(z, math.sqrt(0.5))
        self.assertAlmostEqual(w, math.sqrt(0.5))

    def test_rejects_invalid_coordinates(self):
        with self.assertRaises(ValueError):
            local_xy(float("nan"), 0, 0, 0)


if __name__ == "__main__":
    unittest.main()
