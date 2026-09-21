import math
import unittest

from tools.compute_gimbal_ff import YawFeedforwardParams, compute_cmd_ff, differentiate_angles


class ComputeGimbalFfTest(unittest.TestCase):
    def test_cmd_ff_matches_ec_formula(self):
        params = YawFeedforwardParams(j=0.0921, b=0.5756, c=0.00079, tf=2.9718)
        omega = 1.0
        alpha = 2.0

        cmd = compute_cmd_ff(omega_rad_s=omega, alpha_rad_s2=alpha, params=params)

        expected = (0.0921 * 2.0 + 0.5756 * 1.0 + 2.9718 * 1.0) / 0.00079
        self.assertAlmostEqual(cmd, expected, places=4)

    def test_cmd_ff_flips_friction_with_velocity_sign(self):
        params = YawFeedforwardParams(j=0.0921, b=0.5756, c=0.00079, tf=2.9718)

        pos = compute_cmd_ff(0.5, 0.0, params)
        neg = compute_cmd_ff(-0.5, 0.0, params)

        self.assertGreater(pos, 0.0)
        self.assertLess(neg, 0.0)

    def test_differentiate_angles_uses_radians_and_central_diff(self):
        # theta = 0.1 * t  => omega ~= 0.1, alpha ~= 0
        times = [0.0, 0.01, 0.02, 0.03, 0.04]
        thetas = [0.1 * t for t in times]

        rows = differentiate_angles(times, thetas)

        self.assertEqual(len(rows), 5)
        self.assertAlmostEqual(rows[2].omega_rad_s, 0.1, places=6)
        self.assertAlmostEqual(rows[2].alpha_rad_s2, 0.0, places=5)


if __name__ == "__main__":
    unittest.main()
