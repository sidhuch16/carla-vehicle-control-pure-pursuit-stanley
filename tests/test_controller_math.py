import math
import unittest

from pure_pursuit_long_route import PathPoint, pure_pursuit_steering
from stanley_with_pid import stanley_steering


class ControllerSignTests(unittest.TestCase):
    def test_pure_pursuit_target_to_right_turns_right(self):
        path = [
            PathPoint(0.0, 0.0, 0.0, 3.5, 0.0),
            PathPoint(1.0, 0.0, 0.0, 3.5, 1.0),
            PathPoint(2.0, 1.0, 0.0, 3.5, 2.0),
        ]
        steer, _, _, wheel_angle = pure_pursuit_steering(
            path, 0, 0.0, 0.0, 0.0, 5.0, 2.85,
            math.radians(70.0), fixed_lookahead_m=2.0,
        )
        self.assertGreater(wheel_angle, 0.0)
        self.assertGreater(steer, 0.0)

    def test_pure_pursuit_target_to_left_turns_left(self):
        path = [
            PathPoint(0.0, 0.0, 0.0, 3.5, 0.0),
            PathPoint(1.0, 0.0, 0.0, 3.5, 1.0),
            PathPoint(2.0, -1.0, 0.0, 3.5, 2.0),
        ]
        steer, _, _, wheel_angle = pure_pursuit_steering(
            path, 0, 0.0, 0.0, 0.0, 5.0, 2.85,
            math.radians(70.0), fixed_lookahead_m=2.0,
        )
        self.assertLess(wheel_angle, 0.0)
        self.assertLess(steer, 0.0)

    def test_stanley_positive_right_cte_commands_left(self):
        steer, wheel_angle = stanley_steering(
            front_cte_m=0.5,
            heading_error_rad=0.0,
            speed_mps=5.0,
            gain=1.0,
            max_wheel_steer_rad=math.radians(70.0),
            softening=1.0,
        )
        self.assertLess(wheel_angle, 0.0)
        self.assertLess(steer, 0.0)

    def test_stanley_output_obeys_configured_command_limit(self):
        steer, _ = stanley_steering(
            front_cte_m=10.0,
            heading_error_rad=0.0,
            speed_mps=0.0,
            gain=1.0,
            max_wheel_steer_rad=math.radians(70.0),
            softening=1.0,
        )
        self.assertLessEqual(abs(steer), 0.35)


if __name__ == "__main__":
    unittest.main()
