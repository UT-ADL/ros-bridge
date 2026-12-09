"""The speed control against a vehicle that does with its pedals what the control was told, and one that does not."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'carla_ackermann_control'))
from speed_control import SpeedControl, at  # noqa: E402  pylint: disable=wrong-import-position

STEP, COASTING, THROTTLE = 0.05, ((0.0, 0.0), (10.0, -0.3)), ((0.0, 4.0), (10.0, 3.5))


def drive(control, commands, speed=0.0, weaker=1.0, brake_deceleration=8.0, placed=None, drag=0.0):
    """[(seconds, target speed, acceleration)] driven through; the speeds, accelerations and pedals of every step."""

    speeds, accelerations, pedals, brake, now = [], [], [], 0.0, 0.0
    for seconds, target, commanded in commands:
        for _ in range(int(round(seconds / STEP))):
            if placed is not None and abs(now - placed[0]) < STEP / 2:
                speed = placed[1]
            throttle, brake, _, _ = control.pedals(target, commanded, speed, 0.0, STEP, brake)
            acceleration = at(COASTING, speed) - drag * speed + throttle * at(THROTTLE, speed) * weaker - brake * brake_deceleration
            if speed <= 0.0 and acceleration < 0.0:
                acceleration = 0.0
            speed = max(0.0, speed + acceleration * STEP)
            now += STEP
            speeds.append(speed)
            accelerations.append(acceleration)
            pedals.append((throttle, brake))
    return speeds, accelerations, pedals


def control(**values):
    return SpeedControl(coasting=COASTING, throttle_acceleration=THROTTLE, **values)


class TestSpeedControl(unittest.TestCase):

    def test_the_commanded_acceleration_to_the_commanded_speed_without_overshoot(self):
        speeds, accelerations, _ = drive(control(), [(15.0, 10.0, 1.5)])
        self.assertAlmostEqual(max(accelerations), 1.5, places=2)
        self.assertAlmostEqual(speeds[int(4.0 / STEP)], 6.0 - 1.5 * 0.375, delta=0.15)   # 1.5 m/s^2, come to over 0.75 s
        self.assertLess(max(speeds), 10.05)
        self.assertAlmostEqual(speeds[-1], 10.0, delta=0.05)

    def test_a_stop_at_the_commanded_deceleration_and_a_hold_that_comes_on_softly(self):
        speeds, accelerations, pedals = drive(control(), [(10.0, 0.0, -2.0)], speed=10.0)
        self.assertAlmostEqual(min(accelerations), -2.0, places=2)   # not the vehicle's hardest braking
        self.assertEqual(speeds[-1], 0.0)
        self.assertAlmostEqual(pedals[-1][1], 0.5)
        brakes = [brake for _, brake in pedals]
        self.assertLessEqual(max(b - a for a, b in zip(brakes, brakes[1:])), 0.05 + 1e-9)

    def test_no_named_acceleration_is_the_default_one(self):
        speeds, accelerations, _ = drive(control(default_acceleration=0.8, default_deceleration=1.2), [(3.0, 10.0, 0.0), (3.0, 0.0, 0.0)])
        self.assertAlmostEqual(max(accelerations), 0.8, places=2)
        self.assertAlmostEqual(min(acceleration for speed, acceleration in zip(speeds, accelerations) if speed > 0.2), -1.2, places=2)

    def test_a_speed_given_from_outside_moves_no_brake(self):
        # standing with a route, then put at 11 m/s as a scenario begins: the pedal stays on the throttle
        _, _, pedals = drive(control(), [(4.0, 11.0, 1.0)], placed=(1.0, 11.0))
        self.assertEqual(max(brake for _, brake in pedals), 0.0)

    def test_a_vehicle_weaker_than_the_map_still_settles_on_the_commanded_speed(self):
        speeds, _, _ = drive(control(), [(30.0, 10.0, 1.0)], weaker=0.7)
        self.assertAlmostEqual(speeds[-1], 10.0, delta=0.05)
        self.assertLess(max(speeds), 10.2)   # what the integral holds as the reference arrives
        self.assertGreater(speeds[int(8.0 / STEP)], 7.0)   # and on the way it keeps to the commanded acceleration, of which it would make 0.7

    def test_a_vehicle_never_measured_is_driven_to_the_commanded_speed(self):
        # an engine that drags ten times what the picture says, as the Lexus asset's does: 2.6 m/s^2 at 7 m/s, which
        # is within what the integral may make up
        speeds, _, _ = drive(control(), [(30.0, 7.0, 1.0), (15.0, 3.0, -1.0), (10.0, 0.0, -2.0)], drag=0.37)
        self.assertAlmostEqual(speeds[int(30.0 / STEP) - 1], 7.0, delta=0.1)
        self.assertLess(max(speeds), 7.2)
        self.assertAlmostEqual(speeds[int(45.0 / STEP) - 1], 3.0, delta=0.1)
        self.assertEqual(speeds[-1], 0.0)

    def test_a_vehicle_as_measured_is_on_the_reference_and_the_integral_stays_empty(self):
        speed_control = control()
        drive(speed_control, [(15.0, 10.0, 1.5), (5.0, 3.0, -2.0)])
        self.assertAlmostEqual(speed_control.integral, 0.0, delta=0.02)

    def test_the_wanted_acceleration_comes_on_as_the_real_car_s_pedals_do(self):
        _, accelerations, _ = drive(control(), [(3.0, 10.0, 2.0)])
        self.assertAlmostEqual(max(b - a for a, b in zip(accelerations, accelerations[1:])) / STEP, 2.0, delta=0.3)
        _, accelerations, _ = drive(control(), [(3.0, 0.0, -4.0)], speed=12.0)
        self.assertAlmostEqual(min(b - a for a, b in zip(accelerations, accelerations[1:])) / STEP, -6.0, delta=0.5)

    def test_a_value_by_speed_is_held_beyond_the_table(self):
        self.assertEqual([at(COASTING, speed) for speed in (-1.0, 0.0, 5.0, 10.0, 20.0)], [0.0, 0.0, -0.15, -0.3, -0.3])


if __name__ == '__main__':
    unittest.main()
