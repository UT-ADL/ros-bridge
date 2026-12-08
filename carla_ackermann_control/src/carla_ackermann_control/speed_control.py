#!/usr/bin/env python
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
"""
The pedals for a commanded speed and acceleration, with no ROS in it.

An Ackermann command is a speed to reach and the acceleration to reach it with. The wanted acceleration is the speed
error times a gain, held within the commanded acceleration: far from the target that is the commanded acceleration
itself, near it the speed settles without overshoot. It changes no faster than the real car's pedals are moved. The
pedals follow from that acceleration through what the vehicle does with them, measured: with both released it coasts,
full throttle adds an acceleration to that, each by speed, and full brake takes one. The vehicle's measured
acceleration is not used, so a speed the vehicle is given from outside, or the noise of a differenced speed, moves no
pedal.
"""


def clip(value, low, high):
    return max(low, min(high, value))


def at(table, speed):
    """The value at a speed of [(speed, value)] in rising order of speed, held beyond its ends."""

    if speed <= table[0][0]:
        return table[0][1]
    for (low, value), (high, next_value) in zip(table, table[1:]):
        if speed <= high:
            return value + (next_value - value) * (speed - low) / (high - low)
    return table[-1][1]


class SpeedControl:

    def __init__(self, speed_gain=2.0, integral_gain=0.5, integral_limit=1.0, integral_band=0.5,
                 coasting=((0.0, -0.1), (15.0, -0.5)), throttle_acceleration=((0.0, 4.0),), brake_deceleration=8.0,
                 default_acceleration=1.0, default_deceleration=1.0, throttle_jerk=2.0, brake_jerk=6.0,
                 stopped_speed=0.1, hold_brake=0.5, hold_brake_rate=1.0):
        """
        :param speed_gain: 1/s, wanted acceleration per m/s of speed error
        :param integral_gain: 1/s^2, what the wanted acceleration gains per m/s of error held a second, near the target
        :param integral_limit: m/s^2 the integral stays within: it only makes up for what the vehicle's picture has wrong
        :param integral_band: m/s of speed error within which the integral is at work
        :param coasting: [(m/s, m/s^2)], the vehicle's acceleration with both pedals released on the flat, by speed
        :param throttle_acceleration: [(m/s, m/s^2)], what full throttle adds to coasting, by speed
        :param brake_deceleration: m/s^2 that full brake takes from coasting
        :param default_acceleration: m/s^2 toward a higher speed when the command names none
        :param default_deceleration: m/s^2 toward a lower speed when the command names none
        :param throttle_jerk: m/s^3 the wanted acceleration rises by at most while the throttle makes it
        :param brake_jerk: m/s^3 it falls by at most, and rises by while the brake is on
        :param stopped_speed: m/s under which a vehicle commanded to stand is held
        :param hold_brake: brake pedal that holds it
        :param hold_brake_rate: 1/s the holding brake comes on with
        """
        self.speed_gain, self.integral_gain, self.integral_limit, self.integral_band = speed_gain, integral_gain, integral_limit, integral_band
        self.coasting, self.throttle_acceleration = sorted(map(tuple, coasting)), sorted(map(tuple, throttle_acceleration))
        self.brake_deceleration = brake_deceleration
        self.default_acceleration, self.default_deceleration = default_acceleration, default_deceleration
        self.throttle_jerk, self.brake_jerk = throttle_jerk, brake_jerk
        self.stopped_speed, self.hold_brake, self.hold_brake_rate = stopped_speed, hold_brake, hold_brake_rate
        self.integral = 0.0
        self.wanted = 0.0

    def pedals(self, target_speed, acceleration, speed, slope, time_step, last_brake=0.0):
        """
        :param target_speed: m/s commanded, not negative
        :param acceleration: m/s^2 commanded: positive to speed up with, negative to slow down with, the other default
        :param speed: m/s of the vehicle now, not negative
        :param slope: m/s^2 the road adds to the vehicle's acceleration, negative uphill
        :param time_step: s since the call before
        :param last_brake: the brake pedal of the call before, which a holding brake comes on from
        :return: (throttle, brake, wanted acceleration, status)
        """
        if target_speed <= self.stopped_speed and speed <= self.stopped_speed:
            self.integral = 0.0
            self.wanted = 0.0
            return 0.0, min(self.hold_brake, last_brake + self.hold_brake_rate * time_step), 0.0, 'standing'

        coasting = at(self.coasting, speed) + slope
        error = target_speed - speed
        if target_speed <= self.stopped_speed:
            self.integral = 0.0
        elif abs(error) < self.integral_band:
            self.integral = clip(self.integral + self.integral_gain * error * time_step, -self.integral_limit, self.integral_limit)
        wanted = clip(self.speed_gain * error + self.integral,
                      -(-acceleration if acceleration < 0.0 else self.default_deceleration),
                      acceleration if acceleration > 0.0 else self.default_acceleration)
        # no faster than the pedals of the real car are moved: the throttle slower than the brake
        rise = (self.throttle_jerk if self.wanted >= coasting else self.brake_jerk) * time_step
        self.wanted = wanted = clip(wanted, self.wanted - self.brake_jerk * time_step, self.wanted + rise)
        if wanted >= coasting:
            throttle = clip((wanted - coasting) / at(self.throttle_acceleration, speed), 0.0, 1.0)
            return throttle, 0.0, wanted, 'accelerating' if throttle > 0.0 else 'coasting'
        return 0.0, clip((coasting - wanted) / self.brake_deceleration, 0.0, 1.0), wanted, 'braking'
