#!/usr/bin/env python
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
"""
The pedals for a commanded speed and acceleration, with no ROS in it.

An Ackermann command is a speed to reach and the acceleration to reach it with. A reference speed goes to the
commanded one as the command says: at the commanded acceleration, easing in over the last of it so that it settles
without overshoot, and changing its acceleration no faster than the real car's pedals are moved. That acceleration is
what the pedals are set for, through what the vehicle does with them, measured: with both released it coasts, full
throttle adds an acceleration to that, each by speed, and full brake takes one. A vehicle that does as measured is
then on the reference, and the command is followed as given. One that does not falls off it, and the gap moves the
pedals too - at once, within the commanded acceleration, and by its integral, which is what a vehicle never measured
is driven by. The vehicle's measured acceleration is not used, so a speed the vehicle is given from outside, or the
noise of a differenced speed, moves no pedal.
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

    def __init__(self, speed_gain=2.0, integral_gain=1.0, integral_limit=3.0, reference_lead=1.0, placed_step=1.0,
                 coasting=((0.0, -0.1), (15.0, -0.5)), throttle_acceleration=((0.0, 4.0),), brake_deceleration=8.0,
                 default_acceleration=1.0, default_deceleration=1.0, throttle_jerk=2.0, brake_jerk=6.0,
                 stopped_speed=0.1, hold_brake=0.5, hold_brake_rate=1.0):
        """
        :param speed_gain: 1/s, acceleration per m/s: of the reference toward the commanded speed, and of the vehicle toward the reference
        :param integral_gain: 1/s^2, what the wanted acceleration gains per m/s the vehicle is off the reference for a second
        :param integral_limit: m/s^2 the integral stays within: how wrong the vehicle's picture may be and the speed still be reached
        :param reference_lead: m/s the reference is at most from the vehicle's speed, so a vehicle that cannot follow is not run away from
        :param placed_step: m/s between two calls beyond which the vehicle was given its speed from outside, and the reference starts from it
        :param coasting: [(m/s, m/s^2)], the vehicle's acceleration with both pedals released on the flat, by speed
        :param throttle_acceleration: [(m/s, m/s^2)], what full throttle adds to coasting, by speed
        :param brake_deceleration: m/s^2 that full brake takes from coasting
        :param default_acceleration: m/s^2 toward a higher speed when the command names none
        :param default_deceleration: m/s^2 toward a lower speed when the command names none
        :param throttle_jerk: m/s^3 the reference's acceleration rises by at most while the throttle makes it
        :param brake_jerk: m/s^3 it falls by at most, and rises by while the brake is on
        :param stopped_speed: m/s under which a vehicle commanded to stand is held
        :param hold_brake: brake pedal that holds it
        :param hold_brake_rate: 1/s the holding brake comes on with
        """
        self.speed_gain, self.integral_gain, self.integral_limit = speed_gain, integral_gain, integral_limit
        self.reference_lead, self.placed_step = reference_lead, placed_step
        self.coasting, self.throttle_acceleration = sorted(map(tuple, coasting)), sorted(map(tuple, throttle_acceleration))
        self.brake_deceleration = brake_deceleration
        self.default_acceleration, self.default_deceleration = default_acceleration, default_deceleration
        self.throttle_jerk, self.brake_jerk = throttle_jerk, brake_jerk
        self.stopped_speed, self.hold_brake, self.hold_brake_rate = stopped_speed, hold_brake, hold_brake_rate
        self.integral = 0.0
        self.reference = None      # m/s, where the command has the vehicle now
        self.feedforward = 0.0     # m/s^2 of the reference
        self.speed = 0.0           # m/s of the call before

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
        placed = self.reference is None or abs(speed - self.speed) > self.placed_step
        self.speed = speed
        if target_speed <= self.stopped_speed and speed <= self.stopped_speed:
            self.integral, self.feedforward, self.reference = 0.0, 0.0, 0.0
            return 0.0, min(self.hold_brake, last_brake + self.hold_brake_rate * time_step), 0.0, 'standing'

        coasting = at(self.coasting, speed) + slope
        up = acceleration if acceleration > 0.0 else self.default_acceleration
        down = -acceleration if acceleration < 0.0 else self.default_deceleration
        # the vehicle off the reference: its picture is wrong by that much. The reference is at most reference_lead
        # from it, so one that cannot follow is not run away from
        self.reference = speed if placed else clip(self.reference, speed - self.reference_lead, speed + self.reference_lead)
        error = self.reference - speed
        if target_speed <= self.stopped_speed:
            # a stop is not made longer by what held the speed up: the integral goes as a pedal is let go
            self.integral -= clip(self.integral, -self.brake_jerk * time_step, self.brake_jerk * time_step)
        else:
            self.integral = clip(self.integral + self.integral_gain * error * time_step, -self.integral_limit, self.integral_limit)
        # the reference goes on to the commanded speed at the commanded acceleration, which changes no faster than
        # the pedals of the real car are moved, the throttle slower than the brake
        rise = (self.throttle_jerk if self.feedforward >= coasting else self.brake_jerk) * time_step
        self.feedforward = clip(clip(self.speed_gain * (target_speed - self.reference), -down, up),
                                self.feedforward - self.brake_jerk * time_step, self.feedforward + rise)
        self.reference += self.feedforward * time_step
        wanted = clip(self.feedforward + self.speed_gain * error, -down, up) + self.integral
        if wanted >= coasting:
            throttle = clip((wanted - coasting) / at(self.throttle_acceleration, speed), 0.0, 1.0)
            return throttle, 0.0, wanted, 'accelerating' if throttle > 0.0 else 'coasting'
        return 0.0, clip((coasting - wanted) / self.brake_deceleration, 0.0, 1.0), wanted, 'braking'
