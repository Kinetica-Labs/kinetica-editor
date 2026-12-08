"""Encoder-only position and speed control for one leg of the round trip."""
import math

FRAMES_PER_UPDATE = 2
SETTLE_FRAMES = 48
TURN_FRAMES = 18
CONTROL_LIMIT = 360


def clamp(value, limit):
    return max(-limit, min(value, limit))


class Leg:
    """Move each wheel to an encoder target and confirm a stable stop."""

    def __init__(self, target, current, side_tolerance=75, wheel_tolerance=125):
        self.target = target
        self.previous = current
        self.integral = [0.0] * 4
        self.quiet = 0
        self.updates = 0
        self.side_tolerance = side_tolerance
        self.wheel_tolerance = wheel_tolerance

    def update(self, current, elapsed):
        errors = [goal - count for goal, count in zip(self.target, current)]
        deltas = [count - old for count, old in zip(current, self.previous)]
        self.previous = current
        self.updates += 1
        # Each side has slightly different front and rear wheel radii. Use its
        # mean travel and make sure each wheel is nearly stationary before stopping.
        sides = [(errors[0] + errors[1]) / 2, (errors[2] + errors[3]) / 2]
        stopped = (max(map(abs, sides)) <= self.side_tolerance
                   and max(map(abs, errors)) <= self.wheel_tolerance
                   and max(map(abs, deltas)) <= 4)
        self.quiet = self.quiet + 1 if stopped else 0
        if self.quiet >= 4:
            return [0.0] * 4, errors, True
        duties = []
        for index, (error, delta) in enumerate(zip(errors, deltas)):
            speed = clamp(6.0 * error, 4700.0)
            velocity_error = speed - delta / elapsed
            if abs(error) <= 5:
                self.integral[index] = 0
            else:
                self.integral[index] = clamp(self.integral[index] + velocity_error * elapsed, 12000)
            feedforward = 0.16 * math.tanh(speed / 180) + speed / 26000
            duties.append(clamp(feedforward + velocity_error * 0.000045
                                + self.integral[index] * 0.000017, 0.48))
        return duties, errors, False
