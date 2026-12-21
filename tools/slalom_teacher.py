"""Scalar reference for the training targets in train_slalom_brain.sample."""
from math import cos, pi


def teacher_drive(ring, state):
    """Use exactly the same clipped observation and two output axes as the student."""
    error, distance, speed, final = state
    error *= 1.6
    distance *= .65
    speed *= .55
    direction = (distance > 0) - (distance < 0)
    obstacle = max(value * max(0., cos(i*pi/18 - error))**6
                   for i, value in enumerate(ring))
    turn = max(-.85, min(.85, 2.8*error))
    drive = min(.51, max(0., abs(distance)*1.2 - .45*speed*direction)) if final else .43
    drive *= direction * max(0., cos(error))**6 * (1. - .82*abs(turn))
    drive *= 1. - .34*max(0., min(1., (obstacle - .54)/.33))
    return .96*drive/.55, turn/.92
