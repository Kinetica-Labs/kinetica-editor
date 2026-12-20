"""In-process binding for the IMU heading regulator. No scene, device access or clock of its own."""
import ctypes as ct
import math
import os


class _Memory(ct.Structure):
    _fields_ = [("previous", ct.c_double), ("target", ct.c_double), ("request", ct.c_double),
                ("rate", ct.c_double), ("error", ct.c_double), ("ready", ct.c_int)]


class HeadingControl:
    """One controller per robot. Angles in radians, scale in radians per second at full stick."""

    def __init__(self, library, mode, scale):
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError("Expected a positive finite yaw rate")
        self._mode = ("direct", "rate", "course").index(mode)
        self._scale = scale
        self._step = ct.CDLL(os.path.abspath(library)).ke_heading_step
        self._step.argtypes = [ct.POINTER(_Memory), ct.c_int] + [ct.c_double] * 9
        self._step.restype = ct.c_double
        self.reset()

    def reset(self):
        self.state = _Memory()

    def command(self, throttle, turn, attitude, pitch, dt):
        """Pass a body quaternion (w, x, y, z) and simulation dt. Positive turn goes from +X to +Z."""
        w, x, y, z = attitude
        return self._step(ct.byref(self.state), self._mode, self._scale, throttle, turn, w, x, y, z, pitch, dt)
