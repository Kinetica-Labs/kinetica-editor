"""Typed adapters for Sprint graph nodes. The native library is supplied by the editor worker."""
import ctypes as ct
import os


def _function(library, name, args):
    function = getattr(ct.CDLL(os.path.abspath(library)), name)
    function.argtypes = args
    function.restype = ct.c_int
    return function


class _AxleState(ct.Structure):
    _fields_ = [(name, ct.c_double) for name in
                "elapsed rest_y rest_z bias pitch rate wheel speed pp pb bb".split()] + [("zero", ct.c_int64)]


class _Estimate(ct.Structure):
    _fields_ = [(name, ct.c_double) for name in "pitch pitch_rate wheel wheel_rate speed_mps".split()]


class AxleObserver:
    def __init__(self, library, method):
        self._filter = ("complementary", "kalman", "ekf").index(method)
        self.state = _AxleState()
        self._step = _function(library, "ke_axle_step", [ct.POINTER(_AxleState), ct.c_int] +
                               [ct.c_double]*4 + [ct.c_int64, ct.c_double, ct.POINTER(_Estimate)])

    def step(self, accel, gyro, ticks, dt):
        if not -(1 << 63) <= ticks < (1 << 63):
            raise OverflowError("Encoder sum outside int64")
        x, y, z = accel
        out = _Estimate()
        if not self._step(ct.byref(self.state), self._filter, x, y, z, gyro[0], ticks, dt, ct.byref(out)):
            raise ValueError("Invalid observer configuration")
        return out.pitch, out.pitch_rate, out.wheel, out.wheel_rate, out.speed_mps


class _BalanceState(ct.Structure):
    _fields_ = [(name, ct.c_double) for name in ("target", "travel", "steer")]


class _Rates(ct.Structure):
    _fields_ = [("left", ct.c_double), ("right", ct.c_double)]


class BalanceControl:
    def __init__(self, library, linear, angular):
        self._linear, self._angular = linear, angular
        self.state = _BalanceState()
        self._step = _function(library, "ke_balance_step", [ct.POINTER(_BalanceState)] +
                               [ct.c_double]*9 + [ct.POINTER(_Rates)])

    def __call__(self, throttle, turn, pitch, pitch_rate, wheel, wheel_rate, *, dt):
        out = _Rates()
        if not self._step(ct.byref(self.state), self._linear, self._angular, throttle, turn,
                          pitch, pitch_rate, wheel, wheel_rate, dt, ct.byref(out)):
            raise ValueError("Invalid balance configuration")
        return out.left, out.right


class StereoPilot:
    """Keep one immutable parameter buffer per node. Each frame owns its outputs."""

    def __init__(self, library, layers):
        import numpy as np

        self._weights = np.concatenate([a.ravel() for pair in layers for a in pair]).astype(np.float32, copy=False)
        f32 = np.ctypeslib.ndpointer(np.float32, flags=("C_CONTIGUOUS", "ALIGNED"))
        i16 = np.ctypeslib.ndpointer(np.int16, flags=("C_CONTIGUOUS", "ALIGNED"))
        self._pool = _function(library, "ke_sprint_pool", [i16, ct.c_size_t, ct.c_double, ct.c_double, f32, ct.c_size_t])
        self._infer = _function(library, "ke_sprint_infer", [f32, ct.c_size_t]*3)

    def pool(self, disparity, fx, baseline):
        import numpy as np

        if disparity.shape != (256, 512) or disparity.dtype != np.int16:
            raise ValueError("Expected signed Q4 stereo disparity, 512x256")
        disparity = np.require(disparity, requirements=["C", "A"])
        image = np.empty((2, 32, 64), np.float32)
        if not self._pool(disparity, disparity.size, fx, baseline, image, image.size):
            raise ValueError("Invalid stereo calibration or dimensions")
        return image

    def forward(self, image):
        import numpy as np

        if image.shape != (2, 32, 64):
            raise ValueError("Expected normalized depth and support, 2x32x64")
        image = np.require(image, dtype=np.float32, requirements=["C", "A"])
        output = np.empty(5730, np.float32)
        if not self._infer(image, image.size, self._weights, self._weights.size, output, output.size):
            raise ValueError("Invalid Sprint tensors or non-finite prediction")
        conv1, conv2, features, hidden, code, stick = np.split(output, (4096, 5632, 5696, 5720, 5728))
        return conv1.reshape(8, 16, 32), conv2.reshape(12, 8, 16), features, hidden, code, stick
