"""Rebuild the depth-only driving graph with a separate feedback and observation path."""
from pathlib import Path

import kinetica as ke
from kinetica.node_worker import signature


def code(file):
    """The standalone core needs port declarations. Read annotations without executing Code."""
    spec = signature((Path(__file__).with_suffix("") / file).read_text(encoding="utf-8"))
    return dict(file=file, inputs=spec["names"], channels=spec["channels"],
                outputs=spec["outputs"], returns=spec["returns"], roles=spec.get("roles", {}))


class DepthGuard(ke.Graph):
    def build(self):
        self.node("camera", "stereo", "DEPZ · передняя", id=24, object=24,
                  x=0, y=-360, depth_preview=True)
        self.node("pilot", "code", "Глубина · CNN", id=17, **code("pilot.py"), x=405, y=-360,
                  properties={"purpose": "Предложить ход и поворот по глубине и маске одного кадра."})
        self.connect("camera.camera", "pilot.camera")
        self.node("guard", "code", "Проверка глубины", id=25, **code("guard.py"), x=920, y=-360,
                  properties={"purpose": "При потере глубины или близкой преграде вернуть обе команды к нулю."})
        for key in ("forward", "steer", "age_ms", "valid_pct", "ahead_mm"):
            self.connect("pilot." + key, "guard." + key)

        self.node("imu", "imu", "IMU корпуса", id=1, object=9, x=0, y=0, hidden=["out0"])
        for i, side, label, y in ((2, "left", "Л", 220), (3, "right", "П", 380)):
            self.node(side, "encoder", "Энкодер " + label, id=i, object=i+5,
                      x=0, y=y, hidden=["out0", "out1"])
            self.node(side + "_count", "counter", "Счётчик " + label, id=i+5, x=405, y=y)
            self.connect(side + ".abz", side + "_count.abz")
        self.node("state", "code", "Оценка · EKF", id=22, **code("fusion.py"), x=920, y=140)
        for key in ("accel", "gyro"):
            self.connect("imu." + key, "state." + key)
        for side in ("left", "right"):
            self.connect(side + "_count.count", "state." + side)

        self.node("control", "code", "Курс и баланс · LQR", id=4, **code("balance.py"), x=1470, y=0)
        for key in ("throttle", "turn"):
            self.connect("guard." + key, "control." + key)
        for key in ("pitch", "pitch_rate", "wheel", "wheel_rate"):
            self.connect("state." + key, "control." + key)
        self.connect("imu.bodyOrientation", "control.attitude")
        for i, side, label, y in ((5, "left", "Л", 0), (6, "right", "П", 160)):
            self.node(side + "_drive", "joint", "Привод " + label, id=i, object=i, x=1960, y=y)
            self.connect("control." + side + "_speed", side + "_drive.angularSpeed")

        # No connection from the measured world position to the policy.
        self.node("trace", "body", "След · наблюдение", id=18, object=2,
                  x=1960, y=-250, hidden=["out1"], pinned=True)


graph = DepthGuard()
