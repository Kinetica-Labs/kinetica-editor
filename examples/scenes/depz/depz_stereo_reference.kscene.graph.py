"""Stereo visual odometry and a virtual route reference above an independent LQR."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class StereoReference(Balance):
    def build(self):
        super().build()
        self.node("front", "stereo", "DEPZ · Передняя", id=23, object=83, x=-100, y=-475,
                  depth_preview=True)
        self.node("pose", "code", "Поза по стерео", id=25, file="pose.py", x=280, y=-490)
        self.node("route", "code", "Задание · маршрут", id=26, file="reference.py",
                  x=720, y=-670, paths=True, pinned=True)
        self.node("marker", "cube", "Виртуальная цель", id=16, object=16, x=1160, y=-670)
        self.node("pilot", "code", "Ход и поворот", id=17, file="pilot.py", x=1160, y=-350)
        self.node("trace", "body", "Факт · только след", id=18, object=73, x=-120, y=-735,
                  hidden=["out0", "out1"], pinned=True)
        self.connect("front.camera", "pose.front")
        for port in ("x_m", "z_m", "yaw"):
            self.connect("pose." + port, "route." + port)
        self.connect("route.marker", "marker.position")
        for port in ("bearing", "range_m"):
            self.connect("route." + port, "pilot." + port)
        for port in ("age_s", "clearance_m"):
            self.connect("pose." + port, "pilot." + port)
        for port in ("throttle", "turn"):
            self.connect("pilot." + port, "balance." + port)


graph = StereoReference()
