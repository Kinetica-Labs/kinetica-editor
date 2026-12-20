"""A stereo policy proposes the stick. A separate stop interlock protects the LQR."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class StereoBrain(Balance):
    def build(self):
        super().build()
        self.node("front", "stereo", "DEPZ · Передняя", id=23, object=83, x=-80, y=-520,
                  depth_preview=True)
        self.node("pose", "code", "Стерео + курс IMU", id=25, file="pose.py", x=260, y=-650)
        self.node("route", "code", "Маршрут и память грани", id=26, file="reference.py",
                  x=620, y=-820, paths=True, pinned=True)
        self.node("marker", "cube", "Виртуальная цель", id=16, object=16, x=980, y=-755)
        self.node("pilot", "code", "Пилот · CNN + GRU + MLP", id=17, file="pilot.py", x=980, y=-345)
        self.node("stop", "code", "Контроль остановки", id=27, file="stop.py", x=1340, y=-350)
        self.node("trace", "body", "Факт · только след", id=18, object=73, x=-80, y=-755,
                  hidden=["out0", "out1"], pinned=True)
        self.connect("front.camera", "pose.front")
        self.connect("imu.bodyOrientation", "pose.attitude")
        self.connect("front.camera", "pilot.camera")
        self.connect("pose.proximity", "pilot.proximity")
        for port in ("x_m", "z_m", "yaw", "edge_a", "edge_b"):
            self.connect("pose." + port, "route." + port)
        self.connect("route.marker", "marker.position")
        for port in ("bearing", "range_m", "seen", "to_face_m", "lateral_m", "course", "offset_m"):
            self.connect("route." + port, "pilot." + port)
        for port in ("speed_mps", "pitch"):
            self.connect("fusion." + port, "pilot." + port)
        for port in ("age_s", "clearance_m"):
            self.connect("pose." + port, "stop." + port)
        for port in ("throttle", "turn"):
            self.connect("pilot." + port, "stop." + port)
            self.connect("stop." + port, "balance." + port)


graph = StereoBrain()
