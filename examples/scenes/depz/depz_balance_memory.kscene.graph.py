"""Follow a local mission using the front stereo rig, IMU and wheel encoders."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class MemorySlalom(Balance):
    def build(self):
        super().build()
        # Viewer-only truth trace. Both ports hidden, no connection to any controller.
        self.node("trace", "body", "Факт · только след", id=18, x=-205, y=-149,
                  object=73, hidden=["out0", "out1"], pinned=True)
        self.node("front", "stereo", "DEPZ · Передняя", id=23, x=-45, y=-537,
                  object=83, depth_preview=True)
        self.node("odom", "code", "Колёса + IMU", id=25, x=730, y=-230, file="odometry.py")
        self.node("nav", "code", "Стереоодометрия · маршрут", id=17, x=1165, y=-605,
                  file="navigate.py", paths=True, pinned=True)
        self.connect("fusion.wheel", "odom.wheel")
        self.connect("fusion.pitch", "odom.pitch")
        self.connect("imu.bodyOrientation", "odom.attitude")
        self.connect("front.camera", "nav.front")
        self.connect("imu.bodyOrientation", "nav.attitude")
        self.connect("odom.x_m", "nav.odom_x")
        self.connect("odom.z_m", "nav.odom_z")
        self.connect("nav.throttle", "balance.throttle")
        self.connect("nav.turn", "balance.turn")


graph = MemorySlalom()
