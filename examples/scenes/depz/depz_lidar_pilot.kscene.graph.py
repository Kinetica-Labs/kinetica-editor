"""Compile the sensor-only slalom with a learned local joystick and separate LQR."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class LidarPilot(Balance):
    def build(self):
        super().build()
        self.node("trace", "body", "Факт · только след", id=18, x=0, y=-485,
                  object=73, hidden=["out0", "out1"], pinned=True)
        self.node("lidar", "lidar", "Лидар · 61 луч", id=23, x=0, y=-290,
                  object=82, ray_mode="live")
        self.node("filter", "groundFilter", "Фильтр пола", id=24, x=360, y=-260,
                  pivot_height_m=.85, tolerance_m=.03)
        self.node("odom", "code", "Колёса + IMU", id=25, x=735, y=-225, file="odometry.py")
        self.node("route", "code", "Путь · A* и ориентир", id=26, x=1100, y=-305,
                  file="guidance.py", paths=True, pinned=True)
        self.node("marker", "cube", "Куб-цель", id=16, x=1520, y=-530, object=16)
        self.node("pilot", "code", "Пилот · CNN + GRU", id=17, x=1520, y=-320,
                  file="pilot.py")
        self.connect("lidar.scan", "filter.scan")
        self.connect("imu.bodyOrientation", "filter.bodyOrientation")
        self.connect("filter.obstacles", "pilot.scan")
        self.connect("filter.obstacles", "odom.scan")
        self.connect("filter.obstacles", "route.scan")
        self.connect("fusion.pitch", "route.pitch")
        self.connect("route.marker", "marker.position")
        self.connect("imu.bodyOrientation", "odom.attitude")
        for port in ("wheel", "pitch"):
            self.connect("fusion."+port, "odom."+port)
        for port in ("x_m", "z_m", "yaw"):
            self.connect("odom."+port, "route."+port)
        for port in ("bearing", "distance"):
            self.connect("route."+port, "pilot."+port)
        for port in ("speed_mps", "pitch"):
            self.connect("fusion."+port, "pilot."+port)
        self.connect("pilot.throttle", "balance.throttle")
        self.connect("pilot.turn", "balance.turn")


graph = LidarPilot()
