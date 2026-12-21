"""Two controllers for the same two-wheel scene. Run only as trusted Python."""
import kinetica as ke


class Balance(ke.Graph):
    def build(self):
        self.node("imu", "imu", "IMU корпуса", id=1, x=0, y=0, object=80,
                  hidden=["out0"], pinned=True)
        for index, side, label, y in ((2, "left", "Л", 220), (4, "right", "П", 355)):
            self.node(side, "encoder", f"Энкодер {label}", id=index, x=0, y=y,
                      object=78 if side == "left" else 79, hidden=["out0", "out1"])
            self.node(side + "_count", "counter", f"Счётчик {label}", id=index + 1, x=350, y=y)
            self.connect(side + ".abz", side + "_count.abz")

        self.node("fusion", "code", "Оценка состояния", id=6, x=745, y=52, file="fusion.py")
        self.connect("imu.accel", "fusion.accel")
        self.connect("imu.gyro", "fusion.gyro")
        self.connect("left_count.count", "fusion.left")
        self.connect("right_count.count", "fusion.right")
        self.node("balance", "code", "Контроллер баланса", id=7, x=1560, y=5, file="balance.py")
        for port in ("pitch", "pitch_rate", "wheel", "wheel_rate"):
            self.connect("fusion." + port, "balance." + port)
        self.node("drive_l", "joint", "Привод Л", id=8, x=1950, y=-5, object=76)
        self.node("drive_r", "joint", "Привод П", id=9, x=1950, y=160, object=77)
        self.connect("balance.left_speed", "drive_l.angularSpeed")
        self.connect("balance.right_speed", "drive_r.angularSpeed")


class Hold(Balance):
    def build(self):
        super().build()
        self.node("zero", "generator", "Стоять · 0", id=10, x=1130, y=-12,
                  generator={"wave": "constant", "signal": "value", "axis": "y", "amplitude": 0,
                             "frequency_hz": 1, "bias": 0, "phase_deg": 0, "delay_s": 0})
        self.connect("zero.value", "balance.throttle")
        self.connect("zero.value", "balance.turn")


class Slalom(Balance):
    def build(self):
        super().build()
        self.node("body", "body", "Корпус", id=18, x=1560, y=-370,
                  object=73, hidden=["out1"], pinned=True)
        self.node("lidar", "lidar", "Лидар RPLIDAR A1", id=23, x=0, y=515, object=82, ray_mode="live")
        self.node("floor", "groundFilter", "Фильтр пола", id=24, x=540, y=515,
                  pivot_height_m=0.85, tolerance_m=0.03, pinned=True)
        self.connect("lidar.scan", "floor.scan")
        self.connect("imu.bodyOrientation", "floor.bodyOrientation")
        self.node("gps", "gnss", "GNSS · центр оси", id=14, x=350, y=-410, object=81)
        self.node("goal", "body", "Куб-цель", id=16, x=350, y=-255, object=16, hidden=["out1"])
        self.node("nav", "code", "Наведение на куб", id=17, x=1050, y=-370, file="navigate.py")
        self.connect("gps.position", "nav.fix")
        self.connect("goal.position", "nav.goal")
        self.connect("floor.obstacles", "nav.scan")
        self.connect("imu.bodyOrientation", "nav.attitude")
        self.connect("nav.throttle", "balance.throttle")
        self.connect("nav.turn", "balance.turn")


graph = Slalom()
