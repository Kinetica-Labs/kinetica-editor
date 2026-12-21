"""Front stereo navigation with a GNSS fix, a waypoint and a rear stereo monitor."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class GpsSlalom(Balance):
    def build(self):
        super().build()
        self.node("body", "body", "Корпус", id=18, x=-175, y=-650,
                  object=73, hidden=["out1"], pinned=True)
        self.node("eyes", "stereo", "DEPZ · Передняя", id=23, x=0, y=-365,
                  object=83, depth_preview=True)
        self.node("rear", "stereo", "DEPZ · Задняя", id=24, x=-350, y=-365,
                  object=84, depth_preview=True)
        self.node("gps", "gnss", "GPS · ось колёс", id=14, x=495, y=-540, object=81)
        self.node("goal", "body", "Куб · заданная точка", id=16, x=495, y=-372,
                  object=16, hidden=["out1"])
        self.node("nav", "code", "К цели · GPS + стерео", id=17, x=1040, y=-402,
                  file="navigate.py")
        self.connect("gps.position", "nav.fix")
        self.connect("goal.position", "nav.goal")
        self.connect("eyes.camera", "nav.camera")
        self.connect("imu.bodyOrientation", "nav.attitude")
        self.connect("nav.throttle", "balance.throttle")
        self.connect("nav.turn", "balance.turn")


graph = GpsSlalom()
