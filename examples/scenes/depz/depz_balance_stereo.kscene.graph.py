"""Reuse the balance assembly, replace range sensing with two rectified eyes."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class StereoSlalom(Balance):
    def build(self):
        super().build()
        self.node("body", "body", "Корпус", id=18, x=490, y=-625,
                  object=73, hidden=["out1"], pinned=True)
        self.node("eyes", "stereo", "DEPZ · 75°", id=23, x=0, y=-370,
                  object=83, depth_preview=True)
        self.node("nav", "code", "Стереонавигация", id=17, x=1040, y=-340, file="navigate.py")
        self.connect("fusion.wheel", "nav.wheel")
        self.connect("fusion.pitch", "nav.pitch")
        self.connect("eyes.camera", "nav.camera")
        self.connect("imu.bodyOrientation", "nav.attitude")
        self.connect("nav.throttle", "balance.throttle")
        self.connect("nav.turn", "balance.turn")


graph = StereoSlalom()
