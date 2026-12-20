"""Visual servoing. Only the cube knows its path. No localization or waypoint input."""
from pathlib import Path
import runpy

Balance = runpy.run_path(str(Path(__file__).with_name("depz_balance_live.kscene.graph.py")))["Balance"]


class VisualChase(Balance):
    def build(self):
        super().build()
        self.node("body", "body", "Корпус", id=18, x=-175, y=-690,
                  object=73, hidden=["out1"], pinned=True)
        self.node("front", "stereo", "DEPZ · Передняя", id=23, x=0, y=-405,
                  object=83, depth_preview=True)
        self.node("rear", "stereo", "DEPZ · Задняя", id=24, x=-350, y=-405,
                  object=84, depth_preview=True)
        self.node("nav", "code", "К кубу · по кадру", id=17, x=1140, y=-375, file="navigate.py")
        self.connect("front.camera", "nav.front")
        self.connect("rear.camera", "nav.rear")
        self.connect("fusion.pitch", "nav.pitch")
        self.connect("nav.throttle", "balance.throttle")
        self.connect("nav.turn", "balance.turn")


graph = VisualChase()
