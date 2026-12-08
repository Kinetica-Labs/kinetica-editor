"""CLASS_NAME - a component of the scene's objects («+ Добавить компонент → Новый скрипт…» made this file; plugin.py
beside it only imports it). Like a script on a game object: at ▶ one of it is made for each object that has it.

start() - once at ▶ (setup), tick(dt) - every frame (update), stop() - at Стоп. self.object is the object it is on; the
tree reaches the rest: self.object.children, .parent_object, .descendants("joint"), .find("Имя"). The fields below are
its numbers in the inspector, each @button a button there. tick answers commands: {object: {"target": angle}} for a joint's servo. Save the file: the
plugin restarts within a second; print() goes to the editor's API console.
"""
import math

from kinetica.plugin import button, component, field


@component(label="LABEL")
class CLASS_NAME:
    """Swings the first joint under its object to and fro - replace it with yours."""
    amplitude = field(0.5, unit="рад", range=(0.0, 1.5), label="Размах")
    period = field(2.0, unit="с", range=(0.2, 10.0), label="Период")

    def start(self):
        joints = self.object.descendants("joint")
        self.joint = joints[0] if joints else None
        self.time = 0.0

    def tick(self, dt):
        self.time += dt
        if self.joint is None:
            return {}
        return {self.joint: {"target": self.amplitude * math.sin(2 * math.pi * self.time / self.period)}}

    def stop(self):
        pass

    @button("Какой сустав?")
    def which(self):  # a press on the card: here with the object's values, in Пуск on the running one
        joints = self.object.descendants("joint")
        print(f"«{self.object.name}» качает {joints[0].name if joints else 'ничего: под ним нет сустава'}")
