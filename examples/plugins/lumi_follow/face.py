"""Lumi display. Rasterize the face in screen coordinates; present changed frames to the UV material."""

from functools import lru_cache
from math import cos, exp, hypot, sin

from kinetica.plugin import button, component, field
from lumi_follow import robots
from screens import png, present

W, H = 480, 252
DARK = bytes((4, 10, 17))


def ink(d):
    # Distance in pixels to a luminous stroke, including its optical halo.
    light = min(1.0, max(0.0, 0.5 - d / 1.45))
    halo = 0.74 * exp(-max(d, 0.0) / 5.2) + 0.26 * exp(-max(d, 0.0) / 12.0)
    return bytes(
        (
            min(255, round(4 + 9 * halo + 167 * light)),
            min(255, round(10 + 99 * halo + 146 * light)),
            min(255, round(17 + 147 * halo + 110 * light)),
        )
    )


LUT = [ink(i / 4) for i in range(-8, 161)]


@lru_cache(maxsize=96)
def eye(opening, joy):
    """A rounded vertical eye morphs into a line or a smiling arc."""
    radius = 6 + 17 * opening / 10
    half = 27 * opening / 10
    span = 21 * (1 - opening / 10) + 7 * joy / 10
    rows = []
    for y in range(-88, 89):
        row = []
        for x in range(73):
            dy = y + (12 - 22 * (min(1, x / max(span, 1))) ** 2) * joy / 10
            d = hypot(max(0.0, x - span), max(0.0, abs(dy) - half)) - radius
            row.append(LUT[min(160, max(-8, round(d * 4))) + 8])
        rows.append(b"".join(row[:0:-1] + row))
    return rows


def frame(dx, dy, opening, joy, wink):
    left = eye(0 if wink else opening, joy)
    right = eye(opening, joy)
    blank = b"\0" + DARK * W
    margin = (W - 202 - 145) // 2
    pad = b"\0" + DARK * (margin + dx)
    end = DARK * (W - margin - dx - 202 - 145)
    top = (H - len(left)) // 2 + dy
    middle = DARK * (202 - 145)
    rows = [blank * top]
    rows.extend(pad + a + middle + b + end for a, b in zip(left, right))
    rows.append(blank * (H - top - len(left)))
    return png(W, H, b"".join(rows))


REST = (0, 0, 10, 0, False)


def show(pose):
    present("display.png", frame(*pose))


@component(
    label="Дисплей · мимика", help="Переводит взгляд к цели, моргает и улыбается. Кнопки работают во время симуляции."
)
class Face:
    interval = field(3.7, unit="с", range=(1.0, 12.0), label="Интервал моргания")

    def start(self):
        self.t = self.next_frame = self.dx = 0.0
        self.pose = None
        self.event = ("", -10.0)
        self.triggered = False

    def trigger(self, kind):
        if hasattr(self, "t"):
            self.event = (kind, self.t)
        else:
            show({"smile": (0, 0, 0, 10, False), "wink": (0, 0, 10, 0, True), "blink": REST}[kind])

    @button("Улыбнуться")
    def smile(self):
        self.trigger("smile")

    @button("Подмигнуть")
    def wink(self):
        self.trigger("wink")

    @button("Моргнуть")
    def blink(self):
        self.trigger("blink")

    def tick(self, dt):
        self.t += dt
        if self.t < self.next_frame:
            return
        self.next_frame = self.t + 0.032
        car = robots[0][0] if robots else None
        # The gaze leads the neck servo. Let the eyes centre when the base aligns.
        desired = 0.0
        if car and car.goal and self.t > 1.25:
            dx, dz = car.goal[0] - car.x, car.goal[2] - car.z
            yaw = car.yaw + car.head
            desired = 39 * (dx * cos(yaw) - dz * sin(yaw)) / max(0.125, hypot(dx, dz))
            if hypot(dx, dz) > 0.16:
                self.triggered = False
            if car.holding and not self.triggered and self.t > 2:
                self.triggered = True
                self.trigger("smile")
        self.dx += 0.35 * (desired - self.dx)
        event, start = self.event
        age = self.t - start
        blink = min(1.0, abs((self.t + 0.85) % self.interval - 0.16) / 0.133)
        if event == "blink" and age < 0.34:
            blink = min(1.0, abs(age - 0.15) / 0.14)
        wink = event == "wink" and age < 0.46
        joy = 0.0
        if event == "smile" and age < 1.65:
            joy = max(0.0, min(1.0, age / 0.19, (1.65 - age) / 0.23))
        elif self.t % 13.0 < 1.5 and self.t >= 13.0:
            phase = self.t % 13.0
            joy = min(1.0, phase / 0.22, (1.5 - phase) / 0.22)
        pose = (round(self.dx), round(-6 * joy), round(10 * blink * (1 - joy)), round(10 * joy), wink)
        if pose != self.pose:
            show(pose)
            self.pose = pose

    def stop(self):
        present("display.png")
