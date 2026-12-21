"""Live winding current and encoder speed on the two UV displays in Lumi Lab."""

from collections import deque
from functools import lru_cache
from math import isfinite

from kinetica.plugin import component, field
from screens import png, present

WIDTH, HEIGHT = 400, 210
DURATION = 3.0
CYAN = bytes((38, 235, 240))
AMBER = bytes((255, 148, 44))
WHITE = bytes((186, 219, 240))
MUTED = bytes((95, 143, 168))
DARK = bytes((4, 13, 22))
# Five columns of seven pixels, least significant bit at the top.
FONT = {
    "0": (62, 81, 73, 69, 62),
    "1": (0, 66, 127, 64, 0),
    "2": (66, 97, 81, 73, 70),
    "3": (33, 65, 69, 75, 49),
    "4": (24, 20, 18, 127, 16),
    "5": (39, 69, 69, 69, 57),
    "6": (60, 74, 73, 73, 48),
    "7": (1, 113, 9, 5, 3),
    "8": (54, 73, 73, 73, 54),
    "9": (6, 73, 73, 41, 30),
    "+": (8, 8, 62, 8, 8),
    "-": (8, 8, 8, 8, 8),
    ".": (0, 96, 96, 0, 0),
    "L": (127, 64, 64, 64, 64),
    "R": (127, 9, 25, 41, 70),
    "P": (127, 9, 9, 9, 6),
    "M": (127, 2, 12, 2, 127),
    "m": (124, 4, 24, 4, 120),
    "A": (126, 9, 9, 9, 126),
    "s": (72, 84, 84, 84, 32),
    " ": (0, 0, 0, 0, 0),
}


def bar(buf, x, y, w, h, rgb):
    row = rgb * w
    i = (y * WIDTH + x) * 3
    for _ in range(h):
        buf[i : i + len(row)] = row
        i += WIDTH * 3


def text(buf, x, y, value, rgb, scale=2):
    for char in value:
        for i, col in enumerate(FONT[char]):
            for j in range(7):
                if col & (1 << j):
                    bar(buf, x + i * scale, y + j * scale, scale, scale, rgb)
        x += scale * 6


@lru_cache(maxsize=2)
def background(side):
    buf = bytearray(DARK * WIDTH * HEIGHT)
    for x in range(14, 389, 31):
        bar(buf, x, 44, 1, 151, bytes((14, 39, 55)))
    for y in range(47, 196, 12):
        bar(buf, 14, y, 373, 1, bytes((14, 39, 55)))
    for y in (83, 167):
        bar(buf, 14, y, 373, 1, bytes((42, 78, 96)))
    bar(buf, 14, 120, 373, 2, bytes((26, 53, 68)))
    text(buf, 14, 10, side, WHITE, 4)
    text(buf, 142, 14, "mA", CYAN, 2)
    text(buf, 289, 14, "RPM", AMBER, 2)
    text(buf, 356, 14, "3s", MUTED, 2)
    return bytes(buf)


def render(side, samples):
    buf = bytearray(background(side))
    now, amps, rpm = samples[-1] if samples else (0.0, None, None)
    for column, centre, color, value, x0 in ((1, 83, CYAN, amps, 42), (2, 167, AMBER, rpm, 187)):
        label = f"{value:+.0f}" if value is not None else "--"
        text(buf, x0 + (5 - len(label)) * 18, 10, label, color, 3)
        peak = max((abs(row[column]) for row in samples if row[column] is not None), default=0.0)
        scale = next((s for s in (10, 25, 50, 100, 250, 500, 1000, 2000, 5000) if s >= peak), 5000)
        text(buf, 15, centre - 36, "+" + str(scale), MUTED, 1)
        prev = None
        for row in samples:
            if row[column] is None:
                prev = None
                continue
            x = 386 - round((now - row[0]) * 372 / DURATION)
            y = centre - round(max(-1.0, min(1.0, row[column] / scale)) * 32)
            if prev:
                px, py = prev
                bar(buf, px, py - 1, max(1, x - px), 3, color)
                bar(buf, x - 1, min(y, py) - 1, 3, abs(y - py) + 3, color)
            prev = x, y
        if prev:
            bar(buf, prev[0] - 3, prev[1] - 3, 7, 7, WHITE)
    stride = WIDTH * 3
    raw = b"".join(b"\0" + buf[i : i + stride] for i in range(0, len(buf), stride))
    return png(WIDTH, HEIGHT, raw)


@component(
    label="Осциллограф мотора",
    help="Бирюзовая линия показывает ток обмотки в мА, оранжевая — обороты в минуту по энкодеру. Окно 3 секунды.",
)
class MotorScope:
    ammeter = field(ref="current", label="Ток обмотки")
    encoder = field(ref="encoder", label="Энкодер колеса")
    right = field(False, label="Правый экран")

    def start(self):
        self.side = "R" if self.right else "L"
        self.screen = f"scope-{self.side}.png"
        self.cpr = 4 * self.encoder.lines if self.encoder else 0
        self.samples = deque()
        self.previous = None
        self.time = 0.0
        self.refresh = 0.04 if self.right else 0.0

    def tick(self, dt):
        if dt <= 0:
            return
        self.time += dt
        current = self.ammeter.current if self.ammeter and not self.ammeter.problem else None
        ma = 1000 * current if current is not None and isfinite(current) else None
        count = self.encoder.count if self.encoder and not self.encoder.problem else None
        rpm = None
        if self.cpr and count is not None and self.previous is not None:
            rpm = 60 * (count - self.previous) / (self.cpr * dt)
        self.previous = count
        self.samples.append((self.time, ma, rpm))
        while self.samples[0][0] < self.time - DURATION:
            self.samples.popleft()
        if self.time >= self.refresh:
            self.refresh = self.time + 0.08
            present(self.screen, render(self.side, self.samples))

    def stop(self):
        present(self.screen)
