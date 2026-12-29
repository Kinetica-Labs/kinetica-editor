"""A continuous camera move, cued by the mission and tracking the simulated actors."""

import itertools
import math
import subprocess


def blend(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


def camera(t, positions, event):
    def follow(actor, offset, focus=(0, 0, 0), height=None):
        base = list(positions[actor])
        if height is not None:
            base[1] = height
        return [a + b for a, b in zip(base, offset)], [
            a + b for a, b in zip(base, focus)
        ]

    h = follow("Husky", (1.18, 0.65, 1.35), (0, 0.21, 0), 0.26)
    keys = [
        (0, follow("Husky", (0.76, 0.59, 1.45), (0, 0.29, 0.09), 0.26)),
        (3.5, h),
        (6, follow("Husky", (0.63, 0.48, 1.55), (0, 0.15, 0), 0.26)),
        (10, follow("E58", (0.54, 0.26, 0.93), (-0.21, 0.09, 0))),
    ]
    launch = event.get("launch")
    if launch is not None:
        keys.extend(
            [
                (max(10, launch), keys[-1][1]),
                (launch + 3.8, follow("E58", (0.53, 0.14, 0.61))),
                (launch + 7.5, follow("E58", (0.85, 0.37, 0.21))),
                (launch + 11.8, follow("E58", (1.38, 1.05, 1.38), (-0.23, -0.16, 0))),
            ]
        )
    clear = event.get("clear")
    if clear is not None:
        while keys[-1][0] > clear:
            keys.pop()
        keys.extend(
            [
                (clear, follow("E58", (1.38, 1.05, 1.38), (-0.23, -0.16, 0))),
                (clear + 1.4, ([1.5, 4.0, 3.4], [0.9, 0.76, -0.72])),
                (clear + 3, follow("Go2", (0.38, 0.30, 1.37), (0.12, -0.03, 0), 0.74)),
                (clear + 5.5, follow("Go2", (0.84, 0.35, 0.95), (0.08, 0, 0), 0.74)),
                (clear + 9.2, follow("Go2", (0.18, 0.12, 1.10), (0.12, 0, 0), 0.74)),
                (clear + 12.4, follow("Go2", (-0.53, 0.54, 1.23), (0.08, 0, 0), 0.74)),
                (clear + 14.8, follow("Lumi", (0.57, 0.28, 0.51), (0, 0.10, 0), 0.05)),
                (clear + 16.5, follow("Lumi", (0.27, 0.17, 0.48), (0, 0.09, 0), 0.05)),
                (clear + 20, ([1.67, 4.58, 8.45], [0.65, 0.35, 0.22])),
                (clear + 24, ([0.24, 5.80, 9.4], [0.5, 0.35, 0.22])),
            ]
        )
    for (start, a), (end, b) in itertools.pairwise(keys):
        if t < end:
            u = (t - start) / (end - start)
            return [blend(x, y, u * u * (3 - 2 * u)) for x, y in zip(a, b)]
    return keys[-1][1]


def encoder(path, fps):
    return subprocess.Popen(
        [
            "ffmpeg",
            "-nostdin",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "image2pipe",
            "-framerate",
            str(fps),
            "-vcodec",
            "png",
            "-i",
            "pipe:0",
            "-vf",
            "pad=ceil(iw/2)*2:ceil(ih/2)*2",
            "-c:v",
            "libx264",
            "-crf",
            "15",
            "-preset",
            "veryfast",
            "-pix_fmt",
            "yuv420p",
            "-threads",
            "2",
            "-g",
            str(fps),
            "-movflags",
            "+frag_keyframe+empty_moov+default_base_moof",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )


class YardDirector:
    """Cut on mission events. Only the operator reads body positions, never the pilots."""

    def __init__(self):
        self.through = None
        self.shot = None
        self.layers = None
        self.cuts = []
        self.track = {}
        self.last = None

    def frame(self, ed, t, positions, event):
        # Dampen footfall and rotor vibration on the dolly. Mounted eyes stay rigid.
        dt = max(0, t - self.last) if self.last is not None else 0
        for name, point in positions.items():
            if self.last is None or t <= self.last or dt > 0.5:
                self.track[name] = point
            else:
                rate = 9 if name == "Go2" else 15
                self.track[name] = blend(
                    self.track[name], point, 1 - math.exp(-rate * dt)
                )
        self.last = t
        label, sensor, framing = self.compose(t, event)
        if sensor != self.through:
            ed.view_through(camera=sensor)
            self.through = sensor
        if framing:
            eye, target = framing
            ed.view_look(eye=eye, target=target)
        layers = self.shot_layers(t, event, sensor)
        if layers != self.layers:
            ed.view_debug(**layers)
        if self.shot != label or layers != self.layers:
            self.cuts.append(
                {"time": t, "shot": label, "sensor": sensor, "layers": layers}
            )
            self.layers = layers
            self.shot = label

    @staticmethod
    def shot_layers(t, event, sensor):
        # Leave both on-board views clean. Cue inserts from the measured handoff.
        layers = {"colliders": False, "contacts": False, "sensors": False, "stride": 17}
        if sensor:
            return layers
        launch, clear = event.get("launch"), event.get("clear")
        if event.get("lumi") is not None:
            if 5.0 <= t - event["lumi"] < 7.0:
                layers.update(colliders=True, contacts=True)
        elif clear is not None:
            if 1.9 <= t - clear < 3.95:
                layers.update(colliders=True, contacts=True, sensors=True)
            elif 7.5 <= t - clear < 9.55:
                layers.update(contacts=True)
        elif launch is not None:
            if 1.8 <= t - launch < 3.15:
                layers.update(sensors=True)
        elif event.get("bypass"):
            if 9.2 <= t < 11.2:
                layers.update(colliders=True, contacts=True)
        elif 3.5 <= t < 5.4:
            layers.update(colliders=True, contacts=True)
        return layers

    def compose(self, t, event):
        def dolly(label, name, offset, focus, move, progress, height=None):
            base = list(self.track[name])
            if height is not None:
                base[1] = height
            u = max(0, min(1, progress))
            shift = blend(offset, move, u * u * (3 - 2 * u))
            return (
                label,
                0,
                (
                    [a + b for a, b in zip(base, shift)],
                    [a + b for a, b in zip(base, focus)],
                ),
            )

        launch, clear = event.get("launch"), event.get("clear")
        if event.get("lumi") is not None:
            # Lumi waits until the last hand-off. Start with his eyes, drop to
            # wheel height, reveal the full lane, then keep the stop unbroken.
            w = t - event["lumi"]
            if w < 3.8:
                return dolly("Люми · старт", "Lumi", (0.57, 0.18, 0.42),
                             (0, 0.105, 0), (0.56, 0.215, 0.51), w / 3.8, 0.05)
            if w < 7.8:
                return dolly("Люми · баланс", "Lumi", (-0.09, 0.055, 0.69),
                             (0, 0.105, 0), (-0.33, 0.035, 0.60), (w - 3.8) / 4, 0.05)
            if w < 12.4:
                return dolly("Люми · маршрут", "Lumi", (-0.87, 0.86, 0.18),
                             (0.39, 0.025, 0.13), (-0.48, 1.57, 0.86), (w - 7.8) / 4.6, 0.05)
            if w < 17.4:
                return dolly("Люми · погоня", "Lumi", (0.63, 0.16, 0.42),
                             (0, 0.10, 0), (0.15, 0.11, 0.68), (w - 12.4) / 5, 0.05)
            if w < 23.2:
                return dolly("Люми · финиш", "Lumi", (0.93, 0.55, 0.56),
                             (0.08, 0.07, 0.026), (0.50, 0.25, 0.62), (w - 17.4) / 5.8, 0.05)
            return dolly("Терминал", "Go2", (-6.7, 3.52, 5.0),
                         (-2.8, -0.37, 2.67), (-8.6, 5.37, 6.15), (w - 23.2) / 3.1, 0.79)
        if clear is not None:
            w = t - clear
            if w < 1.1:
                return "E58 · FPV", 4031, None
            if w < 4.4:
                return dolly(
                    "Переход",
                    "Go2",
                    (0.77, 0.34, 1.49),
                    (0.10, -0.1, 0),
                    (-0.23, 0.1, 1.22),
                    (w - 1.1) / 3.3,
                    0.74,
                )
            if w < 6.4:
                return "Go2 · взгляд", 2059, None
            if w < 10.3:
                return dolly(
                    "Ступени",
                    "Go2",
                    (0.81, 0.06, 1.06),
                    (0.09, -0.06, 0),
                    (0.05, 0.24, 1.14),
                    (w - 6.4) / 3.9,
                    0.77,
                )
            if event.get("bypass") and 10.3 <= w < 13.0:
                return dolly("Последняя ступень", "Go2", (0.1, -0.10, 1.0),
                             (0, -0.12, 0), (-0.34, -0.02, 1.09), (w - 10.3) / 2.7, 0.79)
            if w < 13.8 or event.get("bypass"):
                return dolly(
                    "Цель",
                    "Go2",
                    (-0.86, 0.56, 1.39),
                    (0.18, -0.04, 0),
                    (-0.43, 0.31, 1.21),
                    (w - 13) / 4.5 if event.get("bypass") else (w - 10.3) / 3.5,
                    0.79,
                )
            if w < 16.1 and "Lumi" in self.track:
                return dolly(
                    "Баланс",
                    "Lumi",
                    (0.58, 0.27, 0.51),
                    (0, 0.10, 0),
                    (0.31, 0.17, 0.53),
                    (w - 13.8) / 2.3,
                    0.05,
                )
            return dolly(
                "Терминал",
                "Go2",
                (-7.04, 2.86, 4.16),
                (-2.30, -0.37, 2.68),
                (-8.67, 4.92, 5.65),
                (w - 16.1) / 3.0,
                0.79,
            )
        if launch is not None and t - launch > 1.25:
            w = t - launch
            if w > 5.4:
                return dolly(
                    "Ожидание",
                    "Husky",
                    (0.63, 1.59, 2.83),
                    (0.25, 0.50, 0),
                    (0.25, 1.29, 3.14),
                    (w - 5.4) / 3.0,
                    0.27,
                )
            if w > 3.2:
                return "E58 · FPV", 4031, None
            return dolly(
                "Взлёт",
                "E58",
                (0.56, 0.31, 0.87),
                (-0.08, -0.03, 0),
                (0.10, 0.08, 0.74),
                (w - 1.25) / 1.95,
            )
        if t < 2.8:
            return dolly(
                "Экипаж",
                "Husky",
                (1.12, 0.72, 1.62),
                (0, 0.10 if event.get("bypass") else 0.24, 0),
                (0.82, 0.56, 1.47) if event.get("bypass") else (0.66, 0.48, 1.16),
                t / 2.8,
                0.27,
            )
        if event.get("bypass"):
            if t < 5.0:
                return "E58 · палуба", 4031, None
            if t < 8.0:
                return dolly("Разгон", "Husky", (0.04, 0.12, 1.55),
                             (0.01, 0.064, 0), (-0.72, 0.035, 1.43), (t - 5) / 3, 0.27)
            if t < 13.8:
                # Keep the crate and both approach lanes visible as the chassis turns.
                u = (t - 8) / 5.8
                return "Объезд", 0, (blend((-5.42, 4.65, -0.1), (-3.50, 4.94, -0.38), u),
                                      blend((-4.58, 0.26, -1.82), (-3.72, 0.26, -1.77), u))
            if t < 17.7:
                return dolly("Выход из поворота", "Husky", (1.13, 0.29, 1.28),
                             (0, 0.065, 0), (-0.26, 0.09, 1.48), (t - 13.8) / 3.9, 0.27)
            if t < 21.4:
                return dolly("Стыковка", "Husky", (1.58, 1.41, 1.73),
                             (0.50, 0.17, 0), (0.82, 0.65, 1.36), (t - 17.7) / 3.7, 0.27)
            return dolly("Подъём Go2", "Husky", (0.36, 0.52, 1.20),
                         (0, 0.34, 0), (0.16, 0.36, 1.1), (t - 21.4) / 3.7, 0.27)
        if t < 5.6:
            return dolly(
                "Разгон",
                "Husky",
                (0.83, 0.06, 1.20),
                (0.14, 0.05, 0),
                (-0.20, -0.06, 1.48),
                (t - 2.8) / 2.8,
                0.27,
            )
        if t < 7.6:
            return "E58 · палуба", 4031, None
        if t < 10:
            return dolly(
                "Стыковка",
                "Husky",
                (1.44, 1.39, 1.88),
                (0.43, 0.12, 0),
                (0.37, 0.84, 1.62),
                (t - 7.6) / 2.4,
                0.27,
            )
        return dolly(
            "Подъём Go2",
            "Husky",
            (0.53, 0.65, 1.03),
            (0.04, 0.34, 0),
            (0.16, 0.46, 1.20),
            (t - 10) / 3.0,
            0.27,
        )
