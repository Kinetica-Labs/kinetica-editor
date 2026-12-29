"""Make a screening copy with upper titles and synthetic mechanical Foley from the verified take."""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

from check import verify
from director import YardDirector, camera
from yard import OUT, ROOT


def foley(report, file):
    import numpy as np
    from scipy.io import wavfile
    from scipy.signal import butter, sosfilt

    rate = 32000
    rng = np.random.default_rng(58)
    cues = report["stages"][-1]
    rows = report["trace"]
    samples = np.array([row["t"] for row in rows])
    t = np.arange(round(rate * samples[-1])) / rate
    if report.get("dock"):
        operator = YardDirector()
        eyes = []
        for row in rows:
            operator.track = row["positions"]
            stamp = row["t"]
            event = {"bypass": report.get("detour", False)}
            for key in ("launch", "clear", "lumi"):
                if cues.get(key) is not None and stamp >= cues[key]:
                    event[key] = cues[key]
            _, sensor, framing = operator.compose(stamp, event)
            eyes.append(
                framing[0]
                if framing
                else operator.track["E58" if sensor == 4031 else "Go2"]
            )
        eyes = np.array(eyes)
    else:
        eyes = np.array([camera(row["t"], row["positions"], cues)[0] for row in rows])

    def noise(lo, hi):
        filt = butter(2, [lo, hi], fs=rate, btype="bandpass", output="sos")
        sound = sosfilt(filt, rng.normal(size=len(t)))
        return sound / sound.std()

    def motion(name):
        xyz = np.array([row["positions"][name] for row in rows])
        speed = np.linalg.norm(np.gradient(xyz, samples, axis=0), axis=1)
        distance = np.linalg.norm(xyz - eyes, axis=1)
        return np.interp(t, samples, speed), np.interp(t, samples, 1 / (0.7 + distance))

    def motor(freq):
        return np.sin(2 * np.pi / rate * np.cumsum(freq))

    sound = 0.012 * noise(42, 190) + 0.003 * noise(450, 3700)
    speed, gain = motion("Husky")
    sound += (
        gain
        * np.minimum(speed * 2, 1)
        * (
            0.08 * noise(65, 240)
            + 0.09 * motor(61 + 145 * speed)
            + 0.025 * motor(510 + 350 * speed)
        )
    )
    speed, gain = motion("E58")
    power = np.clip((t - cues["launch"]) / 1.2, 0, 1)
    spin = (0.25 + 0.75 * power) * (166 + speed * 17 + 1.8 * np.sin(13 * t))
    air = 0.066 * noise(130, 760) + 0.018 * noise(1400, 5200)
    sound += (
        gain
        * power
        * (
            air
            + 0.07 * motor(spin)
            + 0.052 * motor(spin * 2.027)
            + 0.03 * motor(spin * 3.96)
        )
    )
    speed, gain = motion("Go2")
    # Trigger the stair take's synthesized taps on changes of support, with a
    # short per-foot refractory period for contact chatter.
    if report.get("dock") and "support" in rows[0]:
        step = np.zeros_like(t)
        previous, last = set(), {}
        envelope = np.exp(-np.arange(rate // 10) / (rate * 0.016))
        for row in rows:
            now = set(row["support"])
            for foot in now - previous:
                when = row["t"]
                if when <= cues["clear"] or when - last.get(foot, 0) < 0.12:
                    continue
                last[foot] = when
                start = round(when * rate)
                segment = step[start : start + len(envelope)]
                np.maximum(segment, envelope[: len(segment)], out=segment)
            previous = now
    else:
        step = np.exp(-13 * np.mod(np.cumsum(speed) / (rate * 0.126), 1))
    tap = 0.23 * noise(110, 300) + 0.08 * noise(1000, 4600)
    sound += (
        gain
        * (t > cues["clear"])
        * np.minimum(speed * 3, 1)
        * (step * tap + 0.026 * motor(720 + 120 * step))
    )
    if report.get("detour"):
        speed, gain = motion("Lumi")
        roll = np.minimum(1, speed / 0.16)
        sound += gain * roll * (0.059 * noise(97, 360) + 0.022 * noise(820, 1750)
                                + 0.039 * motor(136 + 400 * speed)
                                + 0.012 * motor(540 + 700 * speed))
    sound *= np.clip(t / 0.5, 0, 1) * np.clip((samples[-1] - t) / 1.5, 0, 1)
    wavfile.write(file, rate, (np.tanh(sound * 2.8) * 31000).astype("<i2"))


def titles(report, blind, file):
    cues = report["stages"][-1]
    launch, clear = cues["launch"], cues["clear"]
    end = report["trace"][-1]["t"]
    header = """[Script Info]
ScriptType: v4.00+
PlayResX: 1280
PlayResY: 720
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Base,Lato,25,&H00F5F7F7,&H00FFFFFF,&H00000000,&H00000000,0,0,0,0,100,100,0,0,1,0,0,4,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""

    def stamp(value):
        minutes, cs = divmod(round(value * 100), 6000)
        return f"{minutes // 60}:{minutes % 60:02}:{cs // 100:02}.{cs % 100:02}"

    def line(start, stop, x, y, fmt, text):
        return f"Dialogue: 0,{stamp(start)},{stamp(stop)},Base,,0,0,0,,{{\\pos({x},{y}){fmt}}}{text}\n"

    if report.get("dock"):
        cuts = report["cuts"]
        if not {2059, 4031}.issubset({cut["sensor"] for cut in cuts}):
            raise ValueError("Missing on-board shot")
        header += line(0, end, 108, 53, r"\b900\fs25\fsp3", "KINETICA")
        header += line(
            0, end, 278, 53, r"\fs20\fsp3\c&HCABBB0&", "/   DEPZ    TERMINAL"
        )
        detour = report.get("detour", False)
        sources = {
            4031: "E58    /    FPV",
            2059: "Go2    /    ПЕРЕДНЯЯ КАМЕРА",
            0: "ФИЗИЧЕСКАЯ СИМУЛЯЦИЯ" if detour else "СИМУЛЯЦИЯ",
        }
        for i, cut in enumerate(cuts):
            start = cut["time"]
            stop = cuts[i + 1]["time"] if i + 1 < len(cuts) else end
            source = sources[cut["sensor"]]
            layers = cut.get("layers", {})
            labels = [
                label
                for key, label in (
                    ("colliders", "КОЛЛАЙДЕРЫ"),
                    ("contacts", "КОНТАКТЫ"),
                    ("sensors", "ЛИДАРЫ"),
                )
                if layers.get(key)
            ]
            if labels:
                source = "   /   ".join(labels)
            header += line(
                start, stop, 1228, 53, r"\an6\b700\fs20\fsp2\c&H8AE7FF&", source
            )
        file.write_text(header)
        return
    header += line(0, end, 108, 53, r"\b900\fs25\fsp3", "KINETICA")
    header += line(0, end, 270, 53, r"\fs19\fsp3\c&HAC9E91&", "/    DEPZ     TERMINAL")
    header += line(
        0, end, 1230, 53, r"\an6\fs18\fsp2\c&HAC9E91&", "СИМУЛЯЦИЯ    /    ОДИН ДУБЛЬ"
    )
    parts = [
        (
            0,
            "HUSKY",
            "Два пассажира",
            "Go2 лежит на крыше  •  дрон перед ней",
        ),
        (
            launch,
            "E58",
            "Взлёт с крыши Husky",
            "Стоянка подтверждена  •  стабилизация по IMU и RTK",
        ),
        (
            launch + 4,
            "E58",
            "Разведка прохода",
            "Лидар проверяет эстакаду  •  Go2 ждёт сигнала",
        ),
        (
            clear,
            "GO2",
            "Выход на маршрут",
            f"{cues['scans']} скана подтвердили участок  •  сход с крыши к оранжевому кубу",
        ),
        (
            clear + 13.6,
            "LUMI",
            "Баланс на двух колёсах",
            "Удержание позиции  •  обратная связь по IMU",
        ),
        (
            clear + 18.5,
            "DEPZ",
            "Конец маршрута",
            "Контроль положения  •  последние две секунды заезда",
        ),
    ]
    for i, (start, name, label, info) in enumerate(parts):
        stop = parts[i + 1][0] if i + 1 < len(parts) else end
        header += line(
            start,
            stop,
            50,
            666,
            r"\fad(220,170)\b900\fs23\fsp2\c&H5ED5FF&",
            f"0{i + 1}   /   {name}",
        )
        header += line(start, stop, 275, 649, r"\fad(220,170)\fs29\b700", label)
        header += line(start, stop, 275, 683, r"\fad(220,170)\fs21\c&HCDC0B2&", info)
    for second in range(int(end)):
        header += line(
            second,
            second + 1,
            1230,
            666,
            r"\an6\fnDejaVu Sans Mono\fs21\c&HCDC0B2&",
            f"T + {second:02d} с",
        )
    # Repeat the same measured interval for both takes on a shared metric axis.
    import numpy as np

    stop = end + 7
    header += line(end, stop, 108, 53, r"\b900\fs25\fsp3", "KINETICA")
    header += line(
        end, stop, 270, 53, r"\fs19\fsp3\c&HAC9E91&", "/    DEPZ     TERMINAL"
    )
    header += line(
        end,
        stop,
        1230,
        53,
        r"\an6\fs18\fsp2\c&HAC9E91&",
        "КОНТРОЛЬНЫЙ ОПЫТ    /    ДВА ЗАЕЗДА",
    )
    header += line(
        end, stop, 68, 174, r"\b900\fs49", "Что будет, если отключить лидар дрона?"
    )
    header += line(
        end,
        stop,
        70,
        233,
        r"\fs27\c&HCDC0B2&",
        "Смещение Go2 от места ожидания на машине после остановки, м",
    )
    for data, y, label, colour in [
        (report, 350, "С лидаром", "83EBAC"),
        (blind, 490, "Без лидара", "5ED5FF"),
    ]:
        header += line(end, stop, 70, y, r"\b700\fs28", label)
        series = np.array(
            [[row["t"], *row["positions"]["Go2"][::2]] for row in data["trace"]]
        )
        window = np.arange(20, 30.01, 0.1)
        path = np.array([np.interp(window, series[:, 0], c) for c in series[:, 1:].T])
        distances = np.linalg.norm(path - path[:, :1], axis=0)
        for idx, distance in enumerate(distances):
            start = end + idx * 0.045
            until = start + 0.045 if idx < 100 else stop
            fmt = r"\an7\p1\c&H" + colour + "&"
            width = max(1, round(distance * 150))
            header += line(
                start, until, 280, y - 6, fmt, f"m 0 0 l {width} 0 {width} 12 0 12"
            )
            value = f"{distance:.2f} м".replace(".", ",")
            header += line(
                start, until, 1200, y, r"\an6\b700\fs34\c&H" + colour + "&", value
            )
            if data is report:
                header += line(
                    start,
                    until,
                    70,
                    633,
                    r"\fs24\c&HCDC0B2&",
                    f"Время симуляции   {window[idx]:.1f} с".replace(".", ","),
                )
    header += line(
        end + 4.5,
        stop,
        1200,
        633,
        r"\an6\b700\fs24",
        "Без сканов Go2 осталась на крыше",
    )
    file.write_text(header)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    variant = parser.add_mutually_exclusive_group()
    variant.add_argument("--stairs", action="store_true")
    variant.add_argument("--detour", action="store_true")
    args = parser.parse_args()
    stairs = args.stairs or args.detour
    name = "Detour" if args.detour else "Stairs" if stairs else "Terminal"
    report = json.loads((OUT / f"{name}.json").read_text())
    verify(report)
    blind = None
    if not stairs:
        blind = json.loads((OUT / "blind.json").read_text())
        verify(blind, True)
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        titles(report, blind, folder / "titles.ass")
        foley(report, folder / "yard.wav")
        filters = (
            "[0:v]scale=1280:506:flags=lanczos,setsar=1,pad=1280:720:0:106:0x0b1118,"
            "eq=gamma=1.08:saturation=1.05,tpad=stop_mode=add:stop_duration=7:color=0x0b1118,ass=titles.ass[frame];[frame][1:v]overlay=50:29"
        )
        if stairs:
            end = report["trace"][-1]["t"]
            filters = (
                "[0:v]scale=1280:506:force_original_aspect_ratio=decrease:flags=lanczos,setsar=1,"
                "eq=gamma=1.10:saturation=1.07,pad=1280:720:(ow-iw)/2:(oh-ih)/2:0x080e14,"
                "ass=titles.ass[frame];[frame][1:v]overlay=50:29,"
                f"fade=in:d=0.4,fade=out:st={end - 0.7}:d=0.7"
            )
        subprocess.run(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-i",
                OUT / f"{name}.mp4",
                "-i",
                ROOT / "resources/icons/kinetica-48.png",
                "-i",
                "yard.wav",
                "-filter_complex_threads",
                "1",
                "-filter_complex",
                filters,
                "-map",
                "2:a",
                "-c:v",
                "libx264",
                "-threads",
                "3",
                "-preset",
                "veryfast",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-af",
                "alimiter=limit=0.88:level=0" if stairs else "apad=pad_dur=7",
                "-c:a",
                "aac",
                "-b:a",
                "160k",
                "-movflags",
                "+faststart",
                OUT / f"DEPZ-{name}.mp4",
            ],
            cwd=folder,
            check=True,
        )


if __name__ == "__main__":
    main()
