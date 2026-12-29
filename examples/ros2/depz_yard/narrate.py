"""Add an optional Russian commentary to the stair film using a local Piper voice."""

import argparse
import json
import subprocess
import tempfile
import wave
from pathlib import Path

from check import verify
from yard import OUT


def commentary(report):
    starts = {cut["shot"]: cut["time"] for cut in reversed(report["cuts"])}
    if report.get("detour"):
        return [
            (0.4, "Четыре робота. Их движение рассчитывает физический движок Кинетика."),
            (5.2, "На крыше едут двое."),
            (starts["Объезд"], "Прямой путь закрыт. Объезд по карте построил планировщик Нав два."),
            (14.2, "Оба пассажира держатся на крыше за счёт трения."),
            (18.0, "Впереди лестница. Здесь машина остановится."),
            (21.7, "Собака встаёт. Дрон готов к взлёту."),
            (25.0, "Голубые линии показывают лучи лидара."),
            (report["crossing"] - 1.0, "Смотрите на стык. Одна лапа на площадке, другая ещё на крыше."),
            (33.6, "Красные точки под лапами показывают, где робот касается ступеней."),
            (39.1, "Осталось добраться до оранжевой метки."),
            (starts["Люми · старт"], "Сигнал получен. Теперь очередь Люми."),
            (starts["Люми · баланс"] + 0.2, "Два колеса. Чтобы устоять, приходится всё время подруливать."),
            (55.0, "От старта до цели чуть больше трёх метров."),
            (59.3, "Гироскоп измеряет, как быстро меняется наклон."),
            (63.6, "Люми тормозит и удерживает равновесие."),
            (starts["Терминал"] + 0.15, "Все четверо у цели."),
        ]
    return [
        (0.55, "Четыре робота. Один заезд."),
        (starts["Разгон"], "Красные точки показывают контакты."),
        (starts["E58 · палуба"] + 0.2, "С борта дрона уже виден край площадки."),
        (starts["Подъём Go2"], "Машина встала. Пора подняться."),
        (starts["Взлёт"] + 0.15, "Дрон взлетает. Голубые линии — лучи лидара."),
        (report["crossing"] - 0.55, "Передняя лапа на площадке. Задняя на крыше."),
        (starts["Go2 · взгляд"] + 0.2, "Взгляд глазами робота."),
        (
            starts["Ступени"] + 0.6,
            "Смотрите на лапы. При каждом шаге меняются точки опоры.",
        ),
        (starts["Баланс"], "Люми балансирует на двух колёсах."),
        (starts["Терминал"] + 0.4, "Все четыре робота у своих целей."),
    ]


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument(
        "model",
        type=Path,
        help="Path to a Russian .onnx voice with adjacent .onnx.json",
    )
    args.add_argument("--detour", action="store_true")
    settings = args.parse_args()
    model = settings.model.resolve()
    name = "Detour" if settings.detour else "Stairs"
    report = json.loads((OUT / f"{name}.json").read_text())
    verify(report)
    lines = commentary(report)
    end = report["trace"][-1]["t"]
    with tempfile.TemporaryDirectory() as folder:
        inputs = ["-i", OUT / f"DEPZ-{name}.mp4"]
        subtitles = []
        filters = ["[0:a]volume=0.36[bed]"]
        for i, (start, text) in enumerate(lines, 1):
            path = Path(folder) / f"{i}.wav"
            subprocess.run(
                [
                    "piper",
                    "--model",
                    model,
                    "--length-scale",
                    "0.95",
                    "--sentence-silence",
                    "0.1",
                    "--output-file",
                    path,
                ],
                text=True,
                input=text,
                check=True,
            )
            with wave.open(str(path)) as recording:
                duration = recording.getnframes() / recording.getframerate()
            until = lines[i][0] if i < len(lines) else end
            if until - start <= 0.12:
                raise ValueError(f"Overlapping narration cues near {start:.2f} s")
            rate = max(1, duration / (until - start - 0.12))
            if not 1 <= rate <= 1.3:
                raise ValueError(
                    f"Voice does not fit shot at {start:.2f} s: {rate:.2f}x"
                )
            inputs.extend(["-i", path])
            subtitles.append(
                f"{i}\n{timestamp(start)} --> {timestamp(start + duration / rate)}\n{text}\n\n"
            )
            filters.append(
                f"[{i}:a]aresample=32000,atempo={rate},adelay={round(start * 1000)}[v{i}]"
            )
        voices = "".join(f"[v{i}]" for i in range(1, len(lines) + 1))
        filters.append(
            f"[bed]{voices}amix=inputs={len(lines) + 1}:duration=first:normalize=0,"
            "alimiter=limit=0.90:level=0[narrated]"
        )
        subprocess.run(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                *inputs,
                "-filter_complex_threads",
                "1",
                "-filter_complex",
                ";".join(filters),
                "-map",
                "0:v",
                "-map",
                "[narrated]",
                "-c:v",
                "copy",
                "-c:a",
                "aac",
                "-b:a",
                "160k",
                "-metadata:s:a:0",
                "language=rus",
                "-movflags",
                "+faststart",
                OUT / f"DEPZ-{name}-RU.mp4",
            ],
            check=True,
        )
        # Keep the optional transcript out of players' automatic subtitle search.
        transcripts = OUT / "transcripts"
        transcripts.mkdir(exist_ok=True)
        (transcripts / f"DEPZ-{name}-RU.srt").write_text("".join(subtitles))


def timestamp(t):
    minutes, ms = divmod(round(t * 1000), 60000)
    return f"{minutes // 60:02}:{minutes % 60:02}:{ms // 1000:02},{ms % 1000:03}"


if __name__ == "__main__":
    main()
