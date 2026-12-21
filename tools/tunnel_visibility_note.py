"""Render an Obsidian lab note and two figures from a completed visibility sweep."""
import argparse
import json
from pathlib import Path

import numpy as np

from tunnel_visibility import COURSES

NAMES = {"tight": "Узкий тоннель", "demo": "Эска", "clover": "Трилистник",
         "left": "Левый поворот", "long": "Длинная", "narrow": "Сужение", "switchbacks": "Серпантин"}
PILOTS = {"geometry": "Геометрия", "history5": "5 сканов", "history1": "1 скан", "brake": "Торможение"}
NOTE = "Испытания робота — частичная потеря обзора.md"


def condition(config):
    if "sigma_m" in config and len(config) > 1:
        return condition({k: v for k, v in config.items() if k != "sigma_m"})+f' · σ {100*config["sigma_m"]:g} см'
    if "sector_deg" in config and "stride" in config:
        return f'{2*(config["sector_deg"]//(6*config["stride"]))+1} лучей · {config["sector_deg"]}°'
    if "centre_deg" in config:
        return f"Сектор 120° со сдвигом {config['centre_deg']:+d}°"
    if "sector_deg" in config:
        return f'Обзор {config["sector_deg"]}°'
    if "stride" in config:
        count = 2*(30//config["stride"])+1
        return f'{count} {"луч" if count == 31 else "лучей"} · {(count-1)*3*config["stride"]}°'
    if "loss" in config:
        return f'Выпадение {config["loss"]:.0%}'
    if "sigma_m" in config:
        return f'Шум σ = {100*config["sigma_m"]:g} см'
    if "blackout_s" in config:
        return f'Без лидара {config["blackout_s"]:g} с'.replace(".", ",")
    return "Штатный · 180°"


def figures(out, data, labels, passed):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.figure import Figure
    from matplotlib.patches import Polygon

    courses, drivers = data["course"], data["controller"]
    n, m = len(courses), len(drivers)
    seeds = len(data["seed"])
    fg, bg = "#e1ecf5", "#111d2a"
    fig = Figure(figsize=(3.6*n, 1.25+.41*len(labels)), facecolor=bg)
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, n, squeeze=False)[0]
    cmap = LinearSegmentedColormap.from_list("passes", ["#592e38", "#856339", "#087366"])
    for i, ax in enumerate(axes):
        table = passed[:, i].sum(axis=1).T
        ax.imshow(table, cmap=cmap, aspect="auto", vmin=0, vmax=seeds)
        ax.set_title(NAMES[courses[i]], color=fg, weight="bold", pad=12)
        ax.set_xticks(range(m), [PILOTS[d] for d in drivers], fontsize=9)
        ax.set_yticks(range(len(labels)), labels if not i else [], fontsize=10)
        ax.tick_params(colors=fg, top=True, labeltop=True, bottom=False, labelbottom=False, length=0, pad=7)
        for spine in ax.spines.values():
            spine.set_visible(False)
        for y in range(len(labels)):
            ax.axhline(y-.5, lw=2, color=bg)
            for x in range(m):
                ax.text(x, y, f"{int(table[y,x])}/{seeds}", color="white", ha="center", va="center")
        for x in range(m-1):
            ax.axvline(x+.5, lw=2, color=bg)
    fig.subplots_adjust(wspace=.08)
    fig.savefig(out/"lidar-matrix.png", bbox_inches="tight", pad_inches=.2, dpi=170)

    if "history5" not in drivers or not {"rays15", "fov120"} <= set(data["fault"]):
        return False
    fig = Figure(figsize=(4.1*n, 3.2), facecolor=bg)
    FigureCanvasAgg(fig)
    for name, ax in zip(courses, fig.subplots(1, n, squeeze=False)[0]):
        course = COURSES[name][0]
        ts = np.linspace(0., 2*np.pi, 600)
        x, z, u, v = np.array([course.sample(t)[:4] for t in ts]).T
        w = np.array([course.half_width(t) for t in ts])
        for sign, colour in ((course.direction, "#304658"), (-course.direction, bg)):
            edge = np.column_stack((x+sign*w*v, z-sign*w*u))
            ax.add_patch(Polygon(edge, facecolor=colour, edgecolor="#7893a7", linewidth=.65))
        for fault, colour in (("rays15", "#43f2cc"), ("fov120", "#ffab5c")):
            log = out/"trials"/f'{name}-{data["seed"][0]}-{fault}-history5.json'
            rows = np.array(json.loads(log.read_text())["track"], dtype=float)
            ax.plot(*rows[:, 1:3].T, lw=1.8, color=colour)
            ax.scatter(*rows[-1, 1:3], s=35, color=colour, edgecolor=bg, zorder=4)
        ax.scatter(*rows[0, 1:3], marker="D", s=24, color=fg, edgecolor=bg, zorder=5)
        ax.set_title(f"{NAMES[name]}  ·  {course.width:.2f} м".replace(".", ","), color=fg, fontsize=12)
        ax.set_aspect("equal")
        ax.axis("off")
    fig.subplots_adjust(wspace=.06, left=.01, right=.99)
    fig.savefig(out/"lidar-tracks.png", bbox_inches="tight", pad_inches=.12, dpi=165)
    return True


def write_note(out, data):
    scores = data["scores"]
    labels = [condition(json.loads(s)) for s in data["fault_json"]]
    drivers, courses, seeds = data["controller"], data["course"], data["seed"]
    n = len(courses)*len(seeds)
    def metric(key):
        return scores[..., list(data["metric"]).index(key)]
    passed = metric("passed").astype(bool)
    hits = metric("collision").astype(bool)
    started = metric("started").astype(bool)
    has_tracks = figures(out, data, labels, passed)
    finished = np.isfinite(metric("lap_s"))
    lines = ["# Какой обзор нужен двухколёсному роботу?", "",
             (f"**Заездов в Box3D — {passed.size}** · трасс — {len(courses)} · вариантов шума — {len(seeds)} · "
              f"режимов лидара — {len(labels)}. Лимит заезда {int(data['seconds'])} с. Веса сети зафиксированы."), ""]
    if has_tracks:
        k = list(drivers).index("history5")
        a, b = (list(data["fault"]).index(f) for f in ("rays15", "fov120"))
        if "rays15narrow" in data["fault"]:
            c = list(data["fault"]).index("rays15narrow")
            lines += [(f"**В обоих случаях 15 лучей.** У сети с пятью сканами "
                       f"при 168° зачтено **{passed[k,...,a].sum()} из {n}**, "
                       f"при 126° — **{passed[k,...,c].sum()} из {n}**. "
                       "Менялся шаг лучей, крайние направления сместились с ±84° до ±63°."), ""]
        lines += [(f"С 41 лучом в секторе 120° та же сеть завершила круг в {finished[k,...,b].sum()} "
                   f"из {n} заездов. Зачтено **{passed[k,...,b].sum()} из {n}**. "
                   f"Заездов с контактом со стеной — {hits[k,...,b].sum()}."), ""]
        lines += ["![Траектории центра оси](lidar-tracks.png)", "",
                  (f"Сеть с пятью сканами, seed {seeds[0]}. Бирюзовая линия — 15 лучей от −84° до +84°, "
                  "оранжевая — 41 луч от −60° до +60°. Ромб отмечает старт, точки — последние позиции. "
                  "Рядом с названием указана ширина узкого участка."), ""]
    lines += ["## Полный круг и зачёт", "",
              f"В каждой ячейке учтено {n} заездов. Слева — сколько раз робот закончил круг, справа — сколько заездов зачтено.",
              "", "| Условия | "+" | ".join(PILOTS[d] for d in drivers)+" |", "|---|"+"---:|"*len(drivers)]
    for i, label in enumerate(labels):
        counts = zip(finished[..., i].sum(axis=(1, 2)), passed[..., i].sum(axis=(1, 2)))
        lines.append(f"| {label} | "+" | ".join(f"{laps} → **{ok}**" for laps, ok in counts)+" |")
    if {"history1", "history5"} <= set(drivers):
        a, b = (passed[list(drivers).index(d)] for d in ("history5", "history1"))
        lines += ["", "## Когда помогала история сканов", "",
                  (f"Сравнили заезды попарно в одинаковых условиях. Только версия с пятью сканами "
                   f"получила зачёт в {int((a & ~b).sum())} случаях, только версия с одним — в {int((b & ~a).sum())}. "
                   f"В остальных {int((a == b).sum())} парах результат совпал. "
                   "После полусекунды без пригодного скана обе версии сбрасывают историю и команду движения. "
                   "При длительном отключении проверяется в том числе восстановление после остановки."), ""]
    lines += ["", "## Разбивка по трассам", "", "![Зачтено по трассам](lidar-matrix.png)", "",
              "## Причины незачёта", "",
              "В каждой строке все режимы вместе. Приоритет учёта идёт слева направо, каждый заезд попадает в одну группу.",
              "", "| Пилот | Контакт | Падение без контакта | Не проехал 15 см | Нет круга | Другой незачёт | Зачёт |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    groups = np.select([hits, metric("fallen") > 0, ~started, np.isnan(metric("lap_s")), ~passed],
                       [0, 1, 2, 3, 4], default=5)
    for driver, group in zip(drivers, groups):
        lines.append(f"| {PILOTS[driver]} | "+" | ".join(map(str, np.bincount(group.ravel(), minlength=6)))+" |")
    if "clean" in data["fault"]:
        i = list(data["fault"]).index("clean")
        lines += ["", "## Скорость и точность при штатном обзоре", "",
                  ("Медианы по зачтённым заездам. P95 — боковое отклонение от середины коридора, "
                  "которое не превышено в 95% отсчётов после выхода на курс."), "",
                  "| Трасса | Пилот | Круг, с | Скорость, м/с | P95, см |", "|---|---|---:|---:|---:|"]
        for j, name in enumerate(courses):
            for k, driver in enumerate(drivers):
                valid = passed[k, j, :, i]
                values = [metric(m)[k, j, valid, i] for m in ("lap_s", "mean_mps", "p95_cm")]
                cells = [f"{np.median(x):.2f}".replace(".", ",") if x.size else "—" for x in values]
                lines.append(f"| {NAMES[name]} | {PILOTS[driver]} | "+" | ".join(cells)+" |")
    lines += ["", "## Условия проверки", "",
              ("- Зачёт требует полного круга после выхода на курс, без касаний стен и падения. "
              "Минимум 95% отсчётов после выхода должны одновременно уложиться в 12 см и 15°. "
              "Проверяется весь заезд, включая движение после первого круга. Порог наклона — 0,85 рад."),
              ("- Геометрический пилот оценивает обе стены. Нейросеть использует свёртки, GRU и перцептрон. "
              "В опыте с одним сканом сохранены веса, GRU и оценка движения между сканами. Убрана история прошлых сканов."),
              ("- У всех одинаковые приводы, баланс и штатный шум IMU и лидара. Дополнительная помеха действует "
              "только на лидар. Исходно 61 направление с шагом 3°. Закрытые лучи получают признак пропуска. "
              "Полная потеря сигнала начинается на 8-й секунде. Позиция из физики доступна судье."),
              ("- Это проверка конкретных трасс и стартовых поз. Доля зачётов описывает эти заезды. "
              "Для оценки надёжности на реальном роботе понадобятся отдельные испытания."), "",
              "## Данные", "",
              (f"Тензор `{' × '.join(map(str, scores.shape))}` — пилот × трасса × seed × режим × метрика. "
              f"Значения seed — {', '.join(map(str, seeds))}. Отсутствующее время круга хранится как NaN."), "",
              (f"[Таблица CSV]({(out/'results.csv').as_uri()}) · [Тензор NPZ]({(out/'visibility.npz').as_uri()}) · "
              f"[Журналы заездов]({(out/'trials').as_uri()})"), "", "[[Как устроен мозг робота А]]", ""]
    (out/NOTE).write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    directory = parser.parse_args().out.resolve()
    with np.load(directory/"visibility.npz", allow_pickle=False) as result:
        write_note(directory, result)
