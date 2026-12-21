"""Compare linear and one-threshold response curves, leaving out entire courses."""
import argparse
import csv
from itertools import pairwise
from pathlib import Path

import numpy as np

SERIES = {
    "noise": ("Дополнительный шум, σ в см", [0, 2, 5, 10, 15, 20, 30, 40]),
    "rays": ("Число лучей на широкой дуге", [7, 11, 13, 15, 21, 31, 61]),
    "fov": ("Угол обзора, °", [30, 60, 90, 120, 126, 132, 138, 144, 150, 156, 180]),
    "drop": ("Потеря отдельных лучей, %", [0, 25, 50, 75]),
}


def fit(x, y):
    slope, intercept = np.polyfit(x, y, 1)
    grid = np.unique(x)
    candidates = []
    for a, b in pairwise(grid):
        split = (a+b)/2
        left = x < split
        lo, hi = y[left].mean(), y[~left].mean()
        candidates.append((np.mean((np.where(left, lo, hi)-y)**2), split, lo, hi))
    _, cut, low, high = min(candidates)
    return slope, intercept, cut, low, high


def evaluate(x, y, course):
    # Probability errors on paired individual trials, including failures to start.
    errors = []
    for held in np.unique(course):
        train = course != held
        slope, intercept, cut, low, high = fit(x[train], y[train])
        test = x[~train]
        predictions = np.column_stack((np.full_like(test, y[train].mean(), dtype=float),
                                       np.clip(slope*test+intercept, 0, 1),
                                       np.where(test < cut, low, high)))
        errors.extend((predictions-y[~train, None])**2)
    return np.mean(errors, axis=0)


def compare(paths, out):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    by_fault = {}
    for path in paths:
        with path.open() as f:
            for row in csv.DictReader(f):
                if row["controller"] != "history5":
                    continue
                subset = by_fault.setdefault(row["fault"], {})
                case = row["course"], row["seed"]
                if case in subset:
                    raise ValueError(f"Repeated {case} for {row['fault']}")
                subset[case] = row
    cases = sorted(by_fault["clean"])
    fig = Figure(figsize=(11, 6.8), facecolor="#111d2a")
    FigureCanvasAgg(fig)
    out.mkdir(exist_ok=True, parents=True)
    with (out/"regression.csv").open("w", newline="") as reg, (out/"rates.csv").open("w", newline="") as rows:
        models, rates = csv.writer(reg), csv.writer(rows)
        models.writerow(["factor", "slope", "intercept", "cut_midpoint", "below", "above",
                         "brier_constant", "brier_linear", "brier_step"])
        rates.writerow(["factor", "x", "passed", "trials", "contacts", "no_start"])
        for ax, (name, (title, levels)) in zip(fig.subplots(2, 2).flat, SERIES.items()):
            samples, observed = [], []
            for level in levels:
                fault = "clean" if level in (0, 61, 180) else name+str(level)
                group = by_fault[fault]
                if sorted(group) != cases:
                    raise ValueError(f"Unpaired {fault}")
                ok = [int(group[k]["passed"] == "True") for k in cases]
                samples.extend((level, v, k[0]) for v, k in zip(ok, cases))
                observed.append(np.mean(ok))
                rates.writerow([name, level, sum(ok), len(ok),
                                sum(group[k]["collision"] == "True" for k in cases),
                                sum(group[k]["started"] == "False" for k in cases)])
            x, y, course = map(np.array, zip(*samples))
            slope, intercept, cut, low, high = fit(x, y)
            scores = evaluate(x, y, course)
            models.writerow([name, slope, intercept, cut, low, high, *scores])
            grid = np.linspace(min(x), max(x), 301)
            ax.set_facecolor("#111d2a")
            ax.set_title(title, color="white", fontsize=12, pad=10)
            ax.plot(grid, 100*np.clip(grid*slope+intercept, 0, 1), color="#ffaf62", label="Прямая")
            ax.plot([min(x), cut, cut, max(x)], 100*np.array([low, low, high, high]), "--",
                    color="#bd99ff", label="Один порог")
            ax.scatter(levels, 100*np.array(observed), s=49, color="#4be3ca", edgecolors="#111d2a",
                       zorder=3, label="Зачёты")
            ax.set_ylim(-7, 107)
            ax.set_yticks([0, 25, 50, 75, 100], ["0%", "25%", "50%", "75%", "100%"])
            ax.tick_params(colors="#d7e5f0")
            ax.spines[:].set_visible(False)
            ax.grid(color="#324559", lw=.6)
            ax.set_axisbelow(True)
    fig.subplots_adjust(wspace=.21, hspace=.42, bottom=.14, top=.92, left=.075, right=.98)
    fig.legend(*fig.axes[0].get_legend_handles_labels(), ncol=3, loc="lower center",
               labelcolor="white", frameon=False)
    fig.savefig(out/"degradation.png", dpi=155)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    compare(args.paths, args.out)
