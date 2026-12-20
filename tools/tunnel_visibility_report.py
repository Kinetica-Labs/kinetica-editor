"""Export a dense labelled tensor and the same measurements as flat records."""
import csv
import json
from itertools import product

import numpy as np

from eval_route import measure, report

METRICS = ("passed", "collision", "fallen", "started", "lap_s", "mean_mps",
           "p95_cm", "max_cm", "p95_deg", "aligned_pct", "laps", "joined_s",
           "tilt_deg", "max_progress_m", "elapsed_s")


def score(run, ref):
    row = report(run, ref)
    t, _, _, _, progress = measure(run, ref)
    row.update(started=bool(max(progress) >= .15), fallen=bool(run["peak_tilt"] >= .85),
               max_progress_m=round(float(max(progress)), 3), elapsed_s=round(float(t[-1]), 2))
    return {key: row[key] for key in METRICS}


def export(out, runs, refs, seeds, faults, drivers, settings):
    labels = {"controller": drivers, "course": list(refs), "seed": seeds,
              "fault": faults, "metric": METRICS}
    scores = np.full(tuple(map(len, labels.values())), np.nan)
    rows = []
    for index in product(*(range(n) for n in scores.shape[:-1])):
        driver, course, seed, fault = (v[i] for v, i in zip(labels.values(), index))
        run = runs[course, seed, fault, driver]
        values = score(run, refs[course])
        scores[index] = [values[m] for m in METRICS]
        rows.append(dict(controller=driver, course=course, seed=seed, fault=fault, **values))
    with (out/"results.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    setup = next(iter(runs.values()))["setup"]
    np.savez_compressed(out/"visibility.npz", scores=scores, axes=list(labels), **labels,
                        source=setup["source"], seconds=setup["seconds"],
                        fault_json=[json.dumps(settings[f], sort_keys=True) for f in faults],
                        length_m=[ref[2] for ref in refs.values()])
    print(f"Saved {len(rows)} trials, tensor {scores.shape}", flush=True)
    return rows
