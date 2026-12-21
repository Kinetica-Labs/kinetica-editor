"""Paired slalom trials. Change the receiver, network and observer independently."""
from concurrent.futures import ThreadPoolExecutor
import argparse
import json

import dagger_slalom as d

OUT = d.ds.WORK / "fused"
SAVED = d.BASE.with_name("two_wheels_dagger.kscene.graph") / "network.json"
ROBUST = d.BASE.with_name("two_wheels_fused.kscene.graph") / "network.json"
SPLITS = {"validation": d.VAL, "test": d.TEST,
          "fresh": dict(enumerate(("-++", "++-", "---", "+-+", "-+-", "+++"), 400))}


def run(task):
    seed, layout, cm, model, fused, candidate = task
    args = ["--fused" if fused else "--dagger", SAVED if model == "dagger" else candidate,
            "--metrics", "--course", layout]
    report = json.loads(d.ds.rollout(seed, *args))
    print(seed, cm, model, fused, report["status"], report["gates"],
          round(report["time_s"], 1), round(report["error_m"], 3),
          round(report.get("position_rmse_m", 0.), 3), flush=True)
    return dict(seed=seed, course=layout.stem, cep_cm=cm, model=model, fused=fused, **report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("split", choices=SPLITS)
    parser.add_argument("--cm", type=int, nargs="+", default=[0, 2, 10, 25])
    parser.add_argument("--models", choices=["dagger", "robust"], nargs="+", default=["dagger", "robust"])
    parser.add_argument("--observer", choices=["raw", "fused", "both", "paired"], default="both",
                        help="paired compares the original DAgger scene to the fused retrained policy")
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--retrained", action="store_true", help="use the output of dagger_slalom.py robust")
    args = parser.parse_args()
    if min(args.cm) < 0 or min(args.repeats, args.jobs) < 1:
        parser.error("Use non-negative noise and positive repeats and jobs")
    if args.observer == "paired" and set(args.models) != {"dagger", "robust"}:
        parser.error("A paired comparison needs both models")
    candidate = d.OUT / "robust.json" if args.retrained else ROBUST
    OUT.mkdir(exist_ok=True, parents=True)
    tasks = []
    for cm in args.cm:
        for k, pattern in SPLITS[args.split].items():
            layout = OUT / f"{k}-cep{cm}.kscene"
            layout.write_text(d.noisy_scene(d.geometry(k, pattern), cm), encoding="utf-8")
            for i in range(args.repeats):
                for name in args.models:
                    for fused in (False, True):
                        if (args.observer in ("both", "fused" if fused else "raw") or
                                (args.observer == "paired" and fused == (name == "robust"))):
                            tasks.append((k+1000*i, layout, cm, name, fused, candidate))
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(run, tasks))
    suffix = "-".join([args.split, args.observer, *args.models, *map(str, args.cm), str(args.repeats)])
    if args.retrained:
        suffix += "-retrained"
    (OUT / f"{suffix}.json").write_text(json.dumps(rows, indent=2)+"\n")


if __name__ == "__main__":
    main()
