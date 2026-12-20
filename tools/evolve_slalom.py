"""Evolve bounded steering gains in independent Kinetica slalom simulations."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import random
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "build" / ("ke_slalom_eval.exe" if sys.platform == "win32" else "ke_slalom_eval")
NEUTRAL = (0.,) * 26
FIXED = NEUTRAL[:16] + (2.,) + NEUTRAL[17:]  # +21.2% throttle, unchanged steering
POLICY = ROOT / "examples/scenes/two_wheels_evolution.kscene.graph/policy.py"


def install(weights, path=POLICY):
    """Replace only the numeric weights in the example, never run a report as code."""
    if (not isinstance(weights, list) or len(weights) != len(NEUTRAL) or
            any(type(x) not in (float, int) or not -4 <= x <= 4 or not math.isfinite(x)
                for x in weights)):
        raise ValueError("Expected 26 finite weights in [-4, 4]")
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    index, = (i for i, line in enumerate(lines) if line.startswith("WEIGHTS = "))
    lines[index] = "WEIGHTS = " + json.dumps(weights) + "\n"
    path.write_text("".join(lines), encoding="utf-8")


def score(run):
    if run["status"] in ("collision", "fall"):
        return -1000.
    if run["status"] == "finish":
        return 500. - run["time_s"] - 10 * run["peak_tilt_rad"] - 20 * run["error_m"]
    return 50 * run["gates"] - min(40., run["error_m"])


def evaluate(runner, genome, seed):
    command = [str(runner), str(seed), json.dumps(genome)]
    for attempt in range(2):
        p = subprocess.run(command, capture_output=True, text=True, timeout=240)
        if p.returncode == 0:
            return json.loads(p.stdout)
        # A slow worker is an infrastructure error, never a bad genome.
        if attempt or "не ответил вовремя" not in p.stderr:
            raise RuntimeError(f"ke_slalom_eval failed ({p.returncode}) {p.stderr}")
        print(f"Retrying a timed out worker for seed {seed}", file=sys.stderr)


def breed(rng, parents, sigma):
    a, b = rng.sample(parents, 2)
    child = []
    for x, y in zip(a, b):
        value = rng.choice((x, y))
        if rng.random() < .35:
            value += rng.gauss(0, sigma)
        child.append(round(max(-4., min(4., value)), 6))
    return tuple(child)


def train(args):
    rng = random.Random(args.seed)
    population = [NEUTRAL] + [tuple(round(rng.uniform(-1, 1), 6) for _ in NEUTRAL)
                              for _ in range(args.population - 1)]
    runs = {}
    history = []
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        def measure(genomes, seeds):
            pairs = dict.fromkeys((g, s) for g in genomes for s in seeds if (g, s) not in runs)
            pending = {key: pool.submit(evaluate, args.runner, *key) for key in pairs}
            for key, future in pending.items():
                runs[key] = future.result()

        def fitness(g):
            scores = [score(runs[g, seed]) for seed in args.train]
            return (min(scores), statistics.mean(scores))

        for generation in range(args.generations):
            measure(population, args.train)
            population.sort(key=fitness, reverse=True)
            history.append([{"weights": g, "runs": [runs[g, s] for s in args.train]}
                            for g in population])
            print(f"Generation {generation + 1}   best {fitness(population[0])}   "
                  f"times {[round(runs[population[0], s]['time_s'], 2) for s in args.train]}",
                  flush=True)
            if generation + 1 < args.generations:
                parents = population[:max(2, args.population // 2)]
                sigma = .35 / (1 + .2 * generation)
                population = population[:2] + [breed(rng, parents, sigma)
                                                for _ in range(args.population - 2)]
        winner = population[0]
        measure([NEUTRAL, winner, FIXED], args.test)
    return {"seed": args.seed, "train": args.train, "test": args.test, "history": history,
            "weights": winner, "evaluations": len(runs),
            "validation": [{"seed": s, "baseline": runs[NEUTRAL, s], "winner": runs[winner, s],
                            "fixed": runs[FIXED, s]}
                           for s in args.test]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runner", type=Path, default=RUNNER)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--population", type=int, default=6)
    parser.add_argument("--generations", type=int, default=3)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--train", nargs="+", type=int, default=[0])
    parser.add_argument("--test", nargs="+", type=int, default=[1, 2, 3])
    parser.add_argument("--output", type=Path, default=ROOT / "build/slalom-training.json")
    parser.add_argument("--install", type=Path, metavar="REPORT",
                        help="install weights from a previous JSON report into the example and exit")
    args = parser.parse_args()
    if args.install:
        install(json.loads(args.install.read_text(encoding="utf-8"))["weights"])
        print(POLICY)
        return
    if args.population < 4 or args.generations < 1 or args.jobs < 1:
        parser.error("population >= 4, generations >= 1, jobs >= 1")
    seeds = args.train + args.test
    if len(set(seeds)) != len(seeds) or not all(0 <= s < 2**32 for s in seeds):
        parser.error("use distinct unsigned 32-bit seeds for training and validation")
    report = train(args)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["validation"], indent=2))


if __name__ == "__main__":
    main()
