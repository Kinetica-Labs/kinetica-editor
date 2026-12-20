"""Compare learned vs geometric passage selection in the same noisy Kinetica scenes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "examples/scenes/two_wheels_frontier.kscene"
MODEL = SCENE.with_suffix(".kscene.graph") / "model.json"
BINARY = ROOT / "build/slalom-release/ke_slalom_eval"


def mirror_scene(text):
    # Only the wall closing one passage and its non-colliding trim move.
    for y in ("0.66", "1.33"):
        old = f"position 5.7 {y} 1.71 rotation"
        if text.count(old) != 1:
            raise ValueError("Cannot identify closing wall and trim")
        text = text.replace(old, f"position 5.7 {y} -1.71 rotation")
    return text


def paired_runs(binary, seeds, output, workers):
    output.parent.mkdir(exist_ok=True, parents=True)
    result = {"model_sha256": hashlib.sha256(MODEL.read_bytes()).hexdigest(), "runs": []}
    with TemporaryDirectory() as folder:
        mirror = Path(folder) / "mirror.kscene"
        mirror.write_text(mirror_scene(SCENE.read_text(encoding="utf8")), encoding="utf8")
        courses = {"positive": SCENE, "negative": mirror,
                   "slalom": SCENE.with_name("two_wheels_brain.kscene")}

        def run(spec):
            seed, course, mode = spec
            cmd = [binary, str(seed), "--frontier", "--course", courses[course], "--track", "--metrics"]
            if mode == "geometric":
                cmd.append("--geometric")
            try:
                proc = subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=180)
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                return dict(seed=seed, course=course, mode=mode, status="worker_error",
                            message=str(exc.stderr or exc))
            return dict(seed=seed, course=course, mode=mode, **json.loads(proc.stdout))

        cases = [(seed, course, mode) for seed in seeds for course in courses
                 for mode in ("mlp", "geometric")]
        with ThreadPoolExecutor(workers) as pool:
            for data in pool.map(run, cases):
                result["runs"].append(data)
                print(data["seed"], data["course"], data["mode"], data["status"],
                      round(data.get("time_s", 0),2), round(data.get("path_m", 0),2), flush=True)
                output.write_text(json.dumps(result, separators=(",", ":"), allow_nan=False)+"\n")
    return result["runs"]


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--binary", type=Path, default=BINARY)
    cli.add_argument("--seeds", type=int, nargs="+", default=[700, 1729, 51349])
    cli.add_argument("--jobs", type=int, default=1)
    cli.add_argument("--out", type=Path, default=ROOT / "outputs/frontier/results.json")
    args = cli.parse_args()
    runs = paired_runs(args.binary, args.seeds, args.out, args.jobs)
    if any(r["status"] == "worker_error" for r in runs):
        raise SystemExit(f"Worker errors recorded in {args.out}")
