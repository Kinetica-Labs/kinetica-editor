"""Run matched Box3D trials of the frozen Transformer and its analytic teacher."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/brain-check/history"
RUNNER = ROOT / "build/slalom-release/ke_slalom_eval"


def test_case(case):
    scene, scale, seed, model, driver, folder = case
    args = [RUNNER, str(seed), "--brain", "--course", scene, "--goal-only", "--metrics", "--track"]
    if model != "A":
        args.append(OUT/f"{model}.json")
    if driver == "teacher":
        args.append("--teacher-drive")
    result = json.loads(subprocess.check_output(args, text=True, timeout=200))
    result.update(scene=scene.stem, scale=scale, seed=seed, model=model, driver=driver)
    suffix = "-teacher" if driver == "teacher" else ""
    dest = folder/f"{scene.stem}-{seed}-{model}{suffix}.json"
    dest.write_text(json.dumps(result)+"\n")
    print(scene.stem, seed, model, driver, result["status"], round(result["time_s"],2),
          round(result["error_m"],4),result["gates"],flush=True)
    return {k:v for k,v in result.items() if k!="track_frame_mm_mrad"}


def evaluate(scenes, seeds, jobs, models="ABCD", compare=False, folder=OUT):
    cases = []
    folder.mkdir(exist_ok=True,parents=True)
    drivers = ("transformer","teacher") if compare else ("transformer",)
    for seed in seeds:
        for scale in (1,3):
            for scene in scenes:
                raw = scene.read_text()
                if raw.count('accuracy_pct 1.55 ') != 1:
                    raise ValueError(f"Expected one nominal RPLIDAR in {scene}")
                trial = folder/f"{scene.stem}-x{scale}.kscene"
                trial.write_text(raw.replace('accuracy_pct 1.55 ',f'accuracy_pct {1.55*scale:.2f} '))
                cases.extend((trial,scale,seed,name,driver,folder) for name in models for driver in drivers)
    with ThreadPoolExecutor(jobs) as workers:
        rows = list(workers.map(test_case,cases))
    (folder/f"summary-{models}.json").write_text(json.dumps(rows,indent=2)+"\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("scenes", nargs="+",type=Path)
    cli.add_argument("--seeds",nargs="+",type=int,default=[51349])
    cli.add_argument("--jobs",type=int,default=3)
    cli.add_argument("--models",choices=("ABCD","ABCDE","E","AD","A"),default="ABCDE")
    cli.add_argument("--compare", action="store_true", help="Also run the analytic teacher")
    cli.add_argument("--out", type=Path, default=OUT)
    args = cli.parse_args()
    evaluate(args.scenes,args.seeds,args.jobs,args.models,args.compare,args.out)
