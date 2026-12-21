"""Create a controlled crossing course. Only the referee knows the cylinder's motion."""
import argparse
from math import isfinite
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "examples/scenes/two_wheels_mppi.kscene"


def crossing(speed=.8, arrival=4.5):
    if not all(map(isfinite, (speed, arrival))) or arrival < 0:
        raise ValueError("Expected finite speed and non-negative arrival time")
    source = SCENE.read_text(encoding="utf8")
    # Move the first divider off the centre line, keep its trim and collision together.
    for object_id in (63, 64, 65):
        source = re.sub(rf"(object id {object_id} .*?shape box [^\n]*?position )1\.75 ",
                        r"\g<1>-3.75 ", source, count=1, flags=re.S)
    source = source.replace("position 5.809 0.868 3.514", "position 3.5 0.868 0.261")
    if not speed:
        return source
    return source + f'''
entity "Пересечение"
  object id 96 visible 1 locked 1
  shape cylinder size 0.4 1.65 0.4 position 1.25 0.83 {0.261-arrival*speed:.6f} rotation 0 0 0 color 1 0.34 0.13
  rigid density 500 friction 0.4 restitution 0 fixed 0 velocity 0 0 {speed:.6f} angular_velocity 0 0 0 kinematic 1
  collider kind auto fit 1 size 0.4 1.65 0.4 offset 0 0 0 rotation 0 0 0
end
'''


def write_course(output, speed=.8, arrival=4.5, editor=False):
    """Materialize an independent demo folder, including only the required scripts."""
    source = crossing(speed, arrival)
    if editor:
        if output.parent.exists() and any(output.parent.iterdir()):
            raise FileExistsError("Choose an empty demo directory")
        output.parent.mkdir(parents=True, exist_ok=True)
        scripts = {
            "two_wheels_brain.kscene.graph": ("balance.py", "fusion.py", "localize.py", "brain.py"),
            "two_wheels_challenge.kscene.graph": ("navigate.py",),
        }
        for directory, files in scripts.items():
            dest = output.parent / directory
            dest.mkdir()
            for filename in files:
                shutil.copyfile(SCENE.parent / directory / filename, dest / filename)
        shutil.copytree(str(SCENE)+".graph", str(output)+".graph",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        shutil.copyfile(str(SCENE)+".graph.json", str(output)+".graph.json")
        texture = "ur5e/studio-floor.png"
        shutil.copyfile(ROOT / "examples/models" / texture, output.parent / "floor.png")
        source = source.replace("../models/"+texture, "floor.png")
    else:
        source = source.replace("../models/", str(ROOT / "examples/models") + "/")
    with output.open("x", encoding="utf8") as out:
        out.write(source)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=.8)
    parser.add_argument("--arrival", type=float, default=4.5)
    parser.add_argument("--editor", action="store_true", help="Write a runnable demo into an empty directory")
    args = parser.parse_args()
    write_course(args.output, args.speed, args.arrival, args.editor)
