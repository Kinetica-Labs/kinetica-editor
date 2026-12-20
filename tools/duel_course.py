"""Build two independent graph chains and the same physical course for both drivers."""
from copy import deepcopy
import json
from math import pi
from pathlib import Path
import re

from eval_route import measure, pose, reference, report
from tunnel_course import Course, TUNNEL

DUEL = TUNNEL.with_name("two_wheels_duel.kscene")
START = 2.2


def graph():
    doc = json.loads(Path(str(TUNNEL)+".graph.json").read_text(encoding="utf-8"))
    second = deepcopy(doc)
    for node in second["nodes"]:
        node["id"] += 100
        node["y"] += 980
        if node["object"]:
            node["object"] += 50
        node["name"] += " · Б"
        if node["id"] == 117:
            node.update(name="Геометрия · Б",file="geometry.py")
    for link in second["wires"]:
        link["from"] += 100
        link["to"] += 100
    for node in doc["nodes"]:
        node["name"] += " · А"
    return {key: doc[key] + second[key] for key in ("nodes","wires")}


def scene(course=Course(), swap=False):
    floor, part = course.scene().split('entity "Корпус"',1)
    parts, wall = part.split('entity "Стена ',1)

    def racer(algorithm):
        label, own, other = ("Б", "geo", "net") if algorithm else ("А", "net", "geo")
        # Both axles sit on the same transverse starting line on the long straight.
        phase = pi + START*2*pi/course.period
        offset = .322 if algorithm != swap else -.322
        text = pose('entity "Корпус"'+parts,phase,offset,0.,course.sample)
        text = re.sub(r'(?m)^((?:entity|joint|sensor) ")([^"]+)"',rf'\g<1>{label} · \2"',text)
        text = text.replace("  rigid density",f'  tags "{own}"\n  rigid density')
        text = text.replace("  collider kind",f'  ignores "{other}"\n  collider kind')
        if algorithm:
            text = re.sub(r'\b(object id|parent|link a|b) (\d+)\b',
                          lambda m: f"{m[1]} {int(m[2])+50}", text)
            text = text.replace("0.09 0.62 0.65","1 0.36 0.05").replace("0.12 0.165 0.23","0.64 0.18 0.045")
        else:
            text = text.replace("0.12 0.165 0.23","0.035 0.38 0.46")
        return text.replace("color 1 0.77 0.2", "color 1 0.97 0.88")

    # Checkerboard is paint only: no new surface in either sensor or physics.
    start = []
    for j in range(2):
        for i in range(16):
            color = ".95 .96 .91" if (i+j)%2 else ".08 .11 .14"
            x = course.straight/2 - START + (j-.5)*.1
            z = course.radius*course.direction + (i-7.5)*.1
            start.append(f'entity "Старт {16*j+i}"\n  object id {600+16*j+i} visible 1 locked 1\n'
                         f'  shape box size .1 .002 .1 position {x:.5f} .007 {z:.5f} rotation 0 0 0 color {color}\nend\n')
    return floor + racer(False) + racer(True) + 'entity "Стена ' + wall + "".join(start)


def metrics(data):
    track = reference(Course().sample)
    result = {}
    for key in ("neural","geometry"):
        run = data[key]
        stats = report(run,track)
        _, _, _, laps, _ = measure(run,track)
        times = []
        # Cross X=start on the home straight in the correct direction, once per lap.
        rows = run["track"]
        x = rows[0][1]
        for i, (a,b) in enumerate(zip(rows,rows[1:])):
            if a[1] > x >= b[1] and b[2] > 0 and laps[i+1]-laps[0] > len(times)+.95:
                times.append(a[0]+(b[0]-a[0])*(a[1]-x)/(a[1]-b[1]))
        stats["finish_s"] = [round(t,2) for t in times]
        result[key] = stats
    return result


if __name__ == "__main__":
    DUEL.write_text(scene(),encoding="utf-8")
    Path(str(DUEL)+".graph.json").write_text(json.dumps(graph(),ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
