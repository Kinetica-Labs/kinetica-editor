"""Shared observations for a passage. No simulator geometry or route labels enter this module."""
from math import cos, exp, hypot, pi, sin, tanh

RING = tuple((round(6*cos(i*pi/8)), round(6*sin(i*pi/8))) for i in range(16))
INPUTS = ["До цели", "По курсу", "Новизна", "Ширина"] + [
    f"{name} · {depth}" for depth in ("0,4", "1,0", "1,8")
    for name in ("Просвет", "Стена", "Слева", "Справа")]


def length(a, b):
    return hypot(a[0]-b[0], a[1]-b[1])


def candidates(start, goal, safe, blocked):
    """Sample boundaries of known space. Thin out neighboring samples of the same opening."""
    edges = []
    for x, z in safe:
        if (x+1,z) in safe and (x-1,z) in safe and (x,z+1) in safe and (x,z-1) in safe:
            continue
        p = (x,z)
        if length(p, start) < 4:
            continue
        unknown = sum((x+i,z+j) not in safe and (x+i,z+j) not in blocked for i,j in RING)
        if unknown < 3:
            continue
        if not any(q not in safe and q not in blocked
                   for q in ((x+1,z), (x-1,z), (x,z+1), (x,z-1))):
            continue
        prior = length(start,p) + length(p,goal) - 1.6*unknown
        edges.append((prior, p))
    chosen = []
    for _, p in sorted(edges):
        if all(length(p,q) >= 9 for q in chosen):
            chosen.append(p)
            if len(chosen) == 18:
                break
    return chosen


def features(start, goal, p, safe, blocked):
    """Describe the observed map in a frame pointing from the candidate towards the goal."""
    d = max(length(p,goal), 1.)
    ux, uz = (goal[0]-p[0])/d, (goal[1]-p[1])/d
    alignment = ((p[0]-start[0])*ux + (p[1]-start[1])*uz)/max(1.,length(start,p))
    ring = [(p[0]+i,p[1]+j) for i,j in RING]
    width = sum(v not in blocked for v in ring)/16.
    unknown = sum(v not in safe and v not in blocked for v in ring)/16.
    row = [min(1., d/140.), alignment, unknown, width]
    for depth in (4,10,18):
        sample = [(round(p[0]+ux*depth-uz*j),round(p[1]+uz*depth+ux*j)) for j in range(-12,13,2)]
        row += [sum(v in safe for v in sample)/13, sum(v in blocked for v in sample)/13,
                sum(v in blocked for v in sample[:6])/6, sum(v in blocked for v in sample[7:])/6]
    return row


def predict(row, weights):
    """Return hidden activations and normalized predictions for the graph inspector."""
    layers = [row]
    for matrix, bias in weights:
        row = [sum(map(float.__mul__, w, row))+b for w,b in zip(matrix,bias)]
        if len(row) == 3:
            row = [1./(1.+exp(-max(-50.,min(50.,row[0])))), max(0.,row[1]), max(0.,row[2])]
        else:
            row = list(map(tanh,row))
        layers.append(row)
    return layers
