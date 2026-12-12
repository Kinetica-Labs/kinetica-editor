"""The code the formats of io_formats share (plugin.py; urdf.py, gltf.py, kpkg.py): a turn's matrix applied and said in
the editor's rotation words, and a count said in Russian. Standard library only."""
import math


def rot(m, v):
    """The 3x3 matrix m (rows) applied to the vector v."""
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def degrees(m):
    """The editor's rotation words of a turn: yaw about y, then pitch about x, then roll about z (entityRotation)."""
    pitch = math.asin(max(-1.0, min(1.0, -m[1][2])))
    if abs(m[1][2]) < 0.999999:
        yaw, roll = math.atan2(m[0][2], m[2][2]), math.atan2(m[1][0], m[1][1])
    else:  # looking straight up or down: the roll folded into the yaw
        yaw, roll = math.atan2(-m[2][0], m[0][0]), 0.0
    return tuple(math.degrees(a) for a in (pitch, yaw, roll))


def plural(n, one, few, many):
    """«1 звено», «2 звена», «5 звеньев»."""
    if n % 10 == 1 and n % 100 != 11:
        return f"{n} {one}"
    return f"{n} {few if 2 <= n % 10 <= 4 and not 12 <= n % 100 <= 14 else many}"
