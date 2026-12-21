"""Geometry of the directed reference in metres, in the horizontal XZ plane."""
from math import cos, hypot, sin, tau


def sample(t):
    """Position, unit tangent, signed curvature and arc length derivative."""
    r = 2.10 + .36*cos(3*t)
    dr, ddr = -1.08*sin(3*t), -3.24*cos(3*t)
    q = hypot(r, dr)
    s, c = sin(t), cos(t)
    return (r*s, -r*c, (dr*s+r*c)/q, (r*s-dr*c)/q,
            (r*r+2*dr*dr-r*ddr)/q**3, q)


_GRID = [(t, *sample(t)[:2]) for t in (tau*i/96 for i in range(96))]


def project(x, z):
    """Find the nearest branch, then refine the perpendicular projection."""
    t, _, _ = min(_GRID, key=lambda p: (x-p[1])**2 + (z-p[2])**2)
    for _ in range(3):
        px, pz, ux, uz, k, q = sample(t)
        d = (z-pz)*ux - (x-px)*uz
        step = ((x-px)*ux + (z-pz)*uz)/(q*max(.2, 1-d*k))
        t += max(-.1, min(.1, step))
    px, pz, ux, uz, k, q = sample(t)
    look = .20/sample(t+.10/q)[5]
    return (z-pz)*ux - (x-px)*uz, ux, uz, k, sample(t+look)[4]
