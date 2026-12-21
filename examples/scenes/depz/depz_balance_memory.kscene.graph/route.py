"""A preloaded survey loop in axle-start metres. No clock or scene dependencies."""
from math import hypot


# Outbound and return legs share a corridor. Keep their traversal order.
POINTS = (
    (0.39, 0.58), (1.10, 1.15), (1.66, 1.21), (2.22, 0.90), (2.92, 0.00),
    (3.86, -1.12), (4.55, -1.23), (5.12, -0.94), (5.93, 0.18), (6.78, 1.13),
    (7.51, 1.24), (8.24, 0.89), (8.94, 0.10), (9.52, -0.18), (9.95, 0.22),
    (9.87, 0.84), (9.41, 1.24), (8.28, 1.39), (7.36, 1.42), (6.53, 1.19),
    (5.79, 0.26), (4.91, -0.91), (4.34, -1.03), (3.77, -0.85), (2.88, 0.27),
    (2.10, 1.25), (1.40, 1.39), (0.68, 1.22), (-0.32, 0.53), (-0.85, -0.20),
    (-0.67, -0.77), (-0.20, -0.68), (0.13, -0.02),
)


def arrows():
    """Mark outward and return directions without obscuring the shared corridor."""
    for index in (3, 6, 11, 16, 22, 26):
        x, z = POINTS[index]
        u, v = POINTS[index+1]
        length = hypot(u-x, v-z)
        dx, dz = (u-x)/length, (v-z)/length
        x, z = .5*(x+u), .5*(z+v)
        yield [(x-.12*dx-.06*dz, z-.12*dz+.06*dx), (x, z),
               (x-.12*dx+.06*dz, z-.12*dz-.06*dx)]


class Route:
    # Two connected strips fit the viewport's limit of 24 vertices per line.
    lines = [POINTS[:18], POINTS[17:]+POINTS[:1], *arrows()]

    def __init__(self):
        self.index = self.lap = 0

    def target(self, x, z, blocked=None):
        """Project on the active leg and look ahead across its end, never across a crossing."""
        a, b = POINTS[self.index-1]
        u, v = POINTS[self.index]
        length = hypot(u-a, v-b)
        along = ((x-a)*(u-a)+(z-b)*(v-b))/length
        if hypot(x-u, z-v) < .20 or (along >= length and hypot(x-u, z-v) < .45):
            self.index = (self.index+1) % len(POINTS)
            if self.index == 0:
                self.lap += 1
            a, b = u, v
            u, v = POINTS[self.index]
            length = hypot(u-a, v-b)
            along = ((x-a)*(u-a)+(z-b)*(v-b))/length

        def ahead(distance):
            preview = distance + min(length, max(0., along))
            if preview <= length:
                return a+preview*(u-a)/length, b+preview*(v-b)/length
            c, d = POINTS[(self.index+1) % len(POINTS)]
            fraction = min(1., (preview-length)/hypot(c-u, d-v))
            return u+fraction*(c-u), v+fraction*(d-v)

        # If the lookahead falls in the safety margin, let A* search for a
        # detour to a free point ahead. Never relax clearance or skip a leg.
        target = ahead(.48)
        if blocked and blocked(*target):
            for distance in (.72, .96, 1.20):
                alternative = ahead(distance)
                if not blocked(*alternative):
                    return alternative
        return target
