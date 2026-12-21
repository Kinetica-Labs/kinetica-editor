"""Short tracks of compact isolated lidar clusters in the map frame, in metres."""
from math import hypot


def clusters(hits, x, z):
    # Connected components on the existing 10 cm grid, never merged across scans.
    pending = {(i,j) for i,j in hits if (i*.1-x)**2 + (j*.1-z)**2 <= 4.**2}
    while pending:
        component = [pending.pop()]
        for i,j in component:
            for a in (i-1, i, i+1):
                for b in (j-1, j, j+1):
                    if (a,b) in pending:
                        pending.remove((a,b))
                        component.append((a,b))
        if not 3 <= len(component) <= 16:
            continue
        xs, zs = zip(*component)
        width = hypot(max(xs)-min(xs), max(zs)-min(zs))*.1
        if not .22 <= width <= .61:
            continue
        # Approximate the centre behind the observed arc of a round object.
        cx, cz = .1*sum(xs)/len(xs), .1*sum(zs)/len(zs)
        scale = .14 / max(.1, hypot(cx-x, cz-z))
        yield cx+(cx-x)*scale, cz+(cz-z)*scale, max(.20, width/2)


class Tracker:
    def __init__(self):
        self.tracks = []
        self.stamp = -1

    @staticmethod
    def velocity(track):
        # Least-squares slope instead of differentiating two quantised hits.
        n = len(track)
        t0 = sum(p[0] for p in track)/n
        dt = [p[0]-t0 for p in track]
        norm = sum(t*t for t in dt)
        if norm < 1e-6:
            return 0., 0.
        return tuple(sum(t*p[i] for t,p in zip(dt,track))/norm for i in (1,2))

    def observe(self, stamp, hits, x, z):
        if stamp <= self.stamp:
            return
        self.stamp = stamp
        now = stamp*1e-9
        points = sorted(clusters(hits,x,z))
        self.tracks = [t for t in self.tracks if now-t[-1][0] < .45]
        pairs = []
        for i, track in enumerate(self.tracks):
            t, cx, cz, _ = track[-1]
            vx, vz = self.velocity(track)
            for j,(px,pz,_) in enumerate(points):
                d = hypot(px-cx-vx*(now-t), pz-cz-vz*(now-t))
                if d <= .12 + 1.6*(now-t):
                    pairs.append((d,i,j))
        assigned, used = set(), set()
        for _,i,j in sorted(pairs):
            if i not in assigned and j not in used:
                self.tracks[i] = self.tracks[i][-3:] + [(now,*points[j])]
                assigned.add(i)
                used.add(j)
        self.tracks.extend([[(now,*p)] for j,p in enumerate(points) if j not in used])

    def movers(self, age):
        now = self.stamp*1e-9 + age
        for track in self.tracks:
            t, x, z, radius = track[-1]
            if len(track) < 3 or now-t > .42:
                continue
            vx, vz = self.velocity(track)
            if .35 < hypot(vx,vz) < 2.0 and hypot(x-track[0][1],z-track[0][2]) > .17:
                yield x+vx*(now-t), z+vz*(now-t), vx, vz, radius+.05+.08*(now-t)
