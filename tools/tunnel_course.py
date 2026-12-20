"""Generate variable-width closed courses with a covered bend and a smooth chicane."""
from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, pi, sin, tau

from eval_route import SCENE, pose
from sweep_route_lidar import configure

TUNNEL = SCENE.with_name("two_wheels_tunnel.kscene")


@dataclass(frozen=True)
class Course:
    radius: float = 1.45
    straight: float = 5.8
    width: float = 1.04
    amplitude: float = .52
    direction: int = 1

    @property
    def period(self):
        return 2*self.straight + tau*self.radius

    def sample(self, phase):
        p = self.period*(phase/tau % 1.)
        r, length = self.radius, self.straight
        if p < length:
            a = tau*p/length
            x = p-length/2
            z = -r + self.amplitude*(.5*sin(a)-.25*sin(2*a))
            slope = self.amplitude*pi/length*(cos(a)-cos(2*a))
            norm = hypot(1., slope)
            dx, dz = 1/norm, slope/norm
            curve = self.amplitude*2*(pi/length)**2*(2*sin(2*a)-sin(a))/norm**3
        elif p < length+pi*r:
            a = (p-length)/r
            x, z, dx, dz, curve = length/2+r*sin(a), -r*cos(a), cos(a), sin(a), 1/r
        elif p < 2*length+pi*r:
            x, z, dx, dz, curve = length/2-(p-length-pi*r), r, -1., 0., 0.
        else:
            a = (p-2*length-pi*r)/r
            x, z, dx, dz, curve = -length/2-r*sin(a), r*cos(a), -cos(a), -sin(a), 1/r
        return x, z*self.direction, dx, dz*self.direction, curve*self.direction, 1.

    def half_width(self, phase):
        p = self.period*(phase/tau % 1.)
        # Taper both walls symmetrically over the approach and exit.
        blend = min(1., max(0., min(p-self.straight+1.65, self.straight+pi*self.radius+1.65-p)/1.65))
        return .8 + (.5*self.width-.8)*(.5-.5*cos(pi*blend))

    def cover(self, phase):
        s = self.period*phase/tau-self.straight
        return 0 <= s < pi*self.radius, min(s, pi*self.radius-s) < .25, self.width

    def scene(self, offset=.08, angle=6., fov=180, step=3):
        robot = SCENE.with_name("two_wheels_corridor.kscene").read_text().split('entity "Траектория')[0]
        robot = pose(configure(robot, fov, step)[0], 0., offset, angle, self.sample)
        pieces = [robot]
        def panel(name, a, b, y, height, width, color, opacity=1., solid=True, extra=.012):
            x, z = a
            dx, dz = b[0]-x, b[1]-z
            obj = 99+len(pieces)
            shape = (f'entity "{name} {obj}"\n  object id {obj} visible 1 locked 1\n'
                     f'  shape box size {hypot(dx,dz)+extra:.6f} {height} {width:.5f}'
                     f' position {x+dx/2:.6f} {y} {z+dz/2:.6f} rotation 0 {-degrees(atan2(dz,dx)):.5f} 0'
                     f' color {color} opacity {opacity}\n')
            if solid:
                shape += '  collider kind auto fit 1 size 0.2 0.2 0.2 offset 0 0 0 rotation 0 0 0\n'
            pieces.append(shape+'end\n')

        n = round(self.period/.22)
        def point(i, side=0):
            t = tau*i/n
            x,z,u,v,_,_ = self.sample(t)
            d = side*(self.half_width(t)+.04)
            return x-d*v, z+d*u
        for i in range(n):
            covered, entrance, roof_width = self.cover(tau*(i+.5)/n)
            for sign in (-1, 1):
                h = 1.46 if covered else 1.14
                color = "0.15 0.24 0.31" if covered else "0.26 0.39 0.49"
                if covered and entrance:
                    color = "0.98 0.50 0.12"
                panel("Стена", point(i,sign), point(i+1,sign), h/2, h, .08, color, .48 if covered else .74)
            if covered:
                panel("Свод", point(i), point(i+1), 1.49, .06, roof_width+.16, "0.20 0.52 0.61", .22, extra=.14)
                if i%4 == 0:
                    panel("Дуга", point(i,-1), point(i,1), 1.535, .035, .06, "0.30 0.86 0.87", solid=False)
            if i%3 == 0:
                panel("Разметка", point(i), point(i+1), .003, .004, .035, "0.85 0.94 0.96", solid=False)
        return "".join(pieces)


@dataclass(frozen=True)
class Clover(Course):
    """Three smooth lobes with alternating curvature and no straight segments."""
    radius: float = 2.84
    amplitude: float = .48
    width: float = 1.16
    straight: float = 3.6  # Start of the covered section in course coordinates.

    @property
    def period(self):
        return tau*self.radius

    def radial(self, phase):
        r = self.radius+self.amplitude*cos(3*phase)
        dr = -3*self.amplitude*sin(3*phase)
        ddr = -9*self.amplitude*cos(3*phase)
        return r, dr, ddr

    def sample(self, phase):
        r, dr, ddr = self.radial(phase)
        s, c = sin(phase), cos(phase)
        norm = hypot(r, dr)
        curve = (r*r+2*dr*dr-r*ddr)/norm**3
        return (r*s, -r*c*self.direction, (dr*s+r*c)/norm,
                (r*s-dr*c)*self.direction/norm, curve*self.direction, 1.)


@dataclass(frozen=True)
class Switchbacks(Clover):
    """Asymmetric five-lobe track with alternating bends and three narrow gates."""
    radius: float = 3.86
    amplitude: float = .52
    width: float = .90

    def radial(self, phase):
        a, b = 5*phase, 3*phase
        return (self.radius+self.amplitude*cos(a)+.21*sin(b),
                -5*self.amplitude*sin(a)+.63*cos(b),
                -25*self.amplitude*cos(a)-1.89*sin(b))

    def half_width(self, phase):
        return self.width/2+.16*(1+cos(3*phase+.6))

    def cover(self, phase):
        angle = abs((3*phase+.6) % tau-pi)
        return angle < .91, angle > .70, 2*self.half_width(phase)


if __name__ == "__main__":
    TUNNEL.write_text(Course().scene())
