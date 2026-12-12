"""The figures of docs/models.md: each model of the core run headless (kinetica-core, ke.Scene()) beside its formula.

A figure is a measurement, not a drawing: a scene is built, stepped, its sensors and its truth read, and the formula of
the page drawn over them. The numbers each figure states (a mean, a sigma, a share inside a circle) are printed too, and
docs/models.md quotes them. SVG by hand, standard library only - text a few kilobytes, light and dark by the reader's
scheme. Run from the repository's root after a build:

    KE_CORE=build/kinetica-core python3 tools/model_figures.py [docs/images/models]
"""
import math
import re
import os
import statistics
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "clients", "python"))
import kinetica as ke  # noqa: E402

G0 = 9.80665
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "images", "models")

# --- the drawing -------------------------------------------------------------------------------------------------------
# Two series a figure at most: the simulation in slot 1 (blue, dots or a solid line), the formula in slot 2 (orange, a
# dashed line) - the dash tells them apart without colour. Light and dark are each their own steps.
STYLE = """<style>
.s{fill:#fff}.t{fill:#191919}.m{fill:#666}.g{stroke:#e6e6e6}.a{stroke:#bdbdbd}.c1{stroke:#257de0;fill:#257de0}.c2{stroke:#f47230;fill:#f47230}
@media (prefers-color-scheme:dark){.s{fill:#191919}.t{fill:#efefef}.m{fill:#9c9c9c}.g{stroke:#2e2e2e}.a{stroke:#555}
.c1{stroke:#338ced;fill:#338ced}.c2{stroke:#e76624;fill:#e76624}}
text{font:13px system-ui,-apple-system,'Segoe UI',sans-serif}.h{font-size:15px;font-weight:600}
</style>"""


def ticks(lo, hi, n=5):
    step = 10 ** math.floor(math.log10((hi - lo) / n))
    step *= next(k for k in (1, 2, 2.5, 5, 10) if (hi - lo) / (step * k) <= n)
    first = math.ceil(lo / step - 1e-9) * step
    return [first + i * step for i in range(int((hi - first) / step + 1e-9) + 1)]


def ru(text):
    """Russian numbers: a decimal comma, a true minus."""
    return re.sub(r"(?<=\d)\.(?=\d)", ",", str(text)).replace("-", "−") if re.fullmatch(r"[-\d. ]+", str(text)) else \
        re.sub(r"(?<=\d)\.(?=\d)", ",", str(text))


def label(v):
    return ru(f"{v:,.6g}".replace(",", " "))


def figure(name, title, xlabel, ylabel, series, note="", equal=False, extra=()):
    """series: (legend, xs, ys, kind) - kind "dots", "line" (slot 1) or "model" (slot 2, dashed)."""
    W, H, L, R, T, B = 720, 420, 70, 24, 84, 52
    xs = [x for s in series for x in s[1]]
    ys = [y for s in series for y in s[2]]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    if equal:
        half = max(x1 - x0, y1 - y0) / 2 * 1.08
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        x0, x1, y0, y1 = cx - half * (W - L - R) / (H - T - B), cx + half * (W - L - R) / (H - T - B), cy - half, cy + half
    pad = (y1 - y0) * 0.06 or 1
    y0, y1 = (y0 - pad, y1 + pad) if not equal else (y0, y1)
    X = lambda x: L + (x - x0) / (x1 - x0) * (W - L - R)
    Y = lambda y: H - B - (y - y0) / (y1 - y0) * (H - T - B)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" role="img" aria-label="{title}">', STYLE,
           f'<rect class="s" width="{W}" height="{H}" rx="8"/>', f'<text class="t h" x="{L}" y="24">{ru(title)}</text>']
    if note:
        out.append(f'<text class="m" x="{L}" y="44">{ru(note)}</text>')
    for v in ticks(y0, y1):
        out += [f'<line class="g" x1="{L}" x2="{W - R}" y1="{Y(v):.1f}" y2="{Y(v):.1f}"/>',
                f'<text class="m" x="{L - 8}" y="{Y(v) + 4:.1f}" text-anchor="end">{label(v)}</text>']
    for v in ticks(x0, x1, 8):
        out.append(f'<text class="m" x="{X(v):.1f}" y="{H - B + 18}" text-anchor="middle">{label(v)}</text>')
    out += [f'<line class="a" x1="{L}" x2="{W - R}" y1="{H - B}" y2="{H - B}"/>',
            f'<text class="m" x="{(L + W - R) / 2}" y="{H - 12}" text-anchor="middle">{xlabel}</text>',
            f'<text class="m" x="16" y="{(T + H - B) / 2}" text-anchor="middle" transform="rotate(-90 16 {(T + H - B) / 2})">{ylabel}</text>']
    out += [e(X, Y) for e in extra]
    legend_x = W - R
    for i, (name_, sx, sy, kind) in reversed(list(enumerate(series))):
        cls = "c2" if kind in ("model", "dots2") else "c1"
        if kind in ("dots", "dots2"):
            out += [f'<circle class="{cls}" cx="{X(x):.1f}" cy="{Y(y):.1f}" r="2.5"/>' for x, y in zip(sx, sy)]
        else:
            d = " ".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in zip(sx, sy))
            dash = ' stroke-dasharray="7 5"' if kind == "model" else ""
            out.append(f'<polyline class="{cls}" points="{d}" style="fill:none" stroke-width="2"{dash} stroke-linejoin="round"/>')
    for i, (name_, sx, sy, kind) in enumerate(series):  # the legend, right to left above the plot
        cls = "c2" if kind in ("model", "dots2") else "c1"
        width = 7.6 * len(name_) + 46
        legend_x -= width
        mark = (f'<circle class="{cls}" cx="{legend_x + 10}" cy="{T - 14}" r="4"/>' if kind in ("dots", "dots2") else
                f'<line class="{cls}" x1="{legend_x}" x2="{legend_x + 22}" y1="{T - 14}" y2="{T - 14}" stroke-width="2"'
                + (' stroke-dasharray="7 5"' if kind == "model" else "") + ' style="fill:none"/>')
        out += [mark, f'<text class="t" x="{legend_x + 28}" y="{T - 10}">{ru(name_)}</text>']
    out.append("</svg>")
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name + ".svg"), "w", encoding="utf-8") as f:
        f.write("\n".join(out) + "\n")


def fixed_pad(scene):
    scene.add("box", position=(0, 0.25, 0), size=(4, 0.5, 4), fixed=True)


# --- the models ---------------------------------------------------------------------------------------------------------
def rocket():
    """Tsiolkovsky with gravity: v(t) = Isp g0 ln(m0 / m(t)) - g t, m(t) = m0 - F t / (Isp g0)."""
    dry, fuel, thrust, isp = 200.0, 600.0, 12000.0, 282.0
    with ke.Scene() as s:
        fixed_pad(s)
        stage = s.add("cylinder", position=(0, 3.6, 0), size=(0.6, 6, 0.6), role="rigid")
        stage._set("rigid", "mass", dry, "stage.mass")
        stage._set("rigid", "propellant", fuel, "stage.propellant")
        engine = s.add_force(shape="directional", mode="constant", strength=thrust, body=stage, axis=(0, 1, 0))
        engine._set("effect", "isp", isp, "engine.isp")
        baro, gnss = stage.add_barometer(), stage.add_gnss()
        gnss.set_spec(ttff_s=1)
        rows = []
        for k in range(1, 81):
            s.step(30)
            m = s.measure(objects=[stage])
            rows.append((k * 0.5, m[f"{stage.id}/velocity y"], m[f"{stage.id}/centre y"] - 3.6, m[f"{stage.id}/mass"],
                         baro._reading("pressure"), gnss._reading("alt")))
    t = [r[0] for r in rows]
    mdot = thrust / (isp * G0)
    ideal = [isp * G0 * math.log((dry + fuel) / (dry + fuel - mdot * x)) - 9.81 * x for x in t]
    figure("rocket-speed", "Ракета: скорость ступени против закона Циолковского", "время, с", "скорость, м/с",
           [("симуляция", t, [r[1] for r in rows], "dots"), ("v = Isp·g₀·ln(m₀/m) − g·t", t, ideal, "model")],
           note=f"сухая 200 кг + топливо 600 кг, тяга 12 кН, Isp 282 с; на 40 с: {rows[-1][1]:.1f} м/с, формула {ideal[-1]:.1f}")
    isa = lambda p: (1 - (p / 101325) ** (1 / 5.25588)) / 2.25577e-5
    baro = [(r[0], isa(r[4]) - 3.6 - r[2]) for r in rows]
    gps = [(r[0], r[5] - 3.6 - r[2]) for r in rows if r[5] is not None]
    figure("rocket-height", "Ракета: ошибка высоты по барометру и по GNSS", "время, с", "показание − истина, м",
           [("барометр MS5611, 50 Гц", [b[0] for b in baro], [b[1] for b in baro], "dots"),
            ("GNSS NEO-M8N, 5 Гц", [g[0] for g in gps], [g[1] for g in gps], "dots2")],
           note="фикс держится до следующего: при 5 Гц он до 0,2 с старый, на 280 м/с это до 56 м")
    print(f"rocket: v(40 s) sim {rows[-1][1]:.2f} formula {ideal[-1]:.2f} m/s; mass {rows[-1][3]:.1f} kg; "
          f"baro error at 40 s {baro[-1][1]:.1f} m; GNSS fixes {len(gps)}, error mean {statistics.mean(g[1] for g in gps):.1f} "
          f"sd {statistics.pstdev([g[1] for g in gps]):.1f} m")


def gnss_wander():
    """A still receiver: its horizontal error a Gauss-Markov wander, sigma = CEP / 1.1774 an axis."""
    with ke.Scene() as s:
        box = s.add("box", position=(0, 0.1, 0), role="rigid")
        rx = box.add_gnss()
        rx.set_spec(ttff_s=1)
        s.run(2)
        truth = s.measure(objects=[box])
        tx, tz = truth[f"{box.id}/centre x"], truth[f"{box.id}/centre z"]
        pts = []
        for _ in range(720):  # an hour, a fix every 5 s
            s.step(300)
            p = rx._reading("position")
            pts.append((p[2] - tz, p[0] - tx))  # east, north
    cep = 2.5
    inside = sum(1 for e, n in pts if math.hypot(e, n) <= cep) / len(pts)
    circle = lambda X, Y: (f'<circle class="c2" cx="{X(0):.1f}" cy="{Y(0):.1f}" r="{X(cep) - X(0):.1f}" style="fill:none" '
                           f'stroke-width="2" stroke-dasharray="7 5"/>')
    figure("gnss-wander", "GNSS NEO-M8N стоит на месте: час фиксов", "восток, м", "север, м",
           [("фикс каждые 5 с", [p[0] for p in pts], [p[1] for p in pts], "dots"), ("CEP 2,5 м", [0], [0], "model")],
           note=f"ошибка блуждает, время корреляции 60 с; внутри CEP {inside:.0%} фиксов, по паспорту 50 %",
           equal=True, extra=[circle])
    print(f"gnss: {len(pts)} fixes, inside CEP {inside:.3f}")


def dc_motor():
    """A DC motor on a flywheel: omega(t) = (U / K)(1 - e^{-t / tau}), tau = I R / K^2."""
    U, R, K, m, r = 12.0, 1.0, 0.05, 1.0, 0.1
    with ke.Scene() as s:
        s.add("box", position=(0, 0.5, 0), size=(0.1, 1, 0.1), fixed=True)
        disk = s.add("cylinder", position=(0.2, 1, 0), size=(2 * r, 0.04, 2 * r), rotation=(0, 0, 90), role="rigid")
        disk._set("rigid", "mass", m, "disk.mass")
        hinge = s.add_joint(disk, kind="hinge", anchor=(0.2, 1, 0), axis=(1, 0, 0))
        hinge.drive("dcmotor", voltage=U, resistance=R, constant=K)
        rows = []
        for k in range(1, 121):
            s.step(5)
            ch = s.measure(joints=[hinge])
            rows.append((k * 5 / 60, abs(next(v for c, v in ch.items() if c.endswith("speed")))))
    inertia = m * r * r / 2
    tau = inertia * R / K ** 2
    t = [x[0] for x in rows]
    model = [U / K * (1 - math.exp(-x / tau)) for x in t]
    figure("dc-motor", "Мотор постоянного тока разгоняет маховик", "время, с", "скорость, рад/с",
           [("симуляция", t, [x[1] for x in rows], "dots"), ("ω = (U/K)(1 − e^(−t/τ))", t, model, "model")],
           note=f"U 12 В, R 1 Ом, K 0,05 Н·м/А, I = m r²/2 = {inertia:.4f} кг·м², τ = I R / K² = {tau:.1f} с")
    print(f"motor: omega(10 s) sim {rows[-1][1]:.2f} model {model[-1]:.2f} rad/s; tau {tau:.2f} s")


def spring():
    """A weight let go on a spring with a damper: it falls to its sag m g / k and swings about it,
    y(t) = -s + s e^{-zeta w t}(cos wd t + zeta w / wd sin wd t), s = m g / k."""
    m, k, c, g = 1.0, 200.0, 2.0, 9.81
    with ke.Scene() as s:
        weight = s.add("sphere", position=(0, 1, 0), size=(0.1, 0.1, 0.1), role="rigid")
        weight._set("rigid", "mass", m, "weight.mass")
        s.add_joint(weight, kind="spring", anchor=(0, 1, 0), to=(0, 2, 0), length=1.0, stiffness=k, damping=c)
        rows = []
        for i in range(1, 181):
            s.step(1)
            rows.append((i / 60, s.measure(objects=[weight])[f"{weight.id}/centre y"] - 1))
    w = math.sqrt(k / m)
    zeta = c / (2 * math.sqrt(k * m))
    wd = w * math.sqrt(1 - zeta ** 2)
    sag = m * g / k
    t = [x[0] for x in rows]
    model = [-sag + sag * math.exp(-zeta * w * x) * (math.cos(wd * x) + zeta * w / wd * math.sin(wd * x)) for x in t]
    figure("spring", "Груз отпустили на пружине с демпфером", "время, с", "смещение от длины покоя, м",
           [("симуляция", t, [x[1] for x in rows], "dots"), ("y(t): провис mg/k, ζ = c / 2√(km)", t, model, "model")],
           note=f"m 1 кг, k 200 Н/м, c 2 Н·с/м: провис {sag * 100:.1f} см, f = √(k/m)/2π = {w / 2 / math.pi:.2f} Гц, ζ = {zeta:.3f}")
    worst = max(abs(a[1] - b) for a, b in zip(rows, model))
    print(f"spring: sag {sag * 1000:.1f} mm f {w / 2 / math.pi:.3f} Hz zeta {zeta:.4f}; worst gap {worst * 1000:.2f} mm")


def imu_noise():
    """A still accelerometer: white noise sigma = rho sqrt(f / 2), through the first-order low-pass sqrt(a / (2 - a))."""
    with ke.Scene() as s:
        box = s.add("box", position=(0, 0.1, 0), role="rigid")
        imu = box.add_imu(face="+y", model="MPU-6050")
        s.run(1)
        z = []
        for _ in range(3000):
            s.step(1)
            z.append(imu.accel[2])
        spec = imu.spec
    f, B = spec["rate_hz"], spec["bandwidth_hz"]
    a = 1 - math.exp(-2 * math.pi * B / f)
    sigma = spec["accel_noise_ug_rthz"] * 1e-6 * G0 * math.sqrt(f / 2) * math.sqrt(a / (2 - a))
    mean, sd = statistics.mean(z), statistics.pstdev(z)
    width = sigma / 4
    bins = {}
    for v in z:
        bins[math.floor((v - mean) / width)] = bins.get(math.floor((v - mean) / width), 0) + 1
    keys = range(min(bins), max(bins) + 1)
    xs = [(i + 0.5) * width * 1000 for i in keys]
    ys = [bins.get(i, 0) / len(z) / width / 1000 for i in keys]
    model = [math.exp(-(x / 1000) ** 2 / (2 * sigma ** 2)) / (sigma * 1000 * math.sqrt(2 * math.pi)) for x in xs]
    figure("imu-noise", "Акселерометр MPU-6050 лежит: разброс 3000 показаний", "отклонение от среднего, мм/с²",
           "плотность, 1/(мм/с²)", [("симуляция", xs, ys, "dots"), ("нормальное, σ по паспорту", xs, model, "model")],
           note=f"σ = ρ√(f/2)·√(a/(2−a)) = {sigma * 1000:.1f} мм/с²; измерено {sd * 1000:.1f}; среднее {mean:.3f} м/с²")
    print(f"imu: sigma model {sigma * 1000:.2f} measured {sd * 1000:.2f} mm/s^2; mean {mean:.4f}")


if __name__ == "__main__":
    for run in (rocket, gnss_wander, dc_motor, spring, imu_noise):
        run()
