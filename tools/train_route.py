"""Learn a two-axis policy by backpropagating through noisy closed-loop rollouts."""
import argparse
import csv
import json
import math
from pathlib import Path
import runpy
import torch
from torch import nn

ROAD = Path(__file__).resolve().parents[1]/"examples/scenes/two_wheels_route.kscene.graph"
STEER = runpy.run_path(str(ROAD/"steering.py"))


def rollout(net, n, steps, difficulty, cascade=False, tracking_weight=1., *, tunnel=False):
    if tunnel and not cascade:
        raise ValueError("Tunnel rollouts require the yaw cascade")
    # Signed lateral error and robot yaw relative to the directed curve.
    # The simulator supplies neither of these: the deployed node uses its EKF.
    def uniform(bound):
        return (torch.rand(n)*2-1)*bound
    dt = .12
    # Include both recovery and established tracking in every minibatch.
    scale = torch.where(torch.rand(n) < .4, .12, 1.) * difficulty
    d = uniform(1.1)*scale
    a = uniform(math.pi)*scale
    v, w = uniform(.35), uniform(.8)
    base = uniform(.58)
    phase, freq = uniform(math.pi), 1.2+uniform(.85)
    amp = uniform(.55)
    gain_v, gain_w = 1+uniform(.09), 1+uniform(.23)
    tau_v, tau_w = .46+uniform(.16), .12+uniform(.065)
    disturbed = torch.rand(n) < .45
    shove, spin = uniform(.5)*disturbed, uniform(1.6)*disturbed
    noise = torch.randn(steps, 4, n)
    if cascade:
        # Mix lidar-only corridors with the mapped line, including localization noise.
        walls = torch.rand(n) < .65
        if tunnel:
            # Stay inside the lane estimator's operating regime and vary the entry speed.
            walls.fill_(True)
            d, a = .22*d, .13*a
            v = .55+uniform(.63)
            shove, spin = .20*shove, .18*spin
        vs = torch.where(walls, 1.28, 1.10)
        ws = torch.where(walls, STEER["CORRIDOR_RATE"], STEER["OPEN_RATE"])
        curve_noise = .045*torch.randn(steps, n)
        tau_w = .20+uniform(.075)
        heading_error = torch.zeros_like(a)
        filtered = w
    last = None
    cost = 0.
    for t in range(steps):
        if t == steps//3:
            d, a = d+shove, a+spin
            if cascade:
                heading_error = (heading_error-spin).clamp(-STEER["MAX_ERROR"], STEER["MAX_ERROR"])
        k = base+amp*phase.sin()
        future = base+amp*(phase+.20*freq).sin()
        obs = a + .019*noise[t,1]
        if cascade:
            seen = torch.where(walls, k+curve_noise[t], k)
            measured = filtered + .055*noise[t,3]
            state = torch.stack([d+.018*noise[t,0], obs.sin(), obs.cos(), seen,
                                 torch.where(walls, seen, future), v/vs+.03*noise[t,2],
                                 measured/(2*vs/.55)],1)
        else:
            state = torch.stack([d+.025*noise[t,0], obs.sin(), obs.cos(), k, future,
                                 v/.55+.04*noise[t,2], w/2+.038*noise[t,3]],1)
        u = net(state)
        linear, angular = u.unbind(1)
        v = v + (((vs if cascade else .55)*gain_v*linear-v)*dt/(dt+tau_v)).clamp(-1.02*dt,1.02*dt)
        # Fit the command response measured at the axle on the reference floor.
        # Scrubbing makes small differential commands much weaker than ideal rolling.
        if cascade:
            request = angular*ws
            desired = request + STEER["COURSE_GAIN"]*heading_error
            stick = (angular+STEER["RATE_GAIN"]*(desired-measured)).clamp(-1,1)
            # Approximate 100 ms axle response from direct-drive traces at cruise.
            rate = stick*torch.where(walls, .32+1.30*stick.abs(), 1.43*stick.abs())
        else:
            rate = angular*(.035 + .81*angular.abs()**3) * (1. + .45*(1-(v/.55).abs()))
        w = w + ((gain_w*rate-w)*dt/(dt+tau_w)).clamp(-6.6*dt,6.6*dt)
        if cascade:
            filtered = filtered+(1-math.exp(-dt/.05))*(w-filtered)
            heading_error = (heading_error+dt*(request-w)).clamp(-STEER["MAX_ERROR"], STEER["MAX_ERROR"])
        forward = v*a.cos()
        ds = dt*forward/(1-k*d).clamp(.5,1.8)
        d = d + dt*v*a.sin()
        a = a + dt*w-k*ds
        phase = phase+ds*freq
        # Penalize drift, wrong-way motion, excessive yaw and actuator chatter.
        err = 4.*tracking_weight*(torch.sqrt(d*d+.003)-.003**.5) + 1.1*(1-a.cos())
        target = (.78-.135*k.abs())*vs if cascade else .39
        if tunnel:
            target = 1.12-.24*k.abs()
        err = err + 4.5*(v-target*a.cos().clamp_min(0.))**2 + .05*w*w + .10*linear**4
        if last is not None:
            err = err + .16*(u-last).square().sum(1)
        last = u
        cost = cost + err*(1.+t/steps)
    return (cost/steps + .85*d.square() + .25*(1-a.cos())).mean()


def train(out, iterations, seed, refine=False, tracking_weight=1.):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    net = nn.Sequential(nn.Linear(7,24),nn.Tanh(),nn.Linear(24,16),nn.Tanh(),nn.Linear(16,2),nn.Tanh())
    if refine:
        layers = json.loads((ROAD/"model.json").read_text())["layers"]
        with torch.no_grad():
            for layer, (weight, bias) in zip(net[::2], layers, strict=True):
                layer.weight.copy_(torch.tensor(weight))
                layer.bias.copy_(torch.tensor(bias))
    optim = torch.optim.Adam(net.parameters(), lr=.007)
    out.mkdir(parents=True, exist_ok=True)
    best = math.inf
    with (out/"training.csv").open("w") as log:
        history = csv.writer(log)
        history.writerow(["iteration","heldout_rollout_loss"])
        for i in range(iterations+1):
            if i % 25 == 0 or i == iterations:
                with torch.no_grad(), torch.random.fork_rng(devices=[]):
                    torch.manual_seed(90161)
                    val = float(rollout(net,512,40,1.,refine,tracking_weight))
                history.writerow([i,val])
                log.flush()
                if val < best:
                    best = val
                    weights = [[m.weight.tolist(),m.bias.tolist()] for m in net if isinstance(m,nn.Linear)]
                    model = dict(layers=weights, seed=seed, iteration=i, validation_loss=val)
                    if refine:
                        model["training"] = "cascade"
                    model["tracking_weight"] = tracking_weight
                    tmp = out/"checkpoint.tmp"
                    tmp.write_text(json.dumps(model,allow_nan=False,separators=(",",":"))+"\n")
                    tmp.replace(out/"model.json")
                if i % 100 == 0 or i == iterations:
                    print(i,round(val,5),flush=True)
            if i == iterations:
                break
            fraction = .5*(1+math.cos(math.pi*i/iterations))
            optim.param_groups[0]["lr"] = .00008+.0012*fraction if refine else .0004+.0066*fraction
            optim.zero_grad()
            loss = rollout(net,128,42,1. if refine else min(1.,.25+i/350),refine,tracking_weight)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 2.)
            optim.step()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path)
    parser.add_argument("--refine",action="store_true",help="Fine-tune the shipped policy with the yaw cascade")
    parser.add_argument("--tracking-weight", type=float, default=1., help="Multiplier on lateral error cost")
    parser.add_argument("--iterations",type=int,default=900)
    parser.add_argument("--seed",type=int,default=4815)
    args = parser.parse_args()
    folder = args.out or Path("outputs/route")/("refinement" if args.refine else "training")
    if (folder/"model.json").resolve() in {(ROAD/name).resolve() for name in ("model.json", "model_course.json")}:
        parser.error("Use a separate training directory to preserve the deployed policy")
    if not 0 < args.tracking_weight < math.inf or args.iterations < 1:
        parser.error("Tracking weight and iteration count must be positive and finite")
    train(folder,args.iterations,args.seed,args.refine,args.tracking_weight)
