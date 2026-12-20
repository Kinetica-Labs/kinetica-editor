"""Distil a local steering teacher on sequences of synthetic metric depth and masks."""
import argparse
from pathlib import Path

import numpy as np
import torch
from torch import nn


DEST = (Path(__file__).resolve().parents[1] /
        "examples/scenes/depz/depz_stereo_brain.kscene.graph/model.npz")
STEPS = 6


class Brain(nn.Module):
    def __init__(self, inputs=26):
        super().__init__()
        self.cnn = nn.Sequential(
            nn.Conv2d(2, 8, 3, 2, 1), nn.ReLU(),
            nn.Conv2d(8, 12, 3, 2, 1), nn.ReLU(),
            nn.Conv2d(12, 8, 3, 2, 1), nn.ReLU())
        self.embed = nn.Linear(8 * 4 * 8, 24)
        self.memory = nn.GRU(24, 16, batch_first=True)
        self.head = nn.Sequential(nn.Linear(inputs, 40), nn.Tanh(), nn.Linear(40, 16),
                                  nn.Tanh(), nn.Linear(16, 2))

    def forward(self, images, state):
        b, t = images.shape[:2]
        features = self.cnn(images.flatten(0, 1)).reshape(b, t, -1)
        h, _ = self.memory(self.embed(features).tanh())
        if state.shape[-1] == 9 and self.head[0].in_features == 26:
            state = nn.functional.pad(state, (0, 1))
        return self.head(torch.cat((h, state), -1))


def examples(n, device, generator, steps=STEPS):
    """Render cropped wall faces, floor and side walls at the pooled resolution."""
    def rand(a=0., b=1., shape=(n, 1, 1)):
        return torch.rand(shape, device=device, generator=generator) * (b - a) + a

    t = torch.arange(1-steps, 1, device=device)[None, :, None] * rand(.07, .15)
    speed = rand(-.08, .52)
    yaw = t * rand(-.85, .85)
    pitch = rand(-.11, .11) + .03 * (t * 9.).sin()
    ray = (torch.arange(64, device=device) - 31.5) / 41.70
    # A plane crossing the optical axis, clipped to the obstacle's lateral extent.
    tilt = rand(-.78, .78) - yaw
    dist = rand(.39, 2.65) - speed * t
    centre = rand(-.9, .9) - yaw * dist
    half = rand(.10, .77)
    face = (dist - tilt * (centre + .05)) / (1. - tilt * ray).clamp_min(.15)
    hit = ((face * ray - .05 - centre).abs() < half) & (face > .12) & (rand() > .22)
    left, right = rand(.49, 3.2), rand(.49, 3.2)
    wall = torch.minimum((left - .05) / (-ray-yaw).clamp_min(.01),
                         (right + .05) / (ray+yaw).clamp_min(.01))
    depth = torch.minimum(torch.where(hit, face, 6.), wall)
    side = ray * depth - .05
    ahead = depth + .217
    # The teacher sees the clean corridor. The student gets only corrupted images.
    risk = ((1.41 + .26 * speed - ahead) / .72).clamp(0, 1)
    risk *= ((.47 - side.abs()) / .19).clamp(0, 1)
    danger = risk.amax(-1, keepdim=True)
    skew = (risk * side.clamp(-.36, .36)).sum(-1, keepdim=True) / (risk.sum(-1, keepdim=True) + .1)
    bearing = (rand(-1.65, 1.65) * rand().square() - yaw).clamp(-1.5, 1.5)
    distance = (rand(.17, 1.18) - speed*t).clamp(.08, 1.5)
    # Stick units. Match the existing balance loop's maximum cruise command.
    turn = (2.4*bearing - .48 * danger * (skew*7.).clamp(-1., 1.)).clamp(-.68, .68)
    throttle = (.82*distance).clamp_max(.38) * bearing.cos()**4 * (1.-.65*turn.abs())
    throttle *= 1. - danger
    # Sample time windows along both sides of a bypass, including off-course
    # recovery, a face disappearing from view and the return to the centreline.
    bypass = rand() < .50
    offset = rand(-.36, .36)
    sign = torch.where(offset < .10, 1., -1.)
    width = rand(.24, .45)
    d = rand(-1.6, 1.70) - t * speed

    def profile(s):
        ramp = ((1.38-s)/1.28).clamp(0., 1.)
        # Keep both wheels outside the far corner, then merge into the lane.
        # The camera is forward of the axle; the wheel envelope extends 0.30 m
        # behind it. A return immediately after the face clips the rear wheel.
        exit_ramp = ((s+1.61)/.96).clamp(0., 1.)
        return (offset + sign*(width+.66)) * ramp * exit_ramp

    y = profile(d) + rand(-.48, .48) * rand()
    course = (rand(-1.1, 1.1) - yaw).clamp(-1.45, 1.45)
    look = rand(.36, .66)
    desired = course + torch.atan2(profile(d-.36) - y, torch.full_like(d, .36))
    # Vary the outer wall at the exit. Avoid getting pinned against it when
    # returning from a detour. Its depth is observable in the image, not the state.
    exit_wall = (rand() < .45) & (d < -.10)
    wall_depth = rand(.51, 1.25) - t*speed
    boundary = (ray*sign > rand(.04, .42)) & exit_wall
    wall = torch.where(boundary, wall_depth, wall)
    desired -= sign * exit_wall * ((1.10-wall_depth)/.55).clamp(0., 1.) * .24
    turn = torch.where(bypass, (2.3*desired).clamp(-.68, .68), turn)
    drive = .36 * desired.clamp(-1.57, 1.57).cos()**3 * (1.-.56*turn.abs())
    throttle = torch.where(bypass, drive, throttle)
    bearing = torch.where(bypass, (course - torch.atan2(y, look)).clamp(-1.5, 1.5), bearing)
    distance = torch.where(bypass, torch.hypot(look, y).clamp_max(1.5), distance)
    # Render the near face only where it actually projects into the field of view.
    c, s = course.cos(), course.sin()
    den = c + s*ray
    plane = (d - .217*c + .05*s) / den.clamp_min(.03)
    lateral = y - s*(plane+.217) + c*(plane*ray-.05)
    visible = (den > 0) & (plane > .15) & ((lateral-offset).abs() < width)
    depth = torch.where(bypass, torch.minimum(wall, torch.where(visible, plane, 6.)), depth)
    memory = torch.cat([torch.ones_like(d), d, y, course, offset.expand_as(d)], -1)
    state = torch.cat([bearing, distance, speed.expand_as(yaw), pitch, memory*bypass], -1)
    labels = torch.cat((throttle, turn), -1)

    v = (torch.arange(32, device=device)[:, None] - 15.5) / 41.70
    slope = v - pitch[..., None]
    floor = .78 / slope.clamp_min(.01)
    z = depth[:, :, None, :]
    z = torch.where(.78 - z*slope < rand(.84, 1.65)[..., None], z, 6.)
    z = torch.minimum(floor, z)
    # The left 96 columns have no SGBM correspondences with this disparity range.
    valid = (z > .35) & (ray > -.48)
    mask = valid.float() * rand(.66, 1., (n, steps, 32, 64))
    mask *= (rand(shape=mask.shape) > rand(.01, .17)[..., None])
    gap = (ray - rand(-.46, .46)).abs() < rand(.05, .53)
    mask *= ~(gap & (rand(shape=(n, steps, 1)) < .24))[:, :, None, :]
    z = z * rand(.97, 1.03, z.shape)
    return torch.stack((mask*(z/3.5).clamp_max(1.), mask), dim=2), state, labels


@torch.no_grad()
def evaluate(model, batch):
    images, state, labels = batch
    masked = images.clone()
    masked[:, -1, :, :, 18:49] = 0.
    errors = {}
    for name, samples, frames in (("all", images, STEPS), ("masked", masked, STEPS),
                                  ("masked_one", masked, 1)):
        out = model(samples[:, -frames:], state[:, -frames:])[:, -1]
        errors[name] = [round(x, 5) for x in (out - labels[:, -1]).abs().mean(0).tolist()]
    return errors


def corner_windows(n, device, generator):
    """Relabel narrow exits, including stops alongside the outer wall.

    A short preview tracks a lane with room for the full wheel diameter.
    Heading errors and stalled speeds cover states visited by the student.
    """
    def rand(a, b):
        return torch.rand((n, 1, 1), device=device, generator=generator)*(b-a)+a

    state = torch.empty((n, STEPS, 9), device=device)
    labels = torch.empty((n, STEPS, 2), device=device)
    side = torch.where(rand(0., 1.) < .5, -1., 1.)
    offset = .1 - side*rand(.05, .3)
    speed = rand(-.03, .34)
    time = torch.arange(1-STEPS, 1, device=device)[None, :, None] * .10
    progress = rand(-.22, 1.38) + time*speed
    # Model the measured near face as the origin. Stay alongside it before
    # turning back. The outside wall limits how late this turn can start.
    def lane(s):
        return (.92 - .56*(s-.44).relu() - .34*(s-.93).relu()).clamp_min(.03)

    y = lane(progress) + rand(-.19, .19)
    alignment = (rand(-.26, .93) + time*rand(-.6, .60)).clamp(-.5, 1.1)
    aim = alignment + torch.atan2(lane(progress+.30) - y, torch.full_like(y, .30))
    lateral = offset + side*y
    state[..., 0:1] = (side*alignment - torch.atan2(lateral, rand(.4, .63))).clamp(-1.5, 1.5)
    state[..., 1:2] = torch.hypot(lateral, rand(.40, .63))
    state[..., 2:3] = speed
    state[..., 3:4] = rand(-.10, .08)
    state[..., 4:5] = 1.
    state[..., 5:6] = -progress
    state[..., 6:7] = lateral
    state[..., 7:8] = side*alignment
    state[..., 8:9] = offset
    labels[..., 1:2] = side * (2.35*aim).clamp(-.68, .68)
    labels[..., 0:1] = .29 * aim.clamp(-1.57, 1.57).cos()**3 * (1.-.6*labels[..., 1:2].abs())
    ray = (torch.arange(64, device=device)-31.5)/41.70
    # The block is leaving the camera's inner edge. On the opposite side
    # the adjacent wall can come into view as the robot slows down.
    outward = ray*side
    wall_angle = .90-alignment
    wall_gap = (rand(.45, .87) - (y-lane(progress))).clamp_min(.35)
    z = wall_gap/(wall_angle.cos() + outward*wall_angle.sin()).clamp_min(.03) - .217
    z = torch.where((outward > -.03) & (progress < rand(.4, 1.1)), z, 3.5)
    inner = (y-.35)/(-outward).clamp_min(.03)
    z = torch.minimum(z, torch.where(progress+inner < .78, inner, 3.5))
    valid = ((ray > -.48) & (z > .35))[:, :, None, :]
    mask = torch.rand((n, STEPS, 32, 64), generator=generator, device=device)
    mask = (.62+.38*mask) * valid * (mask > .08)
    images = torch.stack((mask*(z[:, :, None, :]/3.5).clamp(0, 1), mask), dim=2)
    return images, state, labels


def train(steps, seed, device, output, resume=None):
    torch.set_num_threads(3)
    torch.manual_seed(seed)
    rng = torch.Generator(device=device).manual_seed(seed)
    test = examples(512, device, torch.Generator(device=device).manual_seed(40128))
    model = Brain(25).to(device)
    if resume:
        with np.load(resume, allow_pickle=False) as weights:
            state = {k: torch.from_numpy(weights[k]) for k in weights.files}
        # The last input is fitted again by train_clearance after refinement.
        if state["head.0.weight"].shape == (40, 26):
            state["head.0.weight"] = state["head.0.weight"][:, :25]
        model.load_state_dict(state)
    print("device", device, "parameters", sum(p.numel() for p in model.parameters()), flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, steps, eta_min=.00022)
    print("initial", evaluate(model, test), flush=True)
    for step in range(1, 1 if resume else steps+1):
        x, state, labels = examples(80, device, rng)
        error = model(x, state) - labels
        loss = (4 * error[..., 0].square() + error[..., 1].square()).mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 1.)
        opt.step()
        schedule.step()
        if step % 500 == 0 or step == steps:
            print(step, "MAE", evaluate(model, test), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    refine(model, device, torch.Generator(device=device).manual_seed(seed+1), test)
    train_clearance(model, device, seed)
    np.savez(output, **{k: v.detach().cpu().numpy() for k, v in model.state_dict().items()})


def refine(model, device, rng, test):
    """Keep the visual encoder fixed while correcting the steering head."""
    opt = torch.optim.AdamW(model.head.parameters(), lr=.001)
    for k in range(1600):
        regular = examples(48, device, rng)
        corners = corner_windows(40, device, rng)
        x, state, labels = (torch.cat(items) for items in zip(regular, corners))
        with torch.no_grad():
            features = model.cnn(x.flatten(0, 1)).reshape(len(x), STEPS, -1)
            h, _ = model.memory(model.embed(features).tanh())
        error = model.head(torch.cat((h, state), -1)) - labels
        loss = (4*error[..., 0].square() + error[..., 1].square()).mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
    print("refined MAE", evaluate(model, test), flush=True)


def train_clearance(model, device, seed):
    """Distil recovery from an adjacent wall into one extra column of the first dense layer."""
    rng = torch.Generator(device=device).manual_seed(seed+2)
    with torch.no_grad():
        images, state, _ = corner_windows(512, device, rng)
        encoded = model.cnn(images.flatten(0, 1)).reshape(len(state), STEPS, -1)
        h, _ = model.memory(model.embed(encoded).tanh())
        base = model.head[0](torch.cat((h, state), -1))
        tail = model.head[1:]
        original = tail(base)
        # Counterfactual side returns. Preserve the nominal trajectory on clear
        # observations, but turn away when the stop interlock blocks travel.
        proximity = torch.rand((*base.shape[:2], 1), generator=rng, device=device)*2-1
        expected = original.clone()
        expected[..., 1:] = (expected[..., 1:] - .85*proximity).clamp(-.68, .68)
    model.requires_grad_(False)
    column = nn.Parameter(torch.zeros(40, 1, device=device))
    opt = torch.optim.Adam([column], lr=.016)
    for _ in range(350):
        error = tail(base + proximity*column.T) - expected
        loss = (6*error[..., 0].square() + error[..., 1].square()).mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
    widened = nn.Linear(26, 40).to(device)
    with torch.no_grad():
        widened.weight.copy_(torch.cat((model.head[0].weight, column), 1))
        widened.bias.copy_(model.head[0].bias)
    model.head[0] = widened


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=8500)
    parser.add_argument("--seed", type=int, default=4231)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--output", type=Path, default=DEST)
    parser.add_argument("--refine", type=Path, help="Refine the head of an existing checkpoint only")
    args = parser.parse_args()
    train(args.steps, args.seed, args.device, args.output, args.refine)
