"""Compare frozen stereo policies on held-out viewpoints, including simulated depth loss."""
import argparse
from pathlib import Path

import numpy as np
import torch
from train_stereo_cnn import Pilot, samples, supervise


def load_pilot(path):
    model = Pilot().eval()
    with np.load(path) as data, torch.no_grad():
        for i, parameter in enumerate(model.parameters()):
            array = data[f"{'wb'[i % 2]}{i // 2}"]
            if array.shape != tuple(parameter.shape) or not np.isfinite(array).all():
                raise ValueError(f"{path}: invalid parameter {i}")
            parameter.copy_(torch.from_numpy(array))
    return model


def observations(images):
    """Drop whole 8x8 tiles in both channels. Never interpret a hole as a valid depth."""
    yield "clean", images
    draw = torch.rand(images[:, :1].shape, generator=torch.Generator().manual_seed(513))
    for percent in (10, 25, 50):
        yield f"drop_{percent}", images * (draw >= percent / 100.)


@torch.no_grad()
def evaluate(folder, paths, cruise=None):
    images, labels = samples(folder)
    targets = supervise(labels, cruise)
    limit = .52 if cruise is None else cruise / 1.28
    print("model,condition,frames,stops,mae_drive,mae_turn,p95_turn,wrong_sign,strong_turns")
    for path in paths:
        model = load_pilot(path)
        for name, x in observations(images):
            active = x[:, 1].mean((1, 2)) >= .35
            if not active.any():
                print(f"{path},{name},{len(x)},{len(x)},,,,,")
                continue
            prediction = model(x[active])
            prediction[:, 0].clamp_(-limit, limit)
            prediction[:, 1].clamp_(-1., 1.)
            target = targets[active]
            error = (prediction - target).abs()
            strong = target[:, 1].abs() > .15
            wrong = (prediction[:, 1] * target[:, 1] < 0) & strong
            print(f"{path},{name},{len(x)},{int((~active).sum())},{error[:, 0].mean():.5f},"
                  f"{error[:, 1].mean():.5f},{error[:, 1].quantile(.95):.5f},{int(wrong.sum())},{int(strong.sum())}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("holdout", type=Path)
    parser.add_argument("weights", type=Path, nargs="+")
    parser.add_argument("--cruise", type=float, help="Use the same sprint targets as in training")
    args = parser.parse_args()
    torch.set_num_threads(3)
    evaluate(args.holdout, args.weights, args.cruise)
