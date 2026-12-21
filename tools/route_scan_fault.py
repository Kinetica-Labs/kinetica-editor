"""Perturb lidar returns in the offline referee without changing indices or timestamps."""


def mask_scans(pilot):
    import json
    import math
    import os
    from random import Random

    config = json.loads(os.environ["KE_ROUTE_SCAN_FAULT"])
    loss = float(config.get("loss", 0.))
    start = float(config.get("start_s", 8.))
    duration = float(config.get("blackout_s", 0.))
    sector = float(config.get("sector_deg", 360.))
    centre = float(config.get("centre_deg", 0.))
    stride = config.get("stride", 1)
    sigma = float(config.get("sigma_m", 0.))
    if not (0 <= loss <= 1 and 0 <= start < math.inf and 0 <= duration < math.inf
            and 0 < sector <= 360 and -180 <= centre <= 180
            and type(stride) is int and stride >= 1 and 0 <= sigma < math.inf):
        raise ValueError("Invalid scan fault")
    rng = Random(config["seed"])
    noise = Random(int(config["seed"]) ^ 0xA173)
    stamp = masked = None

    def observe(scan, attitude, speed_mps, *, dt):
        nonlocal stamp, masked
        # A scan may be read by many control ticks. Sample its mask exactly once.
        if scan["sample_ns"] != stamp or masked is None:
            stamp = scan["sample_ns"]
            blind = start <= stamp*1.e-9 < start+duration
            fov = scan.get("fov_h_deg", 360.)
            count = len(scan["ranges"])
            intervals = count if fov == 360 else count-1
            step = fov/max(intervals, 1)
            ranges = []
            for i, value in enumerate(scan["ranges"]):
                # Never pack surviving beams at new angles. Preserve absent returns.
                drop = blind or rng.random() < loss
                error = noise.gauss(0., sigma) if sigma else 0.
                angle = math.remainder((i-intervals/2)*step-centre, 360.)
                if drop or abs(angle) > sector/2 or (i-count//2) % stride:
                    value = -1.
                elif sigma and value > 0:
                    value = max(0., value+error)
                ranges.append(value)
            masked = dict(scan, ranges=ranges)
        return pilot(masked, attitude, speed_mps, dt=dt)

    return observe
