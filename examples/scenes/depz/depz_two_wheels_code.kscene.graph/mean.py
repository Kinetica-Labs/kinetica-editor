# Inputs and output are in radians. Save to update the node.
Angle = float


def compute(left: Angle, right: Angle) -> Angle:
    return (left + right) / 2
