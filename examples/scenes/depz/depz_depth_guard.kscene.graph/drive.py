"""Keep physical stick calibration and neural observation scales in one place."""
from os import environ

# Simulator experiment overrides. Limit the wheel request to retain balance authority.
limits = (1.28, 3.30) if globals().get("CORRIDOR") else (1.10, 2.95)
LINEAR = float(environ.get("KE_ROUTE_LINEAR", limits[0]))
ANGULAR = float(environ.get("KE_ROUTE_ANGULAR", limits[1]))
if not (0 < LINEAR <= 1.5 and 0 < ANGULAR <= 4.0):
    raise ValueError("Invalid drive envelope")
RATE_SCALE = 2.*LINEAR/.55
