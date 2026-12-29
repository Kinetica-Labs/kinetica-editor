"""Fetch only the pinned MIT-licensed Go2 controller files and verify them before use."""

import hashlib
import os
import tempfile
from urllib.request import urlopen

from yard import ROOT

REVISION = "afb0792b0f7fc7fec649f10ed5ca104e33e70373"
SOURCE = f"https://raw.githubusercontent.com/Kinetica-Labs/kinetica-plugins/{REVISION}"
DEST = ROOT / "build/depz-controllers" / REVISION
FILES = {
    "LICENSE": "327e467eef74bfbb4fdd493671a9f544a43fb1172d7c177bc1b2df3c481e400d",
    "arena/judge.py": "d6f475eb8bf39e62fdc4f5657362a7b04ec8d68dbfbf82dcb71a6e1517de59de",
    "arena/ros.py": "2c71e066ad995d7796e2e73b26c8ba6bed4ade731f9d1fb284f219048d090ae0",
    "arena/examples/dog-nav/best.json": "3a204015f5785f091fe1ae89f892e6e54ab3a36fe34c095e9ebef557aef759fe",
    "arena/examples/dog-nav/controller.py": "ab2a8c3b0181276d5cbf63b9dffa08eb06dcfbbea9c1224f2a650808c619d56e",
    "arena/examples/dog-nav/recovery.py": "eddb3d98efb3979b6901fd96ff766a146df31b9fda8586fc3f6f060f9353c529",
    "ros2/frames.py": "97eb874638f35ab2e43f228ce1238c7136c5269da3db7a5afe516b65665febb6",
    "ros2/lidar_cloud.py": "85b148c3495fd2e69418d5f919ccc5380da9b1f558e739350939c5e02b23300d",
}


def verify(data, name):
    if hashlib.sha256(data).hexdigest() != FILES[name]:
        raise ValueError(f"Controller file differs from the pinned revision: {name}")


def install():
    for name, digest in FILES.items():
        path = DEST / name
        if path.is_file():
            verify(path.read_bytes(), name)
            continue
        nearby = ROOT.parent / "kinetica-plugins" / name
        data = nearby.read_bytes() if nearby.is_file() else b""
        if hashlib.sha256(data).hexdigest() != digest:
            with urlopen(f"{SOURCE}/{name}", timeout=25) as stream:
                data = stream.read(2**20)
        verify(data, name)
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as copy:
            copy.write(data)
        os.replace(copy.name, path)
    return DEST / "arena"


if __name__ == "__main__":
    print(install())
