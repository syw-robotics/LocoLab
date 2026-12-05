"""Locations of the robot source bundles pinned by this LocoLab revision."""

import os
from pathlib import Path

RELEASE = "v1"
SHA256 = {
    "as2": "f15a563bba84e9e8f2624695b4f721c7bb74e030e0cce823a5a32312a38e8a29",
    "b2": "77e0a39aaaad638fd414588978e3380506023dd3439364fb0bba2a2b46aa05cc",
    "g1": "51110ac2c37878672a0abd9d4eda5266a3486f941178a4b5e698d96951f18bfd",
    "go2": "794c5bc1d9d3fdc29f34981afa32a3d467eb84533eea4c196a041cd1cf9e712a",
    "go2w": "0602539b3191c6637afc5bd69c8516adbff52f1d1c7887df723a6cda5218375d",
}


def robot_directory(robot: str, *, required: bool = True) -> Path:
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "locolab" / "robots"
    root = Path(os.environ.get("LOCOLAB_ASSET_CACHE", cache)).expanduser().resolve()
    directory = root / robot / SHA256[robot]
    if required and not directory.is_dir():
        raise FileNotFoundError(f"Missing {robot} assets. Run: python -m locolab.assets.robots fetch {robot}")
    return directory
