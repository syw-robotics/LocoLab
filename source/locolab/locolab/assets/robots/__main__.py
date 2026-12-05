"""Fetch one robot and prepare its USD files for offline training."""

import argparse
import fcntl
import hashlib
import http.client
import shutil
import tarfile
import tempfile
import time
import urllib.error
import urllib.request
from importlib import import_module
from pathlib import Path

from .store import RELEASE, SHA256, robot_directory


def download(robot: str, archive: Path) -> None:
    url = f"https://github.com/syw-robotics/LocoLab-Assets/releases/download/{RELEASE}/{robot}.tar.gz"
    offline = f"python -m locolab.assets.robots fetch {robot} --archive /path/to/{robot}.tar.gz"
    print(f"Downloading {url}", flush=True)
    for attempt in range(3):
        try:
            with urllib.request.urlopen(url, timeout=120) as response, archive.open("wb") as output:
                shutil.copyfileobj(response, output)
                size = response.headers.get("Content-Length")
                if size is not None and output.tell() != int(size):
                    raise http.client.IncompleteRead(b"", int(size) - output.tell())
            return
        except urllib.error.HTTPError as exc:
            exc.close()
            if exc.code == 404:
                raise SystemExit(
                    f"Release {RELEASE} asset {robot}.tar.gz was not found (HTTP 404).\n{offline}"
                ) from exc
            if not (exc.code in (408, 429) or 500 <= exc.code < 600) or attempt == 2:
                raise SystemExit(f"Download failed ({exc}).\n{offline}") from exc
        except (urllib.error.URLError, ConnectionError, TimeoutError, http.client.IncompleteRead) as exc:
            if attempt == 2:
                raise SystemExit(f"Download failed ({exc}).\n{offline}") from exc
        delay = 2**attempt
        print(f"Download interrupted. Retrying in {delay}s.", flush=True)
        time.sleep(delay)


def fetch(robot: str, archive: Path | None = None) -> None:
    directory = robot_directory(robot, required=False)
    directory.parent.mkdir(parents=True, exist_ok=True)
    with (directory.parent / ".fetch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not directory.exists():
            with tempfile.TemporaryDirectory(dir=directory.parent) as tmp:
                if archive is None:
                    archive = Path(tmp) / "bundle.tar.gz"
                    download(robot, archive)
                source = Path(tmp) / "source"
                try:
                    stream = archive.open("rb")
                except OSError as exc:
                    raise SystemExit(f"Could not read robot archive {archive}: {exc.strerror}") from exc
                with stream:
                    if hashlib.file_digest(stream, "sha256").hexdigest() != SHA256[robot]:
                        raise SystemExit(f"SHA-256 mismatch for {archive}. Expected {SHA256[robot]}.")
                    stream.seek(0)
                    with tarfile.open(fileobj=stream, mode="r:gz") as bundle:
                        bundle.extractall(source, filter="data")
                source.rename(directory)

        # Import the training configuration so preparation uses exactly its conversion flags.
        model = {"go2": "Go2", "go2w": "Go2W"}.get(robot, robot.upper())
        cfg = import_module(f"locolab.assets.robots.unitree.{model}.{robot}")
        if robot == "g1":
            for base in ("pelvis", "torso"):
                cfg.g1_sphere_feet_cfg(base)
        print(f"{robot} ready in {directory}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    fetch_parser = parser.add_subparsers(dest="command", required=True).add_parser("fetch")
    fetch_parser.add_argument("robot", choices=sorted(SHA256), type=str.lower)
    fetch_parser.add_argument("--archive", type=Path, help="install from a local release archive when uncached")
    args = parser.parse_args()
    fetch(args.robot, args.archive)


if __name__ == "__main__":
    main()
