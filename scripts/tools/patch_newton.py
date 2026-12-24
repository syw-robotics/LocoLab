# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Apply the Steel optimizations without modifying Isaac Lab's installed Newton."""

from importlib.metadata import distribution
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main() -> None:
    newton = distribution("newton")
    origin = json.loads(newton.read_text("direct_url.json") or "{}")
    commit = origin.get("vcs_info", {}).get("commit_id", "")
    if not commit.startswith("7fe30483"):
        raise SystemExit(f"LocoLab's Steel patch requires Newton 7fe30483, found {commit or newton.version}.")

    patch = Path(__file__).resolve().parents[2] / "patches/newton-7fe30483-steel.patch"
    root = Path(sys.prefix) / "share/locolab/steel"
    root.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root) as temporary:
        stage = Path(temporary)
        shutil.copytree(newton.locate_file("newton"), stage / "newton", ignore=shutil.ignore_patterns("__pycache__"))
        # A .venv inside a Git checkout would otherwise make git apply skip the patch paths.
        env = {**os.environ, "GIT_CEILING_DIRECTORIES": str(root)}
        subprocess.run(["git", "apply", str(patch)], cwd=stage, env=env, check=True)

        # Keep the working copy available until the new patch has applied cleanly.
        target = root / "newton"
        if target.exists():
            target.rename(stage / "previous")
        (stage / "newton").rename(target)
    print(f"[INFO] Installed LocoLab's Newton Steel patch in {target}.")


if __name__ == "__main__":
    main()
