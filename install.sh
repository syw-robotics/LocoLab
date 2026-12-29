#!/usr/bin/env bash
# Install LocoLab into an activated Python 3.12 virtual environment.
# Stop on command failures, unset variables, or failures within pipelines.
set -euo pipefail

# Require both local checkout paths, followed by an optional full-stack installation flag.
if [[ $# -lt 2 || $# -gt 3 || ( $# -eq 3 && "$3" != "--all" ) ]]; then
    echo "Usage: bash install.sh /path/to/IsaacLab /path/to/z_rl [--all]" >&2
    exit 1
fi

# Require an activated environment so installation targets the user's chosen environment.
if [[ -z "${VIRTUAL_ENV:-}" ]]; then
    echo "Activate a Python 3.12 virtual environment before installing." >&2
    exit 1
fi

# Check that the supplied path contains the Isaac Lab workspace and core source package.
if [[ ! -f "$1/pyproject.toml" || ! -d "$1/source/isaaclab" ]]; then
    echo "Expected an Isaac Lab source checkout: $1" >&2
    exit 1
fi

# Check that the supplied Z-RL path contains its package metadata and source package.
if [[ ! -f "$2/pyproject.toml" || ! -d "$2/z_rl" ]]; then
    echo "Expected a Z-RL source checkout: $2" >&2
    exit 1
fi

# Check Python compatibility before uv sync can change the environment.
"$VIRTUAL_ENV/bin/python" -c '
import sys
if sys.version_info[:2] != (3, 12):
    sys.exit("LocoLab requires a Python 3.12 environment.")
'

# Locate LocoLab relative to this script, independent of the current working directory.
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Add required OV PhysX and Viser dependencies; Newton MJWarp and GL are in the base install.
extras=(--extra ovphysx --extra viser)

# With --all, also install Newton RTX and video recording dependencies.
if [[ "${3:-}" == "--all" ]]; then
    extras+=(--extra ovrtx --extra video)
fi

# Both RSL-RL distributions own rsl_rl/. Remove their overlapping files before
# 3.1 installs the locked provider, including on retries of a partial upgrade.
if uv pip show --python "$VIRTUAL_ENV/bin/python" rsl-rl-lib >/dev/null 2>&1; then
    uv pip uninstall --python "$VIRTUAL_ENV/bin/python" rsl-rl-lib rsl-rl-lib-extras
fi

# Use Isaac Lab's lockfile without rewriting it, retaining unrelated installed packages.
uv sync --project "$1" --active --inexact --locked "${extras[@]}"

# Install the supplied Z-RL checkout and LocoLab in editable mode with dependencies.
# Keep the locked viewer stack, including Isaac Lab's override of Viser's websockets upper bound.
uv pip install --python "$VIRTUAL_ENV/bin/python" \
    --overrides <(uv pip freeze --python "$VIRTUAL_ENV/bin/python" | grep -E '^(viser|websockets)==') \
    'nodeenv>=1.9.1,<2' \
    -e "$2" \
    -e "$repo_root/source/locolab"

# Prepare LocoLab's private Newton and MJWarp copies from the locked installation.
"$VIRTUAL_ENV/bin/python" "$repo_root/scripts/tools/patch_newton.py"

# Build the Viser frontend fixes once, outside the simulation runtime.
"$VIRTUAL_ENV/bin/python" "$repo_root/scripts/tools/patch_viser.py"
