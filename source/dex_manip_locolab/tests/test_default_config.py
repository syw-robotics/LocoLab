# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""The default configuration must stay the one that trained the example checkpoint.

``params/`` of the example run (``EXAMPLE_RUN``) holds the configuration that its training wrote.
A deliberate change of the recipe needs a new training run, which then replaces the example run.
"""

from pathlib import Path

import pytest
import yaml

from isaaclab.utils.io import dump_yaml

from isaaclab_tasks.utils.hydra import resolve_task_config

import locolab.tasks  # noqa: F401

EXAMPLE_RUN = "logs/z_rl/wuji_hand2_cube_reorient/2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1"
PARAMS_DIR = Path(__file__).resolve().parents[1] / EXAMPLE_RUN / "params"
# Entries that a run fills in while it starts or takes from the command line (``--seed``), and paths that
# depend on where the repository lives.
RUN_SPECIFIC = ("run_name", "log_dir", "seed", "prim_path", "spawn_path", "usd_path")


def _leaves(node, prefix: str = "") -> dict[str, object]:
    """Flatten nested mappings and sequences into ``{"a.b.0": value}``, without the run-specific entries.

    The package's own terms are compared by name, since their modules may move after a run.
    """
    if isinstance(node, dict):
        items = node.items()
    elif isinstance(node, (list, tuple)):
        items = enumerate(node)
    elif prefix.rstrip(".").endswith(RUN_SPECIFIC):
        return {}
    else:
        own_term = isinstance(node, str) and node.startswith("dex_manip_locolab.")
        return {prefix.rstrip("."): node.rpartition(":")[2] if own_term else node}
    return {key: value for name, child in items for key, value in _leaves(child, f"{prefix}{name}.").items()}


@pytest.fixture(scope="module")
def configs(tmp_path_factory) -> dict[str, dict[str, object]]:
    """The default environment and agent configurations, written the way a training run writes them."""
    env_cfg, agent_cfg = resolve_task_config("Reorient-Cube-WujiHand2", "z_rl_cfg_entry_point", overrides=[])
    directory = tmp_path_factory.mktemp("params")
    dumped = {}
    for name, cfg in (("env", env_cfg), ("agent", agent_cfg)):
        dump_yaml(str(directory / f"{name}.yaml"), cfg)
        dumped[name] = _leaves(yaml.unsafe_load((directory / f"{name}.yaml").read_text(encoding="utf-8")))
    return dumped


@pytest.mark.parametrize("name", ["env", "agent"])
def test_default_configuration_matches_the_example_checkpoint(configs, name):
    trained = _leaves(yaml.unsafe_load((PARAMS_DIR / f"{name}.yaml").read_text(encoding="utf-8")))
    default = configs[name]
    changed = {key for key in trained.keys() | default.keys() if trained.get(key) != default.get(key)}
    assert not changed, f"{name} configuration differs from the example checkpoint's in: {sorted(changed)[:20]}"
