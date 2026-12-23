"""Check the effective LocoLab PPO defaults and launch overrides."""

import argparse

import gymnasium as gym
import locolab.tasks  # noqa: F401
import pytest
from locolab.entrypoints.z_rl.cli_args import add_z_rl_args, update_z_rl_cfg

from isaaclab_tasks.utils.hydra import resolve_task_config
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry


def test_registered_ppo_defaults():
    for task, spec in list(gym.registry.items()):
        entry = spec.kwargs.get("z_rl_cfg_entry_point")
        if not isinstance(entry, str) or not entry.startswith("locolab.tasks."):
            continue
        cfg = load_cfg_from_registry(task, "z_rl_cfg_entry_point")
        assert cfg.algorithm.use_mixed_precision, task
        assert cfg.algorithm.use_fused_ppo_loss, task
        supported = cfg.algorithm.class_name == "PPO" and cfg.actor.class_name != "RNNModel"
        assert cfg.algorithm.use_cuda_graph == supported, task
        if cfg.actor.class_name == "RNNModel":
            assert not cfg.algorithm.symmetry_augmentation and cfg.algorithm.symmetry_cfg is None


@pytest.mark.parametrize(
    "device,distributed,compile_mode", [("cpu", False, None), ("cuda:0", True, None), ("cuda:0", False, "default")]
)
def test_graph_fallback(device, distributed, compile_mode):
    parser = argparse.ArgumentParser()
    add_z_rl_args(parser)
    args = parser.parse_args([])
    args.device, args.distributed = device, distributed
    cfg = load_cfg_from_registry("Velocity-Rough-Go2", "z_rl_cfg_entry_point")
    cfg.torch_compile_mode = compile_mode
    assert cfg.algorithm.use_cuda_graph
    update_z_rl_cfg(cfg, args)
    assert not cfg.algorithm.use_cuda_graph
    assert cfg.algorithm.use_mixed_precision


def test_disable_fusion_keeps_bf16_and_cuda_graph():
    _, cfg = resolve_task_config(
        "Velocity-Rough-Go2", "z_rl_cfg_entry_point", overrides=["agent.algorithm.use_fused_ppo_loss=False"]
    )
    assert not cfg.algorithm.use_fused_ppo_loss
    assert cfg.algorithm.use_cuda_graph and cfg.algorithm.use_mixed_precision


def test_ppo_opt_out():
    _, cfg = resolve_task_config(
        "Velocity-Rough-Go2",
        "z_rl_cfg_entry_point",
        overrides=["agent.algorithm.use_cuda_graph=False", "agent.algorithm.use_mixed_precision=False"],
    )
    assert not cfg.algorithm.use_cuda_graph
    assert not cfg.algorithm.use_mixed_precision
