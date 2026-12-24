"""Exercise the optional Nabla solver through the registered environments and Z-RL wrapper."""

import argparse
import os
import subprocess
import sys

import pytest
import torch
import warp as wp
from locolab.utils.mdp2.backend import make_mdp_env, wrap_z_rl_env
from locolab.utils.physics import NablaSolverCfg

from isaaclab.app import launch_simulation

from isaaclab_tasks.utils.hydra import resolve_task_config

QUADRUPEDS = ("Go2", "AS2", "B2")


@pytest.mark.parametrize("task", ["Tracking-Flat-G1", "Velocity-Flat-G1", *(f"Velocity-Flat-{r}" for r in QUADRUPEDS)])
def test_nabla_preset(task):
    import locolab.tasks  # noqa: F401

    from isaaclab_newton.physics import MJWarpSolverCfg

    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_nabla"])
    assert isinstance(cfg.sim.physics.solver_cfg, NablaSolverCfg)
    assert cfg.sim.physics.solver_cfg.robot == task.rsplit("-", 1)[1].lower()
    solref = 0.01 if task == "Tracking-Flat-G1" else 0.02
    assert cfg.sim.physics.solver_cfg.foot_solref == (solref, 1.0)
    assert cfg.sim.physics.collision_cfg is None
    default, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=[])
    assert isinstance(default.sim.physics.solver_cfg, MJWarpSolverCfg)


@pytest.mark.parametrize("task", ["Velocity-Rough-Go2", "Velocity-Flat-Go2W", "Velocity-Rough-Go2W"])
@pytest.mark.parametrize("play", [False, True])
def test_nabla_rejects_unsupported_tasks(task, play):
    import locolab.tasks  # noqa: F401

    with pytest.raises(ValueError, match="newton_nabla"):
        resolve_task_config(task, "z_rl_cfg_entry_point", play_mode=play, overrides=["physics=newton_nabla"])
    resolve_task_config(task, "z_rl_cfg_entry_point", play_mode=play, overrides=["physics=newton_mjwarp"])


@pytest.mark.parametrize("task", ["Velocity-Rough-Go2", "Velocity-Flat-Go2W-Play"])
def test_nabla_cli_error(task, monkeypatch):
    from locolab.entrypoints.common.cli import parse_task_args

    parser = argparse.ArgumentParser()
    parser.add_argument("--task")
    monkeypatch.setattr(sys, "argv", ["train", "--task", task, "--physics", "newton_nabla"])
    with pytest.raises(ValueError, match=f"{task}.*newton_nabla.*newton_mjwarp"):
        parse_task_args(parser)


def test_nabla_rejects_rough_terrain_override():
    import locolab.tasks  # noqa: F401
    from locolab.utils.terrains.terrains_cfg import ROUGH_TERRAINS_CFG

    task = "Velocity-Flat-Go2"
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_nabla"])
    cfg.scene.terrain.terrain_generator = ROUGH_TERRAINS_CFG
    with pytest.raises(ValueError, match="rough terrain"):
        make_mdp_env(task, cfg, "mdp2")
    assert cfg.scene.terrain.terrain_type == "generator"


@pytest.mark.skipif(not torch.cuda.is_available(), reason="NablaEngine requires CUDA")
@pytest.mark.parametrize(
    "task, backend",
    [
        ("Tracking-Flat-G1", "mdp2"),
        ("Velocity-Flat-G1", "torch"),
        *((f"Velocity-Flat-{r}", "mdp2") for r in QUADRUPEDS),
    ],
)
def test_nabla_rollout(task, backend):
    ffi = pytest.importorskip("nablaengine.torch_ffi")
    major, minor = torch.cuda.get_device_capability()
    robot = task.rsplit("-", 1)[1]
    if not (ffi.cache_dir() / f"locolab_{robot.lower()}_sm_{major}{minor}.json").exists():
        pytest.skip(f"Build the {robot} artifact with scripts/tools/nabla/build.py")
    if task == "Tracking-Flat-G1" and not os.environ.get("LOCOLAB_TEST_MOTION"):
        pytest.skip("Set LOCOLAB_TEST_MOTION to a G1 motion clip")
    # torch_ffi accepts only one model library per process.
    subprocess.run([sys.executable, __file__, task, backend], check=True)


def _rollout(task, backend):
    import locolab.tasks  # noqa: F401
    from nablaengine import torch_ffi as ffi

    cfg, agent = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_nabla"])
    cfg.scene.num_envs = 8
    if task == "Tracking-Flat-G1":
        cfg.commands.motion.motion_file = os.environ["LOCOLAB_TEST_MOTION"]

    with launch_simulation(cfg, {"device": cfg.sim.device, "headless": True}), torch.inference_mode():
        env = wrap_z_rl_env(make_mdp_env(task, cfg, backend), agent.clip_actions)
        try:
            raw = env.unwrapped
            solver = raw.sim.backend_manager.backend.solver
            action = torch.zeros((env.num_envs, env.num_actions), device=env.device)
            ffi.read_diagnostics()
            for _ in range(12):
                obs, reward, _, _ = env.step(action)
            diag = ffi.read_diagnostics()
            assert diag["fwd_calls"] == 12 * cfg.decimation
            assert diag["fwd_contact_overflow_worlds"] == diag["fwd_row_overflow_worlds"] == 0
            assert torch.isfinite(reward).all() and all(torch.isfinite(v).all() for v in obs.values())
            if backend == "mdp2":
                assert raw.is_captured
            else:
                assert raw.scene["feet_contact_forces"].data.net_forces_w.torch.abs().max() > 0
                assert solver.torso_wrench[:, 2].max() > 0
                assert solver.inertial[:, solver.torso, 0].std() > 0
            if solver.drives:
                assert cfg.scene.terrain.terrain_type == "plane"
                sensor = raw.scene["contact_forces"]
                feet = [i for i, name in enumerate(sensor.body_names) if name.endswith("_foot")]
                assert len(feet) == 4
                assert sensor.data.net_forces_w.torch[:, feet, 2].max() > 0
                assert solver.kp[:, 0].std() > 0 and solver.armature[:, 6].std() > 0
                assert torch.allclose(
                    solver.inertial[:, :, 0].sum(1), wp.to_torch(solver.model.body_mass).view(env.num_envs, -1).sum(1)
                )
            solver.warm.fill_(1)
            mask = wp.zeros(env.num_envs + 1, dtype=wp.bool, device=env.device)
            wp.to_torch(mask)[0] = True
            solver.reset(raw.sim.backend_manager.backend.state_0, world_mask=mask)
            assert not solver.warm[0].any() and solver.warm[1:].all()
        finally:
            env.close()


if __name__ == "__main__":
    _rollout(*sys.argv[1:])
