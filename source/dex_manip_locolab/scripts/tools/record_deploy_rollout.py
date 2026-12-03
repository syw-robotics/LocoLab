# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Record what the wuji-mjlab deployment would measure while a trained policy turns the object.

``tests/test_deployment.py`` builds the wuji-mjlab observation from the recorded states and checks that the
exported policy's input layer turns it into the recorded training observation. The checkpoint plays as with
``locolab.entrypoints.z_rl.play``; the first environment is recorded. Rerun it after changing the policy
observations or the action term:

    # in source/dex_manip_locolab
    python scripts/tools/record_deploy_rollout.py --task Reorient-Cube-WujiHand2 --load_run <run>
"""

from pathlib import Path

import numpy as np
import torch

from isaaclab.utils.math import quat_apply_inverse, quat_inv, quat_mul

from locolab.entrypoints.z_rl.play import main

DEFAULT_OUTPUT = Path(__file__).resolve().parents[2] / "tests" / "data" / "reorient_rollout.npz"


class Recorder:
    """Forward a playback environment and record its first environment until enough steps are collected."""

    def __init__(self, env, steps: int, output: Path):
        self._env, self._steps, self._output = env, steps, output
        self._record = {key: [] for key in ("joint_pos", "target", "object_pos", "object_quat", "goal_quat", "action")}
        self._record["obs"] = []
        self._obs, self._action = None, torch.zeros(env.num_envs, env.num_actions, device=env.device)

    def __getattr__(self, name):
        return getattr(self._env, name)

    def get_observations(self):
        self._obs = self._env.get_observations()
        return self._obs

    def step(self, actions):
        env = self._env.unwrapped
        robot, term = env.scene["robot"], env.action_manager.get_term("joint_pos")
        command = env.command_manager.get_term("object_pose")
        root_pos, root_quat = robot.data.root_pos_w.torch[:1], robot.data.root_quat_w.torch[:1]
        object_pose = command.object.data.root_pose_w.torch[:1]
        ids = term._joint_ids
        # The policy reads encoders, which carry the randomized bias; so would the real hand.
        self._append("joint_pos", robot.data.joint_pos.torch[:1, ids] + robot.encoder_bias[:1, ids])
        self._append("target", term.processed_actions[:1])
        self._append("object_pos", quat_apply_inverse(root_quat, object_pose[:, :3] - root_pos))
        self._append("object_quat", quat_mul(quat_inv(root_quat), object_pose[:, 3:]))
        self._append("goal_quat", quat_mul(quat_inv(root_quat), command.quat_command_w[:1]))
        self._append("action", self._action[:1])
        self._append("obs", self._obs["policy"][:1])
        self._action = actions.clone()
        self._obs, rewards, dones, extras = self._env.step(actions)
        if dones[0]:
            raise RuntimeError("The first episode ended during the recording. Record fewer steps.")
        if len(self._record["obs"]) == self._steps:
            self._save(env, ids)
            raise SystemExit(0)
        return self._obs, rewards, dones, extras

    def _append(self, key: str, value: torch.Tensor) -> None:
        self._record[key].append(value.detach().cpu().numpy())

    def _save(self, env, ids) -> None:
        robot = env.scene["robot"]
        arrays = {key: np.concatenate(values) for key, values in self._record.items()}
        arrays["soft_limits"] = robot.data.soft_joint_pos_limits.torch[0, ids].cpu().numpy()
        arrays["default_joint_pos"] = robot.data.default_joint_pos.torch[0, ids].cpu().numpy()
        self._output.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self._output, **arrays)
        print(f"[INFO]: Recorded {self._steps} steps to {self._output}")


def add_arguments(parser):
    parser.add_argument("--steps", type=int, default=200, help="Number of policy steps to record.")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT, help="File to write.")


if __name__ == "__main__":
    main(add_arguments=add_arguments, wrap_env=lambda args, env: Recorder(env, args.steps, args.output))
