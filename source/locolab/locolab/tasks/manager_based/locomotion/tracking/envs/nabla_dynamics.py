# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Differentiable Nabla control steps for the G1 tracking state layout."""

import torch

from isaaclab.utils.math import quat_apply, quat_apply_inverse


class NablaDynamics(torch.nn.Module):
    """Functional G1 control step on the same compiled model and worlds as Newton."""

    def __init__(self, env):
        super().__init__()
        from isaaclab.envs import ManagerBasedRLEnv

        from locolab.utils.physics import NablaSolverCfg

        cfg = getattr(env.cfg.sim.physics, "solver_cfg", None)
        if not isinstance(cfg, NablaSolverCfg) or not isinstance(env, ManagerBasedRLEnv):
            raise ValueError("NablaPO training requires --physics newton_nabla --mdp_backend torch.")
        self.solver = env.sim.backend_manager.backend.solver
        self.substeps = env.cfg.decimation
        if list(env.cfg.commands.motion.joint_names) != self.solver.joint_names:
            raise ValueError("Motion actions must follow the compiled Nabla joint order.")
        if abs(env.cfg.sim.dt - self.solver.dt) > 1e-8:
            raise ValueError("Physics dt must match the compiled Nabla model.")

    def context(self, encoder_bias):
        solver = self.solver
        torso_com_offset = solver.inertial[:, solver.torso, 4:]
        return torch.cat((solver.friction[:, None], encoder_bias, torso_com_offset), -1)

    def step(self, state, target, context):
        """Advance one control period, converting between tracking and Nabla coordinates."""
        # Nabla uses wxyz and body-frame angular velocity. Linear velocity stays in world axes.
        joints = target.shape[-1]
        quat_xyzw = state[:, 3:7]
        pos, quat_w, quat_xyz = state[:, :3], state[:, 6:7], state[:, 3:6]
        joint_pos = state[:, 13 : 13 + joints]
        qpos = torch.cat((pos, quat_w, quat_xyz, joint_pos), dim=-1)

        lin_vel_w, ang_vel_w = state[:, 7:10], state[:, 10:13]
        joint_vel = state[:, 13 + joints :]
        qvel = torch.cat((lin_vel_w, quat_apply_inverse(quat_xyzw, ang_vel_w), joint_vel), dim=-1)

        encoder_bias = context[:, 1 : 1 + joints]
        solver = self.solver
        next_qpos, next_qvel, _ = solver.ffi.step(
            qpos,
            qvel,
            torch.zeros_like(qvel),  # Cold start for each control period.
            (target - encoder_bias).contiguous(),
            solver.friction,
            solver.params,
            substeps=self.substeps,
            iterations=solver.iterations,
            clamp_kv=1,
            normal=0,
        )

        pos, quat_wxyz, joint_pos = next_qpos.split((3, 4, joints), dim=-1)
        lin_vel_w, ang_vel_b, joint_vel = next_qvel.split((3, 3, joints), dim=-1)
        quat_xyzw = torch.cat((quat_wxyz[:, 1:], quat_wxyz[:, :1]), dim=-1)
        ang_vel_w = quat_apply(quat_xyzw, ang_vel_b)
        return torch.cat((pos, quat_xyzw, lin_vel_w, ang_vel_w, joint_pos, joint_vel), dim=-1)
