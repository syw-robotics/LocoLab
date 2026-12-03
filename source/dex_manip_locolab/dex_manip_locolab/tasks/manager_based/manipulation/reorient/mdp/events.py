# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Events of wuji-mjlab's reorient task that Isaac Lab and LocoLab do not provide.

They write per-environment properties of Newton's model, which its MuJoCo solver copies into each world.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch
import warp as wp
from newton import BodyFlags, ModelFlags

from isaaclab.managers import EventTermCfg, ManagerTermBase, SceneEntityCfg
from isaaclab.utils import math as math_utils

_POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")

if TYPE_CHECKING:
    from isaaclab.assets import Articulation, RigidObject
    from isaaclab.envs import ManagerBasedEnv


def push_by_setting_speed(
    env: ManagerBasedEnv,
    env_ids: torch.Tensor,
    speed_range: tuple[float, float],
    warmup_s: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("object"),
):
    """Add a linear velocity in a uniformly random direction, with a speed uniform in ``speed_range`` [m/s].

    Environments in the first ``warmup_s`` [s] of their episode are left alone.
    """
    env_ids = env_ids[env.episode_length_buf[env_ids] * env.step_dt >= warmup_s]
    asset: RigidObject = env.scene[asset_cfg.name]
    direction = torch.nn.functional.normalize(torch.randn(len(env_ids), 3, device=env.device), dim=-1)
    speed = math_utils.sample_uniform(*speed_range, (len(env_ids), 1), device=env.device)
    velocity = asset.data.root_vel_w.torch[env_ids].clone()
    velocity[:, :3] += direction * speed
    asset.write_root_velocity_to_sim_index(root_velocity=velocity, env_ids=env_ids)


class reset_root_pose_about_world_axes(ManagerTermBase):
    """Reset a fixed root by offsets along and rotations about the world axes, the rotations about a pivot.

    ``pose_range`` holds ranges for ``x``, ``y``, ``z`` [m] and ``roll``, ``pitch``, ``yaw`` [rad]; ``pivot_in_root``
    is the pivot in the root frame of the default pose [m]. The root must be kinematic: Newton's MuJoCo solver then
    makes it a mocap body that follows the root joint's parent frame. Isaac Lab 3.0.0 writes a fixed root's pose
    only into its own buffer, so the term also writes Newton's model.
    """

    def __init__(self, cfg: EventTermCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        unknown = cfg.params["pose_range"].keys() - set(_POSE_KEYS)
        if unknown:
            raise ValueError(f"Unknown pose_range keys: {sorted(unknown)}")
        self._asset: Articulation = env.scene[cfg.params["asset_cfg"].name]
        self._manager = env.sim.physics_manager
        model = self._manager.get_model()
        articulations = wp.to_torch(self._asset.root_view.articulation_ids).long().flatten()
        self._root_joints = wp.to_torch(model.articulation_start)[articulations].long()
        root_bodies = wp.to_torch(model.joint_child)[self._root_joints].long()
        if not (wp.to_torch(model.body_flags)[root_bodies] & int(BodyFlags.KINEMATIC)).all():
            raise ValueError(f"The root of '{cfg.params['asset_cfg'].name}' must be kinematic to be moved.")

    def __call__(
        self,
        env: ManagerBasedEnv,
        env_ids: torch.Tensor | slice | None,
        pose_range: dict[str, tuple[float, float]],
        pivot_in_root: tuple[float, float, float],
        asset_cfg: SceneEntityCfg,
    ):
        env_ids = torch.arange(env.num_envs, device=env.device)[slice(None) if env_ids is None else env_ids]
        ranges = torch.tensor([pose_range.get(key, (0.0, 0.0)) for key in _POSE_KEYS], device=env.device)
        sampled = math_utils.sample_uniform(ranges[:, 0], ranges[:, 1], (len(env_ids), 6), device=env.device)
        rotation = math_utils.quat_from_euler_xyz(sampled[:, 3], sampled[:, 4], sampled[:, 5])
        default = self._asset.data.default_root_pose.torch[env_ids]
        position, orientation = default[:, :3], default[:, 3:]
        pivot = position + math_utils.quat_apply(orientation, torch.tensor(pivot_in_root, device=env.device))
        position = pivot + math_utils.quat_apply(rotation, position - pivot) + sampled[:, :3]
        pose = torch.cat((position + env.scene.env_origins[env_ids], math_utils.quat_mul(rotation, orientation)), -1)
        self._asset.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)
        wp.to_torch(self._manager.get_model().joint_X_p)[self._root_joints[env_ids]] = pose
        self._manager.add_model_change(ModelFlags.JOINT_PROPERTIES)


class _ShapeRandomization(ManagerTermBase):
    """Bind the colliders of the asset's selected bodies in Newton's model and their geoms in MuJoCo's.

    The solver exists once the simulation runs, so the binding happens on the first call.
    """

    def __init__(self, cfg: EventTermCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        asset_cfg: SceneEntityCfg = cfg.params["asset_cfg"]
        asset: Articulation | RigidObject = env.scene[asset_cfg.name]
        self._manager = env.sim.physics_manager
        self._view = asset.root_view
        if asset_cfg.body_ids == slice(None):
            self._candidates = list(range(self._view.shape_count))
        else:
            body_ids = asset.map_body_ids_to_backend(asset_cfg.body_ids)
            self._candidates = [shape for body in body_ids for shape in self._view.body_shapes[body]]
        self._shapes: torch.Tensor | None = None

    def _bind(self):
        # Sites are shapes too; only colliders have a geom. The view's labels are those of the first world.
        labels = list(self._manager.get_model().shape_label)
        model_shapes = [labels.index(self._view.shape_labels[shape]) for shape in self._candidates]
        geom_shapes = wp.to_torch(self._manager._solver.mjc_geom_to_newton_shape)[0]
        matches = geom_shapes[None, :] == torch.tensor(model_shapes, device=geom_shapes.device)[:, None]
        is_collider = matches.any(dim=1)
        self._shapes = torch.tensor(self._candidates, device=geom_shapes.device)[is_collider]
        self._geoms = matches.int().argmax(dim=1)[is_collider]

    def _attribute(self, name: str) -> tuple[torch.Tensor, torch.Tensor]:
        """A view of the shape attribute, shaped (env, shape, ...), and a copy of its values as built."""
        values = wp.to_torch(self._view.get_attribute(name, self._manager.get_model()))[:, 0]
        return values, values[:, self._shapes].clone()


class randomize_collider_scale(_ShapeRandomization):
    """Scale the selected colliders of each environment by one factor uniform in ``scale_range``.

    MuJoCo culls contacts with each geom's bounding radius and box, which Newton keeps as built, so they are
    enlarged once by the largest factor; a larger bound only costs collision checks.
    """

    def _bind(self):
        super()._bind()
        self._scale, self._default = self._attribute("shape_scale")
        mjw_model = self._manager._solver.mjw_model
        largest = self.cfg.params["scale_range"][1]
        wp.to_torch(mjw_model.geom_rbound)[:, self._geoms] *= largest
        wp.to_torch(mjw_model.geom_aabb)[:, self._geoms, 1] *= largest

    def __call__(
        self,
        env: ManagerBasedEnv,
        env_ids: torch.Tensor | slice | None,
        scale_range: tuple[float, float],
        asset_cfg: SceneEntityCfg,
    ):
        if self._shapes is None:
            self._bind()
        env_ids = torch.arange(env.num_envs, device=env.device)[slice(None) if env_ids is None else env_ids]
        factor = math_utils.sample_uniform(*scale_range, (len(env_ids), 1, 1), device=env.device)
        self._scale[env_ids[:, None], self._shapes] = self._default[env_ids] * factor
        self._manager.add_model_change(ModelFlags.SHAPE_PROPERTIES)


class randomize_contact_solver_params(_ShapeRandomization):
    """Scale MuJoCo's solref and solimp of the selected colliders, with one set of factors per environment.

    ``time_constant_range`` and ``damping_ratio_range`` scale solref, ``width_range`` and ``dmin_range`` the
    width and the lower impedance of solimp.
    """

    def _bind(self):
        super()._bind()
        self._solref, self._default_solref = self._attribute("mujoco.solref")
        self._solimp, self._default_solimp = self._attribute("mujoco.geom_solimp")

    def __call__(
        self,
        env: ManagerBasedEnv,
        env_ids: torch.Tensor | slice | None,
        time_constant_range: tuple[float, float],
        damping_ratio_range: tuple[float, float],
        width_range: tuple[float, float],
        dmin_range: tuple[float, float],
        asset_cfg: SceneEntityCfg,
    ):
        if self._shapes is None:
            self._bind()
        env_ids = torch.arange(env.num_envs, device=env.device)[slice(None) if env_ids is None else env_ids]
        ranges = (time_constant_range, damping_ratio_range, width_range, dmin_range)
        time_constant, damping_ratio, width, dmin = (
            math_utils.sample_uniform(*bounds, (len(env_ids), 1), device=env.device) for bounds in ranges
        )
        solimp = self._default_solimp[env_ids].clone()
        solimp[..., 0] *= dmin
        solimp[..., 2] *= width
        rows = env_ids[:, None]
        self._solref[rows, self._shapes] = self._default_solref[env_ids] * torch.stack(
            (time_constant, damping_ratio), -1
        )
        self._solimp[rows, self._shapes] = solimp
        self._manager.add_model_change(ModelFlags.SHAPE_PROPERTIES)
