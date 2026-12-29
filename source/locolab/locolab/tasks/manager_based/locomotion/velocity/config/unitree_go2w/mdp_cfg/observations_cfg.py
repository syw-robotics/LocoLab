# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import UniformNoiseCfg

from locolab.utils.symmetry import SymmetricObservationTermCfg as SymmObsTerm

from .... import mdp
from ....mdp import symmetry
from . import GO2W_LEG_JOINTS, GO2W_WHEEL_JOINTS

LEG_ASSET = SceneEntityCfg("robot", joint_names=GO2W_LEG_JOINTS, preserve_order=True)
WHEEL_ASSET = SceneEntityCfg("robot", joint_names=GO2W_WHEEL_JOINTS, preserve_order=True)


@configclass
class PropObsCfg(ObsGroup):
    enable_corruption: bool = True

    base_ang_vel = SymmObsTerm(
        func=mdp.base_ang_vel,
        noise=UniformNoiseCfg(n_min=-0.2, n_max=0.2),
        symmetry_transform=symmetry.axial_vector,
    )
    projected_gravity = SymmObsTerm(
        func=mdp.projected_gravity,
        noise=UniformNoiseCfg(n_min=-0.05, n_max=0.05),
        symmetry_transform=symmetry.polar_vector,
    )
    velocity_commands = SymmObsTerm(
        func=mdp.generated_commands,
        params={"command_name": "base_velocity"},
        symmetry_transform=symmetry.velocity_command,
    )
    joint_pos = SymmObsTerm(
        func=mdp.joint_pos_rel_biased,
        params={"asset_cfg": LEG_ASSET},
        noise=UniformNoiseCfg(n_min=-0.01, n_max=0.01),
        symmetry_transform=symmetry.joint_space,
    )
    joint_vel = SymmObsTerm(
        func=mdp.joint_vel_rel,
        params={"asset_cfg": LEG_ASSET},
        noise=UniformNoiseCfg(n_min=-1.5, n_max=1.5),
        symmetry_transform=symmetry.joint_space,
    )
    actions = SymmObsTerm(
        func=mdp.last_action,
        params={"action_name": "joint_pos"},
        symmetry_transform=symmetry.last_joint_action,
    )
    wheel_vel = SymmObsTerm(
        func=mdp.joint_vel_rel,
        params={"asset_cfg": WHEEL_ASSET},
        noise=UniformNoiseCfg(n_min=-1.0, n_max=1.0),
        symmetry_transform=symmetry.joint_space,
    )
    wheel_actions = actions.replace(params={"action_name": "wheel_vel"})


@configclass
class PrivObsCfg(ObsGroup):
    base_lin_vel = SymmObsTerm(func=mdp.base_lin_vel, symmetry_transform=symmetry.polar_vector)
    base_ang_vel = SymmObsTerm(func=mdp.base_ang_vel, symmetry_transform=symmetry.axial_vector)
    projected_gravity = SymmObsTerm(func=mdp.projected_gravity, symmetry_transform=symmetry.polar_vector)
    velocity_commands = SymmObsTerm(
        func=mdp.generated_commands,
        params={"command_name": "base_velocity"},
        symmetry_transform=symmetry.velocity_command,
    )
    joint_pos = SymmObsTerm(
        func=mdp.joint_pos_rel,
        params={"asset_cfg": LEG_ASSET},
        symmetry_transform=symmetry.joint_space,
    )
    joint_vel = SymmObsTerm(
        func=mdp.joint_vel_rel,
        params={"asset_cfg": LEG_ASSET},
        symmetry_transform=symmetry.joint_space,
    )
    joint_effort = joint_vel.replace(func=mdp.joint_effort)
    joint_acc = joint_vel.replace(func=mdp.joint_acc)
    actions = SymmObsTerm(
        func=mdp.last_action,
        params={"action_name": "joint_pos"},
        symmetry_transform=symmetry.last_joint_action,
    )
    feet_contact_flag = SymmObsTerm(
        func=mdp.feet_contact_flag,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot")},
        symmetry_transform=symmetry.body_scalar,
    )
    wheel_vel = joint_vel.replace(params={"asset_cfg": WHEEL_ASSET})
    wheel_actions = actions.replace(params={"action_name": "wheel_vel"})


@configclass
class RoughPrivObsCfg(PrivObsCfg):
    height_scan = SymmObsTerm(
        func=mdp.height_scan,
        params={"sensor_cfg": SceneEntityCfg("height_scanner")},
        clip=(-10.0, 10.0),
        symmetry_transform=symmetry.height_scan_y,
    )
