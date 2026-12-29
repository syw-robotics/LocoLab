# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.utils import configclass

from .... import mdp


@configclass
class CommandsCfg:
    base_velocity = mdp.UniformVelocityCommandCfg(
        asset_name="robot",
        resampling_time_range=(2.0, 4.0),
        rel_standing_envs=0.05,
        rel_only_lin_vel_x_envs=0.25,
        rel_zero_lin_vel_envs=0.15,
        zero_velocity_threshold=0.05,
        ranges=mdp.UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-1.2, 1.8), lin_vel_y=(-0.55, 0.55), ang_vel_z=(-1.6, 1.6)
        ),
    )
