# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from locolab.utils.gym_registration import register_manager_based_rl_env

from . import agents

##
# Register Gym environments.
##

register_manager_based_rl_env(
    task_id="Reorient-Cube-WujiHand2",
    env_cfg_module=f"{__name__}.cube_env_cfg",
    env_cfg_name="WujiHand2CubeEnvCfg",
    agent_cfg_entry_points={
        "z_rl_cfg_entry_point": f"{agents.__name__}.z_rl_ppo_cfg:WujiHand2CubePPORunnerCfg",
    },
)
