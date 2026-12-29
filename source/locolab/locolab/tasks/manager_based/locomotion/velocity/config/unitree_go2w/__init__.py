# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from locolab.utils.gym_registration import register_manager_based_rl_env

register_manager_based_rl_env(
    task_id="Velocity-Flat-Go2W",
    env_cfg_module=f"{__name__}.flat_env_cfg",
    env_cfg_name="Go2WFlatEnvCfg",
    agent_cfg_entry_points={"z_rl_cfg_entry_point": f"{__name__}.agents.z_rl_ppo_cfg:Go2WFlatPPORunnerCfg"},
)

register_manager_based_rl_env(
    task_id="Velocity-Rough-Go2W",
    env_cfg_module=f"{__name__}.rough_env_cfg",
    env_cfg_name="Go2WRoughEnvCfg",
    agent_cfg_entry_points={"z_rl_cfg_entry_point": f"{__name__}.agents.z_rl_ppo_cfg:Go2WRoughPPORunnerCfg"},
)
