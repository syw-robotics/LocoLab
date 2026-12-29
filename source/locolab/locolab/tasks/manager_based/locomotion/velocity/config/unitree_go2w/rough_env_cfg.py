# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab_ov.sim.spawners.materials import PhysxRigidBodyMaterialCfg

from isaaclab.sensors import RayCasterCfg, patterns
from isaaclab.utils import configclass

from locolab.utils.scene import rough_terrain_visual_material_cfg
from locolab.utils.terrains import TerrainImporterCfg
from locolab.utils.terrains.terrains_cfg import ROUGH_TERRAINS_CFG

from .flat_env_cfg import Go2WFlatEnvCfg, Go2WFlatObservationsCfg, Go2WFlatSceneCfg
from .mdp_cfg import RoughCurriculumsCfg, RoughPrivObsCfg, RoughRewardsCfg, RoughTerminationsCfg


@configclass
class Go2WRoughSceneCfg(Go2WFlatSceneCfg):
    terrain: TerrainImporterCfg = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=ROUGH_TERRAINS_CFG,
        max_init_terrain_level=0,
        physics_material=PhysxRigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
        visual_material=rough_terrain_visual_material_cfg(),
    )
    height_scanner: RayCasterCfg = RayCasterCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base",
        offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 20.0)),
        ray_alignment="yaw",
        pattern_cfg=patterns.GridPatternCfg(resolution=0.1, size=[1.6, 1.0]),
        mesh_prim_paths=["/World/ground"],
        global_world_only=True,
    )


@configclass
class Go2WRoughObservationsCfg(Go2WFlatObservationsCfg):
    critic: RoughPrivObsCfg = RoughPrivObsCfg()


@configclass
class Go2WRoughEnvCfg(Go2WFlatEnvCfg):
    scene: Go2WRoughSceneCfg = Go2WRoughSceneCfg(num_envs=4096, env_spacing=2.5)
    observations: Go2WRoughObservationsCfg = Go2WRoughObservationsCfg()
    rewards: RoughRewardsCfg = RoughRewardsCfg()
    terminations: RoughTerminationsCfg = RoughTerminationsCfg()
    curriculum: RoughCurriculumsCfg = RoughCurriculumsCfg()

    def __post_init__(self):
        super().__post_init__()
        # Wheel contacts on rough terrain can exceed the flat preset's 160 constraint rows.
        self.sim.physics.newton_mjwarp.solver_cfg.njmax = 256
        self.scene.height_scanner.update_period = self.decimation * self.sim.dt


@configclass
class Go2WRoughEnvCfg_PLAY(Go2WRoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 10
        self.scene.terrain.max_init_terrain_level = None
        self.scene.terrain.terrain_generator = self.scene.terrain.terrain_generator.replace(
            num_rows=5, num_cols=5, curriculum=False
        )
        self.curriculum = None
        self.commands.base_velocity.debug_vis = True
        self.events.push_robot_by_setting_velocity = None
