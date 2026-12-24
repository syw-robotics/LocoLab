# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab_ov.sim.spawners.materials import PhysxRigidBodyMaterialCfg

from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim.schemas import UsdPhysicsCollisionCfg
from isaaclab.utils import configclass

from locolab.utils.physics import set_self_collisions, set_locomotion_physics
from locolab.utils.scene import flat_rough_terrain_visual_material_cfg, blue_sky_light_cfg
from locolab.utils.terrains import TerrainImporterCfg

#  from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR


##
# Pre-defined configs
##
from locolab.tasks.manager_based.locomotion.velocity.config.unitree_b2.mdp_cfg import (  # isort: skip
    ActionsCfg,
    CommandsCfg,
    EventCfg,
    FlatRewardsCfg,
    PrivObsCfg,
    PropObsCfg,
    FlatTerminationsCfg,
    FLAT_CONTACT_SENSOR_LINK_NAMES,
)
from locolab.assets.robots.unitree.B2.b2 import UNITREE_B2_CFG  # isort: skip
from locolab.utils.terrains.terrains_cfg import FLAT_ROUGH_TERRAINS_CFG  # isort: skip


##
# MDP definition
##
@configclass
class B2FlatObservationsCfg:
    """Configuration for B2 on flat terrain observations"""

    policy: PropObsCfg = PropObsCfg()
    critic: PrivObsCfg = PrivObsCfg().replace(height_scan=None)

    policy.history_length = 5


##
# Scene definition
##
@configclass
class B2FlatSceneCfg(InteractiveSceneCfg):
    """Configuration for B2 on flat terrain scene"""

    # =====  terrain  =====
    terrain: TerrainImporterCfg = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=FLAT_ROUGH_TERRAINS_CFG,
        physics_material=PhysxRigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
        visual_material=flat_rough_terrain_visual_material_cfg(),
        debug_vis=False,
    )

    # =====  robots  =====
    robot: ArticulationCfg = UNITREE_B2_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    # =====  sensors  =====
    contact_forces: ContactSensorCfg = ContactSensorCfg(
        prim_path=f"{{ENV_REGEX_NS}}/Robot/{FLAT_CONTACT_SENSOR_LINK_NAMES}", history_length=3, track_air_time=True
    )

    # =====  lights  =====
    sky_light: AssetBaseCfg = blue_sky_light_cfg()


##
# Environment configuration
##
@configclass
class B2FlatEnvCfg(ManagerBasedRLEnvCfg):
    """Configuration for the B2 flat environment."""

    seed: int = 42

    # Scene settings
    scene: B2FlatSceneCfg = B2FlatSceneCfg(num_envs=4096, env_spacing=2.5)
    # Basic settings
    observations: B2FlatObservationsCfg = B2FlatObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    # MDP settings
    rewards: FlatRewardsCfg = FlatRewardsCfg()
    terminations: FlatTerminationsCfg = FlatTerminationsCfg()
    events: EventCfg = EventCfg()

    def __post_init__(self):
        """Post initialization."""
        # general settings
        self.decimation = 4
        self.episode_length_s = 20.0
        # simulation settings
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        # physics settings
        set_locomotion_physics(
            self.sim,
            nabla_robot="b2",
            mjwarp=dict(cone="elliptic", impratio=5.0, njmax=128, nconmax=24),
            steel=dict(articulation_constraint_max=160),
            physx=dict(rigid_patch_count=2**16),
        )
        # disable self collisions
        set_self_collisions(self.scene.robot.spawn, False)
        # barely keeping feet goes faster; keeping calf is safer for mujoco simulation
        #  self.scene.robot.spawn.collision_props["/(?!.*foot).*"] = [
        #      UsdPhysicsCollisionCfg(collision_enabled=False)
        #  ]
        self.scene.robot.spawn.collision_props["/(?!.*(foot|calf)).*"] = [
            UsdPhysicsCollisionCfg(collision_enabled=False)
        ]

        # update sensor update periods
        # we tick all the sensors based on the smallest update period (physics update period)
        self.scene.contact_forces.update_period = self.sim.dt
        # disable self collisions for flat terrain


@configclass
class B2FlatEnvCfg_PLAY(B2FlatEnvCfg):
    def __post_init__(self) -> None:
        # post init of parent
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 10
        self.scene.env_spacing = 2.5
        self.commands.base_velocity.debug_vis = True
        self.events.push_robot_by_setting_velocity.params["debug_vis"] = True
