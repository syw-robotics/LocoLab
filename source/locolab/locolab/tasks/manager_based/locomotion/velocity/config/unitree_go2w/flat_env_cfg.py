# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab_ov.sim.spawners.materials import PhysxRigidBodyMaterialCfg

from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim.schemas import UsdPhysicsCollisionCfg
from isaaclab.utils import configclass

from locolab.assets.robots.unitree.Go2W.go2w import UNITREE_GO2W_CFG
from locolab.utils.physics import set_locomotion_physics
from locolab.utils.scene import blue_sky_light_cfg
from locolab.utils.terrains import TerrainImporterCfg

from .mdp_cfg import ActionsCfg, CommandsCfg, EventsCfg, FlatTerminationsCfg, PrivObsCfg, PropObsCfg, RewardsCfg


@configclass
class Go2WFlatSceneCfg(InteractiveSceneCfg):
    terrain: TerrainImporterCfg = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        physics_material=PhysxRigidBodyMaterialCfg(
            friction_combine_mode="multiply", static_friction=1.0, dynamic_friction=1.0
        ),
    )
    robot: ArticulationCfg = UNITREE_GO2W_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
    contact_forces: ContactSensorCfg = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/.*_foot", history_length=3, track_air_time=True
    )
    sky_light: AssetBaseCfg = blue_sky_light_cfg()


@configclass
class Go2WFlatObservationsCfg:
    policy: PropObsCfg = PropObsCfg(history_length=5)
    critic: PrivObsCfg = PrivObsCfg()


@configclass
class Go2WFlatEnvCfg(ManagerBasedRLEnvCfg):
    seed: int = 42
    scene: Go2WFlatSceneCfg = Go2WFlatSceneCfg(num_envs=4096, env_spacing=2.5)
    observations: Go2WFlatObservationsCfg = Go2WFlatObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: FlatTerminationsCfg = FlatTerminationsCfg()
    events: EventsCfg = EventsCfg()

    def __post_init__(self):
        """Post initialization."""
        self.decimation = 4
        self.episode_length_s = 20.0
        # simulation settings
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        # physics settings
        set_locomotion_physics(
            self.sim,
            mjwarp=dict(cone="elliptic", impratio=5.0, njmax=160, nconmax=32, speculative_contact_gap_max=0.015),
            steel=dict(articulation_constraint_max=160),
        )
        # Go2W names its four wheels *_foot.
        # barely keeping feet only goes faster; keeping calf is safer for mujoco simulation
        #  self.scene.robot.spawn.collision_props["/(?!.*foot).*"] = [
        #      UsdPhysicsCollisionCfg(collision_enabled=False)
        #  ]
        self.scene.robot.spawn.collision_props["/(?!.*(foot|calf)).*"] = [
            UsdPhysicsCollisionCfg(collision_enabled=False)
        ]

        # update sensor update periods
        # we tick all the sensors based on the smallest update period (physics update period)
        self.scene.contact_forces.update_period = self.sim.dt


@configclass
class Go2WFlatEnvCfg_PLAY(Go2WFlatEnvCfg):
    def __post_init__(self):
        # post init of parent
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 10
        self.scene.env_spacing = 2.5
        self.commands.base_velocity.debug_vis = True
        self.events.push_robot_by_setting_velocity.params["debug_vis"] = True
