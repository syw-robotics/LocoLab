"""Shared Go2 walk, turn and stand policy on level and uneven ground."""

from isaaclab_experimental import mdp2
from isaaclab_tasks_experimental.mdp2.velocity.config.go2.flat_env_cfg import STAND_TASK, TASK

from isaaclab.terrains import HfRandomUniformTerrainCfg, MeshPlaneTerrainCfg, TerrainGeneratorCfg
from isaaclab.utils import configclass, replace

from .walk_stand_env_cfg import Go2WalkStandEnvCfg, Go2WalkStandPPORunnerCfg

# Absolute world height is not a clearance target on uneven ground.
WALK = TASK.to_task_cfg()
STAND = STAND_TASK.to_task_cfg()
WALK.rewards["base_height_l2"] = STAND.rewards["base_height_l2"] = None
_velocity = WALK.commands["base_velocity"]
TURN = replace(
    WALK,
    commands={
        "base_velocity": replace(
            _velocity,
            params={
                **_velocity.params,
                "lin_vel_x": (0.0, 0.0),
                "lin_vel_y": (0.0, 0.0),
                "ang_vel_z": (-1.5, 1.5),
                "rel_standing_envs": 0.0,
                "rel_heading_envs": 0.0,
            },
        ),
    },
)


@configclass
class Go2MixedEnvCfg(Go2WalkStandEnvCfg):
    task = mdp2.split(walk=WALK, turn=TURN, stand=STAND)

    def __post_init__(self):
        super().__post_init__()
        self.scene.terrain.terrain_type = "generator"
        self.scene.terrain.terrain_generator = TerrainGeneratorCfg(
            size=(8.0, 8.0),
            border_width=20.0,
            curriculum=True,
            num_rows=2,
            num_cols=2,
            sub_terrains={
                "level": MeshPlaneTerrainCfg(proportion=0.5),
                "uneven": HfRandomUniformTerrainCfg(proportion=0.5, noise_range=(-0.03, 0.03), noise_step=0.01),
            },
        )


@configclass
class Go2MixedPPORunnerCfg(Go2WalkStandPPORunnerCfg):
    experiment_name = "go2_mixed_walk_turn_stand"
