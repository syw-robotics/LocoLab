"""Physics presets shared by Torch and MDP2. Load solver implementations on demand."""

from .presets import (
    FlatPhysicsCfg,
    LocomotionPhysicsCfg,
    MJWarpOverrides,
    NablaSolverCfg,
    PhysxOverrides,
    SteelOverrides,
    set_locomotion_physics,
    set_self_collisions,
)

__all__ = [
    "FlatPhysicsCfg",
    "LocomotionPhysicsCfg",
    "MJWarpOverrides",
    "NablaSolverCfg",
    "PhysxOverrides",
    "SteelOverrides",
    "set_locomotion_physics",
    "set_self_collisions",
]
