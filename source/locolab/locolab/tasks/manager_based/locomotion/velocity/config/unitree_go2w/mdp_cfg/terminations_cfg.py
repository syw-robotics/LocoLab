# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

from .... import mdp


@configclass
class FlatTerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={"limit_angle": 1.0})


@configclass
class RoughTerminationsCfg(FlatTerminationsCfg):
    terrain_out_of_bounds = DoneTerm(
        func=mdp.terrain_out_of_bounds, params={"out_of_bounds_distance": 4.0}, time_out=True
    )
