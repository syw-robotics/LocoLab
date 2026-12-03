# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp

from . import COMMAND_NAME


@configclass
class TerminationsCfg:
    """Termination terms for the MDP."""

    # terminate when max episode length is reached
    time_out = DoneTerm(func=mdp.time_out, time_out=True)

    # the object left the hand: it is too far from where it rests on the palm
    object_out_of_reach = DoneTerm(
        func=mdp.object_away_from_goal, params={"threshold": 0.08, "command_name": COMMAND_NAME}
    )

    # the simulation of this environment broke down
    non_finite_state = DoneTerm(func=mdp.non_finite_state)
