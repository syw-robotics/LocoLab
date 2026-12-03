# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""MDP terms for in-hand reorientation.

Isaac Lab's and LocoLab's shared terms come first; the local modules add what they do not provide.
"""

from isaaclab.envs.mdp import *  # noqa: F401, F403

from isaaclab_tasks.core.reorient.mdp import object_away_from_goal

from locolab.tasks.manager_based.locomotion.velocity.mdp.events import randomize_encoder_bias
from locolab.tasks.manager_based.locomotion.velocity.mdp.observations import joint_pos_rel_biased
from locolab.tasks.manager_based.locomotion.velocity.mdp.rewards import joint_deviation_l2

from .actions import EMAJointPositionAction, EMAJointPositionActionCfg
from .commands import *  # noqa: F401, F403
from .curriculums import *  # noqa: F401, F403
from .events import *  # noqa: F401, F403
from .observations import *  # noqa: F401, F403
from .rewards import *  # noqa: F401, F403
from .terminations import *  # noqa: F401, F403
