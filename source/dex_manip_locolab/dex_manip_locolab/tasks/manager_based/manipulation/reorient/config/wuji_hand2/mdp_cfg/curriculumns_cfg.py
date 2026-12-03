# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.utils import configclass

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp


@configclass
class CurriculumsCfg:
    """Curriculum terms for the MDP."""

    # The top push speed reaches 0.15 m/s over 5% to 80% of the 5000 x 96 steps of a default training run,
    # scaled by how often episodes last 40 s.
    push_speed_levels = CurrTerm(
        func=mdp.push_speed_levels,
        params={
            "event_term_name": "push_object_by_setting_speed",
            "max_speed": 0.15,
            "ramp_steps": (24_000, 384_000),
            "target_steps": 2000,
            "increase": 0.1,
            "decrease": 0.2,
            "min_level": 0.05,
        },
    )
