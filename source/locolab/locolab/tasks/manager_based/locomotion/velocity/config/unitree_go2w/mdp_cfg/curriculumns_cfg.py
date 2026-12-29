# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.utils import configclass

from .... import mdp


@configclass
class RoughCurriculumsCfg:
    terrain_levels = CurrTerm(func=mdp.terrain_levels, params={"log_by_terrain_type": True})
