# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

import isaaclab.sim as sim_utils
from isaaclab.markers import VisualizationMarkersCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp


@configclass
class CommandsCfg:
    """Command specifications for the MDP."""

    object_pose = mdp.HoldReorientCommandCfg(
        asset_name="object",
        # The object settles this far below its spawn height.
        init_pos_offset=(0.0, 0.0, -0.018),
        make_quat_unique=False,
        orientation_success_threshold=0.2,
        update_goal_on_success=True,
        hold_steps=13,
        dwell_steps=50,
        # The goal is drawn as a frame through the object, whose faces carry the same axis colors.
        goal_pose_visualizer_cfg=VisualizationMarkersCfg(
            prim_path="/Visuals/Command/goal_pose",
            markers={
                "frame": sim_utils.UsdFileCfg(
                    usd_path=f"{ISAAC_NUCLEUS_DIR}/Props/UIElements/frame_prim.usd", scale=(0.06, 0.06, 0.06)
                )
            },
        ),
        debug_vis=False,
    )
