# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Configuration for the 54 mm, 120 g in-hand reorientation cube."""

import os

import isaaclab.sim as sim_utils
from isaaclab.assets import RigidObjectCfg

from locolab.utils.urdf.assetx_export import assetx_export_usd

_CUBE_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), "xml", "cube.xml")

REORIENT_CUBE_CFG = RigidObjectCfg(
    # Shape and mass come from the MJCF. The hand's colliders have the higher contact priority, so their
    # parameters govern every hand-cube contact, and the cube touches nothing else.
    spawn=sim_utils.UsdFileCfg(usd_path=str(assetx_export_usd(_CUBE_XML)), activate_contact_sensors=True),
)
"""Configuration for the in-hand reorientation cube."""
