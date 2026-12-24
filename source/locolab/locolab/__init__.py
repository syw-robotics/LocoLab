# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""LocoLab: locomotion environments and utilities on Isaac Lab.

Import ``locolab.tasks`` to register Gym environments and installed
``locolab.tasks`` plugins. The package root does not load Isaac Sim.
"""

from pathlib import Path
import sys

# Select the private copy before Isaac Lab imports Newton, only in LocoLab processes.
_steel = Path(sys.prefix) / "share/locolab/steel"
if "newton" not in sys.modules and (_steel / "newton/__init__.py").is_file():
    sys.path.insert(0, str(_steel))
