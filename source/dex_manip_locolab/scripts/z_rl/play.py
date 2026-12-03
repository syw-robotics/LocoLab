# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Play a Z-RL checkpoint of a dex_manip_locolab task; ``--export_onnx`` writes the wuji-mjlab policy.

The checkpoint plays as with ``locolab.entrypoints.z_rl.play``. With ``--export_onnx``, ``exported/`` beside
the checkpoint receives ``policy.onnx`` and ``config.json`` for ``deploy/reorient`` of wuji-mjlab.
"""

import os

import torch

from locolab.entrypoints.z_rl.play import main


def export_onnx(runner, policy, path: str) -> None:
    """Export the actor, then turn it into the policy that wuji-mjlab deploys."""
    from dex_manip_locolab.utils.deployment import export_reorient_deployment

    default_device = torch.get_default_device()
    try:
        torch.set_default_device("cpu")
        runner.export_policy_to_onnx(path=path, filename="policy.onnx")
    finally:
        torch.set_default_device(default_device)
    export_reorient_deployment(runner.env.unwrapped, os.path.join(path, "policy.onnx"), runner.env.clip_actions)


if __name__ == "__main__":
    main(export_onnx=export_onnx)
