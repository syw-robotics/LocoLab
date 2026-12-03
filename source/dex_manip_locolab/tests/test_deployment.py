# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""The exported policy must accept the observation that the wuji-mjlab deployment builds.

``data/reorient_rollout.npz`` comes from ``scripts/tools/record_deploy_rollout.py``: hand and object
states recorded in the training environment, next to the policy observations of training.
"""

import json
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import pytest
import torch
import yaml

from isaaclab.utils.math import matrix_from_quat

from dex_manip_locolab.utils.deployment import reorient

ROOT = Path(__file__).resolve().parents[1]
ROLLOUT = ROOT / "tests" / "data" / "reorient_rollout.npz"
# the example run that ships with the package
EXAMPLE = (
    ROOT
    / "logs"
    / "z_rl"
    / "wuji_hand2_cube_reorient"
    / "2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1"
)
HISTORY = 3


def deploy_observations(rollout) -> np.ndarray:
    """The observations of wuji-mjlab's ``ObsAssembler`` (deploy/reorient/wuji_reorient_deploy/obs_builder.py).

    Joint angles and their errors normalized to the soft limits and clamped to [-1, 1], the object in the
    wrist tag frame, the last two rows of the goal-to-object rotation in that frame, the raw last action;
    each term stacked over its history, oldest frame first, the first frame filling the whole history.
    """
    lower, upper = rollout["soft_limits"].T
    center, half_range = (lower + upper) / 2, (upper - lower) / 2 + 1e-6
    tag = matrix_from_quat(torch.tensor(reorient.TAG_QUAT, dtype=torch.float64)).numpy()

    def normalize(q):
        return np.clip((q - center) / half_range, -1.0, 1.0)

    frames = []
    for k in range(len(rollout["obs"])):
        object_rot = matrix_from_quat(torch.from_numpy(rollout["object_quat"][k]).double()).numpy()
        goal_rot = matrix_from_quat(torch.from_numpy(rollout["goal_quat"][k]).double()).numpy()
        error_tag = tag.T @ object_rot @ goal_rot.T @ tag
        frames.append(
            (
                normalize(rollout["joint_pos"][k]),
                normalize(rollout["joint_pos"][k]) - normalize(rollout["target"][k]),
                tag.T @ (rollout["object_pos"][k] - np.array(reorient.TAG_POS)),
                error_tag.reshape(9)[3:],
                rollout["action"][k],
            )
        )
    observations = []
    for k in range(len(frames)):
        history = [frames[max(k - lag, 0)] for lag in reversed(range(HISTORY))]
        observations.append(np.concatenate([np.concatenate([frame[term] for frame in history]) for term in range(5)]))
    return np.array(observations, dtype=np.float32)


@pytest.fixture(scope="module")
def rollout():
    return np.load(ROLLOUT)


@pytest.fixture(scope="module")
def adapter(rollout):
    return reorient._ObservationAdapter(
        torch.from_numpy(rollout["soft_limits"]), torch.from_numpy(rollout["default_joint_pos"]), HISTORY
    )


def test_the_input_layer_turns_the_deployment_observation_into_the_training_one(rollout, adapter):
    adapted = adapter(torch.from_numpy(deploy_observations(rollout))).numpy()
    # The deployment clamps joint angles at the soft limits, so beyond a limit the layer can only recover
    # the limit. Targets stay inside the limits. Expect the training observation of the clamped angles.
    joints = rollout["joint_pos"]
    overshoot = joints - np.clip(joints, *rollout["soft_limits"].T)
    expected, dof = rollout["obs"].copy(), joints.shape[1]
    for frame in range(HISTORY):
        lagged = overshoot[np.maximum(np.arange(len(joints)) - (HISTORY - 1 - frame), 0)]
        for term in (0, 1):  # joint angles and joint errors
            start = (term * HISTORY + frame) * dof
            expected[:, start : start + dof] -= lagged
    assert (overshoot != 0).any(), "the recording should include joints past their soft limits"
    np.testing.assert_allclose(adapted, expected, atol=2e-5)


def test_the_input_layer_runs_in_front_of_the_actor(adapter, tmp_path):
    actor = torch.nn.Sequential(torch.nn.Linear(207, 64), torch.nn.ELU(), torch.nn.Linear(64, 20))
    torch.onnx.export(
        actor,
        (torch.zeros(1, 207),),
        tmp_path / "actor.onnx",
        input_names=["obs"],
        output_names=["actions"],
        opset_version=18,
        dynamo=False,
    )
    onnx.save(reorient._prepend(adapter, onnx.load(tmp_path / "actor.onnx")), tmp_path / "policy.onnx")
    session = ort.InferenceSession(tmp_path / "policy.onnx", providers=["CPUExecutionProvider"])
    observation = torch.randn(1, 207)
    expected = actor(adapter(observation)).detach().numpy()
    np.testing.assert_allclose(session.run(None, {"obs": observation.numpy()})[0], expected, atol=1e-5)


def test_the_example_policy_carries_what_the_deployment_checks():
    config = json.loads((EXAMPLE / "exported" / "config.json").read_text(encoding="utf-8"))
    env = yaml.unsafe_load((EXAMPLE / "params" / "env.yaml").read_text(encoding="utf-8"))
    session = ort.InferenceSession(EXAMPLE / "exported" / "policy.onnx", providers=["CPUExecutionProvider"])
    assert [session.get_inputs()[0].shape, session.get_outputs()[0].shape] == [[1, 207], [1, 20]]
    identity = json.loads(session.get_modelmeta().custom_metadata_map["wuji_policy_identity"])
    assert identity == {key: config[key] for key in identity}
    assert config["obs_term_names"] == list(reorient.DEPLOY_TERMS)
    assert config["ctrl_dt"] == pytest.approx(env["sim"]["dt"] * env["decimation"])
    assert config["ema_alpha"] == env["actions"]["joint_pos"]["alpha"]
    assert config["action_scale"] == env["actions"]["joint_pos"]["scale"]
    assert config["history_len"] == env["observations"]["policy"]["history_length"]
