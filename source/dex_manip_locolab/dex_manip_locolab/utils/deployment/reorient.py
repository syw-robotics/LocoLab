# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Export in-hand reorientation policies for the reorient deployment of wuji-mjlab.

wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab) runs ``deploy/reorient/scripts/run_policy.py``
on the real Wuji Hand 2. It feeds a policy its own 207-dim observation, defined in
``deploy/reorient/wuji_reorient_deploy/obs_builder.py``, and post-processes the 20 raw actions exactly as
the training action term here does. The observations differ in their units and frames only, so the
exported ``policy.onnx`` starts with a fixed layer that turns the wuji-mjlab observation into the one this
policy was trained on. ``config.json`` beside it carries the control settings and the policy identity
that the deployment checks before it moves the hand.
"""

import io
import json
from pathlib import Path

import onnx
import torch

from isaaclab.utils.math import matrix_from_quat

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp

# Pose of the wrist AprilTag in the frame of the hand's root body r_mount, on the reorient rig of
# wuji-mjlab. The camera process reports the object in this tag frame. Quaternion is (x, y, z, w).
TAG_POS = (0.0, 0.037158, 0.034739)
TAG_QUAT = (-0.5, -0.5, -0.5, 0.5)
# The training observation terms, in order, that the wuji-mjlab observation terms below stand in for.
TRAINING_TERMS = (
    "joint_pos_rel_biased",
    "joint_pos_target_error",
    "object_pos_b",
    "goal_rot_error_6d_b",
    "last_action",
)
DEPLOY_TERMS = ("noisy_joint_angles", "qpos_error", "cube_pos_in_tag", "cube_ori_error", "action_history")
# The deployment's own normalization adds this to the half range of every joint.
_EPS = 1e-6
# Version of the policy identity that wuji-mjlab's ONNXPolicy accepts.
_POLICY_SCHEMA = 1


def export_reorient_deployment(env, path: str | Path, clip_actions: float | None = None) -> None:
    """Rewrite the exported actor at ``path`` for wuji-mjlab and write its ``config.json`` beside it."""
    path = Path(path).resolve()
    action = env.action_manager.get_term("joint_pos")
    if not isinstance(action, mdp.EMAJointPositionAction):
        raise ValueError("Reorientation deployment requires an EMAJointPositionAction named joint_pos.")
    robot = env.scene[action.cfg.asset_name]
    names = list(action._joint_names)
    if names != list(robot.cfg.joint_sdk_names):
        raise ValueError("The action term must drive all hand joints in the wuji_sdk order.")
    group = env.cfg.observations.policy
    terms = [term.func.__name__ for term in env.observation_manager._group_obs_term_cfgs["policy"]]
    if tuple(terms) != TRAINING_TERMS or not group.concatenate_terms:
        raise ValueError(f"wuji-mjlab deployment expects the policy observations {TRAINING_TERMS}, got {terms}.")
    if clip_actions != 1.0 or action.cfg.scale != 0.5:
        raise ValueError("wuji-mjlab clips actions to [-1, 1] and scales them by its configured action_scale.")

    limits = robot.data.soft_joint_pos_limits.torch[0, action._joint_ids].cpu()
    default = robot.data.default_joint_pos.torch[0, action._joint_ids].cpu()
    adapter = _ObservationAdapter(limits, default, group.history_length)
    onnx.save(_prepend(adapter, onnx.load(path)), path)

    joint_order = [f"right_finger{index // 4 + 1}_joint{index % 4 + 1}" for index in range(len(names))]
    identity = {
        "policy_schema": _POLICY_SCHEMA,
        "hand_gen": 2,
        # the converted hand model; wuji-mjlab records this name but does not check it
        "robot_mjcf": Path(robot.cfg.spawn.usd_path).stem,
        "joint_order": joint_order,
        "default_joint_pos": default.tolist(),
        "default_joint_pos_source": "scene.robot.init_state.joint_pos",
        "obs_term_names": list(DEPLOY_TERMS),
    }
    config = {
        "action_scale": action.cfg.scale,
        "ema_alpha": action.cfg.alpha,
        # The policy was trained without holding the default pose at the start of an episode.
        "warmup_time_s": 0.0,
        "control_mode": "absolute",
        "ctrl_dt": env.step_dt,
        "history_len": group.history_length,
        **identity,
    }
    model = onnx.load(path)
    _strip_source_locations(model)
    model.metadata_props.add(
        key="wuji_policy_identity", value=json.dumps(identity, sort_keys=True, separators=(",", ":"))
    )
    onnx.save(model, path)
    path.with_name("config.json").write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")


class _ObservationAdapter(torch.nn.Module):
    """Turn the wuji-mjlab observation into the training observation of this policy.

    Both stack each term over the same history, oldest frame first, and concatenate the terms in the
    same order. Per frame:

    - joint angles: normalized to the soft joint limits there, offset from the default pose here [rad];
    - joint position minus target: in normalized units there, in radians here;
    - object position: in the tag frame there, in the root frame here [m];
    - rotation from the goal to the object: the last two rows of its matrix in the tag frame there, the
      first two columns in the root frame here;
    - previous action: raw there, clipped to [-1, 1] here.
    """

    def __init__(self, limits: torch.Tensor, default: torch.Tensor, history: int):
        super().__init__()
        self.history = history
        self.register_buffer("center", limits.mean(dim=-1))
        self.register_buffer("half_range", (limits[:, 1] - limits[:, 0]) / 2 + _EPS)
        self.register_buffer("default", default)
        self.register_buffer("tag_pos", torch.tensor(TAG_POS))
        self.register_buffer("tag_rot", matrix_from_quat(torch.tensor(TAG_QUAT)))

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        dof = self.center.numel()
        sizes = [dof, dof, 3, 6, dof]
        joint, error, position, rotation, action = torch.split(obs, [size * self.history for size in sizes], dim=-1)
        frames = obs.shape[0] * self.history
        position = position.reshape(frames, 3) @ self.tag_rot.T + self.tag_pos
        rows = rotation.reshape(frames, 2, 3)
        error_tag = torch.cat((torch.linalg.cross(rows[:, 0], rows[:, 1]).unsqueeze(1), rows), dim=1)
        error_root = self.tag_rot @ error_tag @ self.tag_rot.T
        return torch.cat(
            (
                (joint.reshape(frames, dof) * self.half_range + self.center - self.default).reshape(obs.shape[0], -1),
                (error.reshape(frames, dof) * self.half_range).reshape(obs.shape[0], -1),
                position.reshape(obs.shape[0], -1),
                error_root[..., :2].reshape(obs.shape[0], -1),
                action.clamp(-1.0, 1.0),
            ),
            dim=-1,
        )


def _prepend(adapter: _ObservationAdapter, actor: onnx.ModelProto) -> onnx.ModelProto:
    """Return a model that runs ``adapter`` and feeds its output to ``actor`` under the actor's input name."""
    actor_input = actor.graph.input[0]
    shape = [dim.dim_value for dim in actor_input.type.tensor_type.shape.dim]
    opset = next(entry.version for entry in actor.opset_import if entry.domain in ("", "ai.onnx"))
    buffer = _export(adapter, torch.zeros(shape), opset)
    head = onnx.load_model_from_string(buffer)
    head.ir_version = actor.ir_version
    head = onnx.compose.add_prefix(head, "adapter/")
    merged = onnx.compose.merge_models(head, actor, io_map=[(head.graph.output[0].name, actor_input.name)])
    merged.graph.input[0].name = actor_input.name
    for node in merged.graph.node:
        node.input[:] = [actor_input.name if name == head.graph.input[0].name else name for name in node.input]
    onnx.checker.check_model(merged)
    return merged


def _strip_source_locations(model: onnx.ModelProto) -> None:
    """Drop the stack traces that the torch exporter stores on each node, since they hold local file paths."""
    for graph in [model.graph, *model.functions]:
        for node in graph.node:
            node.doc_string = ""
            kept = [entry for entry in node.metadata_props if entry.key != "pkg.torch.onnx.stack_trace"]
            del node.metadata_props[:]
            node.metadata_props.extend(kept)


def _export(module: torch.nn.Module, example: torch.Tensor, opset: int) -> bytes:
    """ONNX bytes of a module with one input and one output."""
    buffer = io.BytesIO()
    torch.onnx.export(
        module, (example,), buffer, input_names=["obs"], output_names=["adapted"], opset_version=opset, dynamo=False
    )
    return buffer.getvalue()
