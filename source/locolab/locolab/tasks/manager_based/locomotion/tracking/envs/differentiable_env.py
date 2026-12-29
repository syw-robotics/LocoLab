"""Differentiable G1 tracking with the manager's motion, action and reward conventions."""

import torch
from tensordict import TensorDict
from z_rl.env import DifferentiableEnv, Trajectory
from z_rl.models.dynamics import quat_apply, quat_inv, quat_mul, rotation_error

from isaaclab.utils.math import matrix_from_quat

from locolab.utils.motion.kinematics import Kinematics
from locolab.utils.motion.math import relative_body_poses
from locolab.utils.observations import uniform_noise_scales
from locolab.utils.viewer.assets import robot_mjcf_path


def rot6d(q):
    return matrix_from_quat(q)[..., :2].flatten(-2)


class TrackingDifferentiableEnv(DifferentiableEnv):
    """Differentiable G1 tracking in the motion clip's joint and body order.

    At step t the actor sees reference frame t and the previous action. The
    simulator advances to state t+1, which is scored against the same frame t.
    ``evaluate`` computes full-body kinematics once for the whole rollout.
    """

    num_joints = 29
    context_dim = 33  # Sliding friction, 29 encoder biases, torso COM displacement.

    def __init__(self, env, dynamics=None, kin_class=Kinematics):
        super().__init__(dynamics)
        self.dt = env.step_dt
        self.max_episode_length = env.max_episode_length
        command = env.command_manager.get_term("motion")
        body_names = list(command.cfg.body_names)
        self.xml = robot_mjcf_path(command.robot.cfg)
        self.kin = kin_class(self.xml, list(command.cfg.joint_names), body_names)

        self._bind_motion(command)
        self._bind_robot(command)
        self._bind_actions(env)
        self.register_buffer("noise_scale", None)
        self.bind_policy_observations(env)
        self._bind_scoring(env.cfg, body_names)

    @classmethod
    def from_nabla(cls, env):
        """Use the G1 manager environment's Nabla solver for differentiable rollouts."""
        from .nabla_dynamics import NablaDynamics

        return cls(env, dynamics=NablaDynamics(env))

    # ===== Rollout interface ===== 

    def start(self, env):
        """Read a fresh manager reset in local world coordinates, ordered like the motion."""
        command = env.command_manager.get_term("motion")
        robot = command.robot
        data = robot.data
        state = torch.cat(
            (
                data.root_link_pos_w.torch - env.scene.env_origins,
                data.root_link_quat_w.torch,
                data.root_link_lin_vel_w.torch,
                data.root_link_ang_vel_w.torch,
                command.robot_joint_pos,
                command.robot_joint_vel,
            ),
            -1,
        )
        context = self.dynamics.context(robot.encoder_bias[:, command.joint_ids])
        return dict(
            state=state,
            frame=command.time_steps,
            previous_action=env.action_manager.action,
            episode_step=env.episode_length_buf,
            context=context,
        )

    def prepare(self, start, horizon):
        """Build H+1 reference frames and H truncation flags for a rollout of H actions."""
        frames, truncated = self._frames(start, horizon)
        obs = self.observe(start["state"], start["previous_action"], frames[0], start["context"], None)
        return obs, frames, truncated

    def control(self, action, command):
        """Convert the actor output to a joint position target in radians."""
        offset = self.joint_pos[command] if self.use_reference_residual else self.action_offset
        target = offset + self.action_scale * action
        if self.action_clip is not None:
            target = target.clamp(self.action_clip[:, 0], self.action_clip[:, 1])
        return target

    def observe(self, state, action, command, context, obs):
        """Build the actor input for one rollout step. Only this path samples noise."""
        _, _, policy_terms, _ = self._proprioception_terms(state, action, context)
        policy = torch.cat((*self._reference_terms(command), *policy_terms), -1)
        if self.noise_scale is not None:
            policy = policy + (2 * torch.rand_like(policy) - 1) * self.noise_scale
        return TensorDict(dict(policy=policy), batch_size=state.shape[:-1])

    def evaluate(self, traj: Trajectory):
        """Return H+1 observations, H rewards and H termination probabilities."""
        bodies = self.kin(traj.states)
        reward, termination_prob = self._tracking(traj, traj.commands, bodies)
        obs = self._observations(traj.states, traj.actions, traj.context, traj.commands, bodies)
        return obs, reward, termination_prob

    def _frames(self, start, horizon):
        first_frame = start["frame"]
        last_frame = self.frame_end[first_frame] - 1
        offsets = torch.arange(horizon + 1, device=first_frame.device)[:, None]
        frames = (first_frame + offsets).clamp_max(last_frame)

        # The action on the final reference frame still earns a reward.
        clip_ended = frames[:-1] >= last_frame
        timeout = start["episode_step"] + offsets[1:] >= self.max_episode_length
        return frames, clip_ended | timeout

    def _tracking(self, traj, frames, bodies):
        """Align each reference at the pre-step anchor, then score the resulting pose."""
        frame = frames[:-1]
        body_pos, body_quat = bodies[:2]
        anchor_pos = body_pos[:-1, :, self.anchor]
        anchor_quat = body_quat[:-1, :, self.anchor]
        aligned = self._align(frame, anchor_pos, anchor_quat)
        next_bodies = tuple(body[1:] for body in bodies)
        reward = self._reward(
            state=traj.states[1:],
            frame=frame,
            action=traj.actions[1:],
            previous_action=traj.actions[:-1],
            bodies=next_bodies,
            aligned=aligned,
        )
        errors = self._body_termination_errors(frame, next_bodies, aligned)
        return reward, self._termination_probability(errors)

    # ===== State and observations. The leading dimensions can be [env] or [time, env] ===== 

    def _pelvis_state(self, state):
        """Pelvis position, xyzw orientation, linear and angular velocities in world axes."""
        return state[..., :13].split((3, 4, 3, 3), dim=-1)

    def _joint_state(self, state):
        return state[..., 13:].split(self.num_joints, dim=-1)

    def _reference_terms(self, frame):
        return [getattr(self, name)[frame] for name in self.command_terms]

    def _proprioception_terms(self, state, previous_action, context):
        _, base_quat, linear_vel_w, angular_vel_w = self._pelvis_state(state)
        base_inv = quat_inv(base_quat)
        angular_vel_b = quat_apply(base_inv, angular_vel_w)
        gravity_b = quat_apply(base_inv, self.world_down)
        joint_pos, joint_vel = self._joint_state(state)
        joint_pos = joint_pos - self.default_q
        joint_vel = joint_vel - self.default_qd

        # The actor reads biased encoders. The critic sees clean joint positions.
        encoder_bias = context[..., 1 : 1 + self.num_joints]
        policy_terms = (angular_vel_b, gravity_b, joint_pos + encoder_bias, joint_vel, previous_action)
        critic_terms = (angular_vel_b, gravity_b, joint_pos, joint_vel, previous_action)
        return base_inv, linear_vel_w, policy_terms, critic_terms

    def observations(self, state, previous_action, context, frame):
        """Build policy and critic inputs without sampling observation noise."""
        return self._observations(state, previous_action, context, frame, self.kin(state))

    def _observations(self, state, previous_action, context, frame, bodies):
        command, policy_terms, _, critic = self._observation_parts(state, previous_action, context, frame, bodies)
        policy = torch.cat((command, *policy_terms), -1)
        return TensorDict(dict(policy=policy, critic=critic), batch_size=state.shape[:-1])

    def _anchor_observations(self, frame, bodies):
        """Express the reference anchor and robot links in the robot's current anchor frame."""
        body_pos_w, body_quat_w = bodies[:2]
        anchor_pos = body_pos_w[..., self.anchor, :]
        anchor_inv = quat_inv(body_quat_w[..., self.anchor, :])
        ref_pos = quat_apply(anchor_inv, self.body_pos_w[frame, self.anchor] - anchor_pos)
        ref_ori = rot6d(quat_mul(anchor_inv, self.body_quat_w[frame, self.anchor]))
        world_to_anchor = anchor_inv[..., None, :]
        body_pos = quat_apply(world_to_anchor, body_pos_w - anchor_pos[..., None, :])
        body_ori = rot6d(quat_mul(world_to_anchor.expand_as(body_quat_w), body_quat_w))
        return ref_pos, ref_ori, body_pos.flatten(-2), body_ori.flatten(-2)

    def _observation_parts(self, state, previous_action, context, frame, bodies):
        anchor_terms = self._anchor_observations(frame, bodies)
        base_inv, linear_vel_w, policy_terms, critic_terms = self._proprioception_terms(state, previous_action, context)

        # Isaac Lab's base_lin_vel uses the root COM, while the state stores velocity at the link origin.
        angular_vel_b = critic_terms[0]
        com_vel_b = quat_apply(base_inv, linear_vel_w) + torch.linalg.cross(
            angular_vel_b, self.root_com.expand_as(angular_vel_b)
        )
        command = torch.cat(self._reference_terms(frame), -1)
        critic = torch.cat((command, *anchor_terms, com_vel_b, *critic_terms), -1)
        return command, policy_terms, base_inv, critic

    # ===== Reference alignment and transition scoring ===== 

    def _aligned_reference(self, frame, anchor_state):
        # The pelvis is already in the state. Other anchors need forward kinematics.
        if self.anchor == 0:
            anchor_pos, anchor_quat, _, _ = self._pelvis_state(anchor_state)
        else:
            body_pos, body_quat, _, _ = self.kin(anchor_state)
            anchor_pos = body_pos[..., self.anchor, :]
            anchor_quat = body_quat[..., self.anchor, :]
        return self._align(frame, anchor_pos, anchor_quat)

    def _align(self, frame, anchor_pos, anchor_quat):
        # relative_body_poses takes one batch dimension. Fold time and environments together.
        flat_frames = frame.flatten()
        ref_pos = self.body_pos_w[flat_frames]
        ref_quat = self.body_quat_w[flat_frames]
        aligned_pos, aligned_quat = relative_body_poses(
            ref_pos[:, self.anchor],
            ref_quat[:, self.anchor],
            anchor_pos.reshape(-1, 3),
            anchor_quat.reshape(-1, 4),
            ref_pos,
            ref_quat,
        )
        return (
            aligned_pos.reshape(*frame.shape, *aligned_pos.shape[1:]),
            aligned_quat.reshape(*frame.shape, *aligned_quat.shape[1:]),
        )

    def reward(self, state, frame, action, previous_action, anchor_state):
        bodies = self.kin(state)
        aligned = self._aligned_reference(frame, anchor_state)
        return self._reward(state, frame, action, previous_action, bodies, aligned)

    def _tracking_errors(self, frame, bodies, aligned):
        """Anchor pose and velocities use the world frame. Body poses use the aligned reference."""
        body_pos, body_quat, linear_vel, angular_vel = bodies
        aligned_pos, aligned_quat = aligned
        return (
            (body_pos[..., self.anchor, :] - self.body_pos_w[frame, self.anchor]).square().sum(-1),
            rotation_error(body_quat[..., self.anchor, :], self.body_quat_w[frame, self.anchor]),
            (body_pos - aligned_pos).square().sum(-1).mean(-1),
            rotation_error(body_quat, aligned_quat).mean(-1),
            (linear_vel - self.body_lin_vel_w[frame]).square().sum(-1).mean(-1),
            (angular_vel - self.body_ang_vel_w[frame]).square().sum(-1).mean(-1),
        )

    def _reward(self, state, frame, action, previous_action, bodies, aligned):
        errors = self._tracking_errors(frame, bodies, aligned)
        *tracking_weights, action_rate_weight, joint_limit_weight = self.reward_weights
        tracking_reward = sum(
            weight * torch.exp(-error / std**2)
            for weight, error, std in zip(tracking_weights, errors, self.reward_stds)
        )

        action_rate = (action - previous_action).square().sum(-1)
        joint_pos, _ = self._joint_state(state)
        lower, upper = self.limits[:, 0], self.limits[:, 1]
        limit_violation = ((lower - joint_pos).clamp_min(0) + (joint_pos - upper).clamp_min(0)).sum(-1)
        return (tracking_reward + action_rate_weight * action_rate + joint_limit_weight * limit_violation) * self.dt

    def termination(self, state, frame, anchor_state):
        errors = self._termination_errors(state, frame, anchor_state)
        return torch.stack([error > limit for error, limit in zip(errors, self.thresholds)], -1).any(-1)

    def soft_termination(self, state, frame, anchor_state):
        errors = self._termination_errors(state, frame, anchor_state)
        return self._termination_probability(errors)

    def _termination_errors(self, state, frame, anchor_state):
        bodies = self.kin(state)
        aligned = self._aligned_reference(frame, anchor_state) if self.end_effectors else None
        return self._body_termination_errors(frame, bodies, aligned)

    def _body_termination_errors(self, frame, bodies, aligned):
        body_pos, body_quat = bodies[:2]
        height = (body_pos[..., self.anchor, 2] - self.body_pos_w[frame, self.anchor, 2]).abs()
        # Same projected-gravity z difference as LocoLab's bad_anchor_ori, before thresholding.
        robot_xy = body_quat[..., self.anchor, :2].square().sum(-1)
        motion_xy = self.body_quat_w[frame, self.anchor, :2].square().sum(-1)
        tilt = (2 * (motion_xy - robot_xy)).abs()
        if not self.end_effectors:
            return height, tilt

        effector_z = body_pos[..., self.end_effectors, 2]
        target_z = aligned[0][..., self.end_effectors, 2]
        return height, tilt, (effector_z - target_z).abs().amax(-1)

    def _termination_probability(self, errors):
        # prod backward reads a CUDA scalar in eager mode, which breaks capture.
        survival = 1
        for error, threshold, temperature in zip(errors, self.thresholds, (0.02, 0.04, 0.02)):
            survival = survival * torch.sigmoid((threshold - error) / temperature)
        return 1 - survival

    # ===== Bind manager configuration and tensors once at construction ===== 

    def _bind_motion(self, command):
        if tuple(command.cfg.command_frame_offsets) != (0,):
            raise ValueError("Differentiable tracking expects a single current-frame command.")
        self.anchor = command.motion_anchor_body_index
        self.command_terms = tuple(command.cfg.command_terms)
        names = ("joint_pos", "joint_vel", "body_pos_w", "body_quat_w", "body_lin_vel_w", "body_ang_vel_w", "frame_end")
        reference = {name: getattr(command.motion, name) for name in names}
        reference.update(zip(self.command_terms, command.command_sources, strict=True))
        for name, value in reference.items():
            self.register_buffer(name, value)

    def _bind_robot(self, command):
        data = command.robot.data
        joint_ids = command.joint_ids
        self.register_buffer("default_q", data.default_joint_pos.torch[0, joint_ids])
        self.register_buffer("default_qd", data.default_joint_vel.torch[0, joint_ids])
        self.register_buffer("limits", data.soft_joint_pos_limits.torch[0, joint_ids])
        self.register_buffer("root_com", data.body_com_pos_b.torch[0, command._body_ids[0]].clone())
        self.register_buffer("world_down", self.default_q.new_tensor([0.0, 0.0, -1.0]), persistent=False)

    def _bind_actions(self, env):
        action = env.action_manager.get_term("joint_pos")
        self.use_reference_residual = action.cfg.use_reference_residual
        for name, value in (("action_scale", action._scale), ("action_offset", action._offset)):
            value = torch.as_tensor(value, device=env.device).expand(env.num_envs, self.num_joints)
            self.register_buffer(name, value[0])
        self.register_buffer("action_clip", action._clip[0] if action.cfg.clip is not None else None)

    def bind_policy_observations(self, env):
        terms = ("command", "base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions")
        if tuple(env.observation_manager.active_terms["policy"]) != terms:
            raise ValueError("Differentiable tracking requires the G1 policy observation order.")
        if env.cfg.observations.policy.enable_corruption:
            joints = self.num_joints
            widths = (env.command_manager.get_term("motion").command_dim, 3, 3, joints, joints, joints)
            self.noise_scale = uniform_noise_scales(env.observation_manager, "policy", widths, env.device)

    def _bind_scoring(self, cfg, body_names):
        # Match the order of _tracking_errors, followed by the two penalties.
        rewards = cfg.rewards
        tracking = (
            rewards.motion_global_root_pos,
            rewards.motion_global_root_ori,
            rewards.motion_body_pos,
            rewards.motion_body_ori,
            rewards.motion_body_lin_vel,
            rewards.motion_body_ang_vel,
        )
        self.reward_weights = tuple(term.weight for term in (*tracking, rewards.action_rate, rewards.joint_limit))
        self.reward_stds = tuple(term.params["std"] for term in tracking)

        done = cfg.terminations
        self.thresholds = (done.anchor_pos.params["threshold"], done.anchor_ori.params["threshold"])
        self.end_effectors = ()
        if done.ee_body_pos is not None:
            self.end_effectors = tuple(body_names.index(name) for name in done.ee_body_pos.params["body_names"])
            self.thresholds += (done.ee_body_pos.params["threshold"],)
