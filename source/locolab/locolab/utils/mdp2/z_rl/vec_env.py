"""Z-RL adapter for native Isaac Lab MDP2 tasks without manager metadata."""

import torch
from isaaclab_experimental.envs import MDP2SplitEnv
from tensordict import TensorDict
from z_rl.env import VecEnv


class NativeMDP2VecEnv(VecEnv):
    """Feed a single policy the rows of every group. By default every row advances."""

    def __init__(self, env, clip_actions):
        self.unwrapped = env
        self.cfg = env.cfg
        self.num_envs = env.num_envs
        self.device = env.device
        self.num_actions = env.single_action_space.shape[0]
        self.action_space = env.action_space
        self.observation_space = env.observation_space
        self.clip_actions = clip_actions
        self._split = isinstance(env, MDP2SplitEnv)
        self._groups = env.groups if self._split else {"": env}
        # The runner uses this bound to randomize initial episode ages.
        self.max_episode_length = min(group.max_episode_length for group in self._groups.values())
        self.reset()

    @property
    def episode_length_buf(self):
        if not self._split:
            return self.unwrapped.episode_length_buf
        return torch.cat([group.episode_length_buf for group in self._groups.values()])

    @episode_length_buf.setter
    def episode_length_buf(self, value):
        for name, group in self._groups.items():
            group.episode_length_buf = value[self.unwrapped.rows[name]] if self._split else value

    def get_observations(self):
        obs = TensorDict(self.unwrapped.obs_buf, batch_size=[self.num_envs])
        # SplitEnv returns views overwritten by the next step. PPO still needs the previous observation.
        return obs.clone() if self._split else obs

    def reset(self):
        _, extras = self.unwrapped.reset()
        return self.get_observations(), extras

    def step(self, actions, *, groups=None):
        if self.clip_actions is not None:
            actions = actions.clamp(-self.clip_actions, self.clip_actions)
        if groups is None:
            _, reward, terminated, truncated, extras = self.unwrapped.step(actions)
        else:
            _, reward, terminated, truncated, extras = self.unwrapped.step(actions, groups=groups)
        infos = dict(extras)
        if not self.cfg.is_finite_horizon:
            infos["time_outs"] = truncated & ~terminated
            if self.cfg.compute_final_obs:
                finals = [
                    TensorDict(group.extras["final_obs"], batch_size=[group.num_envs])
                    for group in self._groups.values()
                ]
                infos.update(terminated=terminated, time_outs_obs=torch.cat(finals))
        return self.get_observations(), reward, (terminated | truncated).long(), infos

    def make_command_metric_compute_function(self):
        if not self._split:
            return None

        curricula = []
        for name, group in self._groups.items():
            for use, cache in group.state.caches.items():
                if "curriculum_logs" in cache:
                    tags, values = cache["curriculum_logs"]
                    prefix = f"{name}/Curriculum/{use.removeprefix('events.')}"
                    curricula.append(([f"{prefix}/{tag}" for tag in tags], values))

        def read_logs():
            logs = {
                f"{name}/{key}": value
                for name, group in self._groups.items()
                for key, value in group.read_logs().items()
            }
            for tags, values in curricula:
                logs.update(zip(tags, values.clone()))
            return logs

        return read_logs

    def close(self):
        self.unwrapped.close()
