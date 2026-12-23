"""Feedforward Z-RL PPO for independently stepped Isaac Lab MDP2 groups."""

import copy
import math
import os
import time

import torch
from z_rl.algorithms import PPO
from z_rl.runners import OnPolicyRunner
from z_rl.storage import RolloutStorage
from z_rl.utils import check_nan


def group_schedule(groups, periods, horizon):
    """Repeat the same complete sampling cycles each PPO iteration."""
    if periods is None:
        # Advance every simulation by the same physical duration over the rollout.
        steps = {name: group.cfg.decimation for name, group in groups.items()}
        tick = math.gcd(*steps.values())
        periods = {name: count // tick for name, count in steps.items()}
    if not isinstance(periods, dict) or periods.keys() - groups.keys():
        raise ValueError(f"group_periods must map group names from {list(groups)} to step intervals.")
    rates = {name: periods.get(name, 1) for name in groups}
    if any(type(p) is not int or p < 1 or horizon % p for p in rates.values()):
        raise ValueError("Each group period must be a positive integer dividing num_steps_per_env.")
    return [tuple(name for name, p in rates.items() if tick % p == 0) for tick in range(horizon)]


def split_collectors(alg, groups, samples):
    """Share the policy and optimizer. Each group's trajectory occupies a contiguous slice of the PPO batch."""
    batch = alg.storage
    total = sum(samples.values())
    if total % alg.num_mini_batches:
        raise ValueError(f"The {total} collected samples must divide evenly into {alg.num_mini_batches} minibatches.")
    # Reuse Z-RL's preallocated rollout. Its feedforward minibatches flatten the first two dimensions.
    fields = ("observations", "actions", "values", "returns", "advantages", "actions_log_prob", "dones", "rewards")
    batch.num_transitions_per_env, batch.num_envs = 1, total
    for field in fields:
        flat = getattr(batch, field).flatten(0, 1)
        setattr(batch, field, flat[:total].unsqueeze(0))

    collectors = {}
    offset = 0
    for name, count in samples.items():
        collector = copy.copy(alg)
        collector.transition = RolloutStorage.Transition()
        collector.normalize_advantage_per_mini_batch = True  # Normalize across all groups after GAE.
        collector.storage = buf = copy.copy(batch)
        buf.num_envs = groups[name].num_envs
        buf.num_transitions_per_env = count // buf.num_envs
        for field in fields:
            view = getattr(batch, field)[0, offset : offset + count]
            setattr(buf, field, view.unflatten(0, (buf.num_transitions_per_env, buf.num_envs)))
        collectors[name] = collector
        offset += count
    return collectors


def finish_rollout(alg, collectors, obs, rows):
    """Bootstrap each trajectory from its own state. Only valid samples participate in normalization."""
    for name, collector in collectors.items():
        collector.compute_returns(obs[rows[name]])
        collector.storage.clear()
    batch = alg.storage
    buffers = [collector.storage for collector in collectors.values()]
    # Keep the merged distribution buffers at fixed addresses for PPO graph replay.
    if batch.distribution_params is None:
        batch.distribution_params = tuple(
            p.new_empty(1, batch.num_envs, *p.shape[2:]) for p in buffers[0].distribution_params
        )
    for dst, *params in zip(batch.distribution_params, *(buf.distribution_params for buf in buffers)):
        torch.cat([p.flatten(0, 1) for p in params], out=dst[0])
    adv = batch.advantages
    torch.cat([buf.advantages.flatten(0, 1) for buf in buffers], out=adv[0])
    if not alg.normalize_advantage_per_mini_batch:
        adv.sub_(adv.mean()).div_(adv.std() + 1e-8)
    batch.step = 1


class SplitRunner(OnPolicyRunner):
    """Use the standard runner unless the task asks to sample groups at different intervals."""

    def learn(self, num_learning_iterations, init_at_random_ep_len=False) -> None:
        env, alg, logger = self.env, self.alg, self.logger
        groups, rows = env.unwrapped.groups, env.unwrapped.rows
        horizon = self.cfg["num_steps_per_env"]
        schedule = group_schedule(groups, self.cfg["group_periods"], horizon)
        counts = {name: sum(name in active for active in schedule) for name in groups}
        print("[MDP2] Control rates (Hz) =", {name: 1.0 / group.step_dt for name, group in groups.items()})
        if init_at_random_ep_len:
            for group in groups.values():
                group.episode_length_buf = torch.randint_like(
                    group.episode_length_buf, high=int(group.max_episode_length)
                )
        if all(count == horizon for count in counts.values()):
            super().learn(num_learning_iterations, init_at_random_ep_len=False)
            return
        if type(alg) is not PPO or alg.actor.is_recurrent or alg.critic.is_recurrent:
            raise ValueError("Independent group sampling requires feedforward Z-RL PPO.")
        obs = env.get_observations().to(self.device)
        samples = {name: group.num_envs * counts[name] for name, group in groups.items()}
        collectors = split_collectors(alg, groups, samples)
        print(f"[MDP2] PPO samples per rollout = {samples}")
        actions = torch.empty(env.action_space.shape, device=env.device)
        alg.train_mode()
        if self.is_distributed:
            alg.broadcast_parameters()
        logger.init_logging_writer()
        # Keep the logger's per-world counters separate and share its completed-episode queues.
        loggers = {}
        for name, row in rows.items():
            loggers[name] = copy.copy(logger)
            loggers[name].cur_reward_sum = logger.cur_reward_sum[row]
            loggers[name].cur_episode_length = logger.cur_episode_length[row]

        first = self.current_learning_iteration
        end = first + num_learning_iterations
        for it in range(first, end):
            start = time.perf_counter()
            with torch.inference_mode():
                for active in schedule:
                    if not active:
                        continue
                    for name in active:
                        actions[rows[name]].copy_(collectors[name].act(obs[rows[name]]))
                    obs, rewards, dones, infos = env.step(actions, groups=active)
                    obs, rewards, dones = obs.to(self.device), rewards.to(self.device), dones.to(self.device)
                    for name in active:
                        row = rows[name]
                        if self.cfg.get("check_for_nan", True):
                            check_nan(obs[row], rewards[row], dones[row])
                        extras = {"time_outs": infos["time_outs"][row]} if "time_outs" in infos else {}
                        collectors[name].process_env_step(obs[row], rewards[row], dones[row], extras)
                        loggers[name].process_env_step(rewards[row], dones[row, None], extras)
                collected = time.perf_counter()
                finish_rollout(alg, collectors, obs, rows)
            losses = alg.update()
            self.current_learning_iteration = it
            if logger.writer and (it + 1) % self.cfg["compute_command_metric_interval"] == 0:
                logger.ep_extras.append(self.compute_command_metrics())
            logger.log(
                it=it,
                start_it=first,
                total_it=end,
                collect_time=collected - start,
                learn_time=time.perf_counter() - collected,
                loss_dict=losses,
                learning_rate=alg.learning_rate,
                action_std=alg.get_policy().output_std,
                collection_size=sum(samples.values()) * self.gpu_world_size,
            )
            if logger.writer and (it % self.cfg["save_interval"] == 0 or it == end - 1):
                self.save(os.path.join(logger.log_dir, f"model_{it}.pt"))
        if logger.writer:
            logger.stop_logging_writer()
