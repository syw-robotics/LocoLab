# Isaac Lab MDP2 in LocoLab

Start at [`make_mdp_env`](backend.py). It reads the Gym registration and chooses the environment once at startup.
Isaac Lab supplies the runtime in `isaaclab_experimental.envs` and the task API in `isaaclab_experimental.mdp2`.
LocoLab adapts manager configs, adds locomotion terms and connects the environment to the learner.

## Follow a manager task

Both paths extend Isaac Lab's `MDP2RLEnv` through [`ManagerTermsEnv`](envs/base.py).
The base resolves manager terms and robot selections and builds the actions, rewards and terminations.

| Startup message | Where to read | Who runs the control step |
| --- | --- | --- |
| `native` | [`envs/native.py`](envs/native.py) | LocoLab completes the `mdp2.TaskCfg`. Isaac Lab MDP2 runs the full step, including resets and observation history. |
| `fallback to LocoLab mdp2_compat` | [`envs/compat.py`](envs/compat.py) | MDP2 runs physics, rewards and terminations. Managers coordinate commands, events, observation updates and resets. |

For example, `Velocity-Flat-Go2-Play` enables `env.commands.base_velocity.debug_vis=True`.
The command manager draws the debug markers, so LocoLab keeps its callbacks active.
Only `UnsupportedNativeTerm` triggers this fallback. Use `--info` to see which terms still run in Torch.

## Find the code to change

| Goal | Start here |
| --- | --- |
| Map a manager function to an upstream term or register a custom Warp function | [`conversion.py`](conversion.py) contains the mapping and `@warp_for`. |
| Change actions, observations or commands | [`mdp/actions.py`](mdp/actions.py), [`mdp/observations.py`](mdp/observations.py), [`mdp/commands/velocity.py`](mdp/commands/velocity.py) and [`mdp/commands/motion.py`](mdp/commands/motion.py). |
| Add a reward or termination | [`mdp/locomotion.py`](mdp/locomotion.py) and [`mdp/tracking.py`](mdp/tracking.py) contain LocoLab-specific terms. |
| Change events or curricula | [`mdp/events.py`](mdp/events.py), [`mdp/randomization.py`](mdp/randomization.py), [`mdp/curriculums.py`](mdp/curriculums.py) and [`mdp/patr.py`](mdp/patr.py). |
| Set a control rate per simulation | [`envs/split_cfg.py`](envs/split_cfg.py) sets each group's decimation in Isaac Lab's `MDP2SplitEnv`. |
| Evaluate a native MDP2 task | [`envs/evaluation.py`](envs/evaluation.py) passes termination flags and each group's step duration to Isaac Lab's first-episode scorer. |
| Connect a shared policy to multiple groups | [`z_rl/vec_env.py`](z_rl/vec_env.py) adapts observations and actions. [`z_rl/split_runner.py`](z_rl/split_runner.py) schedules groups and collects PPO rollouts. |

## Follow a registered MDP2 task

The Go2 split tasks register `MDP2SplitEnv` for training and `MDP2RLEnv` for single-scene playback.
They already supply an MDP2 task and skip manager conversion.
