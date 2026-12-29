# MDP2 in LocoLab

Use the same manager task config for development in Torch and training with MDP2.
Start at [`make_mdp_env()`](backend.py). It selects the execution path once at startup.

```text
                        Task EnvCfg
                             │
                      make_mdp_env()
                             │
                ┌────────────┴────────────┐
              torch                      mdp2
                │                         │
       ManagerBasedRLEnv          Manager-based config
                                          │
                                  Convert MDP terms
                                          │
                               ┌──────────┴──────────┐
                           Supported        UnsupportedNativeTerm
                               │                     │
                             Native                Compat
                               │                     │
                               └──────────┬──────────┘
                                      MDP2RLEnv
                                          │
                                   Newton simulation
```

The diagram follows a standard manager task. Only this route catches `UnsupportedNativeTerm`. Configuration and simulation errors propagate.

**Registered MDP2 environments** (`MDP2RLEnv`, `MDP2SplitEnv` or a custom `mdp2_env_entry_point`) use their own constructor directly.

## Adapt a new task to MDP2

1. Develop the manager task with `--mdp_backend torch` and verify its behavior with Newton.
2. Keep the same task config and Newton solver. Switch to `--mdp_backend mdp2 --info`.
3. Check whether startup reports `native` or `mdp2_compat`. Review any fallback reason, remaining Torch terms and the CUDA graph capture plan.
4. Reuse existing Warp implementations. For missing observations, rewards or terminations, [register a Warp term](#add-a-warp-term) with `@warp_for` in the [task's `mdp2/`](#external-project-layout).
5. Compare Torch and Warp outputs on the same inputs, including resets. Recheck the execution path and compare training throughput with the same number of environments.

## Built-in tasks

Each task keeps its manager terms in `mdp/` and its Warp implementations in the adjacent `mdp2/`. Both use the same `config/<robot>/mdp_cfg/`.

| Task | Manager terms | Warp implementations |
| --- | --- | --- |
| Velocity | [`velocity/mdp/`](../../tasks/manager_based/locomotion/velocity/mdp/) | [`velocity/mdp2/`](../../tasks/manager_based/locomotion/velocity/mdp2/) |
| Tracking | [`tracking/mdp/`](../../tasks/manager_based/locomotion/tracking/mdp/) | [`tracking/mdp2/`](../../tasks/manager_based/locomotion/tracking/mdp2/) |

Gym task discovery skips `mdp2/`. The manager environment imports both built-in packages before conversion so Tracking can reuse Velocity terms. [Shared adapters](mdp/) handle Isaac Lab terms, joint control, observation compilation and manager callbacks.

## External project layout

Both backends use the same manager config. Keep weights, parameters and observation order in `mdp_cfg/`. Add only the modules a task needs.

| Purpose | Single task | Multiple task families |
| --- | --- | --- |
| Shared config | `config/go2/mdp_cfg/rewards_cfg.py` | `config/unitree_go2/mdp_cfg/stand_mdp_cfg/rewards_cfg.py` |
| Manager terms and shared computations | `mdp/rewards.py` | `mdp/stand_mdp/rewards.py` |
| MDP2 implementations and binders | `mdp2/rewards.py` | `mdp2/stand_mdp/rewards.py` |
| Custom environment lifecycle, if needed | `envs/teacher_mdp2.py` | `envs/flip_mdp2.py` |

Use the same category and function names across backends where practical. Keep a term's binder next to its Warp function. A Warp kernel that both backends call belongs with the shared computation in `mdp/`. Keep step ordering, reset hooks and simulation updates in `envs/`.

When two task families share a reward, put the manager function in `mdp/rewards.py` and its Warp mapping in `mdp2/rewards.py`. Import shared mappings in `mdp2/__init__.py` so either family can run in a fresh process.

**Registration runs on import.** Import the relevant term modules in the task family's `mdp2/stand_mdp/__init__.py`, for example `from . import observations, rewards`. Load the package before LocoLab converts the manager config.

- **Standard manager task** — Import the package from the matching config package, e.g. `from acrobatics.tasks.mdp2 import stand_mdp` in `stand_mdp_cfg/__init__.py`. This also runs when loading the Torch config. Keep imports free of simulation setup.
- **Custom MDP2 environment** — Point `mdp2_env_entry_point` at the class in `envs/`, e.g. `"acrobatics.tasks.envs.flip_mdp2:FlipTrackingEnv"`. Import the corresponding MDP2 package from that environment module. The registration helper applies this entry point to training only.

The registry is process-wide and keyed by the manager function. Import only the relevant task family and avoid conflicting mappings for the same function. If the project lists packages explicitly in `pyproject.toml`, include the new packages and their subpackages.

## Trace one task

```bash
python scripts/z_rl/train.py --task Velocity-Rough-Go2 --physics newton_steel --mdp_backend mdp2 --info
```

1. [`ManagerMDP2Env._manager_task()`](envs/base.py) resolves manager terms and robot selections, then builds actions, rewards and terminations.
2. [`NativeManagerMDP2Env._build()`](envs/native.py) adds commands, curricula, reset events and observations. Isaac Lab compiles the task. LocoLab then shares the resulting buffers with the managers.
3. If a term requires manager callbacks (e.g. `commands.base_velocity.debug_vis=True`), [`CompatManagerMDP2Env`](envs/compat.py) keeps MDP2 physics, action dispatch and reward/termination evaluation. Managers handle commands, events, observation history and resets.

- `is_mdp2_cfg(cfg)` identifies a task written directly in MDP2. A converted Go2 manager task still returns `False`.
- `env.native_execution` identifies the Native path for a manager task. A host callback can split a native step into multiple graphs.
- After warmup, `env._step_graph is not None` indicates a single full-step graph.

## Follow one control step

Isaac Lab's `MDP2Env._step_work()` assembles this default native schedule during construction.

```text
_begin_step → PHYSICS → EVALUATE → RESET → RENDER (if needed) → OBSERVE → _end_step
```

- **PHYSICS** applies actions and advances Newton. [`_simulate()`](envs/base.py) refreshes the control-rate height scan before rewards read it.
- **EVALUATE** computes quantities, terminations, rewards and optional final observations for the outgoing episode.
- **RESET** applies events to finished worlds. On Go2 Rough, the terrain curriculum selects the next origin before the robot respawns. [`_commit()`](envs/native.py) refreshes invalidated scans at the new pose.
- **OBSERVE** writes the next policy inputs and history. Compat runs its manager updates in [`step()`](envs/compat.py) after MDP2 evaluation and reset.

## Add a Warp term

Check [upstream mappings](conversion.py) and the [built-in tasks](#built-in-tasks) first. The config continues to reference the manager function.

`mdp/observations.py`

```python
def first_joint_speed(env):
    return env.scene["robot"].data.joint_vel.torch[:, 0]
```

`mdp2/observations.py` pairs the two implementations. Put `@warp_for` above `@wp.func`.

```python
import warp as wp
from locolab.utils.mdp2.registry import warp_for

from ..mdp import observations


@warp_for(observations.first_joint_speed)
@wp.func
def first_joint_speed(world: int, joint_vel: wp.array2d(dtype=float)):
    return joint_vel[world, 0]
```

Arguments bind once by name. Pass `bind(env, params)` to `@warp_for` for extra parameters, or `bind_cfg(env, cfg)` for access to a class term's resolved instance in `cfg.func`. The converter then checks configured `params` before resolving fields.

| Warp argument | Source |
| --- | --- |
| First index, second index for vector observations | World, then observation column |
| `joint_pos`, `joint_vel`, other scene fields | Selected sensor or robot |
| `joint_ids`, `body_ids`, `sensor_ids` | Selections in `asset_cfg` or `sensor_cfg` |
| `command`, `standing` | Command selected by `command_name` |
| `actions`, `previous` | Current action and previous control step's action |
| `env_origins`, `gravity_w` | Scene |

If startup reports `cannot bind Warp argument 'joint_velocity'`, check the named term's signature. The scene field in this example is `joint_vel`.

## Find the code to change

| Goal | Start here |
| --- | --- |
| Map a manager function to Warp | [`conversion.py`](conversion.py) maps upstream terms and binds inputs. [`registry.py`](registry.py) defines `@warp_for`. |
| Change joint control or observation compilation | [`mdp/actions.py`](mdp/actions.py) and [`mdp/observations.py`](mdp/observations.py). |
| Change velocity or motion commands | [Velocity commands](../../tasks/manager_based/locomotion/velocity/mdp2/commands.py) and [Tracking commands](../../tasks/manager_based/locomotion/tracking/mdp2/commands.py). |
| Add a reward or termination | Use `rewards.py` or `terminations.py` in the [task's package](#built-in-tasks). [`tracking/mdp2/motion.py`](../../tasks/manager_based/locomotion/tracking/mdp2/motion.py) binds shared reference motion data. |
| Change terrain curricula | [Velocity curricula](../../tasks/manager_based/locomotion/velocity/mdp2/curriculums.py) and [PATR](../../tasks/manager_based/locomotion/velocity/mdp2/patr.py). |
| Change manager event and curriculum conversion | [`mdp/events.py`](mdp/events.py), [`mdp/randomization.py`](mdp/randomization.py) and [`mdp/curriculums.py`](mdp/curriculums.py). |
| Change terrain scans or volume point queries | [`sensors/height_scanner.py`](sensors/height_scanner.py) and [`sensors/volume_points.py`](sensors/volume_points.py). |
| Tune Newton solvers or terrain collisions | [Physics presets](../physics/presets.py) select the solver. [`prepare_manager_physics()`](backend.py) enables [MJWarp](../physics/mjwarp.py) or [Steel](../physics/steel.py) optimizations for selected tasks. See [mesh queries](../physics/mesh_queries.py) for terrain collisions and [Nabla](../physics/nabla.py) for flat-ground simulation. |
| Set a control rate per simulation | [`envs/split_cfg.py`](envs/split_cfg.py) sets each group's decimation in Isaac Lab's `MDP2SplitEnv`. |
| Evaluate a native MDP2 task | [`envs/evaluation.py`](envs/evaluation.py) passes termination flags and each group's step duration to Isaac Lab's first-episode scorer. |
| Connect a shared policy to multiple groups | [`z_rl/vec_env.py`](z_rl/vec_env.py) adapts observations and actions. [`z_rl/split_runner.py`](z_rl/split_runner.py) schedules groups and collects PPO rollouts. |
