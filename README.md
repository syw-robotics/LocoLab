<h2 align="center"> LocoLab</h2>

<div align="center">

<!-- [[Video]](https://www.youtube.com/watch?v=tu7LSNYWDTs&ab_channel=LeCARLabatCMU) -->



[![Isaac Lab](https://img.shields.io/badge/IsaacLab-3.1-6F8575?logo=nvidia&logoColor=white?style=flat-square)](https://isaac-sim.github.io/IsaacLab)
[![Z RL](https://img.shields.io/badge/Z_RL-Flexible_RL_Lib-9B866B?logo=python&logoColor=white?style=flat-square)](https://github.com/syw-robotics/z_rl)

<!-- [![Linux platform](https://img.shields.io/badge/platform-linux--64-9B866B.svg)](https://releases.ubuntu.com/22.04/)
[![Windows platform](https://img.shields.io/badge/platform-windows--64-9B866B.svg)](https://www.microsoft.com/en-us/) -->
<!-- [![License](https://img.shields.io/badge/license-BSD--3--Clause-7D828A.svg)](LICENSE) -->


</div>

## 🎯 Overview
To develop high-performance locomotion algorithms, a well-configured and stable RL environment is essential.

Existing locomotion env projects are fragmented, lacking expandability, and oftenly do not guarantee robust sim2real transfer.

We introduce **LocoLab**, a RL locomotion **env benchmark** with sim2real robustness guarantees. It enables researchers to focus on algorithm iterations instead of tedious environment setup.


**Key Features:**

- `Flexibility`: ManagerBased Rl env, easy to read, modify, and adapt to new tasks
- `Faster Rollout speed`: Collisions of robot models are properly simplified.
- `Experiment Friendly`: Functions like adding terrain levels logging per terrain types help to experiment and debug.

**Tested and deployable tasks are:**
- Velocity-Flat-G1
- Velocity-Flat-Go2
- Velocity-Rough-Go2


## 📦 Installation

LocoLab development targets **Isaac Lab 3.1.0** on `main` at commit [`bf65dbd84fd`](https://github.com/isaac-sim/IsaacLab/commit/bf65dbd84fd2878202c9e8ae15aaf533f3662f91) (2026-12-28).

Check the [NVIDIA GPU and driver requirements](https://isaac-sim.github.io/IsaacLab/main/source/isaaclab/installation.html#installation-system-requirements). Clone [Isaac Lab](https://github.com/isaac-sim/IsaacLab), [Z-RL](https://github.com/syw-robotics/z_rl), and LocoLab into separate directories. Check out the commit above in Isaac Lab to match the development environment.

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then create and activate a Python 3.12 environment or activate an existing one.

```bash
# create a uv env, put .venv in anywhere you like
uv venv --python 3.12 <path-to-place-the-uv-env>
source .venv/bin/activate

# cd to the path you clone LocoLab
cd <path-to-locolab>
bash install.sh <path-to-isaaclab> <path-to-z_rl>

# Fetch the robot assets required by the task.
python -m locolab.assets.robots fetch g1  # other robots: go2, go2w, b2, as2

# Verify backend imports and task registration.
python -c "import ovphysx.types, z_rl, locolab; print('Imports OK')"
python scripts/tools/list_envs.py
```

Both install modes apply the [Steel patch](patches/newton-7fe30483-steel.patch) to a private copy of Newton `7fe30483` in `$VIRTUAL_ENV/share/locolab/steel`. LocoLab's train and play scripts load it automatically. In custom scripts, import `locolab` before `newton` or Isaac Lab. To refresh just this copy, run `python scripts/tools/patch_newton.py` in the activated environment.

<details>
<summary>📄 Extra dependencies</summary>

The installer uses Isaac Lab's lockfile and installs Z-RL, LocoLab, including [assetx](https://github.com/btx0424/assetx). `--inexact` retains unrelated packages.


| Module | Default install | Add-on |
|--------|-----------------|--------|
| Newton MJWarp and Steel physics + Newton GL viewer | Included by Isaac Lab | |
| OVPhysX physics + Viser viewer | Included via `ovphysx` / `viser` extras | |
| OVRTX runtime / Newton RTX viewer | | `--extra ovrtx` |
| Video recording | | `--extra video` |


Add both optional modules with `--all` (also works on a fresh environment), or install just one extra:

```bash
bash install.sh <path-to-isaaclab> <path-to-z_rl> --all

# Alternatively, add only OVRTX; replace ovrtx with video or rerun as needed.
uv sync --project <path-to-isaaclab> --active --inexact --locked --extra ovrtx
```

</details>



## 🚀 Usage


### Train & Play

<!-- **Startup banner:** In an interactive terminal, train/play show a **Loco Lab · train/play** summary while the sim starts. Until `screen.close()`, stdout from env creation is buffered and then summarized; use **`--info`** to see all of it. -->

<!-- - **Helpful scripts:** -->
<!--  -->
<!--     - Listing registered tasks (includes installed external projects): -->
<!--  -->
<!--         ```bash -->
<!--         python scripts/tools/list_envs.py -->
<!--         ``` -->
<!--  -->
<!--     - Running a task with a random agent for testing: -->
<!--  -->
<!--         ```bash -->
<!--         python scripts/tools/random_agent.py --task=<TASK_NAME> -->
<!--         ``` -->


- **Training:**

    Keep the environment activated and run LocoLab with `python`.

    ```bash
    python scripts/z_rl/train.py --task=<TASK_NAME> --num_envs 4096 --max_iterations 100 --physics ovphysx
    ```

    Same flags work with `scripts/rsl_rl/train.py`. Omit `--viz` for a headless run. Add `--info` or `--verbose` to see more terminal loggings, this is recommanded when developing.

    See [Accelerate training](docs/accelerate_training.md) for the Steel and MDP2 setup, Z-RL PPO optimizations, and single-GPU benchmarks.

- **Playing:**

    ```bash
    python scripts/z_rl/play.py --task=<TASK_NAME>  --num_envs 32 --physics newton_mjwarp --viz newton_gl --real-time
    ```
    
    - Use `--viser` for a LocoLab mjviser panel. This is light weight and easy to use.

    - Use [`--studio`](source/locolab/locolab/utils/viewer/README.md#locolab-studio) for LocoLab browser playback, which has prettier visual effect.

    - Isaac Lab viewers remain available through `--viz`.

    

    **Z-RL train** (see `scripts/z_rl/cli_args.py`): `--resume`, `--load_run`, `--checkpoint`, `--experiment_name`, `--run_name`, `--max_iterations`, `--logger`, `--distributed`, `--teacher_checkpoint` (distillation).

    Z-RL and RSL-RL run directories use `<timestamp>_<resolved-physics>`, with the motion filename stem appended for single-clip tracking. `--run_name` is appended last, after the motion filename: for example, `<timestamp>_newton_mjwarp_walk_trial1`. The `physx` alias is recorded as `ovphysx`.

- **Preset terrains:**

    LocoLab provides additional preset terrain types beyond IsaacLab's defaults, including custom height-field and mesh terrains. See the [terrain README](source/locolab/locolab/utils/terrains/locolab_terrains/README.md).

<!-- ### NablaEngine for flat locomotion tasks -->
<!--  -->
<!-- Select `--physics newton_nabla` for Z-RL PPO training and playback. The [solver](source/locolab/locolab/utils/nabla.py) runs collision and forward dynamics in NablaEngine. Newton supplies the scene, controls, forward kinematics and contact sensors. MJWarp remains the default. -->
<!--  -->
<!-- | Tasks | `--mdp_backend torch` | `--mdp_backend mdp2` | -->
<!-- | --- | --- | --- | -->
<!-- | `Tracking-Flat-G1`, `Velocity-Flat-Go2`, `Velocity-Flat-AS2`, `Velocity-Flat-B2` | Torch managers | Native MDP2 | -->
<!-- | `Velocity-Flat-G1` | Torch managers | LocoLab `mdp2_compat` preserves manager terms | -->
<!--  -->
<!-- **Terrain changes with this preset.** The Z-RL entry points use a plane for all five tasks, including Go2, AS2 and B2 whose default Flat scenes have random bumps. Selecting `newton_nabla` for Rough tasks or Go2W raises a configuration error. Use `newton_mjwarp` for these tasks. -->
<!--  -->
<!-- Use the same NablaEngine checkout for compilation and training (tested with 1.0.5). From the activated Isaac Lab environment, fetch the required robot assets as above, then [export](scripts/tools/nabla/export_quadruped.py) the quadrupeds you want. G1 uses the NablaEngine fixture and skips export. [Build](scripts/tools/nabla/build.py) once per robot and GPU architecture with `nvcc` on PATH or set `NVCC`. Run this step in isolation to keep Isaac Lab's MuJoCo installation intact. -->
<!--  -->
<!-- ```bash -->
<!-- export PYTHONPATH="$HOME/.gitrepos/NablaEngine/src${PYTHONPATH:+:$PYTHONPATH}" -->
<!-- arch=$(python -c 'import torch; print("sm_%d%d" % torch.cuda.get_device_capability())') -->
<!-- python scripts/tools/nabla/export_quadruped.py Go2 AS2 B2 -->
<!-- uv run --isolated --no-project --python 3.12 --with mujoco==3.17.0 --with "numpy>=2.2" \ -->
<!--     scripts/tools/nabla/build.py --arch "$arch" G1 Go2 AS2 B2 -->
<!--  -->
<!-- python scripts/z_rl/train.py --task Velocity-Flat-Go2 --physics newton_nabla --mdp_backend mdp2 -->
<!-- python scripts/z_rl/train.py --task Tracking-Flat-G1 --physics newton_nabla --mdp_backend torch -->
<!-- ``` -->
<!--  -->
<!-- Keep the same `PYTHONPATH` and Nabla cache (`DK_CACHE_DIR`, default `~/.cache/nablaengine`) when training. Repeat setup after changing the engine, assets, drives or build scripts. Nabla loads one compiled model per process. -->
<!--  -->
<!-- The models use a 5 ms step and a pyramidal friction cone. The adapter uses one mean foot friction coefficient per world, mass-scaled principal inertia, COM offsets and a base or torso wrench. Quadrupeds also pass per-world drive gains, armature and joint friction. On Go2, B2 and AS2 the compiled calf includes the welded foot mass, with a fixed composite COM and separate foot contact readings. Per-shape restitution and gradients through the environment are outside this preset's scope. -->
<!--  -->
<!-- ### Z-RL PPO acceleration -->
<!--  -->
<!-- These are the defaults for the built-in tasks on a single CUDA GPU. -->
<!--  -->
<!-- | Model and algorithm | BF16 | CUDA Graph | PPO Loss Fusion | -->
<!-- |---|---|---|---| -->
<!-- | MLP with PPO | On | On | On | -->
<!-- | Go2 MoE with PPO | On | On | On | -->
<!-- | Go2 LSTM with PPO | On | Off | Off | -->
<!-- | Go2 MLPEncoder with EncoderEstimationPPO | On | Off | Off | -->
<!--  -->
<!-- Try `python scripts/z_rl/train.py --task Velocity-Flat-Go2-ZRL-MoE --num_envs 4096 --physics newton_steel --mdp_backend mdp2`. -->
<!-- To keep BF16 and CUDA Graph but skip compilation, append `agent.algorithm.use_fused_ppo_loss=False`. -->
<!-- Fusion adds startup time and can change floating-point rounding. See [support conditions and benchmarks](INFRA_PERFORMANCE.md#z-rl-ppo-加速支持). -->

### External projects

Installed external projects can use the shared entry points from their own directory:

```bash
python -m locolab.entrypoints.z_rl.train --task <TASK_NAME>
python -m locolab.entrypoints.z_rl.play --task <TASK_NAME> --viser
python -m locolab.entrypoints.z_rl.play --task <TASK_NAME> --studio
python -m locolab.entrypoints.rsl_rl.train --task <TASK_NAME>
python -m locolab.entrypoints.rsl_rl.play --task <PLAY_TASK_NAME> --viser
```

The existing `scripts/{z_rl,rsl_rl}/{train,play}.py` commands call these same implementations.
External projects register tasks through the `locolab.tasks` package entry point; they do not need
copies or symlinks of the training, playback, or CLI helper scripts. Logs remain under the current
directory's `logs/`, and training records Git state for both LocoLab and the current project directory.

For custom arguments, configuration callbacks, and runner classes, see [the external project guide](./scripts/README.md).

### TrackNest logging (Z-RL)

[TrackNest](https://github.com/LearningFromEmbodiedExperienceLab/TrackNest) wraps Trackio with saved
connection settings and upload status. Use a Z-RL version that supports `TrackioLogWriter(use_tracknest=True)`.
Install its client into the training Python environment and log in once:

```bash
python -m pip install /path/to/TrackNest/client
python -m tracknest login --server-url 'http://localhost:9000/u/<username>/'
```

Replace the URL with your personal or team upload URL and start the corresponding instance in TrackNest.
Remove `TRACKIO_SPACE_ID` if set, then train with:

```bash
python scripts/z_rl/train.py --task=<TASK_NAME> --logger tracknest --log_project_name my-project
```

This selects `TrackioLogWriter` with `use_tracknest=True`, retaining local TensorBoard logs.
Without `--log_project_name`, the project defaults to the agent's `trackio_project` (usually `isaaclab`).
Agent configs may also set:

```python
logger = {"class_name": "TrackioLogWriter", "project_name": "my-project", "use_tracknest": True}
```

Use the saved login to fetch checkpoints for playback or training resume:

```bash
python scripts/z_rl/play.py --task YOUR_TASK_ID --checkpoint 'tracknest://my-project/RUN_ID'
python scripts/z_rl/train.py --task YOUR_TASK_ID --resume --checkpoint 'tracknest://my-project/RUN_ID#model_1000.pt'
```

Use `python -m tracknest runs my-project` to find a run ID. A unique run name also works.
The short reference uses the space saved by `tracknest login`; a TrackNest run-detail URL such as
`http://localhost:9000/u/alice/?project=my-project&selected_run_id=RUN_ID` also works, including `/p/<team-id>/` URLs
on the logged-in server. The corresponding instance must be running (`python -m tracknest start`).
The highest numbered `model_<iteration>.pt` is selected unless `#model_<iteration>.pt` pins a file.
Downloads use the saved Token, bypass environment proxies, verify the SHA-256 and size, and cache locally.

<details>
<summary>📄 More details</summary>

- Script layout:

Run scripts from the repository root with the activated Python environment.

| Path | Purpose |
|------|---------|
| `install.sh` | Install the local Isaac Lab, Z-RL and LocoLab stack. |
| `source/locolab/locolab/entrypoints/` | Training and playback entry points in `z_rl/` and `rsl_rl/`. Shared CLI and playback helpers live in `common/`. |
| `scripts/z_rl/` | Thin entry points for Z-RL. |
| `scripts/rsl_rl/` | Thin entry points for RSL-RL. |
<!-- | `scripts/evaluation/` | Velocity and tracking checkpoint evaluation with Z-RL. | -->
<!-- | `scripts/validation/` | AMP/tracking correctness checks and MDP performance benchmarks. | -->
| `scripts/tools/` | List environments, run random actions and sync logs. |


- Common CLI options (train & play)

Run `python scripts/z_rl/train.py --help` (or `play.py`) for every flag. The table below covers the options people use most often.

| Option | Purpose |
|--------|---------|
| `--task` | Registered Gym task id (required). |
| `--num_envs` | Number of parallel environments. |
| `--device` | Simulation device, e.g. `cuda:0` or `cpu` (default `cuda:0` on Linux). |
| `--physics` | Locomotion presets include `newton_mjwarp` (default), `newton_steel`, `ovphysx` (alias `physx`) and [`newton_nabla` for flat locomotion](#nablaengine-for-flat-locomotion-tasks). See [`physics.py`](source/locolab/locolab/utils/physics.py). |
| `--mdp_backend torch` / `--mdp_backend mdp2` | Torch managers by default. MDP2 requires Newton and selects native execution or manager compatibility at startup. |
| `--agent NAME` | Full registry key or a registered short name. For example, Z-RL expands `custom` to `z_rl_custom_cfg_entry_point`. |
| `--run_timestamp` | Training run folder timestamp. Pass the same value to all distributed ranks. |
| `--train_env_cfg` | Use the current training configuration for playback. Skip the registered `-Play` variant and play-mode overrides. |
| `--evaluate` | Score each environment's first episode, print mean return, mean duration and termination percentages, then exit before policy export or interactive playback. |
| `--real-time` | Pace playback to simulation time. The original `--realtime` spelling still works. |
| `--viz NAME` / `--visualizer NAME` | Isaac Lab visualizer preset(s). See [**`--viz` presets**](#viz--visualizer-presets) below. Comma-separated names run multiple viewers (e.g. `--viz newton_gl,rerun`). Omit `--viz` for the task default (LocoLab velocity tasks: headless). |
| `--info` | Show startup logs in the terminal at INFO level. |
| `--verbose` | Show startup logs in the terminal at DEBUG level. |
| `--video [SOURCE]` | Use Isaac Lab recording (`--extra video`). Defaults to the first capture-capable viewer or headless Newton GL. Use `--video sensor:NAME` for a scene camera. Environment recorders take precedence. |
| `--video_length` | Steps per clip. Use `--video_interval` to override the recording interval. Play stops once every recorder finishes its first clip. |


Use the same task and agent for both runtimes. Omit `--mdp_backend` for Torch or add `--mdp_backend mdp2` for MDP2.

- Registered native and split tasks use their MDP2 entry point directly. External tasks with a custom step or reset register `mdp2_env_entry_point`.
- For manager tasks, both paths use Isaac Lab's `MDP2RLEnv`. In `native` mode LocoLab converts the manager config into an `mdp2.TaskCfg` and Isaac Lab MDP2 runs the full control step.
- When a feature needs manager callbacks, LocoLab reports the setting that triggered `mdp2_compat`, such as `env.commands.base_velocity.debug_vis=True`. MDP2 still runs physics, rewards and terminations. Configuration errors and simulation failures propagate.
- Startup prints the selected path by default. Add `--info` for the remaining Torch terms. See the [MDP2 code guide](source/locolab/locolab/utils/mdp2/README.md) for the upstream classes and LocoLab adapters.

```bash
python scripts/z_rl/train.py --task Velocity-Flat-Go2 --mdp_backend mdp2
python scripts/z_rl/play.py --task Velocity-Flat-Go2 --mdp_backend mdp2 --train_env_cfg --evaluate --num_envs 64
```

<!-- Z-RL and RSL-RL use the registered `-Play` variant when available and apply Isaac Lab's play-mode overrides by default. -->
<!-- Use `--train_env_cfg` to start from the training task registered in this checkout. Repeat any custom Hydra overrides from -->
<!-- training. Both modes accept `--evaluate`. For G1 tracking, use `--train_env_cfg` or set a finite `env.episode_length_s` -->
<!-- because the default playback episode lasts almost indefinitely. -->

<!-- Use `python scripts/tools/random_agent.py --task Velocity-Flat-Go2 --mdp_backend mdp2` to inspect the latest joint position columns and action order without a checkpoint. -->

<!-- Run `python -m pytest -q source/locolab/tests/test_mdp2_env.py` on CUDA to check manager parity and compare captured and eager MDP2 steps. Set `LOCOLAB_TEST_MOTION` to a G1 motion NPZ to include tracking. -->

<!-- ### Build a native MDP2 step from the Go2 manager config -->
<!--  -->
<!-- The default headless `Velocity-Flat-Go2` and `Velocity-Rough-Go2` training configs support native execution. -->
<!-- LocoLab resolves the configured terms and joint order once, then builds an Isaac Lab `mdp2.TaskCfg`. -->
<!-- MDP2 handles physics, delayed actions, velocity commands, rewards, events, masked resets and observation histories. -->
<!-- The actor receives 225 values. The critic receives 76 on Flat and 263 on Rough, including 187 height samples. -->
<!-- Existing symmetry and deployment metadata remain available. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/z_rl/train.py --task Velocity-Flat-Go2 --mdp_backend mdp2 --info -->
<!-- python scripts/z_rl/train.py --task Velocity-Rough-Go2 --mdp_backend mdp2 --info -->
<!-- python scripts/z_rl/play.py --task Velocity-Rough-Go2 --mdp_backend mdp2 --video -->
<!-- ``` -->
<!--  -->
<!-- Rough translates LocoLab's `terrain_levels` into an MDP2 reset event. It uses the outgoing command and distance -->
<!-- to select the new terrain origin before spawning the robot. Keep `UniformVelocityCommandCfg` for the default -->
<!-- distribution or use `UniformVelocityCommandByTerrainCfg` with the existing `terrain_groups` overrides. -->
<!-- Z-RL checkpoints save the native curriculum. Resume with the same environment count to restore per-world levels. -->
<!-- With a different count, Isaac Lab restores the control step and restarts per-world progress. -->
<!--  -->
<!-- For a scheduled reward, use Isaac Lab's `modify_reward_weight` in the manager curriculum. Native MDP2 applies -->
<!-- the new weight to each world at its first reset after `num_steps`. The manager version changes it globally. -->
<!-- For rewards without a schedule, call the upstream API on the unwrapped native environment. For example, -->
<!-- `env.tune("rewards.track_lin_vel_xy_exp.weight", 2.0, worlds=[0, 1])` applies at each selected world's next -->
<!-- reset. Add `at="step"` for the next control step. Runtime tuning is separate from checkpointed curriculum state. -->
<!--  -->
<!-- Native random streams and command timers follow MDP2, so identical seeds can produce different trajectories across runtimes. -->
<!--  -->
<!-- Use the same task and environment count to measure the effect. The benchmark reports `native_task` and -->
<!-- `full_step_graph` separately. A single captured segment can cover only part of a step. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/validation/benchmark_mdp.py --task Velocity-Flat-Go2 --mdp_backend mdp2 \ -->
<!--     --num_envs 256 -->
<!-- ``` -->
<!--  -->
<!-- ### PATR terrain reassignment -->
<!--  -->
<!-- Set `env.patr=True` to let worlds that mastered their home terrain practice on terrain types with lower -->
<!-- success rates. Each world keeps its home level while visiting another terrain. Scores use completed -->
<!-- traversals and give equal weight to sampled tiles within each level. The default curriculum stays unchanged. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/z_rl/train.py --task Velocity-Rough-Go2 --mdp_backend mdp2 env.patr=True -->
<!-- python scripts/z_rl/train.py --task Velocity-Mixed-Go2-WalkTurnStand --mdp_backend mdp2 env.patr=True \ -->
<!--     --num_envs 4096 'env.task.worlds={"walk":2048,"turn":1024,"stand":1024}' \ -->
<!--     'env.group_decimation={"turn":8,"stand":16}' -->
<!-- ``` -->
<!--  -->
<!-- Rough also accepts the existing `terrain_levels_patr` curriculum term directly. Its parameters control the -->
<!-- success threshold, reassignment probability, promotion and demotion distances, decay and minimum sample count. -->
<!-- With `UniformVelocityCommandByTerrainCfg`, command sampling and heading limits follow the assigned terrain. -->
<!-- In Mixed, only `walk` uses PATR. Turning and standing have no planar travel target. Check -->
<!-- `walk/Curriculum/terrain_levels/reallocated_fraction` and the per-type `success_rate` and `home` metrics. -->
<!--  -->
<!-- For Z-RL resume, keep the same terrain grid, sub-terrain order and group counts to restore assignments and -->
<!-- tile statistics. Use the same training flags with `--resume`. For playback, omit the curriculum overrides. -->
<!--  -->
<!-- ### Native G1 motion tracking -->
<!--  -->
<!-- Use the same `Tracking-Flat-G1` configuration for Torch, Warp with managers, or native MDP2. -->
<!-- The training config supports automatic native conversion. The default layout has -->
<!-- 151 actor inputs, 289 critic inputs and 29 actions. Pass a converted NPZ file or a directory of clips. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/z_rl/train.py --task Tracking-Flat-G1 --mdp_backend mdp2 \ -->
<!--     --motion_file /path/to/motions -->
<!-- ``` -->
<!--  -->
<!-- Set `env.commands.motion.sampling_mode` to `adaptive` (default), `uniform` or `start`. -->
<!-- Adaptive sampling counts failures on the outgoing frame and excludes timeouts. Start mode cycles -->
<!-- through clip starts. To provide a sparse reference window, add -->
<!-- `'env.commands.motion.command_frame_offsets=[-2,0,3]'`. Each offset stays within the current clip. -->
<!-- Set `env.observations.policy.history_length=3` separately to stack three policy observations. -->
<!-- Both changes affect the observation layout. Keep the same settings when loading the policy. -->
<!--  -->
<!-- A clip change moves the robot to a new reference state and preserves the episode and its observation -->
<!-- history. An episode reset clears the action history and primes the observation history from the new state. -->
<!-- Use the manager path for playback with a reference ghost or per-step Python command metrics. -->
<!-- [>  <] -->
<!-- ### Custom MDP2 terms -->
<!--  -->
<!-- Keep the Torch function in the task config. Register the Warp implementation once in the same module. -->
<!-- Rewards and terminations take a world index. A vector observation also takes a column index. -->
<!-- LocoLab infers its width before history stacking and binds scene fields and term parameters at startup. -->
<!--  -->
<!-- ```python -->
<!-- import warp as wp -->
<!-- from locolab.utils.mdp2.conversion import warp_for -->
<!--  -->
<!-- def speed_pair(env, gain): -->
<!--     return env.scene["robot"].data.joint_vel.torch[:, :2] * gain -->
<!--  -->
<!-- @warp_for(speed_pair) -->
<!-- @wp.func -->
<!-- def speed_pair_warp(world: int, col: int, joint_vel: wp.array2d(dtype=float), gain: float): -->
<!--     return joint_vel[world, col] * gain -->
<!-- ``` -->
<!--  -->
<!-- Use `ObservationTermCfg(func=speed_pair, params={"gain": 1.5})` for either runtime. -->
<!-- An unregistered observation runs through the manager. A plugin command may declare its Warp class through -->
<!-- `mdp2_class`. That class provides `reseed(seed)` and can expose a stable `mdp2_command_buffer` for observations. -->
<!--  -->
<!-- ### Go2 walk and stand with a shared policy -->
<!--  -->
<!-- `Velocity-Flat-Go2-WalkStand` uses Isaac Lab's native `mdp2.split` task with the LocoLab Go2 asset. -->
<!-- It requires Newton and `--mdp_backend mdp2`. The actor and critic both use the upstream 48-value policy input. -->
<!-- Use its own checkpoints. The standard `Velocity-Flat-Go2` actor has a different observation layout. -->
<!--  -->
<!-- ```bash -->
<!-- # The default split is even. Explicit counts must sum to --num_envs. -->
<!-- python scripts/z_rl/train.py --task Velocity-Flat-Go2-WalkStand --mdp_backend mdp2 \ -->
<!--     --num_envs 4096 'env.task.worlds={"walk":3072,"stand":1024}' -->
<!-- python scripts/z_rl/play.py --task Velocity-Flat-Go2-WalkStand --mdp_backend mdp2 --num_envs 16 --video -->
<!-- ``` -->
<!--  -->
<!-- Training uses one headless Newton simulation per group through `MDP2SplitEnv`. -->
<!-- By default Z-RL collects one transition per world at each PPO step and logs each group's metrics separately. -->
<!-- When calling Isaac Lab directly, pass a full action batch to `env.step(actions, groups=["walk"])`. -->
<!-- Use `env.rows` and `extras["stepped"]` to select fresh results. The next step overwrites these views. -->
<!--  -->
<!-- ### Mixed skills and control rates -->
<!--  -->
<!-- `Velocity-Mixed-Go2-WalkTurnStand` adds turning in place. Each skill trains on both level and uneven tiles. -->
<!-- The three groups share the same 48 inputs and 12 actions. Both Go2 split tasks support independent rates. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/z_rl/train.py --task Velocity-Mixed-Go2-WalkTurnStand --mdp_backend mdp2 \ -->
<!--     --num_envs 4096 'env.task.worlds={"walk":2048,"turn":1024,"stand":1024}' \ -->
<!--     'env.group_decimation={"turn":8,"stand":16}' -->
<!-- ``` -->
<!--  -->
<!-- The physics step is 5 ms. Unspecified groups keep `env.decimation` (4 by default). -->
<!-- Z-RL derives the sampling periods from the relative decimations to keep rollout durations equal. -->
<!--  -->
<!-- | Group | Control rate | Actions per world per rollout | Simulated time | PPO samples | -->
<!-- |---|---:|---:|---:|---:| -->
<!-- | walk | 50 Hz | 24 | 0.48 s | 49,152 | -->
<!-- | turn | 25 Hz | 12 | 0.48 s | 12,288 | -->
<!-- | stand | 12.5 Hz | 6 | 0.48 s | 6,144 | -->
<!--  -->
<!-- Override sampling independently with e.g. `'agent.group_periods={"stand":2}'`. This advances stand every -->
<!-- second tick and all other groups every tick, leaving their physical control rates unchanged. -->
<!-- Periods must divide `agent.num_steps_per_env` and the total samples must divide evenly across PPO minibatches. -->
<!-- Independent sampling uses feedforward Z-RL PPO. Each group bootstraps its own trajectory and uses the same -->
<!-- per-transition gamma and lambda. Only groups that stepped contribute to PPO, normalization and episode counts. -->
<!--  -->
<!-- Default playback runs all groups in one `MDP2RLEnv` at a single rate. Omit the training-only `env.group_decimation`. -->
<!-- Use `env.decimation=8`, for example, to inspect the policy at 25 Hz. ONNX export produces the actor only. -->
<!-- For headless evaluation at the training rates, pass `--train_env_cfg --evaluate` with the same `env.group_decimation`. -->
<!-- Each group contributes its own simulated duration. -->
<!--  -->
<!-- ```bash -->
<!-- python scripts/z_rl/play.py --task Velocity-Mixed-Go2-WalkTurnStand --mdp_backend mdp2 --num_envs 12 --video -->
<!-- ``` -->
<!--  -->
<!-- ### Rollout benchmark -->
<!--  -->
<!-- Run on an idle GPU. Compare the same task, seed and environment count with observation noise enabled. -->
<!-- The script reports median control-step latency, world steps per second and peak Torch allocations. -->
<!-- Newton and Warp also allocate memory outside Torch. `--no_capture` disables only MDP2 graph capture. -->
<!-- Add `--profile trace.json` to an MDP2 run for separate CUDA event measurements and a Chrome trace. -->
<!-- The reported stream intervals include nested stages and CPU dispatch gaps. Compare uninstrumented throughput -->
<!-- on the same task with capture enabled and disabled. -->
<!--  -->
<!-- ```bash -->
<!-- for n in 4096 8192 16384; do -->
<!--     args=(--task Velocity-Flat-Go2 --num_envs "$n" --seed 42 --physics newton_mjwarp) -->
<!--     python scripts/validation/benchmark_mdp.py "${args[@]}" --mdp_backend torch -->
<!--     python scripts/validation/benchmark_mdp.py "${args[@]}" --mdp_backend mdp2 --no_capture -->
<!--     python scripts/validation/benchmark_mdp.py "${args[@]}" --mdp_backend mdp2 -->
<!-- done -->
<!-- ``` -->

### Play checkpoints trained on a server

Pass the experiment's browser URL directly to `--checkpoint`; no manual checkpoint copy or
`--logger` selection is required. 

```bash
# Copy the run URL from W&B or Comet. Automatically downloads the highest model_<iteration>.pt.

python scripts/z_rl/play.py --task <task> --checkpoint "https://wandb.ai/<team>/<project>/runs/<run-id>"
python scripts/z_rl/play.py --task <task> --checkpoint "https://www.comet.com/<workspace>/<project>/<experiment-key>"

# Pin a particular checkpoint by appending a fragment (quote the URL).
python scripts/z_rl/play.py --task <task> --checkpoint "comet://<workspace>/<project>/<experiment-key>#model_1000.pt"
python scripts/z_rl/play.py --task <task> --checkpoint "neptune://<workspace>/<project>/<run-id>"
```

Supported short references: `wandb://team/project/run-id`, `comet://workspace/project/experiment-key`,
`neptune://workspace/project/run-id`, and `tracknest://project/run-id`. TrackNest uses the login configured above.
Neptune browser links of the form
`https://app.neptune.ai/workspace/project/e/RUN-123` also work. Omit the fragment or use `#latest`
for the latest uploaded checkpoint; `#model_1000.pt` selects an exact iteration.

Install and authenticate only the SDK you use, on the local machine:

| Service | Install | Authentication |
| --- | --- | --- |
| W&B | `pip install wandb` | `wandb login` or `WANDB_API_KEY` |
| Comet | `pip install comet-ml` | `COMET_API_KEY` or existing Comet SDK configuration |
| Neptune (legacy writer) | `pip install 'neptune<2'` | `NEPTUNE_API_TOKEN` |
| TrackNest | Install the TrackNest client wheel or `/path/to/TrackNest/client` | `python -m tracknest login --server-url <personal-or-team-URL>` |



</details>


<!-- **Play-only** -->
<!--  -->
<!-- | Option | Purpose | -->
<!-- |--------|---------| -->
<!-- | `--viser` | Browser-based Viser viewer for headless play ([details](source/locolab/locolab/utils/viewer/README.md)). Independent of `--viz`. | -->
<!-- | `--viser-port`, `--viser-host` | Viser bind port and address (defaults `8080`, `0.0.0.0`). | -->
<!-- | `--realtime` | Sleep so wall time matches sim step time (ignored while Viser pacing is active). | -->
<!-- | `--checkpoint`, `--load_run` | Which run/checkpoint to load (see Z-RL/RSL-RL groups in `--help`). | -->
<!-- | `--use_pretrained_checkpoint` | Load published Nucleus checkpoint when available. | -->
<!--  -->


<!-- Comet logging (optional): install `pip install comet-ml`, set `COMET_API_KEY` (and optionally `COMET_WORKSPACE`), then train with `--logger comet --log_project_name <project>`. Local TensorBoard logs are retained. Agent configs also accept `logger = {"class_name": "CometLogWriter", "project_name": "<project>"}`. -->
<!--  -->
<!-- Trackio logging (optional): install `pip install trackio` (or the Z-RL extra `pip install -e '/path/to/z_rl[trackio]'`), then train with `--logger trackio --log_project_name <project>`. Agent configs also accept `logger = {"class_name": "TrackioLogWriter", "project_name": "<project>"}`. Metrics, configs, checkpoints, code diffs, and videos are logged alongside local TensorBoard logs. Automatic GPU/CPU monitoring is disabled. Trackio stores runs locally by default; view them with `trackio show --project <project>`. For remote logging, set `TRACKIO_SPACE_ID=owner/space` and authenticate with Hugging Face, or set `TRACKIO_SERVER_URL` for a self-hosted server. See the [Trackio documentation](https://huggingface.co/docs/trackio). -->





<!-- ## 📂 Task Organization -->
<!--  -->
<!-- The tasks are organized in the following hierarchy: -->
<!--  -->
<!-- ``` -->
<!-- tasks -->
<!-- ├── manager_based -->
<!-- │   ├── locomotion -->
<!-- │   │   ├── velocity -->
<!-- │   │   │   ├── config -->
<!-- │   │   │   │   ├── unitree_go2 -->
<!-- │   │   │   │   │   ├── agents -->
<!-- │   │   │   │   │   │   ├── z_rl_ppo_cfg.py -->
<!-- │   │   │   │   │   │   └── ... -->
<!-- │   │   │   │   │   ├── mdp_cfg (mdp configurations) -->
<!-- │   │   │   │   │   ├── flat_env_cfg.py -->
<!-- │   │   │   │   │   ├── rough_env_cfg.py -->
<!-- │   │   │   │   │   └── __init__.py (register the environment cfgs) -->
<!-- │   │   │   └── mdp (mdp components) -->
<!-- │   │   └── ... -->
<!-- │   └── ... -->
<!-- └── ... -->
<!-- ``` -->
<!--  -->
<!-- Different types of tasks are organized in different sub-directories, such that tasks are clearly separated and mdp components are easily reusable. -->

## 📄 License

LocoLab code is licensed under the [BSD 3-Clause License](LICENSE), following Isaac Lab.
Existing upstream copyright and license notices are retained, including those from
[Isaac Lab](https://github.com/isaac-sim/IsaacLab) and
[RSL-RL](https://github.com/leggedrobotics/rsl_rl).
Third-party robot models, meshes, textures, datasets, and other assets remain
subject to their respective licenses; the code license does not grant additional
rights to those assets.

## 📝 TODO
- [x] **Symmetry Config Definition**: Alongside with which in Z RL
- [x] **Muon Optimizer Support**: Alongside with which in Z RL
- [x] **G1**: Add single motion clip tracking task baseline, motion adopts [any4hdmi](https://github.com/syw-robotics/any4hdmi) format
- [x] **G1**: Refine Velocity-Flat-G1 baseline
- [ ] **G1**: Add AMP, SMP baselines
- [ ] **WM**: Add supermimic style world model [SHAC](https://arxiv.org/abs/2204.07137) baseline 
- [x] **Go2**: Refine Velocity-Rough-Go2 baseline
- [ ] **Go2W**: Add Velocity-Flat-Go2W, Velocity-Rough-Go2W baseline
- [ ] **B2**: Add Velocity-Rough-B2 baseline
<!-- - [ ] **MjWarp**: Study more about `newton_mjwarp`, we observe physx still shows more stable simulation in especially non-flat terrain tasks -->
- [ ] **AGENTS.md / SKILLS**: Comprehensive and clean guidance for ai agents

<!-- - [ ] **Active Adaptation Port**: Migrate LocoLab tasks to (AA)[https://github.com/Agent-3154/active-adaptation] -->


