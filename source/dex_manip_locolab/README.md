# dex_manip_locolab

Dexterous manipulation tasks for LocoLab, installed as an external task package through the `locolab.tasks` entry point.

`Reorient-Cube-WujiHand2`: a palm-up right Wuji Hand 2 turns a 54 mm cube to random goal orientations. The package ships a checkpoint trained with the default configuration and exports it for the real-hand deployment of [wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab).

![Shipped policy in wuji-mjlab simulation (left) and on the real hand (right)](media/reorient_real_vs_sim.gif)

The shipped policy in wuji-mjlab's simulation (left) and on the real hand (right). Full video: [reorient_real_vs_sim.mp4](media/reorient_real_vs_sim.mp4); playback in a clean LocoLab scene: [rollout.mp4](logs/z_rl/wuji_hand2_cube_reorient/2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1/videos/play/rollout.mp4).

## Results

- Real hand: 87 consecutive successful reorientations with the shipped policy.
- Simulation (wuji-mjlab `eval_success_rate`, 1000 goals): every goal reached, no drop or timeout, first success after 1.22 s on average. Each goal is at least 90 degrees from the current orientation, a success is an error below 0.2 rad for 13 consecutive steps, and the time limit is 14 s.

## Quick start

Tested on Isaac Lab v3.0.0 with Z-RL and the Newton MJWarp physics backend. A full training run takes about 2 h 25 min and 12 GB of GPU memory on one RTX 5090.

Install the package with `--no-deps`, since uv does not resolve the URL dependency `assetx` that `locolab` brings in:

```bash
# from the LocoLab repository root
uv pip install --python .venv/bin/python --no-deps -e source/dex_manip_locolab
```

Following LocoLab's external-project convention, run everything from `source/dex_manip_locolab`; runs are written to its `logs/z_rl/wuji_hand2_cube_reorient/`.

```bash
cd source/dex_manip_locolab
# check that the task is registered
python ../../scripts/tools/list_envs.py | grep Reorient
# inspect the scene with random actions
python ../../scripts/tools/random_agent.py --task Reorient-Cube-WujiHand2 --num_envs 64 --viz newton_gl
# train with the default configuration: 8192 envs, 5000 iterations, seed 42 (--seed <N> to change)
python -m locolab.entrypoints.z_rl.train --task Reorient-Cube-WujiHand2
# play the shipped example; without --load_run the latest run is played
python scripts/z_rl/play.py --task Reorient-Cube-WujiHand2 --viz newton_gl --load_run 2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1
# export policy.onnx and config.json for wuji-mjlab into <run>/exported/
python scripts/z_rl/play.py --task Reorient-Cube-WujiHand2 --load_run <run> --export_onnx
# record a video in a clean playback scene with LocoLab's Newton GL visualizer
python scripts/tools/record_play_video.py --task Reorient-Cube-WujiHand2 --load_run <run> --output logs/z_rl/wuji_hand2_cube_reorient/<run>/videos/play/rollout.mp4
# tests
python -m pytest tests
```

`scripts/z_rl/play.py` is LocoLab's play entry point plus the export callback; its other arguments are the same. The play configuration (`-Play`) turns off observation noise, hand pitch and pushes, points the camera at the first hand and draws the goal 10 cm above it. Startup randomization stays on; the recording script gives a fully clean scene. LocoLab's `--video` needs an Isaac Lab newer than 3.0.0, so use `--viz newton_gl` or the recording script.

On the real hand, in a wuji-mjlab checkout:

```bash
pixi run -e reorient-deploy play-real -- --gen 2 --hand right --ckpt <exported>/policy.onnx
```

## Layout

```plaintext
source/dex_manip_locolab/
├── README.md
├── LICENSE                           # BSD-3-Clause, as the other LocoLab packages
├── .gitignore                        # admits the example run under logs/
├── pyproject.toml                    # package metadata, locolab.tasks entry point, ruff settings
├── media/                            # real-hand demo shown above
├── licenses/wuji-mjlab/              # Apache-2.0 LICENSE and NOTICE of the adapted wuji-mjlab code
├── logs/z_rl/wuji_hand2_cube_reorient/
│   └── 2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1/   # example run
├── scripts/
│   ├── z_rl/play.py                  # LocoLab's play entry point plus the export callback
│   └── tools/
│       ├── make_hand2_reorient_xml.py    # derive the task MJCF from the upstream MJCF
│       ├── record_play_video.py          # record a video in a clean playback scene
│       └── record_deploy_rollout.py      # record states and observations for the deployment test
├── tests/
│   ├── data/reorient_rollout.npz     # 200 steps of the example policy
│   ├── test_default_config.py        # the default configuration must be the one that trained the example
│   └── test_deployment.py            # the exported policy must accept the wuji-mjlab observation
└── dex_manip_locolab/
    ├── assets/
    │   ├── robots/wuji/Hand2/        # hand2.py, hand2_actuators.py, xml/, meshes/, LICENSE
    │   └── objects/cube/             # cube.py, xml/cube.xml
    ├── tasks/manager_based/manipulation/reorient/
    │   ├── mdp/                      # MDP terms the shared libraries do not provide
    │   └── config/wuji_hand2/        # registration, cube_env_cfg.py, agents/, mdp_cfg/
    └── utils/
        ├── physics.py                # physics preset
        └── deployment/reorient.py    # exporter for wuji-mjlab
```

The layout follows `source/locolab`: tasks under `tasks/manager_based/<domain>/<task>/`, one `config/<vendor>_<robot>/` per robot, MDP configuration split by manager into `mdp_cfg/*_cfg.py`, assets under `assets/robots/<vendor>/<robot>/`. A new robot or object gets its own `config/<name>/` registered in its `__init__.py`. The package changes no LocoLab code; the export hooks into the play entry point through its `export_onnx` callback, as [scripts/README.md](../../scripts/README.md) describes.

## Task

The environment is Isaac Lab's `ManagerBasedRLEnv`, registered with `register_manager_based_rl_env`. Control runs at 50 Hz (physics step 0.01 s, decimation 2) and an episode lasts at most 50 s. MDP terms come from Isaac Lab and LocoLab where they exist; the package adds the rest:

- Actions: `EMAJointPositionAction`, clipped joint targets with exponential smoothing (scale 0.5, alpha 0.3).
- Commands: `HoldReorientCommand`, a goal must be held for 13 steps, then 50 more steps pass before the next goal.
- Observations: `joint_pos_target_error`, `object_pos_b`, `goal_rot_error_6d_b`, `goal_progress`, besides the Isaac Lab and LocoLab joint and action terms.
- Rewards: `track_orientation_linear`, `goal_dwell`, `joint_effort_ratio_l2`, `joint_target_smoothness_l2`, and `zero_reward_on_non_finite_state` as the last term.
- Terminations: `time_out` and `object_away_from_goal` from Isaac Lab; `non_finite_state` resets only an environment whose joint or object state is not finite.
- Events: Isaac Lab randomization of friction, mass, inertia, center of mass, gains and armature; LocoLab encoder bias; `reset_root_pose_about_world_axes` (hand pitch of -0.4 to 0.1 rad about the world y axis at each reset), `randomize_collider_scale`, `randomize_contact_solver_params` and `push_by_setting_speed`.
- Curriculum: `push_speed_levels` raises the top push speed from 0.05 to 0.15 m/s with training progress and episode survival.

The policy observation has 207 dimensions: joint positions, joint position minus target, object position, goal orientation error and last action, each over 3 frames. Object position and orientation error are expressed in the frame of the hand's root link `r_mount`; camera calibration stays on the deployment side. The critic gets 97 noise-free dimensions.

The hand's root `r_mount` is a kinematic body, so Newton's MuJoCo solver treats it as a mocap body whose pose can change per environment. Isaac Lab v3.0.0's `write_root_pose_to_sim` does not move a fixed base in Newton, so `reset_root_pose_about_world_axes` also writes Newton's `joint_X_p` and notifies the solver.

Logged metrics: `Episode_Reward/*` and `Episode_Termination/*` from the managers, and `Metrics/object_pose/*` from the command. `Metrics/object_pose/goals_reached` (goals held per episode) is the clearest measure of progress.

## Physics and assets

- `utils/physics.py` has one preset, `newton_mjwarp`. Cone, impratio, integrator and tolerance follow the wuji-mjlab task; the solver allows 20 iterations and 50 line-search iterations, which keeps it from logging convergence warnings.
- Contact parameters are set only on the hand, in `hand2.py`: `MujocoCollisionCfg` (condim 3, priority 1, solref, solimp) and the material's sliding, torsional and rolling friction. The cube has the default priority 0, so every hand-cube contact takes the hand's parameters.
- Hand: `xml/right.xml` is the unmodified wuji-description MJCF (commit 829c9aa, license in the same folder). `make_hand2_reorient_xml.py` derives `right_reorient.xml`, which only replaces colliders. Joint gains and torque limits are in `hand2_actuators.py`; the joint order is the `wuji_sdk` order, thumb to little finger, 4 joints each.
- Cube: `objects/cube/xml/cube.xml`, 54 mm and 120 g. Faces are colored by axis (+X red, +Y green, +Z blue) to match the goal marker.
- Both assets are converted to USD by LocoLab's `assetx_export_usd` and cached in `xml/.locolab_usd_cache/`, which git ignores.

## Example checkpoint

`logs/z_rl/wuji_hand2_cube_reorient/2026-12-02_06-07-23_newton_mjwarp_reorient_mocappitch_seed1_5090x1/` is a LocoLab run directory trained with the default configuration, seed 1 (`--seed 1`), 8192 environments, 5000 iterations on one RTX 5090. The package `.gitignore` admits only this run.

- `model_4999.pt`: the final checkpoint.
- `params/`: the `agent.yaml` and `env.yaml` the run wrote.
- `exported/`: `policy.onnx` and `config.json` for wuji-mjlab, exported from `model_4999.pt`.
- `env.snapshot.json`: package versions, GPU driver and asset hashes of the run.
- `eval_wuji_mjlab.json`: wuji-mjlab's evaluation of `exported/policy.onnx` over 1000 goals.
- `videos/play/rollout.mp4`: 40 s in a clean scene with no randomization, pushes or noise.

Two tests tie the example to the code:

- `test_default_config.py` compares the default configuration with `params/` entry by entry, except run names, paths and the seed. Changing the default configuration without training and replacing the example fails this test.
- `test_deployment.py` checks the exported `config.json` and ONNX metadata against the training configuration, and that the adapter turns the wuji-mjlab observation into the training observation.

To replace the example: train with the new configuration, export it, evaluate it with wuji-mjlab's `eval_success_rate`, move the run into `logs/z_rl/wuji_hand2_cube_reorient/`, update the admitted name in the package `.gitignore` and `EXAMPLE_RUN` / `EXAMPLE` in the two tests, record `tests/data/reorient_rollout.npz` again with `record_deploy_rollout.py`, and run the tests.

## Reproducibility

- Export is deterministic: the same checkpoint gives the same `policy.onnx` and `config.json`.
- `--seed` (default 42) seeds both the environment and the algorithm; two environments with the same seed reset to identical states, goals, noisy observations and randomized masses.
- Newton MJWarp is not bitwise deterministic on the GPU: differences of order 1e-7 after the first physics step grow through contact, so two trainings with the same seed differ. To use the example's behavior, use the shipped checkpoint.

## Deployment with wuji-mjlab

The deployment is `deploy/reorient/scripts/run_policy.py` of wuji-mjlab, checked at commit 5fcc711, whose observation code, policy loader and constants match release v2026.10.22. Follow its `src/wuji_mjlab/tasks/reorient/docs/deploy.md` and point `--ckpt` at `exported/policy.onnx`:

```bash
# in the wuji-mjlab repository
pixi run -e reorient-deploy check -- --gen 2 --hand right --ckpt <exported>/policy.onnx
pixi run -e reorient-deploy play-real -- --gen 2 --hand right --ckpt <exported>/policy.onnx
# success rate in its MuJoCo scene
pixi run python -m wuji_mjlab.tasks.reorient.scripts.eval_success_rate <exported>/policy.onnx --hand hand2 --num-trials 1000 --success-hold-steps 13 --goal-switch-delay 50 --no-viewer
```

The exporter `utils/deployment/reorient.py` writes:

- `policy.onnx`: a fixed adapter followed by the trained actor. The adapter turns the 207-dimensional observation that wuji-mjlab builds (`deploy/reorient/wuji_reorient_deploy/obs_builder.py`) into the training observation: joint angles from normalized soft-limit units to radians relative to the default pose, object position and orientation error from the wrist-tag frame (`TAG_POS`, `TAG_QUAT`) to the root-link frame, and the last action clipped to [-1, 1]. The model metadata holds the policy identity that the deployment checks on load.
- `config.json`: control period 0.02 s, action scale 0.5, smoothing 0.3, no warmup hold, 3 history frames and the policy identity.

Action post-processing is the same on both sides: clip to [-1, 1], scale by 0.5, add the default pose, limit to the soft limits, smooth. The one thing the adapter cannot undo is that the deployment clips joint angles at the soft limits.

## Known limitations

- Tested on Isaac Lab v3.0.0 only. Isaac Lab 3.1 (LocoLab `dev-lab3.0`) moves the Newton model and solver to `env.sim.backend_manager.backend`, which the events in `mdp/events.py` would need, and provides native `solver_fault` / `zero_reward_on_solver_fault` terms that would replace the package's NaN handling.
- Only a Z-RL agent configuration is provided.
- LocoLab's `--viser` viewer draws the robot but not the cube.

## License

The package is licensed under BSD-3-Clause ([LICENSE](LICENSE)). Task logic and parameters adapted from [wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab), Copyright Wuji Technology Co., Ltd., are licensed under Apache-2.0: the reward, command, action, push and curriculum terms, the hand pitch reset, the randomization ranges, the PPO recipe, the solver settings, the actuator gains and the collider overlay. Files containing such code carry a header that says so; the license and NOTICE are in [licenses/wuji-mjlab](licenses/wuji-mjlab). The Wuji Hand 2 model comes from wuji-description under the MIT license ([assets/robots/wuji/Hand2/LICENSE](dex_manip_locolab/assets/robots/wuji/Hand2/LICENSE)).
