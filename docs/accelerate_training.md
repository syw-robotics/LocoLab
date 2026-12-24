# Accelerate velocity training

On one RTX 4090, Go2 Rough went from 201,529 to **680,819 environment steps/s (3.38×)** with the same physics timestep, network sizes and PPO workload.

## Run with Steel and MDP2

[install.sh](../install.sh) patches a private copy of Newton for Steel. With the environment active, run from the repository root.

```bash
python -m locolab.assets.robots fetch go2
TORCHINDUCTOR_MAX_AUTOTUNE_GEMM=1 OMP_NUM_THREADS=1 \
python scripts/z_rl/train.py --task Velocity-Rough-Go2 \
  --physics newton_steel --mdp_backend mdp2 --num_envs 4096 --seed 42
```

- Check the [MDP2 startup message](../source/locolab/locolab/utils/mdp2/README.md) for `native`. For `mdp2_compat`, add `--info` to identify remaining Torch operations.
- The [Go2 MLP presets](../source/locolab/locolab/tasks/manager_based/locomotion/velocity/config/unitree_go2/agents/z_rl_ppo_cfg.py) enable BF16, PPO CUDA Graphs and loss fusion by default. Use one GPU and keep `agent.torch_compile_mode=None`.
- GEMM autotuning tests kernels per matrix shape. Omit `TORCHINDUCTOR_MAX_AUTOTUNE_GEMM=1` to shorten startup.

## What speeds up training

- **Native MDP2** captures the control step with Warp kernels. Z-RL buffers episode statistics on the GPU and transfers them once per rollout.
- **Steel** [overlaps collision detection and unconstrained dynamics](../source/locolab/locolab/utils/mdp2/backend.py) until contact assembly. The [solver patch](../patches/newton-7fe30483-steel.patch) parallelizes constraint setup and clears only previously used Jacobian rows.
- **Rough terrain** uses a [grid index](../source/locolab/locolab/utils/mdp2/envs/mesh_queries.py) to find nearby triangles. The [height scanner](../source/locolab/locolab/utils/mdp2/envs/height_scanner.py) runs at control frequency. After a reset, it refreshes only affected environments.
- **Z-RL PPO** reuses fixed BF16 inputs across epochs and recomputes trainable encoders per minibatch. It fuses the forward pass and loss, then replays the update with CUDA Graphs. Muon updates independent matrices on up to four streams.

Profile rollout and PPO separately with CUDA events. On Go2 Rough, further optimizations to Steel + MDP2 saved **23.21 ms** per iteration in rollout and **3.42 ms** in PPO.

## RTX 4090 benchmarks

**Overall** compares Steel + MDP2 with MJWarp + Torch. **MDP2 gain** compares the two Steel runs and includes MDP2's collision and scheduling optimizations.

| Task | MJWarp + Torch FPS | Steel + Torch FPS | Steel + MDP2 FPS | Overall | MDP2 gain |
|---|---:|---:|---:|---:|---:|
| G1 Flat | 217,024 | 311,529 | 457,600 | 2.11× | +46.9% |
| AS2 Flat | 244,510 | 445,239 | 847,462 | 3.47× | +90.3% |
| Go2 Flat | 243,116 | 433,531 | 807,460 | 3.32× | +86.3% |
| Go2 Rough | 201,529 | 329,240 | 680,819 | 3.38× | +106.8% |
| Go2W Flat | 247,496 | 534,403 | 820,274 | 3.31× | +53.5% |
| Go2W Rough | 120,950 | 187,719 | 463,670† | 3.83×† | +147.0%† |

† **Go2W Rough dropped constraints** at the default 160 rows with Steel + MDP2. Append `env.sim.physics.solver_cfg.articulation_constraint_max=256` to the command. Neither retest overflowed. The same GPU reached **461,257 FPS (3.81×)**.

## Measurement protocol

Each configuration ran once on 2026-12-27, using the same GPU, initial checkpoint and seed (42) per task. The baseline used LocoLab `2f359c1` and Z-RL `2f8cf79` with BF16, PPO graphs and fusion off. Both Steel runs enabled all three, the solver patch and GEMM autotuning.

- Each control step used four 5 ms physics steps with one Newton substep each. Actor and critic hidden layers had 512, 256 and 128 units.
- Each iteration collected **4,096 × 24 = 98,304 steps** before mirroring and ran five PPO epochs of four minibatches each.
- After 15 warmup iterations, we timed 1,000 iterations with GPU synchronization at both boundaries. FPS includes rollout, GAE, PPO and logging, excluding compilation and checkpoint writes.
