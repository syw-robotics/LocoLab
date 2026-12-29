# Accelerate velocity training

On one RTX 4090, the MJWarp + MDP2 optimizations raised full PPO training throughput to **448,873 FPS on Go2 Rough (+20.6%)** and **289,244 FPS on Go2W Rough (+74.9%)**.

## Run with MDP2

[install.sh](../install.sh) patches private copies of Newton and MJWarp. To update an existing installation, run `python scripts/tools/patch_newton.py` in the active environment. Start training from the repository root.

```bash
python -m locolab.assets.robots fetch go2
TORCHINDUCTOR_MAX_AUTOTUNE_GEMM=1 OMP_NUM_THREADS=1 \
python scripts/z_rl/train.py --task Velocity-Rough-Go2 \
  --physics newton_mjwarp --mdp_backend mdp2 --num_envs 4096 --seed 42
```

- Select `--physics newton_steel` to run the same task with Steel.
- Check the [MDP2 startup message](../source/locolab/locolab/utils/mdp2/README.md) for `native`. For `mdp2_compat`, add `--info` to identify remaining Torch operations.
- The [Go2 MLP presets](../source/locolab/locolab/tasks/manager_based/locomotion/velocity/config/unitree_go2/agents/z_rl_ppo_cfg.py) enable BF16, PPO CUDA Graphs and loss fusion by default. Use one GPU and keep `agent.torch_compile_mode=None`.
- GEMM autotuning tests kernels per matrix shape. Omit `TORCHINDUCTOR_MAX_AUTOTUNE_GEMM=1` to shorten startup.

## What speeds up training

- **Native MDP2** captures the control step with Warp kernels. Z-RL buffers episode statistics on the GPU and transfers them once per rollout.
- **MJWarp** [overlaps contact processing with smooth dynamics](../source/locolab/locolab/utils/physics/mjwarp.py) on large batches (at least 1,024 environments on the RTX 4090). For dense Newton systems with elliptic friction cones and up to 32 degrees of freedom, the [solver patch](../patches/mujoco-warp-4.1.0.patch) uses one CUDA warp per environment to compute the gradient, assemble the Hessian and solve for the next search direction.
- **Steel** [overlaps collision detection and unconstrained dynamics](../source/locolab/locolab/utils/mdp2/backend.py) until contact assembly. The [solver patch](../patches/newton-7fe30483-steel.patch) parallelizes constraint setup and clears only previously used Jacobian rows.
- **Rough terrain** uses a [grid index](../source/locolab/locolab/utils/physics/mesh_queries.py) to find nearby triangles. For speculative contacts, the grid uses Newton's velocity-dependent search distance. The [height scanner](../source/locolab/locolab/utils/mdp2/sensors/height_scanner.py) runs at control frequency. After a reset, it refreshes only affected environments.
- **Z-RL PPO** reuses fixed BF16 inputs across epochs and recomputes trainable encoders per minibatch. It fuses the forward pass and loss, then replays the update with CUDA Graphs. Muon updates independent matrices on up to four streams.

Profile rollout and PPO separately with CUDA events. On Go2 Rough, further optimizations to Steel + MDP2 saved **23.21 ms** per iteration in rollout and **3.42 ms** in PPO.

## RTX 4090 benchmarks

FPS counts environment steps per second before mirroring. The [measurement protocol](#measurement-protocol) covers the full PPO iteration.

### MJWarp + MDP2

Both columns use `--physics newton_mjwarp --mdp_backend mdp2` with native MDP2. **Before** uses stock MJWarp 4.1.0 and the previous LocoLab adapter. **After** enables the private patches and the updated adapter. Solver tolerances, iteration limits and buffer capacities match within each task.

We ran each version twice per task, reversing the order for the second pair. FPS is **196,608,000 environment steps** divided by the combined measured time. The two runs of each version differed by less than 1% in throughput on every task.

| Task | Before FPS | After FPS | FPS gain | Mean ms/iteration |
|---|---:|---:|---:|---:|
| G1 Flat | 344,359 | 392,630 | +14.0% | 285.5 → 250.4 |
| AS2 Flat | 421,014 | 504,970 | +19.9% | 233.5 → 194.7 |
| B2 Flat | 392,884 | 491,496 | +25.1% | 250.2 → 200.0 |
| Go2 Flat | 413,007 | 507,566 | +22.9% | 238.0 → 193.7 |
| Go2 Rough | 372,241 | 448,873 | +20.6% | 264.1 → 219.0 |
| Go2W Flat | 422,555 | 481,850 | +14.0% | 232.6 → 204.0 |
| Go2W Rough | 165,412 | 289,244 | +74.9% | 594.3 → 339.9 |

**G1 Flat** uses the sparse solver. It converts contacts in a grid-stride loop and clears only the force rows from the previous step. The line search hit the default 50-iteration limit three times across the baseline runs and five times across the optimized runs. One extra run per version with `env.sim.physics.solver_cfg.ls_iterations=100` reached **344,447 → 392,872 FPS (+14.1%)** without hitting the limit.

**Go2W Rough** logged four `nefc overflow` warnings in one run with the old 160-row limit. We excluded that comparison. All four reported runs used the new MJWarp default of 256 constraint rows per environment and completed without overflow. For older presets, append `env.sim.physics.solver_cfg.njmax=256`.

**Physics checks** covered 3,145,728 assembled systems across the six dense tasks. With identical warm starts, accelerations, constraint forces and states, solver iteration counts and overflow flags matched stock MJWarp. Full training trajectories can still vary between runs.

We evaluated each final policy on stock MJWarp for one episode per environment (4,096 environments, seed 167, G1 support force off). Mean returns differed by at most 0.21% on six tasks. On Go2W Rough, mean return went from 80.44 to 79.74 (−0.86%) and planar velocity RMSE from 0.242 to 0.252 m/s. Replaying each of the four Go2W Rough policies on both backends changed its mean return by less than 0.07%. These checks cover two training runs per version and one evaluation seed.

The 2026-12-29 runs used a LocoLab working tree based on `c92c700`, Z-RL `5af2b67`, Newton `7fe30483`, Warp 1.20.1 and PyTorch 2.11.0+cu130. All four runs per task used the same initial checkpoint, seed (42), BF16, PPO CUDA Graphs, fused PPO loss and GEMM autotuning.

### Steel + MDP2

In the earlier Steel benchmark, Go2 Rough went from 201,529 FPS with MJWarp + Torch to **680,819 FPS (3.38×)** with Steel + MDP2. **Overall** uses MJWarp + Torch as the baseline. **MDP2 gain** compares the two Steel runs and includes MDP2's collision and scheduling optimizations.

| Task | MJWarp + Torch FPS | Steel + Torch FPS | Steel + MDP2 FPS | Overall | MDP2 gain |
|---|---:|---:|---:|---:|---:|
| G1 Flat | 217,024 | 311,529 | 457,600 | 2.11× | +46.9% |
| AS2 Flat | 244,510 | 445,239 | 847,462 | 3.47× | +90.3% |
| Go2 Flat | 243,116 | 433,531 | 807,460 | 3.32× | +86.3% |
| Go2 Rough | 201,529 | 329,240 | 680,819 | 3.38× | +106.8% |
| Go2W Flat | 247,496 | 534,403 | 820,274 | 3.31× | +53.5% |
| Go2W Rough | 120,950 | 187,719 | 463,670† | 3.83×† | +147.0%† |

† **Go2W Rough dropped constraints** at the default 160 rows with Steel + MDP2. Append `env.sim.physics.solver_cfg.articulation_constraint_max=256` to the command. Neither retest overflowed. The same GPU reached **461,257 FPS (3.81×)**.

Each configuration ran once on 2026-12-27, using the same GPU, initial checkpoint and seed (42) per task. The baseline used LocoLab `2f359c1` and Z-RL `2f8cf79` with BF16, PPO graphs and fusion off. Both Steel runs enabled all three, the solver patch and GEMM autotuning.

## Measurement protocol

- Each control step used four 5 ms physics steps with one Newton substep each. Actor and critic hidden layers had 512, 256 and 128 units.
- Each iteration collected **4,096 × 24 = 98,304 steps** and ran five PPO epochs of four minibatches each.
- After 15 warmup iterations, we timed 1,000 iterations per run with GPU synchronization at both boundaries. Timing includes rollout, GAE, PPO and logging, excluding compilation and checkpoint writes.

To repeat the MJWarp measurement, set `RUN` to a run directory name under `logs/z_rl/go2_rough_velocity/` that contains `model_0.pt`. Use the same checkpoint for both versions.

```bash
TORCHINDUCTOR_MAX_AUTOTUNE_GEMM=1 OMP_NUM_THREADS=1 \
python scripts/validation/benchmark_ppo.py --task Velocity-Rough-Go2 \
  --physics newton_mjwarp --mdp_backend mdp2 --num_envs 4096 --seed 42 \
  --warmup 15 --max_iterations 1015 --resume --load_run "$RUN" --checkpoint '^model_0\.pt$'
```

The [benchmark runner](../scripts/validation/benchmark_ppo.py) writes `benchmark.json` and `iterations.jsonl` in the new run directory. Use `--profile_stages` in a separate run to time individual stages.
