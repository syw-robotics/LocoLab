"""Terrain reassignment as a capturable Isaac Lab MDP2 reset event.

``home`` in checkpoints and logs refers to the primary terrain assigned at startup.
``state.home`` tracks its difficulty while ``state.level`` and ``state.column`` track the active tile.
"""

import math

import numpy as np
import torch
import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp


@wp.struct
class _Grid:
    origins: wp.array2d(dtype=wp.vec3)
    types: wp.array(dtype=wp.int64)
    starts: wp.array(dtype=wp.int64)
    columns: wp.array(dtype=wp.int64)
    home_columns: wp.array(dtype=wp.int64)
    home_counts: wp.array(dtype=wp.int64)
    levels: wp.array(dtype=wp.int64)
    assigned: wp.array(dtype=wp.int64)
    terrain_ids: wp.array(dtype=wp.int64)


@wp.struct
class _Progress:
    # Views of MDP2 state. Restoring a checkpoint updates the same buffers.
    home: wp.array(dtype=float)
    level: wp.array(dtype=float)
    column: wp.array(dtype=float)
    totals: wp.array3d(dtype=float)
    sums: wp.array(dtype=float)
    scores: wp.array(dtype=float)
    last: wp.array(dtype=float)
    metrics: wp.array(dtype=float)
    finished: wp.array(dtype=float)
    # Scratch buffers and the current occupancy, derived from the live scene.
    delta: wp.array3d(dtype=float)
    any_done: wp.array(dtype=int)
    counts: wp.array2d(dtype=float)


@wp.func
def _finished(
    world: int, terminated: wp.array(dtype=bool), timeout: wp.array(dtype=bool), finished: wp.array(dtype=float)
):
    # Reset sees the outgoing episode's state, but its length has already been cleared.
    finished[world] = float(terminated[world] or timeout[world])


@wp.kernel
def _collect(
    mask: wp.array(dtype=bool),
    distance: wp.array(dtype=float),
    commanded: wp.array(dtype=float),
    grid: _Grid,
    state: _Progress,
    rng: wp.array(dtype=int),
    promote: float,
    rho_down: float,
):
    w = wp.tid()
    if not mask[w] or state.finished[w] == 0.0:
        return
    wp.atomic_max(state.any_done, 0, 1)
    col = int(grid.assigned[w])
    row = int(grid.levels[w])
    success = distance[w] > promote
    if commanded[w] > 0.0 or success:
        wp.atomic_add(state.delta, row, col, 0, 1.0)
        if success:
            wp.atomic_add(state.delta, row, col, 1, 1.0)

    primary_type = int(grid.types[grid.home_columns[w]])
    if int(grid.types[col]) == primary_type:
        level = state.home[w]
        if success:
            level += 1.0
        elif distance[w] < rho_down * commanded[w]:
            level = wp.max(level - 1.0, 0.0)
        if level >= float(state.delta.shape[0]):
            level = wp.floor(wp.randf(wp.rand_init(rng[w], 0)) * float(state.delta.shape[0]))
        wp.atomic_add(state.sums, primary_type, level - state.home[w])
        state.home[w] = level


@wp.kernel
def _score(
    grid: _Grid,
    state: _Progress,
    steps: wp.array(dtype=int),
    stats_decay: float,
    horizon: float,
    min_episodes: float,
):
    # Average sampled tiles equally within a level, then include even unobserved levels in the mean.
    k = wp.tid()
    if state.any_done[0] == 0:
        return
    now = float(steps[0])
    decay = wp.pow(stats_decay, (now - state.last[k]) / horizon)
    state.last[k] = now
    score = float(0.0)
    for row in range(state.totals.shape[0]):
        rate = float(0.0)
        count = int(0)
        for j in range(int(grid.starts[k]), int(grid.starts[k + 1])):
            col = int(grid.columns[j])
            for i in range(2):
                state.totals[row, col, i] = state.totals[row, col, i] * decay + state.delta[row, col, i]
            if state.totals[row, col, 0] >= min_episodes:
                rate += state.totals[row, col, 1] / state.totals[row, col, 0]
                count += 1
        score += rate / float(wp.max(count, 1))
    state.scores[k] = score / float(state.totals.shape[0])


@wp.func
def _destination(grid: _Grid, scores: wp.array(dtype=float), seed: int, s_cut: float, alpha: float):
    # Every eligible donor uses the same squared-deficit distribution.
    deficit = float(0.0)
    total = float(0.0)
    for k in range(scores.shape[0]):
        if grid.starts[k] != grid.starts[k + 1]:
            priority = wp.max(s_cut - scores[k], 0.0)
            deficit += priority
            total += priority * priority
    if wp.randf(wp.rand_init(seed, 1)) >= (1.0 - alpha) * wp.min(deficit / s_cut, 1.0):
        return -1

    target = total * wp.randf(wp.rand_init(seed, 2))
    cdf = float(0.0)
    for k in range(scores.shape[0]):
        start = int(grid.starts[k])
        size = int(grid.starts[k + 1]) - start
        if size > 0:
            priority = wp.max(s_cut - scores[k], 0.0)
            cdf += priority * priority
            if cdf > target:
                return start + int(wp.randf(wp.rand_init(seed, 3)) * float(size))
    return -1


@wp.kernel
def _assign(
    mask: wp.array(dtype=bool),
    grid: _Grid,
    state: _Progress,
    rng: wp.array(dtype=int),
    env_origins: wp.array(dtype=wp.vec3),
    s_cut: float,
    alpha: float,
):
    w = wp.tid()
    if not mask[w]:
        return
    col = int(grid.home_columns[w])
    primary_type = int(grid.types[col])
    # Explicit resets, including resume, reapply the saved tile without scoring it.
    if state.finished[w] != 0.0:
        row = state.home[w]
        if state.scores[primary_type] >= s_cut:
            index = _destination(grid, state.scores, rng[w], s_cut, alpha)
            if index >= 0:
                col = int(grid.columns[index])
                target_type = int(grid.types[col])
                row = wp.rint(state.sums[target_type] / float(grid.home_counts[target_type]))
        state.column[w] = float(col)
        state.level[w] = row

    col = int(state.column[w])
    previous = int(grid.terrain_ids[w])
    current = int(grid.types[col])
    if previous != current:
        wp.atomic_sub(state.counts, previous, 0, 1.0)
        wp.atomic_add(state.counts, current, 0, 1.0)
        if previous != primary_type:
            wp.atomic_sub(state.counts, previous, 2, 1.0)
        if current != primary_type:
            wp.atomic_add(state.counts, current, 2, 1.0)
    wp.atomic_sub(state.counts, previous, 1, float(grid.levels[w]))
    wp.atomic_add(state.counts, current, 1, state.level[w])
    grid.assigned[w] = wp.int64(col)
    grid.levels[w] = wp.int64(state.level[w])
    grid.terrain_ids[w] = grid.types[col]
    env_origins[w] = grid.origins[int(state.level[w]), col]


@wp.kernel
def _report(grid: _Grid, state: _Progress):
    total = float(0.0)
    reassigned = float(0.0)
    for k in range(state.counts.shape[0]):
        total += state.counts[k, 1]
        reassigned += state.counts[k, 2]
        state.metrics[2 + 3 * k] = state.counts[k, 1] / wp.max(1.0, state.counts[k, 0])
        state.metrics[3 + 3 * k] = state.sums[k] / float(grid.home_counts[k])
        state.metrics[4 + 3 * k] = state.scores[k]
    state.metrics[0] = total / float(grid.levels.shape[0])
    state.metrics[1] = reassigned / float(grid.levels.shape[0])


def _init(ctx, *, duration, **params):
    terrain = ctx.scene_data.scene.terrain
    gen = terrain.cfg.terrain_generator
    device = terrain.terrain_types.device
    indices = getattr(terrain, "terrain_origin_indices", None)
    if indices is None:
        # Isaac Lab's importer only exposes column ids. Match its curriculum generator's column boundaries.
        weights = np.array([t.proportion for t in gen.sub_terrains.values()])
        cols = np.arange(gen.num_cols) / gen.num_cols + 0.001
        types = torch.as_tensor(np.searchsorted((weights / weights.sum()).cumsum(), cols, side="right"), device=device)
        terrain.env_terrain_indices = types[terrain.terrain_types]
    else:
        types = indices[0]
    n = len(gen.sub_terrains)
    primary_columns = terrain.terrain_types.clone()
    ctx.state["column"].copy_(primary_columns)
    grid = _Grid()
    grid.origins = wp.from_torch(terrain.terrain_origins, dtype=wp.vec3)
    grid.types = wp.from_torch(types)
    grid.columns = wp.from_torch(types.argsort())
    starts = types.new_zeros(n + 1)
    starts[1:] = torch.bincount(types, minlength=n).cumsum(0)
    grid.starts = wp.from_torch(starts)
    grid.home_columns = wp.from_torch(primary_columns)
    home_counts = torch.bincount(types[primary_columns], minlength=n)
    grid.home_counts = wp.from_torch(home_counts.clamp_min(1))
    grid.levels = wp.from_torch(terrain.terrain_levels)
    grid.assigned = wp.from_torch(terrain.terrain_types)
    grid.terrain_ids = wp.from_torch(terrain.env_terrain_indices)
    state = _Progress()
    for name, tensor in ctx.state.items():
        setattr(state, name, wp.from_torch(tensor))
    state.delta = wp.empty_like(state.totals)
    state.any_done = wp.empty(1, dtype=int, device=str(device))
    # Maintain counts, summed levels and reassigned counts only at resets.
    counts = torch.zeros((n, 3), device=device)
    counts[:, 0] = home_counts
    counts[:, 1].index_add_(0, terrain.env_terrain_indices, terrain.terrain_levels.float())
    state.counts = wp.from_torch(counts)
    ctx.cache.update(grid=grid, state=state, horizon=float(math.ceil(duration / ctx.step_dt)))
    tags = ["all", "reallocated_fraction"]
    for kind in gen.sub_terrains:
        tags.extend((kind, f"home/{kind}", f"success_rate/{kind}"))
    ctx.cache["curriculum_logs"] = tags, ctx.state["metrics"]


def _reset(
    mask,
    cache,
    distance,
    commanded,
    steps,
    env_origins,
    rng,
    promote,
    rho_down,
    s_cut,
    alpha,
    stats_decay,
    min_episodes,
):
    grid, state = cache["grid"], cache["state"]
    state.delta.zero_()
    state.any_done.zero_()
    n = mask.shape[0]
    wp.launch(_collect, n, [mask, distance, commanded, grid, state, rng, promote, rho_down], device=mask.device)
    wp.launch(
        _score,
        state.scores.shape[0],
        [grid, state, steps, stats_decay, cache["horizon"], min_episodes],
        device=mask.device,
    )
    wp.launch(_assign, n, [mask, grid, state, rng, env_origins, s_cut, alpha], device=mask.device)
    wp.launch(_report, 1, [grid, state], device=mask.device)


def add_patr(
    task,
    generator,
    duration,
    name="terrain_levels",
    asset="robot",
    *,
    s_cut=0.8,
    alpha=0.4,
    rho_down=0.5,
    d_up=None,
    stats_decay=0.95,
    min_episodes=5.0,
):
    """Bind PATR before reset_base and command resampling on a single velocity task."""
    if generator is None or not generator.curriculum:
        raise ValueError("PATR requires a curriculum terrain generator.")
    if not 0 < s_cut <= 1 or min_episodes <= 0:
        raise ValueError("PATR requires 0 < s_cut <= 1 and min_episodes > 0.")
    n = len(generator.sub_terrains)
    state = {
        "finished": mdp2.State(),
        "home": mdp2.State(persistent=True, checkpoint=True),
        "level": mdp2.State(persistent=True, checkpoint=True),
        "column": mdp2.State(persistent=True, checkpoint=True),
        "totals": mdp2.State((generator.num_rows, generator.num_cols, 2), checkpoint=True),
        "sums": mdp2.State((n,), checkpoint=True),
        "scores": mdp2.State((n,), checkpoint=True),
        "last": mdp2.State((n,), checkpoint=True),
        "metrics": mdp2.State((2 + 3 * n,)),
    }
    scene = mdp2.Entity("scene")
    # Split tasks built with replace() can share the original quantity dictionary.
    task.quantities = task.quantities.copy()
    task.quantities["distance"] = mdp2.Quantity(
        mdp.distance_from_origin,
        inputs={"root_link_pose_w": mdp2.Entity(asset).root_link_pose_w, "env_origins": scene.env_origins},
    )
    task.quantities["commanded_distance"] = mdp2.Quantity(
        mdp.commanded_distance,
        inputs={"command": mdp2.commands.base_velocity},
        params={"duration": duration, "fraction": 1.0},
    )
    event = mdp2.Event(
        mdp2.Term(warp=mdp2.Implementation(compute=_reset, update=_finished), state=state, init=_init, random=True),
        inputs={
            "distance": mdp2.quantities.distance,
            "commanded": mdp2.quantities.commanded_distance,
            "terminated": mdp2.terminated,
            "timeout": mdp2.time_out,
            "steps": mdp2.steps,
        },
        outputs={"env_origins": scene.env_origins},
        params={
            "duration": duration,
            "promote": generator.size[0] / 2 if d_up is None else float(d_up),
            "rho_down": rho_down,
            "s_cut": s_cut,
            "alpha": alpha,
            "stats_decay": stats_decay,
            "min_episodes": float(min_episodes),
        },
    )
    task.events = {name: event, **task.events}
