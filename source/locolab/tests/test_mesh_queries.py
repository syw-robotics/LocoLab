"""Check both branches of Newton's mesh query dispatch against its unmodified pipeline."""

from types import SimpleNamespace

import newton
import pytest
import torch
import warp as wp
from locolab.utils.mdp2.envs.mesh_queries import install_mesh_queries


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises Newton's CUDA mesh traversal")
@pytest.mark.parametrize(
    ("gap", "speculative_gap", "threads", "factor"),
    [(0.0, None, None, 1), (0.01, None, 512, 4), (0.1, None, 2048, 2), (0.01, 0.05, 512, 1)],
)
def test_mesh_query_dispatch(gap, speculative_gap, threads, factor):
    world = newton.ModelBuilder()
    world.default_shape_cfg.gap = gap
    world.add_shape_sphere(body=world.add_body(), radius=0.05)
    world.add_shape_box(body=world.add_body(), hx=0.05, hy=0.05, hz=0.05)
    world.add_shape_capsule(body=world.add_body(), radius=0.05, half_height=0.06)
    world.add_shape_cylinder(body=world.add_body(), radius=0.05, half_height=0.06)
    builder = newton.ModelBuilder()
    builder.default_shape_cfg.gap = gap
    builder.replicate(world, 512)
    builder.add_shape_mesh(body=-1, mesh=newton.Mesh.create_box(100.0, 100.0, 0.1))
    model = builder.finalize(device="cuda:0")
    pipeline = newton.CollisionPipeline(
        model,
        broad_phase="explicit",
        deterministic=wp.DeterministicMode.RUN_TO_RUN,
        speculative_contact_gap_max=speculative_gap,
    )
    state, contacts = model.state(), pipeline.contacts()
    narrow = pipeline.narrow_phase
    # Exercise a grid-stride pass without building thousands of extra worlds.
    if threads is not None:
        narrow.total_num_threads = threads
    original_threads = narrow.total_num_threads
    original = narrow._midphase_narrow_kernel
    backend = SimpleNamespace(collision_pipeline=pipeline, model=model, device=model.device)
    install_mesh_queries(backend)
    optimized = narrow._midphase_narrow_kernel
    assert optimized is not original
    optimized_threads = narrow.total_num_threads
    assert optimized_threads == original_threads * factor

    def collide(kernel):
        narrow._midphase_narrow_kernel = kernel
        narrow.total_num_threads = original_threads if kernel is original else optimized_threads
        pipeline.collide(state, contacts, dt=0.005)
        count = int(narrow.triangle_pairs_count.numpy()[0])
        pairs = sorted(map(tuple, narrow.triangle_pairs.numpy()[:count]))
        n = int(contacts.rigid_contact_count.numpy()[0])
        fields = (
            contacts.rigid_contact_shape0,
            contacts.rigid_contact_shape1,
            contacts.rigid_contact_point0,
            contacts.rigid_contact_point1,
            contacts.rigid_contact_normal,
        )
        records = torch.cat([wp.to_torch(field).view(len(field), -1)[:n] for field in fields], dim=1)
        return pairs, sorted(records.tolist())

    poses = wp.to_torch(state.body_q)
    poses[:, 0] = poses.new_tensor([-0.75, -0.25, 0.25, 0.75]).repeat(512)
    # Tilt the capsule and orient the cylinder like a wheel (horizontal axle).
    poses[2::4, 3:] = poses.new_tensor([0.6, 0.0, 0.0, 0.8])
    poses[3::4, 3:] = poses.new_tensor([0.5**0.5, 0.0, 0.0, 0.5**0.5])
    # The first wheel clears the other triangle by ~17 mm along the separating axis,
    # still inside Newton's 28 mm spatial reduction range for this mesh.
    poses[3, 1] = 0.63
    # Point the second axle across the diagonal. The centre projection clears it
    # by only 25 mm, but the flat end of the wheel clears it by 32 mm.
    poses[7, 1] = 0.62
    poses[7, 3:] = poses.new_tensor([0.5, 0.5, 0.0, 0.5**0.5])
    boundary = narrow.num_tile_blocks
    for active in (boundary, boundary + 1, len(poses), 0):
        poses[:, 2] = 2.0
        poses[:active, 2] = 0.14
        torch.cuda.synchronize()
        reference = collide(original)
        assert narrow.shape_pairs_mesh_count.numpy()[0] == active
        assert bool(reference[0]) == bool(reference[1]) == bool(active)
        pairs, records = collide(optimized)
        assert records == reference[1]
        if active <= boundary or speculative_gap is not None:
            assert pairs == reference[0]
        else:
            assert set(pairs) < set(reference[0])
            assert len(pairs) == len(set(pairs))
            assert sum(shape == 3 for _, shape, _ in pairs) == 2
            assert sum(shape == 7 for _, shape, _ in pairs) == (2 if gap == 0.1 else 1)
