"""Check both branches of Newton's mesh query dispatch against its unmodified pipeline."""

from types import SimpleNamespace

import newton
import pytest
import torch
import warp as wp
from locolab.utils.physics.mesh_queries import _group_triangles, install_mesh_queries


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises CUDA tile scans")
@pytest.mark.parametrize("foot", [newton.GeoType.SPHERE, newton.GeoType.CYLINDER])
def test_group_triangles_in_place(foot):
    width = 1024 if foot == newton.GeoType.CYLINDER else 256
    types = wp.array([foot, newton.GeoType.BOX], dtype=int, device="cuda:0")
    ids = torch.arange(5 * width + 17, dtype=torch.int32, device="cuda:0")
    original = torch.stack((ids + 1, ids % 3 // 2, ids), dim=1)
    original[:width, 1] = 0
    original[width : 2 * width, 1] = 1
    for size in (0, width - 1, 4 * width + 1, len(ids) + 1):
        pairs = original.clone()
        count = wp.array([size], dtype=int, device="cuda:0")
        torch.cuda.synchronize()
        wp.launch_tiled(
            _group_triangles,
            dim=2,
            block_dim=width,
            inputs=[types, wp.from_torch(pairs, dtype=wp.vec3i), count, 2],
            device="cuda:0",
        )
        wp.synchronize_device("cuda:0")
        end = min(size, len(ids)) // width * width
        assert torch.equal(pairs[end:], original[end:])
        assert torch.equal(pairs[pairs[:, 2].argsort()], original)
        groups = pairs[:end, 1].view(-1, width)
        assert (groups[:, 1:] >= groups[:, :-1]).all()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises Newton's CUDA mesh traversal")
@pytest.mark.parametrize(
    ("gap", "speculative_gap", "threads", "factor", "worlds"),
    [
        (0.0, None, None, 1, 512),
        (0.01, None, 512, 4, 512),
        (0.1, None, 2048, 2, 512),
        (0.01, 0.05, 512, 4, 512),
        (0.01, None, None, 1, 1024),  # Grid cells share edges with the shapes below.
        (0.01, 0.05, None, 1, 1024),
    ],
)
def test_mesh_query_dispatch(gap, speculative_gap, threads, factor, worlds):
    world = newton.ModelBuilder()
    world.default_shape_cfg.gap = gap
    world.add_shape_sphere(body=world.add_body(), radius=0.05)
    world.add_shape_box(body=world.add_body(), hx=0.05, hy=0.05, hz=0.05)
    world.add_shape_capsule(body=world.add_body(), radius=0.05, half_height=0.06)
    world.add_shape_cylinder(body=world.add_body(), radius=0.05, half_height=0.06)
    builder = newton.ModelBuilder()
    builder.default_shape_cfg.gap = gap
    builder.replicate(world, worlds)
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
    reducer = narrow.global_contact_reducer
    original_clear = reducer.clear_active
    backend = SimpleNamespace(collision_pipeline=pipeline, model=model, device=model.device)
    install_mesh_queries(backend)
    optimized = narrow._midphase_narrow_kernel
    optimized_clear = reducer.clear_active
    assert optimized is not original
    assert (optimized is None) == (worlds == 1024)
    assert optimized_clear != original_clear
    optimized_threads = narrow.total_num_threads
    assert optimized_threads == original_threads * factor

    def collide(kernel, dt=0.005):
        reducer.clear_active = original_clear if kernel is original else optimized_clear
        narrow._midphase_narrow_kernel = kernel
        narrow.total_num_threads = original_threads if kernel is original else optimized_threads
        pipeline.collide(state, contacts, dt=dt)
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
    poses[:, 0] = poses.new_tensor([-0.75, -0.25, 0.25, 0.75]).repeat(worlds)
    # Align boxes with the mesh diagonal. The third misses it by 21 mm, inside the 28 mm reduction range.
    poses[[1, 5, 9], 3:] = poses.new_tensor([0.0, 0.0, 0.38268343, 0.92387953])
    poses[[1, 5, 9], 1] = poses.new_tensor([0.20, -0.25, -0.15])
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
        if active <= boundary:
            assert pairs == reference[0]
        else:
            assert set(pairs) < set(reference[0])
            assert len(pairs) == len(set(pairs))
            assert sum(shape == 0 for _, shape, _ in reference[0]) == 2
            assert sum(shape == 0 for _, shape, _ in pairs) == 1
            assert sum(shape == 1 for _, shape, _ in reference[0]) == 2
            assert sum(shape == 1 for _, shape, _ in pairs) == 1
            assert sum(shape == 5 for _, shape, _ in pairs) == 2
            assert sum(shape == 9 for _, shape, _ in pairs) == 2
            assert sum(shape == 3 for _, shape, _ in pairs) == 2
            assert sum(shape == 7 for _, shape, _ in pairs) == (2 if gap == 0.1 else 1)

    if speculative_gap:
        # 30 mm of clearance exceeds the 20 mm base gap. Only the descending feet should be admitted.
        poses[:, 2] = 0.18
        velocity = wp.to_torch(state.body_qd)
        velocity[::8, 2] = -9.0
        velocity[4::8, 2] = 9.0
        torch.cuda.synchronize()
        for dt in (0.005, 0.0, 0.005):
            reference = collide(original, dt)[1]
            assert collide(optimized, dt)[1] == reference
            feet = {int(s) for record in reference for s in record[:2] if s < len(poses) and s % 4 == 0}
            assert feet == (set(range(0, len(poses), 8)) if dt else set())
