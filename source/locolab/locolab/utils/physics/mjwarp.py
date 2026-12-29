"""MJWarp optimizations for native MDP2 velocity training."""

import warp as wp


def optimize_mjwarp(backend):
    """Configure this simulation before the first control step is captured."""
    solver = backend.solver
    data = getattr(solver, "mjw_data", None)
    if (
        not backend.device.is_cuda
        or not hasattr(data, "fuse_dense_newton")  # Unpatched MJWarp.
        or data.nworld < 8 * backend.device.sm_count
        or backend.num_substeps != 1
        or backend.model.particle_count
        or backend.collision_pipeline is None
    ):
        return

    from mujoco_warp import ConeType, DeterminismType, IntegratorType, SolverType

    model = solver.mjw_model
    opt = model.opt
    if (
        opt.run_collision_detection
        or opt.integrator != IntegratorType.IMPLICITFAST
        or solver.enable_sleeping
        or solver._use_speculative_contacts
    ):
        return

    # One warp can build and solve a small dense system without writing H to global memory.
    if (
        opt.solver == SolverType.NEWTON
        and opt.cone == ConeType.ELLIPTIC
        and not (opt.deterministic & DeterminismType.ATOMICS)
        and not model.is_sparse
        and model.nv <= 32
    ):
        data.fuse_dense_newton = True
        model.block_dim.update_gradient_JTDAJ_dense = 32

    # G1 reserves more slots for contacts than for constraint rows. Track the last written range on the GPU.
    forces = getattr(backend.contact_observables, "contact_f", None)
    if forces is not None and len(forces) > data.nworld * data.njmax:
        solver._tracked_contact_f = forces
        solver._previous_force_count = wp.full(1, len(forces), dtype=int, device=backend.device)

    # Body transmissions and sensors can consume contacts before the constraint solve.
    if model.nacttrnbody or model.nsensor:
        return

    stream = wp.Stream(backend.device)
    before = backend._before_actuators

    def before_actuators():
        # Callbacks can be registered after construction. Preserve their original ordering.
        if (
            backend.device.is_capturing
            and backend.actuators is None
            and not backend.handles_actions
            and not backend.pre_actuator_callbacks
            and not backend.post_actuator_callbacks
            and not backend.state_force_callbacks
            and not any(vars(model.callback).values())
        ):
            # Newton converts the contacts on this stream. MJWarp joins it just before solving.
            data.contact_stream = stream
        with wp.ScopedStream(data.contact_stream):
            before()

    backend._before_actuators = before_actuators
