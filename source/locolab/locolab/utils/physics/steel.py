"""Steel contact optimizations for native MDP2 locomotion environments."""

import copy

import warp as wp

from isaaclab_newton.physics import NewtonCollisionPipelineCfg


def size_steel_contact_buffer(cfg):
    """Size the buffer before building the scene. Respect explicit collision settings."""
    physics = cfg.sim.physics
    solver = physics.solver_cfg
    if solver.contact_gap_gate is not None or physics.collision_cfg is not None:
        return
    # Without gap filtering each contact consumes at least one constraint row.
    # Newton writes every allocated contact slot on every physics substep.
    physics.collision_cfg = NewtonCollisionPipelineCfg(
        rigid_contact_max=cfg.scene.num_envs * solver.articulation_constraint_max
    )


def optimize_steel(backend):
    overlap_steel_contacts(backend)
    # Steel uses one thread per robot here. Spread small batches across more SMs before graph capture.
    if (
        getattr(backend.solver, "_serial_kernel_block_dim", None) == 256
        and backend.device.is_cuda
        and backend.model.articulation_count <= 32 * backend.device.sm_count
    ):
        backend.solver._serial_kernel_block_dim = 32


def overlap_steel_contacts(backend):
    """Run rigid collision alongside Steel's unconstrained dynamics in the captured step."""
    pipeline, solver = backend.collision_pipeline, backend.solver
    if (
        not backend.device.is_cuda
        or not getattr(solver, "use_parallel_streams", False)
        or backend.num_substeps != 1
        or backend.model.particle_count
        or getattr(pipeline, "_speculative_enabled", True)
        or getattr(solver, "_sleeping", None) is not None
        or not hasattr(solver, "_stage4_build_rows")
    ):
        return

    # Forward kinematics rewrites body_q. Collision must read the pre-step poses.
    poses = copy.copy(backend.state_0)
    poses.body_q = wp.empty_like(poses.body_q)
    stream = wp.Stream(backend.device)
    before = backend._before_actuators
    build = solver._stage4_build_rows

    def overlap():
        # Callbacks may be registered after the environment is built.
        return (
            backend.device.is_capturing
            and backend.actuators is None
            and not backend.handles_actions
            and not backend.pre_actuator_callbacks
            and not backend.post_actuator_callbacks
            and not backend.state_force_callbacks
        )

    def before_actuators():
        if not overlap():
            before()
            return
        backend.solver_ops.pre_step(backend.state_0)
        wp.copy(poses.body_q, backend.state_0.body_q)
        with wp.ScopedStream(stream, sync_enter=True, sync_exit=False):
            pipeline.collide(poses, backend.contacts, dt=backend.solver_dt)

    def build_rows(*args, **kwargs):
        # Contact rows are the first consumer of collision output when sleeping is off.
        if overlap():
            wp.get_stream(backend.device).wait_stream(stream)
        return build(*args, **kwargs)

    backend._before_actuators = before_actuators
    solver._stage4_build_rows = build_rows
