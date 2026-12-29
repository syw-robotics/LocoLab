# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""NablaEngine flat-ground solver for Newton."""

import json
from functools import lru_cache

import newton
import numpy as np
import torch
import warp as wp
from newton.solvers import SolverBase

from isaaclab.utils.math import quat_apply, quat_apply_inverse

from isaaclab_newton.physics import NewtonSolver


def prepare_terrain(task, env_cfg):
    """Nabla uses a compiled plane for both Torch and MDP2."""
    from locolab.utils.terrains.locolab_terrains import HfFlatRoughTerrainCfg

    terrain = env_cfg.scene.terrain
    if terrain.terrain_type == "plane":
        return
    # Only the standard Flat tasks' noisy ground may be replaced by the compiled plane.
    generator = terrain.terrain_generator
    if (
        terrain.terrain_type != "generator"
        or generator is None
        or set(generator.sub_terrains) != {"flat_rough"}
        or not isinstance(generator.sub_terrains["flat_rough"], HfFlatRoughTerrainCfg)
    ):
        raise ValueError(f"newton_nabla does not support rough terrain for {task}. Use newton_mjwarp.")
    print("[Nabla] Using a plane in place of the generated flat terrain.", flush=True)
    terrain.terrain_type = "plane"
    terrain.terrain_generator = None


@lru_cache
def _load_engine(device, robot):
    if robot == "go2w":
        raise ValueError("newton_nabla does not support Go2W. Use newton_mjwarp.")
    # Nabla allows one compiled library per process. Play and evaluation can rebuild the scene.
    try:
        from nablaengine import torch_ffi
    except ImportError as exc:
        raise ImportError("Add NablaEngine/src to PYTHONPATH for --physics newton_nabla.") from exc

    major, minor = torch.cuda.get_device_capability(device)
    arch = f"sm_{major}{minor}"
    path = torch_ffi.cache_dir() / f"locolab_{robot}_{arch}.json"
    if not path.exists():
        raise FileNotFoundError(f"Missing {path}. See the NablaEngine build instructions in README.md.")
    meta = json.loads(path.read_text())
    info = torch_ffi.init(device=device, artifact=path.with_name(meta["artifact"]))
    return torch_ffi, info, meta


@wp.kernel(enable_backward=False)
def _export_contacts(
    table: wp.array3d(dtype=float),
    pairs: wp.array2d(dtype=int),
    shapes: wp.array2d(dtype=int),
    count: wp.array(dtype=int),
    shape0: wp.array(dtype=int),
    shape1: wp.array(dtype=int),
    normal: wp.array(dtype=wp.vec3),
    wrench: wp.array(dtype=wp.spatial_vector),
):
    # Forest's 12-word contact table gives the force on the second geom. Newton uses the first.
    w, c = wp.tid()
    pair = int(table[w, c, 0])
    if pair < 0:
        return
    i = wp.atomic_add(count, 0, 1)
    shape0[i] = shapes[w, pairs[pair, 0]]
    shape1[i] = shapes[w, pairs[pair, 1]]
    normal[i] = wp.vec3(table[w, c, 5], table[w, c, 6], table[w, c, 7])
    force = wp.vec3(table[w, c, 8], table[w, c, 9], table[w, c, 10])
    wrench[i] = wp.spatial_vector(-force, wp.vec3())


class _NablaDynamics(SolverBase):
    SUPPORTED_OBSERVABLES = frozenset({SolverBase.ObservableKind.CONTACT_F})

    def __init__(self, model, robot, foot_solref, iterations):
        super().__init__(model)
        if not model.device.is_cuda:
            raise ValueError("newton_nabla requires CUDA.")
        device = wp.device_to_torch(model.device)
        self.ffi, info, meta = _load_engine(device, robot)
        n = model.world_count
        self.nb = model.body_count // n
        self.nv = len(meta["joints"]) + 6
        self.nq = self.nv + 1
        self.fused = self.nb != len(meta["bodies"])
        bodies = [name.rsplit("/", 1)[-1] for name in model.body_label[: self.nb]]
        active = [i for i, name in enumerate(bodies) if not (self.fused and name.endswith("_foot"))]
        joints = [model.joint_label[i].rsplit("/", 1)[-1] for i in active[1:]]
        if (model.joint_coord_count, model.joint_dof_count) != (self.nq * n, self.nv * n) or (
            joints != meta["joints"] or [bodies[i] for i in active] != meta["bodies"]
        ):
            raise ValueError(f"newton_nabla expected one {robot} per world in the compiled model's joint order.")

        self.joint_names = joints
        self.iterations = iterations
        self.dt = info["timestep"]
        self.max_contacts = info["maxcon"]
        self.torso = bodies.index("torso_link") if robot == "g1" else 0
        self.pool = torch.cuda.MemPool()
        self.warm = torch.zeros((n, self.nv), device=device, dtype=torch.float32)
        self.params = self.warm.new_zeros(n, info["com_words"])
        self.param_layout = layout = info["com_layout"]
        self.params.narrow(1, *layout["params.foot_solref"])[:] = self.params.new_tensor(foot_solref)
        self.torso_wrench = self.params.narrow(1, *layout["params.xfrc"])
        self.inertial = self.params.narrow(1, *layout["params.body_inertial"]).view(n, len(active), 7)
        self.inertia_per_mass = self.params.new_tensor(meta["inertia"]) / self.params.new_tensor(meta["mass"])[:, None]
        self.nominal_com = self.params.new_tensor(meta["com"])

        self.drives = robot != "g1"
        if self.drives:
            self.kp = self.params.narrow(1, *layout["params.actuator_kp"])
            self.kd = self.params.narrow(1, *layout["params.actuator_kv"])
            self.armature = self.params.narrow(1, *layout["params.dof_armature"])
            self.joint_friction = self.params.narrow(1, *layout["params.dof_frictionloss"])

        # Contacts are sensed by body. Use one collision shape per link for Newton's sensor lookup.
        shape_body = model.shape_body.numpy()
        ids = np.flatnonzero(model.shape_flags.numpy() & int(newton.ShapeFlags.COLLIDE_SHAPES))
        shape = np.full(model.body_count + 1, -1, dtype=np.int32)
        shape[shape_body[ids]] = ids
        by_world = np.column_stack((np.full(n, shape[-1], np.int32), shape[:-1].reshape(n, self.nb)))
        self.shapes = wp.array(by_world, dtype=int, device=model.device)
        feet = [i for i, name in enumerate(bodies) if name.endswith(("_foot", "_ankle_roll_link"))]
        pairs = np.asarray(meta["pairs"], dtype=np.int32)
        if self.fused:
            # Forest requires a joint per body. Its welded feet share calf dynamics, but have distinct sensors.
            self.active = torch.tensor(active, device=device)
            self.feet = torch.tensor(feet, device=device)
            self.calves = torch.tensor([active.index(i - 1) for i in feet], device=device)
            pairs = np.array([0] + [i + 1 for i in active], dtype=np.int32)[pairs]
            pairs[meta["foot_pairs"], 1] += 1
        self.pairs = wp.array(pairs, dtype=int, device=model.device)
        soles = ids[np.isin(shape_body[ids] % self.nb, feet) & (shape_body[ids] >= 0)]
        self.soles = torch.as_tensor(soles.reshape(n, -1), device=device)
        self.friction = self.warm.new_empty(n)
        self.notify_model_changed(0)

    def notify_model_changed(self, flags):
        mass = wp.to_torch(self.model.body_mass).view(-1, self.nb)
        com = wp.to_torch(self.model.body_com).view(-1, self.nb, 3)
        if self.fused:
            foot_mass = mass[:, self.feet]
            mass = mass[:, self.active]
            mass[:, self.calves] += foot_mass
            # Only the base COM is randomized. Keep the compiled composite COM for each calf.
            self.inertial[:, 0, 4:] = com[:, 0] - self.nominal_com[0]
        else:
            self.inertial[:, :, 4:] = com - self.nominal_com
        self.inertial[:, :, 0] = mass
        self.inertial[:, :, 1:4] = self.inertia_per_mass * mass[:, :, None]
        self.torso_wrench[:, 6:] = com[:, self.torso]
        if self.drives:
            self.kp.copy_(wp.to_torch(self.model.joint_target_ke).view(-1, self.nv)[:, 6:])
            self.kd.copy_(wp.to_torch(self.model.joint_target_kd).view(-1, self.nv)[:, 6:])
            self.armature.copy_(wp.to_torch(self.model.joint_armature).view(-1, self.nv))
            self.joint_friction.copy_(wp.to_torch(self.model.joint_friction).view(-1, self.nv))
        # Nabla has one sliding coefficient per world.
        self.friction.copy_(wp.to_torch(self.model.shape_material_mu)[self.soles].mean(dim=1))

    def reset(self, state, world_mask=None, flags=None):
        if world_mask is None:
            self.warm.zero_()
        else:
            self.warm.masked_fill_(wp.to_torch(world_mask)[:-1, None], 0.0)

    def step(self, state_in, state_out, control, contacts, dt, *, observables=None):
        if abs(dt - self.dt) > 1e-8:
            raise ValueError(f"Compiled Nabla model requires a {self.dt} s physics step, got {dt}.")
        # Retain Torch scratch addresses across Warp graph replays.
        with (
            torch.cuda.stream(wp.stream_to_torch(wp.get_stream(self.model.device))),
            torch.cuda.use_mem_pool(self.pool),
        ):
            q = wp.to_torch(state_in.joint_q).view(-1, self.nq)
            v = wp.to_torch(state_in.joint_qd).view(-1, self.nv)
            target = wp.to_torch(control.joint_target_q).view(-1, self.nq)[:, 7:]
            self.torso_wrench[:, :6] = wp.to_torch(state_in.body_f).view(-1, self.nb, 6)[:, self.torso]

            # Newton uses COM linear velocity and world angular velocity. MuJoCo uses the link origin and body rates.
            com = wp.to_torch(self.model.body_com).view(-1, self.nb, 3)[:, 0]
            rot, omega = q[:, 3:7], v[:, 3:6]
            linear = v[:, :3] - torch.linalg.cross(omega, quat_apply(rot, com))
            pos = torch.cat((q[:, :3], q[:, 6:7], q[:, 3:6], q[:, 7:]), dim=1)
            vel = torch.cat((linear, quat_apply_inverse(rot, omega), v[:, 6:]), dim=1)
            pos, vel, warm, table = self.ffi.step(
                pos,
                vel,
                self.warm,
                target.contiguous(),
                self.friction,
                self.params,
                substeps=1,
                iterations=self.iterations,
                contacts=True,
            )
            self.warm.copy_(warm)
            q.copy_(pos)
            q[:, 3:6] = pos[:, 4:7]
            q[:, 6] = pos[:, 3]
            rot = q[:, 3:7]
            omega = quat_apply(rot, vel[:, 3:6])
            v[:, :3] = vel[:, :3] + torch.linalg.cross(omega, quat_apply(rot, com))
            v[:, 3:6], v[:, 6:] = omega, vel[:, 6:]
            if observables is not None:
                contacts.rigid_contact_count.zero_()
                wp.launch(
                    _export_contacts,
                    dim=(self.model.world_count, self.max_contacts),
                    inputs=[wp.from_torch(table.view(-1, self.max_contacts, 12)), self.pairs, self.shapes],
                    outputs=[
                        contacts.rigid_contact_count,
                        contacts.rigid_contact_shape0,
                        contacts.rigid_contact_shape1,
                        contacts.rigid_contact_normal,
                        observables.contact_f,
                    ],
                    device=self.model.device,
                )
        newton.eval_fk(self.model, state_out.joint_q, state_out.joint_qd, state_out)


class NablaSolver(NewtonSolver):
    """Keep Isaac Lab's Newton scene, controls, FK and sensors, with Nabla owning collision and dynamics."""

    solver_class = _NablaDynamics
    single_state = True

    def uses_collision_pipeline(self):
        return False

    def create_contacts(self):
        model = self.native.model
        return newton.Contacts(model.world_count * self.native.max_contacts, 0, device=model.device)
