"""Newton model randomizations using MDP2's per-world random streams."""

import torch
import warp as wp
from isaaclab_experimental import mdp2
from newton import ModelFlags

from isaaclab.actuators.newton import write_group_parameter
from isaaclab.envs import mdp


@wp.kernel
def _material(
    mask: wp.array(dtype=bool),
    rng: wp.array(dtype=int),
    ids: wp.array(dtype=wp.int64),
    values: wp.array2d(dtype=float),
    bounds: wp.vec2,
    stream: int,
):
    w, k = wp.tid()
    if mask[w]:
        values[w, ids[k]] = wp.randf(wp.rand_init(rng[w], stream * ids.shape[0] + k), bounds[0], bounds[1])


@wp.kernel
def _com(
    mask: wp.array(dtype=bool),
    rng: wp.array(dtype=int),
    base: wp.array2d(dtype=wp.vec3),
    ranges: wp.mat33,
    out: wp.array2d(dtype=wp.vec3),
):
    w, b = wp.tid()
    if mask[w]:
        r = wp.rand_init(rng[w])
        delta = wp.vec3()
        for j in range(3):
            delta[j] = wp.randf(r, ranges[j, 0], ranges[j, 1])
        out[w, b] = base[w, b] + delta


@wp.kernel
def _sample_property(
    mask: wp.array(dtype=bool),
    rng: wp.array(dtype=int),
    base: wp.array2d(dtype=float),
    bounds: wp.vec2,
    operation: int,
    floor: float,
    stream: int,
    out: wp.array2d(dtype=float),
):
    w, j = wp.tid()
    if mask[w]:
        sample = wp.randf(wp.rand_init(rng[w], stream * base.shape[1] + j), bounds[0], bounds[1])
        if operation == 1:
            sample += base[w, j]
        elif operation == 2:
            sample *= base[w, j]
        out[w, j] = wp.max(sample, floor)


@wp.kernel
def _scale_inertia(
    mask: wp.array(dtype=bool),
    selected: wp.array(dtype=bool),
    mass: wp.array2d(dtype=float),
    new_mass: wp.array2d(dtype=float),
    inertia: wp.array3d(dtype=float),
    out: wp.array3d(dtype=float),
):
    w, b, k = wp.tid()
    if mask[w] and selected[b]:
        out[w, b, k] = inertia[w, b, k] * (new_mass[w, b] / mass[w, b])


def _selection(size, ids, device):
    mask = torch.zeros(size, dtype=torch.bool, device=device)
    mask[ids] = True
    return wp.from_torch(mask)


def _property_event(env, cfg):
    term, p = cfg.func, cfg.params
    if p.get("distribution", "uniform") != "uniform":
        return None
    asset = term.asset
    operation = {"abs": 0, "add": 1, "scale": 2}[p.get("operation", "abs")]

    def sample(mask, rng, base, bounds, minimum, stream=0):
        out = wp.empty_like(base)
        wp.launch(
            _sample_property,
            base.shape,
            [mask, rng, base, wp.vec2(*bounds), operation, minimum, stream, out],
            device=env.device,
        )
        return out

    if type(term) is mdp.randomize_rigid_body_mass:
        selected = _selection(asset.num_bodies, term.asset_cfg.body_ids, env.device)
        mass = inertia = None

        def apply(mask, rng):
            nonlocal mass, inertia
            if mass is None:
                # Earlier startup events can change the defaults observed by this event.
                mass = wp.clone(asset.data.body_mass.warp)
                if p.get("recompute_inertia", True):
                    inertia = wp.clone(asset.data.body_inertia.warp)
            new_mass = sample(mask, rng, mass, p["mass_distribution_params"], p.get("min_mass", 1e-6))
            asset.set_masses_mask(masses=new_mass, body_mask=selected, env_mask=mask)
            if inertia is not None:
                out = wp.empty_like(inertia)
                wp.launch(_scale_inertia, out.shape, [mask, selected, mass, new_mass, inertia, out], device=env.device)
                asset.set_inertias_mask(inertias=out, body_mask=selected, env_mask=mask)
    elif type(term) is mdp.randomize_joint_parameters:
        if (
            p.get("lower_limit_distribution_params")
            or p.get("upper_limit_distribution_params")
            or term.default_dynamic_joint_friction_coeff is not None
        ):
            return None
        selected = _selection(asset.num_joints, term.asset_cfg.joint_ids, env.device)
        properties = []
        for bounds, base, writer, keyword, minimum in (
            (
                "friction_distribution_params",
                term.default_joint_friction_coeff,
                asset.write_joint_friction_coefficient_to_sim_mask,
                "joint_friction_coeff",
                0.0,
            ),
            (
                "friction_distribution_params",
                term.default_viscous_joint_friction_coeff,
                asset.write_joint_viscous_friction_coefficient_to_sim_mask,
                "joint_viscous_friction_coeff",
                0.0,
            ),
            (
                "armature_distribution_params",
                asset.data.default_joint_armature.torch,
                asset.write_joint_armature_to_sim_mask,
                "armature",
                -float("inf"),
            ),
        ):
            if p.get(bounds) is not None:
                properties.append((p[bounds], wp.from_torch(base), writer, keyword, minimum))

        def apply(mask, rng):
            for stream, (bounds, base, writer, keyword, minimum) in enumerate(properties):
                values = sample(mask, rng, base, bounds, minimum, stream)
                writer(**{keyword: values}, joint_mask=selected, env_mask=mask)
    else:
        # Native Newton drives own their gains. The collection handles their DOF layout.
        selected = wp.to_torch(_selection(asset.num_joints, term.asset_cfg.joint_ids, env.device))
        joint_ids = torch.arange(asset.num_joints, device=env.device)
        gains = []
        for group, indices in term._group_joint_indices.items():
            group_joints = joint_ids[indices]
            cols = selected[group_joints].nonzero().flatten()
            for key, param, defaults in (
                ("kp", "stiffness_distribution_params", term.default_actuator_stiffness),
                ("kd", "damping_distribution_params", term.default_actuator_damping),
            ):
                if cols.numel() and p.get(param) is not None:
                    gains.append((group, key, cols, group_joints[cols], wp.from_torch(defaults[group]), p[param]))

        def apply(mask, rng):
            ids = wp.to_torch(mask).nonzero().flatten()
            for stream, (group, key, cols, global_ids, base, bounds) in enumerate(gains):
                values = sample(mask, rng, base, bounds, -float("inf"), stream)
                values = wp.to_torch(values)[ids[:, None], cols]
                actuator = term._gain_actuators[group]
                name = "stiffness" if key == "kp" else "damping"
                if getattr(actuator, "is_implicit_model", False):
                    writer = getattr(asset, f"write_joint_{name}_to_sim_index")
                    writer(**{name: values}, joint_ids=global_ids, env_ids=ids)
                elif group in term._native_group_names:
                    write_group_parameter(asset.actuators, group, "drive", key, values, env_ids=ids, joint_ids=cols)
                else:
                    getattr(actuator, name)[ids[:, None], cols] = values

    return mdp2.Event(mdp2.Term(warp=apply, random=True, capturable=False))


def model_event(env, cfg):
    if type(cfg.func) in (mdp.randomize_rigid_body_mass, mdp.randomize_joint_parameters, mdp.randomize_actuator_gains):
        return _property_event(env, cfg)
    if type(cfg.func) is mdp.randomize_rigid_body_material:
        impl = cfg.func._impl
        manager = env.sim.backend_manager
        if manager.shares_materials:
            return None
        ids = wp.from_torch(impl._shape_indices.to(env.device))
        bindings = [
            (impl._friction_binding, impl._static_friction_range),
            (impl._restitution_binding, impl._restitution_range),
            *impl._contact_bindings,
        ]

        def apply(mask, rng):
            for stream, (array, bounds) in enumerate(bindings):
                wp.launch(
                    _material,
                    (env.num_envs, len(ids)),
                    [mask, rng, ids, array, wp.vec2(*bounds), stream],
                    device=env.device,
                )
            manager.add_model_change(ModelFlags.SHAPE_PROPERTIES)
    elif type(cfg.func) is mdp.randomize_rigid_body_com:
        asset = cfg.func.asset
        selected = cfg.params["asset_cfg"].body_ids
        body_mask = _selection(asset.num_bodies, selected, env.device)
        base = None
        out = wp.empty_like(asset.data.body_com_pos_b.warp)
        limits = [(*cfg.params["com_range"].get(k, (0.0, 0.0)), 0.0) for k in ("x", "y", "z")]
        ranges = wp.mat33(*[v for row in limits for v in row])

        def apply(mask, rng):
            nonlocal base
            if base is None:
                base = wp.clone(asset.data.body_com_pos_b.warp)
            wp.launch(_com, out.shape, [mask, rng, base, ranges, out], device=env.device)
            asset.set_coms_mask(coms=out, body_mask=body_mask, env_mask=mask)
    else:
        return None
    return mdp2.Event(mdp2.Term(warp=apply, random=True, capturable=False))
