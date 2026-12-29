"""Warp rewards for locomotion tasks."""

import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native

from locolab.utils.mdp2.conversion import _ids
from locolab.utils.mdp2.mdp.rewards import NATIVE_REWARDS
from locolab.utils.mdp2.registry import _TERMS, warp_for

from ..mdp import rewards

# These manager rewards use the same units, frames and reductions as Isaac Lab.
for name in NATIVE_REWARDS:
    _TERMS[getattr(rewards, name)] = getattr(native, name)


@warp_for(rewards.joint_power_l1)
@wp.func
def joint_power_l1(
    world: int,
    joint_vel: wp.array2d(dtype=float),
    applied_effort: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(joint_ids.shape[0]):
        j = joint_ids[k]
        total += wp.abs(joint_vel[world, j] * applied_effort[world, j])
    return total


@warp_for(rewards.joint_deviation_l2)
@wp.func
def joint_deviation_l2(
    world: int,
    joint_pos: wp.array2d(dtype=float),
    default_joint_pos: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(joint_ids.shape[0]):
        j = joint_ids[k]
        d = joint_pos[world, j] - default_joint_pos[world, j]
        total += d * d
    return total


@warp_for(rewards.stand_still)
@wp.func
def stand_still(
    world: int,
    joint_pos: wp.array2d(dtype=float),
    default_joint_pos: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
    standing: wp.array(dtype=bool),
):
    if not standing[world]:
        return 0.0
    return wp.sqrt(joint_deviation_l2(world, joint_pos, default_joint_pos, joint_ids))


@warp_for(rewards.feet_air_time)
@wp.func
def feet_air_time(
    world: int,
    current_contact_time: wp.array2d(dtype=float),
    last_air_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    standing: wp.array(dtype=bool),
    threshold: float,
    contact_window: float,
):
    total = float(0)
    if not standing[world]:
        for k in range(sensor_ids.shape[0]):
            foot = sensor_ids[k]
            t = current_contact_time[world, foot]
            if t > 0.0 and t < contact_window:
                total += last_air_time[world, foot] - threshold
    return total


@warp_for(rewards.feet_soft_landing)
@wp.func
def feet_soft_landing(
    world: int,
    body_link_pose_w: wp.array2d(dtype=wp.transform),
    body_com_vel_w: wp.array2d(dtype=wp.spatial_vector),
    body_ids: wp.array(dtype=int),
    height_threshold: float,
    max_descent_speed: float,
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        j = body_ids[k]
        if wp.transform_get_translation(body_link_pose_w[world, j])[2] < height_threshold:
            excess_speed = wp.max(-body_com_vel_w[world, j][2] - max_descent_speed, 0.0)
            total += excess_speed * excess_speed
    return total


@warp_for(rewards.feet_clearance_flat)
@wp.func
def feet_clearance_flat(
    world: int,
    body_link_pose_w: wp.array2d(dtype=wp.transform),
    body_com_vel_w: wp.array2d(dtype=wp.spatial_vector),
    body_ids: wp.array(dtype=int),
    std: float,
    target_height: float,
    tanh_mult: float,
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        j = body_ids[k]
        d = wp.max(target_height - wp.transform_get_translation(body_link_pose_w[world, j])[2], 0.0)
        v = body_com_vel_w[world, j]
        total += d * d * wp.tanh(tanh_mult * wp.length(wp.vec2(v[0], v[1])))
    return wp.exp(-total / std)


@wp.func
def _contact(world: int, history: wp.array3d(dtype=wp.vec3), body: int, threshold: float):
    for h in range(history.shape[1]):  # noqa: SIM110 - Warp kernels require an explicit loop.
        if wp.length(history[world, h, body]) > threshold:
            return True
    return False


@warp_for(rewards.feet_slide)
@wp.func
def feet_slide(
    world: int,
    net_forces_w_history: wp.array3d(dtype=wp.vec3),
    body_com_vel_w: wp.array2d(dtype=wp.spatial_vector),
    body_ids: wp.array(dtype=int),
    sensor_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        if _contact(world, net_forces_w_history, sensor_ids[k], 1.0):
            v = body_com_vel_w[world, body_ids[k]]
            total += wp.length(wp.vec2(v[0], v[1]))
    return total


@warp_for(rewards.undesired_contacts)
@wp.func
def undesired_contacts(
    world: int, net_forces_w_history: wp.array3d(dtype=wp.vec3), sensor_ids: wp.array(dtype=int), threshold: float
):
    total = float(0)
    for k in range(sensor_ids.shape[0]):
        if _contact(world, net_forces_w_history, sensor_ids[k], threshold):
            total += 1.0
    return total


@wp.func
def _smoothness(
    world: int,
    actions: wp.array2d(dtype=float),
    previous: wp.array2d(dtype=float),
    older: wp.array2d(dtype=float),
    length: wp.array(dtype=int),
):
    total = float(0)
    for j in range(actions.shape[1]):
        d = actions[world, j] + older[world, j] - 2.0 * previous[world, j]
        total += d * d
        older[world, j] = previous[world, j]
    return wp.where(length[world] < 3, 0.0, total)


_TERMS[rewards.action_smoothness_l2] = mdp2.Term(warp=_smoothness, state={"older": mdp2.State(("worlds", "actions"))})


@warp_for(rewards.track_planar_velocity)
@wp.func
def track_planar_velocity(
    world: int,
    command: wp.array2d(dtype=float),
    root_link_pose_w: wp.array(dtype=wp.transform),
    root_com_vel_w: wp.array(dtype=wp.spatial_vector),
    scale: float,
):
    rotation = wp.transform_get_rotation(root_link_pose_w[world])
    velocity = wp.quat_rotate_inv(rotation, wp.spatial_top(root_com_vel_w[world]))
    x = wp.abs(command[world, 0] - velocity[0])
    y = wp.abs(command[world, 1] - velocity[1])
    drift = wp.max(1.0 - wp.abs(command[world, 0]) / 0.25, 0.0) * wp.min(x, 0.40)
    return 0.4 / (1.0 + (x / scale) * (x / scale)) + 0.6 * wp.exp(-y / scale) - 1.8 * drift


@warp_for(rewards.wheel_contact_pattern)
@wp.func
def wheel_contact_pattern(
    world: int,
    command: wp.array2d(dtype=float),
    current_contact_time: wp.array2d(dtype=float),
    current_air_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
):
    demand = wp.min((wp.abs(command[world, 1]) + 0.20 * wp.abs(command[world, 2])) / 0.10, 1.0)
    shortest, longest, airborne = 0.28, 0.0, 0.0
    stance = wp.vec4i()
    for k in range(4):
        j = sensor_ids[k]
        contact = current_contact_time[world, j]
        air = current_air_time[world, j]
        stance[k] = int(contact > 0.0)
        shortest = wp.min(shortest, air + contact)
        longest = wp.max(longest, air + contact)
        if air > 0.04:
            airborne += 1.0
    fr, fl, rr, rl = stance[0], stance[1], stance[2], stance[3]
    diagonal = fr == rl and fl == rr and fr != fl
    trot = wp.min(shortest / 0.07, 1.0) * wp.clamp((0.28 - longest) / 0.10, 0.0, 1.0) if diagonal else 0.0
    return demand * trot - 0.10 * (1.0 - demand) * airborne


@warp_for(rewards.wheel_lateral_slip)
@wp.func
def wheel_lateral_slip(
    world: int,
    body_link_pose_w: wp.array2d(dtype=wp.transform),
    body_com_vel_w: wp.array2d(dtype=wp.spatial_vector),
    current_contact_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    body_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(sensor_ids.shape[0]):
        if current_contact_time[world, sensor_ids[k]] > 0.0:
            body = body_ids[k]
            rotation = wp.transform_get_rotation(body_link_pose_w[world, body])
            axle = wp.quat_rotate(rotation, wp.vec3(0.0, 1.0, 0.0))
            slip = wp.dot(wp.spatial_top(body_com_vel_w[world, body]), axle)
            total += slip * slip
    return total


@warp_for(rewards.feet_standing_contact)
@wp.func
def feet_standing_contact(
    world: int,
    current_contact_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    standing: wp.array(dtype=bool),
):
    total = float(0)
    if standing[world]:
        for k in range(sensor_ids.shape[0]):
            if current_contact_time[world, sensor_ids[k]] <= 0.0:
                total += 1.0
    return total


@warp_for(rewards.feet_flight)
@wp.func
def feet_flight(world: int, current_contact_time: wp.array2d(dtype=float), sensor_ids: wp.array(dtype=int)):
    for k in range(sensor_ids.shape[0]):
        if current_contact_time[world, sensor_ids[k]] > 0.0:
            return 0.0
    return 1.0


@warp_for(rewards.feet_stumble)
@wp.func
def feet_stumble(world: int, net_forces_w: wp.array2d(dtype=wp.vec3), sensor_ids: wp.array(dtype=int)):
    for k in range(sensor_ids.shape[0]):
        f = net_forces_w[world, sensor_ids[k]]
        if wp.length(wp.vec2(f[0], f[1])) > 4.0 * wp.abs(f[2]):
            return 1.0
    return 0.0


@warp_for(rewards.feet_air_time_variance)
@wp.func
def feet_air_time_variance(
    world: int,
    last_air_time: wp.array2d(dtype=float),
    last_contact_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
):
    n = sensor_ids.shape[0]
    avg = wp.vec2()
    m2 = wp.vec2()
    for k in range(n):
        j = sensor_ids[k]
        val = wp.vec2(wp.min(last_air_time[world, j], 0.5), wp.min(last_contact_time[world, j], 0.5))
        delta = val - avg
        avg += delta / float(k + 1)
        m2 += wp.cw_mul(delta, val - avg)
    return (m2[0] + m2[1]) / float(n - 1)


@warp_for(rewards.feet_short_swing)
@wp.func
def feet_short_swing(
    world: int,
    current_contact_time: wp.array2d(dtype=float),
    last_contact_time: wp.array2d(dtype=float),
    last_air_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    standing: wp.array(dtype=bool),
    command: wp.array2d(dtype=float),
    min_air_time: float,
    contact_window: float,
):
    total = float(0)
    if not standing[world]:
        for k in range(sensor_ids.shape[0]):
            j = sensor_ids[k]
            t = current_contact_time[world, j]
            if t > 0.0 and t < contact_window and last_contact_time[world, j] > 0.0:
                total += wp.max(1.0 - last_air_time[world, j] / min_air_time, 0.0)
    scale = wp.length(wp.vec2(command[world, 0], command[world, 1])) / 0.5 + wp.abs(command[world, 2]) / 1.5
    return total * wp.min(scale, 1.0)


def _gait_params(env, cfg):
    params = {"dt": env.step_dt, "phase_offsets": wp.from_torch(cfg.func._phase_offsets.flatten())}
    if cfg.params.get("command_name") is None:
        params["standing"] = wp.empty(0, dtype=bool, device=env.device)
    return params


@warp_for(rewards.feet_gait, bind_cfg=_gait_params)
@wp.func
def feet_gait(
    world: int,
    current_contact_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    length: wp.array(dtype=int),
    dt: float,
    period: float,
    phase_offsets: wp.array(dtype=float),
    threshold: float,
    standing: wp.array(dtype=bool),
):
    if standing.shape[0] > 0 and standing[world]:
        return 0.0
    phase = (float(length[world]) * dt % period) / period
    for k in range(sensor_ids.shape[0]):
        f = phase + phase_offsets[k]
        if (f - wp.floor(f) < threshold) != (current_contact_time[world, sensor_ids[k]] > 0.0):
            return 0.0
    return float(sensor_ids.shape[0])


@warp_for(rewards.body_lin_vel_z_w_l2)
@wp.func
def body_lin_vel_z_w_l2(world: int, body_com_vel_w: wp.array2d(dtype=wp.spatial_vector), body_ids: wp.array(dtype=int)):
    total = float(0)
    for k in range(body_ids.shape[0]):
        v = body_com_vel_w[world, body_ids[k]]
        total += v[2] * v[2]
    return total


@warp_for(rewards.body_ang_vel_xy_w_l2)
@wp.func
def body_ang_vel_xy_w_l2(
    world: int, body_com_vel_w: wp.array2d(dtype=wp.spatial_vector), body_ids: wp.array(dtype=int)
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        v = body_com_vel_w[world, body_ids[k]]
        total += v[3] * v[3] + v[4] * v[4]
    return total


def _orientation_params(env, params):
    sensor = params.get("sensor_cfg")
    if sensor:
        contacts = env.scene[sensor.name].data.current_contact_time.warp
        contact_ids = _ids(env.scene[sensor.name], sensor, "body", env.device)
    else:
        contacts = wp.empty((0, 0), dtype=float, device=env.device)
        contact_ids = wp.empty(0, dtype=int, device=env.device)
    return {"contacts": contacts, "contact_ids": contact_ids}


@warp_for(rewards.body_flat_orientation_l2, bind=_orientation_params)
@wp.func
def body_flat_orientation_l2(
    world: int,
    body_link_pose_w: wp.array2d(dtype=wp.transform),
    body_ids: wp.array(dtype=int),
    gravity_w: wp.array(dtype=wp.vec3),
    contacts: wp.array2d(dtype=float),
    contact_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        if not contacts.shape[0] or contacts[world, contact_ids[k]] > 0.0:
            q = wp.transform_get_rotation(body_link_pose_w[world, body_ids[k]])
            g = wp.quat_rotate_inv(q, wp.normalize(gravity_w[world]))
            total += g[0] * g[0] + g[1] * g[1]
    return total
