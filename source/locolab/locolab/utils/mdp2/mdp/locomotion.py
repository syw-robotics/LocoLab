"""Per-world locomotion terms for computations specific to LocoLab."""

import warp as wp
from isaaclab_experimental import mdp2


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


@wp.func
def applied_torque_limits(
    world: int,
    applied_effort: wp.array2d(dtype=float),
    computed_effort: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(joint_ids.shape[0]):
        j = joint_ids[k]
        total += wp.abs(applied_effort[world, j] - computed_effort[world, j])
    return total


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
def illegal_contact(
    world: int, net_forces_w_history: wp.array3d(dtype=wp.vec3), sensor_ids: wp.array(dtype=int), threshold: float
):
    for k in range(sensor_ids.shape[0]):  # noqa: SIM110 - Warp kernels require an explicit loop.
        if _contact(world, net_forces_w_history, sensor_ids[k], threshold):
            return True
    return False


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


action_smoothness = mdp2.Term(warp=_smoothness, state={"older": mdp2.State(("worlds", "actions"))})


@wp.kernel
def _filter_contacts(history: wp.array4d(dtype=wp.vec3), threshold: float, hits: wp.array2d(dtype=int)):
    world, h, body, other = wp.tid()
    if wp.length(history[world, h, body, other]) > threshold:
        wp.atomic_max(hits, world, h, 1)


@wp.kernel
def _count_contacts(hits: wp.array2d(dtype=int), out: wp.array(dtype=float)):
    world = wp.tid()
    for h in range(hits.shape[1]):
        out[world] += float(hits[world, h])


def self_collision(env, cfg):
    sensors = [env.scene[name] for name in cfg.params["sensor_names"]]
    histories = [s.data.normal_force_matrix_w_history for s in sensors]
    buffers = [(h.warp, wp.zeros(h.shape[:2], dtype=int, device=env.device)) for h in histories if h is not None]
    threshold = cfg.params.get("force_threshold", 10.0)

    def compute(out):
        out.zero_()
        for history, hits in buffers:
            hits.zero_()
            wp.launch(_filter_contacts, history.shape, [history, threshold, hits], device=env.device)
            wp.launch(_count_contacts, env.num_envs, [hits, out], device=env.device)

    return mdp2.Term(warp=compute)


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


@wp.func
def wheel_contact_pattern(
    world: int,
    command: wp.array2d(dtype=float),
    current_contact_time: wp.array2d(dtype=float),
    current_air_time: wp.array2d(dtype=float),
    last_air_time: wp.array2d(dtype=float),
    sensor_ids: wp.array(dtype=int),
    contact_window: float,
):
    demand = wp.min((wp.abs(command[world, 1]) + 0.20 * wp.abs(command[world, 2])) / 0.30, 1.0)
    steps, swing, airborne = float(0), float(0), float(0)
    for k in range(sensor_ids.shape[0]):
        j = sensor_ids[k]
        contact = current_contact_time[world, j]
        if contact > 0.0 and contact < contact_window:
            steps += wp.clamp(last_air_time[world, j] - 0.07, 0.0, 0.17)
        air = current_air_time[world, j]
        if air > 0.04:
            airborne += 1.0
        swing += wp.min(air / 0.07, 1.0) * wp.clamp((0.28 - air) / 0.10, 0.0, 1.0)
    stepping = steps + 0.10 * (swing - wp.max(airborne - 2.0, 0.0))
    return demand * stepping - 0.025 * (1.0 - demand) * airborne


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


@wp.func
def feet_flight(world: int, current_contact_time: wp.array2d(dtype=float), sensor_ids: wp.array(dtype=int)):
    for k in range(sensor_ids.shape[0]):
        if current_contact_time[world, sensor_ids[k]] > 0.0:
            return 0.0
    return 1.0


@wp.func
def feet_stumble(world: int, net_forces_w: wp.array2d(dtype=wp.vec3), sensor_ids: wp.array(dtype=int)):
    for k in range(sensor_ids.shape[0]):
        f = net_forces_w[world, sensor_ids[k]]
        if wp.length(wp.vec2(f[0], f[1])) > 4.0 * wp.abs(f[2]):
            return 1.0
    return 0.0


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


@wp.func
def body_lin_vel_z_w_l2(
    world: int, body_com_vel_w: wp.array2d(dtype=wp.spatial_vector), body_ids: wp.array(dtype=int)
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        v = body_com_vel_w[world, body_ids[k]]
        total += v[2] * v[2]
    return total


@wp.func
def body_ang_vel_xy_w_l2(
    world: int, body_com_vel_w: wp.array2d(dtype=wp.spatial_vector), body_ids: wp.array(dtype=int)
):
    total = float(0)
    for k in range(body_ids.shape[0]):
        v = body_com_vel_w[world, body_ids[k]]
        total += v[3] * v[3] + v[4] * v[4]
    return total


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


@wp.func
def terrain_out_of_bounds(world: int, root_link_pose_w: wp.array(dtype=wp.transform), x_limit: float, y_limit: float):
    pos = wp.transform_get_translation(root_link_pose_w[world])
    return wp.abs(pos[0]) > x_limit or wp.abs(pos[1]) > y_limit


@wp.func
def scanned_height(
    world: int,
    root_link_pose_w: wp.array(dtype=wp.transform),
    rays: wp.array2d(dtype=wp.vec3),
    indices: wp.array(dtype=int),
    target_height: float,
):
    total = float(0)
    for k in range(indices.shape[0]):
        total += wp.clamp(rays[world, indices[k]][2], -10.0, 10.0)
    error = wp.transform_get_translation(root_link_pose_w[world])[2] - (target_height + total / float(indices.shape[0]))
    return error * error
