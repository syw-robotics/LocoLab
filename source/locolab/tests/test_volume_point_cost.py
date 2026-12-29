"""Control-step penetration must agree with the materialized sensor across grid cells."""

from types import SimpleNamespace

import numpy as np
import pytest
import torch
import warp as wp
from locolab.utils.mdp2.sensors.volume_points import ControlStepVolumePoints
from locolab.utils.terrains.virtual_obstacle import GreedyconcatEdgeCylinderCfg
from locolab.utils.warp.cylinder import CylinderSpatialGrid


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Newton CUDA sensor")
@pytest.mark.parametrize("count", [4, 73, 1031])
def test_control_step_penetration(count):
    device = "cuda:0"
    cfg = GreedyconcatEdgeCylinderCfg()
    edges = cfg.class_type(cfg)
    edges.cylinders = CylinderSpatialGrid(
        np.array([[0, -1, 0, 0, 1, 0, r] for r in (0.05, 0.075)], dtype=np.float32), 32**3, device
    )
    # Both link origins lie outside the grid. Rotating the first pattern by pi puts
    # both sets of points 0.025 m from the axis of the two overlapping cylinders.
    poses = torch.zeros(3, 3, 7, device=device)
    poses[:, 2, 0] = 0.9
    poses[:, 2, 5] = 1
    poses[:, 0, 0] = -0.85
    poses[:, 0, 6] = 1
    poses[2, :, 2] = 1
    velocities = torch.zeros(3, 3, 6, device=device)
    velocities[:, 2, 5] = 3
    data = SimpleNamespace(
        body_link_pose_w=SimpleNamespace(torch=poses, warp=wp.from_torch(poses, dtype=wp.transform)),
        body_com_vel_w=SimpleNamespace(torch=velocities, warp=wp.from_torch(velocities, dtype=wp.spatial_vector)),
    )
    sensor = ControlStepVolumePoints.__new__(ControlStepVolumePoints)
    sensor._clear_callbacks = lambda: None
    sensor._device = device
    sensor._num_envs = 3
    sensor._num_bodies = 2
    sensor._body_physx_view = None
    sensor._articulation = SimpleNamespace(data=data)
    sensor._body_ids = torch.tensor([2, 0], device=device)
    sensor._volume_points_pattern = torch.tensor([[0.875, 0, 0]], device=device).repeat(count, 1)
    sensor.penetration_cost = torch.zeros(3, device=device)
    sensor._virtual_obstacles = {}
    sensor.register_virtual_obstacles({"edges": edges}, torch.tensor([True, False, True]))

    with wp.ScopedStream(wp.stream_from_torch(torch.cuda.current_stream())):
        sensor.update_penetration_cost(1.0)
        assert "_data" not in vars(sensor)
        expected = torch.tensor([count * 0.05 * (3 * 0.875 + 1 + 2e-6), 0, 0], device=device)
        torch.testing.assert_close(sensor.penetration_cost, expected)
        # A second obstacle activates the generic path. Duplicate hits must not add up.
        sensor._virtual_obstacles["duplicate"] = edges
        sensor.update_penetration_cost(1.0)
        torch.testing.assert_close(sensor.penetration_cost, expected)
        sensor.set_enabled_env_mask(torch.zeros(3, dtype=torch.bool))
        sensor.update_penetration_cost(1.0)
        assert not sensor.penetration_cost.any()
