# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from collections import defaultdict
from itertools import product

import numpy as np
import torch
import warp as wp

from .kernels import (
    launch_warp_on_torch_stream,
    points_penetrate_cylinder_kernel,
    points_penetrate_cylinder_selected_kernel,
)


class CylinderSpatialGrid:
    """Index static cylinders by the cells touched by their radius-expanded bounds."""

    def __init__(
        self,
        cylinders: torch.Tensor | np.ndarray,
        num_grid_cells: int = 64**3,
        device: str | torch.device = "cuda",
    ):
        """
        ## Args:
            cylinders: A tensor or numpy array of shape (M, 7) where M is the number of cylinders.
                Each cylinder is defined by its start point (x1, y1, z1), end point (x2, y2, z2), and radius (r).
            num_grid_cells: The cube root sets the longest axis resolution.
                Shorter axes scale with their physical extent.
        """
        self.cylinders_np = cylinders if isinstance(cylinders, np.ndarray) else cylinders.cpu().numpy()
        assert (
            self.cylinders_np.shape[1] == 7
        ), "Cylinders should be of shape (M, 7) where M is the number of cylinders."
        self.num_grid_cells = num_grid_cells
        self.device = device

        self.num_cylinders = self.cylinders_np.shape[0]

        self._compute_bounding_box()
        self._create_grid()

    def _compute_bounding_box(self):
        xyz = np.concatenate([self.cylinders_np[:, :3], self.cylinders_np[:, 3:6]], axis=0)
        r_max = self.cylinders_np[:, 6].max()
        bbox_min = xyz.min(axis=0) - r_max  # (3,)
        bbox_max = xyz.max(axis=0) + r_max  # (3,)
        extent = bbox_max - bbox_min  # (3,)

        # Adaptive grid resolution per axis
        scale = extent / extent.max()
        res_f = scale * (self.num_grid_cells ** (1 / 3))
        grid_res = np.maximum(np.round(res_f), 1).astype(int)  # (3,)

        self.grid_res = grid_res
        self.total_num_cells = np.prod(grid_res)
        self.cell_size = extent / grid_res  # (3,)
        self.bbox_min = bbox_min
        self.bbox_max = bbox_max

    def get_flat_grid_idx(self, ix, iy, iz):
        """Return the row-major cell index, or -1 outside the grid."""
        nx, ny, nz = self.grid_res
        if not (0 <= ix < nx and 0 <= iy < ny and 0 <= iz < nz):
            return -1
        return (ix * ny + iy) * nz + iz

    def _create_grid(self):
        # Register the full bounds so a query needs only the cell containing its point.
        grid = defaultdict(list)
        for idx, cylinder in enumerate(self.cylinders_np):
            start, end, radius = cylinder[:3], cylinder[3:6], cylinder[6]
            lower = np.minimum(start, end) - radius
            upper = np.maximum(start, end) + radius
            first = np.floor((lower - self.bbox_min) / self.cell_size).astype(int)
            last = np.floor((upper - self.bbox_min) / self.cell_size).astype(int)
            axes = [range(lo, hi + 1) for lo, hi in zip(first, last)]
            for cell in product(*axes):
                index = self.get_flat_grid_idx(*cell)
                if index >= 0:
                    grid[index].append(idx)

        # CSR layout: cell i owns cell_indices[cell_offsets[i]:cell_offsets[i + 1]].
        self.cell_offsets = np.zeros(self.total_num_cells + 1, dtype=np.int32)
        # Only visit occupied cells. Keep cylinder order within each cell for equal-depth hits.
        self.cell_indices = []
        for i in sorted(grid):
            self.cell_offsets[i + 1] = len(grid[i])
            self.cell_indices.extend(grid[i])
        np.cumsum(self.cell_offsets, out=self.cell_offsets)
        self.cell_indices = np.array(self.cell_indices, dtype=np.int32)

        # Normalize device to string format for Warp
        wp_device = str(self.device) if isinstance(self.device, torch.device) else self.device

        self.cell_offsets_wp = wp.array(self.cell_offsets, dtype=wp.int32, device=wp_device)
        self.cell_indices_wp = wp.array(self.cell_indices, dtype=wp.int32, device=wp_device)
        self.cell_size_wp = wp.vec3(*self.cell_size)
        self.bbox_min_wp = wp.vec3(*self.bbox_min)
        self.grid_res_wp = wp.vec3i(*self.grid_res)
        self.cylinder_start_wp = wp.array(self.cylinders_np[:, :3], dtype=wp.vec3, device=wp_device)
        self.cylinder_end_wp = wp.array(self.cylinders_np[:, 3:6], dtype=wp.vec3, device=wp_device)
        self.cylinder_thickness_wp = wp.array(self.cylinders_np[:, 6], dtype=wp.float32, device=wp_device)
        self._offset_buf: torch.Tensor | None = None

    def get_points_penetration_offset(self, points: torch.Tensor, out: torch.Tensor | None = None) -> torch.Tensor:
        """Compute the penetration offset of points into cylinders in the grid.

        When ``out`` is set it is not cleared. A hit replaces the stored offset only when its
        depth is larger, so repeated calls keep the deepest obstacle.

        ## Args:
            points: A tensor of shape (N, 3) where N is the number of points.
            out: Optional (N, 3) buffer. Cleared internal storage is used when omitted.

        ## Returns:
            A tensor of shape (N, 3) containing the maximum penetration offset for each point.
        """
        assert points.ndim == 2 and points.shape[1] == 3, "Points should be of shape (N, 3)."
        num_points = points.shape[0]
        if num_points == 0:
            if out is None:
                return torch.zeros(0, 3, device=points.device, dtype=points.dtype)
            return out

        points = points.contiguous()
        penetration_offset = self._penetration_output(num_points, points.device, points.dtype, out)
        points_wp = wp.from_torch(points, dtype=wp.vec3)
        offset_wp = wp.from_torch(penetration_offset, dtype=wp.vec3)
        launch_warp_on_torch_stream(
            points_penetrate_cylinder_kernel,
            dim=num_points,
            inputs=[points_wp, *self.kernel_args(), offset_wp],
            device=points.device,
        )
        return penetration_offset

    def accumulate_selected_penetration(
        self,
        points: torch.Tensor,
        out: torch.Tensor,
        env_ids: torch.Tensor,
        num_bodies: int,
        num_points: int,
    ) -> None:
        """Merge this grid into ``out`` for ``env_ids`` only.

        ``points`` and ``out`` have shape ``(num_envs, num_bodies, num_points, 3)`` and stay in
        place. ``out`` for the selected environments must already be zero, or hold a deeper hit
        from a previous obstacle.
        """
        if env_ids.numel() == 0 or num_bodies == 0 or num_points == 0:
            return
        if not points.is_contiguous() or not out.is_contiguous():
            raise ValueError("points and out must be contiguous.")

        env_ids = env_ids.to(device=points.device, dtype=torch.int32).reshape(-1)
        num_queries = int(env_ids.shape[0]) * num_bodies * num_points
        env_ids_wp = wp.from_torch(env_ids, dtype=wp.int32)
        points_wp = wp.from_torch(points.reshape(-1, 3), dtype=wp.vec3)
        offset_wp = wp.from_torch(out.reshape(-1, 3), dtype=wp.vec3)
        launch_warp_on_torch_stream(
            points_penetrate_cylinder_selected_kernel,
            dim=num_queries,
            inputs=[
                env_ids_wp,
                num_bodies,
                num_points,
                points_wp,
                *self.kernel_args(),
                offset_wp,
            ],
            device=points.device,
        )

    def kernel_args(self) -> list:
        """Grid fields in the order expected by the shared Warp penetration query."""
        return [
            self.cylinder_start_wp,
            self.cylinder_end_wp,
            self.cylinder_thickness_wp,
            self.cell_offsets_wp,
            self.cell_indices_wp,
            self.grid_res_wp,
            self.bbox_min_wp,
            self.cell_size_wp,
        ]

    def _penetration_output(
        self,
        num_points: int,
        device: torch.device,
        dtype: torch.dtype,
        out: torch.Tensor | None,
    ) -> torch.Tensor:
        """Buffer the kernel writes. Omitted ``out`` uses cleared internal storage."""
        if out is None:
            return self._zeroed_offset_buf(num_points, device, dtype)
        if out.shape != (num_points, 3):
            raise ValueError(f"Expected out shape {(num_points, 3)}, got {tuple(out.shape)}.")
        if not out.is_contiguous():
            raise ValueError("out must be contiguous; the kernel writes it in place.")
        return out

    def _zeroed_offset_buf(self, num_points: int, device: torch.device, dtype: torch.dtype) -> torch.Tensor:
        offset_buf = self._offset_buf
        if (
            offset_buf is None
            or offset_buf.shape[0] < num_points
            or offset_buf.device != device
            or offset_buf.dtype != dtype
        ):
            offset_buf = torch.zeros(num_points, 3, device=device, dtype=dtype)
            self._offset_buf = offset_buf
        else:
            offset_buf[:num_points].zero_()
        return offset_buf[:num_points]
