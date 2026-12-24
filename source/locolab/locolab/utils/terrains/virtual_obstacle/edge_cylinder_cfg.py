from __future__ import annotations

import math
from dataclasses import MISSING
from typing import TYPE_CHECKING, Literal

import isaaclab.sim as sim_utils
from isaaclab.markers import VisualizationMarkersCfg
from isaaclab.sensors import patterns
from isaaclab.utils import configclass

from .edge_cylinder import (
    GreedyconcatEdgeCylinder,
    PluckerEdgeCylinder,
    RansacEdgeCylinder,
    RayEdgeCylinder,
)
from .virtual_obstacle_base import VirtualObstacleCfg


@configclass
class EdgeCylinderCfg(VirtualObstacleCfg):
    """The class to use for the edge cylinder detector."""

    class_type: type = MISSING
    """The class to use for the edge detector."""
    angle_threshold: float = 70.0
    """The angle threshold to consider an edge as sharp."""

    min_upward_normal_z: float | None = 0.35
    """Keep a sharp edge only when it bounds an upward face and the other face lies below that plane.

    ``normal.z`` above this value marks the walkable face. Lips of boxes, stairs, and
    gaps stay. Bottoms, vertical corners, and the foot of a wall do not.
    ``None`` keeps every sharp edge.
    """

    cylinder_radius: float = 0.2
    """The radius of the edge cylinder, which is used to treat the edge cylinders as a virtual obstacle."""
    num_grid_cells: int = 64**3
    """Spatial hash budget for runtime penetration queries.

    Generation is once per terrain import; rollout cost scales with cylinders per occupied cell.
    ``64**3`` is a better default for large concatenated parkour maps than a 2D-like ``64**2`` grid.
    """

    # Boundary filtering
    terrain_size: tuple[float, float] | None = None
    """The size of the terrain (x, y). If provided, edges near terrain boundary will be filtered."""

    boundary_margin: float = 2.0
    """The margin from terrain boundary within which edges are filtered out."""

    max_edge_direction_z_ratio: float | None = None
    """Only keep sharp edges whose direction has at most this much z component.

    The ratio is ``abs(dz) / edge_length``. Set to a small value such as 0.2 to keep
    horizontal or near-horizontal virtual obstacles and discard vertical edges. If None,
    edge direction is not filtered.
    """

    visualizer: VisualizationMarkersCfg = VisualizationMarkersCfg(
        prim_path="/Visuals/edgeMarkers",
        markers={
            "cylinder": sim_utils.CylinderCfg(
                radius=1,
                height=1,
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.1, 0.1), opacity=0.4),
            )
        },
    )


@configclass
class PluckerEdgeCylinderCfg(EdgeCylinderCfg):
    """Configuration for the plucker edge cylinder generator."""

    class_type: type = PluckerEdgeCylinder
    """The class to use for the sharp edge detector."""


@configclass
class RansacEdgeCylinderCfg(EdgeCylinderCfg):
    """The class to use for the ransac edge cylinder generator."""

    class_type: type = RansacEdgeCylinder

    max_iter: int = 500
    """The maximum number of iterations."""

    point_distance_threshold: float = 0.04
    """The distance threshold to consider a point as an inlier."""

    min_points: int = 5
    """The minimum number of points required to fit."""

    cluster_eps: float = 0.08
    """The maximum distance between points in a cluster."""


@configclass
class GreedyconcatEdgeCylinderCfg(EdgeCylinderCfg):
    """The class to use for the greedy-concat edge cylinder generator."""

    class_type: type = GreedyconcatEdgeCylinder

    num_grid_cells: int = 256**3
    """Use 256 cells along the longest axis to reduce candidate cylinders per query on large maps."""

    adjacent_angle_threshold: float = 30.0
    """The angle threshold to consider two edges as adjacent."""

    point_distance_threshold: float = 0.06
    """The distance threshold to consider a point as an inlier."""

    min_points: int = 5
    """The minimum number of points in one line."""


@configclass
class RayEdgeCylinderCfg(VirtualObstacleCfg):
    """The class to use for the ray-based edge cylinder generator."""

    class_type: type = RayEdgeCylinder

    cylinder_radius: float = 0.2
    """The radius of the edge cylinder, which is used to treat the edge cylinders as a virtual obstacle."""
    num_grid_cells: int = 64**3
    """The number of grid cells to use for spatial partitioning of the edge cylinders.
    Usually the power of 2, e.g., 64^3 = 262144.
    """
    max_iter: int = 500
    """The maximum number of iterations."""

    point_distance_threshold: float = 0.005
    """The distance threshold to consider a point as an inlier."""

    min_points: int = 15
    """The minimum number of points required to fit."""

    cluster_eps: float = 0.08
    """The maximum distance between points in a cluster."""

    ray_pattern: patterns.GridPatternCfg = patterns.GridPatternCfg(
        resolution=0.01,
        size=[6, 6],
        direction=(0.0, 0.0, -1.0),
    )
    """The pattern to use for ray sampling."""

    ray_offset_pos: list[float] = [0.0, 0.0, 1.0]
    """The offset position of the rays."""

    ray_rotate_axes: list[list[float]] = [
        [1.0, 1.0, 0.0],
        [-1.0, 1.0, 0.0],
        [1.0, -1.0, 0.0],
        [-1.0, -1.0, 0.0],
    ]

    ray_rotate_angle: list[float] = [math.pi * 0.25, math.pi * 0.25, math.pi * 0.25, math.pi * 0.25]
    """The axes and angles to rotate the rays."""

    max_ray_depth: float = 8.0
    """The maximum depth of the rays to sample."""

    depth_canny_thresholds: list[float] = [250, 300]
    """The thresholds for the Canny edge detector to detect edges in the depth image."""

    normal_canny_thresholds: list[float] = [80, 250]
    """The thresholds for the Canny edge detector to detect edges in the normal image."""

    cutoff_z_height: float = 0.1
    """The height threshold to filter out rays that are too close to the ground."""

    visualizer: VisualizationMarkersCfg = VisualizationMarkersCfg(
        prim_path="/Visuals/edgeMarkers",
        markers={
            "cylinder": sim_utils.CylinderCfg(
                radius=1,
                height=1,
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.0, 0.0, 0.9), opacity=0.4),
            )
        },
    )

    points_visualizer: VisualizationMarkersCfg = VisualizationMarkersCfg(
        prim_path="/Visuals/edgePoints",
        markers={
            "sphere": sim_utils.SphereCfg(
                radius=0.01,
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.0, 0.5, 0.5)),
            ),
        },
    )
