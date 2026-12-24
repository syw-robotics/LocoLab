# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

# Copyright (c) 2022-2025, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

import logging
from typing import TYPE_CHECKING

import numpy as np
import torch
import trimesh

import isaaclab.sim as sim_utils
from isaaclab.markers import VisualizationMarkers
from isaaclab.markers.config import FRAME_MARKER_CFG
from isaaclab.terrains.utils import create_prim_from_mesh
from isaaclab.utils.warp import convert_to_warp_mesh

from .ceiling import build_ceiling_map

if TYPE_CHECKING:
    from .terrain_importer_cfg import TerrainImporterCfg

# import logger
logger = logging.getLogger(__name__)


class TerrainImporter:
    r"""A class to handle terrain meshes and import them into the simulator.

    We assume that a terrain mesh comprises of sub-terrains that are arranged in a grid with
    rows ``num_rows`` and columns ``num_cols``. The terrain origins are the positions of the sub-terrains
    where the robot should be spawned.

    Based on the configuration, the terrain importer handles computing the environment origins from the sub-terrain
    origins. In a typical setup, the number of sub-terrains (:math:`num\_rows \times num\_cols`) is smaller than
    the number of environments (:math:`num\_envs`). In this case, the environment origins are computed by
    sampling the sub-terrain origins.

    If a curriculum is used, it is possible to update the environment origins to terrain origins that correspond
    to a harder difficulty. This is done by calling :func:`update_terrain_levels`. The idea comes from game-based
    curriculum. For example, in a game, the player starts with easy levels and progresses to harder levels.
    """

    terrain_prim_paths: list[str]
    """A list containing the USD prim paths to the imported terrains."""

    terrain_origins: torch.Tensor | None
    """The origins of the sub-terrains in the added terrain mesh. Shape is (num_rows, num_cols, 3).

    If terrain origins is not None, the environment origins are computed based on the terrain origins.
    Otherwise, the environment origins are computed based on the grid spacing.
    """

    env_origins: torch.Tensor
    """The origins of the environments. Shape is (num_envs, 3)."""
    env_terrain_indices: torch.Tensor | None
    """The indices of the sub-terrains for the environments. Shape is (num_envs).

    This is None for grid-based terrain origins (plane, usd, or generator with use_terrain_origins=False).
    It is set to a tensor when using curriculum-based terrain origins (generator with use_terrain_origins=True).
    """

    terrain_origin_indices: torch.Tensor | None
    """Sub-terrain index of each tile, shape (num_rows, num_cols). ``update_env_origins`` does not read this."""

    def __init__(self, cfg: TerrainImporterCfg):
        """Initialize the terrain importer.

        Args:
            cfg: The configuration for the terrain importer.

        Raises:
            ValueError: If input terrain type is not supported.
            ValueError: If terrain type is 'generator' and no configuration provided for ``terrain_generator``.
            ValueError: If terrain type is 'usd' and no configuration provided for ``usd_path``.
            ValueError: If terrain type is 'usd' or 'plane' and no configuration provided for ``env_spacing``.
        """
        # initialize virtual obstacles before calling import_mesh
        self._virtual_obstacles: dict = {}
        virtual_obstacles_cfg = getattr(cfg, "virtual_obstacles", {})
        for name, vo_cfg in virtual_obstacles_cfg.items():
            if vo_cfg is not None:
                self._virtual_obstacles[name] = vo_cfg.class_type(vo_cfg)

        # check that the config is valid
        cfg.validate()
        # store inputs
        self.cfg = cfg
        self.device = sim_utils.SimulationContext.instance().device  # type: ignore

        # create buffers for the terrains
        self.terrain_prim_paths = list()
        self.terrain_origins = None
        self.terrain_mesh = None  # set when cfg.retain_mesh keeps a copy for external viewers
        self.ground_mesh = None
        self.ceiling_map = None
        self.env_origins = None  # assigned later when `configure_env_origins` is called
        self.env_terrain_indices = None  # assigned later when `configure_env_origins` is called
        self.terrain_origin_indices = None  # assigned later when `configure_env_origins` is called
        # private variables
        self._terrain_flat_patches = dict()

        # auto-import the terrain based on the config
        if self.cfg.terrain_type == "generator":
            # check config is provided
            if self.cfg.terrain_generator is None:
                raise ValueError("Input terrain type is 'generator' but no value provided for 'terrain_generator'.")
            # generate the terrain
            terrain_generator = self.cfg.terrain_generator.class_type(
                cfg=self.cfg.terrain_generator, device=self.device
            )
            self.import_mesh("terrain", terrain_generator.terrain_mesh, terrain_generator)
            if getattr(self.cfg, "retain_mesh", False):
                # for viser remote web viewer
                self.terrain_mesh = terrain_generator.terrain_mesh.copy()
            if self.cfg.use_terrain_origins:
                # configure the terrain origins based on the terrain generator
                self.configure_env_origins(terrain_generator.terrain_origins, terrain_generator.terrain_indices)
            else:
                self.configure_env_origins()
            # refer to the flat patches
            self._terrain_flat_patches = terrain_generator.flat_patches
        elif self.cfg.terrain_type == "usd":
            # check if config is provided
            if self.cfg.usd_path is None:
                raise ValueError("Input terrain type is 'usd' but no value provided for 'usd_path'.")
            # import the terrain
            self.import_usd("terrain", self.cfg.usd_path)
            # configure the origins in a grid
            self.configure_env_origins()
        elif self.cfg.terrain_type == "plane":
            # load the plane
            self.import_ground_plane("terrain")
            # configure the origins in a grid
            self.configure_env_origins()
        else:
            raise ValueError(f"Terrain type '{self.cfg.terrain_type}' not available.")

        # set initial state of debug visualization
        self.set_debug_vis(self.cfg.debug_vis)

    """
    Properties.
    """

    @property
    def virtual_obstacles(self) -> dict:
        return self._virtual_obstacles.copy()

    @property
    def has_debug_vis_implementation(self) -> bool:
        """Whether the terrain importer has a debug visualization implemented.

        This always returns True.
        """
        return True

    @property
    def flat_patches(self) -> dict[str, torch.Tensor]:
        """A dictionary containing the sampled valid (flat) patches for the terrain.

        This is only available if the terrain type is 'generator'. For other terrain types, this feature
        is not available and the function returns an empty dictionary.

        Please refer to the :attr:`TerrainGenerator.flat_patches` for more information.
        """
        return self._terrain_flat_patches

    @property
    def terrain_names(self) -> list[str]:
        """A list of names of the imported terrains."""
        return [f"'{path.split('/')[-1]}'" for path in self.terrain_prim_paths]

    """
    Operations - Visibility.
    """

    def set_debug_vis(self, debug_vis: bool) -> bool:
        """Set the debug visualization of the terrain importer.

        Args:
            debug_vis: Whether to visualize the terrain origins.

        Returns:
            Whether the debug visualization was successfully set. False if the terrain
            importer does not support debug visualization.

        Raises:
            RuntimeError: If terrain origins are not configured.
        """
        # create a marker if necessary
        if debug_vis:
            if not hasattr(self, "origin_visualizer"):
                self.origin_visualizer = VisualizationMarkers(
                    cfg=FRAME_MARKER_CFG.replace(prim_path="/Visuals/TerrainOrigin")
                )
                if self.terrain_origins is not None:
                    self.origin_visualizer.visualize(self.terrain_origins.reshape(-1, 3))
                elif self.env_origins is not None:
                    self.origin_visualizer.visualize(self.env_origins.reshape(-1, 3))
                else:
                    raise RuntimeError("Terrain origins are not configured.")
            # set visibility
            self.origin_visualizer.set_visibility(True)
        else:
            if hasattr(self, "origin_visualizer"):
                self.origin_visualizer.set_visibility(False)
        # report success
        return True

    """
    Operations - Import.
    """

    def import_ground_plane(self, name: str, size: tuple[float, float] | None = None):
        """Add a plane to the terrain importer.

        Args:
            name: The name of the imported terrain. This name is used to create the USD prim
                corresponding to the terrain.
            size: The visual size of the plane [m]. If None, extends 50 m beyond each side
                of the environment grid. The collision plane remains infinite.

        Raises:
            ValueError: If a terrain with the same name already exists.
        """
        # create prim path for the terrain
        prim_path = self.cfg.prim_path + f"/{name}"
        # check if key exists
        if prim_path in self.terrain_prim_paths:
            raise ValueError(
                f"A terrain with the name '{name}' already exists. Existing terrains: {', '.join(self.terrain_names)}."
            )
        # store the mesh name
        self.terrain_prim_paths.append(prim_path)

        if size is None:
            # Match Isaac Lab: oversized visual triangles lose precision in Newton GL.
            num_rows = int(np.ceil(self.cfg.num_envs / np.sqrt(self.cfg.num_envs)))
            num_cols = int(np.ceil(self.cfg.num_envs / num_rows))
            spacing = self.cfg.env_spacing or 0.0
            size = ((num_rows - 1) * spacing + 100.0, (num_cols - 1) * spacing + 100.0)

        # obtain ground plane color from the configured visual material
        color = None
        if self.cfg.visual_material is not None:
            material = self.cfg.visual_material.to_dict()
            if "diffuse_color" in material:
                color = material["diffuse_color"]
            else:
                logger.warning(
                    "Visual material specified for ground plane but no diffuse color found."
                    " Preserving the ground plane's authored material."
                )

        # Use Isaac Lab's default checker asset so the spawner scales UVs with the plane.
        ground_plane_cfg = sim_utils.GroundPlaneCfg(
            physics_material=self.cfg.physics_material,
            size=size,
            color=color,
        )
        ground_plane_cfg.func(prim_path, ground_plane_cfg)

        # Run python source/locolab/locolab/assets/terrains/checker_ground/checker_editor.py and save in the browser.
        # Uncomment the block below to use the local checker texture on Isaac Lab's default plane.
        # from pathlib import Path
        # from pxr import Sdf
        # from isaaclab.sim import get_current_stage
        #
        # checker = Path(__file__).resolve().parents[2] / "assets/terrains/checker_ground"
        # texture = checker / "Materials/Textures/default_ground_plane_albedo.png"
        # shader = get_current_stage().GetPrimAtPath(f"{prim_path}/Looks/theGrid/Shader")
        # shader.GetAttribute("inputs:diffuse_texture").Set(Sdf.AssetPath(str(texture)))

    def import_mesh(self, name: str, mesh: trimesh.Trimesh, terrain_generator=None):
        """Import a mesh into the simulator.

        The mesh is imported into the simulator under the prim path ``cfg.prim_path/{key}``. The created path
        contains the mesh as a :class:`pxr.UsdGeom` instance along with visual or physics material prims.

        Args:
            name: The name of the imported terrain. This name is used to create the USD prim
                corresponding to the terrain.
            mesh: The mesh to import.
            terrain_generator: Optional terrain generator used to filter virtual obstacles by
                sub-terrain name or local mesh region.

        Raises:
            ValueError: If a terrain with the same name already exists.
        """
        # generate virtual obstacles from the mesh (optionally filtered by terrain name)
        for vo_name, virtual_obstacle in self._virtual_obstacles.items():
            vo_mesh = self._build_virtual_obstacle_mesh(vo_name, virtual_obstacle, mesh, terrain_generator)
            if vo_mesh is None:
                continue

            has_xyz_crop = (
                getattr(virtual_obstacle.cfg, "default_mesh_xyz_range", None) is not None
                or bool(getattr(virtual_obstacle.cfg, "terrain_mesh_xyz_ranges", None))
            )
            # Auto-set terrain_size for boundary filtering if not already set.
            # When xyz crops are used, filtering has already happened in each
            # sub-terrain's local frame. Applying a whole-map boundary margin after
            # concatenation removes valid obstacles in the first/last terrain rows.
            if (
                hasattr(virtual_obstacle.cfg, "terrain_size")
                and virtual_obstacle.cfg.terrain_size is None
                and terrain_generator is not None
                and not has_xyz_crop
            ):
                virtual_obstacle.cfg.terrain_size = (
                    terrain_generator.cfg.size[0] * terrain_generator.cfg.num_rows,
                    terrain_generator.cfg.size[1] * terrain_generator.cfg.num_cols,
                )

            virtual_obstacle.generate(vo_mesh, device=self.device)
            if getattr(virtual_obstacle.cfg, "debug_vis", False):
                virtual_obstacle.visualize()

        # create prim path for the terrain
        prim_path = self.cfg.prim_path + f"/{name}"
        # check if key exists
        if prim_path in self.terrain_prim_paths:
            raise ValueError(
                f"A terrain with the name '{name}' already exists. Existing terrains: {', '.join(self.terrain_names)}."
            )
        # store the mesh name
        self.terrain_prim_paths.append(prim_path)

        # Only height scanners use this shared BVH. Cameras and physics keep the complete mesh.
        ceiling = mesh.face_attributes.get("is_ceiling")
        if ceiling is not None and ceiling.any():
            self.ground_mesh = convert_to_warp_mesh(mesh.vertices, mesh.faces[~ceiling], self.device)
            self.ceiling_map = build_ceiling_map(mesh, ceiling, self.device)

        # import the mesh
        create_prim_from_mesh(
            prim_path, mesh, visual_material=self.cfg.visual_material, physics_material=self.cfg.physics_material
        )

    def _build_virtual_obstacle_mesh(
        self,
        vo_name: str,
        virtual_obstacle,
        mesh: trimesh.Trimesh,
        terrain_generator,
    ) -> trimesh.Trimesh | None:
        """Crop and concatenate sub-terrain meshes used to generate one virtual obstacle."""
        selected_names = virtual_obstacle.cfg.selected_terrain_names()
        has_xyz_crop = (
            getattr(virtual_obstacle.cfg, "default_mesh_xyz_range", None) is not None
            or bool(getattr(virtual_obstacle.cfg, "terrain_mesh_xyz_ranges", None))
        )

        if terrain_generator is not None and (selected_names is not None or has_xyz_crop):
            filtered = []
            for sub_mesh, sub_name, sub_origin in zip(
                terrain_generator.terrain_meshes,
                terrain_generator.terrain_mesh_names,
                terrain_generator.terrain_mesh_origins,
            ):
                if selected_names is not None and sub_name not in selected_names:
                    continue
                xyz_range = virtual_obstacle.cfg.mesh_xyz_range_for(sub_name)
                if xyz_range is not None:
                    sub_mesh = self._select_mesh_region(sub_mesh, xyz_range, origin=sub_origin)
                    if len(sub_mesh.faces) == 0:
                        continue
                filtered.append(sub_mesh)
            if not filtered:
                logger.warning("Virtual obstacle '%s' has no mesh faces after terrain/xyz filtering.", vo_name)
                return None
            vo_mesh = trimesh.util.concatenate(filtered)
            center_transform = np.eye(4)
            center_transform[:2, -1] = (
                -terrain_generator.cfg.size[0] * terrain_generator.cfg.num_rows * 0.5,
                -terrain_generator.cfg.size[1] * terrain_generator.cfg.num_cols * 0.5,
            )
            vo_mesh.apply_transform(center_transform)
            return vo_mesh

        vo_mesh = mesh
        default_range = getattr(virtual_obstacle.cfg, "default_mesh_xyz_range", None)
        if default_range is not None:
            vo_mesh = self._select_mesh_region(vo_mesh, default_range)
            if len(vo_mesh.faces) == 0:
                logger.warning(
                    "Virtual obstacle '%s' has no mesh faces inside default_mesh_xyz_range=%s.",
                    vo_name,
                    default_range,
                )
                return None
        return vo_mesh

    @staticmethod
    def _select_mesh_region(
        mesh: trimesh.Trimesh,
        xyz_range: tuple[
            tuple[float | None, float | None],
            tuple[float | None, float | None],
            tuple[float | None, float | None],
        ],
        origin: np.ndarray | None = None,
    ) -> trimesh.Trimesh:
        """Return a copy of the mesh restricted to faces overlapping the configured xyz range."""
        if len(xyz_range) != 3:
            raise ValueError(f"xyz range must contain x, y, z ranges, got {xyz_range}.")

        triangles = np.asarray(mesh.triangles)
        if len(triangles) == 0:
            return mesh.copy()
        if origin is not None:
            triangles = triangles - origin

        triangle_min = triangles.min(axis=1)
        triangle_max = triangles.max(axis=1)
        selector = np.ones(len(triangles), dtype=bool)
        for axis, axis_range in enumerate(xyz_range):
            if len(axis_range) != 2:
                raise ValueError(f"Each xyz range axis must be a (min, max) pair, got {axis_range}.")
            lower, upper = axis_range
            if lower is not None:
                selector &= triangle_max[:, axis] >= lower
            if upper is not None:
                selector &= triangle_min[:, axis] <= upper

        selected_mesh = mesh.copy()
        selected_mesh.update_faces(selector)
        selected_mesh.remove_unreferenced_vertices()
        return selected_mesh

    def import_usd(self, name: str, usd_path: str):
        """Import a mesh from a USD file.

        This function imports a USD file into the simulator as a terrain. It parses the USD file and
        stores the mesh under the prim path ``cfg.prim_path/{key}``. If multiple meshes are present in
        the USD file, only the first mesh is imported.

        The function doe not apply any material properties to the mesh. The material properties should
        be defined in the USD file.

        Args:
            name: The name of the imported terrain. This name is used to create the USD prim
                corresponding to the terrain.
            usd_path: The path to the USD file.

        Raises:
            ValueError: If a terrain with the same name already exists.
        """
        # create prim path for the terrain
        prim_path = self.cfg.prim_path + f"/{name}"
        # check if key exists
        if prim_path in self.terrain_prim_paths:
            raise ValueError(
                f"A terrain with the name '{name}' already exists. Existing terrains: {', '.join(self.terrain_names)}."
            )
        # store the mesh name
        self.terrain_prim_paths.append(prim_path)

        # add the prim path
        cfg = sim_utils.UsdFileCfg(usd_path=usd_path)
        cfg.func(prim_path, cfg)

    """
    Operations - Origins.
    """

    def configure_env_origins(
        self, origins: np.ndarray | torch.Tensor | None = None, terrain_indices: np.ndarray | torch.Tensor | None = None
    ):
        """Configure the origins of the environments based on the added terrain.

        Args:
            origins: The origins of the sub-terrains. Shape is (num_rows, num_cols, 3).
        """
        # decide whether to compute origins in a grid or based on curriculum
        if origins is not None:
            # convert to numpy
            if isinstance(origins, np.ndarray):
                origins = torch.from_numpy(origins)
            # store the origins
            self.terrain_origins = origins.to(self.device, dtype=torch.float)
            # compute environment origins
            self.env_origins, self.env_terrain_indices = self._compute_env_origins_and_indices_curriculum(
                self.cfg.num_envs, self.terrain_origins, terrain_indices
            )
        else:
            self.terrain_origins = None
            # check if env spacing is valid
            if self.cfg.env_spacing is None:
                raise ValueError("Environment spacing must be specified for configuring grid-like origins.")
            # compute environment origins
            self.env_origins = self._compute_env_origins_grid(self.cfg.num_envs, self.cfg.env_spacing)
            # set env_terrain_indices to None for grid mode (no sub-terrain differentiation)
            self.env_terrain_indices = None
            self.terrain_origin_indices = None

    def update_env_origins(self, env_ids: torch.Tensor, move_up: torch.Tensor, move_down: torch.Tensor):
        """Update the environment origins based on the terrain levels."""
        # check if grid-like spawning
        if self.terrain_origins is None:
            return
        # update terrain level for the envs
        self.terrain_levels[env_ids] += 1 * move_up - 1 * move_down
        # robots that solve the last level are sent to a random one
        # the minimum level is zero
        self.terrain_levels[env_ids] = torch.where(
            self.terrain_levels[env_ids] >= self.max_terrain_level,
            torch.randint_like(self.terrain_levels[env_ids], self.max_terrain_level),
            torch.clip(self.terrain_levels[env_ids], 0),
        )
        # update the env origins
        self.env_origins[env_ids] = self.terrain_origins[self.terrain_levels[env_ids], self.terrain_types[env_ids]]
        # Only the row changes, so env_terrain_indices stays valid.

    def assign_env_origins(self, env_ids: torch.Tensor, levels: torch.Tensor, types: torch.Tensor) -> None:
        """Set the row, column, and origin. Refresh ``env_terrain_indices`` when the column changes."""
        self.terrain_levels[env_ids] = levels
        self.terrain_types[env_ids] = types
        self.env_origins[env_ids] = self.terrain_origins[levels, types]
        if self.terrain_origin_indices is not None:
            self.env_terrain_indices[env_ids] = self.terrain_origin_indices[levels, types]

    """
    Internal helpers.
    """

    def _compute_env_origins_and_indices_curriculum(
        self, num_envs: int, origins: torch.Tensor, terrain_indices: np.ndarray | torch.Tensor | None
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """Compute the origins of the environments defined by the sub-terrains origins."""
        # extract number of rows and cols
        num_rows, num_cols = origins.shape[:2]
        # maximum initial level possible for the terrains
        if self.cfg.max_init_terrain_level is None:
            max_init_level = num_rows - 1
        else:
            max_init_level = min(self.cfg.max_init_terrain_level, num_rows - 1)
        # store maximum terrain level possible
        self.max_terrain_level = num_rows
        # define all terrain levels and types available
        self.terrain_levels = torch.randint(0, max_init_level + 1, (num_envs,), device=self.device)
        self.terrain_types = torch.div(
            torch.arange(num_envs, device=self.device), (num_envs / num_cols), rounding_mode="floor"
        ).to(torch.long)
        # create tensor based on number of environments
        env_origins = torch.zeros(num_envs, 3, device=self.device)
        env_origins[:] = origins[self.terrain_levels, self.terrain_types]
        if terrain_indices is None:
            self.terrain_origin_indices = None
        elif isinstance(terrain_indices, torch.Tensor):
            self.terrain_origin_indices = terrain_indices.to(device=self.device, dtype=torch.long)
        else:
            self.terrain_origin_indices = torch.as_tensor(terrain_indices, device=self.device, dtype=torch.long)
        env_terrain_indices = torch.zeros(num_envs, device=self.device, dtype=torch.long)
        if self.terrain_origin_indices is not None:
            env_terrain_indices[:] = self.terrain_origin_indices[self.terrain_levels, self.terrain_types]
        return env_origins, env_terrain_indices

    def _compute_env_origins_grid(self, num_envs: int, env_spacing: float) -> torch.Tensor:
        """Compute the origins of the environments in a grid based on configured spacing."""
        # create tensor based on number of environments
        env_origins = torch.zeros(num_envs, 3, device=self.device)
        # create a grid of origins
        num_rows = np.ceil(num_envs / int(np.sqrt(num_envs)))
        num_cols = np.ceil(num_envs / num_rows)
        ii, jj = torch.meshgrid(
            torch.arange(num_rows, device=self.device), torch.arange(num_cols, device=self.device), indexing="ij"
        )
        env_origins[:, 0] = -(ii.flatten()[:num_envs] - (num_rows - 1) / 2) * env_spacing
        env_origins[:, 1] = (jj.flatten()[:num_envs] - (num_cols - 1) / 2) * env_spacing
        env_origins[:, 2] = 0.0
        return env_origins

    """
    Deprecated.
    """

    @property
    def warp_meshes(self):
        """A dictionary containing the terrain's names and their warp meshes.

        .. deprecated:: v2.1.0
            The `warp_meshes` attribute is deprecated. It is no longer stored inside the class.
        """
        logger.warning(
            "The `warp_meshes` attribute is deprecated. It is no longer stored inside the `TerrainImporter` class."
            " Returning an empty dictionary."
        )
        return {}

    @property
    def meshes(self) -> dict[str, trimesh.Trimesh]:
        """A dictionary containing the terrain's names and their tri-meshes.

        .. deprecated:: v2.1.0
            The `meshes` attribute is deprecated. It is no longer stored inside the class.
        """
        logger.warning(
            "The `meshes` attribute is deprecated. It is no longer stored inside the `TerrainImporter` class."
            " Returning an empty dictionary."
        )
        return {}
