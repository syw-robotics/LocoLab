# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Per-instance push opacity for Newton viewers."""

import torch
import warp as wp
from isaaclab_visualizers.newton.newton_visualization_markers import NewtonVisualizationMarkers

from isaaclab.markers import VisualizationMarkers


class PushMarkers(VisualizationMarkers):
    def _ensure_newton_backend(self):
        if not any(isinstance(backend, _NewtonPushMarkers) for backend in self._backends):
            self._backends.append(_NewtonPushMarkers(self.cfg, self._is_visible))

    def visualize(self, translations, orientations, scales, *, opacities):
        super().visualize(translations, orientations, scales)
        for backend in self._backends:
            backend.set_opacities(opacities)


class _NewtonPushMarkers(NewtonVisualizationMarkers):
    def set_opacities(self, opacities):
        self.opacities = opacities.detach()

    def render(self, viewer, visible_env_ids, num_envs):
        if self.translations is None:
            return
        if not self.visible or visible_env_ids == []:
            super().render(viewer, visible_env_ids, num_envs)
            return
        batch_name, mesh_name, spec, _ = self._batches[0]
        selection = slice(None) if visible_env_ids is None else visible_env_ids
        position = self.translations[selection]
        if viewer.world_offsets is not None:
            position = position + wp.to_torch(viewer.world_offsets)[selection].to(position)
        transforms = torch.cat((position, self.orientations[selection]), dim=-1)
        scales = self.scales[selection] * self.scales.new_tensor(spec.scale)
        color = self.cfg.markers["arrow"].visual_material.diffuse_color
        colors = transforms.new_tensor(color).expand(len(position), -1).contiguous()
        self._ensure_mesh_registered(viewer, mesh_name, spec)
        viewer.log_instances(
            batch_name, mesh_name,
            wp.from_torch(transforms.to(device=str(viewer.device)).contiguous(), dtype=wp.transform),
            wp.from_torch(scales.to(device=str(viewer.device)).contiguous(), dtype=wp.vec3),
            wp.from_torch(colors.to(device=str(viewer.device)), dtype=wp.vec3),
            None,
            hidden=False,
            opacities=wp.from_torch(self.opacities[selection].to(device=str(viewer.device)).contiguous()),
        )
