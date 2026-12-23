# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Translate the shared debug_viz draws to Studio's per-frame instance buffers."""

from __future__ import annotations

import numpy as np

from locolab.assets.sensors.volume_points import VolumePoints

from .debug_vis import (
    _BLUE_RAY_HIT_COLOR,
    _CURRENT_COLOR,
    _GOAL_COLOR,
    DebugScene,
    PushDebugVis,
    _marker_color,
    _sphere_style_from_marker_cfg,
    debug_sources,
    draw_debug,
    sensor_debug_kind,
)
from .utils import rotate_wxyz


class StudioDebug(DebugScene):
    """Use the same drawing functions and static obstacle cache as Viser."""

    max_sensor_points = 2000

    def __init__(self, env, debug_links=None):
        self.terms = debug_sources(env)
        self.layers = []
        self.enabled = {}
        self.sensors = {}
        self._batches = {}
        self._static = {}
        self._written = 0
        for name, term in self.terms:
            sensor = sensor_debug_kind(term)
            if sensor:
                self.sensors[name] = {"point_cloud": True, "origin": False}
                if sensor == "camera":
                    self.sensors[name]["frustum"] = False
            ghost = hasattr(term, "get_motion_ghost")
            layer = dict(name=name, ghost=ghost, sensor=sensor)
            if sensor or isinstance(term, VolumePoints):
                vis = getattr(getattr(term, "cfg", None), "visualizer_cfg", None)
                if sensor:
                    names = getattr(vis, "markers", {"hit": None}) if hasattr(term, "get_debug_vis_marker_indices") else ["hit"]
                    colors = {key: _BLUE_RAY_HIT_COLOR for key in names}
                else:
                    colors = {"sphere": (0, 255, 0), "sphere_penetrated": (255, 0, 0)}
                layer["colors"] = {k: _sphere_style_from_marker_cfg(vis, k, 0, c)[1] for k, c in colors.items()}
            elif isinstance(term, PushDebugVis):
                layer["kind"] = "push"
            elif hasattr(term, "vel_command_b"):
                layer["kind"] = "velocity"
                layer["colors"] = {
                    "goal": _marker_color(term, "goal_vel_visualizer_cfg", _GOAL_COLOR),
                    "current": _marker_color(term, "current_vel_visualizer_cfg", _CURRENT_COLOR),
                }
            elif hasattr(term, "terrain_origins"):
                layer["kind"] = "terrain"
            self.layers.append(layer)
            self.enabled[name] = False
            if isinstance(term, PushDebugVis) and term.debug_vis:
                term.set_debug_vis(False)
        for name, body_id in (debug_links or {}).items():
            self.layers.append(dict(name=name, ghost=False, sensor=None, link=body_id - 1))
            self.enabled[name] = False

    def configure(self, index, option, value):
        if not 0 <= index < len(self.layers):
            return
        name = self.layers[index]["name"]
        if option == "visible":
            self.enabled[name] = value
            if "link" in self.layers[index]:
                return
            term = self.terms[index][1]
            if isinstance(term, PushDebugVis):
                term.set_debug_vis(value)
            if not value:
                self.clear(name)
        elif option in self.sensors.get(name, {}):
            self.sensors[name][option] = value

    def reset(self):
        for index, layer in enumerate(self.layers):
            self.configure(index, "visible", False)
            for key in self.sensors.get(layer["name"], {}):
                self.configure(index, key, key == "point_cloud")

    def capture(self, selector):
        if any(self.enabled.values()):
            active = [(name, obj) for name, obj in self.terms if self.enabled[name]]
            draw_debug(self, active, self.enabled, selector, self.sensors)
        return self._batches

    def record(self, count, stream):
        """Index the float ranges by environment. Static world geometry is written only once."""
        batches = []
        for label, term in self.terms:
            if not self.enabled[label]:
                continue
            if label in self._static:
                batches.extend(self._static[label])
                continue
            shared = hasattr(term, "terrain_origins") or hasattr(term, "edges_pyt")
            # Rays and pushes have variable hit counts. Ghosts can have a per-call display limit.
            separate = label in self.sensors or isinstance(term, (VolumePoints, PushDebugVis)) or (
                hasattr(term, "get_motion_ghost") and count > getattr(term.get_motion_ghost(), "max_envs", count)
            )
            groups = {}
            for i in range(count if separate else 1):
                self._batches = {}
                selector = slice(i, i + 1) if separate else slice(count)
                draw_debug(self, [(label, term)], self.enabled, selector, self.sensors)
                for name, (kind, rgb, opacity, data) in self._batches.items():
                    if isinstance(term, PushDebugVis):
                        name = f"{name}/{i}"  # Each push fades independently.
                    if name not in groups:
                        groups[name] = (kind, rgb, opacity, [b""] * (count if separate else 1))
                    groups[name][3][i] = data

            start = len(batches)
            for name, (kind, rgb, opacity, parts) in groups.items():
                lengths = [len(part) // 4 for part in parts]
                if not shared and not separate:
                    lengths = [lengths[0] // count] * count
                batches.append((name, kind, rgb, opacity, lengths, self._written // 4))
                self._written += stream.write(b"".join(parts))
            if shared:
                self._static[label] = batches[start:]
        return batches

    def clear(self, label):
        for name in list(self._batches):
            if name == label or name.startswith(label + "/"):
                del self._batches[name]

    def _write(self, name, kind, data, color, opacity=1.0):
        data = np.asarray(data, dtype="<f4")
        if not data.size:
            self._batches.pop(name, None)
            return
        self._batches[name] = (kind, list(map(int, color)), float(opacity), data.tobytes())

    def show(self, name, kind, positions, wxyzs, scales, color, opacity=1.0, *, opacities=None):
        if kind == "point":
            data = np.column_stack((positions, scales[:, 0]))
        else:
            data = np.column_stack((positions, wxyzs[:, [1, 2, 3, 0]], scales))
            if opacities is not None:
                # Simultaneous pushes can be at different stages of their fade.
                self.clear(name)
                for i, alpha in enumerate(opacities):
                    self._write(f"{name}/{i}", kind, data[i], color, alpha)
                return
        self._write(name, kind, data, color, opacity)

    def show_motion(self, label, command, selector):
        ghost = command.get_motion_ghost()
        pos, quat = ghost.poses(command, selector)
        self._write(
            label, "ghost", np.concatenate((pos, quat[..., [1, 2, 3, 0]]), axis=-1), (60, 154, 255), ghost.opacity
        )

    def show_lines(self, name, points, color):
        self._write(name, "lines", points, color)

    def show_frames(self, name, positions, wxyzs=None, *, length=0.5, radius=0.012):
        origins = np.asarray(positions).reshape(-1, 3)
        for axis, color in enumerate(((231, 80, 71), (70, 187, 110), (70, 140, 240))):
            v = np.eye(3)[axis] * length
            direction = v if wxyzs is None else rotate_wxyz(wxyzs, v)
            self.show_lines(f"{name}/{axis}", np.stack((origins, origins + direction), axis=1), color)
