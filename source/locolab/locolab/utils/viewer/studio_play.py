# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Stream world link poses and selected debug layers to the Studio browser."""

from __future__ import annotations

import json
import math
import struct
import time
from contextlib import closing, nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

from ._viser import SO3, group_geoms_by_visual_compat, merge_geoms
from .asset_cache import SceneAssetCache
from .mjviser_robot import RobotLinks, RobotVisuals
from .studio_debug import StudioDebug
from .studio_server import StudioServer
from .utils import as_numpy

_SPEEDS = (0.125, 0.25, 0.5, 1, 2, 4, 8)


def _grid_env(origins):
    """Choose once from the layout so moving robots can't swap the grid's reference."""
    if origins is None:
        return None
    xy = as_numpy(origins, slice(None))[:, :2]
    center = (xy.min(axis=0) + xy.max(axis=0)) / 2
    distances = np.sum((xy - center) ** 2, axis=1)
    nearest = np.flatnonzero(np.isclose(distances, distances.min()))
    return int(nearest[0]) if len(nearest) == 1 else None


def _visual_scene(links):
    """Export one set of link-local visuals shared by all robot instances."""
    model = links.model
    collision = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
    model.geom_group[:] = collision
    visuals = RobotVisuals(model, links.mjcf_path)
    visible = (~collision if np.any(~collision) else collision) & (model.geom_rgba[:, 3] > 0)
    scene = trimesh.Scene()
    for link in range(model.nbody - 1):
        ids = np.flatnonzero(visible & (model.geom_bodyid == link + 1)).tolist()
        for group in group_geoms_by_visual_compat(model, ids):
            mesh = visuals.restore(group, merge_geoms(model, group))
            if isinstance(mesh, trimesh.Trimesh) and mesh.visual.kind == "vertex":
                # Keep the browser from averaging normals across sharp edges on merged MJCF meshes.
                mesh = trimesh.graph.smooth_shade(mesh, angle=np.deg2rad(35), facet_minarea=None)
                mesh.metadata.pop("original_components", None)
            for part in mesh.dump() if isinstance(mesh, trimesh.Scene) else [mesh]:
                name = f"link_{link}_{len(scene.geometry)}"
                scene.add_geometry(part, node_name=name)
    if not scene.geometry:
        raise ValueError("Studio needs visible link geometry in the robot MJCF.")
    return scene


def _poses(links, selector, merged):
    if not merged:
        return links.packed_poses(selector)
    pos, rot = links.body_poses(selector)
    return np.concatenate((pos, SO3.from_matrix(rot).wxyz[..., [1, 2, 3, 0]]), axis=-1)


def capture_rollout(env, policy, args):
    """Sample every policy tick, including both endpoints for interpolation."""
    import torch

    path = Path(args.studio_output)
    path.parent.mkdir(parents=True, exist_ok=True)
    with closing(env), torch.inference_mode(), TemporaryDirectory(dir=path.parent) as temp:
        sim = env.unwrapped
        if getattr(sim, "sim", None) is None:
            raise ValueError("Studio capture needs a single scene. Omit --train_env_cfg for split tasks.")
        links = RobotLinks(sim.scene["robot"], env=sim)
        merged = not np.all(links.body_offsets == np.eye(4))
        model = links.model
        terrain = getattr(getattr(sim.scene, "terrain", None), "terrain_mesh", None)
        dt = float(sim.step_dt)
        frames = math.ceil(args.studio_capture / dt) + 1
        count = int(sim.num_envs) if args.studio_all else 1
        poses = np.empty((frames, count, model.nbody - 1, 7), dtype="<f4")
        cuts = [[] for _ in range(count)]
        layers = [dict(name=name, link=i - 1) for name, i in links.debug_links.items()]
        debug = None
        if args.studio_layers:
            debug = StudioDebug(env, links.debug_links)
            names = set(debug.enabled)
            selected = names if args.studio_layers == "all" else {s.strip() for s in args.studio_layers.split(",")}
            if selected - names:
                raise ValueError(f"Unknown Studio layers {sorted(selected - names)}. Available: {sorted(names)}")
            for index, layer in enumerate(debug.layers):
                name = layer["name"]
                if name in selected:
                    debug.configure(index, "visible", True)
                    for option in debug.sensors.get(name, {}):
                        debug.configure(index, option, True)
            layers = [layer for layer in debug.layers if debug.enabled[layer["name"]] or "link" in layer]

        recording = Path(temp) / "capture.llstudio"
        with ZipFile(recording, "x") as archive:
            archive.writestr("robot.glb", _visual_scene(links).export(file_type="glb"))
            if terrain is not None:
                archive.writestr("terrain.glb", terrain.export(file_type="glb"))
            obs = env.get_observations()
            batches = []
            with archive.open("debug.bin", "w", force_zip64=True) if debug else nullcontext() as stream:
                for i in range(frames):
                    if i:
                        if not sim.sim.is_running():
                            raise RuntimeError("Simulation stopped before Studio capture finished.")
                        obs, _, dones, _ = env.step(policy(obs))
                        policy.reset(dones)
                        for idx in np.flatnonzero(as_numpy(dones, slice(count))):
                            cuts[idx].append(i)
                    poses[i] = _poses(links, slice(count), merged)
                    if debug:
                        batches.append(debug.record(count, stream))
            if debug:
                archive.writestr("debug.json", json.dumps(batches), compress_type=ZIP_DEFLATED)
            scene = dict(
                task=args.task, step=dt, duration=args.studio_capture, cuts=cuts[0] if count == 1 else cuts,
                links=model.nbody - 1, linkNames=[model.body(i).name for i in range(1, model.nbody)],
                extent=float(model.stat.extent), count=count,
                gridEnv=_grid_env(getattr(sim.scene, "env_origins", None)) if terrain is None and count > 1 else None,
                layers=layers, enabled=debug.enabled if debug else {},
                robot="robot.glb", terrain="terrain.glb" if terrain is not None else None,
            )
            archive.writestr("scene.json", json.dumps(scene))
            archive.writestr("motion.bin", poses.tobytes())
        path.hardlink_to(recording)
        print(f"[Studio] Captured {count} environments, {frames} samples and {sum(map(len, cuts))} resets in {path.resolve()}")


class StudioPlayViewer:
    paces = True

    def __init__(self, env, host="127.0.0.1", port=8080, task_name=None, project=None):
        sim = env.unwrapped
        self._dt = float(sim.step_dt)
        self._count = int(sim.num_envs)
        self._links = RobotLinks(sim.scene["robot"], env=sim)
        self._merged = not np.all(self._links.body_offsets == np.eye(4))
        self._debug = StudioDebug(env, self._links.debug_links)
        self._clients = 0
        self._paused = False
        self._index = 0
        self._all = False
        self._speed = 1
        self._tick = 0
        self._epoch = 0
        self._revision = 0
        self._dirty = True
        self._next_send = self._deadline = 0.0
        assets = SceneAssetCache()
        terrain = getattr(getattr(sim.scene, "terrain", None), "terrain_mesh", None)
        scene = dict(
            task=task_name or "LocoLab",
            count=self._count,
            step=self._dt,
            links=self._links.model.nbody - 1,
            extent=float(self._links.model.stat.extent),
            robot=assets.mesh_url("robot", _visual_scene(self._links)),
            terrain=assets.mesh_url("terrain", terrain) if terrain is not None else None,
            gridEnv=_grid_env(getattr(sim.scene, "env_origins", None)) if terrain is None and self._count > 1 else None,
            layers=self._debug.layers,
            speeds=_SPEEDS,
        )
        self._server = StudioServer(host, port, assets, scene, project=project)
        # Restore live switches once, before the first frame. New tabs share the running simulation.
        saved = self._server.load_settings().get("layers", {})
        for index, layer in enumerate(self._debug.layers):
            for key, value in saved.get(layer["name"], {}).items():
                if isinstance(value, bool):
                    self._debug.configure(index, key, value)

    @property
    def paused(self):
        return self._paused or not self._clients

    def apply_reset(self, env, reset_policy):
        """Consume UI commands on the simulation thread, including while paused."""
        reset = False
        while not self._server.commands.empty():
            tokens = self._server.commands.get_nowait().split()
            self._dirty = True
            self._revision += 1
            match tokens:
                case ["connected"]:
                    self._clients += 1
                case ["disconnected"]:
                    self._clients -= 1
                case ["pause"] | ["play"]:
                    self._paused = tokens[0] == "pause"
                case ["reset"]:
                    reset = True
                case ["speed", value] if value in map(str, _SPEEDS):
                    self._speed = float(value)
                case ["env", index] if index.isdecimal() and int(index) < self._count:
                    self._index = int(index)
                case ["all", value]:
                    self._all = value == "1"
                case ["clear"]:
                    self._debug.reset()
                case ["debug", index, option, value] if index.isdecimal():
                    self._debug.configure(int(index), option, value == "1")
        if reset:
            import torch

            env.reset()
            reset_policy(torch.ones(self._count, dtype=torch.bool, device=env.unwrapped.device))
            self._epoch += 1
        return reset

    def _frame(self):
        selector = slice(None) if self._all else slice(self._index, self._index + 1)
        poses = _poses(self._links, selector, self._merged)
        batches = self._debug.capture(selector)
        meta = dict(
            tick=self._tick,
            revision=self._revision,
            epoch=self._epoch,
            env=self._index,
            all=self._all,
            speed=self._speed,
            paused=self._paused,
            enabled=self._debug.enabled,
            sensors=self._debug.sensors,
            batches=[
                [name, kind, rgb, opacity, len(data) // 4] for name, (kind, rgb, opacity, data) in batches.items()
            ],
        )
        # Length-prefixed, 4-byte aligned JSON followed by contiguous Float32 buffers.
        header = json.dumps(meta, separators=(",", ":")).encode()
        header += b" " * (-len(header) % 4)
        parts = [struct.pack("<I", len(header)), header, poses.astype("<f4", copy=False).tobytes()]
        parts.extend(data for _, _, _, data in batches.values())
        return b"".join(parts)

    def after_step(self, observations=None):
        now = time.monotonic()
        if not self.paused:
            self._tick += 1
        interval = self._dt / self._speed
        # Sample close to 50 Hz even when a simulation step doesn't divide 20 ms.
        if self._clients and (self._dirty or (not self.paused and now >= self._next_send)):
            self._server.publish(self._frame())
            self._next_send = max(self._next_send + 0.02, now + 0.01)
            self._dirty = False
        if self.paused:
            self._deadline = 0.0
            time.sleep(0.02)
            return True
        self._deadline = max(self._deadline + interval, now) if self._deadline else now + interval
        time.sleep(max(0.0, self._deadline - time.monotonic()))
        return False

    def close(self):
        self._server.close()
