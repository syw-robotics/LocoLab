# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Studio's same-origin HTTP and WebSocket server. No simulation calls on the I/O thread."""

from __future__ import annotations

import asyncio
import errno
import gzip
import json
import os
import re
import threading
from concurrent.futures import Future
from http import HTTPStatus
from pathlib import Path
from queue import SimpleQueue
from tempfile import NamedTemporaryFile
from urllib.parse import quote, urlsplit

from rich import box, print as rich_print
from rich.panel import Panel
from rich.table import Table
from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response

_WEB = Path(__file__).with_name("studio")
_RANGES = {
    "gridRadius": (1, 50),
    "exposure": (0.25, 2),
    "key": (0, 2),
    "fill": (0, 2),
    "rim": (0, 2),
    "environment": (0, 2),
    "roughness": (0, 1),
    "metalness": (0, 1),
}


def _layer_settings(values):
    if not isinstance(values, dict):
        raise ValueError("Expected a layer object")
    for key, value in values.items():
        if key in ("visible", "point_cloud", "origin", "frustum") and isinstance(value, bool):
            continue
        if key == "opacity" and type(value) in (int, float) and 0 <= value <= 1:
            continue
        if key == "color" and (value is None or isinstance(value, str) and re.fullmatch(r"#[0-9a-fA-F]{6}", value)):
            continue
        raise ValueError(f"Invalid layer setting: {key}")
    return values


def _appearance(data):
    settings = json.loads(data)
    if not isinstance(settings, dict):
        raise ValueError("Expected an appearance object")
    for key, value in settings.items():
        if key in _RANGES:
            low, high = _RANGES[key]
            if type(value) in (int, float) and low <= value <= high:
                continue
        elif key in ("grid", "shadows") and isinstance(value, bool):
            continue
        elif key == "theme" and value in ("Pearl", "Onyx", "Sky", "Sand"):
            continue
        elif key == "tone" and value in ("Neutral", "ACES", "Linear"):
            continue
        elif key == "layers" and isinstance(value, dict):
            for layer in value.values():
                _layer_settings(layer)
            continue
        raise ValueError(f"Invalid Studio setting: {key}")
    return settings


class StudioServer:
    def __init__(self, host, port, assets, scene, project=None):
        self._assets = assets
        self._scene = scene
        cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "locolab" / "studio"
        filename = quote(scene.get("task", "LocoLab"), safe="") + ".json"
        root = Path(project).expanduser().resolve() if project else Path.cwd()
        self._project = root / ".locolab" / "studio" / filename
        self._settings = self._project if project or self._project.is_file() else cache / filename
        self._files = {
            "/": ("text/html", _WEB / "index.html"),
            "/studio.css": ("text/css", _WEB / "studio.css"),
            "/studio.js": ("text/javascript", _WEB / "studio.js.gz"),
        }
        self.commands = SimpleQueue()
        self._clients = set()
        self._frame = None
        ready = Future()
        self._thread = threading.Thread(target=asyncio.run, args=(self._run(host, port, ready),), daemon=True)
        self._thread.start()
        self.port = ready.result()
        address = "localhost" if host == "0.0.0.0" else host
        endpoints = Table(show_header=False, box=box.MINIMAL)
        endpoints.add_column()
        endpoints.add_column(overflow="fold")
        endpoints.add_row("HTTP", f"http://{address}:{self.port}")
        endpoints.add_row("WebSocket", f"ws://{address}:{self.port}/stream")
        endpoints.add_row("Settings", str(self._settings))
        rich_print(Panel.fit(endpoints, title="[bold]LocoLab Studio[/bold]"))

    async def _bind(self, host, port):
        # Like Viser, try up to 1000 consecutive ports.
        last_port = min(port + 999, 65535)
        while True:
            try:
                return await serve(
                    self._connect,
                    host,
                    port,
                    process_request=self._http,
                    compression=None,
                    max_size=512,
                    close_timeout=1,
                )
            except OSError as exc:
                if exc.errno != errno.EADDRINUSE or port >= last_port:
                    raise
                port += 1

    async def _run(self, host, port, ready):
        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        try:
            server = await self._bind(host, port)
        except Exception as exc:
            ready.set_exception(exc)
            return
        async with server:
            ready.set_result(server.sockets[0].getsockname()[1])
            await self._stop.wait()

    def load_settings(self):
        try:
            return _appearance(self._settings.read_text(encoding="utf-8"))
        except (OSError, ValueError, RecursionError):
            return {}

    def _save_settings(self, command):
        settings = self.load_settings()
        path = self._settings
        if command == "project":
            path = self._project
        elif command.startswith("layer "):
            _, index, data = command.split(" ", 2)
            layers = self._scene.get("layers", ())
            if not index.isdecimal() or int(index) >= len(layers):
                raise ValueError("Unknown layer")
            name = layers[int(index)]["name"]
            values = _layer_settings(json.loads(data))
            settings.setdefault("layers", {}).setdefault(name, {}).update(values)
        else:
            scene = _appearance(command.removeprefix("appearance "))
            if "layers" in settings:
                scene["layers"] = settings["layers"]
            settings = scene
        # Keep an empty project file so Defaults never revives a cached preset.
        if not settings and path != self._project:
            path.unlink(missing_ok=True)
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        # Multiple play processes can open the same task on different ports.
        tmp = NamedTemporaryFile(dir=path.parent, delete=False)
        try:
            with tmp:
                tmp.write(json.dumps(settings, indent=2).encode())
            os.replace(tmp.name, path)
            self._settings = path
        except OSError:
            Path(tmp.name).unlink(missing_ok=True)
            raise

    def _http(self, connection, request):
        if request.path == "/stream":
            origin = request.headers.get("Origin")
            if origin and urlsplit(origin).netloc != request.headers.get("Host"):
                return connection.respond(HTTPStatus.FORBIDDEN, "Cross-origin connection")
            return None
        if request.path == "/scene.json":
            mime = "application/json"
            settings = self.load_settings()
            layers = settings.pop("layers", {})
            scene = dict(self._scene, appearance=settings, layerSettings=layers, project=self._settings == self._project)
            body = json.dumps(scene).encode()
        elif request.path in self._files:
            mime, asset = self._files[request.path]
            body = asset.read_bytes()
        else:
            return self._assets.respond(request) or connection.respond(HTTPStatus.NOT_FOUND, "Not found")
        headers = Headers({"Content-Type": mime, "Cache-Control": "no-store"})
        if request.path == "/studio.js":
            if "gzip" in request.headers.get("Accept-Encoding", ""):
                headers["Content-Encoding"] = "gzip"
            else:
                body = gzip.decompress(body)
        headers["Content-Length"] = str(len(body))
        return Response(HTTPStatus.OK, "OK", headers, body)

    async def _connect(self, socket):
        pending = asyncio.Event()
        self._clients.add(pending)
        self.commands.put("connected")
        sender = asyncio.create_task(self._send(socket, pending))
        try:
            async for command in socket:
                if not isinstance(command, str) or command.strip() in ("connected", "disconnected"):
                    continue
                if command == "project" or command.startswith(("appearance ", "layer ")):
                    try:
                        self._save_settings(command)
                    except (OSError, ValueError):
                        await socket.send("save failed")
                    else:
                        await socket.send("project saved" if self._settings == self._project else "saved")
                else:
                    self.commands.put(command)
        except ConnectionClosed:
            pass
        finally:
            sender.cancel()
            self._clients.remove(pending)
            self.commands.put("disconnected")

    async def _send(self, socket, pending):
        try:
            while True:
                await pending.wait()
                pending.clear()
                await socket.send(self._frame)
        except ConnectionClosed:
            pass

    def publish(self, frame):
        # A slow client skips intermediate poses instead of accumulating a queue.
        self._frame = frame
        self._loop.call_soon_threadsafe(self._notify)

    def _notify(self):
        for pending in self._clients:
            pending.set()

    def close(self):
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join()
