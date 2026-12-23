"""Render a Studio capture in an isolated browser without a server or simulation."""

import argparse
import base64
import gzip
import json
import math
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from .studio_settings import _appearance

_WEB = Path(__file__).with_name("studio")


def _load(page, archive, scene, plan):
    # Serve only named assets from the archive. Never extract it or contact a network host.
    origin = "https://studio.invalid/"
    files = {
        "": ("text/html", (_WEB / "index.html").read_bytes()),
        "studio.css": ("text/css", (_WEB / "studio.css").read_bytes()),
        "studio.js": ("text/javascript", gzip.decompress((_WEB / "studio.js.gz").read_bytes())),
    }

    def serve(route):
        name = route.request.url.removeprefix(origin)
        if name in files:
            mime, body = files[name]
            route.fulfill(body=body, content_type=mime)
        elif name in ("robot.glb", "terrain.glb", "motion.bin", "debug.json", "debug.bin") and name in archive.namelist():
            route.fulfill(body=archive.read(name), content_type="application/octet-stream")
        else:
            route.abort()

    page.route("**/*", serve)
    page.goto(origin + "#offline")
    return page.evaluate_handle(
        'async ([info, plan]) => (await import("./studio.js")).offline(info, plan)', [scene, plan]
    )


def _encode(output, fps, count, frame):
    with TemporaryDirectory(dir=output.parent) as temp:
        movie = Path(temp) / "video.mp4"
        command = [
            "ffmpeg", "-v", "error", "-f", "image2pipe", "-framerate", str(fps), "-i", "-",
            "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(movie),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
            for i in range(count):
                process.stdin.write(frame(i))
        if process.returncode:
            raise subprocess.CalledProcessError(process.returncode, command)
        movie.replace(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["render"])
    parser.add_argument("rollout", type=Path)
    parser.add_argument("--camera", type=Path, required=True, help="JSON camera keyframes and scene settings")
    parser.add_argument("--output", type=Path, help="MP4 file or preview directory (defaults to demo.mp4 or preview)")
    parser.add_argument("--resolution", default="1920x1080", help="Even WIDTHxHEIGHT")
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--preview", action="store_true", help="Save six sampled PNG frames instead of a movie")
    args = parser.parse_args()
    try:
        width, height = map(int, args.resolution.lower().split("x"))
    except ValueError:
        parser.error("Expected --resolution WIDTHxHEIGHT")
    if min(width, height, args.fps) <= 0 or width % 2 or height % 2:
        parser.error("Use positive FPS and positive even dimensions")
    output = args.output or Path("preview" if args.preview else "demo.mp4")
    if not args.preview and (output.suffix.lower() != ".mp4" or output.exists()):
        parser.error("Choose a new .mp4 output file")
    plan = json.loads(args.camera.read_text())
    if not isinstance(plan, dict) or set(plan) - {"scene", "trajectory", "keyframes", "env", "all"}:
        parser.error("Expected a camera object with scene, trajectory, keyframes, env and all")
    settings = _appearance(plan.get("scene", {}))
    with ZipFile(args.rollout) as archive:
        scene = json.loads(archive.read("scene.json"))
        env = plan.get("env", 0)
        if type(env) is not int or not 0 <= env < scene["count"] or type(plan.get("all", False)) is not bool:
            parser.error(f"Use a boolean all and an integer env in [0, {scene['count'] - 1}]")
        names = {layer["name"] for layer in scene["layers"]}
        missing = settings.get("layers", {}).keys() - names
        if missing:
            parser.error(f"Layers not captured: {sorted(missing)}. Available: {sorted(names)}")
        scene["debug"] = "debug.bin" in archive.namelist()
        samples = math.ceil(scene["duration"] / scene["step"]) + 1
        if archive.getinfo("motion.bin").file_size != samples * scene["count"] * scene["links"] * 28:
            parser.error("Motion data length does not match the captured scene")
        count = max(1, round(scene["duration"] * args.fps))
        if args.preview:
            scale = min(1, 960 / max(width, height))
            width, height = max(1, round(width * scale)), max(1, round(height * scale))
        try:
            from playwright.sync_api import sync_playwright
        except ImportError:
            parser.error("Install playwright and run 'python -m playwright install chromium' in the render environment")

        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page(viewport={"width": width, "height": height})
            render = _load(page, archive, scene, plan)

            def frame(i):
                return base64.b64decode(render.evaluate("(draw, t) => draw(t)", i / args.fps))

            if args.preview:
                output.mkdir(parents=True, exist_ok=True)
                for i in sorted({round(j * (count - 1) / 5) for j in range(6)}):
                    path = output / f"frame-{i:06d}.png"
                    path.write_bytes(frame(i))
                    print(f"{i / args.fps:.3f}s  {path}")
            else:
                output.parent.mkdir(parents=True, exist_ok=True)
                _encode(output, args.fps, count, frame)
                print(f"{count} frames at {args.fps} fps  {output}")
            browser.close()


if __name__ == "__main__":
    main()
