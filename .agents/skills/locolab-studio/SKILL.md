---
name: locolab-studio
description: Create or revise LocoLab robot showcase videos from a policy checkpoint or .llstudio capture. Plan camera moves, preview framing, and render a fixed-frame-rate MP4 offline.
---

# LocoLab Studio

Work from the LocoLab repository root. Keep the capture, camera JSON and final MP4 together. Reuse an existing capture when only the shot changes.

## Capture once

Run the requested task and checkpoint in the IsaacLab environment. For example, with `CKPT` pointing to a compatible Go2 policy:

```bash
python -m locolab.entrypoints.z_rl.play --task Velocity-Flat-Go2 --checkpoint "$CKPT" \
  --num_envs 1 --studio-capture 6 --studio-output run.llstudio
```

Use `rsl_rl.play` for RSL-RL. Capture runs without a viewer. Omit interactive viewer flags, `--video` and `--evaluate`. Choose a fresh path. Preserve the requested evaluation conditions.

Capture defaults to environment 0 without debug draws. For a group, use e.g. `--num_envs 4 --studio-all`. Add `--studio-layers command/base_velocity`, a comma-separated list of exact layer names or `--studio-layers all`. The available layers depend on the task. Prefer a short capture with all layers to discover names before recording expensive point clouds. Extra environments and dynamic layers require a fresh capture if omitted.

## Read the action

Inspect the ZIP directly. Times are seconds and link poses use world XYZ metres, Z up, followed by XYZW quaternions.

```python
import json, zipfile
import numpy as np

with zipfile.ZipFile("run.llstudio") as z:
    scene = json.loads(z.read("scene.json"))
    poses = np.frombuffer(z.read("motion.bin"), "<f4").reshape(-1, scene["count"], scene["links"], 7)
print(scene)
print(poses[::max(1, round(.5 / scene["step"])), :, 0, :3])
```

Use `linkNames` to identify feet and torso. Look for changes in speed, direction and height. Each index in `cuts` starts a new episode at `index * step`. Multi-environment captures store a separate list per environment in `cuts[env]`. Avoid presenting a reset as continuous motion.

## Direct the camera

Write `camera.json`. This six-second example follows a Go2 moving toward negative X. Adjust offsets and timing for the observed trajectory.

```json
{
  "scene": {"theme": "Onyx", "tone":"Neutral", "exposure":0.97, "terrainColor":"#363b43", "rim": 1.4},
  "trajectory": "orbit",
  "keyframes": [
    {"t":0,"position":[-1.75,-1.08,0.22],"target":[-0.1,0,-0.1],"fov":32,"relative":true},
    {"t":2.8,"position":[-0.55,-1.35,0.04],"target":[-0.23,0,-0.09],"fov":33,"relative":true},
    {"t":6,"position":[1.06,-1.95,0.76],"target":[-0.27,0,-0.09],"fov":33,"relative":true}
  ]
}
```

- Use strictly increasing nonnegative `t` values. The movie spans the capture duration. The camera holds its endpoint settings outside the keyed interval.
- Both points use simulation XYZ. With `relative: true` they are offsets from the smoothed root, in world axes even when the robot turns. With `false` they are absolute world points. Aim slightly ahead along travel and leave room below the feet.
- `fov` is vertical, 15–85 degrees. Start near 35°. Scale distance with `scene.extent`. For a wider shot, move back before increasing FOV.
- `orbit` uses shortest angular arcs. Add intermediate keys every 90° for a full circle. `spline` interpolates eye and target in XYZ. Check that the path clears terrain.
- Optional `scene` accepts Studio appearance settings. Themes are Pearl, Onyx, Sky and Sand. Choose contrast against the robot.
- Set `floorRoughness` from 0 for soft highlights to 1 for a matte floor. Try `"terrainColor": "#48525d", "floorRoughness": 0.35`.
- Use `"grid": true, "gridStyle": "cross", "gridSize": 0.5, "gridRadius": 10` for corner crosses. The default style is `"square"`. Cell size (0.1–5) and radius (1–50) are in meters. The grid starts off on terrain meshes.

## Select environments and overlays

Multi-environment captures show all robots by default. Set top-level `"env": 2, "all": false` to isolate environment 2 with its own debug data. With `"all": true`, `env` selects the root for relative keys. For a group shot, use world keys aimed at the midpoint of the observed root bounds. Inspect the spread first, since generated terrain can place robots far apart.

Use layer names from `scene.json` → `layers`. Recorded layers default to visible. Merge settings like these into the camera JSON alongside `keyframes`:

```json
{
  "env": 0, "all": true,
  "scene": {
    "layers": {
      "command/base_velocity": {
        "visible": true, "opacity": 0.95,
        "colors": {"goal": "#ffb52e", "current": "#00f4ee"}
      }
    }
  }
}
```

Use `visible: false` for a clean pass, `color` for a single tint and `opacity` in [0, 1]. For a recorded sensor, toggle `point_cloud`, `origin` and camera `frustum`. Terrain origins and static obstacles are shared. Check arrow tips and sensor extents as well as the robot when framing.

## Preview and deliver

Use a Python environment with Playwright, its Chromium browser and FFmpeg with libx264. A source checkout can run `PYTHONPATH=source/locolab python3 -m locolab.utils.viewer.studio_render` in place of `locolab-studio`. Rendering is independent of IsaacLab.

```bash
locolab-studio render run.llstudio --camera camera.json --preview --output preview
locolab-studio render run.llstudio --camera camera.json --output demo.mp4
ffprobe -v error -select_streams v:0 -show_entries stream=width,height,r_frame_rate,nb_frames,duration demo.mp4
```

Use the same `--resolution WIDTHxHEIGHT` and `--fps` for both commands. Defaults are 1920x1080 and 60. Preview samples up to six PNGs at the output aspect ratio. Inspect them for cropping, occlusion, distracting horizons and poor contrast. Revise the JSON until the action reads clearly. Check the final frame count against duration × fps rounded to the nearest whole frame. Return the movie and camera file with the task, checkpoint and any overrides used.
