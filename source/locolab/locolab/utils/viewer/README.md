# Viewer

Use either `--studio` or `--viser` with Z-RL, RSL-RL or `scripts/tools/random_agent.py`.
Open the URL printed in the terminal.

```bash
python -m locolab.entrypoints.z_rl.play --task Tracking-Flat-G1 --studio
python -m locolab.entrypoints.rsl_rl.play --task Velocity-Flat-Go2-Play --viser
```

## LocoLab Studio

Studio starts at `127.0.0.1:8080` and skips busy ports. Use `--studio-host` and `--studio-port` to change it.
Playback pauses when no browser is connected.
For remote access, keep the default loopback binding and forward the printed port with
`ssh -L 8080:127.0.0.1:8080 user@host`. Studio has no authentication.

| Action | Control |
| --- | --- |
| Play / pause · Reset | **Space** · **R** |
| Select robot or show all | Top-right environment menu |
| Follow robot / Fixed world | Top-right environment menu → Camera |
| Orbit · Pan · Zoom | Drag · Right-drag · Scroll |
| Move · Move down / up · Recenter | **WASD** · **Q/E** · **F** |
| Camera · Debug layers | **C** · **L** |
| Hide / restore controls | **H** / **Esc** |
| Record / stop video | **V** or the red video button |

### Scene appearance

Open **Scene** to adjust the theme, exposure, tone mapping, lights, material, shadows and grid.
Drag a slider or type a value and press **Enter**. **Defaults** resets Scene settings.

Under **Ground**, lower **Roughness** for soft highlights or set it to 1 for a matte floor.
**Ground grid** sets cell size and radius in meters. Choose **Squares** or **Corner crosses**.
The grid starts on for flat planes and off for terrain meshes.

**Scene** and **Layers** auto-save per task in `~/.cache/locolab/studio/<task>.json`.
**Clear** resets the active cache or project settings for this task and keeps camera paths.
Click **Save to project** to copy the settings to `.locolab/studio/<task>.json`
in the play directory. Studio uses that file on subsequent launches.
Use `--studio-project DIR` to select a different project root.

### Camera paths

Open **Camera → Camera path & keyframes**. Press **K** to add a keyframe or use
**Record path → Stop & use** to replace the path. Drag keys to retime them.
Copy selected keys with **Ctrl/⌘ C**, move the playhead and press **Ctrl/⌘ V** to paste.
The browser saves paths per task and viewer address.

### Debug layers and replay

Press **L** and enable the layers you want to capture. Click **Replay recent frames**
to review up to 30 seconds. **Sync to replay** aligns the camera path with playback.
**Go live** clears the replay.

### Offline video

Capture with Z-RL or RSL-RL in the IsaacLab environment. Set `CKPT` to the policy path.

```bash
python -m locolab.entrypoints.z_rl.play --task Velocity-Flat-Go2 --checkpoint "$CKPT" \
    --num_envs 4 --studio-all --studio-layers command/base_velocity --studio-capture 6 --studio-output run.llstudio
```

The capture contains the scene assets, per-step link poses and reset boundaries. The simulation exits after capture.
Omit `--studio-all` for environment 0 only. Use `--studio-layers all` or comma-separated Studio layer names
to record debug draws. Omit the flag to skip debug sampling.
In `camera.json`, use `"all": false, "env": 2` to isolate one robot or `"all": true` to show all and follow `env`.
Adjust visibility, opacity, colors and sensor options under `scene.layers`.
For a glossy floor with crosses every 0.5 m, include these camera settings:

```json
{"scene": {"terrainColor": "#48525d", "floorRoughness": 0.25,
           "grid": true, "gridStyle": "cross", "gridSize": 0.5, "gridRadius": 10}}
```

See the [Studio skill](../../../../../.agents/skills/locolab-studio/SKILL.md) for examples and framing guidance.

Rendering needs Playwright, Chromium and FFmpeg with libx264. In a separate render environment,
install `playwright` and run `python -m playwright install chromium`. From the repository root:

```bash
PYTHONPATH=source/locolab python -m locolab.utils.viewer.studio_render render run.llstudio --camera camera.json --preview
PYTHONPATH=source/locolab python -m locolab.utils.viewer.studio_render render run.llstudio --camera camera.json --output demo.mp4
```

Installing LocoLab registers `locolab-studio` as a shortcut for `python -m locolab.utils.viewer.studio_render`.
The optional `studio` extra includes Playwright. Use `--resolution 3840x2160 --fps 60` for UHD.

## Viser

Use `--viser-host` and `--viser-port` to change the bind address and port.

- **Controls** — playback, environment, camera, `debug_viz` and depth preview.
- **Visualization** — robot meshes, terrain and sensors.
- **Controls → Replay** — record, scrub or export video. Debug overlays show live data.
- `--viser-low-bandwidth` reduces update rates and starts with one visible environment.
- Run `python scripts/tools/patch_viser.py` once, then use `--viser-cache-assets` to reuse meshes across refreshes.
