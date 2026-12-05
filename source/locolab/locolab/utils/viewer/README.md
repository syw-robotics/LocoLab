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
| Orbit · Pan · Zoom | Drag · Right-drag · Scroll |
| Move · Move down / up · Recenter | **WASD** · **Q/E** · **F** |
| Camera · Debug layers | **C** · **L** |
| Hide / restore controls | **H** / **Esc** |
| Record / stop video | **V** or the red video button |

### Scene appearance

Open **Scene** to adjust the theme, exposure, tone mapping, lights, material, shadows and grid.
Drag a slider or type a value and press **Enter**. **Defaults** resets Scene settings.

**Scene** and **Layers** auto-save per task in `~/.cache/locolab/studio/<task>.json`.
This includes layer visibility, color, opacity and sensor options.
Click **Save to project** to copy the settings to `.locolab/studio/<task>.json`
in the play directory. Studio uses that file on subsequent launches.
Use `--studio-project DIR` to select a different project root.

### Camera paths

Open **Camera → Camera path & keyframes**. Press **K** to add a keyframe or use
**Record path → Stop & use** to replace the path. Drag keys to retime them.
The browser saves paths per task and viewer address.

### Debug layers and replay

Press **L** and enable the layers you want to capture. Click **Replay recent frames**
to review up to 30 seconds. **Sync to replay** aligns the camera path with playback.
**Go live** clears the replay.

## Viser

Use `--viser-host` and `--viser-port` to change the bind address and port.

- **Controls** — playback, environment, camera, `debug_viz` and depth preview.
- **Visualization** — robot meshes, terrain and sensors.
- **Controls → Replay** — record, scrub or export video. Debug overlays show live data.
- `--viser-low-bandwidth` reduces update rates and starts with one visible environment.
- Run `python scripts/tools/patch_viser.py` once, then use `--viser-cache-assets` to reuse meshes across refreshes.
