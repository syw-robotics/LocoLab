# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Film a checkpoint in the nominal environment through LocoLab's Newton GL visualizer.

The checkpoint plays as with ``locolab.entrypoints.z_rl.play`` in a single environment with every
randomization, push and observation noise switched off; the hand and the object start from their
nominal poses. Each policy step, the frame of the visualizer goes to ffmpeg. The camera is the one the task's
playback configuration gives the visualizer.

    # in source/dex_manip_locolab
    python scripts/tools/record_play_video.py --task Reorient-Cube-WujiHand2 --load_run <run> \
        --output logs/z_rl/wuji_hand2_cube_reorient/<run>/videos/play/rollout.mp4

LocoLab's own ``--video`` needs a newer Isaac Lab than the 3.0.0 release. Needs ``ffmpeg`` on the path.
"""

import subprocess
import sys
from pathlib import Path

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp
from locolab.entrypoints.z_rl.play import main


def add_arguments(parser):
    parser.add_argument("--output", type=Path, required=True, help="Video file to write (.mp4).")
    parser.add_argument("--seconds", type=float, default=40.0, help="Length of the video [s].")


def configure(args, env_cfg, agent_cfg):
    """A single nominal environment: no randomization, no pushes, no noise, nominal initial poses."""
    env_cfg.scene.num_envs = 1
    env_cfg.observations.policy.enable_corruption = False
    events = env_cfg.events
    for name, term in vars(events).items():
        if term is not None and term.mode in ("startup", "interval"):
            setattr(events, name, None)
    events.reset_hand_pitch = None
    events.open_fingers = None
    events.reset_object.func = mdp.reset_root_state_uniform
    events.reset_object.params = {
        "asset_cfg": events.reset_object.params["asset_cfg"],
        "pose_range": {},
        "velocity_range": {},
    }


class Filmer:
    """Forward a playback environment and send a visualizer frame to ffmpeg after every step."""

    def __init__(self, env, output: Path, steps: int):
        self._env, self._steps, self._count, self._encoder = env, steps, 0, None
        self._output = output

    def __getattr__(self, name):
        return getattr(self._env, name)

    def step(self, actions):
        result = self._env.step(actions)
        # The visualizers start with the first simulation step.
        viz = next(viz for viz in self._env.unwrapped.sim.visualizers if hasattr(viz, "render_rgb_array"))
        frame = viz.render_rgb_array()
        if self._encoder is None:
            height, width = frame.shape[:2]
            fps = round(1.0 / self._env.unwrapped.step_dt)
            self._output.parent.mkdir(parents=True, exist_ok=True)
            command = f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {width}x{height} -r {fps} -i -"
            command += " -vf scale=1280:-2 -c:v libx264 -pix_fmt yuv420p -crf 20"
            self._encoder = subprocess.Popen([*command.split(), str(self._output)], stdin=subprocess.PIPE)
        self._encoder.stdin.write(frame[..., :3].tobytes())
        self._count += 1
        if self._count == self._steps:
            self._encoder.stdin.close()
            if self._encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed to encode the video.")
            print(f"[INFO]: Wrote {self._count} frames to {self._output}")
            raise SystemExit(0)
        return result


if __name__ == "__main__":
    # Frames come from LocoLab's Newton GL visualizer, which the launcher only creates when asked for.
    if "--viz" not in sys.argv:
        sys.argv += ["--viz", "newton_gl"]
    main(
        add_arguments=add_arguments,
        configure=configure,
        wrap_env=lambda args, env: Filmer(env, args.output, round(args.seconds / env.unwrapped.step_dt)),
    )
