"""Exercise Studio with a tiny MJCF, without starting Isaac or a browser."""

import argparse
import gzip
import json
import struct
import time
from contextlib import closing
from types import SimpleNamespace as NS
from urllib.request import urlopen

import numpy as np
import pytest
from locolab.utils.viewer import add_play_viewer_args, open_play_viewer, prepare_play_viewer
from locolab.utils.viewer.studio_server import StudioServer
from websockets.sync.client import connect


def _args(*options):
    parser = argparse.ArgumentParser()
    add_play_viewer_args(parser)
    return parser.parse_args(options)


@pytest.mark.parametrize(
    "options, native, expected",
    [
        ([], [], "headless"),
        (["--viser"], [], "LocoLab Viser"),
        (["--studio"], [], "LocoLab Studio"),
        (["--studio"], ["newton"], "newton, LocoLab Studio"),
    ],
)
def test_startup_visualizers(options, native, expected):
    from locolab.utils.startup import _summary_fields

    args = _args(*options)
    args.task = "demo"
    visualizers = [NS(backend=NS(visualizer_type=name)) for name in native]
    cfg = NS(sim=NS(visualizer_cfgs=visualizers, device="cpu", physics=None), scene=NS(num_envs=1))
    assert _summary_fields(args, cfg, "z_rl")["Visualizer"] == expected


def test_studio_is_opt_in():
    terrain = NS(retain_mesh=False)
    cfg = NS(scene=NS(terrain=terrain))
    prepare_play_viewer(_args(), cfg)
    assert not terrain.retain_mesh
    assert not open_play_viewer(None, _args()).paces
    with pytest.raises(SystemExit):
        _args("--studio", "--viser")
    prepare_play_viewer(_args("--studio"), cfg)
    assert terrain.retain_mesh


def test_studio_grid_center():
    from locolab.utils.viewer.studio_play import _grid_env

    line = np.array([[0, 0, 0], [8, 0, 0], [4, 0, 1]])
    square = np.array([[0, 0, 0], [4, 0, 0], [0, 4, 0], [4, 4, 0]])
    assert _grid_env(line) == 2
    assert _grid_env(square) is None


def test_studio_preserves_sharp_edges(tmp_path):
    from locolab.utils.viewer.mjviser_robot import RobotLinks
    from locolab.utils.viewer.studio_play import _visual_scene

    xml = tmp_path / "robot.xml"
    xml.write_text(
        '<mujoco><worldbody><body name="base"><freejoint/><geom type="box" size=".1 .2 .3" rgba="1 0 0 1"/>'
        "</body></worldbody></mujoco>"
    )
    links = RobotLinks(NS(cfg=NS(mjcf_path=str(xml)), body_names=["base"]))
    (mesh,) = _visual_scene(links).geometry.values()
    assert len(mesh.faces) == 12
    assert np.all(mesh.visual.vertex_colors == [255, 0, 0, 255])
    assert np.allclose(mesh.vertex_normals[mesh.faces], mesh.face_normals[:, None])


def test_studio_skips_busy_port(capsys):
    host = "127.0.0.1"
    with closing(StudioServer(host, 0, None, {})) as first:
        with closing(StudioServer(host, first.port, None, {"task": "second"})) as second:
            assert second.port > first.port
            url = f"http://{host}:{second.port}"
            banner = capsys.readouterr().out
            assert "╭" in banner and "LocoLab Studio" in banner and "╯" in banner
            assert url in banner and f"ws://{host}:{second.port}/stream" in banner
            with urlopen(f"{url}/scene.json", timeout=3) as response:
                assert json.load(response)["task"] == "second"


def test_studio_appearance_is_per_task(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    host = "127.0.0.1"
    scene = {"task": "lab/hand"}
    settings = {
        "theme": "Sand", "exposure": 0.8, "roughness": 0.6,
        "floorRoughness": 0.3,
        "grid": False, "gridRadius": 2.25, "gridStyle": "cross", "gridSize": 0.75,
    }

    def appearance(server):
        with urlopen(f"http://{host}:{server.port}/scene.json", timeout=3) as response:
            return json.load(response)["appearance"]

    with closing(StudioServer(host, 0, None, scene)) as first:
        assert appearance(first) == {}
        assert not (tmp_path / "locolab").exists()
        with connect(f"ws://{host}:{first.port}/stream") as ws:
            assert first.commands.get(timeout=3) == "connected"
            ws.send("appearance " + json.dumps(dict(settings, floorMetalness=0.15, floorReflectivity=0.85)))
            assert ws.recv(timeout=3) == "saved"
            assert first.commands.empty()
            for invalid in ({"exposure": -1}, {"gridStyle": "dots"}, {"gridSize": 0}, {"floorRoughness": 1.1}):
                ws.send("appearance " + json.dumps(invalid))
                assert ws.recv(timeout=3) == "save failed"
            assert appearance(first) == settings
        with closing(StudioServer(host, 0, None, {"task": "other"})) as other:
            assert appearance(other) == {}
        with closing(StudioServer(host, 0, None, scene)) as second:
            assert appearance(second) == settings
            with connect(f"ws://{host}:{second.port}/stream") as ws:
                ws.send("appearance {}")
                assert ws.recv(timeout=3) == "saved"
            assert appearance(first) == {}


def test_studio_bad_appearance_cache(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    path = tmp_path / "locolab/studio/hand.json"
    path.parent.mkdir(parents=True)
    with closing(StudioServer("127.0.0.1", 0, None, {"task": "hand"})) as server:
        for data in ("{", "[]", '{"theme":"unknown"}', '{"grid":"false"}', '{"exposure":NaN}'):
            path.write_text(data)
            with urlopen(f"http://127.0.0.1:{server.port}/scene.json", timeout=3) as response:
                assert json.load(response)["appearance"] == {}
        path.unlink()
        path.mkdir()
        with connect(f"ws://127.0.0.1:{server.port}/stream") as ws:
            ws.send('appearance {"theme":"Sky"}')
            assert ws.recv(timeout=3) == "save failed"
            ws.send("pause")
            assert server.commands.get(timeout=3) == "connected"
            assert server.commands.get(timeout=3) == "pause"


def test_studio_save_to_project(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    scene = {"task": "hand", "layers": [{"name": "target_cube"}, {"name": "camera"}]}
    cache = tmp_path / "cache/locolab/studio/hand.json"
    project = tmp_path / ".locolab/studio/hand.json"
    with closing(StudioServer("127.0.0.1", 0, None, scene)) as server:
        with connect(f"ws://127.0.0.1:{server.port}/stream") as ws:
            ws.send('appearance {"key":1.23}')
            assert ws.recv(timeout=3) == "saved"
            ws.send('layer 0 {"opacity":0.4,"color":"#ff00aa","visible":true}')
            assert ws.recv(timeout=3) == "saved"
            ws.send('layer 1 {"point_cloud":false,"origin":true,"frustum":true}')
            assert ws.recv(timeout=3) == "saved"
            assert not project.exists()
            ws.send("project")
            assert ws.recv(timeout=3) == "project saved"
            assert json.loads(project.read_text()) == json.loads(cache.read_text())
            ws.send('layer 0 {"opacity":2}')
            assert ws.recv(timeout=3) == "save failed"
            ws.send('appearance {"metalness":0.15}')
            assert ws.recv(timeout=3) == "project saved"
    assert json.loads(cache.read_text())["key"] == 1.23
    with closing(StudioServer("127.0.0.1", 0, None, scene)) as server:
        with urlopen(f"http://127.0.0.1:{server.port}/scene.json", timeout=3) as response:
            info = json.load(response)
        assert info["project"] and info["appearance"] == {"metalness": 0.15}
        assert info["layerSettings"]["target_cube"] == {"visible": True, "opacity": 0.4, "color": "#ff00aa"}
        assert info["layerSettings"]["camera"] == {"point_cloud": False, "origin": True, "frustum": True}


def test_studio_clear_current_profile(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    scene = {"task": "demo", "layers": [{"name": "command/base"}]}
    with closing(StudioServer("127.0.0.1", 0, None, scene)) as server:
        cache = server._settings
        with connect(f"ws://127.0.0.1:{server.port}/stream") as ws:
            assert server.commands.get(timeout=3) == "connected"
            ws.send('appearance {"terrainColor":"#221133"}')
            assert ws.recv(timeout=3) == "saved"
            ws.send("clear")
            assert ws.recv(timeout=3) == "cleared"
            assert not cache.exists() and server.commands.get(timeout=3) == "clear"
            ws.send('layer 0 {"colors":{"goal":"#0000aa","current":"#aabbcc"}}')
            assert ws.recv(timeout=3) == "saved"
            ws.send('layer 0 {"colors":{"goal":"red"}}')
            assert ws.recv(timeout=3) == "save failed"
            ws.send("project")
            assert ws.recv(timeout=3) == "project saved"
            ws.send("clear")
            assert ws.recv(timeout=3) == "cleared"
            assert server.commands.get(timeout=3) == "clear"
            assert json.loads(cache.read_text())["layers"]["command/base"]["colors"]["goal"] == "#0000aa"
    with closing(StudioServer("127.0.0.1", 0, None, scene)) as server:
        assert server.load_settings() == {}


def test_studio_stream_and_controls(tmp_path):
    xml = tmp_path / "robot.xml"
    xml.write_text(
        '<mujoco><worldbody><body name="base"><freejoint/><geom size=".1"/>'
        '<body name="sensor" pos="0 1 0"><geom size=".05" contype="0" conaffinity="0" mass=".1"/>'
        "</body></body></worldbody></mujoco>"
    )
    robot = NS(
        cfg=NS(mjcf_path=str(xml)),
        body_names=["base"],
        data=NS(
            body_pos_w=np.array([[[0.0, 0.0, 1.0]], [[5.0, 0.0, 1.0]]]),
            body_quat_w=np.tile([0.0, 0.0, 0.0, 1.0], (2, 1, 1)),
        ),
    )
    ghost = NS(opacity=0.3, poses=lambda cmd, sel: (np.ones((1, 2, 3)), np.tile([1.0, 0.0, 0.0, 0.0], (1, 2, 1))))
    motion = NS(motion=True, time_steps=[0], get_motion_ghost=lambda: ghost)
    env = NS(
        num_envs=2,
        step_dt=0.02,
        scene={"robot": robot},
        device="cpu",
        reset=lambda: None,
        command_manager=NS(_terms={"motion": motion}),
    )
    env.unwrapped = env
    args = _args("--studio", "--studio-port", "0", "--studio-project", str(tmp_path))
    args.task = "hand"
    settings = tmp_path / ".locolab/studio/hand.json"
    settings.parent.mkdir(parents=True)
    settings.write_text('{"layers":{"command/motion":{"visible":true,"opacity":0.5}}}')
    viewer = open_play_viewer(env, args)
    host = f"127.0.0.1:{viewer._server.port}"
    resets = []

    def advance():
        deadline = time.monotonic() + 3
        while viewer._server.commands.empty():
            assert time.monotonic() < deadline
            time.sleep(0.005)
        viewer.apply_reset(env, resets.append)
        viewer.after_step()
        packet = ws.recv(timeout=3)
        size = struct.unpack_from("<I", packet)[0]
        return json.loads(packet[4 : 4 + size]), np.frombuffer(packet, "<f4", offset=4 + size)

    try:
        assert viewer.paused
        with urlopen(f"http://{host}/scene.json", timeout=3) as response:
            scene = json.load(response)
        assert scene["links"] == 2 and scene["layers"][0]["ghost"]
        with urlopen(f"http://{host}/{scene['robot']}", timeout=3) as response:
            data = response.read()
            if response.headers.get("Content-Encoding") == "gzip":
                data = gzip.decompress(data)
            assert data.startswith(b"glTF")
            assert b'"link_1_' in data and b'"lod_' not in data
        with connect(f"ws://{host}/stream", origin=f"http://{host}", open_timeout=3) as ws:
            meta, poses = advance()
            assert not meta["paused"] and meta["enabled"]["command/motion"]
            assert meta["batches"][0][1] == "ghost"
            np.testing.assert_allclose(poses[7:14], [0, 1, 1, 0, 0, 0, 1])
            ws.send("debug 0 visible 0")
            assert not advance()[0]["batches"]
            ws.send("pause")
            assert advance()[0]["paused"]
            ws.send("env 1")
            np.testing.assert_allclose(advance()[1][:3], [5, 0, 1])
            ws.send("debug 0 visible 1")
            meta, poses = advance()
            assert meta["batches"][0][1] == "ghost"
            np.testing.assert_allclose(poses[14:21], [1, 1, 1, 0, 0, 0, 1])
            ws.send("clear")
            assert ws.recv(timeout=3) == "cleared"
            meta, _ = advance()
            assert not meta["batches"] and not meta["enabled"]["command/motion"]
            assert json.loads(settings.read_text()) == {}
            ws.send("all 1")
            assert advance()[1].size == 28
            ws.send("reset")
            assert advance()[0]["epoch"] == 1
            assert resets[0].tolist() == [True, True]
    finally:
        viewer.close()


def test_offline_capture_samples_every_policy_step(tmp_path):
    from zipfile import ZipFile

    from locolab.utils.viewer.studio_play import capture_rollout

    xml = tmp_path / "robot.xml"
    xml.write_text(
        '<mujoco><worldbody><body name="base"><freejoint/><geom size=".1"/>'
        '</body></worldbody></mujoco>'
    )
    robot = NS(
        cfg=NS(mjcf_path=str(xml)), body_names=["base"],
        data=NS(body_pos_w=np.zeros((2, 1, 3)), body_quat_w=np.tile([0.0, 0.0, 0.0, 1.0], (2, 1, 1))),
    )
    resets = []
    closed = []

    def step(t):
        robot.data.body_pos_w[:, 0, 0] = (t, 100)
        return t, None, [t == 2, False], None

    env = NS(
        scene={"robot": robot}, step_dt=.02, sim=NS(is_running=lambda: True),
        get_observations=lambda: 0, step=step, close=lambda: closed.append(True),
    )
    env.unwrapped = env

    def policy(t):
        return t + 1

    policy.reset = resets.append
    path = tmp_path / "test.llstudio"
    args = NS(task="test", studio_capture=.05, studio_output=path, studio_all=False, studio_layers=None)
    terrain = NS(retain_mesh=False)
    prepare_play_viewer(args, NS(scene=NS(terrain=terrain)))
    assert terrain.retain_mesh
    capture_rollout(env, policy, args)
    assert closed and len(resets) == 3
    with ZipFile(path) as archive:
        scene = json.loads(archive.read("scene.json"))
        assert scene["cuts"] == [2] and scene["duration"] == .05
        assert scene["linkNames"] == ["base"] and scene["terrain"] is None
        assert archive.read(scene["robot"]).startswith(b"glTF")
        poses = np.frombuffer(archive.read("motion.bin"), "<f4").reshape(-1, 7)
        np.testing.assert_array_equal(poses[:, 0], [0, 1, 2, 3])
    with pytest.raises(FileExistsError):
        prepare_play_viewer(args, None)
    args.studio_capture = float("nan")
    with pytest.raises(ValueError, match="positive"):
        prepare_play_viewer(args, None)


def test_offline_environments_and_debug_layers(tmp_path):
    from zipfile import ZipFile

    from locolab.utils.viewer.studio_play import capture_rollout

    xml = tmp_path / "robot.xml"
    xml.write_text('<mujoco><worldbody><body name="base"><freejoint/><geom size=".1"/></body></worldbody></mujoco>')
    positions = np.array([[[1., 0., 0.]], [[5., 0., 0.]]])
    robot = NS(
        cfg=NS(mjcf_path=str(xml)), body_names=["base"],
        data=NS(body_pos_w=positions, body_quat_w=np.tile([0., 0., 0., 1.], (2, 1, 1))),
    )
    sensor = NS(
        data=NS(pos_w=positions[:, 0], quat_w=robot.data.body_quat_w[:, 0],
                ray_hits_w=np.array([[[np.nan, 0, 0]], [[42, 0, 0]]])),
        cfg=NS(offset=NS(pos=[0, 0, 0], rot=[0, 0, 0, 1])),
    )
    terrain = NS(terrain_origins=positions[:, 0].copy())
    env = NS(
        num_envs=2, scene={"robot": robot, "scan": sensor, "ground": terrain}, step_dt=.02,
        sim=NS(is_running=lambda: True), get_observations=lambda: 0, close=lambda: None,
    )
    env.unwrapped = env

    def step(t):
        positions[:, 0, 0] += 1
        return t, None, [False, t == 1], None

    def policy(t):
        return t + 1

    env.step = step
    policy.reset = lambda dones: None
    args = NS(task="test", studio_capture=.04, studio_output=tmp_path / "multi.llstudio",
              studio_all=True, studio_layers="scan,ground")
    capture_rollout(env, policy, args)
    with ZipFile(args.studio_output) as archive:
        scene = json.loads(archive.read("scene.json"))
        assert scene["count"] == 2 and scene["cuts"] == [[], [1]]
        poses = np.frombuffer(archive.read("motion.bin"), "<f4").reshape(3, 2, 1, 7)
        np.testing.assert_array_equal(poses[:, :, 0, 0], [[1, 5], [2, 6], [3, 7]])
        samples = json.loads(archive.read("debug.json"))
        data = np.frombuffer(archive.read("debug.bin"), "<f4")
        frames = [{b[0]: b for b in frame} for frame in samples]
        assert frames[0]["ground/origin/0"] == frames[2]["ground/origin/0"]
        for frame in frames:
            batch = frame["scan/points/hit"]
            assert batch[4] == [0, 4] and data[batch[5]] == 42
    args.studio_output = tmp_path / "missing.llstudio"
    args.studio_layers = "unknown"
    with pytest.raises(ValueError, match="Available"):
        capture_rollout(env, policy, args)
    assert not args.studio_output.exists()
