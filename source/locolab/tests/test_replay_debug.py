"""Replay stores robot motion while debug geometry follows the current scene."""

from types import SimpleNamespace as NS

import numpy as np
import trimesh

from locolab.utils.viewer import debug_vis
from locolab.utils.viewer._viser import viser
from locolab.utils.viewer.debug_vis import DebugScene, draw_debug


def test_live_debug_geometry_and_visibility(monkeypatch):
    class FootPoints:
        cfg = NS(visualizer_cfg=None)
        data = NS(points_pos_w=np.array([[[1., 0., 0.], [2., 0., 0.]]]),
                  penetration_offset=np.array([[[0., 0., 0.], [0., 0., .1]]]))

    monkeypatch.setattr(debug_vis, "VolumePoints", FootPoints)
    foot = FootPoints()
    marker = NS(visual_material=NS(diffuse_color=(1., 0., 0.), opacity=0.5))
    edges = np.array([[0., 0., 0., 1., 1., 1.]])
    obstacle = NS(edges_pyt=edges, cfg=NS(cylinder_radius=.05, visualizer=NS(markers={"cylinder": marker})))
    box = NS(edges_pyt=edges, box_bounds_pyt=edges, cfg=NS(visualizer=NS(markers={"box": marker})))
    goal = NS(pos_command_w=np.array([[3., 0., 0.]]), heading_command_w=np.array([0.]),
              robot=NS(data=NS(root_pos_w=np.zeros((1, 3)))))
    mesh = trimesh.creation.box()
    ghost_xyz = np.array([[[4., 0., 0.]]])
    ghost = NS(color=(1., 1., 1.), opacity=.4, bodies=NS(meshes=[mesh], mesh_links=[0]),
               poses=lambda *args, **kwargs: (ghost_xyz, np.array([[[1., 0., 0., 0.]]])))
    motion = NS(motion=True, time_steps=[0], get_motion_ghost=lambda: ghost)
    sensor = NS(data=NS(ray_hits_w=np.array([[[5., 0., 0.]]])))
    terms = [("foot", foot), ("edge", obstacle), ("box", box), ("goal", goal), ("motion", motion),
             ("terrain", NS(terrain_origins=np.array([[6., 0., 0.]]))), ("ray", sensor)]
    enabled = dict.fromkeys((name for name, _ in terms), True)
    server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
    try:
        scene = DebugScene(server)
        draw_debug(scene, terms, enabled, slice(None))
        edge_handle = scene._batches["edge/edges"]._handle
        assert scene._batches["box/edges"]._handle.visible
        for name, x in [("foot/sphere", 1), ("foot/sphere_penetrated", 2), ("goal/target", 3), ("ray/points/hit", 5)]:
            np.testing.assert_allclose(scene._batches[name]._handle.batched_positions, [[x, 0., 0.]])
        np.testing.assert_allclose(scene._ghosts["motion"][1][0].batched_positions, [[4., 0., 0.]])
        np.testing.assert_allclose(scene._lines["goal/path"].points[0, 1], [3., 0., 0.])
        np.testing.assert_allclose(scene._frames["terrain/origin"].batched_positions, [[6., 0., 0.]])
        foot.data.points_pos_w += 10
        foot.data.penetration_offset[:] = 0
        goal.pos_command_w += 10
        ghost_xyz += 10
        sensor.data.ray_hits_w += 10
        enabled["box"] = False
        draw_debug(scene, terms, enabled, slice(None))
        assert "box/edges" not in scene._batches
        assert scene._batches["foot/sphere_penetrated"]._handle is None

        assert scene._batches["edge/edges"]._handle is edge_handle
        enabled["foot"] = enabled["motion"] = False
        draw_debug(scene, terms, enabled, slice(None))
        assert "foot/sphere" not in scene._batches and not scene._ghosts["motion"][1][0].visible
    finally:
        server.stop()


def test_replay_uses_current_terrain_and_debug_switches(tmp_path):
    from locolab.utils.viewer.viser_play import ViserPlayViewer

    class Scene(dict):
        marker = NS(visual_material=NS(diffuse_color=(1., 0., 0.), opacity=0.5))
        edge = NS(edges_pyt=np.array([[0., 0., 0., 1., 0., 0.]]),
                  cfg=NS(debug_vis=False, cylinder_radius=.05, visualizer=NS(markers={"cylinder": marker})))
        terrain = NS(terrain_mesh=trimesh.creation.box(), virtual_obstacles={"step": edge})

    xml = tmp_path / "robot.xml"
    xml.write_text('<mujoco><worldbody><body name="base"><freejoint/><geom size=".1"/></body></worldbody></mujoco>')
    articulation = NS(cfg=NS(mjcf_path=str(xml)), body_names=["base"],
                      data=NS(body_pos_w=np.zeros((2, 1, 3)),
                              body_quat_w=np.tile([0., 0., 0., 1.], (2, 1, 1))))
    goal = NS(cfg=NS(debug_vis=True), pos_command_w=np.ones((2, 3)), heading_command_w=np.zeros(2),
              robot=NS(data=NS(root_pos_w=np.zeros((2, 3)))))
    origins = NS(cfg=NS(debug_vis=True), terrain_origins=np.zeros((2, 3)))
    env = NS(num_envs=2, scene=Scene(robot=articulation, terrain=origins), common_step_counter=0,
             command_manager=NS(_terms={"goal": goal}))
    env.unwrapped = env
    viewer = ViserPlayViewer(env, host="127.0.0.1", port=0)
    clip = viewer._replay

    def update(action=None):
        if action is not None:
            clip._commands.put(action)
        viewer._last_debug_update = 0
        viewer._last_update = 0
        viewer.update()

    try:
        update("record")
        env.common_step_counter += 1
        articulation.data.body_pos_w[..., 0] = 2
        update()
        update("record")
        assert len(clip.frames) == 2
        assert set(vars(clip.frames[0])) == {"tick", "positions", "rotations"}

        goal.pos_command_w[:] = 7
        update(0)
        assert viewer._terrain_handle.visible
        scene = viewer._robot_view.scene
        np.testing.assert_array_equal(scene._last_body_xpos[:, 1, 0], [0, 0])
        goal_handle = viewer._debug_scene._batches["command/goal/target"]._handle
        np.testing.assert_allclose(goal_handle.batched_positions, np.full((2, 3), 7.))
        assert "terrain/origin" in viewer._debug_scene._frames

        layer = "virtual_obstacle/step"
        assert f"{layer}/edges" not in viewer._debug_scene._batches
        viewer._debug_enabled[layer] = True
        update()
        assert viewer._debug_scene._batches[f"{layer}/edges"]._handle.visible
        viewer._debug_enabled[layer] = False
        update(1)
        assert f"{layer}/edges" not in viewer._debug_scene._batches
        np.testing.assert_array_equal(scene._last_body_xpos[:, 1, 0], [2, 2])
        update("live")
        assert viewer._terrain_handle.visible
    finally:
        viewer.close()
