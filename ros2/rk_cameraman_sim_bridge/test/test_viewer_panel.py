"""三视图使用实际发布的栅格和同一帧 RGB，界面叠加不改变传感器。"""
import math
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import mujoco
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
import numpy as np

from rk_cameraman_sim_bridge.viewer.trajectory_overlay import PATH_STYLES, TrajectoryOverlay
from rk_cameraman_sim_bridge.viewer.viewer_panel import ViewerPanel, COST_COLORS, MAP_TOP, SIDE, PAD, panel_rect
from rk_cameraman_sim_bridge.viewer.simulation_viewer import SimulationViewer


def grid():
    msg = OccupancyGrid()
    msg.header.frame_id = "odom"
    msg.header.stamp.sec = 1
    msg.info.width, msg.info.height, msg.info.resolution = 2, 2, .5
    msg.info.origin.position.x = -2.
    msg.info.origin.position.y = 3.
    msg.info.origin.orientation.w = 1.
    msg.data = [-1, 0, 50, 100]
    return msg


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.panel = ViewerPanel(Mock())
        self.odom = SimpleNamespace(x_m=0., y_m=0., yaw_rad=0.)
        self.obs = SimpleNamespace(odometry=self.odom, time_s=1.1, odometry_valid=True)

    def test_costmap_axes_match_manual_view_and_use_rolling_origin(self):
        self.panel.receive_map(grid())
        canvas = self.panel.compose(self.obs, None, ())
        for x, y, value in [(0, 0, 100), (1, 0, 0), (0, 1, 50), (1, 1, -1)]:
            pixel = (PAD + SIDE//4 + x*SIDE//2, MAP_TOP + SIDE//4 + y*SIDE//2)
            self.assertEqual(canvas.getpixel(pixel), tuple(COST_COLORS[value]))
        self.odom.x_m, self.odom.y_m = -1.75, 3.25
        with_robot = self.panel.compose(self.obs, None, ())
        center = PAD+3*SIDE//4, MAP_TOP+3*SIDE//4
        self.assertNotEqual(with_robot.getpixel(center), canvas.getpixel(center))

    def test_expired_map_and_invalid_odometry_do_not_display_cached_obstacles(self):
        empty = np.asarray(self.panel.compose(self.obs, None, ()))[MAP_TOP:MAP_TOP+SIDE]
        self.panel.receive_map(grid())
        self.obs.time_s = 2.
        stale = np.asarray(self.panel.compose(self.obs, None, ()))[MAP_TOP:MAP_TOP+SIDE]
        np.testing.assert_array_equal(stale, empty)
        self.obs.time_s, self.obs.odometry_valid = 1.1, False
        invalid = np.asarray(self.panel.compose(self.obs, None, ()))[MAP_TOP:MAP_TOP+SIDE]
        np.testing.assert_array_equal(invalid, empty)

    def test_time_reset_accepts_a_new_map_and_never_reuses_an_old_frame(self):
        msg = grid()
        self.panel.receive_map(msg)
        self.obs.time_s = 0.
        canvas = self.panel.compose(self.obs, None, ())
        self.assertIsNone(self.panel.grid)
        msg.header.stamp.sec = 0
        self.panel.receive_map(msg)
        self.assertIsNotNone(self.panel.grid)
        rgb = np.zeros((240, 320, 3), dtype=np.uint8)
        filled = self.panel.compose(self.obs, rgb, ())
        self.assertNotEqual(filled.getpixel((120, 100)), canvas.getpixel((120, 100)))
        self.assertEqual(self.panel.compose(self.obs, None, ()).getpixel((120, 100)), canvas.getpixel((120, 100)))

    def test_bad_data_are_ignored(self):
        msg = grid()
        msg.header.frame_id = "map"
        self.panel.receive_map(msg)
        self.assertIsNone(self.panel.grid)
        msg.header.frame_id = "odom"
        msg.info.width = 3
        self.panel.receive_map(msg)
        self.assertIsNone(self.panel.grid)

    def test_rgb_and_map_fit_resized_window_without_covering_the_scene(self):
        frame = np.full((240, 320, 3), (12, 128, 214), dtype=np.uint8)
        frame.setflags(write=False)
        canvas = self.panel.compose(self.obs, frame, ())
        for width, height in ((721, 455), (1280, 800), (1920, 1080)):
            rect = panel_rect(width, height)
            self.assertGreater(rect.left, width//2)
            self.assertLessEqual(rect.left + rect.width, width)
            self.assertGreaterEqual(rect.bottom, 0)
            self.assertLessEqual(rect.bottom + rect.height, height)
            self.assertEqual(rect.width % 4, 0)
            image = canvas.resize((rect.width, rect.height))
            self.assertEqual(image.getpixel((rect.width//2, rect.height//4)), (12, 128, 214))

    def test_busy_renderer_never_blocks_or_overwrites_an_inflight_scene(self):
        viewer = SimulationViewer.__new__(SimulationViewer)
        viewer.pending = Event()
        viewer.pending.set()
        viewer.sidebar = first = object()
        viewer.present(self.obs, None)
        self.assertIs(viewer.sidebar, first)

    def test_2d_paths_remain_in_odom_and_expire_with_3d_paths(self):
        overlay = TrajectoryOverlay(Mock())
        path = Path()
        path.header.frame_id = "odom"
        path.header.stamp.sec = 1
        pose = PoseStamped()
        pose.pose.position.x = 2.
        path.poses = [pose]
        overlay.receive(PATH_STYLES[0], path)
        _, xy, _ = next(overlay.visible(1.1))
        np.testing.assert_allclose(xy, [[2., 0.]])
        scene = mujoco.MjvScene(mujoco.MjModel.from_xml_string("<mujoco/>"), maxgeom=2)
        overlay.draw(scene, overlay.visible(1.1), self.odom, (-8., 3.), math.pi/2)
        self.assertEqual(scene.ngeom, 1)
        np.testing.assert_allclose(scene.geoms[0].pos[:2], [-8., 5.], atol=1e-6)
        # 本帧里程计原点和航向改变时，只重投影三维箭头，保留它距车身 1 m 的偏移。
        self.odom.x_m, self.odom.yaw_rad = 1., math.pi/2
        overlay.draw(scene, overlay.visible(1.2), self.odom, (-8., 3.), math.pi/2)
        np.testing.assert_allclose(scene.geoms[1].pos[:2], [-7., 3.], atol=1e-6)
        np.testing.assert_array_equal(xy, [[2., 0.]])
        self.assertEqual(list(overlay.visible(1.7)), [])
