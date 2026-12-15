import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from rk_cameraman_sim_bridge.depth_projection import DepthProjection
from rk_cameraman_sim_bridge.simulation_node import SimulationNode, make_world


class DepthCalibrationTests(unittest.TestCase):
    # 左目校正投影 P1 从 1280×1080 按像素中心缩放到 160×120。
    intrinsics = np.array([[66.9446332263, 0., 80.5709362030],
                           [0., 59.5063406456, 57.6158972846],
                           [0., 0., 1.]])

    def test_camera_info_matches_depth_backprojection(self):
        bridge = Mock()
        bridge.sim.recovery_enabled = False
        bridge.depth = DepthProjection(9.5, "smoke")
        bridge.image_pub.get_subscription_count.return_value = 1
        bridge.camera_info.get_subscription_count.return_value = 1
        pose = SimpleNamespace(quaternion_wxyz=np.array([1., 0., 0., 0.]), position_m=(0., 0., .4))
        observation = SimpleNamespace(time_s=1., base_in_odom=pose)
        u, v, z = 126, 31, 2.
        frame = np.full((120, 160), np.nan)
        frame[v, u] = z
        SimulationNode.publish_depth(bridge, observation, frame)
        info = bridge.camera_info.publish.call_args.args[0]
        image = bridge.image_pub.publish.call_args.args[0]
        self.assertEqual((image.width, image.height, image.encoding), (160, 120, "32FC1"))
        self.assertEqual(image.header, info.header)
        self.assertEqual(list(info.d), [0.]*5)
        np.testing.assert_allclose(np.reshape(info.k, (3, 3)), self.intrinsics, atol=1e-8)
        np.testing.assert_allclose(np.reshape(info.p, (3, 4))[:, :3], self.intrinsics, atol=1e-8)
        expected = np.linalg.solve(self.intrinsics, [u*z, v*z, z])
        np.testing.assert_allclose(bridge.depth.rays[v, u]*z, expected, atol=1e-8)
        obstacles = bridge.obstacle_pub.publish.call_args.args[0]
        np.testing.assert_allclose(np.frombuffer(obstacles.data, dtype="<f4"), expected, atol=1e-7)

    @unittest.skipUnless(os.environ.get("V20_TEST_RGBD") == "1", "需要启用 MuJoCo 离屏渲染")
    def test_mujoco_renders_off_axis_markers_at_calibrated_pixels(self):
        with TemporaryDirectory() as directory:
            path = make_world("track", "flat", Path(directory))
            camera = ET.parse(path).find(".//camera[@name='navigation_depth']")
        # 在无其他几何的最小场景中保留生产相机的投影属性。
        del camera.attrib["pos"], camera.attrib["xyaxes"]
        scene = ET.fromstring('<mujoco><visual><global offwidth="160" offheight="120"/>'
                              '</visual><worldbody/></mujoco>')
        world = scene.find("worldbody")
        world.append(camera)
        centers = ((0., 0., 2.), (.7, -.6, 2.), (-.8, .8, 2.))
        for x, y, z in centers:
            ET.SubElement(world, "geom", type="sphere", pos=f"{x} {-y} {-z}", size=".055")
        model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, height=120, width=160) as renderer:
            renderer.enable_segmentation_rendering()
            renderer.update_scene(data, camera="navigation_depth")
            geom_id = renderer.render()[..., 0]
        for index, center in enumerate(centers):
            with self.subTest(center=center):
                y, x = np.nonzero(geom_id == index)
                self.assertGreater(len(x), 0)
                pixel = self.intrinsics@center
                np.testing.assert_allclose([x.mean(), y.mean()], pixel[:2]/pixel[2], atol=.6)
