"""验证导航打包边界和拆包前后的启动契约。"""

from importlib import import_module
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from packaging.requirements import Requirement
from packaging.utils import canonicalize_name
import yaml


NAV_PACKAGE = Path(__file__).resolve().parents[1]
SIM_PACKAGE = 'rk_cameraman_sim_bridge'
BRINGUP = NAV_PACKAGE.parent/'rk_cameraman_bringup'/'launch'


def setup_metadata():
    with patch('setuptools.setup') as setup:
        run_path(str(NAV_PACKAGE/'setup.py'))
    return setup.call_args.kwargs


class NavigationParametersTest(unittest.TestCase):
    def test_monitors_keep_publishing_stops_without_extending_depth_freshness(self):
        from rk_cameraman_nav2.bringup import write_parameters

        template = NAV_PACKAGE/'config'/'nav2_params.yaml'
        with TemporaryDirectory() as folder:
            path, _ = write_parameters(template, Path(folder), 3., 9.5, 'external_limited')
            params = yaml.safe_load(Path(path).read_text())
        for name in ('collision_monitor', 'passage_collision_monitor', 'rotation_collision_monitor'):
            monitor = params[name]['ros__parameters']
            self.assertGreaterEqual(monitor['stop_pub_timeout'], 10.)
            self.assertEqual(monitor['source_timeout'], .20)

    def test_external_follow_path_uses_lateral_aware_sampling(self):
        from rk_cameraman_nav2.bringup import write_parameters

        template = NAV_PACKAGE/'config'/'nav2_params.yaml'
        with TemporaryDirectory() as folder:
            path, _ = write_parameters(template, Path(folder), 3., 9.5, 'external_limited')
            config = yaml.safe_load(Path(path).read_text())['controller_server']['ros__parameters']
        self.assertEqual(config['controller_plugins'], ['FollowPath', 'Align'])
        path = config['FollowPath']
        self.assertEqual(path['max_vel_x'], 3.)
        self.assertEqual(path['lateral_acceleration_limit'], 1.6)
        self.assertAlmostEqual(path['spin_transition_yaw_rate'], 1.6/3.)
        self.assertIn('Braking', path['critics'])
        self.assertIn('VisualTracking', path['critics'])
        speeds = path['Braking']['speeds_m_s']
        distances = path['Braking']['distances_m']
        self.assertEqual(distances[speeds.index(3.)], 5.90)
        self.assertEqual(distances[speeds.index(3.15)], 6.45)

    def test_external_limited_profile_can_request_high_speed_without_extending_stop_envelope(self):
        from rk_cameraman_nav2.bringup import navigation_limits
        from rk_cameraman_nav2.velocity_safety import command_limits, motion_yaw_limit, speed_for_clearance

        self.assertEqual(navigation_limits('3.50', '', reference='external_limited'), (3.5, 9.5))
        self.assertEqual(command_limits('guided', 1.3, yaw_limit=.70), (1.3, .70))
        self.assertEqual(command_limits('guided', 3.5, yaw_limit=.70), (3.5, .70))
        self.assertAlmostEqual(motion_yaw_limit(.70, 3.5), 1.6/3.5)
        self.assertEqual(speed_for_clearance(9.5), 3.)

    def test_rated_depth_coverage_is_preserved_after_braking_calibration(self):
        from rk_cameraman_nav2.bringup import navigation_limits

        self.assertEqual(navigation_limits('3.0', ''), (3.0, 9.5))
        with self.assertRaises(ValueError):
            navigation_limits('3.0', '8.0')

    def check_parameters(self, speed, depth, expected):
        from rk_cameraman_nav2.bringup import write_parameters

        template = NAV_PACKAGE/'config'/'nav2_params.yaml'
        before = template.read_bytes()
        with TemporaryDirectory() as folder:
            generated, horizon = write_parameters(template, Path(folder), speed, depth)
            generated = Path(generated)
            self.assertEqual(generated.parent, Path(folder))
            self.assertNotIn('&id', generated.read_text())
            parameters = yaml.safe_load(generated.read_text())
        self.assertEqual(template.read_bytes(), before)

        controller = parameters['controller_server']['ros__parameters']
        self.assertTrue(controller['use_sim_time'])
        self.assertEqual(controller['controller_frequency'], 20.)
        self.assertEqual(controller['speed_limit_topic'], 'navigation/controller_speed_limit')
        self.assertEqual(controller['Align']['max_vel_x'], 0.)
        dwb = controller['FollowPath']
        self.assertEqual(dwb['trajectory_generator_name'], 'rk_cameraman_dwb_critics::LateralAwareTrajectoryGenerator')
        self.assertEqual((dwb['sim_time'], horizon), (1.7, 1.7))
        self.assertEqual((dwb['acc_lim_x'], dwb['decel_lim_x']), (.74, -.74))
        self.assertEqual((dwb['max_vel_x'], dwb['max_speed_xy'], dwb['max_vel_theta']), (speed, speed, .80))
        costmap = parameters['local_costmap']['local_costmap']['ros__parameters']
        self.assertTrue(costmap['rolling_window'])
        self.assertTrue(costmap['track_unknown_space'])
        self.assertEqual((costmap['update_frequency'], costmap['publish_frequency']), (20., 10.))
        self.assertEqual(costmap['obstacles']['marking']['topic'], '/navigation/obstacle_points')
        self.assertEqual(costmap['obstacles']['clearing']['topic'], '/navigation/clearing_points')
        self.assertEqual(costmap['obstacles']['marking']['obstacle_max_range'], depth)
        self.assertEqual(costmap['obstacles']['clearing']['raytrace_max_range'], depth)
        monitor = parameters['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['cmd_vel_in_topic'], 'navigation/cmd_vel_raw')
        self.assertEqual(monitor['cmd_vel_out_topic'], 'navigation/cmd_vel_filtered')
        self.assertEqual(monitor['front_stop']['action_type'], 'stop')
        passage = parameters['passage_collision_monitor']['ros__parameters']
        self.assertIn('passage_collision_monitor', parameters['lifecycle_manager']['ros__parameters']['node_names'])
        self.assertEqual(passage['cmd_vel_in_topic'], monitor['cmd_vel_in_topic'])
        self.assertEqual(passage['cmd_vel_out_topic'], 'navigation/passage/cmd_vel_filtered')
        self.assertEqual(passage['front_stop']['points'], [.57, .38, .57, -.38, -.20, -.38, -.20, .38])
        self.assertEqual(passage['front_stop']['action_type'], 'stop')
        turn_monitor = parameters['rotation_collision_monitor']['ros__parameters']
        self.assertEqual(turn_monitor['cmd_vel_in_topic'], monitor['cmd_vel_in_topic'])
        self.assertEqual(turn_monitor['cmd_vel_out_topic'], 'navigation/rotation/cmd_vel_filtered')
        self.assertEqual(turn_monitor['rotation_stop']['type'], 'circle')
        self.assertEqual(turn_monitor['rotation_stop']['max_points'], 0)
        extent, resolution, granularity, evaluation, prune = expected
        self.assertEqual((costmap['width'], costmap['height'], costmap['resolution']), (extent, extent, resolution))
        self.assertEqual((dwb['linear_granularity'], dwb['publish_evaluation']), (granularity, evaluation))
        self.assertEqual(dwb['forward_prune_distance'], prune)
        self.assertEqual(monitor['front_stop']['points'], [.57, .60, .57, -.60, -.20, -.60, -.20, .60])

    def test_default_guided_parameters(self):
        self.check_parameters(1.30, 4.50, (10, .05, .025, True, 3.01))

    def test_high_speed_increases_depth_coverage_with_the_same_near_stop(self):
        self.check_parameters(2.00, 6.00, (13, .10, .05, False, 4.20))


    def test_visual_align_uses_the_same_default_braking_rule(self):
        from rk_cameraman_nav2.bringup import navigation_limits, write_parameters

        self.assertEqual(navigation_limits(".65", "", reference="visual"), (.65, 4.5))
        template = NAV_PACKAGE/'config'/'nav2_params.yaml'
        with TemporaryDirectory() as folder:
            generated, _ = write_parameters(template, Path(folder), 3., 9.5, "visual",
                                            diagnostic_candidates=True)
            config = yaml.safe_load(Path(generated).read_text())
            write_parameters(template, Path(folder), .80, 4.5, "visual")
            slow = yaml.safe_load(Path(generated).read_text())
        controller = config['controller_server']['ros__parameters']
        self.assertEqual(controller['speed_limit_topic'], 'navigation/controller_speed_limit')
        self.assertIn('Align', controller['controller_plugins'])
        self.assertEqual(controller['Align']['max_vel_x'], 0.)
        self.assertTrue(controller['FollowPath']['publish_evaluation'])
        monitor = config['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['front_stop']['points'][:2], [.57, .60])
        slow_monitor = slow['collision_monitor']['ros__parameters']
        self.assertEqual(slow_monitor['front_stop']['points'][:2], [.57, .38])


class NavigationPackageTest(unittest.TestCase):
    def test_public_launches_have_no_braking_profile_arguments(self):
        for name in ('bringup', 'follow', 'navigation', 'simulation'):
            launch_file = BRINGUP/f'{name}.launch.py'
            with self.subTest(launch_file=launch_file.name):
                description = run_path(str(launch_file))['generate_launch_description']()
                arguments = {argument.name for argument in description.get_launch_arguments()}
                self.assertFalse(arguments & {'dynamic_stop', 'stop_corridor_clearance'})

    def test_navigation_is_independent_of_follow_and_simulation(self):
        manifest = ElementTree.parse(NAV_PACKAGE/'package.xml').getroot()
        dependencies = {element.text.strip() for element in manifest if element.tag.endswith('depend')}
        self.assertFalse(dependencies & {SIM_PACKAGE, 'rk_cameraman_sim', 'rk_cameraman_follow',
                                         'rk_cameraman_bringup', 'rk_cameraman_follow_interfaces'})
        python_dependencies = {canonicalize_name(Requirement(raw).name)
                               for raw in setup_metadata()['install_requires']}
        self.assertFalse(python_dependencies & {canonicalize_name(SIM_PACKAGE), 'rk-cameraman-sim',
                                                'rk-cameraman-follow'})

    def test_navigation_and_reference_publisher_are_console_entries(self):
        declarations = setup_metadata()['entry_points']['console_scripts']
        entries = dict(line.split('=', 1) for line in declarations)
        entries = {name.strip(): target.strip() for name, target in entries.items()}
        for executable in ('reference_path_publisher', 'local_navigation'):
            module, entry_point = entries[executable].split(':', 1)
            self.assertTrue(module.startswith('rk_cameraman_nav2.'))
            self.assertTrue(callable(getattr(import_module(module), entry_point)))

    def test_shared_simulation_launch_preserves_overrides(self):
        launch_file = BRINGUP/'simulation.launch.py'
        include = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file)))
        context = LaunchContext()
        overrides = {'scene': 'follow-open', 'reference': 'visual', 'max_speed': '2.0',
                     'manual_person': 'true', 'viewer': 'true', 'rviz_software': 'true',
                     'diagnostic_candidates': 'true',
                     'hil': 'loopback', 'duration': '1.0'}
        context.launch_configurations.update(overrides)
        actions = include.execute(context)
        for action in actions:
            if isinstance(action, SetLaunchConfiguration):
                action.execute(context)
        self.assertEqual(Path(include.launch_description_source.location), launch_file)
        arguments = {arg.name: arg for arg in actions[-1].get_launch_arguments()}
        self.assertTrue(overrides.keys() <= arguments.keys())
        self.assertNotIn('dynamic_stop', arguments)
        self.assertEqual(float(perform_substitutions(LaunchContext(), arguments['max_speed'].default_value)), 1.30)
        for key, value in overrides.items():
            self.assertEqual(context.launch_configurations[key], value)


if __name__ == '__main__':
    unittest.main()
