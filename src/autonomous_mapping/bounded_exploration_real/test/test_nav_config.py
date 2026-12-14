import unittest
from pathlib import Path

from bounded_exploration_real.nav_config import (
    FILTER_INFO_TOPIC, GOAL_XY_TOLERANCE, GOAL_YAW_TOLERANCE, MAPPING_MAX_LINEAR_SPEED,
    adapt_nav2_config, circumradius, load_footprint)

YUMI_CONFIG = Path(__file__).resolve().parents[3] / 'yumi_robot_pkg' / 'config'


class YumiNavConfigTest(unittest.TestCase):
    def setUp(self):
        self.footprint = load_footprint(YUMI_CONFIG / 'yumi_geometry.yaml')

    def test_footprint_is_yumi_body(self):
        xs = [x for x, _ in self.footprint]
        ys = [y for _, y in self.footprint]
        self.assertAlmostEqual(max(xs) - min(xs), 1.04)
        self.assertAlmostEqual(max(ys) - min(ys), 0.88)
        self.assertAlmostEqual(circumradius(self.footprint), 0.6812, places=3)

    def test_rpp_config_routes_live_mask_and_velocity_through_monitor(self):
        config = adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint)
        for name in ('local_costmap', 'global_costmap'):
            params = config[name][name]['ros__parameters']
            self.assertEqual(params['filters'], ['keepout_filter'])
            self.assertEqual(params['keepout_filter']['filter_info_topic'], FILTER_INFO_TOPIC)
            self.assertEqual(params['obstacle_layer']['scan']['topic'], '/merged')
            self.assertIn('0.520, 0.440', params['footprint'])
            self.assertGreaterEqual(params['inflation_layer']['inflation_radius'], 0.68)
        follow = config['controller_server']['ros__parameters']['FollowPath']
        self.assertIn('RegulatedPurePursuit', follow['plugin'])
        self.assertEqual(follow['desired_linear_vel'], MAPPING_MAX_LINEAR_SPEED)
        self.assertNotIn('vx_max', follow)
        self.assertNotIn('critics', follow)
        self.assertFalse(follow['allow_reversing'])
        self.assertEqual(config['velocity_smoother']['ros__parameters']['max_velocity'],
                         [MAPPING_MAX_LINEAR_SPEED, 0., .10])
        self.assertEqual(follow['rotate_to_heading_angular_vel'], .10)
        monitor = config['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['cmd_vel_in_topic'], '/cmd_vel_smoothed')
        self.assertEqual(monitor['cmd_vel_out_topic'], '/cmd_vel_sources/navigation')
        checker = config['controller_server']['ros__parameters']['goal_checker']
        self.assertEqual(checker['xy_goal_tolerance'], GOAL_XY_TOLERANCE)
        self.assertEqual(checker['yaw_goal_tolerance'], GOAL_YAW_TOLERANCE)
        self.assertNotIn('bt_search_directories', config['bt_navigator']['ros__parameters'])
        grid = config['planner_server']['ros__parameters']['GridBased']
        self.assertTrue(grid['allow_unknown'])
        self.assertEqual(grid['tolerance'], 0.5)

    def test_mppi_config_still_supported(self):
        config = adapt_nav2_config(YUMI_CONFIG / 'nav2_params.yaml', self.footprint)
        follow = config['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(follow['vx_max'], MAPPING_MAX_LINEAR_SPEED)
        self.assertEqual(follow['critics'].count('VelocityDeadbandCritic'), 1)

    def test_camera_rejected_on_yumi(self):
        with self.assertRaises(ValueError):
            adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint, use_camera=True)


if __name__ == '__main__':
    unittest.main()
