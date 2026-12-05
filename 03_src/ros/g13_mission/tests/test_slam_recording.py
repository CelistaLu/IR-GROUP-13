"""Online harness diagnostics with synthetic clocks, ROS service replies and bag metadata."""
from datetime import datetime
from pathlib import Path
import json
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1]/'scripts'
with patch.object(sys, 'path', [str(SCRIPTS), *sys.path]):
    from run_live_test import record_command
    from slam_ceres import ceres_events, mission_clock_pairs
    from slam_observer import count_graph, effective_settings, read_all_parameters, wait_for_map
    from slam_run_artifacts import bag_info


class SlamRecordingTests(unittest.TestCase):
    def test_active_snapshot_waits_for_sensor_dependent_declarations(self):
        declarations = {'loop_search_maximum_distance': 3.0}
        def first_map():
            declarations['max_laser_range'] = 20.
        wait_for_map(lambda: 'max_laser_range' in declarations, first_map, time.monotonic()+3.)
        self.assertEqual(declarations['max_laser_range'], 20.)
        with self.assertRaisesRegex(RuntimeError, 'did not publish a map'):
            wait_for_map(lambda: False, self.fail, time.monotonic()-1.)

    def test_all_names_queried_individually_and_only_uninitialised_value_is_missing(self):
        values = {'a': [SimpleNamespace(type=1, value=False)], 'b': [],
                  'c': [SimpleNamespace(type=2, value=10)]}
        actual, unset = read_all_parameters(values, values.__getitem__, lambda x: x.value)
        self.assertEqual(actual, {'a': False, 'c': 10})
        self.assertEqual(unset, ['b'])

    def test_preflight_compares_seven_experiment_keys_and_reports_other_discrepancies(self):
        expected = {'loop_search_space_dimension': 8., 'minimum_travel_heading': .05,
                    'max_laser_range': 20.}
        mismatch, all_differences = effective_settings({'loop_search_space_dimension': 4.,
                                                       'minimum_travel_heading': .05}, expected)
        self.assertEqual(set(mismatch), {'loop_search_space_dimension'})
        self.assertEqual(set(all_differences), {'loop_search_space_dimension', 'max_laser_range'})

    def test_requested_bag_uses_receive_time_mcap_zstd_and_all_five_topics(self):
        command = record_command(Path('folder with spaces'))
        self.assertIn(str(Path('folder with spaces')/'slam_inputs'), command)
        self.assertEqual(command[command.index('--storage')+1], 'mcap')
        self.assertEqual(command[command.index('--storage-preset-profile')+1], 'zstd_fast')
        self.assertNotIn('--use-sim-time', command)
        self.assertEqual(set(command[command.index('--topics')+1:]), {'/tf','/tf_static','/clock','/odom','/scan'})

    def test_bag_metadata_records_actual_counts_and_size(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            metadata = dict(storage_identifier='mcap', topics_with_message_count=[
                {'topic_metadata': {'name': '/scan'}, 'message_count': 25}],
                starting_time={'nanoseconds_since_epoch': 4000000000}, duration={'nanoseconds': 5000000000})
            (folder/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information': metadata}))
            (folder/'part.mcap').write_bytes(b'abcdefgh')
            info = bag_info(folder)
            self.assertEqual((info['topics'], info['duration_s'], info['start_wall_s']), ({'/scan':25}, 5., 4.))
            self.assertEqual(info['size_bytes'], (folder/'metadata.yaml').stat().st_size+8)

    def test_duplicate_spheres_and_edge_markers_do_not_inflate_pose_graph(self):
        def marker(key, shape, action=0):
            return SimpleNamespace(ns='slam_toolbox', id=key, type=shape, action=action)
        self.assertEqual(count_graph([marker(1,2), marker(1,2), marker(2,2), marker(3,5), marker(0,0,3)]), 2)

    def test_ceres_timestamp_interpolates_and_counts_only_matching_message(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            wall = datetime(2026, 11, 30, 12).timestamp()
            mission = folder/'mission.log'
            mission.write_text(f'[INFO] [{wall:.6f}] [g13_mission]: {{"at": 4.0}}\n' +
                               f'[INFO] [{wall+10:.6f}] [g13_mission]: {{"at": 12.0}}\n')
            launch = folder/'launch.log'
            launch.write_text('[async_slam_toolbox_node-7] W20261130 12:00:05.000000  11 preprocessor.cc:67] options.num_threads: 50\n'
                              '[other-1] W20261130 12:00:06.000000  11 preprocessor.cc:67] options.num_threads: 50\n')
            rows = ceres_events(launch, mission_clock_pairs(mission), 4., 12.)
            self.assertEqual(len(rows), 1)
            self.assertEqual((rows[0]['mission_time_s'], rows[0]['sim_time_s'], rows[0]['during_mission']), (4., 8., True))
