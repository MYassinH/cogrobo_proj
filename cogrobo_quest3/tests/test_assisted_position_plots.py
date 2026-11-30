"""Position/time integrity and recording boundaries, without hardware or ROS."""
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from telemetry.assisted_positions import PositionFigure, Recorder, approach_target


def motion(stamp, xyz=(.1, .2, .3), session='first', **extra):
    state = dict(poseStamp=stamp, stamp=stamp + .02, tipPosition=list(xyz),
                session=session, tipFrame='flower_contact_tip',
                target={'id': 7}, phase='positioning')
    state.update(extra)
    return state


class AssistedPositionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.now = 10.
        self.recorder = Recorder(self.directory.name, clock=lambda: self.now)

    def tearDown(self):
        self.recorder.finish()
        self.directory.cleanup()

    def assisted(self):
        self.recorder.mode_state({'mode': 'assisted'})

    def test_only_assisted_samples_are_recorded_and_mode_exit_flushes(self):
        r = self.recorder
        self.assertFalse(r.motion_state(motion(20.)))
        r.mode_state({'mode': 'manual'})
        self.assertFalse(r.motion_state(motion(21.)))
        self.assisted()
        self.assertTrue(r.motion_state(motion(22.)))
        path = r.current.csv_path
        r.mode_state({'mode': 'autonomous'})
        self.assertIsNone(r.current)
        self.assertFalse(r.motion_state(motion(23.)))
        with path.open() as f:
            self.assertEqual(len(list(csv.DictReader(f))), 1)

    def test_csv_contains_measured_xyz_and_simulation_time_not_wall_time(self):
        self.assisted()
        self.recorder.motion_state(motion(100., (.11, -.22, .33)))
        self.now += .8
        self.assisted()
        self.recorder.motion_state(motion(100.2, (.14, -.25, .36)))
        recording = self.recorder.current
        self.recorder.finish()
        with recording.csv_path.open() as f:
            rows = list(csv.DictReader(f))
        self.assertAlmostEqual(float(rows[1]['time_s']), .2)
        self.assertEqual(float(rows[1]['sim_time_s']), 100.2)
        self.assertEqual([float(rows[1][k]) for k in ('x_m', 'y_m', 'z_m')], [.14, -.25, .36])
        self.assertEqual(rows[0]['target_id'], '7')
        self.assertEqual(json.loads(recording.metadata_path.read_text())['coordinate_frame'], 'gazebo_world')

    def test_assisted_reentry_creates_a_separate_recording_starting_at_zero(self):
        self.assisted()
        self.recorder.motion_state(motion(20.))
        first = self.recorder.current.csv_path
        self.recorder.mode_state({'mode': 'manual'})
        self.assisted()
        self.recorder.motion_state(motion(30.))
        self.assertNotEqual(first, self.recorder.current.csv_path)
        self.assertEqual(self.recorder.current.rows[0][0], 0.)

    def test_pause_duplicates_and_out_of_order_packets_do_not_add_points(self):
        self.assisted()
        self.assertTrue(self.recorder.motion_state(motion(20.)))
        self.assertFalse(self.recorder.motion_state(motion(20.)))
        self.assertFalse(self.recorder.motion_state(motion(19.9)))
        self.assertEqual(len(self.recorder.current.rows), 1)

    def test_simulator_clock_reset_opens_a_new_recording(self):
        self.assisted()
        self.recorder.motion_state(motion(20.))
        first = self.recorder.current
        self.recorder.motion_state(motion(1.))
        self.assertNotEqual(first.csv_path, self.recorder.current.csv_path)
        self.assertEqual(self.recorder.current.rows[0][0], 0.)
        self.assertEqual(json.loads(first.metadata_path.read_text())['end_reason'], 'simulator_reset')

    def test_new_controller_session_segments_even_when_time_increases(self):
        self.assisted()
        self.recorder.motion_state(motion(20.))
        first = self.recorder.current.csv_path
        self.recorder.motion_state(motion(21., session='second'))
        self.assertNotEqual(first, self.recorder.current.csv_path)

    def test_stale_mode_pose_and_nonfinite_values_are_rejected(self):
        self.assisted()
        for field, value in [('poseStamp', 0.), ('stamp', 25.), ('tipPosition', [float('nan'), 0, 0]),
                             ('tipPosition', [0, 0]), ('poseStamp', 'invalid')]:
            state = motion(20.)
            state[field] = value
            self.assertFalse(self.recorder.motion_state(state))
        self.now += 1.1
        self.assertFalse(self.recorder.motion_state(motion(20.)))
        self.assertIsNone(self.recorder.current)

    def test_export_has_three_separate_axes_with_actual_values(self):
        import matplotlib
        matplotlib.use('Agg')
        self.assisted()
        self.recorder.motion_state(motion(20., (.1, -.2, .3)))
        self.recorder.motion_state(motion(20.1, (.4, -.5, .6)))
        recording = self.recorder.current
        plot = PositionFigure()
        plot.save(recording)
        self.assertEqual(len(plot.axes), 3)
        for axis, line, name, values in zip(plot.axes, plot.lines, 'XYZ', ([.1, .4], [-.2, -.5], [.3, .6])):
            self.assertEqual(axis.get_ylabel(), f'{name} position (m)')
            self.assertEqual(list(line.get_ydata()), values)
            self.assertAlmostEqual(line.get_xdata()[-1], .1)
        self.assertEqual(recording.png_path.read_bytes()[:8], b'\x89PNG\r\n\x1a\n')

    def test_toggle_off_freezes_and_saves_even_while_assisted_poses_keep_arriving(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'positioning'})
        self.recorder.motion_state(motion(20.))
        recording = self.recorder.current
        self.recorder.haptic_state({'engaged': False})
        saved = recording.csv_path.read_bytes()
        for stamp in (21., 22., 23.):
            self.recorder.haptic_state({'engaged': False})
            self.assertFalse(self.recorder.motion_state(motion(stamp)))
        self.assertIsNone(self.recorder.current)
        self.assertEqual(recording.csv_path.read_bytes(), saved)
        self.assertEqual(len(recording.rows), 1)
        self.assertEqual(json.loads(recording.metadata_path.read_text())['end_reason'], 'haptic_deactivated')

    def test_toggle_on_again_starts_a_new_run_at_zero_without_changing_modes(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'positioning'})
        self.recorder.motion_state(motion(20.))
        first = self.recorder.current.csv_path
        self.recorder.haptic_state({'engaged': False})
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'free'})
        self.assertTrue(self.recorder.motion_state(motion(30.)))
        self.assertNotEqual(first, self.recorder.current.csv_path)
        self.assertEqual(self.recorder.current.rows[0][0], 0.)

    def test_releasing_physical_button_and_temporary_inactive_gate_do_not_stop_run(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'button': True, 'active': False,
                                    'guidance_phase': 'positioning'})
        self.recorder.motion_state(motion(20.))
        recording = self.recorder.current
        self.recorder.haptic_state({'engaged': True, 'button': False, 'active': False,
                                    'guidance_phase': 'centering'})
        self.assertTrue(self.recorder.motion_state(motion(21.)))
        self.assertIs(self.recorder.current, recording)
        self.assertEqual(len(recording.rows), 2)

    def test_no_samples_are_recorded_while_haptic_is_initially_deactivated(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': False, 'guidance_phase': 'positioning'})
        self.assertFalse(self.recorder.motion_state(motion(20.)))
        self.assertIsNone(self.recorder.current)
        self.assertEqual(list(Path(self.directory.name).glob('*.csv')), [])

    def test_stale_haptic_status_does_not_extend_a_run_using_old_toggle_state(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'free'})
        self.recorder.motion_state(motion(20.))
        self.now += 1.1
        self.assisted()
        self.assertFalse(self.recorder.motion_state(motion(21.)))
        self.assertIsNone(self.recorder.current)
        self.assertEqual(self.recorder.last_end_reason, 'haptic_status_stale')

    def test_automatic_and_haptic_intervals_are_exported_and_shaded_on_every_axis(self):
        import matplotlib
        matplotlib.use('Agg')
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'active': False, 'guidance_phase': 'positioning'})
        entry = (.45, -.55, .65)
        self.recorder.motion_state(motion(20., workspace={'shape': 'hemisphere', 'targetId': 7, 'entry': list(entry)}))
        self.recorder.haptic_state({'engaged': True, 'active': False, 'guidance_phase': 'centering'})
        self.recorder.motion_state(motion(21., phase='prepared', hapticPrepared=True))
        self.recorder.haptic_state({'engaged': True, 'active': True, 'guidance_phase': 'free'})
        self.recorder.motion_state(motion(22., phase='prepared'))
        self.recorder.motion_state(motion(23., phase='prepared'))
        recording = self.recorder.current
        plot = PositionFigure()
        self.recorder.on_finish = plot.save
        self.recorder.haptic_state({'engaged': False})
        expected = [{'phase': 'automatic', 'start_s': 0., 'end_s': 1.},
                    {'phase': 'waiting', 'start_s': 1., 'end_s': 2.},
                    {'phase': 'haptic', 'start_s': 2., 'end_s': 3.}]
        metadata = json.loads(recording.metadata_path.read_text())
        self.assertEqual(metadata['phase_segments'], expected)
        with recording.csv_path.open() as f:
            self.assertEqual([r['control_phase'] for r in csv.DictReader(f)],
                             ['automatic', 'waiting', 'haptic', 'haptic'])
        self.assertEqual(metadata['automatic_end_s'], 1., 'Completion precedes stylus handover')
        self.assertEqual(metadata['automatic_target_m'], list(entry))
        self.assertEqual(metadata['automatic_target_source'], 'workspace.entry')
        for i, axis in enumerate(plot.axes):
            self.assertEqual(len(axis.patches), 3)
            automatic, waiting, haptic = axis.patches
            self.assertNotEqual(automatic.get_facecolor(), haptic.get_facecolor())
            self.assertNotEqual(waiting.get_facecolor(), automatic.get_facecolor())
            self.assertEqual((min(automatic.get_xy()[:, 0]), max(automatic.get_xy()[:, 0])), (0., 1.))
            self.assertEqual((min(haptic.get_xy()[:, 0]), max(haptic.get_xy()[:, 0])), (2., 3.))
            markers = [line for line in axis.lines if line.get_linestyle() == '--']
            self.assertEqual(len(markers), 1)
            self.assertEqual(list(markers[0].get_ydata()), [entry[i], entry[i]])
            self.assertEqual(list(markers[0].get_xdata()), [0., 1.])
            self.assertLessEqual(axis.get_ylim()[0], entry[i])
            self.assertGreaterEqual(axis.get_ylim()[1], entry[i])
        self.assertFalse(plot.update(recording), 'A frozen plot should not redraw or add shading patches')

    def test_planning_is_waiting_until_execution_starts(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'positioning', 'active': True})
        self.recorder.motion_state(motion(20., phase='waiting_interlock', trajectoryActive=True))
        self.recorder.motion_state(motion(21., phase='planning_positioning', trajectoryActive=True))
        self.recorder.motion_state(motion(22., phase='waiting_execution_interlock', trajectoryActive=True))
        self.assertIsNone(self.recorder.current.automatic_start_s)
        self.recorder.motion_state(motion(23., phase='positioning', trajectoryActive=True))
        self.assertEqual([row[-1] for row in self.recorder.current.rows],
                         ['waiting', 'waiting', 'waiting', 'automatic'])
        self.assertEqual(self.recorder.current.automatic_start_s, 3.)

    def test_interrupted_approach_does_not_get_a_successful_completion_line(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'positioning'})
        self.recorder.motion_state(motion(20., phase='positioning'))
        self.recorder.motion_state(motion(21., phase='blocked'))
        recording = self.recorder.current
        self.recorder.haptic_state({'engaged': False})
        self.assertIsNone(recording.automatic_end_s)

    def test_already_aligned_handover_does_not_invent_a_new_automatic_approach(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'free'})
        entry = [.4, .5, .6]
        self.recorder.motion_state(motion(20., phase='prepared', hapticPrepared=True,
                                         workspace={'shape': 'hemisphere', 'targetId': 7, 'entry': entry}))
        self.assertIsNone(self.recorder.current.automatic_start_s)
        self.assertIsNone(self.recorder.current.automatic_end_s)
        self.assertEqual(self.recorder.current.automatic_target_m, tuple(entry))

    def test_target_comes_from_commanded_entry_instead_of_flower_centre_or_tip(self):
        state = motion(20., xyz=(.1, .2, .3),
                       target={'id': 7, 'position': [4., 5., 6.], 'standoff': [7., 8., 9.]},
                       workspace={'shape': 'hemisphere', 'targetId': 7, 'entry': [.4, .5, .6]})
        self.assertEqual(approach_target(state), ((.4, .5, .6), 'workspace.entry'))

    def test_invalid_or_mismatched_target_does_not_create_a_reference_from_tip_position(self):
        for entry in ([float('nan'), 0., 0.], [float('inf'), 0., 0.], [True, 0., 0.], [0., 0.], None):
            state = motion(20., workspace={'shape': 'hemisphere', 'targetId': 7, 'entry': entry})
            self.assertEqual(approach_target(state), (None, None))
        mismatch = motion(20., workspace={'shape': 'hemisphere', 'targetId': 8, 'entry': [.4, .5, .6]})
        self.assertEqual(approach_target(mismatch), (None, None))

    def test_approach_reference_stays_fixed_during_haptic_motion_after_completion(self):
        self.assisted()
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'positioning'})
        workspace = {'shape': 'hemisphere', 'targetId': 7, 'entry': [.4, .5, .6]}
        self.recorder.motion_state(motion(20., workspace=workspace))
        self.recorder.motion_state(motion(21., workspace=workspace, phase='prepared', hapticPrepared=True))
        self.recorder.haptic_state({'engaged': True, 'guidance_phase': 'free'})
        self.recorder.motion_state(motion(22., xyz=(.7, .8, .9), phase='prepared',
                                         workspace=dict(workspace, entry=[1., 2., 3.])))
        self.assertEqual(self.recorder.current.automatic_target_m, (.4, .5, .6))

    def test_discovery_window_prevents_idle_recording_before_initial_haptic_status(self):
        self.recorder.discovery_grace = .5
        self.assisted()
        self.assertFalse(self.recorder.motion_state(motion(20.)))
        self.recorder.haptic_state({'engaged': False})
        self.now += .6
        self.assisted()
        self.assertFalse(self.recorder.motion_state(motion(21.)))


if __name__ == '__main__':
    unittest.main()
