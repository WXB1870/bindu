"""Atomic submission and independent stop feedback for an online whole-body lease."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from bindu_contracts.contracts import Feedback, Motion
from bindu_contracts.profile import Profile
from bindu_execution.executor import Executor, Rejected, StreamingExecutor


class WholeBodySubmission(unittest.TestCase):
    def setUp(self):
        self.feedback = Feedback(10., dict.fromkeys(('l', 'r', 'w'), 0.), 0., 0., (0., 0.),
                                 joint_velocities=dict.fromkeys(('l', 'r', 'w'), 0.))
        self.frames = []
        self.stop_requests = []
        self.states = {'joints': 'stopping', 'base': 'stopping'}
        self.profile = Profile('fixture', {'left': ['l'], 'right': ['r'], 'waist': ['w']},
                               dict.fromkeys(self.feedback.positions, (-1., 1.)), .7,
                               ('joint_position', 'base_velocity'), 'fixture')
        self.io = SimpleNamespace(last_feedback=self.feedback, stop_failures=(),
                                  read_feedback=lambda t, dt: replace(self.feedback, stamp=t),
                                  write_combined=lambda q, v: self.frames.append((q, v)),
                                  stop=lambda: self.stop_requests.append(True),
                                  stop_status=lambda: self.states, check_target=lambda q, v: None)
        self.e = StreamingExecutor(self.profile, self.io)
        groups = ('left', 'right', 'waist', 'base')
        lease, epoch = self.e.acquire('owner', groups, 2., 10.)
        self.m = Motion('new', lease, epoch, 'fixture', 'test', '', 'whole_body_target', '',
                        10., .08, ('l', 'r', 'w'), (.01, .02, .03), velocity=(.1, .2),
                        schema_version=2, resource_groups=groups)

    def test_only_one_owner_and_one_atomic_write(self):
        with self.assertRaisesRegex(Rejected, 'BUSY'):
            self.e.acquire('other', self.m.resource_groups, 2., 10.)
        self.e.submit(self.m, 10.)
        self.e.tick(10.01)
        self.e.tick(10.02)
        self.assertEqual(self.frames, [({'l': .01, 'r': .02, 'w': .03}, (.1, .2))])
        self.e.halt(10.02)
        with self.assertRaisesRegex(Rejected, 'INVALID_LEASE'):
            self.e.submit(replace(self.m, command_id='old', stamp=10.03), 10.03)
        self.assertEqual(len(self.frames), 1)

    def test_invalid_resource_blocks_both(self):
        for payload, code in (({'positions': (.01, .02, 2.)}, 'JOINT_LIMIT'),
                              ({'velocity': (.1, 2.)}, 'BASE_LIMIT')):
            with self.subTest(code=code):
                self.setUp()
                self.e.submit(self.m, 10.)
                self.e.tick(10.01)
                bad = replace(self.m, command_id='bad', stamp=10.02, **payload)
                with self.assertRaisesRegex(Rejected, code):
                    self.e.submit(bad, 10.02)
                self.assertEqual(len(self.frames), 1)
                self.assertEqual(self.stop_requests, [True])
                self.assertFalse(self.e.lease_id)

    def test_stream_submission_leaves_feedback_and_write_to_tick(self):
        last_tick = self.e.last_tick
        self.e.submit(self.m, 10.01)
        self.assertEqual(self.e.last_tick, last_tick)
        self.assertFalse(self.frames)
        self.e.tick(10.02)
        self.assertEqual(len(self.frames), 1)

    def test_only_new_authorized_commands_check_device_readiness(self):
        checked = []

        def check_ready(motion, now):
            checked.append(motion.command_id)

        receipt = self.e.submit(self.m, 10., check_ready=check_ready)
        unauthorized = replace(self.m, command_id='foreign', lease_id='other')
        with self.assertRaisesRegex(Rejected, 'INVALID_LEASE'):
            self.e.submit(unauthorized, 10.09, check_ready=check_ready)
        self.assertFalse(self.stop_requests)
        self.assertIs(self.e.active, self.m)

        # An authorized replacement after the old target expires must stop the stream.
        replacement = replace(self.m, command_id='next', stamp=10.09)
        with self.assertRaisesRegex(Rejected, 'INVALID_LEASE'):
            self.e.submit(replacement, 10.09, check_ready=check_ready)
        self.assertEqual(self.stop_requests, [True])
        self.assertFalse(self.e.lease_id)
        self.assertEqual(self.e.submit(self.m, 10.10, check_ready=check_ready), receipt)
        self.assertEqual(checked, [self.m.command_id, replacement.command_id])

    def test_sampled_stream_pairs_only_first_joint_sample_with_base(self):
        class Sampled(StreamingExecutor):
            sampled_stream = True

        self.io.write_joints = lambda q: self.frames.append((q, None))
        e = Sampled(self.profile, self.io)
        lease, epoch = e.acquire('owner', self.m.resource_groups, 2., 10.)
        motion = replace(self.m, lease_id=lease, epoch=epoch)
        e.submit(motion, 10.)
        e.tick(10.02)
        e.tick(10.04)
        self.assertIs(e.stream_state.applied, motion)
        self.assertEqual([velocity for _, velocity in self.frames], [motion.velocity, None])
        self.assertGreater(self.frames[1][0]['l'], self.frames[0][0]['l'])

    def test_active_whole_body_payload_mismatch_revokes_without_waiting(self):
        receipt = self.e.submit(self.m, 10.)
        self.e.tick(10.01)
        self.assertEqual(self.e.submit(replace(self.m), 10.02), receipt)
        self.assertFalse(self.stop_requests)
        with self.assertRaisesRegex(Rejected, 'COMMAND_ID_PAYLOAD_MISMATCH'):
            self.e.submit(replace(self.m, velocity=(.2, .2)), 10.02)
        self.assertEqual(len(self.frames), 1)
        self.assertEqual(self.stop_requests, [True])
        self.assertFalse(self.e.lease_id)

    def test_timeout_waits_for_both_ends_and_keeps_unconfirmed(self):
        self.e.submit(self.m, 10.)
        self.e.tick(10.01)
        self.e.tick(10.081)
        self.assertEqual(self.stop_requests, [True])
        self.states['joints'] = 'confirmed'
        self.e.tick(10.085)
        self.assertTrue(self.e.device_stop_pending)
        self.states['base'] = 'unconfirmed'
        self.e.tick(10.09)
        self.assertIn('STOP_UNCONFIRMED', self.e.stop_fault)
        self.assertFalse(self.e.lease_id)

    def test_normal_executor_accepts_the_same_contract(self):
        e = Executor(self.profile, self.io)
        lease, epoch = e.acquire('owner', self.m.resource_groups, 2., 10.)
        e.submit(replace(self.m, lease_id=lease, epoch=epoch), 10.)
        e.tick(10.01)
        self.assertEqual(len(self.frames), 1)
        self.assertEqual(self.frames[0][1], self.m.velocity)


if __name__ == '__main__':
    unittest.main()
