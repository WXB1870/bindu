"""Dexbot-2 mode transitions against the production wire mapping."""
import json
import math
from types import SimpleNamespace
import unittest

from bindu_hardware.dexbot2 import Dexbot2Device, Dexbot2RtObserver
from bindu_runtime.dexbot2_execution import Dexbot2Execution
from bindu_runtime.dexbot2_real_session import Dexbot2RealSession
from bindu_runtime.robot_setup import RobotSetup
from tests.support.paths import ROOT


CONFIG = ROOT / 'src/integration/bindu_runtime/config/robots/wheel_gen2/robot_wheel_gen2.json'
PACKAGES = {'bindu_description': ROOT / 'src/hardware/bindu_description'}
STATUS = ('alive=1 ready=1 error=0 hand_held_mask=0 hand_reset=1 sim_restart=1 '
          'state=3 accepted=2 upstream_sample=2 arm_mode=0 write_enable=1')


class Dexbot2ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.robot = RobotSetup.load(CONFIG, PACKAGES)
        self.device = Dexbot2Device(json.loads(self.robot.position_mapping.read_text()),
                                    self.robot.active_joints)
        self.sent = []
        self.execution = Dexbot2Execution(
            self.robot.profile, lambda reference: self.sent.append(self.device.encode(reference)))

    def capture(self, at, angle, body=-.2):
        channels = self.device.mapping.channels
        positions = dict.fromkeys(channels, 0.)
        positions.update(arm_l_joint_1=angle, tihu_t1=body, left_thumb_tip=.1)
        self.device.gate.observe_status(STATUS, at)
        self.device.gate.observe_joint_state(channels, [positions[n] for n in channels], at, at)
        self.device.capture()
        return self.device.snapshot(at)[1]

    def test_handoff_uses_measurement_and_revokes_old_source_in_both_directions(self):
        feedback = self.capture(1., .1)
        self.assertAlmostEqual(feedback.positions['xiaotui_joint'], .1)
        self.assertEqual(feedback.status.accepted, 2)
        teleop = self.execution.begin('teleop', feedback.positions, 1., 10.)
        self.assertTrue(self.execution.submit_teleop(
            teleop, {'left_joint1': .12}, 1.01, 1.1, 1.02, 10.02))
        self.assertEqual(len(self.sent[-1]), 48)
        self.assertEqual(self.sent[-1][0], .12)
        self.assertEqual(self.sent[-1][14], -.2)
        self.assertEqual(self.sent[-1][18], .1)

        self.execution.end()
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .2}, 1.03, 1.1, 1.04, 10.04))
        mpc = self.execution.begin('mpc', self.capture(2., .13, body=-.3).positions, 2., 20.)
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .3}, 2.01, 2.1, 2.02, 20.02))
        speeds = dict.fromkeys(self.execution.arm_names, 0.)
        speeds['left_joint1'] = .1
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 2.02, 2.1, 2.03, 20.03))
        self.assertAlmostEqual(self.sent[-1][0], .132)
        self.assertEqual(self.sent[-1][14], -.3)

        self.execution.end()
        new_teleop = self.execution.begin('teleop', self.capture(3., .15).positions, 3., 30.)
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 3.02, 3.1, 3.03, 30.03))
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .25}, 3.02, 3.1, 3.03, 30.03))
        self.assertTrue(self.execution.submit_teleop(
            new_teleop, {'right_joint1': -.1}, 3.02, 3.1, 3.03, 30.03))
        self.assertEqual((self.sent[-1][0], self.sent[-1][7]), (.15, -.1))
        self.assertEqual(len(self.sent), 3)

    def test_rt_fault_is_reported_even_when_feedback_is_invalidated(self):
        self.capture(1., .1)
        fault = STATUS.replace('error=0', 'error=2').replace('state=3', 'state=4')
        self.device.gate.observe_status(fault, 1.01)
        status, feedback = self.device.snapshot(1.02)
        self.assertEqual((status.state, status.error), (4, 2))
        self.assertIsNone(feedback)

    def test_mpc_uses_the_limited_reference_as_its_next_integration_seed(self):
        feedback = self.capture(1., .1)
        device = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, None, None)
        rt = SimpleNamespace(reference=dict(feedback.positions), positions=dict(feedback.positions))
        self.execution.limit_mpc_position = lambda name, position: device.limit_mpc_position(name, position, rt)
        mpc = self.execution.begin('mpc', rt.reference, 1., 10.)
        joint = 'left_joint1'
        speeds = dict.fromkeys(self.execution.arm_names, 0.)
        speeds[joint] = .2
        for i in range(1, 26):
            stamp = 1. + i * .02
            self.assertTrue(self.execution.submit_mpc(mpc, speeds, stamp, stamp + .1, stamp, stamp + 9.))
        held = .1 + math.radians(2.)
        self.assertAlmostEqual(self.execution.reference[joint], held)
        self.assertAlmostEqual(self.sent[-1][0], held)

        # Integration is bounded around the observed RT reference, while the
        # existing guard still rejects excessive physical following error.
        rt.positions[joint] = .08
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_RT_TARGET_LEAD'):
            device.publish_target(self.execution.reference, rt)

        speeds[joint] = -.2
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 1.52, 1.62, 1.52, 10.52))
        self.assertAlmostEqual(self.sent[-1][0], held - .004)

    def test_rt_acknowledges_previous_write_with_newer_sample_pending(self):
        observer = Dexbot2RtObserver(self.device)
        q = ','.join(['0'] * 48)
        arm = ','.join(['0'] * 14)

        def report(accepted, upstream, stamp, *, writer=1, enabled=1):
            wall_ns = 1_000_000_000 + stamp
            message = STATUS.replace('accepted=2 upstream_sample=2',
                                     f'accepted={accepted} upstream_sample={upstream}')
            message = message.replace('write_enable=1', f'write_enable={enabled}')
            observer.observe(f'{message} arm_observation=1 rt_session=1 writer={writer} '
                             f'rt_ns={stamp} bridge_ns={wall_ns} rt_age_ns=1000 '
                             f'upstream_stamp_ns={stamp} arm_csp_mask=16383 hand_pose=1 '
                             f'q48={q} csp_reference={arm}', wall_ns, wall_ns * 1e-9)
            return observer.sample

        self.assertFalse(report(4, 5, 500).acknowledges(500))
        pending = report(5, 6, 600)
        self.assertTrue(pending.acknowledges(500))
        self.assertFalse(pending.acknowledges(600))
        skipped = report(7, 8, 800)
        self.assertTrue(skipped.acknowledges(600))
        self.assertFalse(skipped.acknowledges(800))
        caught_up = report(9, 9, 900)
        self.assertTrue(caught_up.acknowledges(900))
        self.assertFalse(report(9, 10, 1000, writer=2).acknowledges(900))
        self.assertTrue(report(10, 11, 1100, writer=2).acknowledges(1000))
        self.assertFalse(report(0, 11, 1200, writer=2, enabled=0).acknowledges(1000))

    def test_expiry_cannot_create_a_second_packet(self):
        mpc = self.execution.begin('mpc', self.capture(1., .1).positions, 1., 10.)
        speeds = dict.fromkeys(self.execution.arm_names, .1)
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 1.01, 1.1, 1.02, 10.02))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.03, 1.04, 1.05, 10.05))
        self.assertTrue(self.execution.expired(10.13))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.08, 1.2, 1.13, 10.13))
        self.assertEqual(len(self.sent), 1)
