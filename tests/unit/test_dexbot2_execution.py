"""Dexbot-2 mode transitions against the production wire mapping."""
import json
import unittest

from bindu_hardware.dexbot2 import Dexbot2Device
from bindu_runtime.dexbot2_execution import Dexbot2Execution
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

    def test_expiry_cannot_create_a_second_packet(self):
        mpc = self.execution.begin('mpc', self.capture(1., .1).positions, 1., 10.)
        speeds = dict.fromkeys(self.execution.arm_names, .1)
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 1.01, 1.1, 1.02, 10.02))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.03, 1.04, 1.05, 10.05))
        self.assertTrue(self.execution.expired(10.13))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.08, 1.2, 1.13, 10.13))
        self.assertEqual(len(self.sent), 1)
