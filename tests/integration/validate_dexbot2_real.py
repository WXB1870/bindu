"""Exercise the Orin real protocol against the vendor's no-hardware CSP fixture."""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from geometry_msgs.msg import Transform, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from bindu_interfaces.msg import VRInput
from soem_shm_control.msg import RobotCommand


class Probe(Node):
    topic = '/robot/joint_position_command'

    def __init__(self, right_arm_pdo=False, online_reference=False, compliance=False):
        super().__init__('dexbot2_csp_graph_probe')
        self.state, self.packets, self.positions = {}, [], []
        self.mode_seen = []
        self.first_csp = None
        self.pdo = []
        self.online_reference = online_reference or compliance
        self.compliance = compliance
        self.offsets = []
        if compliance:
            self.create_subscription(Vector3Stamped, '/dexbot2_real/compliance_offset',
                                     lambda msg: self.offsets.append(msg.vector), qos_profile_sensor_data)
        self.reference = None
        self.next_reference_at = 0.
        if self.online_reference:
            self.reference_pub = self.create_publisher(MultiDOFJointTrajectory, 'mpc/reference', 1)
        if right_arm_pdo:
            from soem_shm_control.msg import RightArmPdo

            self.create_subscription(RightArmPdo, '/robot/right_arm_pdo',
                                     self.pdo.append, qos_profile_sensor_data)
        self.feed = True
        self.engage = None
        self.seq = 0
        self.vr = self.create_publisher(VRInput, 'teleop/vr/input', 5)
        self.create_subscription(String, '/dexbot2_real/state', self.on_state,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, '/robot/joint_states',
                                 lambda msg: self.positions.append(list(msg.position)), qos_profile_sensor_data)
        self.create_subscription(RobotCommand, self.topic, self.on_command, qos_profile_sensor_data)
        self.create_timer(.02, self.emit)

    def on_command(self, msg):
        self.packets.append((msg.arm_mode, list(msg.position)))
        if self.first_csp is None and msg.arm_mode == RobotCommand.DRIVE_CSP:
            self.first_csp = time.monotonic()

    def on_state(self, msg):
        self.state = json.loads(msg.data)
        key = self.state['phase'], self.state['requested'], self.state['epoch']
        if not self.mode_seen or self.mode_seen[-1] != key:
            self.mode_seen.append(key)

    def emit(self):
        now = time.monotonic()
        if self.reference is not None and now >= self.next_reference_at:
            self.reference.header.stamp = self.get_clock().now().to_msg()
            if self.compliance:
                for point in self.reference.points:
                    point.transforms[0].translation.x += .001
            self.reference_pub.publish(self.reference)
            self.next_reference_at = now + .10
        if not self.feed:
            return
        self.seq += 1
        for side in ('left', 'right'):
            grip = side == 'left' and self.engage is not None and now >= self.engage
            x = min(.008, .012 * max(0., now-self.engage-1.05)) if grip else 0.
            pose = [1., 0., 0., x, 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]
            self.vr.publish(VRInput(stamp=self.get_clock().now().to_msg(), source_id='csp-fixture',
                                   seq=self.seq, runtime_mode='real', side=side, pose=pose,
                                   grip=float(grip), valid=True))

    def until(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.018)
            if predicate():
                print(label, self.state, flush=True)
                return
        raise AssertionError((label, self.state, len(self.packets), self.mode_seen))

    def request(self, name, *, success=True):
        client = self.create_client(Trigger, '/dexbot2_real/'+name)
        assert client.wait_for_service(timeout_sec=3.), name
        future = client.call_async(Trigger.Request())
        self.until(future.done, 3., name)
        result = future.result()
        assert result.success == success, (name, result.message)
        self.destroy_client(client)

    def at(self, phase, name=None, epoch=None):
        return (self.state.get('phase') == phase and
                (name is None or self.state.get('requested') == name) and
                (epoch is None or self.state.get('epoch') == epoch))

    def prepare_and_arm(self, fixture_pid):
        self.request('prepare')
        self.until(lambda: self.at('waiting_local_arm') and self.count_publishers(self.topic) == 1,
                   3., 'waiting for local arm')
        before = len(self.packets)
        before_positions = len(self.positions)
        self.until(lambda: len(self.positions) >= before_positions + 5, 2., 'feedback before arm')
        assert len(self.packets) == before, 'command was sent before local authorization'
        assert self.state.get('write_enable') == 0, 'previous publisher packet was re-enabled'
        self.first_csp = None
        os.kill(fixture_pid, signal.SIGUSR1)
        self.until(lambda: self.at('holding') and self.state.get('reason') == 'RT_CSP_HOLD_OBSERVED',
                   5., 'CSP hold observed')
        assert self.first_csp is not None and time.monotonic() - self.first_csp >= .55, (
            'Orin entered holding before RT reported applied drive Kp', self.state)
        modes = [mode for mode, _ in self.packets[before:]]
        assert modes and modes[0] == RobotCommand.ZERO_FORCE and RobotCommand.DRIVE_CSP in modes, modes

    def measured_reference(self):
        import numpy as np
        import pinocchio as pin
        from bindu_contracts.resources import package_share
        from bindu_hardware.dexbot2 import Dexbot2Device
        from bindu_runtime.robot_setup import RobotSetup

        robot = RobotSetup.load(package_share('bindu_runtime') / 'config/robots/wheel_gen2/robot_wheel_gen2.json')
        device = Dexbot2Device(json.loads(robot.position_mapping.read_text()), robot.active_joints)
        q = device.model_positions(dict(zip(device.mapping.channels, self.positions[-1])))
        model = pin.buildModelFromUrdf(str(robot.urdf))
        angles = np.zeros(model.nq)
        for name, angle in q.items():
            angles[model.joints[model.getJointId(name)].idx_q] = angle
        data = model.createData()
        pin.framesForwardKinematics(model, data, angles)
        pose = data.oMf[model.getFrameId('right_hand')]
        xyz = pose.translation + [0., .002, -.0035]
        rot = pin.Quaternion(pose.rotation).coeffs()
        target = Transform()
        target.translation.x, target.translation.y, target.translation.z = map(float, xyz)
        target.rotation.x, target.rotation.y, target.rotation.z, target.rotation.w = map(float, rot)
        msg = MultiDOFJointTrajectory()
        msg.header.frame_id = robot.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ['right_hand']
        for offset in (0, 250_000_000, 500_000_000):
            point = MultiDOFJointTrajectoryPoint(transforms=[deepcopy(target)])
            point.time_from_start.nanosec = offset
            msg.points.append(point)
        return msg

    def check_right_arm_pdo(self):
        assert self.pdo, 'no right-arm samples at the Orin DDS subscriber'
        assert any(msg.valid_mask == 0x7e for msg in self.pdo)
        assert any(msg.valid_mask == 0x7f for msg in self.pdo)
        assert len({msg.session for msg in self.pdo}) == 1 and self.pdo[0].session
        for a, b in zip(self.pdo, self.pdo[1:]):
            assert a.rt_timestamp_ns < b.rt_timestamp_ns and a.cycle < b.cycle
        for msg in self.pdo:
            assert msg.wkc == msg.expected_wkc == 60 and msg.rt_age_ns < 200_000_000
            for i, (velocity, count) in enumerate(zip(msg.velocity_rad_s, msg.torque_raw)):
                assert abs(velocity - .01 * (i + 1)) < 1e-12
                assert count == -700 + 100 * i + msg.cycle % 20
        assert any(max(map(abs, msg.position_rad)) > .0001 for msg in self.pdo)
        print('PASS right-arm PDO', len(self.pdo), 'samples', flush=True)

    def run(self, fixture_pid):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'ready to prepare')
        self.request('teleop', success=False)
        self.until(lambda: len(self.positions) >= 100, 3., 'DDS feedback established')
        self.prepare_and_arm(fixture_pid)
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop', 1), 8., 'teleop owns exit')
        self.engage = time.monotonic() + .25
        self.until(lambda: any(max(map(abs, q[:7])) > 1e-5 for mode, q in self.packets if mode == 2),
                   6., 'teleop changes arm targets')
        self.engage = None

        # A packet captured before selection must have no effect in the new session.
        if self.online_reference:
            stale = self.measured_reference()
            stale.header.frame_id = 'wrong_frame'
        self.request('mpc')
        if self.online_reference:
            self.until(lambda: self.at('holding', 'mpc', 1), 6., 'holding before online reference')
            self.reference_pub.publish(stale)
            before = len(self.positions)
            self.until(lambda: len(self.positions) > before+15, 2., 'old online reference ignored')
            assert self.at('holding', 'mpc', 1) and self.state['reason'] == 'RT_CSP_HOLD_OBSERVED'
            self.reference = self.measured_reference()
        self.until(lambda: self.at('active', 'mpc', 2), 35., 'MPC owns exit')
        assert ('stopping', 'mpc', 1) in self.mode_seen
        assert ('holding', 'mpc', 1) in self.mode_seen
        previous = self.positions[-1][7:14]
        self.until(lambda: max(abs(a-b) for a,b in zip(previous, self.positions[-1][7:14])) > .0001,
                   5., 'MPC changes measured right arm')
        assert abs(self.positions[-1][14] + .2) < 1e-10
        assert self.count_publishers(self.topic) == 1
        if self.compliance:
            self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'bounded load correction')
            assert max(math.hypot(v.x, v.y, v.z) for v in self.offsets) <= .002000001

        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop', 3), 8., 'teleop regained exit')
        self.reference = None
        assert ('stopping', 'teleop', 2) in self.mode_seen
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state.get('requested') is None, 6., 'cancel holds CSP')
        assert self.state.get('rt_state') == 3 and self.count_publishers(self.topic) == 1

        self.request('release')
        self.until(lambda: self.at('idle') and self.state.get('reason') == 'RT_RELEASE_CONFIRMED'
                   and not self.count_publishers(self.topic), 6., 'release acknowledged')
        self.prepare_and_arm(fixture_pid)
        if self.online_reference:
            self.request('mpc')
            self.reference = self.measured_reference()
            self.offsets.clear()
            self.until(lambda: self.at('active', 'mpc', 4), 35., 'next local RT session with online reference')
            if self.compliance:
                self.until(lambda: bool(self.offsets), 2., 'new compliance session')
                assert (self.offsets[0].x, self.offsets[0].y, self.offsets[0].z) == (0., 0., 0.)
                self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'reacquired load')
                os.kill(fixture_pid, signal.SIGUSR2)
            else:
                self.reference = None
        else:
            self.request('teleop')
            self.until(lambda: self.at('active', 'teleop', 4), 8., 'next local RT session')
            self.feed = False
        self.until(lambda: self.at('fault') and not self.count_publishers(self.topic)
                   and self.state.get('rt_state') == 1, 5., 'source loss stops wire output')
        if self.online_reference:
            reason = 'DEXBOT2_COMPLIANCE_FEEDBACK_LOST' if self.compliance else 'DEXBOT2_MPC_REFERENCE_EXPIRED'
            assert self.state['reason'] == reason, self.state
        self.request('prepare', success=False)
        assert all(len(q) == 48 and math.isfinite(q[14]) for _, q in self.packets)
        print('PASS', dict(command_packets=len(self.packets), feedback_samples=len(self.positions),
                           source_epochs=self.state['epoch']), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture-pid', required=True, type=int)
    parser.add_argument('--right-arm-pdo', action='store_true')
    parser.add_argument('--online-reference', action='store_true')
    parser.add_argument('--compliance', action='store_true')
    args = parser.parse_args()
    name = Path(os.readlink(f'/proc/{args.fixture_pid}/exe')).name
    if (name != 'dexbot2_csp_fixture' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            os.environ.get('ROS_DOMAIN_ID', '0') == '0'):
        raise SystemExit('Only run this test with the no-hardware CSP fixture in an isolated ROS domain')
    rclpy.init()
    probe = Probe(right_arm_pdo=args.right_arm_pdo, online_reference=args.online_reference,
                  compliance=args.compliance)
    try:
        probe.run(args.fixture_pid)
        if args.right_arm_pdo:
            probe.check_right_arm_pdo()
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
