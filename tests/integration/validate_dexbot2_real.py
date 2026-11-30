"""Exercise the Orin real protocol against the vendor's no-hardware CSP fixture."""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import Transform, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from bindu_interfaces.msg import MotionCommand, VRInput
from bindu_interfaces.srv import GripperControl
from soem_shm_control.msg import RobotCommand


class Probe(Node):
    topic = '/robot/joint_position_command'

    def __init__(self, right_arm_pdo=False, online_reference=False, compliance=False, tracer=False, waist=False,
                 nominal_base=False):
        super().__init__('dexbot2_csp_graph_probe')
        self.state, self.packets, self.positions = {}, [], []
        self.mode_seen = []
        self.first_csp = None
        self.hand_packets = []
        self.pdo = []
        self.online_reference = online_reference or compliance or tracer
        self.tracer = tracer
        self.waist = waist
        self.nominal_base = nominal_base
        if tracer:
            self.odom_pub = self.create_publisher(Odometry, '/odom', 5)
            self.create_subscription(Twist, '/cmd_vel', self.on_base_command, 5)
            self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
            self.base_pose = [1., -.3, math.pi - .004 if nominal_base else .35]
            self.base_commands = []
            self.base_tick = time.monotonic()
            self.can_feedback = True
        self.compliance = compliance
        self.offsets = []
        if compliance:
            self.create_subscription(Vector3Stamped, '/dexbot2_real/compliance_offset',
                                     lambda msg: self.offsets.append(msg.vector), qos_profile_sensor_data)
        self.reference = None
        self.fixed_reference = None
        self.retreat_command = None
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
        self.hand_packets.append((list(msg.hand_action), list(msg.position[33:])))
        if self.first_csp is None and msg.arm_mode == RobotCommand.DRIVE_CSP:
            self.first_csp = time.monotonic()

    def on_state(self, msg):
        self.state = json.loads(msg.data)
        key = self.state['phase'], self.state['requested'], self.state['epoch']
        if not self.mode_seen or self.mode_seen[-1] != key:
            self.mode_seen.append(key)

    def on_base_command(self, cmd):
        self.base_commands.append((time.monotonic(), cmd.linear.x, cmd.angular.z))

    def emit_base(self, now):
        dt = now - self.base_tick
        self.base_tick = now
        last = self.base_commands[-1] if self.base_commands else (0., 0., 0.)
        v, w = last[1:] if now - last[0] < .5 else (0., 0.)
        x, y, yaw = self.base_pose
        self.base_pose = [x + v*math.cos(yaw)*dt, y + v*math.sin(yaw)*dt, yaw + w*dt]
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.base_pose[:2]
        msg.pose.pose.orientation.z = math.sin(self.base_pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(self.base_pose[2] / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
        self.odom_pub.publish(msg)
        if self.can_feedback:
            data = struct.pack('>hh4x', round(v*1000), round(w*1000))
            try:
                self.socket.sendto(struct.pack('=IB3x8s', 0x221, 8, data), os.environ['DEXBOT2_FIXTURE_CAN'])
            except (BlockingIOError, FileNotFoundError):
                pass

    def emit(self):
        now = time.monotonic()
        if self.tracer:
            self.emit_base(now)
        if now >= self.next_reference_at:
            if self.reference is not None:
                self.reference.header.stamp = self.get_clock().now().to_msg()
                if self.compliance:
                    for point in self.reference.points:
                        point.transforms[0].translation.x += .001
                self.reference_pub.publish(self.reference)
            if self.fixed_reference is not None:
                self.fixed_reference.header.stamp = self.get_clock().now().to_msg()
                self.fixed_reference_pub.publish(self.fixed_reference)
            if self.retreat_command is not None:
                self.retreat_command.stamp = self.get_clock().now().to_msg()
                self.retreat_pub.publish(self.retreat_command)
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

    def open_right_hand(self, *, epoch=None, stamp=None):
        client = self.create_client(GripperControl, '/dexbot2_real/open_right_hand')
        assert client.wait_for_service(timeout_sec=3.)
        request = GripperControl.Request(
            operation='open', side='right', epoch=self.state['epoch'] if epoch is None else epoch,
            stamp=self.get_clock().now().to_msg() if stamp is None else stamp, valid_for=.4)
        future = client.call_async(request)
        self.until(future.done, 3., 'right hand request')
        self.destroy_client(client)
        return future.result()

    def run_right_hand_release(self, fixture_pid, *, fixed_withdrawal=False, retreat=None):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'bridge ready')
        self.until(lambda: any(n.node_name == 'soem_shm_bridge' for n in
                               self.get_subscriptions_info_by_topic(self.topic)), 3., 'DDS bridge discovered')
        self.prepare_and_arm(fixture_pid)
        source = 'mpc' if self.tracer else 'teleop'
        self.request(source)
        if self.tracer:
            self.reference = self.measured_reference()
        self.until(lambda: self.at('active', source, 1), 10., 'source owns exit')
        assert not self.open_right_hand().accepted
        if self.tracer:
            self.until(lambda: any((v < -.001 and w > .001) if self.nominal_base else
                                   (abs(v) > .001 or abs(w) > .001) for _, v, w in self.base_commands),
                       4., 'Tracer moved before release')
            self.can_feedback = False
        old_stamp = self.get_clock().now().to_msg()
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state['requested'] is None, 4., 'hold before opening')
        assert not self.open_right_hand(epoch=0).accepted
        assert self.open_right_hand(stamp=old_stamp).code == 'DEXBOT2_RIGHT_HAND_STALE_REQUEST'
        if self.tracer:
            assert self.state['base_phase'] == 'stopping'
            assert self.open_right_hand().code == 'DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD'
            self.can_feedback = True
            self.until(lambda: self.state['base_phase'] == 'stopped', 3., 'Tracer stop confirmed')
        assert self.open_right_hand().accepted
        self.request('teleop', success=False)
        self.until(lambda: self.state['right_hand']['rt_ack'] == [1, 3, 1], 5., 'hand stopping, standby pending')
        assert self.state['right_hand']['outcome'] == 'sent'
        self.until(lambda: self.state['right_hand']['outcome'] == 'reached', 2., 'hand reached in standby')
        assert self.state['right_hand']['rt_ack'] == [1, 4, 1]
        assert self.count_publishers(self.topic) == 1
        latched = [q for action, q in self.hand_packets if action == [0, 1]]
        assert latched and all(q == [.1, .13, -.02] * 5 for q in latched)

        if fixed_withdrawal or retreat:
            self.run_fixed_withdrawal(retreat)
            return
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop', 2), 5., 'source resumes after standby')
        assert self.hand_packets[-1] == ([0, 1], [.1, .13, -.02] * 5)
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state['requested'] is None, 4., 'hold before next action')
        assert self.open_right_hand().accepted
        self.until(lambda: self.state['right_hand']['rt_ack'] == [2, 2, 0], 3., 'second action in flight')
        self.request('cancel')
        self.until(lambda: self.at('idle') and self.state['reason'] == 'RT_RELEASE_CONFIRMED' and
                   not self.count_publishers(self.topic), 4., 'cancel released RT stream')
        assert self.state['right_hand']['outcome'] == 'interrupted'
        before = len(self.hand_packets)
        self.prepare_and_arm(fixture_pid)
        assert len(self.hand_packets) > before
        assert all(action == [0, 0] for action, _ in self.hand_packets[before:])
        assert self.state['right_hand']['outcome'] is None
        self.request('release')
        self.until(lambda: self.at('idle') and not self.count_publishers(self.topic), 4., 'new stream released')
        print('PASS right hand: terminal standby, cancellation, and no replay across RT sessions', flush=True)

    def run_fixed_withdrawal(self, retreat=None):
        self.fixed_reference_pub = self.create_publisher(MultiDOFJointTrajectory, 'mpc/fixed_reference', 1)
        self.request('mpc_fixed')
        self.until(lambda: self.at('holding', 'mpc_fixed', 1), 4., 'fixed source awaiting its own reference')
        before = len(self.positions)
        self.until(lambda: len(self.positions) > before + 25, 3., 'old mobile stream cannot start fixed MPC')
        assert self.at('holding', 'mpc_fixed', 1) and not self.count_publishers('/cmd_vel')
        if retreat:
            self.request('base_retreat', success=False)
        _, pose = self.measured_wrist()
        backwards = -pose.rotation[:, 2]
        start = pose.translation.copy()
        body = self.positions[-1][14:18]
        base = tuple(self.base_pose)
        self.fixed_reference = self.measured_reference(fixed=True)
        self.until(lambda: self.at('active', 'mpc_fixed', 2) and self.state.get('mpc_applied_reference'),
                   10., 'fixed MPC applied a fresh palm-axis reference')
        def withdrawn():
            return float((self.measured_wrist()[1].translation - start) @ backwards)

        self.until(lambda: withdrawn() > .002, 4., 'measured wrist moved back along its palm axis')
        print('Measured palm-axis withdrawal (m)', round(withdrawn(), 6), flush=True)
        assert self.positions[-1][14:18] == body and tuple(self.base_pose) == base
        assert not self.count_publishers('/cmd_vel') and self.count_publishers(self.topic) == 1
        if retreat:
            self.run_retreat(retreat)
            return
        self.can_feedback = False
        self.until(lambda: self.at('fault') and self.state['reason'] == 'DEXBOT2_FIXED_BASE_FEEDBACK_LOST' and
                   not self.count_publishers(self.topic) and self.state['rt_state'] == 1,
                   5., 'loss of Tracer observation stops withdrawal and releases RT')
        print('PASS fixed-base withdrawal after the right-hand action', flush=True)

    def run_retreat(self, stop):
        self.retreat_pub = self.create_publisher(MotionCommand, 'base/retreat_velocity', 1)
        self.until(lambda: self.state['retreat']['clear'], 5., 'measured palm clearance established')
        old_stamp = self.get_clock().now().to_msg()
        before = len(self.base_commands)
        self.request('base_retreat')
        self.until(lambda: self.at('holding', 'base_retreat', 2), 4., 'upper body holds before base retreat')
        cmd = MotionCommand(schema_version=1, runtime_mode='real', mode='base_velocity', resource_group='base',
                            epoch=self.state['retreat']['epoch'], stamp=old_stamp, duration=.6, valid_for=.8)
        cmd.velocity.linear.x = -.028
        self.retreat_pub.publish(cmd)
        count = len(self.positions)
        self.until(lambda: len(self.positions) > count + 9, 2., 'pre-selection command ignored')
        assert self.at('holding', 'base_retreat', 2) and len(self.base_commands) == before
        cmd.epoch -= 1
        cmd.stamp = self.get_clock().now().to_msg()
        self.retreat_pub.publish(cmd)
        count = len(self.positions)
        self.until(lambda: len(self.positions) > count + 14, 2., 'old retreat commands ignored')
        assert self.at('holding', 'base_retreat', 2) and len(self.base_commands) == before
        cmd.epoch += 1
        cmd.stamp = self.get_clock().now().to_msg()
        cmd.duration, cmd.valid_for = .28, .4
        if stop == 'reference_expired':
            horizon_pub = self.create_publisher(MultiDOFJointTrajectory, 'base/retreat_horizon', 1)
            self.until(lambda: horizon_pub.get_subscription_count() == 1, 2., 'retreat horizon discovered')
            horizon = MultiDOFJointTrajectory(joint_names=['base_link'])
            horizon.header.frame_id = 'base_link'
            horizon.header.stamp = self.get_clock().now().to_msg()
            for offset, speed in [(0, -.012), (220_000_000, -.020), (420_000_000, 0.)]:
                point = MultiDOFJointTrajectoryPoint(velocities=[Twist()])
                point.time_from_start.nanosec = offset
                point.velocities[0].linear.x = speed
                horizon.points.append(point)
            horizon_pub.publish(horizon)
        else:
            self.retreat_command = cmd
        self.until(lambda: self.at('active', 'base_retreat', 3) and len(self.base_commands) > before and
                   self.base_commands[-1][1] < 0., 3., 'base-only velocity starts')
        start = len(self.packets) - 1
        q = self.packets[start][1][:18]
        self.until(lambda: self.at('holding') and self.state['requested'] is None and
                   self.state['base_phase'] == 'stopped' and self.state['retreat']['outcome'] == stop,
                   5., 'retreat ended with measured base stop and CSP hold')
        assert self.count_publishers(self.topic) == 1 and not self.count_publishers('/cmd_vel')
        assert all(max(abs(a-b) for a, b in zip(p[:18], q)) < 1e-5 for _, p in self.packets[start:])
        assert self.base_commands[-1][1:] == (0., 0.)
        if stop == 'reference_expired':
            assert {round(v, 3) for _, v, _ in self.base_commands[before:]} >= {-.012, -.020, 0.}
        assert self.state['retreat']['distance_m'] >= .01 if stop == 'distance_reached' else (
            self.state['retreat']['distance_m'] < .01)
        print('PASS base retreat', stop, round(self.state['retreat']['distance_m'], 6), flush=True)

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

    def measured_wrist(self):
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
        return robot, data.oMf[model.getFrameId('right_hand')].copy()

    def measured_reference(self, *, fixed=False):
        import numpy as np
        import pinocchio as pin

        robot, pose = self.measured_wrist()
        if self.tracer and not fixed:
            x, y, yaw = self.base_pose
            mount = pin.rpy.rpyToMatrix(np.array([0., 0., yaw + np.pi/2]))
            pose = pin.SE3(mount, np.array([x, y, 0.])) * pose
            xyz = pose.translation if self.nominal_base else pose.translation + [.015, .009, -.004]
        elif fixed:
            xyz = pose.translation - .008 * pose.rotation[:, 2]
        else:
            xyz = pose.translation + [0., .002, -.0035]
        rot = pin.Quaternion(pose.rotation).coeffs()
        target = Transform()
        target.translation.x, target.translation.y, target.translation.z = map(float, xyz)
        target.rotation.x, target.rotation.y, target.rotation.z, target.rotation.w = map(float, rot)
        msg = MultiDOFJointTrajectory()
        msg.header.frame_id = "odom" if self.tracer and not fixed else robot.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ['right_hand']
        include_base = self.nominal_base and self.tracer and not fixed
        if include_base:
            msg.joint_names.append('base_link')
        for offset in (0, 250_000_000, 500_000_000):
            point = MultiDOFJointTrajectoryPoint(transforms=[deepcopy(target)])
            if include_base:
                # First base action in D's archived step-1152 output.
                v, w = -.048339540090873254, .04499602340345393
                heading = math.remainder(yaw + w * offset*1e-9, math.tau)
                drive = Transform()
                drive.translation.x = x + v/w * (math.sin(heading) - math.sin(yaw))
                drive.translation.y = y - v/w * (math.cos(heading) - math.cos(yaw))
                drive.rotation.z, drive.rotation.w = math.sin(heading/2), math.cos(heading/2)
                speed = Twist()
                speed.linear.x, speed.angular.z = v, w
                point.transforms.append(drive)
                point.velocities = [Twist(), speed]
            point.time_from_start.nanosec = offset
            msg.points.append(point)
        return msg

    def check_right_arm_pdo(self, fixture_pid):
        assert self.pdo, 'no right-arm samples at the Orin DDS subscriber'
        assert any(msg.valid_mask == 0x7e for msg in self.pdo)
        assert any(msg.valid_mask == 0x7f for msg in self.pdo)
        assert list(self.pdo[0].body_position_rad) == [-.2, 0., 0., 0.]
        assert list(self.pdo[0].left_arm_position_rad) == [0.] * 7
        assert list(self.pdo[0].right_hand_position_rad) == [0.] * 15
        os.kill(fixture_pid, signal.SIGUSR2)
        self.until(lambda: all(math.isnan(v) for v in self.pdo[-1].right_hand_position_rad[:3]) and
                   all(v == 0. for v in self.pdo[-1].right_hand_position_rad[3:]), 2., 'held hand stays unavailable')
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
        waist_before = self.positions[-1][14:16]
        self.until(lambda: self.at('active', 'mpc', 2), 35., 'MPC owns exit')
        assert ('stopping', 'mpc', 1) in self.mode_seen
        assert ('holding', 'mpc', 1) in self.mode_seen
        previous = self.positions[-1][7:14]
        self.until(lambda: max(abs(a-b) for a,b in zip(previous, self.positions[-1][7:14])) > .0001,
                   5., 'MPC changes measured right arm')
        if self.waist:
            self.until(lambda: min(abs(a-b) for a, b in zip(self.positions[-1][14:16], waist_before)) > .00005,
                       3., 'both waist joints move from measured configuration')
        else:
            assert abs(self.positions[-1][14] + .2) < 1e-10
        assert self.count_publishers(self.topic) == 1
        if self.tracer:
            self.until(lambda: any(abs(v) > .001 or abs(w) > .001 for _, v, w in self.base_commands),
                       3., 'MPC sends Tracer velocity')
            assert all(abs(v)+.26*abs(w) <= .1+1e-8 for _, v, w in self.base_commands)
        if self.compliance:
            self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'bounded load correction')
            assert max(math.hypot(v.x, v.y, v.z) for v in self.offsets) <= .002000001

        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop', 3), 8., 'teleop regained exit')
        self.reference = None
        if self.waist:
            hold = self.positions[-1][14:16]
            before = len(self.positions)
            self.until(lambda: len(self.positions) >= before+20, 2., 'waist held through teleop handoff')
            assert max(abs(a-b) for a, b in zip(self.positions[-1][14:16], hold)) < .00002
            assert min(abs(a-b) for a, b in zip(self.positions[-1][14:16], waist_before)) > .00005
        if self.tracer:
            assert self.state['base_phase'] == 'stopped'
            assert self.base_commands[-1][1:] == (0., 0.)
            assert not self.count_publishers('/cmd_vel')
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
            self.active_mobile_sent = self.state['sent']
            if self.compliance:
                self.until(lambda: bool(self.offsets), 2., 'new compliance session')
                assert (self.offsets[0].x, self.offsets[0].y, self.offsets[0].z) == (0., 0., 0.)
                self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'reacquired load')
                os.kill(fixture_pid, signal.SIGUSR2)
            elif self.tracer:
                self.until(lambda: self.state.get('sent', 0) >= self.active_mobile_sent+3, 2.,
                           'next combined output established')
                self.can_feedback = False
            else:
                self.reference = None
        else:
            self.request('teleop')
            self.until(lambda: self.at('active', 'teleop', 4), 8., 'next local RT session')
            self.feed = False
        self.until(lambda: self.at('fault') and not self.count_publishers(self.topic)
                   and self.state.get('rt_state') == 1, 5., 'source loss stops wire output')
        if self.online_reference:
            if self.tracer:
                reason = 'DEXBOT2_TRACER_FEEDBACK_LOST'
            elif self.compliance:
                reason = 'DEXBOT2_COMPLIANCE_FEEDBACK_LOST'
            else:
                reason = 'DEXBOT2_MPC_REFERENCE_EXPIRED'
            assert self.state['reason'] == reason, self.state
        if self.tracer:
            assert not self.count_publishers('/cmd_vel')
            self.until(lambda: self.state.get('base_phase') == 'unconfirmed', 6.,
                       'ROS odometry alone cannot confirm Tracer stop')
            self.socket.close()
        self.request('prepare', success=False)
        assert all(len(q) == 48 and math.isfinite(q[14]) for _, q in self.packets)
        print('PASS', dict(command_packets=len(self.packets), feedback_samples=len(self.positions),
                           source_epochs=self.state['epoch']), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture-pid', required=True, type=int)
    parser.add_argument('--right-arm-pdo', action='store_true')
    parser.add_argument('--right-hand-release', action='store_true')
    parser.add_argument('--fixed-withdrawal', action='store_true')
    parser.add_argument('--retreat', choices=('distance_reached', 'reference_expired', 'timeout'))
    parser.add_argument('--online-reference', action='store_true')
    parser.add_argument('--compliance', action='store_true')
    parser.add_argument('--tracer', action='store_true')
    parser.add_argument('--waist', action='store_true')
    parser.add_argument('--nominal-base', action='store_true')
    args = parser.parse_args()
    name = Path(os.readlink(f'/proc/{args.fixture_pid}/exe')).name
    if (name != 'dexbot2_csp_fixture' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            os.environ.get('ROS_DOMAIN_ID', '0') == '0'):
        raise SystemExit('Only run this test with the no-hardware CSP fixture in an isolated ROS domain')
    rclpy.init()
    probe = Probe(right_arm_pdo=args.right_arm_pdo, online_reference=args.online_reference,
                  compliance=args.compliance, tracer=args.tracer or args.waist or args.fixed_withdrawal or args.retreat,
                  waist=args.waist, nominal_base=args.nominal_base)
    try:
        if args.right_hand_release or args.fixed_withdrawal or args.retreat:
            probe.run_right_hand_release(args.fixture_pid, fixed_withdrawal=args.fixed_withdrawal, retreat=args.retreat)
        else:
            probe.run(args.fixture_pid)
        if args.right_arm_pdo:
            probe.check_right_arm_pdo(args.fixture_pid)
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
