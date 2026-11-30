"""Orin application for the Dexbot-2 shared-memory simulator.

The simulator provides an explicit pause/restart acknowledgement. The real
bridge has no equivalent contract, so this executable requires sim_restart.
"""
import json
from pathlib import Path
import time

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from bindu_contracts.resources import package_share
from bindu_contracts.teleoperation import VRFrame
from bindu_hardware.dexbot2 import Dexbot2Device
from bindu_interfaces.msg import VRInput
from bindu_teleoperation.config import load_config

from .common import seconds, spin
from .dexbot2_execution import Dexbot2Execution
from .dexbot2_sources import Dexbot2FixedBaseMpc, Dexbot2Teleop
from .robot_setup import RobotSetup


class Dexbot2Node(Node):
    def __init__(self, runtime_mode):
        self.runtime_mode = runtime_mode
        super().__init__('dexbot2_' + ('real' if runtime_mode == 'real' else 'sim'))
        from soem_shm_control.msg import RobotCommand

        self.command_type = RobotCommand
        share = package_share('bindu_runtime')
        default_robot = share / 'config/robots/wheel_gen2/robot_wheel_gen2.json'
        robot_config = self.declare_parameter('robot_config', str(default_robot),
                                              descriptor=ParameterDescriptor(read_only=True)).value
        self.robot = RobotSetup.load(robot_config)
        self.device = Dexbot2Device(json.loads(self.robot.position_mapping.read_text()), self.robot.active_joints)
        self.execution = Dexbot2Execution(self.robot.profile, self.device, self._publish)
        self.declare_parameter('mpc_command', [''], descriptor=ParameterDescriptor(read_only=True))
        namespace = '/robot' if runtime_mode == 'real' else '/dexbot2_sim'
        self.command_topic = namespace + '/joint_position_command'
        self.status_topic = namespace + '/shm_status'
        if runtime_mode == 'simulation':
            self.control = self.create_client(SetBool, self.command_topic + '/stream_control')
            self.create_subscription(JointState, namespace + '/joint_states', self._observe, qos_profile_sensor_data)
        self.create_subscription(String, self.status_topic, self._observe_status, 1)
        self.create_subscription(VRInput, 'teleop/vr/input', self._on_frame, 5)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '~/state', state_qos)
        for mode in ('teleop', 'mpc', 'cancel'):
            self.create_service(Trigger, '~/' + mode, lambda request, reply, m=mode: self._select(m, reply))

        self.command_pub = self.teleop = self.mpc = None
        self.requested = self.future = None
        self.phase, self.reason = 'idle', ''
        self.frames = {}
        self.boundary_at = self.deadline = 0.
        self.first_sample = self.last_stamp_ns = 0
        self.first_sent = 0.
        self.sent_count = 0
        self.report = None
        self.create_timer(self.robot.profile.control_period, self._tick)
        self.get_logger().info(f'{self.robot.robot_id} configuration {self.robot.digest}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _observe(self, msg):
        try:
            self.device.gate.observe_joint_state(msg.name, msg.position, seconds(msg.header.stamp), self._now())
        except ValueError as exc:
            if self.command_pub is not None:
                self._abort(str(exc))

    def _observe_status(self, msg):
        try:
            self.device.gate.observe_status(msg.data, self._now())
        except ValueError as exc:
            if self.command_pub is not None:
                self._abort(str(exc))

    def _on_frame(self, msg):
        if msg.runtime_mode != self.runtime_mode or msg.side not in self.robot.single_arm:
            return
        frame = VRFrame(msg.source_id, msg.seq, seconds(msg.stamp), msg.side, tuple(msg.pose),
                        msg.grip, msg.trigger, msg.init, msg.stop, msg.valid, msg.clutch_seq,
                        head_pose=tuple(msg.head_pose), head_stamp=seconds(msg.head_stamp),
                        head_age_s=msg.head_age_s, head_source_id=msg.head_source_id, head_seq=msg.head_seq)
        self.frames[msg.side] = frame

    def _select(self, mode, reply):
        if mode == 'mpc':
            try:
                command = self.get_parameter('mpc_command').value
                if (len(command) != 8 or command[5] != 'fixed-arm' or
                        Path(command[2]).resolve() != self.robot.urdf):
                    raise ValueError('Configure the OCS2 fixed-arm bridge and the selected URDF')
            except (RuntimeError, ValueError) as exc:
                reply.success, reply.message = False, str(exc)
                return reply
        requested = None if mode == 'cancel' else mode
        try:
            self._request_source(requested)
        except (ValueError, RuntimeError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, 'Requested ' + mode
        return reply

    def _ready(self, now):
        if self.requested == 'teleop':
            if self.teleop is None:
                configs = {side: load_config(path, self.robot.profile, self.robot.urdf.parent)
                           for side, path in self.robot.single_arm.items()}
                self.teleop = Dexbot2Teleop(configs)
            self.teleop.frames = self.frames
            return self.teleop.ready(now)
        if self.mpc is None:
            self.mpc = self._make_mpc()
        return self.mpc.ready()

    def _make_mpc(self):
        return Dexbot2FixedBaseMpc(self.get_parameter('mpc_command').value,
                                  self.execution.arm_names, self.robot.profile.limits)

    def _publish(self, positions, *, arm_mode=0, kp=None):
        if self.count_publishers(self.command_topic) != 1 or self.command_pub.get_subscription_count() == 0:
            raise RuntimeError('DEXBOT2_COMMAND_GRAPH_CHANGED')
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= self.last_stamp_ns:
            raise RuntimeError('DEXBOT2_COMMAND_CLOCK')
        msg = self.command_type()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now_ns, 1_000_000_000)
        msg.name = list(self.device.mapping.channels)
        msg.position = list(positions)
        msg.arm_mode = arm_mode
        msg.arm_kp = [0.] * 14 if kp is None else kp
        msg.arm_kd = [0.] * 14
        msg.hand_action = [0, 0]
        self.command_pub.publish(msg)
        self.last_stamp_ns = now_ns
        self.sent_count += 1
        return now_ns

    def _open_publisher(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command_pub = self.create_publisher(self.command_type, self.command_topic, qos)

    def _drop_publisher(self):
        if self.command_pub is not None:
            self.destroy_publisher(self.command_pub)
            self.command_pub = None
        self.device.invalidate()
        self.first_sent = 0.

    def _clear_mpc(self):
        if self.mpc is not None:
            self.mpc.close()
            self.mpc = None

    def _abort(self, reason):
        self.get_logger().warn(reason)
        self.execution.end()
        self.requested = self.future = None
        self._drop_publisher()
        self._clear_mpc()
        self.phase, self.reason = 'idle', reason
        self.boundary_at = self._now()

    def _snapshot(self, now, monotonic_now):
        return self.device.snapshot(now)

    def _tick(self):
        status = None
        try:
            now = self._now()
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('DEXBOT2_REQUIRES_WALL_CLOCK')
            monotonic_now = time.monotonic()
            status, feedback = self._snapshot(now, monotonic_now)
            self._advance(feedback, now, monotonic_now)
        except (KeyError, OSError, RuntimeError, ValueError) as exc:
            if self.reason != str(exc) or self.phase != 'idle':
                self._abort(str(exc))
        report = dict(phase=self.phase, requested=self.requested, reason=self.reason,
                      epoch=self.execution.epoch, sent=self.sent_count,
                      sent_stamp_ns=self.last_stamp_ns, rt_state=status.state if status else None,
                      rt_error=status.error if status else None,
                      accepted=status.accepted if status else None,
                      upstream_sample=status.upstream_sample if status else None,
                      write_enable=status.write_enable if status else None)
        if report != self.report:
            self.state_pub.publish(String(data=json.dumps(report)))
            self.report = report

    def destroy_node(self):
        self.execution.end()
        self._drop_publisher()
        if self.teleop is not None:
            self.teleop.close()
        self._clear_mpc()
        return super().destroy_node()


class Dexbot2Simulation(Dexbot2Node):
    def __init__(self):
        super().__init__('simulation')

    def _request_source(self, requested):
        if requested != self.requested:
            self.requested = requested
            self.reason = ''
            if self.phase not in ('idle', 'stopping'):
                self._stop(self._now(), time.monotonic())
            elif self.phase == 'idle':
                self._clear_mpc()

    def _stop(self, now, monotonic_now):
        self.execution.end()
        self.boundary_at = now
        if not self.first_sent:
            self._drop_publisher()
            self._clear_mpc()
            self.phase, self.future = 'idle', None
            return
        self.phase = 'stopping'
        self.future = self.control.call_async(SetBool.Request(data=False))
        self.deadline = monotonic_now + self.robot.profile.stop_timeout

    def _advance(self, feedback, now, monotonic_now):
        status = feedback.status if feedback else None
        if self.phase == 'idle':
            if (self.requested is not None and status and status.sim_restart and status.hand_reset and
                    status.state == 1 and self.count_publishers(self.command_topic) == 0 and
                    self.control.service_is_ready() and self._ready(now)):
                self.phase = 'preparing'
                self.future = self.control.call_async(SetBool.Request(data=True))
                self.deadline = monotonic_now + self.robot.profile.stop_timeout
            return

        if not status or not status.sim_restart or not status.hand_reset:
            raise RuntimeError('DEXBOT2_SIM_FEEDBACK_LOST')
        if self.phase != 'active' and monotonic_now > self.deadline:
            raise RuntimeError('DEXBOT2_' + self.phase.upper() + '_TIMEOUT')
        if self.future is not None:
            if not self.future.done():
                return
            reply = self.future.result()
            self.future = None
            if not reply.success:
                raise RuntimeError('DEXBOT2_STREAM_CONTROL: ' + reply.message)

        if self.phase == 'stopping':
            if (status.state == 1 and status.write_enable == 0 and
                    min(feedback.stamp, self.device.gate.status_time) > self.boundary_at):
                self._drop_publisher()
                self._clear_mpc()
                self.phase = 'idle'
                self.reason = 'RT_DISARMED'
                self.boundary_at = now
            return

        if self.phase == 'preparing':
            if status.state != 1 or self.count_publishers(self.command_topic) != 0:
                raise RuntimeError('DEXBOT2_SIM_START_CONFLICT')
            self._open_publisher()
            self.phase, self.boundary_at = 'capturing', now
            self.deadline = monotonic_now + self.robot.profile.stop_timeout
            self.first_sample = status.accepted
            return

        if self.phase == 'capturing':
            if self.count_publishers(self.command_topic) > 1 or status.state not in (1, 2, 3):
                raise RuntimeError('DEXBOT2_SIM_CAPTURE_CONFLICT')
            if feedback.stamp <= self.boundary_at or self.command_pub.get_subscription_count() == 0:
                return
            if (self.first_sent and feedback.stamp > self.first_sent and status.state == 3 and
                    status.arm_mode == 0 and status.accepted > self.first_sample):
                self.device.capture()
                self.execution.begin(self.requested, feedback, now, monotonic_now)
                if self.requested == 'teleop':
                    self.teleop.reset()
                self.phase, self.reason = 'active', ''
                return
            if not self.first_sent:
                self.device.capture()
                self.first_sent = now
            target = {name: feedback.positions[name] for name in self.execution.arm_names}
            self._publish(self.device.encode(target))
            return

        if status.state != 3 or self.execution.expired(monotonic_now):
            raise RuntimeError('DEXBOT2_SOURCE_OR_RT_INTERRUPTED')
        source = self.teleop if self.execution.session.mode == 'teleop' else self.mpc
        source.tick(self.execution, feedback, now, monotonic_now)


def main():
    spin(Dexbot2Simulation, threaded=False)


if __name__ == '__main__':
    main()
