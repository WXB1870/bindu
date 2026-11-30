"""ROS assembly shared by the real and simulated Dexbot-2 device lifecycles."""
import json
import time

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from bindu_contracts.resources import package_share
from bindu_contracts.teleoperation import VRFrame
from bindu_hardware.dexbot2 import Dexbot2Device
from bindu_interfaces.msg import VRInput
from bindu_teleoperation.config import load_config

from .common import seconds
from .dexbot2_execution import Dexbot2Execution
from .dexbot2_sources import Dexbot2Teleop
from .robot_setup import RobotSetup


class Dexbot2Node(Node):
    def __init__(self, runtime_mode, *, publish_mobile=None, limit_mpc_position=None):
        self.runtime_mode = runtime_mode
        super().__init__('dexbot2_' + ('real' if runtime_mode == 'real' else 'sim'))
        from soem_shm_control.msg import RobotCommand

        self.command_type = RobotCommand
        share = package_share('bindu_runtime')
        default_robot = share / 'config/robots/wheel_gen2/robot_wheel_gen2.json'
        robot_config = self.declare_parameter('robot_config', str(default_robot),
                                              descriptor=ParameterDescriptor(read_only=True)).value
        self.robot = RobotSetup.load(robot_config)
        self.device = Dexbot2Device(json.loads(self.robot.position_mapping.read_text()),
                                    self.robot.active_joints, self.robot.profile.groups.get('waist', ()))
        self.execution = Dexbot2Execution(self.robot.profile, self._publish_target, publish_mobile=publish_mobile,
                                          limit_mpc_position=limit_mpc_position)
        namespace = '/robot' if runtime_mode == 'real' else '/dexbot2_sim'
        self.command_topic = namespace + '/joint_position_command'
        self.status_topic = namespace + '/shm_status'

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
        self.last_stamp_ns = 0
        self.sent_count = 0
        self.report = None
        self.create_timer(self.robot.profile.control_period, self._tick)
        self.get_logger().info(f'{self.robot.robot_id} configuration {self.robot.digest}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _observe_status(self, msg):
        raise NotImplementedError

    def _on_frame(self, msg):
        if msg.runtime_mode != self.runtime_mode or msg.side not in self.robot.single_arm:
            return
        frame = VRFrame(msg.source_id, msg.seq, seconds(msg.stamp), msg.side, tuple(msg.pose),
                        msg.grip, msg.trigger, msg.init, msg.stop, msg.valid, msg.clutch_seq,
                        head_pose=tuple(msg.head_pose), head_stamp=seconds(msg.head_stamp),
                        head_age_s=msg.head_age_s, head_source_id=msg.head_source_id, head_seq=msg.head_seq)
        self.frames[msg.side] = frame

    def _select(self, mode, reply):
        try:
            if mode in ('mpc', 'mpc_fixed'):
                self._validate_mpc(mode)
            self._request_source(mode)
        except (ValueError, RuntimeError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, 'Requested ' + mode
        return reply

    def _ready(self, now, feedback):
        if self.requested == 'teleop':
            if self.teleop is None:
                configs = {side: load_config(path, self.robot.profile, self.robot.urdf.parent)
                           for side, path in self.robot.single_arm.items()}
                self.teleop = Dexbot2Teleop(configs)
            self.teleop.frames = self.frames
            return self.teleop.ready(now)
        if self.mpc is None:
            self.mpc = self._make_mpc(feedback)
        return self.mpc.ready()

    def _begin_source(self, positions, now, monotonic_now):
        mode = 'mpc' if self.requested == 'mpc_fixed' else self.requested
        joints = self.mpc.command_joints if mode == 'mpc' else self.execution.arm_names
        self.execution.begin(mode, positions, now, monotonic_now, joints=joints)
        if mode == 'teleop':
            self.teleop.reset()
        self.phase, self.reason = 'active', ''

    def _advance_source(self, feedback, now, monotonic_now):
        if self.execution.expired(monotonic_now):
            raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')
        source = self.teleop if self.execution.session.mode == 'teleop' else self.mpc
        source.tick(self.execution, feedback, now, monotonic_now)

    def _publish_target(self, reference):
        self._publish(self.device.encode(reference))

    def _publish(self, positions, *, arm_mode=0, kp=None, hand_action=(0, 0)):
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
        msg.hand_action = list(hand_action)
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
        report.update(self._device_report())
        if report != self.report:
            self.state_pub.publish(String(data=json.dumps(report)))
            self.report = report

    def _device_report(self):
        return {}

    def destroy_node(self):
        self.execution.end()
        self._drop_publisher()
        if self.teleop is not None:
            self.teleop.close()
        self._clear_mpc()
        return super().destroy_node()
