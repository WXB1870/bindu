"""Tracer command ownership, measured odometry and independent CAN freshness."""
from collections import deque
from dataclasses import dataclass
import math
import socket
import struct

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, qos_profile_sensor_data

from .common import seconds


class TracerCanFeedback:
    """Only receive standard 0x221 motion feedback. Never send a CAN frame."""

    MOTION_STATE = 0x221
    TIMESTAMP_NS = getattr(socket, 'SO_TIMESTAMPNS', 35)  # Linux SocketCAN

    def __init__(self, interface):
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW | socket.SOCK_NONBLOCK, socket.CAN_RAW)
        try:
            # Exclude extended, RTR and error frames sharing these identifier bits.
            self.socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                   struct.pack('=II', self.MOTION_STATE, 0xe00007ff))
            self.socket.setsockopt(socket.SOL_SOCKET, self.TIMESTAMP_NS, 1)
            self.socket.bind((interface,))
        except OSError:
            self.close()
            raise
        self.motion = None

    def latest(self):
        while True:
            try:
                frame, ancillary, *_ = self.socket.recvmsg(16, socket.CMSG_SPACE(16))
            except BlockingIOError:
                return self.motion
            if len(frame) != 16 or frame[4] != 8:
                continue
            for level, kind, value in ancillary:
                if level == socket.SOL_SOCKET and kind == self.TIMESTAMP_NS:
                    sec, ns = struct.unpack('@ll', value)
                    v, yaw_rate = struct.unpack_from('>hh', frame, 8)
                    self.motion = sec + ns * 1e-9, (v * .001, yaw_rate * .001)

    def close(self):
        self.socket.close()


@dataclass(frozen=True)
class TracerOdometry:
    stamp: float
    pose: tuple[float, float, float]
    velocity: tuple[float, float]
    can_stamp: float = 0.


class Dexbot2Tracer:
    """Tie a vendor Twist receiver to the source that publishes real odometry."""

    REST_SECONDS = .2

    def __init__(self, node, *, can_feedback_factory=TracerCanFeedback):
        self.node = node
        readonly = ParameterDescriptor(read_only=True)
        parameter = lambda name, default: node.declare_parameter(name, default, descriptor=readonly).value
        self.command_topic = parameter('tracer_command_topic', '/cmd_vel')
        self.odom_topic = parameter('tracer_odom_topic', '/odom')
        self.odom_frame = parameter('tracer_odom_frame', 'odom')
        self.base_frame = parameter('tracer_base_frame', 'base_link')
        self.track = parameter('tracer_track_m', 0.)
        self.wheel_cap = parameter('tracer_wheel_cap_m_s', 0.)
        self.cad_yaw = parameter('tracer_cad_yaw_rad', math.pi / 2)
        if (not all(math.isfinite(x) and x > 0 for x in (self.track, self.wheel_cap)) or
                not math.isfinite(self.cad_yaw)):
            raise ValueError('DEXBOT2_TRACER_REQUIRES_MEASURED_TRACK_AND_WHEEL_CAP')
        profile = node.robot.profile
        self.timeout = profile.max_tick_gap
        self.stop_timeout = profile.stop_timeout
        self.rest_limits = tuple(profile.feedback_tolerances[k]
                                 for k in ('base_linear_velocity', 'base_angular_velocity'))
        self.feedback = can_feedback_factory(parameter('tracer_can_interface', 'can0'))
        self.pub = None
        self.odometry = deque(maxlen=16)
        self.motion = deque(maxlen=16)
        self.phase = 'idle'
        self.stop_at = self.stop_deadline = self.rest_at = 0.
        node.create_subscription(Odometry, self.odom_topic, self.observe, qos_profile_sensor_data)

    def observe(self, msg):
        stamp = seconds(msg.header.stamp)
        if self.odometry and stamp <= self.odometry[-1].stamp:
            return
        pose, velocity = msg.pose.pose, msg.twist.twist
        q = pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        measured = pose.position.x, pose.position.y, yaw
        speed = velocity.linear.x, velocity.angular.z
        if ((msg.header.frame_id, msg.child_frame_id) != (self.odom_frame, self.base_frame) or
                not all(map(math.isfinite, (*measured, *speed, q.x, q.y, q.z, q.w))) or
                math.hypot(q.x, q.y, q.z, q.w) == 0.):
            self.odometry.clear()
            return
        if self.odometry:
            previous = self.odometry[-1].pose[2]
            measured = *measured[:2], previous + math.remainder(yaw - previous, 2*math.pi)
        self.odometry.append(TracerOdometry(stamp, measured, speed))

    def latest(self, now):
        motion = self.feedback.latest()
        if motion is not None and (not self.motion or motion[0] > self.motion[-1][0]):
            self.motion.append(motion)
        now = max(now, self.node._now())
        odom = self.odometry[-1] if self.odometry else None
        if (odom is not None and motion is not None and 0. <= now - odom.stamp <= self.timeout and
                0. <= now - motion[0] <= self.timeout):
            return TracerOdometry(odom.stamp, odom.pose, motion[1], motion[0])
        return None

    def motion_at(self, stamp):
        odom = next((entry for entry in reversed(self.odometry) if 0. <= stamp-entry.stamp <= self.timeout), None)
        motion = [(t, velocity) for t, velocity in self.motion if 0. <= stamp-t <= self.timeout]
        if odom is not None and len(motion) >= 2:
            (before, old_velocity), (current, velocity) = motion[-2:]
            rates = tuple((new-old)/(current-before) for new, old in zip(velocity, old_velocity))
            return TracerOdometry(odom.stamp, odom.pose, velocity, current), rates
        return None

    def still(self, sample):
        return sample is not None and all(abs(speed) <= limit
                                          for speed, limit in zip(sample.velocity, self.rest_limits))

    def open(self, sample):
        if self.phase not in ('idle', 'stopped') or not self.still(sample):
            raise ValueError('DEXBOT2_TRACER_NOT_STOPPED')
        node = self.node
        source = node.get_publishers_info_by_topic(self.odom_topic)
        target = node.get_subscriptions_info_by_topic(self.command_topic)
        if (node.count_publishers(self.command_topic) or len(source) != 1 or len(target) != 1 or
                (source[0].node_name, source[0].node_namespace) != (target[0].node_name, target[0].node_namespace)):
            raise ValueError('DEXBOT2_EXPECTED_EXCLUSIVE_TRACER_DRIVER')
        qos = QoSProfile(depth=1, lifespan=Duration(seconds=self.timeout))
        self.pub = node.create_publisher(Twist, self.command_topic, qos)
        self.phase = 'active'

    def ready(self):
        return self.pub is not None and self.pub.get_subscription_count() == 1

    def command(self, velocity):
        v, yaw_rate = velocity
        peak = max(abs(v - .5*self.track*yaw_rate), abs(v + .5*self.track*yaw_rate))
        if not math.isfinite(peak) or peak > self.wheel_cap + 1e-10:
            raise ValueError('DEXBOT2_TRACER_WHEEL_SPEED')
        if not self.ready() or self.node.count_publishers(self.command_topic) != 1:
            raise ValueError('DEXBOT2_TRACER_COMMAND_GRAPH_CHANGED')
        msg = Twist()
        msg.linear.x, msg.angular.z = v, yaw_rate
        return msg

    def stop(self, now, mono, *, fault=False):
        if self.phase != 'stopping':
            if self.pub is None:
                return
            self.phase = 'stopping'
            self.stop_at, self.stop_deadline, self.rest_at = now, mono + self.stop_timeout, 0.
        if fault:
            self._zero()
            self._drop()

    def _zero(self):
        if self.pub is not None and self.node.context.ok():
            self.pub.publish(Twist())

    def _drop(self):
        if self.pub is not None:
            self.node.destroy_publisher(self.pub)
            self.pub = None

    def step_stop(self, now, mono):
        if self.phase != 'stopping':
            return
        self._zero()
        sample = self.latest(now)
        if self.still(sample) and sample.can_stamp > self.stop_at:
            self.rest_at = self.rest_at or sample.can_stamp
            if sample.can_stamp - self.rest_at >= self.REST_SECONDS:
                self.phase = 'stopped'
                self._drop()
                return
        else:
            self.rest_at = 0.
        if mono > self.stop_deadline:
            self.phase = 'unconfirmed'
            self._drop()

    def close(self):
        self._zero()
        self._drop()
        self.feedback.close()
