"""Orin entry point for the existing S600 ROS 2 joint bridge."""
import os
import time

from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory

from bindu_hardware.dexbot2 import Dexbot2RtObserver

from .common import seconds, spin
from .dexbot2_real_session import Dexbot2RealSession
from .dexbot2_node import Dexbot2Node
from .dexbot2_sources import Dexbot2FixedBaseMpc, Dexbot2MpcReference


class Dexbot2Real(Dexbot2Node):
    def __init__(self, compliance_factory=None):
        super().__init__('real')
        readonly = ParameterDescriptor(read_only=True)
        self.enabled = self.declare_parameter('command_enabled', False, descriptor=readonly).value
        gains = self.declare_parameter('arm_kp_raw', [0], descriptor=readonly).value
        if self.enabled and (len(gains) != 14 or any(not 1 <= gain <= 300 for gain in gains)):
            raise ValueError('DEXBOT2_REAL_CONFIGURE_14_DRIVE_CSP_GAINS')
        self.gains = [float(gain) for gain in gains]
        self.displacement = self.declare_parameter(
            'right_wrist_displacement_m', [0., 0., 0.], descriptor=readonly).value
        self.ocs2_bridge = self.declare_parameter('ocs2_bridge', '', descriptor=readonly).value
        task = str(self.robot.path.parent / 'mpc_fixed_base_sim.info')
        self.mpc_task = self.declare_parameter('mpc_task', task, descriptor=readonly).value
        self.reference_topic = self.declare_parameter('mpc_reference_topic', '', descriptor=readonly).value
        self.mpc_reference = None
        self.reference_after = 0.
        if self.reference_topic:
            self.create_subscription(MultiDOFJointTrajectory, self.reference_topic, self._on_mpc_reference, 1)
        if self.ocs2_bridge:
            import pinocchio  # Load native dependencies before opening a command endpoint.
        self.observer = Dexbot2RtObserver(self.device)
        self.real_session = Dexbot2RealSession(
            self.robot.profile, self.device, self.gains, self._send, self._drop_publisher)
        self.compliance = compliance_factory(self) if compliance_factory is not None else None
        if self.compliance is not None and not self.reference_topic:
            raise ValueError('DEXBOT2_COMPLIANCE_REQUIRES_ONLINE_MPC')
        self.create_service(Trigger, '~/prepare', self._prepare)
        self.create_service(Trigger, '~/release', lambda request, reply: self._select('release', reply))

    def _on_mpc_reference(self, msg):
        if self.requested != 'mpc':
            return
        stamp = seconds(msg.header.stamp)
        now = self._now()
        if not self.reference_after < stamp <= now:
            return
        self.reference_after = stamp
        try:
            self.mpc_reference = Dexbot2MpcReference.from_trajectory(stamp, msg, self.robot.base_frame)
        except ValueError as exc:
            self.mpc_reference = None
            if self.phase == 'active':
                self._abort(str(exc))
            else:
                self.reason = str(exc)

    def _observe_status(self, msg):
        try:
            self.observer.observe(msg.data, self.get_clock().now().nanoseconds, time.monotonic())
        except (KeyError, ValueError) as exc:
            self.observer.sample = None
            if self.command_pub is not None:
                self._abort(str(exc))

    def _snapshot(self, now, monotonic_now):
        sample = self.observer.latest(monotonic_now)
        return (sample.status if sample else None), sample

    def _prepare(self, request, reply):
        if not self.enabled:
            reply.success, reply.message = False, 'DEXBOT2_COMMAND_DISABLED'
            return reply
        mono = time.monotonic()
        sample = self.observer.latest(mono)
        try:
            if self.count_publishers(self.command_topic):
                raise ValueError('DEXBOT2_EXISTING_COMMAND_PUBLISHER')
            status_sources = self.get_publishers_info_by_topic(self.status_topic)
            receivers = self.get_subscriptions_info_by_topic(self.command_topic)
            if (len(status_sources) != 1 or status_sources[0].node_name != 'soem_shm_bridge' or
                    sum((n.node_name, n.node_namespace) ==
                        (status_sources[0].node_name, status_sources[0].node_namespace) for n in receivers) != 1):
                endpoints = [(n.node_name, n.node_namespace) for n in status_sources + receivers]
                raise ValueError('DEXBOT2_EXPECTED_S600_BRIDGE:' + repr(endpoints))
            self.real_session.prepare(sample, mono)
            self._open_publisher()
            self.reason = 'WAITING_FOR_S600_LOCAL_ARM'
        except (RuntimeError, ValueError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, self.reason
        return reply

    def _request_source(self, mode):
        release = mode == 'release'
        requested = None if release or mode == 'cancel' else mode
        session = self.real_session
        if requested and (session.phase not in ('holding', 'stopping', 'active') or session.requested_release):
            raise ValueError('DEXBOT2_SOURCE_REQUIRES_CSP_HOLD')
        if requested == self.requested and not release and (
                requested or session.phase in ('idle', 'holding', 'fault', 'releasing')):
            return
        self.requested = requested
        self.mpc_reference, self.reference_after = None, self._now()
        self.execution.end()
        self._clear_mpc()
        mono = time.monotonic()
        try:
            session.request_stop(self.observer.latest(mono), mono, release=release)
        except ValueError as exc:
            self._abort(str(exc))
            raise
        self.phase = session.phase

    def _send(self, positions, arm_mode):
        return super()._publish(positions, arm_mode=arm_mode,
                                kp=self.gains if arm_mode == Dexbot2RealSession.CSP else None)

    def _publish_target(self, reference):
        self.real_session.publish_target(reference, self.observer.sample)

    def _abort(self, reason):
        super()._abort(reason)
        self.real_session.phase = self.phase = 'fault'

    def _validate_mpc(self):
        if not os.access(self.ocs2_bridge, os.X_OK) or not os.path.isfile(self.mpc_task):
            raise ValueError('DEXBOT2_CONFIGURE_OCS2_BRIDGE_AND_TASK')

    def _ready(self, now, feedback):
        ready = super()._ready(now, feedback)
        if self.requested == 'mpc' and self.reference_topic:
            return (ready and self.mpc_reference is not None and now < self.mpc_reference.expires and
                    (self.compliance is None or self.compliance.ready(feedback, now)))
        return ready

    def _clear_mpc(self):
        super()._clear_mpc()
        if self.compliance is not None:
            self.compliance.reset()

    def _make_mpc(self, feedback):
        reference = (lambda: self.mpc_reference) if self.reference_topic else None
        return Dexbot2FixedBaseMpc.from_measured(
            self.ocs2_bridge, self.mpc_task, self.robot, feedback.positions, self.displacement,
            reference=reference, compliance=self.compliance)

    def _advance(self, feedback, now, monotonic_now):
        previous = self.real_session.phase
        self.real_session.step(feedback, monotonic_now)
        self.phase = self.real_session.phase
        if previous != self.phase:
            self.reason = {'idle': 'RT_RELEASE_CONFIRMED', 'fault': 'RT_RELEASE_ENDED_IN_FAULT',
                           'holding': 'RT_CSP_HOLD_OBSERVED'}.get(self.phase, self.reason)
        if self.phase == 'holding' and self.requested and self._ready(now, feedback):
            self._begin_source(feedback, now, monotonic_now)
            self.real_session.phase = self.phase
        elif self.phase == 'active':
            self._advance_source(feedback, now, monotonic_now)


def main():
    spin(Dexbot2Real, threaded=False)


if __name__ == '__main__':
    main()
