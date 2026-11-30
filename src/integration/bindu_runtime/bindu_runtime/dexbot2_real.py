"""Orin entry point for the existing S600 ROS 2 joint bridge."""
import time

from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger

from bindu_hardware.dexbot2 import Dexbot2RtObserver

from .common import spin
from .dexbot2_real_session import Dexbot2RealSession
from .dexbot2_sim import Dexbot2Node
from .dexbot2_sources import Dexbot2FixedBaseMpc


class Dexbot2Real(Dexbot2Node):
    def __init__(self):
        super().__init__('real')
        readonly = ParameterDescriptor(read_only=True)
        self.enabled = self.declare_parameter('command_enabled', False, descriptor=readonly).value
        gains = self.declare_parameter('arm_kp_raw', [0], descriptor=readonly).value
        if self.enabled and (len(gains) != 14 or any(not 1 <= gain <= 300 for gain in gains)):
            raise ValueError('DEXBOT2_REAL_CONFIGURE_14_DRIVE_CSP_GAINS')
        self.gains = [float(gain) for gain in gains]
        self.displacement = self.declare_parameter(
            'right_wrist_displacement_m', [0., 0., 0.], descriptor=readonly).value
        if self.get_parameter('mpc_command').value != ['']:
            import pinocchio  # Load native dependencies before opening a command endpoint.
        self.observer = Dexbot2RtObserver(self.device)
        self.latest_feedback = None
        self.real_session = Dexbot2RealSession(
            self.robot.profile, self.device, self._send, self._drop_publisher)
        self.create_service(Trigger, '~/prepare', self._prepare)
        self.create_service(Trigger, '~/release', self._release)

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

    def _request_source(self, requested):
        if requested is not None and (self.real_session.phase not in ('holding', 'stopping', 'active') or
                                      self.real_session.requested_release):
            raise ValueError('DEXBOT2_SOURCE_REQUIRES_CSP_HOLD')
        if requested == self.requested:
            return
        self.requested = requested
        self.execution.end()
        self._clear_mpc()
        mono = time.monotonic()
        try:
            self.real_session.request_stop(self.observer.latest(mono), mono)
        except ValueError as exc:
            self._abort(str(exc))
            raise
        self.phase = self.real_session.phase
        self.reason = 'WAITING_FOR_HOLD' if self.phase == 'stopping' else ''

    def _release(self, request, reply):
        self.requested = None
        self.execution.end()
        self._clear_mpc()
        mono = time.monotonic()
        try:
            self.real_session.request_stop(self.observer.latest(mono), mono, release=True)
        except ValueError as exc:
            self._abort(str(exc))
            reply.success, reply.message = False, str(exc)
            return reply
        self.phase = self.real_session.phase
        reply.success, reply.message = True, 'RELEASE_REQUESTED'
        return reply

    def _send(self, positions, arm_mode):
        return super()._publish(positions, arm_mode=arm_mode,
                                kp=self.gains if arm_mode == Dexbot2RealSession.CSP else None)

    def _publish(self, positions):
        sample = self.observer.latest(time.monotonic())
        if sample is None or sample.positions is None or sample.identity != self.real_session.identity:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        reference = self.device.mapping.decode(dict(zip(self.device.mapping.channels, positions)))
        self.real_session.allow_target(reference, sample)
        stamp = self._send(positions, Dexbot2RealSession.CSP)
        self.real_session.recorded_target(reference)
        return stamp

    def _abort(self, reason):
        super()._abort(reason)
        self.real_session.fault()
        self.phase = self.real_session.phase

    def _make_mpc(self):
        return Dexbot2FixedBaseMpc.from_measured(
            self.get_parameter('mpc_command').value, self.robot,
            self.latest_feedback.positions, self.displacement)

    def _advance(self, feedback, now, monotonic_now):
        self.latest_feedback = feedback
        previous = self.real_session.phase
        self.real_session.step(feedback, monotonic_now)
        self.phase = self.real_session.phase
        if previous != self.phase:
            if self.phase == 'idle':
                self.reason = 'RT_RELEASE_CONFIRMED'
            elif self.phase == 'fault':
                self.reason = 'RT_RELEASE_ENDED_IN_FAULT'
            elif self.phase == 'holding':
                self.reason = 'RT_CSP_HOLD_OBSERVED'
        if self.phase == 'holding' and self.requested and self._ready(now):
            self.execution.begin(self.requested, feedback, now, monotonic_now)
            if self.requested == 'teleop':
                self.teleop.reset()
            self.real_session.activate()
            self.phase, self.reason = 'active', ''
            return
        if self.phase == 'active':
            if self.execution.expired(monotonic_now):
                raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')
            source = self.teleop if self.execution.session.mode == 'teleop' else self.mpc
            source.tick(self.execution, feedback, now, monotonic_now)


def main():
    spin(Dexbot2Real, threaded=False)


if __name__ == '__main__':
    main()
