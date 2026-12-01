"""Orin entry point for the existing S600 ROS 2 joint bridge."""
from contextlib import ExitStack
from errno import EADDRINUSE
import math
import os
import socket
import time

from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory

from bindu_hardware.dexbot2 import Dexbot2RtObserver
from bindu_interfaces.msg import MotionCommand
from bindu_interfaces.srv import GripperControl

from .common import seconds, spin
from .dexbot2_real_session import Dexbot2RealSession
from .dexbot2_node import Dexbot2Node
from .dexbot2_sources import BaseVelocityPlan, Dexbot2Mpc, Dexbot2MpcReference, Dexbot2Retreat
from .dexbot2_tracer import Dexbot2Tracer


class Dexbot2Real(Dexbot2Node):
    def __init__(self, compliance_factory=None, *, tracer_factory=Dexbot2Tracer):
        super().__init__('real', publish_mobile=self._publish_mobile, limit_mpc_position=self._limit_mpc_position)
        self._command_claim = None
        readonly = ParameterDescriptor(read_only=True)
        self.enabled = self.declare_parameter('command_enabled', False, descriptor=readonly).value
        gains = self.declare_parameter('arm_kp_raw', [0], descriptor=readonly).value
        if self.enabled and (len(gains) != 14 or any(not 1 <= gain <= 300 for gain in gains)):
            raise ValueError('DEXBOT2_REAL_CONFIGURE_14_DRIVE_CSP_GAINS')
        self.gains = [float(gain) for gain in gains]
        self.displacement = self.declare_parameter(
            'right_wrist_displacement_m', [0., 0., 0.], descriptor=readonly).value
        self.ocs2_bridge = self.declare_parameter('ocs2_bridge', '', descriptor=readonly).value
        mobile = self.declare_parameter('tracer_enabled', False, descriptor=readonly).value
        self.nominal_base = self.declare_parameter('mpc_nominal_base', False, descriptor=readonly).value
        self.waist_enabled = self.declare_parameter('tracer_waist_enabled', False, descriptor=readonly).value
        if self.waist_enabled and not mobile:
            raise ValueError('DEXBOT2_WAIST_MPC_REQUIRES_TRACER')
        if self.nominal_base and not mobile:
            raise ValueError('DEXBOT2_NOMINAL_BASE_REQUIRES_TRACER')
        hold = tuple(map(math.radians, self.declare_parameter(
            'mpc_terminal_hold_deg', [0., 0.], descriptor=readonly).value))
        if hold != (0., 0.) and (not self.nominal_base or len(hold) != 2 or
                                  not (0. < hold[0] <= math.pi and
                                       0. < hold[1] <= Dexbot2RealSession.MPC_ARM_LEAD)):
            raise ValueError('DEXBOT2_MPC_TERMINAL_HOLD')
        self.terminal_hold = hold if any(hold) else None
        task_file = 'mpc_tracer_waist.info' if self.waist_enabled else (
            'mpc_tracer.info' if mobile else 'mpc_fixed_base_sim.info')
        task = str(self.robot.path.parent / task_file)
        self.mpc_task = self.declare_parameter('mpc_task', task, descriptor=readonly).value
        self.mpc_fixed_task = None
        self.reference_topic = self.declare_parameter('mpc_reference_topic', '', descriptor=readonly).value
        self.mpc_reference = None
        self.reference_after = self.mpc_selected_at = self.hand_request_after = 0.
        if self.reference_topic:
            self.create_subscription(MultiDOFJointTrajectory, self.reference_topic,
                                     lambda msg: self._on_mpc_reference(msg, 'mpc'), 1)
        if self.ocs2_bridge:
            import pinocchio  # Load native dependencies before opening a command endpoint.
        self.observer = Dexbot2RtObserver(self.device)
        hand_release = self.declare_parameter('right_hand_release_rad', [], descriptor=ParameterDescriptor(
            read_only=True, dynamic_typing=True)).value
        self.real_session = Dexbot2RealSession(
            self.robot.profile, self.device, self.gains, self._send, self._drop_publisher,
            right_hand_release=hand_release)
        if (compliance_factory is not None or mobile) and not self.reference_topic:
            raise ValueError('DEXBOT2_REQUIRES_ONLINE_MPC_REFERENCE')
        self.base = tracer_factory(self) if mobile else None
        self.compliance = compliance_factory(self) if compliance_factory is not None else None
        self.base_observation = None
        self.retreat = None
        self.retreat_clear = False
        distance = self.declare_parameter('retreat_distance_m', 0., descriptor=readonly).value
        if distance:
            if self.base is None or not hand_release:
                raise ValueError('DEXBOT2_RETREAT_REQUIRES_TRACER_AND_RIGHT_HAND_RELEASE')
            axis = self.declare_parameter('retreat_axis_in_wrist', [0., 0., 0.], descriptor=readonly).value
            clearance = self.declare_parameter('retreat_clearance_m', 0., descriptor=readonly).value
            duration = self.declare_parameter('retreat_timeout_s', 0., descriptor=readonly).value
            self.retreat = Dexbot2Retreat(self.robot.urdf, self.base, axis, clearance, distance, duration)
            self.create_subscription(MotionCommand, 'base/retreat_velocity', self._on_retreat_reference, 1)
            self.create_subscription(MultiDOFJointTrajectory, 'base/retreat_horizon', self._on_retreat_horizon, 1)
            self.create_service(Trigger, '~/base_retreat', lambda request, reply: self._select('base_retreat', reply))
        if mobile:
            fixed_task = str(self.robot.path.parent / 'mpc_fixed_base_sim.info')
            self.mpc_fixed_task = self.declare_parameter('mpc_fixed_task', fixed_task, descriptor=readonly).value
            self.create_subscription(MultiDOFJointTrajectory, 'mpc/fixed_reference',
                                     lambda msg: self._on_mpc_reference(msg, 'mpc_fixed'), 1)
            self.create_service(Trigger, '~/mpc_fixed', lambda request, reply: self._select('mpc_fixed', reply))
        self.create_service(Trigger, '~/prepare', self._prepare)
        self.create_service(Trigger, '~/release', lambda request, reply: self._select('release', reply))
        if hand_release:
            self.create_service(GripperControl, '~/open_right_hand', self._open_right_hand)

    def _on_mpc_reference(self, msg, source):
        if self.requested != source:
            return
        stamp = seconds(msg.header.stamp)
        now = self._now()
        if not self.reference_after < stamp <= now:
            return
        self.reference_after = stamp
        try:
            mobile = self.base is not None and source == 'mpc'
            frame = self.base.odom_frame if mobile else self.robot.base_frame
            planar = self.base.base_frame if mobile and self.nominal_base else None
            self.mpc_reference = Dexbot2MpcReference.from_trajectory(stamp, msg, frame, planar_frame=planar)
        except ValueError as exc:
            self.mpc_reference = None
            if self.phase == 'active':
                self._abort(str(exc))
            else:
                self.reason = str(exc)

    def _on_retreat_reference(self, msg):
        if self.requested != 'base_retreat' or msg.epoch != self._retreat_epoch():
            return
        stamp, now = seconds(msg.stamp), self._now()
        if not (self.reference_after < stamp <= now < stamp + msg.duration and
                0. < msg.duration < msg.valid_for <= 10.):
            return
        if ((msg.schema_version, msg.runtime_mode, msg.mode, msg.resource_group) != (1, 'real', 'base_velocity', 'base') or
                msg.resource_groups or msg.joint_names or msg.positions or msg.points or msg.rigid_reference):
            return
        velocity = self._retreat_velocity(msg.velocity)
        if velocity is None:
            return
        self.reference_after = stamp
        self.retreat.reference = BaseVelocityPlan(stamp + msg.duration, (stamp,), (velocity,))

    @staticmethod
    def _retreat_velocity(twist):
        v, w = twist.linear.x, twist.angular.z
        if (v <= 0. and all(map(math.isfinite, (v, w))) and
                not any((twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y))):
            return v, w
        return None

    def _on_retreat_horizon(self, msg):
        if self.requested != 'base_retreat' or (msg.header.frame_id, tuple(msg.joint_names)) != (
                self.base.base_frame, (self.base.base_frame,)):
            return
        stamp, now = seconds(msg.header.stamp), self._now()
        if not self.reference_after < stamp <= now or len(msg.points) < 2:
            return
        offsets, velocities = [], []
        for point in msg.points:
            offset = seconds(point.time_from_start)
            velocity = self._retreat_velocity(point.velocities[0]) if len(point.velocities) == 1 else None
            if velocity is None or not 0 <= offset <= 10. or (offsets and offset <= offsets[-1]):
                return
            offsets.append(offset)
            velocities.append(velocity)
        if not stamp + offsets[0] <= now < stamp + offsets[-1]:
            return
        self.reference_after = stamp
        self.retreat.reference = BaseVelocityPlan(stamp + offsets[-1], tuple(stamp + t for t in offsets[:-1]),
                                                   tuple(velocities[:-1]))

    def _retreat_epoch(self):
        return self.execution.epoch + (self.phase != 'active')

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
            if self.base is not None and self.base.phase not in ('idle', 'stopped'):
                raise ValueError('DEXBOT2_TRACER_STOP_UNCONFIRMED')
            if self.count_publishers(self.command_topic):
                raise ValueError('DEXBOT2_EXISTING_COMMAND_PUBLISHER')
            status_sources = self.get_publishers_info_by_topic(self.status_topic)
            receivers = self.get_subscriptions_info_by_topic(self.command_topic)
            if (len(status_sources) != 1 or status_sources[0].node_name != 'soem_shm_bridge' or
                    sum((n.node_name, n.node_namespace) ==
                        (status_sources[0].node_name, status_sources[0].node_namespace) for n in receivers) != 1):
                endpoints = [(n.node_name, n.node_namespace) for n in status_sources + receivers]
                raise ValueError('DEXBOT2_EXPECTED_S600_BRIDGE:' + repr(endpoints))
            # DDS discovery can lag behind concurrent prepare requests on this Orin.
            with ExitStack() as pending:
                claim = pending.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
                claim.bind(f'\0bindu.dexbot2.command.{self.context.get_domain_id()}')
                self.real_session.prepare(sample, mono)
                self._open_publisher()
                pending.pop_all()
            self._command_claim = claim
            self.reason = 'WAITING_FOR_S600_LOCAL_ARM'
        except OSError as exc:
            reply.success = False
            reply.message = 'DEXBOT2_EXISTING_COMMAND_PUBLISHER' if exc.errno == EADDRINUSE else str(exc)
            return reply
        except (RuntimeError, ValueError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, self.reason
        return reply

    def _open_right_hand(self, request, reply):
        now, stamp = self._now(), seconds(request.stamp)
        if ((request.operation, request.side) != ('open', 'right') or request.epoch != self.execution.epoch or
                not 0. < request.valid_for <= .4 or not self.hand_request_after < stamp <= now or
                now - stamp > request.valid_for):
            reply.code = 'DEXBOT2_RIGHT_HAND_STALE_REQUEST'
            return reply
        base = self.base
        try:
            if self.requested is not None or (base is not None and (
                    base.phase not in ('idle', 'stopped') or not base.still(base.latest(now)))):
                raise ValueError('DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD')
            self.real_session.open_right_hand(self.observer.latest(time.monotonic()))
        except ValueError as exc:
            reply.code = str(exc)
        except (OSError, RuntimeError) as exc:
            self._abort(str(exc))
            reply.code = str(exc)
        else:
            self.hand_request_after = stamp
            reply.accepted, reply.code = True, 'DEXBOT2_RIGHT_HAND_SENT'
        return reply

    def _request_source(self, mode):
        session = self.real_session
        release = mode == 'release' or (mode == 'cancel' and session.hand_pending)
        requested = None if release or mode == 'cancel' else mode
        if requested and session.hand_pending:
            raise ValueError('DEXBOT2_RIGHT_HAND_IN_PROGRESS')
        if requested and (session.phase not in ('holding', 'stopping', 'active') or session.requested_release):
            raise ValueError('DEXBOT2_SOURCE_REQUIRES_CSP_HOLD')
        if requested == self.requested and not release and (
                requested or session.phase in ('idle', 'holding', 'fault', 'releasing')):
            return
        if requested == 'base_retreat' and (self.phase, self.requested, self.retreat_clear) != (
                'active', 'mpc_fixed', True):
            raise ValueError('DEXBOT2_RETREAT_REQUIRES_MEASURED_WRIST_CLEARANCE')
        now, mono = self._now(), time.monotonic()
        if self.base is not None:
            self.base.stop(now, mono)
        if self.retreat is not None:
            self.retreat.reference = None
            if requested == 'base_retreat':
                self.retreat.distance, self.retreat.outcome = None, 'waiting'
            elif self.requested == 'base_retreat':
                self.retreat.outcome = 'cancelled'
        self.requested = requested
        self.mpc_reference = None
        self.reference_after = self.mpc_selected_at = self.hand_request_after = now
        self.execution.end()
        self._clear_mpc()
        try:
            session.request_stop(self.observer.latest(mono), mono, release=release)
        except ValueError as exc:
            self._abort(str(exc))
            raise
        self.phase = session.phase

    def _send(self, positions, arm_mode, hand_action):
        return super()._publish(positions, arm_mode=arm_mode,
                                kp=self.gains if arm_mode == Dexbot2RealSession.CSP else None,
                                hand_action=hand_action)

    def _drop_publisher(self):
        super()._drop_publisher()
        if self._command_claim is not None:
            self._command_claim.close()
            self._command_claim = None
        self.real_session.interrupt_hand()

    def _publish_target(self, reference):
        self.real_session.publish_target(reference, self.observer.sample)

    def _limit_mpc_position(self, name, position, arm_lead):
        return self.real_session.limit_mpc_position(name, position, self.observer.sample, arm_lead)

    def _publish_mobile(self, reference, velocity):
        msg = self.base.command(velocity)
        self._publish_target(reference)
        self.base.pub.publish(msg)

    def _abort(self, reason):
        if self.base is not None:
            self.base.stop(self._now(), time.monotonic(), fault=True)
        if self.requested == 'base_retreat':
            self.retreat.outcome = 'fault'
        super()._abort(reason)
        self.real_session.phase = self.phase = 'fault'

    def _task(self, mode):
        return self.mpc_fixed_task if mode == 'mpc_fixed' else self.mpc_task

    def _validate_mpc(self, mode):
        if not os.access(self.ocs2_bridge, os.X_OK) or not os.path.isfile(self._task(mode)):
            raise ValueError('DEXBOT2_CONFIGURE_OCS2_BRIDGE_AND_TASK')

    def _ready(self, now, feedback):
        if self.requested == 'base_retreat':
            ref = self.retreat.reference
            base = self.base.latest(now)
            clear = self.retreat_clear and self.base.still(base)
            if ref is None or now >= ref.expires or not clear:
                if self.base.pub is not None:
                    self._end_retreat('reference_expired' if clear else 'clearance_lost')
                return False
            if self.base.pub is None:
                self.base.open(base)
            if self.base.ready():
                self.retreat.begin(base, time.monotonic())
                return True
            return False
        mobile = self.base is not None and self.requested == 'mpc'
        base = None
        if mobile:
            if self.waist_enabled and not self.device.waist_names <= feedback.reference.keys():
                self.reason = 'DEXBOT2_RT_WAIST_REFERENCE_REQUIRED'
                return False
            base = self.base.latest(now)
            if not self.base.still(base):
                return False
            if self.mpc is None:
                self.mpc = self._make_mpc(feedback, base=base)
        if self.requested == 'mpc_fixed' and not self.base.still(self.base.latest(now)):
            return False
        ready = super()._ready(now, feedback)
        if self.requested == 'teleop' or not self.reference_topic:
            return ready
        if (not ready or self.mpc_reference is None or now >= self.mpc_reference.expires or
                (self.requested == 'mpc' and self.compliance is not None and not self.compliance.ready(feedback, now))):
            return False
        if mobile:
            if self.base.pub is None:
                self.base.open(base)
            return self.base.ready()
        return True

    def _clear_mpc(self):
        super()._clear_mpc()
        if self.compliance is not None:
            self.compliance.reset()

    def _make_mpc(self, feedback, *, base=None):
        reference = (lambda: self.mpc_reference) if self.reference_topic else None
        tracer = self.base if base is not None else None
        return Dexbot2Mpc.from_measured(
            self.ocs2_bridge, self._task(self.requested), self.robot, feedback.positions, self.displacement,
            reference=reference, compliance=self.compliance if self.requested == 'mpc' else None,
            tracer=tracer, base=base,
            waist=self.waist_enabled and tracer is not None, nominal_base=self.nominal_base and tracer is not None,
            terminal_hold=self.terminal_hold if tracer is not None else None)

    def _end_retreat(self, outcome):
        self._request_source('cancel')
        self.retreat.outcome = outcome

    def _advance_retreat(self, feedback, now, mono):
        base = self.base.latest(now)
        if base is None:
            raise ValueError('DEXBOT2_TRACER_FEEDBACK_LOST')
        ref = self.retreat.reference
        velocity = ref.at(now)
        if self.retreat.progress(base):
            self._end_retreat('distance_reached')
        elif mono >= self.retreat.deadline:
            self._end_retreat('timeout')
        elif velocity is None or now >= ref.expires:
            self._end_retreat('reference_expired')
        elif self.execution.expired(mono):
            raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')
        else:
            self.execution.submit_retreat(self.execution.session, velocity, feedback.stamp, ref.expires, now, mono)

    def _advance(self, feedback, now, monotonic_now):
        if self.nominal_base:
            self.base_observation = None
            self.base_observation = self.base.latest(now)
        if self.base is not None:
            self.base.step_stop(now, monotonic_now)
            if self.base.phase == 'unconfirmed' and self.phase != 'fault':
                self._abort('DEXBOT2_TRACER_STOP_UNCONFIRMED')
        previous = self.real_session.phase
        hand_before = self.real_session.hand_outcome
        self.real_session.step(feedback, monotonic_now)
        self.phase = self.real_session.phase
        if self.retreat is not None:
            hand_reached = self.real_session.hand_outcome == 'reached'
            if hand_reached and hand_before != 'reached':
                self.retreat.capture(feedback, self.base.latest(now))
            if hand_reached and (self.requested == 'mpc_fixed' or
                                 (self.requested == 'base_retreat' and self.phase != 'active')):
                self.retreat_clear = self.retreat.observe_clearance(feedback, self.base.latest(now))
            else:
                self.retreat_clear = False
                self.retreat.clear_since = 0
        if previous != self.phase:
            if self.phase == 'holding':
                self.hand_request_after = now
            self.reason = {'idle': 'RT_RELEASE_CONFIRMED', 'fault': 'RT_RELEASE_ENDED_IN_FAULT',
                           'holding': 'RT_CSP_HOLD_OBSERVED'}.get(self.phase, self.reason)
        base_stopping = self.base is not None and self.base.phase == 'stopping'
        if self.phase == 'holding' and self.requested and not base_stopping and self._ready(now, feedback):
            # OCS2 observes measured joints. Integrate its velocity from the current
            # RT hold so that taking over preserves the position setpoint under load.
            positions = feedback.reference if self.requested in ('mpc', 'mpc_fixed') else feedback.positions
            self._begin_source(positions, now, monotonic_now)
            self.real_session.phase = self.phase
        elif self.phase == 'active':
            if self.requested == 'base_retreat':
                self._advance_retreat(feedback, now, monotonic_now)
                return
            if self.requested == 'mpc_fixed':
                base = self.base.latest(now)
                if base is None:
                    raise ValueError('DEXBOT2_FIXED_BASE_FEEDBACK_LOST')
                if not self.base.still(base):
                    raise ValueError('DEXBOT2_FIXED_BASE_MOVED')
            self._advance_source(feedback, now, monotonic_now)

    def _device_report(self):
        report = {'base_phase': self.base.phase} if self.base is not None else {}
        if self.nominal_base:
            base = self.base_observation
            report['base_observation'] = (dict(pose=base.pose, velocity=base.velocity,
                                               stamp=base.stamp, can_stamp=base.can_stamp) if base else None)
        session = self.real_session
        if session.right_hand_release:
            ack = self.observer.sample.right_hand if self.observer.sample is not None else None
            report['right_hand'] = dict(action=session.hand_action, outcome=session.hand_outcome,
                                        rt_ack=ack)
        if self.reference_topic and self.requested in ('mpc', 'mpc_fixed'):
            report.update(mpc_selected_at=self.mpc_selected_at,
                          mpc_applied_reference=self.mpc.applied_reference if self.mpc is not None else None,
                          mpc_terminal_arm_lead_rad=self.mpc.applied_arm_lead if self.mpc is not None else None)
        if self.retreat is not None:
            report['retreat'] = dict(clearance_m=self.retreat.clearance, clear=self.retreat_clear,
                                     distance_m=self.retreat.distance, outcome=self.retreat.outcome,
                                     epoch=self._retreat_epoch() if self.requested == 'base_retreat' else None,
                                     selected_at=self.mpc_selected_at if self.requested == 'base_retreat' else None)
        return report

    def destroy_node(self):
        if self.base is not None:
            self.base.close()
        return super().destroy_node()


def main():
    spin(Dexbot2Real, threaded=False)


if __name__ == '__main__':
    main()
