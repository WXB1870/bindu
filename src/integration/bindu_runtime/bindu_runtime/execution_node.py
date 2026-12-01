from copy import copy
import os
import json
import signal
import time
import resource
import threading
from concurrent.futures import ThreadPoolExecutor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from bindu_contracts.contracts import Motion
from .device_assembly import assemble_devices, inject_simulated_fault
from bindu_execution.executor import Executor, Rejected
from bindu_interfaces.msg import ExecutionState, MotionCommand
from bindu_interfaces.srv import Lease, SubmitMotion, ControlExecution, InjectFault
from .common import RuntimeNode, seconds, stamp, EVENT_QOS


def decode_motion(msg):
    if any(v != 0. for v in (msg.velocity.linear.y, msg.velocity.linear.z,
                            msg.velocity.angular.x, msg.velocity.angular.y)):
        raise Rejected('UNSUPPORTED_VELOCITY_AXIS')
    if any(p.effort for p in msg.points):
        raise Rejected('UNSUPPORTED_TRAJECTORY_EFFORT')
    return Motion(msg.command_id, msg.lease_id, msg.epoch, msg.profile_hash,
               msg.task_id, msg.observation_id, msg.mode, msg.resource_group,
               seconds(msg.stamp), msg.valid_for, tuple(msg.joint_names),
               tuple(msg.positions), tuple(seconds(p.time_from_start) for p in msg.points),
               tuple(tuple(p.positions) for p in msg.points),
               (msg.velocity.linear.x, msg.velocity.angular.z), msg.duration, msg.schema_version,
               tuple(tuple(p.velocities) for p in msg.points) if any(p.velocities for p in msg.points) else (),
               tuple(tuple(p.accelerations) for p in msg.points) if any(p.accelerations for p in msg.points) else (),
               msg.expected_revision, tuple(msg.resource_groups), msg.runtime_mode, msg.rigid_reference)


class ExecutionNode(RuntimeNode):
    trace_timing = False
    pending_submit_timing = None

    def __init__(self, *, allow_hardware=False, device_factory=assemble_devices, executor_factory=Executor):
        super().__init__('execution', allow_hardware=allow_hardware)
        if self.runtime_mode == 'real':
            if self.get_parameter('use_sim_time').value:
                raise ValueError('REAL_EXECUTION_REQUIRES_SYSTEM_TIME')
            self.set_descriptor('use_sim_time', ParameterDescriptor(read_only=True,
                type=self.get_parameter('use_sim_time').type_.value,
                description='Real execution requires the system clock'))
        self.trace_timing = os.environ.get('BINDU_TIMING_TRACE') == '1'
        self.closing = False
        self.robot_io, self.devices = device_factory(self, self.profile)
        self.engine = executor_factory(self.profile, self.robot_io, runtime_mode=self.runtime_mode)
        self.engine.tick(self.now())
        # SingleThreadedExecutor serializes engine access. The submission group
        # may await pure certification while the default group receives feedback.
        self.replay_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='replay-prepare')
        self.submit_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Lease, 'execution/lease', self.lease)
        self.create_service(SubmitMotion, 'execution/submit', self.submit_service,
                            callback_group=self.submit_group)
        self.create_service(ControlExecution, 'execution/control', self.control)
        self.create_service(InjectFault, 'execution/sim_fault', self.fault)
        self.create_subscription(MotionCommand, 'execution/targets', self.stream, 8)
        self.state_pub = self.create_publisher(ExecutionState, 'execution/state', 10)
        self.accepted_pub = self.create_publisher(MotionCommand, 'execution/accepted', EVENT_QOS)
        self.timer = self.create_timer(self.profile.control_period, self.tick)
        self.last_event = None

    def lease(self, request, reply):
        try:
            if self.closing:
                raise Rejected('SHUTDOWN')
            if request.operation in ('ready', 'acquire_replay') and not getattr(self.robot_io, 'supports_prepared_replay', False):
                raise Rejected('PREPARED_TRAJECTORY_UNSUPPORTED')
            if request.operation == 'ready':
                if self.engine.stop_fault or self.robot_io.stop_failures:
                    raise Rejected('STOP_UNCONFIRMED')
                if self.engine.lease_id or self.engine.stopping:
                    raise Rejected('BUSY')
                self.robot_io.check_ready(request.resources)
            elif request.operation == 'acquire_replay':
                self.engine.acquire_replay(request.owner, request.resources, self.now())
            elif request.operation == 'acquire':
                self.engine.acquire(request.owner, request.resources, 2., self.now())
            elif request.operation == 'renew':
                self.engine.renew(request.lease_id, request.epoch, self.now())
            elif request.operation == 'release':
                self.engine.check_lease(request.lease_id, request.epoch, self.now())
                self.engine.halt(self.now(), revoke=True)
            else:
                raise Rejected('INVALID_OPERATION')
            reply.ok = True
            reply.code = json.dumps(self.robot_io.replay_timing) if request.operation == 'ready' else 'OK'
            if request.operation == 'release' and not self.engine.stopping and self.robot_io.stop_failures:
                reply.ok, reply.code = False, 'STOP_REQUEST_FAILED'
        except (Rejected, RuntimeError) as exc:
            reply.ok, reply.code = False, str(exc)
        if not reply.ok and (reply.code == 'BUSY' or self.engine.lease_id):
            reply.lease_id, reply.epoch = '', 0
        else:
            reply.lease_id, reply.epoch = self.engine.lease_id, self.engine.epoch
        reply.profile_hash = self.profile.digest
        return reply

    def decode_motion(self, msg):
        if self.closing:
            raise Rejected('SHUTDOWN')
        return decode_motion(msg)

    def accept(self, msg, *, prepared=None):
        motion = self.decode_motion(msg)
        now = self.now()
        receipt = self.engine.submission(motion, now)
        if receipt is not None:
            return receipt
        if prepared is None:
            receipt = self.engine.submit(motion, now)
        else:
            receipt = self.engine.prepare_replay(motion, self.now(), prepared=prepared)
        if msg.runtime_mode != self.runtime_mode:
            msg = copy(msg)
            msg.runtime_mode = self.runtime_mode
        self.accepted_pub.publish(msg)
        return receipt

    async def submit_service(self, request, reply):
        if (request.command.mode not in ('prepared_trajectory', 'prepared_entry',
                'prepared_trajectory_impedance', 'prepared_entry_impedance') or
                not getattr(self.robot_io, 'supports_prepared_replay', False)):
            return self.submit(request, reply)
        from bindu_execution.delegated_position import PreparedReplay
        began = time.monotonic()
        decode_ms = validation_ms = validation_cpu_ms = await_ms = commit_ms = None
        m = request.command
        request_age_ms = (self.now()-seconds(m.stamp))*1000
        try:
            motion = self.decode_motion(m)
            receipt = self.engine.submission(motion)
            if receipt is not None:
                reply.revision, switched = receipt
                reply.switch_stamp = stamp(switched)
                reply.accepted, reply.code = True, 'OK'
                return reply
            decode_ms = (time.monotonic()-began)*1000
            self.get_logger().info('REPLAY_PREPARE_BEGIN:'+json.dumps(dict(
                command_id=motion.command_id, points=len(motion.points),
                request_age_ms=request_age_ms, decode_ms=decode_ms,
                feedback_age_ms=(self.now()-self.engine.feedback.stamp)*1000)))
            executor = self.executor
            ready = Future(executor=executor)
            def certify():
                started = time.monotonic()
                cpu_started = time.thread_time()
                prepared = PreparedReplay.create(motion, self.profile)
                return (prepared, (time.monotonic()-started)*1000,
                        (time.thread_time()-cpu_started)*1000)
            def completed(work):
                try:
                    ready.set_result(work.result())
                except Exception as exc:
                    ready.set_exception(exc)
                executor.wake()
            waiting = time.monotonic()
            self.replay_worker.submit(certify).add_done_callback(completed)
            prepared, validation_ms, validation_cpu_ms = await ready
            committing = time.monotonic()
            await_ms = (committing-waiting)*1000
            # accept/decode checks shutdown again; prepare_replay rechecks the
            # current revision, lease, source deadline and fresh held reference.
            reply.revision, switched = self.accept(m, prepared=prepared)
            commit_ms = (time.monotonic()-committing)*1000
            reply.switch_stamp = stamp(switched)
            reply.accepted, reply.code = True, 'OK'
        except (Rejected, ValueError, RuntimeError) as exc:
            reply.accepted, reply.code = False, str(exc)
            self.event('REJECTED', reply.code, m.task_id, m.command_id, m.observation_id)
        detail = json.dumps(dict(command_id=m.command_id, accepted=reply.accepted,
            code=reply.code, request_age_ms=request_age_ms, decode_ms=decode_ms,
            validation_ms=validation_ms, validation_cpu_ms=validation_cpu_ms,
            await_ms=await_ms, commit_ms=commit_ms,
            total_ms=(time.monotonic()-began)*1000,
            feedback_age_ms=(self.now()-self.engine.feedback.stamp)*1000))
        self.get_logger().info('REPLAY_PREPARE_DONE:'+detail)
        self.event('REPLAY_PREPARE_DONE', detail, m.task_id, m.command_id, m.observation_id)
        if not reply.accepted:
            reply.revision = self.engine.revision
        return reply

    def submit(self, request, reply):
        m = request.command
        traced = m.mode=='joint_target' and m.observation_id.endswith('0')
        if traced:
            entered, cpu = time.monotonic(), time.thread_time()
        try:
            reply.revision, switched = self.accept(request.command)
            reply.switch_stamp = stamp(switched)
            reply.accepted, reply.code = True, 'OK'
        except (Rejected, ValueError) as exc:
            reply.accepted, reply.code = False, str(exc)
            m = request.command
            self.event('REJECTED', reply.code, m.task_id, m.command_id, m.observation_id)
        if not reply.accepted:
            reply.revision = self.engine.revision
        if traced:
            self.pending_submit_timing = (m.task_id, m.command_id, dict(
                entered_monotonic=entered, returning_monotonic=time.monotonic(),
                handler_cpu_s=time.thread_time()-cpu, accepted=reply.accepted))
        return reply

    def stream(self, msg):
        try:
            if msg.mode not in ('joint_target', 'whole_body_target'):
                raise Rejected('STREAM_REQUIRES_JOINT_TARGET')
            self.accept(msg)
        except (Rejected, ValueError) as exc:
            self.event('REJECTED', str(exc), msg.task_id, msg.command_id, msg.observation_id)

    def control(self, request, reply):
        try:
            if request.operation in ('replay_stop', 'replay_result'):
                if not getattr(self.robot_io, 'supports_prepared_replay', False):
                    raise Rejected('PREPARED_TRAJECTORY_UNSUPPORTED')
                result = self.engine.replay_status(request.lease_id, request.epoch, self.now(),
                                                   stop=request.operation == 'replay_stop')
                reply.ok, reply.code = True, json.dumps(result, allow_nan=False)
                return reply
            if self.closing:
                raise Rejected('SHUTDOWN')
            self.engine.check_lease(request.lease_id, request.epoch, self.now())
            if request.operation not in ('stop', 'hold'):
                raise Rejected('INVALID_OPERATION')
            self.engine.halt(self.now())
            # A newly accepted smooth stop has not called the device stop yet.
            # Previous failed stop attempts must not reject this new request;
            # eventual success/failure is still reported by execution state.
            reply.ok = bool(self.engine.stopping) or not bool(self.robot_io.stop_failures)
            reply.code = 'STOP_REQUESTED' if reply.ok else 'STOP_REQUEST_FAILED'
        except Rejected as exc:
            reply.ok, reply.code = False, str(exc)
        return reply

    def fault(self, request, reply):
        reply.ok = inject_simulated_fault(self.devices, request.fault)
        reply.code = 'OK' if reply.ok else 'UNKNOWN_FAULT'
        return reply

    def tick(self):
        if self.trace_timing:
            usage = resource.getrusage(resource.RUSAGE_THREAD)
            self.previous_runtime_tick_timing = getattr(self, 'runtime_tick_timing', None)
            self.runtime_tick_timing = dict(started_monotonic=time.monotonic(),
                started_cpu=time.thread_time(), tid=threading.get_native_id(),
                nvcsw=usage.ru_nvcsw, nivcsw=usage.ru_nivcsw, points=[])
        now = self.now()
        self.engine.tick(now)
        self.record_tick_phase('engine')
        while self.engine.events:
            self.last_event = e = self.engine.events.popleft()
            self.event(e.state, e.code, e.task_id, e.command_id, e.observation_id)
        self.record_tick_phase('events')
        fb = self.engine.feedback
        active = self.engine.active
        # Before the first ownership grant, a recovered startup read failure
        # has no motion result to latch. Keep its event, but report ready only
        # after newer, fresh, stationary feedback. Never clear execution faults
        # or stop failures after ownership has been granted.
        e = self.last_event
        if (e and e.state=='FAILED' and e.code=='DEVICE_FEEDBACK_ERROR' and
                not e.command_id and self.engine.epoch==0 and not self.engine.lease_id and
                not active and not self.engine.stopping and not self.engine.stop_fault and
                not self.robot_io.stop_failures and fb.stamp>e.stamp and
                0<=now-fb.stamp<=.2 and
                bool(fb.positions) and all(self.engine.joint_at_rest(n) for n in fb.positions) and
                all(abs(v)<=self.profile.feedback_tolerances.get('base_'+axis+'_velocity',0.)
                    for axis,v in zip(('linear','angular'),fb.base_velocity))):
            self.last_event = None
            complete = set(fb.positions) == set(self.profile.limits)
            self.event('DEVICE_FEEDBACK_RECOVERED','STARTUP_READY' if complete else 'PARTIAL_FEEDBACK')
        msg = ExecutionState(stamp=stamp(now), feedback_stamp=stamp(fb.stamp),
                             instance_id=self.instance_id, profile_hash=self.profile.digest,
                             simulated=fb.simulated, runtime_mode=self.runtime_mode, device_backend=self.device_backend,
                             base_x=fb.base_x, base_y=fb.base_y, base_yaw=fb.base_yaw)
        msg.joints.header.stamp = stamp(fb.stamp)
        msg.feedback_sources = list(self.robot_io.feedback.source_stamps)
        msg.source_stamps = [stamp(t) for t in self.robot_io.feedback.source_stamps.values()]
        msg.stop_failures = list(self.robot_io.stop_failures)
        msg.joints.name = list(fb.positions)
        msg.joints.position = list(fb.positions.values())
        msg.missing_feedback_groups = [g for g, names in self.profile.groups.items()
            if any(n not in fb.positions or n not in fb.joint_velocities for n in names)]
        read_reference = getattr(self.robot_io, 'sampled_reference', None)
        sampled_reference = read_reference() if read_reference is not None else None
        msg.reference.header.stamp = stamp(sampled_reference[0] if sampled_reference is not None else now)
        reference = sampled_reference[1] if sampled_reference is not None else self.robot_io.reference_positions
        msg.reference.name = list(reference)
        msg.reference.position = list(reference.values())
        # An empty JointState velocity vector explicitly means unavailable.
        # Untagged finite differences must not masquerade as measured rest.
        msg.joints.velocity = ([fb.joint_velocities[j] for j in msg.joints.name]
                               if all(j in fb.joint_velocities for j in msg.joints.name) else [])
        msg.base_velocity.linear.x, msg.base_velocity.angular.z = fb.base_velocity
        msg.revision = self.engine.revision
        msg.lease_active = bool(self.engine.lease_id)
        msg.lease_epoch = self.engine.epoch
        msg.lease_resources = list(self.engine.groups) if self.engine.lease_id else []
        if sampled_reference is not None:
            msg.reference.velocity = [sampled_reference[2][j] for j in msg.reference.name]
            msg.reference_accelerations = [sampled_reference[3][j] for j in msg.reference.name]
            msg.reference_jerks = []  # Supplemental servo message does not export jerk.
        elif self.engine.reference:
            values = dict(zip(self.engine.reference_names, zip(self.engine.reference.v,
                          self.engine.reference.a, self.engine.reference.j)))
            msg.reference.velocity = [values.get(j, (0., 0., 0.))[0] for j in msg.reference.name]
            msg.reference_accelerations = [values.get(j, (0., 0., 0.))[1] for j in msg.reference.name]
            msg.reference_jerks = [values.get(j, (0., 0., 0.))[2] for j in msg.reference.name]
        else:
            msg.reference.velocity = [0.]*len(msg.reference.name)
            msg.reference_accelerations = [0.]*len(msg.reference.name)
            msg.reference_jerks = [0.]*len(msg.reference.name)
        if self.engine.stopping:
            e, code = self.engine.stopping
            msg.command_id, msg.task_id = (e.command_id, e.task_id) if e else ('', '')
            msg.state, msg.code = 'STOPPING', code
        elif active:
            msg.command_id, msg.task_id, msg.state, msg.code = active.command_id, active.task_id, 'RUNNING', 'OK'
        elif self.last_event:
            e = self.last_event
            msg.command_id, msg.task_id, msg.state, msg.code = e.command_id, e.task_id, e.state, e.code
        else:
            msg.state, msg.code = 'IDLE', 'OK'
        replay = getattr(self.engine, 'replay', None)
        if replay is not None and self.engine.replay_wait is not None and not replay.lease_id:
            msg.state, msg.code = 'WAIT_REST', 'WAIT_REST'
            msg.task_id, msg.command_id = replay.motion.task_id, replay.motion.command_id
            if self.engine.steady()-self.engine.replay_wait[0] >= self.robot_io.replay_timing['completion_timeout_s']:
                msg.state, msg.code = 'FAILED', 'REPLAY_NOT_SETTLED'
        if msg.missing_feedback_groups and msg.state == 'IDLE':
            msg.code = 'FEEDBACK_INCOMPLETE:'+','.join(msg.missing_feedback_groups)
        self.record_tick_phase('state_ready')
        self.state_pub.publish(msg)
        self.record_tick_phase('state_published')

        # Emit on the next tick, after the service has returned its reply.
        if self.pending_submit_timing is not None:
            task, command, timing = self.pending_submit_timing
            self.pending_submit_timing = None
            self.event('EXECUTION_SUBMIT_TIMING',json.dumps(timing),task,command)

    def record_tick_phase(self, phase):
        if not self.trace_timing:
            return
        timing = self.runtime_tick_timing
        usage = resource.getrusage(resource.RUSAGE_THREAD)
        timing['points'].append((phase, (time.monotonic()-timing['started_monotonic'])*1000,
            (time.thread_time()-timing['started_cpu'])*1000,
            usage.ru_nvcsw-timing['nvcsw'], usage.ru_nivcsw-timing['nivcsw']))

    def destroy_node(self):
        if not self.closing:
            self.begin_shutdown()
        self.replay_worker.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()

    def begin_shutdown(self):
        self.closing = True
        self.engine.halt(self.now(), 'SHUTDOWN', revoke=True, emergency=True)

    def abort_shutdown(self):
        self.engine.fail_stop(self.now(), 'STOP_FEEDBACK_TIMEOUT')

    def shutdown_pending(self):
        return bool(self.engine.stopping)

    def shutdown_failed(self):
        return bool(self.robot_io.stop_failures or self.engine.stop_fault)


def main():
    # Configure this process before ROS initialization; preserve site overrides.
    os.environ.setdefault('RMW_FASTRTPS_PUBLICATION_MODE','ASYNCHRONOUS')
    run_execution(ExecutionNode)


def run_execution(factory, *, executor_factory=SingleThreadedExecutor):
    """Keep DDS alive for a bounded stop handshake on SIGINT and SIGTERM."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    requested = False
    node, deadline, exit_code = None, None, 0
    def request_shutdown(signum, frame):
        nonlocal requested
        requested = True
        if node is not None:
            node.closing = True  # Fence callbacks as soon as the signal arrives.
    previous = {s: signal.signal(s, request_shutdown) for s in (signal.SIGINT, signal.SIGTERM)}
    executor = executor_factory()
    try:
        node = factory()
        executor.add_node(node)
        while rclpy.ok():
            if requested and deadline is None:
                node.begin_shutdown()
                deadline = time.monotonic()+node.profile.stop_timeout+.5
            if requested:
                if not node.shutdown_pending():
                    break
                if time.monotonic() >= deadline:
                    node.abort_shutdown()
                    break
            executor.spin_once(timeout_sec=.02)
            if requested:
                if deadline is None:
                    node.begin_shutdown()
                    deadline = time.monotonic()+node.profile.stop_timeout+.5
                # ROS timers may stop when /clock is paused; the stop budget
                # and feedback handshake must still progress during teardown.
                node.tick()
        if node.shutdown_failed():
            node.get_logger().error('Shutdown: device stop unconfirmed')
            exit_code = 1
        elif requested:
            node.get_logger().info('Shutdown: stop confirmed or no commanded axes')
    finally:
        executor.shutdown(timeout_sec=1.)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for signum, handler in previous.items():
            signal.signal(signum, handler)
    raise SystemExit(exit_code)
