"""Dexbot-2 sources reuse Bindu VR/IK and the existing OCS2 stdio bridge."""
from bisect import bisect_right
from dataclasses import dataclass
import math
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from bindu_kinematics.worker import KinematicsWorker
from bindu_teleoperation.session import TeleopSession


class Dexbot2Teleop:
    def __init__(self, configs):
        self.configs = configs
        self.workers = {side: KinematicsWorker(cfg['kinematics']) for side, cfg in configs.items()}
        self.frames = {}
        self.reset()

    def reset(self):
        self.sessions = {side: TeleopSession(cfg, cfg['kinematics']['joint_names'])
                         for side, cfg in self.configs.items()}
        self.hold = {}
        self.pending = {}

    def ready(self, now):
        for worker in self.workers.values():
            worker.poll()
        return all(worker.ready and side in self.frames and
                   0 <= now - self.frames[side].stamp <= self.configs[side]['input_max_age']
                   for side, worker in self.workers.items())

    def tick(self, execution, feedback, now, monotonic_now):
        target, stamps, deadlines = {}, [], []
        for side, session in self.sessions.items():
            frame = self.frames[side]
            result = self.workers[side].poll()
            if frame.stamp <= execution.started_at:
                continue
            session.ingest(frame, now)
            session.check(now)
            positions = feedback.positions
            if session.mode == 'idle':
                self.pending.pop(side, None)
                if side not in self.hold:
                    self.hold[side] = {name: positions[name] for name in session.names}
                target.update(self.hold[side])
                stamps.append(frame.stamp)
                deadlines.append(frame.stamp + session.cfg['input_max_age'])
                continue

            self.hold.pop(side, None)
            if result is not None and session.accept_result(result, now):
                request = result.request
                context = sorted(session.cfg['kinematics']['locked_joints'])
                if any(abs(positions[name] - value) > .01 for name, value in zip(context, request.context)
                       if name not in execution.arm_names):
                    raise ValueError('DEXBOT2_IK_CONTEXT_CHANGED')
                self.pending[side] = (dict(zip(request.names, map(float, result.positions))), request)
            worker = self.workers[side]
            if side not in self.pending and not worker.busy:
                request = session.request(positions, feedback.stamp, now)
                if request is not None:
                    worker.submit(request)
            if side in self.pending:
                arm, request = self.pending[side]
                if request.generation != session.generation:
                    del self.pending[side]
                    continue
                target.update(arm)
                stamps.append(request.stamp)
                deadlines.append(min(request.expires, frame.stamp + session.cfg['input_max_age']))

        if len(stamps) == len(self.sessions) and execution.submit_teleop(
                execution.session, target, max(stamps), min(deadlines), now, monotonic_now):
            self.pending.clear()

    def close(self):
        for worker in self.workers.values():
            worker.close()


RIGHT_WRIST_FRAME = 'right_hand'


@dataclass(frozen=True)
class BaseVelocityPlan:
    expires: float
    times: tuple
    velocities: tuple

    def at(self, now):
        index = bisect_right(self.times, now)
        return self.velocities[index - 1] if index else None


def measured_wrist(model, data, positions):
    import numpy as np
    import pinocchio as pin

    q = np.zeros(model.nq)
    for name, value in positions.items():
        q[model.joints[model.getJointId(name)].idx_q] = value
    pin.framesForwardKinematics(model, data, q)
    return data.oMf[model.getFrameId(RIGHT_WRIST_FRAME)]


class Dexbot2Retreat:
    """Measured palm clearance and bounded Tracer-only withdrawal."""

    def __init__(self, urdf, tracer, axis, clearance, distance, duration):
        import numpy as np
        import pinocchio as pin

        if (len(axis) != 3 or not all(map(math.isfinite, (*axis, clearance, distance, duration))) or
                not min(clearance, distance, duration, math.hypot(*axis)) > 0.):
            raise ValueError('DEXBOT2_CONFIGURE_RETREAT_CLEARANCE_AXIS_DISTANCE_AND_DURATION')
        self.np, self.pin = np, pin
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.tracer = tracer
        self.axis = np.asarray(axis) / math.hypot(*axis)
        self.clearance_required, self.distance_required, self.duration = clearance, distance, duration
        self.anchor = None
        self.clearance = None
        self.clear_since = 0
        self.reference = None
        self.origin = self.distance = self.outcome = None

    def wrist_in_odom(self, positions, base):
        x, y, yaw = base.pose
        mount = self.pin.rpy.rpyToMatrix(self.np.array([0., 0., yaw + self.tracer.cad_yaw]))
        return self.pin.SE3(mount, self.np.array([x, y, 0.])) * measured_wrist(self.model, self.data, positions)

    def capture(self, sample, base):
        self.anchor = self.wrist_in_odom(sample.positions, base) if self.tracer.still(base) else None
        self.clearance, self.clear_since = None, 0

    def observe_clearance(self, sample, base):
        if self.anchor is None or not self.tracer.still(base):
            self.clearance, self.clear_since = None, 0
            return False
        point = self.wrist_in_odom(sample.positions, base).translation
        self.clearance = float((point - self.anchor.translation) @ (self.anchor.rotation @ self.axis))
        if self.clearance < self.clearance_required:
            self.clear_since = 0
        else:
            self.clear_since = self.clear_since or sample.rt_ns
        return bool(self.clear_since and sample.rt_ns - self.clear_since >= 100_000_000)

    def begin(self, base, monotonic_now):
        self.origin, self.deadline = base.pose, monotonic_now + self.duration
        self.distance, self.outcome = 0., 'active'

    def progress(self, base):
        x, y, yaw = self.origin
        self.distance = ((x - base.pose[0]) * math.cos(yaw) + (y - base.pose[1]) * math.sin(yaw))
        return self.distance >= self.distance_required


@dataclass(frozen=True)
class Dexbot2MpcReference:
    stamp: float
    points: tuple
    planar: tuple = ()

    @property
    def expires(self):
        return self.stamp + self.points[-1][0]

    def terminal_arm_lead(self, anchor, turn_min, arm_lead):
        if (not self.planar or self.planar[0][3:] != (0., 0.) or
                any(row != self.planar[0] for row in self.planar[1:])):
            return None
        xyz, quat = self.points[0][1:4], self.points[0][4:]
        same_rotation = (quat, tuple(-v for v in quat))
        if any(row[1:4] != xyz or row[4:] not in same_rotation for row in self.points[1:]):
            return None
        x, y, z, w = quat
        ax, ay, az, aw = anchor
        # Z twist of the target relative to the wrist at MPC takeover.
        rel_z = aw*z - az*w - ay*x + ax*y
        rel_w = aw*w + ax*x + ay*y + az*z
        turn = math.remainder(2. * math.atan2(rel_z, rel_w), math.tau)
        return arm_lead if abs(turn) >= turn_min else None

    @classmethod
    def from_trajectory(cls, stamp, msg, reference_frame, *, planar_frame=None):
        names = (RIGHT_WRIST_FRAME,) if planar_frame is None else (RIGHT_WRIST_FRAME, planar_frame)
        if msg.header.frame_id != reference_frame or tuple(msg.joint_names) != names:
            raise ValueError('DEXBOT2_MPC_REFERENCE_FRAME')
        if len(msg.points) < 2:
            raise ValueError('DEXBOT2_MPC_REFERENCE_POINTS')
        points, planar = [], []
        for point in msg.points:
            offset = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            if len(point.transforms) != len(names) or offset < 0 or (points and offset <= points[-1][0]):
                raise ValueError('DEXBOT2_MPC_REFERENCE_POINTS')
            transform = point.transforms[0]
            xyz = transform.translation.x, transform.translation.y, transform.translation.z
            quat = transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w
            length = math.hypot(*quat)
            if not length or not all(map(math.isfinite, (*xyz, length))):
                raise ValueError('DEXBOT2_MPC_REFERENCE_POSE')
            points.append((offset, *xyz, *(v / length for v in quat)))
            if planar_frame is not None:
                if len(point.velocities) != 2:
                    raise ValueError('DEXBOT2_MPC_PLANAR_REFERENCE')
                transform, speed = point.transforms[1], point.velocities[1]
                p, q = transform.translation, transform.rotation
                norm = math.hypot(q.z, q.w)
                v, w = speed.linear.x, speed.angular.z
                if (not norm or not all(map(math.isfinite, (p.x, p.y, norm, v, w))) or
                        any((p.z, q.x, q.y, speed.linear.y, speed.linear.z, speed.angular.x, speed.angular.y))):
                    raise ValueError('DEXBOT2_MPC_PLANAR_REFERENCE')
                yaw = math.remainder(2. * math.atan2(q.z, q.w), math.tau)
                if planar:
                    previous = planar[-1][2]
                    yaw = previous + math.remainder(yaw - previous, math.tau)
                planar.append((p.x, p.y, yaw, v, w))
        return cls(stamp, tuple(points), tuple(planar))

    def solver_rows(self, origin, anchor=None, *, base_yaw=None):
        shift = self.stamp - origin
        rows = [(shift + point[0], *point[1:]) for point in self.points]
        if self.planar:
            yaw = self.planar[0][2]
            offset = base_yaw + math.remainder(yaw - base_yaw, math.tau) - yaw
            rows = [(*row, x, y, yaw + offset, v, w)
                    for row, (x, y, yaw, v, w) in zip(rows, self.planar)]
        if anchor is not None:
            rows = [(0., *anchor), *(row for row in rows if row[0] > 0)]
        continuous = []
        for row in rows:
            if continuous and sum(a*b for a, b in zip(continuous[-1][4:8], row[4:8])) < 0:
                row = (*row[:4], *(-v for v in row[4:8]), *row[8:])
            continuous.append(row)
        return tuple(continuous)


def gated_motion_rows(rows, posture, gates, weight):
    rates = (0.,) * len(posture)
    return tuple((*row[:-2], *posture, gate, weight, *row[-2:], *rates)
                 for row, gate in zip(rows, gates))


class Dexbot2Mpc:
    """One outstanding OCS2 solve using measured q and a Cartesian horizon."""

    def __init__(self, command, command_joints, model_joints, *, context=None, reference=None, anchor=None,
                 compliance=None, tracer=None, coupled_calf=False, nominal_base=False, gated_motion=None,
                 terminal_hold=None):
        self.tracer = tracer
        mode = 'fixed-arm' if tracer is None else 'diffdrive'
        if len(command) != 8 or command[5] != mode:
            raise ValueError('DEXBOT2_MPC_BRIDGE_MODE')
        self.reference = reference
        self.compliance = compliance
        self.gated_motion = gated_motion
        self.anchor = anchor
        self.terminal_hold = terminal_hold
        self.first_reference = None
        self.applied_reference = None
        self.applied_arm_lead = None
        self.command_joints = tuple(command_joints)
        self.solve_joints = frozenset(command_joints) | ({'xiaotui_joint'} if coupled_calf else set())
        self.model_joints = frozenset(model_joints)
        self.context = dict.fromkeys(self.model_joints - self.solve_joints, 0.) if context is None else context
        self.workdir = None
        args = list(command)
        if coupled_calf:
            args.extend(('--velocity-coupling', 'datui_joint', 'xiaotui_joint', '-.5'))
        if reference is not None:
            args.append('--reference-updates')
        if nominal_base:
            args.append('--gated' if gated_motion is not None else '--base-reference')
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        os.set_blocking(self.process.stdin.fileno(), False)
        os.set_blocking(self.process.stdout.fileno(), False)
        self.buffer = b''
        self.unsent = b''
        self.names = ()
        self.pending = None
        self.last_requested = 0.

    @classmethod
    def from_measured(cls, bridge, task, robot, measured, displacement, *, reference=None, compliance=None,
                      tracer=None, base=None, waist=False, nominal_base=False, terminal_hold=None):
        import numpy as np
        import pinocchio as pin

        if len(displacement) != 3 or not all(math.isfinite(value) for value in displacement):
            raise ValueError('DEXBOT2_MPC_WRIST_DISPLACEMENT')
        gated_motion = getattr(compliance, 'motion_reference', None)
        if gated_motion is not None and not (nominal_base and waist and reference is not None):
            raise ValueError('DEXBOT2_MPC_GATED_MOTION_REQUIRES_NOMINAL_BASE_AND_WAIST')
        joints = tuple(robot.active_joints)
        passive = ()
        if waist:
            joints += tuple(robot.profile.groups['waist'])
            passive = ('xiaotui_joint',)
        context = {name: measured[name] for name in robot.context_joints if name not in joints + passive}
        tree = ET.parse(robot.urdf)
        for joint in tree.getroot().findall('joint'):
            name = joint.get('name')
            if name not in context:
                continue
            origin = joint.find('origin')
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            rotations = np.fromstring(origin.get('rpy'), sep=' ')
            rotation = pin.rpy.rpyToMatrix(rotations) @ pin.exp3(axis * context[name] / np.linalg.norm(axis))
            origin.set('rpy', ' '.join(map(str, pin.rpy.matrixToRpy(rotation))))

        # Fold the measured rotations of joints removed by the task into their origins.
        model = pin.buildModelFromUrdf(str(robot.urdf))
        state = model.createData()
        pose = measured_wrist(model, state, measured)
        mode, track, speed = 'fixed-arm', 1., 1.
        if tracer is not None:
            mode, track, speed = 'diffdrive', tracer.track, tracer.wheel_cap
            root = tree.getroot()
            ET.SubElement(root, 'link', name='s600_drive_base')
            mount = ET.SubElement(root, 'joint', name='s600_cad_mount', type='fixed')
            ET.SubElement(mount, 'parent', link='s600_drive_base')
            ET.SubElement(mount, 'child', link=robot.base_frame)
            ET.SubElement(mount, 'origin', xyz='0 0 0', rpy=f'0 0 {tracer.cad_yaw}')
            x, y, yaw = base.pose
            origin = pin.SE3(pin.rpy.rpyToMatrix(np.array([0., 0., yaw + tracer.cad_yaw])),
                             np.array([x, y, 0.]))
            pose = origin * pose
        quaternion = pin.Quaternion(pose.rotation).coeffs()
        planar_anchor = (*base.pose, 0., 0.) if nominal_base else ()
        final = pose.translation + np.asarray(displacement)
        rows = [(t, *xyz, *quaternion, *planar_anchor) for t, xyz in ((0., pose.translation), (.5, final), (3., final))]
        if gated_motion is not None:
            posture = tuple(measured[name] for name in model.names if name in joints + passive)
            rows = gated_motion_rows(rows, posture, (0.,) * len(rows), 0.)

        directory = TemporaryDirectory(prefix='dexbot2-ocs2-')
        path = Path(directory.name)
        try:
            tree.write(path/'captured.urdf', encoding='unicode')
            (path/'reference.txt').write_text(''.join(
                ' '.join(map(str, row)) + '\n' for row in rows))
            args = [bridge, task, str(path/'captured.urdf'), str(path/'codegen'),
                    str(path/'reference.txt'), mode, str(track), str(speed)]
            source = cls(args, joints, joints + passive, context=context, reference=reference,
                         anchor=(*pose.translation, *quaternion, *planar_anchor), compliance=compliance,
                         tracer=tracer, coupled_calf=waist, nominal_base=nominal_base, gated_motion=gated_motion,
                         terminal_hold=terminal_hold)
        except BaseException:
            directory.cleanup()
            raise
        source.workdir = directory
        return source

    def _read(self):
        if b'\n' not in self.buffer:
            try:
                chunk = os.read(self.process.stdout.fileno(), 4096)
            except BlockingIOError:
                return None
            if not chunk:
                raise RuntimeError('DEXBOT2_MPC_BRIDGE_EXITED')
            self.buffer += chunk
        line, separator, rest = self.buffer.partition(b'\n')
        if not separator:
            return None
        self.buffer = rest
        return line.decode().split()

    def ready(self):
        if self.names:
            return True
        reply = self._read()
        if reply is None:
            return False
        names = reply[1:]
        if (reply[0:1] != ['ready'] or len(set(names)) != len(names) or
                not self.solve_joints <= set(names) <= self.model_joints):
            raise RuntimeError('DEXBOT2_MPC_JOINT_ORDER')
        self.names = tuple(names)
        return True

    def _write_request(self, now):
        if now >= self.pending[1]:
            raise TimeoutError('DEXBOT2_MPC_REQUEST_EXPIRED')
        try:
            count = os.write(self.process.stdin.fileno(), self.unsent)
        except BlockingIOError:
            return
        self.unsent = self.unsent[count:]

    def tick(self, execution, feedback, now, monotonic_now):
        reference = self.reference() if self.reference is not None else None
        if self.reference is not None and (reference is None or now >= reference.expires):
            raise ValueError('DEXBOT2_MPC_REFERENCE_EXPIRED')
        base = self.tracer.latest(now) if self.tracer is not None else None
        if self.tracer is not None and base is None:
            raise ValueError('DEXBOT2_TRACER_FEEDBACK_LOST')
        load = self.compliance.measure(feedback, now) if self.compliance is not None else None
        if self.unsent:
            self._write_request(now)
            return
        if self.pending is not None:
            reply = self._read()
            if reply is None:
                return
            joint_start = 10 if base is None else 12
            if reply[0:1] != ['input'] or len(reply) != joint_start + len(self.names):
                raise RuntimeError('DEXBOT2_MPC_SOLVE:' + ' '.join(reply))
            if base is None and tuple(map(float, reply[1:3])) != (0., 0.):
                raise ValueError('DEXBOT2_MPC_BASE_MOVEMENT')
            velocity = None if base is None else tuple(map(float, reply[10:12]))
            speeds = dict(zip(self.names, map(float, reply[joint_start:])))
            if any(not math.isfinite(value) for value in speeds.values()):
                raise ValueError('DEXBOT2_MPC_NONFINITE')
            if any(abs(speeds[name]) > 1e-8 for name in set(speeds) - self.solve_joints):
                raise ValueError('DEXBOT2_MPC_BODY_MOVEMENT')
            observed, deadline, ref_stamp, arm_lead = self.pending
            self.pending = None
            accepted = execution.submit_mpc(execution.session, {name: speeds[name] for name in self.command_joints},
                                            observed, deadline, now, monotonic_now, base_velocity=velocity,
                                            arm_lead=arm_lead)
            if accepted and ref_stamp is not None and (self.applied_reference is None or
                                                        self.applied_reference[0] != ref_stamp):
                self.applied_reference = ref_stamp, now
                self.applied_arm_lead = arm_lead

        if feedback.stamp > max(execution.started_at, self.last_requested):
            tolerance = execution.profile.feedback_tolerances['joint_position']
            if any(abs(feedback.positions[name] - q) > tolerance
                   for name, q in self.context.items() if name not in self.names):
                raise ValueError('DEXBOT2_MPC_FIXED_JOINTS_MISMATCH')
            values = [feedback.stamp - execution.started_at]
            deadline = feedback.stamp + execution.profile.max_tick_gap
            if base is not None:
                values.extend(base.pose)
                deadline = min(deadline, base.stamp + execution.profile.max_tick_gap,
                               base.can_stamp + execution.profile.max_tick_gap)
            values.extend(feedback.positions[name] for name in self.names)
            if reference is not None:
                if self.first_reference is None:
                    self.first_reference = reference
                anchor = self.anchor if reference is self.first_reference else None
                rows = reference.solver_rows(execution.started_at, anchor,
                                             base_yaw=base.pose[2] if base else None)
                if self.compliance is not None:
                    first = int(anchor is not None)
                    offsets = self.compliance.offsets_at(reference, feedback, load, [row[1:4] for row in rows[first:]])
                    rows = rows[:first] + tuple((t, x+dx, y+dy, z+dz, *target)
                                               for (t, x, y, z, *target), (dx, dy, dz) in zip(rows[first:], offsets))
                if self.gated_motion is not None:
                    posture, gates, weight = self.gated_motion(rows, self.names, self.anchor[3:7], values[0])
                    rows = gated_motion_rows(rows, posture, gates, weight)
                values.extend((len(rows), *(value for row in rows for value in row)))
                deadline = min(deadline, reference.expires)
            self.unsent = (' '.join(map(str, values)) + '\n').encode()
            arm_lead = (reference.terminal_arm_lead(self.anchor[3:7], *self.terminal_hold)
                        if reference is not None and self.terminal_hold is not None else None)
            self.pending = feedback.stamp, deadline, reference.stamp if reference is not None else None, arm_lead
            self.last_requested = feedback.stamp
            self._write_request(now)

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()
        if self.workdir is not None:
            self.workdir.cleanup()
