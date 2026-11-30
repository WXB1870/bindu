"""Dexbot-2 sources reuse Bindu VR/IK and the existing OCS2 stdio bridge."""
import math
import os
import subprocess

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


class Dexbot2FixedBaseMpc:
    """One outstanding solve using measured q and a file of geometric references.

    OCS2 fixed-arm stdout is 'ready <dof names>' then 'input 0 0 <pose> <dq>'.
    The process is replaced between sessions, so MPC time and warm starts reset.
    """

    def __init__(self, command, arm_names, model_joints):
        if len(command) != 8 or command[5] != 'fixed-arm':
            raise ValueError('DEXBOT2_MPC_REQUIRES_FIXED_ARM_BRIDGE')
        self.arm_names = frozenset(arm_names)
        self.model_joints = frozenset(model_joints)
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        os.set_blocking(self.process.stdin.fileno(), False)
        os.set_blocking(self.process.stdout.fileno(), False)
        self.buffer = b''
        self.names = ()
        self.pending_stamp = None
        self.last_requested = 0.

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
                not self.arm_names <= set(names) <= self.model_joints):
            raise RuntimeError('DEXBOT2_MPC_JOINT_ORDER')
        self.names = tuple(names)
        return True

    def tick(self, execution, feedback, now, monotonic_now):
        if self.pending_stamp is not None:
            reply = self._read()
            if reply is None:
                return
            if reply[0:1] != ['input'] or len(reply) != 10 + len(self.names):
                raise RuntimeError('DEXBOT2_MPC_SOLVE:' + ' '.join(reply))
            base = tuple(map(float, reply[1:3]))
            if base != (0., 0.):
                raise ValueError('DEXBOT2_MPC_BASE_MOVEMENT')
            speeds = dict(zip(self.names, map(float, reply[10:])))
            if any(not math.isfinite(value) for value in speeds.values()):
                raise ValueError('DEXBOT2_MPC_NONFINITE')
            if any(abs(speeds[name]) > 1e-8 for name in set(speeds) - self.arm_names):
                raise ValueError('DEXBOT2_MPC_BODY_MOVEMENT')
            observed = self.pending_stamp
            self.pending_stamp = None
            execution.submit_mpc(execution.session, {name: speeds[name] for name in execution.arm_names},
                                 observed, observed + execution.profile.max_tick_gap, now, monotonic_now)

        if feedback.stamp > max(execution.started_at, self.last_requested):
            tolerance = execution.profile.feedback_tolerances['joint_position']
            if any(abs(feedback.positions[name]) > tolerance
                   for name in self.model_joints.difference(self.names)):
                raise ValueError('DEXBOT2_MPC_FIXED_JOINTS_MISMATCH')
            values = [feedback.stamp - execution.started_at,
                      *(feedback.positions[name] for name in self.names)]
            line = (' '.join(map(str, values)) + '\n').encode()
            if os.write(self.process.stdin.fileno(), line) != len(line):
                raise OSError('DEXBOT2_MPC_PARTIAL_REQUEST')
            self.pending_stamp = self.last_requested = feedback.stamp

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()
