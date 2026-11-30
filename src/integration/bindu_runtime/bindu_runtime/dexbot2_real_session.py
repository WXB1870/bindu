"""Local-arm/CSP handshake and intentional holds on an existing Dexbot-2 RT session."""
from collections import deque
import math


class Dexbot2RealSession:
    ZERO, CSP = 0, 2
    DISARMED, WAITING, ACTIVE, FAULT, STOPPED = range(1, 6)
    ALL_CSP = (1 << 14) - 1
    # Match the existing S600 position-window and tracking criteria.
    REST_NS = 200_000_000
    MAX_ARM_LEAD = math.radians(3.)
    MAX_BODY_DRIFT = math.radians(1.)

    def __init__(self, profile, device, send, drop):
        self.profile = profile
        self.device = device
        self.send = send
        self.drop = drop
        self.names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.history = deque()
        self.phase = 'idle'
        self.identity = None
        self.requested_release = False
        self.deadline = 0.
        self.mark = 0
        self.stop_rt_ns = 0
        self.hold = {}
        self.last_target = None

    def prepare(self, sample, mono):
        if (self.phase != 'idle' or sample is None or sample.positions is None or
                not sample.hand_pose or sample.status.state != self.DISARMED or sample.status.write_enable):
            raise ValueError('DEXBOT2_PREPARE_REQUIRES_CLEAN_DISARMED_RT')
        self.phase = 'waiting_local_arm'
        self.identity = sample.identity
        self.requested_release = False
        self.deadline = mono + 60.  # The existing SDK local-arm wait.
        self.mark = 0
        self.last_target = None
        self.history.clear()

    def fault(self):
        self.drop()
        self.phase = 'fault'

    def _arm_positions(self, sample):
        return {n: sample.positions[n] for n in self.names}

    def _capture(self, sample):
        q = dict(sample.measured)
        # Match the SDK first-frame projection for the finite-pose hand mode.
        # Preserve actual observed q in telemetry. Only the held wire value is clipped.
        low = (0., 0., math.radians(-15.))
        high = tuple(map(math.radians, (60., 75., 15.)))
        for i, name in enumerate(self.device.mapping.hold_channels):
            axis = i % 3
            pos = min(high[axis], max(low[axis], q[name]))
            if abs(pos - q[name]) > math.radians(5.) + 1e-10:
                raise ValueError('DEXBOT2_HAND_CAPTURE_LIMIT:' + name)
            q[name] = pos
        self.device.capture(q)

    def _write(self, positions, arm_mode):
        for name, pos in positions.items():
            low, high = self.profile.limits[name]
            if not math.isfinite(pos) or not low <= pos <= high:
                raise ValueError('DEXBOT2_RT_ARM_LIMIT:' + name)
        stamp = self.send(self.device.encode(positions), arm_mode)
        if arm_mode == self.CSP:
            self.last_target = dict(positions)
        return stamp

    def _rest(self, sample, target=None):
        if self.history and sample.rt_ns == self.history[-1][0]:
            return False
        visible = self._arm_positions(sample)
        position_tol = self.profile.feedback_tolerances['joint_position']
        if target is not None and any(abs(visible[n]-target[n]) > position_tol or
                                      abs(sample.reference[n]-target[n]) > position_tol for n in self.names):
            self.history.clear()
            return False
        self.history.append((sample.rt_ns, visible))
        while len(self.history) > 1 and sample.rt_ns - self.history[1][0] >= self.REST_NS:
            self.history.popleft()
        elapsed_ns = sample.rt_ns - self.history[0][0]
        if len(self.history) < 3 or elapsed_ns < self.REST_NS:
            return False
        vtol = self.profile.feedback_tolerances['joint_velocity']
        elapsed = elapsed_ns * 1e-9
        for name in self.names:
            positions = [row[1][name] for row in self.history]
            if max(positions) - min(positions) > position_tol or abs(positions[-1] - positions[0]) > vtol * elapsed:
                return False
        return True

    def _check_csp(self, sample):
        if (sample.status.state != self.ACTIVE or sample.status.arm_mode != self.CSP or
                sample.csp_mask != self.ALL_CSP or not sample.status.write_enable):
            raise ValueError('DEXBOT2_RT_CSP_LOST')
        if self.last_target and any(abs(self.last_target[n] - sample.positions[n]) > self.MAX_ARM_LEAD
                                    for n in self.names):
            raise ValueError('DEXBOT2_RT_TRACKING_ERROR')
        for name in self.device.context.keys() - set(self.names):
            if abs(sample.positions[name] - self.device.context[name]) > self.MAX_BODY_DRIFT:
                raise ValueError('DEXBOT2_RT_BODY_DRIFT:' + name)

    def allow_target(self, target, sample):
        self._check_csp(sample)
        if any(abs(target[n] - sample.positions[n]) > self.MAX_ARM_LEAD for n in self.names):
            raise ValueError('DEXBOT2_RT_TARGET_LEAD')

    def recorded_target(self, target):
        self.last_target = {n: target[n] for n in self.names}

    def activate(self):
        if self.phase != 'holding':
            raise ValueError('DEXBOT2_SOURCE_REQUIRES_HOLD')
        self.phase = 'active'

    def request_stop(self, sample, mono, *, release=False):
        self.requested_release |= release
        if self.phase in ('idle', 'fault', 'releasing', 'stopping'):
            return
        if self.phase == 'holding' and not release:
            return
        if self.phase == 'active':
            if sample is None or sample.positions is None or sample.identity != self.identity:
                self.fault()
                return
            self._check_csp(sample)
            self.hold = dict(sample.reference)
            self.history.clear()
            self.mark = 0
            self.phase = 'stopping'
            self.deadline = mono + self.profile.stop_timeout
            return
        self._release(sample, mono)

    def _release(self, sample, mono):
        self.stop_rt_ns = sample.rt_ns if sample is not None else 0
        self.drop()
        self.phase = 'releasing'
        self.deadline = mono + self.profile.stop_timeout

    def step(self, sample, mono):
        if self.phase in ('idle', 'fault'):
            return
        if self.phase == 'releasing':
            if sample is not None and sample.identity == self.identity and sample.rt_ns > self.stop_rt_ns:
                if sample.status.state == self.DISARMED and not sample.status.write_enable:
                    self.phase, self.identity = 'idle', None
                    return
                if sample.status.state in (self.FAULT, self.STOPPED):
                    self.fault()
                    return
            if mono > self.deadline:
                raise ValueError('DEXBOT2_RT_RELEASE_UNCONFIRMED')
            return
        if sample is None or sample.positions is None or sample.identity != self.identity:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        if self.phase not in ('holding', 'active') and mono > self.deadline:
            raise ValueError('DEXBOT2_RT_' + self.phase.upper() + '_TIMEOUT')

        status = sample.status
        if self.phase == 'waiting_local_arm':
            if status.state == self.DISARMED:
                return
            if status.state != self.WAITING:
                raise ValueError('DEXBOT2_RT_EXPECTED_LOCAL_ARM')
            self._capture(sample)
            self.mark = self._write(self._arm_positions(sample), self.ZERO)
            self.phase = 'capturing'
            self.deadline = mono + self.profile.stop_timeout
            return

        if self.phase == 'capturing':
            if status.state not in (self.WAITING, self.ACTIVE) or status.arm_mode != self.ZERO:
                raise ValueError('DEXBOT2_RT_CAPTURE_LOST')
            if status.state == self.ACTIVE and sample.acknowledges(self.mark) and self._rest(sample):
                self._capture(sample)
                self.hold = self._arm_positions(sample)
                self.mark = self._write(self.hold, self.CSP)
                self.phase = 'enabling_csp'
                self.history.clear()
                self.deadline = mono + self.profile.stop_timeout
            else:
                self._write(self._arm_positions(sample), self.ZERO)
            return

        if self.phase == 'enabling_csp':
            if status.state != self.ACTIVE:
                raise ValueError('DEXBOT2_RT_CSP_ENABLE_LOST')
            if (status.arm_mode == self.CSP and sample.acknowledges(self.mark) and
                    sample.csp_mask == self.ALL_CSP and self._rest(sample, self.hold)):
                self.phase = 'holding'
            self._write(self.hold, self.CSP)
            return

        self._check_csp(sample)
        if self.phase == 'active':
            return
        if self.phase == 'stopping' and sample.acknowledges(self.mark) and self._rest(sample, self.hold):
            if self.requested_release:
                self._release(sample, mono)
                return
            self.phase = 'holding'
        stamp = self._write(self.hold, self.CSP)
        if self.phase == 'stopping' and not self.mark:
            self.mark = stamp
