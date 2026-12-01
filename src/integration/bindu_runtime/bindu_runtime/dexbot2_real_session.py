"""Local RT authorization and CSP holds for the Orin execution outlet."""
from collections import deque
import math


class Dexbot2RealSession:
    ZERO, CSP = 0, 2
    DISARMED, WAITING, ACTIVE, FAULT, STOPPED = range(1, 6)
    ALL_CSP = (1 << 14) - 1
    REST_NS = 200_000_000
    MAX_ARM_LEAD, MAX_BODY_DRIFT = map(math.radians, (3., 1.))
    MPC_ARM_LEAD = MAX_ARM_LEAD - math.radians(1.)
    HAND_LOW = (0., 0., math.radians(-15.))
    HAND_HIGH = tuple(map(math.radians, (60., 75., 15.)))
    HAND_DONE = 4

    def __init__(self, profile, device, drive_gains, send, drop, *, right_hand_release=()):
        self.profile, self.device, self.send, self.drop = profile, device, send, drop
        self.names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.tolerances = profile.feedback_tolerances
        self.drive_gains = tuple(drive_gains)
        self.history = deque()
        self.phase, self.identity = 'idle', None
        self.requested_release = False
        self.deadline = self.mark = self.stop_rt_ns = 0
        self.hold = self.last_target = None
        if right_hand_release and (len(right_hand_release) != 15 or any(
                not self.HAND_LOW[i % 3] <= angle <= self.HAND_HIGH[i % 3]
                for i, angle in enumerate(right_hand_release))):
            raise ValueError('DEXBOT2_RIGHT_HAND_RELEASE_POSE')
        self.right_hand_release = tuple(right_hand_release)
        self.hand_action = self.hand_mark = 0
        self.hand_outcome = None

    @property
    def hand_pending(self):
        return self.hand_outcome == 'sent'

    def open_right_hand(self, sample):
        if not self.right_hand_release or self.phase != 'holding' or self.hand_pending:
            raise ValueError('DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD')
        sample = self._bound_sample(sample)
        self._check_csp(sample)
        if (not sample.hand_pose or sample.right_hand is None or
                sample.right_hand[0] != self.hand_action or sample.right_hand[1] not in (0, self.HAND_DONE)):
            raise ValueError('DEXBOT2_RIGHT_HAND_NOT_IN_STANDBY')
        self.hand_action += 1
        self.hand_outcome = 'sent'
        self.hand_mark = self._write(self.hold, self.CSP)

    def _observe_hand(self, sample):
        if not self.hand_pending or not sample.acknowledges(self.hand_mark):
            return
        if sample.right_hand is None or sample.right_hand[0] != self.hand_action:
            raise ValueError('DEXBOT2_RIGHT_HAND_ACTION_NOT_ACKNOWLEDGED')
        _, phase, result = sample.right_hand
        if phase == self.HAND_DONE:
            self.hand_outcome = {1: 'reached', 2: 'stopped_short', 3: 'timeout'}.get(result, 'failed')

    def interrupt_hand(self):
        if self.hand_pending:
            self.hand_outcome = 'interrupted'

    def _enter(self, phase, mono, *, mark=0, timeout=None):
        self.phase, self.mark = phase, mark
        self.deadline = mono + (self.profile.stop_timeout if timeout is None else timeout)
        self.history.clear()

    def prepare(self, sample, mono):
        if (self.phase != 'idle' or sample is None or sample.positions is None or not sample.hand_pose or
                sample.status.state != self.DISARMED or sample.status.write_enable):
            raise ValueError('DEXBOT2_PREPARE_REQUIRES_CLEAN_DISARMED_RT')
        if sample.drive_csp_kp is None:
            raise ValueError('DEXBOT2_RT_CSP_FEEDBACK_REQUIRED')
        self.identity, self.requested_release, self.last_target = sample.identity, False, None
        self.hand_action = self.hand_mark = 0
        self.hand_outcome = None
        self._enter('waiting_local_arm', mono, timeout=60.)  # SDK local-arm wait.

    def request_stop(self, sample, mono, *, release=False):
        self.requested_release |= release
        if self.phase in ('idle', 'fault', 'releasing', 'stopping') or (self.phase == 'holding' and not release):
            return
        if self.phase == 'active':
            self._check_csp(self._bound_sample(sample))
            self.hold = {name: sample.reference[name] for name in self.last_target}
            self._enter('stopping', mono)
        else:
            self._release(sample, mono)

    def _release(self, sample, mono):
        self.stop_rt_ns = sample.rt_ns if sample is not None else 0
        self.drop()
        self._enter('releasing', mono)

    def _bound_sample(self, sample):
        if sample is None or sample.positions is None or sample.identity != self.identity:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        return sample

    def _capture(self, sample):
        q = dict(sample.measured)
        # Capture finite-pose hand targets with the SDK's first-frame projection.
        for i, name in enumerate(self.device.mapping.hold_channels):
            original = q[name]
            axis = i % 3
            q[name] = min(self.HAND_HIGH[axis], max(self.HAND_LOW[axis], original))
            if abs(q[name] - original) > math.radians(5.) + 1e-10:
                raise ValueError('DEXBOT2_HAND_CAPTURE_LIMIT:' + name)
        self.device.capture(q)

    def _write(self, target, mode):
        # Startup and stop references bypass the source executor's limit check.
        for name, pos in target.items():
            low, high = self.profile.limits[name]
            if not low <= pos <= high:
                raise ValueError('DEXBOT2_RT_ARM_LIMIT:' + name)
        return self._send_target(target, mode)

    def _send_target(self, target, mode):
        hand = self.right_hand_release if self.hand_action else ()
        stamp = self.send(self.device.encode(target, right_hand=hand), mode, (0, self.hand_action))
        if mode == self.CSP:
            self.last_target = target
        return stamp

    def _rest(self, sample, target=None):
        if self.history and sample.rt_ns == self.history[-1][0]:
            return False
        tolerance = self.tolerances['joint_position']
        if target is not None and any(max(abs(sample.positions[n]-t), abs(sample.reference[n]-t)) > tolerance
                                      for n, t in target.items()):
            self.history.clear()
            return False
        names = self.names if target is None else target
        self.history.append((sample.rt_ns, tuple(sample.positions[n] for n in names)))
        while len(self.history) > 1 and sample.rt_ns - self.history[1][0] >= self.REST_NS:
            self.history.popleft()
        elapsed = sample.rt_ns - self.history[0][0]
        if len(self.history) < 3 or elapsed < self.REST_NS:
            return False
        travel = self.tolerances['joint_velocity'] * elapsed * 1e-9
        return all(max(q)-min(q) <= tolerance and abs(q[-1]-q[0]) <= travel
                   for q in zip(*(value for _, value in self.history)))

    def _check_csp(self, sample):
        status = sample.status
        if (status.state != self.ACTIVE or status.arm_mode != self.CSP or
                sample.csp_mask != self.ALL_CSP or sample.drive_csp_kp != self.drive_gains or
                not status.write_enable):
            raise ValueError('DEXBOT2_RT_CSP_LOST')
        if self.last_target:
            if not self.last_target.keys() <= sample.reference.keys():
                raise ValueError('DEXBOT2_RT_WAIST_REFERENCE_LOST')
            self._check_lead(self.last_target, sample, 'DEXBOT2_RT_TRACKING_ERROR')
        for name in self.device.context.keys() - self.last_target.keys():
            if abs(sample.positions[name] - self.device.context[name]) > self.MAX_BODY_DRIFT:
                raise ValueError('DEXBOT2_RT_BODY_DRIFT:' + name)

    def _check_lead(self, target, sample, code):
        for name, position in target.items():
            limit = self.MAX_ARM_LEAD if name in self.device.arm_names else self.MAX_BODY_DRIFT
            if abs(position - sample.positions[name]) > limit:
                raise ValueError(code)

    def limit_mpc_position(self, name, position, sample, arm_lead=None):
        if name in self.device.arm_names:
            lead = self.MPC_ARM_LEAD if arm_lead is None else min(arm_lead, self.MPC_ARM_LEAD)
            current = sample.reference[name]
            measured = sample.positions[name]
            low = max(current - lead, math.nextafter(measured - self.MAX_ARM_LEAD, measured))
            high = min(current + lead, math.nextafter(measured + self.MAX_ARM_LEAD, measured))
            if low <= high:
                return min(high, max(low, position))
            # Preserve the RT bound so the send guard rejects a disjoint range.
            return min(current + lead, max(current - lead, position))
        return position

    def publish_target(self, target, sample):
        if not target.keys() <= sample.reference.keys():
            raise ValueError('DEXBOT2_RT_WAIST_REFERENCE_LOST')
        self._check_lead(target, sample, 'DEXBOT2_RT_TARGET_LEAD')
        self._send_target(target, self.CSP)

    def step(self, sample, mono):
        phase = self.phase
        if phase in ('idle', 'fault'):
            return
        if phase not in ('holding', 'active') and mono > self.deadline:
            raise ValueError('DEXBOT2_RT_' + phase.upper() + '_TIMEOUT')
        if phase == 'releasing':
            if sample is not None and sample.identity == self.identity and sample.rt_ns > self.stop_rt_ns:
                state = sample.status.state
                if state == self.DISARMED and not sample.status.write_enable:
                    self.phase, self.identity = 'idle', None
                elif state in (self.FAULT, self.STOPPED):
                    self.phase = 'fault'
            return

        sample = self._bound_sample(sample)
        status = sample.status
        if phase == 'waiting_local_arm':
            if status.state == self.DISARMED:
                return
            if status.state != self.WAITING:
                raise ValueError('DEXBOT2_RT_EXPECTED_LOCAL_ARM')
            self._capture(sample)
            zero = {n: sample.positions[n] for n in self.names}
            self._enter('capturing', mono, mark=self._write(zero, self.ZERO))
            return
        if phase == 'capturing':
            if status.state not in (self.WAITING, self.ACTIVE) or status.arm_mode != self.ZERO:
                raise ValueError('DEXBOT2_RT_CAPTURE_LOST')
            zero = {n: sample.positions[n] for n in self.names}
            if status.state == self.ACTIVE and sample.acknowledges(self.mark) and self._rest(sample):
                self._capture(sample)
                self.hold = zero
                self._enter('enabling_csp', mono, mark=self._write(zero, self.CSP))
            else:
                self._write(zero, self.ZERO)
            return
        if phase == 'enabling_csp':
            if status.state != self.ACTIVE:
                raise ValueError('DEXBOT2_RT_CSP_ENABLE_LOST')
            if (status.arm_mode == self.CSP and sample.csp_mask == self.ALL_CSP and
                    sample.drive_csp_kp and all(sample.drive_csp_kp) and sample.acknowledges(self.mark)):
                if sample.drive_csp_kp != self.drive_gains:
                    raise ValueError('DEXBOT2_RT_CSP_GAIN_MISMATCH')
                if self._rest(sample, self.hold):
                    self.phase = 'holding'
            else:
                self.history.clear()
            self._write(self.hold, self.CSP)
            return

        self._check_csp(sample)
        self._observe_hand(sample)
        if phase == 'active':
            return
        if phase == 'stopping' and sample.acknowledges(self.mark) and self._rest(sample, self.hold):
            if self.requested_release:
                self._release(sample, mono)
                return
            for name in self.device.waist_names & self.hold.keys():
                self.device.context[name] = self.hold.pop(name)
            self.phase = 'holding'
        stamp = self._write(self.hold, self.CSP)
        if phase == 'stopping' and not self.mark:
            self.mark = stamp
