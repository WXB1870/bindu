"""ROS-independent Dexbot-2 joint bridge conversion and observations."""
from dataclasses import dataclass
import math

from .soem_feedback import SoemFeedbackGate


@dataclass(frozen=True)
class Dexbot2Status:
    state: int
    accepted: int
    upstream_sample: int
    arm_mode: int
    write_enable: int
    error: int
    sim_restart: bool
    hand_reset: bool

    @classmethod
    def parse(cls, fields):
        return cls(*(int(fields[name]) for name in ('state', 'accepted', 'upstream_sample',
                    'arm_mode', 'write_enable', 'error')), fields['sim_restart'] == '1', fields['hand_reset'] == '1')


@dataclass(frozen=True)
class Dexbot2Feedback:
    stamp: float
    positions: dict
    status: Dexbot2Status


class Dexbot2Device:
    """Capture held channels and encode arm or arm-and-waist targets."""

    def __init__(self, mapping_config, arm_names, waist_names=()):
        self.gate = SoemFeedbackGate(mapping_config)
        self.mapping = self.gate.mapping
        self.arm_names = frozenset(arm_names)
        self.waist_names = frozenset(waist_names)
        self.context = None

    def snapshot(self, now):
        fields = self.gate.status
        status = None
        if fields and 0 <= now - self.gate.status_time <= self.gate.max_age:
            status = Dexbot2Status.parse(fields)
        sample = self.gate.latest(now)
        if sample is None or status is None:
            return status, None
        sample_stamp, positions = sample
        # This is the installed S600 model's coupling assumption. The calf has
        # no wire channel and must never be reported as independently measured.
        model_positions = dict(positions, xiaotui_joint=-0.5 * positions['datui_joint'])
        return status, Dexbot2Feedback(sample_stamp, model_positions, status)

    def capture(self, measured=None):
        self.context = self.mapping.capture(self.gate.raw_positions if measured is None else measured)

    def model_positions(self, measured):
        positions = self.mapping.decode(measured)
        return dict(positions, xiaotui_joint=-0.5 * positions['datui_joint'])

    def invalidate(self):
        self.context = None
        self.mapping.invalidate()

    def encode(self, targets, *, right_hand=()):
        if targets.keys() not in (self.arm_names, self.arm_names | self.waist_names):
            raise ValueError('DEXBOT2_WIRE_JOINT_LAYOUT')
        if self.context is None:
            raise ValueError('DEXBOT2_WIRE_NOT_CAPTURED')
        positions = dict(self.context)
        positions.update(targets)
        wire = self.mapping.encode(positions)
        return (*wire[:-15], *right_hand) if right_hand else wire


@dataclass(frozen=True)
class Dexbot2RtFeedback:
    stamp: float
    measured_at: float
    rt_ns: int
    identity: tuple
    upstream_stamp_ns: int
    accepted_stamp_ns: int
    csp_mask: int
    drive_csp_kp: tuple[float, ...] | None
    status: Dexbot2Status
    hand_pose: bool
    right_hand: tuple[int, int, int] | None
    measured: dict | None
    positions: dict | None
    reference: dict | None

    def acknowledges(self, stamp_ns):
        return 0 < stamp_ns <= self.accepted_stamp_ns


class Dexbot2RtObserver:
    """Consume the bridge's timestamped, single-slot RT observation."""

    def __init__(self, device):
        self.device = device
        self.sample = None
        self.received_at = 0.
        self.age_limit = device.gate.max_age
        arm_channels = device.mapping.channels[:14]
        self.arm_layout = {name: (arm_channels.index(channel), scale, offset)
                           for name, (channel, scale, offset) in device.mapping.transforms.items()
                           if name in device.arm_names}
        body_channels = device.mapping.channels[14:18]
        self.waist_layout = {name: (body_channels.index(channel), scale, offset)
                             for name, (channel, scale, offset) in device.mapping.transforms.items()
                             if name in device.waist_names}

    def observe(self, report, wall_ns, mono):
        self.device.gate.observe_status(report, mono)
        fields = self.device.gate.status
        if fields.get('arm_observation') != '1':
            self.sample = None
            return
        status = Dexbot2Status.parse(fields)
        rt_ns, session, writer, bridge_ns, rt_age_ns, upstream_stamp_ns = (
            int(fields[name]) for name in ('rt_ns', 'rt_session', 'writer', 'bridge_ns',
                                           'rt_age_ns', 'upstream_stamp_ns'))
        age = (wall_ns - bridge_ns) * 1e-9
        if min(rt_ns, session, writer, bridge_ns) <= 0 or not -.1 <= age <= self.age_limit:
            raise ValueError('DEXBOT2_RT_OBSERVATION_CLOCK')
        identity = session, writer
        previous = self.sample
        if previous is not None and previous.identity != identity:
            previous = None
        if previous is not None:
            if rt_ns < previous.rt_ns:
                raise ValueError('DEXBOT2_RT_OBSERVATION_ORDER')
            if rt_ns == previous.rt_ns:
                return
        accepted_stamp_ns = 0
        if status.write_enable == 1 and status.accepted:
            if status.accepted == status.upstream_sample:
                accepted_stamp_ns = upstream_stamp_ns
            elif previous is not None and status.accepted >= previous.status.accepted:
                # The bridge can report a newer write alongside this RT cycle.
                # A previously observed sequence supplies a lower bound on the applied stamp.
                accepted_stamp_ns = previous.accepted_stamp_ns
                if 0 < previous.status.upstream_sample <= status.accepted:
                    accepted_stamp_ns = max(accepted_stamp_ns, previous.upstream_stamp_ns)
        measured = positions = reference = drive_csp_kp = None
        csp_mask = 0
        if self.device.gate.status_healthy and status.hand_reset:
            if not 0 <= rt_age_ns * 1e-9 + max(age, 0.) <= self.age_limit:
                raise ValueError('DEXBOT2_RT_OBSERVATION_STALE')
            q = tuple(map(float, fields['q48'].split(',')))
            r = tuple(map(float, fields['csp_reference'].split(',')))
            if len(q) != len(self.device.mapping.channels) or len(r) != 14:
                raise ValueError('DEXBOT2_RT_OBSERVATION_LAYOUT')
            measured = dict(zip(self.device.mapping.channels, q))
            positions = self.device.model_positions(measured)
            reference = {n: (r[i]-offset)/scale for n, (i, scale, offset) in self.arm_layout.items()}
            if not all(math.isfinite(v) for v in reference.values()):
                raise ValueError('DEXBOT2_RT_REFERENCE_INVALID')
            if 'body_reference' in fields:
                body = tuple(map(float, fields['body_reference'].split(',')))
                if len(body) == 4:
                    reference.update({n: (body[i]-offset)/scale for n, (i, scale, offset) in self.waist_layout.items()
                                      if math.isfinite(body[i])})
            csp_mask = int(fields['arm_csp_mask'])
            if 'drive_csp_kp' in fields:
                drive_csp_kp = tuple(map(float, fields['drive_csp_kp'].split(',')))
                if len(drive_csp_kp) != 14 or not all(0 <= kp <= 300 for kp in drive_csp_kp):
                    raise ValueError('DEXBOT2_RT_CSP_GAIN_INVALID')
        right_hand = (tuple(int(fields['hand_r_' + key]) for key in ('action', 'phase', 'result'))
                      if 'hand_r_action' in fields else None)
        self.sample = Dexbot2RtFeedback(bridge_ns * 1e-9, (bridge_ns - rt_age_ns) * 1e-9,
                                       rt_ns, identity, upstream_stamp_ns, accepted_stamp_ns,
                                       csp_mask, drive_csp_kp, status, fields['hand_pose'] == '1',
                                       right_hand, measured, positions, reference)
        self.received_at = mono

    def latest(self, mono):
        if self.sample is not None and 0 <= mono - self.received_at <= self.age_limit:
            return self.sample
        return None
