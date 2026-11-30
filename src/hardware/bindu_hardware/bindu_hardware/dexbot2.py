"""ROS-independent Dexbot-2 joint bridge conversion and observations."""
from dataclasses import dataclass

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
    """Capture all device channels once per session; only arm targets are writable."""

    def __init__(self, mapping_config, arm_names):
        self.gate = SoemFeedbackGate(mapping_config)
        self.mapping = self.gate.mapping
        self.arm_names = frozenset(arm_names)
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

    def capture(self):
        self.context = self.mapping.capture(self.gate.raw_positions)

    def invalidate(self):
        self.context = None
        self.mapping.invalidate()

    def encode(self, arm_positions):
        if arm_positions.keys() != self.arm_names:
            raise ValueError('DEXBOT2_WIRE_ARM_LAYOUT')
        if self.context is None:
            raise ValueError('DEXBOT2_WIRE_NOT_CAPTURED')
        positions = dict(self.context)
        positions.update(arm_positions)
        return self.mapping.encode(positions)
