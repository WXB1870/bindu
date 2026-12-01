"""One Orin execution exit for named teleop targets and MPC."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SourceSession:
    mode: str
    epoch: int


class Dexbot2Execution:
    """Serial execution contract; publish only a new, live source update.

    The ROS application performs device start/stop and selects the
    post-handoff positions from which command generation begins.
    """

    def __init__(self, profile, publish, *, publish_mobile=None, limit_mpc_position=None):
        self.profile = profile
        self.publish = publish
        self.publish_mobile = publish_mobile
        self.limit_mpc_position = limit_mpc_position
        self.arm_names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.session = None
        self.epoch = 0
        self.reference = {}
        self.started_at = self.last_observed = 0.
        self.last_progress = 0.

    def begin(self, mode, positions, now, monotonic_now, *, joints=None):
        if self.session is not None or mode not in ('teleop', 'mpc', 'base_retreat'):
            raise ValueError('DEXBOT2_BEGIN_STATE')
        self.reference = {name: positions[name] for name in (self.arm_names if joints is None else joints)}
        self.started_at = self.last_observed = now
        self.last_progress = monotonic_now
        self.epoch += 1
        self.session = SourceSession(mode, self.epoch)
        return self.session

    def end(self):
        self.session = None
        self.reference = {}

    def expired(self, monotonic_now):
        return (self.session is not None and
                monotonic_now - self.last_progress > self.profile.max_tick_gap)

    def _current(self, session, source, observed, valid_until, now, monotonic_now):
        return (session is not None and session == self.session and session.mode == source and
                self.last_observed < observed <= now <= valid_until and
                not self.expired(monotonic_now))

    def submit_teleop(self, session, target, observed, valid_until, now, monotonic_now):
        if not self._current(session, 'teleop', observed, valid_until, now, monotonic_now):
            return False
        if not target or not target.keys() <= self.reference.keys():
            raise ValueError('DEXBOT2_TELEOP_JOINTS')
        reference = {**self.reference, **target}
        self._submit(reference, observed, monotonic_now)
        return True

    def submit_mpc(self, session, velocities, observed, valid_until, now, monotonic_now, *, base_velocity=None,
                   arm_lead=None):
        if not self._current(session, 'mpc', observed, valid_until, now, monotonic_now):
            return False
        dt = observed - self.last_observed
        if dt > self.profile.max_tick_gap or velocities.keys() != self.reference.keys():
            raise ValueError('DEXBOT2_MPC_JOINTS_OR_INTERVAL')
        reference = {}
        for name, velocity in velocities.items():
            if not math.isfinite(velocity):
                raise ValueError('DEXBOT2_MPC_VELOCITY:' + name)
            speed = self.profile.speed(name)
            low, high = self.profile.limits[name]
            position = self.reference[name] + min(speed, max(-speed, velocity)) * dt
            if self.limit_mpc_position is not None:
                position = self.limit_mpc_position(name, position, arm_lead)
            reference[name] = min(high, max(low, position))
        self._submit(reference, observed, monotonic_now, base_velocity)
        return True

    def submit_retreat(self, session, velocity, observed, valid_until, now, monotonic_now):
        if self._current(session, 'base_retreat', observed, valid_until, now, monotonic_now):
            self._submit(self.reference, observed, monotonic_now, velocity)

    def _submit(self, reference, observed, monotonic_now, base_velocity=None):
        for name, position in reference.items():
            low, high = self.profile.limits[name]
            if not math.isfinite(position) or not low <= position <= high:
                raise ValueError('DEXBOT2_TARGET_LIMIT:' + name)
        if base_velocity is None:
            self.publish(reference)
        else:
            self.publish_mobile(reference, base_velocity)
        self.reference = reference
        self.last_observed = observed
        self.last_progress = monotonic_now
