from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple


@dataclass(frozen=True)
class Profile:
    name: str
    groups: Dict[str, List[str]]
    limits: Dict[str, List[float]]
    max_speed: float
    capabilities: Tuple[str, ...]
    digest: str
    max_acceleration: float = 20.
    max_jerk: float = 400.
    control_period: float = .01
    max_tick_gap: float = .1
    stop_timeout: float = 5.
    joint_dynamics: dict = field(default_factory=dict)
    max_transition_duration: float = 30.

    base_limits: dict = field(default_factory=dict)
    feedback_tolerances: dict = field(default_factory=dict)
    joint_target_interpolation: str = "adaptive"
    stop_position_tolerances: dict = field(default_factory=dict)

    def base_speed(self, axis):
        return self.base_limits.get(axis + "_velocity", .4)

    def base_acceleration(self, axis):
        return self.base_limits.get(axis + "_acceleration", 1. if axis == "linear" else 2.)

    def speed(self, name):
        return self.joint_dynamics.get(name, {}).get('velocity', self.max_speed)

    def acceleration(self, name):
        return self.joint_dynamics.get(name, {}).get('acceleration', self.max_acceleration)

    def jerk(self, name):
        return self.joint_dynamics.get(name, {}).get('jerk', self.max_jerk)

    @classmethod
    def load(cls, path):
        raw = json.loads(Path(path).read_text())
        base_only = not raw['groups'] and 'base_velocity' in raw['capabilities'] and 'joint_position' not in raw['capabilities']
        if (not isinstance(raw['groups'], dict) or (not raw['groups'] and not base_only) or
                any(not isinstance(g, str) or not g or not isinstance(js, list) or not js or
                    any(not isinstance(n, str) or not n for n in js)
                    for g, js in raw['groups'].items())):
            raise ValueError('invalid joint groups')
        names = [j for group in raw['groups'].values() for j in group]
        if len(names) != len(set(names)):
            raise ValueError('joint names must be unique and nonempty')
        if set(raw['limits']) != set(names):
            raise ValueError('joint limit layout must match groups')
        for name in names:
            lo, hi = raw['limits'][name]
            if not all(type(x) in (float, int) and math.isfinite(x) for x in (lo, hi)) or lo >= hi:
                raise ValueError('invalid joint position limits')
        max_speed = raw.get('max_speed', 0.) if base_only else raw['max_speed']
        if not math.isfinite(max_speed) or max_speed < 0 or (names and max_speed == 0):
            raise ValueError('invalid maximum speed')
        digest = hashlib.sha256(json.dumps(raw, sort_keys=True).encode()).hexdigest()
        cfg = raw.get('execution', {})
        allowed = {'max_acceleration', 'max_jerk', 'control_period', 'max_tick_gap', 'stop_timeout', 'joint_dynamics', 'max_transition_duration', 'base_limits', 'feedback_tolerances', 'joint_target_interpolation', 'stop_position_tolerances'}
        if set(cfg)-allowed:
            raise ValueError('unknown execution setting')
        profile = cls(raw['name'], raw['groups'], raw['limits'], max_speed,
                      tuple(raw['capabilities']), digest, **cfg)
        if profile.joint_target_interpolation not in ('adaptive','synchronized'):
            raise ValueError('invalid joint target interpolation')
        for value in (profile.max_acceleration, profile.max_jerk, profile.control_period,
                      profile.max_tick_gap, profile.stop_timeout, profile.max_transition_duration):
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError('invalid execution limit')
        if not profile.control_period <= profile.max_tick_gap < profile.stop_timeout:
            raise ValueError('invalid execution timing')
        if set(profile.joint_dynamics)-set(names):
            raise ValueError('unknown dynamics joint')
        for limits in profile.joint_dynamics.values():
            if set(limits)-{'velocity', 'acceleration', 'jerk'} or any(
                    type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in limits.values()):
                raise ValueError('invalid joint dynamics')
        if set(profile.base_limits)-{a+"_"+k for a in ("linear", "angular") for k in ("velocity", "acceleration")} or any(
                type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in profile.base_limits.values()):
            raise ValueError("invalid base limits")
        if set(profile.feedback_tolerances)-{'joint_position', 'joint_velocity', 'base_linear_velocity', 'base_angular_velocity'} or any(
                type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in profile.feedback_tolerances.values()):
            raise ValueError('invalid feedback tolerances')
        if (not isinstance(profile.stop_position_tolerances, dict) or
                set(profile.stop_position_tolerances)-set(names) or any(
                    type(v) not in (float, int) or not math.isfinite(v) or v <= 0
                    for v in profile.stop_position_tolerances.values())):
            raise ValueError('invalid stop position tolerances')
        return profile
