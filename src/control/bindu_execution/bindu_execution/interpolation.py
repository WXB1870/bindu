"""Python contracts for the shared C++ reference engine; no numerical fallback.

The native module owns all curve, limit, adaptive-stream and braking math.
Python keeps immutable timeline selection and the ROS-independent public state.
Build with colcon (or setup.py build_ext --inplace for local tests) before import.
"""
from dataclasses import dataclass
import math
from . import _native


@dataclass(frozen=True)
class State:
    q: tuple
    v: tuple
    a: tuple
    j: tuple = ()

    @classmethod
    def rest(cls, q):
        q = tuple(q)
        return cls(q, (0.,)*len(q), (0.,)*len(q), (0.,)*len(q))


def _state(state):
    return state.q, state.v, state.a


def _limits(profile, names):
    return tuple((*profile.limits[n], profile.speed(n), profile.acceleration(n), profile.jerk(n)) for n in names)


@dataclass(frozen=True)
class Curve:
    _handle: object
    start: float
    duration: float

    @classmethod
    def _wrap(cls, handle):
        return cls(handle, *_native.curve_info(handle))

    @classmethod
    def between(cls, start, duration, initial, final):
        return cls._wrap(_native.between(start, duration, _state(initial), _state(final)))

    @property
    def end(self):
        return self.start+self.duration

    def sample(self, now):
        return State(*_native.curve_sample(self._handle, now))

    def valid(self, profile, names):
        return _native.curve_valid(self._handle, _limits(profile, names))


@dataclass(frozen=True)
class Path:
    curves: tuple

    @classmethod
    def _wrap(cls, handles):
        return cls(tuple(Curve._wrap(h) for h in handles))

    @property
    def end(self):
        return self.curves[-1].end

    def sample(self, now):
        if not math.isfinite(now):
            raise ValueError('INVALID_SAMPLE_TIME')
        for curve in self.curves:
            if now < curve.end:
                return curve.sample(now)
        final = self.curves[-1].sample(self.end)
        return State(final.q, final.v, final.a, (0.,)*len(final.q))


def join(prefix, suffix, switch):
    # A replacement at the same (or earlier) boundary makes these suffixes
    # unreachable. Retain only the part that can execute before the new switch.
    while isinstance(prefix, Timeline) and switch <= prefix.switch:
        prefix = prefix.before
    return Timeline(prefix, suffix, switch) if prefix else suffix


def trim_before(path, now):
    """Release elapsed branches, preserving samples at/after now and snapshots.

    Walk inside pending switches too: the outermost switch may stay in the
    future forever during streaming. Rebuild only changed immutable ancestors.
    Call after expiry handling, which may need to sample an earlier deadline.
    """
    if not isinstance(path, Timeline):
        return path
    pending = []
    while isinstance(path, Timeline):
        if now >= path.switch:
            path = path.after
        else:
            pending.append(path)
            path = path.before
    for node in reversed(pending):
        path = node if path is node.before else Timeline(path, node.after, node.switch)
    return path


@dataclass(frozen=True)
class Timeline:
    before: object
    after: object
    switch: float

    @property
    def end(self):
        return self.after.end

    def sample(self, now):
        path = self
        while isinstance(path, Timeline):
            path = path.before if now < path.switch else path.after
        return path.sample(now)


@dataclass(frozen=True)
class Online:
    _handle: object
    # A continuous target is not a finite task, even after reference arrival.
    end = float('inf')

    def sample(self, now):
        return State(*_native.online_sample(self._handle, now))


def fit_online(profile, names, state, target, start):
    return Online(_native.online(_limits(profile, names), _state(state), target, start,
                                 profile.control_period, profile.max_transition_duration))


def fit_target(profile, names, state, target, start):
    """Non-timed synchronized P2P; adaptive streaming uses fit_online instead."""
    return Path._wrap(_native.fit_target(_limits(profile, names), _state(state), target, start,
                                         profile.max_transition_duration, profile.stop_timeout))


@dataclass(frozen=True)
class PreparedSegment:
    """Certified joint segment shared with the standalone C++ servo sampler.

    Construct outside the periodic thread. Retarget from the old segment's
    q/v/a sampled at the agreed switch time; measured seeding belongs only to
    takeover/recovery. Source TTL and measured stop confirmation remain the
    caller's responsibility. Python calls retain interpreter overhead.
    """
    _handle: object
    start: float
    end: float
    axes: int
    pieces: int
    _origin: float | None = None
    _local_end: float = 0.

    @classmethod
    def _wrap(cls, handle, *, origin=None):
        start, end, axes, pieces = _native.prepared_info(handle)
        if origin is None:
            return cls(handle, start, end, axes, pieces)
        if not math.isfinite(origin + end) or origin + end <= origin + start:
            raise ValueError('INVALID_PREPARED_TIME')
        return cls(handle, origin + start, origin + end, axes, pieces, origin, end)

    @classmethod
    def target(cls, profile, names, state, target, start):
        return cls._wrap(_native.prepared_target(_limits(profile, names), _state(state), target,
                         start, profile.max_transition_duration, profile.stop_timeout))

    @classmethod
    def stream_target(cls, profile, names, state, target, start):
        # Fit short pieces on a local clock so epoch-scale rounding cannot
        # invalidate a seam or turn a certified rest endpoint into motion.
        return cls._wrap(_native.prepared_stream_target(_limits(profile, names), _state(state), target,
                         0., profile.max_transition_duration, profile.stop_timeout), origin=start)

    @classmethod
    def tracking_target(cls, profile, names, state, target, velocity_hint, start):
        return cls._wrap(_native.prepared_tracking_target(_limits(profile, names), _state(state),
                         target, velocity_hint, 0., profile.max_transition_duration, profile.stop_timeout),
                         origin=start)

    @classmethod
    def stop(cls, profile, names, state, start):
        return cls._wrap(_native.prepared_stop(_limits(profile, names), _state(state),
                                             start, profile.stop_timeout))

    def _sample_time(self, now):
        if self._origin is None or not math.isfinite(now):
            return now
        return self._local_end if now >= self.end else now - self._origin

    def sample(self, now):
        """Allocating convenience call for planning and tests."""
        return State(*_native.prepared_sample(self._handle, self._sample_time(now)))

    def describe(self):
        """Non-RT wire export: tuples of start/duration/source time/controls.

        Axis position controls are Bernstein degree 3 or 5. The descriptor
        preserves every piece; caller carries names, source identity and TTL.
        """
        pieces = _native.prepared_describe(self._handle)
        if self._origin is None:
            return pieces
        return tuple((start + self._origin, *piece) for start, *piece in pieces)

    @classmethod
    def from_description(cls, profile, names, description):
        """Non-RT validated import, without fitting or retiming the path."""
        return cls._wrap(_native.prepared_from_description(_limits(profile, names), description))

    def sample_into(self, now, q, v, a, j):
        """Write native float64 writable contiguous buffers of at least axes.

        C++ evaluation does not allocate; Python buffer/interpreter operations
        still apply. Buffers must not overlap. Invalid buffers/time raise before
        writing any output. This call does not check or extend command TTL.
        """
        _native.prepared_sample_into(self._handle, self._sample_time(now), q, v, a, j)


def fit_stop(profile, names, state, start):
    return Path._wrap(_native.fit_stop(_limits(profile, names), _state(state), start, profile.stop_timeout))


def fit_timed(profile, names, initial, states, times, start, chunk=False):
    return Path._wrap(_native.fit_timed(_limits(profile, names), _state(initial),
        tuple(_state(s) for s in states), times, start, chunk, profile.stop_timeout))
