"""Structural interfaces implemented by replaceable capability adapters."""
from typing import Dict, Protocol, Tuple
from .contracts import Feedback, JointPlan


class GraspStrategy(Protocol):
    async def plan(self, profile, group, start, target) -> JointPlan: ...


class NavigationProvider(Protocol):
    async def navigate(self, port, context, site: str) -> None: ...


class ExecutionIO(Protocol):
    """Common execution I/O. Standalone base writes require write_base(velocity)."""
    stop_failures: Tuple[str, ...]

    @property
    def last_feedback(self) -> Feedback: ...
    def write_joints(self, target: Dict[str, float]) -> None: ...
    def stop(self) -> None: ...
    def read_feedback(self, now: float, dt: float) -> Feedback: ...


class WholeBodyIO(ExecutionIO, Protocol):
    @property
    def group_feedback(self) -> bool:
        """Whether feedback checks use the joints in the leased groups."""

    def check_target(self, target: Dict[str, float], velocity: Tuple[float, float] | None) -> None: ...

    def write_combined(self, target: Dict[str, float], velocity: Tuple[float, float]) -> bool | None:
        """Return False to defer the write, or True or None when written."""

    def stop_status(self) -> Dict[str, str]: ...
