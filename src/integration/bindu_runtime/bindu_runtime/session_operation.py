"""Local teleoperation lifecycle and results, independent of ROS transport."""

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class LeaseRejection:
    instance_id: str
    epoch: int
    profile_hash: str
    reason: str


@dataclass
class SessionResult:
    simulated: bool
    success: bool = False
    code: str = ""
    accepted_commands: int = 0
    lease_rejection: Optional[LeaseRejection] = None
    stop_evidence: Optional[dict] = None
