"""Shared execution transport, feedback cache and bounded RPC waiting."""

import time
from bindu_contracts.runtime_mode import message_matches


async def wait_for(future, pause, timeout, timeout_code, *, clock=time.monotonic):
    """Wait without canceling a dispatched request whose outcome may be unknown."""
    deadline = clock() + timeout
    while not future.done():
        if clock() >= deadline:
            raise RuntimeError(timeout_code)
        await pause()
    return future.result()


def parameter(node, name, default, **kwargs):
    """Shared components read the host's existing immutable configuration."""
    if node.has_parameter(name):
        return node.get_parameter(name)
    return node.declare_parameter(name, default, **kwargs)


class ExecutionClient:
    def __init__(self, node, *, profile=None, runtime_mode=None):
        """A plain ROS node can supply its selected profile and environment."""
        from rclpy.callback_groups import ReentrantCallbackGroup
        from bindu_interfaces.msg import ExecutionState
        from bindu_interfaces.srv import Lease, SubmitMotion, ControlExecution

        self.state = None
        self.node = node
        self.profile = node.profile if profile is None else profile
        self.matches_mode = (node.matches_mode if runtime_mode is None else
                             lambda message: message_matches(message, runtime_mode))
        group = self.group = ReentrantCallbackGroup()
        self.leases = node.create_client(Lease, "execution/lease", callback_group=group)
        self.submit = node.create_client(SubmitMotion, "execution/submit", callback_group=group)
        self.control = node.create_client(
            ControlExecution, "execution/control", callback_group=group
        )
        self._held_reference = None
        node.create_subscription(ExecutionState, "execution/state", self.receive, 1)

    @property
    def held_reference(self):
        if self._held_reference is None:
            from std_srvs.srv import Trigger
            self._held_reference = self.node.create_client(
                Trigger, "execution/held_reference", callback_group=self.group)
        return self._held_reference

    def receive(self, message):
        self.state = (
            message
            if (
                self.matches_mode(message) and message.profile_hash == self.profile.digest
            )
            else None
        )
