"""ROS transport for a reusable ToolSession."""

import os
import json
from dataclasses import asdict
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.task import Future
from std_srvs.srv import Trigger, SetBool
from bindu_interfaces.srv import ResetToolReference
from bindu_interfaces.action import TeleopSession as TeleopAction
from bindu_interfaces.msg import VRInput, RecorderHealth, TeleopModeState, ToolPoseInput
from .common import RuntimeNode, spin
from .tool_session import ToolSession, WORKER_POLL_PERIOD


class BimanualToolNode(RuntimeNode):
    def __init__(self, *, gripper_config_loader=None, tool_config_loader=None):
        super().__init__("teleop_tool", allow_hardware=True, default_mode="simulation")
        self.waiters = set()
        self.session = ToolSession(
            self,
            self.pause,
            gripper_config_loader=gripper_config_loader,
            tool_config_loader=tool_config_loader,
        )
        session = self.session
        self.create_subscription(
            VRInput,
            "teleop/vr/input",
            session.on_frame,
            5,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.create_subscription(
            ToolPoseInput,
            "teleop/tool/input",
            session.on_tool_frame,
            5,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        if session.require_recording:
            self.create_subscription(
                RecorderHealth, "recorder/health", session.on_health, 5
            )
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            TeleopModeState, "teleop/mode_state", self.on_mode, qos
        )
        self.create_timer(WORKER_POLL_PERIOD, self.tick)
        self.create_service(Trigger, "teleop/tool_ready", self.ready)
        self.create_service(
            ResetToolReference,
            "teleop/tool_reference_reset",
            self.reset_grasp_reference,
        )
        self.create_service(ResetToolReference, "teleop/tool_recover", self.recover,
                            callback_group=ReentrantCallbackGroup())
        if session.independent_enabled:
            self.create_service(
                Trigger, "teleop/arms_ready",
                lambda req, reply: self.ready(req, reply, "independent_arms"),
            )
        self.create_service(SetBool, "teleop/tool_pause", self.request_pause)
        self.server = ActionServer(
            self,
            TeleopAction,
            "teleop/tool_session",
            execute_callback=self.execute,
            goal_callback=self.goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def on_mode(self, message):
        self.session.mode_state = message if self.matches_mode(message) else None

    def ready(self, request, reply, mode="bimanual_tool"):
        reason = self.session.preflight(mode)
        reply.success, reply.message = not bool(reason), reason or "BIMANUAL_READY"
        return reply

    def reset_grasp_reference(self, request, reply):
        try:
            self.session.reset_grasp_reference(
                request.execution_instance_id, request.epoch
            )
            reply.ok, reply.code = True, "GRASP_REFERENCE_RESET_QUEUED"
        except RuntimeError as exc:
            reply.ok, reply.code = False, str(exc)
        return reply

    async def recover(self, request, reply):
        return await self.session.recover(request, reply)

    def request_pause(self, request, reply):
        try:
            reply.message = self.session.request_pause(request.data)
            reply.success = True
        except (RuntimeError, ValueError) as exc:
            reply.success, reply.message = False, str(exc)
        return reply

    def goal(self, request):
        accepted = self.session.start(
            request.task_id, request.resource_group, request.duration
        )
        return GoalResponse.ACCEPT if accepted else GoalResponse.REJECT

    async def execute(self, goal):
        result = await self.session.execute(
            goal.request.task_id, goal.request.duration,
            canceled=lambda: goal.is_cancel_requested,
            feedback=lambda session_id, mode, accepted: goal.publish_feedback(
                TeleopAction.Feedback(
                    session_id=session_id, mode=mode, accepted_commands=accepted
                )
            ),
        )
        if result.success:
            goal.succeed()
        elif result.code == "CANCELED" and result.stop_evidence is not None:
            goal.canceled()
        else:
            goal.abort()
        code = result.code
        if result.lease_rejection is not None:
            # Preserve the standalone Action wire format at the ROS boundary.
            code = "BIMANUAL_LEASE_NOT_ACQUIRED:" + json.dumps(
                asdict(result.lease_rejection)
            )
            if "STOP_UNCONFIRMED" in result.code:
                code += ":STOP_UNCONFIRMED"
        return TeleopAction.Result(
            simulated=result.simulated,
            success=result.success,
            code=code,
            accepted_commands=result.accepted_commands,
        )

    async def pause(self):
        future = Future(executor=self.executor)
        self.waiters.add(future)
        try:
            await future
        finally:
            self.waiters.discard(future)

    def tick(self):
        for future in tuple(self.waiters):
            if not future.done():
                future.set_result(None)
        self.session.poll_worker()

    def destroy_node(self):
        self.session.close()
        return super().destroy_node()


def main():
    os.environ.setdefault("RMW_FASTRTPS_PUBLICATION_MODE", "ASYNCHRONOUS")
    spin(BimanualToolNode, threaded=False)
