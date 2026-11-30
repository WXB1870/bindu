"""Orin application for the Dexbot-2 shared-memory simulator."""
import time
from pathlib import Path

from rcl_interfaces.msg import ParameterDescriptor

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from .common import seconds, spin
from .dexbot2_node import Dexbot2Node
from .dexbot2_sources import Dexbot2FixedBaseMpc

class Dexbot2Simulation(Dexbot2Node):
    def __init__(self):
        super().__init__('simulation')
        self.command = self.declare_parameter('mpc_command', [''],
                                             descriptor=ParameterDescriptor(read_only=True)).value
        self.control = self.create_client(SetBool, self.command_topic + '/stream_control')
        self.create_subscription(JointState, '/dexbot2_sim/joint_states', self._observe, qos_profile_sensor_data)
        self.boundary_at = self.deadline = self.first_sent = 0.
        self.first_sample = 0

    def _observe(self, msg):
        try:
            self.device.gate.observe_joint_state(msg.name, msg.position, seconds(msg.header.stamp), self._now())
        except ValueError as exc:
            if self.command_pub is not None:
                self._abort(str(exc))

    def _observe_status(self, msg):
        try:
            self.device.gate.observe_status(msg.data, self._now())
        except ValueError as exc:
            if self.command_pub is not None:
                self._abort(str(exc))

    def _drop_publisher(self):
        super()._drop_publisher()
        self.first_sent = 0.

    def _validate_mpc(self):
        if (len(self.command) != 8 or self.command[5] != 'fixed-arm' or
                Path(self.command[2]).resolve() != self.robot.urdf):
            raise ValueError('Configure the OCS2 fixed-arm bridge and the selected URDF')

    def _make_mpc(self, feedback):
        return Dexbot2FixedBaseMpc(self.command, self.execution.arm_names, self.robot.profile.limits)

    def _request_source(self, mode):
        requested = None if mode == 'cancel' else mode
        if requested != self.requested:
            self.requested = requested
            self.reason = ''
            if self.phase not in ('idle', 'stopping'):
                self._stop(self._now(), time.monotonic())
            elif self.phase == 'idle':
                self._clear_mpc()

    def _stop(self, now, monotonic_now):
        self.execution.end()
        self.boundary_at = now
        if not self.first_sent:
            self._drop_publisher()
            self._clear_mpc()
            self.phase, self.future = 'idle', None
            return
        self.phase = 'stopping'
        self.future = self.control.call_async(SetBool.Request(data=False))
        self.deadline = monotonic_now + self.robot.profile.stop_timeout

    def _advance(self, feedback, now, monotonic_now):
        status = feedback.status if feedback else None
        if self.phase == 'idle':
            if (self.requested is not None and status and status.sim_restart and status.hand_reset and
                    status.state == 1 and self.count_publishers(self.command_topic) == 0 and
                    self.control.service_is_ready() and self._ready(now, feedback)):
                self.phase = 'preparing'
                self.future = self.control.call_async(SetBool.Request(data=True))
                self.deadline = monotonic_now + self.robot.profile.stop_timeout
            return

        if not status or not status.sim_restart or not status.hand_reset:
            raise RuntimeError('DEXBOT2_SIM_FEEDBACK_LOST')
        if self.phase != 'active' and monotonic_now > self.deadline:
            raise RuntimeError('DEXBOT2_' + self.phase.upper() + '_TIMEOUT')
        if self.future is not None:
            if not self.future.done():
                return
            reply = self.future.result()
            self.future = None
            if not reply.success:
                raise RuntimeError('DEXBOT2_STREAM_CONTROL: ' + reply.message)

        if self.phase == 'stopping':
            if (status.state == 1 and status.write_enable == 0 and
                    min(feedback.stamp, self.device.gate.status_time) > self.boundary_at):
                self._drop_publisher()
                self._clear_mpc()
                self.phase = 'idle'
                self.reason = 'RT_DISARMED'
                self.boundary_at = now
            return

        if self.phase == 'preparing':
            if status.state != 1 or self.count_publishers(self.command_topic) != 0:
                raise RuntimeError('DEXBOT2_SIM_START_CONFLICT')
            self._open_publisher()
            self.phase, self.boundary_at = 'capturing', now
            self.deadline = monotonic_now + self.robot.profile.stop_timeout
            self.first_sample = status.accepted
            return

        if self.phase == 'capturing':
            if self.count_publishers(self.command_topic) > 1 or status.state not in (1, 2, 3):
                raise RuntimeError('DEXBOT2_SIM_CAPTURE_CONFLICT')
            if feedback.stamp <= self.boundary_at or self.command_pub.get_subscription_count() == 0:
                return
            if (self.first_sent and feedback.stamp > self.first_sent and status.state == 3 and
                    status.arm_mode == 0 and status.accepted > self.first_sample):
                self.device.capture()
                self._begin_source(feedback, now, monotonic_now)
                return
            if not self.first_sent:
                self.device.capture()
                self.first_sent = now
            target = {name: feedback.positions[name] for name in self.execution.arm_names}
            self._publish(self.device.encode(target))
            return

        if status.state != 3:
            raise RuntimeError('DEXBOT2_SIM_RT_INTERRUPTED')
        self._advance_source(feedback, now, monotonic_now)


def main():
    spin(Dexbot2Simulation, threaded=False)


if __name__ == '__main__':
    main()
