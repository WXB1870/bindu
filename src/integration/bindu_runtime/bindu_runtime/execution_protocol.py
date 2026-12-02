"""ROS messages shared by execution hosts and independent motion sources."""
from builtin_interfaces.msg import Duration, Time
from trajectory_msgs.msg import JointTrajectoryPoint
from bindu_contracts.contracts import Motion
from bindu_interfaces.msg import ExecutionState, MotionCommand


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def stamp(value):
    sec, ns = divmod(int(value * 1e9), 1_000_000_000)
    return Time(sec=sec, nanosec=ns)


def decode_motion(msg):
    if any(v != 0. for v in (msg.velocity.linear.y, msg.velocity.linear.z,
                            msg.velocity.angular.x, msg.velocity.angular.y)):
        raise ValueError('UNSUPPORTED_VELOCITY_AXIS')
    if any(p.effort for p in msg.points):
        raise ValueError('UNSUPPORTED_TRAJECTORY_EFFORT')
    return Motion(msg.command_id, msg.lease_id, msg.epoch, msg.profile_hash,
               msg.task_id, msg.observation_id, msg.mode, msg.resource_group,
               seconds(msg.stamp), msg.valid_for, tuple(msg.joint_names),
               tuple(msg.positions), tuple(seconds(p.time_from_start) for p in msg.points),
               tuple(tuple(p.positions) for p in msg.points),
               (msg.velocity.linear.x, msg.velocity.angular.z), msg.duration, msg.schema_version,
               tuple(tuple(p.velocities) for p in msg.points) if any(p.velocities for p in msg.points) else (),
               tuple(tuple(p.accelerations) for p in msg.points) if any(p.accelerations for p in msg.points) else (),
               msg.expected_revision, tuple(msg.resource_groups), msg.runtime_mode, msg.rigid_reference)


def encode_motion(motion):
    """Encode a source command without losing its lease, timing or trajectory derivatives."""
    msg = MotionCommand(schema_version=motion.schema_version, runtime_mode=motion.runtime_mode,
                        command_id=motion.command_id, task_id=motion.task_id,
                        observation_id=motion.observation_id, profile_hash=motion.profile_hash,
                        lease_id=motion.lease_id, epoch=motion.epoch, mode=motion.mode,
                        resource_group=motion.group, resource_groups=list(motion.resource_groups),
                        stamp=stamp(motion.stamp), valid_for=motion.valid_for,
                        joint_names=list(motion.names), positions=list(motion.positions),
                        duration=motion.duration, expected_revision=motion.expected_revision,
                        rigid_reference=motion.rigid_reference)
    msg.velocity.linear.x, msg.velocity.angular.z = motion.velocity
    for i, offset in enumerate(motion.offsets):
        sec, ns = divmod(round(offset * 1e9), 1_000_000_000)
        msg.points.append(JointTrajectoryPoint(positions=list(motion.points[i]),
            velocities=list(motion.velocities[i]) if motion.velocities else [],
            accelerations=list(motion.accelerations[i]) if motion.accelerations else [],
            time_from_start=Duration(sec=sec, nanosec=ns)))
    return msg


def execution_state(engine, now, instance_id, device_backend, last_event, *,
                    source_stamps, reference, sampled_reference=None, feedback=None):
    """Report the shared execution timeline alongside separately dated device measurements."""
    fb = engine.feedback if feedback is None else feedback
    active = engine.active
    msg = ExecutionState(stamp=stamp(now), feedback_stamp=stamp(fb.stamp),
                         instance_id=instance_id, profile_hash=engine.profile.digest,
                         simulated=fb.simulated, runtime_mode=engine.runtime_mode, device_backend=device_backend,
                         base_x=fb.base_x, base_y=fb.base_y, base_yaw=fb.base_yaw)
    msg.joints.header.stamp = stamp(fb.stamp)
    msg.feedback_sources = list(source_stamps)
    msg.source_stamps = [stamp(t) for t in source_stamps.values()]
    msg.stop_failures = list(engine.io.stop_failures)
    msg.joints.name = list(fb.positions)
    msg.joints.position = list(fb.positions.values())
    msg.missing_feedback_groups = [g for g, names in engine.profile.groups.items()
        if any(n not in fb.positions or n not in fb.joint_velocities for n in names)]
    msg.reference.header.stamp = stamp(sampled_reference[0] if sampled_reference is not None else now)
    msg.reference.name = list(reference)
    msg.reference.position = list(reference.values())
    # An empty JointState velocity vector explicitly means unavailable.
    # Untagged finite differences must not masquerade as measured rest.
    msg.joints.velocity = ([fb.joint_velocities[j] for j in msg.joints.name]
                           if all(j in fb.joint_velocities for j in msg.joints.name) else [])
    msg.base_velocity.linear.x, msg.base_velocity.angular.z = fb.base_velocity
    msg.revision = engine.revision
    msg.lease_active = bool(engine.lease_id)
    msg.lease_epoch = engine.epoch
    msg.lease_resources = list(engine.groups) if engine.lease_id else []
    if sampled_reference is not None:
        msg.reference.velocity = [sampled_reference[2][j] for j in msg.reference.name]
        msg.reference_accelerations = [sampled_reference[3][j] for j in msg.reference.name]
        msg.reference_jerks = []  # Supplemental servo message does not export jerk.
    elif engine.reference:
        values = dict(zip(engine.reference_names, zip(engine.reference.v,
                      engine.reference.a, engine.reference.j)))
        msg.reference.velocity = [values.get(j, (0., 0., 0.))[0] for j in msg.reference.name]
        msg.reference_accelerations = [values.get(j, (0., 0., 0.))[1] for j in msg.reference.name]
        msg.reference_jerks = [values.get(j, (0., 0., 0.))[2] for j in msg.reference.name]
    else:
        msg.reference.velocity = [0.]*len(msg.reference.name)
        msg.reference_accelerations = [0.]*len(msg.reference.name)
        msg.reference_jerks = [0.]*len(msg.reference.name)
    if engine.stopping:
        e, code = engine.stopping
        msg.command_id, msg.task_id = (e.command_id, e.task_id) if e else ('', '')
        msg.state, msg.code = 'STOPPING', code
    elif active:
        msg.command_id, msg.task_id, msg.state, msg.code = active.command_id, active.task_id, 'RUNNING', 'OK'
    elif last_event:
        e = last_event
        msg.command_id, msg.task_id, msg.state, msg.code = e.command_id, e.task_id, e.state, e.code
    else:
        msg.state, msg.code = 'IDLE', 'OK'
    if msg.missing_feedback_groups and msg.state == 'IDLE':
        msg.code = 'FEEDBACK_INCOMPLETE:' + ','.join(msg.missing_feedback_groups)
    return msg
