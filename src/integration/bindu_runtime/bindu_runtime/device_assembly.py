"""Composition root: independently choose body, hand, and base adapters."""
import json
import math
from bindu_runtime.plugins import load_provider
from bindu_hardware.robot_io.system import RobotIO
from rcl_interfaces.msg import ParameterDescriptor

DEFAULT_DRIVERS = {
    'joint_driver_provider': 'bindu_hardware.drivers.simulated_joints:SimJointDriver',
    'hand_driver_provider': 'bindu_hardware.drivers.simulated_hand:SimHandDriver',
    'base_driver_provider': 'bindu_hardware.drivers.simulated_base:SimBaseDriver',
}


def assemble_devices(node, profile):
    node.declare_parameter('device_backend', 'kinematic', descriptor=ParameterDescriptor(read_only=True))
    backend = node.get_parameter('device_backend').value
    if node.runtime_mode != 'simulation':
        raise ValueError('RUNTIME_MODE_BACKEND_CONFLICT')
    node.device_backend = backend
    node.declare_parameter('kinematic_initial_positions', '{}')
    initial = json.loads(node.get_parameter('kinematic_initial_positions').value)
    if (not isinstance(initial,dict) or set(initial)-set(profile.limits) or
            any(not isinstance(q,(int,float)) or not math.isfinite(q) or
                not profile.limits[n][0] <= q <= profile.limits[n][1] for n,q in initial.items())):
        raise ValueError('INVALID_KINEMATIC_INITIAL_POSITIONS')
    if initial and backend != 'kinematic':
        raise ValueError('INITIAL_POSE_ONLY_FOR_KINEMATIC_FIXTURE')
    if backend == 'external_simulation':
        from .simulation_devices import SimulationDevices, PhysicsJoints, PhysicsBase
        transport = SimulationDevices(node, profile)
        joints = {group: PhysicsJoints(transport, group) for group in profile.groups}
        base = PhysicsBase(transport) if 'base_velocity' in profile.capabilities else None
        return RobotIO(profile, joints, base), (dict(joints, base=base) if base is not None else joints)
    if backend != 'kinematic':
        raise ValueError('UNKNOWN_DEVICE_BACKEND')
    for name, default in DEFAULT_DRIVERS.items():
        node.declare_parameter(name, default)
    node.declare_parameter('joint_group_providers', '{}')
    providers = json.loads(node.get_parameter('joint_group_providers').value)
    if not isinstance(providers, dict) or providers.keys() - profile.groups.keys():
        raise ValueError('UNKNOWN_DRIVER_GROUP')
    joints = {}
    for group, names in profile.groups.items():
        parameter = 'hand_driver_provider' if group == 'hand' else 'joint_driver_provider'
        provider = providers.get(group, node.get_parameter(parameter).value)
        neutral = {n: min(profile.limits[n][1], max(profile.limits[n][0], initial.get(n, 0.)))
                   for n in names}
        configured = any(n in initial for n in names)
        if provider == DEFAULT_DRIVERS[parameter] and (configured or any(neutral.values())):
            joints[group] = load_provider(provider, names, profile.max_speed, neutral)
        elif configured:
            raise ValueError('INITIAL_POSE_REQUIRES_SIM_JOINT_DRIVER')
        else:
            joints[group] = load_provider(provider, names, profile.max_speed)
    base = (load_provider(node.get_parameter('base_driver_provider').value)
            if 'base_velocity' in profile.capabilities else None)
    return RobotIO(profile, joints, base), (dict(joints, base=base) if base is not None else joints)


def inject_simulated_fault(devices, request):
    # Optional group prefix makes one-device failure testable, e.g. hand:feedback_loss.
    if ':' in request:
        name, fault = request.split(':', 1)
        if name not in devices:
            return False
        targets = [devices[name]]
    else:
        fault, targets = request, list(devices.values())
    if fault not in ('', 'reject', 'feedback_loss') or not all(hasattr(d, 'inject_fault') for d in targets):
        return False
    for driver in targets:
        driver.inject_fault(fault)
    return True
