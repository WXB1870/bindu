"""Validate a small deployment recipe. No hardware enable or startup motion."""
import json
import math
import hashlib
from pathlib import Path
from bindu_contracts.runtime_mode import resolve_mode
from bindu_contracts.resources import resource_file
from bindu_contracts.teleoperation import vr_ground_clearance_m


COMMON = {'namespace', 'profile', 'bimanual_config', 'side', 'tool_input_source',
          'vr_enabled', 'pico_enabled', 'pico_simulation_demo', 'pico_config', 'host', 'port', 'cert_file', 'key_file', 'recording_mode',
          'single_arm_enabled','recorder_enabled','command_enabled','vendor_namespace',
          'arm_receiver_node','servo_receiver_node','mid_receiver_node',
          'output', 'device_backend', 'description_enabled', 'tool_display_enabled', 'runtime_mode'}
EXECUTION = {'runtime_mode', 'namespace', 'profile', 'device_backend', 'run_id', 'output',
             'recording_mode', 'command_enabled', 'vendor_namespace', 'arm_receiver_node',
             'servo_receiver_node', 'mid_receiver_node'}
COMMON.update(('gripper_config', 'base_config'))
COMMON.add('parameters_config')
COMMON.add('execution_mode')
COMMON.add('physics_config')
EXECUTION.add('gripper_config')
EXECUTION.add('parameters_config')
EXECUTION.add('execution_mode')
TARGET_STREAM_LIMIT_DEFAULTS = {'trajectory_max_velocity': .25, 'trajectory_max_acceleration': .5,
                              'trajectory_max_jerk': 162.}
COMMON.update(TARGET_STREAM_LIMIT_DEFAULTS)
EXECUTION.update(TARGET_STREAM_LIMIT_DEFAULTS)
PATHS = {'profile', 'bimanual_config', 'robot_config', 'cert_file', 'key_file', 'output', 'pico_config', 'gripper_config', 'physics_config', 'base_config', 'parameters_config'}


def position_contract_for(tool_config):
    """Select position execution for the shared, configured robot geometry."""
    return tool_config.get('simulation_only') is False


def execution_backend(runtime_mode, backend='', execution_mode='position'):
    """Resolve the supported execution backend for recipes and launch assembly."""
    if execution_mode not in ('position', 'impedance'):
        raise ValueError('SNOWBOT_EXECUTION_MODE')
    if backend == '':
        backend = 'snowbot_vendor' if runtime_mode == 'real' else 'kinematic'
    supported = ('snowbot_vendor',) if runtime_mode == 'real' else ('kinematic', 'external_simulation')
    if backend not in supported or execution_mode == 'impedance' and backend != 'snowbot_vendor':
        raise ValueError(f'ROBOT_HARDWARE_BACKEND_NOT_IMPLEMENTED:{backend}:{execution_mode}')
    return backend


def target_stream_limits(values):
    """Startup dynamic ceilings; profile limits still apply."""
    result = {}
    for key, default in TARGET_STREAM_LIMIT_DEFAULTS.items():
        raw = values.get(key, default)
        try:
            value = float(raw) if type(raw) in (int, float, str) else float('nan')
        except (ValueError, OverflowError):
            value = float('nan')
        if not math.isfinite(value) or value <= 0:
            raise ValueError('SNOWBOT_TARGET_DYNAMIC_LIMIT:'+key)
        result[key] = value
    return result


def load_deployment(path, share):
    path, share = Path(path).resolve(), Path(share).resolve()
    data = json.loads(path.read_text())
    version = data.get('schema_version')
    if (not {'schema_version', 'robot_launch', 'arguments'} <= set(data) or
            set(data)-{'schema_version', 'robot_package', 'robot_launch', 'arguments'} or
            type(version) is not int or version not in (1, 2)):
        raise ValueError('TELEOP_DEPLOYMENT_SCHEMA')
    if data.get('robot_package', 'bindu_runtime') not in ('bindu_runtime', 'snowbot_bringup'):
        raise ValueError('TELEOP_DEPLOYMENT_PACKAGE')
    launch = data['robot_launch']
    # Add robot assemblies when they expose the same bounded teleop contract.
    execution_only = version == 2 and launch == 'snowbot_adapter.launch.py'
    if not execution_only and launch != ('snowbot_sim.launch.py' if version == 1 else 'robot_teleop.launch.py'):
        raise ValueError('TELEOP_DEPLOYMENT_ROBOT_UNSUPPORTED')
    args = data['arguments']
    if isinstance(args, dict) and 'position_protocol' in args:
        raise ValueError('SNOWBOT_POSITION_PROTOCOL_REMOVED: session_v3 is fixed; remove position_protocol')
    if isinstance(args, dict) and 'position_contract' in args:
        raise ValueError('SNOWBOT_POSITION_CONTRACT_REMOVED: selected by robot tool configuration; remove position_contract')
    if isinstance(args, dict) and 'target_stream_brake_lead_s' in args:
        raise ValueError('SNOWBOT_BRAKE_LEAD_MOVED: set execution.target_stream_brake_lead_s in parameters_config')
    allowed = EXECUTION if execution_only else (COMMON if version == 1 else COMMON-{'profile', 'bimanual_config'} | {'robot_config'})
    if not execution_only and version == 2 and data.get('robot_package') == 'snowbot_bringup':
        allowed |= {'vr_min_ground_clearance_m'}
    if not isinstance(args, dict) or set(args)-allowed:
        raise ValueError('TELEOP_DEPLOYMENT_ARGUMENT')
    configured_limits = {key: args[key] for key in TARGET_STREAM_LIMIT_DEFAULTS if key in args}
    if configured_limits:
        if args.get('runtime_mode') != 'real':
            raise ValueError('SNOWBOT_TARGET_LIMITS_REQUIRE_TARGET_STREAM')
        configured_limits = target_stream_limits(configured_limits)
    required = {'runtime_mode'} if execution_only else ({'profile', 'bimanual_config'} if version == 1 else {'robot_config'})
    if not required <= set(args):
        raise ValueError('TELEOP_DEPLOYMENT_MODEL_REQUIRED')
    if 'runtime_mode' in args and args['runtime_mode'] not in ('simulation', 'real'):
        raise ValueError('RUNTIME_MODE_INVALID')
    selected_mode = resolve_mode(args.get('runtime_mode', 'simulation'))
    backend = execution_backend(selected_mode, args.get('device_backend', ''), args.get('execution_mode', 'position'))
    if selected_mode == 'real' and not execution_only and (
            version!=2 or args.get('single_arm_enabled',True)):
        raise ValueError('REAL_REQUIRES_SNOWBOT_BIMANUAL_POSITION')
    if args.get('recorder_enabled',True) is False and args.get('recording_mode','compact')!='off':
        raise ValueError('RECORDER_DISABLED_REQUIRES_OFF')
    if args.get('tool_input_source', 'tool_pose') not in ('vr', 'tool_pose'):
        raise ValueError('TELEOP_DEPLOYMENT_INPUT')
    if args.get('physics_config') and (selected_mode!='simulation' or backend!='external_simulation'):
        raise ValueError('PHYSICS_REQUIRES_SIMULATION_POSITION_BACKEND')
    if args.get('pico_enabled', False) and args.get('tool_input_source') != 'vr':
        raise ValueError('PICO_REQUIRES_KINEMATIC_VR')
    if args.get('base_config') and (version != 2 or not args.get('pico_enabled') or
            not args.get('vr_enabled')):
        raise ValueError('BASE_REQUIRES_PICO_POSITION_VR')
    if 'pico_simulation_demo' in args and type(args['pico_simulation_demo']) is not bool:
        raise ValueError('TELEOP_DEPLOYMENT_BOOLEAN:pico_simulation_demo')
    if args.get('pico_simulation_demo',False) and (not args.get('pico_enabled',False) or
            selected_mode!='simulation' or backend!='kinematic'):
        raise ValueError('PICO_DEMO_REQUIRES_KINEMATIC_SIMULATION')
    if args.get('recording_mode', 'compact') not in ('off', 'compact', 'normal'):
        raise ValueError('TELEOP_DEPLOYMENT_RECORDING')
    result = {'runtime_mode': selected_mode, 'device_backend': backend} if execution_only else {
        'runtime_mode': selected_mode, 'device_backend': backend, 'tool_input_source': 'tool_pose', 'vr_enabled': 'false',
        'initialize_tool_pose': 'false'}
    if version == 2 and not execution_only:
        del result['initialize_tool_pose']
    for key, value in args.items():
        if key == 'device_backend':
            continue
        if key in configured_limits:
            result[key] = str(configured_limits[key])
            continue
        if key == 'vr_min_ground_clearance_m':
            if args.get('tool_input_source') != 'vr':
                raise ValueError('VR_GROUND_CLEARANCE_REQUIRES_VR')
            result[key] = str(vr_ground_clearance_m(value))
            continue
        if not isinstance(value, (str, bool, int)):
            raise ValueError('TELEOP_DEPLOYMENT_VALUE:'+key)
        if key.endswith('_enabled') and type(value) is not bool:
            raise ValueError('TELEOP_DEPLOYMENT_BOOLEAN:'+key)
        if key in PATHS and value:
            if not isinstance(value, str):
                raise ValueError('TELEOP_DEPLOYMENT_PATH:'+key)
            # Installed application resources are explicit; old @runtime stays readable.
            if value.startswith('package://'):
                value = str(resource_file(value))
            else:
                if value.startswith(('@runtime/config/robots/snowbot/', '@runtime/config/examples/snowbot/')):
                    # Legacy site recipes retain their spelling, with one maintained source.
                    value = str(resource_file('package://snowbot_bringup/'+value[9:]))
                    resolved = Path(value)
                else:
                    resolved = share/value[9:] if value.startswith('@runtime/') else path.parent/value
                value = str(resolved.resolve())
            if key != 'output' and not Path(value).is_file():
                raise ValueError('TELEOP_DEPLOYMENT_MISSING:'+key)
        result[key] = str(value).lower() if type(value) is bool else str(value)
    return launch, result


def configuration_snapshot(path, share, *, effective_arguments=None):
    """Resolve the application once and record effective inputs without ROS IO.

    TLS material is never opened here. Execution and device guards still
    validate the values independently at their respective trust boundaries.
    """
    from .robot_setup import RobotSetup
    launch, arguments = load_deployment(path, share)
    if effective_arguments is not None:
        arguments = dict(effective_arguments)
    files = {'deployment': Path(path).resolve()}
    for key in ('robot_config', 'profile', 'bimanual_config', 'pico_config', 'gripper_config', 'base_config', 'physics_config', 'parameters_config'):
        if arguments.get(key):
            files[key] = Path(arguments[key])
    if arguments.get('robot_config'):
        robot = RobotSetup.load(arguments['robot_config'])
        files.update(profile=robot.profile_path, tool=robot.tool_config,
                     urdf=robot.urdf, display_urdf=robot.display_urdf)
        files.update({'single_arm_'+side: value for side, value in robot.single_arm.items()})
    sources = {}
    for key, source in files.items():
        raw = source.read_bytes()
        entry = {'path': str(source), 'sha256': hashlib.sha256(raw).hexdigest()}
        if source.suffix == '.json':
            entry['values'] = json.loads(raw)
        sources[key] = entry
    fingerprint = hashlib.sha256(json.dumps(
        {'launch': launch, 'arguments': arguments,
         'files': {key: value['sha256'] for key, value in sources.items()}},
        sort_keys=True).encode()).hexdigest()
    return {'schema': 1, 'launch': launch,
            'package': json.loads(Path(path).read_text()).get('robot_package', 'bindu_runtime'),
            'arguments': arguments,
            'sources': sources, 'sha256': fingerprint}


def apply_execution_tracking(config, mode='position', *, trajectory_reference=False):
    """Select nominal tracking unless measured-task tracking is explicit."""
    if mode not in ('position', 'impedance'):
        raise ValueError('SNOWBOT_EXECUTION_MODE')
    if mode == 'position' and not trajectory_reference:
        return config
    if config.get('reference_kinematics') is not True:
        raise ValueError('NOMINAL_KINEMATICS_REQUIRED')
    selected = {**config, 'tracking_feedback': (config['tracking_feedback'] if
        mode == 'position' and config.get('tracking_feedback') in ('measured_task','measured_shared') else 'reference')}
    if mode == 'impedance':
        limits = config.get('impedance_reference_limits', {})
        if not isinstance(limits, dict) or set(limits)-{'max_reference_error','max_target_lead_error','joint_reference_error_limits'}:
            raise ValueError('IMPEDANCE_REFERENCE_LIMITS_CONFIG')
        selected.update(limits)
        hard = selected.get('max_reference_error', .15)
        inherit_lead = 'max_reference_error' in limits and 'max_target_lead_error' not in limits
        lead = (config.get('max_target_lead_error',config.get('max_reference_error',.15))
                if inherit_lead else selected.get('max_target_lead_error',hard))
        if (any(isinstance(v,bool) or not isinstance(v,(int,float)) or
                not math.isfinite(v) or v<=0 for v in (hard,lead))):
            raise ValueError('IMPEDANCE_REFERENCE_LIMITS_CONFIG')
        if inherit_lead:
            # A wider compliance envelope must not increase normal target advance.
            lead=min(lead,hard)
            selected['max_target_lead_error']=lead
        if lead>hard:
            raise ValueError('IMPEDANCE_REFERENCE_LIMITS_CONFIG')
        overrides=selected.get('joint_reference_error_limits',{})
        if (not isinstance(overrides,dict) or any(not isinstance(n,str) or not n or
                isinstance(v,bool) or not isinstance(v,(int,float)) or
                not math.isfinite(v) or v<lead for n,v in overrides.items())):
            raise ValueError('IMPEDANCE_REFERENCE_LIMITS_CONFIG')
    return selected
