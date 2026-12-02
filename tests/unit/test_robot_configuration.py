"""Robot selection and position protocol tests. Never opens a hardware endpoint."""
from bindu_contracts.resources import package_share
from tests.support.paths import ROOT
import copy
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import Mock, patch

from bindu_contracts.profile import Profile
from bindu_hardware.position_mapping import PositionMapping
from bindu_runtime.robot_setup import RobotSetup
from bindu_runtime.teleop_deployment import load_deployment

RUNTIME = ROOT/'src/integration/bindu_runtime'
CONFIG = RUNTIME/'config'
DESCRIPTION = ROOT/'src/hardware/bindu_description'
PACKAGES = {'bindu_runtime': RUNTIME, 'bindu_description': DESCRIPTION}


def fixture(folder, arms=7, waist=2, positive_limit=False):
    """Independent serial chains with configurable axis count; no robot names."""
    groups = ({'trunk': [f'spine{i}' for i in range(waist)]} if waist else {})
    groups.update(port=[f'a{i}' for i in range(arms)], starboard=[f'b{i}' for i in range(arms)])
    groups['camera'] = ['camera_pan']
    xml = ['<robot name="fixture"><link name="root"/>']
    limits = {}
    for group, names in groups.items():
        parent = f'spine{waist-1}_link' if waist and group in ('port', 'starboard') else 'root'
        for index, name in enumerate(names):
            axis = ('1 0 0', '0 1 0', '0 0 1')[index % 3]
            xyz = ('0 .3 0' if group == 'port' else '0 -.3 0') if index == 0 and group in ('port', 'starboard') else '.1 0 0'
            lo = .2 if positive_limit and name == 'camera_pan' else -1.
            limits[name] = [lo, 1.]
            xml.append(f'<link name="{name}_link"/><joint name="{name}" type="revolute">'
                       f'<parent link="{parent}"/><child link="{name}_link"/>'
                       f'<origin xyz="{xyz}"/><axis xyz="{axis}"/>'
                       f'<limit lower="{lo}" upper="1" velocity="1" effort="10"/></joint>')
            parent = name+'_link'
    xml.append('</robot>')
    (folder/'robot.urdf').write_text(''.join(xml))
    profile = {'name': 'fixture', 'groups': groups, 'limits': limits, 'max_speed': .4,
               'capabilities': ['joint_position']}
    (folder/'profile.json').write_text(json.dumps(profile))
    for side, group in [('left', 'port'), ('right', 'starboard')]:
        config = json.loads((package_share("snowbot_bringup")/f'config/examples/snowbot/teleop_snowbot_{side}.json').read_text())
        config['resource_group'] = group
        config['kinematics'].update(urdf='robot.urdf', joint_names=groups[group],
                                   ee_link=groups[group][-1]+'_link',
                                   locked_joints={n: max(0., limits[n][0]) for n in limits if n not in groups[group]})
        (folder/f'{side}.json').write_text(json.dumps(config))
    tool = json.loads((CONFIG/'robots/g1/bimanual_g1_sim.json').read_text())
    tool.update(urdf='robot.urdf', resource_groups=list(groups)[:-1],
                input_frame='root',
                left_frame=groups['port'][-1]+'_link', right_frame=groups['starboard'][-1]+'_link',
                flange_distance_range=[.2, 1.])
    (folder/'tool.json').write_text(json.dumps(tool))
    selection = {'schema_version': 1, 'robot_id': 'fixture',
                 'model': {'urdf': 'robot.urdf', 'display_urdf': 'robot.urdf', 'base_frame': 'root'},
                 'profile': 'profile.json', 'teleop': {'single_arm': {'left': 'left.json', 'right': 'right.json'},
                                                     'tool': 'tool.json'}, 'position_mapping': None}
    path = folder/'robot.json'; path.write_text(json.dumps(selection))
    return path


class RobotConfigurationTests(unittest.TestCase):
    def test_joint_only_and_base_only_run_with_only_their_own_devices(self):
        from bindu_execution.executor import Executor
        from bindu_runtime.device_assembly import assemble_devices

        selections = (
            ({'axis': ['hinge']}, {'hinge': [-1., 1.]}, 'joint_position',
             '<link name="tip"/><joint name="hinge" type="revolute"><parent link="root"/>'
             '<child link="tip"/><limit lower="-1" upper="1" velocity="1"/></joint>'),
            ({}, {}, 'base_velocity', ''),
        )
        for groups, limits, capability, joints_xml in selections:
            with self.subTest(capability=capability), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                profile = dict(name='minimal', groups=groups, limits=limits, capabilities=[capability])
                if groups:
                    profile['max_speed'] = .5
                (folder/'profile.json').write_text(json.dumps(profile))
                (folder/'model.urdf').write_text('<robot name="minimal"><link name="root"/>' + joints_xml + '</robot>')
                model = dict(urdf='model.urdf', display_urdf='model.urdf', base_frame='root')
                selection = dict(schema_version=1, robot_id='minimal', model=model, profile='profile.json')
                path = folder/'robot.json'
                path.write_text(json.dumps(selection))
                robot = RobotSetup.load(path)
                self.assertEqual(robot.single_arm_configs, {})
                self.assertIsNone(robot.position_mapping)
                selection['teleop'] = dict(single_arm={'left': 'absent.json'}, tool=None)
                path.write_text(json.dumps(selection))
                self.assertEqual(RobotSetup.load(path, load_teleop=False).profile.digest, robot.profile.digest)

                params = dict(hand_driver_provider='absent:Hand')
                params['base_driver_provider' if groups else 'joint_driver_provider'] = 'absent:Driver'
                if groups:
                    params['joint_driver_provider'] = 'absent:Default'
                    params['joint_group_providers'] = json.dumps(
                        {'axis': 'bindu_hardware.drivers.simulated_joints:SimJointDriver'})
                node = Mock(runtime_mode='simulation')
                node.declare_parameter.side_effect = lambda key, value, **kw: params.setdefault(key, value)
                node.get_parameter.side_effect = lambda key: SimpleNamespace(value=params[key])
                io, devices = assemble_devices(node, robot.profile)
                resources = ['axis'] if groups else ['base']
                engine = Executor(robot.profile, io)
                engine.acquire('example', resources, 1., 10.)
                self.assertEqual(set(devices), set(resources))
                self.assertEqual(set(io.feedback.source_stamps), set(resources))
                engine.halt(10.)
                engine.tick(10.01)
                self.assertFalse(io.stop_failures)
                self.assertIsNone(engine.stopping)
                if not groups:
                    profile['capabilities'].append('joint_position')
                    (folder/'profile.json').write_text(json.dumps(profile))
                    with self.assertRaisesRegex(ValueError, 'invalid joint groups'):
                        Profile.load(folder/'profile.json')

    def test_real_bimanual_deployment_uses_only_required_modules_without_recorder(self):
        from launch import LaunchContext
        from bindu_runtime.teleop_assembly import assemble
        launch,args=load_deployment(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_real_teleop.json',RUNTIME)
        robot=RobotSetup.load(args['robot_config'],PACKAGES)
        self.assertEqual(robot.profile.name,'snowbot_real_position')
        self.assertEqual(robot.single_arm,{})
        self.assertIs(json.loads(robot.tool_config.read_text())['simulation_only'],False)
        self.assertEqual((args['command_enabled'],args['recorder_enabled'],args['recording_mode']),('false','false','off'))
        context=LaunchContext();context.launch_configurations.update(args,run_id='real-test')
        with patch('bindu_runtime.teleop_assembly.RobotSetup') as loader, \
                patch('bindu_runtime.teleop_assembly.Node',side_effect=lambda **kw:kw):
            loader.load.return_value=robot;nodes=[a for a in assemble(context) if isinstance(a,dict)]
        self.assertEqual([a['executable'] for a in nodes],
                         ['snowbot_adapter','teleop_mode','teleop_tool','teleop_display','vr_input'])
        self.assertFalse(nodes[0]['parameters'][0]['command_enabled'])
        self.assertFalse(nodes[1]['parameters'][0]['require_recording'])
        self.assertFalse(nodes[2]['parameters'][0]['require_recording'])
        self.assertFalse(nodes[3]['condition'].evaluate(context))
        self.assertTrue(nodes[4]['condition'].evaluate(context))

    def test_real_position_input_cannot_actuate_unadapted_pico_operations(self):
        from bindu_interfaces.msg import VRInput, ToolPoseInput
        from bindu_runtime.bimanual_tool_node import BimanualToolNode
        node=SimpleNamespace(simulation=False,matches_mode=lambda _:True,frames={},input_source='tool_pose',busy=False,
                             axial_position_ready=lambda:False)
        for side in ('left','right'):
            msg=VRInput(side=side,mapping='pico_snowbot_v1',grip=1.,valid=True)
            BimanualToolNode.on_frame(node,msg)
            self.assertFalse(node.frames[side].stop)
            for key,value in (('mapping','v34'),('trigger',.7),('virtual_grip',True),('init',True),
                              ('buttons',1),('buttons',2),('buttons',4),('button_edges',[1,0,0]),('stop',True)):
                blocked=VRInput(side=side,mapping='pico_snowbot_v1',valid=True)
                setattr(blocked,key,value)
                BimanualToolNode.on_frame(node,blocked)
                self.assertTrue(node.frames[side].stop,(side,key,value))
        # Coalesced press/release must stop an active session, but historical
        # cumulative counters must not permanently block a fresh session.
        node.frames={};node.busy=True
        def raw(edges):return VRInput(side='left',source_id='pico',mapping='pico_snowbot_v1',button_edges=edges)
        BimanualToolNode.on_frame(node,raw([0]*8))
        BimanualToolNode.on_frame(node,raw([1,1]+[0]*6))
        self.assertTrue(node.frames['left'].stop)
        BimanualToolNode.on_frame(node,raw([1,1]+[0]*6))
        self.assertTrue(node.frames['left'].stop)
        node.busy=False
        BimanualToolNode.on_frame(node,raw([1,1]+[0]*6))
        self.assertFalse(node.frames['left'].stop)
        BimanualToolNode.on_tool_frame(node,ToolPoseInput(tight=False,valid=True))
        self.assertTrue(node.tool_frame.stop)
        node.simulation=True
        BimanualToolNode.on_frame(node,VRInput(side='right',mapping='pico_snowbot_v1',trigger=.7))
        self.assertFalse(node.frames['right'].stop)

    def test_real_assembly_rejects_simulation_geometry_and_pico_actuator_proxy(self):
        from launch import LaunchContext
        from bindu_runtime.teleop_assembly import assemble
        _,args=load_deployment(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_real_teleop.json',RUNTIME)
        for changes,code in (({'pico_enabled':'true'},'PICO_REQUIRES_SNOWBOT_KINEMATIC_VR'),
                             ({'robot_config':str(package_share("snowbot_bringup")/'config/examples/snowbot/robot_snowbot.json')},'CONFIG_RUNTIME_MODE_MISMATCH')):
            context=LaunchContext();context.launch_configurations.update({**args,**changes})
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,code):
                assemble(context)

    def test_missing_recorder_cannot_be_hidden_while_recording_is_requested(self):
        from launch import LaunchContext
        from bindu_runtime.teleop_assembly import assemble
        context=LaunchContext();context.launch_configurations.update(recorder_enabled='false',recording_mode='compact')
        with self.assertRaisesRegex(ValueError,'RECORDER_DISABLED_REQUIRES_OFF'):assemble(context)

    def test_existing_models_are_distinct(self):
        snow = RobotSetup.load(package_share("snowbot_bringup")/'config/examples/snowbot/robot_snowbot.json', PACKAGES)
        g1 = RobotSetup.load(CONFIG/'robots/g1/robot_g1_fixture.json', PACKAGES)
        self.assertEqual((len(snow.active_joints), len(snow.context_joints)), (16, 4))
        self.assertEqual((len(g1.active_joints), len(g1.context_joints)), (16, 4))
        self.assertNotEqual(snow.active_joints, g1.active_joints)

    def test_axis_counts_are_derived_and_native_qp_accepts_each_layout(self):
        from bindu_kinematics.bimanual import BimanualQP
        for arms, waist in [(6, 0), (7, 2), (7, 3)]:
            with self.subTest(arms=arms, waist=waist), tempfile.TemporaryDirectory() as tmp:
                robot = RobotSetup.load(fixture(Path(tmp), arms, waist))
                self.assertEqual(len(robot.active_joints), 2*arms+waist)
                self.assertEqual(robot.context_joints, ('camera_pan',))
                from bindu_contracts.teleoperation import load_tool_config
                config = load_tool_config(robot.tool_config); config['urdf'] = str(robot.urdf)
                qp = BimanualQP(config, robot.profile)
                try:
                    self.assertEqual(tuple(qp.names), robot.active_joints)
                    feedback = dict.fromkeys(robot.profile.limits, 0.)
                    target = qp.capture(feedback)
                    positions, _ = qp.solve(feedback, target, reference=[0.]*len(qp.names), dt=.01)
                    self.assertEqual(len(positions), len(robot.active_joints))
                    self.assertTrue(all(math.isfinite(v) for v in positions))
                finally:
                    qp.close()

    def test_positive_only_limits_and_simulated_initial_position(self):
        from bindu_runtime.device_assembly import assemble_devices

        for group in ('camera', 'hand'):
            with self.subTest(group=group), tempfile.TemporaryDirectory() as tmp:
                robot = RobotSetup.load(fixture(Path(tmp), positive_limit=True))
                if group == 'hand':
                    data = json.loads(robot.profile_path.read_text())
                    data['groups']['hand'] = data['groups'].pop('camera')
                    robot.profile_path.write_text(json.dumps(data))
                    robot = RobotSetup.load(robot.path)
                params = {}
                node = Mock()
                node.runtime_mode = 'simulation'
                node.declare_parameter.side_effect = lambda key, value, **kwargs: params.setdefault(key, value)
                node.get_parameter.side_effect = lambda key: Mock(value=params[key])
                io, _ = assemble_devices(node, robot.profile)
                feedback = io.read_feedback(1., .01)
                self.assertEqual(feedback.positions['camera_pan'], .2)

    def test_mismatched_limits_names_and_missing_context_are_rejected(self):
        for change, code in [('limit', 'LIMIT_EXCEEDS_MODEL'), ('name', 'PROFILE_LAYOUT'),
                             ('context', 'CONTEXT_LAYOUT'), ('frame', 'TOOL_MODEL')]:
            with self.subTest(change=change), tempfile.TemporaryDirectory() as tmp:
                path = fixture(Path(tmp))
                if change in ('limit', 'name'):
                    p = Path(tmp)/'profile.json'; data = json.loads(p.read_text())
                    if change == 'limit': data['limits']['a0'] = [-2., 1.]
                    else:
                        data['groups']['camera'] = ['wrong']; data['limits']['wrong'] = data['limits'].pop('camera_pan')
                elif change == 'context':
                    p = Path(tmp)/'left.json'; data = json.loads(p.read_text())
                    del data['kinematics']['locked_joints']['camera_pan']
                else:
                    p = Path(tmp)/'tool.json'; data = json.loads(p.read_text()); data['left_frame'] = 'missing'
                p.write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError, code): RobotSetup.load(path)

    def test_display_model_cannot_change_control_kinematics(self):
        for change in ('axis', 'origin', 'parent', 'type', 'extra_axis'):
            with self.subTest(change=change), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp); path = fixture(folder)
                tree = ET.parse(folder/'robot.urdf')
                joint = tree.getroot().find("joint[@name='a0']")
                if change == 'axis': joint.find('axis').set('xyz', '0 0 1')
                elif change == 'origin': joint.find('origin').set('xyz', '0 .9 0')
                elif change == 'parent': joint.find('parent').set('link', 'root')
                elif change == 'type': joint.set('type', 'prismatic')
                else:
                    ET.SubElement(tree.getroot(), 'link', name='extra')
                    extra = ET.SubElement(tree.getroot(), 'joint', name='extra_axis', type='revolute')
                    ET.SubElement(extra, 'parent', link='root'); ET.SubElement(extra, 'child', link='extra')
                    ET.SubElement(extra, 'limit', lower='-1', upper='1', velocity='1', effort='10')
                tree.write(folder/'display.urdf')
                raw = json.loads(path.read_text()); raw['model']['display_urdf'] = 'display.urdf'
                path.write_text(json.dumps(raw))
                with self.assertRaisesRegex(ValueError, 'ROBOT_DISPLAY_'):
                    RobotSetup.load(path)

    def test_tool_collision_model_must_match_selected_robot(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp); path = fixture(folder)
            (folder/'other.urdf').write_bytes((folder/'robot.urdf').read_bytes())
            tool_path = folder/'tool.json'; tool = json.loads(tool_path.read_text())
            tool.update(collision_scope='configured_tool_geometry', demo={'display_urdf': 'other.urdf'})
            tool_path.write_text(json.dumps(tool))
            with self.assertRaisesRegex(ValueError, 'ROBOT_TOOL_COLLISION_MODEL'):
                RobotSetup.load(path)

    def test_configuration_digest_changes_with_limits(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(Path(tmp)); before = RobotSetup.load(path)
            p = Path(tmp)/'profile.json'; data = json.loads(p.read_text()); data['max_speed'] = .2
            p.write_text(json.dumps(data))
            self.assertNotEqual(before.digest, RobotSetup.load(path).digest)

    def test_logging_off_keeps_required_health_publisher(self):
        from launch import LaunchContext
        from bindu_runtime.teleop_assembly import assemble
        robot = RobotSetup.load(package_share("snowbot_bringup")/'config/examples/snowbot/robot_snowbot.json', PACKAGES)
        context = LaunchContext()
        context.launch_configurations.update(robot_config=str(robot.path), side='left',
            device_backend='kinematic', tool_input_source='tool_pose', recording_mode='off',
            description_enabled='false')
        with patch('bindu_runtime.teleop_assembly.RobotSetup') as loader, \
                patch('bindu_runtime.teleop_assembly.Node', side_effect=lambda **kw: kw):
            loader.load.return_value = robot
            actions = assemble(context)
        recorder = [a for a in actions if isinstance(a, dict) and a['executable'] == 'recorder']
        self.assertEqual(len(recorder), 1)
        self.assertEqual(recorder[0]['parameters'][0]['recording_mode'].evaluate(context), 'off')

    def test_new_deployment_has_no_startup_pose(self):
        launch, args = load_deployment(CONFIG/'deployments/teleop_robot_deployment.json', RUNTIME)
        self.assertEqual(launch, 'robot_teleop.launch.py')
        self.assertEqual(Path(args['robot_config']), package_share("snowbot_bringup")/'config/examples/snowbot/robot_snowbot.json')
        self.assertNotIn('initialize_tool_pose', args)


class PositionMappingTests(unittest.TestCase):
    def setUp(self):
        self.config = {
            'schema_version': 1,
            'channels': ['wire_a', 'wire_b', 'held_a', 'held_b'],
            'joints': {
                joint: {'channel': channel, 'direction': direction, 'unit': 'rad', 'offset': 0.}
                for joint, channel, direction in (('joint_a', 'wire_a', 1), ('joint_b', 'wire_b', -1))
            },
            'hold_channels': ['held_a', 'held_b'],
        }
        self.mapping = PositionMapping(self.config, self.config['joints'])
        self.feedback = {n: .01*i for i, n in enumerate(self.config['channels'])}

    def test_whole_frame_round_trip_and_axis_sign(self):
        q = self.mapping.capture(dict(reversed(list(self.feedback.items()))))
        self.assertEqual(q['joint_b'], -self.feedback['wire_b'])
        self.assertEqual(self.mapping.encode(q), tuple(self.feedback.values()))
        q['joint_b'] = .5
        result = dict(zip(self.mapping.channels, self.mapping.encode(q)))
        self.assertEqual(result['wire_b'], -.5)
        self.assertEqual(len(result), 4)
        for n in self.mapping.hold_channels: self.assertEqual(result[n], self.feedback[n])

    def test_no_default_zero_or_old_capture_after_failure(self):
        q = self.mapping.decode(self.feedback)
        with self.assertRaisesRegex(ValueError, 'NOT_CAPTURED'): self.mapping.encode(q)
        self.mapping.capture(self.feedback)
        bad = dict(self.feedback); bad['wire_b'] = float('nan')
        with self.assertRaisesRegex(ValueError, 'FEEDBACK'): self.mapping.capture(bad)
        with self.assertRaisesRegex(ValueError, 'NOT_CAPTURED'): self.mapping.encode(q)

    def test_degrees_offsets_permutations_and_duplicate_destinations(self):
        cfg = copy.deepcopy(self.config); cfg['channels'].reverse()
        cfg['joints']['joint_a'].update(unit='deg', direction=-1, offset=10.)
        mapping = PositionMapping(cfg, cfg['joints']); q = mapping.capture(self.feedback)
        q['joint_a'] = math.pi/2
        encoded = dict(zip(mapping.channels, mapping.encode(q)))
        self.assertAlmostEqual(encoded['wire_a'], -80.)
        self.assertAlmostEqual(mapping.decode(encoded)['joint_a'], math.pi/2)
        cfg['joints']['joint_b']['channel'] = 'wire_a'
        with self.assertRaisesRegex(ValueError, 'COVERAGE'): PositionMapping(cfg, cfg['joints'])

    def test_calibration_overflow_invalidates_previous_capture(self):
        config = copy.deepcopy(self.config)
        config['joints']['joint_a']['offset'] = 1e308
        mapping = PositionMapping(config, config['joints'])
        feedback = dict(self.feedback); feedback['wire_a'] = 1e308
        positions = mapping.capture(feedback)
        feedback['wire_a'] = -1e308
        with self.assertRaisesRegex(ValueError, 'FEEDBACK'):
            mapping.decode(feedback)
        with self.assertRaisesRegex(ValueError, 'NOT_CAPTURED'):
            mapping.encode(positions)

    def test_incomplete_feedback_and_partial_targets_rejected(self):
        q = self.mapping.capture(self.feedback)
        incomplete = dict(self.feedback); incomplete.pop('held_b')
        with self.assertRaisesRegex(ValueError, 'FEEDBACK'): self.mapping.decode(incomplete)
        with self.assertRaisesRegex(ValueError, 'NOT_CAPTURED'): self.mapping.encode(q)
        q = self.mapping.capture(self.feedback); del q['joint_b']
        with self.assertRaisesRegex(ValueError, 'TARGET'): self.mapping.encode(q)


if __name__ == '__main__':
    unittest.main()
