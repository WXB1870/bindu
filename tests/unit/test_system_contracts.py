from tests.support.execution import ExecutionFixture
import json
import gzip
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch
from bindu_contracts.profile import Profile
from bindu_contracts.contracts import Motion, Observation
from bindu_hardware.drivers.simulated_joints import SimJointDriver, SynchronizedJointProgress
from bindu_hardware.drivers.simulated_hand import SimHandDriver
from bindu_hardware.drivers.simulated_base import SimBaseDriver
from bindu_hardware.robot_io.system import RobotIO
from bindu_tasks.scene import Scene
from bindu_execution.executor import Executor, Rejected
from bindu_execution.delegated_position import DelegatedPositionExecutor, PreparedReplay
from bindu_recording.recorder import AsyncRecorder


class SynchronizedProgressTests(unittest.TestCase):
    def devices(self):
        left=SimJointDriver(['l1','l2'],1.)
        right=SimJointDriver(['r1'],1.)
        progress=SynchronizedJointProgress([left,right],dict(l1=1.,l2=.5,r1=.25))
        left.write_positions(dict(l1=1.,l2=.1));right.write_positions(dict(r1=.5))
        return left,right,progress

    def test_unequal_distances_and_limits_use_one_progress(self):
        left,right,progress=self.devices()
        a=left.read(1.,.02);b=right.read(1.,.02)
        self.assertAlmostEqual(a.positions['l1'],a.positions['l2']/.1)
        self.assertAlmostEqual(a.positions['l1'],b.positions['r1']/.5)
        self.assertAlmostEqual(progress.progress,.01)
        self.assertLessEqual(abs(b.velocities['r1']),.25)

    def test_read_order_does_not_advance_the_vector_twice(self):
        left,right,_=self.devices()
        right.read(1.,.02);first=dict(left.positions)
        left.read(1.,.02);self.assertEqual(left.positions,first)
        left.read(1.02,.02);second=dict(right.positions)
        right.read(1.02,.02);self.assertEqual(right.positions,second)

    def test_retarget_and_stop_keep_actual_positions_and_feedback_loss_visible(self):
        left,right,_=self.devices();left.read(1.,.02);right.read(1.,.02)
        start=(left.positions['l1'],right.positions['r1'])
        left.write_positions(dict(l1=-.3,l2=.2));right.write_positions(dict(r1=.1))
        left.read(1.02,.02);right.read(1.02,.02)
        self.assertAlmostEqual((left.positions['l1']-start[0])/(-.3-start[0]),
                               (right.positions['r1']-start[1])/(.1-start[1]))
        left.inject_fault('feedback_loss');before_stamp=left.reading.stamp
        self.assertEqual(left.read(1.04,.02).stamp,before_stamp)
        self.assertEqual(right.read(1.04,.02).stamp,1.04)
        left.request_stop();right.request_stop();held=(dict(left.positions),dict(right.positions))
        left.read(1.06,.02);right.read(1.06,.02)
        self.assertEqual((left.positions,right.positions),held)
        self.assertTrue(all(v==0. for v in (*left.velocities.values(),*right.velocities.values())))

    def test_invalid_layout_or_speed_cannot_install_a_synchronizer(self):
        for speeds in ({'l1':1.},{'l1':float('nan'),'l2':1.},{'l1':-1.,'l2':1.}):
            with self.assertRaisesRegex(ValueError,'SYNCHRONIZED_JOINT'):
                SynchronizedJointProgress([SimJointDriver(['l1','l2'],1.)],speeds)


class Contracts(ExecutionFixture):

    def test_feedback_completion(self):
        self.e.submit(self.m,10.)
        self.drivers['arm'].max_speed = .4
        for i in range(1,51): self.e.tick(10+i/100)  # Actual tracking still lags.
        self.assertIsNotNone(self.e.active)
        for i in range(51,101): self.e.tick(10+i/100)
        self.assertEqual(self.e.results['cmd'].state,'SUCCEEDED')
        self.assertAlmostEqual(self.e.feedback.positions['a'],.3)

    def test_simulated_velocity_is_measured_and_goal_is_not_completed_while_moving(self):
        self.e.submit(self.m,10.)
        self.drivers['arm'].max_speed=.4
        for i in range(1,101):
            self.e.tick(10+i/100)
            velocity=self.e.feedback.joint_velocities.get('a')
            self.assertIsNotNone(velocity)
            if self.e.results['cmd'].state=='SUCCEEDED':
                self.assertLessEqual(abs(velocity),.01)
                break
        else:self.fail('goal was never confirmed')

    def test_unsent_initial_reference_is_empty_with_nonzero_measured_pose(self):
        self.assertFalse(self.io.reference_positions)
        self.drivers['arm'].positions.update(a=.4,b=.4)
        self.drivers['arm'].target.update(a=.4,b=.4)
        self.io.read_feedback(10.01,.01)
        self.assertEqual(self.io.last_feedback.positions['a'],.4)
        self.assertFalse(self.io.reference_positions)

    def test_mixed_simulated_and_real_feedback_is_rejected(self):
        for group in ('arm','hand'):
            original=self.drivers[group].read
            with self.subTest(group=group), patch.object(self.drivers[group],'read',
                    side_effect=lambda now,dt:replace(original(now,dt),simulated=False)):
                with self.assertRaisesRegex(RuntimeError,'FEEDBACK_ENVIRONMENT_MISMATCH'):
                    self.io.read_feedback(10.01,.01)

    def test_invalid_base_velocity_dimension_is_rejected(self):
        original=self.base.read
        for velocity in (None,(),(.1,),(.1,0.,0.)):
            with self.subTest(velocity=velocity), patch.object(self.base,'read',
                    side_effect=lambda now,dt:replace(original(now,dt),velocity=velocity)):
                with self.assertRaisesRegex(RuntimeError,'FEEDBACK_BASE_VELOCITY_LAYOUT'):
                    self.io.read_feedback(10.01,.01)

    def test_malformed_feedback_fails_as_device_error_instead_of_crashing(self):
        original=self.drivers['arm'].read
        for changes in ({'velocities':None},{'positions':None},{'positions':{'a':'bad','b':0.}}):
            with self.subTest(changes=changes), patch.object(self.drivers['arm'],'read',
                    side_effect=lambda now,dt:replace(original(now,dt),**changes)):
                with self.assertRaises(RuntimeError):self.io.read_feedback(10.01,.01)

    def test_exclusive_and_epoch_fencing(self):
        with self.assertRaisesRegex(Rejected,'BUSY'): self.e.acquire('other',['hand'],2.,10.)
        self.e.halt(10.,revoke=True)
        with self.assertRaisesRegex(Rejected,'BUSY'): self.e.acquire('new',['arm'],2.,10.)
        self.e.acquire('new',['arm'],2.,10.01)
        with self.assertRaisesRegex(Rejected,'INVALID_LEASE'): self.e.submit(self.m,10.01)

    def test_invalid_inputs(self):
        cases = [dict(names=('b','a')),dict(points=((float('nan'),0.),)),dict(points=((2.,0.),)),
                 dict(offsets=(0.,)),dict(offsets=(.01,)),dict(profile_hash='bad'),
                 dict(stamp=9.,valid_for=.5),dict(positions=(0.,0.)),dict(velocity=(.1,0.))]
        for changes in cases:
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                self.e.submit(replace(self.m,**changes),10.)

    def test_idempotent_retry_has_no_motion_or_time_side_effects(self):
        motion = replace(self.m, mode='joint_target', positions=(.3,.3), points=(), offsets=(), valid_for=.2)
        receipt = self.e.submit(motion, 10.)
        before = self.e.expires, self.e.last_stamp, self.e.revision, self.e.last_tick, len(self.e.events)
        self.assertEqual(self.e.submit(replace(motion), 10.15), receipt)
        self.assertEqual((self.e.expires, self.e.last_stamp, self.e.revision, self.e.last_tick, len(self.e.events)), before)
        for i in range(1, 50):
            self.e.tick(10+i/100)
        self.assertEqual(self.e.results[motion.command_id].code, 'COMMAND_TIMEOUT')
        self.assertEqual(self.e.submit(motion, 11.), receipt)
        with self.assertRaisesRegex(Rejected, 'COMMAND_ID_PAYLOAD_MISMATCH'):
            self.e.submit(replace(motion, valid_for=.4), 11.)

    def test_delegated_prepare_and_heartbeat_keep_the_original_receipt(self):
        io = self.io
        io.supports_prepared_replay, io.writable_groups, io.coupled_group_sets = True, {'arm'}, ()
        io.replay_timing = {'command_ttl_s': .3, 'start_lead_s': .02}
        io.prepare_replay = Mock()
        io.validate_motion = Mock()
        engine = DelegatedPositionExecutor(self.p, io)
        motion = replace(self.m, mode='prepared_entry', lease_id='', epoch=0, group='', schema_version=2,
                         resource_groups=('arm',), positions=(), observation_id='', expected_revision=engine.revision)
        prepared = PreparedReplay(0., (), '', 0, False, motion)
        receipt = engine.prepare_replay(motion, 10., prepared=prepared)
        self.assertEqual(engine.submit(motion, 11.), receipt)
        io.prepare_replay.assert_called_once()

        engine.lease_id, engine.epoch, engine.expires, engine.groups = 'owner', 2, 12., ('arm',)
        engine.replay = replace(engine.replay, lease_id=engine.lease_id, epoch=engine.epoch)
        heartbeat = replace(motion, mode='trajectory_heartbeat', lease_id='owner', epoch=2,
                            command_id='new-heartbeat', observation_id=motion.command_id,
                            offsets=(), points=(), expected_revision=engine.revision, valid_for=.2)
        receipt = engine.submit(heartbeat, 10.01)
        source = io.source_motion
        self.assertEqual(engine.submit(replace(heartbeat), 10.5), receipt)
        self.assertIs(io.source_motion, source)
        self.assertEqual(engine.expires, 12.)
        with self.assertRaisesRegex(Rejected, 'COMMAND_ID_PAYLOAD_MISMATCH'):
            engine.submit(replace(heartbeat, stamp=10.02), 10.02)
        self.assertEqual(io.validate_motion.call_count, 2)

    def test_online_expiry(self):
        m=replace(self.m,mode='joint_target',positions=(.3,.3),points=(),offsets=(),valid_for=.2)
        self.e.submit(m,10.)
        for i in range(1,22): self.e.tick(10+i/100)
        self.assertEqual(self.e.results['cmd'].state,'STOPPING')
        for i in range(22,100): self.e.tick(10+i/100)
        self.assertEqual(self.e.results['cmd'].code,'COMMAND_TIMEOUT')
        self.assertEqual(self.drivers['arm'].target,self.drivers['arm'].positions)
        self.assertFalse(self.io.reference_positions)

    def test_future_wait(self):
        m=replace(self.m,mode='joint_target',stamp=10.04,positions=(.3,.3),points=(),offsets=())
        self.e.submit(m,10.)
        self.e.tick(10.02)
        self.assertEqual(self.drivers['arm'].target['a'],0.)
        self.e.tick(10.05)
        self.assertGreater(self.drivers['arm'].target['a'],0.)
        self.assertLess(self.drivers['arm'].target['a'],.3)

    def test_replacement(self):
        receipt = self.e.submit(self.m,10.)
        replacement = replace(self.m,command_id='cmd2')
        self.e.submit(replacement,10.)
        self.assertEqual(self.e.results['cmd'].state,'SUPERSEDED')
        self.assertEqual(self.e.submit(self.m,10.), receipt)
        self.assertIs(self.e.active, replacement)

    def test_online_continuation_does_not_stop_devices(self):
        target = replace(self.m, mode='joint_target', positions=(.3,.3), points=(), offsets=())
        self.e.submit(target,10.)
        with patch.object(self.io, 'stop', wraps=self.io.stop) as stop:
            for i in range(1,11):
                self.e.submit(replace(target, command_id='next'+str(i), stamp=10.+i*.01), 10.+i*.01)
            stop.assert_not_called()
            self.e.halt(10.11,revoke=True)
            stop.assert_not_called()
            self.assertTrue(self.e.stopping)
            for i in range(12,101): self.e.tick(10+i/100)
            stop.assert_called_once()

    def test_same_resource_transition_is_continuous_and_other_resource_requires_stop(self):
        target = replace(self.m, mode='joint_target', positions=(.3,.3), points=(), offsets=())
        self.e.submit(target,10.)
        with patch.object(self.io, 'stop', wraps=self.io.stop) as stop:
            self.e.submit(replace(target,command_id='other-task',task_id='other'),10.)
            with self.assertRaisesRegex(Rejected,'TRANSITION_REQUIRES_STOP'):
                self.e.submit(replace(target,command_id='other-group',group='hand',names=('f',),positions=(.2,)),10.)
            stop.assert_not_called()

    def test_lease_expiry(self):
        self.e.submit(replace(self.m,mode='joint_target',positions=(.3,.3),points=(),offsets=(),valid_for=5.),10.)
        for i in range(1,202): self.e.tick(10+i/100)
        self.assertEqual(self.e.results['cmd'].code,'LEASE_EXPIRED')
        self.assertFalse(self.e.lease_id)

    def test_clock_reset(self):
        self.e.submit(self.m,10.)
        self.e.tick(9.)
        self.assertEqual(self.e.results['cmd'].code,'CLOCK_RESET')
        self.assertFalse(self.e.lease_id)

    def test_feedback_loss(self):
        self.e.submit(self.m,10.)
        self.drivers['hand'].inject_fault('feedback_loss')
        self.e.tick(10.3)
        self.assertEqual(self.e.results['cmd'].code,'FEEDBACK_STALE')
        self.assertFalse(self.e.lease_id)

    def test_backend_reject(self):
        self.e.submit(self.m,10.)
        self.drivers['arm'].inject_fault('reject')
        self.e.tick(10.01)
        self.assertEqual(self.e.results['cmd'].code,'DEVICE_COMMAND_REJECTED')

    def test_base_path(self):
        m=replace(self.m,mode='base_velocity',group='base',names=(),offsets=(),points=(),velocity=(.2,0.),duration=.3)
        self.e.submit(m,10.)
        for i in range(1,51): self.e.tick(10+i/100)
        self.assertEqual(self.e.results['cmd'].state,'SUCCEEDED')
        self.assertGreater(self.e.feedback.base_x,.04)
        self.assertEqual(self.e.feedback.base_velocity,(0.,0.))

    def test_scene_evidence(self):
        s=Scene()
        with self.assertRaisesRegex(ValueError,'INVALID_OBSERVATION'):
            s.accept(Observation('obs','drink',8.,'map',(0.,0.,1.),True),10.)
        s.accept(Observation('obs','drink',10.,'map',(0.,0.,1.),True),10.)
        with self.assertRaisesRegex(ValueError,'GRASP_NOT_CONFIRMED'):
            s.confirm_grasp('drink',{'f':0.},['f'],[.5])
        s.confirm_grasp('drink',{'f':.5},['f'],[.5])
        self.assertEqual(s.held_object,'drink')

    def test_recording(self):
        w=AsyncRecorder(self.path/'run',{'simulated':True},mode='normal')
        for i in range(100): self.assertTrue(w.submit({'n':i}))
        w.close()
        summary=json.loads((self.path/'run/summary.json').read_text())
        self.assertTrue(summary['writer_complete'])
        self.assertEqual(summary['written'],100)
        with gzip.open(self.path/'run/episode.jsonl.gz','rt') as stream:
            self.assertEqual([json.loads(line) for line in stream], [{'n':i} for i in range(100)])

    def test_recorder_compact_preserves_commands_and_faults(self):
        w=AsyncRecorder(self.path/'compact',{})
        self.assertEqual(w.mode,'compact')
        for i in range(100):
            for kind,data in [('feedback',{'state':'RUNNING','code':'OK'}),('vr_input',{'valid':True}),
                              ('reference',{'command_id':str(i)}),
                              ('event',{'state':'TELEOP_IK_RESULT','code':'{"code":"OK"}'})]:
                w.submit({'kind':kind,'received_at':i*.01,'data':data})
        w.submit({'kind':'feedback','received_at':.995,'data':{'state':'FAILED','code':'STOP_FAILED'}})
        w.submit({'kind':'event','received_at':.995,'data':{'state':'TELEOP_IK_RESULT','code':'{"code":"IK_RESIDUAL"}'}})
        w.close()
        with gzip.open(self.path/'compact/episode.jsonl.gz','rt') as stream:
            records=[json.loads(line) for line in stream]
        self.assertEqual(sum(r['kind']=='reference' for r in records),100)
        self.assertLess(sum(r['kind']=='vr_input' for r in records),12)
        self.assertGreater(sum(r['kind']=='vr_input' for r in records),8)
        self.assertTrue(any(r['data'].get('code')=='STOP_FAILED' for r in records))
        self.assertEqual([r['data']['code'] for r in records if r['kind']=='event'],['{"code":"IK_RESIDUAL"}'])
        summary=json.loads((self.path/'compact/summary.json').read_text())
        self.assertEqual(summary['written']+summary['sampled_out'],402)
        self.assertTrue(summary['writer_complete']);self.assertEqual(summary['dropped'],0)

    def test_recorder_off_has_no_files_or_worker(self):
        w=AsyncRecorder(self.path/'off',{},mode='off')
        self.assertTrue(w.submit({'n':1}));w.close()
        self.assertIsNone(w.worker);self.assertFalse(w.directory.exists())
        self.assertEqual(w.queue.qsize(),0);self.assertEqual(w.written,0)

    def test_recorder_rejects_unknown_mode(self):
        with self.assertRaisesRegex(ValueError,'INVALID_RECORDING_MODE'):
            AsyncRecorder(self.path/'bad',{},mode='quite')
        self.assertFalse((self.path/'bad').exists())

    def test_recorder_bounded(self):
        with patch('bindu_recording.recorder.Thread.start'):
            w=AsyncRecorder(self.path/'bounded',{},capacity=1)
        self.assertTrue(w.submit({'n':1}))
        self.assertFalse(w.submit({'n':2}))
        self.assertEqual(w.queue.qsize(),1)
        self.assertEqual(w.dropped,1)

    def test_recorder_invalid_data_fails(self):
        w=AsyncRecorder(self.path/'invalid',{})
        w.submit({'n':float('nan')})
        w.close()
        self.assertEqual(w.error,'ValueError')
        self.assertFalse(json.loads((self.path/'invalid/summary.json').read_text())['writer_complete'])


    def test_hand_driver_can_be_replaced_alone(self):
        replacement = SimJointDriver(['f'], .1)
        drivers = {**self.drivers, 'hand': replacement}
        io = RobotIO(self.p, drivers, self.base)
        io.write_joints({'f': .5})
        for i in range(1,11): io.read_feedback(10+i*.01, .01)
        self.assertAlmostEqual(io.last_feedback.positions['f'], .01)
        self.assertEqual(self.drivers['arm'].target, {'a': 0., 'b': 0.})
        self.assertEqual(self.base.velocity, (0., 0.))

    def test_route_rejects_incomplete_mixed_device_write(self):
        with self.assertRaisesRegex(RuntimeError, 'JOINT_ROUTE_MISMATCH'):
            self.io.write_joints({'a': .2, 'f': .2})
        self.assertEqual(self.drivers['arm'].target['a'], 0.)
        self.assertEqual(self.drivers['hand'].target['f'], 0.)

    def test_multi_resource_single_timeline_and_partial_failure(self):
        target = replace(self.m, mode='joint_target', schema_version=2, group='',
                         resource_groups=('arm', 'hand'), names=('a', 'b', 'f'),
                         positions=(.3, .2, .1), points=(), offsets=())
        self.e.submit(target, 10.)
        self.e.tick(10.01)
        self.assertGreater(self.drivers['arm'].target['a'], 0.)
        self.assertGreater(self.drivers['hand'].target['f'], 0.)
        with self.assertRaisesRegex(Rejected, 'JOINT_LAYOUT_MISMATCH'):
            self.e.submit(replace(target, command_id='bad', names=('f', 'a', 'b')), 10.01)
        self.drivers['hand'].inject_fault('reject')
        self.e.tick(10.02)
        self.assertIn('PARTIAL_WRITE:hand', self.e.results['cmd'].code)
        self.assertFalse(self.e.lease_id)
        self.assertEqual(self.drivers['arm'].target, self.drivers['arm'].positions)
        self.assertFalse(self.io.reference_positions)

    def test_multi_resource_rejects_duplicate_and_unowned_groups(self):
        target = replace(self.m, schema_version=2, group='', resource_groups=('arm','arm'))
        with self.assertRaisesRegex(Rejected, 'RESOURCE_NOT_OWNED'):
            self.e.submit(target, 10.)
        with self.assertRaisesRegex(Rejected, 'RESOURCE_NOT_OWNED'):
            self.e.submit(replace(target, resource_groups=('arm','missing')), 10.)

    def test_one_stale_device_cannot_be_hidden(self):
        self.io.read_feedback(10., .01)
        self.drivers['hand'].inject_fault('feedback_loss')
        feedback = self.io.read_feedback(10.5, .01)
        self.assertEqual(feedback.stamp, 10.)
        self.assertEqual(self.io.feedback.source_stamps, {'arm': 10.5, 'hand': 10., 'base': 10.5})

    def test_stop_failure_still_stops_other_devices(self):
        self.io.write_base((.2, 0.))
        self.io.write_joints({'f': .5})
        with patch.object(self.drivers['arm'], 'request_stop', side_effect=RuntimeError('offline')):
            self.e.halt(10., revoke=True)
        self.assertEqual(self.io.stop_failures, ('arm',))
        self.assertEqual(self.base.velocity, (0., 0.))
        self.assertEqual(self.drivers['hand'].target, self.drivers['hand'].positions)
        self.assertFalse(self.e.lease_id)

    def test_bad_feedback_revokes_command(self):
        self.e.submit(self.m, 10.)
        self.drivers['hand'].positions['f'] = float('nan')
        self.drivers['hand'].target['f'] = float('nan')
        self.e.tick(10.01)
        self.assertEqual(self.e.results['cmd'].code, 'DEVICE_FEEDBACK_ERROR')
        self.assertFalse(self.e.lease_id)

if __name__=='__main__': unittest.main()
