"""Run the production execute coroutine with actual sessions/reference/executor.

Only ROS messages/services, callback scheduling and validated solver candidates
are replaced by in-memory transport. This does not validate QP math, DDS or a
physical device. No ROS module is imported or publisher constructed.
"""
import ast
from copy import copy
import asyncio
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace as S
import unittest
from unittest.mock import Mock

import numpy as np
from bindu_contracts.contracts import Motion
from bindu_contracts.profile import Profile
from bindu_contracts.teleoperation import VRFrame, reference_tracking_budget, joint_reference_limits
from bindu_execution.executor import Executor, Rejected
from bindu_contracts.runtime_mode import command_mode
from bindu_hardware.drivers.simulated_joints import SimJointDriver
from bindu_hardware.drivers.simulated_base import SimBaseDriver
from bindu_hardware.robot_io.system import RobotIO
from bindu_teleoperation.bimanual_session import AcceptedReference, BimanualSession, ToolPoseSession, ToolPause
from bindu_teleoperation.independent_session import IndependentArmsSession
from bindu_runtime.stop_evidence import stop_feedback_matches
from bindu_runtime.execution_client import wait_for
from bindu_runtime.session_operation import LeaseRejection, SessionResult


SOURCE = Path(__file__).resolve().parents[2]/'src/integration/bindu_runtime/bindu_runtime/tool_session.py'


class Rig:
    def __init__(self, *, ack_delay=.02, reject=False, drop=False, input_gap=False,
                 transition=None, delivery_gap=None, send_failure=False, state_delay=0.,
                 duplicate_window=0., solve_errors=(),control_step=.02,steady_step=.02,
                 after_error=None,candidate_step=.001):
        self.clock = 10.
        self.steady=10.
        self.control_step,self.steady_step=control_step,steady_step
        self.after_error,self.error_injected=after_error,False
        self.candidate_step=candidate_step
        self.step = 0
        self.ack_delay, self.reject, self.drop = ack_delay, reject, drop
        self.input_gap, self.transition = input_gap, transition
        self.delivery_gap=delivery_gap
        self.send_failure=send_failure
        self.state_delay,self.state_history=state_delay,[]
        self.duplicate_window,self.frozen_frames=duplicate_window,None
        self.solve_errors=iter(solve_errors)
        self.solve_attempts=[]
        self.clutch=0
        self.futures=[]
        self.transitioned = False
        self.receipts, self.commands, self.references, self.events = [], [], [], []
        self.releases = 0
        self.profile = Profile('memory', {'waist':['w'],'left_arm':['l'],'right_arm':['r']},
            {n:(-1.,1.) for n in ('w','l','r')}, .5, ('joint_position',), 'memory',stop_timeout=.3)
        drivers = {g:SimJointDriver(names,.5) for g,names in self.profile.groups.items()}
        self.io = RobotIO(self.profile,drivers,SimBaseDriver())
        self.engine = Executor(self.profile,self.io,steady=lambda:self.steady)
        # Use the actual service handlers as well as the actual executor.
        source=Path(__file__).resolve().parents[2]/'src/integration/bindu_runtime/bindu_runtime/execution_node.py'
        tree = ast.parse(source.read_text())
        decoder = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'decode_motion')
        protocol = ast.parse(source.with_name('execution_protocol.py').read_text())
        wire_decoder = next(n for n in protocol.body if getattr(n, 'name', '') == 'decode_motion')
        wire_decoder.name = 'decode_wire_motion'
        definition=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='ExecutionNode')
        handlers=[n for n in definition.body if getattr(n,'name','') in ('lease','control','decode_motion','accept','submit')]
        service_namespace=dict(time=S(monotonic=lambda:self.steady,thread_time=lambda:0.),Motion=Motion,Rejected=Rejected,command_mode=command_mode,
                               seconds=lambda x:x,stamp=lambda x:x,copy=copy)
        module=ast.Module(body=[wire_decoder, decoder, ast.ClassDef(name='Services',bases=[],keywords=[],
                         body=handlers,decorator_list=[])],type_ignores=[])
        exec(compile(ast.fix_missing_locations(module),str(source),'exec'),service_namespace)
        self.services=services=service_namespace['Services']()
        services.engine,services.robot_io,services.profile=self.engine,self.io,self.profile
        services.now=lambda:self.clock
        services.runtime_mode,services.closing='simulation',False
        services.accepted_pub=S(publish=Mock())
        services.event=lambda *args:None
        rig = self
        class Reference(AcceptedReference):
            def __init__(self,*args,**kwargs):
                super().__init__(*args,**kwargs)
                self.commits = []
                self.captures = []
                rig.references.append(self)
            def capture(self,*args):
                super().capture(*args)
                self.captures.append((self.positions,self.sampled_at))
            def accept(self,*args):
                super().accept(*args)
                self.commits.append((rig.clock,self.positions,self.sampled_at))
        tree = ast.parse(SOURCE.read_text())
        node = next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='ToolSession')
        follow = ast.parse(SOURCE.with_name('tool_follow.py').read_text())
        execute = next(n for n in follow.body if getattr(n, 'name', '') == 'run_session')
        execute.name = 'execute'
        node.body = [n for n in node.body if getattr(n, 'name', '') != 'execute'] + [execute]
        names = {'execute','solution_report_due','start','check','startup_input_ready','wait','begin_stop','stop','stop_pending','execution_revision','cleanup_event'}
        methods = [n for n in node.body if getattr(n,'name','') in names]
        namespace = dict(time=S(monotonic=lambda:self.steady),json=json,math=__import__('math'),
            __name__='bindu_runtime.bimanual_tool_node',__package__='bindu_runtime',
            reference_tracking_budget=reference_tracking_budget,
            stop_feedback_matches=stop_feedback_matches, wait_for=wait_for,
            LeaseRejection=LeaseRejection, SessionResult=SessionResult,
            joint_reference_limits=joint_reference_limits,
            WORKER_POLL_PERIOD=next(ast.literal_eval(n.value) for n in tree.body
                if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and
                    t.id=='WORKER_POLL_PERIOD' for t in n.targets)),
            seconds=lambda x:x if isinstance(x,(int,float)) else x.sec+x.nanosec*1e-9,stamp=lambda x:x,MODE_STATE_MAX_AGE=.5,
            AcceptedReference=Reference,BimanualSession=BimanualSession,
            ToolPoseSession=ToolPoseSession,IndependentArmsSession=IndependentArmsSession,ToolPause=ToolPause,
            MotionCommand=self.motion_command,SubmitMotion=S(Request=lambda **kw:S(**kw)),
            Lease=S(Request=lambda **kw:S(**kw)),ControlExecution=S(Request=lambda **kw:S(**kw)),
            joints_at_rest=lambda joints,names,tol:all(abs(v)<=tol for v in joints.velocity))
        module = ast.Module(body=[ast.ClassDef(name='Production',bases=[],keywords=[],
            body=methods,decorator_list=[])],type_ignores=[])
        exec(compile(ast.fix_missing_locations(module),str(SOURCE),'exec'),namespace)
        self.node = node = namespace['Production']()
        node.profile,node.simulation,node.runtime_mode=self.profile,True,'simulation'
        node.groups,node.names=tuple(self.profile.groups),('w','l','r')
        node.cfg=dict(input_max_age=.25,feedback_max_age=.2,command_max_age=.2,
            engage_seconds=.02,position_scale=1.,operator_yaw_rad=0.,max_integration_interval=.1,
            integration_max_sample_gap=.25,collision_scope='configured_tool_geometry',
            left_frame='left',left_to_tool=np.eye(4).ravel().tolist())
        node.input_source,node.require_recording='vr',False
        node.independent_enabled=True
        node.trajectory_reference=False
        node.detailed_diagnostics=True
        node.next_solution_report=0.
        node.worker_error=''
        node.worker=S(ready=True,busy=False,diagnostic=None,submit=self.solve)
        node.frames={}
        node.frame_arrivals={}
        node.mode_state=S(mode='bimanual_tool',phase='READY',generation=1,
            stamp=self.clock,changed_at=9.,profile_hash=self.profile.digest)
        node.grasp_continuation=None
        node.pause_control=ToolPause()
        node.busy=True
        node.stop_unconfirmed=False
        node.execution_instance_id=''
        node.execution_epoch=0
        node.stop_evidence=None
        node.cancel_requested=False
        node.event=lambda *args:self.events.append(args)
        node.now=lambda:self.clock
        node.pause=self.pause
        node.lease_client=S(call_async=self.lease)
        node.control_client=S(call_async=self.hold)
        node.submit_client=S(call_async=self.submit)
        self.task_id,self.duration,self.feedback='transaction',.9,Mock()
        for client in (node.lease_client,node.control_client,node.submit_client):
            client.service_is_ready=lambda:True
        self.update()
        node.busy=False
        assert node.start(self.task_id, node.mode_state.mode, self.duration)

    def frame(self,seq,grip,*,source='headset',stamp=None,clutch=0):
        poses=[np.eye(4),np.eye(4)];poses[1][1,3]=.4
        return {side:VRFrame(source,seq,self.clock if stamp is None else stamp,side,
            tuple(poses[i].ravel()),grip,clutch_seq=clutch)
            for i,side in enumerate(('left','right'))}

    def update(self):
        self.engine.tick(self.clock)
        fb=self.engine.feedback
        event=self.engine.events[-1] if self.engine.events else S(state='IDLE',code='',command_id='')
        if self.engine.stopping:
            motion,code=self.engine.stopping
            event=S(state='STOPPING',code=code,command_id=motion.command_id if motion else '')
        elif self.engine.active:
            event=S(state='RUNNING',code='OK',command_id=self.engine.active.command_id)
        state=S(stamp=self.clock,instance_id='executor',profile_hash=self.profile.digest,simulated=True,
            feedback_stamp=fb.stamp,lease_epoch=self.engine.epoch,lease_active=bool(self.engine.lease_id),
            revision=self.engine.revision,state=event.state,code=event.code,command_id=event.command_id,
            reference=S(name=list(self.engine.reference_names)),stop_failures=list(self.io.stop_failures),
            joints=S(name=list(fb.positions),position=list(fb.positions.values()),
                     velocity=[fb.joint_velocities[n] for n in fb.positions]))
        self.state_history.append((self.clock,state))
        self.node.state=next((s for t,s in reversed(self.state_history)
                              if t<=self.clock-self.state_delay),state)
        self.node.mode_state.stamp=self.clock
        if not (self.input_gap and self.commands):
            self.node.frames=(self.frozen_frames if self.frozen_frames and
                              self.clock<=self.commands[0].stamp+self.duplicate_window
                              else self.frame(self.step,0. if self.step<2 else 1.))
        if self.commands and self.transition=='regrip':
            elapsed=self.clock-self.commands[0].stamp
            released=.06<=elapsed<.22
            if elapsed>=.06:self.clutch=1
            self.node.frames=self.frame(self.step,0. if released else 1.,clutch=self.clutch)
            if elapsed>=.06:
                # Move both hands while released, then engage at that new pose.
                for side,frame in self.node.frames.items():
                    pose=np.array(frame.pose).reshape(4,4);pose[0,3]+=.2
                    self.node.frames[side]=replace(frame,pose=tuple(pose.ravel()))

        self.node.frame_arrivals={side:(frame,self.steady) for side,frame in self.node.frames.items()}

    def done(self,value):
        future=asyncio.get_running_loop().create_future();future.set_result(value)
        return future

    @staticmethod
    def motion_command(**kw):
        defaults=dict(velocity=S(linear=S(x=0.,y=0.,z=0.),angular=S(x=0.,y=0.,z=0.)),
                      points=[],duration=0.)
        defaults.update(kw)
        return S(**defaults)

    def lease(self,request):
        if request.operation=='release':self.releases+=1
        reply=self.services.lease(request,S())
        self.update()
        return self.done(reply)

    def hold(self,request):
        reply=self.services.control(request,S())
        self.update()
        return self.done(reply)

    def solve(self,operation,token,feedback,target,**kwargs):
        if operation=='capture':
            value=(np.array([np.eye(4),np.eye(4)]) if kwargs.get('grasp_mode','').startswith('independent:')
                   else np.eye(4))
        else:
            error=next(self.solve_errors,None)
            self.solve_attempts.append((self.clock,token,self.node.frames['left'].seq,
                                        kwargs['reference'],kwargs['dt'],error))
            if error:
                self.node.worker_result=('error',token,error)
                return True
            # Deterministic already-validated candidate. Reference and execution
            # integration below are actual production code, not solver models.
            value=(tuple(q+self.candidate_step for q in kwargs['reference']),(1.,0.,1.))
        self.node.worker_result=('result',token,value)
        return True

    def submit(self,request):
        c=request.command
        self.commands.append(c)
        if self.frozen_frames is None:self.frozen_frames=dict(self.node.frames)
        if self.send_failure:raise RuntimeError('INJECTED_TRANSPORT_FAILURE')
        reply=(S(accepted=False,code='INJECTED_REJECTION',revision=self.engine.revision)
               if self.reject else self.services.submit(request,S()))
        future=asyncio.get_running_loop().create_future()
        self.futures.append(future)
        if not self.drop:
            self.receipts.append((self.clock+self.ack_delay,future,reply))
        return future

    async def pause(self):
        self.clock=round(self.clock+self.control_step,9);self.step+=1
        self.steady+=self.steady_step
        if self.commands and self.delivery_gap is not None:
            self.clock+=self.delivery_gap
            self.steady+=self.delivery_gap
            self.delivery_gap=None
        self.update()
        for at,future,reply in list(self.receipts):
            if self.clock>=at and not future.done():future.set_result(reply)
        if self.commands and self.transition and not self.transitioned:
            first_at=self.commands[0].stamp
            if self.clock>=first_at+self.ack_delay:
                self.transitioned=True
                if self.transition=='reconnect':self.node.frames=self.frame(self.step,1.,source='new-headset')
                elif self.transition=='release':self.node.frames=self.frame(self.step,0.,clutch=1)
                elif self.transition=='restart':self.node.state.instance_id='restarted-executor'
                elif self.transition=='unordered':self.node.frames=self.frame(self.step,1.,stamp=first_at-.01)
                elif self.transition=='cancel':self.node.cancel_requested=True
                elif self.transition in ('one_arm_offline','stale_and_restart'):
                    self.node.frames['right']=replace(self.node.frames['right'],stamp=first_at-.3)
                    if self.transition=='stale_and_restart':self.node.state.instance_id='new-executor'
        if (self.after_error and not self.error_injected and self.node.worker_result and
                self.node.worker_result[0]=='error'):
            self.error_injected=True
            if self.after_error=='freeze_control_clock':self.control_step=0.
            elif self.after_error=='release':self.node.frames=self.frame(self.step,0.,clutch=1)
            elif self.after_error=='reconnect':self.node.frames=self.frame(self.step,1.,source='other')
            elif self.after_error=='one_arm_offline':self.node.state.missing_feedback_groups=['right_arm']
            elif self.after_error=='nan':self.node.state.joints.position[0]=float('nan')
            elif self.after_error=='limit':self.node.state.joints.position[0]=1.1
            elif self.after_error=='stop_fault':self.node.state.stop_failures=['injected']
            elif self.after_error=='old_epoch':self.node.state.lease_epoch+=2
        await asyncio.sleep(0)

    async def run(self):
        return await self.node.execute(self.task_id, self.duration, feedback=self.feedback)


class BimanualTransactions(unittest.IsolatedAsyncioTestCase):

    async def test_construction_failure_releases_busy_without_dispatch(self):
        for field, value, code in (
            ('vr_tool_mapping', 'invalid', 'VR_TOOL_MAPPING_CONFIG'),
            ('max_integration_interval', 0., 'BIMANUAL_INTEGRATION_INTERVAL_CONFIG'),
        ):
            with self.subTest(field=field):
                rig = Rig()
                node = rig.node
                original = node.cfg.copy()
                node.cfg[field] = value
                lease_client = node.lease_client.call_async
                node.lease_client.call_async = Mock(wraps=lease_client)
                result = await rig.run()
                self.assertEqual(result.code, code)
                self.assertFalse(node.busy)
                self.assertEqual(node.phase, 'inactive')
                self.assertFalse(node.stop_unconfirmed)
                node.lease_client.call_async.assert_not_called()
                node.cfg = original
                self.assertTrue(node.start(rig.task_id, node.mode_state.mode, rig.duration))
                self.assertTrue((await rig.run()).success)

    def test_transport_retry_returns_the_original_receipt_once(self):
        rig = Rig()
        lease_id, epoch = rig.engine.acquire('client', list(rig.profile.groups), 2., rig.clock)
        msg = rig.motion_command(
            command_id='retry', lease_id=lease_id, epoch=epoch, profile_hash=rig.profile.digest,
            task_id='client', observation_id='', mode='joint_target', resource_group='',
            resource_groups=list(rig.profile.groups), stamp=10., valid_for=.1,
            joint_names=['w','l','r'], positions=[.01,.01,.01], schema_version=2,
            rigid_reference=False, runtime_mode='', expected_revision=rig.engine.revision,
        )
        request = S(command=msg)
        first = rig.services.submit(request, S())
        self.assertTrue(first.accepted)
        engine = rig.engine
        engine.halt(10., revoke=True)
        rig.clock = 11.
        retry = rig.services.submit(request, S())
        self.assertEqual(vars(retry), vars(first))
        self.assertEqual(msg.runtime_mode, '')
        rig.services.accepted_pub.publish.assert_called_once()
        msg.positions = [.02,.02,.02]
        conflict = rig.services.submit(request, S())
        self.assertEqual((conflict.accepted, conflict.code), (False, 'COMMAND_ID_PAYLOAD_MISMATCH'))

    async def test_routine_telemetry_is_sampled_without_reducing_accepted_targets(self):
        rig = Rig(control_step=.005, steady_step=.005)
        rig.node.detailed_diagnostics = False
        rig.node.next_solution_report = 0.
        result = await rig.run()
        self.assertTrue(result.success, result.code)
        reports = [event for event in rig.events if event[0] == 'BIMANUAL_QP_RESULT']
        self.assertGreater(len(rig.commands), len(reports))
        self.assertLessEqual(rig.feedback.call_count, 15)

    async def test_vr_admission_waits_for_pair_without_control_authority(self):
        for outcome in ('arrives','timeout','stop','cancel'):
            with self.subTest(outcome=outcome):
                rig=Rig()
                original_update=rig.update
                baseline_epoch=rig.engine.epoch
                def update():
                    original_update()
                    if rig.step<2 or outcome!='arrives':
                        del rig.node.frames['right']
                        self.assertFalse(rig.engine.lease_id)
                        if outcome=='stop' and rig.step:
                            rig.node.frames['left']=replace(rig.node.frames['left'],stop=True)
                        if outcome=='cancel' and rig.step:
                            rig.node.cancel_requested=True
                    elif rig.step<5:
                        rig.node.frames=rig.frame(rig.step,0.)
                rig.update=update
                update()
                rig.node.busy=False
                self.assertTrue(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration))
                rig.node.lease_client.call_async=Mock(wraps=rig.lease)
                rig.node.control_client.call_async=Mock(wraps=rig.hold)
                result=await rig.run()
                if outcome=='arrives':
                    self.assertTrue(result.success,result.code)
                    self.assertTrue(rig.commands)
                else:
                    self.assertIsNotNone(result.lease_rejection, result.code)
                    proof=vars(result.lease_rejection)
                    self.assertEqual(proof,dict(instance_id='executor',epoch=baseline_epoch,
                        profile_hash=rig.profile.digest,reason=dict(timeout='BIMANUAL_START_INPUT_TIMEOUT',
                        stop='VR_STOP',cancel='CANCELED')[outcome]))
                    self.assertEqual(rig.engine.epoch,baseline_epoch)
                    self.assertFalse(rig.commands)
                    rig.node.lease_client.call_async.assert_not_called()
                    rig.node.control_client.call_async.assert_not_called()
                    self.assertEqual(result.code,proof['reason'])
                    self.assertFalse(rig.node.stop_unconfirmed)
                    self.assertEqual(result.stop_evidence['epoch'],baseline_epoch)
                    self.assertFalse(result.stop_evidence['lease_active'])
                    self.assertFalse(any(e[0]=='BIMANUAL_CLEANUP_FAILED' for e in rig.events))
                    rig.update=original_update
                    rig.update()
                    self.assertTrue(rig.node.start(rig.task_id,rig.node.mode_state.mode,rig.duration))
                    restarted=await rig.run()
                    self.assertTrue(restarted.success,restarted.code)

    async def test_prelease_exit_requires_fresh_rest_from_the_original_scope(self):
        for fault in ('instance','epoch','stale','moving'):
            with self.subTest(fault=fault):
                rig=Rig();original_update=rig.update;baseline_epoch=rig.engine.epoch
                def update():
                    original_update()
                    del rig.node.frames['right']
                    if not rig.step:return
                    rig.node.cancel_requested=True
                    if fault=='instance':rig.node.state.instance_id='replacement'
                    elif fault=='epoch':rig.node.state.lease_epoch=baseline_epoch+1
                    elif fault=='stale':rig.node.state.feedback_stamp=9.
                    else:rig.node.state.joints.velocity=[.1]*len(rig.node.names)
                rig.update=update;update()
                result=await rig.run()
                self.assertTrue(rig.node.stop_unconfirmed)
                self.assertIn('STOP_UNCONFIRMED',result.code)
                self.assertIsNone(result.stop_evidence)
                self.assertEqual(rig.engine.epoch,baseline_epoch)
                self.assertFalse(rig.commands)
                self.assertFalse(any(e[0]=='BIMANUAL_CLEANUP_FAILED' for e in rig.events))

    async def test_restart_waits_for_new_pair_instead_of_consuming_old_stop_projection(self):
        rig=Rig();original=rig.update
        def update():
            original()
            if rig.step<2:
                rig.node.frames={side:replace(f,stamp=9.9,stop=True)
                                 for side,f in rig.node.frames.items()}
            elif rig.step<4:
                rig.node.frames={side:replace(f,grip=0.) for side,f in rig.node.frames.items()}
        rig.update=update;update()
        result=await rig.run()
        self.assertNotEqual(result.code,'VR_PAIR_INVALID')
        self.assertTrue(rig.commands)
        self.assertTrue(all(c.stamp>10. for c in rig.commands))

    async def test_new_stop_projection_still_rejects_without_motion(self):
        rig=Rig();original=rig.update
        def update():
            original()
            rig.node.frames={side:replace(f,stop=True) for side,f in rig.node.frames.items()}
        rig.update=update;update()
        result=await rig.run()
        self.assertIsNotNone(result.lease_rejection)
        self.assertEqual(result.lease_rejection.reason,'VR_STOP')
        self.assertEqual(result.accepted_commands,0)
        self.assertFalse(rig.commands)

    async def test_replacement_before_final_stop_cannot_confirm_old_execution(self):
        rig=Rig()
        original_engine,original_update=rig.engine,rig.update
        replaced=False
        def update():
            nonlocal replaced
            if rig.commands and not replaced:
                replaced=True
                drivers={g:SimJointDriver(names,.5) for g,names in rig.profile.groups.items()}
                rig.io=RobotIO(rig.profile,drivers,SimBaseDriver())
                rig.engine=Executor(rig.profile,rig.io,steady=lambda:rig.steady)
                rig.engine.acquire('other',list(rig.profile.groups),2.,rig.clock)
                rig.engine.halt(rig.clock,revoke=True)
                rig.services.engine,rig.services.robot_io=rig.engine,rig.io
            original_update()
            if replaced:rig.node.state.instance_id='replacement'
        rig.update=update
        result=await rig.run()
        self.assertIn('STOP_UNCONFIRMED',result.code)
        self.assertTrue(rig.node.stop_unconfirmed)
        self.assertIsNotNone(original_engine.active)
        diagnostic=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_STOP_UNCONFIRMED'))
        self.assertEqual(diagnostic['requested_instance_id'],'executor')
        self.assertEqual(diagnostic['observed_instance_id'],'replacement')

    async def test_lost_release_reply_latches_across_idle_restart_and_late_ack(self):
        rig=Rig()
        original_lease=rig.lease
        lost=[]
        def lease(request):
            completed=original_lease(request)
            if request.operation=='release':
                future=asyncio.get_running_loop().create_future()
                lost.append((future,completed.result()))
                return future
            return completed
        rig.node.lease_client.call_async=lease
        result=await rig.run()
        self.assertIn('STOP_UNCONFIRMED',result.code)
        self.assertFalse(rig.node.busy)
        self.assertTrue(rig.node.stop_unconfirmed)
        count=len(rig.commands)
        for identity in ('executor','replacement'):
            rig.update()
            rig.node.state.instance_id=identity
            self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)
            with self.assertRaisesRegex(RuntimeError,'STOP_UNCONFIRMED'):
                rig.node.check(require_input=False)
        lost[0][0].set_result(lost[0][1])
        rig.update()
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)
        self.assertEqual(len(rig.commands),count)

    async def test_grasp_rejection_logs_quantitative_evidence_and_can_reengage_after_stop(self):
        rig=Rig(solve_errors=['BIMANUAL_MEASURED_GRASP_ERROR'])
        original_solve=rig.solve
        diagnostic=dict(code='BIMANUAL_MEASURED_GRASP_ERROR',stage='measured_grasp_points',
            position_error_m=.010024,rotation_error_rad=.0,position_limit_m=.01,rotation_limit_rad=.02)
        def solve(operation,token,*args,**kw):
            submitted=original_solve(operation,token,*args,**kw)
            if rig.node.worker_result and rig.node.worker_result[0]=='error':
                rig.node.worker.diagnostic=(token,dict(scale=1.,constraint=diagnostic,timing=None))
            return submitted
        rig.node.worker.submit=solve
        result=await rig.run()
        self.assertEqual(result.code,'BIMANUAL_MEASURED_GRASP_ERROR')
        self.assertFalse(rig.node.stop_unconfirmed)
        event=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_WORK_REJECTED'))
        self.assertEqual(event['constraint'],diagnostic)
        self.assertFalse(any(e[0]=='BIMANUAL_SOLVE_DEFERRED' for e in rig.events))
        self.assertFalse(rig.engine.lease_id)
        rig.step=0;rig.update()
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),True)
        rig.duration=.3
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        self.assertEqual(rig.releases,2)

    async def test_confirmed_stop_allows_explicit_new_action_without_restart(self):
        rig=Rig()
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        self.assertFalse(rig.node.stop_unconfirmed)
        rig.step=0;rig.update()
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),True)
        rig.duration=.3
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        self.assertEqual(len(rig.references),2)
        self.assertEqual(rig.releases,2)

    async def test_acquire_timeout_settles_exact_late_grant_before_release(self):
        rig=Rig()
        original_lease=rig.lease
        def lease(request):
            completed=original_lease(request)
            if request.operation=='acquire':
                future=asyncio.get_running_loop().create_future()
                rig.receipts.append((rig.clock+.8,future,completed.result()))
                return future
            return completed
        rig.node.lease_client.call_async=lease
        result=await rig.run()
        self.assertEqual(result.code,'BIMANUAL_SERVICE_TIMEOUT')
        self.assertEqual(rig.commands,[])
        self.assertEqual(rig.releases,1)
        self.assertFalse(rig.node.stop_unconfirmed)
        self.assertFalse(rig.engine.lease_id)

    async def test_unknown_acquire_latches_even_after_lease_auto_expires_to_idle(self):
        rig=Rig()
        original_lease=rig.lease
        pending=[]
        def lease(request):
            completed=original_lease(request)
            if request.operation=='acquire':
                future=asyncio.get_running_loop().create_future()
                pending.append((future,completed.result()))
                return future
            return completed
        rig.node.lease_client.call_async=lease
        result=await rig.run()
        self.assertEqual(result.code,'BIMANUAL_SERVICE_TIMEOUT:STOP_UNCONFIRMED')
        self.assertEqual(rig.commands,[])
        while rig.engine.lease_id:await rig.pause()
        # Expiry alone cannot settle an unknown RPC.
        self.assertTrue(rig.node.stop_unconfirmed)
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)
        self.assertTrue(any(e[0]=='BIMANUAL_LEASE_UNCONFIRMED' for e in rig.events))
        self.assertFalse(pending[0][0].cancelled())
        pending[0][0].set_result(pending[0][1])
        rig.update()
        self.assertTrue(rig.node.stop_unconfirmed)
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)

    async def test_deferral_end_diagnostic_failure_cannot_prevent_release(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED']*100)
        rig.duration=.12
        original_event=rig.node.event
        def event(name,*args):
            if name=='BIMANUAL_SOLVE_DEFERRED_END':
                raise RuntimeError('INJECTED_DEFERRAL_LOG_FAILURE')
            original_event(name,*args)
        rig.node.event=event
        result=await rig.run()
        self.assertFalse(result.success,result.code)
        self.assertIn('INJECTED_DEFERRAL_LOG_FAILURE',result.code)
        self.assertEqual(rig.releases,1)
        self.assertFalse(rig.engine.lease_id)
        self.assertFalse(rig.node.busy)
        self.assertTrue(any(e[0]=='BIMANUAL_DIAGNOSTIC_FAILED' for e in rig.events))

    async def test_unconfirmed_stop_diagnostic_failure_cannot_skip_latch_or_finish(self):
        for logger_fails in (False,True):
            with self.subTest(logger_fails=logger_fails):
                rig=Rig()
                original_lease,original_event=rig.lease,rig.node.event
                logger=Mock()
                if logger_fails:logger.warning.side_effect=RuntimeError('LOGGER_UNAVAILABLE')
                rig.node.get_logger=lambda:logger
                def lease(request):
                    completed=original_lease(request)
                    return (asyncio.get_running_loop().create_future()
                            if request.operation=='release' else completed)
                def event(name,*args):
                    if name=='BIMANUAL_STOP_UNCONFIRMED':
                        raise RuntimeError('INJECTED_STOP_LOG_FAILURE')
                    original_event(name,*args)
                rig.node.event=event
                rig.node.lease_client.call_async=lease
                result=await rig.run()
                self.assertIn('STOP_UNCONFIRMED',result.code)
                self.assertTrue(rig.node.stop_unconfirmed)
                self.assertFalse(rig.node.busy)
                self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)
                self.assertIn('BIMANUAL_STOP_UNCONFIRMED',rig.node.diagnostic_error)
                self.assertIn('INJECTED_STOP_LOG_FAILURE',rig.node.diagnostic_error)
                logger.warning.assert_called_once()

    async def test_runtime_diagnostic_failure_ends_control_before_another_command(self):
        rig=Rig()
        original_event=rig.node.event
        def event(name,*args):
            if name=='BIMANUAL_QP_RESULT':
                raise ValueError('INJECTED_RUNTIME_LOG_FAILURE')
            original_event(name,*args)
        rig.node.event=event
        result=await rig.run()
        self.assertEqual(result.code,'INJECTED_RUNTIME_LOG_FAILURE')
        self.assertEqual(len(rig.commands),1)
        self.assertEqual(rig.releases,1)
        self.assertFalse(rig.engine.lease_id)
        self.assertIsNone(rig.engine.active)
        self.assertFalse(rig.node.busy)

    async def test_non_runtime_service_errors_cannot_bypass_unknown_stop_latch(self):
        for operation in ('acquire','release'):
            for failure in ('dispatch','future'):
                with self.subTest(operation=operation,failure=failure):
                    rig=Rig()
                    original_lease=rig.lease
                    def lease(request):
                        completed=original_lease(request)
                        if request.operation!=operation:return completed
                        error=ValueError('INJECTED_'+operation.upper()+'_FAILURE')
                        if failure=='dispatch':raise error
                        future=asyncio.get_running_loop().create_future()
                        future.set_exception(error)
                        return future
                    rig.node.lease_client.call_async=lease
                    result=await rig.run()
                    self.assertIn('STOP_UNCONFIRMED',result.code)
                    self.assertTrue(rig.node.stop_unconfirmed)
                    self.assertFalse(rig.node.busy)
                    self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)

    async def test_ended_diagnostic_failure_cannot_leave_action_busy(self):
        rig=Rig()
        original_event=rig.node.event
        logger=Mock()
        rig.node.get_logger=lambda:logger
        def event(name,*args):
            if name=='BIMANUAL_ENDED':raise RuntimeError('INJECTED_ENDED_LOG_FAILURE')
            original_event(name,*args)
        rig.node.event=event
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        self.assertFalse(rig.node.busy)
        self.assertFalse(rig.engine.lease_id)
        self.assertIn('INJECTED_ENDED_LOG_FAILURE',rig.node.diagnostic_error)
        logger.warning.assert_called_once()

    async def test_release_dispatch_failure_latches_and_preserves_first_cause(self):
        rig=Rig()
        original_lease=rig.lease
        def lease(request):
            completed=original_lease(request)
            if request.operation=='release':
                raise RuntimeError('INJECTED_RELEASE_TRANSPORT_FAILURE')
            return completed
        rig.node.lease_client.call_async=lease
        result=await rig.run()
        self.assertIn('STOP_UNCONFIRMED',result.code)
        self.assertTrue(rig.node.stop_unconfirmed)
        self.assertFalse(rig.node.busy)
        diagnostic=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_STOP_UNCONFIRMED'))
        self.assertEqual(diagnostic['reason'],'INJECTED_RELEASE_TRANSPORT_FAILURE')
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)

    async def test_acquire_dispatch_error_cannot_claim_stopped(self):
        rig=Rig()
        original_lease=rig.lease
        def lease(request):
            original_lease(request)
            raise RuntimeError('INJECTED_ACQUIRE_TRANSPORT_FAILURE')
        rig.node.lease_client.call_async=lease
        result=await rig.run()
        self.assertEqual(result.code,'INJECTED_ACQUIRE_TRANSPORT_FAILURE:STOP_UNCONFIRMED')
        self.assertEqual(rig.commands,[])
        self.assertTrue(rig.node.stop_unconfirmed)
        self.assertEqual(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration),False)

    async def test_replaced_instance_during_acquire_never_bootstraps_or_confirms(self):
        rig=Rig()
        original_lease,original_update=rig.lease,rig.update
        def lease(request):
            completed=original_lease(request)
            if request.operation=='acquire':
                future=asyncio.get_running_loop().create_future()
                rig.receipts.append((rig.clock+.02,future,completed.result()))
                return future
            return completed
        def update():
            original_update()
            rig.node.state.instance_id='replacement'
        rig.node.lease_client.call_async=lease
        rig.update=update
        result=await rig.run()
        self.assertIn('STOP_UNCONFIRMED',result.code)
        self.assertTrue(result.code.startswith('BIMANUAL_EXECUTION_REVISION_UNAVAILABLE'))
        self.assertEqual(rig.commands,[])
        self.assertTrue(rig.node.stop_unconfirmed)

    async def test_tool_capture_passes_confirmed_hold_without_copying_measured_offset(self):
        rig=Rig();rig.node.trajectory_reference=True
        held=(.01,.02,.03);captures=[]
        async def held_reference(lease,revision):return held
        rig.node.held_reference=held_reference
        original=rig.solve
        def solve(operation,token,feedback,target,**kwargs):
            if operation=='capture':captures.append((dict(feedback),kwargs['reference']))
            return original(operation,token,feedback,target,**kwargs)
        rig.node.worker.submit=solve
        # End after capture to isolate handoff from simulated servo telemetry.
        original_pause=rig.pause
        async def pause():
            await original_pause()
            if any(e[0]=='BIMANUAL_CAPTURED' for e in rig.events):rig.node.cancel_requested=True
        rig.node.pause=pause
        await rig.run()
        self.assertEqual(captures[0][1],held)
        self.assertNotEqual(tuple(captures[0][0][n] for n in rig.node.names),held)
        event=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_CAPTURED'))
        self.assertEqual(event['capture_basis'],'confirmed_hold')
        self.assertEqual(tuple(event['capture_reference'].values()),held)

    async def test_release_regrip_uses_new_baselines_without_process_restart(self):
        rig=Rig(transition='regrip')
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        captures=[json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_CAPTURED']
        self.assertEqual(len(captures),2)
        self.assertGreater(np.linalg.norm(np.array(captures[1]['controller_pose'])-
                                         np.array(captures[0]['controller_pose'])),.1)
        second=captures[1]
        attempts=[a for a in rig.solve_attempts if a[0]>=second['capture_completed_at']]
        np.testing.assert_allclose(attempts[0][3],list(second['capture_reference'].values()))
        self.assertEqual(len(rig.references),1)
        self.assertTrue(all(c.stamp<rig.commands[0].stamp+.06 or
                            c.stamp>=rig.commands[0].stamp+.22 for c in rig.commands))

    def recorded_result_rig(self, *, latest=.11581088392599603, repeat=False):
        # vr_ee242416e7b7, 19:22:43, R6 after subtracting the prior
        # accepted reference 0.18571220548287848 from all three positions.
        rig=Rig(control_step=.04,steady_step=.04)
        rig.profile=replace(rig.profile,max_speed=1.)
        rig.node.profile=rig.engine.profile=rig.services.profile=rig.profile
        original_update,original_solve=rig.update,rig.solve
        def update():
            original_update()
            if rig.references and rig.references[0].captures and not rig.commands:
                sample=(latest if rig.node.worker_result and rig.solve_attempts else
                        .08549080579145929)
                rig.node.state.joints.position[rig.node.state.joints.name.index('r')]=sample
        def solve(operation,token,feedback,target,**kwargs):
            rig.candidate_step=(-.03450919420854035 if repeat or not rig.solve_attempts else .001)
            return original_solve(operation,token,feedback,target,**kwargs)
        rig.update=update;rig.node.worker.submit=solve
        return rig

    async def test_recorded_feedback_change_discards_candidate_before_submit_and_reference_commit(self):
        rig=self.recorded_result_rig()
        result=await rig.run()
        first,second=rig.solve_attempts[:2]
        self.assertFalse(any(c.command_id.endswith('_'+str(first[1])) for c in rig.commands))
        self.assertEqual(first[3],second[3])
        self.assertGreater(second[2],first[2])
        self.assertEqual(len(rig.references[0].captures),1)
        deferred=[json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED']
        self.assertEqual(deferred[0]['code'],'BIMANUAL_RESULT_FEEDBACK_CHANGED')
        self.assertGreater(deferred[0]['admission']['candidate_lead_rad'],.15)
        self.assertLess(deferred[0]['admission']['reference_lead_rad'],.15)
        self.assertTrue(result.success,result.code)
        self.assertTrue(rig.commands)

    async def test_executed_reference_distinguishes_recorded_braking_gap_from_tracking_failure(self):
        rig=Rig();rig.node.trajectory_reference=True
        async def held_reference(lease,revision):return (0.,0.,0.)
        rig.node.held_reference=held_reference
        original_update=rig.update
        samples=[]
        original_solve=rig.solve
        def update():
            original_update()
            s=rig.node.state
            at=rig.clock-.001
            s.reference=S(name=list(rig.node.names),position=[0.,0.,.154 if rig.commands else 0.],
                header=S(stamp=S(sec=int(at),nanosec=round((at-int(at))*1e9))))
            if rig.commands:
                s.joints.position[s.joints.name.index('r')]=.155
            if len(rig.commands)>=2:rig.node.cancel_requested=True
        def solve(operation,token,feedback,target,**kwargs):
            if operation=='solve':samples.append(kwargs.get('execution_reference'))
            return original_solve(operation,token,feedback,target,**kwargs)
        rig.update=update;rig.node.worker.submit=solve
        result=await rig.run()
        self.assertTrue(rig.commands,result.code)
        self.assertIsNone(samples[0])  # First solve uses the confirmed hold bootstrap.
        self.assertEqual(samples[1],(0.,0.,.154))
        self.assertAlmostEqual(rig.commands[0].positions[-1],.001)
        diagnostic=json.loads([e[1] for e in rig.events if e[0]=='BIMANUAL_QP_RESULT'][-1])
        self.assertEqual(diagnostic['admission']['reference_basis'],'executed')
        self.assertGreater(diagnostic['admission']['target_lead_rad'],.15)
        self.assertLess(diagnostic['admission']['reference_lead_rad'],.15)

    async def test_named_arm_compliance_preserves_shared_joint_guard_at_admission(self):
        for axis,offset,allowed in ((2,.20,True),(0,.16,False),(2,.27,False)):
            with self.subTest(axis=axis):
                rig=Rig();rig.node.trajectory_reference=True
                rig.node.cfg['joint_reference_error_limits']={'l':.25,'r':.25}
                async def held_reference(lease,revision):return (0.,0.,0.)
                rig.node.held_reference=held_reference
                original_update=rig.update
                def update():
                    original_update()
                    at=rig.clock-.001;positions=[0.,0.,0.]
                    if rig.commands:positions[axis]=offset
                    rig.node.state.reference=S(name=list(rig.node.names),position=positions,
                        header=S(stamp=S(sec=int(at),nanosec=round((at-int(at))*1e9))))
                    if len(rig.commands)>=2:rig.node.cancel_requested=True
                rig.update=update
                result=await rig.run()
                if allowed:
                    self.assertGreaterEqual(len(rig.commands),2,result.code)
                    diagnostic=json.loads([e[1] for e in rig.events if e[0]=='BIMANUAL_QP_RESULT'][-1])['admission']
                    self.assertEqual(diagnostic['joint_hard_limits_rad'],{'w':.15,'l':.25,'r':.25})
                    self.assertAlmostEqual(diagnostic['reserve_rad'],.12)
                else:
                    self.assertEqual(len(rig.commands),1,result.code)
                    self.assertIn('REFERENCE_TRACKING_ERROR',result.code)

    def empty_bootstrap_rig(self, mode='bimanual_tool', mask=3, *, publish_after_first=True):
        rig=Rig();rig.node.trajectory_reference=True;rig.node.mode_state.mode=mode
        async def held_reference(lease,revision):return (0.,0.,0.)
        rig.node.held_reference=held_reference
        original_update=rig.update
        def update():
            original_update()
            if mode=='independent_arms':
                rig.node.frames={side:replace(f,grip=f.grip if mask&(1<<i) else 0.)
                                 for i,(side,f) in enumerate(rig.node.frames.items())}
            at=rig.clock-.001
            sample=rig.engine.reference if rig.commands and publish_after_first else None
            rig.node.state.reference=S(name=list(rig.engine.reference_names) if sample else [],
                position=list(sample.q) if sample else [],
                header=S(stamp=S(sec=int(at),nanosec=round((at-int(at))*1e9))))
            if len(rig.commands)>=2:rig.node.cancel_requested=True
        rig.update=update
        return rig

    async def test_empty_reference_bootstraps_single_dual_and_coupled_then_requires_real_samples(self):
        for mode,mask in (('independent_arms',1),('independent_arms',2),
                          ('independent_arms',3),('bimanual_tool',3)):
            with self.subTest(mode=mode,mask=mask):
                rig=self.empty_bootstrap_rig(mode,mask)
                result=await rig.run()
                self.assertGreaterEqual(len(rig.commands),2,result.code)
                diagnostics=[json.loads(e[1])['admission'] for e in rig.events if e[0]=='BIMANUAL_QP_RESULT']
                self.assertEqual(diagnostics[0]['reference_basis'],'accepted_target')
                self.assertEqual(diagnostics[1]['reference_basis'],'executed')
                self.assertFalse(rig.engine.lease_id)

    async def test_missing_reference_after_first_acceptance_cannot_authorize_a_second_target(self):
        rig=self.empty_bootstrap_rig(publish_after_first=False)
        rig.node.cfg['integration_max_sample_gap']=.1
        result=await rig.run()
        self.assertEqual(len(rig.commands),1,result.code)
        self.assertIn('SNOWBOT_TRAJECTORY_REFERENCE_UNAVAILABLE',result.code)

    async def test_short_reference_delay_discards_candidate_and_resumes_on_fresh_sample(self):
        for accepted_before_delay in (0,1):
            with self.subTest(accepted_before_delay=accepted_before_delay):
                rig=self.empty_bootstrap_rig()
                rig.node.cfg.update(input_max_age=.5,feedback_max_age=.2,command_max_age=.8,integration_max_sample_gap=.5)
                solve,update=rig.solve,rig.update
                delayed_until=None
                def delay_reference():
                    if delayed_until is not None and rig.clock<delayed_until:
                        at=rig.clock-.3
                        rig.node.state.reference.header.stamp=S(sec=int(at),nanosec=round((at-int(at))*1e9))
                def delayed_solve(operation,*args,**kwargs):
                    nonlocal delayed_until
                    result=solve(operation,*args,**kwargs)
                    if operation=='solve' and len(rig.commands)>=accepted_before_delay and delayed_until is None:
                        delayed_until=rig.clock+(.4 if accepted_before_delay==0 else .2)
                        delay_reference()
                    return result
                def delayed_update():
                    update()
                    delay_reference()
                rig.node.worker.submit=delayed_solve
                rig.update=delayed_update
                result=await rig.run()
                self.assertGreaterEqual(len(rig.commands),2,result.code)
                self.assertGreaterEqual(len(rig.solve_attempts),2)
                self.assertGreaterEqual(rig.clock,delayed_until)
                self.assertFalse(rig.engine.lease_id)
                if accepted_before_delay:
                    waits=[json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_REFERENCE_WAIT']
                    self.assertTrue(waits)
                    self.assertTrue(all(w['stage']=='admission' and 0<w['remaining_s']<=.5 for w in waits))
                    self.assertTrue(all('state_age_s' in w and 'reference_age_s' in w for w in waits))

    async def test_reference_uses_configured_200ms_age_in_solve_and_admission(self):
        for age,accepted in ((.15,True),(.201,False)):
            with self.subTest(age=age):
                rig=self.empty_bootstrap_rig()
                rig.node.cfg.update(input_max_age=.5,feedback_max_age=.2,command_max_age=.8,integration_max_sample_gap=.5)
                update=rig.update
                def delayed_reference():
                    update()
                    if rig.node.state.reference.name:
                        at=rig.clock-age
                        rig.node.state.reference.header.stamp=S(sec=int(at),nanosec=round((at-int(at))*1e9))
                rig.update=delayed_reference
                result=await rig.run()
                if accepted:self.assertGreaterEqual(len(rig.commands),2,result.code)
                else:
                    self.assertEqual(len(rig.commands),1,result.code)
                    self.assertIn('SNOWBOT_TRAJECTORY_REFERENCE_UNAVAILABLE',result.code)

    async def test_current_reference_beyond_hard_guard_is_not_deferred(self):
        rig=self.recorded_result_rig(latest=.151)
        result=await rig.run()
        self.assertTrue(result.code.startswith('BIMANUAL_REFERENCE_TRACKING_ERROR'),result.code)
        self.assertFalse(rig.commands)
        self.assertFalse(rig.references[0].commits)
        self.assertFalse(any(e[0]=='BIMANUAL_SOLVE_DEFERRED' for e in rig.events))
        self.assertFalse(rig.engine.lease_id)

    async def test_repeated_feedback_changed_results_cannot_refresh_original_reference_budget(self):
        rig=self.recorded_result_rig(repeat=True)
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertIn(result.code.split(':')[0],('BIMANUAL_INTEGRATION_INTERVAL',
                      'BIMANUAL_SOLVE_DEFERRED_TIMEOUT','BIMANUAL_SOLVE_DEFERRED_LIMIT'))
        self.assertFalse(rig.commands)
        self.assertFalse(rig.references[0].commits)
        self.assertFalse(rig.engine.lease_id)
        self.assertGreater(len(rig.solve_attempts),1)

    async def test_stale_solve_logs_the_expired_token_before_stopping(self):
        for error, path in ((None, 'candidate'), ('BIMANUAL_QP_DEFERRED', 'deferred')):
            with self.subTest(path=path):
                rig = Rig(solve_errors=[error])
                if path == 'candidate':
                    rig.node.cfg['integration_max_sample_gap'] = .1
                submit = rig.node.worker.submit
                def delay_result(operation, token, *args, **kwargs):
                    accepted = submit(operation, token, *args, **kwargs)
                    if operation == 'solve':
                        start = rig.steady
                        span = dict(started_monotonic=start+.001, finished_monotonic=start+.006,
                                    polled_monotonic=start+.110, thread_cpu_s=.004)
                        rig.node.worker.diagnostic = (token, dict(scale=1., solve_span=span))
                        rig.clock += .110
                        rig.steady += .110
                    return accepted
                rig.node.worker.submit = delay_result
                result = await rig.run()
                self.assertEqual(result.code, 'BIMANUAL_RESULT_STALE')
                reports = [json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_RESULT_STALE']
                self.assertEqual(len(reports), 1)
                report = reports[0]
                self.assertEqual((report['token'], report['input_seq']), rig.solve_attempts[0][1:3])
                self.assertEqual(report['path'], path)
                self.assertGreater(report['checked_ros']-report['sampled_ros'], report['limit_s'])
                self.assertAlmostEqual(report['solve_span']['polled_monotonic']-
                                       report['solve_span']['finished_monotonic'], .104)
                self.assertFalse(rig.commands)

    async def test_stale_candidate_retries_new_input_within_the_original_reference_budget(self):
        for repeated in (False, True):
            with self.subTest(repeated=repeated):
                rig = Rig()
                submit = rig.node.worker.submit
                def delay_candidate(operation, token, *args, **kwargs):
                    ok = submit(operation, token, *args, **kwargs)
                    if operation == 'solve' and (repeated or len(rig.solve_attempts) == 1):
                        rig.clock += .09
                        rig.steady += .09
                    return ok
                rig.node.worker.submit = delay_candidate
                result = await rig.run()
                discarded = [json.loads(e[1]) for e in rig.events if e[0] == 'BIMANUAL_RESULT_DISCARDED']
                self.assertEqual(len(discarded), 1, result.code)
                first, second = rig.solve_attempts[:2]
                self.assertEqual(discarded[0]['token'], first[1])
                self.assertGreater(second[2], first[2])
                self.assertEqual(second[3], first[3])
                self.assertFalse(any(c.command_id.endswith('_'+str(first[1])) for c in rig.commands))
                if repeated:
                    self.assertEqual(result.code, 'BIMANUAL_RESULT_STALE')
                    self.assertFalse(rig.commands)
                    self.assertFalse(rig.references[0].commits)
                else:
                    self.assertTrue(result.success, result.code)
                    self.assertTrue(rig.commands[0].command_id.endswith('_'+str(second[1])))
                    self.assertTrue(rig.references[0].commits)
                self.assertFalse(rig.engine.lease_id)

    async def test_one_guarded_iteration_failure_keeps_reference_and_uses_only_new_input(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED'])
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        first,second=rig.solve_attempts[:2]
        self.assertEqual(first[3],second[3])
        self.assertGreater(second[2],first[2])
        self.assertGreater(second[4],first[4])
        self.assertFalse(any(c.command_id.endswith('_'+str(first[1])) for c in rig.commands))
        self.assertGreater(len(rig.references[0].commits),2)
        summaries=[json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED_END']
        self.assertEqual(summaries[0]['count'],1)
        self.assertEqual(summaries[0]['outcome'],'software_acceptance')

    async def test_one_qp_timeout_skips_the_sample_and_continuous_timeouts_keep_original_deadline(self):
        timeout='BIMANUAL_QP_TIMEOUT:native'
        rig=Rig(solve_errors=[timeout]);result=await rig.run()
        self.assertTrue(result.success,result.code)
        first,second=rig.solve_attempts[:2]
        self.assertGreater(second[2],first[2]);self.assertGreater(second[4],first[4])
        self.assertFalse(any(c.command_id.endswith('_'+str(first[1])) for c in rig.commands))
        rig=Rig(solve_errors=[timeout]*100);result=await rig.run()
        self.assertIn(result.code.split(':')[0],('BIMANUAL_INTEGRATION_INTERVAL',
            'BIMANUAL_SOLVE_DEFERRED_TIMEOUT','BIMANUAL_SOLVE_DEFERRED_LIMIT'))
        self.assertFalse(rig.commands);self.assertFalse(rig.references[0].commits)
        self.assertFalse(rig.engine.lease_id)

    async def test_continuous_guarded_failures_stop_with_existing_reference_budget(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED']*100)
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertIn(result.code.split(':')[0],('BIMANUAL_INTEGRATION_INTERVAL',
                      'BIMANUAL_SOLVE_DEFERRED_TIMEOUT','BIMANUAL_SOLVE_DEFERRED_LIMIT'))
        self.assertEqual(rig.commands,[])
        self.assertEqual(rig.references[0].commits,[])
        self.assertGreater(len(rig.solve_attempts),1)
        self.assertFalse(rig.engine.lease_id)
        self.assertEqual(len([e for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED']),1)
        self.assertEqual(len([e for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED_END']),1)

    async def test_frozen_control_clock_cannot_extend_monotonic_deferral_budget(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED']*100,after_error='freeze_control_clock')
        result=await rig.run()
        self.assertEqual(result.code,'BIMANUAL_SOLVE_DEFERRED_TIMEOUT:STOP_UNCONFIRMED')
        summary=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED_END'))
        self.assertLessEqual(summary['duration_s'],rig.node.cfg['integration_max_sample_gap']+.02)
        self.assertEqual(rig.commands,[])

    async def test_deferred_then_unknown_submit_never_advances_or_refreshes(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED'],drop=True)
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertTrue(result.code.startswith('BIMANUAL_SOLVE_DEFERRED_TIMEOUT'),result.code)
        self.assertEqual(len(rig.commands),1)
        self.assertEqual(rig.references[0].commits,[])
        self.assertFalse(rig.engine.lease_id)

    async def test_deferred_then_safety_or_compute_failure_stops_without_more_attempts(self):
        for reason in ('SELF_COLLISION:injected','BIMANUAL_POSITION_LIMIT:joint',
                       'BIMANUAL_NONFINITE_RESULT'):
            with self.subTest(reason=reason):
                rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED',reason])
                result=await rig.run()
                self.assertEqual(result.code,reason)
                self.assertEqual(rig.commands,[])
                self.assertEqual(len(rig.solve_attempts),2)

    async def test_fast_wakeups_cannot_exceed_derived_consecutive_count(self):
        rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED']*1000,control_step=.0001,steady_step=.000001)
        result=await rig.run()
        self.assertEqual(result.code,'BIMANUAL_SOLVE_DEFERRED_LIMIT')
        summary=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED_END'))
        self.assertEqual(summary['count'],summary['count_limit'])
        self.assertLessEqual(summary['count'],50)  # Existing .25 s / .005 s timer.
        self.assertEqual(rig.commands,[])

    async def test_zero_qp_step_does_not_claim_or_request_physical_stop(self):
        rig=Rig(solve_errors=[None,'BIMANUAL_QP_DEFERRED',None],candidate_step=.02)
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        event=json.loads(next(e[1] for e in rig.events if e[0]=='BIMANUAL_SOLVE_DEFERRED'))
        self.assertEqual(event['execution_state'],'RUNNING')
        self.assertFalse(event['stop_confirmed'])
        self.assertEqual(event['execution_command_id'],rig.commands[0].command_id)
        self.assertGreater(max(abs(q-event['feedback'][n]) for n,q in
                               zip(event['joint_names'],event['reference'])),1e-4)
        self.assertEqual(len({c.command_id for c in rig.commands}),len(rig.commands))

    async def test_guarded_failure_combined_with_invalid_state_or_intent_cannot_continue(self):
        for fault in ('release','reconnect','one_arm_offline','nan','limit','stop_fault','old_epoch'):
            with self.subTest(fault=fault):
                rig=Rig(solve_errors=['BIMANUAL_QP_DEFERRED'],after_error=fault)
                result=await rig.run()
                self.assertEqual(rig.commands,[],result.code)
                self.assertEqual(rig.references[0].commits,[])
                self.assertFalse(any(e[0]=='BIMANUAL_SOLVE_DEFERRED' for e in rig.events),result.code)

    async def test_deferred_samples_never_refresh_a_previously_accepted_command(self):
        rig=Rig(solve_errors=[None,None]+['BIMANUAL_QP_DEFERRED']*100)
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertIn(result.code.split(':')[0],('COMMAND_TIMEOUT','BIMANUAL_INTEGRATION_INTERVAL'))
        self.assertEqual(len(rig.commands),2)
        self.assertEqual(len(rig.references[0].commits),2)
        self.assertFalse(rig.engine.lease_id)

    async def test_unsafe_or_unknown_solver_failure_is_not_deferred(self):
        for error in ('BIMANUAL_QP:joint bounds infeasible','BIMANUAL_NONFINITE_RESULT',
                      'SELF_COLLISION:arm',
                      'BIMANUAL_QP_DEFERRED:unknown'):
            with self.subTest(error=error):
                rig=Rig(solve_errors=[error]);result=await rig.run()
                self.assertEqual(result.code,error)
                self.assertFalse(result.success)
                self.assertEqual(len(rig.solve_attempts),1)
                self.assertEqual(rig.commands,[])

    def test_original_recorded_packets_keep_source_time_and_reject_stale_replay(self):
        fixture=json.loads((Path(__file__).resolve().parents[2]/'tests/config/teleoperation/snowbot_input_gap.json').read_text())
        pairs=fixture['pairs']
        origin=pairs[0]['left']['received_at']
        def received(pair):return 10.+pair['left']['received_at']-origin
        def frames(pair):
            result=[]
            for side in ('left','right'):
                d=pair[side]['data'];stamp=d['stamp']['sec']+d['stamp']['nanosec']*1e-9
                result.append(VRFrame(d['source_id'],d['seq'],10.+stamp-origin,side,
                    tuple(d['pose']),d['grip'],d['trigger'],d['init'],d['stop'],d['valid'],
                    d['clutch_seq'],d['mapping']))
            return result
        session=BimanualSession(dict(input_max_age=.25,engage_seconds=.1,
            position_scale=1.,operator_yaw_rad=0.),1,0.)
        index=max(range(len(pairs)-1),key=lambda i:received(pairs[i+1])-received(pairs[i]))
        before,after=pairs[index:index+2]
        self.assertTrue(session.ingest(*frames(before),received(before)))
        previous=session.seq
        self.assertFalse(session.ingest(*frames(before),received(before)+.001))
        with self.assertRaisesRegex(ValueError,'VR_PAIR_INVALID'):
            session.ingest(*frames(before),received(after))
        self.assertEqual(session.seq,previous)
        self.assertTrue(session.ingest(*frames(after),received(after)))

    async def test_normal_software_acceptance_advances_once_per_unique_command(self):
        rig=Rig()
        result=await rig.run()
        commits=rig.references[0].commits
        self.assertTrue(result.success,result.code)
        self.assertGreater(len(commits),2)
        # End-of-duration settles the last receipt for accounting, without
        # advancing a reference that is no longer used for motion.
        self.assertLessEqual(len(rig.commands)-len(commits),1)
        self.assertEqual(result.accepted_commands,len(rig.commands))
        self.assertEqual(len(set(c.command_id for c in rig.commands)),len(rig.commands))
        self.assertEqual([round(q[1][0],6) for q in commits],
                         [round((i+1)*.001,6) for i in range(len(commits))])

    async def test_rejection_and_unknown_acceptance_do_not_advance_or_retry(self):
        for changes in (dict(reject=True),dict(drop=True),dict(send_failure=True)):
            with self.subTest(changes=changes):
                rig=Rig(**changes)
                result=await rig.run()
                self.assertFalse(result.success)
                self.assertEqual(rig.references[0].commits,[])
                self.assertEqual(len(rig.commands),1)
                self.assertEqual(rig.releases,1)

    async def test_old_confirmation_cannot_commit_across_reconnect_unordered_release_or_restart(self):
        for transition in ('reconnect','unordered','release','restart','cancel','one_arm_offline','stale_and_restart'):
            with self.subTest(transition=transition):
                rig=Rig(transition=transition)
                result=await rig.run()
                self.assertGreaterEqual(len(rig.commands),1)
                self.assertEqual(rig.references[0].commits,[],result.code)
                self.assertEqual(rig.releases,1)

    async def test_source_expired_confirmation_never_advances_reference(self):
        rig=Rig(ack_delay=.18,state_delay=.04)
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertTrue(result.code.startswith('BIMANUAL_SUBMIT_EXPIRED'),result.code)
        self.assertEqual(rig.references[0].commits,[],result.code)

    async def test_recorded_input_delivery_gap_stops_and_does_not_replay_intent(self):
        fixture=json.loads((Path(__file__).resolve().parents[2]/'tests/config/teleoperation/snowbot_input_gap.json').read_text())
        rig=Rig(drop=True,input_gap=True,delivery_gap=fixture['gap_s'])
        rig.duration=3.
        result=await rig.run()
        self.assertFalse(result.success)
        self.assertEqual(rig.references[0].commits,[])
        self.assertEqual(len(rig.commands),1)
        self.assertFalse(rig.engine.lease_id)
        # Receiving new input alone does not re-enter the completed coroutine.
        rig.node.frames=rig.frame(1000,1.)
        await rig.pause()
        self.assertEqual(len(rig.commands),1)

    async def test_duplicate_frames_do_not_resubmit_or_integrate_again(self):
        rig=Rig(duplicate_window=.1)
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        timings=[json.loads(e[1]) for e in rig.events if e[0]=='BIMANUAL_SUBMIT_TIMING']
        seqs=[row['input_seq'] for row in timings]
        for row in timings:
            self.assertEqual(row['input_pair']['seq'],row['input_seq'])
            self.assertLessEqual(row['input_pair']['right_callback_monotonic'],row['sampled_monotonic'])
            self.assertLessEqual(row['rpc_call_monotonic'],row['reply_observed_monotonic'])
        command_ids={command.command_id for command in rig.commands}
        self.assertTrue(all(command_id.startswith('vr_follow_') for command_id in command_ids))
        self.assertTrue(all(e[3] in command_ids for e in rig.events if e[0]=='BIMANUAL_SUBMIT_TIMING'))
        self.assertGreater(len(seqs),2)
        self.assertEqual(len(seqs),len(set(seqs)))
        self.assertEqual(len(rig.references[0].commits),len(seqs))

    async def test_explicit_reentry_recaptures_measured_state_and_ignores_old_ack(self):
        rig=Rig(drop=True)
        result=await rig.run()
        self.assertFalse(result.success)
        first=rig.commands[0]
        self.assertEqual(rig.references[0].commits,[])
        rig.futures[0].set_result(S(accepted=True,revision=1))
        rig.drop=False;rig.step=0
        rig.node.busy=False
        rig.node.mode_state.generation+=1
        rig.node.mode_state.changed_at=rig.clock-.01
        rig.update()
        measured=tuple(rig.engine.feedback.positions[n] for n in rig.node.names)
        rig.duration=.4
        self.assertTrue(rig.node.start(rig.task_id, rig.node.mode_state.mode, rig.duration))
        result=await rig.run()
        self.assertTrue(result.success,result.code)
        self.assertEqual(rig.references[1].captures[0][0],measured)
        self.assertEqual(rig.references[0].commits,[])
        self.assertTrue(all(c.command_id.rsplit('_',1)[0]!=first.command_id.rsplit('_',1)[0]
                            for c in rig.commands[1:]))


if __name__=='__main__':
    unittest.main()
