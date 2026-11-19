"""Dual-hand tool teleop through an explicitly selected position executor."""
import os
import json
import math
import time
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.task import Future
from std_srvs.srv import Trigger, SetBool
from rcl_interfaces.msg import ParameterDescriptor
from bindu_contracts.teleoperation import load_tool_config
from bindu_contracts.teleoperation import VRFrame, ToolPoseFrame, reference_tracking_budget, joint_reference_limits
from bindu_teleoperation.bimanual_session import BimanualSession, ToolPoseSession, AcceptedReference, ToolPause
from bindu_teleoperation.independent_session import IndependentArmsSession
from bindu_kinematics.bimanual_worker import BimanualWorker
from bindu_interfaces.action import TeleopSession as TeleopAction
from bindu_interfaces.msg import VRInput, ExecutionState, RecorderHealth, MotionCommand, TeleopModeState, ToolPoseInput
from bindu_interfaces.srv import Lease, SubmitMotion, ControlExecution, ResetToolReference
from .common import MODE_STATE_MAX_AGE, RuntimeNode, seconds, stamp, spin, joints_at_rest
from .stop_evidence import stop_feedback_matches


WORKER_POLL_PERIOD = .005


class BimanualToolNode(RuntimeNode):
    def __init__(self, *, gripper_config_loader=None, tool_config_loader=None):
        super().__init__('teleop_tool',allow_hardware=True,default_mode='simulation')
        self.declare_parameter('require_recording',True,descriptor=ParameterDescriptor(read_only=True))
        self.require_recording=self.get_parameter('require_recording').value
        share=Path(get_package_share_directory('bindu_runtime'))
        self.declare_parameter('tool_config',str(share/'config/robots/g1/bimanual_g1_sim.json'))
        self.declare_parameter('model_root',str(Path(get_package_share_directory('bindu_description'))/'urdf'))
        self.cfg=load_tool_config(Path(self.get_parameter('tool_config').value))
        if tool_config_loader is not None:
            self.cfg = tool_config_loader(self, self.cfg)
        for key, default in (('grip_press_threshold',.7),('grip_release_threshold',.3),('trigger_release_threshold',.3)):
            self.cfg[key] = self.declare_parameter(key, self.cfg.get(key, default), descriptor=ParameterDescriptor(read_only=True)).value
        self.cfg['pair_max_skew_s'] = self.declare_parameter('pair_max_skew_s',self.cfg.get('pair_max_skew_s',.02),descriptor=ParameterDescriptor(read_only=True)).value
        if not math.isfinite(self.cfg['pair_max_skew_s']) or self.cfg['pair_max_skew_s'] <= 0:
            raise ValueError('VR_PAIR_MAX_SKEW')
        if not 0 <= self.cfg['grip_release_threshold'] < self.cfg['grip_press_threshold'] <= 1 or not 0 <= self.cfg['trigger_release_threshold'] < 1:
            raise ValueError('VR_INPUT_THRESHOLDS')
        self.declare_parameter('position_contract',False,descriptor=ParameterDescriptor(read_only=True))
        position_contract=self.get_parameter('position_contract').value
        self.declare_parameter('execution_mode','position',descriptor=ParameterDescriptor(read_only=True))
        if 'position_protocol' in self._parameter_overrides:
            raise ValueError('SNOWBOT_POSITION_PROTOCOL_REMOVED: session_v3 is fixed; remove position_protocol')
        self.trajectory_reference = not self.simulation and position_contract
        if type(self.cfg.get('rigid_reference_prediction',False)) is not bool:
            raise ValueError('RIGID_REFERENCE_CONFIG')
        from .teleop_deployment import apply_execution_tracking
        self.cfg=apply_execution_tracking(self.cfg,self.get_parameter('execution_mode').value,
                                          trajectory_reference=self.trajectory_reference)
        self.declare_parameter('gripper_config','',descriptor=ParameterDescriptor(read_only=True))
        gripper_path=self.get_parameter('gripper_config').value
        self.gripper_cfg=None
        self.gripper_joints={}
        if position_contract and gripper_path:
            if gripper_config_loader is None:
                raise ValueError('BIMANUAL_GRIPPER_ADAPTER_REQUIRED')
            self.gripper_cfg,self.gripper_joints=gripper_config_loader(json.loads(Path(gripper_path).read_text()),self.profile)
        self.independent_enabled=position_contract
        self.cfg['independent_arms_enabled']=position_contract
        if (self.cfg.get('simulation_only') is not (self.simulation and not position_contract) or
                self.cfg.get('collision_scope') not in ('empty_scene_only','configured_tool_geometry')):
            raise ValueError('BIMANUAL_CONFIG_RUNTIME_MODE_MISMATCH')
        if not self.simulation and self.cfg.get('collision_scope')!='configured_tool_geometry':
            raise ValueError('BIMANUAL_REAL_REQUIRES_CONFIGURED_GEOMETRY')
        urdf=Path(self.cfg['urdf'])
        self.cfg['urdf']=str(urdf if urdf.is_absolute() else
                             Path(self.get_parameter('model_root').value)/urdf)
        self.declare_parameter('input_source','vr')
        self.input_source=self.get_parameter('input_source').value
        if self.input_source not in ('vr','tool_pose'):
            raise ValueError('BIMANUAL_INPUT_SOURCE')
        if self.input_source == 'tool_pose' and not self.cfg.get('input_frame'):
            raise ValueError('BIMANUAL_INPUT_FRAME')
        self.declare_parameter('tool_ground_policy','configured')
        ground_policy=self.get_parameter('tool_ground_policy').value
        if ground_policy not in ('configured','report_only') or (
                ground_policy=='report_only' and (not self.simulation or self.input_source!='vr')):
            raise ValueError('BIMANUAL_GROUND_POLICY_OVERRIDE')
        if ground_policy=='report_only':
            self.cfg['demo']['acceptance']['ground_policy']='report_only'
        self.declare_parameter('simulation_demo',False)
        demo=self.get_parameter('simulation_demo').value
        if type(demo) is not bool or (demo and (not self.simulation or self.input_source!='vr')):
            raise ValueError('PICO_DEMO_REQUIRES_KINEMATIC_SIMULATION')
        if demo:
            from bindu_teleoperation.simulation_fixture import short_rod_config
            self.cfg=short_rod_config(self.cfg)
        if self.cfg.get('integration_max_sample_gap',self.cfg.get('max_integration_interval',.1)) > self.cfg['input_max_age']:
            raise ValueError('BIMANUAL_SAMPLE_GAP_EXCEEDS_INPUT_TIMEOUT')
        self.tool_frame=None
        self.groups=tuple(self.cfg['resource_groups'])
        if (len(self.groups) not in (2,3) or len(set(self.groups))!=len(self.groups) or
                any(g not in self.profile.groups for g in self.groups)):
            raise ValueError('BIMANUAL_RESOURCE_LAYOUT')
        self.names=tuple(n for g in self.groups for n in self.profile.groups[g])
        if self.input_source != 'vr':
            self.cfg.pop('vr_ground_limit', None)
        self.worker=BimanualWorker(self.cfg,self.profile)
        self.worker_error=''
        self.worker_result=None
        self.preflight_token=0
        self.preflight_status=''
        self.preflight_at=0.
        self.preflight_error=''
        self.preflight_mode=''
        self.preflight_grasp=''
        self.frames={}
        self.frame_arrivals={}
        self.state=self.health=self.mode_state=None
        self.busy=False
        self.stop_unconfirmed=False
        self.stop_barrier=None
        self.unresolved_acquisition=None
        self.diagnostic_error=''
        self.execution_instance_id=''
        self.grasp_continuation=None
        self.pause_control=ToolPause()
        group=ReentrantCallbackGroup()
        self.lease_client=self.create_client(Lease,'execution/lease',callback_group=group)
        self.submit_client=self.create_client(SubmitMotion,'execution/submit',callback_group=group)
        self.control_client=self.create_client(ControlExecution,'execution/control',callback_group=group)
        self.held_reference_client=(self.create_client(Trigger,'execution/held_reference',callback_group=group)
                                    if self.trajectory_reference else None)
        # Keep paired input ordered without sharing the worker/state timer lock.
        # Otherwise one hand can starve while the other keeps arriving.
        self.create_subscription(VRInput,'teleop/vr/input',self.on_frame,5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(ToolPoseInput,'teleop/tool/input',self.on_tool_frame,5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(ExecutionState,'execution/state',lambda m:self.store_mode_message('state',m),1)
        if self.require_recording:
            self.create_subscription(RecorderHealth,'recorder/health',self.on_health,5)
        self.create_subscription(TeleopModeState,'teleop/mode_state',
            lambda m:self.store_mode_message('mode_state',m),QoSProfile(depth=1,
                reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.waiters=set()
        self.create_timer(WORKER_POLL_PERIOD,self.poll_worker)
        self.create_service(Trigger,'teleop/tool_ready',self.ready)
        self.create_service(ResetToolReference,'teleop/tool_reference_reset',self.reset_grasp_reference)
        self.create_service(ResetToolReference,'teleop/tool_recover',self.recover,callback_group=group)
        if self.independent_enabled:self.create_service(Trigger,'teleop/arms_ready',self.arms_ready)
        self.create_service(SetBool,'teleop/tool_pause',self.request_pause)
        self.server=ActionServer(self,TeleopAction,'teleop/tool_session',
            execute_callback=self.execute,goal_callback=self.goal,
            cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)

    def reset_grasp_reference(self,request,reply):
        state=self.state
        if state is None or state.instance_id!=request.execution_instance_id or state.lease_epoch<request.epoch:
            reply.ok,reply.code=False,'BIMANUAL_REFERENCE_STATE_PENDING'
            return reply
        if state.lease_epoch!=request.epoch:
            reply.ok,reply.code=False,'BIMANUAL_REFERENCE_SCOPE_CHANGED'
            return reply
        if self.busy:
            reply.ok,reply.code=False,'BIMANUAL_SESSION_ACTIVE'
            return reply
        self.worker.reset_grasp_reference()
        self.preflight_token-=1
        self.preflight_status=''
        self.preflight_mode=self.preflight_grasp=None
        reply.ok,reply.code=True,'GRASP_REFERENCE_RESET_QUEUED'
        return reply

    def recovery_evidence(self,request):
        s=self.state
        if s is None or s.instance_id!=request.execution_instance_id or s.lease_epoch!=request.epoch:
            raise RuntimeError('BIMANUAL_RECOVERY_SCOPE_CHANGED')
        barrier=self.stop_barrier if self.stop_unconfirmed else None
        if self.unresolved_acquisition is not None:
            future,instance_id,requested=self.unresolved_acquisition
            if future is None or not future.done():raise RuntimeError('BIMANUAL_RECOVERY_OWNERSHIP_UNRESOLVED')
            grant=future.result()
            if grant.profile_hash!=self.profile.digest or (not grant.ok and grant.lease_id):
                raise RuntimeError('BIMANUAL_RECOVERY_OWNERSHIP_UNRESOLVED')
            barrier=dict(instance_id=instance_id,epoch=grant.epoch+int(grant.ok),
                         lease_active=False,requested=requested)
        idle_without_tool_barrier=(barrier is None and not self.stop_unconfirmed and
                                   s.state=='IDLE' and s.code=='OK')
        if barrier is None:
            barrier=dict(instance_id=request.execution_instance_id,epoch=request.epoch,
                         lease_active=False,requested=seconds(s.feedback_stamp))
        if (barrier['lease_active'] or not stop_feedback_matches(s,**barrier,
                profile_hash=self.profile.digest,simulated=self.simulation,
                now=self.now(),max_age=self.cfg['feedback_max_age'],
                at_rest=lambda joints:joints_at_rest(joints,self.names,self.profile.feedback_tolerances.get('joint_velocity',.01))) or
                s.state not in ('READY','CANCELED','SUCCEEDED') and not idle_without_tool_barrier and
                not (s.state=='FAILED' and s.code=='DEVICE_FEEDBACK_ERROR' and not self.stop_unconfirmed)):
            raise RuntimeError('BIMANUAL_RECOVERY_STOP_NOT_CONFIRMED:'+s.code)

    async def recover(self,request,reply):
        if self.busy:
            reply.ok,reply.code=False,'BIMANUAL_SESSION_ACTIVE'
            return reply
        self.busy=True
        try:
            self.recovery_evidence(request)
            if self.worker_error or self.worker.failure:
                checkpoint=self.worker.grasp_checkpoint
                self.worker.close()
                self.worker=BimanualWorker(self.cfg,self.profile,grasp_checkpoint=checkpoint)
                self.worker_error=''
            # A new session must capture fresh input, never consume a previous result.
            self.preflight_token-=1
            self.preflight_status=''
            self.preflight_mode=self.preflight_grasp=None
            self.grasp_continuation=None
            while not self.worker.ready or self.worker.busy:
                if self.worker_error:raise RuntimeError(self.worker_error)
                await self.pause()
            self.worker_result=None
            self.recovery_evidence(request)
            self.stop_unconfirmed=False
            self.stop_barrier=self.unresolved_acquisition=None
            reply.ok,reply.code=True,'RECOVERED_TO_STANDBY'
        except Exception as exc:
            reply.ok,reply.code=False,str(exc)
        finally:
            self.busy=False
        return reply

    def request_pause(self,request,reply):
        if not self.busy:
            reply.success,reply.message=False,'TOOL_SESSION_INACTIVE'
            return reply
        try:
            self.pause_control.request(request.data,self.now())
        except ValueError as exc:
            reply.success,reply.message=False,str(exc)
            return reply
        reply.success=True
        reply.message='PAUSE_REQUESTED' if request.data else 'RESUME_REQUESTED'
        event = ('BIMANUAL_PAUSED' if self.pause_control.phase == 'paused' else
                 'BIMANUAL_PAUSE_REQUESTED' if request.data else 'BIMANUAL_RESUME_REQUESTED')
        self.event(event, 'STOP_CONFIRMED' if event == 'BIMANUAL_PAUSED' else self.pause_control.phase)
        return reply

    def on_health(self,msg):
        if msg.run_id == self.run_id: self.store_mode_message('health',msg)

    def axial_position_ready(self):
        cfg=self.gripper_cfg
        s=self.state
        if (not cfg or cfg.get('independent_trigger_control',False) or not cfg['calibrated'] or 'virtual' not in cfg['grippers']['right'] or
                s is None or s.profile_hash!=self.profile.digest or s.simulated!=self.simulation or
                not 0<=self.now()-seconds(s.feedback_stamp)<=self.cfg['feedback_max_age']):
            return False
        q=dict(zip(s.joints.name,s.joints.position));v=dict(zip(s.joints.name,s.joints.velocity))
        return all(n in q and n in v and math.isfinite(q[n]) and math.isfinite(v[n]) and
            abs(q[n]-cfg['grippers'][side]['virtual' if side=='right' else 'closed'])<=cfg['position_tolerance'] and
            abs(v[n])<=cfg['velocity_tolerance'] for side,n in self.gripper_joints.items())

    def on_frame(self,msg):
        entered=time.monotonic()
        if self.matches_mode(msg) and msg.side in ('left','right'):
            # Gripper motion is coordinated separately. Accept the projected
            # axial bit only after the configured opening has measured feedback.
            independent_grippers=bool(getattr(self,'gripper_cfg',None) and
                self.gripper_cfg.get('independent_trigger_control',False))
            previous=self.frames.get(msg.side)
            edges=tuple(int(v) for v in msg.button_edges)
            if independent_grippers and len(edges)==8:edges=edges[:6]+(0,0)
            edge_changed=bool(previous and previous.source_id==msg.source_id and
                len(edges)==len(previous.button_edges)==8 and edges!=previous.button_edges)
            blocked=not self.simulation and (msg.mapping!='pico_snowbot_v1' or msg.init or
                not independent_grippers and msg.trigger>=self.cfg.get('trigger_release_threshold',.3) or msg.virtual_grip and not self.axial_position_ready() or bool(msg.buttons) or len(edges) not in (0,8) or
                edge_changed or bool(self.busy and previous and previous.stop))
            self.frames[msg.side]=VRFrame(msg.source_id,msg.seq,seconds(msg.stamp),msg.side,
                tuple(msg.pose),msg.grip,0. if independent_grippers else msg.trigger,msg.init,msg.stop or blocked,msg.valid,msg.clutch_seq,
                msg.mapping or "v34",msg.buttons,edges,msg.virtual_grip,
                head_pose=tuple(getattr(msg,'head_pose',())),
                head_stamp=seconds(msg.head_stamp) if getattr(msg,'head_pose',()) else 0.,
                head_age_s=getattr(msg,'head_age_s',0.),head_source_id=getattr(msg,'head_source_id',''),
                head_seq=int(getattr(msg,'head_seq',0)))

            self.frame_arrivals[msg.side]=(self.frames[msg.side],entered)

    def on_tool_frame(self,msg):
        if self.input_source == 'tool_pose' and self.matches_mode(msg):
            self.tool_frame=ToolPoseFrame(msg.source_id,msg.seq,seconds(msg.stamp),
                msg.frame_id,tuple(msg.pose),msg.tight,msg.valid,msg.stop or (not self.simulation and
                    (not msg.tight or bool(self.busy and self.tool_frame and self.tool_frame.stop))))

    def poll_worker(self):
        # Reuse one timer: creating/destroying a ROS timer at every await
        # stalls callback scheduling during sustained input streams.
        for future in tuple(self.waiters):
            if not future.done(): future.set_result(None)
        if self.worker_error: return
        try:
            item=self.worker.poll()
            if item is not None:
                kind,token,value=item
                if token==self.preflight_token and token<0:
                    self.preflight_status='ready' if kind=='result' else 'failed'
                    self.preflight_error='' if kind=='result' else value
                else:
                    self.worker_result=item
        except RuntimeError as exc:
            self.worker_error=str(exc)
            self.event('BIMANUAL_WORKER_FAILED',self.worker_error)

    def startup_input_ready(self, after):
        # A new Action must never consume a STOP projection left by the previous
        # handoff. Wait for an actual subsequent paired input; do not restamp it.
        # Fresh STOP/invalid input still reaches the ordinary rejection guards.
        if self.input_source != 'vr':
            return True
        left,right=self.frames.get('left'),self.frames.get('right')
        return bool(left and right and left.source_id==right.source_id and
                    left.seq==right.seq and min(left.stamp,right.stamp)>after)

    def ready(self,request,reply):
        return self.preflight(reply,'bimanual_tool')

    def arms_ready(self,request,reply):
        return self.preflight(reply,'independent_arms')

    def preflight(self,reply,mode):
        reason=('BIMANUAL_EXECUTION_STOP_UNCONFIRMED' if getattr(self,'stop_unconfirmed',False) else
                self.worker_error or ('' if self.worker.ready else 'BIMANUAL_WORKER_NOT_READY'))
        s=self.state
        if not reason and (self.busy or s is None or s.profile_hash!=self.profile.digest or
                s.simulated != self.simulation or not 0<=self.now()-seconds(s.feedback_stamp)<=self.cfg['feedback_max_age']):
            reason='BIMANUAL_PREFLIGHT_FEEDBACK'
        if not reason:
            grasp='right_axial' if mode=='bimanual_tool' and (
                self.cfg.get('grasp_reference_source')=='measured_axial' or self.axial_position_ready()) else 'rigid'
            if self.preflight_mode!=mode or self.preflight_grasp!=grasp:
                if self.worker.busy:
                    reply.success,reply.message=False,'BIMANUAL_PREFLIGHT_PENDING';return reply
                self.preflight_status='';self.preflight_mode=mode;self.preflight_grasp=grasp
            if self.preflight_status=='ready' and self.now()-self.preflight_at<=self.cfg['feedback_max_age']:
                pass
            elif self.preflight_status=='failed' and self.now()-self.preflight_at<=self.cfg['feedback_max_age']:
                reason=self.preflight_error
            elif self.preflight_status=='pending':
                reason='BIMANUAL_PREFLIGHT_PENDING'
            else:
                measured=dict(zip(s.joints.name,s.joints.position))
                self.preflight_token-=1
                operation='independent_capture' if mode=='independent_arms' else 'preflight_capture'
                if self.worker.submit(operation,self.preflight_token,measured,grasp_mode=grasp):
                    self.preflight_status='pending'
                    self.preflight_at=self.now()
                reason='BIMANUAL_PREFLIGHT_PENDING'
        reply.success,reply.message=not bool(reason),reason or 'BIMANUAL_READY'
        return reply

    def check(self, require_input=True, *, allow_missing_pair=False):
        if getattr(self,'stop_unconfirmed',False):
            raise RuntimeError('BIMANUAL_EXECUTION_STOP_UNCONFIRMED')
        now=self.now()
        m=self.mode_state
        if (m is None or m.profile_hash != self.profile.digest or
                m.phase != 'READY' or m.mode not in (('bimanual_tool','independent_arms') if self.independent_enabled else ('bimanual_tool',)) or
                not 0 <= now-seconds(m.stamp) < MODE_STATE_MAX_AGE):
            raise RuntimeError('BIMANUAL_MODE_NOT_SELECTED')
        if self.worker_error or not self.worker.ready:
            raise RuntimeError(self.worker_error or 'BIMANUAL_WORKER_NOT_READY')
        s=self.state
        if (s is None or s.profile_hash != self.profile.digest or s.simulated != self.simulation or
                not 0 <= now-seconds(s.feedback_stamp) <= self.cfg['feedback_max_age']):
            raise RuntimeError('BIMANUAL_FEEDBACK_STALE')
        if s.stop_failures:
            raise RuntimeError('BIMANUAL_EXECUTION_STOP_UNCONFIRMED')
        if (getattr(s,'missing_feedback_groups',()) or
                len(s.joints.name)!=len(s.joints.position) or
                len(s.joints.name)!=len(s.joints.velocity) or
                len(set(s.joints.name))!=len(s.joints.name) or
                not all(math.isfinite(q) for q in (*s.joints.position,*s.joints.velocity)) or
                not set(self.names)<=set(s.joints.name)):
            raise RuntimeError('BIMANUAL_FEEDBACK_INVALID')
        measured=dict(zip(s.joints.name,s.joints.position))
        tolerance=self.cfg.get('measured_joint_limit_tolerance_rad',0.)
        if any(not self.profile.limits[n][0]-tolerance-1e-9<=measured[n]<=self.profile.limits[n][1]+tolerance+1e-9
               for n in self.names):
            raise RuntimeError('BIMANUAL_MEASURED_POSITION_LIMIT')
        if getattr(self,'require_recording',True) and (self.health is None or not self.health.ready or not 0 <= now-seconds(self.health.stamp)<.75):
            raise RuntimeError('RECORDER_UNAVAILABLE')
        if not require_input:
            if self.tool_frame is not None and self.tool_frame.stop and self.input_source == 'tool_pose':
                raise RuntimeError('TOOL_INPUT_STOP')
            if self.input_source == 'vr' and any(f.stop for f in self.frames.values()):
                raise RuntimeError('VR_STOP')
            return
        if self.input_source == 'tool_pose':
            f=self.tool_frame
            if (f is None or not f.valid or f.stop or f.stamp<=seconds(m.changed_at) or
                    not 0<=now-f.stamp<=self.cfg['input_max_age']):
                raise RuntimeError('TOOL_INPUT_TIMEOUT')
        elif (any(side not in self.frames or self.frames[side].stamp <= seconds(m.changed_at) or
                not 0 <= now-self.frames[side].stamp <= self.cfg['input_max_age']
                for side in ('left','right'))):
            if allow_missing_pair:
                return False
            raise RuntimeError('VR_PAIR_TIMEOUT')
        return True

    def goal(self,request):
        try: self.check(allow_missing_pair=True)
        except RuntimeError as exc:
            self.event('BIMANUAL_GOAL_REJECTED',str(exc),request.task_id)
            return GoalResponse.REJECT
        if (self.busy or not request.task_id or request.resource_group != self.mode_state.mode or
                not math.isfinite(request.duration) or not 0 < request.duration <= 3600 or
                not all(c.service_is_ready() for c in
                        (self.lease_client,self.submit_client,self.control_client))):
            return GoalResponse.REJECT
        self.pause_control=ToolPause()
        self.admitted_generation=self.mode_state.generation
        self.busy=True
        return GoalResponse.ACCEPT

    async def pause(self):
        future=Future(executor=self.executor)
        self.waiters.add(future)
        try: await future
        finally: self.waiters.discard(future)

    async def wait(self,future,timeout=.7):
        deadline=time.monotonic()+timeout
        while not future.done():
            if time.monotonic() >= deadline: raise RuntimeError('BIMANUAL_SERVICE_TIMEOUT')
            await self.pause()
        return future.result()

    def begin_stop(self,lease,release=False):
        # This identity is captured before acquire is dispatched. An idle
        # replacement executor cannot attest to the original executor's stop.
        instance_id=self.execution_instance_id
        requested=self.now()
        deadline=time.monotonic()+self.profile.stop_timeout+.5
        if release:
            future=self.lease_client.call_async(Lease.Request(operation='release',
                lease_id=lease.lease_id,epoch=lease.epoch))
        else:
            future=self.control_client.call_async(ControlExecution.Request(operation='hold',
                lease_id=lease.lease_id,epoch=lease.epoch))
        return future,requested,deadline,instance_id

    async def execution_revision(self,lease,minimum=0,*,instance_id=None):
        """Read a fresh revision for this lease; late state cannot move it back."""
        if instance_id is None:
            instance_id=self.execution_instance_id
        deadline=time.monotonic()+.7
        while time.monotonic()<deadline:
            s=self.state
            if (s and instance_id and s.instance_id==instance_id and
                    s.lease_active and s.lease_epoch==lease.epoch and
                    s.profile_hash==self.profile.digest and s.simulated==self.simulation and
                    s.revision>=minimum and
                    0<=self.now()-seconds(s.feedback_stamp)<=self.cfg['feedback_max_age']):
                return s.revision
            await self.pause()
        raise RuntimeError('BIMANUAL_EXECUTION_REVISION_UNAVAILABLE')

    async def held_reference(self,lease,revision):
        reply=await self.wait(self.held_reference_client.call_async(Trigger.Request()))
        if not reply.success:raise RuntimeError(reply.message)
        data=json.loads(reply.message)
        if (data['instance_id']!=self.state.instance_id or data['profile_hash']!=self.profile.digest or
                data['lease_id']!=lease.lease_id or data['epoch']!=lease.epoch or data['revision']!=revision or
                not 0<=self.now()-data['stamp']<=self.cfg['feedback_max_age'] or
                set(data['positions'])!=set(self.names) or
                not all(math.isfinite(q) for q in data['positions'].values())):
            raise RuntimeError('BIMANUAL_HELD_REFERENCE_CHANGED')
        return tuple(data['positions'][n] for n in self.names)

    async def stop_pending(self,lease,pending,revision):
        # Sending hold precedes every await. Stop increments Executor.revision;
        # an old SubmitMotion carries the previous revision and cannot restart.
        request=self.begin_stop(lease)
        accepted=0
        rejection=''
        if pending is not None:
            reply=await self.wait(pending)
            if reply.accepted:
                accepted=1
                revision=max(revision,reply.revision)
            elif reply.code not in ('STALE_REVISION','STOPPING','STALE_OR_UNORDERED'):
                rejection=reply.code
        if not await self.stop(lease,request=request):
            return False,accepted,revision
        # Require the stop's newer state, never a delayed pre-stop snapshot.
        revision=await self.execution_revision(lease,revision+1,instance_id=request[3])
        if rejection:
            raise RuntimeError(rejection)
        return True,accepted,revision

    def cleanup_event(self,name,detail,task_id=''):
        # Cleanup and its stop barrier must survive a failed diagnostic sink.
        try:
            self.event(name,detail,task_id)
        except Exception as exc:
            self.diagnostic_error=name+':'+type(exc).__name__+':'+str(exc)
            try:
                self.get_logger().warning(self.diagnostic_error,throttle_duration_sec=5.)
            except Exception:
                pass  # The retained field remains inspectable if logging also fails.

    async def stop(self,lease,release=False,*,request=None):
        instance_id=self.execution_instance_id
        requested=self.now()
        expected_epoch=lease.epoch+1 if release else lease.epoch
        revoked_epoch=None
        reason='DEADLINE_EXPIRED'
        try:
            future,requested,deadline,instance_id=request or self.begin_stop(lease,release)
            reply=await self.wait(future)
            if not reply.ok:
                # A timeout may already have revoked this lease and begun braking.
                # Releasing that old lease fails; the measured stop is still pending.
                if not (release and reply.code=='INVALID_LEASE' and instance_id and
                        not reply.lease_id and reply.epoch==lease.epoch+1 and
                        reply.profile_hash==self.profile.digest):
                    raise RuntimeError('BIMANUAL_STOP_REPLY_REJECTED:'+reply.code)
                revoked_epoch=reply.epoch
            next_renewal=time.monotonic()
            while time.monotonic()<deadline:
                s=self.state
                if s and ('EMERGENCY_STOP' in s.code or s.code == 'STOP_FEEDBACK_TIMEOUT'):
                    raise RuntimeError('BIMANUAL_EXECUTION_STOP_FAILED:'+s.code)
                if revoked_epoch is not None and not (s and
                        s.instance_id==instance_id and s.lease_epoch==revoked_epoch and
                        s.profile_hash==self.profile.digest and s.simulated==self.simulation and
                        not s.lease_active):
                    await self.pause()
                    continue
                if stop_feedback_matches(s,instance_id=instance_id,epoch=expected_epoch,
                        lease_active=not release,profile_hash=self.profile.digest,simulated=self.simulation,
                        requested=requested,now=self.now(),max_age=self.cfg['feedback_max_age'],
                        position_pause=True,
                        at_rest=lambda joints:joints_at_rest(joints,self.names,self.profile.feedback_tolerances.get('joint_velocity',.01))):
                    self.stop_barrier=dict(instance_id=instance_id,epoch=expected_epoch,
                                           lease_active=not release,requested=requested)
                    return True
                # Waiting for a hold suspends the session's normal renewal
                # loop. Keep only that still-owned lease alive while braking;
                # expiry/revocation is never accepted as same-lease rest.
                if (not release and time.monotonic()>=next_renewal and s and
                        s.instance_id==instance_id and s.lease_epoch==lease.epoch and
                        s.lease_active and s.profile_hash==self.profile.digest and
                        s.simulated==self.simulation and s.state!='FAILED' and
                        not s.stop_failures and
                        0<=self.now()-seconds(s.feedback_stamp)<self.cfg['feedback_max_age']):
                    next_renewal=time.monotonic()+self.cfg.get('stop_renewal_period_s',.3)
                    renewal=self.lease_client.call_async(Lease.Request(operation='renew',
                        lease_id=lease.lease_id,epoch=lease.epoch))
                    renewed=await self.wait(renewal,min(self.cfg.get('lease_renewal_timeout_s',.7),max(0.,deadline-time.monotonic())))
                    if not (renewed.ok and renewed.lease_id==lease.lease_id and
                            renewed.epoch==lease.epoch and renewed.profile_hash==self.profile.digest):
                        raise RuntimeError('BIMANUAL_STOP_RENEW_REJECTED:'+renewed.code)
                await self.pause()
        except Exception as exc:
            reason=type(exc).__name__+':'+str(exc) if not isinstance(exc,RuntimeError) else str(exc)
        self.stop_unconfirmed=True
        self.stop_barrier=dict(instance_id=instance_id,epoch=expected_epoch,
                               lease_active=not release,requested=requested)
        s=self.state
        self.cleanup_event('BIMANUAL_STOP_UNCONFIRMED',json.dumps({
            'reason':reason,
            'state':s.state if s else '', 'code':s.code if s else '',
            'requested_instance_id':instance_id,'observed_instance_id':s.instance_id if s else '',
            'expected_epoch':expected_epoch,'observed_epoch':s.lease_epoch if s else None,
            'lease_active':s.lease_active if s else None,
            'reference_count':len(s.reference.name) if s else None,
            'max_controlled_velocity':max((abs(v) for n,v in zip(s.joints.name,s.joints.velocity)
                if n in self.names),default=None) if s else None}))
        return False

    async def execute(self,goal):
        mode=self.mode_state
        session_type=(IndependentArmsSession if mode.mode=='independent_arms' else
                      ToolPoseSession if self.input_source=='tool_pose' else BimanualSession)
        continuation=self.grasp_continuation
        self.grasp_continuation=None
        session=session_type(self.cfg,mode.generation,seconds(mode.changed_at),
            **({'continuation':continuation} if self.input_source=='vr' else {}))
        if self.input_source=='vr':
            session.identity='vr_follow_'+session.identity
        reference=AcceptedReference(self.cfg.get('max_integration_interval',.1),
            max_sample_gap=self.cfg.get('integration_max_sample_gap'))
        result=TeleopAction.Result(simulated=self.simulation)
        lease=acquisition=pending=renewal=None
        accepted=0
        stopped=True
        canceled=False
        worker_token=0
        awaiting=''
        work_seq=-1
        work_stamp=0.
        work_sampled_at=0.
        work_sampled_monotonic=0.
        work_submitted_monotonic=0.
        work_pair=None
        pending_rpc_at=None
        pending_span=None
        work_positions=None
        work_target=None
        work_dt=None
        work_gap=None
        work_feedback=work_reference=None
        work_execution_reference=None
        pending_reference=None
        trajectory_bootstrap=True
        trajectory_reference_deadline=None
        trajectory_sample_at=None
        last_mode='idle'
        last_grasp_generation=0
        deferral=None
        reference_deadline=None
        retrying_stale = False
        def retry_budget_open(checked_ros):
            return (reference_deadline is not None and time.monotonic() < reference_deadline
                    and 0 < checked_ros-reference.sampled_at <= reference.max_sample_gap)

        def report_stale_result(checked_ros, path, *, discarded=False):
            event = 'BIMANUAL_RESULT_DISCARDED' if discarded else 'BIMANUAL_RESULT_STALE'
            self.event(event, json.dumps(dict(
                session_id=session.identity, token=token, input_seq=work_seq, path=path, input_pair=work_pair,
                worker_outcome=value if kind=='error' else 'result', limit_s=reference.max_interval,
                sampled_ros=work_sampled_at, checked_ros=checked_ros,
                sampled_monotonic=work_sampled_monotonic, submitted_monotonic=work_submitted_monotonic,
                loop_monotonic=now, checked_monotonic=time.monotonic(),
                solve_span=geometry.get('solve_span') if geometry else None,
                feedback_stamp_ros=seconds(s.feedback_stamp))), goal.request.task_id)

        def end_deferral(outcome):
            nonlocal deferral, retrying_stale
            retrying_stale = False
            if deferral is not None:
                self.event('BIMANUAL_SOLVE_DEFERRED_END',json.dumps(dict(deferral,
                    outcome=outcome,duration_s=time.monotonic()-deferral['started_at'],
                    session_code=getattr(result,'code',''))),goal.request.task_id)
                deferral=None
        self.worker_result=None
        self.preflight_status=''
        acquisition_epoch=None
        waiting_epoch=None
        def no_grant_code(epoch,reason):
            return 'BIMANUAL_LEASE_NOT_ACQUIRED:'+json.dumps(dict(
                instance_id=self.execution_instance_id,epoch=epoch,
                profile_hash=self.profile.digest,reason=reason))

        def rejected_acquisition_code(reply):
            if (not reply.lease_id and reply.epoch==acquisition_epoch and
                    reply.profile_hash==self.profile.digest and self.state is not None and
                    self.state.instance_id==self.execution_instance_id):
                # The same Action result carries explicit no-grant evidence;
                # its coordinator must still observe fresh baseline-epoch rest.
                return no_grant_code(reply.epoch,reply.code)
            return reply.code
        try:
            if getattr(self,'stop_unconfirmed',False):
                raise RuntimeError('BIMANUAL_EXECUTION_STOP_UNCONFIRMED')
            self.execution_instance_id=self.state.instance_id if self.state else ''
            if not self.execution_instance_id:
                raise RuntimeError('BIMANUAL_EXECUTION_REVISION_UNAVAILABLE')
            if self.input_source=='vr':
                # Left and right are separate DDS samples. Wait without a lease
                # for a matching pair when the Action arrives between callbacks.
                waiting_epoch=self.state.lease_epoch
                deadline=time.monotonic()+min(.1,self.cfg['input_max_age'])
                admission_ros=self.now()
                waiting=False
                while True:
                    if goal.is_cancel_requested:
                        canceled=True
                        raise RuntimeError('CANCELED')
                    if mode.generation!=getattr(self,'admitted_generation',mode.generation) or (
                            self.mode_state and self.mode_state.generation!=mode.generation):
                        raise RuntimeError('BIMANUAL_MODE_GENERATION_CHANGED')
                    if (self.state is None or self.state.instance_id!=self.execution_instance_id
                            or self.state.lease_epoch!=waiting_epoch):
                        raise RuntimeError('BIMANUAL_EXECUTION_REVISION_UNAVAILABLE')
                    available=self.check(allow_missing_pair=True)
                    if any(f.stop and f.stamp>=admission_ros and f.stamp>seconds(mode.changed_at)
                           for f in self.frames.values()):
                        raise RuntimeError('VR_STOP')
                    if waiting and time.monotonic()>=deadline:
                        raise RuntimeError('BIMANUAL_START_INPUT_TIMEOUT')
                    if (available and self.startup_input_ready(seconds(mode.changed_at))
                            and all(f.valid and not f.stop for f in self.frames.values())):
                        break
                    waiting=True
                    await self.pause()
                waiting_epoch=None
            # Even a transport exception may follow request dispatch.
            stopped=False
            acquisition_epoch=self.state.lease_epoch
            startup_requested=self.now()
            self.unresolved_acquisition=(None,self.execution_instance_id,startup_requested)
            acquisition=self.lease_client.call_async(Lease.Request(operation='acquire',
                owner=session.identity,resources=list(self.groups)))
            lease=await self.wait(acquisition)
            self.unresolved_acquisition=None
            if not lease.ok:
                stopped=True  # Explicit rejection did not grant this session control.
                raise RuntimeError(rejected_acquisition_code(lease))
            if lease.profile_hash != self.profile.digest:
                raise RuntimeError('PROFILE_MISMATCH')
            # Service round-trips can span a DDS scheduling gap. Wait for
            # fresh mode, input, feedback and recorder samples before moving.
            startup_input_after=self.now()
            startup_deadline=time.monotonic()+.7
            while True:
                if self.mode_state and self.mode_state.generation!=session.generation:
                    raise RuntimeError('BIMANUAL_MODE_GENERATION_CHANGED')
                try:
                    self.check()
                    if not self.startup_input_ready(startup_input_after):
                        raise RuntimeError('BIMANUAL_START_INPUT_PENDING')
                    break
                except RuntimeError:
                    if time.monotonic()>=startup_deadline: raise
                    await self.pause()
            submit_revision=await self.execution_revision(lease)
            execution_instance_id=self.execution_instance_id
            self.event('BIMANUAL_STARTED',json.dumps({'session_id':session.identity,
                'teleop_mode':mode.mode,
                'mode_generation':session.generation,'resource_groups':self.groups,
                'collision_scope':'robot_body_only' if isinstance(session,IndependentArmsSession) else self.cfg['collision_scope'],
                'tool_frame':self.cfg['left_frame'],
                'tool_transform':None if isinstance(session,IndependentArmsSession) else self.cfg['left_to_tool'],
                'position_scale':self.cfg['position_scale'],'rotation_scale':1.,
                'tracking_feedback':self.cfg.get('tracking_feedback','measured'),
                'vr_tool_mapping':self.cfg.get('vr_tool_mapping','legacy_wrist'),
                'pose_filter':self.cfg.get('pose_filter') if self.input_source=='vr' else None,
                'pose_filter_space':('per_hand_robot_pose' if isinstance(session,IndependentArmsSession)
                    else 'paired_controller_pose') if self.input_source=='vr' else None,
                'mapping_frame':'robot_base','geometry_kind':self.cfg.get('demo',{}).get('geometry_kind','shovel'),
                'max_integration_interval':reference.max_interval,'max_sample_gap':reference.max_sample_gap,
                'right_axial_grasp':bool(session.axial),
                'grip_actuation':'kinematic_constraint_only'}),goal.request.task_id)
            started=time.monotonic()
            next_renewal=started
            pending_at=renewal_at=0.
            while True:
                now=time.monotonic()
                if goal.is_cancel_requested: canceled=True;break
                if now-started >= goal.request.duration: break
                self.check(require_input=self.pause_control.phase=='follow')
                if self.mode_state.generation != session.generation:
                    raise RuntimeError('BIMANUAL_MODE_GENERATION_CHANGED')
                s=self.state
                if s.command_id.startswith(session.identity+'_') and s.state=='FAILED':
                    raise RuntimeError(s.code)
                if (s.instance_id!=execution_instance_id or not s.lease_active or
                        s.lease_epoch!=lease.epoch):
                    raise RuntimeError('BIMANUAL_EXECUTION_AUTHORITY_CHANGED')
                if (pending is not None and self.pause_control.phase!='pausing' and
                        now-pending_at>.7):
                    raise RuntimeError('BIMANUAL_SUBMIT_TIMEOUT')
                if retrying_stale and not retry_budget_open(self.now()):
                    raise RuntimeError('BIMANUAL_RESULT_STALE')
                if deferral is not None and now>=reference_deadline:
                    raise RuntimeError('BIMANUAL_SOLVE_DEFERRED_TIMEOUT')
                if renewal is not None:
                    if renewal.done():
                        if not renewal.result().ok: raise RuntimeError('LEASE_RENEW_FAILED')
                        renewal=None
                    elif now-renewal_at>self.cfg.get('lease_renewal_timeout_s',.7): raise RuntimeError('LEASE_RENEW_TIMEOUT')
                if now>=next_renewal and renewal is None:
                    renewal=self.lease_client.call_async(Lease.Request(operation='renew',
                        lease_id=lease.lease_id,epoch=lease.epoch))
                    renewal_at,next_renewal=now,now+self.cfg.get('lease_renewal_period_s',.3)
                if self.pause_control.phase == 'pausing':
                    end_deferral('intent_interrupted')
                    worker_token+=1
                    self.worker_result=None
                    awaiting=''
                    ok,settled,submit_revision=await self.stop_pending(lease,pending,submit_revision)
                    accepted+=settled
                    pending=None
                    if not ok:
                        raise RuntimeError('BIMANUAL_PAUSE_STOP_UNCONFIRMED')
                    self.worker_result=None
                    reference.reset()
                    pending_reference=None
                    session.reanchor()
                    self.pause_control.confirm_stopped()
                    self.event('BIMANUAL_PAUSED','STOP_CONFIRMED',goal.request.task_id)
                if self.pause_control.phase == 'paused':
                    goal.publish_feedback(TeleopAction.Feedback(session_id=session.identity,
                        mode='paused:'+session.grasp_mode,accepted_commands=accepted))
                    await self.pause()
                    continue
                if self.pause_control.phase == 'waiting_input':
                    frame_stamp=(self.tool_frame.stamp if self.tool_frame else float('-inf')) if self.input_source=='tool_pose' else min(
                        (f.stamp for f in self.frames.values()),default=float('-inf'))
                    frame_seq=(self.tool_frame.seq if self.tool_frame else -1) if self.input_source=='tool_pose' else min(
                        (f.seq for f in self.frames.values()),default=-1)
                    if frame_seq <= session.seq or not self.pause_control.accepts(frame_stamp):
                        if self.now()-self.pause_control.resume_after > self.cfg['input_max_age']:
                            raise RuntimeError('TOOL_RESUME_INPUT_TIMEOUT')
                        await self.pause()
                        continue
                    self.check()
                    self.event('BIMANUAL_RESUMED','FRESH_INPUT',goal.request.task_id)
                if self.input_source == 'tool_pose':
                    session.ingest(self.tool_frame,self.now())
                else:
                    left,right=self.frames['left'],self.frames['right']
                    if left.source_id != right.source_id or left.seq != right.seq:
                        await self.pause()
                        continue
                    arrivals=self.frame_arrivals
                    left_entry,right_entry=arrivals.get('left'),arrivals.get('right')
                    session.ingest(left,right,self.now())
                if session.grasp_generation != last_grasp_generation:
                    end_deferral('grasp_changed')
                    worker_token+=1
                    self.worker_result=None
                    awaiting=''
                    ok,settled,submit_revision=await self.stop_pending(lease,pending,submit_revision)
                    accepted+=settled
                    pending=None
                    if not ok:
                        raise RuntimeError('BIMANUAL_GRASP_STOP_UNCONFIRMED')
                    self.worker_result=None
                    reference.reset()
                    pending_reference=None
                    if isinstance(session,IndependentArmsSession):session.reanchor(preserve_active=True)
                    else:session.reanchor()
                    last_grasp_generation=session.grasp_generation
                    self.event('BIMANUAL_GRASP_REQUESTED',json.dumps({
                        'mode':session.grasp_mode,'generation':last_grasp_generation,
                        'simulated':self.simulation,'physical_gripper_command':False}),goal.request.task_id)
                    continue
                if session.mode != last_mode:
                    if session.mode == 'idle':
                        end_deferral('clutch_released')
                        worker_token+=1
                        self.worker_result=None
                        awaiting=''
                        ok,settled,submit_revision=await self.stop_pending(lease,pending,submit_revision)
                        accepted+=settled
                        pending=None
                        if not ok:
                            raise RuntimeError('BIMANUAL_HOLD_UNCONFIRMED')
                        self.worker_result=None
                        reference.reset()
                        pending_reference=None
                    last_mode=session.mode
                    self.event('BIMANUAL_CLUTCH',session.mode,goal.request.task_id)
                # Validate source/clutch/grasp transitions before a receipt can
                # advance local integration. A submitted command may already
                # have executed; stop/settle it without reviving its reference.
                if pending is not None and self.pause_control.phase!='pausing':
                    if pending.done():
                        reply_observed=time.monotonic()
                        reply=pending.result()
                        if not reply.accepted: raise RuntimeError(reply.code)
                        if not work_stamp<=self.now()<work_stamp+self.cfg['command_max_age']:
                            raise RuntimeError('BIMANUAL_SUBMIT_EXPIRED')
                        reference.accept(*pending_reference)
                        reference_deadline=work_sampled_monotonic+reference.max_sample_gap
                        end_deferral('software_acceptance')
                        submit_revision=max(submit_revision,reply.revision)
                        if self.trajectory_reference:
                            trajectory_bootstrap=False
                            trajectory_reference_deadline=time.monotonic()+reference.max_sample_gap
                        self.event('BIMANUAL_SUBMIT_TIMING',json.dumps({
                            'input_seq':work_seq,'reference_sampled_at':reference.sampled_at,
                            'acceptance_scope':'software_execution_service',
                            'executor_instance_id':execution_instance_id,'lease_epoch':lease.epoch,
                            'source_stamp':work_stamp,'source_valid_for_s':self.cfg['command_max_age'],
                            'acknowledged_at':self.now(),'submit_round_trip_s':now-pending_at,
                            'rpc_call_monotonic':pending_rpc_at,'reply_observed_monotonic':reply_observed,
                            'sampled_monotonic':work_sampled_monotonic,'input_pair':work_pair,'solve_span':pending_span,
                            'server_monotonic_s':now}),goal.request.task_id,command.command_id)
                        pending_reference=None
                        accepted+=1
                        pending=None
                s=self.state
                if (s.command_id.startswith(session.identity+'_') and s.state=='FAILED'):
                    raise RuntimeError(s.code)
                if self.worker_result is not None:
                    kind,token,value=self.worker_result
                    self.worker_result=None
                    if token==worker_token and session.mode=='follow' and awaiting:
                        geometry=(self.worker.diagnostic[1] if self.worker.diagnostic and
                                  self.worker.diagnostic[0]==token else None)
                        if geometry is not None and geometry['scale']<1.:
                            self.event('BIMANUAL_GEOMETRY_STEP',json.dumps(dict(geometry,
                                input_seq=work_seq,control_sampled_at=work_sampled_at)),goal.request.task_id)
                        admission=None
                        if kind=='result' and awaiting=='solve':
                            # A solver result is bounded against its sampled
                            # feedback. Recheck the complete candidate against
                            # the current observation before any submission.
                            self.check(require_input=self.pause_control.phase=='follow')
                            s=self.state
                            if (s.instance_id!=execution_instance_id or not s.lease_active or
                                    s.lease_epoch!=lease.epoch):
                                raise RuntimeError('BIMANUAL_EXECUTION_AUTHORITY_CHANGED')
                            positions,metrics=value
                            if len(positions)!=len(self.names) or not all(math.isfinite(q) for q in positions):
                                raise RuntimeError('BIMANUAL_NONFINITE_RESULT')
                            measured=dict(zip(s.joints.name,s.joints.position))
                            limit=float(self.cfg.get('max_reference_error',.15))
                            if not math.isfinite(limit) or limit<=0:
                                raise RuntimeError('BIMANUAL_REFERENCE_LIMIT_CONFIG')
                            hard_limits=joint_reference_limits(self.names,limit,self.cfg.get('joint_reference_error_limits',{}))
                            leads=[abs(q-measured[n]) for n,q in zip(self.names,positions)]
                            executed=None
                            # No servo trajectory exists before the first accepted
                            # target; use the authenticated hold/goal guard once.
                            if self.trajectory_reference and not trajectory_bootstrap:
                                from bindu_runtime.stop_evidence import sampled_nominal_reference
                                if trajectory_reference_deadline is None:
                                    trajectory_reference_deadline=reference_deadline
                                sample=sampled_nominal_reference(s,self.names,lease.epoch,self.now(),
                                    self.cfg['feedback_max_age'],wait_until=trajectory_reference_deadline,
                                    steady_now=time.monotonic())
                                if sample is None:
                                    self.event('BIMANUAL_REFERENCE_WAIT',json.dumps(dict(
                                        stage='admission',input_seq=work_seq,lease_epoch=lease.epoch,
                                        state_stamp=seconds(s.stamp),state_age_s=self.now()-seconds(s.stamp),
                                        feedback_age_s=self.now()-seconds(s.feedback_stamp),
                                        reference_stamp=seconds(s.reference.header.stamp),
                                        reference_age_s=self.now()-seconds(s.reference.header.stamp),
                                        reference_count=len(s.reference.name),expected_count=len(self.names),
                                        remaining_s=trajectory_reference_deadline-time.monotonic())),goal.request.task_id)
                                    awaiting=''
                                    await self.pause()
                                    continue
                                executed,_=sample
                            reference_lead,budgets=reference_tracking_budget(work_reference,
                                tuple(measured[n] for n in self.names),max(hard_limits),executed=executed,
                                target_limit=self.cfg.get('max_target_lead_error',limit))
                            admission=dict(feedback_stamp=seconds(s.feedback_stamp),
                                feedback={n:measured[n] for n in self.names},
                                candidate_lead_rad=max(leads),reference_lead_rad=reference_lead,
                                reference_basis='executed' if executed is not None else 'accepted_target',
                                target_lead_rad=max(abs(q-measured[n]) for n,q in zip(self.names,work_reference)),
                                candidate_budget_rad=list(budgets),
                                worst_candidate_joint=self.names[max(range(len(leads)),key=leads.__getitem__)],
                                reserve_rad=.8*self.cfg.get('max_target_lead_error',limit),hard_limit_rad=max(hard_limits),
                                joint_hard_limits_rad=dict(zip(self.names,hard_limits)))
                            tracking=work_reference if executed is None else executed
                            if any(abs(q-measured[n])>bound for n,q,bound in zip(self.names,tracking,hard_limits)):
                                kind,value='error','BIMANUAL_REFERENCE_TRACKING_ERROR'
                            elif any(lead>budget+1e-9 for lead,budget in zip(leads,budgets)):
                                kind,value='error','BIMANUAL_RESULT_FEEDBACK_CHANGED'
                        if kind=='error':
                            if awaiting=='solve' and (value in ('BIMANUAL_QP_DEFERRED','BIMANUAL_RESULT_FEEDBACK_CHANGED') or
                                                     value.startswith('BIMANUAL_QP_TIMEOUT:')):
                                # A deferred candidate is not device stop evidence.
                                # The previously accepted motion may still run
                                # under its original interface/expiry. Nothing
                                # below resubmits it or authorizes a hold.
                                if (pending is not None or s.state=='STOPPING' or
                                        s.state=='FAILED' and s.command_id.startswith(session.identity+'_')):
                                    raise RuntimeError('BIMANUAL_SOLVE_DEFERRED_UNCONFIRMED')
                                checked_ros = self.now()
                                if (not 0<=checked_ros-work_sampled_at<=reference.max_interval or
                                        not 0<=now-work_sampled_monotonic<=reference.max_interval):
                                    report_stale_result(checked_ros, 'deferred')
                                    raise RuntimeError('BIMANUAL_RESULT_STALE')
                                if reference_deadline is None or now>=reference_deadline:
                                    raise RuntimeError('BIMANUAL_SOLVE_DEFERRED_TIMEOUT')
                                if deferral is None:
                                    deferral=dict(count=0,started_at=now,first_input_seq=work_seq,
                                        deadline_monotonic=reference_deadline,
                                        count_limit=math.ceil((reference_deadline-now)/WORKER_POLL_PERIOD),
                                        count_limit_basis='remaining_reference_budget / worker_poll_period')
                                    self.event('BIMANUAL_SOLVE_DEFERRED',json.dumps({
                                        'code':value,'input_seq':work_seq,'input_stamp':work_stamp,
                                        'control_sampled_at':work_sampled_at,'integration_dt':work_dt,
                                        'sample_gap_s':work_gap,'grasp_mode':session.grasp_mode,
                                        'feedback':work_feedback,'joint_names':self.names,
                                        'reference':work_reference,'target':work_target,
                                        'execution_state':s.state,'execution_command_id':s.command_id,
                                        'stop_confirmed':False,'waiting_policy':'no_new_command_original_contract_expires',
                                        'deadline_monotonic':reference_deadline,
                                        'count_limit':deferral['count_limit'],'admission':admission}),goal.request.task_id)
                                deferral['count']+=1
                                deferral['last_input_seq']=work_seq
                                if deferral['count']>=deferral['count_limit']:
                                    raise RuntimeError('BIMANUAL_SOLVE_DEFERRED_LIMIT')
                                awaiting=''
                                # Keep the accepted reference/time unchanged.
                                # work_seq requires a fresh frame; source TTL,
                                # execution failure and sample-gap budgets all
                                # continue to run. Never resubmit an old hold.
                                await self.pause()
                                continue
                            self.event('BIMANUAL_WORK_REJECTED',json.dumps({
                                'code':value,'operation':awaiting,'input_seq':work_seq,'input_stamp':work_stamp,
                                'constraint':geometry.get('constraint') if geometry else None,
                                'timing':geometry.get('timing') if geometry else None,
                                'control_sampled_at':work_sampled_at,'integration_dt':work_dt,'sample_gap_s':work_gap,
                                'grasp_mode':session.grasp_mode,'feedback':work_feedback,
                                'joint_names':self.names,'reference':work_reference,
                                'execution_reference':work_execution_reference,'target':work_target,
                                'admission':admission}),goal.request.task_id)
                            raise RuntimeError(value)
                        if awaiting=='capture':
                            if not 0 <= self.now()-work_sampled_at <= reference.max_sample_gap:
                                raise RuntimeError('BIMANUAL_CAPTURE_STALE')
                            session.capture(value)
                            # No motion was submitted while capturing. Start the
                            # integration clock here; capture latency is not dt.
                            reference.capture(work_positions,self.now())
                            reference_deadline=time.monotonic()+reference.max_sample_gap
                            trajectory_bootstrap=True
                            trajectory_reference_deadline=None
                            trajectory_sample_at=None
                            self.event('BIMANUAL_CAPTURED',json.dumps({'tool_pose':value.tolist(),
                                'measured_grasp_policy':self.cfg.get('measured_grasp_policy','enforce'),
                                'feedback':work_feedback,
                                'dual_grasp_reference':(self.worker.grasp_checkpoint[1].tolist()
                                    if self.cfg.get('left_axial_grasp') and session.grasp_mode=='right_axial'
                                    and self.worker.grasp_checkpoint and self.worker.grasp_checkpoint[1] is not None else None),
                                'capture_reference':dict(zip(self.names,work_positions)),
                                'capture_basis':'confirmed_hold' if work_reference is not None else 'measured',
                                'input_stamp':session.stamp,'input_seq':session.seq,'input_source_id':session.source,
                                'grasp_mode':session.grasp_mode,
                                'controller_pose':session.anchor_input.tolist(),
                                'raw_controller_pose':session.raw_input.tolist() if self.input_source=='vr' else None,
                                'pose_filter':self.cfg.get('pose_filter') if self.input_source=='vr' else None,
                                'pose_filter_state':([hand.pose_filter.snapshot() if hand.pose_filter else None
                                    for hand in session.hands] if isinstance(session,IndependentArmsSession) else
                                    session.pose_filter.snapshot() if isinstance(session,BimanualSession) and session.pose_filter else None),
                                'controller_anchors':([value.tolist() if value is not None else None
                                    for value in session.anchors] if isinstance(session,IndependentArmsSession) else None),
                                'robot_anchors':([value.tolist() if value is not None else None
                                    for value in session.robot_anchors] if isinstance(session,IndependentArmsSession) else None),
                                'control_point_in_tool_m':session.control_point_in_tool.tolist() if isinstance(session,BimanualSession) else None,
                                'feedback_sampled_at':work_sampled_at,'capture_completed_at':reference.sampled_at,
                                'input_after_capture':reference.input_after_capture,
                                'grasp_generation':session.grasp_generation,
                                'direction_reference':self.cfg.get('direction_reference','fixed'),
                                'latched_operator_yaw_rad':([hand.mapping_yaw for hand in session.hands]
                                    if isinstance(session,IndependentArmsSession) else getattr(session,'mapping_yaw',None)),
                                'heading_input':([hand.heading_input for hand in session.hands]
                                    if isinstance(session,IndependentArmsSession) else getattr(session,'heading_input',None)),
                                'grasp_continuation':getattr(session,'resumed_grasp',False)}),goal.request.task_id)
                        else:
                            # A newer VR frame does not invalidate a bounded,
                            # same-grasp solve. Clutch/mode changes clear awaiting.
                            # Discarded results never advance the accepted reference.
                            if (work_stamp >= self.now()-self.cfg['command_max_age'] and pending is None):
                                checked_ros = self.now()
                                age = checked_ros-work_sampled_at
                                if not 0 <= age <= reference.max_interval:
                                    discard = (age > reference.max_interval and not retrying_stale
                                               and s.state != 'STOPPING' and retry_budget_open(checked_ros))
                                    report_stale_result(checked_ros, 'candidate', discarded=discard)
                                    if not discard:
                                        raise RuntimeError('BIMANUAL_RESULT_STALE')
                                    # Keep work_seq and the last accepted reference. Only a new
                                    # input may start another solve within the original deadline.
                                    retrying_stale = True
                                    awaiting = ''
                                    await self.pause()
                                    continue
                                if retrying_stale and not retry_budget_open(checked_ros):
                                    raise RuntimeError('BIMANUAL_RESULT_STALE')
                                positions,metrics=value
                                command=MotionCommand(schema_version=2, runtime_mode=self.runtime_mode,
                                    command_id=session.identity+'_'+str(token),
                                    task_id=goal.request.task_id,observation_id=str(token),
                                    profile_hash=self.profile.digest,lease_id=lease.lease_id,epoch=lease.epoch,
                                    expected_revision=submit_revision,mode='joint_target',resource_group='',resource_groups=list(self.groups),
                                    stamp=stamp(work_stamp),valid_for=self.cfg['command_max_age'],
                                    joint_names=list(self.names),positions=list(positions),
                                    rigid_reference=(self.trajectory_reference and
                                        self.cfg.get('rigid_reference_prediction',False) and
                                        mode.mode=='bimanual_tool' and session.grasp_mode=='rigid'))
                                request=SubmitMotion.Request(command=command)
                                pending_span=geometry.get('solve_span') if geometry else None
                                pending_rpc_at=time.monotonic()
                                pending=self.submit_client.call_async(request)
                                pending_reference=(positions,work_sampled_at)
                                pending_at=now
                                self.event('BIMANUAL_QP_RESULT',json.dumps({'solve_us':metrics[0],
                                    'timing':geometry.get('timing') if geometry else None,
                                    'geometry_step':geometry if geometry and geometry['scale']<1. else None,
                                    'relative_error':None if isinstance(session,IndependentArmsSession) else metrics[1],
                                    'relative_error_source':None if isinstance(session,IndependentArmsSession) else
                                        ('accepted_reference' if self.cfg.get('reference_kinematics') else 'measured'),
                                    'tracking_feedback':self.cfg.get('tracking_feedback','measured'),
                                    'geometry_step_scale':geometry['scale'] if geometry else 1.,
                                    'ground_target_limit':geometry.get('ground_target_limit') if geometry else None,
                                    'admission':admission,
                                    'teleop_mode':mode.mode,'recovery_scale':metrics[2],
                                    'input_stamp':work_stamp,'input_seq':work_seq,'integration_dt':work_dt,
                                    'sample_gap_s':work_gap,
                                    'control_sampled_at':work_sampled_at,'result_received_at':self.now(),
                                    'result_age_s':self.now()-work_sampled_at,
                                    'joint_names':self.names,'positions':positions,
                                    'reference':work_reference,'feedback':work_feedback,
                                    'execution_reference':work_execution_reference,
                                    'target':work_target}),
                                    goal.request.task_id,command.command_id)
                        awaiting=''
                if (session.mode=='follow' and session.anchor_input is not None and
                        not self.worker.busy and not awaiting and
                        pending is None and (session.seq != work_seq or session.anchor_tool is None)):
                    measured=dict(zip(s.joints.name,s.joints.position))
                    worker_token+=1
                    operation='capture' if session.anchor_tool is None else 'solve'
                    sampled_at=self.now()
                    sampled_monotonic=time.monotonic()
                    # A capture and this loop can share a clock tick. The next
                    # fresh controller frame will provide a positive interval.
                    if operation=='solve' and sampled_at<=reference.sampled_at:
                        await self.pause()
                        continue
                    if operation=='solve' and not reference.permits_input(session.stamp):
                        # Stop raises the executor's timestamp fence. A frame
                        # already queued during FK capture must not cross it.
                        # Wait for real input; never relabel its timestamp.
                        await self.pause()
                        continue
                    gap=sampled_at-reference.sampled_at if operation=='solve' else None
                    if gap is not None and gap>.08:
                        self.event('BIMANUAL_SAMPLE_GAP',json.dumps({
                            'sample_gap_s':gap,'max_sample_gap_s':reference.max_sample_gap,
                            'max_integration_interval_s':reference.max_interval,
                            'reference_sampled_at':reference.sampled_at,'control_sampled_at':sampled_at,
                            'server_monotonic_s':time.monotonic(),'input_seq':session.seq,
                            'input_stamp':session.stamp,'input_age_s':sampled_at-session.stamp,
                            'feedback_stamp':seconds(s.feedback_stamp),'feedback_age_s':sampled_at-seconds(s.feedback_stamp),
                            'will_reject':gap>reference.max_sample_gap}),goal.request.task_id)
                    execution_sample=None
                    if operation=='solve' and self.trajectory_reference and not trajectory_bootstrap:
                        from bindu_runtime.stop_evidence import sampled_nominal_reference
                        if trajectory_reference_deadline is None:
                            trajectory_reference_deadline=time.monotonic()+reference.max_sample_gap
                        sample=sampled_nominal_reference(s,self.names,lease.epoch,sampled_at,
                            self.cfg['feedback_max_age'],wait_until=trajectory_reference_deadline,
                            steady_now=time.monotonic())
                        if sample is None:
                            await self.pause()
                            continue
                        actual,actual_stamp=sample
                        if (trajectory_sample_at is not None and actual_stamp<=trajectory_sample_at or
                                actual_stamp>=sampled_at):
                            if time.monotonic()>=trajectory_reference_deadline:
                                raise RuntimeError('SNOWBOT_TRAJECTORY_REFERENCE_NOT_ADVANCING')
                            await self.pause()
                            continue
                        # Keep integrating from accepted goals. Replacing them with
                        # the lagging servo sample each cycle erases planned progress
                        # and makes each tiny target a new rest-to-rest move.
                        # Still require fresh advancing, lease-bound servo feedback;
                        # QP measured tracking/geometry and device limits stay active.
                        trajectory_sample_at=actual_stamp
                        trajectory_reference_deadline=None
                        execution_sample=dict(positions=actual,stamp=actual_stamp,epoch=lease.epoch)
                    baseline,dt=reference.step(sampled_at) if operation=='solve' else (None,None)
                    if operation=='capture' and self.trajectory_reference:
                        baseline=await self.held_reference(lease,submit_revision)
                        # The request yields: use current measured feedback and
                        # retain all normal input/feedback checks before capture.
                        self.check()
                        measured=dict(zip(self.state.joints.name,self.state.joints.position))
                        sampled_at=self.now()
                        sampled_monotonic=time.monotonic()
                    work_submitted_monotonic = time.monotonic()
                    if self.worker.submit(operation,worker_token,measured,session.target,
                                          reference=baseline,dt=dt,grasp_mode=session.grasp_mode,
                                          target_stamp=session.stamp,
                                          execution_reference=(execution_sample['positions']
                                              if execution_sample is not None else None)):
                        awaiting=operation
                        work_seq,work_stamp=session.seq,session.stamp
                        work_pair=None
                        if (self.input_source=='vr' and left_entry and right_entry
                                and left_entry[0] is left and right_entry[0] is right
                                and work_seq==left.seq and work_stamp==max(left.stamp,right.stamp)):
                            work_pair=dict(source_id=left.source_id,seq=left.seq,
                                left_callback_monotonic=left_entry[1],right_callback_monotonic=right_entry[1])
                        work_sampled_at,work_dt=sampled_at,dt
                        work_sampled_monotonic=sampled_monotonic
                        work_gap=gap
                        work_positions=(baseline if operation=='capture' and baseline is not None else
                                        tuple(measured[n] for n in self.names))
                        work_feedback,work_reference=measured,baseline
                        work_execution_reference=execution_sample
                        work_target=None if session.target is None else session.target.ravel().tolist()
                goal.publish_feedback(TeleopAction.Feedback(session_id=session.identity,
                    mode=(('capturing' if session.mode=='follow' and session.anchor_tool is None else session.mode)
                          +(':'+session.grasp_mode if session.axial or isinstance(session,IndependentArmsSession) else '')),
                    accepted_commands=accepted))
                await self.pause()
            result.code='CANCELED' if canceled else 'TELEOP_SESSION_COMPLETE'
        except Exception as exc:
            result.code=no_grant_code(waiting_epoch,str(exc)) if waiting_epoch is not None else str(exc)
            if result.code=='BIMANUAL_MODE_NOT_SELECTED':
                mode=self.mode_state
                self.cleanup_event('BIMANUAL_MODE_DIAGNOSTIC',json.dumps({
                    'mode':mode.mode if mode else '', 'phase':mode.phase if mode else '',
                    'generation':mode.generation if mode else None,
                    'age':self.now()-seconds(mode.stamp) if mode else None}),
                    goal.request.task_id)
        finally:
            try:
                try:
                    end_deferral('session_ended')
                except Exception as exc:
                    if getattr(result,'code','') in ('','TELEOP_SESSION_COMPLETE','CANCELED'):
                        result.code='BIMANUAL_DIAGNOSTIC_FAILED:'+str(exc)
                    self.cleanup_event('BIMANUAL_DIAGNOSTIC_FAILED',str(exc),goal.request.task_id)
            finally:
                try:
                    if acquisition is not None and lease is None:
                        # Settle the exact unknown request without inferring its
                        # outcome from an idle/replacement executor snapshot.
                        stopped=False
                        try:
                            lease=await self.wait(acquisition)
                            self.unresolved_acquisition=None
                            stopped=not lease.ok
                            if stopped:
                                code=rejected_acquisition_code(lease)
                                if code.startswith('BIMANUAL_LEASE_NOT_ACQUIRED:'):result.code=code
                        except Exception as exc:
                            self.unresolved_acquisition=(acquisition,self.execution_instance_id,startup_requested)
                            self.cleanup_event('BIMANUAL_LEASE_UNCONFIRMED',
                                session.identity+':'+str(exc),goal.request.task_id)
                    if lease is not None and lease.ok:
                        stopped=await self.stop(lease,release=True)
                    if pending is not None:
                        try:
                            if (await self.wait(pending)).accepted: accepted+=1
                        except Exception as exc:
                            self.cleanup_event('BIMANUAL_SUBMIT_UNCONFIRMED',
                                session.identity+':'+str(exc),goal.request.task_id)
                except Exception as exc:
                    stopped=False
                    self.cleanup_event('BIMANUAL_CLEANUP_FAILED',str(exc),goal.request.task_id)
                finally:
                    stopped=stopped and not getattr(self,'stop_unconfirmed',False)
                    if not stopped:
                        self.stop_unconfirmed=True
                        result.code+=':STOP_UNCONFIRMED'
                    self.busy=False
                    result.accepted_commands=accepted
                    result.success=result.code=='TELEOP_SESSION_COMPLETE'
                if canceled and stopped and result.code=='CANCELED' and isinstance(session,BimanualSession):
                    self.grasp_continuation=session.stopped_continuation(self.now())
                self.cleanup_event('BIMANUAL_ENDED',json.dumps({'session_id':session.identity,
                    'code':result.code,'accepted':accepted}),goal.request.task_id)
        if result.success: goal.succeed()
        elif canceled and stopped: goal.canceled()
        else: goal.abort()
        return result

    def destroy_node(self):
        self.worker.close()
        return super().destroy_node()


def main():
    # Configure this process before ROS initialization; preserve site overrides.
    os.environ.setdefault('RMW_FASTRTPS_PUBLICATION_MODE','ASYNCHRONOUS')
    # All service waits yield and numerical work lives in a separate process.
    # Serialize callbacks like ExecutionNode: multiple executor threads can
    # starve fresh state/input callbacks behind the high-frequency polling timer.
    spin(BimanualToolNode, threaded=False)
