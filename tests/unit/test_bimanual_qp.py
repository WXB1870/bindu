"""Native integration gate; skips when the optional QP package is not installed."""
from snowbot_hardware.parameters import load_mode_config
from bindu_contracts.teleoperation import load_tool_config
from bindu_contracts.resources import package_share
from tests.support.paths import ROOT
import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from bindu_contracts.profile import Profile
from bindu_kinematics.bimanual import BimanualQP, NativeConfig, check_abi
from unittest.mock import Mock, patch
from dataclasses import replace
import queue
import gc
import weakref
import time
from types import SimpleNamespace as S
from bindu_kinematics.bimanual_worker import BimanualWorker


class DualAxialGripTests(unittest.TestCase):
    def test_requires_configured_simulation_before_loading_native_code(self):
        for cfg in ({'left_axial_grasp':{}},
                    {'left_axial_grasp':{},'simulation_only':True,'grasp_reference_source':'measured_axial'}):
            with self.assertRaisesRegex(ValueError,'DUAL_AXIAL_REQUIRES_CONFIGURED_SIMULATION'):
                BimanualQP(cfg,None)

    def test_both_rolls_are_free_but_slip_tilt_and_parallel_axes_are_rejected(self):
        from scipy.spatial.transform import Rotation
        def pose(rotation=None,point=(0.,0.,0.)):
            t=np.eye(4);t[:3,3]=point
            if rotation is not None:t[:3,:3]=rotation
            return t
        qp=object.__new__(BimanualQP)
        qp.left_grip=pose(point=(.119,0.,0.));qp.right_grip=qp.left_grip.copy()
        qp.left_tool_grip=pose(Rotation.from_rotvec([-np.pi/2,0,0]).as_matrix(),(0,0,1.2))
        qp.tool_grip=pose(point=(0,0,.86))
        mount=qp.left_grip @ np.linalg.inv(qp.left_tool_grip)
        relative=mount @ qp.tool_grip @ np.linalg.inv(qp.right_grip)
        for left_roll,right_roll in ((0.,0.),(1.4,-2.),(-2.3,.7)):
            rz=lambda angle:pose(Rotation.from_rotvec([0,0,angle]).as_matrix())
            left=qp.left_grip @ rz(left_roll) @ np.linalg.inv(qp.left_grip)
            right=relative @ qp.right_grip @ rz(right_roll) @ np.linalg.inv(qp.right_grip)
            distance,angle=qp._dual_grip_error(np.linalg.inv(left) @ right)
            self.assertLess(distance,1e-12);self.assertLess(angle,1e-12)
        slipped=relative.copy();slipped[:3,3]+=mount[:3,2]*.02
        self.assertAlmostEqual(qp._dual_grip_error(slipped)[0],.02)
        tilted=relative @ qp.right_grip @ pose(Rotation.from_rotvec([.1,0,0]).as_matrix()) @ np.linalg.inv(qp.right_grip)
        self.assertAlmostEqual(qp._dual_grip_error(tilted)[1],.1)
        parallel=relative @ qp.right_grip @ pose(Rotation.from_rotvec([np.pi/2,0,0]).as_matrix()) @ np.linalg.inv(qp.right_grip)
        with self.assertRaisesRegex(ValueError,'AXES_DEGENERATE'):qp._dual_grip_error(parallel)


class TrackingFeedbackConfigTests(unittest.TestCase):
    def test_unknown_feedback_source_is_rejected_before_loading_native_code(self):
        for source in ('actual', '', None, True, []):
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, 'TRACKING_FEEDBACK_CONFIG'):
                BimanualQP(dict(tracking_feedback=source), None)

    def test_reference_tracking_requires_reference_kinematics(self):
        for source in ('reference','measured_task','measured_shared'):
            with self.subTest(source=source), self.assertRaisesRegex(ValueError,
                    'REFERENCE_TRACKING_REQUIRES_REFERENCE_KINEMATICS'):
                BimanualQP(dict(tracking_feedback=source), None)


class ExecutedReferenceTrackingTests(unittest.TestCase):
    """Recorded target reversals with healthy, distinct servo references."""
    def solver(self, reference, measured, executed, candidate):
        qp=object.__new__(BimanualQP)
        qp.captured=True;qp.grasp_mode='independent';qp.names=('r',)
        qp.model_names=('r',);qp.nq=1;qp.handle=1
        qp.tracking_feedback='measured_shared';qp.max_interval=.1;qp.max_reference_error=.15
        qp.execution_reference=executed
        qp.limits={'r':(-2.,2.)};qp.speed={'r':1.}
        qp.cfg={'solve_timeout_us':1e6}
        qp._q=lambda feedback:np.array([feedback['r']])
        qp._ptr=lambda value:value
        qp._transform=lambda value:np.array(value)
        qp._check_measured_limits=Mock()
        qp.checked_geometry_step=lambda feedback,ref,out,**kw:(out,1.)
        def native(*args):
            self.radius=args[-4]
            args[-2][:]=candidate;args[-1][:]=(1.,0.,1.)
            return True
        qp.lib=S(bq_solve_feedback=native,bq_destroy=Mock())
        return qp

    def solve(self, reference, measured, executed, candidate):
        qp=self.solver(reference,measured,executed,candidate)
        return qp.solve_independent({'r':measured},np.array([np.eye(4),np.eye(4)]),
                                    active_mask=2,reference=(reference,),dt=.02)

    def test_recorded_reversals_keep_goal_integration_and_accept_only_converging_steps(self):
        for reference,measured,executed in (
                (-.020872491666240868,.1342233121395111,.13301873872200137),
                (.10672223377046086,-.04441353678703308,-.05020025379340311),
                (-.43173563245980606,-.5831523537635803,-.5743889711424819)):
            direction=np.sign(measured-reference)
            with self.subTest(reference=reference):
                out,_=self.solve(reference,measured,(executed,),reference+direction*.01)
                self.assertAlmostEqual(out[0],reference+direction*.01)
                self.assertLess(abs(out[0]-measured),abs(reference-measured))

    def test_existing_transient_error_cannot_grow_and_does_not_reset_to_measured(self):
        out,metrics=self.solve(-.02,.136,(.135,),-.03)
        self.assertAlmostEqual(out[0],-.02)
        self.assertEqual(metrics[2],0.)

    def test_generation_reserves_feedback_movement_before_admission(self):
        # The recorded candidate grew from 0.12 to 0.12731 while geometry ran.
        from bindu_contracts.teleoperation import reference_tracking_budget
        qp=self.solver(.08,0.,(.04,),.12);qp.speed={'r':3.}
        out,_=qp.solve_independent({'r':0.},np.array([np.eye(4),np.eye(4)]),
                                  active_mask=2,reference=(.08,),dt=.02)
        latest=-.00731039047241105
        error,budget=reference_tracking_budget((.08,),(latest,),.15,executed=(.04,))
        self.assertLessEqual(abs(out[0]-latest),budget[0])
        self.assertLessEqual(error,.15)
        self.assertGreater(out[0],.08)

    def test_actual_executed_error_and_legacy_goal_error_still_trip_hard_guard(self):
        for reference,measured,executed in ((0.,0.,(.151,)),(.151,0.,None)):
            with self.subTest(executed=executed),self.assertRaisesRegex(ValueError,'REFERENCE_TRACKING_ERROR'):
                self.solve(reference,measured,executed,reference)

    def test_larger_compliance_envelope_does_not_increase_candidate_advance(self):
        qp=self.solver(.03,0.,(.02,),.12)
        qp.max_reference_error=.22;qp.max_target_lead_error=.1
        out,_=qp.solve_independent({'r':0.},np.array([np.eye(4),np.eye(4)]),
                                  active_mask=2,reference=(.03,),dt=.1)
        self.assertAlmostEqual(out[0],.6*.1)
        # A pre-existing safe displacement may remain while outward advance is zero.
        qp=self.solver(.18,0.,(.17,),.19)
        qp.max_reference_error=.22;qp.max_target_lead_error=.1
        out,metrics=qp.solve_independent({'r':0.},np.array([np.eye(4),np.eye(4)]),
                                       active_mask=2,reference=(.18,),dt=.1)
        self.assertAlmostEqual(out[0],.18)
        self.assertEqual(metrics[2],0.)

    def test_named_arm_bound_keeps_waist_guard_and_candidate_budget(self):
        qp=self.solver(.21,0.,(.20,),.22)
        qp.joint_reference_error_limits={'r':.25}
        out,_=qp.solve_independent({'r':0.},np.array([np.eye(4),np.eye(4)]),
                                  active_mask=2,reference=(.21,),dt=.1)
        self.assertAlmostEqual(out[0],.21)  # Existing displacement cannot grow.
        qp=self.solver(.21,0.,(.251,),.21);qp.joint_reference_error_limits={'r':.25}
        with self.assertRaisesRegex(ValueError,'REFERENCE_TRACKING_ERROR'):
            qp.solve_independent({'r':0.},np.array([np.eye(4),np.eye(4)]),active_mask=2,reference=(.21,),dt=.1)
        # A shared/waist joint without an override still fails at the original .15.
        with self.assertRaisesRegex(ValueError,'REFERENCE_TRACKING_ERROR'):
            self.solve(.15,0.,(.151,),.15)

    def test_invalid_executed_reference_is_not_ignored(self):
        for executed in ((),(float('nan'),),(0.,0.)):
            with self.subTest(executed=executed),self.assertRaisesRegex(ValueError,'REFERENCE_LAYOUT'):
                self.solve(0.,0.,executed,0.)

    def test_one_axis_cannot_borrow_another_axes_transient_budget(self):
        qp=self.solver(0.,0.,(.155,0.),(-.01,.13))
        qp.names=qp.model_names=('r','s');qp.nq=2
        qp.limits={'r':(-2.,2.),'s':(-2.,2.)};qp.speed={'r':1.,'s':10.}
        qp._q=lambda feedback:np.array([feedback[n] for n in qp.names])
        out,_=qp.solve_independent({'r':.156,'s':0.},np.array([np.eye(4),np.eye(4)]),
                                  active_mask=2,reference=(-.02,.01),dt=.02)
        self.assertAlmostEqual(out[1],.09)
        self.assertLess(abs(out[0]-.156),.176)

class InitialCollisionRecoveryTests(unittest.TestCase):
    def policy(self):
        from bindu_kinematics.tool_geometry import InitialSelfCollisionRecovery
        return InitialSelfCollisionRecovery(dict(max_penetration_m=.0005,joint_sample_step_rad=.001,
            max_exit_joint_travel_rad=.02,max_joint_speed_rad_s=.05))

    def test_only_existing_shallow_contacts_may_shrink_until_they_clear(self):
        guard=self.policy();pair=('base','arm')
        guard.observe({'q':0.},{pair:.00015});guard.observe({'q':.001},{pair:.0001})
        guard.observe({'q':.002},{})
        self.assertEqual(guard.report()['cleared_at_joint_travel_rad'],.002)
        with self.assertRaisesRegex(ValueError,'NEW_CONTACT'):
            guard.observe({'q':.003},{pair:.00001})

    def test_deepening_new_contacts_and_large_steps_are_rejected(self):
        for joints,contacts,reason in (({'q':.001},{('base','arm'):.00016},'DEEPENING'),
                ({'q':.001},{('other','arm'):.00001},'NEW_CONTACT'),({'q':.002},{},'SAMPLE_STEP')):
            with self.subTest(reason=reason):
                guard=self.policy();guard.observe({'q':0.},{('base','arm'):.00015})
                with self.assertRaisesRegex(ValueError,reason):guard.observe(joints,contacts)
        with self.assertRaisesRegex(ValueError,'PENETRATION_LIMIT'):
            self.policy().observe({'q':0.},{('base','arm'):.00051})

    def test_uncleared_and_nonfinite_paths_cannot_be_accepted(self):
        guard=self.policy();guard.observe({'q':0.},{('base','arm'):.0001})
        with self.assertRaisesRegex(ValueError,'EXIT_NOT_CLEAR'):guard.report()
        for i in range(1,21):guard.observe({'q':i*.001},{('base','arm'):.0001})
        with self.assertRaisesRegex(ValueError,'EXIT_NOT_CLEAR'):
            guard.observe({'q':.021},{('base','arm'):.0001})
        with self.assertRaisesRegex(ValueError,'NONFINITE'):
            self.policy().observe({'q':0.},{('base','arm'):float('nan')})

    def test_recorded_collision_has_a_bounded_exit_and_strict_remaining_path(self):
        from bindu_kinematics.tool_geometry import make_collision_checker
        base=package_share('snowbot_bringup')/'config/robots/snowbot'
        config=load_tool_config(base/'bimanual_snowbot_real.json')
        pico=load_mode_config(base/'teleop.json','simulation')
        feedback=json.loads((ROOT/'tests/config/teleoperation/snowbot_prepare_collision.json').read_text())['feedback']
        description=package_share('snowbot_description')/'urdf'
        recipe=dict(config['demo']);recipe['left_grip_in_tool_m']=(np.linalg.inv(np.array(config['left_to_tool']).reshape(4,4)) @ np.r_[recipe['grip_offset_m'],1.])[:3].tolist()
        check=make_collision_checker(description/recipe['display_urdf'],recipe,conservative_convex=True,
                                     tool_present=False,validation_only=True)
        names=list(feedback);start=np.array([feedback[n] for n in names])
        end=np.array([pico['prepare_positions_rad'][n] if n not in ('head_joint_1','head_joint_2','arm_l_joint_8','arm_r_joint_8') else feedback[n] for n in names])
        count=int(np.ceil(np.max(abs(end-start))/.001))
        samples=[dict(t=float(f),q=dict(zip(names,start+f*(end-start))),tool=np.eye(4)) for f in np.linspace(0,1,count+1)]
        with self.assertRaisesRegex(ValueError,'SELF_COLLISION'):
            check(samples)
        result=check(samples,initial_self_collision_recovery=pico['prepare_collision_recovery'])
        recovery=result['self_collision_recovery']
        self.assertLess(max(recovery['initial_contacts'].values()),.0005)
        self.assertLessEqual(recovery['cleared_at_joint_travel_rad'],.02)
        safe=[x for x in samples if max(abs(x['q'][n]-feedback[n]) for n in names)>=.02]
        check(safe)  # No recovery allowance once the initial contact is cleared.
        loaded=make_collision_checker(description/recipe['display_urdf'],recipe,tool_present=True)
        with self.assertRaisesRegex(ValueError,'REQUIRES_UNLOADED'):
            loaded(samples,initial_self_collision_recovery=pico['prepare_collision_recovery'])


class LoadedPreparePathTests(unittest.TestCase):
    def fixture(self, relative_shift=lambda q:0.):
        solver=BimanualQP.__new__(BimanualQP)
        solver.handle=1;solver.model_names=['joint'];solver.nq=1
        solver.limits={'joint':(-1.,1.)};solver.collision_step=.01
        solver.grasp_position_tolerance=.001;solver.grasp_rotation_tolerance=.01
        solver.grasp_reference=np.eye(4);solver.capture=Mock()
        solver._ptr=lambda value:value
        def relative(handle,q,nq,out):
            out[:]=np.eye(4);out[0,3]=relative_shift(q[0]);return 1
        def tool(handle,q,nq,out):
            out[:]=np.eye(4);out[0,3]=q[0];return 1
        solver.lib=S(bq_relative_pose=relative,bq_tool_pose=tool,bq_destroy=Mock())
        solver.collision_check=Mock(return_value={'samples':5})
        return solver

    def test_loaded_path_checks_tool_fk_at_every_sample(self):
        solver=self.fixture()
        result=solver.check_loaded_prepare({'joint':0.},{'joint':.02})
        self.assertTrue(result['coupling_checked']);self.assertTrue(result['tool_present'])
        samples=solver.collision_check.call_args.args[0]
        self.assertEqual(len(samples),5)
        self.assertEqual([s['tool'][0,3] for s in samples],[s['q']['joint'] for s in samples])

    def test_closed_chain_violation_inside_path_is_rejected(self):
        solver=self.fixture(lambda q:.1*np.sin(np.pi*q/.02))
        with self.assertRaisesRegex(ValueError,'PREPARE_TOOL_COUPLING'):
            solver.check_loaded_prepare({'joint':0.},{'joint':.02})
        solver.collision_check.assert_not_called()

    def test_loaded_collision_and_limits_are_not_bypassed(self):
        solver=self.fixture();solver.collision_check.side_effect=ValueError('TOOL_BODY_COLLISION')
        with self.assertRaisesRegex(ValueError,'TOOL_BODY_COLLISION'):
            solver.check_loaded_prepare({'joint':0.},{'joint':.02})
        with self.assertRaisesRegex(ValueError,'PREPARE_JOINT_LIMIT'):
            solver.check_loaded_prepare({'joint':0.},{'joint':2.})


def propose(solver, feedback, target, dt=.01, reference=None):
    if reference is None:
        reference = [feedback[n] for n in solver.names]
    return solver.solve(feedback, target, reference=reference, dt=dt)


class AbiLoadingTests(unittest.TestCase):
    def test_pointer_retains_temporary_array_without_cyclic_garbage(self):
        values=np.arange(4,dtype=np.float64)
        retained=weakref.ref(values)
        pointer=BimanualQP._ptr(values)
        del values
        gc.collect()
        self.assertIsNotNone(retained())
        pointer[2]=7.
        self.assertEqual(retained()[2],7.)
        del pointer
        gc.collect()
        self.assertIsNone(retained())
        values=np.ones(4)
        BimanualQP._ptr(values)  # Warm the ctypes pointer type cache.
        gc.collect()
        enabled=gc.isenabled()
        gc.disable()
        try:
            before=gc.get_count()[0]
            for _ in range(2000):BimanualQP._ptr(values)
            first=gc.get_count()[0]-before
            for _ in range(2000):BimanualQP._ptr(values)
            second=gc.get_count()[0]-before
            # Allow fixed ctypes bookkeeping, but no garbage growth per call.
            self.assertLess(first,16)
            self.assertLess(second-first,5)
        finally:
            if enabled:gc.enable()

    def test_worker_gc_preparation_precedes_ready_and_closes_native_handle(self):
        from bindu_kinematics.bimanual_worker import _run
        events=[]
        requests=Mock();requests.get.return_value=None
        results=S(put=lambda item:events.append(item[0]))
        solver=S(close=lambda:events.append('close'))
        with patch('bindu_kinematics.bimanual.BimanualQP',
                   side_effect=lambda *args:events.append('construct') or solver), \
                patch('bindu_kinematics.bimanual_worker.gc.collect',side_effect=lambda:events.append('collect')), \
                patch('bindu_kinematics.bimanual_worker.gc.freeze',side_effect=lambda:events.append('freeze')):
            _run({},None,requests,results)
        self.assertEqual(events,['construct','collect','freeze','ready','close'])

    def test_missing_and_incompatible_abi_rejected_before_binding(self):
        with self.assertRaisesRegex(ValueError, 'ABI_MISSING'):
            check_abi(object())
        lib = Mock()
        lib.bq_abi_version.return_value = 999
        with self.assertRaisesRegex(ValueError, 'ABI_MISMATCH'):
            check_abi(lib)
        lib.bq_create.assert_not_called()

    def test_shared_motion_weight_rejects_bad_values_and_missing_capability(self):
        for value in (-1.,float('nan'),float('inf'),True,'0.1'):
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'SHARED_MOTION_WEIGHT'):
                BimanualQP({'shared_motion_weight':value},None)
        cfg=json.loads((ROOT/'src/integration/bindu_runtime/config/robots/g1/bimanual_g1_sim.json').read_text())
        profile=Profile.load(ROOT/'src/integration/bindu_runtime/config/robots/g1/g1_provisional_sim.json')
        old=S(bq_abi_version=Mock(return_value=1))
        with patch('bindu_kinematics.bimanual.c.CDLL',return_value=old), \
                self.assertRaisesRegex(ValueError,'SHARED_MOTION_ABI_MISSING'):
            BimanualQP(dict(cfg,shared_motion_weight=.1,library='old.so'),profile)

    def test_coupled_locked_joints_validate_names_and_require_native_capability(self):
        for value in (None, True, 'joint', [''], ['a,b'], ['joint','joint'], [1], [[]]):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError,'COUPLED_LOCKED_JOINTS_CONFIG'):
                BimanualQP({'coupled_locked_joints':value},None)
        cfg=json.loads((ROOT/'src/integration/bindu_runtime/config/robots/g1/bimanual_g1_sim.json').read_text())
        profile=Profile.load(ROOT/'src/integration/bindu_runtime/config/robots/g1/g1_provisional_sim.json')
        with self.assertRaisesRegex(ValueError,'COUPLED_LOCKED_JOINTS_CONFIG'):
            BimanualQP(dict(cfg,coupled_locked_joints=['unknown']),profile)
        old=S(bq_abi_version=Mock(return_value=1))
        with patch('bindu_kinematics.bimanual.c.CDLL',return_value=old), \
                self.assertRaisesRegex(ValueError,'COUPLED_LOCKED_JOINTS_ABI_MISSING'):
            BimanualQP(dict(cfg,coupled_locked_joints=[profile.groups['waist'][0]],library='old.so'),profile)

    def test_coupled_lock_configuration_reaches_native_and_propagates_rejection(self):
        solver=object.__new__(BimanualQP);solver.handle=1
        solver.coupled_locked_joints=('yaw','pitch')
        solver.lib=S(bq_coupled_locked_joints=Mock(return_value=1),bq_destroy=Mock())
        solver._apply_coupled_locked_joints()
        solver.lib.bq_coupled_locked_joints.assert_called_once_with(1,b'yaw,pitch')
        solver.lib.bq_coupled_locked_joints.return_value=0
        solver._error=lambda:'invalid locked joint'
        with self.assertRaisesRegex(ValueError,'COUPLED_LOCKED_JOINTS:invalid locked joint'):
            solver._apply_coupled_locked_joints()
        solver.coupled_locked_joints=()
        solver.lib.bq_coupled_locked_joints.reset_mock()
        solver._apply_coupled_locked_joints()
        solver.lib.bq_coupled_locked_joints.assert_not_called()

    def test_limit_avoidance_rejects_bad_values_and_missing_capability(self):
        for name in ('limit_avoidance_margin','limit_avoidance_weight'):
            for value in (-1.,float('nan'),float('inf'),True,'0.1'):
                with self.subTest(name=name,value=value),self.assertRaisesRegex(ValueError,'LIMIT_AVOIDANCE_CONFIG'):
                    BimanualQP({name:value},None)
        with self.assertRaisesRegex(ValueError,'LIMIT_AVOIDANCE_CONFIG'):
            BimanualQP({'limit_avoidance_weight':1.},None)
        cfg=json.loads((ROOT/'src/integration/bindu_runtime/config/robots/g1/bimanual_g1_sim.json').read_text())
        profile=Profile.load(ROOT/'src/integration/bindu_runtime/config/robots/g1/g1_provisional_sim.json')
        old=S(bq_abi_version=Mock(return_value=1))
        with patch('bindu_kinematics.bimanual.c.CDLL',return_value=old), \
                self.assertRaisesRegex(ValueError,'LIMIT_AVOIDANCE_ABI_MISSING'):
            BimanualQP(dict(cfg,limit_avoidance_margin=.15,limit_avoidance_weight=1.,library='old.so'),profile)

    def test_path_contexts_preload_once_but_recheck_each_measured_path(self):
        from bindu_kinematics.bimanual_worker import _run
        cfg={'urdf':'/tmp/model.urdf','demo':{'display_urdf':'display.urdf','grip_offset_m':[0.,0.,0.]}}
        profile=S(limits={'joint':(-1.,1.)})
        solver=S(tool=np.eye(4),model_names=['joint'],names=['joint'],close=Mock(),
                 capture=Mock(return_value=np.eye(4)))
        requests=Mock();requests.get.side_effect=[
            ('gripper_path',i,{'joint':start},{'joint':end},None,None,'rigid',None)
            for i,start,end in ((1,0.,.01),(2,.01,.02),(3,.02,.04))]+[None]
        results=[];paths=[];constructed=[]
        def factory(*args,**kwargs):
            constructed.append(kwargs)
            def check(samples):
                paths.append(samples)
                if any(s['q']['joint']>.03 for s in samples):raise ValueError('GRASP_PENETRATION')
                return {'samples':len(samples)}
            return check
        with patch('bindu_kinematics.bimanual.BimanualQP',return_value=solver), \
                patch('bindu_kinematics.tool_geometry.make_collision_checker',side_effect=factory), \
                patch('bindu_kinematics.bimanual_worker.gc.collect'), \
                patch('bindu_kinematics.bimanual_worker.gc.freeze'):
            _run(cfg,profile,requests,S(put=results.append),True)
        self.assertEqual(constructed,[{'conservative_convex':True,'tool_present':False,'validation_only':True},
                                     {'conservative_convex':True,'tool_present':True,'validation_only':True}])
        self.assertEqual([r[0] for r in results],['ready','result','result','diagnostic','error'])
        self.assertEqual(results[-2][1],results[-1][1])
        self.assertEqual(results[-2][2]['operation'],'gripper_path')
        self.assertIn('GRASP_PENETRATION',results[-1][2])
        self.assertEqual([p[0]['q']['joint'] for p in paths],[0.,.01,.02])
        self.assertEqual(solver.capture.call_count,3)
        solver.close.assert_called_once()

    def test_worker_startup_and_request_deadlines_are_bounded(self):
        worker = BimanualWorker.__new__(BimanualWorker)
        worker.results = queue.Queue()
        worker.process = Mock()
        worker.process.is_alive.return_value = True
        worker.error = ''
        worker.ready = worker.busy = False
        worker.started = 1.
        worker.startup_timeout = 2.
        worker.timeout = .07
        worker.submitted = 3.
        with patch('bindu_kinematics.bimanual_worker.time.monotonic', return_value=3.01):
            with self.assertRaisesRegex(RuntimeError, 'WORKER_TIMEOUT'):
                worker.poll()
        worker.ready = worker.busy = True
        with patch('bindu_kinematics.bimanual_worker.time.monotonic', return_value=3.071):
            with self.assertRaisesRegex(RuntimeError, 'WORKER_TIMEOUT'):
                worker.poll()

    def test_prepare_boundary_reference_checks_actual_prefix_and_rejects_unsafe_correction(self):
        from bindu_kinematics.bimanual_worker import _run
        cfg={'urdf':'/tmp/model.urdf','demo':{'display_urdf':'display.urdf','grip_offset_m':[0.,0.,0.]}}
        profile=S(limits={'joint':(-1.,1.)},feedback_tolerances={'joint_position':.002})
        for actual,collision,reason in ((-1.00007,False,None),(-1.00007,True,'SELF_COLLISION'),
                                       (-1.002001,False,'PREPARE_START_JOINT_LIMIT')):
            with self.subTest(actual=actual,collision=collision):
                solver=S(tool=np.eye(4),model_names=['joint'],names=['joint'],close=Mock())
                requests=Mock();requests.get.side_effect=[
                    ('prepare_path',1,{'joint':actual},[.2],{'joint':-1.},None,'rigid',None),None]
                results=[];paths=[]
                def check(samples):
                    paths.append(samples)
                    if collision:raise ValueError('SELF_COLLISION: actual prefix')
                    return {'samples':len(samples)}
                with patch('bindu_kinematics.bimanual.BimanualQP',return_value=solver), \
                        patch('bindu_kinematics.tool_geometry.make_collision_checker',return_value=check), \
                        patch('bindu_kinematics.bimanual_worker.gc.collect'), \
                        patch('bindu_kinematics.bimanual_worker.gc.freeze'):
                    _run(cfg,profile,requests,S(put=results.append))
                if reason:
                    self.assertEqual(results[-1][0],'error');self.assertIn(reason,results[-1][2])
                else:
                    self.assertEqual(results[-1][0],'result')
                    self.assertEqual(paths[0][0]['q']['joint'],actual)
                    self.assertEqual(paths[0][-1]['q']['joint'],-1.)
                    self.assertEqual(paths[1][0]['q']['joint'],-1.)
                    self.assertAlmostEqual(paths[1][-1]['q']['joint'],.2)


class CandidateGeometryBacktracking(unittest.TestCase):
    def test_ground_candidate_stops_at_contact_without_admitting_penetration(self):
        qp=object.__new__(BimanualQP);qp.geometry_step_backtracking=True
        checked=[]
        def check(feedback,*path):
            heights=[feedback['height'],*(float(q[0]) for q in path)]
            checked.append(heights)
            if min(heights)<0.:
                raise ValueError('TOOL_BELOW_GROUND t=0.0')
        qp.check_path=check
        result,scale=qp.checked_geometry_step({'height':.002},np.array([.002]),np.array([-.002]))
        np.testing.assert_allclose(result,[0.],atol=1e-12)
        self.assertEqual(scale,.5)
        self.assertTrue(all(h>=0. for h in checked[-1]))
        qp.geometry_step_backtracking=False
        with self.assertRaisesRegex(ValueError,'TOOL_BELOW_GROUND'):
            qp.checked_geometry_step({'height':.002},np.array([.002]),np.array([-.002]))

    def test_ground_violation_in_measured_or_reference_state_still_fails(self):
        qp=object.__new__(BimanualQP);qp.geometry_step_backtracking=True
        def check(feedback,*path):
            if min(feedback['height'],*(float(q[0]) for q in path))<0.:
                raise ValueError('TOOL_BELOW_GROUND t=0.0')
        qp.check_path=check
        for actual,reference in ((-.001,.002),(.002,-.001)):
            with self.subTest(actual=actual,reference=reference),self.assertRaisesRegex(ValueError,'TOOL_BELOW_GROUND'):
                qp.checked_geometry_step({'height':actual},np.array([reference]),np.array([.004]))
        self.assertIsNone(qp._geometry_deadline)

    def test_reference_validation_is_budgeted_and_always_clears_deadline(self):
        from bindu_kinematics.tool_geometry import GeometryBudgetExceeded
        qp=object.__new__(BimanualQP);qp.geometry_step_backtracking=True
        observed=[]
        def check(*args):
            observed.append(qp._geometry_deadline)
            raise GeometryBudgetExceeded('GEOMETRY_VALIDATION_BUDGET')
        qp.check_path=check
        with self.assertRaises(GeometryBudgetExceeded):
            qp.checked_geometry_step({},np.array([0.]),np.array([.01]),deadline=100.)
        self.assertEqual(observed,[99.997])
        self.assertIsNone(qp._geometry_deadline)

    @classmethod
    def setUpClass(cls):
        cls.config=load_tool_config(package_share("snowbot_bringup")/'config/robots/snowbot/bimanual_snowbot_real.json')
        cls.config['urdf']=str(package_share("snowbot_description")/'urdf/snowbot_control.urdf')
        cls.config['demo']['max_grasp_penetration_m']=.0005
        # These historical collision fixtures exercise the optional contact
        # checker even when the deployed recipe exempts shaft/gripper contact.
        cls.config['demo']['check_grasp_contacts']=True
        # Freeze the origin-task semantics of these historical fault fixtures.
        cls.config['tool_tracking_point_in_tool_m']=[0.,0.,0.]
        cls.config.pop('coupled_locked_joints',None)
        cls.profile=Profile.load(package_share("snowbot_bringup")/'config/robots/snowbot/snowbot_real_position.json')
        recorded=json.loads((ROOT/'tests/config/teleoperation/snowbot_candidate_steps.json').read_text())
        cls.config.update(recorded['recorded_config'])
        # Preserve the original geometry fixtures independently of live thresholds.
        cls.config['grasp_position_tolerance_m']=.01
        cls.config['grasp_rotation_tolerance_rad']=.02
        cls.profile=replace(cls.profile,max_speed=recorded['recorded_joint_speed'],joint_dynamics={})
        cls.cases=recorded['cases']

    def solver(self,case,enabled=True):
        qp=BimanualQP(dict(self.config,geometry_step_backtracking=enabled),self.profile)
        qp.capture(case['capture'],case['grasp_mode'])
        qp.target_sample=(case['previous_target_stamp'],np.array(case['previous_target']).reshape(4,4))
        return qp

    def step(self,qp,case):
        return qp.solve(case['feedback'],case['target'],reference=case['reference'],dt=case['dt'],target_stamp=case['target_stamp'])

    def test_three_recorded_rejections_become_valid_common_half_steps(self):
        for case in self.cases:
            with self.subTest(dt=case['dt']):
                before=self.solver(case,False);raw=[];original=before.check_path
                def record(feedback,*path):
                    raw.append(np.array(path[0]).copy());return original(feedback,*path)
                try:
                    with patch.object(before,'check_path',side_effect=record),self.assertRaisesRegex(ValueError,'GRASP_PENETRATION'):
                        self.step(before,case)
                    self.assertFalse(before.captured)
                finally:before.close()
                after=self.solver(case)
                try:
                    positions,metrics=self.step(after,case);reference=np.array(case['reference'])
                    np.testing.assert_allclose(np.array(positions)-reference,.5*(raw[0]-reference),atol=1e-8)
                    self.assertTrue(after.captured)
                    self.assertEqual(after.last_geometry_step['scale'],.5)
                    self.assertGreater(np.max(np.abs(np.array(positions)-reference)),.001)
                    after.check_path(case['feedback'],positions,reference)
                    self.assertTrue(np.isfinite(metrics).all())
                finally:after.close()

    def test_boundary_holds_checked_reference_then_accepts_a_new_target(self):
        case=self.cases[0];qp=self.solver(case)
        try:
            reference=np.array(case['reference']);original=qp.check_path
            def blocked(feedback,*path):
                original(feedback,*path)
                if any(np.max(np.abs(np.array(q)-reference))>1e-12 for q in path):
                    raise ValueError('SHAFT_CLEARANCE: fixture boundary')
            with patch.object(qp,'check_path',side_effect=blocked):
                positions,metrics=self.step(qp,case)
            np.testing.assert_allclose(positions,reference,atol=1e-12)
            self.assertEqual(qp.last_geometry_step['scale'],0.)
            self.assertEqual(metrics[2],0.)
            self.assertTrue(qp.captured)
            # A fresh goal stays usable; no recapture or automatic fault reset.
            tool=np.empty((4,4),dtype=np.float64);q=qp._q(case['feedback'])
            self.assertTrue(qp.lib.bq_tool_pose(qp.handle,qp._ptr(q),qp.nq,qp._ptr(tool)))
            positions,_=qp.solve(case['feedback'],tool,reference=reference,dt=.02,target_stamp=case['target_stamp']+.2)
            qp.check_path(case['feedback'],positions,reference)
            self.assertTrue(qp.captured)
        finally:qp.close()

    def test_measured_collision_and_non_geometric_failures_still_end_capture(self):
        for reason in ('SELF_COLLISION: measured body','NONFINITE_COLLISION_SAMPLE'):
            with self.subTest(reason=reason):
                qp=self.solver(self.cases[0])
                try:
                    with patch.object(qp,'check_path',side_effect=ValueError(reason)),self.assertRaisesRegex(ValueError,reason):
                        self.step(qp,self.cases[0])
                    self.assertFalse(qp.captured)
                finally:qp.close()

    def test_worker_returns_matching_geometry_diagnostic_with_the_result(self):
        from bindu_kinematics.bimanual_worker import BimanualWorker
        worker=BimanualWorker(self.config,self.profile);self.addCleanup(worker.close)
        def result():
            end=time.monotonic()+30.
            while time.monotonic()<end:
                value=worker.poll()
                if value is not None:return value
                time.sleep(.005)
            self.fail('worker result timed out')
        end=time.monotonic()+30.
        while not worker.ready and time.monotonic()<end:worker.poll();time.sleep(.005)
        self.assertTrue(worker.ready)
        case=self.cases[0]
        self.assertTrue(worker.submit('capture',1,case['capture']))
        self.assertEqual(result()[:2],('result',1))
        self.assertTrue(worker.submit('solve',2,case['feedback'],case['previous_target'],
            reference=case['reference'],dt=1e-6,target_stamp=case['previous_target_stamp']))
        self.assertEqual(result()[:2],('result',2))
        self.assertTrue(worker.submit('solve',3,case['feedback'],case['target'],
            reference=case['reference'],dt=case['dt'],target_stamp=case['target_stamp']))
        value=result();self.assertEqual(value[:2],('result',3))
        self.assertFalse(worker.busy)
        self.assertEqual(worker.diagnostic[0],3)
        self.assertEqual(worker.diagnostic[1]['scale'],.5)
        # Error diagnostics cross the actual spawned worker with the original
        # code and token; a small hard-bound excess is never a posture failure.
        measured=dict(case['feedback']);name=self.profile.groups['right_arm'][2]
        measured[name]=self.profile.limits[name][0]-8.88e-5
        reference=[measured[n] for g in self.config['resource_groups'] for n in self.profile.groups[g]]
        self.assertTrue(worker.submit('solve',4,measured,case['target'],
            reference=reference,dt=case['dt'],target_stamp=case['target_stamp']))
        self.assertEqual(result(),('error',4,'BIMANUAL_MEASURED_POSITION_LIMIT:'+name))
        self.assertEqual(worker.diagnostic[0],4)
        diagnostic=worker.diagnostic[1]['constraint']
        self.assertEqual(diagnostic['stage'],'measured_joint_limits')
        self.assertEqual(diagnostic['joint'],name)
        self.assertAlmostEqual(diagnostic['violation_rad'],8.88e-5)

    def test_budget_exhaustion_can_only_hold_a_freshly_checked_reference(self):
        from bindu_kinematics.tool_geometry import GeometryBudgetExceeded
        case=self.cases[0];qp=self.solver(case)
        try:
            original=qp.check_path;reference=np.array(case['reference']);checked=[]
            def exhausted(feedback,*path):
                if any(np.max(np.abs(np.array(q)-reference))>1e-12 for q in path):
                    raise GeometryBudgetExceeded('candidate budget')
                original(feedback,*path);checked.append(True)
            with patch.object(qp,'check_path',side_effect=exhausted):
                result,_=self.step(qp,case)
            np.testing.assert_allclose(result,reference)
            self.assertEqual(checked,[True])
            self.assertTrue(qp.last_geometry_step['search_limited_by_budget'])
            self.assertTrue(qp.captured)
            with patch.object(qp,'check_path',side_effect=ValueError('SELF_COLLISION: measured')):
                with self.assertRaisesRegex(ValueError,'SELF_COLLISION'):
                    self.step(qp,case)
        finally:qp.close()

    def test_actual_grip_point_acceptance_uses_deployed_one_cm(self):
        for displacement,passes in ((.0099,True),(.0101,False)):
            qp=self.solver(self.cases[0])
            try:
                self.assertEqual(qp.grasp_position_tolerance,.01)
                relative=qp.expected_relative.copy();relative[0,3]+=displacement
                def measured(handle,q,nq,out):
                    np.ctypeslib.as_array(out,shape=(16,))[:]=relative.ravel();return 1
                with patch.object(qp.lib,'bq_relative_pose',side_effect=measured):
                    if passes:
                        self.assertLess(qp._grip_error(relative)[0],.01)
                        self.step(qp,self.cases[0])
                    else:
                        with self.assertRaisesRegex(ValueError,'BIMANUAL_MEASURED_GRASP_ERROR'):
                            self.step(qp,self.cases[0])
            finally:qp.close()

    def test_real_recipe_retains_reviewed_grasp_and_solver_limits(self):
        cfg=load_tool_config(package_share("snowbot_bringup")/'config/robots/snowbot/bimanual_snowbot_real.json')
        # Real recipe; the operator selected 0.05 rad on 2026-10-25.
        self.assertEqual(cfg['grasp_position_tolerance_m'],.06)
        self.assertEqual(cfg['grasp_rotation_tolerance_rad'],.05)
        self.assertEqual(cfg['max_relative_error'],.08)
        self.assertEqual(cfg['solve_timeout_us'],80000)
        self.assertEqual(cfg['demo']['acceptance']['min_tool_robot_clearance_m'],.02)
        for displacement,passes in ((.0599,True),(.0601,False)):
            qp=self.solver(self.cases[0]);self.addCleanup(qp.close)
            qp.grasp_position_tolerance=cfg['grasp_position_tolerance_m']
            qp.grasp_rotation_tolerance=cfg['grasp_rotation_tolerance_rad']
            relative=qp.expected_relative.copy();relative[0,3]+=displacement
            def measured(handle,q,nq,out):
                np.ctypeslib.as_array(out,shape=(16,))[:]=relative.ravel();return 1
            with patch.object(qp.lib,'bq_relative_pose',side_effect=measured):
                if passes:self.step(qp,self.cases[0])
                else:
                    with self.assertRaisesRegex(ValueError,'BIMANUAL_MEASURED_GRASP_ERROR'):
                        self.step(qp,self.cases[0])

        for angle,passes in ((.04177118141691058,True),(.0499,True),(.0501,False)):
            qp=self.solver(self.cases[0]);self.addCleanup(qp.close)
            qp.grasp_position_tolerance=cfg['grasp_position_tolerance_m']
            qp.grasp_rotation_tolerance=cfg['grasp_rotation_tolerance_rad']
            error=np.eye(4)
            error[:2,:2]=[[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]]
            relative=qp.grasp_reference @ error
            def measured(handle,q,nq,out):
                np.ctypeslib.as_array(out,shape=(16,))[:]=relative.ravel();return 1
            with patch.object(qp.lib,'bq_relative_pose',side_effect=measured):
                if passes:self.step(qp,self.cases[0])
                else:
                    with self.assertRaisesRegex(ValueError,'BIMANUAL_MEASURED_GRASP_ERROR'):
                        self.step(qp,self.cases[0])
                    self.assertAlmostEqual(qp.last_constraint['rotation_error_rad'],angle)
                    self.assertEqual(qp.last_constraint['rotation_limit_rad'],.05)

    def test_solver_and_hand_line_mapping_use_same_point_without_moving_cad(self):
        from bindu_teleoperation.bimanual_session import BimanualSession
        cfg=dict(self.config);cfg.pop('tool_tracking_point_in_tool_m')
        qp=BimanualQP(cfg,self.profile)
        try:
            session=BimanualSession(cfg,1,0.)
            np.testing.assert_allclose(qp.tracking_point,session.control_point_in_tool,atol=1e-12)
            self.assertGreater(np.linalg.norm(qp.tracking_point),.1)
            tool=qp.capture(self.cases[0]['capture'])
            q=qp._q(self.cases[0]['capture']);origin=np.empty((4,4),dtype=np.float64)
            self.assertTrue(qp.lib.bq_tool_pose(qp.handle,qp._ptr(q),qp.nq,qp._ptr(origin)))
            np.testing.assert_allclose(tool,origin,atol=1e-12)
            np.testing.assert_allclose(qp.tool,np.array(cfg['left_to_tool']).reshape(4,4),atol=1e-12)
        finally:qp.close()


class NativeBimanual(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try: get_package_prefix('bindu_bimanual_qp')
        except PackageNotFoundError: raise unittest.SkipTest('optional native QP not installed')
        cls.config=json.loads((ROOT/'src/integration/bindu_runtime/config/robots/g1/bimanual_g1_sim.json').read_text())
        cls.config['urdf']=str(ROOT/'src/hardware/bindu_description/urdf/g1_provisional.urdf')
        cls.profile=Profile.load(ROOT/'src/integration/bindu_runtime/config/robots/g1/g1_provisional_sim.json')
        cls.pose=json.loads((ROOT/'tests/config/teleoperation/bimanual_g1_pose.json').read_text())['joint_positions_rad']

    def setUp(self):
        self.qp=BimanualQP(self.config,self.profile)
        self.addCleanup(self.qp.close)
        self.feedback=dict.fromkeys(self.qp.model_names,0.)
        self.feedback.update(self.pose)

    def test_tool_capture_keeps_nominal_anchor_and_measured_grasp_separate(self):
        qp=BimanualQP(dict(self.config,reference_kinematics=True),self.profile)
        self.addCleanup(qp.close)
        measured=dict(self.feedback)
        baseline=np.array([measured[n] for n in qp.names]);baseline[-1]+=.01
        actual_tool=qp.capture(measured);actual_grasp=qp.grasp_reference.copy()
        with patch.object(qp,'check_path',wraps=qp.check_path) as check:
            target=qp.capture(measured,reference=baseline)
        np.testing.assert_allclose(qp.grasp_reference,actual_grasp)
        np.testing.assert_allclose(check.call_args.args[1],baseline)
        check_feedback=dict(measured);check_feedback.update(zip(qp.names,baseline))
        expected=np.empty((4,4),dtype=np.float64)
        self.assertTrue(qp.lib.bq_tool_pose(qp.handle,qp._ptr(qp._q(check_feedback)),qp.nq,qp._ptr(expected)))
        np.testing.assert_allclose(target,expected)
        # Invalid references and actual out-of-bounds feedback still reject capture.
        with self.assertRaisesRegex(ValueError,'REFERENCE_LAYOUT'):
            qp.capture(measured,reference=[float('nan')]*len(baseline))
        invalid=dict(measured);invalid[qp.names[0]]=qp.limits[qp.names[0]][1]+.001
        with self.assertRaisesRegex(ValueError,'MEASURED_POSITION_LIMIT'):
            qp.capture(invalid,reference=[invalid[n] for n in qp.names])

    def test_iteration_limit_retains_capture_only_after_checking_unchanged_reference(self):
        target=self.qp.capture(self.feedback)
        reference=tuple(self.feedback[n] for n in self.qp.names)
        name='bq_solve_tracking' if self.qp.tracking else 'bq_solve'
        check=self.qp.check_path
        with patch.object(self.qp.lib,name,return_value=0), \
                patch.object(self.qp,'_error',return_value='QP_ITERATION_LIMIT_ZERO_FEASIBLE'), \
                patch.object(self.qp,'check_path',wraps=check) as guard:
            with self.assertRaisesRegex(ValueError,'^BIMANUAL_QP_DEFERRED$'):
                self.qp.solve(self.feedback,target,reference=reference,dt=.01,target_stamp=1.)
        self.assertTrue(self.qp.captured)
        self.assertIsNone(self.qp.target_sample)
        self.assertEqual(guard.call_count,1)
        np.testing.assert_array_equal(guard.call_args.args[1],reference)
        # Next call uses the actual native solver and the same accepted reference.
        out,_=self.qp.solve(self.feedback,target,reference=reference,dt=.02,target_stamp=1.02)
        np.testing.assert_allclose(out,reference,atol=1e-7)

    def test_deferred_native_failure_still_fails_on_geometry_or_wall_budget(self):
        for reason in ('SELF_COLLISION:measured','timeout'):
            with self.subTest(reason=reason):
                target=self.qp.capture(self.feedback)
                reference=[self.feedback[n] for n in self.qp.names]
                name='bq_solve_tracking' if self.qp.tracking else 'bq_solve'
                def guard(*args):
                    if reason=='timeout':time.sleep(.04)
                    else:raise ValueError(reason)
                with patch.object(self.qp.lib,name,return_value=0), \
                        patch.object(self.qp,'_error',return_value='QP_ITERATION_LIMIT_ZERO_FEASIBLE'), \
                        patch.object(self.qp,'check_path',side_effect=guard), \
                        self.assertRaisesRegex(ValueError,'QP_TIMEOUT' if reason=='timeout' else reason):
                    self.qp.solve(self.feedback,target,reference=reference,dt=.01)
                self.assertFalse(self.qp.captured)

    def test_other_native_rejections_invalidate_capture_without_deferral(self):
        for reason in ('joint bounds infeasible','nonfinite QP input','QP exception:injected',
                       'QP infeasible after closure recovery scaling (status 2, zero feasible yes)',
                       'QP infeasible after closure recovery scaling (status 0, zero feasible yes)'):
            with self.subTest(reason=reason):
                target=self.qp.capture(self.feedback)
                name='bq_solve_tracking' if self.qp.tracking else 'bq_solve'
                with patch.object(self.qp.lib,name,return_value=0), \
                        patch.object(self.qp,'_error',return_value=reason), \
                        self.assertRaisesRegex(ValueError,'^BIMANUAL_QP:'):
                    propose(self.qp,self.feedback,target)
                self.assertFalse(self.qp.captured)

    def test_preparation_native_and_geometry_timeout_have_separate_diagnostics(self):
        for component,stage in (('input','native'),('native','native'),('geometry','validation')):
            with self.subTest(component=component):
                self.feedback.update(self.pose)
                target=self.qp.capture(self.feedback)
                if component=='input':
                    original=self.qp._q
                    def delayed(*args):
                        time.sleep(.04);return original(*args)
                    guard=patch.object(self.qp,'_q',side_effect=delayed)
                elif component=='native':
                    name='bq_solve_tracking' if self.qp.tracking else 'bq_solve'
                    original=getattr(self.qp.lib,name)
                    def delayed(*args):
                        ok=original(*args);time.sleep(.04);return ok
                    guard=patch.object(self.qp.lib,name,side_effect=delayed)
                else:
                    guard=patch.object(self.qp,'check_path',side_effect=lambda *args:time.sleep(.04))
                with guard,self.assertRaisesRegex(ValueError,'BIMANUAL_QP_TIMEOUT:'+stage):
                    propose(self.qp,self.feedback,target)
                timing=self.qp.last_timing
                self.assertFalse(self.qp.captured)
                self.assertEqual(timing['stage'],stage)
                self.assertGreater(timing['wall_us'],self.config['solve_timeout_us'])
                self.assertGreater(timing['wall_us']-timing['thread_cpu_us'],30000.)
                if component!='input':
                    self.assertGreater(timing['native_wall_us'] if stage=='native' else timing['geometry_wall_us'],40000.)

    def test_late_result_packing_cannot_commit_feedforward_or_succeed(self):
        self.qp.close()
        self.qp=BimanualQP(dict(self.config,tool_velocity_feedforward=True),self.profile)
        self.addCleanup(self.qp.close)
        self.feedback.update(self.pose)
        target=self.qp.capture(self.feedback)
        class SlowPacking(np.ndarray):
            iterations=0
            def __iter__(self):
                self.iterations+=1
                if self.iterations==2:time.sleep(.04)
                return super().__iter__()
        allocate=np.empty
        def output(shape,*args,**kw):
            array=allocate(shape,*args,**kw)
            return array.view(SlowPacking) if shape==len(self.qp.names) else array
        with patch('bindu_kinematics.bimanual.np.empty',side_effect=output), \
                self.assertRaisesRegex(ValueError,'BIMANUAL_QP_TIMEOUT:validation'):
            self.qp.solve(self.feedback,target,reference=[self.feedback[n] for n in self.qp.names],
                          dt=.01,target_stamp=1.)
        self.assertFalse(self.qp.captured)
        self.assertIsNone(self.qp.target_sample)

    def test_late_feedforward_copy_is_checked_before_committing_sample(self):
        solver=BimanualQP(dict(self.config,tool_velocity_feedforward=True),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback)
        class SlowCopy(np.ndarray):
            def copy(self,*args,**kw):
                time.sleep(.04)
                return super().copy(*args,**kw)
        transform=solver._transform
        with patch.object(solver,'_transform',side_effect=lambda value:transform(value).view(SlowCopy)), \
                self.assertRaisesRegex(ValueError,'BIMANUAL_QP_TIMEOUT:validation'):
            solver.solve(self.feedback,target,reference=[self.feedback[n] for n in solver.names],
                         dt=.01,target_stamp=1.)
        self.assertFalse(solver.captured)
        self.assertIsNone(solver.target_sample)

    def test_feedforward_uses_source_time_and_resets_on_recapture(self):
        solver=BimanualQP({**self.config,'tool_velocity_feedforward':True},self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback)
        reference=[self.feedback[n] for n in solver.names]
        observed=[]
        native=solver.lib.bq_solve_tracking
        def observe(*args):
            observed.append(np.ctypeslib.as_array(args[6],shape=(6,)).copy())
            return native(*args)
        solver.lib.bq_solve_tracking=observe
        solver.solve(self.feedback,target,reference=reference,dt=.01,target_stamp=1.)
        moved=target.copy();moved[0,3]+=.001
        import pinocchio as pin
        moved[:3,:3]=pin.exp3(np.array([0.,0.,.002])) @ target[:3,:3]
        solver.solve(self.feedback,moved,reference=reference,dt=.03,target_stamp=1.02)
        np.testing.assert_allclose(observed[0],np.zeros(6))
        np.testing.assert_allclose(observed[1],[.05,0,0,0,0,.1],atol=1e-10)
        solver.capture(self.feedback)
        solver.solve(self.feedback,moved,reference=reference,dt=.01,target_stamp=2.)
        np.testing.assert_allclose(observed[-1],np.zeros(6))
        with self.assertRaisesRegex(ValueError,'TARGET_TIME'):
            solver.solve(self.feedback,moved,reference=reference,dt=.01,target_stamp=float('nan'))
        self.assertFalse(solver.captured)

    def test_tracking_abi_rejects_nonfinite_velocity_and_measured_pose(self):
        solver=BimanualQP({**self.config,'tool_velocity_feedforward':True},self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback)
        q=solver._q(self.feedback)
        reference=np.array([self.feedback[n] for n in solver.names])
        out=np.full(len(solver.names),123.)
        metrics=np.empty(3)
        for velocity,measured in ((np.full(6,np.nan),target),
                                  (np.zeros(6),np.full((4,4),np.nan))):
            self.assertEqual(solver.lib.bq_solve_tracking(solver.handle,solver._ptr(q),solver.nq,
                solver._ptr(reference),len(reference),solver._ptr(target),solver._ptr(velocity),
                solver._ptr(measured),.01,solver._ptr(out),solver._ptr(metrics)),0)
            np.testing.assert_array_equal(out,np.full(len(solver.names),123.))

    def test_causal_feedforward_removes_constant_velocity_servo_lag(self):
        errors=[]
        for enabled in (False,True):
            solver=BimanualQP({**self.config,'tool_velocity_feedforward':enabled},self.profile)
            self.addCleanup(solver.close)
            feedback=dict(self.feedback);home=solver.capture(feedback)
            for step in range(101):
                target=home.copy();target[0,3]+=.02*step*.01
                q,_=solver.solve(feedback,target,reference=[feedback[n] for n in solver.names],
                                 dt=.01,target_stamp=step*.01)
                feedback.update(zip(solver.names,q))
            actual=np.empty((4,4))
            self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(solver._q(feedback)),
                            solver.nq,solver._ptr(actual)))
            errors.append(float(np.linalg.norm(actual[:3,3]-target[:3,3])))
        self.assertLess(errors[1],.003)
        self.assertLess(errors[1],errors[0]*.35)

    def test_measured_task_keeps_accepted_progress_when_feedback_has_not_moved(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,
            tracking_feedback='measured_task',posture_gain=0.),self.profile)
        self.addCleanup(solver.close)
        home=solver.capture(self.feedback);target=home.copy();target[0,3]+=.01
        reference,_=propose(solver,self.feedback,target)
        q=solver._q(self.feedback)
        for n,v in zip(solver.names,reference):q[solver.model_names.index(n)]=v
        nominal=np.empty((4,4))
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(q),solver.nq,solver._ptr(nominal)))
        advanced,_=propose(solver,self.feedback,nominal,reference=reference)
        measured=np.array([self.feedback[n] for n in solver.names])
        self.assertGreater(np.linalg.norm(np.array(advanced)-measured),np.linalg.norm(np.array(reference)-measured))
        self.assertLess(np.max(np.abs(np.array(advanced)-reference)),max(solver.speed.values())*.01+1e-6)
        self.assertLessEqual(np.max(np.abs(np.array(advanced)-measured)),.8*solver.max_reference_error+1e-9)

    def test_measured_shared_keeps_arm_reference_when_only_arm_feedback_drifts(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,
            tracking_feedback='measured_shared',posture_gain=0.),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback)
        reference=np.array([self.feedback[n] for n in solver.names])
        measured=dict(self.feedback);measured[solver.names[-1]]+=.001
        for _ in range(10):
            result,_=propose(solver,measured,target,reference=reference)
            np.testing.assert_allclose(result,reference,atol=1e-8)

    def test_reference_jacobian_still_tracks_measured_tool_error(self):
        solver=BimanualQP({**self.config,'reference_kinematics':True},self.profile)
        self.addCleanup(solver.close)
        home=solver.capture(self.feedback);target=home.copy();target[0,3]+=.01
        reference,_=propose(solver,self.feedback,target)
        q=solver._q(self.feedback)
        for name,value in zip(solver.names,reference):q[solver.model_names.index(name)]=value
        target=np.empty((4,4))
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(q),solver.nq,solver._ptr(target)))
        # Target equals reference FK, but the measured tool has not arrived.
        advanced,_=propose(solver,self.feedback,target,reference=reference)
        for name,value in zip(solver.names,advanced):q[solver.model_names.index(name)]=value
        actual=np.empty((4,4))
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(q),solver.nq,solver._ptr(actual)))
        self.assertGreater(float((actual[:3,3]-target[:3,3]) @ (target[:3,3]-home[:3,3])),1e-12)

    def test_nominal_tool_target_does_not_advance_to_compensate_measured_lag(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,
            tracking_feedback='reference',posture_gain=0.),self.profile)
        self.addCleanup(solver.close)
        home=solver.capture(self.feedback);target=home.copy();target[0,3]+=.01
        reference,_=propose(solver,self.feedback,target)
        q=solver._q(self.feedback)
        for name,value in zip(solver.names,reference):q[solver.model_names.index(name)]=value
        nominal=np.empty((4,4))
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(q),solver.nq,solver._ptr(nominal)))
        self.assertGreater(np.linalg.norm(nominal[:3,3]-home[:3,3]),1e-6)
        # The nominal goal has arrived; actual feedback deliberately stays put.
        initial=np.array(reference)
        for _ in range(50):
            reached=dict(self.feedback);reached.update(zip(solver.names,reference))
            expected,_=propose(solver,reached,nominal,reference=reference)
            reference,_=propose(solver,self.feedback,nominal,reference=reference)
            np.testing.assert_allclose(reference,expected,atol=1e-8)
        # Tiny closure residuals may still settle, independent of measured lag.
        np.testing.assert_allclose(reference,initial,atol=1e-6)
        # A new operator goal must still move the nominal reference.
        moved=nominal.copy();moved[0,3]+=.005
        advanced,_=propose(solver,self.feedback,moved,reference=reference)
        self.assertGreater(np.linalg.norm(np.array(advanced)-reference),1e-6)

    def test_bounded_measured_jitter_and_irregular_steps_do_not_chase_nominal_goal(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,
            tracking_feedback='reference',posture_gain=0.),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback)
        reference=np.array([self.feedback[n] for n in solver.names])
        initial=reference.copy()
        for i in range(120):
            measured=dict(self.feedback)
            measured[solver.names[-2]]+=.0005*np.sin(i)
            reference,_=solver.solve(measured,target,reference=reference,dt=(.01,.035,.02)[i%3])
            self.assertTrue(solver.captured)
            np.testing.assert_allclose(reference,initial,atol=1e-8)

    def test_nominal_tool_tracking_validates_observation_without_chasing_sag(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,tracking_feedback='reference',
            max_tool_feedback_translation_m=.05,max_tool_feedback_rotation_rad=.1),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback);observed=target.copy();observed[2,3]-=.01
        reference=[self.feedback[n] for n in solver.names]
        out,_=solver.solve(self.feedback,target,reference=reference,dt=.01,tool_feedback=observed)
        np.testing.assert_allclose(out,reference,atol=1e-10)
        observed[2,3]-=.05
        with self.assertRaisesRegex(ValueError,'TOOL_FEEDBACK_DISAGREEMENT'):
            solver.solve(self.feedback,target,reference=reference,dt=.01,tool_feedback=observed)
        self.assertFalse(solver.captured)

    def test_nominal_tracking_keeps_actual_joint_grasp_and_reference_guards(self):
        for fault in ('joint','grasp','reference'):
            with self.subTest(fault=fault):
                solver=BimanualQP(dict(self.config,reference_kinematics=True,
                    tracking_feedback='reference'),self.profile)
                self.addCleanup(solver.close)
                target=solver.capture(self.feedback)
                feedback=dict(self.feedback);reference=np.array([feedback[n] for n in solver.names])
                if fault=='joint':
                    name=solver.names[0];feedback[name]=self.profile.limits[name][1]+.001
                    reference[0]=feedback[name]-.002
                    reason='MEASURED_POSITION_LIMIT'
                elif fault=='grasp':
                    feedback[solver.names[-2]]+=.2
                    reference=np.array([feedback[n] for n in solver.names])
                    reason='MEASURED_GRASP_ERROR'
                else:
                    reference[0]+=solver.max_reference_error+.001
                    reason='REFERENCE_TRACKING_ERROR'
                with self.assertRaisesRegex(ValueError,reason):
                    propose(solver,feedback,target,reference=reference)
                self.assertFalse(solver.captured)

    def test_position_reference_respects_profile_and_relative_constraint(self):
        tool=self.qp.capture(self.feedback)
        target=tool.copy();target[0,3]+=.01
        positions,metrics=propose(self.qp,self.feedback,target)
        self.assertEqual(len(positions),len(self.qp.names))
        self.assertLess(metrics[1],1e-6)
        for name,new in zip(self.qp.names,positions):
            self.assertLessEqual(abs(new-self.feedback[name]),self.profile.speed(name)*self.config['sample_period']+1e-6)
            lo,hi=self.profile.limits[name]
            self.assertGreaterEqual(new,lo)
            self.assertLessEqual(new,hi)

    def test_bounded_tool_observation_corrects_sag_and_keeps_joint_guards(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True,
            max_tool_feedback_translation_m=.05,max_tool_feedback_rotation_rad=.1),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback);observed=target.copy();observed[2,3]-=.01
        reference=[self.feedback[n] for n in solver.names]
        out,_=solver.solve(self.feedback,target,reference=reference,dt=.01,tool_feedback=observed)
        q=solver._q(self.feedback)
        for name,value in zip(solver.names,out):q[solver.model_names.index(name)]=value
        next_tool=np.empty((4,4))
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(q),solver.nq,solver._ptr(next_tool)))
        self.assertGreater(next_tool[2,3],target[2,3]+1e-5)
        damaged=dict(self.feedback);damaged[solver.names[-2]]+=.2
        with self.assertRaisesRegex(ValueError,'MEASURED_GRASP_ERROR'):
            solver.solve(damaged,target,reference=[damaged[n] for n in solver.names],dt=.01,tool_feedback=target)

    def test_tool_observation_requires_bounds_and_rejects_invalid_or_large_correction(self):
        for correction in ('unconfigured','too_far','invalid'):
            with self.subTest(correction=correction):
                cfg=dict(self.config,reference_kinematics=True)
                if correction!='unconfigured':cfg.update(max_tool_feedback_translation_m=.05,max_tool_feedback_rotation_rad=.1)
                solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
                target=solver.capture(self.feedback);observed=target.copy()
                if correction=='too_far':observed[0,3]+=.051
                if correction=='invalid':observed[0,0]=float('nan')
                with self.assertRaisesRegex(ValueError,'BIMANUAL_TOOL_(FEEDBACK_DISAGREEMENT|TRANSFORM)'):
                    solver.solve(self.feedback,target,reference=[self.feedback[n] for n in solver.names],dt=.01,tool_feedback=observed)
                self.assertFalse(solver.captured)

    def test_actual_hard_bounds_precede_task_posture_in_all_tracking_modes(self):
        for tracking in ('measured','reference'):
            with self.subTest(tracking=tracking):
                solver=BimanualQP(dict(self.config,reference_kinematics=True,
                    tracking_feedback=tracking,posture_policy={
                        'reference':'initial_capture','position_bounds':{}}),self.profile)
                self.addCleanup(solver.close)
                target=solver.capture(self.feedback)
                name=solver.names[0];lo,hi=solver.limits[name]
                damaged=dict(self.feedback);damaged[name]=lo-8.88e-5
                with self.assertRaisesRegex(ValueError,'^BIMANUAL_MEASURED_POSITION_LIMIT:'+name+'$'):
                    solver.solve(damaged,target,reference=[damaged[n] for n in solver.names],dt=.01)
                diagnostic=solver.last_constraint
                self.assertEqual(diagnostic['stage'],'measured_joint_limits')
                self.assertEqual(diagnostic['joint'],name)
                self.assertAlmostEqual(diagnostic['violation_rad'],8.88e-5)
                self.assertEqual(diagnostic['lower_rad'],lo)
                self.assertEqual(diagnostic['upper_rad'],hi)
                self.assertFalse(solver.captured)

    def test_recorded_grasp_crossings_keep_codes_and_quantitative_diagnostics(self):
        cases=((.010071,.020438),(.0,.020232),(.010024,.0),(.0,.020035),(.0,.020210),(.04,.0))
        for distance,angle in cases:
            with self.subTest(distance=distance,angle=angle):
                solver=BimanualQP(dict(self.config,reference_kinematics=True,
                    max_relative_error=.03),self.profile)
                self.addCleanup(solver.close)
                target=solver.capture(self.feedback)
                solver.measured_rigid_grasp=True
                solver.expected_relative=solver.grasp_reference.copy()
                solver.grasp_position_tolerance=.01;solver.grasp_rotation_tolerance=.02
                error=np.eye(4);error[0,3]=distance
                error[:2,:2]=[[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]]
                relative=solver.grasp_reference @ error
                def measured(handle,q,nq,out):
                    np.ctypeslib.as_array(out,shape=(16,))[:]=relative.ravel();return 1
                with patch.object(solver.lib,'bq_relative_pose',side_effect=measured):
                    with self.assertRaisesRegex(ValueError,'^BIMANUAL_MEASURED_GRASP_ERROR$'):
                        solver.solve(self.feedback,target,reference=[self.feedback[n] for n in solver.names],dt=.01)
                diagnostic=solver.last_constraint
                self.assertAlmostEqual(diagnostic['position_error_m'],distance)
                self.assertAlmostEqual(diagnostic['rotation_error_rad'],angle)
                self.assertEqual(diagnostic['stage'],'measured_relative' if distance==.04 else 'measured_grasp_points')
                if distance!=.04:
                    self.assertEqual(diagnostic['position_limit_m'],.01)
                    self.assertEqual(diagnostic['rotation_limit_rad'],.02)
                self.assertFalse(solver.captured)

    def test_actual_posture_guard_is_independent_of_reference_jacobians(self):
        name=self.qp.names[0];value=self.feedback[name]
        solver=BimanualQP(dict(self.config,reference_kinematics=True,posture_policy={
            'reference':'initial_capture','position_bounds':{name:[value-.05,value+.05]}}),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback);damaged=dict(self.feedback);damaged[name]+=.051
        with self.assertRaisesRegex(ValueError,'BIMANUAL_MEASURED_POSTURE_ERROR'):
            solver.solve(damaged,target,reference=[self.feedback[n] for n in solver.names],dt=.01)
        self.assertFalse(solver.captured)
        self.assertEqual(solver.last_constraint['stage'],'measured_task_posture')
        self.assertEqual(solver.last_constraint['joint'],name)
        self.assertAlmostEqual(solver.last_constraint['violation_rad'],.001)

    def test_integration_uses_accepted_reference_and_variable_interval(self):
        tool = self.qp.capture(self.feedback)
        target = tool.copy(); target[0,3] += .015
        initial = np.array([self.feedback[n] for n in self.qp.names])
        first, _ = propose(self.qp, self.feedback, target, dt=.01, reference=initial)
        second, _ = propose(self.qp, self.feedback, target, dt=.02, reference=first)
        self.assertGreater(np.linalg.norm(np.array(first)-initial), 1e-5)
        # Feedback deliberately lags: the previous increment must not vanish.
        np.testing.assert_allclose(np.array(second)-first, 2*(np.array(first)-initial), atol=1e-6)
        results = []
        for hz in (50, 60, 100):
            self.qp.capture(self.feedback)
            accepted = initial.copy()
            for _ in range(hz//5):
                accepted, _ = propose(self.qp, self.feedback, target, dt=1/hz, reference=accepted)
            results.append(accepted)
        np.testing.assert_allclose(results[0], results[1], atol=1e-6)
        np.testing.assert_allclose(results[0], results[2], atol=1e-6)

    def test_reference_kinematics_keeps_measured_grasp_guard(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True),self.profile)
        self.addCleanup(solver.close)
        tool=solver.capture(self.feedback)
        target=tool.copy();target[0,3]+=.01
        out,_=propose(solver,self.feedback,target)
        self.assertGreater(np.linalg.norm(np.array(out)-[self.feedback[n] for n in solver.names]),1e-6)
        damaged=dict(self.feedback);damaged[solver.names[-2]]+=.2
        with self.assertRaisesRegex(ValueError,'MEASURED_GRASP_ERROR'):
            propose(solver,damaged,target,reference=[damaged[n] for n in solver.names])
        self.assertFalse(solver.captured)

    def test_reference_governor_bounds_lead_without_relaxing_hard_guard(self):
        solver=BimanualQP(dict(self.config,reference_kinematics=True),self.profile)
        self.addCleanup(solver.close)
        target=solver.capture(self.feedback);target[0,3]+=.2
        initial=np.array([self.feedback[n] for n in solver.names]);ref=initial.copy()
        scales=[]
        for _ in range(200):
            out,metrics=propose(solver,self.feedback,target,reference=ref,dt=.02)
            ref=np.asarray(out);scales.append(metrics[2])
            self.assertLessEqual(float(np.max(np.abs(ref-initial))),.8*solver.max_reference_error+1e-10)
        self.assertLess(min(scales),.99)
        self.assertGreater(float(np.max(np.abs(ref-initial))),.01)
        wrong=ref.copy();wrong[0]=initial[0]+solver.max_reference_error+.01
        with self.assertRaisesRegex(ValueError,'REFERENCE_TRACKING_ERROR'):
            propose(solver,self.feedback,target,reference=wrong)
        self.assertFalse(solver.captured)

    def test_large_tracking_error_and_gap_require_recapture(self):
        initial = np.array([self.feedback[n] for n in self.qp.names])
        tool = self.qp.capture(self.feedback)
        wrong = initial.copy(); wrong[0] += .2
        with self.assertRaisesRegex(ValueError, 'REFERENCE_TRACKING_ERROR'):
            propose(self.qp, self.feedback, tool, reference=wrong)
        with self.assertRaisesRegex(ValueError, 'NOT_CAPTURED'):
            propose(self.qp, self.feedback, tool)
        self.qp.capture(self.feedback)
        with self.assertRaisesRegex(ValueError, 'INTEGRATION_INTERVAL'):
            propose(self.qp, self.feedback, tool, dt=.101)
        self.qp.capture(self.feedback)
        propose(self.qp, self.feedback, tool, dt=.02)

    def test_all_thirteen_config_fields_reach_native_validation(self):
        self.assertEqual(len(NativeConfig._fields_[2:]), 13)
        for name, _ in NativeConfig._fields_[2:]:
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    solver = BimanualQP(dict(self.config, **{name:float('nan')}), self.profile)
                    self.addCleanup(solver.close)
                    solver.capture(self.feedback)
                if name not in ('max_linear_speed', 'max_angular_speed', 'max_relative_error'):
                    self.assertFalse(solver.captured)
        self.qp.capture(self.feedback)

    def test_shared_motion_weight_reaches_native_and_survives_recapture(self):
        solver=BimanualQP(dict(self.config,shared_motion_weight=.1),self.profile)
        self.addCleanup(solver.close)
        native=solver.lib.bq_shared_motion_weight
        with patch.object(solver.lib,'bq_shared_motion_weight',wraps=native) as configure:
            for _ in range(2):
                target=solver.capture(self.feedback)
                out,_=propose(solver,self.feedback,target)
                self.assertLess(np.max(np.abs(np.asarray(out)-[self.feedback[n] for n in solver.names])),1e-6)
            self.assertEqual(configure.call_count,2)
            self.assertEqual(configure.call_args.args[1],.1)
        self.assertEqual(native(solver.handle,-1.),0)
        with self.assertRaisesRegex(ValueError,'not captured|not initialized'):
            propose(solver,self.feedback,target)

    def test_coupled_lock_survives_recapture_without_affecting_independent_arms(self):
        # Lock a moving arm axis too, so independent mode proves the coupled
        # policy is inactive beyond its already-held shared group.
        names=[self.profile.groups['waist'][0],self.profile.groups['left_arm'][0]]
        solver=BimanualQP(dict(self.config,coupled_locked_joints=names),self.profile)
        self.addCleanup(solver.close)
        native=solver.lib.bq_coupled_locked_joints
        with patch.object(solver.lib,'bq_coupled_locked_joints',wraps=native) as configure:
            for _ in range(2):
                tool=solver.capture(self.feedback)
                target=tool.copy();target[0,3]+=.005
                out,_=propose(solver,self.feedback,target)
                for name in names:
                    self.assertEqual(out[solver.names.index(name)],self.feedback[name])
            self.assertEqual(configure.call_count,2)
            with patch.object(solver,'check_independent_path'):
                solver.capture_independent(self.feedback)
            self.assertEqual(configure.call_count,2)
            solver.capture(self.feedback)
            self.assertEqual(configure.call_count,3)

    def test_limit_avoidance_survives_both_capture_modes_and_rejects_invalid_native_policy(self):
        solver=BimanualQP(dict(self.config,limit_avoidance_margin=.15,limit_avoidance_weight=1.),self.profile)
        self.addCleanup(solver.close)
        native=solver.lib.bq_limit_avoidance
        with patch.object(solver,'check_independent_path'), \
                patch.object(solver.lib,'bq_limit_avoidance',wraps=native) as configure:
            for capture in (solver.capture,solver.capture_independent,solver.capture):
                target=capture(self.feedback)
                if capture.__name__=='capture':
                    out,_=propose(solver,self.feedback,target)
                    np.testing.assert_allclose(out,[self.feedback[n] for n in solver.names],atol=1e-7)
                    target=target.copy();target[2,3]+=.005
                    propose(solver,self.feedback,target)  # Existing grasp/path checks remain active.
            self.assertEqual(configure.call_count,3)
            self.assertEqual(configure.call_args.args[1:],(.15,1.))
        self.assertEqual(native(solver.handle,100.,1.),0)
        with self.assertRaisesRegex(ValueError,'not captured|not initialized'):
            propose(solver,self.feedback,np.eye(4))

    def test_limit_avoidance_is_directional_finite_and_preserves_hard_limits(self):
        # Exercise the actual C ABI on both sides, with accepted-reference-only
        # proximity as well as kinematic proximity. No device/ROS calls.
        solver=BimanualQP(dict(self.config,posture_gain=0.),self.profile)
        self.addCleanup(solver.close)
        solver.independent_abi()
        import ctypes as c
        configure=solver.lib.bq_limit_avoidance
        configure.argtypes,configure.restype=[c.c_void_p,c.c_double,c.c_double],c.c_int
        index=len(solver.shared_names);name=solver.names[index]
        lo,hi=solver.limits[name]
        def sample(sign,distance,direction,weight,reference_only=False):
            feedback=dict(self.feedback);feedback[name]=(hi-distance if sign>0 else lo+distance)
            reference=np.array([feedback[n] for n in solver.names],dtype=np.float64)
            if reference_only:feedback[name]-=sign*.2
            q=solver._q(feedback)
            poses=[np.empty((4,4)),np.empty((4,4))]
            target_q=q.copy();target_q[solver.model_names.index(name)]+=direction*min(.02,distance)
            self.assertTrue(solver.lib.bq_flange_poses(solver.handle,solver._ptr(target_q),solver.nq,
                solver._ptr(poses[0]),solver._ptr(poses[1])),solver._error())
            self.assertTrue(solver.lib.bq_capture_independent(solver.handle,solver._ptr(q),solver.nq,
                c.byref(solver.native_config)))
            self.assertTrue(configure(solver.handle,.15,weight))
            out=np.empty(len(solver.names));metrics=np.empty(3)
            self.assertTrue(solver.lib.bq_solve_independent(solver.handle,solver._ptr(q),solver.nq,
                solver._ptr(reference),len(reference),solver._ptr(poses[0]),solver._ptr(poses[1]),1,
                .01,solver._ptr(out),solver._ptr(metrics)),solver._error())
            for n,value in zip(solver.names,out):
                self.assertGreaterEqual(value,solver.limits[n][0]-1e-9)
                self.assertLessEqual(value,solver.limits[n][1]+1e-9)
            np.testing.assert_allclose(out[index+len(self.profile.groups['left_arm']):],
                                       reference[index+len(self.profile.groups['left_arm']):],atol=1e-9)
            return (out-reference)/.01
        for sign in (-1.,1.):
            for reference_only in (False,True):
                with self.subTest(sign=sign,reference_only=reference_only):
                    baseline=sample(sign,.05,sign,0.,reference_only)
                    softened=sample(sign,.05,sign,1.,reference_only)
                    self.assertGreater(sign*baseline[index],1e-5)
                    self.assertGreater(sign*softened[index],0.)
                    self.assertLess(sign*softened[index],.9*sign*baseline[index])
                    inward=sample(sign,.05,-sign,0.,reference_only)
                    np.testing.assert_allclose(sample(sign,.05,-sign,1.,reference_only),inward,atol=2e-5)
            np.testing.assert_allclose(sample(sign,.05,0.,1.),0.,atol=1e-7)
            np.testing.assert_allclose(sample(sign,.3,sign,1.),sample(sign,.3,sign,0.),atol=2e-5)
            self.assertLessEqual(sign*sample(sign,0.,sign,1.)[index],1e-8)

    def test_shared_targets_are_reachable_from_json_and_can_be_cleared(self):
        name = self.qp.shared_names[0]
        cfg = dict(self.config, shared_target_weight=.3,
                   shared_targets={n:self.feedback[n]+(.03 if n==name else 0.)
                                   for n in self.qp.shared_names})
        solver = BimanualQP(cfg, self.profile)
        self.addCleanup(solver.close)
        tool = solver.capture(self.feedback)
        moved, _ = propose(solver, self.feedback, tool)
        self.assertGreater(moved[0]-self.feedback[name], 1e-5)
        solver.set_shared_targets(None)
        held, _ = propose(solver, self.feedback, tool)
        self.assertLess(abs(held[0]-self.feedback[name]), 1e-6)
        with self.assertRaisesRegex(ValueError, 'SHARED_TARGET_LAYOUT'):
            solver.set_shared_targets({'unknown': 0.})

    def test_posture_policy_survives_recapture_and_native_failure_invalidates(self):
        cfg=dict(self.config,posture_policy={'reference':'initial_capture','position_bounds':{}})
        solver=BimanualQP(cfg,self.profile)
        self.addCleanup(solver.close)
        feedback=dict(self.feedback)
        tool=solver.capture(feedback)
        preferred=solver.posture_reference.copy()
        target=tool.copy();target[0,3]+=.02
        for _ in range(20):
            positions,_=propose(solver,feedback,target)
            feedback.update(zip(solver.names,positions))
        self.assertGreater(np.linalg.norm(np.array([feedback[n] for n in solver.names])-preferred),1e-4)
        solver.capture(feedback)
        np.testing.assert_array_equal(solver.posture_reference,preferred)
        p=solver._ptr
        invalid=solver.posture_upper.copy();invalid[0]=float('nan')
        self.assertEqual(solver.lib.bq_posture_policy(solver.handle,p(preferred),p(solver.posture_lower),
                                                     p(invalid),len(preferred)),0)
        with self.assertRaisesRegex(ValueError,'not captured'):
            propose(solver,feedback,target)
        self.assertFalse(solver.captured)

    def test_posture_policy_rejects_unknown_nonfinite_or_widened_bounds(self):
        name=self.qp.names[0]
        for bounds in ({'unknown':[-1.,1.]},{name:[float('nan'),1.]},
                       {name:[self.profile.limits[name][0]-1.,self.profile.limits[name][1]]}):
            cfg=dict(self.config,posture_policy={'reference':'initial_capture','position_bounds':bounds})
            with self.assertRaisesRegex(ValueError,'POSTURE'):
                BimanualQP(cfg,self.profile)

    def test_profile_position_limits_are_used_inside_qp(self):
        tool = self.qp.capture(self.feedback)
        target = tool.copy(); target[0,3] += .015
        trial, _ = propose(self.qp, self.feedback, target)
        delta = np.array(trial)-[self.feedback[n] for n in self.qp.names]
        index = int(np.argmax(np.abs(delta)))
        name = self.qp.names[index]
        limits = dict(self.profile.limits)
        lo, hi = limits[name]
        q = self.feedback[name]
        limits[name] = (lo, q+1e-4) if delta[index] > 0 else (q-1e-4, hi)
        solver = BimanualQP(dict(self.config, limit_margin=1e-5), replace(self.profile, limits=limits))
        self.addCleanup(solver.close)
        solver.capture(self.feedback)
        out, _ = propose(solver, self.feedback, target, dt=.1)
        self.assertGreaterEqual(out[index], limits[name][0])
        self.assertLessEqual(out[index], limits[name][1])

    def test_native_rejects_null_buffers_wrong_lengths_and_nonfinite_pose(self):
        tool = self.qp.capture(self.feedback)
        q = self.qp._q(self.feedback)
        p = self.qp._ptr
        ref = np.array([self.feedback[n] for n in self.qp.names])
        out = np.full(len(ref), 123.)
        metrics = np.empty(3)
        self.assertEqual(self.qp.lib.bq_limits(self.qp.handle, None, p(out), p(out), len(ref)), 0)
        self.assertEqual(self.qp.lib.bq_solve(self.qp.handle, p(q), len(q), p(ref), len(ref)-1,
                                            p(tool), .01, p(out), p(metrics)), 0)
        bad = tool.copy(); bad[3,0] = float('nan')
        self.assertEqual(self.qp.lib.bq_solve(self.qp.handle, p(q), len(q), p(ref), len(ref),
                                            p(bad), .01, p(out), p(metrics)), 0)
        np.testing.assert_array_equal(out, np.full(len(ref), 123.))
        self.qp.close()
        with self.assertRaisesRegex(ValueError, 'CLOSED'):
            self.qp.capture(self.feedback)

    def test_invalid_grasp_geometry_and_target_fail_closed(self):
        with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_GEOMETRY'):
            self.qp.capture(dict.fromkeys(self.qp.model_names,0.))
        tool=self.qp.capture(self.feedback)
        bad=tool.copy();bad[0,0]=-1.
        with self.assertRaisesRegex(ValueError,'invalid SE3'):
            propose(self.qp,self.feedback,bad)

    def test_other_robot_without_shared_waist_group(self):
        left=['left_joint_'+str(k) for k in range(1,7)]
        right=['right_joint_'+str(k) for k in range(1,7)]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'profile.json'
            path.write_text(json.dumps({'name':'two_arm_fixture',
                'groups':{'left':left,'right':right},
                'limits':{n:[-2.5,2.5] for n in left+right},
                'max_speed':.5,'capabilities':['joint_position']}))
            profile=Profile.load(path)
            cfg=dict(self.config,urdf=str(ROOT/'src/capabilities/bindu_bimanual_qp/test/two_arms.urdf'),
                resource_groups=['left','right'],left_frame='left_ee',right_frame='right_ee',
                left_to_tool=[1,0,0,.12,0,1,0,-.35,0,0,1,0,0,0,0,1],
                flange_distance_range=[.5,1.5])
            solver=BimanualQP(cfg,profile)
            try:
                self.assertEqual(solver.names,tuple(left+right))
                tool=solver.capture(dict.fromkeys(solver.model_names,0.))
                self.assertEqual(tool.shape,(4,4))
            finally:
                solver.close()

    def test_snowbot_cad_waist_and_seven_axis_arm_layout(self):
        config=json.loads((package_share("snowbot_bringup")/'config/examples/snowbot/bimanual_snowbot_sim.json').read_text())
        config['urdf']=str(package_share("snowbot_description")/'urdf/snowbot_control.urdf')
        profile=Profile.load(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_sim.json')
        solver=BimanualQP(config,profile)
        try:
            self.assertEqual(solver.names[:2],('body_joint_1','body_joint_2'))
            self.assertEqual(len(solver.names),16)
            self.assertEqual(len(solver.model_names),20)
            self.assertNotIn('arm_l_joint_8',solver.names)
            feedback=dict.fromkeys(solver.model_names,0.)
            tool=solver.capture(feedback)
            self.assertAlmostEqual(tool[1,3],0.,places=6)
            waist_changes=[]
            for axis in (0,1):
                target=tool.copy();target[axis,3]+=.01
                positions,metrics=propose(solver,feedback,target)
                waist_changes.append(abs(positions[1-axis]))
                self.assertLess(metrics[1],1e-6)
                for name,value in zip(solver.names,positions):
                    lo,hi=profile.limits[name]
                    self.assertLessEqual(lo,value)
                    self.assertLessEqual(value,hi)
                    self.assertLessEqual(abs(value),profile.speed(name)*config['sample_period']+1e-6)
            self.assertTrue(all(change>1e-5 for change in waist_changes))
        finally:
            solver.close()

    def test_shovel_grasp_checks_orientation_and_invalidates_failed_capture(self):
        config=json.loads((package_share("snowbot_bringup")/'config/examples/snowbot/bimanual_snowbot_shovel.json').read_text())
        config['urdf']=str(package_share("snowbot_description")/'urdf/snowbot_control.urdf')
        profile=Profile.load(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_sim.json')
        solver=BimanualQP(config,profile)
        self.addCleanup(solver.close)
        ready=dict(config['demo']['initial_positions_rad'])
        tool=solver.capture(ready)
        bad=dict(ready)
        bad['arm_r_joint_7']-=.1
        lo,hi=profile.limits['arm_r_joint_7']
        self.assertLessEqual(lo,bad['arm_r_joint_7'])
        self.assertLessEqual(bad['arm_r_joint_7'],hi)
        # The hands are still within the distance gate, but cannot hold this
        # rigid shaft in its configured orientation.
        with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_POSE'):
            solver.capture(bad)
        with self.assertRaisesRegex(ValueError,'BIMANUAL_NOT_CAPTURED'):
            propose(solver,ready,tool)
        solver.capture(ready)
        _,metrics=propose(solver,ready,tool)
        self.assertLess(metrics[1],1e-6)

    def test_shovel_grasp_rejects_inconsistent_second_attachment(self):
        config=json.loads((package_share("snowbot_bringup")/'config/examples/snowbot/bimanual_snowbot_shovel.json').read_text())
        config['urdf']=str(package_share("snowbot_description")/'urdf/snowbot_control.urdf')
        profile=Profile.load(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_sim.json')
        attachment=np.array(config['right_to_tool']).reshape(4,4)
        attachment[0,3]+=.02
        config['right_to_tool']=attachment.ravel().tolist()
        solver=BimanualQP(config,profile)
        self.addCleanup(solver.close)
        with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_POSE'):
            solver.capture(config['demo']['initial_positions_rad'])


class AxialShovelTests(unittest.TestCase):
    def test_ground_limited_stream_with_simulated_joint_executor(self):
        import copy
        from bindu_contracts.teleoperation import ToolPoseFrame
        from tools.analysis.plan_shovel_motion import run_input_stream
        cfg=load_tool_config(package_share('snowbot_bringup')/'config/robots/snowbot/bimanual_snowbot_real.json')
        cfg['urdf']=self.cfg['urdf']
        cfg.update(reference_kinematics=True,tracking_feedback='reference',input_frame='car_base_link',
                   tool_velocity_feedforward=True,vr_ground_limit={'max_penetration_m':.03})
        solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
        initial=solver.capture(self.ready);limit=solver.ground_limit
        limit.floor=float((limit.points@initial.T)[:,2].min())
        samples=[];original=limit.project
        def observe(raw,measured):
            out=original(raw,measured);samples.append(dict(limit.diagnostic))
            return out
        def frames():
            for i in range(240):
                pose=initial.copy()
                pose[2,3]-=min(i,60)*.002-max(0,i-140)*.001
                pose[0,3]+=min(max(0,i-60),40)*.0002
                yield ToolPoseFrame('ground_sim',i,round(i*self.profile.control_period,9),
                    'car_base_link',tuple(pose.ravel()),False)
        with patch.object(limit,'project',side_effect=observe):
            records,events,packets,_=run_input_stream(solver,self.profile,cfg,self.ready,frames())
        self.assertEqual(len(packets),240)
        self.assertTrue(any(e['event']=='input_timeout_stop' for e in events))
        self.assertTrue(any(s['blocked'] for s in samples))
        self.assertTrue(any(s['releasing'] for s in samples))
        self.assertGreaterEqual(min(s['limited_height_m'] for s in samples),-.03-1e-12)
        self.assertGreater(samples[-1]['limited_height_m'],samples[100]['limited_height_m']+.04)
        final=np.empty((4,4),dtype=np.float64)
        self.assertTrue(solver.lib.bq_tool_pose(solver.handle,solver._ptr(solver._q(records[-1]['q'])),solver.nq,solver._ptr(final)))
        self.assertGreater(limit.height(final),.02)

    def test_ground_release_preserves_joint_reference_and_bounds_feedforward(self):
        import copy
        cfg=load_tool_config(package_share('snowbot_bringup')/'config/robots/snowbot/bimanual_snowbot_real.json')
        cfg['urdf']=self.cfg['urdf']
        cfg.update(reference_kinematics=True,tracking_feedback='reference',
                   tool_velocity_feedforward=True,vr_ground_limit={'max_penetration_m':.03})
        solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
        target=solver.capture(self.ready)
        limit=solver.ground_limit
        # A planar contact at the initial blade height; fixed feedback models
        # the normal motion blocked by contact, not a physical force simulation.
        limit.floor=float((limit.points@target.T)[:,2].min())
        reference=np.array([self.ready[n] for n in solver.names])
        original=solver.lib.bq_solve_tracking;velocities=[]
        def track(*args):
            velocities.append(np.ctypeslib.as_array(args[6],shape=(6,)).copy())
            return original(*args)
        with patch.object(solver.lib,'bq_solve_tracking',side_effect=track):
            for i in range(61):
                raw=target.copy();raw[2,3]-=i*.002
                reference,_=solver.solve(self.ready,raw,reference=reference,dt=.02,target_stamp=i*.02)
                self.assertGreaterEqual(limit.diagnostic['limited_height_m'],-.03-1e-12)
            self.assertTrue(limit.blocked)
            before=np.array(reference);raw[2,3]+=.001
            reference,_=solver.solve(self.ready,raw,reference=reference,dt=.02,target_stamp=1.22)
        self.assertTrue(limit.diagnostic['releasing'])
        self.assertAlmostEqual(limit.height(solver.target_sample[1]),.001)
        self.assertAlmostEqual(velocities[-1][2],.05)
        self.assertLess(np.max(np.abs(np.array(reference)-before)),self.profile.max_speed*.02+1e-9)
        self.assertTrue(solver.captured)
        solver.capture(self.ready)
        self.assertEqual(limit.offset,0.)

    def test_reclutch_keeps_rigid_grasp_and_rejects_accumulated_drift(self):
        cfg=dict(self.cfg,grasp_reference_source='measured_rigid',reference_kinematics=True)
        solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
        solver.capture(self.ready)
        original=solver.grasp_reference.copy()
        held=np.array([self.ready[n] for n in solver.names])
        # Each individual change is inside 0.02 rad. Repeated capture must
        # compare against the first hold, including after a rejected attempt.
        with patch.object(solver,'_validate_geometry'):
            for drift in (.006,.012,.018):
                measured=dict(self.ready);measured['arm_r_joint_7']+=drift
                solver.capture(measured,reference=held)
                np.testing.assert_array_equal(solver.grasp_reference,original)
                np.testing.assert_allclose(solver.capture(measured,reference=held),
                    solver.capture(self.ready,reference=held),atol=1e-12)
            for drift in (.024,.024):
                measured=dict(self.ready);measured['arm_r_joint_7']+=drift
                with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_POSE'):
                    solver.capture(measured,reference=held)
                self.assertFalse(solver.captured)
                np.testing.assert_array_equal(solver.rigid_grasp_reference,original)
            # Native equality also retains the original relative pose: it
            # must request recovery rather than accept drift as zero error.
            measured=dict(self.ready);measured['arm_r_joint_7']+=.012
            target=solver.capture(measured)
            _,metrics=propose(solver,measured,target)
            self.assertGreater(metrics[1],.01)
            invalid=dict(measured);name='arm_r_joint_7'
            invalid[name]=solver.limits[name][1]+.01
            with self.assertRaisesRegex(ValueError,'BIMANUAL_MEASURED_POSITION_LIMIT:'+name):
                solver.capture(invalid)
            invalid[name]=float('nan')
            with self.assertRaisesRegex(ValueError,'BIMANUAL_FEEDBACK_NONFINITE'):
                solver.capture(invalid)

    def test_successful_independent_capture_ends_rigid_hold_scope(self):
        solver=BimanualQP(dict(self.cfg,grasp_reference_source='measured_rigid'),self.profile)
        self.addCleanup(solver.close)
        solver.capture(self.ready);original=solver.grasp_reference.copy()
        measured=dict(self.ready);measured['arm_r_joint_7']+=.024
        with patch.object(solver,'_validate_geometry'),patch.object(solver,'check_independent_path'):
            solver.capture_independent(measured,preserve_rigid_grasp=True)
            np.testing.assert_array_equal(solver.rigid_grasp_reference,original)
            with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_POSE'):
                solver.capture(measured)
            solver.capture_independent(measured)
            self.assertIsNone(solver.rigid_grasp_reference)
            solver.capture(measured)
        self.assertGreater(np.linalg.norm(solver.grasp_reference-original),.02)

    def test_measured_rigid_capture_preserves_actual_grasp_without_nominal_coaxial_gate(self):
        cfg=dict(self.cfg,grasp_reference_source='measured_rigid')
        solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
        q=dict(self.ready);q['arm_r_joint_7']-=.05
        with self.assertRaisesRegex(ValueError,'BIMANUAL_GRASP_POSE'):self.qp.capture(q)
        # This synthetic skew intersects the configured shaft: the new
        # capture policy must still reject the physical geometry.
        with self.assertRaisesRegex(ValueError,'GRASP_PENETRATION'):solver.capture(q)
        # Isolate the native relative-pose contract from that CAD collision.
        with patch.object(solver,'check_path'):solver.capture(q)
        np.testing.assert_allclose(solver._grip_error(solver.grasp_reference),(0.,0.),atol=1e-7)
        shifted=solver.grasp_reference.copy();shifted[0,3]+=.02
        self.assertGreater(solver._grip_error(shifted)[0],solver.grasp_position_tolerance)
        with self.assertRaisesRegex(ValueError,'REQUIRES_RIGID'):solver.capture(q,'right_axial')

    def setUp(self):
        self.cfg=json.loads((package_share("snowbot_bringup")/'config/examples/snowbot/bimanual_snowbot_shovel.json').read_text())
        self.cfg['urdf']=str(package_share("snowbot_description")/'urdf/snowbot_control.urdf')
        self.profile=Profile.load(package_share("snowbot_bringup")/'config/examples/snowbot/snowbot_sim.json')
        self.qp=BimanualQP(self.cfg,self.profile)
        self.addCleanup(self.qp.close)
        self.ready=self.cfg['demo']['initial_positions_rad']

    def test_measured_contact_center_is_frozen_at_capture(self):
        import copy
        cfg=copy.deepcopy(self.cfg);cfg['grasp_reference_source']='measured_rigid'
        cfg['demo']['check_grasp_contacts']=False
        solver=BimanualQP(cfg,self.profile);self.addCleanup(solver.close)
        q=dict(self.ready);q['arm_r_joint_7']-=.05
        setter=solver.collision_check.set_contact_centers
        with patch.object(solver.collision_check,'set_contact_centers',wraps=setter) as update:
            # Isolate recapture binding from this deliberately skewed CAD pose.
            with patch.object(solver,'check_path'):solver.capture(q)
            inverse=np.linalg.inv(solver.tool);recipe=cfg['demo']
            left=(inverse @ np.r_[recipe['grip_offset_m'],1.])[:3]
            right=(inverse @ solver.grasp_reference @ np.r_[recipe['right_grip_offset_m'],1.])[:3]
            expected=float((right-left) @ np.asarray(recipe['shaft_axis_in_tool']))
            update.assert_called_once_with({n:expected for n,b in recipe['shaft_contacts'].items() if b['grip']=='right'})
            with patch.object(solver,'_validate_geometry'):
                solver.check_path(q,[q[n] for n in solver.names])
            self.assertEqual(update.call_count,1)  # Following cannot move the exemption.

    def test_axial_capture_and_relock_preserve_tool_with_grip_checks(self):
        before=self.qp.capture(self.ready)
        axial=self.qp.capture(self.ready,'right_axial')
        np.testing.assert_allclose(axial,before,atol=1e-12)
        q,_=propose(self.qp,self.ready,axial)
        np.testing.assert_allclose(q,[self.ready[n] for n in self.qp.names],atol=1e-7)
        rigid=self.qp.capture(self.ready,'rigid')
        np.testing.assert_allclose(rigid,before,atol=1e-12)
        with self.assertRaisesRegex(ValueError,'GRASP_MODE'):
            self.qp.capture(self.ready,'unknown')
        with self.assertRaisesRegex(ValueError,'NOT_CAPTURED'):
            propose(self.qp,self.ready,rigid)

    def test_guard_rejects_tool_into_body_and_failed_capture_invalidates(self):
        # Isolate the geometry guard: the configured posture envelope now
        # rejects this large bend before it can reach collision checking.
        cfg=dict(self.cfg);cfg.pop('posture_policy',None);cfg.pop('posture_reference_margin_rad',None)
        solver=BimanualQP(cfg,self.profile)
        self.addCleanup(solver.close)
        solver.capture(self.ready)
        bad=dict(self.ready)
        bad['body_joint_2']+=.7
        with self.assertRaisesRegex(ValueError,'CLEARANCE|COLLISION|GROUND'):
            solver.capture(bad,'right_axial')
        self.assertFalse(solver.captured)

    def test_posture_envelope_rejects_capture_and_invalidates_reference(self):
        tool=self.qp.capture(self.ready)
        bad=dict(self.ready);bad['body_joint_2']+=.7
        with self.assertRaisesRegex(ValueError,'POSTURE_POLICY'):
            self.qp.capture(bad,'right_axial')
        self.assertFalse(self.qp.captured)
        with self.assertRaisesRegex(ValueError,'NOT_CAPTURED'):
            propose(self.qp,self.ready,tool)

    def test_axial_attachment_matches_shovel_geometry(self):
        np.testing.assert_allclose(self.cfg['right_axial_grasp']['axis_in_tool'],
                                   self.cfg['demo']['shaft_axis_in_tool'])
        np.testing.assert_allclose(self.cfg['right_axial_grasp']['grip_in_right_flange_m'],
                                   self.cfg['demo'].get('right_grip_offset_m', self.cfg['demo']['grip_offset_m']))

    def test_native_failed_axial_capture_cannot_reuse_rigid_reference(self):
        import ctypes as c
        tool=self.qp.capture(self.ready)
        q=self.qp._q(self.ready)
        invalid=self.qp.tool_grip.copy();invalid[0,0]=float('nan')
        ok=self.qp.lib.bq_capture_axial(self.qp.handle,self.qp._ptr(q),self.qp.nq,
            self.qp._ptr(self.qp.tool),self.qp._ptr(self.qp.right_grip),self.qp._ptr(invalid),
            c.byref(self.qp.native_config))
        self.assertEqual(ok,0)
        with self.assertRaisesRegex(ValueError,'not captured'):
            propose(self.qp,self.ready,tool)
        self.assertFalse(self.qp.captured)
