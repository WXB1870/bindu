"""Single-arm clutch and relative-target state machine, independent of ROS/IK."""
import math
import uuid
import numpy as np
from bindu_contracts.teleoperation import IKRequest
from .vr.mapping import robot_pose, relative_target, direction_reference, engagement_yaw, headset_pose
from .vr.one_euro import configured_pose_filter


class TeleopSession:
    def __init__(self, config, names):
        self.cfg, self.names = config, tuple(names)
        self.identity = uuid.uuid4().hex
        self.source = None
        self.seq = -1
        self.generation = 0
        self.mode = 'idle'
        self.grip_press = float(config.get('grip_press_threshold',.7))
        self.grip_release = float(config.get('grip_release_threshold',.3))
        if not 0 <= self.grip_release < self.grip_press <= 1:
            raise ValueError('VR_GRIP_THRESHOLDS')
        self.released = False
        self.pressed_since = None
        self.anchor_input = self.anchor_robot = None
        self.anchor_pending = False
        self.last_requested = -1
        self.last_result = -float('inf')
        self.frame = None
        self.clutch_seq = 0
        self.pose_filter = configured_pose_filter(config.get('pose_filter'))
        self.raw_pose = self.filtered_pose = None
        self.direction_reference=direction_reference(config)
        self.mapping_yaw=config.get('operator_yaw_rad',0.)
        self.heading_input=None

    def ingest(self, frame, now):
        try:
            return self._ingest(frame, now)
        except ValueError:
            if self.pose_filter:
                self.pose_filter.reset()
            self.filtered_pose = None
            raise

    def _ingest(self, frame, now):
        if (frame.side != self.cfg['side'] or not frame.source_id or
                type(frame.seq) is not int or frame.seq < 0 or not math.isfinite(now) or
                not math.isfinite(frame.stamp) or not 0 <= now-frame.stamp <= self.cfg['input_max_age']):
            raise ValueError('VR_STALE_OR_INVALID_FRAME')
        if self.source is not None and frame.source_id != self.source:
            raise ValueError('VR_CONNECTION_CHANGED')
        if frame.seq <= self.seq:
            return False
        if not frame.valid:
            raise ValueError('VR_TRACKING_INVALID')
        pose = robot_pose(frame.pose)
        previous_mode = self.mode
        if not all(math.isfinite(x) and 0 <= x <= 1 for x in (frame.grip, frame.trigger)):
            raise ValueError('VR_INVALID_BUTTON')
        if frame.stop:
            raise ValueError('VR_STOP')
        if frame.init:
            # No verified initial posture exists yet. Never silently move to zero.
            raise ValueError('VR_INIT_NOT_CONFIGURED')
        if self.pose_filter and self.frame is not None:
            if frame.stamp < self.frame.stamp:
                raise ValueError('VR_FILTER_TIME_ORDER')
            if self.mode == 'follow' and frame.stamp-self.frame.stamp > self.cfg['input_max_age']:
                raise ValueError('VR_INPUT_TIMEOUT')
        if self.frame is not None and frame.stamp < self.frame.stamp:
            raise ValueError('VR_INPUT_UNORDERED')
        if type(frame.clutch_seq) is not int or frame.clutch_seq < self.clutch_seq:
            raise ValueError('VR_CLUTCH_UNORDERED')
        if (frame.grip>=self.grip_release and frame.clutch_seq==self.clutch_seq and
                (self.mode=='follow' or self.pressed_since is not None) and
                self.direction_reference=='headset_on_engage'):
            headset_pose(frame,self.cfg,now)  # Direction was locked at the squeeze edge.
        if frame.clutch_seq != self.clutch_seq:
            if self.pose_filter:
                self.pose_filter.reset()
            self.released, self.pressed_since = True, None
            self.generation += 1
            self.mode = 'idle'
            self.anchor_input = self.anchor_robot = None
            self.anchor_pending = False
        self.clutch_seq = frame.clutch_seq
        self.source, self.seq, self.frame = frame.source_id, frame.seq, frame
        if frame.grip < self.grip_release:
            self.released, self.pressed_since = True, None
            if self.mode != 'idle':
                self.generation += 1
                self.mode = 'idle'
                self.anchor_input = self.anchor_robot = None
                self.anchor_pending = False
        elif frame.grip > self.grip_press and self.released:
            if self.pressed_since is None:
                self.mapping_yaw=engagement_yaw(frame,self.cfg,now)
                self.heading_input=dict(source_id=frame.head_source_id,seq=frame.head_seq,
                    stamp=frame.head_stamp,age_s=frame.head_age_s,input_stamp=frame.stamp)
                self.pressed_since = frame.stamp
            if frame.stamp-self.pressed_since >= self.cfg['engage_seconds'] and self.mode == 'idle':
                self.mode = 'follow'
                self.generation += 1
        if self.pose_filter:
            if self.mode != 'follow' or previous_mode != self.mode:
                self.pose_filter.reset()
            self.filtered_pose = self.pose_filter.update(pose, frame.stamp)
        else:
            self.filtered_pose = pose
        self.raw_pose = pose
        return True

    def check(self, now):
        if self.frame is None or not 0 <= now-self.frame.stamp <= self.cfg['input_max_age']:
            if self.pose_filter:
                self.pose_filter.reset()
            self.filtered_pose = None
            raise ValueError('VR_INPUT_TIMEOUT')

    def request(self, positions, feedback_stamp, now):
        self.check(now)
        if not 0 <= now-feedback_stamp <= self.cfg['feedback_max_age']:
            raise ValueError('TELEOP_FEEDBACK_STALE')
        if self.mode != 'follow' or self.anchor_pending or self.seq == self.last_requested:
            return None
        origin = self.frame.stamp
        result_until = None
        if 'result_max_age' in self.cfg:
            origin = min(origin, feedback_stamp)
            result_until = origin + self.cfg['result_max_age']
            if now >= result_until:
                return None
        seed = tuple(positions[n] for n in self.names)
        context = (tuple(positions[n] for n in sorted(self.cfg['kinematics']['locked_joints']))
                   if self.cfg['kinematics'].get('measured_context', False) else ())
        if not all(math.isfinite(q) for q in seed+context):
            raise ValueError('TELEOP_INVALID_FEEDBACK')
        current = tuple(self.filtered_pose.ravel())
        target = ()
        if self.anchor_robot is None:
            self.anchor_input = current
            self.anchor_pending = True
        else:
            target = relative_target(self.anchor_input, current, self.anchor_robot, self.cfg['position_scale'],
                                     mapping_mode=self.cfg.get('mapping_mode', 'v34_anchor'),
                                     operator_yaw_rad=self.mapping_yaw)
        self.last_requested = self.seq
        return IKRequest(self.identity+'_'+str(self.seq), self.generation, self.frame.stamp,
                         origin+self.cfg['command_max_age'], self.names, seed, target, context, result_until)

    def accept_result(self, result, now):
        req = result.request
        if (req.generation != self.generation or not req.request_id.startswith(self.identity+'_') or
                self.mode != 'follow'):
            return False
        if req.result_valid_until is not None and (now >= req.result_valid_until or result.code == 'IK_TIMEOUT'):
            if not req.target:
                self.anchor_pending = False  # The next fresh frame may establish the anchor.
            return False
        if not 0 <= now-req.stamp < self.cfg['command_max_age'] or req.stamp <= self.last_result:
            raise ValueError('TELEOP_IK_RESULT_EXPIRED')
        if not result.success:
            raise ValueError(result.code)
        if (req.names != self.names or len(result.positions) != len(self.names) or
                not all(math.isfinite(v) for v in result.positions)):
            raise ValueError('TELEOP_IK_LAYOUT')
        if not req.target:
            self.anchor_robot = tuple(np.asarray(result.pose).reshape(16))
            self.anchor_pending = False
        self.last_result = req.stamp
        return True
