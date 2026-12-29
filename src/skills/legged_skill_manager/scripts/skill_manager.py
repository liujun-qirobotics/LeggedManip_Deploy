#!/usr/bin/env python3
"""ROS 2 skill execution framework with a simple end-effector trajectory tree."""
import math
from types import SimpleNamespace
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException
import threading
import time

import py_trees
import yaml
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from approach import ApproachObjectTree, AlignmentError, validate
from legged_skill_interfaces.action import ApproachObject, MoveEndEffector, GraspObject, PlaceObject
from legged_wbc_interfaces.msg import SkillInterruption, SkillTarget, SkillGripper, WbcStatus
from legged_wbc_interfaces.srv import SkillSession


def slerp(a, b, t):
    dot = sum(x*y for x, y in zip(a, b))
    if dot < 0:
        b = [-v for v in b]
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > .9995:
        q = [x + t*(y-x) for x, y in zip(a, b)]
    else:
        theta = math.acos(dot)
        scale = math.sin(theta)
        q = [(math.sin((1-t)*theta)*x + math.sin(t*theta)*y)/scale for x, y in zip(a, b)]
    norm = math.sqrt(sum(x*x for x in q))
    return [x/norm for x in q]


class MoveTarget(py_trees.behaviour.Behaviour):
    def __init__(self, node, start, target, duration, session, goal):
        super().__init__('interpolate_end_effector')
        self.node, self.start, self.target = node, start, target
        self.duration, self.session, self.goal = duration, session, goal
        self.started = None
    def initialise(self):
        self.started = time.monotonic()
    def update(self):
        progress = min(1.0, (time.monotonic()-self.started)/self.duration)
        u = progress*progress*(3.0-2.0*progress)
        command = SkillTarget()
        command.session_id = self.session
        command.target.base_velocity = [0.0, 0.0, 0.0]
        command.target.ee_pose = [self.start[i]+u*(self.target[i]-self.start[i]) for i in range(3)] + slerp(self.start[3:], self.target[3:], u)
        command.target.header.stamp = self.node.get_clock().now().to_msg()
        self.node.target_pub.publish(command)
        return py_trees.common.Status.SUCCESS if progress >= 1 else py_trees.common.Status.RUNNING


class MapSegment(py_trees.behaviour.Behaviour):
    """Project map waypoints every tick. Start/home commands remain body-relative."""
    def __init__(self, track, start, end, duration, grip=0, *, limits=None):
        super().__init__('gripper' if grip else 'track_map')
        self.track, self.start, self.end = track, start, end
        self.duration, self.grip = duration, grip
        self.linear, self.angular = limits or (track.node.max_linear, track.node.max_angular)

    def initialise(self):
        self.started = time.monotonic()
        self.last_sent = 0.
        self.filtered_xyz = self.track.pose[:3]
        if self.stage:
            self.trace_stage('start')

    stage = None

    def trace_stage(self, event):
        self.track.node.get_logger().info(
            f'PlaceObject object={self.track.object_id} session={self.track.session} '
            f'stage={self.stage} event={event} elapsed_s={time.monotonic()-self.started:.2f} '
            f'command_xyz={[round(x,4) for x in self.track.pose[:3]]}')

    def terminate(self, new_status):
        if self.stage:
            self.trace_stage('command_done' if new_status == py_trees.common.Status.SUCCESS else 'interrupted')

    def update(self):
        track = self.track
        node = track.node
        frame = track.frame(self.grip == -1)
        now = time.monotonic()
        progress = min(1., (now-self.started)/self.duration)
        u = progress*progress*(3.-2.*progress)
        # Projection is affine. Transforming both endpoints with the same
        # snapshot also supports a smooth transition to/from a local pose.
        a, b = frame(self.start), frame(self.end)
        desired = [x+u*(y-x) for x,y in zip(a[:3],b[:3])] + slerp(a[3:],b[3:],u)
        node.check_bounds(desired)
        # Bound changes from localization corrections as well as interpolation.
        dt = min(.02, max(0., now-track.stamp))
        previous = track.pose
        # Filter map corrections during stationary waits and finger motion.
        if self.start is self.end:
            alpha = -math.expm1(-dt/.12)
            self.filtered_xyz = [x+alpha*(y-x) for x, y in zip(self.filtered_xyz, desired[:3])]
            if getattr(self, 'hold_z', False):
                # Stop the filter's remaining downward travel as well.
                self.filtered_xyz[2] = previous[2]
            desired[:3] = self.filtered_xyz
        delta = math.dist(previous[:3], desired[:3])
        fraction = min(1., self.linear*dt/max(delta, 1e-12))
        dot = min(1., abs(sum(x*y for x,y in zip(previous[3:],desired[3:]))))
        angle = 2*math.acos(dot)
        turn = min(1., self.angular*dt/max(angle, 1e-12))
        candidate = [x+fraction*(y-x) for x,y in zip(previous[:3],desired[:3])] + slerp(previous[3:],desired[3:],turn)
        if getattr(track, 'mobile', False):
            node.guard_head(candidate)
        track.pose = candidate
        track.stamp = now
        target = SkillTarget()
        target.session_id = track.session
        target.target.ee_pose = track.pose
        target.target.base_velocity = [0.,0.,0.]
        target.target.header.stamp = node.get_clock().now().to_msg()
        node.target_pub.publish(target)
        if self.grip and now-self.last_sent >= .2:
            node.grip_pub.publish(SkillGripper(session_id=track.session, command=self.grip))
            self.last_sent = now
        # Finish the rate-limited command, without checking physical FK.
        if progress >= 1 and delta <= self.linear*dt+.002 and angle <= self.angular*dt+.001:
            return py_trees.common.Status.SUCCESS
        if now-self.started > self.duration+5.:
            raise ValueError('map target moving faster than WBC command limits')
        return py_trees.common.Status.RUNNING


class CarryLift(MapSegment):
    """Finish the lift relative to the last commanded grasp pose, not the navigation home pose."""
    def __init__(self, track):
        super().__init__(track, None, None, 1.)

    def initialise(self):
        super().initialise()
        node = self.track.node
        cfg = node.skills_cfg['grasp']
        xyz, quat = self.track.pose[:3], self.track.pose[3:]
        # Keep 10 mm beyond the head guard, never force the arm forward.
        retract = min(cfg['carry_retract_x'], max(0., xyz[0]-.45))
        target = [xyz[0]-retract, xyz[1], node.ground+cfg['carry_height']]
        node.check_bounds(target+quat)
        node.guard_head(target+quat)
        self.start = (True, xyz, quat)
        self.end = (True, target, quat)
        self.duration = max(.5, 1.5*math.dist(xyz, target)/self.linear)+.1
        node.get_logger().info(f'CarryLift {self.track.object_id} target={target} retract_m={retract:.3f}')


class MobileReach(py_trees.behaviour.Behaviour):
    """One forward stroke, driven by measured range to the locked visual grasp."""
    def __init__(self, track, grasp):
        super().__init__('walk_and_reach')
        self.track = track
        self.grasp = grasp
        self.cfg = track.node.skills_cfg['mobile_grasp']
        override = self.cfg.get('overrides', {}).get(track.object_id, {})
        self.stop_distance = override.get('stop_distance', self.cfg['stop_distance'])
        self.approach_speed = override.get('approach_speed', .21)
        if not .15 <= self.approach_speed <= self.cfg['forward_speed']:
            raise ValueError('invalid mobile approach speed')
        if not .48 <= self.stop_distance <= .60:
            raise ValueError('invalid mobile stop distance')

    def relative(self):
        node = self.track.node
        frame = node.vision.frame(self.grasp.center)  # checks base timestamp
        p = node.base_pose.pose.position
        dx, dy = self.grasp.center[0]-p.x, self.grasp.center[1]-p.y
        c, s = math.cos(frame.yaw), math.sin(frame.yaw)
        return float(dx*c+dy*s), float(dy*c-dx*s), frame

    def initialise(self):
        self.started = self.progress_at = time.monotonic()
        self.stopped = None
        self.next_log = 0.
        self.start_pose = self.track.pose[:]
        self.initial, _, _ = self.relative()
        self.best = self.initial
        self.progress = 0.
        if not .47 <= self.initial <= .90:
            raise ValueError(f'visual grasp outside mobile range: {self.initial:.3f} m')

    def update(self):
        node = self.track.node
        now = time.monotonic()
        x, y, frame = self.relative()
        stop = self.stop_distance
        if (not math.isfinite(x+y) or abs(y) > .135 or x < .425 or x > self.initial+.06
                or now-self.started > 15.):
            raise ValueError(f'mobile grasp outside limits: x={x:.3f} y={y:.3f}')
        if self.stopped is None and x <= stop:
            self.stopped = now
        if self.stopped is None:
            if self.best-x > .018:
                self.progress_at, self.best = now, x
            if now-self.progress_at > 4.:
                raise ValueError(f'mobile grasp stalled at {x:.3f} m')
        # Never reverse the arm on a gait oscillation. Extend before lowering.
        self.progress = 1. if self.stopped is not None else max(
            self.progress, min(1., (self.initial-x)/max(.01, self.initial-stop)))
        u = self.progress
        blend = u*u*(3.-2.*u)
        extend = min(1., u/.45)
        extend = extend*extend*(3.-2.*extend)
        lower = max(0., (u-.20)/.80)
        lower = lower*lower*(3.-2.*lower)
        a = self.start_pose
        projected = frame((False, [0.,0.,0.], self.grasp.orientation))
        desired = [a[0]+extend*(.53-a[0]), a[1]+blend*(projected[1]-a[1]),
                   a[2]+lower*(node.ground+.19-a[2])] + slerp(a[3:],self.grasp.orientation,blend)
        node.check_bounds(desired)
        dt = max(0., min(.03, now-self.track.stamp))
        before = self.track.pose
        delta = math.dist(before[:3], desired[:3])
        angle = 2*math.acos(min(1.,abs(sum(v*w for v,w in zip(before[3:],desired[3:])))))
        step = min(1., dt*self.cfg['arm_speed']/max(delta,1e-9))
        turn = min(1., dt*self.cfg['angular_speed']/max(angle,1e-9))
        pose = [v+step*(w-v) for v,w in zip(before[:3],desired[:3])] + slerp(before[3:],desired[3:],turn)
        node.guard_head(pose)
        self.track.pose, self.track.stamp = pose, now
        vx = 0.
        if self.stopped is None:
            vx = min(self.cfg['forward_speed'], self.approach_speed+.65*(x-stop))
        cmd = SkillTarget(session_id=self.track.session)
        cmd.target.header.stamp = node.get_clock().now().to_msg()
        cmd.target.ee_pose = pose
        cmd.target.base_velocity = [vx, 0., 0.]
        node.target_pub.publish(cmd)
        if now >= self.next_log:
            node.get_logger().info(f'mobile grasp x={x:.3f} y={y:.3f} progress={u:.2f} vx={vx:.2f} ee_z={pose[2]:.3f}')
            self.next_log = now+.5
        if (self.stopped is not None and now-self.stopped >= .5 and delta < .004 and angle < .02):
            if x > stop+.04:
                raise ValueError('base drifted outside grasp range')
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class GuidedDescent(MapSegment):
    """Track an uncorrected world reference. Only the command gets the bias."""
    def __init__(self, track, waypoint, center, approach):
        super().__init__(track, waypoint, waypoint, .1)
        self.center = center
        self.approach = approach[:]
        self.high = approach[:]
        self.high[2] += .050
        self.bias = [0.] * 3
        overrides = track.node.skills_cfg['mobile_grasp'].get('overrides', {})
        self.down_limit = float(overrides.get(track.object_id, {}).get('max_down_bias_m', .080))
        if not .080 <= self.down_limit <= .095:
            raise ValueError('invalid downward TCP compensation limit')
        # Ramp vertically to the approach line, then follow the tool axis.
        self.seconds = 1.5 * max(.050, math.hypot(*approach)) / min(.045, track.node.max_linear)

    def initialise(self):
        super().initialise()
        self.phase = 'align'
        self.near_bias = None
        self.hold_z = False
        self.pause_total = 0.
        self.aligned_since = None
        self.last_sample = self.started
        self.stable = None

    def update(self):
        node = self.track.node
        now = time.monotonic()
        interval = now-self.last_sample
        dt = min(.04, interval)
        if self.hold_z:
            # Freeze the reference clock without skipping ahead on resume.
            self.started += interval
            self.pause_total += interval
        self.last_sample = now
        elapsed = now-self.started
        ref = self.high
        if self.phase == 'descend':
            t = min(2., elapsed/self.seconds)
            start, end = (self.high, self.approach) if t < 1 else (self.approach, [0.]*3)
            u = t if t < 1 else t-1
            ref = [a+(b-a)*u*u*(3-2*u) for a,b in zip(start,end)]
        elif self.phase == 'close':
            ref = [0.]*3

        error = node.vision.tcp_error(self.center + ref)
        xy = math.hypot(*error[:2])
        if self.phase == 'descend':
            if not self.hold_z and xy > .015:
                self.hold_z = True
                self.aligned_since = None
                node.get_logger().info(f'Descent paused: xy_mm={xy*1000:.1f} height_mm={ref[2]*1000:.1f}')
            if self.hold_z:
                if self.pause_total >= 4.2:
                    raise ValueError(f'descent realignment timeout: xy_mm={xy*1000:.1f} '
                                     f'height_mm={ref[2]*1000:.1f} bias_mm={[round(v*1000,1) for v in self.bias]}')
                if xy > .010:
                    self.aligned_since = None
                elif self.aligned_since is None:
                    self.aligned_since = now
                elif now-self.aligned_since >= .18:
                    self.hold_z = False
                    node.get_logger().info(f'Descent resumed: xy_mm={xy*1000:.1f} paused_sec={self.pause_total:.2f}')
        # Latch at the first low measured or planned TCP height, even if it rebounds.
        if self.near_bias is None and min(ref[2], ref[2]-error[2]) <= .020:
            self.near_bias = self.bias[:2]
        for i, limit in enumerate((.055, .055, .080)):
            if abs(error[i]) <= (.006 if i < 2 else .010):
                continue
            if self.hold_z and i == 2:
                continue
            speed = .025
            step = max(-speed, min(speed, 1.2*error[i]))*dt
            lower = -self.down_limit if i == 2 else -limit
            self.bias[i] = max(lower, min(limit, self.bias[i]+step))
        if self.near_bias is not None:
            radius = math.dist(self.near_bias, self.bias[:2])
            if radius > .010:
                self.bias[:2] = [a+(b-a)*.010/radius for a,b in zip(self.near_bias,self.bias)]
        # Shared with grip and lift so neither resets the compensation.
        self.end[1][:] = [a+b for a,b in zip(ref,self.bias)]
        status = super().update()
        if self.phase == 'close':
            # Do not close early while the extra downward correction is still ramping.
            correcting_high = (self.down_limit > .080 and error[2] < -.020
                               and self.bias[2] > -self.down_limit + 1e-6)
            ready = xy <= .012 and abs(error[2]) <= .035 and not correcting_high
            dwell = .15
        else:
            ready = xy <= .010 and abs(error[2]) <= .020
            dwell = .18
        if not ready:
            self.stable = None
        elif self.stable is None:
            self.stable = now
        settled = (self.stable is not None and now-self.stable >= dwell
                   and status == py_trees.common.Status.SUCCESS)
        detail = (f'{self.phase} error_mm={[round(e*1000,1) for e in error]} '
                  f'bias_mm={[round(v*1000,1) for v in self.bias]}')
        previous_phase = self.phase
        if self.phase == 'align':
            if settled:
                self.phase = 'descend'
            elif elapsed >= 4.2:
                raise ValueError('pre-grasp alignment failed: '+detail)
        elif self.phase == 'descend':
            if not self.hold_z and elapsed >= 2*self.seconds:
                self.phase = 'close'
        elif settled or elapsed >= 4.18:
            node.log_body_pitch('pre-close')
            if not settled:
                raise ValueError('pre-close TCP failed to settle: '+detail)
            node.get_logger().info('Closing gripper: '+detail)
            return py_trees.common.Status.SUCCESS
        if self.phase != previous_phase:
            node.get_logger().info('TCP transition: '+detail)
            self.started = now
            self.duration = 2*self.seconds if self.phase == 'descend' else .1
            self.stable = None
        return py_trees.common.Status.RUNNING


class AcquireObservation(MapSegment):
    def __init__(self, track, target):
        super().__init__(track, target, target, .1)

    def initialise(self):
        super().initialise()
        self.since = self.track.node.get_clock().now().nanoseconds
        self.track.node.log_body_pitch(self.track.mode)
        self.track.node.vision.select(self.track.object_id, self.track.mode)

    def update(self):
        status = super().update()
        node = self.track.node
        if time.monotonic()-self.started > node.skills_cfg['ggcnn']['timeout_sec']:
            raise ValueError('grasp observation timeout: '+node.vision.reason)
        self.track.estimate = node.vision.estimate(self.since)
        return status if self.track.estimate is not None else py_trees.common.Status.RUNNING


class SkillManager(Node):
    def __init__(self):
        super().__init__('skill_manager')
        self.group = ReentrantCallbackGroup()
        self.ground = float(self.declare_parameter('ground_height', 0.0).value)
        config_path = self.declare_parameter('config', '').value
        if not config_path:
            raise ValueError('skill manager requires teleoperation bounds configuration')
        with open(config_path, encoding='utf-8') as source:
            simulation = yaml.safe_load(source)['simulation']
        skills_path = self.declare_parameter('skills_config', '').value
        if not skills_path:
            raise ValueError('skill manager requires skills_config')
        with open(skills_path, encoding='utf-8') as source:
            self.skills_cfg = yaml.safe_load(source)
        cfg = self.skills_cfg
        validate(cfg['approach'])
        mobile = cfg['mobile_grasp']
        if not (.48 <= mobile['stop_distance'] <= .56 and .21 <= mobile['forward_speed'] <= .30
                and 0 < mobile['arm_speed'] <= .18 and 0 < mobile['angular_speed'] <= 1.):
            raise ValueError('invalid mobile grasp limits')
        grasp, place, loc = cfg['grasp'], cfg['place'], cfg['localization']
        for vector, size in ((loc['link0_in_base'], 3),
                             (place['bin_position'], 3),
                             (place['home_position'], 3)):
            if len(vector) != size or not all(math.isfinite(x) for x in vector):
                raise ValueError('invalid manipulation vector')
        if not (place['bin_id'].strip() and .10 <= place['release_clearance'] <= .30
                and 0 < place['bin_min_range'] <= place['bin_distance'] <= place['bin_max_range'] < 1.5
                and place['bin_position'][2]+.08 < grasp['carry_height'] <= .85):
            raise ValueError('invalid bin placement configuration')
        if not (0 < loc['max_age_sec'] <= 2 and 0 <= cfg['settle_sec'] <= 5
                and .2 <= cfg['gripper_command_sec'] <= 10
                and 0 < grasp['approach_distance'] <= .25
                and 0 < grasp['lift_height'] <= grasp['intermediate_lift'] < grasp['carry_height']
                and 0 <= grasp['carry_retract_x'] <= .1
                and abs(grasp.get('forward_offset', 0.)) <= .05
                and abs(grasp.get('lateral_offset', 0.)) <= .05
                and math.isfinite(grasp.get('height_above_center', 0.))
                and math.isfinite(grasp['pitch_rad'])):
            raise ValueError('invalid manipulation parameters')
        self.target_source = self.declare_parameter('target_source', grasp.get('target_source', 'map')).value
        if self.target_source not in ('map', 'ggcnn'):
            raise ValueError('grasp.target_source must be map or ggcnn')
        self.get_logger().info(f'GraspObject target_source={self.target_source}')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.base_topic = self.declare_parameter('base_pose_topic', '/mujoco/sim/base_pose').value
        self.base_pose = None
        if self.target_source == 'ggcnn':
            from vision_grasp import WristTracker
            self.vision = WristTracker(self)
            cfg['approach'].update({k: mobile[k] for k in ('distance','min_range','max_range')})
            validate(cfg['approach'])
        self.last_grasp = None
        self.create_subscription(PoseStamped, self.base_topic, self.on_base_pose, 1)
        self.arm_min = [float(x) for x in simulation['arm_min']]
        self.arm_max = [float(x) for x in simulation['arm_max']]
        if len(self.arm_min) != 3 or len(self.arm_max) != 3 or any(not math.isfinite(a) or not math.isfinite(b) or a >= b for a, b in zip(self.arm_min, self.arm_max)):
            raise ValueError('invalid skill workspace bounds')
        self.max_linear = float(self.declare_parameter('max_linear_speed', .05).value)
        self.max_angular = float(self.declare_parameter('max_angular_speed', .30).value)
        if not all(math.isfinite(x) for x in (self.ground, self.max_linear, self.max_angular)) or self.max_linear <= 0 or self.max_angular <= 0:
            raise ValueError('invalid skill limits')
        self.lock = threading.Lock()
        self.busy = False
        self.status = None
        self.status_at = 0.0
        self.interruptions = {}
        self.target_pub = self.create_publisher(SkillTarget, 'wbc/input/skill', 1)
        self.grip_pub = self.create_publisher(SkillGripper, 'wbc/input/skill_gripper', 1)
        self.client = self.create_client(SkillSession, 'wbc/skill_session', callback_group=self.group)
        self.create_subscription(WbcStatus, 'wbc/status', self.on_status, 1, callback_group=self.group)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(SkillInterruption, 'wbc/skill_interruption', self.on_interruption, qos, callback_group=self.group)
        self.server = ActionServer(self, MoveEndEffector, 'skills/move_end_effector', self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=self.group)
        self.approach_server = ActionServer(
            self, ApproachObject, 'skills/approach_object', lambda goal: self.execute_manip(goal, 'approach'),
            goal_callback=self.on_manip_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.grasp_server = ActionServer(self, GraspObject, 'skills/grasp_object', lambda goal: self.execute_manip(goal, 'grasp'),
                                         goal_callback=self.on_manip_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.place_server = ActionServer(self, PlaceObject, 'skills/place_object', lambda goal: self.execute_manip(goal, 'place'),
                                         goal_callback=self.on_manip_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
    def on_base_pose(self, msg):
        if msg.header.frame_id == 'world':
            self.base_pose = msg

    def on_status(self, msg):
        with self.lock:
            self.status, self.status_at = msg, time.monotonic()
    def on_interruption(self, msg):
        with self.lock:
            self.interruptions[msg.session_id] = msg.reason
            if len(self.interruptions) > 50:
                self.interruptions.pop(next(iter(self.interruptions)))
    def snapshot(self):
        with self.lock:
            if not self.status or time.monotonic()-self.status_at > .2:
                return None
            s = self.status
            if s.mode != WbcStatus.WBC or not s.feedback_fresh or not s.command_valid:
                return None
            return [float(x) for x in s.applied_ee_pose]
    def on_goal(self, request):
        p = request.target_pose
        norm = sum(x*x for x in p[3:])
        valid = (all(math.isfinite(x) for x in p) and math.isfinite(request.duration_sec)
                 and .2 <= request.duration_sec <= 30 and .98 <= norm <= 1.02
                 and all(self.arm_min[i] + (self.ground if i == 2 else 0) - 1e-6 <= p[i] <= self.arm_max[i] + (self.ground if i == 2 else 0) + 1e-6 for i in range(3)))
        if not valid or self.snapshot() is None:
            return GoalResponse.REJECT
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT
    def on_manip_goal(self, request):
        if not math.isfinite(getattr(request, 'target_yaw', 0.)):
            return GoalResponse.REJECT
        position = getattr(request, 'object_position', ())
        if not request.object_id.strip() or not all(math.isfinite(x) for x in position) or self.snapshot() is None:
            return GoalResponse.REJECT
        with self.lock:
            if self.busy: return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT
    def tracking_frame(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException as exc:
            raise ValueError(f'map -> base_link unavailable: {exc}') from exc
        pose = self.base_pose
        if pose is None:
            raise ValueError(f'missing {self.base_topic}')
        now = self.get_clock().now()
        cfg = self.skills_cfg['localization']
        for msg, name in ((tf, 'map -> base_link'), (pose, self.base_topic)):
            age = (now - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            if not -.05 <= age <= cfg['max_age_sec']:
                raise ValueError(f'{name} timestamp invalid (age {age:.3f}s)')

        # Navigation provides horizontal localization. The simulator supplies
        # tilt and absolute height only. Apply inverse yaw, pitch, roll in order.
        q = tf.transform.rotation
        b = pose.pose.orientation
        for rot in (q, b):
            if not .99 <= sum(v*v for v in (rot.x, rot.y, rot.z, rot.w)) <= 1.01:
                raise ValueError('invalid localization quaternion')
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pitch = math.asin(max(-1., min(1., 2*(b.w*b.y-b.z*b.x))))
        roll = math.atan2(2*(b.w*b.x+b.y*b.z), 1-2*(b.x*b.x+b.y*b.y))
        t = tf.transform.translation
        lx, ly, _ = cfg['link0_in_base']
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)

        def project(waypoint):
            local, xyz, quat = waypoint
            if local:
                return xyz + quat
            dx, dy = xyz[0]-t.x, xyz[1]-t.y
            world_z = self.ground + xyz[2]
            dz = world_z - pose.pose.position.z
            forward, lateral = cy*dx + sy*dy, -sy*dx + cy*dy
            x = cp*forward - sp*dz
            y = cr*lateral + sr*(sp*forward + cp*dz)
            return [x-lx, y-ly, world_z] + quat
        project.planar_pose = (t.x, t.y, yaw)
        project.yaw = yaw
        return project

    def check_bounds(self, pose):
        for i, value in enumerate(pose[:3]):
            relative = value - (self.ground if i == 2 else 0.)
            if not self.arm_min[i]-1e-6 <= relative <= self.arm_max[i]+1e-6:
                raise ValueError(f'map trajectory outside WBC bounds: {pose[:3]}')

    def log_body_pitch(self, stage):
        msg = self.base_pose
        if msg is None:
            return
        q = msg.pose.orientation
        pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
        self.get_logger().info(f'{stage} body_pitch_deg={math.degrees(pitch):+.2f} '
                               f'base_height_m={msg.pose.position.z:.3f}')

    def observe(self, request, start, session):
        cfg = self.skills_cfg['ggcnn']
        x, y, h = cfg['observation']
        pitch = cfg['observation_pitch_rad']
        if not 0 <= pitch <= math.pi/2:
            raise ValueError('invalid wrist observation pitch')
        target = (True, [x,y,self.ground+h], [math.cos(pitch/2),0.,math.sin(pitch/2),0.])
        self.check_bounds(target[1]+target[2])
        track = SimpleNamespace(node=self, session=session, pose=start, stamp=time.monotonic(),
                                frame=lambda closing: lambda wp: wp[1]+wp[2])
        dot = min(1., abs(sum(a*b for a,b in zip(start[3:],target[2]))))
        linear = cfg.get('observation_linear_speed', .12)
        angular = cfg.get('observation_angular_speed', .60)
        settle = cfg.get('observation_settle_sec', .30)
        if not (0 < linear <= .18 and 0 < angular <= 1. and 0 <= settle <= 5.):
            raise ValueError('invalid observation speed or settle time')
        # The same segment issues both commands. Allow a full opening even for a short move.
        duration = max(1., self.skills_cfg['gripper_command_sec'],
                       1.5*math.dist(start[:3],target[1])/linear, 3*math.acos(dot)/angular)
        track.object_id = request.object_id
        track.mode = 'grasp'
        self.get_logger().info(f'Observe {request.object_id} move_and_open_s={duration:.2f} settle_s={settle:.2f}')
        steps = [MapSegment(track, (True, start[:3], start[3:]), target, duration,
                            grip=1, limits=(linear, angular))]
        if settle:
            steps.append(MapSegment(track, target, target, settle))
        steps.append(AcquireObservation(track, target))
        return py_trees.composites.Sequence(name='observe', memory=True, children=steps), track

    def guard_head(self, pose):
        # Conservative waypoint guard for the Go2 head, not a full-link collision check.
        if self.target_source != 'ggcnn':
            return
        x, y, height = pose[:3]
        z = height-self.ground
        if abs(y) < .15 and .105 <= z <= .415 and x < .44:
            raise ValueError(f'head clearance: rejected low command x={x:.3f} z={z:.3f}')

    def lock_grasp(self, estimate):
        surface, roll = estimate
        pitch = self.skills_cfg['ggcnn']['pitch_rad']
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        orientation = [cp*cr, cp*sr, sp*cr, -sp*sr]
        yaw = self.vision.frame(surface).yaw
        depth = self.vision.insertion
        if math.sin(pitch) > 1e-6:
            depth = min(depth, max(0., surface[2]-self.ground-self.vision.min_tcp_clearance)/math.sin(pitch))
        reach = depth*math.cos(pitch)
        center = surface + [reach*math.cos(yaw), reach*math.sin(yaw), -depth*math.sin(pitch)]
        self.get_logger().info(f'GG-CNN world={center.tolist()} roll_deg={math.degrees(roll):.2f} '
                               f'surface={surface.tolist()} insertion_mm={depth*1000:.1f}')
        return SimpleNamespace(center=center, orientation=orientation, yaw=yaw)

    def plan_manip(self, request, kind, start, session, goal, estimate=None):
        cfg = self.skills_cfg['grasp']
        pitch = cfg['pitch_rad']
        orientation = [math.cos(pitch/2), 0., math.sin(pitch/2), 0.]
        place = self.skills_cfg['place']
        at_bin = False
        if kind == 'place':
            if not self.last_grasp or self.last_grasp.object_id != request.object_id:
                raise ValueError('no completed grasp for this object')
            if self.last_grasp.destination == 'pending':
                raise ValueError('bin alignment must succeed before placement')
            at_bin = self.last_grasp.destination == 'bin'
            estimate = None if at_bin else self.last_grasp.estimate
            if at_bin:
                orientation = start[3:]
        if estimate is not None:
            center, orientation = estimate.center, estimate.orientation
            cfg = dict(cfg, forward_offset=0., lateral_offset=0., height_above_center=0.)
            pitch = self.skills_cfg['ggcnn']['pitch_rad']
        track = SimpleNamespace(node=self, session=session, pose=start, stamp=time.monotonic(),
                                mobile=estimate is not None)
        def get_frame(closing=False):
            if estimate is not None:
                return self.vision.frame(center)
            return self.tracking_frame()
        track.frame = get_frame
        frame = get_frame()
        current = (True, start[:3], start[3:])
        steps = []

        track.object_id = request.object_id

        def move(pos, local=False, stage=None):
            nonlocal current
            target = (local, pos, [1.,0.,0.,0.] if local else orientation)
            a, b = frame(current), frame(target)
            self.check_bounds(b)
            distance = math.dist(a[:3], b[:3])
            dot = min(1., abs(sum(x*y for x,y in zip(a[3:],b[3:]))))
            duration = max(.5, 1.5*distance/self.max_linear, 3*math.acos(dot)/self.max_angular) + .1
            steps.append(MapSegment(track, current, target, duration))
            steps[-1].stage = stage
            current = target
            if self.skills_cfg['settle_sec']:
                steps.append(MapSegment(track, target, target, self.skills_cfg['settle_sec']))

                if stage:
                    steps[-1].stage = stage+'_settle'

        def grip(command):
            steps.append(MapSegment(track, current, current, self.skills_cfg['gripper_command_sec'], command))
            if kind == 'place':
                steps[-1].stage = 'open_gripper'

        if at_bin:
            bx, by, rim = place['bin_position']
            px, py, yaw = frame.planar_pose
            distance = math.hypot(bx-px, by-py)
            bearing = math.remainder(math.atan2(by-py, bx-px)-yaw, 2*math.pi)
            if not place['bin_min_range'] <= distance <= place['bin_max_range'] or abs(bearing) > math.radians(12):
                raise ValueError(f'bin not aligned: distance={distance:.3f} bearing={math.degrees(bearing):.1f} deg')
            release = rim + place['release_clearance']
            self.get_logger().info(f'PlaceObject {request.object_id} -> {place["bin_id"]} map={[bx,by,release]}')
            move([bx, by, release], stage='over_bin')
            grip(1)
            move([bx, by, release+.05], stage='lift')
            hx, hy, height = place['home_position']
            move([hx, hy, self.ground+height], local=True, stage='home')
            return py_trees.composites.Sequence(name='place_object', memory=True, children=steps), track

        point = (0., 0., 0.) if estimate is not None else (
            self.last_grasp.position if kind == 'place' else tuple(request.object_position))
        x, y, z = point
        forward = cfg.get('forward_offset', 0.)
        lateral = cfg.get('lateral_offset', 0.)
        heading = estimate.yaw if estimate is not None else frame.yaw
        c, s = math.cos(heading), math.sin(heading)
        x += forward*c - lateral*s
        y += forward*s + lateral*c
        z += cfg.get('height_above_center', 0.)
        d = cfg['approach_distance']
        horizontal = d*math.cos(pitch)
        pre = [x-horizontal*c, y-horizontal*s, z+d*math.sin(pitch)]
        low = [x, y, z+cfg['lift_height']]
        high = [x, y, z+cfg['intermediate_lift']]
        if kind == 'place':
            self.get_logger().info(f'PlaceObject {request.object_id} -> original grasp point')
            move(high, stage='return_high')
            move(low, stage='return_low')
            move([x, y, z], stage='release_pose')
            grip(1)
            move(pre, stage='lift')
            if track.mobile:
                move([.53, 0., self.ground+.23], local=True, stage='retract')
            hx, hy, height = place['home_position']
            move([hx, hy, self.ground+height], local=True, stage='home')
            return py_trees.composites.Sequence(name='return_object', memory=True, children=steps), track
        if not track.mobile:
            grip(1)
        if estimate is None:
            move(pre)
            move([x, y, z])
        else:
            current_goal = (False, [x, y, z], orientation)
            self.check_bounds(frame(current_goal))
            guided = GuidedDescent(track, current_goal, center, pre)
            move(guided.high)
            steps.append(guided)
            current = current_goal
        grip(-1)
        move(low)
        move(high)
        steps.append(CarryLift(track))
        tree = py_trees.composites.Sequence(name=kind+'_object', memory=True, children=steps)
        return tree, track

    def execute_manip(self, goal, kind):
        action = {'grasp': 'GraspObject', 'place': 'PlaceObject', 'approach': 'ApproachObject'}[kind]
        tag = f'{action} object={goal.request.object_id} goal={bytes(goal.goal_id.uuid).hex()}'
        started = time.monotonic()
        self.get_logger().info(f'{tag} event=start')
        result = self._execute_manip(goal, kind, tag)
        message = (f'{tag} event=result elapsed_s={time.monotonic()-started:.2f} '
                   f'result_code={result.result_code} message={result.message}')
        if result.result_code == result.SUCCESS:
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message)
        return result

    def _execute_manip(self, goal, kind, tag):
        def release_control(cleanup=False):
            prefix = f'{tag} session={session} event=release_control cleanup={cleanup}'
            self.get_logger().info(prefix+' requested')
            response = self.call_session(SkillSession.Request.END, session)
            if response and response.accepted:
                self.get_logger().info(prefix+' accepted')
            else:
                reason = response.reason if response else 'no response'
                self.get_logger().warning(f'{prefix} failed reason={reason}')
            return response

        result_type = {'approach': ApproachObject, 'grasp': GraspObject, 'place': PlaceObject}[kind].Result
        result, session, tree = result_type(), '', None
        try:
            if goal.is_cancel_requested:
                goal.canceled(); result.result_code = result.CANCELED; result.message = 'canceled'; return result
            response = self.call_session(SkillSession.Request.START)
            if not response or not response.accepted:
                goal.abort(); result.result_code = result.SESSION_FAILED; result.message = response.reason if response else 'coordinator unavailable'; return result
            session = response.session_id
            self.get_logger().info(f'{tag} session={session} event=control_acquired')
            start = self.snapshot()
            if start is None:
                goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC state unavailable'; return result
            if kind == 'grasp':
                self.last_grasp = None
            try:
                locked_grasp = None
                walking = False
                observing = kind == 'grasp' and self.target_source == 'ggcnn'
                if observing:
                    tree, track = self.observe(goal.request, start, session)
                elif kind == 'approach':
                    if goal.request.object_id == self.skills_cfg['place']['bin_id'] and self.last_grasp:
                        self.last_grasp.destination = 'pending'
                    tree = track = ApproachObjectTree(self, goal.request, session, start)
                else:
                    tree, track = self.plan_manip(goal.request, kind, start, session, goal)
            except ValueError as exc:
                self.get_logger().warning(f'{kind} {goal.request.object_id}: {exc}')
                goal.abort(); result.result_code = result.INVALID_GOAL; result.message = str(exc); return result
            # A started placement consumes its target even if interrupted.
            if kind == 'place' or (kind == 'approach' and goal.request.object_id != self.skills_cfg['place']['bin_id']):
                self.last_grasp = None
            completed_at = None
            while rclpy.ok():
                with self.lock: reason = self.interruptions.get(session)
                if reason is not None:
                    tree.stop(py_trees.common.Status.INVALID); goal.abort()
                    result.result_code = result.MANUAL_TAKEOVER if reason == SkillInterruption.MANUAL_TAKEOVER else result.WBC_UNAVAILABLE
                    result.message = 'manual takeover interrupted skill' if reason == SkillInterruption.MANUAL_TAKEOVER else 'WBC unavailable'; return result
                if goal.is_cancel_requested:
                    tree.stop(py_trees.common.Status.INVALID); goal.canceled(); result.result_code = result.CANCELED; result.message = 'canceled'; return result
                if self.snapshot() is None:
                    tree.stop(py_trees.common.Status.INVALID); goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC state lost'; return result
                if completed_at is None:
                    try:
                        tree.tick_once()
                        if observing and tree.status == py_trees.common.Status.SUCCESS:
                            if abs(track.estimate[1]) > self.vision.roll_limit:
                                raise ValueError('final grasp Roll exceeds execution limit')
                            grasp = self.lock_grasp(track.estimate)
                            self.vision.select()
                            observing = False
                            locked_grasp = grasp
                            walking = True
                            tree = MobileReach(track, grasp)
                            continue
                        if walking and tree.status == py_trees.common.Status.SUCCESS:
                            walking = False
                            tree, track = self.plan_manip(goal.request, kind, track.pose, session, goal, locked_grasp)
                            continue
                    except ValueError as exc:
                        tree.stop(py_trees.common.Status.INVALID)
                        self.get_logger().warning(f'{kind} {goal.request.object_id}: {exc}')
                        goal.abort()
                        result.result_code = result.ALIGNMENT_FAILED if isinstance(exc, AlignmentError) else result.INVALID_GOAL
                        result.message = str(exc)
                        return result
                    if tree.status == py_trees.common.Status.SUCCESS:
                        final_pose = track.pose
                        completed_at = time.monotonic()
                        self.get_logger().info(f'{tag} event=wbc_wait target={list(final_pose)}')
                if completed_at is not None:
                    target = SkillTarget(); target.session_id = session; target.target.ee_pose = final_pose
                    target.target.base_velocity = [0., 0., 0.]; target.target.header.stamp = self.get_clock().now().to_msg()
                    self.target_pub.publish(target)
                    applied = self.snapshot()
                    if applied is None:
                        goal.abort(); result.result_code = result.WBC_UNAVAILABLE
                        result.message = 'WBC state lost during final target confirmation'
                        return result
                    delta = max(abs(applied[i]-final_pose[i]) for i in range(3))
                    dot = abs(sum(applied[i]*final_pose[i] for i in range(3, 7)))
                    if delta > 1e-3 or dot < .999:
                        if time.monotonic()-completed_at > 3.0:
                            self.get_logger().warning(f'{tag} event=wbc_timeout applied={applied} '
                                                      f'max_axis_mm={delta*1000:.2f} quat_dot={dot:.6f}')
                            goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC did not apply final target'; return result
                        time.sleep(.02); continue
                    self.get_logger().info(f'{tag} event=wbc_confirmed max_axis_mm={delta*1000:.2f} '
                                           f'quat_dot={dot:.6f} wait_s={time.monotonic()-completed_at:.3f}')
                    end = release_control()
                    if not end or not end.accepted:
                        with self.lock: reason = self.interruptions.get(session)
                        goal.abort(); result.result_code = result.MANUAL_TAKEOVER if reason == SkillInterruption.MANUAL_TAKEOVER else result.SESSION_FAILED
                        result.message = 'session interrupted or could not close'; return result
                    if kind == 'grasp':
                        self.last_grasp = SimpleNamespace(object_id=goal.request.object_id,
                            position=tuple(goal.request.object_position), estimate=locked_grasp,
                            destination='original')
                    elif kind == 'approach' and track.bin and self.last_grasp:
                        self.last_grasp.destination = 'bin'
                    session = ''; goal.succeed(); result.result_code = result.SUCCESS
                    if kind == 'approach':
                        result.message = 'aligned: '+track.summary
                        return result
                    result.message = 'motion and gripper commands issued; WBC applied final target; physical arrival and object state not checked'; return result
                time.sleep(.02)
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = 'ROS shutdown'; return result
        except Exception as exc:
            self.get_logger().error(f'{kind} execution failed: {exc}')
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = str(exc); return result
        finally:
            if kind in ('grasp', 'approach') and self.target_source == 'ggcnn' and self.vision.request_id and rclpy.ok():
                self.vision.select()
            if session and kind in ('approach', 'grasp') and tree is not None:
                stop = SkillTarget(session_id=session)
                stop.target.header.stamp = self.get_clock().now().to_msg()
                stop.target.ee_pose = track.pose
                stop.target.base_velocity = [0., 0., 0.]
                self.target_pub.publish(stop)
            if session:
                try: release_control(cleanup=True)
                except Exception as exc: self.get_logger().error(f'failed to release session: {exc}')
                with self.lock: self.interruptions.pop(session, None)
            with self.lock: self.busy = False
    def call_session(self, operation, session='', timeout=2):
        if not self.client.wait_for_service(timeout_sec=timeout):
            return None
        request = SkillSession.Request(); request.operation = operation; request.session_id = session
        future = self.client.call_async(request)
        done = threading.Event(); abandoned = threading.Event()
        def complete(f):
            if abandoned.is_set() and operation == SkillSession.Request.START:
                try:
                    result = f.result()
                    if result and result.accepted:
                        end = SkillSession.Request(); end.operation = SkillSession.Request.END; end.session_id = result.session_id
                        self.client.call_async(end)
                except Exception as exc:
                    self.get_logger().error(f'late skill session cleanup failed: {exc}')
            done.set()
        future.add_done_callback(complete)
        if not done.wait(timeout):
            abandoned.set()
            # Completion may race with setting abandoned; clean up if already completed.
            if future.done() and operation == SkillSession.Request.START:
                try:
                    result = future.result()
                    if result and result.accepted:
                        end = SkillSession.Request(); end.operation = SkillSession.Request.END; end.session_id = result.session_id
                        self.client.call_async(end)
                except Exception as exc:
                    self.get_logger().error(f'skill session cleanup failed: {exc}')
            return None
        return future.result()
    def execute(self, goal):
        result = MoveEndEffector.Result(); session = ''
        try:
            if goal.is_cancel_requested:
                goal.canceled(); result.result_code = result.CANCELED; result.message = 'canceled'; return result
            response = self.call_session(SkillSession.Request.START)
            if not response or not response.accepted:
                goal.abort(); result.result_code = result.SESSION_FAILED; result.message = response.reason if response else 'coordinator unavailable'; return result
            session = response.session_id
            start = self.snapshot()
            if start is None:
                goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC state unavailable'; return result
            target = [float(x) for x in goal.request.target_pose]
            distance = math.sqrt(sum((target[i]-start[i])**2 for i in range(3)))
            dot = min(1., abs(sum(start[i]*target[i] for i in range(3,7))))
            angle = 2*math.acos(dot)
            # Smoothstep reaches 1.5 times average speed.
            if 1.5*distance/goal.request.duration_sec > self.max_linear or 1.5*angle/goal.request.duration_sec > self.max_angular:
                goal.abort(); result.result_code = result.INVALID_GOAL; result.message = 'duration exceeds trajectory speed limits'; return result
            tree = py_trees.composites.Sequence(name='move_end_effector', memory=True, children=[MoveTarget(self, start, target, goal.request.duration_sec, session, goal)])
            completed_at = None
            while rclpy.ok():
                with self.lock:
                    reason = self.interruptions.get(session)
                if reason is not None:
                    tree.stop(py_trees.common.Status.INVALID)
                    goal.abort(); result.result_code = result.MANUAL_TAKEOVER if reason == SkillInterruption.MANUAL_TAKEOVER else result.WBC_UNAVAILABLE
                    result.message = 'manual takeover interrupted skill' if reason == SkillInterruption.MANUAL_TAKEOVER else 'WBC unavailable'; return result
                if goal.is_cancel_requested:
                    tree.stop(py_trees.common.Status.INVALID); goal.canceled(); result.result_code = result.CANCELED; result.message = 'canceled'; return result
                if self.snapshot() is None:
                    tree.stop(py_trees.common.Status.INVALID); goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC state lost'; return result
                if completed_at is None:
                    tree.tick_once()
                    if tree.status == py_trees.common.Status.SUCCESS:
                        completed_at = time.monotonic()
                if completed_at is not None:
                    # Keep the final target alive until WBC reports applying it.
                    command = SkillTarget(); command.session_id = session
                    command.target.ee_pose = target; command.target.base_velocity = [0., 0., 0.]
                    command.target.header.stamp = self.get_clock().now().to_msg()
                    self.target_pub.publish(command)
                    applied = self.snapshot()
                    position_error = max(abs(applied[i]-target[i]) for i in range(3))
                    rotation_dot = abs(sum(applied[i]*target[i] for i in range(3, 7)))
                    if position_error > 1e-3 or rotation_dot < .999:
                        if time.monotonic()-completed_at > 3.0:
                            goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC did not apply final target'; return result
                        time.sleep(.02)
                        continue
                    # END is the atomic confirmation the session was not revoked mid-tick.
                    end = self.call_session(SkillSession.Request.END, session)
                    if not end or not end.accepted:
                        with self.lock: reason = self.interruptions.get(session)
                        goal.abort(); result.result_code = result.MANUAL_TAKEOVER if reason == SkillInterruption.MANUAL_TAKEOVER else result.SESSION_FAILED
                        result.message = 'session interrupted or could not close'; return result
                    session = ''
                    goal.succeed(); result.result_code = result.SUCCESS
                    result.message = 'WBC applied final target; physical end-effector convergence was not checked'; return result
                time.sleep(.02)
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = 'ROS shutdown'; return result
        except Exception as exc:
            self.get_logger().error(f'skill execution failed: {exc}')
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = str(exc); return result
        finally:
            if session:
                try: self.call_session(SkillSession.Request.END, session)
                except Exception as exc: self.get_logger().error(f'failed to release session: {exc}')
                with self.lock: self.interruptions.pop(session, None)
            with self.lock: self.busy = False


def main():
    rclpy.init(); node = SkillManager(); executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
    try: executor.spin()
    except Exception:
        if rclpy.ok(): raise
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
