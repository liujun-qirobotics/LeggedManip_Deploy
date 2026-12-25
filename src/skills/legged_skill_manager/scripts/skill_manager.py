#!/usr/bin/env python3
"""ROS 2 skill execution framework with a simple end-effector trajectory tree."""
import math
from types import SimpleNamespace
from geometry_msgs.msg import PoseStamped, PoseArray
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
from approach import ApproachObjectTree, RetryStep, VisualAdvance, AlignmentError, validate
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
    def __init__(self, track, start, end, duration, grip=0):
        super().__init__('gripper' if grip else 'track_map')
        self.track, self.start, self.end = track, start, end
        self.duration, self.grip = duration, grip

    def initialise(self):
        self.started = time.monotonic()
        self.last_sent = 0.
        self.filtered_xyz = self.track.pose[:3]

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
            desired[:3] = self.filtered_xyz
        delta = math.dist(previous[:3], desired[:3])
        fraction = min(1., node.max_linear*dt/max(delta, 1e-12))
        dot = min(1., abs(sum(x*y for x,y in zip(previous[3:],desired[3:]))))
        angle = 2*math.acos(dot)
        turn = min(1., node.max_angular*dt/max(angle, 1e-12))
        track.pose = [x+fraction*(y-x) for x,y in zip(previous[:3],desired[:3])] + slerp(previous[3:],desired[3:],turn)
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
        if progress >= 1 and delta <= node.max_linear*dt+.002 and angle <= node.max_angular*dt+.001:
            return py_trees.common.Status.SUCCESS
        if now-self.started > self.duration+5.:
            raise ValueError('map target moving faster than WBC command limits')
        return py_trees.common.Status.RUNNING


class CenterBeforeClose(MapSegment):
    """Correct residual tracking error before closing, using the open gripper FK."""
    def __init__(self, track, waypoint, center):
        super().__init__(track, waypoint, waypoint, .1)
        self.center = center
        self.origin = waypoint[1][:]

    def initialise(self):
        super().initialise()
        self.last_sample = self.started
        self.stable = None

    def update(self):
        node = self.track.node
        error = node.vision.tcp_error(self.center)
        now = time.monotonic()
        dt = min(.04, now-self.last_sample)
        self.last_sample = now
        norm = math.hypot(*error)
        if norm <= .020:  # TCP position tolerance: 20 mm
            if self.stable is None:
                self.stable = now
        else:
            self.stable = None
            # This world waypoint is shared by the close and lift start. The
            # standard rate limiter and workspace bounds still apply each tick.
            for i, limit in enumerate((.055, .055, .018)):
                delta = self.end[1][i]-self.origin[i]
                step = max(-.025, min(.025, 1.2*error[i]))*dt
                self.end[1][i] = self.origin[i]+max(-limit, min(limit, delta+step))
        status = super().update()
        if self.stable is not None and now-self.stable >= .18 and status == py_trees.common.Status.SUCCESS:
            node.get_logger().info(f'Pre-close TCP residual {norm*1000:.1f} mm')
            return status
        if now-self.started >= 4.:
            # Allow the last in-tolerance sample to complete its stability dwell.
            if norm <= .020 and now-self.started < 4.18:
                return py_trees.common.Status.RUNNING
            if .020 < norm <= .035:
                node.get_logger().warning(
                    f'Pre-close TCP correction timed out: residual={norm*1000:.1f} mm, '
                    f'error_mm={[round(e*1000,1) for e in error]}; attempting closure')
                return py_trees.common.Status.SUCCESS
            raise ValueError(f'pre-close TCP failed to settle: error_mm={[round(e*1000,1) for e in error]}')
        return py_trees.common.Status.RUNNING


class AcquireObservation(MapSegment):
    def __init__(self, track, target, attempt=0):
        super().__init__(track, target, target, .1)
        self.attempt = attempt

    def initialise(self):
        super().initialise()
        self.since = self.track.node.get_clock().now().nanoseconds
        self.track.node.vision.select(self.track.object_id, self.track.mode)

    def update(self):
        status = super().update()
        node = self.track.node
        if self.track.mode == 'grasp':
            miss = node.vision.grasp_miss
            if miss and miss[0] == node.vision.request_id and miss[1] >= self.since:
                raise ValueError(f'grasp full-frame detection failed: no_target for {node.vision.miss_limit} consecutive frames')
        if time.monotonic()-self.started > node.skills_cfg['ggcnn']['timeout_sec']:
            reason = node.vision.reason
            if self.track.mode != 'locate':
                raise ValueError('grasp observation timeout: '+reason)
            if self.attempt >= 2:
                raise AlignmentError('far observation failed after 2 retries: '+reason)
            if reason not in ('no_target', 'truncated_mask', 'waiting for consistent centers and angles',
                              'invalid detection, score or opening') or not node.vision.fresh_image():
                raise AlignmentError('locate observation timeout: '+reason)
            node.get_logger().warning(f'far observation {self.attempt+1}/3 failed: {reason}')
            node.vision.select()
            return py_trees.common.Status.FAILURE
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
        grasp, place, loc = cfg['grasp'], cfg['place'], cfg['localization']
        for vector, size in ((loc['link0_in_base'], 3),
                             (place['home_position'], 3)):
            if len(vector) != size or not all(math.isfinite(x) for x in vector):
                raise ValueError('invalid manipulation vector')
        if not (0 < loc['max_age_sec'] <= 2 and 0 <= cfg['settle_sec'] <= 5
                and .2 <= cfg['gripper_command_sec'] <= 10
                and 0 < grasp['approach_distance'] <= .25
                and 0 < grasp['lift_height'] <= grasp['carry_height'] <= .5
                and abs(grasp.get('forward_offset', 0.)) <= .05
                and abs(grasp.get('lateral_offset', 0.)) <= .05
                and math.isfinite(grasp.get('height_above_center', 0.))
                and math.isfinite(grasp['pitch_rad'])):
            raise ValueError('invalid manipulation parameters')
        self.target_source = grasp.get('target_source', 'map')
        if self.target_source not in ('map', 'sim_truth', 'ggcnn'):
            raise ValueError('grasp.target_source must be map, sim_truth or ggcnn')
        self.truth = None
        if self.target_source == 'sim_truth':
            self.create_subscription(PoseArray, 'isaac/grasp_truth', self.on_truth, 1)
        self.get_logger().info(f'GraspObject target_source={self.target_source}')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.base_pose = None
        if self.target_source == 'ggcnn':
            from vision_grasp import WristTracker
            self.vision = WristTracker(self)
        self.last_grasp = None
        self.create_subscription(PoseStamped, 'isaac/base_pose', self.on_base_pose, 1)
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
    def on_truth(self, msg):
        self.truth = msg

    def truth_frame(self, track, closing):
        msg = self.truth
        if msg is None or msg.header.frame_id != 'world' or len(msg.poses) != 5:
            raise ValueError('missing or invalid /isaac/grasp_truth for Apple_01')
        age = (self.get_clock().now()-rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds*1e-9
        if not -.05 <= age <= self.skills_cfg['localization']['max_age_sec']:
            raise ValueError(f'/isaac/grasp_truth timestamp invalid (age {age:.3f}s)')
        apple, link = msg.poses[:2]
        q = link.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not .99 <= norm <= 1.01:
            raise ValueError('invalid link0 orientation')
        x, y, z, w = (v/norm for v in (q.x, q.y, q.z, q.w))
        a, b = apple.position, link.position
        if not all(math.isfinite(v) for v in (a.x, a.y, a.z, b.x, b.y, b.z)):
            raise ValueError('invalid Apple_01 or link0 position')
        # Keep the grasp point fixed in world once the fingers start closing.
        # Following the lifted apple would repeatedly add the lift height.
        ax, ay, az = track.anchor or (a.x, a.y, a.z)

        def project(waypoint):
            local, xyz, quat = waypoint
            if local:
                return xyz + quat
            # In truth mode waypoints are world-axis offsets from the apple.
            dx, dy, dz = ax+xyz[0]-b.x, ay+xyz[1]-b.y, az+xyz[2]-b.z
            # First two rows of R_world_link0^T. WBC expects absolute world Z.
            lx = (1-2*(y*y+z*z))*dx + 2*(x*y+w*z)*dy + 2*(x*z-w*y)*dz
            ly = 2*(x*y-w*z)*dx + (1-2*(x*x+z*z))*dy + 2*(y*z+w*x)*dz
            return [lx, ly, az+xyz[2]] + quat

        project.yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        if closing and track.anchor is None:
            track.anchor = (ax, ay, az)
            self.get_logger().info(f'GraspObject sim_truth locked Apple_01 world={track.anchor}')
        return project

    def tracking_frame(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException as exc:
            raise ValueError(f'map -> base_link unavailable: {exc}') from exc
        pose = self.base_pose
        if pose is None:
            raise ValueError('missing /isaac/base_pose')
        now = self.get_clock().now()
        cfg = self.skills_cfg['localization']
        for msg, name in ((tf, 'map -> base_link'), (pose, '/isaac/base_pose')):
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

    def observe(self, request, start, session, far=False):
        cfg = self.skills_cfg['ggcnn']
        key = 'far_observation' if far else 'observation'
        x, y, h = cfg[key]
        pitch = cfg[key+'_pitch_rad']
        if not 0 <= pitch <= math.pi/2:
            raise ValueError('invalid wrist observation pitch')
        target = (True, [x,y,self.ground+h], [math.cos(pitch/2),0.,math.sin(pitch/2),0.])
        self.check_bounds(target[1]+target[2])
        track = SimpleNamespace(node=self, session=session, pose=start, stamp=time.monotonic(),
                                frame=lambda closing: lambda wp: wp[1]+wp[2])
        dot = min(1., abs(sum(a*b for a,b in zip(start[3:],target[2]))))
        duration = max(1., 1.5*math.dist(start[:3],target[1])/self.max_linear,
                       3*math.acos(dot)/self.max_angular)
        track.object_id = request.object_id
        track.mode = 'locate' if far else 'grasp'
        steps = [MapSegment(track, (True, start[:3], start[3:]), target, duration),
                 MapSegment(track, target, target, 1.)]
        if far:
            steps.insert(0, ApproachObjectTree(self, request, session, start))
            attempts = [AcquireObservation(track, target)]
            for attempt in (1, 2):
                attempts.append(py_trees.composites.Sequence(
                    name=f'retry_{attempt}', memory=True, children=[
                        ApproachObjectTree(self, request, session, target[1]+target[2]),
                        RetryStep(track, request, attempt),
                        AcquireObservation(track, target, attempt)]))
            steps.append(py_trees.composites.Selector(name='far_observations', memory=True,
                                                       children=attempts))
            steps.append(VisualAdvance(track, request))
        else:
            steps.append(AcquireObservation(track, target))
        return py_trees.composites.Sequence(name='observe', memory=True, children=steps), track

    def plan_manip(self, request, kind, start, session, goal, estimate=None):
        cfg = self.skills_cfg['grasp']
        pitch = cfg['pitch_rad']
        orientation = [math.cos(pitch/2), 0., math.sin(pitch/2), 0.]
        if estimate is not None:
            center, roll = estimate
            # The visual target is the observed surface, without map-mode offsets.
            cfg = dict(cfg, forward_offset=0., lateral_offset=0., height_above_center=0.)
            pitch = self.skills_cfg['ggcnn']['pitch_rad']
            cp, sp = math.cos(pitch/2), math.sin(pitch/2)
            cr, sr = math.cos(roll/2), math.sin(roll/2)
            orientation = [cp*cr, cp*sr, sp*cr, -sp*sr]
            # Shift the anchor itself so pre-close FK correction retains the insertion.
            yaw = self.vision.frame(center).yaw
            depth = self.vision.insertion
            if math.sin(pitch) > 1e-6:
                depth = min(depth, max(0., center[2]-self.ground-self.vision.min_tcp_clearance)/math.sin(pitch))
            reach = depth*math.cos(pitch)
            surface = center
            center = surface + [reach*math.cos(yaw), reach*math.sin(yaw), -depth*math.sin(pitch)]
            self.get_logger().info(f'GG-CNN world={center.tolist()} roll_deg={math.degrees(roll):.2f} '
                                   f'surface={surface.tolist()} insertion_mm={depth*1000:.1f}')
        truth = kind == 'grasp' and self.target_source == 'sim_truth'
        if truth and request.object_id != 'Apple_01':
            raise ValueError('sim_truth supports only Apple_01')
        track = SimpleNamespace(node=self, session=session, pose=start, stamp=time.monotonic(),
                                anchor=None)
        def get_frame(closing=False):
            if estimate is not None:
                return self.vision.frame(center)
            return self.truth_frame(track, closing) if truth else self.tracking_frame()
        track.frame = get_frame
        frame = get_frame()
        current = (True, start[:3], start[3:])
        steps = []

        def move(pos, local=False):
            nonlocal current
            target = (local, pos, [1.,0.,0.,0.] if local else orientation)
            a, b = frame(current), frame(target)
            self.check_bounds(b)
            distance = math.dist(a[:3], b[:3])
            dot = min(1., abs(sum(x*y for x,y in zip(a[3:],b[3:]))))
            duration = max(.5, 1.5*distance/self.max_linear, 3*math.acos(dot)/self.max_angular) + .1
            steps.append(MapSegment(track, current, target, duration))
            current = target
            if self.skills_cfg['settle_sec']:
                steps.append(MapSegment(track, target, target, self.skills_cfg['settle_sec']))

        def grip(command):
            steps.append(MapSegment(track, current, current, self.skills_cfg['gripper_command_sec'], command))

        if kind == 'grasp':
            point = (0., 0., 0.) if truth or estimate is not None else tuple(request.object_position)
        else:
            if not self.last_grasp or self.last_grasp[0] != request.object_id:
                raise ValueError('no completed grasp for this object')
            point = self.last_grasp[1]
        x, y, z = point
        forward = cfg.get('forward_offset', 0.)
        lateral = cfg.get('lateral_offset', 0.)
        c, s = math.cos(frame.yaw), math.sin(frame.yaw)
        x += forward*c - lateral*s
        y += forward*s + lateral*c
        z += cfg.get('height_above_center', 0.)
        d = cfg['approach_distance']
        horizontal = d*math.cos(pitch)
        pre = [x-horizontal*math.cos(frame.yaw), y-horizontal*math.sin(frame.yaw), z+d*math.sin(pitch)]
        low = [x, y, z+cfg['lift_height']]
        high = [x, y, z+cfg['carry_height']]
        if kind == 'grasp':
            grip(1)
            move(pre)
            move([x, y, z])
            if estimate is not None:
                steps.append(CenterBeforeClose(track, current, center))
            grip(-1)
            move(low)
            move(high)
        else:
            move(high)
            move(low)
            move([x, y, z])
            grip(1)
            move(pre)
            hx, hy, height = self.skills_cfg['place']['home_position']
            move([hx, hy, self.ground+height], local=True)
        tree = py_trees.composites.Sequence(name=kind+'_object', memory=True, children=steps)
        return tree, track

    def execute_manip(self, goal, kind):
        result_type = {'approach': ApproachObject, 'grasp': GraspObject, 'place': PlaceObject}[kind].Result
        result, session, tree = result_type(), '', None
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
            if kind == 'grasp':
                self.last_grasp = None
            try:
                observing = kind == 'grasp' and self.target_source == 'ggcnn'
                if observing:
                    tree, track = self.observe(goal.request, start, session)
                elif kind == 'approach' and self.target_source == 'ggcnn':
                    tree, track = self.observe(goal.request, start, session, far=True)
                elif kind == 'approach':
                    tree = track = ApproachObjectTree(self, goal.request, session, start)
                else:
                    tree, track = self.plan_manip(goal.request, kind, start, session, goal)
            except ValueError as exc:
                self.get_logger().warning(f'{kind} {goal.request.object_id}: {exc}')
                goal.abort(); result.result_code = result.INVALID_GOAL; result.message = str(exc); return result
            # A started placement consumes its target even if interrupted.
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
                            tree, track = self.plan_manip(goal.request, kind, track.pose, session, goal, track.estimate)
                            self.vision.select()
                            observing = False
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
                if completed_at is not None:
                    target = SkillTarget(); target.session_id = session; target.target.ee_pose = final_pose
                    target.target.base_velocity = [0., 0., 0.]; target.target.header.stamp = self.get_clock().now().to_msg()
                    self.target_pub.publish(target)
                    applied = self.snapshot()
                    if max(abs(applied[i]-final_pose[i]) for i in range(3)) > 1e-3 or abs(sum(applied[i]*final_pose[i] for i in range(3, 7))) < .999:
                        if time.monotonic()-completed_at > 3.0:
                            goal.abort(); result.result_code = result.WBC_UNAVAILABLE; result.message = 'WBC did not apply final target'; return result
                        time.sleep(.02); continue
                    end = self.call_session(SkillSession.Request.END, session)
                    if not end or not end.accepted:
                        with self.lock: reason = self.interruptions.get(session)
                        goal.abort(); result.result_code = result.MANUAL_TAKEOVER if reason == SkillInterruption.MANUAL_TAKEOVER else result.SESSION_FAILED
                        result.message = 'session interrupted or could not close'; return result
                    if kind == 'grasp':
                        self.last_grasp = (goal.request.object_id, tuple(goal.request.object_position))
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
                try: self.call_session(SkillSession.Request.END, session)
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
