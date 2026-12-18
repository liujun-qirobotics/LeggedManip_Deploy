#!/usr/bin/env python3
"""ROS 2 skill execution framework with a simple end-effector trajectory tree."""
import math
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
from legged_skill_interfaces.action import MoveEndEffector, GraspObject, PlaceObject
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


class GripTarget(py_trees.behaviour.Behaviour):
    """Hold the end-effector command while issuing an idempotent gripper request."""
    def __init__(self, node, pose, session, command, duration):
        super().__init__('open_gripper' if command == 1 else 'close_gripper')
        self.node, self.pose, self.session = node, pose, session
        self.command, self.duration, self.started, self.last_sent = command, duration, None, 0.0
    def initialise(self):
        self.started, self.last_sent = time.monotonic(), 0.0
    def update(self):
        target = SkillTarget(); target.session_id = self.session
        target.target.ee_pose = self.pose; target.target.base_velocity = [0., 0., 0.]
        target.target.header.stamp = self.node.get_clock().now().to_msg()
        self.node.target_pub.publish(target)
        now = time.monotonic()
        if now - self.last_sent >= .2:
            grip = SkillGripper(); grip.session_id = self.session; grip.command = self.command
            self.node.grip_pub.publish(grip); self.last_sent = now
        return py_trees.common.Status.SUCCESS if now - self.started >= self.duration else py_trees.common.Status.RUNNING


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
        for kind in ('grasp', 'place'):
            cfg = self.skills_cfg[kind]
            for key in ('approach_distance', 'lift_height' if kind == 'grasp' else 'retreat_height'):
                if not math.isfinite(float(cfg[key])) or not 0.0 <= float(cfg[key]) <= .25:
                    raise ValueError(f'invalid {kind} {key}')
            if not math.isfinite(float(cfg['pitch_rad'])): raise ValueError(f'invalid {kind} pitch')
        offset = self.skills_cfg['grasp']['object_to_ee_offset']
        if len(offset) != 3 or not all(math.isfinite(float(x)) for x in offset): raise ValueError('invalid object offset')
        if not math.isfinite(float(self.skills_cfg['gripper_command_sec'])) or not .2 <= float(self.skills_cfg['gripper_command_sec']) <= 10.0:
            raise ValueError('invalid gripper command duration')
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
        self.grasp_server = ActionServer(self, GraspObject, 'skills/grasp_object', lambda goal: self.execute_manip(goal, 'grasp'),
                                         goal_callback=self.on_manip_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.place_server = ActionServer(self, PlaceObject, 'skills/place_object', lambda goal: self.execute_manip(goal, 'place'),
                                         goal_callback=self.on_manip_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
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
        position = request.object_position if hasattr(request, 'object_position') else request.release_position
        if not all(math.isfinite(x) for x in position) or self.snapshot() is None:
            return GoalResponse.REJECT
        with self.lock:
            if self.busy: return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT
    def plan_manip(self, request, kind, start, session, goal):
        cfg = self.skills_cfg[kind]
        if kind == 'grasp':
            pos = [float(x) + float(y) for x, y in zip(request.object_position, cfg['object_to_ee_offset'])]
        else:
            pos = [float(x) for x in request.release_position]
        pitch = float(cfg['pitch_rad'])
        orientation = [math.cos(pitch/2), 0., math.sin(pitch/2), 0.]
        approach = float(cfg['approach_distance'])
        pre = [pos[0]-approach*math.cos(pitch), pos[1], pos[2]+approach*math.sin(pitch)]
        after = [pos[0], pos[1], pos[2]+float(cfg['lift_height' if kind == 'grasp' else 'retreat_height'])]
        poses = [pre+orientation, pos+orientation, after+orientation]
        for pose in poses:
            for i in range(3):
                ground = self.ground if i == 2 else 0.
                if not self.arm_min[i]+ground-1e-6 <= pose[i] <= self.arm_max[i]+ground+1e-6:
                    raise ValueError('planned position outside WBC command bounds')
        def move(a, b):
            distance = math.sqrt(sum((a[i]-b[i])**2 for i in range(3)))
            dot = min(1., abs(sum(a[i]*b[i] for i in range(3, 7))))
            duration = max(.5, 1.5*distance/self.max_linear, 1.5*2*math.acos(dot)/self.max_angular) + .1
            return MoveTarget(self, a, b, duration, session, goal)
        hold = float(self.skills_cfg['gripper_command_sec'])
        steps = []
        if kind == 'grasp': steps.append(GripTarget(self, start, session, 1, hold))
        steps.extend([move(start, poses[0]), move(poses[0], poses[1]),
                      GripTarget(self, poses[1], session, -1 if kind == 'grasp' else 1, hold),
                      move(poses[1], poses[2])])
        return py_trees.composites.Sequence(name=kind+'_object', memory=True, children=steps), poses[2]
    def execute_manip(self, goal, kind):
        result_type = GraspObject.Result if kind == 'grasp' else PlaceObject.Result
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
            try: tree, final_pose = self.plan_manip(goal.request, kind, start, session, goal)
            except ValueError as exc:
                goal.abort(); result.result_code = result.INVALID_GOAL; result.message = str(exc); return result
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
                    tree.tick_once()
                    if tree.status == py_trees.common.Status.SUCCESS: completed_at = time.monotonic()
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
                    session = ''; goal.succeed(); result.result_code = result.SUCCESS
                    result.message = 'motion and gripper commands issued; WBC applied final target; physical arrival and object state not checked'; return result
                time.sleep(.02)
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = 'ROS shutdown'; return result
        except Exception as exc:
            self.get_logger().error(f'{kind} execution failed: {exc}')
            goal.abort(); result.result_code = result.INTERNAL_ERROR; result.message = str(exc); return result
        finally:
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
