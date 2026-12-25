"""Short-range alignment after navigation has relinquished the base."""
import math
import time
import py_trees
from legged_wbc_interfaces.msg import SkillTarget


class AlignmentError(ValueError):
    pass


def validate(cfg):
    if not (0 < cfg['distance'] < 1.5
            and .40 <= cfg['stop_distance'] < cfg['distance']
            and 0 < cfg['forward_speed'] <= .3
            and 0 < cfg['max_travel'] <= 1.2
            and 0 < cfg['tolerance_yaw'] < cfg['resume_yaw'] < math.pi/2
            and 0 < cfg['max_correction'] <= 1.
            and 0 < cfg['min_yaw'] <= cfg['max_yaw'] <= .5
            and .2 <= cfg['stable_sec'] < cfg['timeout_sec'] <= 90):
        raise ValueError('invalid approach limits')


def correction(cfg, pose, target, heading):
    """Track the object in base_link. The nominal waypoint only bounds travel."""
    x, y, yaw = pose
    dx, dy = target[0]-x, target[1]-y
    nominal_error = math.hypot(dx-cfg['distance']*math.cos(heading),
                               dy-cfg['distance']*math.sin(heading))
    forward = math.cos(yaw)*dx+math.sin(yaw)*dy
    lateral = math.cos(yaw)*dy-math.sin(yaw)*dx
    return forward, lateral, nominal_error


class ApproachObjectTree(py_trees.behaviour.Behaviour):
    def __init__(self, node, request, session, arm):
        super().__init__('align_base_to_object')
        self.node, self.request, self.session = node, request, session
        self.pose = arm
        self.cfg = node.skills_cfg['approach']

    def initialise(self):
        self.started = self.last_tick = time.monotonic()
        self.next_log = 0.
        self.filtered = None
        self.stable_since = None
        self.last_turn = 0.

    def publish(self, velocity):
        cmd = SkillTarget(session_id=self.session)
        cmd.target.header.stamp = self.node.get_clock().now().to_msg()
        cmd.target.ee_pose = self.pose
        cmd.target.base_velocity = velocity
        self.node.target_pub.publish(cmd)

    def terminate(self, new_status):
        self.publish([0., 0., 0.])

    def update(self):
        now = time.monotonic()
        cfg = self.cfg
        frame = self.node.tracking_frame()
        x, y, offset = correction(cfg, frame.planar_pose, self.request.object_position,
                                  self.request.target_yaw)
        distance = math.hypot(x, y)
        if not all(map(math.isfinite, (distance, offset))) or distance < 1e-4:
            raise AlignmentError('invalid object direction or robot pose')
        # Smooth gait oscillations only after validating the raw observation.
        if distance < .15:
            raise AlignmentError('too close to turn toward the object')
        if offset > cfg['max_correction']:
            raise AlignmentError(f'outside local alignment range: {offset:.3f} m')
        dt = min(.04, now-self.last_tick)
        if self.filtered is not None:
            alpha = -math.expm1(-dt/.16)
            px, py = self.filtered
            x, y = px+alpha*(x-px), py+alpha*(y-py)
        self.filtered = x, y
        distance = math.hypot(x, y)
        bearing = math.atan2(y, x)
        radial = distance-cfg['distance']
        self.summary = (f'{self.request.object_id} object_x={x:+.3f} object_y={y:+.3f} m '
                        f'range_error={radial:+.3f} m bearing={math.degrees(bearing):+.1f} deg')
        if now-self.started >= cfg['timeout_sec']:
            raise AlignmentError('alignment timeout: '+self.summary)

        # Stop inside the inner band. Let the base settle before re-engaging
        # outside the wider band so small attitude oscillations do not cause hunting.
        threshold = cfg['resume_yaw'] if self.stable_since is not None else cfg['tolerance_yaw']
        aligned = abs(bearing) <= threshold
        wz = 0.
        if aligned:
            if self.stable_since is None:
                self.stable_since = now
        else:
            self.stable_since = None
            turn = min(cfg['max_yaw'], max(cfg['min_yaw'], abs(bearing)))
            if self.last_turn * bearing >= 0:
                wz = math.copysign(min(turn, max(cfg['min_yaw'], abs(self.last_turn)+.8*dt)), bearing)
        self.last_turn = wz
        if now >= self.next_log:
            self.node.get_logger().info(
                f'approach {self.summary} vx=0.000 wz={wz:+.3f}')
            self.next_log = now+1.
        self.last_tick = now
        self.publish([0., 0., wz])
        if aligned and now-self.stable_since >= cfg['stable_sec']:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class RetryStep(py_trees.behaviour.Behaviour):
    """Advance once toward the mapped target, measuring travel along its bearing."""
    def __init__(self, track, request, attempt):
        super().__init__(f'far_retry_step_{attempt}')
        self.track, self.request, self.attempt = track, request, attempt

    def initialise(self):
        node = self.track.node
        self.origin = node.tracking_frame().planar_pose[:2]
        dx, dy = (a-b for a,b in zip(self.request.object_position, self.origin))
        distance = math.hypot(dx, dy)
        if not math.isfinite(distance) or distance < .60:
            raise AlignmentError('too close for a 20 cm observation retry')
        self.direction = dx/distance, dy/distance
        self.started = time.monotonic()
        self.stopped = None
        node.get_logger().info(f'far retry {self.attempt}/2: advance 0.20 m')

    def publish(self, speed):
        cmd = SkillTarget(session_id=self.track.session)
        cmd.target.header.stamp = self.track.node.get_clock().now().to_msg()
        cmd.target.ee_pose = self.track.pose
        cmd.target.base_velocity = [speed, 0., 0.]
        self.track.node.target_pub.publish(cmd)

    def terminate(self, new_status):
        self.publish(0.)

    def update(self):
        node = self.track.node
        cfg = node.skills_cfg['approach']
        pose = node.tracking_frame().planar_pose
        x, y, _ = correction(cfg, pose, self.request.object_position, self.request.target_yaw)
        dx, dy = pose[0]-self.origin[0], pose[1]-self.origin[1]
        ux, uy = self.direction
        travel = dx*ux + dy*uy
        now = time.monotonic()
        if (not math.isfinite(travel) or not .35 < math.hypot(x,y)
                or abs(math.atan2(y,x)) > .45 or abs(dx*uy-dy*ux) > .10
                or not -.05 <= travel <= .30 or now-self.started > 5.):
            raise AlignmentError(f'far retry {self.attempt} motion outside limits: {travel:.3f} m')
        if self.stopped is None and travel < .20:
            self.publish(min(.16, cfg['forward_speed']))
            return py_trees.common.Status.RUNNING
        self.publish(0.)
        if self.stopped is None:
            self.stopped = now
        if now-self.stopped < cfg['stable_sec']:
            return py_trees.common.Status.RUNNING
        node.get_logger().info(f'far retry {self.attempt}/2: stopped after {travel:.3f} m')
        return py_trees.common.Status.SUCCESS


class VisualAdvance(py_trees.behaviour.Behaviour):
    """Lock the distant surface in map once, then use planar localization."""
    def __init__(self, track, request):
        super().__init__('advance_to_visual_target')
        self.track, self.request = track, request
        self.cfg = track.node.skills_cfg['approach']

    def initialise(self):
        node = self.track.node
        center, _ = self.track.estimate
        node.vision.select()
        px, py, yaw = node.tracking_frame().planar_pose
        base = node.base_pose.pose.position
        # Rotate the measured horizontal displacement from Isaac into map.
        angle = yaw - node.vision.frame(center).yaw
        dx, dy = center[0]-base.x, center[1]-base.y
        self.target = (px+math.cos(angle)*dx-math.sin(angle)*dy,
                       py+math.sin(angle)*dx+math.cos(angle)*dy)
        self.origin = (px, py)
        error = math.dist(self.target, self.request.object_position[:2])
        if not math.isfinite(error) or error > .30 or not -.06 < center[2]-node.ground < .20:
            raise AlignmentError(f'far detection inconsistent with ground target: offset={error:.3f} m')
        self.started = self.progress_at = time.monotonic()
        self.next_log = 0.
        self.best = math.inf
        self.stopped = None
        self.turning = False
        node.get_logger().info(f'far observation locked map={self.target}, offset={error:.3f} m')

    def update(self):
        node, cfg = self.track.node, self.cfg
        now = time.monotonic()
        pose = node.tracking_frame().planar_pose
        x, y, _ = correction(cfg, pose, self.target, self.request.target_yaw)
        distance, bearing = math.hypot(x,y), math.atan2(y,x)
        self.track.summary = f'visual range={distance:.3f} m bearing={math.degrees(bearing):+.1f} deg'
        if (not math.isfinite(distance) or distance < .35 or abs(bearing) > .45
                or math.dist(self.origin, pose[:2]) > cfg['max_travel']
                or now-self.started > min(15., cfg['timeout_sec'])):
            raise AlignmentError('advance outside limits: '+self.track.summary)
        vx = wz = 0.
        if distance <= cfg['stop_distance'] and self.stopped is None:
            self.stopped = now
        if self.stopped is None:
            if distance < self.best-.035:
                self.best, self.progress_at = distance, now
            if now-self.progress_at > 3.:
                raise AlignmentError('no forward progress: '+self.track.summary)
            self.turning = abs(bearing) > (.045 if self.turning else cfg['tolerance_yaw'])
            if self.turning:
                wz = math.copysign(min(cfg['max_yaw'], max(cfg['min_yaw'], abs(bearing))), bearing)
            if abs(bearing) < cfg['resume_yaw']:
                vx = min(cfg['forward_speed'], max(.16, distance-cfg['stop_distance']))
        cmd = SkillTarget(session_id=self.track.session)
        cmd.target.header.stamp = node.get_clock().now().to_msg()
        cmd.target.ee_pose = self.track.pose
        cmd.target.base_velocity = [vx, 0., wz]
        node.target_pub.publish(cmd)
        if now >= self.next_log:
            node.get_logger().info(f'advance {self.track.summary} vx={vx:.2f} wz={wz:.2f}')
            self.next_log = now+.5
        if self.stopped is not None and now-self.stopped >= cfg['stable_sec']:
            if not .39 <= distance <= cfg['stop_distance']+.06 or abs(bearing) > cfg['resume_yaw']:
                raise AlignmentError('outside near observation window: '+self.track.summary)
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING
