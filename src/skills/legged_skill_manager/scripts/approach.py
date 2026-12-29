"""Short-range alignment after navigation has relinquished the base."""
import math
import time
import py_trees
from legged_wbc_interfaces.msg import SkillTarget


class AlignmentError(ValueError):
    pass


def validate(cfg):
    if not (0 < cfg['min_range'] <= cfg['distance'] <= cfg['max_range'] < 1.5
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
        if node.target_source == 'ggcnn':
            override = node.skills_cfg['mobile_grasp'].get('overrides', {}).get(request.object_id)
            if override:
                self.cfg = dict(self.cfg, **{k: override[k] for k in ('distance','min_range','max_range') if k in override})
                validate(self.cfg)
        place = node.skills_cfg['place']
        self.bin = request.object_id == place['bin_id']
        if self.bin:
            self.speed = place['bin_forward_speed']
            self.advance_limit = place['bin_max_advance']
            if not (0 < self.speed <= .30 and 0 < self.advance_limit <= .35):
                raise AlignmentError('invalid bin approach speed or travel limit')
            self.cfg = dict(self.cfg, distance=place['bin_distance'],
                            min_range=place['bin_min_range'], max_range=place['bin_max_range'])
            validate(self.cfg)
            if math.dist(request.object_position, place['bin_position']) > .01:
                raise AlignmentError('bin position differs from skills.yaml')

    def initialise(self):
        self.started = self.last_tick = time.monotonic()
        self.origin = None
        self.advancing = False
        self.drive_time = 0.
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
        raw_distance = distance
        if self.bin:
            if self.origin is None:
                self.origin = frame.planar_pose[:2]
            travel = math.dist(self.origin, frame.planar_pose[:2])
            if travel > self.advance_limit or raw_distance < cfg['min_range']:
                raise AlignmentError(f'bin approach stopped: travel={travel:.3f} range={raw_distance:.3f}')
            if self.advancing:
                self.drive_time += now-self.last_tick
            if self.drive_time > 4.:
                raise AlignmentError('bin approach forward timeout')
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
        vx = 0.
        if self.bin:
            # Use unfiltered range for braking. Leave room for WBC deceleration.
            stop = cfg['distance']+.04 if self.advancing else cfg['max_range']
            self.advancing = aligned and abs(bearing) <= cfg['tolerance_yaw'] and raw_distance > stop
            if self.advancing:
                if travel >= self.advance_limit or raw_distance > cfg['max_range']+self.advance_limit-travel:
                    raise AlignmentError('bin outside remaining correction distance')
                vx = self.speed
                self.stable_since = None
            elif raw_distance > cfg['max_range']:
                self.stable_since = None
        self.last_turn = wz
        if now >= self.next_log:
            self.node.get_logger().info(
                f'approach {self.summary} vx={vx:.3f} wz={wz:+.3f}')
            self.next_log = now+1.
        self.last_tick = now
        self.publish([vx, 0., wz])
        if aligned and self.stable_since is not None and now-self.stable_since >= cfg['stable_sec']:
            if not cfg['min_range'] <= raw_distance <= cfg['max_range']:
                raise AlignmentError(f'outside grasp range after alignment: {raw_distance:.3f} m')
            self.node.get_logger().info(f'aligned range={raw_distance:.3f} m, bearing={math.degrees(bearing):+.1f} deg')
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING
