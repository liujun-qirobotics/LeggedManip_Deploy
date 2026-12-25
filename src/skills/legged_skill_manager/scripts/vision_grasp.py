"""Register wrist depth candidates with measured robot states at exposure."""
from collections import deque
import json
import uuid
import math
import message_filters
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from tf2_ros import TransformException

# go2_piper_physics.usd: joint1..6, localPos0 / localRot0 (wxyz).
# All revolute axes are local Z and child joint frames are identity.
OFFSETS = np.array([[0,0,.123], [0,0,0], [.28503,0,0], [-.021984,-.25075,0],
                    [0,0,0], [.000088259,-.091,0]])
FIXED = Rotation.from_quat(np.roll([
    [1,0,0,0], [.04800847,-.048013408,-.7054761,-.7054739],
    [.6239962,0,0,-.7814274], [.7071055,.7071081,0,0],
    [.7071055,-.7071081,0,0], [.7071055,.7071081,0,0]], -1, axis=1)).as_matrix()

def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def xyz(v):
    return np.array([v.x, v.y, v.z])


def tool(joints):
    positions = dict(zip(joints.name, joints.position))
    angles = [positions[f'joint{i}'] for i in range(1, 7)]
    p, r = np.zeros(3), np.eye(3)
    for offset, fixed, turn in zip(OFFSETS, FIXED, Rotation.from_euler('z', angles).as_matrix()):
        p += r @ offset
        r = r @ fixed @ turn
    return p + .130*r[:, 2], r @ Rotation.from_euler('y', -1.57).as_matrix()


class WristTracker:
    def __init__(self, node):
        self.node = node
        self.mount = np.array(node.skills_cfg['localization']['link0_in_base'])
        self.pitch = node.skills_cfg['ggcnn']['pitch_rad']
        cfg = node.skills_cfg['ggcnn']
        self.miss_limit = cfg.get('grasp_miss_limit', 5)
        if type(self.miss_limit) is not int or self.miss_limit < 1:
            raise ValueError('grasp_miss_limit must be a positive integer')
        self.grasp_confidence = float(cfg.get('grasp_confidence', .20))
        if not 0 < self.grasp_confidence <= 1:
            raise ValueError('invalid grasp_confidence')
        self.insertion = cfg.get('insertion_m', 0.)
        if not 0 <= self.insertion <= .06:
            raise ValueError('invalid insertion depth')
        self.min_tcp_clearance = float(cfg.get('min_tcp_clearance_m', .010))
        if not math.isfinite(self.min_tcp_clearance) or self.min_tcp_clearance < 0:
            raise ValueError('invalid TCP clearance')
        self.roll_limit = math.radians(cfg.get('max_abs_roll_deg', 90.))
        if (not 0 < self.roll_limit <= math.pi/2 or not 0 <= self.pitch <= math.pi/2 or not 0 < cfg['timeout_sec'] <= 60
                or len(cfg['observation']) != 3 or not np.isfinite(cfg['observation']).all()):
            raise ValueError('invalid GG-CNN observation configuration')
        self.target = node.create_publisher(String, 'ggcnn/target',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.request_id = self.label = ''
        self.states = deque(maxlen=60)
        self.samples = ()
        self.reason = 'no wrist detections'
        self.sync = message_filters.TimeSynchronizer([
            message_filters.Subscriber(node, cls, topic, qos_profile=qos_profile_sensor_data)
            for cls, topic in [(PoseStamped, 'isaac/base_pose'), (JointState, 'isaac/joint_states')]
        ], 12)
        self.sync.registerCallback(self.state)
        node.create_subscription(String, 'ggcnn/candidate', self.candidate, 1)

    def select(self, object_id=None, mode="grasp"):
        if object_id is None:
            token = label = ''
        else:
            label = self.node.skills_cfg['ggcnn']['labels'].get(object_id)
            if label not in ('apple', 'banana', 'blue_can'):
                raise ValueError(f'unsupported GG-CNN object: {object_id}')
            token = uuid.uuid4().hex
        self.samples = ()
        self.grasp_miss = None
        self.miss_count = 0
        self.last_grasp_stamp = -1
        self.image_stamp = None
        self.reason = 'no matching wrist detections'
        self.request_id, self.label, self.mode = token, label, mode
        self.target.publish(String(data=json.dumps(dict(request_id=token, label=label, mode=mode,
            roll_limit_rad=self.roll_limit, grasp_confidence=self.grasp_confidence))))
        self.node.get_logger().info(f'wrist mode={mode} target={object_id} label={label} request={token}')

    def state(self, base, joints):
        self.states.append((Time.from_msg(base.header.stamp).nanoseconds, base.pose, joints))

    def fresh_image(self):
        return (self.image_stamp is not None and
                0 <= self.node.get_clock().now().nanoseconds-self.image_stamp <= 500000000)

    def candidate(self, msg):
        try:
            data = json.loads(msg.data)
            if (not self.request_id or not isinstance(data, dict)
                    or data.get('request_id') != self.request_id or data.get('label') != self.label):
                return
            locate = self.mode == 'locate'
            if data.get('mode', 'grasp') != self.mode:
                return
            if locate and data.get('frame') == 'wrist_camera_optical_frame':
                self.image_stamp = int(data['stamp_ns'])
            if not locate and data.get('frame') == 'wrist_camera_optical_frame':
                t = int(data['stamp_ns'])
                if t <= self.last_grasp_stamp or not 0 <= self.node.get_clock().now().nanoseconds-t <= 400000000:
                    return
                self.last_grasp_stamp = t
                if data.get('reason') == 'no_target':
                    self.miss_count += 1
                    self.reason = f'no_target ({self.miss_count}/{self.miss_limit})'
                    if self.miss_count >= self.miss_limit:
                        self.grasp_miss = (data['request_id'], t)
                    return
                self.miss_count = 0
            if data.get('reason') != ('located' if locate else 'candidate'):
                self.samples = ()
                self.reason = str(data.get('reason')) if isinstance(data, dict) else 'invalid message'
                return
            t = int(data['stamp_ns'])
            if not 0 <= self.node.get_clock().now().nanoseconds-t <= 400000000:
                raise ValueError('stale wrist candidate')
            confidence = 1. if self.label == 'blue_can' else data['confidence']
            if (data['frame'] != 'wrist_camera_optical_frame'
                    or not (.40 if locate else self.grasp_confidence) <= confidence <= 1
                    or (self.label == 'blue_can' and data.get('method') != 'blue_can')
                    or (not locate and (not .3 <= data['score'] <= 1
                        or not 0 < data['opening_m'] <= .08))):
                raise ValueError('invalid detection, score or opening')
            if not self.states:
                raise ValueError('missing synchronized robot state')
            stamp, base, joints = min(self.states, key=lambda s: abs(s[0]-t))
            if abs(stamp-t) > 40000000:
                raise ValueError('camera and robot timestamps differ')
            tf = self.node.tf_buffer.lookup_transform('end_effector', data['frame'], Time()).transform
            p, r = tool(joints)
            point = np.asarray(data['object_xyz_m' if locate else 'grasp_xyz_m'], dtype=float)
            if point.shape != (3,) or not np.isfinite(point).all() or not .175 <= point[2] <= (1.6 if locate else 1.5):
                raise ValueError('invalid camera point')
            local = self.mount + p + r @ (xyz(tf.translation) + rotation(tf.rotation) @ point)
            world = xyz(base.position) + rotation(base.orientation) @ local
            roll = 0.
            if not locate:
                angle = data['delta_roll_rad']
                jaw = r @ [0., math.cos(angle), math.sin(angle)]
                axis = Rotation.from_euler('y', -self.pitch).apply(jaw)
                if math.hypot(axis[1], axis[2]) < 1e-6:
                    raise ValueError('undefined projected jaw direction')
                roll = math.remainder(math.atan2(axis[2], axis[1]), math.pi)
            if not np.isfinite(world).all() or not abs(roll) <= self.roll_limit:
                raise ValueError('invalid center or roll outside range')
            if not self.samples or t > self.samples[-1][0]:
                self.samples = (*self.samples[-19:], (t, world, roll))
                self.reason = 'waiting for consistent centers and angles'
        except (KeyError, ValueError, TypeError, OverflowError, TransformException) as exc:
            self.reason = str(exc)

    def estimate(self, since):
        now = self.node.get_clock().now().nanoseconds
        rows = [s for s in self.samples if s[0] >= since and 0 <= now-s[0] < 1000000000]
        minimum = 3 if self.mode == 'locate' else 5
        spread = .035 if self.mode == 'locate' else .01
        if len(rows) < minimum or now-rows[-1][0] > 400000000:
            return None
        # Bridge isolated misses, but never act on a previous detection alone.
        if self.mode == 'grasp' and (self.grasp_miss or rows[-1][0] != self.last_grasp_stamp):
            return None
        centers, rolls = np.array([s[1] for s in rows]), np.array([s[2] for s in rows])
        # Parallel jaws define an unoriented line. Unwrap around the newest
        # observation so +89 and -89 degrees are two degrees apart, not 178.
        aligned = rolls[-1] + (rolls-rolls[-1]+math.pi/2) % math.pi - math.pi/2
        valid = ((np.linalg.norm(centers-np.median(centers, axis=0), axis=1) < spread)
                 & (np.abs(aligned-np.median(aligned)) < .35))
        if valid.sum() < max(minimum, len(rows)*.65) or not valid[-1]:
            return None
        roll = math.remainder(float(np.median(aligned[valid])), math.pi)
        if abs(roll) > self.roll_limit:
            return None
        return np.median(centers[valid], axis=0), roll

    def tcp_error(self, center):
        """World error relative to the locked visual point, never object truth."""
        if not self.states:
            raise ValueError('missing state for pre-close correction')
        stamp, base, joints = self.states[-1]
        if not 0 <= self.node.get_clock().now().nanoseconds-stamp <= 150000000:
            raise ValueError('stale state for pre-close correction')
        ee, axes = tool(joints)
        # The contact-pad midpoint lies 0.789 mm beyond end_effector along tool X.
        tcp = xyz(base.position) + rotation(base.orientation) @ (self.mount+ee+.000789*axes[:,0])
        error = center-tcp
        if not np.isfinite(error).all():
            raise ValueError('invalid pre-close error')
        return error.tolist()

    def frame(self, center):
        msg = self.node.base_pose
        if msg is None or abs((self.node.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds) > 500000000:
            raise ValueError('missing or stale robot pose')
        r, p = rotation(msg.pose.orientation), xyz(msg.pose.position)

        def project(waypoint):
            local, pos, quat = waypoint
            if local:
                return pos + quat
            world = center + pos
            x, y, _ = r.T @ (world-p) - self.mount
            return [x, y, world[2]] + quat
        project.yaw = math.atan2(r[1,0], r[0,0])
        return project
