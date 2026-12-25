#!/usr/bin/env python3
"""Read-only apple grasp measurements. Distances in link0, metres."""
import csv
import json
import time
from pathlib import Path

import message_filters
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseArray
from legged_wbc_interfaces.msg import WbcStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

ROOT = Path(__file__).resolve().parents[1]
# go2_piper_physics.usd: joint1..6, localPos0 / localRot0 (wxyz).
# All revolute axes are local Z and child joint frames are identity.
OFFSETS = np.array([[0,0,.123], [0,0,0], [.28503,0,0], [-.021984,-.25075,0],
                    [0,0,0], [.000088259,-.091,0]])
FIXED = Rotation.from_quat(np.roll([
    [1,0,0,0], [.04800847,-.048013408,-.7054761,-.7054739],
    [.6239962,0,0,-.7814274], [.7071055,.7071081,0,0],
    [.7071055,-.7071081,0,0], [.7071055,.7071081,0,0]], -1, axis=1)).as_matrix()


def fk(angles, finger1, finger2):
    pos, rot = np.zeros(3), np.eye(3)
    turns = Rotation.from_euler('z', angles).as_matrix()
    for offset, fixed, turn in zip(OFFSETS, FIXED, turns):
        pos += rot @ offset
        rot = rot @ fixed @ turn
    # Finger 1 opens along -Y; finger 2 has negative joint travel along +Y.
    ee = pos + rot[:, 2] * .130
    # Midpoint of the two flat contact pads (link6 Z 125.778 to 135.800 mm).
    tcp = pos + rot @ [0., -(finger1+finger2)/2, .130789]
    return ee, tcp, finger1-finger2


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


# Contact face centre in each finger's rigid frame, from the moving meshes.
PAD = np.array([0., -.005011, 0.])
RADIUS = .026
TRUTH_KEYS = ['apple_world','pad1_world','pad2_world','tcp_world','link0_world',
              'apple_true','tcp_true','apple_in_gripper']
CHECKS = ['gap_true_m','side_clearance_m','center_between','sphere_fits_gap','center_over_pads']


def position(p):
    return np.array([p.position.x, p.position.y, p.position.z])


def measure(msg):
    if len(msg.poses) != 5 or msg.header.frame_id != 'world':
        raise ValueError('expected five world poses on /isaac/grasp_truth')
    apple, base, wrist, finger1, finger2 = msg.poses
    obj = position(apple)
    a, b = [position(p)+rotation(p.orientation).apply(PAD) for p in (finger1, finger2)]
    tcp = (a+b)/2
    inv = rotation(base.orientation).inv()
    # Tool axes: +X along link6 Z, +Y along link6 Y, +Z along -link6 X.
    tool = rotation(wrist.orientation).inv()
    ux, uy, uz = tool.apply(obj-tcp)
    local = np.array([uz, uy, -ux])
    gap = tool.apply(b-a)[1]
    clearance = gap/2-abs(uy)-RADIUS
    # The rectangular bounds are a projection test, not a contact sensor.
    checks = [gap, clearance, int(abs(uy) <= gap/2), int(clearance >= 0),
              int(abs(uz) <= .005011 and abs(ux) <= .012715)]
    return [obj, a, b, tcp, position(base), inv.apply(obj-position(base)),
            inv.apply(tcp-position(base)), local], checks


def summary(vectors, checks):
    return (f'apple_in_gripper_mm={np.round(vectors[-1]*1000,1)} '
            f'gap_mm={checks[0]*1000:.1f} clearance_mm={checks[1]*1000:.1f} '
            f'between={checks[2]} fits_gap={checks[3]} over_pads={checks[4]}')


class Diagnostics(Node):
    def __init__(self, output, events):
        super().__init__('grasp_diagnostics')
        cfg = yaml.safe_load((ROOT/'simulator/config/skills.yaml').read_text())['localization']
        self.mount = np.array(cfg['link0_in_base'])
        self.max_age = cfg['max_age_sec']
        self.ground = yaml.safe_load((ROOT/'simulator/config/isaac.yaml').read_text())['ground_height']
        graph = json.loads((ROOT/'docs/examples/apple_workflow.json').read_text())
        self.apple = np.array(next(n['data']['params']['object_position'] for n in graph['nodes']
                                   if n['type'] == 'GraspObject'))
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.status = None
        self.create_subscription(WbcStatus, '/wbc/status', self.on_status, 1)
        streams = [message_filters.Subscriber(self, cls, name, qos_profile=qos_profile_sensor_data)
                   for cls, name in [(JointState, '/isaac/joint_states'),
                                     (JointState, '/wbc/gripper_state'), (PoseStamped, '/isaac/base_pose')]]
        streams.append(message_filters.Subscriber(self, PoseArray, '/isaac/grasp_truth',
                                                 qos_profile=qos_profile_sensor_data))
        self.create_subscription(PoseArray, '/isaac/grasp_preclose', self.preclose, 5)
        self.events = events
        self.event_writer = csv.writer(events)
        self.event_writer.writerow(['stamp_ns']+[k+'_'+a for k in TRUTH_KEYS for a in 'xyz']+CHECKS)
        self.sync = message_filters.TimeSynchronizer(streams, 20)
        self.sync.registerCallback(self.capture)
        self.output = output
        self.writer = csv.writer(output)
        self.keys = ['object', 'command', 'fk', 'tcp', 'fk_minus_command', 'tcp_minus_object']
        self.writer.writerow(['stamp_ns','tf_age_s','wbc_age_s','opening_m'] +
                             [key+'_'+axis for key in self.keys + TRUTH_KEYS + ['estimate_minus_true','tcp_minus_true','fk_tcp_minus_true_tcp'] for axis in 'xyz'] + CHECKS)
        self.next_print = 0

    def on_status(self, msg):
        self.status = msg

    def preclose(self, msg):
        vectors, checks = measure(msg)
        stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.event_writer.writerow([stamp, *np.concatenate(vectors), *checks])
        self.events.flush()
        print('PRE_CLOSE', stamp, summary(vectors, checks), flush=True)

    def capture(self, joints, fingers, base, truth):
        status = self.status
        if not status or status.mode != WbcStatus.WBC or not status.command_valid or not status.feedback_fresh:
            return
        stamp = rclpy.time.Time.from_msg(base.header.stamp)
        age = (stamp-rclpy.time.Time.from_msg(status.header.stamp)).nanoseconds/1e9
        if abs(age) > .1:
            return
        q = dict(zip(joints.name, joints.position))
        f = dict(zip(fingers.name, fingers.position))
        ee, tcp, gap = fk([q[f'joint{i}'] for i in range(1,7)], f['finger_joint1'], f['finger_joint2'])
        roll, pitch, _ = rotation(base.pose.orientation).as_euler('xyz')
        dz = base.pose.position.z
        # WBC uses link0 X/Y but absolute world Z. Solve for local Z.
        up = rotation(base.pose.orientation).as_matrix()[2]
        cmd = np.array(status.applied_ee_pose[:3], dtype=float)
        if abs(up[2]) < .1:
            return
        cmd[2] = (cmd[2]-dz-up @ self.mount-up[:2] @ cmd[:2])/up[2]
        obj, tf_age = np.full(3, np.nan), np.nan
        try:
            tf = self.tf.lookup_transform('map','base_link', rclpy.time.Time())
            tf_age = (stamp-rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds/1e9
            if -.05 <= tf_age <= self.max_age:
                t = tf.transform.translation
                yaw = rotation(tf.transform.rotation).as_euler('xyz')[2]
                rot = Rotation.from_euler('xyz', [roll,pitch,yaw])
                obj = rot.inv().apply(self.apple-[t.x,t.y,dz-self.ground])-self.mount
        except TransformException:
            pass
        vectors = [obj,cmd,ee,tcp,ee-cmd,tcp-obj]
        actual, checks = measure(truth)
        apple, center = actual[5:7]
        errors = [obj-apple, center-apple, tcp-center]
        self.writer.writerow([stamp.nanoseconds,tf_age,age,gap,
                              *np.concatenate(vectors+actual+errors), *checks])
        if time.monotonic() >= self.next_print:
            self.next_print = time.monotonic()+.5
            self.output.flush()
            print(' '.join(f'{k}={np.round(v*1000,1)}' for k,v in zip(self.keys,vectors)),
                  f'opening={gap*1000:.1f} mm', summary(actual, checks), flush=True)


def main():
    path = ROOT/'log/runtime/isaac'/time.strftime('apple_fk_%Y%m%d_%H%M%S.csv')
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f'CSV {path} | waiting for WBC and synchronized joint states', flush=True)
    rclpy.init()
    event_path = path.with_name(path.name.replace('apple_fk_', 'apple_preclose_'))
    print(f'Pre-close snapshots: {event_path} | requires /isaac/grasp_truth (Apple_01)', flush=True)
    with path.open('x', newline='') as output, event_path.open('x', newline='') as events:
        node = Diagnostics(output, events)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
