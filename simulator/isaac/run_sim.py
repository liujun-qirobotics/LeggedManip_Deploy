"""Isaac Lab Go2 + PiPER ROS 2 adapter. Run through scripts/run_isaac.sh."""
import argparse
import math
import os
import threading
import sys
import time
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser()
parser.add_argument('--config', default=str(ROOT / 'simulator/config/isaac.yaml'))
parser.add_argument('--headless', action='store_true')
parser.add_argument('--max-steps', type=int, default=0, help='0 means unlimited')
parser.add_argument('--scene', default=None)
args = parser.parse_args()
with open(args.config, encoding='utf-8') as stream:
    cfg = yaml.safe_load(stream)
scene = Path(args.scene or cfg['scene']).expanduser()
if not scene.is_absolute(): scene = ROOT / scene
scene = scene.resolve(strict=True)
training_root = Path(cfg['training_root']).expanduser().resolve(strict=True)
sys.path.insert(0, str(training_root / 'source/LeggedManip_Lab'))

dt = float(cfg['physics_dt'])
period = float(cfg['publish_period'])
ratio = round(period / dt)
if dt <= 0 or period <= 0 or ratio < 1 or abs(period - ratio * dt) > 1e-7:
    raise ValueError('publish_period must be a positive integer multiple of physics_dt')
if abs(period - .02) > 1e-7:
    raise ValueError('publish_period must match the WBC policy period of 0.02 s')
if float(cfg['command_timeout']) <= 0: raise ValueError('invalid command timeout')

from isaaclab.app import AppLauncher
launcher = AppLauncher(headless=args.headless)
app = launcher.app
try:
    import omni.usd
    import torch
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState, Imu
    from std_msgs.msg import Float32MultiArray
    from geometry_msgs.msg import PoseStamped
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from LeggedManip_Lab.assets.go2_piper.go2_piper_articulation_cfg import GO2_PIPER_CFG

    NAMES = [f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL') for joint in ('hip','thigh','calf')] + [f'joint{i}' for i in range(1,7)]
    STAND = [0., .67, -1.3] * 4 + [0.] * 6

    class Interface(Node):
        def __init__(self):
            super().__init__('isaac_go2_piper')
            self.joints = self.create_publisher(JointState, 'isaac/joint_states', 1)
            self.imu = self.create_publisher(Imu, 'isaac/imu', 1)
            self.pose = self.create_publisher(PoseStamped, 'isaac/base_pose', 1)
            self.create_subscription(Float32MultiArray, 'isaac/joint_command', self.on_command, 1)
            self.cmd = None
            self.received_at = None
        def on_command(self, msg):
            data = list(msg.data)
            if len(data) != 90 or not all(math.isfinite(x) for x in data):
                self.get_logger().error('Discarding invalid Isaac joint command')
                return
            self.cmd = data
            self.received_at = time.monotonic()

    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError(f'Cannot load scene {scene}')
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=dt))
    robot_cfg = GO2_PIPER_CFG.copy()
    robot_cfg.prim_path = '/World/Robot'
    robot_cfg.init_state.pos = tuple(float(x) for x in cfg['spawn_xyz'])
    robot_cfg.init_state.joint_pos = {name: value for name, value in zip(NAMES, STAND)}
    # The WBC sends gains and feed-forward effort. Disable the training actuator's
    # internal PD and delay so it applies the explicitly computed torque once.
    for actuator in robot_cfg.actuators.values():
        actuator.stiffness = 0.0
        actuator.damping = 0.0
        actuator.min_delay = 0
        actuator.max_delay = 0
    robot = Articulation(cfg=robot_cfg)
    if not args.headless:
        x,y,z=robot_cfg.init_state.pos
        sim.set_camera_view([x-3,y-3,z+2],[x,y,z])
    sim.reset()
    names = list(robot.joint_names)
    if len(set(names)) != len(names) or any(name not in names for name in NAMES):
        raise RuntimeError(f'Robot joint names do not match policy: {names}')
    ids = torch.tensor([names.index(name) for name in NAMES], device=sim.device, dtype=torch.long)
    robot.write_root_pose_to_sim(robot.data.default_root_state[:, :7])
    robot.write_root_velocity_to_sim(robot.data.default_root_state[:, 7:])
    robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)
    robot.reset()
    rclpy.init()
    node = Interface()
    print(f'ISAAC_READY scene={scene} joints={names} dt={dt}', flush=True)
    next_tick = time.monotonic()
    count = 0
    while app.is_running() and (args.max_steps <= 0 or count < args.max_steps):
        rclpy.spin_once(node, timeout_sec=0)
        if node.received_at is not None and time.monotonic() - node.received_at > float(cfg['command_timeout']):
            raise RuntimeError('WBC command timed out; stopping simulation')
        q = robot.data.joint_pos[0, ids]
        dq = robot.data.joint_vel[0, ids]
        if node.cmd is None:
            pos = torch.tensor(STAND, device=sim.device)
            kp = torch.tensor([60.]*12 + [40.,40.,40.,20.,20.,20.], device=sim.device)
            kd = torch.tensor([5.]*12 + [1.]*6, device=sim.device)
            torque = kp * (pos-q) - kd*dq
        else:
            data = torch.tensor(node.cmd, device=sim.device).reshape(5,18)
            torque = data[2]*(data[0]-q)+data[3]*(data[1]-dq)+data[4]
        efforts = torch.zeros_like(robot.data.joint_pos)
        efforts[0, ids] = torque
        robot.set_joint_effort_target(efforts)
        robot.write_data_to_sim()
        sim.step(render=not args.headless)
        robot.update(dt)
        if count % ratio == 0:
            j = JointState(); j.header.stamp = node.get_clock().now().to_msg(); j.name = NAMES
            j.position = [float(x) for x in robot.data.joint_pos[0, ids].tolist()]
            j.velocity = [float(x) for x in robot.data.joint_vel[0, ids].tolist()]
            j.effort = [float(x) for x in torque.tolist()]
            imu = Imu(); imu.header = j.header
            quat = robot.data.root_quat_w[0].tolist(); gyro = robot.data.root_ang_vel_b[0].tolist()
            imu.orientation.w,imu.orientation.x,imu.orientation.y,imu.orientation.z = map(float,quat)
            imu.angular_velocity.x,imu.angular_velocity.y,imu.angular_velocity.z = map(float,gyro)
            node.imu.publish(imu); node.joints.publish(j)
            pose = PoseStamped(); pose.header = j.header; pose.header.frame_id = "world"
            xyz = robot.data.root_pos_w[0].tolist()
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,xyz)
            pose.pose.orientation = imu.orientation
            node.pose.publish(pose)
        count += 1
        next_tick += dt
        remaining = next_tick - time.monotonic()
        if remaining > 0: time.sleep(remaining)
        else: next_tick = time.monotonic()
    print(f'ISAAC_EXIT steps={count}', flush=True)
    node.destroy_node(); print("ISAAC_NODE_CLOSED", flush=True)
    rclpy.shutdown(); print("ISAAC_ROS_CLOSED", flush=True)
finally:
    # Isaac Sim 5.1 can block on stage shutdown after rclpy is stopped.
    # Bound shutdown time after all control output has stopped.
    exit_code = 1 if sys.exc_info()[0] is not None else 0
    def force_exit():
        print("Isaac shutdown exceeded 5 seconds; forcing process exit", flush=True)
        os._exit(exit_code)
    watchdog = threading.Timer(5.0, force_exit)
    watchdog.daemon = True
    watchdog.start()
    app.close(wait_for_replicator=False)
    watchdog.cancel()
