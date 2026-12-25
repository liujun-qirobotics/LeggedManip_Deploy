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
parser.add_argument('--wrist-camera', action='store_true', help='enable wrist RGB-D only unless --head-camera also given')
parser.add_argument('--head-camera', action='store_true', help='enable the head RGB camera for this run')
parser.add_argument('--camera-preview', action='store_true', help='preview cameras in stand without WBC feedback')
parser.add_argument('--max-steps', type=int, default=0, help='0 means unlimited')
parser.add_argument('--scene', default=None)
args = parser.parse_args()
with open(args.config, encoding='utf-8') as stream:
    cfg = yaml.safe_load(stream)
scene = Path(args.scene or cfg['scene']).expanduser()
if not scene.is_absolute(): scene = ROOT / scene
scene = scene.resolve(strict=True)
robot_root = Path(cfg['robot_root']).expanduser()
if not robot_root.is_absolute(): robot_root = ROOT / robot_root
sys.path.insert(0, str(robot_root.resolve(strict=True)))

dt = float(cfg['physics_dt'])
period = float(cfg['publish_period'])
ratio = round(period / dt)
if dt <= 0 or period <= 0 or ratio < 1 or abs(period - ratio * dt) > 1e-7:
    raise ValueError('publish_period must be a positive integer multiple of physics_dt')
if abs(period - .02) > 1e-7:
    raise ValueError('publish_period must match the WBC policy period of 0.02 s')
if float(cfg['command_timeout']) <= 0: raise ValueError('invalid command timeout')
rendering_config = cfg.get('rendering', {})
render_profile = rendering_config.get('profile', 'default')
gui_interval_steps = rendering_config.get('gui_interval_steps', 10)
if render_profile not in ('default', 'performance'):
    raise ValueError('rendering.profile must be default or performance')
if isinstance(gui_interval_steps, bool) or not isinstance(gui_interval_steps, int) or gui_interval_steps < 1:
    raise ValueError('rendering.gui_interval_steps must be a positive integer')
grip_cfg = cfg['gripper']
for key in ('open', 'close'):
    values = grip_cfg[key]
    if len(values) != 2 or not all(math.isfinite(float(x)) for x in values):
        raise ValueError(f'gripper {key} must contain two finite joint positions')
    if not (0 <= values[0] <= .042 and -.042 <= values[1] <= 0):
        raise ValueError(f'gripper {key} exceeds joint limits')
for key in ('kp', 'kd', 'max_effort', 'speed_m_s'):
    if not math.isfinite(float(grip_cfg[key])) or float(grip_cfg[key]) <= 0:
        raise ValueError(f'gripper {key} must be positive and finite')

from isaaclab.app import AppLauncher
camera_config = cfg.get("cameras", {})
cameras_enabled = args.wrist_camera or args.head_camera or bool(camera_config.get("enabled", False))
if args.camera_preview and not cameras_enabled: raise ValueError("camera-preview requires cameras.enabled=true")
launcher = AppLauncher(headless=args.headless, enable_cameras=cameras_enabled)
app = launcher.app
viewport = None
navigation = None
try:
    import omni.usd
    import torch
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState, Imu
    from std_msgs.msg import Float32MultiArray, Int8
    from geometry_msgs.msg import PoseStamped
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sensors import Camera, CameraCfg
    from isaaclab.utils.math import convert_camera_frame_orientation_convention
    from camera_stream import CameraStream
    from go2_piper_articulation_cfg import GO2_PIPER_CFG
    from isaaclab.actuators import DelayedPDActuatorCfg, IdealPDActuator
    from gripper_model import add_fingers

    NAMES = [f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL') for joint in ('hip','thigh','calf')] + [f'joint{i}' for i in range(1,7)]
    STAND = [0., .67, -1.3] * 4 + [0.] * 6

    class Interface(Node):
        def __init__(self):
            super().__init__('isaac_go2_piper')
            self.joints = self.create_publisher(JointState, 'isaac/joint_states', 1)
            self.imu = self.create_publisher(Imu, 'isaac/imu', 1)
            self.pose = self.create_publisher(PoseStamped, 'isaac/base_pose', 1)
            self.create_subscription(Float32MultiArray, 'isaac/joint_command', self.on_command, 1)
            self.create_subscription(Int8, 'wbc/gripper_request', self.on_gripper, 1)
            self.gripper_state = self.create_publisher(JointState, 'wbc/gripper_state', 1)
            self.gripper_goal = [0.0, 0.0]
            self.closing = False
            from grasp_truth import create_truth
            self.truth = create_truth(self, omni.usd.get_context().get_stage(), robot)
            self.cmd = None
            self.received_at = None
        def on_gripper(self, msg):
            if msg.data == -1 and not self.closing and self.truth:
                self.truth.publish(self.get_clock().now().to_msg(), closing=True)
            if msg.data in (-1, 1):
                self.closing = msg.data == -1
            if msg.data == 1: self.gripper_goal = list(cfg['gripper']['open'])
            elif msg.data == -1: self.gripper_goal = list(cfg['gripper']['close'])
        def on_command(self, msg):
            if args.camera_preview: return
            data = list(msg.data)
            if len(data) != 90 or not all(math.isfinite(x) for x in data):
                self.get_logger().error('Discarding invalid Isaac joint command')
                return
            self.cmd = torch.tensor(data, device=sim.device).reshape(5, 18)
            self.received_at = time.monotonic()

    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError(f'Cannot load scene {scene}')
    if cfg.get('navigation', {}).get('enabled', False):
        from navigation_stream import NavigationStream
        navigation = NavigationStream(omni.usd.get_context().get_stage(), cfg['navigation'], dt)
    render_cfg = sim_utils.RenderCfg(rendering_mode='performance', enable_shadows=False,
        enable_reflections=False, enable_global_illumination=False, enable_ambient_occlusion=False,
        enable_dl_denoiser=False, samples_per_pixel=1) if cameras_enabled or render_profile == 'performance' else sim_utils.RenderCfg(
            # The enclosed scan blocks the exterior lights in the GUI's default RTX profile.
            enable_shadows=False if scene.name == 'scene_with_mesh.usda' else None)
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=dt, device=cfg.get("physics_device", "cpu"), render=render_cfg))
    robot_cfg = GO2_PIPER_CFG.copy()
    robot_cfg.prim_path = '/World/Robot'
    robot_cfg.init_state.pos = tuple(float(x) for x in cfg['spawn_xyz'])
    robot_cfg.init_state.joint_pos = {name: value for name, value in zip(NAMES, STAND)}
    robot_cfg.init_state.joint_pos.update({'finger_joint1': 0.0, 'finger_joint2': 0.0})
    robot_cfg.actuators['fingers'] = DelayedPDActuatorCfg(joint_names_expr=['finger_joint[12]'],
        stiffness=0.0, damping=0.0, min_delay=0, max_delay=0, effort_limit=4.0)
    # WBC gains are applied below. The zero-delay ideal actuator preserves the
    # explicit actuator's USD effort limits without delayed-command buffers.
    for actuator in robot_cfg.actuators.values():
        actuator.class_type = IdealPDActuator
        actuator.stiffness = 0.0
        actuator.damping = 0.0
        actuator.min_delay = 0
        actuator.max_delay = 0
    robot = Articulation(cfg=robot_cfg)
    add_fingers(omni.usd.get_context().get_stage())
    cameras = {}
    if cameras_enabled:
        width, height, fps = int(camera_config['width']), int(camera_config['height']), float(camera_config['fps'])
        if width <= 0 or height <= 0 or not math.isfinite(fps) or fps <= 0 or fps > 1.0 / dt:
            raise ValueError('invalid camera dimensions or fps')
        names_enabled = [] if args.wrist_camera and not args.head_camera else ['head']
        if args.wrist_camera or camera_config.get('wrist', {}).get('enabled', False):
            names_enabled.append('wrist')
        depth = args.wrist_camera or camera_config.get('depth', False)
        batch_paths = {name: camera_config[name]['prim_path'] for name in names_enabled}
        for name in names_enabled:
            item = camera_config[name]
            if Path(item['prim_path']).parent.name != item['parent_frame']:
                raise ValueError(f'{name} camera prim parent must match its TF parent')
            path = item['prim_path']
            spawn_cfg = sim_utils.PinholeCameraCfg(focal_length=18.0, horizontal_aperture=20.955,
                vertical_aperture=20.955 * height / width, clipping_range=(0.1, 80.0 if name == "head" else 20.0))
            rot = torch.tensor(item['quaternion_wxyz_ros'], dtype=torch.float32).unsqueeze(0)
            rotation = convert_camera_frame_orientation_convention(rot, origin='ros', target='opengl').squeeze(0).numpy()
            spawn_cfg.func(path, spawn_cfg, translation=tuple(item['position']), orientation=rotation)
            camera_cfg = CameraCfg(prim_path=path, spawn=None, update_period=0.0,
                width=width, height=height,
                data_types=['rgb', 'distance_to_image_plane'] if depth else ['rgb'])
            cameras[name] = Camera(camera_cfg)
        print('CAMERAS_SAME_STAGE ' + ' '.join(batch_paths.values()), flush=True)
    sim.reset()
    names = list(robot.joint_names)
    if len(set(names)) != len(names) or any(name not in names for name in NAMES):
        raise RuntimeError(f'Robot joint names do not match policy: {names}')
    ids = torch.tensor([names.index(name) for name in NAMES], device=sim.device, dtype=torch.long)
    finger_names = ['finger_joint1', 'finger_joint2']
    finger_ids = torch.tensor([names.index(name) for name in finger_names], device=sim.device, dtype=torch.long)
    robot.write_root_pose_to_sim(robot.data.default_root_state[:, :7])
    robot.write_root_velocity_to_sim(robot.data.default_root_state[:, 7:])
    robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)
    robot.reset()
    if not args.headless:
        from viewport_follow import ViewportFollow
        viewport = ViewportFollow(cfg.get('viewport', {}))
        viewport.update(sim, robot, 0.)
    if cameras_enabled:
        print('CAMERA_WARMUP start', flush=True)
        for _ in range(3):
            sim.render()
            for camera in cameras.values():
                camera.update(1.0 / fps)
                camera.data.output['rgb'][0].contiguous().cpu().numpy()
                if depth:
                    camera.data.output['distance_to_image_plane'][0].contiguous().cpu().numpy()
        print('CAMERA_WARMUP complete', flush=True)
    rclpy.init()
    node = Interface()
    stream = CameraStream(node, cameras, width, height, fps, depth) if cameras_enabled else None
    next_camera_sim_time = 0.0
    last_slow_render = 0.0
    print(f'ISAAC_READY scene={scene} joints={names} dt={dt} physics_device={sim.device} '
          f'actuator=IdealPDActuator gui_interval_steps={gui_interval_steps}', flush=True)
    last_publish = None
    publish_gaps = []
    next_tick = time.monotonic()
    ros_start_ns = node.get_clock().now().nanoseconds
    count = 0
    stand_pos = torch.tensor(STAND, device=sim.device)
    stand_kp = torch.tensor([60.,60.,75.]*4 + [40.,40.,40.,30.,30.,30.], device=sim.device)
    stand_kd = torch.tensor([5.]*12 + [1.]*6, device=sim.device)
    efforts = torch.zeros_like(robot.data.joint_pos)
    finger_target = torch.zeros(2, device=sim.device)
    while app.is_running() and (args.max_steps <= 0 or count < args.max_steps):
        if count % ratio == 0:
            rclpy.spin_once(node, timeout_sec=0)
        if node.received_at is not None and time.monotonic() - node.received_at > float(cfg['command_timeout']):
            raise RuntimeError('WBC command timed out; stopping simulation')
        q = robot.data.joint_pos[0, ids]
        dq = robot.data.joint_vel[0, ids]
        if node.cmd is None:
            torque = stand_kp * (stand_pos-q) - stand_kd*dq
        else:
            data = node.cmd
            torque = data[2]*(data[0]-q)+data[3]*(data[1]-dq)+data[4]
        efforts[0, ids] = torque
        finger_goal = torch.tensor(node.gripper_goal, device=sim.device)
        finger_target += torch.clamp(finger_goal - finger_target, -grip_cfg['speed_m_s'] * dt, grip_cfg['speed_m_s'] * dt)
        finger_effort = grip_cfg['kp'] * (finger_target - robot.data.joint_pos[0, finger_ids]) - grip_cfg['kd'] * robot.data.joint_vel[0, finger_ids]
        efforts[0, finger_ids] = torch.clamp(finger_effort, -grip_cfg['max_effort'], grip_cfg['max_effort'])
        robot.set_joint_effort_target(efforts)
        robot.write_data_to_sim()
        sim.step(render=False)
        robot.update(dt)
        if navigation is not None:
            navigation.update(robot.data, count + 1, ros_start_ns)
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
            fingers = JointState(); fingers.header = j.header; fingers.name = finger_names
            fingers.position = [float(x) for x in robot.data.joint_pos[0, finger_ids].tolist()]
            fingers.velocity = [float(x) for x in robot.data.joint_vel[0, finger_ids].tolist()]
            fingers.effort = [float(x) for x in efforts[0, finger_ids].tolist()]
            node.gripper_state.publish(fingers)
            pose = PoseStamped(); pose.header = j.header; pose.header.frame_id = "world"
            xyz = robot.data.root_pos_w[0].tolist()
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,xyz)
            pose.pose.orientation = imu.orientation
            node.pose.publish(pose)
            if node.truth:
                node.truth.publish(j.header.stamp)
            now = time.monotonic()
            if last_publish is not None:
                publish_gaps.append((now - last_publish) * 1000)
            last_publish = now
            if len(publish_gaps) == 250:
                gaps = sorted(publish_gaps)
                print(f'ISAAC_STATE_TIMING samples={len(gaps)} mean_ms={sum(gaps)/len(gaps):.2f} '
                      f'p95_ms={gaps[math.ceil(.95*len(gaps))-1]:.2f} max_ms={gaps[-1]:.2f} '
                      f'over_100ms={sum(g > 100 for g in gaps)}', flush=True)
                publish_gaps.clear()
        if cameras_enabled:
            try:
                for camera in cameras.values():
                    camera.update(dt)
            except Exception as exc:
                print(f'CAMERA_ERROR disabling capture; simulation continues: {exc}', flush=True)
                stream.close()
                stream = None
                cameras_enabled = False
        frame_due = cameras_enabled and count * dt + 1e-9 >= next_camera_sim_time
        gui_due = not args.headless and not cameras_enabled and count % gui_interval_steps == 0
        if frame_due or gui_due:
            if viewport is not None:
                viewport.update(sim, robot, (count + 1) * dt)
            frame_stamp = node.get_clock().now().to_msg() if frame_due else None
            try:
                render_started = time.monotonic()
                sim.render()
                render_seconds = time.monotonic() - render_started
                if frame_due and render_seconds > 0.05 and time.monotonic() - last_slow_render > 1.0:
                    print(f'CAMERA_SLOW_RENDER ms={render_seconds * 1000:.1f}', flush=True)
                    last_slow_render = time.monotonic()
                if frame_due:
                    next_camera_sim_time += 1.0 / fps
                    stream.capture(frame_stamp, render_seconds)
            except Exception as exc:
                if not frame_due:
                    raise
                print(f'CAMERA_ERROR disabling capture; simulation continues: {exc}', flush=True)
                stream.close()
                stream = None
                cameras_enabled = False
        count += 1
        next_tick += dt
        remaining = next_tick - time.monotonic()
        if remaining > 0:
            time.sleep(remaining)
        elif remaining < -0.1:
            # Allow short render overruns to be recovered on following physics
            # steps; bound catch-up after a prolonged stall.
            resumed_tick = time.monotonic() - 0.1
            if navigation is not None:
                navigation.skip_backlog(resumed_tick - next_tick)
            next_tick = resumed_tick
    print(f'ISAAC_EXIT steps={count}', flush=True)
    if stream: stream.close()
    node.destroy_node(); print("ISAAC_NODE_CLOSED", flush=True)
    rclpy.shutdown(); print("ISAAC_ROS_CLOSED", flush=True)
except BaseException:
    import traceback
    traceback.print_exc()
    raise
finally:
    if navigation is not None:
        navigation.close()
    if viewport is not None:
        viewport.close()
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
