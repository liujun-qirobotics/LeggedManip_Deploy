"""GUI-only camera tracking. Keyboard callbacks never touch physics or USD."""
import math

from omni.kit.viewport.utility import get_active_viewport
from pxr import Gf, Sdf, Usd, UsdGeom


class ViewportFollow:
    def __init__(self, cfg):
        import carb.input
        import omni.appwindow

        self.default_mode = cfg.get('mode', 'chase')
        if self.default_mode not in ('free', 'follow', 'chase'):
            raise ValueError('viewport.mode must be free, follow or chase')
        self.mode = self.default_mode
        self.distance = float(cfg.get('distance', 2.5))
        self.height = float(cfg.get('height', 1.3))
        self.side = float(cfg.get('lateral_offset', 0.0))
        self.target_height = float(cfg.get('target_height', 0.2))
        smooth = cfg.get('smoothing', {})
        self.smooth = smooth.get('enabled', True)
        self.xy_tau = float(smooth.get('position_tau', .15))
        self.z_tau = float(smooth.get('height_tau', .35))
        self.yaw_tau = float(smooth.get('yaw_tau', .25))
        if not all(map(math.isfinite, (self.distance, self.height, self.side, self.target_height,
                                       self.xy_tau, self.z_tau, self.yaw_tau))) or self.distance <= 0:
            raise ValueError('viewport requires finite parameters and positive distance')
        if min(self.xy_tau, self.z_tau, self.yaw_tau) < 0 or not isinstance(self.smooth, bool):
            raise ValueError('viewport smoothing requires boolean enabled and nonnegative time constants')
        self.anchor = None
        self.pending = None
        self.last_time = None
        self.camera_transform = None
        self.up = Gf.Vec3d(0, 0, 1)
        self.keyboard = omni.appwindow.get_default_app_window().get_keyboard()
        self.input = carb.input.acquire_input_interface()
        keys = carb.input.KeyboardInput
        self.keys = {keys.F1: 'free', keys.F2: 'follow', keys.F3: 'chase', keys.F4: 'reset'}
        self.press = carb.input.KeyboardEventType.KEY_PRESS
        self.subscription = self.input.subscribe_to_keyboard_events(self.keyboard, self.on_key)
        print(f'VIEWPORT mode={self.mode} F1=free F2=follow F3=chase F4=reset', flush=True)

    def close(self):
        self.input.unsubscribe_to_keyboard_events(self.keyboard, self.subscription)

    def _track(self, eye, target):
        if self.camera_transform is None:
            viewport = get_active_viewport()
            if viewport is None:
                return
            # Only edit Kit's root-level perspective camera, never a robot sensor.
            stage = viewport.stage
            prim = stage.GetPrimAtPath('/OmniverseKit_Persp')
            if not prim:
                return
            self.stage = stage
            self.layer = stage.GetSessionLayer()
            with Usd.EditContext(stage, self.layer):
                self.camera_transform = UsdGeom.Xformable(prim).MakeMatrixXform()
                # The orbit pivot stays at a constant camera-local distance.
                pivot = prim.CreateAttribute('omni:kit:centerOfInterest', Sdf.ValueTypeNames.Vector3d,
                                             True, Sdf.VariabilityUniform)
                pivot.Set(Gf.Vec3d(0, 0, -math.dist(eye, target)))
        world = Gf.Matrix4d(1).SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), self.up).GetInverse()
        with Usd.EditContext(self.stage, self.layer):
            self.camera_transform.Set(world)

    def on_key(self, event, *args):
        if event.input not in self.keys:
            return True
        if event.type == self.press:
            self.pending = self.keys[event.input]
        return False

    def update(self, sim, robot, sim_time):
        if self.pending:
            self.mode = self.default_mode if self.pending == 'reset' else self.pending
            # Free navigation may have changed the camera's transform ops and pivot.
            if self.mode == 'free':
                self.camera_transform = None
            if self.mode != 'free' or self.pending == 'reset':
                self.anchor = None
            self.pending = None
            print(f'VIEWPORT mode={self.mode}', flush=True)
        # In free mode set the initial view only once, then leave mouse navigation alone.
        if self.mode == 'free' and self.anchor is not None:
            return
        x, y, z = robot.data.root_pos_w[0].tolist()
        if self.mode == 'free':
            sim.set_camera_view([x-3, y-3, z+2], [x, y, z])
            self.anchor = (x, y, z)
            return
        w, qx, qy, qz = robot.data.root_quat_w[0].tolist()
        yaw = math.atan2(2*(w*qz + qx*qy), 1-2*(qy*qy + qz*qz))
        if self.smooth and self.anchor is not None:
            elapsed = max(0., sim_time - self.last_time)

            def gain(tau):
                return -math.expm1(-elapsed/tau) if tau else 1.

            px, py, pz = self.anchor
            a = gain(self.xy_tau)
            x, y = px + a*(x-px), py + a*(y-py)
            z = pz + gain(self.z_tau)*(z-pz)
            yaw = self.yaw + gain(self.yaw_tau)*math.remainder(yaw-self.yaw, math.tau)
        self.anchor = (x, y, z)
        self.yaw = yaw
        self.last_time = sim_time
        c, s = math.cos(yaw), math.sin(yaw)
        # Reflect the camera across the body lateral axis, keeping left offset.
        longitudinal = self.distance if self.mode == 'follow' else -self.distance
        eye = [x+longitudinal*c-self.side*s, y+longitudinal*s+self.side*c, z+self.height]
        self._track(eye, [x, y, z+self.target_height])
