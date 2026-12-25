"""Physics-only observations. No commands or updates to the control interfaces."""
import json
import math

from std_msgs.msg import String

from geometry_msgs.msg import Pose, PoseArray
from isaacsim.core.simulation_manager import SimulationManager
from pxr import UsdGeom, UsdPhysics

APPLE = '/World/Objects/Apple_01'
BODIES = ('link0', 'link6', 'finger1', 'finger2')


def create_truth(node, stage, robot):
    if not stage.GetPrimAtPath(APPLE):
        return None
    try:
        sphere = UsdGeom.Sphere.Get(stage, APPLE+'/Collision')
        scale = UsdGeom.Xformable(sphere.GetPrim()).ComputeLocalToWorldTransform(0).ExtractRotationMatrix()
        radii = [sphere.GetRadiusAttr().Get()*row.GetLength() for row in scale]
        if not all(math.isclose(r, .026, abs_tol=1e-6) for r in radii):
            raise ValueError(f'unexpected apple radii {radii}')
        if not stage.GetPrimAtPath(APPLE).HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError('apple has no rigid body')
        return GraspTruth(node, robot, stage)
    except Exception as exc:
        node.get_logger().warning(f'Grasp diagnostics disabled: {exc}')
        return None


class GraspTruth:
    def __init__(self, node, robot, stage):
        self.node = node
        self.robot = robot
        self.ids = [robot.body_names.index(name) for name in BODIES]
        self.apple = SimulationManager.get_physics_sim_view().create_rigid_body_view(APPLE)
        if self.apple.count != 1:
            raise ValueError('expected exactly one Apple_01')
        self.views = {'Apple_01': self.apple}
        for name in ('Banana_01', 'Can_01'):
            path = '/World/Objects/' + name
            obj = stage.GetPrimAtPath(path)
            if obj and obj.HasAPI(UsdPhysics.RigidBodyAPI):
                view = SimulationManager.get_physics_sim_view().create_rigid_body_view(path)
                if view.count == 1:
                    self.views[name] = view
        self.objects = node.create_publisher(String, 'isaac/object_positions', 5)
        self.next_report_ns = 0
        self.stream = node.create_publisher(PoseArray, 'isaac/grasp_truth', 5)
        self.snapshot = node.create_publisher(PoseArray, 'isaac/grasp_preclose', 5)
        self.disabled = False

    def publish(self, stamp, closing=False):
        pub = self.snapshot if closing else self.stream
        now = stamp.sec*10**9 + stamp.nanosec
        if self.views and self.objects.get_subscription_count() and (closing or now >= self.next_report_ns):
            self.next_report_ns = now + 200_000_000
            try:
                positions = {name: view.get_transforms()[0, :3].tolist()
                             for name, view in self.views.items()}
                self.objects.publish(String(data=json.dumps(positions)))
            except Exception as exc:
                self.node.get_logger().warning(f'Object diagnostics stopped: {exc}')
                self.views.clear()
        if self.disabled or not pub.get_subscription_count():
            return
        try:
            msg = PoseArray()
            msg.header.stamp = stamp
            msg.header.frame_id = 'world'
            # PhysX transforms use xyzw. Isaac Lab body_link_pose_w uses wxyz.
            apple = self.apple.get_transforms()[0].tolist()
            bodies = self.robot.data.body_link_pose_w[0, self.ids].tolist()
            for row in [apple, *[v[:3]+v[4:7]+[v[3]] for v in bodies]]:
                p = Pose()
                p.position.x, p.position.y, p.position.z = row[:3]
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = row[3:]
                msg.poses.append(p)
            pub.publish(msg)
        except Exception as exc:
            self.disabled = True
            self.node.get_logger().warning(f'Grasp diagnostics stopped: {exc}')
