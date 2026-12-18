"""Offline USD regression: signed joint positions must open the actual jaw meshes."""
from pathlib import Path
import sys
from pxr import Gf, Usd, UsdGeom, UsdPhysics

repo = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(repo / 'simulator/isaac'))
from gripper_model import add_fingers

stage = Usd.Stage.CreateInMemory()
robot = stage.DefinePrim('/World/Robot', 'Xform')
robot.GetReferences().AddReference(str(repo / 'simulator/scene/robot/go2_piper/configuration/go2_piper_appearance.usda'))
add_fingers(stage)
for travel in (0., .015, .030, .042):
    edges = []
    for i, q in enumerate((travel, -travel), 1):
        joint = UsdPhysics.PrismaticJoint.Get(stage, f'/World/Robot/joints/finger_joint{i}')
        assert joint.GetLowerLimitAttr().Get() - 1e-8 <= q <= joint.GetUpperLimitAttr().Get() + 1e-8
        base = joint.GetLocalRot0Attr().Get()
        child = joint.GetLocalRot1Attr().Get()
        axis = Gf.Vec3f.Axis('XYZ'.index(joint.GetAxisAttr().Get()))
        origin = joint.GetLocalPos0Attr().Get() + base.Transform(axis * q)
        points = UsdGeom.Mesh.Get(stage, f'/World/Robot/finger{i}/mesh').GetPointsAttr().Get()
        rotation = base * child.GetInverse()
        edge = max if i == 1 else min
        edges.append(edge((origin + rotation.Transform(p))[1] for p in points))
    print('travel %.1f mm, inner edges %.3f / %.3f mm, gap %.3f mm' %
          (travel*1000, edges[0]*1000, edges[1]*1000, (edges[1]-edges[0])*1000))
    assert abs(edges[0]+travel) < 1e-6 and abs(edges[1]-travel) < 1e-6
