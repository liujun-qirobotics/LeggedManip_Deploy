"""Add independent PiPER fingers to the fixed-finger training USD at runtime."""
from pxr import Gf, UsdGeom, UsdPhysics, UsdShade


def add_fingers(stage, root='/World/Robot'):
    link = stage.GetPrimAtPath(root + '/link6')
    if not link:
        raise RuntimeError('PiPER link6 not found')
    visual = stage.GetPrimAtPath(root + '/link6/visuals')
    collision = stage.GetPrimAtPath(root + '/link6/collisions')
    visual.SetInstanceable(False)
    collision.SetInstanceable(False)
    cache = UsdGeom.XformCache()
    root_world = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(root))
    link_world = cache.GetLocalToWorldTransform(link)
    for index, source in enumerate(('link7', 'link8'), 1):
        source_prim = stage.GetPrimAtPath(f'{root}/link6/visuals/{source}')
        mesh_path = f'{root}/link6/visuals/{source}/node_STL_BINARY_/mesh'
        source_mesh = UsdGeom.Mesh(stage.GetPrimAtPath(mesh_path))
        if not source_prim or not source_mesh:
            raise RuntimeError(f'finger mesh missing: {mesh_path}')
        transform = UsdGeom.Xformable(source_prim).GetLocalTransformation()
        body_matrix = transform * link_world * root_world.GetInverse()
        pos = body_matrix.ExtractTranslation()
        rot = body_matrix.ExtractRotationQuat()
        rel_rot = transform.ExtractRotationQuat()
        body = UsdGeom.Xform.Define(stage, f'{root}/finger{index}')
        body.AddTranslateOp().Set(pos)
        body.AddOrientOp().Set(Gf.Quatf(rot))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(0.025)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(7.74531e-5, 7.36783e-5, 5.0886e-6))
        mesh = UsdGeom.Mesh.Define(stage, f'{root}/finger{index}/mesh')
        mesh.CreatePointsAttr(source_mesh.GetPointsAttr().Get())
        mesh.CreateFaceVertexCountsAttr(source_mesh.GetFaceVertexCountsAttr().Get())
        mesh.CreateFaceVertexIndicesAttr(source_mesh.GetFaceVertexIndicesAttr().Get())
        mesh.CreateSubdivisionSchemeAttr('none')
        # The new moving mesh is outside link6 and cannot inherit its visual binding.
        material, _ = UsdShade.MaterialBindingAPI(source_mesh.GetPrim()).ComputeBoundMaterial()
        if material:
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexHull')
        source_prim.SetActive(False)
        old_collision = stage.GetPrimAtPath(f'{root}/link6/collisions/{source}')
        if old_collision: old_collision.SetActive(False)
        joint = UsdPhysics.PrismaticJoint.Define(stage, f'{root}/joints/finger_joint{index}')
        joint.CreateBody0Rel().SetTargets([link.GetPath()])
        joint.CreateBody1Rel().SetTargets([body.GetPath()])
        joint.CreateLocalPos0Attr(Gf.Vec3f(transform.ExtractTranslation()))
        # Mirrored meshes open along local +Z on both fingers. Reverse both
        # joint frames on finger 2 so negative travel opens it without rotating the mesh.
        frame = Gf.Quatf(1) if index == 1 else Gf.Quatf(0, 1, 0, 0)
        joint.CreateLocalRot0Attr(Gf.Quatf(rel_rot) * frame)
        joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        joint.CreateLocalRot1Attr(frame)
        joint.CreateAxisAttr('Z')
        joint.CreateLowerLimitAttr(0.0 if index == 1 else -.042)
        joint.CreateUpperLimitAttr(.042 if index == 1 else 0.0)
