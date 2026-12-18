"""Check that the course fruits are physical rigid bodies supported by the floor."""
import os
import sys
import threading
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
from isaaclab.app import AppLauncher
app=AppLauncher(headless=True).app
try:
    import omni.usd
    from pxr import UsdPhysics, UsdGeom
    import yaml
    import isaaclab.sim as sim_utils
    from isaaclab.assets import RigidObject, RigidObjectCfg
    scene=ROOT/'simulator/scene/simple_course.usda'
    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError('failed to open course')
    stage=omni.usd.get_context().get_stage()
    for name in ('Floor','WallNorth','WallSouth','WallEast','WallWest','Step1','Step2','Ramp','ObstacleBox'):
        prim=stage.GetPrimAtPath('/World/Course/'+name)
        assert prim and prim.HasAPI(UsdPhysics.CollisionAPI), f'missing collision: {name}'
    with open(ROOT/'simulator/config/isaac.yaml', encoding='utf-8') as stream:
        config=yaml.safe_load(stream)
    spawn=UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/Spawn')).ExtractTranslation()
    assert all(abs(spawn[i]-config['spawn_xyz'][i])<1e-4 for i in (0,1))
    assert abs(spawn[2]-config['ground_height'])<1e-4
    assert abs(config['spawn_xyz'][2]-config['ground_height']-.35)<1e-4
    paths=['/World/Course/Apple', '/World/Course/Banana', '/World/Course/Can']
    for path in paths:
        prim=stage.GetPrimAtPath(path)
        assert prim and prim.HasAPI(UsdPhysics.RigidBodyAPI), f'not a rigid body: {path}'
    sim=sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=.005))
    objects=[RigidObject(RigidObjectCfg(prim_path=path, spawn=None)) for path in paths]
    sim.reset()
    initial=[float(obj.data.root_pos_w[0,2]) for obj in objects]
    for _ in range(300):
        sim.step(render=False)
        for obj in objects: obj.update(.005)
    final=[float(obj.data.root_pos_w[0,2]) for obj in objects]
    ground=-1.42953968
    for path, before, after in zip(paths, initial, final):
        assert after < before-.02, f'{path} did not fall: {before} -> {after}'
        assert ground < after < ground+.12, f'{path} not supported by floor: {after}'
    print('SCENE_OBJECT_PHYSICS_PASS', list(zip(paths,initial,final)), flush=True)
finally:
    code=1 if sys.exc_info()[0] is not None else 0
    watchdog=threading.Timer(5.0,lambda:os._exit(code))
    watchdog.daemon=True;watchdog.start()
    app.close(wait_for_replicator=False)
    watchdog.cancel()
