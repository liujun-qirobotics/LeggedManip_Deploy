"""Offline F1-1205 horizontal ray test against the USD mesh, independent of RTX/PhysX."""
from pathlib import Path
import numpy as np
import yaml
from pxr import Usd, UsdGeom

root = Path(__file__).resolve().parents[2]
cfg = yaml.safe_load((root / 'simulator/config/isaac.yaml').read_text())
stage = Usd.Stage.Open(str(root / cfg['scene']))
prim = stage.GetPrimAtPath('/World/Building/mesh')
if not prim or not prim.IsA(UsdGeom.Mesh):
    raise ValueError('Expected the F1-1205 building mesh')
mesh = UsdGeom.Mesh(prim)
matrix = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim))
v = np.asarray(mesh.GetPointsAttr().Get()) @ matrix[:3, :3] + matrix[3, :3]
assert np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3)
faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
# Approximate upright body at spawn, heading +X. Probe a horizontal slice, not a sensor scan.
v -= [cfg['spawn_xyz'][0] + .1, cfg['spawn_xyz'][1], cfg['ground_height'] + .6]
above = v[:, 2][faces] > 0
tri = v[faces[above.any(1) & ~above.all(1)]]
a = tri[:, 0]
b = tri[:, 1] - a
c = tri[:, 2] - a
h = np.cross(-a, b)
numerator = np.sum(c * h, axis=1)
dist = []
for angle in np.deg2rad(np.arange(360)):
    direction = np.array([np.cos(angle), np.sin(angle), 0.])
    p = np.cross(direction, c)
    det = np.sum(b * p, axis=1)
    inv = np.divide(1., det, out=np.zeros_like(det), where=np.abs(det) > 1e-10)
    u = np.sum(-a * p, axis=1) * inv
    w = np.sum(direction * h, axis=1) * inv
    d = numerator * inv
    hits = d[(u >= 0) & (w >= 0) & (u+w <= 1) & (d > .5) & (d < 60)]
    if hits.size:
        dist.append(hits.min())
if not dist:
    raise ValueError('No returns at the nominal scan height')
print(f'{len(faces)} triangles, {len(dist)}/360 hits, min/median/max (m):', np.percentile(dist, [0,50,100]))
