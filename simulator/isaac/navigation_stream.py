"""Local one-way transport. Only the simulator accesses the live USD stage."""
import os
from pathlib import Path
import struct
import time

# step, acquisition time in ns, world position, wxyz, world linear and angular velocities.
SAMPLE = struct.Struct('<QQ13d')


def export_mesh(stage, directory, path):
    import numpy as np
    from pxr import UsdGeom
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsA(UsdGeom.Mesh):
        raise ValueError(f'Navigation requires a triangle mesh at {path}')
    mesh = UsdGeom.Mesh(prim)
    if not np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3):
        raise ValueError('Navigation mesh must be triangulated')
    transform = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim))
    points = np.asarray(mesh.GetPointsAttr().Get())
    world = points @ transform[:3, :3] + transform[3, :3]
    faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    if not len(faces) or faces.min() < 0 or faces.max() >= len(world) or not np.isfinite(world).all():
        raise ValueError('Invalid navigation mesh')
    np.save(directory / 'vertices.npy', world.astype(np.float32))
    np.save(directory / 'faces.npy', faces.astype(np.uint32))
    (directory / 'mesh.ready').touch()


class NavigationStream:
    def __init__(self, stage, cfg, dt):
        directory = Path(os.environ['LEGGED_SENSOR_DIR'])
        export_mesh(stage, directory, cfg['mesh'])
        deadline = time.monotonic() + 60
        while not (directory / 'reader.ready').exists():
            if time.monotonic() >= deadline:
                raise RuntimeError('Navigation startup timed out, see log/runtime/isaac/navigation.log')
            time.sleep(.05)
        self.fd = os.open(directory / 'samples', os.O_WRONLY | os.O_NONBLOCK)
        self.dt_ns = round(dt * 1e9)
        self.epoch = None
        self.scan_steps = round(1 / (dt * cfg['scan_hz']))
        self.pending_ns = 0
        self.dropped = 0

    def skip_backlog(self, seconds):
        # The scheduler has discarded this much wall time, not physics steps.
        self.pending_ns += round(seconds * 1e9)

    def update(self, data, step, ros_ns=None):
        if self.fd is None:
            return
        if self.epoch is None:
            self.epoch = (time.time_ns() if ros_ns is None else ros_ns) - step * self.dt_ns
        # Keep each sweep on a uniform grid. A stall appears as a real gap
        # between sweeps; no invented IMU samples or changed point offsets.
        if (step - 1) % self.scan_steps == 0:
            self.epoch += self.pending_ns
            self.pending_ns = 0
        packet = SAMPLE.pack(step, self.epoch + step * self.dt_ns,
                             *data.root_link_pos_w[0].tolist(), *data.root_link_quat_w[0].tolist(),
                             *data.root_link_lin_vel_w[0].tolist(), *data.root_link_ang_vel_w[0].tolist())
        try:
            os.write(self.fd, packet)  # packet fits PIPE_BUF, atomic or dropped
        except BlockingIOError:
            self.dropped += 1
            if self.dropped % 200 == 1:
                print(f'NAVIGATION samples dropped={self.dropped}', flush=True)
        except BrokenPipeError:
            self.close()
            print('NAVIGATION reader disconnected', flush=True)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
