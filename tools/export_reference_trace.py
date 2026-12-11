#!/usr/bin/env python3
"""Offline-only legacy WBC trace. Requires the training-side Python dependencies.

Uses original legacy helper functions and policy, with fixed commands and a
simulation-time warmup. Does not modify the training repository or drive hardware.
"""
import argparse
import importlib.util
import json
import sys
import types
from pathlib import Path

import mujoco
import numpy as np
import torch
import yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--training-root', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--steps', type=int, default=800)
    ap.add_argument('--scenario', choices=('fixed', 'vary-reset'), default='fixed')
    args = ap.parse_args()
    if args.steps < 4:
        ap.error('steps must be at least 4')
    root = args.training_root
    script = root / 'mujoco/deploy/deploy_mujoco/go2_piper/go2_piper.py'
    # Keyboard listener is irrelevant to the fixed-command, headless trace.
    dummy = types.ModuleType('deploy_mujoco.keyboard_controller')
    dummy.KeyboardController = object
    sys.modules['deploy_mujoco.keyboard_controller'] = dummy
    spec = importlib.util.spec_from_file_location('legacy_go2_piper', script)
    legacy = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(legacy)
    cfg = yaml.safe_load((script.parent / 'config_wbc.yaml').read_text())
    model = mujoco.MjModel.from_xml_path(str(root / 'mujoco/robots/go2_piper/scene.xml'))
    model.opt.timestep = cfg['simulation_dt']
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    torch.set_num_threads(1)
    policy = torch.jit.load(str(root / 'mujoco/deploy/policy/go2_piper/wbc/policy.pt'), map_location='cpu').eval()
    default = torch.tensor(cfg['default_angles'], dtype=torch.float32)
    scale = torch.tensor(cfg['action_scale'], dtype=torch.float32)
    kp = torch.tensor(cfg['kps'], dtype=torch.float32)
    kd = torch.tensor(cfg['kds'], dtype=torch.float32)
    action = torch.zeros(1, 18)
    target = default.clone()
    histories = [torch.zeros(1, n*3) for n in (3,3,18,18,18,3,7)]
    p = legacy.ISAAC_TO_MUJOCO
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w') as output, torch.no_grad():
        for step in range(args.steps):
            data.ctrl[:] = legacy.pd_control(target, torch.tensor(data.qpos[7:]), kp,
                                             torch.zeros_like(kd), torch.tensor(data.qvel[6:]), kd).numpy()
            mujoco.mj_step(model, data)
            if (step+1) % cfg['control_decimation']:
                continue
            q = torch.tensor(data.qpos[7:], dtype=torch.float32).unsqueeze(0)
            dq = torch.tensor(data.qvel[6:], dtype=torch.float32).unsqueeze(0) * cfg['joint_vel_scale']
            quat = torch.tensor(data.qpos[3:7], dtype=torch.float32)
            omega = torch.tensor(data.qvel[3:6], dtype=torch.float32).unsqueeze(0) * cfg['base_ang_vel_scale']
            tick = (step+1)//4
            reset = args.scenario == 'vary-reset' and tick == 100
            if reset:
                action.zero_()
                histories = [torch.zeros_like(h) for h in histories]
            # Fixed case matches the legacy keyboard initial values; varied case
            # exercises velocity, target pose, and explicit history reset.
            vel = torch.zeros(1, 3)
            pose = torch.tensor([[0.5,0.,0.45,1.,0.,0.,0.]], dtype=torch.float32)
            if args.scenario == 'vary-reset' and tick >= 30:
                vel[:] = torch.tensor([[0.15,-0.05,0.2]])
            if args.scenario == 'vary-reset' and tick >= 130:
                pose[:] = torch.tensor([[0.55,0.08,0.48,0.9800666,0.,0.1986693,0.]])
            if args.scenario == 'vary-reset' and tick >= 170:
                vel.zero_()
            rel = q-default
            values = [omega, legacy.get_gravity_orientation(quat).unsqueeze(0),
                      torch.cat([rel[:,:12][:,p],rel[:,12:]],dim=-1),
                      torch.cat([dq[:,:12][:,p],dq[:,12:]],dim=-1), action, vel, pose]
            for i, val in enumerate(values): histories[i] = legacy._roll_append(histories[i], val, val.shape[-1])
            obs = torch.cat(histories,dim=-1).float().clamp(-100.,100.)
            infer = data.time > 3.0  # legacy uses wall time; documented deterministic approximation
            raw = policy(obs) if infer else torch.zeros_like(action)
            action = raw.clamp(-20.,20.)
            mapped = torch.cat([action[:,:12][:,p],action[:,12:]],dim=-1)
            target = mapped*scale+default
            sample = {'tick': (step+1)//4, 'reset': reset, 'infer': infer, 'q': q[0].tolist(),
                      'dq': (dq[0]/cfg['joint_vel_scale']).tolist(), 'quat': quat.tolist(),
                      'gyro': (omega[0]/cfg['base_ang_vel_scale']).tolist(),
                      'velocity': vel[0].tolist(), 'pose': pose[0].tolist(), 'observation': obs[0].tolist(),
                      'raw_action': raw[0].tolist(), 'clipped_action': action[0].tolist(), 'target_raw': target[0].tolist()}
            output.write(json.dumps(sample, allow_nan=False)+'\n')
    print(f'{args.output}: {args.steps//4} ticks; Python MuJoCo {mujoco.__version__}; simulated-time warmup')

if __name__ == '__main__':
    main()
