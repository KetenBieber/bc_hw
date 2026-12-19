"""Headless fixed-base PhysX comparison. Pass the balancecar_gym checkout."""
import sys
import json
from pathlib import Path
from isaacgym import gymapi
import torch
import numpy as np
from analyse import load, ROOT

repo = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(repo/'legged_gym/envs/balancecar'))
from bench_reference import BenchReference, VELOCITY_P

gym = gymapi.acquire_gym()
params = gymapi.SimParams()
params.dt = .005
params.substeps = 1
params.up_axis = gymapi.UP_AXIS_Z
params.gravity = gymapi.Vec3(0, 0, -9.81)
params.physx.use_gpu = False
params.physx.num_threads = 2
params.physx.solver_type = 1
params.physx.num_position_iterations = 4
params.physx.num_velocity_iterations = 0
sim = gym.create_sim(0, -1, gymapi.SIM_PHYSX, params)
if sim is None:
    raise RuntimeError("PhysX unavailable")
opt = gymapi.AssetOptions()
opt.fix_base_link = True
opt.default_dof_drive_mode = int(gymapi.DOF_MODE_EFFORT)
asset = gym.load_asset(sim, str(repo/'resources/robot/balancecar/urdf'), 'balancecar_ref.urdf', opt)
model = json.loads((ROOT/'model.json').read_text())
assert gym.get_asset_dof_names(asset) == list(model)
p = torch.tensor([item['velocity_p'] for item in model.values()])
assert np.allclose(p.numpy(), list(VELOCITY_P.values()))
cases = [(k,u,w) for k,_,u,w,_,_ in load() if int(k.split('_')[1]) in [5,6]]
actors = []
for variant in ('old', 'fit'):
    for key, u, w in cases:
        env = gym.create_env(sim, gymapi.Vec3(-1,-1,-1), gymapi.Vec3(1,1,1), 4)
        h = gym.create_actor(env, asset, gymapi.Transform(), key, len(actors), 1)
        props = gym.get_actor_dof_properties(env,h)
        props['driveMode'].fill(gymapi.DOF_MODE_EFFORT)
        props['stiffness'].fill(0)
        props['damping'].fill(0)
        if variant == 'fit':
            props['friction'].fill(0)
        gym.set_actor_dof_properties(env,h,props)
        actors.append((env,h))
gym.prepare_sim(sim)
n = len(cases)
v = torch.zeros(2*n,2)
ref = BenchReference(v[:n], params.dt)
rpm = np.pi/30
data = []
velocity = []
for i in range(600):
    cmd = torch.tensor([u[i]*rpm for _,u,_ in cases],dtype=torch.float32)[:,None].expand(n,2)
    torque = torch.cat((.0115*(cmd-v[:n]), p*(ref.update(cmd)-v[n:]))).clamp(-.441,.441)
    for j,(env,h) in enumerate(actors):
        gym.apply_actor_dof_efforts(env,h,torque[j].numpy())
    gym.simulate(sim)
    gym.fetch_results(sim,True)
    states = [gym.get_actor_dof_states(env,h,gymapi.STATE_ALL) for env,h in actors]
    v[:] = torch.from_numpy(np.stack([s['vel'] for s in states]))
    velocity.append(v.numpy().copy())
    data.append(np.stack([s['pos'] for s in states]))
gym.destroy_sim(sim)
# Continuous joints in this Gym build wrap from +2pi to -2pi.
dx = np.diff(np.array(data,dtype=float),axis=0)
dx -= np.round(dx/(4*np.pi))*(4*np.pi)
assert np.max(abs(dx)) < .21
x = np.concatenate([np.zeros_like(dx[:1]), dx.cumsum(axis=0)])
speed = (x[4:]-x[:-4])/.02/rpm
assert cases[3][0] == 'ff_6_1'
np.savetxt(ROOT/'gym_forward.csv', np.column_stack([speed[35:595,3], speed[35:595,3+n]]),
           delimiter=',', header='old_left,old_right,fit_left,fit_right', comments='', fmt='%.5f')
for j,(key,_,w) in enumerate(cases):
    print(key, 'baseline / fitted MAE rpm',
          *(abs(speed[35:595,k]-w[40:600]).mean(0).round(2) for k in [j,j+n]))
    if not np.all(np.isfinite(speed)):
        raise RuntimeError('invalid simulation')
    print('step-to-step velocity RMS change rpm', *(np.sqrt(np.mean(np.diff(np.array(velocity)[40:,k],axis=0)**2,axis=0)).round(2)/rpm for k in [j,j+n]))
