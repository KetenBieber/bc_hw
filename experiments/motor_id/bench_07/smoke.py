import isaacgym
import torch
from legged_gym.envs import task_registry
from legged_gym.utils import get_args
args = get_args()
cfg, train = task_registry.get_cfgs(name=args.task)
cfg.env.num_envs=2
assert task_registry.get_cfgs(name='balancecar')[0].control.action_scale==38.327
env, _ = task_registry.make_env(name=args.task,args=args,env_cfg=cfg)
print('bench',env.p_gains,env.d_gains)
env.reset()
assert hasattr(env, "bench_ref")
a=torch.tensor([[.1,.02],[.2,0.]],device=env.device)
for i in range(4):
    env.step(a)
    assert torch.isfinite(env.dof_vel).all()
print('vel',env.dof_vel)
env.reset_idx(torch.tensor([0], device=env.device))
assert not env.bench_ref.history[:,0].any()
assert not env.bench_ref.ref[0].any()
assert env.bench_ref.history[:,1].any()
print('bench smoke OK')
