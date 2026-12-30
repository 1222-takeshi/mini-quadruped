#!/usr/bin/env python3
"""Mechanism check for docs/RL_EVAL_GAP.md (clipping of sampled actions). Usage: python rl/eval_gap_mech.py RUN_DIR. Simulation only."""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.environ.setdefault("MUJOCO_GL","egl")
import numpy as np, torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
from rl.quadruped_env import QuadrupedEnv
R=sys.argv[1].rstrip("/")+"/"
m=PPO.load(R+"final.zip",device="cpu"); n=VecNormalize.load(R+"final_vecnorm.pkl",DummyVecEnv([QuadrupedEnv])); n.training=False
std=m.policy.log_std.detach().exp().numpy()
env=QuadrupedEnv(); rng=np.random.default_rng(0)
means=[];clipmean=[];sat=[]
def mean_action(o):
    t=torch.as_tensor(n.normalize_obs(o[None,:]),dtype=torch.float32)
    with torch.no_grad(): return m.policy.get_distribution(t).distribution.mean.numpy()[0]
# (a) pre-clip mean stats along stochastic rollouts
for k in range(5):
    o,_=env.reset(seed=1000+k)
    for _ in range(500):
        mu=mean_action(o); means.append(mu)
        a=mu+std*rng.standard_normal(8)
        o,r,te,tr,_=env.step(np.clip(a,-1,1))
        if te or tr: break
means=np.array(means)
print("steps",len(means),"std",std.round(2))
print("mean|mu|",np.abs(means).mean().round(3),"frac |mu|>1",(np.abs(means)>1).mean().round(3),"per-dim mean|mu|",np.abs(means).mean(0).round(2))
# (b) E[clip(mu+sigma z)] vs clip(mu) for the observed mu
z=rng.standard_normal((200,)+means.shape)
ec=np.clip(means[None]+std*z,-1,1).mean(0)
print("mean |E[clip(mu+noise)] - clip(mu)|",np.abs(ec-np.clip(means,-1,1)).mean().round(3))
# (c) deterministic-mean policy replaced by expected clipped action
def run(f):
    f_=[];st=[]
    for k in range(20):
        o,_=env.reset(seed=1000+k); fell=False
        for i in range(500):
            o,r,te,tr,_=env.step(f(o)); fell|=te
            if te or tr: break
        f_.append(fell);st.append(i+1)
    return sum(f_),np.mean(st)
def expclip(o):
    mu=mean_action(o); zz=rng.standard_normal((64,8))
    return np.clip(mu+std*zz,-1,1).mean(0)
print("det (clip(mu))",run(lambda o:np.clip(mean_action(o),-1,1)))
print("E[clip(mu+noise)] as deterministic action",run(expclip))
