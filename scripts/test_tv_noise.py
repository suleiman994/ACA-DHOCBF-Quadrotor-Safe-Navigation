"""Tests actual measurement injection and KF assumed R. No Gazebo required."""
import numpy as np
from estimated_state import Fusion as Base
from estimated_tv_state import Fusion, position_noise
for t,s in [(0,.01),(19.999,.01),(20,.05),(29.999,.05),(30,.01)]:
    assert position_noise(t,'unknown')==(s,.01)
    assert position_noise(t,'known')==(s,s)
    assert position_noise(t,'nominal')==(.01,.01)
p=np.array([-3.5,-1.5,.227]);v=np.zeros(3);q=[0,0,0,1]
a=Base(42); b=Fusion(42,'nominal'); u=Fusion(42,'unknown'); k=Fusion(42,'known')
records=[]
for i in range(10001):
    t=i*.004
    for f in (a,b,u,k):
        f.imu(t,v,[0,0,9.81],q)
        if i%10==0:f.nav(t,p,v)
    if i==500:
        for f in (a,b,u,k):f.stationary_initialize()
    assert np.array_equal(a.s,b.s) and np.array_equal(a.P,b.P)
    assert np.array_equal(a.rot.as_quat(),b.rot.as_quat())
    if i%10==0:
        assert u.last_noise['added_noise']==k.last_noise['added_noise']
        if t>2:records.append((t,*u.last_noise['added_noise'][:3],u.nis[-1],k.nis[-1]))
r=np.array(records);high=(r[:,0]>=20)&(r[:,0]<30);low=(r[:,0]>=5)&(r[:,0]<20)
for mask,target in [(low,.01),(high,.05)]:
    std=np.std(r[mask,1:4],axis=0)
    assert np.all(abs(std/target-1)<.25)
    print('Injected position STD:',std,'target:',target)
print('Synthetic mean NIS high: unknown R',r[high,4].mean(),'known R',r[high,5].mean())
assert r[high,4].mean()>r[high,5].mean()*3
print('PASS exact nominal KF equivalence, schedule boundaries, paired noise, NIS mismatch response')
