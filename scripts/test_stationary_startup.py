"""Synthetic tests of the new startup gate, not a Gazebo validation."""
import numpy as np
from estimated_state import Fusion
p=np.array([-3.5,-1.5,.227]);q=[0,0,0,1]
for moving in (False,True):
    f=Fusion(42)
    for k in range(501):
        t=k*.004;acc=[0,0,9.81+(.1 if k>100 else 0)]
        f.imu(t,[0,0,0],acc,q)
        if k%10==0:f.nav(t,p+([0,0,.3*t] if moving else [0,0,0]),[0,0,.3] if moving else [0,0,0])
    f.s[2]-=.12;f.s[5]=5.;f.s[8]=2.;f.nis.append(3000.)
    try:stats=f.stationary_initialize()
    except RuntimeError:
        assert moving;print('PASS moving-state rejection')
    else:
        assert not moving;assert np.linalg.norm(f.s[:3]-p)<.015;assert np.linalg.norm(f.s[3:6])==0;assert abs(f.s[8]-.1)<.002;assert np.linalg.eigvalsh(f.P).min()>0;assert not f.nis;print('PASS stationary initialization; position error m',np.linalg.norm(f.s[:3]-p))
