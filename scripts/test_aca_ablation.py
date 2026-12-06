"""Numerical checks of variants, not a Gazebo safety certification."""
import numpy as np
from estimated_aca import ACAFilter, position_allowance, Allowance
from estimated_filter import Filter
from full_model import Plant, design
from static_world import CONTROL
from estimated_geometry import SurfaceMap
from test_aca import main as test_original
C=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045)
def main():
    test_original()
    p=Plant();K,P,r=design(p);cov=np.eye(9)*.003**2;nom=np.zeros(3);x=p.init([0,0,1.]);prev=x[:3];tracks=np.empty((0,13));m=SurfaceMap();m.add([[1,0],[1,1]])
    modes={'cov_only':'full_nlp','nis_only':'full_nlp','aca_no_recovery':'tightened','aca_no_nlp':'full','aca_dhocbf':'full_nlp'}
    for mode,inner in modes.items():
        a=ACAFilter(p,K,P,r,C,mode);a.map=m;assert a.mode==inner
        z=position_allowance(cov,[24.]*25,p.com,mode)
        if mode=='cov_only': assert z.beta==1 and z.radius<.015
        elif mode=='nis_only': assert z.beta==2 and z.radius==.03
        else: assert z.beta==2 and z.radius>.015
        a.set_allowances(z,z);path=a.roll(x,nom,False);assert np.isfinite(a.residuals(path,prev,tracks,True)).all()
        if mode in ('aca_no_recovery','aca_no_nlp','aca_dhocbf'):
            z=position_allowance(cov,[6.]*25,p.com,mode);a.set_allowances(z,z)
            a.goal=None
            ref,di,backup=a.choose(x,prev,nom,False,tracks,mode,False,C['floor_free_flight_com_z_m'])
            assert not backup and a.optimization_attempts==0
            if mode=='aca_no_recovery':assert a.last_horizon is None and not a.backup_sequence
            else:assert a.last_horizon is not None
        print('PASS:',mode,'internal policy:',inner)
if __name__=='__main__':main()
