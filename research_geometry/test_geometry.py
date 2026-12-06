import json
import numpy as np
from geometry_barrier import *

def main():
    rng=np.random.default_rng(42);results={}
    scene=ObstacleCover((-5,-4),(5,4),[Circle((0,0),.24),Circle((2,1),.50),Box((-2,-1),(-1.8,2)),Polygon([(1,-2),(2,-2),(2,-1.8),(1.3,-1.8),(1.3,-1),(1,-1)])])
    # Same barrier code, arbitrary object shapes and radii.
    assert abs(barrier(scene,(.9,0))-.26)<1e-12
    assert abs(barrier(scene,(2.95,1))-.05)<1e-12
    assert abs(barrier(scene,(-1.3,.6))-.10)<1e-12
    assert scene.objects[-1].distance((1.1,-1.3))==0
    assert scene.objects[-1].distance((1.7,-1.3))>.3
    results['mixed_geometry_exact_examples']='PASS'
    err=np.array([.01,.015,.025]);A=np.array([[0,1,0],[-.35,1,0],[.1225,-.7,1.]])
    for _ in range(2000):
        p=rng.uniform([-4,-3],[4,3],size=(3,2));e=rng.normal(size=(3,2));e=e/np.linalg.norm(e,axis=1)[:,None]*err[:,None]*rng.random(3)[:,None]
        lower=robust_residuals(scene,p,err);actual=A@np.array([barrier(scene,q) for q in p+e]);assert np.all(actual>=lower-1e-12)
    results['robust_residual_random_checks']=2000
    for _ in range(300):
        a,b=rng.uniform([-4,-3],[4,3],size=(2,2));bound=segment_lower(scene,a,b);actual=min(barrier(scene,a+t*(b-a)) for t in np.linspace(0,1,101));assert bound<=actual+1e-12
    results['segment_lower_random_checks']=300
    # Synthetic certified mask: only test oracle geometry used to make the mask.
    # No claim that a LiDAR ray or point cloud certifies an entire cell.
    res=.2;origin=np.array([-5.,-4.]);shape=(50,40)
    free=np.array([[scene.distance(origin+res*(np.array([i,j])+.5))>res/np.sqrt(2) for j in range(shape[1])] for i in range(shape[0])])
    oldfree=free.copy();oldfree[25:,:]=False;old=CertifiedGrid(origin,res,oldfree);new=CertifiedGrid(origin,res,free)
    assert new.extends(old) and not old.extends(new)
    for p in rng.uniform([-5,-4],[5,4],size=(500,2)):
        assert old.distance(p)<=new.distance(p)+1e-12 and new.distance(p)<=scene.distance(p)+1e-12
    results['certified_grid_subset_checks']=500
    assert segment_lower(scene,(-2.4,0),(-1.4,0))<0 # crosses wall
    assert np.all(terminal_history_lower(scene,(-3.5,-2.5),.015)>0)
    # Increasing h can reduce psi2 (negative current coefficient): do not swap
    # barrier versions in a stored witness solely because the free map expands.
    assert A[2]@np.array([1.,2.,1.])<A[2]@np.array([1.,1.,1.])
    results['fixed_map_history_requirement']='PASS'
    results['scope']='offline mathematical unit tests; synthetic certified masks; no Gazebo integration or new mission test'
    print(json.dumps(results,indent=2));open('geometry_test_results.json','w').write(json.dumps(results,indent=2)+'\n')
if __name__=='__main__':main()
