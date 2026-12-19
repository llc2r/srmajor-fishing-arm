"""Offline screening of selected nonadjacent links. No serial access."""
import pinocchio as p, numpy as np
from arm import SDK
from functools import lru_cache

@lru_cache(maxsize=1)
def geometry():
    u=str(next(SDK.rglob('*follower.urdf')))
    m=p.buildModelFromUrdf(u)
    g=p.buildGeomFromUrdf(m,u,p.GeometryType.COLLISION,package_dirs=[str(SDK)])
    names=[x.name[:-2] for x in g.geometryObjects]
    if not {'link2','link5'}.issubset(names):
        raise ValueError('缺少连杆模型')
    for i,a in enumerate(g.geometryObjects):
        for j,b in enumerate(g.geometryObjects):
            if a.parentJoint<=2 and b.parentJoint>=3 and b.parentJoint-a.parentJoint>1:
                g.addCollisionPair(p.CollisionPair(i,j))
    return m,g,names,m.createData(),g.createData()

def gap(q):
    m,g,names,d,gd=geometry()
    p.computeDistances(m,d,g,gd,np.asarray(q[:6],dtype=float))
    return min((r.min_distance*1000,names[c.first],names[c.second]) for c,r in zip(g.collisionPairs,gd.distanceResults))

def screen(q,end):
    result=min(gap(v) for v in np.linspace(q[:6],end[:6],11))
    mm,a,b=result
    if not np.isfinite(mm) or mm<1:
        raise ValueError(f'{a} 与 {b} 模型间隙 {mm:.3f} mm，低于本次调试预留的 1 mm，未发令。请核查腕部与下臂间隙')
    return mm

if __name__=='__main__':
    for angle in [0,.0057,.01,.02,.03,.04]:
        q=[-1.47718,-.00126,angle,-.00565,-.04398,.03393]
        mm,a,b=gap(q)
        print(f'J3 {angle:.4f} rad   {a} / {b}   {mm:.3f} mm')
