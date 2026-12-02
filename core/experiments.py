import numpy as np
from .forward_kinematics import fk
from .jacobian import jacobian,spectrum

CASES={"原始装配":[0,0,0,0,0],"肩肘联动":[20,-15,30,0,0],"腕部联动":[-25,18,-10,20,-15]}


def trajectory(nodes,duration,count,kind):
    nodes=np.asarray(nodes,float)
    if nodes.ndim!=2 or nodes.shape[1]!=5 or len(nodes)<2 or not np.isfinite(nodes).all() or duration<=0 or count<len(nodes):
        raise ValueError("轨迹至少需要两个五轴姿态，采样数须覆盖所有节点")
    intervals=np.full(len(nodes)-1,(count-1)//(len(nodes)-1))
    intervals[:(count-1)%len(intervals)]+=1
    times=[]; path=[]
    for i,size in enumerate(intervals):
        u=np.linspace(0,1,size+1)
        if i: u=u[1:]
        t=(i+u)*duration/len(intervals)
        if kind=="三次": s=u*u*(3-2*u)
        elif kind=="五次": s=u**3*(10-15*u+6*u*u)
        elif kind=="直线": s=u
        else: raise ValueError("未知插值方式")
        times.extend(t)
        path.extend(nodes[i]+s[:,None]*(nodes[i+1]-nodes[i]))
    return np.array(times),np.array(path)


def workspace(q,mask,bounds,n):
    rng=np.random.default_rng(42)
    low,high=bounds
    qs=rng.uniform(low,high,size=(n,5))
    qs[:,~mask]=q[~mask]
    coords=np.array([fk(a)[:3,3] for a in qs])
    metrics=[spectrum(jacobian(a)[:3,mask]) for a in qs]
    return qs,coords,np.array([[r,s[-1] if len(s) else 0,c] for r,s,c in metrics])

