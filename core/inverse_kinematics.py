import numpy as np
from scipy.optimize import least_squares
from .forward_kinematics import fk,angles
from .jacobian import jacobian


def solve(target,seed,enabled,bounds,starts=10,tol=1e-4):
    target=np.asarray(target,float)
    q=angles(seed).copy()
    mask=np.asarray(enabled,bool)
    lo,hi=np.asarray(bounds,float)
    if target.shape!=(3,) or not np.isfinite(target).all() or np.any(lo>=hi) or np.any(q<lo) or np.any(q>hi):
        raise ValueError("目标或实验角域无效")
    def expand(x):
        joint=q.copy()
        joint[mask]=x
        return joint
    def residual(x):
        return fk(expand(x))[:3,3]-target
    best=float(np.linalg.norm(residual(q[mask])))
    solutions=[]
    if not mask.any():
        return ([q] if best<=tol else []),best
    rng=np.random.default_rng(19)
    guesses=[q[mask],*rng.uniform(lo[mask],hi[mask],size=(starts-1,mask.sum()))]
    for x in guesses:
        result=least_squares(residual,x,jac=lambda x:jacobian(expand(x))[:3,mask],bounds=(lo[mask],hi[mask]),max_nfev=240,gtol=1e-12)
        e=np.linalg.norm(result.fun)
        best=min(best,e)
        candidate=expand(result.x)
        if e<=tol and not any(np.max(abs(np.angle(np.exp(1j*(candidate-s)))))<1e-4 for s in solutions):
            solutions.append(candidate)
    return solutions,best

