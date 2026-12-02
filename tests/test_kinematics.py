import numpy as np
import pytest
from core import model
from core.forward_kinematics import chain,fk,rigid_chain
from core.inverse_kinematics import solve
from core.jacobian import jacobian,spectrum
from core.experiments import trajectory,workspace
from scipy.spatial.transform import Rotation

q=np.deg2rad([12,-23,34,11,-8])
bounds=np.tile([[-1.5],[1.5]],(1,5))
mask=np.array([1,1,1,0,0],bool)


@pytest.mark.parametrize("angles",[np.zeros(5),q,-q,*np.random.default_rng(7).uniform(-2,2,(8,5))])
def test_dh_vs_cad(angles):
    assert np.max(abs(chain(angles)-rigid_chain(angles)@model.home))<1e-8
    assert np.max(abs(fk(angles)-rigid_chain(angles)[-1]@model.tcp0))<1e-8


def test_jacobian():
    J=jacobian(q)
    for i,h in enumerate(np.eye(5)*1e-6):
        a,b=fk(q+h),fk(q-h)
        column=np.r_[(a[:3,3]-b[:3,3])/2e-6, Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()/2e-6]
        assert np.max(abs(column-J[:,i]))<1e-6


def test_inverse_and_bounds():
    seed=q.copy()
    seed[:3]=0
    target=fk(q)[:3,3]
    solutions,best=solve(target,seed,mask,bounds)
    assert solutions and best<1e-6
    for s in solutions:
        assert np.allclose(s[~mask],q[~mask]) and np.linalg.norm(fk(s)[:3,3]-target)<1e-4
    assert not solve([9999,0,0],q,mask,bounds,starts=2)[0]
    with pytest.raises(ValueError): solve(target,q+9,mask,bounds)
    with pytest.raises(ValueError): fk([np.nan]*5)


@pytest.mark.parametrize("kind",["五次","三次","直线"])
def test_trajectory(kind):
    t,path=trajectory([q,-q,q/2],3,12,kind)
    assert np.all(np.diff(t)>0) and np.allclose(path[[0,6,-1]],[q,-q,q/2])
    assert t[-1]==3


def test_locked_workspace():
    _,p,_=workspace(q,np.zeros(5,bool),bounds,12)
    assert np.allclose(p,fk(q)[:3,3])
    assert spectrum(np.array([[0,0],[1,1]]))[0]==1

