import numpy as np
from .forward_kinematics import chain
from .model import offset


def jacobian(q):
    frames=chain(q)
    p=(frames[-1]@offset)[:3,3]
    z=frames[:-1,:3,2]
    return np.vstack((np.cross(z,p-frames[:-1,:3,3]).T,z.T))


def spectrum(J):
    values=np.linalg.svd(J,compute_uv=False)
    rank=np.linalg.matrix_rank(J) if values.size else 0
    cond=values[0]/values[-1] if values.size and rank==len(values) else np.inf
    return int(rank),values,cond

