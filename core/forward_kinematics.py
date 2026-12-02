import numpy as np
from scipy.spatial.transform import Rotation
from . import model
from .frames import dh_matrix


def angles(q):
    q=np.asarray(q,float)
    if q.shape!=(5,) or not np.isfinite(q).all():
        raise ValueError("请输入五个有限关节角，单位 rad")
    return q


def chain(q):
    current=np.eye(4)
    frames=[current]
    for delta,(theta,d,a,alpha) in zip(angles(q),model.rows):
        current=current @ dh_matrix(theta+delta,d,a,alpha)
        frames.append(current)
    return np.array(frames)


def fk(q):
    return chain(q)[-1] @ model.offset


def rigid_chain(q):
    """Independent rotations about measured CAD lines, in the home base frame."""
    result=[np.eye(4)]
    for angle,p,z in zip(angles(q),model.points,model.axes):
        T=np.eye(4)
        T[:3,:3]=Rotation.from_rotvec(z*angle).as_matrix()
        T[:3,3]=p-T[:3,:3]@p
        result.append(result[-1]@T)
    return np.array(result)

