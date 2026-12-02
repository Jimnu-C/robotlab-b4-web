import numpy as np


def unit(v):
    v = np.asarray(v, float)
    if np.linalg.norm(v) < 1e-12:
        raise ValueError("零向量无法确定方向")
    return v / np.linalg.norm(v)


def frame(origin, x, z):
    z = unit(z)
    x = unit(x - z * np.dot(x, z))
    T = np.eye(4)
    T[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    T[:3, 3] = origin
    return T


def apply(T, vertices):
    return np.asarray(vertices) @ T[:3, :3].T + T[:3, 3]


def dh_matrix(theta, d, a, alpha):
    c, s = np.cos(theta), np.sin(theta)
    C, S = np.cos(alpha), np.sin(alpha)
    return np.array([[c,-s*C,s*S,a*c],[s,c*C,-c*S,a*s],[0,S,C,d],[0,0,0,1]])


def derive_dh(points, axes, tcp):
    frames = [np.eye(4)]
    rows = []
    for i, z in enumerate(axes):
        old = frames[-1]
        o = old[:3, 3]
        if i + 1 == len(axes):
            end = o + z * np.dot(tcp-o, z)
            new = frame(end, old[:3, 0], z)
        else:
            v, p = axes[i+1], points[i+1]
            cross = np.cross(z, v)
            if np.linalg.norm(cross) < 1e-9:
                end = p + v * np.dot(o-p, v)
                delta = end - o
            else:
                s,t = np.linalg.lstsq(np.column_stack((z,-v)), p-o, rcond=None)[0]
                end = p + t*v
                delta = end - (o+s*z)
            x = delta if np.linalg.norm(delta)>1e-8 else cross
            if np.linalg.norm(x)<1e-9:
                x = old[:3,0]
            new = frame(end,x,v)
        local = np.linalg.inv(old) @ new
        theta = np.arctan2(local[1,0],local[0,0])
        alpha = np.arctan2(local[2,1],local[2,2])
        d = local[2,3]
        a = local[:2,0] @ local[:2,3]
        assert np.allclose(local,dh_matrix(theta,d,a,alpha),atol=1e-8)
        rows.append([theta,d,a,alpha])
        frames.append(new)
    return np.array(rows),frames

