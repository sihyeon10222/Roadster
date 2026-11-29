"""Back-projection helpers on top of the bundle-adjustment result (Blender's python: numpy only)."""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
BA = json.load(open(os.path.join(HERE, 'solved_cameras_and_corners.json')))
CAM = {k: dict(R=np.array(v['R']), C=np.array(v['C']), f=v['f'], pp=np.array(v['pp'])) for k, v in BA['cams'].items()}
LM = {k: np.array(v['p']) for k, v in BA['landmarks'].items()}

def project(photo, X):
    c = CAM[photo]; Xc = (np.atleast_2d(np.asarray(X, float)) - c['C']) @ c['R'].T
    return np.stack([c['pp'][0] + c['f'] * Xc[:, 0] / Xc[:, 2], c['pp'][1] + c['f'] * Xc[:, 1] / Xc[:, 2]], 1)

def ray(photo, u, v):
    c = CAM[photo]; d = np.array([(u - c['pp'][0]) / c['f'], (v - c['pp'][1]) / c['f'], 1.0])
    d = c['R'].T @ d
    return c['C'], d / np.linalg.norm(d)

def on_plane(photo, u, v, axis, value):
    """3D point where the pixel ray meets the plane  X[axis] = value."""
    C, d = ray(photo, u, v); t = (value - C[axis]) / d[axis]
    return C + t * d

def on_surface(photo, u, v, fn, axis=1, lo=-80.0, hi=0.0, it=60):
    """Point on the pixel ray where X[axis] == fn(X) (fn gives the wanted coordinate from the point), by bisection on the ray."""
    C, d = ray(photo, u, v)
    def g(val):
        t = (val - C[axis]) / d[axis]; X = C + t * d
        return X[axis] - fn(X), X
    a, b = lo, hi; ga, _ = g(a); gb, _ = g(b)
    for _ in range(it):
        m = 0.5 * (a + b); gm, X = g(m)
        if (gm > 0) == (ga > 0): a, ga = m, gm
        else: b, gb = m, gm
    return X

if __name__ == '__main__':
    from obs_main import P1_TOP, P1_RAIL_BOTTOM, P1_BELT, P1_SHOULDER, P1_LOWER, P1_ARCH_F, P1_ARCH_R, P1_LINE1, P1_LINE2
    np.set_printoptions(precision=2, suppress=True)
    print('P1 camera', CAM['P1']['C'].round(1), 'f', round(CAM['P1']['f'], 1), 'pp', CAM['P1']['pp'].round(1))
    for nm, y in (('TOP at y=-17', -17.0), ('TOP at y=-22', -22.0), ('TOP at y=-30', -30.0), ('TOP at y=-37', -37.0)):
        pts = [on_plane('P1', u, v, 1, y) for (u, v) in P1_TOP[::6]]
        print(nm, ' '.join(f'({p[0]:.1f},{p[2]:.1f})' for p in pts))
    for nm, cur, y in (('SHOULDER y=-45', P1_SHOULDER, -45.0), ('BELT y=-39', P1_BELT, -39.0), ('LOWER y=-44', P1_LOWER, -44.0), ('RAILBOT y=-25', P1_RAIL_BOTTOM, -25.0)):
        pts = [on_plane('P1', u, v, 1, y) for (u, v) in cur[::2]]
        print(nm, ' '.join(f'({p[0]:.1f},{p[2]:.1f})' for p in pts))
