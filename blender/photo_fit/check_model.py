"""Compare the body.py surface with the edge read-outs of the official photos.

Run with Blender's bundled python (numpy):
  /Applications/Blender.app/Contents/Resources/5.3/python/bin/python3.13 check_model.py [key=value ...]
key=value pairs override entries of ROLL in body.py (e.g. drop=25 a=0.5) for quick fitting.
"""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from geom import CAM
import obs_main as O

B = {}
exec(open(os.path.join(HERE, '..', 'body.py')).read(), B)
for kv in sys.argv[1:]:
    k, v = kv.split('='); B['ROLL'][k] = float(v) if k != 'x' else tuple(float(q) for q in v.split(','))
XS = B['XS']; section = B['section']; bow = B['bow']; NPT = B['NPT']
I = {k: B[k] for k in ('I_LW', 'I_LE', 'I_LR', 'I_LC', 'I_LS', 'I_LG')}
GRID = np.array([[(x + bow(x, y), y, z) for (y, z) in section(x)] for x in XS])          # (stations, NPT, 3), right half
XA = np.array(XS)

def proj(photo, X):
    c = CAM[photo]; Xc = (np.asarray(X, float).reshape(-1, 3) - c['C']) @ c['R'].T
    return np.stack([c['pp'][0] + c['f'] * Xc[:, 0] / Xc[:, 2], c['pp'][1] + c['f'] * Xc[:, 1] / Xc[:, 2]], 1)

def grid_uv(photo, sgn):
    g = GRID.copy(); g[:, :, 1] *= sgn
    return proj(photo, g).reshape(len(XS), NPT, 2)

def line(photo, k, sgn, x0=-1e9, x1=1e9):
    m = (XA >= x0) & (XA <= x1); return grid_uv(photo, sgn)[m, k, :]

def rep(tag, d, unit):
    d = np.array(d)
    if not len(d): print(f'  {tag:36s} (no overlap)'); return
    print(f'  {tag:36s} n={len(d):3d}  mean {d.mean():+6.1f}  rms {math.sqrt((d ** 2).mean()):5.1f}  max |{np.abs(d).max():5.1f}| px  = {abs(d.mean()) / unit:4.2f} / {math.sqrt((d ** 2).mean()) / unit:4.2f} mm')

def cmp_v(tag, meas, p, unit):
    o = np.argsort(p[:, 0]); pu, pv = p[o, 0], p[o, 1]
    rep(tag, [np.interp(u, pu, pv) - v for (u, v) in meas if pu[0] <= u <= pu[-1]], unit)

def cmp_u(tag, meas, p, unit):
    o = np.argsort(p[:, 1]); pu, pv = p[o, 0], p[o, 1]
    rep(tag, [np.interp(v, pv, pu) - u for (u, v) in meas if pv[0] <= v <= pv[-1]], unit)

def cross(U, V, val, pick):
    """Polyline family (rows): where does each cross V == val?  Returns pick(U) over all crossings (None if none)."""
    a = V[:, :-1] - val; b = V[:, 1:] - val; m = (a * b <= 0) & (a != b)
    if not m.any(): return None
    t = np.where(m, a / np.where(a != b, a - b, 1.0), 0.0)
    u = U[:, :-1] + t * (U[:, 1:] - U[:, :-1])
    return pick(u[m])

def sil(photo, sides, axis, val, pick, xr=(-1e9, 1e9)):
    """Silhouette of the surface in a photo: the extreme image coordinate at a given value of the other one.
    axis = 0: give u, get v;  axis = 1: give v, get u.  xr limits the stations that take part."""
    best = None; m = (XA >= xr[0]) & (XA <= xr[1])
    for sgn in sides:
        g = grid_uv(photo, sgn)[m]
        for fam in (g, g.transpose(1, 0, 2)):                 # sections (rows = stations) and lengthwise lines (rows = section points)
            r = cross(fam[:, :, 1 - axis], fam[:, :, axis], val, pick)
            if r is not None: best = r if best is None else pick(np.array([best, r]))
    return best

def cmp_sil(tag, photo, meas, sides, axis, pick, unit, xr=(-1e9, 1e9), show=False):
    d = []
    for (u, v) in meas:
        val, ref = (u, v) if axis == 0 else (v, u)
        r = sil(photo, sides, axis, val, pick, xr)
        if r is not None:
            d.append(r - ref)
            if show: print(f'      at {val:6.0f}: photo {ref:7.1f}  model {r:7.1f}  d = {r - ref:+5.1f} px')
    rep(tag, d, unit)

if __name__ == '__main__':
    show = 'show' in os.environ.get('CHECK', '')
    k1 = 9.6
    print('P1 side photo (9.6 px = 1 mm; + = model lower in the image)')
    top = O.P1_TOP
    cmp_v('top edge: fender crest (LC)', [t for t in top if t[0] < 1735], line('P1', I['I_LC'], -1, x1=42.9), k1)
    cmp_v('top edge: pillar / roof rail (LW)', [t for t in top if 1745 < t[0] < 2700], line('P1', I['I_LW'], -1, 42.9, 140.5), k1)
    cmp_v('top edge: rear deck (LE)', [t for t in top if t[0] > 2720], line('P1', I['I_LE'], -1, 140.5), k1)
    cmp_v('side glass top edge (LR)', O.P1_RAIL_BOTTOM, line('P1', I['I_LR'], -1, 44, 150.4), k1)
    cmp_v('belt line (LC)', O.P1_BELT[:22], line('P1', I['I_LC'], -1, 44, 142.3), k1)
    cmp_v('shoulder (LS)', O.P1_SHOULDER, line('P1', I['I_LS'], -1), k1)
    cmp_v('lower edge of white (LG)', O.P1_LOWER, line('P1', I['I_LG'], -1, 3.8), k1)
    for nm, cur in (('front arch', O.P1_ARCH_F), ('rear arch', O.P1_ARCH_R[:-1])):
        cx, cz, r = B['WHEELS']['front' if nm[0] == 'f' else 'rear']['arch']
        arc = [(cx + r * math.cos(a), -45.0, cz + r * math.sin(a)) for a in np.linspace(math.radians(8), math.radians(172), 60)]
        cmp_v(nm, cur, proj('P1', arc), k1)
    k2 = 9.4
    print('P2 front photo (9.4 px = 1 mm at the front axle; + = model further right / lower)')
    P2 = O.P2
    cmp_u('bonnet crease (image left)', P2['hood_crease_R'], line('P2', I['I_LW'], +1, x1=31.5), k2)
    cmp_u('bonnet crease (image right)', P2['hood_crease_L'], line('P2', I['I_LW'], -1, x1=31.5), k2)
    cmp_u('fender crest (image left)', P2['crest_R'][1:], line('P2', I['I_LC'], +1, x1=36), k2)
    cmp_u('fender crest (image right)', P2['crest_L'][1:], line('P2', I['I_LC'], -1, x1=36), k2)
    cmp_u('pillar inner edge (image left)', P2['pillar_R'], line('P2', I['I_LW'], +1, 42.9, 92), k2)
    cmp_u('pillar inner edge (image right)', P2['pillar_L'], line('P2', I['I_LW'], -1, 42.9, 92), k2)
    cmp_sil('outline: fender roll (v 440-500)', 'P2', [p for p in P2['outline_R'] if p[1] <= 500], (1,), 1, np.min, k2, show=show)
    cmp_sil('outline: body side (v 500-600)', 'P2', [p for p in P2['outline_R'] if 500 < p[1] <= 600], (1,), 1, np.min, k2, show=show)
    cmp_sil('roof outline', 'P2', P2['roof_top'], (-1, 1), 0, np.min, k2)
    cmp_v('soft shoulder near the nose (LS)', P2['shoulder_soft_R'], line('P2', I['I_LS'], +1, x1=30), k2)
    cmp_v('cheek bottom (LG, image left)', P2['cheek_bottom_R'], line('P2', I['I_LG'], +1, x1=30), k2)
    k3 = 7.5
    print('P3 rear photo (7.5 px = 1 mm)')
    P3 = O.P3
    XT = B['XT']; T = B['TAIL']; d = []
    for tag, meas, pt in (('rear window, top corner', (2617, 345), (135.0,) + B['LW'](135.0)), ('rear window, side corner', (2616, 455), (B['RW_X'],) + B['LW'](B['RW_X'])),
                          ('deck edge above it', (2625, 450), (B['RW_X'],) + B['LE'](B['RW_X'])), ('rear window, bottom corner', (2574, 556), (186.0,) + B['LW'](186.0)),
                          ('end of the light bar', (2790, 632.5), (XT, 36.4, sum(T['bar']) / 2)), ('plate, top corner', (2536.5, 672), (XT, T['plate'][0], T['plate'][2])),
                          ('plate, bottom corner', (2536.5, 728), (XT, T['plate'][0], T['plate'][1])), ('bumper panel, slope start', (2634, 700), (XT,) + T['panel'][3])):
        q = proj('P3', [pt])[0]; e = math.hypot(q[0] - meas[0], q[1] - meas[1]); d.append(e)
        print(f'  {tag:36s} model ({q[0]:7.1f},{q[1]:6.1f})  photo {meas}  off by {e:4.1f} px = {e / 8.3:4.2f} mm')
    print(f'  rear landmarks: mean {np.mean(d):.1f} px = {np.mean(d) / 8.3:.2f} mm')
    cmp_u('deck inner edge (LE)', P3['crest_R_x'], line('P3', I['I_LE'], +1, 135, 200), k3)
