"""
Roadster exterior, rebuilt from Tesla's official photos (2026 design) — surface model v7.

Every crease of the car is a feature line running nose -> tail.  The lines were obtained by reading the same
corners in six official photos (side, front, rear, front 3/4, high front, rear 3/4), solving the six cameras and
the corner positions together, and back-projecting the dense edge read-outs of the side photo through the
solved camera (data and solver: blender/photo_fit/).

v7 surfacing: each line is a curvature-continuous spline through a few measured points, with a kink only where
the car has a real corner.  Across the car the body is not a set of flat facets any more: the glass is crowned,
the roof rail and the front fender roll over in smooth arcs, and the rail melts into the rear deck.  Where the
photos do not pin a surface down it is simply the fairest surface between the measured lines.

Frame (mm): x = 0 nose tip, + toward the tail.  y = 0 centreline (the car's left is -y).  z = 0 ground.
Scale: the 2,825 mm wheelbase is 125.55 mm here, i.e. about 1:22.5 (overall length 200 mm).

Pure Python (no bpy), so the photo checks can import it too.  build_roadster.py exec()s this file.
"""
import bisect, math

XF = 2.0          # x of the nose face at the corners (the centre is bowed forward to x = 0, see bow())
XT = 199.6        # x of the tail face
NOSE_BOW = 2.0    # the bonnet's leading edge is bowed in plan: centre this far ahead of the corners
NOSE_Y = 28.4     # half-width of the nose face (end of the front light bar)
ZN = 21.0         # height of the bonnet's leading edge


def _spline(pts):
    """Natural cubic spline through (x, value) knots: curvature-continuous.  Two knots give a straight line."""
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]; n = len(xs)
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    M = [0.0] * n
    if n > 2:                                               # tridiagonal system for the second derivatives
        a = [0.0] * n; b = [1.0] * n; c = [0.0] * n; d = [0.0] * n
        for i in range(1, n - 1):
            a[i] = h[i - 1]; b[i] = 2 * (h[i - 1] + h[i]); c[i] = h[i]
            d[i] = 6 * ((ys[i + 1] - ys[i]) / h[i] - (ys[i] - ys[i - 1]) / h[i - 1])
        for i in range(1, n):
            w = a[i] / b[i - 1]; b[i] -= w * c[i - 1]; d[i] -= w * d[i - 1]
        M[n - 1] = d[n - 1] / b[n - 1]
        for i in range(n - 2, -1, -1): M[i] = (d[i] - c[i] * M[i + 1]) / b[i]
    def f(x):
        x = min(max(x, xs[0]), xs[-1])
        i = min(max(bisect.bisect_right(xs, x) - 1, 0), n - 2)
        A = xs[i + 1] - x; B = x - xs[i]; hi = h[i]
        return (M[i] * A ** 3 + M[i + 1] * B ** 3) / (6 * hi) + (ys[i] / hi - M[i] * hi / 6) * A + (ys[i + 1] / hi - M[i + 1] * hi / 6) * B
    return f


def _mono(pts):
    """Monotone cubic through (x, value) knots: tangent-continuous and never overshoots (for lines with abrupt turns)."""
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]; n = len(xs)
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(ys[i + 1] - ys[i]) / h[i] for i in range(n - 1)]
    m = [0.0] * n; m[0] = d[0]; m[-1] = d[-1]
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1 = 2 * h[i] + h[i - 1]; w2 = h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    if n > 2:
        for e, i0, i1 in ((0, 0, 1), (n - 1, n - 2, n - 3)):
            t = ((2 * h[i0] + h[i1]) * d[i0] - h[i0] * d[i1]) / (h[i0] + h[i1])
            if t * d[i0] <= 0: t = 0.0
            elif d[i0] * d[i1] <= 0 and abs(t) > 3 * abs(d[i0]): t = 3 * d[i0]
            m[e] = t
    def f(x):
        x = min(max(x, xs[0]), xs[-1])
        i = min(max(bisect.bisect_right(xs, x) - 1, 0), n - 2)
        t = (x - xs[i]) / h[i]; t2 = t * t; t3 = t2 * t
        return ((2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * h[i] * m[i] + (-2 * t3 + 3 * t2) * ys[i + 1] + (t3 - t2) * h[i] * m[i + 1])
    return f


class Curve:
    """Smooth 3-D feature line from knots (x, y, z) or (x, y, z, 'c').  A 'c' knot is a real corner of the car:
    the line is a smooth spline between corners and may kink at them.  curve(x) -> (y, z), clamped at the ends.
    mono=True uses the monotone cubic (no overshoot) instead of the curvature-continuous spline."""
    def __init__(self, knots, mono=False):
        _spline_ = _mono if mono else _spline
        ks = sorted(knots, key=lambda k: k[0])
        self.x0, self.x1 = ks[0][0], ks[-1][0]
        self.corners = [ks[0][0]] + [k[0] for k in ks[1:-1] if len(k) > 3] + [ks[-1][0]]
        self.segs = []; cur = [ks[0]]
        for k in ks[1:]:
            cur.append(k)
            if len(k) > 3 or k is ks[-1]:
                self.segs.append((cur[-1][0], _spline_([(q[0], q[1]) for q in cur]), _spline_([(q[0], q[2]) for q in cur])))
                cur = [k]
    def __call__(self, x):
        x = min(max(x, self.x0), self.x1)
        for b, fy, fz in self.segs:
            if x <= b: return fy(x), fz(x)
        return self.segs[-1][1](x), self.segs[-1][2](x)


def _sstep(t):
    t = min(max(t, 0.0), 1.0); return t * t * (3 - 2 * t)

def _ang(a, b):
    """Angle of the direction a -> b in the (y, z) section, measured downward from 'straight out'."""
    return math.atan2(a[1] - b[1], b[0] - a[0])

def _bez(p0, p1, p2, p3, t):
    s = 1 - t; a, b, c, d = s * s * s, 3 * s * s * t, 3 * s * t * t, t * t * t
    return (a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0], a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1])


# ───────────────────────── feature lines (half car, y >= 0) ─────────────────────────
# L0: centreline.  Flat bonnet, cowl at x = 31.5, windscreen (straight, 18 degrees) flowing into the roof, flat rear
#     window from x = 135 (it sinks slowly below the deck), floor of the shallow recess behind it.
L0 = Curve([(XF, 0, ZN), (31.5, 0, 33.9, 'c'), (45.0, 0, 38.3), (60.0, 0, 43.15), (75.0, 0, 47.75), (88.0, 0, 51.1),
            (100.0, 0, 52.7), (112.0, 0, 52.75), (124.0, 0, 51.9), (135.0, 0, 50.75, 'c'), (186.0, 0, 40.87, 'c'), (XT, 0, 39.4)])
RW_X = 162.2      # side corner of the rear window (its three corners per side were placed on the window plane from the rear photo)
# LW: bonnet side crease -> windscreen base (swept back to the pillar foot) -> inner edge of the pillar and roof rail
#     -> side edge of the rear window -> its bottom corner -> edge of the recess floor.
LW = Curve([(XF, NOSE_Y, ZN), (31.5, 22.3, 33.8, 'c'), (42.9, 36.8, 36.0, 'c'), (55.0, 33.7, 40.1), (68.0, 30.5, 44.6),
            (80.0, 27.8, 48.35), (90.0, 25.6, 50.95), (100.0, 24.3, 52.05), (112.0, 23.2, 52.1), (124.0, 21.2, 51.6),
            (135.0, 17.5, 50.75, 'c'), (RW_X, 16.65, 45.48, 'c'), (186.0, 11.0, 40.87, 'c'), (XT, 16.9, 39.4)])
# LE: inner edge of the rear deck (top of the low wall around the rear window); the same line as LW up to x = 135.
_LE2 = Curve([(135.0, 17.5, 50.75), (150.0, 17.55, 48.9), (165.0, 17.6, 46.4), (180.0, 17.25, 43.5), (190.0, 17.0, 41.4), (XT, 16.9, 39.5)], mono=True)
def LE(x):
    if x <= 135.0: return LW(x)
    (yw, zw), (ye, ze) = LW(x), _LE2(x)
    return max(ye, yw + 0.2 * max(ze - zw, 0.0)), max(ze, zw)        # the wall leans outward a little, never inward
# LS: shoulder.  A crisp edge at the nose corner, soft over the front wheel (the fender rolls into the body side),
#     a sharp crease again from the door's front edge to the tail (level over the rear wheel).
LS = Curve([(XF, NOSE_Y, ZN), (8.0, 32.65, 22.7), (14.0, 36.9, 23.9), (20.0, 41.1, 25.0), (25.0, 43.6, 25.9), (30.0, 44.4, 26.6),
            (36.0, 44.7, 27.4), (47.0, 44.9, 28.8), (64.0, 45.0, 30.3), (82.0, 45.0, 32.3), (100.0, 44.9, 34.25), (118.0, 44.8, 36.2),
            (137.5, 44.6, 38.0), (156.8, 44.2, 39.4), (170.0, 43.75, 39.82), (185.5, 43.0, 39.8), (XT, 41.0, 39.8)])
# LG: lower edge of the body colour (black below).  The wheel arches are cut out of it afterwards.  Kink = sill kick-up.
LG = Curve([(3.8, 30.7, 12.3), (10.0, 35.1, 12.3), (16.0, 39.4, 12.0), (22.0, 43.3, 11.7), (28.0, 44.2, 11.6), (40.0, 44.6, 11.5),
            (58.0, 44.8, 11.5), (68.0, 44.3, 11.6), (88.9, 44.0, 12.3), (100.2, 44.0, 12.8), (112.5, 44.2, 13.45, 'c'),
            (121.3, 44.45, 14.25), (134.2, 44.9, 16.25), (150.2, 45.4, 18.9), (167.0, 45.5, 22.35), (183.2, 45.2, 25.7),
            (190.5, 42.6, 29.3), (XT, 40.8, 33.5)], mono=True)
# LR: lower edge of the white pillar / roof rail = top edge of the side glass.  Behind the glass tip (x = 150.4)
#     it carries on as a soft ridge on the sail panel that melts into the rear deck (see _ridge()).
QT_X = 150.4      # rear tip of the quarter glass
RIDGE_END = 184.0 # the ridge is gone here: from here the deck is one flat panel from the rear window to the shoulder
_RAIL = [(42.9, 37.0, 36.0, 'c'), (46.6, 37.7, 36.1), (53.2, 35.9, 38.3), (59.8, 34.8, 40.7), (66.4, 33.4, 43.0), (72.9, 32.1, 45.2),
         (79.5, 30.8, 47.2), (86.0, 29.5, 49.0), (92.6, 28.3, 50.4), (99.2, 27.7, 50.8), (105.7, 27.3, 50.9), (112.3, 27.3, 50.7),
         (118.8, 27.4, 50.3), (125.4, 27.4, 49.9), (131.9, 27.5, 49.3), (138.4, 28.0, 48.5), (145.0, 28.7, 47.6), (QT_X, 29.4, 47.1)]
def _on_deck(x, share):
    (ye, ze), (ys, zs) = LE(x), LS(x); return ye + (ys - ye) * share, ze + (zs - ze) * share
_RIDGE_S = (_RAIL[-1][1] - LE(QT_X)[0]) / (LS(QT_X)[0] - LE(QT_X)[0])        # the ridge keeps its share of the deck width
_RIDGE_B = _RAIL[-1][2] - _on_deck(QT_X, _RIDGE_S)[1]                        # its height above the flat deck at the glass tip
def _ridge(x):
    y, z = _on_deck(x, _RIDGE_S)
    return y, z + _RIDGE_B * (1.0 - _sstep((x - QT_X) / (RIDGE_END - QT_X)))
LR_front = Curve(_RAIL + [(x,) + _ridge(x) for x in (156.0, 162.0, 168.0, 174.0, 179.0, RIDGE_END)])
def LR(x):
    if x < 42.9:                                             # ahead of the pillar foot: a point on the fender top (no rail yet)
        (yw, zw), (yc, zc) = LW(x), LC(x); return yw + (yc - yw) * RAIL_SHARE, zw + (zc - zw) * RAIL_SHARE
    return LR_front(x) if x < RIDGE_END else _ridge(x)
# LC: fender crest (the top silhouette of the side photo; in the front photo it swings out and hooks back to the
#     pillar foot) -> belt line under the side glass (level along the door, then rising).  The belt crease dies out
#     at the tip of the quarter glass: behind it the line just lies on the flat sail face between ridge and shoulder.
_BELT_T = 0.59
def _sail(x):
    (yr, zr), (ys, zs) = LR(x), LS(x); return yr + (ys - yr) * _BELT_T, zr + (zs - zr) * _BELT_T
BELT_END = 146.0
LC = Curve([(XF, NOSE_Y, ZN), (5.3, 29.9, 23.1), (9.0, 31.3, 25.2), (13.1, 32.9, 27.4), (17.6, 34.8, 29.5), (22.5, 36.4, 31.7),
            (28.8, 38.2, 33.9), (33.2, 39.0, 35.0), (37.5, 39.0, 35.6), (42.9, 37.2, 36.0, 'c'),
            (52.0, 38.6, 35.95), (62.0, 39.3, 35.8), (72.0, 39.75, 35.6), (79.0, 39.8, 35.4, 'c'), (88.0, 39.65, 36.3),
            (100.0, 39.15, 37.55), (112.0, 38.55, 38.85), (124.0, 37.8, 40.4), (134.0, 37.1, 41.75), (142.3, 36.5, 42.7)]
           + [(x,) + _sail(x) for x in (QT_X, 156.0, 162.0, 168.0, 174.0, 179.0, RIDGE_END, 189.0, 194.0, XT)])

# ───────────────────────── sections ─────────────────────────
NA = 6            # centre -> LW: crowned glass (bonnet and rear window stay flat)
NR = 6            # LE -> LR: the roll of the pillar / roof rail (fender top ahead of the pillar foot)
NG = 2            # LR -> LC: side glass (flat in section)
ND = 8            # LC -> LS: fender roll, door shelf, rear bevel
NS = 2            # LS -> LG: body side
RAIL_SHARE = NR / (NR + NG)
I_LW = NA; I_LE = NA + 1; I_LR = I_LE + NR; I_LC = I_LR + NG; I_LS = I_LC + ND; I_LG = I_LS + NS
NPT = I_LG + 1    # points per half section
RAIL_K = 0.36     # handle length of the rail roll (share of its chord)
ROLL = dict(x=(10.0, 30.0, 46.0, 64.0),   # the fender is rounded between x[1] and x[2]; flat facets ahead of x[0] and behind x[3]
            drop=26.0,                    # the surface leaves the crest this many degrees below 'straight out'
            a=0.50, b=0.45)               # handle lengths at the crest and at the shoulder (share of the chord);
                                          # fitted to the fender's outline in the front photo (within 0.2 mm)

def roundness(x):
    """0 = flat facet with a sharp shoulder crease, 1 = the fully rounded fender over the front wheel."""
    x0, x1, x2, x3 = ROLL['x']
    return _sstep((x - x0) / (x1 - x0)) if x < x1 else 1.0 - _sstep((x - x2) / (x3 - x2))

def _nose_face_z(x):
    """The nose face leans back: its top edge is at x = XF (z = ZN), its bottom at x = 3.8 (z 12.3)."""
    return ZN - (x - XF) * ((ZN - 12.3) / 1.8)

def section(x):
    """Half section at x, centre -> outside -> down.  Index of the feature lines: 0 = L0, I_LW, I_LE, I_LR, I_LC, I_LS, I_LG."""
    x = min(max(x, XF), XT)
    zc = L0(x)[1]; W = LW(x); yw, zw = W
    crowned = x > 31.5                                   # the bonnet is flat; the glass is a parabola across (flat where zc == zw)
    pts = [(0.0, zc)]
    for i in range(1, NA):
        t = i / NA
        pts.append((yw * t, zc + (zw - zc) * (t * t if crowned else t)))
    E = LE(x); R = LR(x); C = LC(x); S = LS(x); G = LG(x)
    pts += [W, E]
    # pillar / roof rail: leaves the roof tangentially, rolls over and arrives in line with the side glass
    if x <= 42.9:
        pts += [(E[0] + (R[0] - E[0]) * i / NR, E[1] + (R[1] - E[1]) * i / NR) for i in range(1, NR)]
    else:
        c = math.hypot(R[0] - E[0], R[1] - E[1]); th_c = _ang(E, R)
        if x <= 135.0: th0 = math.atan2(-2 * (zw - zc), yw)                    # slope of the crowned roof at its edge
        else: th0 = th_c * _sstep((x - 135.0) / (RIDGE_END - 135.0))           # deck: level beside the window, flat at the end
        th0 = min(th0, th_c)
        th1 = max(_ang(R, C) if math.hypot(C[0] - R[0], C[1] - R[1]) > 1e-6 else th_c, th_c + 0.4 * (th_c - th0))
        p1 = (E[0] + RAIL_K * c * math.cos(th0), E[1] - RAIL_K * c * math.sin(th0))
        p2 = (R[0] - RAIL_K * c * math.cos(th1), R[1] + RAIL_K * c * math.sin(th1))
        pts += [_bez(E, p1, p2, R, i / NR) for i in range(1, NR)]
    pts.append(R)
    pts += [(R[0] + (C[0] - R[0]) * i / NG, R[1] + (C[1] - R[1]) * i / NG) for i in range(1, NG)]
    pts.append(C)
    # fender roll / shelf below the side glass / rear bevel
    Lcs = math.hypot(S[0] - C[0], S[1] - C[1]); r = roundness(x)
    if Lcs > 1e-6:
        th_ch = _ang(C, S); thS = _ang(S, G)
        thC = th_ch + (min(math.radians(ROLL['drop']), th_ch) - th_ch) * r
        a = (1 / 3 + (ROLL['a'] - 1 / 3) * r) * Lcs; b = ROLL['b'] * r * Lcs      # b -> 0: the fillet at the shoulder shrinks to a crease
        q1 = (C[0] + a * math.cos(thC), C[1] - a * math.sin(thC)); q2 = (S[0] - b * math.cos(thS), S[1] + b * math.sin(thS))
        pts += [_bez(C, q1, q2, S, i / ND) for i in range(1, ND)]
    else:
        pts += [C] * (ND - 1)
    pts.append(S)
    pts += [(S[0] + (G[0] - S[0]) * i / NS, S[1] + (G[1] - S[1]) * i / NS) for i in range(1, NS)]
    pts.append(G)
    if x < 3.8:                                          # raked nose face
        zf = _nose_face_z(x); yg = NOSE_Y + (ZN - zf) * (2.3 / (ZN - 12.3))
        pts = [(min(p[0], yg) if i >= I_LW else p[0], max(p[1], zf)) for i, p in enumerate(pts)]
        pts[-1] = (yg, zf)
    return pts

X0, XN = XF, XT
_corners = set()
for _c in (L0, LW, _LE2, LC, LS, LG, LR_front): _corners.update(_c.corners)
XS = sorted(set([XF, 2.2, 2.5, 2.9, 3.3, 3.8, 31.5, ROLL['x'][3], RIDGE_END] + [round(c, 3) for c in _corners] + [float(x) for x in range(4, 200)]))
XS = [x for i, x in enumerate(XS) if i == 0 or x - XS[i - 1] > 0.12]
SKIRT_Z = -20.0

def bow(x, y):
    """Plan-view bow of the nose: returns the x shift for a point of the body (centre moves forward, corners stay)."""
    if x > 14.0 or abs(y) >= NOSE_Y: return 0.0
    w = 1.0 if x <= XF + 0.5 else max(0.0, 1.0 - (x - XF - 0.5) / 11.5)
    return -NOSE_BOW * (1.0 - (y / NOSE_Y) ** 2) * w * w * (3 - 2 * w)

def unbow(xb, y):
    """Inverse of x + bow(x, y)."""
    x = xb
    for _ in range(12): x = xb - bow(x, y)
    return x

def top_z(x):
    """Highest point of the body at x (for clearance checks)."""
    return max(p[1] for p in section(x))

def glass_side_y(x, z):
    """y of the side glass (the flat band between rail edge LR and belt line LC) at height z."""
    (yr, zr), (yc, zc) = LR(x), LC(x)
    t = min(max((zr - z) / max(zr - zc, 1e-9), 0.0), 1.0)
    return yr + (yc - yr) * t

# Real creases of the car, kept sharp when shading (everything else is smooth): (line, from x, to x)
CREASES = [(LW, XF, 42.9), (LW, 135.0, XT), (LE, 135.0, XT), (LC, XF, BELT_END), (LS, XF, 13.0), (LS, 61.5, XT)]

# ───────────────────────── detail outlines (side view = (x, z), top view = (x, y)) ─────────────────────────
DOOR_FRONT = [(68.0, 11.6), (64.0, 30.3), (69.4, 35.65)]         # shut line: sill -> shoulder crease -> belt line
DOOR_REAR = [(112.3, 13.4), (119.0, 36.3), (119.5, 39.9)]        # shut line: sill kink -> shoulder crease -> belt line
DOOR_HANDLE = [(120.9, 37.55), (123.4, 37.8), (123.4, 38.8), (120.9, 38.55)]   # flush handle on the band below the quarter glass
TRUNK_CUT = [(185.5, 39.8), (190.5, 29.6)]                       # panel gap on the tail side (continues across the deck)
MARKER = [(52.6, 28.6), (64.0, 29.6), (64.0, 28.3), (54.6, 27.2)]   # side-marker blade behind the front wheel
TAIL_SIDE = [(186.2, 39.45), (199.0, 39.45), (199.0, 33.8), (190.9, 30.2)]   # dark panel on the tail side, behind the trunk cut
SIDE_MARKER_R = [(191.3, 31.0), (195.6, 32.9), (195.6, 33.8), (191.3, 31.9)]  # red marker light along its lower edge
FRUNK_X = 25.0                                                   # panel line across the bonnet
TRUNK_ARC = [(186.4, 17.9), (187.8, 20.5), (188.9, 24.0), (189.4, 28.0), (189.4, 32.0), (188.6, 36.0), (187.2, 39.5), (185.5, 42.6)]   # boot-lid gap on the deck, top view (x, y)

def headlight_slot(s=1):
    """Top view (x, y) of the slim headlight across the fender-top panel (s = +1 right, -1 left): from the front
    photo, where the lamps are lit - a strip from the bonnet crease to the fender crest, 11 to 14.5 mm behind the nose."""
    return [(11.5, s * (LW(11.5)[0] + 0.45)), (14.5, s * (LW(14.5)[0] + 0.45)), (14.2, s * (LC(14.2)[0] - 0.45)), (10.9, s * (LC(10.9)[0] - 0.45))]

# Tail (rear view, y / z), read from the rear photo
TAIL = dict(slot=(34.6, 38.0), bar=(35.5, 36.3),                 # black slot of the light bar, red bar in it
            panel=[(39.5, 34.6), (39.5, 33.3), (28.2, 32.9), (18.1, 27.7)],     # body-colour panel under the slot (right half, outside -> centre)
            plate=(6.6, 24.3, 31.3))                             # number plate: half-width, bottom, top
RDSTR = dict(R=[[(0, 0), (0, 5), (2.2, 5), (3, 4.2), (3, 3.3), (2.2, 2.5), (0, 2.5)], [(1.5, 2.5), (3, 0)]],
             D=[[(0, 0), (0, 5), (1.8, 5), (3, 3.8), (3, 1.2), (1.8, 0), (0, 0)]],
             S=[[(3, 4.2), (2.2, 5), (0.8, 5), (0, 4.2), (0, 3.3), (0.8, 2.5), (2.2, 2.5), (3, 1.7), (3, 0.8), (2.2, 0), (0.8, 0), (0, 0.8)]],
             T=[[(0, 5), (3, 5)], [(1.5, 5), (1.5, 0)]])        # stroke letters on a 3 x 5 grid

def plate_strokes(h=3.0, w=1.55, pitch=2.25):
    """'RDSTR' on the number plate as stroke polylines in the tail's (y, z) plane (read from behind: left = -y)."""
    y0 = -(4 * pitch + w) / 2; zc = (TAIL['plate'][1] + TAIL['plate'][2]) / 2 - h / 2; out = []
    for i, ch in enumerate('RDSTR'):
        for st in RDSTR[ch]:
            out.append([(y0 + i * pitch + px / 3.0 * w, zc + pz / 5.0 * h) for px, pz in st])
    return out

def glass_polys():
    """Glass panes as outlines for engraving.  Canopy and rear window are top views (both halves),
    the side panes are side views."""
    wind = [(31.6, 0.0)] + [(x, LW(x)[0] - 0.55) for x in (31.6, 36.0, 42.6, 46.0, 52.0, 60.0, 70.0, 80.0, 90.0, 100.0, 110.0, 118.0, 124.4)] + [(124.4, 0.0)]
    canopy = wind + [(x, -y) for x, y in reversed(wind[1:-1])]
    rear = [(125.6, 0.0), (125.6, LW(125.6)[0] - 0.55), (130.0, LW(130.0)[0] - 0.55), (135.0, LW(135.0)[0] - 0.55), (RW_X, LW(RW_X)[0] - 0.55), (185.4, LW(185.4)[0] - 0.4), (185.4, 0.0)]
    rear_window = rear + [(x, -y) for x, y in reversed(rear[1:-1])]
    def tz(x): return LR(x)[1]
    def bz(x): return LC(x)[1]
    # front quarter light: pillar foot -> black door-frame line
    qf = [(47.2, bz(47.2) + 0.3), (55.0, tz(55.0) - 0.3), (63.0, tz(63.0) - 0.3), (72.0, tz(72.0) - 0.3), (78.5, tz(78.5) - 0.3), (83.9, tz(83.9) - 0.7),
          (69.9, bz(69.9) + 0.45), (60.0, bz(60.0) + 0.3)]
    door = [(70.7, bz(70.7) + 0.45), (84.9, tz(84.9) - 0.35)] + [(x, tz(x) - 0.3) for x in (92.6, 99.2, 105.7, 112.3, 118.8, 124.3)] + \
           [(119.3, bz(119.3) + 0.4)] + [(x, bz(x) + 0.3) for x in (112.0, 100.0, 88.0, 79.0, 75.0)]
    qr = [(120.3, bz(120.3) + 0.4), (125.4, tz(125.4) - 0.3), (131.9, tz(131.9) - 0.3), (138.4, tz(138.4) - 0.3), (145.0, tz(145.0) - 0.3),
          (149.6, tz(149.6) - 0.25), (142.6, bz(142.3) + 0.45), (131.3, bz(131.3) + 0.3)]
    return canopy, rear_window, (qf, door, qr)

# ───────────────────────── wheels and arches ─────────────────────────
WHEELS = dict(
    front=dict(x=40.75, r=15.1, w=13.2, arch=(39.1, 14.3, 17.1)),     # 295/30 R20 at 1:22.5; arch circle (x, z, r) from the side photo
    rear=dict(x=166.3, r=15.9, w=14.9, arch=(167.0, 15.9, 17.8)),     # 335/30 R21
)
