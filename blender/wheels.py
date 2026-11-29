"""
Wheels for the 200 mm 2026 Tesla Roadster model (1 Blender unit = 1 mm).

    import wheels                     # or: exec(open('.../blender/wheels.py').read())
    ob = wheels.make_wheel('WheelFrontL', 15.6, 12.6)

The wheel is built directly with bmesh (rings, quad strips and constrained-Delaunay fills that all share
their vertices), so the result is one closed manifold solid without any boolean.

Design, read from Tesla's official photos (side photo Roadster-02-Pilot, both wheels straight on; 3/4 photos
Roadster-08-End and Roadster-04-World for the relief).  The wheel is a flat "aero" wheel:
  * six silver cover panels, one per 60 degree sector, each a wedge with its tip pointing at the hub;
  * six black parallel-sided spoke channels between them, running from the hub to the rim.  One channel points
    straight up and one straight down (channels on local +Y / -Y, then every 60 degrees);
  * the edges of each cover fold down into the channels (a bevel that is narrow at the rim and wide at the tip,
    so the flat face is a slimmer, more pointed wedge than the cover outline);
  * a small dark hub cap in the middle, lower than the covers, standing on the spoke level;
  * a thin bright rim lip, then the tyre, which stands a little proud of the wheel face.

Measured on the side photo (front wheel: silver radius 119.1 px, rear 124.4 px, 9.73 px per model-mm), given as
fractions of the model tyre radius r (front 15.6 mm, rear 16.5 mm):
    silver cover radius   0.785 r front / 0.775 r rear      -> model 0.81 r - 0.5 mm
    rim lip outer edge    0.81 r  front / 0.80 r  rear      -> model 0.81 r   (tyre sidewall = 0.19 r)
    black channel width   0.165 r front / 0.155 r rear      -> model 0.16 r, constant from hub to rim
    cover outline tip     0.165 r from the centre (sharp)   -> model 0.16 r, blunted to a 0.5 mm flat
    flat-face tip         0.32 r                            -> model 0.32 r
    bevel width           0.027 r at the rim, 0.06 r mid    -> model 0.5 mm at the rim, growing to the tip
    hub cap radius        0.092 r                           -> model 0.092 r

Print rules built in (0.4 mm nozzle, 0.2 mm layers, inner face on the bed, no supports): seen from +Z the outer
face is a height field (steps and pockets that open upward, nothing overhangs); every level is a multiple of
0.2 mm below the tyre face (covers -0.4, hub cap -0.8, spoke channels -1.2); no pocket, land or boss is narrower
than 0.5 mm; 1.1 mm 45-degree chamfers on both tyre edges; blind axle hole from the inner face.
"""
import math

import bpy
import bmesh
from mathutils import Vector
from mathutils.geometry import delaunay_2d_cdt

# ── proportions (fractions of the tyre outer radius r) ──
BEAD = 0.81          # tyre inner radius on the outer face = outer edge of the rim lip
SPOKE_W = 0.16       # width of a black spoke channel
FACE_TIP = 0.32      # distance of the flat-face tip of a cover from the wheel centre
CAP_R = 0.092        # hub cap radius
N_SPOKES = 6

# ── absolute sizes in mm (print-driven) ──
TYRE_CHAMFER = 1.1   # 45-degree chamfer on both tyre edges (the lower one is the elephant-foot relief)
LIP_W = 0.5          # rim lip between the channel ends and the tyre
BEVEL_RIM = 0.5      # width of the cover bevel at the rim end
TIP_FLAT = 0.5       # the cover outline tips are cut to this width
D_COVER = 0.4        # silver covers and rim lip below the tyre face
D_BEVEL = 0.4        # drop of the cover bevel (covers -> top of the vertical channel wall)
D_CAP = 0.8          # hub cap face below the tyre face
D_FLOOR = 1.2        # spoke channels and hub floor below the tyre face
CAP_CHAMFER = 0.2
HOLE_LEAD = 0.4      # 45-degree lead-in on the axle hole (first-layer squish must not close the hole)
MIN_ROOF = 1.0       # least material left between the axle hole and the spoke channels

MATERIALS = (
    ('Tyre', (0.03, 0.03, 0.03, 1.0)),
    ('Rim', (0.62, 0.63, 0.65, 1.0)),
    ('Spoke', (0.05, 0.05, 0.06, 1.0)),
)
TYRE, RIM, SPOKE = 0, 1, 2

SEG = 240            # segments of the big circles
SEG_HOLE = 32
SEG_CAP = 48
SEG_EDGE = 10        # subdivisions of a cover edge (the bevel is a twisted strip)


def _material(name, rgba):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = rgba
    return m


def _inside(poly, x, y):
    """Even-odd point-in-polygon test; poly = [(x, y), ...]."""
    c = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def _dedup(loop):
    """Drop repeated neighbours from a closed vertex loop."""
    out = []
    for v in loop:
        if not out or out[-1] is not v:
            out.append(v)
    if len(out) > 1 and out[0] is out[-1]:
        out.pop()
    return out


def _strip(bm, a, b, mat, closed=True):
    """Quads between two vertex lists of equal length (repeated vertices give triangles)."""
    n = len(a)
    mats = mat if isinstance(mat, (list, tuple)) else [mat] * n
    for i in range(n if closed else n - 1):
        j = (i + 1) % n
        vs = []
        for v in (a[i], a[j], b[j], b[i]):
            if v not in vs:
                vs.append(v)
        if len(vs) >= 3:
            bm.faces.new(vs).material_index = mats[i]


def _fan(bm, centre, ring, mat):
    n = len(ring)
    for i in range(n):
        bm.faces.new((centre, ring[i], ring[(i + 1) % n])).material_index = mat


def _fill(bm, outer, holes, mat):
    """Triangulate the flat region between a closed vertex loop and the hole loops inside it.
    Only the given vertices are used, so the fill stays welded to its neighbours."""
    loops = [_dedup(outer)] + [_dedup(h) for h in holes]
    verts, index, edges = [], {}, []
    for lp in loops:
        ids = []
        for v in lp:
            if v not in index:
                index[v] = len(verts)
                verts.append(v)
            ids.append(index[v])
        edges += [(ids[i], ids[(i + 1) % len(ids)]) for i in range(len(ids))]
    co = [Vector((v.co.x, v.co.y)) for v in verts]
    vout, _e, fout, orig_v, _oe, _of = delaunay_2d_cdt(co, edges, [], 1, 1e-7)
    if len(vout) != len(verts) or any(len(o) != 1 for o in orig_v):
        raise RuntimeError('wheel fill: the triangulation changed the vertex set')
    vmap = [verts[o[0]] for o in orig_v]
    polys = [[(v.co.x, v.co.y) for v in lp] for lp in loops]
    for tri in fout:
        cx = sum(vout[i].x for i in tri) / len(tri)
        cy = sum(vout[i].y for i in tri) / len(tri)
        if _inside(polys[0], cx, cy) and not any(_inside(h, cx, cy) for h in polys[1:]):
            bm.faces.new([vmap[i] for i in tri]).material_index = mat


def make_wheel(name, r, w, peg_r=0.95, pin_depth=6.0, clock_deg=0.0):
    """Return a new mesh object (not linked to any collection). Local coordinates in mm: axle along local Z,
    wheel centre at the origin, visible outer face toward +Z (at z = +w/2), inner face at z = -w/2.
    r = tyre outer radius, w = tyre width.

    peg_r / pin_depth: radius and depth of the blind axle hole in the inner face (1.75 mm filament pin).
    Clocking: the six black spoke channels lie on local +Y and -Y and every 60 degrees from there, so mount the
    wheel with local Y vertical to get the photo's "one spoke straight up" (clock_deg turns the pattern about Z).
    Material slots: 0 'Tyre', 1 'Rim' (silver covers, their bevels, rim lip), 2 'Spoke' (channels, hub, cap).
    """
    zt, zb = 0.5 * w, -0.5 * w
    c = TYRE_CHAMFER
    r_bead = BEAD * r                       # tyre / rim-lip boundary
    r_ch = r_bead - LIP_W                   # radius where covers and channels end
    hw = 0.5 * SPOKE_W * r                  # half width of a channel at its floor
    o_rim = hw + BEVEL_RIM                  # half width of a channel at cover level, at the rim end
    t_face = FACE_TIP * r
    half = math.pi / N_SPOKES               # 30 degrees
    u_tip = hw / math.sin(half) + 0.5 * TIP_FLAT / math.tan(half)   # blunted outline tip
    r_cap = CAP_R * r
    z_cov, z_bev, z_cap, z_floor = zt - D_COVER, zt - D_COVER - D_BEVEL, zt - D_CAP, zt - D_FLOOR
    depth = min(pin_depth, (z_floor - zb) - MIN_ROOF)
    if not (r_cap + 0.5 <= u_tip and t_face > u_tip + 0.5 and r - c - r_bead >= 0.5 and depth > HOLE_LEAD
            and w > 2 * c + 1.0 and r_ch > t_face + 1.0):
        raise ValueError(f'make_wheel: r={r}, w={w} is outside the printable range of this design')

    bm = bmesh.new()
    cache = {}

    def V(x, y, z):
        key = (round(x, 6), round(y, 6), round(z, 6))
        v = cache.get(key)
        if v is None:
            v = cache[key] = bm.verts.new((x, y, z))
        return v

    def ring(rad, z, n=SEG):
        return [V(rad * math.cos(2 * math.pi * i / n), rad * math.sin(2 * math.pi * i / n), z) for i in range(n)]

    # ── tyre and inner face: a body of revolution ──
    r1 = ring(r_bead, z_cov)                # foot of the tyre step (rim lip level)
    r2 = ring(r_bead, zt)
    r3 = ring(r - c, zt)
    r4 = ring(r, zt - c)
    r5 = ring(r, zb + c)
    r6 = ring(r - c, zb)
    r7 = ring(r_bead, zb)
    for a, b in ((r1, r2), (r2, r3), (r3, r4), (r4, r5), (r5, r6), (r6, r7)):
        _strip(bm, a, b, TYRE)

    # ── blind axle hole in the inner face (flats of the polygon touch the nominal circle) ──
    rh = peg_r / math.cos(math.pi / SEG_HOLE)
    h1 = ring(rh + HOLE_LEAD, zb, SEG_HOLE)
    h2 = ring(rh, zb + HOLE_LEAD, SEG_HOLE)
    h3 = ring(rh, zb + depth, SEG_HOLE)
    _fill(bm, r7, [h1], SPOKE)
    _strip(bm, h1, h2, SPOKE)
    _strip(bm, h2, h3, SPOKE)
    _fan(bm, V(0, 0, zb + depth), h3, SPOKE)

    # ── outer face: covers, bevels, spoke channels ──
    # Walk once round the star-shaped pocket (channels + hub), counter-clockwise.  Every step is a "column":
    # the point on the cover-level rim of the pocket and the point below it at the foot of the bevel.
    a_hw = math.asin(hw / r_ch)             # half angle of a channel end at its floor
    a_or = math.asin(o_rim / r_ch)          # ... and at cover level
    n_arc = max(4, round(2 * a_hw / math.radians(1.5)))
    n_side = max(1, round((a_or - a_hw) / math.radians(1.5)))
    clock = math.radians(clock_deg)

    def pol(rad, ang):
        return (rad * math.cos(ang), rad * math.sin(ang))

    def lerp(p, q, t):
        return (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)

    def wedge(k):
        b = clock + 2 * half * k            # bisector of cover k (covers on 0, 60, ... degrees; channels on 30, 90, ...)
        cb, sb = math.cos(b), math.sin(b)
        rot = lambda u, v: (u * cb - v * sb, u * sb + v * cb)
        return dict(b=b, T=rot(t_face, 0.0), A=rot(u_tip, -0.5 * TIP_FLAT), B=rot(u_tip, 0.5 * TIP_FLAT),
                    Cp=pol(r_ch, b + half - a_hw), Fp=pol(r_ch, b + half - a_or),
                    Cm=pol(r_ch, b - half + a_hw), Fm=pol(r_ch, b - half + a_or))

    cols = []                               # (top xy, foot xy, material of the face that follows this column)
    for k in range(N_SPOKES):
        g, nx = wedge(k), wedge((k + 1) % N_SPOKES)
        al = g['b'] + half                  # axis of the channel after cover k
        cols.append((g['T'], g['A'], RIM))                                      # nose of the cover
        cols.append((g['T'], g['B'], RIM))
        for i in range(1, SEG_EDGE + 1):                                        # out along the cover edge
            t = i / SEG_EDGE
            cols.append((lerp(g['T'], g['Fp'], t), lerp(g['B'], g['Cp'], t), RIM) if i < SEG_EDGE
                        else (g['Fp'], g['Cp'], SPOKE))
        for j in range(1, n_side + 1):                                          # channel end wall, upper corner
            cols.append((pol(r_ch, al - a_or + (a_or - a_hw) * j / n_side) if j < n_side else g['Cp'], g['Cp'], SPOKE))
        for j in range(1, n_arc + 1):                                           # channel end wall
            p = pol(r_ch, al - a_hw + 2 * a_hw * j / n_arc) if j < n_arc else nx['Cm']
            cols.append((p, p, SPOKE))
        for j in range(1, n_side + 1):
            cols.append((pol(r_ch, al + a_hw + (a_or - a_hw) * j / n_side), nx['Cm'], SPOKE) if j < n_side
                        else (nx['Fm'], nx['Cm'], RIM))
        for i in range(1, SEG_EDGE):                                            # back in along the next cover
            t = i / SEG_EDGE
            cols.append((lerp(nx['Fm'], nx['T'], t), lerp(nx['Cm'], nx['A'], t), RIM))
    top = [V(p[0], p[1], z_cov) for p, _q, _m in cols]
    foot = [V(q[0], q[1], z_bev) for _p, q, _m in cols]
    floor = [V(q[0], q[1], z_floor) for _p, q, _m in cols]
    _strip(bm, top, foot, [m for _p, _q, m in cols])        # cover bevels (silver) and channel end walls
    _strip(bm, foot, floor, SPOKE)                          # vertical channel walls
    _fill(bm, r1, [top], RIM)                               # rim lip + the six cover faces, one flat level

    # ── hub cap: a low boss on the channel floor ──
    c1 = ring(r_cap, z_floor, SEG_CAP)
    c2 = ring(r_cap, z_cap - CAP_CHAMFER, SEG_CAP)
    c3 = ring(r_cap - CAP_CHAMFER, z_cap, SEG_CAP)
    _fill(bm, floor, [c1], SPOKE)                           # floor of the channels and the hub
    _strip(bm, c1, c2, SPOKE)
    _strip(bm, c2, c3, SPOKE)
    _fan(bm, V(0, 0, z_cap), c3, SPOKE)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    for f in bm.faces:                      # smooth the round surfaces, keep every real edge crisp
        f.smooth = True
    for e in bm.edges:
        e.smooth = len(e.link_faces) == 2 and e.calc_face_angle(0.0) < math.radians(5.0)

    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for mname, rgba in MATERIALS:
        me.materials.append(_material(mname, rgba))
    me.update()
    return bpy.data.objects.new(name, me)
