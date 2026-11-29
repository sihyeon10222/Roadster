"""
Roadster humidifier — parametric build v7 (about 1:22.5, 1 Blender unit = 1 mm).

Run inside Blender:  exec(open('/Users/sihyeon/Developer/Roadster/blender/build_roadster.py').read())

Coordinates: x = 0 at the nose, + toward the tail.  y = 0 centreline (car's left = -y).  z = 0 ground.
Only parts that are 3D printed are modelled.  The 'Roadster' collection (the assembled car) and the
'Roadster_Parts' collection (the same parts laid out one by one beside the car) are deleted and rebuilt on
every run, so change the numbers below (e.g. after measuring the real parts) and re-run.

The exterior lives in body.py (feature lines measured from Tesla's official photos); wheels in wheels.py.
"""
import bpy, bmesh, math, bisect
from mathutils import Vector, Matrix

ROOT = '/Users/sihyeon/Developer/Roadster'
exec(open(ROOT + '/blender/viewlib.py').read())
exec(open(ROOT + '/blender/body.py').read())
_WH = {}
exec(compile(open(ROOT + '/blender/wheels.py').read(), 'wheels.py', 'exec'), _WH)

# ───────────────────────── parameters ─────────────────────────
P = dict(
    wall=1.2,            # shell wall (3 lines of a 0.4 nozzle)
    tub_wall=1.2,        # chassis walls: tub, wheel housings
    fit=0.3,             # clearance shell <-> chassis tub
    sill_inset=0.8,      # black lower hull sits this far inboard of the body side
    floor_z=5.5, floor_t=1.0,
    tub_top=20.0,        # chassis wall height inside the shell
    # wheels: tyre radius, width, axle x  (axle z = tyre radius); see WHEELS in body.py
    fr_r=WHEELS['front']['r'], fr_w=WHEELS['front']['w'], fr_x=WHEELS['front']['x'],
    rr_r=WHEELS['rear']['r'], rr_w=WHEELS['rear']['w'], rr_x=WHEELS['rear']['x'],
    arch_f=WHEELS['front']['arch'],     # wheel-arch circle: centre x, centre z, radius (not concentric with the tyre)
    arch_r=WHEELS['rear']['arch'],
    wheel_face_y=44.7,   # outer face of the tyres
    peg_r=0.95,          # axle = a piece of 1.75 mm filament (hole 1.9 mm)
    # tank (inner box) — integral with the chassis
    tank_x=(64.6, 142.4), tank_y=24.0, tank_top=28.0, tank_wall=1.2,
    lid_t=1.4,
    # mist parts (seller-listed sizes; re-measure when delivered)
    disc_ring_d=20.0, disc_ring_t=4.0, wick_d=8.0,
    blower=(20.0, 20.0, 6.0),
    plen_h=12.0, plen_wall=1.2,
    plenA_x=(87.5, 107.5), plenB_x=(111.5, 131.5), plen_y=19.0,
    pipe_ro=3.5, pipe_ri=2.5,                      # stand-pipes on the chassis (downward outlets, rear risers)
    tun_w=5.0, tun_wall=1.2,                       # flat-bottomed duct tunnels on the mist core
    low_out_x=(80.0, 134.0), low_out_y=28.5,       # 4 downward outlets
    rear_port_x=192.6,                             # rear risers stand just inside the tail panel
    rear_out_y=(5.05, 15.1), rear_out_z=20.4,      # 4 rear nozzles (spacing and height from the rear photos)
    nozzle_ro=2.6, nozzle_ri=2.0,                  # bigger than the real ones (3.3 mm at this scale): the mist has to get through
    fill_x=97.5, fill_y=22.3,                      # filler: hole in the lid; the tube rises to the left door glass
    pins=(121.5, 22.6),                            # water-level pins (x, |y|)
    posts=((86.0, 41.6), (143.0, 40.6)),           # string hard points (x, |y|), on the band below the side glass
    rear_panel_y=29.5, rear_panel_x=197.6,         # recessed black thruster panel: half-width, outer face
    intake_x=6.4,                                  # back wall of the black front intake, at the nose corners (the centre follows the bow)
    esp_z=9.0,                                     # underside of the ESP32 board: its USB-C sits in the lower intake
    glass_t=0.5, glass_gap=0.1,                    # glass = separate sheet glued into a recess (sheet + glue = recess depth)
    line_depth=0.3, line_w=0.35,
)

# ───────────────────────── helpers ─────────────────────────
COL = get_col('Roadster')
PARTS = get_col('Roadster_Parts')

def clear():
    for o in list(COL.objects) + list(PARTS.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    for m in list(bpy.data.meshes):
        if m.users == 0: bpy.data.meshes.remove(m)

def obj_from_bm(name, bm, material=None):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:                 # recalc can leave a closed solid inside out; the boolean solver needs outward normals
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new(name, me); COL.objects.link(o)
    if material: me.materials.append(material)
    return o

def dup(o, name):
    c = o.copy(); c.data = o.data.copy(); c.name = name; COL.objects.link(c); return c

def boolean(a, b, op, keep=False, solver='MANIFOLD'):
    """a = a <op> b.  The MANIFOLD solver is used because EXACT collapsed on this geometry."""
    m = a.modifiers.new('bool', 'BOOLEAN'); m.operation = op; m.object = b; m.solver = solver
    with bpy.context.temp_override(object=a, active_object=a, selected_objects=[a]):
        bpy.ops.object.modifier_apply(modifier=m.name)
    if not keep: bpy.data.objects.remove(b, do_unlink=True)
    return a

class Acc:
    """A list of simple closed primitives, applied to a target one boolean at a time."""
    def __init__(self): self.parts = []
    def _new(self):
        bm = bmesh.new(); self.parts.append(bm); return bm
    def box(self, x, y, z):
        bm = self._new()
        v = [bm.verts.new((a, b, c)) for a in x for b in y for c in z]
        for f in ((0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)):
            bm.faces.new([v[i] for i in f])
        return self
    def cone(self, p0, p1, r0, r1, seg=40):
        p0, p1 = Vector(p0), Vector(p1); d = p1 - p0
        M = Matrix.Translation((p0 + p1) / 2) @ d.to_track_quat('Z', 'Y').to_matrix().to_4x4()
        bmesh.ops.create_cone(self._new(), cap_ends=True, segments=seg, radius1=r0, radius2=r1, depth=d.length, matrix=M)
        return self
    def cyl(self, p0, p1, r, seg=40): return self.cone(p0, p1, r, r, seg)
    def sphere(self, p, r):
        bmesh.ops.create_uvsphere(self._new(), u_segments=24, v_segments=12, radius=r, matrix=Matrix.Translation(p))
        return self
    def tube(self, pts, r, seg=28):
        for a, b in zip(pts, pts[1:]): self.cyl(a, b, r, seg)
        for p in pts[1:-1]: self.sphere(p, r)
        return self
    def prism(self, poly, axis, a0, a1):
        """Extrude a 2-D polygon along an axis.  axis 'y': poly is (x, z); 'z': (x, y); 'x': (y, z)."""
        bm = self._new()
        mk = {'y': lambda p, a: (p[0], a, p[1]), 'z': lambda p, a: (p[0], p[1], a), 'x': lambda p, a: (a, p[0], p[1])}[axis]
        lo = [bm.verts.new(mk(p, a0)) for p in poly]; hi = [bm.verts.new(mk(p, a1)) for p in poly]
        n = len(poly)
        for i in range(n): bm.faces.new((lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]))
        bm.faces.new(lo); bm.faces.new(list(reversed(hi)))
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        return self
    def ribbon(self, pts, w, axis, a0, a1):
        """Thin strip along a 2-D polyline (for engraved panel lines)."""
        for p, q in zip(pts, pts[1:]):
            p, q = Vector(p), Vector(q); u = (q - p).normalized(); v = Vector((-u.y, u.x)) * (w / 2)
            p2 = p - u * (w / 2); q2 = q + u * (w / 2)
            self.prism([tuple(p2 + v), tuple(q2 + v), tuple(q2 - v), tuple(p2 - v)], axis, a0, a1)
        return self
    def objs(self):
        out = [obj_from_bm('tmp_part', bm) for bm in self.parts]; self.parts = []; return out
    def obj(self, name='acc', material=None):
        """Union of all parts as one object."""
        ps = self.objs(); o = ps[0]; o.name = name
        for q in ps[1:]: boolean(o, q, 'UNION')
        if material: o.data.materials.append(material)
        return o
    def add_obj(self, o):
        """Take over a finished object as one more part."""
        bm = self._new(); bm.from_mesh(o.data); bpy.data.objects.remove(o, do_unlink=True); return self
    def frustum(self, poly0, z0, poly1, z1):
        """Solid between two top-view polygons with the same number of corners (a chamfered plate edge)."""
        bm = self._new(); n = len(poly0)
        lo = [bm.verts.new((p[0], p[1], z0)) for p in poly0]; hi = [bm.verts.new((p[0], p[1], z1)) for p in poly1]
        for i in range(n): bm.faces.new((lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]))
        bm.faces.new(lo); bm.faces.new(list(reversed(hi)))
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        return self
    @property
    def empty(self): return not self.parts

def sweep_y(profile, ys, shift, name='tmp_sweep'):
    """Closed solid: the side-view polygon `profile` (x, z) placed at every y of ys and moved in x by shift(y)."""
    bm = bmesh.new(); rings = []
    for y in ys:
        dx = shift(y); rings.append([bm.verts.new((x + dx, y, z)) for (x, z) in profile])
    n = len(profile)
    for a, b in zip(rings, rings[1:]):
        for i in range(n): bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(rings[0]); bm.faces.new(list(reversed(rings[-1])))
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    return obj_from_bm(name, bm)

def inset_poly(poly, d):
    """Top-view polygon moved inward by d (corner by corner; for gently curved outlines)."""
    n = len(poly); out = []
    area = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    sg = 1.0 if area > 0 else -1.0
    for i in range(n):
        a, b, c = Vector(poly[i - 1]), Vector(poly[i]), Vector(poly[(i + 1) % n])
        u, v = (b - a).normalized(), (c - b).normalized()
        n1, n2 = Vector((-u.y, u.x)) * sg, Vector((-v.y, v.x)) * sg
        m = n1 + n2
        if m.length < 1e-6: m = n1
        m = m.normalized(); k = d / max(m.dot(n1), 0.35)
        out.append(tuple(b + m * k))
    return out

# ───────────────────────── front end (chassis): fascia, intake, splitter ─────────────────────────
def nose_face_x(z): return XF + (ZN - z) * (1.8 / (ZN - 12.3))     # raked nose plane of the body (before the bow)
def nose_shift(y): return bow(XF, y)                               # the whole fascia follows the bow of the nose
NOSE_YS = [-30.6 + 1.8 * i for i in range(35)]
def fascia_profile(xw, tw):
    """Side view (x, z) of the nose between the cheeks, from the splitter's edge to the back of the intake wall.
    Heights from the front photos: splitter edge 7.3, intake 8.8-14.9, split line 15, panel up to the light bar."""
    return [(2.75, P['floor_z']), (1.65, 6.6), (1.25, 7.35),                 # splitter: 45-degree underside, thin edge
            (4.9, 8.8), (xw, 8.9),                                           # its top runs up into the intake floor
            (xw, 14.9 - (xw - (nose_face_x(14.9) + 0.9))),                   # back wall of the intake, up to the 45-degree ceiling
            (nose_face_x(14.9) + 0.9, 14.9), (nose_face_x(15.3) + 0.82, 15.3),   # lip under the split line (set back)
            (nose_face_x(15.3) + 0.4, 15.3), (nose_face_x(19.6) + 0.4, 19.6),    # upper fascia panel
            (xw + tw, 19.6), (xw + tw, P['floor_z'])]
def nose_clip(grow=0.0):
    """Front view of the opening between the shell's cheeks (the fascia fills it with 0.3 mm of play)."""
    g = grow; pts = [(27.3 + g, 19.9 + g), (29.6 + g, 11.0), (29.6 + g, P['floor_z'] - 1)]
    return Acc().prism([(-y, z) for y, z in pts] + [(y, z) for y, z in reversed(pts)], 'x', -8.0, 12.0).obj('tmp_clip')
def splitter_outline():
    """Top view of the splitter blade: under the nose, round the corners and back to the front wheel arches."""
    half = [(1.25 + nose_shift(y), y) for y in (0.0, 4.0, 8.0, 12.0, 16.0, 20.0, 24.0, 27.0)]
    half += [(1.5, 29.2), (2.6, 30.6), (4.4, 31.9), (10.0, 35.8), (16.0, 40.0), (20.0, 42.8), (22.5, 44.3)]
    return [(x, -y) for x, y in reversed(half[1:])] + half + [(24.0, 44.3), (24.0, -44.3)]

def apply_acc(target, acc, op):
    if acc.empty: return target
    if op == 'INTERSECT':
        return boolean(target, acc.obj('tmp_acc'), op)
    for q in acc.objs(): boolean(target, q, op)
    return target

def section_env(x, d):
    """Innermost envelope of the sections within ±d along x (keeps wall thickness on surfaces facing x)."""
    ss = [section(x - d), section(x), section(x + d)]
    out = []
    for k in range(NPT):
        y = min(s[k][0] for s in ss)
        z = min(s[k][1] for s in ss) if k < NPT - 1 else ss[1][k][1]
        out.append((y, z))
    return out

def offset_half(pts, d):
    """Inward offset of a half-section polyline (A..end), mirrored about y = 0.
    Each segment is shifted by d; neighbouring shifted lines are intersected.  A short segment between two
    convex corners can shrink past zero — it is then dropped, and its two points land on the same spot."""
    full = [Vector((-y, z)) for (y, z) in reversed(pts[1:])] + [Vector(p) for p in pts]
    n = len(full)
    segs = []                                              # (index, point on the shifted line, direction)
    for i in range(n - 1):
        e = full[i + 1] - full[i]
        if e.length < 1e-6: continue
        u = e.normalized(); segs.append((i, full[i] + Vector((u.y, -u.x)) * d, u))
    def meet(sa, sb):
        (_, pa, ua), (_, pb, ub) = sa, sb
        c = ua.x * ub.y - ua.y * ub.x
        if abs(c) < 1e-9: return pb.copy()
        w = pb - pa; t = (w.x * ub.y - w.y * ub.x) / c
        return pa + ua * t
    while True:
        k = len(segs)
        v = [segs[0][1].copy()] + [meet(segs[j], segs[j + 1]) for j in range(k - 1)]
        v.append(segs[-1][1] + segs[-1][2] * (full[-1] - full[segs[-1][0]]).length)
        worst, wj = 1e-7, -1
        for j in range(k):
            l = (v[j + 1] - v[j]).dot(segs[j][2])
            if l < worst and 0 < j < k - 1: worst, wj = l, j
        if wj < 0: break
        segs.pop(wj)
    out = []
    for i in range(n):                                     # original vertex i sits between segments i-1 and i
        j = max([q for q in range(len(segs)) if segs[q][0] < i] or [-1])
        out.append(tuple(v[j + 1]))
    return out[n // 2:]

def loft(stations):
    """stations: list of (x, half_pts) -> closed solid as a bmesh (stations 1 mm apart, see body.py).
    The nose bow of body.py is applied to every vertex."""
    bm = bmesh.new(); rings = []
    for x, half in stations:
        ring = [(-y, z) for (y, z) in reversed(half[1:])] + list(half)
        rings.append([bm.verts.new((x + bow(x, y), y, z)) for (y, z) in ring])
    m = len(rings[0]); mid = m // 2
    for a, b in zip(rings, rings[1:]):
        for j in range(m - 1):
            if j >= mid:   # right half; the left half uses the mirrored diagonal so the body stays symmetric
                bm.faces.new((a[j], a[j + 1], b[j + 1])); bm.faces.new((a[j], b[j + 1], b[j]))
            else:
                bm.faces.new((a[j], a[j + 1], b[j])); bm.faces.new((a[j + 1], b[j + 1], b[j]))
        bm.faces.new((a[m - 1], a[0], b[0])); bm.faces.new((a[m - 1], b[0], b[m - 1]))      # underside
    caps = [bm.faces.new(rings[0]), bm.faces.new(list(reversed(rings[-1])))]                # end caps
    bmesh.ops.triangulate(bm, faces=caps)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5)
    bmesh.ops.dissolve_degenerate(bm, dist=1e-6, edges=bm.edges[:])
    return bm

def body_solid(name='body'):
    return obj_from_bm(name, loft([(x, section(x)) for x in XS]))

def inner_solid(d, name):
    """Body offset inward by d, with a vertical skirt down to SKIRT_Z (so the bottom stays open)."""
    x_first, x_last = X0 + d + 0.6, XN - d
    xs = [x_first] + [x for x in XS if x_first + 0.3 < x < x_last - 0.3] + [x_last]
    stations = []
    for x in xs:
        pts = section_env(x, d)
        pts = pts + [(pts[-1][0], SKIRT_Z)]
        stations.append((x, offset_half(pts, d)))
    return obj_from_bm(name, loft(stations))

def zbox(z0, z1):
    return Acc().box((-20, 230), (-70, 70), (z0, z1)).obj('zbox')

def wheel_data():
    return ((P['fr_x'], P['fr_r'], P['fr_w'], P['arch_f']), (P['rr_x'], P['rr_r'], P['rr_w'], P['arch_r']))

def arch_cyls(extra_r=0.0, inner_y_shift=0.0, y_far=60.0):
    """Cylinders along y at the 4 wheel arches (for arches, wells and housings)."""
    a = Acc()
    for (ax, r, w, (cx, cz, cr)) in wheel_data():
        y_in = P['wheel_face_y'] - w - 1.5 - inner_y_shift
        for s in (1, -1):
            a.cyl((cx, s * y_in, cz), (cx, s * y_far, cz), cr + extra_r, seg=96)
    return a

def arch_tears(extra_r=0.0, inner_y_shift=0.0, y_far=60.0):
    """Like arch_cyls, but with a 45-degree peak instead of the top of the circle: a closed wheel housing that
    still prints without support (the shell cuts the peak off where the fender is lower)."""
    a = Acc()
    for (ax, r, w, (cx, cz, cr)) in wheel_data():
        y_in = P['wheel_face_y'] - w - 1.5 - inner_y_shift; rr = cr + extra_r
        poly = [(cx + rr * math.cos(t), cz + rr * math.sin(t)) for t in (math.radians(135 + 270 * i / 72) for i in range(73))]
        poly.append((cx, cz + rr * math.sqrt(2)))
        for s in (1, -1): a.prism(poly, 'y', *sorted((s * y_in, s * y_far)))
    return a

def nm_edges(o):
    bm = bmesh.new(); bm.from_mesh(o.data)
    n = sum(1 for e in bm.edges if not e.is_manifold); vol = bm.calc_volume(); bm.free()
    return n, vol

def shade(o, creases=False):
    """Smooth shading, with sharp edges only where the car has a real crease: the feature lines listed in
    CREASES (body.py) when `creases` is set, and every edge that turns by more than 32 degrees (cut edges,
    recess walls, engraved lines)."""
    me = o.data
    bm = bmesh.new(); bm.from_mesh(me)                     # merge the boolean's coplanar slivers
    bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(0.05), verts=bm.verts[:], edges=bm.edges[:], delimit={'MATERIAL'})
    def on_crease(v):
        """Bit mask of the crease lines this vertex lies on."""
        y = abs(v.co.y); z = v.co.z; x = unbow(v.co.x, y); m = 0
        for i, (line, xa, xb) in enumerate(CREASES):
            if xa - 0.01 <= x <= xb + 0.01:
                ly, lz = line(x)
                if abs(ly - y) < 0.03 and abs(lz - z) < 0.03: m |= 1 << i
        return m
    flag = {v.index: on_crease(v) for v in bm.verts} if creases else {}
    for e in bm.edges:
        if len(e.link_faces) != 2: e.smooth = False; continue
        a = e.calc_face_angle(0.0)                         # an edge is a crease when it runs along one of the lines (not across two)
        e.smooth = not (a > math.radians(32) or (creases and a > math.radians(2.0) and flag[e.verts[0].index] & flag[e.verts[1].index]))
    for f in bm.faces: f.smooth = True
    bm.to_mesh(me); bm.free()
    used = {f.material_index for f in me.polygons}             # drop the empty material slots the booleans leave behind
    for i in reversed(range(len(me.materials))):
        if i not in used: me.materials.pop(index=i)            # (Blender renumbers the faces itself)
    me.update()

# ───────────────────────── 1:1 cutting templates for the glass sheets ─────────────────────────
def write_glass_templates(path, fill_xyz=None):
    """Flat patterns of the glass recesses (SVG in millimetres).  Windscreen + roof and the rear window are
    unrolled along the centreline; the side panes are laid onto their best-fit plane."""
    import numpy as np
    canopy, rear_window, (qf, door, qr) = glass_polys()
    def densify(poly, step=1.5):
        out = []; n = len(poly)
        for i in range(n):
            p = Vector(poly[i]); q = Vector(poly[(i + 1) % n]); k = max(1, int((q - p).length / step))
            out += [tuple(p + (q - p) * j / k) for j in range(k)]
        return out
    x0 = 31.5; h = 0.5
    xs = [x0 + i * h for i in range(int((XT - x0) / h) + 2)]; arc = [0.0]
    for a, b in zip(xs, xs[1:]): arc.append(arc[-1] + math.hypot(b - a, L0(b)[1] - L0(a)[1]))
    def s_of(x):
        i = min(max(int((x - x0) / h), 0), len(xs) - 2); return arc[i] + (arc[i + 1] - arc[i]) * (x - xs[i]) / h
    def lat(x, y):
        pts = section(x)[:I_LW + 1]; ay = abs(y); l = 0.0
        for (ya, za), (yb, zb) in zip(pts, pts[1:]):
            seg = math.hypot(yb - ya, zb - za)
            if ay <= yb or yb == pts[-1][0]:
                l += seg * (ay - ya) / max(yb - ya, 1e-9); break
            l += seg
        return math.copysign(l, y)
    pieces = [('canopy', [(s_of(x), lat(x, y)) for x, y in densify(canopy)], None, 0.0),
              ('rear_window', [(s_of(x), lat(x, y)) for x, y in densify(rear_window)], None, 0.0)]
    def on_band(x, z):
        return np.array((x, glass_side_y(x, z), z))
    for nm, poly in (('quarter_front', qf), ('door', door), ('quarter_rear', qr)):
        P3 = np.array([on_band(x, z) for x, z in densify(poly)]); c = P3.mean(0)
        n = np.linalg.svd(P3 - c)[2][2]
        ux = np.array((1.0, 0, 0)); ux = ux - n * ux.dot(n); ux /= np.linalg.norm(ux); vy = np.cross(n, ux)
        if vy[2] < 0: vy = -vy
        flat = [(float((q - c).dot(ux)), float((q - c).dot(vy))) for q in P3]
        dev = float(np.abs((P3 - c) @ n).max())
        hole = None
        if nm == 'door' and fill_xyz is not None:
            q = np.array((fill_xyz[0], abs(fill_xyz[1]), fill_xyz[2])); hole = (float((q - c).dot(ux)), float((q - c).dot(vy)))
        pieces.append((nm, flat, hole, dev))
    def bb(pts): return min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">',
           '<rect width="210" height="297" fill="white"/>',
           '<g font-family="sans-serif" font-size="3.5" fill="black">',
           '<text x="12" y="12" font-size="5">Roadster 200 mm — 유리 재단 도안 (실제 크기, 100%로 인쇄)</text>',
           '<text x="12" y="18">모든 도안은 차 바깥에서 본 모양입니다. 선의 안쪽을 따라 자르세요. 시트 두께 %.1f mm 기준.</text>' % P['glass_t']]
    def draw(pts, ox, oy, label, hole=None, mirror=False):
        x0_, y0_, x1_, y1_ = bb(pts); w = x1_ - x0_
        def tr(p):
            u = (x1_ - p[0]) if mirror else (p[0] - x0_)
            return ox + u, oy + (y1_ - p[1])
        d = ' '.join(('M' if i == 0 else 'L') + '%.2f %.2f' % tr(p) for i, p in enumerate(pts)) + ' Z'
        out.append('<path d="%s" fill="#e8e8e8" stroke="black" stroke-width="0.15"/>' % d)
        if hole:
            hx, hy = tr(hole); out.append('<circle cx="%.2f" cy="%.2f" r="2.5" fill="white" stroke="black" stroke-width="0.15"/>' % (hx, hy))
        out.append('<text x="%.1f" y="%.1f">%s</text>' % (ox, oy + (y1_ - y0_) + 5, label))
        return w, y1_ - y0_
    info = []
    w, hgt = draw(pieces[0][1], 14, 28, '① 앞유리 + 지붕 유리 (브론즈) — 왼쪽이 앞'); info.append(('canopy', w, hgt, 0.0))
    w2, h2 = draw(pieces[1][1], 14 + w + 10, 28, '② 뒷유리 (검정) — 왼쪽이 앞'); info.append(('rear_window', w2, h2, 0.0))
    oy = 28 + max(hgt, h2) + 22
    for side, mirror in (('왼쪽', False), ('오른쪽', True)):
        ox = 14
        for nm, label in (('quarter_front', '앞 쪽창'), ('door', '문 유리'), ('quarter_rear', '뒤 쪽창')):
            _, flat, hole, dev = next(p for p in pieces if p[0] == nm)
            w, hgt = draw(flat, ox, oy, '%s %s%s' % (side, label, ' (구멍 = 급수구 Ø5)' if (hole and not mirror) else ''), hole if not mirror else None, mirror)
            if not mirror: info.append((nm, w, hgt, dev))
            ox += w + 12
        oy += 36
    out.append('<line x1="20" y1="%.1f" x2="70" y2="%.1f" stroke="black" stroke-width="0.3"/>' % (oy, oy))
    for xx in (20, 70): out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="black" stroke-width="0.3"/>' % (xx, oy - 2, xx, oy + 2))
    out.append('<text x="74" y="%.1f">이 선이 정확히 50 mm여야 합니다 (인쇄 배율 확인)</text>' % (oy + 1.2))
    out.append('</g></svg>')
    open(path, 'w', encoding='utf-8').write('\n'.join(out))
    return info

# ───────────────────────── colours (viewport only: the print is one colour and gets painted) ─────────────────────────
def _in_poly(poly, a, b):
    inside = False; n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > b) != (y2 > b) and a < (x2 - x1) * (b - y1) / (y2 - y1) + x1: inside = not inside
    return inside

def paint(target, body, rules):
    """Give faces of `target` a material by where they sit: rules are (test(centre, normal, depth, aligned), material);
    depth = distance below the body's outer surface, aligned = the face is parallel to that surface (a recess floor)."""
    from mathutils.bvhtree import BVHTree
    bmb = bmesh.new(); bmb.from_mesh(body.data); bvh = BVHTree.FromBMesh(bmb)
    me = target.data
    def slot(m):
        for i, q in enumerate(me.materials):
            if q == m: return i
        me.materials.append(m); return len(me.materials) - 1
    idx = [0] * len(me.polygons)
    for f in me.polygons:
        hit = bvh.find_nearest(f.center)
        d = hit[3] if hit[3] is not None else 0.0
        al = hit[1] is not None and abs(hit[1].dot(f.normal)) > 0.75
        c = f.center if al else f.center + f.normal * 0.3     # recess walls: look just inside the recess
        paint.raw = f.center
        for test, m in rules:
            if test(c, f.normal, d, al): idx[f.index] = slot(m); break
    me.polygons.foreach_set('material_index', idx); me.update(); bmb.free()

def layout_parts(items):
    """The same parts once more, one by one, in a row beside the car (linked copies: they follow every rebuild)."""
    for name, src, loc in items:
        o = bpy.data.objects.new('Part_' + name, src.data); o.location = loc; PARTS.objects.link(o)

# ───────────────────────── build ─────────────────────────
def build():
    if bpy.context.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')
    setup_scene(); clear()
    W, FIT = P['wall'], P['fit']
    fz, ft = P['floor_z'], P['floor_t']
    M_body = mat('BodyWhite', (0.84, 0.85, 0.86, 1))
    M_ch = mat('ChassisBlack', (0.045, 0.045, 0.05, 1))
    M_core = mat('CoreBlue', (0.13, 0.24, 0.42, 1))
    M_cap = mat('CapOrange', (0.50, 0.30, 0.11, 1))
    M_glass = mat('GlassBronze', (0.16, 0.10, 0.06, 1))
    M_dark = mat('GlassBlack', (0.02, 0.02, 0.025, 1))
    M_red = mat('LightRed', (0.80, 0.03, 0.03, 1))
    M_lamp = mat('LightWhite', (1.0, 1.0, 1.0, 1))
    M_plate = mat('NumberPlate', (0.72, 0.72, 0.70, 1))
    M_amber = mat('Amber', (0.95, 0.45, 0.05, 1))
    M_line = mat('PanelLine', (0.30, 0.30, 0.31, 1))
    M_skin = mat('PrintSupport', (0.45, 0.70, 0.95, 1))

    # ── Shell ──
    body = body_solid()
    shell = dup(body, 'Shell'); shell.data.materials.append(M_body)
    boolean(shell, inner_solid(W, 'in_shell'), 'DIFFERENCE')

    gd, ld, lw = P['glass_t'] + P['glass_gap'], P['line_depth'], P['line_w']
    in_g = inner_solid(gd, 'tmp_in_g'); in_l = inner_solid(ld, 'tmp_in_l'); in_p = inner_solid(0.4, 'tmp_in_p')
    def engrave(acc, inner):
        """Cut the shell down to `inner` inside the given prisms (recess for a glued sheet, or a paint-mask step)."""
        tool = acc.obj('tmp_tool'); boolean(tool, inner, 'DIFFERENCE', keep=True)   # the tool reaches far outside the body,
        boolean(shell, tool, 'DIFFERENCE')                                           # so the cut has no coplanar faces
    canopy, rear_window, side_polys = glass_polys()
    g = Acc().prism(canopy, 'z', 20, 70).prism(rear_window, 'z', 20, 70)
    for poly in side_polys:
        g.prism(poly, 'y', 15, 60).prism(poly, 'y', -60, -15)
    engrave(g, in_g)                                                    # glass = separate sheets, glued in
    engrave(Acc().prism(MARKER, 'y', 15, 60).prism(MARKER, 'y', -60, -15), in_p)   # side-marker blade
    engrave(Acc().prism(TAIL_SIDE, 'y', 30, 60).prism(TAIL_SIDE, 'y', -60, -30), in_p)   # dark panel on the tail side
    engrave(Acc().prism(headlight_slot(1), 'z', 10, 60).prism(headlight_slot(-1), 'z', 10, 60), in_g)   # slim headlights across the fender-top panels
    engrave(Acc().prism(SIDE_MARKER_R, 'y', 30, 60).prism(SIDE_MARKER_R, 'y', -60, -30), in_g)          # red marker lights on the tail corners
    ln = Acc()
    for path in (DOOR_FRONT, DOOR_REAR, TRUNK_CUT):
        ln.ribbon(path, lw, 'y', 15, 60).ribbon(path, lw, 'y', -60, -15)
    hy = LW(FRUNK_X)[0] - 0.3
    ln.ribbon([(FRUNK_X, -hy), (FRUNK_X, hy)], lw, 'z', 10, 60)       # panel line across the bonnet
    for s in (1, -1):
        ln.ribbon([(x, s * y) for x, y in TRUNK_ARC], lw, 'z', 30, 60)                                       # boot-lid gap: an arc across the rear deck
        ln.prism(DOOR_HANDLE, 'y', *sorted((s * 15, s * 60)))                                                # flush door handle

    # filler port: a hole in the left door glass, in line with the filler tube of the mist core
    fx = P['fill_x']; tt = P['tank_top']; zl = tt + P['lid_t']
    (ry, rz_), (sy, sz_) = LR(fx), LC(fx)
    gp = Vector((0.48 * ry + 0.52 * sy, 0.48 * rz_ + 0.52 * sz_))       # point on the glass, in the (y, z) plane
    gn = Vector((rz_ - sz_, sy - ry)).normalized()                      # outward normal of the glass
    fill_lid = Vector((fx, -P['fill_y'], zl))
    fill_axis = (Vector((fx, -gp.x, gp.y)) - fill_lid).normalized()
    fill_top = Vector((fx, -gp.x, gp.y)) - fill_axis * (W + 1.6) / max(fill_axis.dot(Vector((0, -gn.x, gn.y))), 0.5)

    cuts = arch_cyls()                                                  # wheel arches
    for (px, py) in P['posts']:                                         # string holes
        for s in (1, -1): cuts.cyl((px, s * py, 20), (px, s * py, 70), 0.7, seg=16)
    cuts.cyl(fill_lid + fill_axis * 6, fill_lid + fill_axis * 40, 2.2, seg=24)
    # open the nose below the light bar and between the two light legs: the black fascia of the chassis shows
    cuts.prism([(-27.6, 20.2), (27.6, 20.2), (29.9, 11.0), (29.9, -5.0), (-29.9, -5.0), (-29.9, 11.0)], 'x', -5.0, XF + 1.8 + W + 0.7)
    cuts.box((XT - 0.6, XT + 2), (-39.6, 39.6), TAIL['slot'])          # black slot of the full-width tail light
    apply_acc(shell, cuts, 'DIFFERENCE')
    # Break-away skins that close the wheel arches while printing (the shell stands on its tail, so the
    # arch tops would otherwise need tall supports).  0.5 mm thick, 0.25 mm clear of the arch edge.
    skin_ = boolean(inner_solid(0.35, 'ArchSkins'), inner_solid(0.85, 'tmp_sk_b'), 'DIFFERENCE')
    boolean(skin_, body, 'INTERSECT', keep=True)
    disc = Acc()
    for (ax, r, w, (cx, cz, cr)), tabs in zip(wheel_data(), ((-8, 10, 34, 60), (36, 50, 66, 80))):
        for s in (1, -1):
            disc.cyl((cx, s * 20, cz), (cx, s * 60, cz), cr - 0.25, seg=96)
            for a in tabs:                                              # tabs on the tail side of each arch (printed first)
                ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
                disc.cyl((cx + cr * ca, s * 20, cz + cr * sa), (cx + cr * ca, s * 60, cz + cr * sa), 1.0, seg=12)
    apply_acc(skin_, disc, 'INTERSECT')
    skin_.data.materials.clear(); skin_.data.materials.append(M_skin)
    plate = Acc()                                                       # body-colour panel under the tail light + number plate
    plate.prism(TAIL['panel'] + [(-y, z) for y, z in reversed(TAIL['panel'])], 'x', XT - W, XT)
    pl_y, pl_z0, pl_z1 = TAIL['plate']
    plate.box((XT - 0.8, XT), (-pl_y, pl_y), (pl_z0, pl_z1))           # US plate, 305 x 152 mm, flush with the tail
    plate.box((XT - 0.9, XT), (-36.4, 36.4), TAIL['bar'])              # the red light bar: a rib in the slot, flush with the tail (= on the print bed)
    apply_acc(shell, plate, 'UNION')
    engrave(ln, in_l)                                                   # panel lines, door handles
    tail_eng = Acc()                                                    # the tail is flat (it lies on the print bed): engrave it directly
    for st in plate_strokes(): tail_eng.ribbon(st, 0.42, 'x', XT - 0.3, XT + 2)            # 'RDSTR' on the number plate
    tail_eng.ribbon([(-pl_y, pl_z0 + 3.2), (-pl_y, pl_z1), (pl_y, pl_z1), (pl_y, pl_z0 + 3.2)], 0.35, 'x', XT - 0.3, XT + 2)   # edge of the plate where it lies on the panel
    tail_eng.prism([(-0.8, 33.0), (0.8, 33.0), (0.0, 31.9)], 'x', XT - 0.3, XT + 2)         # small marker above the plate
    apply_acc(shell, tail_eng, 'DIFFERENCE')
    for o in (in_g, in_l, in_p): bpy.data.objects.remove(o, do_unlink=True)

    def rec(d): return 0.08 < d < gd + 0.25
    paint(shell, body, [
        (lambda c, n, d, al: rec(d) and c.z > 25 and _in_poly(rear_window, c.x, c.y), M_dark),
        (lambda c, n, d, al: rec(d) and c.z > 25 and _in_poly(canopy, c.x, c.y), M_glass),
        (lambda c, n, d, al: rec(d) and abs(c.y) > 15 and any(_in_poly(p, c.x, c.z) for p in side_polys), M_glass),
        (lambda c, n, d, al: 0.08 < d < 0.6 and abs(c.y) > 30 and c.x < 57.5 and _in_poly(MARKER, c.x, c.z), M_amber),
        (lambda c, n, d, al: 0.3 < d < 0.85 and abs(c.y) > 30 and c.x > 185 and _in_poly(inset_poly(SIDE_MARKER_R, -0.25), c.x, c.z) and (d > 0.5 or not al), M_red),
        (lambda c, n, d, al: 0.08 < d < 0.6 and abs(c.y) > 30 and _in_poly(TAIL_SIDE, c.x, c.z), M_dark),
        (lambda c, n, d, al: 0.08 < d < 0.6 and abs(c.y) > 30 and _in_poly(MARKER, c.x, c.z), M_dark),
        (lambda c, n, d, al: rec(d) and c.z > 20 and c.x < 16 and (_in_poly(headlight_slot(1), c.x, c.y) or _in_poly(headlight_slot(-1), c.x, c.y)), M_lamp),
        (lambda c, n, d, al: c.x > XT - 0.05 and TAIL['bar'][0] < c.z < TAIL['bar'][1] and abs(c.y) < 36.45, M_red),
        (lambda c, n, d, al: c.x > XT - 0.75 and TAIL['slot'][0] - 0.1 < c.z < TAIL['slot'][1] + 0.1 and abs(c.y) < 39.7 and 0.02 < d < 1.0, M_dark),
        (lambda c, n, d, al: n.x > 0.8 and XT - 0.45 < paint.raw.x < XT - 0.15 and abs(c.y) < pl_y + 0.4 and pl_z0 < c.z < 33.2, M_line),
        (lambda c, n, d, al: c.x > XT - 0.05 and abs(c.y) < pl_y and pl_z0 < c.z < pl_z1, M_plate),
        (lambda c, n, d, al: d < 0.05 and n.x < -0.6 and c.x < 4.8 and c.z > 11.5, M_lamp),
        (lambda c, n, d, al: al and 0.2 < d < 0.42, M_line),
    ])

    # ── Chassis ──
    TW = P['tub_wall']
    off_sill = inner_solid(P['sill_inset'], 'off_sill')
    off_tub = inner_solid(W + FIT, 'off_tub')
    off_cav = inner_solid(W + FIT + TW, 'off_cav')

    ch = boolean(off_sill, zbox(fz, 60), 'INTERSECT'); ch.name = 'Chassis'
    boolean(ch, body, 'DIFFERENCE', keep=True)                          # visible black lower hull
    tub_full = boolean(dup(off_tub, 'tub_full'), zbox(fz, 60), 'INTERSECT')    # everything that fits in the shell
    xr = P['rear_panel_x']; rpy = P['rear_panel_y']; xi = P['intake_x']
    keep = Acc()
    keep.box((-20, 230), (-70, 70), (fz - 1, P['tub_top']))                     # the tub below tub_top ...
    keep.box((188, 230), (-70, 70), (fz - 1, 38.0))                             # ... the tall rear panel ...
    keep.parts += arch_tears(extra_r=TW, inner_y_shift=TW, y_far=47.0).parts      # ... and the wheel housings: closed liners, so the
                                                                                #     inside of the car cannot be seen through the arches
    tub = boolean(dup(tub_full, 'tub'), keep.obj('keep'), 'INTERSECT')
    boolean(ch, tub, 'UNION')
    cav = boolean(off_cav, zbox(fz + ft, 60), 'INTERSECT')
    apply_acc(cav, arch_tears(extra_r=TW - 0.05, inner_y_shift=TW - 0.05), 'DIFFERENCE')
    rake = [(186.1, -5.0), (186.1, 13.0), (188.5, 15.4), (XT, 33.3), (206.0, 33.3), (206.0, -5.0)]     # side view of the cut behind the rear wheels
    rake_in = [(x - 1.1 * TW, z) for x, z in rake]
    pod_y = rpy + 0.6
    apply_acc(cav, Acc().prism(rake_in, 'y', pod_y - TW, 60).prism(rake_in, 'y', -60, -(pod_y - TW)), 'DIFFERENCE')
    cav_keep = Acc()                                                    # keep the two visible black walls TW thick
    cav_keep.box((xr - TW, 230), (-70, 70), (-5, 80))                   #   tail panel
    cav_keep.add_obj(sweep_y([(-20, -5), (xi + TW, -5), (xi + TW, 80), (-20, 80)], [-70.0] + NOSE_YS + [70.0], nose_shift))   #   intake back wall (bowed)
    apply_acc(cav, cav_keep, 'DIFFERENCE')
    boolean(ch, cav, 'DIFFERENCE')
    apply_acc(ch, Acc().prism(rake, 'y', pod_y, 60).prism(rake, 'y', -60, -pod_y), 'DIFFERENCE')
    apply_acc(ch, arch_tears(), 'DIFFERENCE')                           # wheel wells

    trim = Acc().box((xr, 206), (-rpy, rpy), (fz + ft, 60))             # recessed thruster panel
    nose_gap = sweep_y([(-8, fz - 1), (xi + TW, fz - 1), (xi + TW, 30), (-8, 30)], NOSE_YS, nose_shift)   # the nose between the cheeks is rebuilt below
    trim.add_obj(boolean(nose_gap, nose_clip(0.02), 'INTERSECT'))
    trim.box((XT - W - FIT, 206), (-41.0, 41.0), (27.45, 60))           # room for the shell's panel under the tail light
    apply_acc(ch, trim, 'DIFFERENCE')

    tx0, tx1 = P['tank_x']; ty = P['tank_y']; tw = P['tank_wall']
    pro, pri = P['pipe_ro'], P['pipe_ri']
    lo_y = P['low_out_y']; rpx = P['rear_port_x']
    rz = P['rear_out_z']; nro, nri = P['nozzle_ro'], P['nozzle_ri']
    low_ports = [(lx, s * lo_y) for lx in P['low_out_x'] for s in (1, -1)]
    rear_ports = [(rpx, s * ry) for ry in P['rear_out_y'] for s in (1, -1)]
    plen_centres = [sum(P['plenA_x']) / 2, sum(P['plenB_x']) / 2]
    add = Acc()
    add.box((tx0 - tw, tx1 + tw), (-ty - tw, -ty), (fz, tt)).box((tx0 - tw, tx1 + tw), (ty, ty + tw), (fz, tt))
    add.box((tx0 - tw, tx0), (-ty - tw, ty + tw), (fz, tt)).box((tx1, tx1 + tw), (-ty - tw, ty + tw), (fz, tt))
    # nose: upper fascia panel, lip + split line, lower intake with the sensor housing, splitter running up into it
    add.add_obj(boolean(sweep_y(fascia_profile(xi, TW), NOSE_YS, nose_shift), nose_clip(), 'INTERSECT'))
    fx15, fx16 = nose_face_x(15.95) + 0.4 + nose_shift(0), nose_face_x(16.5) + 0.4 + nose_shift(0)
    add.prism([(nose_face_x(14.9) + 0.9 + nose_shift(0), 14.9), (fx15 - 0.42, 15.95), (fx16 - 0.42, 16.5), (fx16 + 0.3, 16.5)], 'y', -1.3, 1.3)   # sensor housing on the split line
    so = splitter_outline()                                             # splitter blade round the corners: thin edge, 45-degree underside
    sp_o = Acc().frustum(inset_poly(so, 1.1), fz, so, 6.6).prism(so, 'z', 6.6, 7.35).obj('tmp_spl')
    spi = [(xi + TW + 0.2, 0.0), (xi + TW + 0.2, 26.5), (12.0, 31.2), (18.0, 35.8), (24.5, 39.6), (24.5, 0.0)]      # ... hollow inside: the front bay stays free
    boolean(sp_o, Acc().prism(spi + [(x, -y) for x, y in reversed(spi[1:-1])], 'z', fz + ft, fz + 5).obj('tmp_spi'), 'DIFFERENCE')
    add.add_obj(sp_o)
    ez = P['esp_z']; ex = xi + nose_shift(0) - 1.4                      # ESP32: on two rails, its USB-C looks out of the lower intake
    for s_ in (1, -1): add.box((ex + 3.0, ex + 21.0), tuple(sorted((s_ * 5.0, s_ * 6.6))), (fz + ft - 0.1, ez))
    # Stand-pipes: every duct of the mist core ends in a port that drops onto one of these (spigot on top).
    for (px_, py_p) in low_ports + rear_ports:
        add.cyl((px_, py_p, fz), (px_, py_p, tt), pro, seg=40)
        add.cyl((px_, py_p, tt - 0.1), (px_, py_p, tt + 0.7), pro - 0.4, seg=40)
    for (px_, py_p) in rear_ports:                                      # tie the rear risers into the tail panel
        add.box((px_ + 1.5, xr - 0.3), (py_p - 3.0, py_p + 3.0), (fz, tt - 0.5))
    for cx in plen_centres:                                             # wick cups: hold the wicks upright under the discs
        add.cyl((cx, 0, fz), (cx, 0, tt - 1.0), P['wick_d'] / 2 + 1.5, seg=40)
    # ── tail: thruster box in the recessed panel (heights from the rear photos) ──
    ns = (P['rear_out_y'][1] - P['rear_out_y'][0])
    x0p = xr - 0.1; fan_z = 15.1; box_z0 = 11.6
    add.prism([(x0p, 21.9), (xr + 1.7, 23.6), (xr + 1.7, 27.4), (x0p, 27.4)], 'y', -29.2, 29.2)       # black shelf under the bumper panel; its 45-degree underside is the bar the nozzles hang from
    for s in (1, -1):                                                                                 # side pods of the box, down to the diffuser
        add.prism([(x0p, 9.1), (xr + 1.7, 10.8), (xr + 1.7, 27.4), (x0p, 27.4)], 'y', *sorted((s * 21.6, s * 26.0)))
        add.prism([(s * 21.7, 19.6), (s * 21.7, 20.8), (s * 18.9, 22.6), (s * 17.7, 22.6)], 'x', x0p, xr + 0.9)     # chamfered corners of the box frame
        add.prism([(s * 21.7, 15.4), (s * 21.7, 14.2), (s * 19.5, 12.3), (s * 18.3, 12.3)], 'x', x0p, xr + 0.9)
    add.prism([(x0p, box_z0 - 0.9), (xr + 0.9, box_z0), (xr + 0.9, box_z0 + 0.8), (x0p, box_z0 + 0.8)], 'y', -21.7, 21.7)   # bottom bar of the box
    for cy in (-ns, 0.0, ns): add.box((x0p, xr + 1.2), (cy - 0.4, cy + 0.4), (box_z0 + 0.4, fan_z + 2.2))                  # strakes between the fans
    for cy in (-2 * ns, -ns, 0.0, ns, 2 * ns): add.box((x0p, xr + 0.9), (cy - 0.4, cy + 0.4), (fz, box_z0 - 0.4))          # diffuser strakes below the box
    for ry in P['rear_out_y']:
        for s in (1, -1):
            add.cyl((xr - TW + 0.1, s * ry, rz), (XT + 1.2, s * ry, rz), nro, seg=40)               # nozzle pipe, standing proud of the tail
            add.cyl((x0p, s * ry, fan_z), (xr + 0.9, s * ry, fan_z), 2.6, seg=40)                   # fan housing under each nozzle
    # downward thruster nozzles (shape only - the mist comes out of the four outlets under the floor)
    for s in (1, -1):
        add.box((56.4, 63.2), tuple(sorted((s * 35.8, s * 43.5))), (fz, 11.3))                      # pocket in the sill behind the front wheel ...
        add.cyl((187.1, s * 39.0, 9.2), (187.1, s * 39.0, 15.0), 1.4, seg=24)                       # ... and a scarf-cut pipe behind the rear wheel
    apply_acc(ch, add, 'UNION')
    posts = Acc()
    for (px, py) in P['posts']:
        for s in (1, -1): posts.cyl((px, s * py, fz), (px, s * py, 60), 2.2, seg=24)
    po = boolean(posts.obj('posts'), tub_full, 'INTERSECT', keep=True)
    boolean(ch, po, 'UNION')

    cut = Acc()
    for (px, py) in P['posts']:
        for s in (1, -1):
            cut.cyl((px, s * py, 9), (px, s * py, 70), 0.6, seg=16)                 # string bore
            cut.box((px - 1.2, px + 1.2), tuple(sorted((s * (py - 4), s * (py - 0.2)))), (fz + ft, fz + ft + 4.5))  # knot pocket
    for (ax, r, w, arch) in wheel_data():                                           # axle holes for 1.75 mm filament pins
        y_in = P['wheel_face_y'] - w - 1.5
        for s in (1, -1): cut.cyl((ax, s * (y_in - TW - 1), r), (ax, s * (y_in + 1), r), P['peg_r'], seg=16)
    for (px_, py_p) in low_ports:
        cut.cyl((px_, py_p, -1), (px_, py_p, tt + 2), pri, seg=32)                  # downward outlet = pipe bore
    for (px_, py_p) in rear_ports:
        cut.cyl((px_, py_p, fz + ft), (px_, py_p, tt + 2), pri, seg=32)             # riser bore
        cut.cyl((px_, py_p, rz), (206, py_p, rz), nri, seg=32)                      # nozzle bore out through the tail panel
        cut.cyl((px_, py_p, -1), (px_, py_p, fz + ft + 0.5), 0.6, seg=12)           # condensate drain under each riser
    for ry in P['rear_out_y']:
        for s in (1, -1): cut.cyl((xr + 0.01, s * ry, fan_z), (xr + 3, s * ry, fan_z), 2.0, seg=40)   # hollow of the fan housing
    for cx in plen_centres:
        cut.cyl((cx, 0, fz + ft), (cx, 0, tt), P['wick_d'] / 2 + 0.3, seg=32)       # wick cup bore
        cut.box((cx - 8, cx + 8), (-1.25, 1.25), (fz + ft + 0.4, 21.0))             # water slots
        cut.box((cx - 1.25, cx + 1.25), (-8, 8), (fz + ft + 0.4, 21.0))
    for yy in (-19, -14, 14, 19):                                                   # air intake slits (front bay)
        cut.box((8, 20), (yy - 1.25, yy + 1.25), (0, fz + ft + 0.01))
    for yy in (-ns, 0, ns):                                                         # air intake slits (rear bay)
        cut.box((183.0, 188.4), (yy - 1.25, yy + 1.25), (0, fz + ft + 0.01))
    cut.box((ex - 0.6, xi + TW + 1), (-9.4, 9.4), (ez - 0.05, ez + 1.4))             # the ESP32 board's edge passes through the intake wall ...
    cut.box((ex - 0.6, xi + TW + 1), (-5.0, 5.0), (ez + 1.3, ez + 4.6))              # ... with its USB-C socket: reachable from the lower intake
    for lx, dx in zip(P['low_out_x'], (-6.8, 6.8)):                                 # LED pockets beside the downward outlets
        for s in (1, -1):
            cut.box((lx + dx - 1.4, lx + dx + 1.4), (s * lo_y - 1.4, s * lo_y + 1.4), (fz - 1, fz + 0.6))
            cut.cyl((lx + dx, s * lo_y, fz - 1), (lx + dx, s * lo_y, fz + ft + 1), 0.8, seg=12)      # wire hole
    for ly in (-ns, 0.0, ns):                                                       # LED pockets between the rear nozzles
        cut.box((xr - 0.7, xr + 3), (ly - 1.4, ly + 1.4), (rz - 1.4, rz + 1.4))
        cut.cyl((xr - 4, ly, rz), (xr + 1, ly, rz), 0.8, seg=12)
    cut.box((XT - 1.2, XT + 3), (-7.0, 7.0), (23.9, 28.0))                          # the number plate hangs down in front of the shelf
    for s in (1, -1):
        cut.box((57.6, 62.0), tuple(sorted((s * 37.0, s * 47.0))), (fz - 1, 10.3))                  # open pocket for the front thruster nozzle
        cut.prism([(186.1, 4.0), (186.1, 10.6), (192.0, 16.5), (192.0, 4.0)], 'y', *sorted((s * 36.0, s * 42.0)))  # scarf cut of the rear one (prints without support)
    apply_acc(ch, cut, 'DIFFERENCE')
    hubs = Acc()
    for s in (1, -1):                                                               # front thruster nozzle: a pipe standing in its pocket
        hubs.cyl((59.8, s * 40.6, fz), (59.8, s * 40.6, 10.4), 1.5, seg=24)
    for ry in P['rear_out_y']:
        for s in (1, -1): hubs.cyl((xr - 0.1, s * ry, fan_z), (xr + 0.7, s * ry, fan_z), 0.75, seg=20)
    apply_acc(ch, hubs, 'UNION')
    ch.data.materials.clear(); ch.data.materials.append(M_ch)
    bpy.data.objects.remove(off_tub, do_unlink=True)

    # ── Mist core: lid + 2 plenums + duct tunnels.  Flat underside (prints lid-down, no supports). ──
    pw, ph, py_ = P['plen_wall'], P['plen_h'], P['plen_y']
    bl = P['blower']; tun_w, tun_t = P['tun_w'], P['tun_wall']
    s_ = Acc(); b_ = Acc()
    s_.box((tx0 - tw, tx1 + tw), (-ty - tw, ty + tw), (tt, zl))                     # lid
    pB1 = P['plenB_x'][1] + pw
    s_.box((tx1 + tw, pB1 + 0.5 + bl[0] + 1.0), (-bl[1] / 2 - 2, bl[1] / 2 + 2), (tt, zl))   # blower B shelf
    for (xa, xb), cx in zip((P['plenA_x'], P['plenB_x']), plen_centres):
        s_.box((xa - pw, xb + pw), (-py_ - pw, -py_), (zl, zl + ph)).box((xa - pw, xb + pw), (py_, py_ + pw), (zl, zl + ph))
        s_.box((xa - pw, xa), (-py_ - pw, py_ + pw), (zl, zl + ph)).box((xb, xb + pw), (-py_ - pw, py_ + pw), (zl, zl + ph))
        s_.cyl((cx, 0, zl), (cx, 0, zl + 3.2), P['disc_ring_d'] / 2 + 1.0, seg=48)  # disc pocket ring
    xA0 = P['plenA_x'][0] - pw
    blA_x = (xA0 - 0.5 - bl[0], xA0 - 0.5); blB_x = (pB1 + 0.5, pB1 + 0.5 + bl[0])
    for (xa, xb) in (blA_x, blB_x):                                                 # blower locating rails
        for s in (1, -1):
            s_.box((xa, xb), tuple(sorted((s * (bl[1] / 2 + 0.2), s * (bl[1] / 2 + 1.2)))), (zl, zl + 1.5))
    # Duct tunnels: flat floor on the print bed, channel floor level with the lid top, arched roof.
    zs = zl + tun_w / 2                                                             # spring line of the arch
    def tunnel(path, port):
        ro_, ri_ = tun_w / 2 + tun_t, tun_w / 2
        for (p, q) in zip(path, path[1:]):
            p2, q2 = Vector(p), Vector(q); u = (q2 - p2).normalized(); v = Vector((-u.y, u.x))
            s_.prism([tuple(p2 + v * ro_), tuple(q2 + v * ro_), tuple(q2 - v * ro_), tuple(p2 - v * ro_)], 'z', tt, zs)
            s_.cyl((p[0], p[1], zs), (q[0], q[1], zs), ro_, seg=28)
            b_.prism([tuple(p2 + v * ri_), tuple(q2 + v * ri_), tuple(q2 - v * ri_), tuple(p2 - v * ri_)], 'z', zl, zs)
            b_.cyl((p[0], p[1], zs), (q[0], q[1], zs), ri_, seg=24)
        for p in path[1:]:
            s_.cyl((p[0], p[1], tt), (p[0], p[1], zs), ro_, seg=28).sphere((p[0], p[1], zs), ro_)
            b_.cyl((p[0], p[1], zl), (p[0], p[1], zs), ri_, seg=24).sphere((p[0], p[1], zs), ri_)
        if port:                                                                    # the port sits on a stand-pipe spigot
            b_.cyl((path[-1][0], path[-1][1], tt - 1), (path[-1][0], path[-1][1], zs), ri_, seg=24)
            b_.cyl((path[-1][0], path[-1][1], tt - 1), (path[-1][0], path[-1][1], tt + 0.85), P['pipe_ro'] - 0.4 + 0.15, seg=32)
    yt = bl[1] / 2 + 0.9 + tun_w / 2 + tun_t                                        # rear trunks pass beside blower B
    for s in (1, -1):
        tunnel([(91, s * (py_ - 1.5)), (91, s * lo_y), (P['low_out_x'][0], s * lo_y)], True)
        tunnel([(104, s * (py_ - 1.5)), (104, s * lo_y), (P['low_out_x'][1], s * lo_y)], True)
        tunnel([(P['plenB_x'][1] - 1.5, s * yt), (rpx - 9.5, s * yt), (rpx, s * P['rear_out_y'][1])], True)
        tunnel([(rpx - 13.5, s * yt), (rpx - 5.5, s * P['rear_out_y'][0]), (rpx, s * P['rear_out_y'][0])], True)
    s_.cyl(fill_lid - fill_axis * 0.5, fill_top, 2.8, seg=28)                       # filler tube up to the door glass
    core = s_.obj('MistCore', M_core)

    for cx in plen_centres:
        b_.cyl((cx, 0, zl - 0.01), (cx, 0, zl + 5), P['disc_ring_d'] / 2 + 0.2, seg=48)       # disc seat
        b_.cyl((cx, 0, tt - 1), (cx, 0, zl + 1), P['wick_d'] / 2 + 0.3, seg=32)              # wick hole
        b_.box((cx - 1.5, cx + 1.5), (py_ - 0.5, py_ + pw + 0.5), (zl + ph - 2.5, zl + ph + 1))  # wire notch
    b_.box((xA0 - 1, xA0 + pw + 1), (-6, 6), (zl + 0.8, zl + 5.3))                               # blower A -> plenum A
    b_.box((pB1 - pw - 1, pB1 + 1), (-6, 6), (zl + 0.8, zl + 5.3))                               # blower B -> plenum B
    b_.cyl(fill_lid - fill_axis * 4, fill_top + fill_axis * 1, 2.0, seg=24)                      # filler bore, through the lid
    px_, py2 = P['pins']
    for s in (1, -1): b_.cyl((px_, s * py2, tt - 2), (px_, s * py2, zl + 1), 0.55, seg=12)       # water-level pins
    apply_acc(core, b_, 'DIFFERENCE')
    hol = Acc()                                                                                  # keep the plenums hollow
    for (xa, xb) in (P['plenA_x'], P['plenB_x']):
        hol.box((xa + 2.6, xb - 2.6), (-py_ + 2.6, py_ - 2.6), (zl + 3.3, zl + ph + 1))
    hol.box((-20, 230), (-70, 70), (zl + ph, 80))                                                # nothing above the plenum rims
    hol.box((-20, 230), (-70, 70), (-30, tt))                                                    # nothing below the lid: flat underside
    apply_acc(core, hol, 'DIFFERENCE')

    # ── Plenum cap ──
    c_ = Acc()
    c_.box((P['plenA_x'][0] - pw, P['plenB_x'][1] + pw), (-py_ - pw, py_ + pw), (zl + ph, zl + ph + 1.2))
    for (xa, xb) in (P['plenA_x'], P['plenB_x']):
        c_.box((xa + 0.2, xb - 0.2), (-py_ + 0.2, py_ - 0.2), (zl + ph - 1.2, zl + ph))
    cap = c_.obj('PlenumCap', M_cap)
    ch2 = Acc()
    for (xa, xb) in (P['plenA_x'], P['plenB_x']):
        ch2.box((xa + 1.4, xb - 1.4), (-py_ + 1.4, py_ - 1.4), (zl + ph - 2, zl + ph))
    apply_acc(cap, ch2, 'DIFFERENCE')

    # ── Wheels: six silver cover wedges between six black spokes (wheels.py) ──
    wheels = []
    for nm, (ax, r, w, arch) in zip(('Front', 'Rear'), wheel_data()):
        for s, side in ((1, 'R'), (-1, 'L')):
            wh = _WH['make_wheel'](f'Wheel{nm}{side}', r, w, peg_r=P['peg_r'])
            COL.objects.link(wh)
            yc = s * (P['wheel_face_y'] - w / 2)
            # wheel-local Z (outer face) -> world ±y, wheel-local Y (the spoke that points up) -> world z
            wh.data.transform(Matrix(((-s, 0, 0, ax), (0, 0, s, yc), (0, 1, 0, r), (0, 0, 0, 1))))
            wh.data.update()
            wheels.append(wh)

    bpy.data.objects.remove(tub_full, do_unlink=True)
    bpy.data.objects.remove(body, do_unlink=True)
    for o in list(COL.objects):
        if o.name.startswith(('posts', 'tmp_')): bpy.data.objects.remove(o, do_unlink=True)
    for o, m in ((core, M_core), (cap, M_cap)):
        o.data.materials.clear(); o.data.materials.append(m)
    shade(shell, creases=True)

    # ── bought parts (seller-listed sizes): built only for the clash check, then deleted ──
    old = bpy.data.collections.get('Parts_ref')
    if old:
        for o in list(old.objects): bpy.data.objects.remove(o, do_unlink=True)
        bpy.data.collections.remove(old)
    M_g = mat('PartGreen', (0.2, 0.75, 0.35, 1))
    zf = fz + ft + 0.2
    ghosts = {
        'ref_ESP32C3': Acc().box((ex, ex + 22.5), (-9, 9), (ez, ez + 1.2)).box((ex, ex + 7.5), (-4.6, 4.6), (ez + 1.0, ez + 4.2))
                             .box((xi + TW + 0.6, ex + 22.5), (-9, 9), (ez + 1.0, ez + 4.2)),   # board, USB-C socket (faces the nose intake), parts behind the wall
        'ref_Buck': Acc().box((28, 53), (-21, -1), (zf, zf + 6)),
        'ref_MosfetBoard': Acc().box((28, 48), (2, 17), (zf, zf + 4)),
        'ref_DriverBoardA': Acc().box((147, 182), (2, 21), (zf, zf + 4)),
        'ref_DriverBoardB': Acc().box((147, 182), (-21, -2), (zf, zf + 4)),
        'ref_BlowerA': Acc().box(blA_x, (-bl[1] / 2, bl[1] / 2), (zl + 0.05, zl + 0.05 + bl[2])),
        'ref_BlowerB': Acc().box(blB_x, (-bl[1] / 2, bl[1] / 2), (zl + 0.05, zl + 0.05 + bl[2])),
        'ref_DiscA': Acc().cyl((plen_centres[0], 0, zl + 0.05), (plen_centres[0], 0, zl + 0.05 + P['disc_ring_t']), P['disc_ring_d'] / 2, seg=40),
        'ref_DiscB': Acc().cyl((plen_centres[1], 0, zl + 0.05), (plen_centres[1], 0, zl + 0.05 + P['disc_ring_t']), P['disc_ring_d'] / 2, seg=40),
    }
    gobjs = []
    for nm, a in ghosts.items():
        gobjs.append(a.obj(nm, M_g))

    def overlap(a, b):
        t = dup(a, 'ov'); boolean(t, b, 'INTERSECT', keep=True)
        v = nm_edges(t)[1] if len(t.data.polygons) else 0.0
        if v > 0.5:
            mn, mx = bbox([t]); print(f"      overlap at x {mn.x:.1f}..{mx.x:.1f}  y {mn.y:.1f}..{mx.y:.1f}  z {mn.z:.1f}..{mx.z:.1f}")
        bpy.data.objects.remove(t, do_unlink=True); return v

    # ── report ──
    printed = [o for o in COL.objects if o not in gobjs and o is not skin_]
    print(f"{'part':14s} {'non-manifold':>12s} {'volume cm3':>10s} {'PETG g':>7s}   bbox (mm)")
    for o in printed:
        n, vol = nm_edges(o); mn, mx = bbox([o])
        print(f"{o.name:14s} {n:12d} {vol/1000:10.2f} {vol/1000*1.27:7.1f}   x {mn.x:.1f}..{mx.x:.1f}  y {mn.y:.1f}..{mx.y:.1f}  z {mn.z:.1f}..{mx.z:.1f}")
    tank_ml = (tx1 - tx0) * 2 * ty * (tt - fz - ft) / 1000
    print(f"tank volume (to the brim): {tank_ml:.0f} ml")
    print("clash check (overlap volume in mm3, 0 = clear):")
    pr = [(core, shell), (core, ch), (cap, shell), (cap, core), (ch, shell)]
    pr += [(w, ch) for w in wheels[::2]] + [(w, shell) for w in wheels[::2]]
    for g_ in gobjs: pr += [(g_, shell), (g_, ch), (g_, core)]
    bad = 0
    for a, b in pr:
        v = overlap(a, b)
        if v > 0.5: bad += 1; print(f"   CLASH {a.name} x {b.name}: {v:.1f}")
    print(f"   {len(pr)} pairs checked, {bad} clashes")
    hole_pt = fill_lid + fill_axis * ((gp.y - fill_lid.z) / fill_axis.z)
    print("glass sheet templates (flat size in mm, max deviation from flat):")
    for nm, w_, h_, dev in write_glass_templates(ROOT + '/templates/glass_templates.svg', tuple(hole_pt)):
        print(f"   {nm:14s} {w_:6.1f} x {h_:5.1f}   out-of-flat {dev:.2f}")
    for g_ in gobjs: bpy.data.objects.remove(g_, do_unlink=True)
    shade(shell, creases=True)
    # ── the parts once more, one by one, beside the car (Roadster_Parts collection) ──
    COL.objects.unlink(skin_); PARTS.objects.link(skin_)               # arch skins: printed with the shell, shown only on the loose shell
    skin_.name = 'Part_ShellArchSkins'; skin_.location = (0, -130, 0)
    wf = next(o for o in wheels if o.name == 'WheelFrontL'); wr = next(o for o in wheels if o.name == 'WheelRearL')
    wy = -380 + P['wheel_face_y']
    layout_parts([('Shell', shell, (0, -130, 0)), ('Chassis', ch, (0, -250, -fz)), ('MistCore', core, (-40, -350, -tt)),
                  ('PlenumCap', cap, (-60, -420, -(zl + P['plen_h'] - 1.2))),
                  ('WheelFront', wf, (50, wy - 40, 0)), ('WheelFront2', wf, (50, wy - 60, 0)),
                  ('WheelRear', wr, (-40, wy - 40, 0)), ('WheelRear2', wr, (-40, wy - 60, 0))])

build()
