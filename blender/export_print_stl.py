"""Export every printed part to stl/ in its print orientation.  Run inside Blender after build_roadster.py."""
import bpy, os, glob
from mathutils import Matrix, Vector
ROOT='/Users/sihyeon/Developer/Roadster'
col=bpy.data.collections['Roadster']
for f in glob.glob(ROOT+'/stl/*.stl'): os.remove(f)
# print orientation for each part: rows of the rotation matrix (new X, new Y, new Z) in model axes
ORI = {
  'Shell':       ('shell',          ((0,-1,0),(0,0,1),(-1,0,0))),   # standing on its tail
  'Chassis':     ('chassis',        ((1,0,0),(0,1,0),(0,0,1))),     # floor on the bed
  'MistCore':    ('mist_core',      ((1,0,0),(0,1,0),(0,0,1))),     # lid on the bed (flat underside)
  'PlenumCap':   ('plenum_cap',     ((1,0,0),(0,-1,0),(0,0,-1))),   # plate on the bed
  'WheelFrontR': ('wheel_front_x2', ((1,0,0),(0,0,-1),(0,1,0))),    # inner face on the bed
  'WheelRearR':  ('wheel_rear_x2',  ((1,0,0),(0,0,-1),(0,1,0))),
}
bpy.context.view_layer.update()
for o in bpy.context.scene.objects: o.select_set(False)
for name,(fn,rows) in ORI.items():
    src=col.objects[name]; t=src.copy(); t.data=src.data.copy(); bpy.context.scene.collection.objects.link(t)
    if name == 'Shell':      # the break-away arch skins are printed with the shell (they sit beside the loose shell in Roadster_Parts)
        import bmesh
        bm = bmesh.new(); bm.from_mesh(t.data); bm.from_mesh(bpy.data.objects['Part_ShellArchSkins'].data); bm.to_mesh(t.data); bm.free()
    M=Matrix(rows).to_4x4(); t.data.transform(M)
    mn=Vector((min(v.co[i] for v in t.data.vertices) for i in range(3))); mx=Vector((max(v.co[i] for v in t.data.vertices) for i in range(3)))
    t.data.transform(Matrix.Translation((-(mn.x+mx.x)/2, -(mn.y+mx.y)/2, -mn.z)))
    t.select_set(True); bpy.context.view_layer.objects.active=t
    bpy.ops.wm.stl_export(filepath=f'{ROOT}/stl/{fn}.stl', export_selected_objects=True)
    print(f"{fn:16s} {mx.x-mn.x:6.1f} x {mx.y-mn.y:6.1f} x {mx.z-mn.z:6.1f} mm (print orientation)")
    bpy.data.objects.remove(t, do_unlink=True)
