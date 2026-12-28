import bpy, os, bmesh, json
D=os.path.join(os.path.dirname(bpy.data.filepath),'frame','parts_world'); os.makedirs(D,exist_ok=True)
info={}
for o in bpy.data.objects:
    if o.type!='MESH' or o.name.startswith('SHELL forearm MILAN'): continue
    bm=bmesh.new(); bm.from_mesh(o.data); bm.transform(o.matrix_world); bmesh.ops.triangulate(bm,faces=bm.faces)
    nm=o.name.replace(' ','_'); 
    with open(os.path.join(D,nm+'.obj'),'w') as f:
        for v in bm.verts: f.write('v %.4f %.4f %.4f\n'%tuple(v.co))
        for fc in bm.faces: f.write('f %d %d %d\n'%tuple(v.index+1 for v in fc.verts))
    info[nm]=dict(v=len(bm.verts),f=len(bm.faces),nonmanifold=sum(1 for e in bm.edges if not e.is_manifold)); bm.free()
for n in ('SHOULDER pivot (rotate Z)','ELBOW pivot (rotate Z)'):
    info[n]=[list(r) for r in bpy.data.objects[n].matrix_world]
json.dump(info,open(os.path.join(D,'info.json'),'w'),indent=1); print('DONE')
