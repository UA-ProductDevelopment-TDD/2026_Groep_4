import bpy, json, os
import numpy as np
out=[]
for o in bpy.data.objects:
    if o.type!='MESH': out.append(dict(n=o.name,t=o.type,par=o.parent.name if o.parent else None)); continue
    V=np.array([list(o.matrix_world@v.co) for v in o.data.vertices][::max(1,len(o.data.vertices)//20000)])
    out.append(dict(n=o.name,v=len(o.data.vertices),hide=o.hide_viewport or o.hide_get() if hasattr(o,'hide_get') else None,hr=o.hide_render,par=o.parent.name if o.parent else None,mods=[m.type for m in o.modifiers],lo=V.min(0).round(1).tolist() if len(V) else None,hi=V.max(0).round(1).tolist() if len(V) else None))
json.dump(out,open(os.path.join(os.path.dirname(bpy.data.filepath),'frame','inspect.json'),'w'),indent=0)
print('DONE')
