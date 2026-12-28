#!/usr/bin/env python3
"""AIT campus GLB -> COLLADA/SDF assets + Nav2 map. Usage: convert_glb.py input.glb"""
import sys,os,io,struct,json,numpy as np
from PIL import Image, ImageDraw
SRC=sys.argv[1] if len(sys.argv)>1 else 'AIT_Virtual_Campus.glb'
d=open(SRC,'rb').read()
n=struct.unpack_from('<I',d,12)[0]; J=json.loads(d[20:20+n]); BIN=d[20+n+8:]
CT={5120:np.int8,5121:np.uint8,5122:np.int16,5123:np.uint16,5125:np.uint32,5126:np.float32}
NC={'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4,'MAT4':16}
def acc(i):
    a=J['accessors'][i];bv=J['bufferViews'][a['bufferView']]
    t=CT[a['componentType']];k=NC[a['type']];sz=np.dtype(t).itemsize*k
    off=bv.get('byteOffset',0)+a.get('byteOffset',0);st=bv.get('byteStride',sz)
    raw=np.frombuffer(BIN,np.uint8,st*(a['count']-1)+sz,off)
    r=np.lib.stride_tricks.as_strided(raw,(a['count'],sz),(st,1)).copy().view(t).reshape(a['count'],k)
    if a.get('normalized'): r=r.astype(np.float32)/np.iinfo(t).max
    return r
def qm(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def trs(t,r,s):
    M=np.eye(4);M[:3,:3]=qm(r)@np.diag(s);M[:3,3]=t;return M
def local(nd):
    if 'matrix' in nd: return np.array(nd['matrix']).reshape(4,4).T
    return trs(nd.get('translation',[0,0,0]),nd.get('rotation',[0,0,0,1]),nd.get('scale',[1,1,1]))
def walk():
    def rec(i,P,path):
        nd=J['nodes'][i];M=P@local(nd);yield i,nd,M,path
        for c in nd.get('children',[]): yield from rec(c,M,path+[i])
    for r in J['scenes'][0]['nodes']: yield from rec(r,np.eye(4),[])

ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MD=os.path.join(ROOT,'models/ait_campus')
SKY_EXTENT=599.0                      # sky dome / star field are replaced by Gazebo's sky
C=np.array([[1,0,0],[0,0,-1],[0,1,0]],float)   # glTF Y-up -> Gazebo Z-up (proper rotation)
s2l=lambda c:np.where(c<=0.04045,c/12.92,((c+0.055)/1.055)**2.4)
l2s=lambda c:np.where(c<=0.0031308,c*12.92,1.055*np.power(np.maximum(c,0),1/2.4)-0.055)

mats={}; textures={}; groups={}; col=[]; skipped={}
def skip(why,n=1): skipped[why]=skipped.get(why,0)+n

def material(mi):
    m=J['materials'][mi]; pb=m.get('pbrMetallicRoughness',{})
    f=np.array(pb.get('baseColorFactor',[1,1,1,1]),float)
    bt=pb.get('baseColorTexture'); tex=None
    alpha=f[3] if m.get('alphaMode')=='BLEND' else 1.0
    if bt:
        img=J['textures'][bt['index']]['source']; key=(img,tuple(np.round(f[:3],3)))
        if key not in textures:
            bv=J['bufferViews'][J['images'][img]['bufferView']]; o=bv.get('byteOffset',0)
            a=np.asarray(Image.open(io.BytesIO(BIN[o:o+bv['byteLength']])).convert('RGBA'),float)/255
            a[...,:3]=l2s(s2l(a[...,:3])*f[:3])          # bake colour tint (linear space)
            im=Image.fromarray((a*255+.5).astype(np.uint8))
            if im.getextrema()[3][0]==255: im=im.convert('RGB')
            name=f'tex_{len(textures):02d}.png'; im.save(os.path.join(MD,'materials/textures',name)); textures[key]=name
        tex=textures[key]; rgb=(1,1,1)
    else: rgb=tuple(np.round(l2s(f[:3]),4))
    em=tuple(np.round(l2s(np.array(m.get('emissiveFactor',[0,0,0]),float)),4))
    key=(tex,rgb,round(float(alpha),3),em)
    mats.setdefault(key,f'm{len(mats):03d}')
    tt=(bt or {}).get('extensions',{}).get('KHR_texture_transform',{})
    return key,tt,float(alpha),m.get('doubleSided',False)

for i,nd,M,path in walk():
    if 'mesh' not in nd: continue
    Ms=[M]; ext=nd.get('extensions',{}).get('EXT_mesh_gpu_instancing')
    if ext:
        a={k:acc(v) for k,v in ext['attributes'].items()}; n=len(next(iter(a.values())))
        g=lambda k,j,d: a[k][j] if k in a else d
        Ms=[M@trs(g('TRANSLATION',j,[0,0,0]),g('ROTATION',j,[0,0,0,1]),g('SCALE',j,[1,1,1])) for j in range(n)]
    for p in J['meshes'][nd['mesh']]['primitives']:
        mode=p.get('mode',4)
        if mode!=4: skip('line primitives (invisible highlight outlines)' if mode==1 else 'point primitives (stars)'); continue
        P=acc(p['attributes']['POSITION']).astype(float)
        N=acc(p['attributes']['NORMAL']).astype(float) if 'NORMAL' in p['attributes'] else None
        T=acc(p['attributes']['TEXCOORD_0']).astype(float) if 'TEXCOORD_0' in p['attributes'] else np.zeros((len(P),2))
        I=(acc(p['indices']).ravel() if 'indices' in p else np.arange(len(P))).astype(int).reshape(-1,3)
        if 'material' not in p: skip('sky dome (custom shader, no material)'); continue
        m_=J['materials'][p['material']]; pb_=m_.get('pbrMetallicRoughness',{})
        if ('--keep-proxies' not in sys.argv and 'KHR_materials_unlit' in m_.get('extensions',{}) and 'baseColorTexture' not in pb_
                and pb_.get('baseColorFactor',[1,1,1,1])==[1,1,1,1] and len(P)==24):
            skip('plain white unlit boxes (click-target proxies)'); continue
        key,tt,alpha,ds=material(p['material'])
        if alpha<=0.001: skip('fully transparent triangle meshes'); continue
        rot=tt.get('rotation',0); sc=np.array(tt.get('scale',[1,1])); of=np.array(tt.get('offset',[0,0]))
        t=T*sc
        t=t@np.array([[np.cos(rot),-np.sin(rot)],[np.sin(rot),np.cos(rot)]])+of
        t=np.c_[t[:,0],1-t[:,1]]                              # COLLADA V origin is bottom-left
        for Mi in Ms:
            R=C@Mi[:3,:3]; W=P@R.T+C@Mi[:3,3]
            if N is None:
                fn=np.cross(P[I[:,1]]-P[I[:,0]],P[I[:,2]]-P[I[:,0]]); n0=np.zeros_like(P)
                for k in range(3): np.add.at(n0,I[:,k],fn)
            else: n0=N
            nw=n0@np.linalg.pinv(R); nw/=np.maximum(np.linalg.norm(nw,axis=1,keepdims=True),1e-12)
            F=I[:,::-1] if np.linalg.det(R)<0 else I
            tri=W[F]; vn=nw[F]; uv=t[F]
            if ds: tri=np.r_[tri,tri[:,::-1]]; vn=np.r_[vn,-vn[:,::-1]]; uv=np.r_[uv,uv[:,::-1]]
            groups.setdefault(key,[]).append((tri,vn,uv))
            zlo,zhi=W[:,2].min(),W[:,2].max()
            far=np.abs(W[:,:2]).max()>270          # distant backdrop hills
            if far: skip('collision: distant backdrop meshes (visual only)')
            elif zhi<0.15: skip('collision: flat ground layers (covered by ground box)')
            elif '--kerb-collision' not in sys.argv and p['material']==3 and zhi<0.3 and np.ptp(W[:,:2],axis=0).max()>40:
                skip('collision: continuous road kerbs (block intersections)')
            elif ext and zlo>2.0: skip('collision: overhead instanced parts (tree canopies, lamp heads)')
            else: col.append(W[I])

# ---------- COLLADA ----------
fmt=lambda a,d=4:' '.join(f'{x:.{d}f}' for x in np.ravel(a))
def src(i,a,names):
    k=len(names)
    return (f'<source id="{i}"><float_array id="{i}-a" count="{a.size}">{fmt(a,5)}</float_array><technique_common>'
            f'<accessor source="#{i}-a" count="{len(a)}" stride="{k}">'+''.join(f'<param name="{n}" type="float"/>' for n in names)+'</accessor></technique_common></source>')
def geom(gid,tri,vn,uv,mat):
    x=f'<geometry id="{gid}" name="{gid}"><mesh>'; idx=[]; inp=''
    sets=[('p',tri.reshape(-1,3),'XYZ','VERTEX'),('n',vn.reshape(-1,3),'XYZ','NORMAL')]
    if uv is not None: sets.append(('t',uv.reshape(-1,2),'ST','TEXCOORD'))
    for k,(sfx,arr,names,sem) in enumerate(sets):
        u,inv=np.unique(np.round(arr,5),axis=0,return_inverse=True); idx.append(inv.ravel())
        x+=src(f'{gid}-{sfx}',u,names)
        ref=f'{gid}-v' if sem=='VERTEX' else f'{gid}-{sfx}'
        inp+=f'<input semantic="{sem}" source="#{ref}" offset="{k}"'+(' set="0"' if sem=='TEXCOORD' else '')+'/>'
    x+=f'<vertices id="{gid}-v"><input semantic="POSITION" source="#{gid}-p"/></vertices>'
    p=' '.join(map(str,np.stack(idx,1).ravel()))
    ma=f' material="{mat}"' if mat else ''
    return x+f'<triangles count="{len(tri)}"{ma}>{inp}<p>{p}</p></triangles></mesh></geometry>'
def dae(path,libs,geoms,nodes):
    open(path,'w').write('<?xml version="1.0" encoding="utf-8"?>\n<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
     '<asset><created>2026-12-26T00:00:00Z</created><modified>2026-12-26T00:00:00Z</modified><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
     +libs+'<library_geometries>'+''.join(geoms)+'</library_geometries><library_visual_scenes><visual_scene id="S">'+''.join(nodes)+
     '</visual_scene></library_visual_scenes><scene><instance_visual_scene url="#S"/></scene></COLLADA>\n')

imgs=''; eff=''; mlib=''; geoms=[]; nodes=[]
for name in textures.values(): imgs+=f'<image id="{name[:-4]}"><init_from>../materials/textures/{name}</init_from></image>'
for key,mid in mats.items():
    if key not in groups: continue
    tex,rgb,alpha,em=key; par=''
    if tex:
        t=tex[:-4]
        par=(f'<newparam sid="{mid}-sf"><surface type="2D"><init_from>{t}</init_from></surface></newparam>'
             f'<newparam sid="{mid}-sm"><sampler2D><source>{mid}-sf</source><wrap_s>WRAP</wrap_s><wrap_t>WRAP</wrap_t></sampler2D></newparam>')
        dif=f'<texture texture="{mid}-sm" texcoord="UV"/>'
    else: dif=f'<color>{fmt(rgb)} 1</color>'
    tr=f'<transparent opaque="A_ONE"><color>1 1 1 1</color></transparent><transparency><float>{alpha}</float></transparency>' if alpha<1 else ''
    eff+=(f'<effect id="{mid}-fx"><profile_COMMON>{par}<technique sid="c"><lambert><emission><color>{fmt(em)} 1</color></emission>'
          f'<diffuse>{dif}</diffuse>{tr}</lambert></technique></profile_COMMON></effect>')
    mlib+=f'<material id="{mid}" name="{mid}"><instance_effect url="#{mid}-fx"/></material>'
    tri,vn,uv=(np.concatenate([g[k] for g in groups[key]]) for k in range(3))
    geoms.append(geom('g'+mid,tri,vn,uv,mid))
    bind=f'<bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/>' if tex else ''
    nodes.append(f'<node id="n{mid}"><instance_geometry url="#g{mid}"><bind_material><technique_common><instance_material symbol="{mid}" target="#{mid}">{bind}</instance_material></technique_common></bind_material></instance_geometry></node>')
dae(os.path.join(MD,'meshes/campus_visual.dae'),f'<library_images>{imgs}</library_images><library_effects>{eff}</library_effects><library_materials>{mlib}</library_materials>',geoms,nodes)

ct=np.concatenate(col)
area=np.linalg.norm(np.cross(ct[:,1]-ct[:,0],ct[:,2]-ct[:,0]),axis=1); ct=ct[area>1e-8]
fn=np.cross(ct[:,1]-ct[:,0],ct[:,2]-ct[:,0]); fn/=np.linalg.norm(fn,axis=1,keepdims=True)
dae(os.path.join(MD,'meshes/campus_collision.dae'),'',[geom('col',ct,np.repeat(fn[:,None],3,1),None,None)],['<node id="c"><instance_geometry url="#col"/></node>'])

# ---------- Nav2 occupancy map: slice of collision mesh 0.1-1.5 m ----------
RES=0.25; X0,Y0,X1,Y1=-180,-170,180,260
W_,H_=int((X1-X0)/RES),int((Y1-Y0)/RES)
im=Image.new('L',(W_,H_),254); D=ImageDraw.Draw(im)
def clip(poly,z,sign):
    out=[]
    for a,b in zip(poly,poly[1:]+poly[:1]):
        da,db=sign*(a[2]-z),sign*(b[2]-z)
        if da>=0: out.append(a)
        if da*db<0: out.append(a+(b-a)*da/(da-db))
    return out
for t in ct:
    if t[:,2].max()<0.1 or t[:,2].min()>1.5: continue
    q=clip(list(t),0.1,1); q=clip(q,1.5,-1) if q else q
    if len(q)<2: continue
    px=[((v[0]-X0)/RES,(Y1-v[1])/RES) for v in q]
    D.polygon(px,fill=0,outline=0)
im.save(os.path.join(ROOT,'maps/ait_campus.pgm'))
open(os.path.join(ROOT,'maps/ait_campus.yaml'),'w').write(f'image: ait_campus.pgm\nmode: trinary\nresolution: {RES}\norigin: [{X0}, {Y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')

vis=sum(len(g[0]) for v in groups.values() for g in v)
allv=np.concatenate([g[0].reshape(-1,3) for v in groups.values() for g in v])
stats=dict(visual_triangles=vis,collision_triangles=len(ct),submeshes=len(geoms),textures=len(textures),
           bbox_min=allv.min(0).round(2).tolist(),bbox_max=allv.max(0).round(2).tolist(),skipped=skipped)
json.dump(stats,open(os.path.join(ROOT,'conversion_stats.json'),'w'),indent=1); print(json.dumps(stats,indent=1))
