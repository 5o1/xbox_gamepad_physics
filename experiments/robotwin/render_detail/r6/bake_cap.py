"""Project the original raised glyph colors into a dedicated ABXY cap atlas."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import struct
import sys

import numpy as np
from PIL import Image

here = Path(__file__).resolve()
sys.path[:0] = [str(here.parents[1] / "r3"), str(here.parents[2] / "r3/scripts")]
from inspect_glyphs import KEYS, get_primitives, image_info, read_glb
from rigid_glyph import MOTION, clipped_triangle, cross2

SIZE = 4096
SUB = 4
CAP_ALPHA = 64 / 255


def cross(a,b):
    return a[...,0]*b[...,1]-a[...,1]*b[...,0]


def area_overlapping(a,b):
    if (a.max(0)<b.min(0)).any() or (b.max(0)<a.min(0)).any():
        return 0.
    poly = clipped_triangle(a,b)
    return abs(sum(cross2(p,q) for p,q in zip(poly,poly[1:]+poly[:1])))/2 if poly else 0.


def srgb_decode(rgb):
    return np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055)**2.4)


def srgb_encode(rgb):
    return np.where(rgb <= .0031308, rgb * 12.92, 1.055*rgb**(1/2.4)-.055)


def sample_atlas(image, uv):
    xy = uv * [image.shape[1],image.shape[0]]-.5
    low = np.floor(xy).astype(int)
    w = xy-low
    x,y = low.T
    a,b = w.T[:, :, None]
    def at(ix,iy):
        return srgb_decode(image[iy%image.shape[0],ix%image.shape[1],:3].astype(float)/255)
    return ((1-b)*((1-a)*at(x,y)+a*at(x+1,y)) + b*((1-a)*at(x,y+1)+a*at(x+1,y+1)))


def barycentrics(points, triangles):
    base = triangles[:,0]
    edges = np.swapaxes(triangles[:,1:]-base[:,None], 1,2)
    inv = np.linalg.inv(edges)
    weights = np.einsum("tij,ptj->pti", inv, points[:,None]-base)
    return np.concatenate((1-weights.sum(axis=2,keepdims=True),weights),axis=2)


class Projection:
    """A frontmost affine triangle lookup in a press-axis plane."""
    def __init__(self, vertices, uv, frame):
        self.xy = vertices @ frame[:,:2]
        self.z = vertices @ frame[:,2]
        self.uv = uv

    def frontmost(self, points):
        weights = barycentrics(points,self.xy)
        z = np.einsum("ptv,tv->pt",weights,self.z)
        z = np.where(weights.min(axis=2)>=-1e-9,z,-np.inf)
        rows = np.arange(len(z))
        faces = z.argmax(axis=1)
        return faces,weights[rows,faces],z[rows,faces]

    def step_texels(self, faces, planar_step):
        p = np.swapaxes(self.xy[faces,1:]-self.xy[faces,:1],1,2)
        dq = np.linalg.solve(p,np.broadcast_to(planar_step,(len(p),2))[...,None])
        atlas_edges = np.swapaxes(self.uv[faces,1:]-self.uv[faces,:1],1,2)
        return np.linalg.norm((atlas_edges@dq)[...,0],axis=1)*SIZE


def stroke_widths(glyph, cap, scale_mm):
    triangles=glyph.xy
    counts={}
    edges={}
    for tri in triangles:
        if cross(tri[1]-tri[0],tri[2]-tri[0])<0:
            tri=tri[::-1]
        for a,b in zip(tri,np.roll(tri,-1,axis=0)):
            key=tuple(sorted((tuple(a.round(6)),tuple(b.round(6)))))
            counts[key]=counts.get(key,0)+1
            edges[key]=(a,b)
    border=[edges[key] for key,count in counts.items() if count==1]
    result=[]
    for a,b in border:
        tangent=b-a
        length=np.linalg.norm(tangent)
        if length<1e-7:
            continue
        tangent/=length
        n=np.array([-tangent[1],tangent[0]])
        for fraction in (.25,.5,.75):
            origin=(1-fraction)*a+fraction*b
            candidates=[]
            for c,d in border:
                seg=d-c
                det=cross(n,seg)
                if abs(det)<1e-10:
                    continue
                t,u=cross(c-origin,seg)/det,cross(c-origin,n)/det
                if t>1e-6 and -1e-7<=u<=1+1e-7:
                    candidates.append((t,u,seg))
            if not candidates:
                continue
            t,u,seg=min(candidates,key=lambda v:v[0])
            if not (.08<=u<=.92 and (seg/np.linalg.norm(seg))@tangent<-.7):
                continue
            positions=origin+(np.arange(64)+.5)[:,None]*(t/64)*n
            _,_,hit=glyph.frontmost(positions)
            faces,_,visible=cap.frontmost(positions)
            if np.isfinite(hit).all() and np.isfinite(visible).all():
                width=cap.step_texels(faces,t/64*n).sum()
                result.append((t*scale_mm,width))
    assert result, "No opposing projected stroke boundaries"
    return {"accepted_crossings":len(result),"min_width_mm":float(min(m for m,_ in result)),
            "min_width_atlas_texels":float(min(t for _,t in result))}


def bake_face(uv, cap, face, glyph, source, count, covered, sums):
    tri=uv*SIZE*SUB
    lo=np.maximum(np.floor(tri.min(axis=0)).astype(int),0)
    hi=np.minimum(np.ceil(tri.max(axis=0)).astype(int),SIZE*SUB)
    x,y=np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]))
    px=np.column_stack((x.ravel(),y.ravel()))
    if not len(px):
        return 0
    w=barycentrics(px+.5,tri[None])[:,0]
    inside=w.min(axis=1)>=-1e-10
    px,w=px[inside],w[inside]
    at=(px//SUB)[:,[1,0]].T
    np.add.at(count,tuple(at),1)
    p=w@cap.xy[face]
    front,uv_weights,z=glyph.frontmost(p)
    candidate=np.isfinite(z)
    if not candidate.any():
        return 0
    i=np.flatnonzero(candidate)
    _,_,front_cap=cap.frontmost(p[i])
    i=i[(front_cap-(w@cap.z[face])[i])<1e-7]
    lookup=np.einsum("nv,nvc->nc",uv_weights[i],glyph.uv[front[i]])
    index=tuple(at[:,i])
    np.add.at(covered,index,1)
    np.add.at(sums,index,sample_atlas(source,lookup))
    return len(i)


def image_from_samples(count,covered,sums):
    marked=covered>0
    rgb=np.full((SIZE,SIZE,4),255,dtype=np.uint8)
    rgb[...,3]=64
    cap_weight=(count[marked]-covered[marked])*CAP_ALPHA
    weight=covered[marked]+cap_weight
    mix=(sums[marked]+cap_weight[:,None])/weight[:,None]
    rgb[marked,:3]=np.rint(np.clip(srgb_encode(mix),0,1)*255).astype(np.uint8)
    rgb[marked,3]=np.rint(weight/count[marked]*255).astype(np.uint8)
    # Extend only into unused atlas space to avoid a seam at the boundary of
    # a UV island. Occupied non-decal texels remain original white/alpha 64.
    ys,xs=np.where(marked & (count<SUB**2))
    offsets=sorted(((y,x) for y in range(-2,3) for x in range(-2,3) if 0<y*y+x*x<=4),
                   key=lambda delta:sum(v*v for v in delta))
    occupied=count>0
    for dy,dx in offsets:
        y,x=np.clip(ys+dy,0,SIZE-1),np.clip(xs+dx,0,SIZE-1)
        free=~occupied[y,x]
        rgb[y[free],x[free]]=rgb[ys[free],xs[free]]
        occupied[y[free],x[free]]=True
    assert np.all(rgb[(count>0)&~marked]==[255,255,255,64])
    return rgb


def write_glb(path, document, binary):
    a = json.dumps(document,separators=(",",":"),ensure_ascii=True).encode()
    a += b" " * (-len(a) % 4)
    binary += b"\0" * (-len(binary) % 4)
    path.write_bytes(struct.pack("<4sIII4s",b"glTF",2,28+len(a)+len(binary),len(a),b"JSON")
                     +a+struct.pack("<I4s",len(binary),b"BIN\x00")+binary)


def main():
    global SIZE
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    args=parser.parse_args()
    run=args.run.resolve()
    out=run/"r6/output/candidate_visual_meshbase"
    out.mkdir(parents=True,exist_ok=True)
    input_info=json.loads((run/"r3/output/geometry_analysis.json").read_text())
    base=Path(input_info["source_glb"])
    assert hashlib.sha256(base.read_bytes()).hexdigest()==input_info["source_sha256"]
    doc,binary=read_glb(base)
    changed=copy.deepcopy(doc)
    source_slot=doc["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]
    source_tex,_=image_info(doc,binary,source_slot)
    axes={j["name"]:j["axis"] for j in json.loads(MOTION.read_text())["joints"]}
    charts, evidence, touched=[],{},[]
    prepared=[]
    new_material=len(doc["materials"])
    for key in KEYS:
        mi=next(i for i,m in enumerate(doc["meshes"]) if m["name"].startswith(key+" Button_"))
        m=doc["meshes"][mi]
        packs=get_primitives(doc,binary,m)
        opaque, cap=packs["OPAQUE"],packs["BLEND"]
        ids=next(c["colored_up_facing_ids"] for c in input_info["buttons"][key]["opaque_components"] if c["colored_face_ids"])
        glyph_faces=opaque["faces"][ids]
        x,y,z=axes[key.lower()+"_press"]
        outward=-np.asarray([x,z,-y])
        outward/=np.linalg.norm(outward)
        u=np.cross(outward,[0,0,1.])
        u/=np.linalg.norm(u)
        frame=np.column_stack((u,np.cross(outward,u),outward))
        cap_uv=cap["uv"][cap["faces"]].astype(float)
        cap_points=cap["vertices"][cap["faces"]].astype(float)
        assert np.all(cross(cap_uv[:,1]-cap_uv[:,0],cap_uv[:,2]-cap_uv[:,0])>1e-12)
        assert not any(area_overlapping(a,b)>1e-10 for i,a in enumerate(cap_uv) for b in cap_uv[i+1:])
        assert not any(area_overlapping(a,b)>1e-10 for tab in charts for a in tab for b in cap_uv)
        charts.append(cap_uv)
        cap_proj=Projection(cap_points,cap_uv,frame)
        keep=np.abs(cross(cap_proj.xy[:,1]-cap_proj.xy[:,0],cap_proj.xy[:,2]-cap_proj.xy[:,0]))>1e-13
        assert keep.all()
        glyph=Projection(opaque["vertices"][glyph_faces],opaque["uv"][glyph_faces],frame)
        widths=stroke_widths(glyph,cap_proj,input_info["mm_per_native_unit"])
        prepared.append((key,m,cap_uv,cap_proj,glyph,ids,widths))
        pi=m["primitives"].index(cap["primitive"])
        changed["meshes"][mi]["primitives"][pi]["material"]=new_material
        touched.append((mi,pi))
    original_size=SIZE
    min_width=min(row[-1]["min_width_atlas_texels"] for row in prepared)
    SIZE=max(SIZE,int(np.ceil((SIZE*8.25/min_width)/256))*256)
    count=np.zeros((SIZE,SIZE),dtype=np.uint8)
    covered=count.copy()
    sums=np.zeros((SIZE,SIZE,3),dtype=np.float32)
    for key,m,cap_uv,cap_proj,glyph,ids,widths in prepared:
        widths["min_width_atlas_texels"] *= SIZE/original_size
        assert widths["min_width_atlas_texels"]>=8,(key,widths)
        samples=sum(bake_face(uv,cap_proj,i,glyph,source_tex,count,covered,sums)
                    for i,uv in enumerate(cap_uv))
        assert samples
        evidence[key]={"mesh":m["name"],"cap_triangles":len(cap_uv),"source_glyph_top_faces":ids,
                       "decal_subpixel_samples":samples,"source_uvs_retained":True,
                       "uv_area_in_original_2048_texels":float(
                           cross(cap_uv[:,1]-cap_uv[:,0],cap_uv[:,2]-cap_uv[:,0]).sum()/2*2048**2),
                       "strokes":widths}
        print(key,widths,samples,flush=True)
    assert (covered<=count).all() and count.max()<=SUB**2+1
    path=out/"ABXY_cap_decal.png"
    Image.fromarray(image_from_samples(count,covered,sums)).save(path)
    png=path.read_bytes()
    old=doc["materials"][1]
    assert old["alphaMode"]=="BLEND"
    mat=copy.deepcopy(old)
    mat["name"]="R6_ABXY_cap_decal_BLEND"
    slot=mat["pbrMetallicRoughness"]["baseColorTexture"]
    texture=copy.deepcopy(doc["textures"][slot["index"]])
    texture["source"]=len(doc["images"])
    slot["index"]=len(doc["textures"])
    view=len(doc["bufferViews"])
    changed["bufferViews"].append({"buffer":0,"byteOffset":len(binary),"byteLength":len(png)})
    changed["images"].append({"name":"R6_ABXY_cap_decal","bufferView":view,"mimeType":"image/png"})
    changed["textures"].append(texture)
    changed["materials"].append(mat)
    changed["buffers"][0]["byteLength"]=len(binary)+len(png)
    dest=out/"visual_meshbase.glb"
    write_glb(dest,changed,binary+png)
    test,values=read_glb(dest)
    assert values[:len(binary)]==binary and test["accessors"]==doc["accessors"]
    assert test["nodes"]==doc["nodes"]
    for mi,m in enumerate(doc["meshes"]):
        for pi,p in enumerate(m["primitives"]):
            t=copy.deepcopy(test["meshes"][mi]["primitives"][pi])
            if (mi,pi) in touched:
                assert t.pop("material")==new_material
                assert t=={k:v for k,v in p.items() if k!="material"}
            else:
                assert t==p
    audit={"source_sha256":input_info["source_sha256"],
           "glb_sha256":hashlib.sha256(dest.read_bytes()).hexdigest(),
           "atlas_sha256":hashlib.sha256(png).hexdigest(),"atlas_resolution":SIZE,
           "subpixels_per_axis":SUB,"positive_uv_overlap_pairs":0,
           "binary_source_prefix_unchanged":True,"all_accessors_unchanged":True,"noncap_bindings_unchanged":True,
           "cap_material":mat["name"],"parameters":{"blank_rgba":[255,255,255,64],"inside_alpha":255},
           "per_key":evidence}
    (out/"manifest.json").write_text(json.dumps(audit,indent=2)+"\n")


if __name__=="__main__":
    main()
