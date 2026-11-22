"""Continuous convex-polyhedron/triangle translation, exact surface clearance."""
import numpy as np
import trimesh


def sweep(hull, faces, triangles, direction):
    """Separating axes: hull faces, triangle face, all edge cross products."""
    hf=hull[faces]
    normals=np.cross(hf[:,1]-hf[:,0],hf[:,2]-hf[:,0])
    normals/=np.linalg.norm(normals,axis=1)[:,None]
    edges=np.unique(np.sort(np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]),axis=1),axis=0)
    he=hull[edges[:,1]]-hull[edges[:,0]]
    best=np.inf
    for t in np.array_split(triangles,max(1,(len(triangles)+63)//64)):
        te=np.stack([t[:,1]-t[:,0],t[:,2]-t[:,1],t[:,0]-t[:,2]],axis=1)
        tn=np.cross(te[:,0],te[:,1])[:,None,:]
        cross=np.cross(he[None,:,None,:],te[:,None,:,:]).reshape(len(t),-1,3)
        axes=np.concatenate([np.broadcast_to(normals,(len(t),*normals.shape)),tn,cross],axis=1)
        length=np.linalg.norm(axes,axis=2); valid=length>1e-14
        axes/=np.where(valid,length,1)[:,:,None]
        hp=np.einsum('nak,vk->nav',axes,hull);tp=np.einsum('nak,nvk->nav',axes,t)
        lo=tp.min(axis=2)-hp.max(axis=2);hi=tp.max(axis=2)-hp.min(axis=2)
        speed=axes@direction; moving=np.abs(speed)>1e-12
        denom=np.where(moving,speed,1)
        t0=lo/denom;t1=hi/denom
        entry=np.where(valid&moving,np.minimum(t0,t1),-np.inf).max(axis=1)
        leave=np.where(valid&moving,np.maximum(t0,t1),np.inf).min(axis=1)
        separated=(valid&~moving&((lo>1e-12)|(hi< -1e-12))).any(axis=1)
        hit=(entry<=leave+1e-12)&(leave>=0)&~separated
        if hit.any():best=min(best,float(np.maximum(entry[hit],0).min()))
    return best


def distance(hull,faces,triangles):
    # Safe AABB lower bound: retain all triangles that could improve the
    # current known vertex-face distance, then include edge-edge minima.
    mesh=trimesh.Trimesh(vertices=triangles.reshape(-1,3),faces=np.arange(len(triangles)*3).reshape(-1,3),process=False)
    _,dist,_=trimesh.proximity.closest_point_naive(mesh,hull)
    best=float(dist.min())
    hmin,hmax=hull.min(axis=0),hull.max(axis=0)
    gap=np.maximum(np.maximum(triangles.min(axis=1)-hmax,hmin-triangles.max(axis=1)),0)
    t=triangles[np.linalg.norm(gap,axis=1)<=best+1e-12]
    hm=trimesh.Trimesh(vertices=hull,faces=faces,process=False)
    _,dist,_=trimesh.proximity.closest_point_naive(hm,t.reshape(-1,3))
    best=min(best,float(dist.min()))
    edges=np.unique(np.sort(np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]),axis=1),axis=0)
    q=np.concatenate([t[:,[0,1]],t[:,[1,2]],t[:,[2,0]]])
    q0=q[:,0]; v=q[:,1]-q0;c=np.einsum('ij,ij->i',v,v)
    for e in edges:
        p0=hull[e[0]];u=hull[e[1]]-p0;w=p0-q0
        aa=u@u;b=v@u;d=w@u;ee=np.einsum('ij,ij->i',v,w);den=aa*c-b*b
        s=np.clip((b*ee-c*d)/np.where(den>1e-30,den,1),0,1)
        tv=np.clip((b*s+ee)/np.maximum(c,1e-30),0,1)
        s=np.clip((b*tv-d)/aa,0,1)
        delta=w+s[:,None]*u-tv[:,None]*v
        best=min(best,float(np.linalg.norm(delta,axis=1).min()))
    return best
