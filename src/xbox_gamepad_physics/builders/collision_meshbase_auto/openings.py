"""A-1 PCA-prism occupancy, distinct from topological watertightness closure."""
import numpy as np
import trimesh


def in_polygon(points,polygon):
    """Even/odd polygon test; boundary points included, FP tolerance only."""
    inside=np.zeros(len(points),bool); boundary=np.zeros(len(points),bool)
    for a,b in zip(polygon,np.roll(polygon,-1,axis=0)):
        ab=b-a; ap=points-a
        cross=ab[0]*ap[:,1]-ab[1]*ap[:,0]
        boundary|=(np.abs(cross)<=1e-18)&(np.einsum('ij,j->i',ap,ab)>=-1e-18)&(np.einsum('ij,j->i',ap,ab)<=np.dot(ab,ab)+1e-18)
        if b[1]!=a[1]:
            crosses=(a[1]>points[:,1])!=(b[1]>points[:,1])
            intersection=(b[0]-a[0])*(points[:,1]-a[1])/(b[1]-a[1])+a[0]
            inside^=crosses&(points[:,0]<intersection)
    return inside|boundary

def prism_rule(mesh,ring,other_components):
    from scipy.spatial.distance import pdist
    vertices=mesh.vertices[ring];center=vertices.mean(0)
    _,_,basis=np.linalg.svd(vertices-center,full_matrices=False)
    polygon=(vertices-center)@basis[:2].T
    diameter=float(pdist(polygon).max())
    hits={}; fractions={}
    for name,other in other_components.items():
        relative=(other.vertices-center)@basis.T
        mask=in_polygon(relative[:,:2],polygon)&(np.abs(relative[:,2])<=diameter)
        fraction=float(mask.mean());fractions[name]=fraction
        if fraction>=.01:hits[name]={'inside_vertices':int(mask.sum()),'total_vertices':len(mask),'fraction':fraction}
    return {'occupied':bool(hits),'hits':hits,'fractions':fractions,'diameter_m':diameter,'center_m':center.tolist(),'basis':basis.tolist()}

def diagnostic_loops(mesh):
    """Audit simple boundary components without hiding a separate branch failure.

    This is not used by candidate generation and does not repair the input.
    """
    edges=mesh.edges
    _,inverse,counts=np.unique(np.sort(edges,axis=1),axis=0,return_inverse=True,return_counts=True)
    boundary=edges[counts[inverse]==1];rings=[];failures=[]
    groups=trimesh.graph.connected_components(boundary,nodes=np.unique(boundary))
    for group in sorted(groups,key=lambda g:int(np.min(g))):
        selected=boundary[np.isin(boundary[:,0],group)]
        _,degree=np.unique(selected,return_counts=True)
        following={int(a):int(b) for a,b in selected}
        if np.any(degree!=2) or len(following)!=len(selected):
            failures.append({'vertices':len(group),'edges':len(selected),'degree_histogram':{str(k):int(v) for k,v in zip(*np.unique(degree,return_counts=True))}});continue
        start=min(following);ring=[start];current=following.pop(start)
        while current!=start:
            ring.append(current);current=following.pop(current)
        rings.append(np.array(ring))
    return rings,failures


def opening_report(selected, meshes, selection):
    from .geometry import pieces
    assembly = {}
    for name, mesh in meshes.items():
        for index, piece in enumerate(pieces(mesh)):
            label = ('shell' if index == 0 else 'shell_front_plate' if index == 1
                     else f'shell_liner_{index}') if name == 'shell' else f'{name}_{index}'
            assembly[label] = piece
    records = []
    for name, shells in selected.items():
        for shell_index, mesh in enumerate(shells):
            rings, branches = diagnostic_loops(mesh)
            for index, ring in enumerate(rings):
                own_label = name if name in ('shell', 'shell_front_plate') else f'{name}_{selection[name].get("selected_piece", shell_index)}'
                ruling = prism_rule(mesh, ring, {k: v for k, v in assembly.items() if k != own_label})
                records.append({'component': name, 'shell': shell_index, 'loop': index,
                                'category': 'closed as occupied' if ruling['occupied'] else
                                'closed for watertightness, not occupied', 'ruling_A1': ruling})
            if branches:
                records.append({'component': name, 'shell': shell_index,
                                'category': 'branched boundary repaired by P1e; occupancy unresolved',
                                'occupancy': None, 'reason': 'not a simple boundary polygon',
                                'boundary_components': branches})
    return records
