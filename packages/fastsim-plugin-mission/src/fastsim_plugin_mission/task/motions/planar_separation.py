"""Conservative horizontal support planes; native 3-D meshes remain authoritative.

Project actual collider vertices, only for vertically overlapping base/door pairs.
A separated projected convex envelope guarantees separation of the original
meshes. The envelope is an optimization aid, never a replacement collider.
"""
import itertools
import numpy as np


def collider_vertices(shape):
    import coal
    if hasattr(shape, 'vertices'):
        return np.array(shape.vertices(), dtype=float, copy=True)
    if hasattr(shape, 'points'):
        return np.array(shape.points(), dtype=float, copy=True)
    if isinstance(shape, coal.Box):
        return np.array(list(itertools.product([-1.,1.],repeat=3))) * np.asarray(shape.halfSide)
    return None


def horizontal_support_separation(first, second):
    from scipy.spatial import ConvexHull, QhullError
    normals=[]
    for points in (first, second):
        xy=np.unique(points[:,:2],axis=0)
        if len(xy)<3:return None
        try:polygon=xy[ConvexHull(xy).vertices]
        except QhullError:return None
        edges=np.roll(polygon,-1,axis=0)-polygon
        for edge in edges:
            length=np.linalg.norm(edge)
            if length<1e-8:continue
            n=np.array([-edge[1],edge[0],0.])/length
            normals.extend((n,-n))
    normals=np.asarray(normals)
    a=first@normals.T;b=second@normals.T
    gap=a.min(axis=0)-b.max(axis=0)
    k=int(np.argmax(gap));n=normals[k]
    # Face-center witnesses avoid arbitrary corner torque when a face is tied.
    p1=first[np.abs(a[:,k]-a[:,k].min())<1e-9].mean(axis=0)
    p2=second[np.abs(b[:,k]-b[:,k].max())<1e-9].mean(axis=0)
    return float(gap[k]),p1,p2,n
