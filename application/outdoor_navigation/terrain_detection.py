"""Detect locally flat surfaces separated by a step, before planar projection.

Heights are relative to the live lidar origin after gravity leveling. No lower
height cut is applied. A step requires supported low-spread cells on both sides;
unobserved space is never declared a step or free ground.
"""
import numpy as np


def step_cells(points, resolution=.05, step_height=.06, upper_height=.30, min_support=3):
    points = np.asarray(points)
    valid = np.all(np.isfinite(points), axis=1) & (points[:,2] <= upper_height)
    p = points[valid]
    if not len(p):
        return {}, {}
    keys = np.floor(p[:,:2]/resolution).astype(int)
    # XY are already range-limited by the caller. Scalar cell indices preserve
    # lexicographic XY order while avoiding NumPy's slow row-record sort on
    # dense RGBD frames (the classifier math below is unchanged).
    minimum=keys.min(axis=0);shape=keys.max(axis=0)-minimum+1
    flat=(keys[:,0]-minimum[0])*shape[1]+keys[:,1]-minimum[1]
    unique_flat, inverse, counts = np.unique(flat, return_inverse=True, return_counts=True)
    indices=np.column_stack((unique_flat//shape[1],unique_flat%shape[1]))
    order = np.lexsort((p[:,2], inverse))
    heights = p[order,2]
    starts = np.r_[0,np.cumsum(counts[:-1])]
    def quantile(q):
        fractional=q*(counts-1);lower=np.floor(fractional).astype(int)
        upper=np.ceil(fractional).astype(int)
        return heights[starts+lower]*(1-fractional+lower)+heights[starts+upper]*(fractional-lower)
    low,median,high = quantile(.2),quantile(.5),quantile(.8)
    valid_cells=(counts>=min_support)&(high-low<=.04)
    surface=np.full(shape,np.nan)
    surface[indices[valid_cells,0],indices[valid_cells,1]]=median[valid_cells]
    padded=np.pad(surface,3,constant_values=np.nan)
    def neighbour(dx,dy):
        return padded[3+dx:3+dx+shape[0],3+dy:3+dy+shape[1]]
    steps=np.zeros(shape,dtype=bool);support=np.zeros(shape,dtype=np.uint8)
    for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
        support+=np.isfinite(neighbour(dx,dy))
        high_side=neighbour(-dx,-dy)
        for distance in (1,2):
            lower=neighbour(distance*dx,distance*dy)
            lower_support=neighbour((distance+1)*dx,(distance+1)*dy)
            steps|=(np.abs(high_side-surface)<.03)&(np.abs(lower-lower_support)<.03)&(surface-lower>=step_height)
    def cells(mask):
        x,y=np.nonzero(mask & np.isfinite(surface))
        return {(int(i+minimum[0]),int(j+minimum[1])):float(surface[i,j]) for i,j in zip(x,y)}
    return cells(steps),cells(support>=3)
