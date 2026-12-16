"""Grid-union tabletop coverage for triangles near the tabletop surface."""
import numpy as np


def evaluate(vertices, triangles, table, radius, resolution=100, height_tolerance=.025):
    tx,ty=table['position']; depth,width,height=table['depth'],table['width'],table['height']
    x=np.linspace(tx-depth/2,tx+depth/2,resolution,endpoint=False)+depth/(2*resolution)
    y=np.linspace(ty-width/2,ty+width/2,resolution,endpoint=False)+width/(2*resolution)
    xx,yy=np.meshgrid(x,y,indexing='ij'); covered=np.zeros(xx.shape,dtype=bool)
    for ids in triangles:
        p=vertices[ids]; a,b,c=p[:,:2]; det=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
        if abs(det)<1e-12: continue
        u=((b[1]-c[1])*(xx-c[0])+(c[0]-b[0])*(yy-c[1]))/det
        v=((c[1]-a[1])*(xx-c[0])+(a[0]-c[0])*(yy-c[1]))/det
        w=1-u-v; z=u*p[0,2]+v*p[1,2]+w*p[2,2]
        covered |= (u>=0)&(v>=0)&(w>=0)&(z>=height-radius-.005)&(z<=height+height_tolerance)
    if 'front_width' in table and 'rear_width' in table:
        half=(table['front_width']+(xx-(tx-depth/2))/depth*(table['rear_width']-table['front_width']))/2
        mask=np.abs(yy-ty)<=half
        coverage=float(np.count_nonzero(covered & mask)/np.count_nonzero(mask))
    else: coverage=float(covered.mean())
    center=np.mean(vertices,axis=0)
    return {'coverage_fraction':coverage,'center_offset_xy_m':[float(center[0]-tx),float(center[1]-ty)],
            'min_vertex_z_m':float(np.min(vertices[:,2])),'coverage_grid_resolution':resolution,
            'coverage_height_tolerance_m':height_tolerance}
