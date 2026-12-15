"""Diagnostic viewer annotations and dependency-free SVG trajectory plots."""
from collections import deque
import csv
from pathlib import Path

import mujoco
import numpy as np

# Colors: held left red, held right blue, free left yellow, free right magenta.
COLORS = np.array([[1., .1, .1, 1.], [.1, .4, 1., 1.], [1., .9, .1, 1.], [1., .1, .9, 1.]], dtype=np.float32)


def corner_indices(vertices):
    vertices=np.asarray(vertices)
    xs=vertices[:,0]; ys=vertices[:,1]
    result=[]
    for x in (xs.min(), xs.max()):
        row=np.flatnonzero(np.isclose(xs,x))
        result.extend((int(row[np.argmax(ys[row])]),int(row[np.argmin(ys[row])])))
    if len(set(result)) != 4: raise ValueError('Could not identify four distinct grid corners')
    return result


def stage_rows(initial, stages):
    rows=[('initialize',np.asarray(initial).copy(),0.)]
    rows.extend((name,np.asarray(target).copy(),float(duration)) for name,target,duration in stages)
    return rows


def write_plots(cfg, initial, stages, directory):
    """Write stage endpoint CSV and XY/XZ SVG, including initial footprint."""
    path=Path(directory); path.mkdir(parents=True,exist_ok=True)
    rows=stage_rows(initial,stages)
    with (path/'stage_coordinates.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f); writer.writerow(['stage','duration_s','left_x_m','left_y_m','left_z_m','right_x_m','right_y_m','right_z_m'])
        for name,points,duration in rows: writer.writerow([name,duration,*points[0],*points[1]])
    t=cfg['table']; c=cfg['cloth']; tx,ty=t['position']; held_x=initial[0,0]
    for name,axis in [('top',1),('side',2)]:
        xy=np.array([[p[0],p[axis]] for _,pts,_ in rows for p in pts])
        box=np.array([[tx-t['depth']/2,ty-t['width']/2 if axis==1 else 0],
                      [tx+t['depth']/2,ty+t['width']/2 if axis==1 else t['height']]])
        extras=np.array([[held_x,ty-c['width']/2 if axis==1 else initial[0,2]],
                         [held_x+c['length'],ty+c['width']/2 if axis==1 else initial[0,2]]])
        allpts=np.vstack((xy,box,extras)); low=allpts.min(axis=0)-.1; high=allpts.max(axis=0)+.1
        scale=min(760/(high[0]-low[0]),510/(high[1]-low[1]))
        def project(p): return (60+(p[0]-low[0])*scale,560-(p[1]-low[1])*scale)
        def points(ps): return ' '.join(f'{a:.1f},{b:.1f}' for a,b in map(project,ps))
        bx0,by0=project((box[0,0],box[1,1])); bx1,by1=project((box[1,0],box[0,1]))
        svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="900" height="640" viewBox="0 0 900 640"><rect width="900" height="640" fill="white"/><text x="20" y="25" font-family="sans-serif" font-size="17">{name.upper()} | world +X far, +Y left, +Z up | metres</text>',
             f'<rect x="{bx0:.1f}" y="{by0:.1f}" width="{bx1-bx0:.1f}" height="{by1-by0:.1f}" fill="#d9c5aa" stroke="#765"/>']
        if axis==1:
            rect=[(held_x,ty-c['width']/2),(held_x+c['length'],ty-c['width']/2),(held_x+c['length'],ty+c['width']/2),(held_x,ty+c['width']/2),(held_x,ty-c['width']/2)]
            svg.append(f'<polyline points="{points(rect)}" fill="none" stroke="#888" stroke-dasharray="5 4"/><polyline points="{points([rect[0],rect[3]])}" stroke="#d30" stroke-width="4"/><polyline points="{points([rect[1],rect[2]])}" stroke="#d0a" stroke-width="4"/>')
        for side,color in [(0,'#d22'),(1,'#1670c5')]:
            arr=[(ps[side,0],ps[side,axis]) for _,ps,_ in rows]
            svg.append(f'<polyline points="{points(arr)}" fill="none" stroke="{color}" stroke-width="2"/>')
            for (label,_,_),p in zip(rows,arr):
                x,y=project(p); svg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="{color}"/><text x="{x+5:.1f}" y="{y-5-side*12:.1f}" font-size="11" fill="{color}">{label}</text>')
        svg.append('<text x="20" y="615" font-size="13">Red: left / held edge. Blue: right. Magenta: initial free edge. Dashed: initial cloth.</text></svg>')
        (path/f'trajectory_{name}.svg').write_text(''.join(svg),encoding='utf-8')


class Decorations:
    def __init__(self, model, data, planned=None):
        vertices=data.flexvert_xpos.copy()
        self.corners=corner_indices(vertices)
        self.edges=[]
        for x in (vertices[:,0].min(), vertices[:,0].max()):
            indices=np.flatnonzero(np.isclose(vertices[:,0],x))
            self.edges.append(indices[np.argsort(vertices[indices,1])])
        self.planned=planned or []
        self.history=[deque(maxlen=100),deque(maxlen=100)]
        self.last_history=-1.

    def update(self, viewer, data, hands, stage):
        if data.time-self.last_history >= .05:
            for i in range(2): self.history[i].append(np.array(hands[i],dtype=float).copy())
            self.last_history=data.time
        scene=viewer.user_scn
        scene.ngeom=0
        def sphere(p,color,r=.012):
            if scene.ngeom>=scene.maxgeom: return
            g=scene.geoms[scene.ngeom]; scene.ngeom+=1
            mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_SPHERE,np.array([r,0,0.]),np.asarray(p,dtype=float),np.eye(3).ravel(),color)
        def line(a,b,color,width=2.):
            if scene.ngeom>=scene.maxgeom or np.linalg.norm(np.asarray(a)-b)<1e-8: return
            g=scene.geoms[scene.ngeom]; scene.ngeom+=1
            mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_LINE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),color)
            mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_LINE,width,np.asarray(a,dtype=float),np.asarray(b,dtype=float))
        verts=data.flexvert_xpos
        for i,idx in enumerate(self.corners): sphere(verts[idx],COLORS[i])
        for edge,color in zip(self.edges,(COLORS[0],COLORS[3])):
            for a,b in zip(edge,edge[1:]): line(verts[a],verts[b],color,4.)
        for side in range(2):
            for a,b in zip(self.history[side],list(self.history[side])[1:]): line(a,b,COLORS[side],3.)
            for a,b in zip(self.planned,self.planned[1:]): line(a[side],b[side],COLORS[side]*np.array([1,1,1,.4],dtype=np.float32),1.)

    @staticmethod
    def text(viewer, stage):
        viewer.set_texts((None,None,'Stage / state\nCorners\nLines',f'{stage}\nheld L red / R blue; free L yellow / R magenta\nbright history; pale plan; magenta free edge'))
