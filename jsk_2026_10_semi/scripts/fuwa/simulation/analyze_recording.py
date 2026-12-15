#!/usr/bin/env python3
"""Analyze and physically replay recorded or waypoint-generated mocap inputs."""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import numpy as np
import mujoco
import yaml
from manual_cloth import check_recording, ids
from simulate_cloth import build
from evaluate_cloth import evaluate


def load_record(path):
    with open(path,encoding='utf-8') as f: record=json.load(f)
    check_recording(record)
    return record


def summary(record):
    samples=record['samples']; dt=record['timestep']
    points=np.array([[x['left'],x['right']] for x in samples]); movement=np.linalg.norm(np.diff(points,axis=0),axis=2)
    release=next((i for i,x in enumerate(samples) if not any(x['gripped'])),None)
    active=movement.max(axis=1)>1e-8
    intervals=[]; start=0
    for i in range(1,len(active)+1):
        if i==len(active) or active[i]!=active[start]:
            if (i-start)*dt>=.05:
                intervals.append({'start_s':start*dt,'end_s':i*dt,'type':'move' if active[start] else 'stop',
                                  'left_start':points[start,0].tolist(),'left_end':points[i,0].tolist()})
            start=i
    return {'duration_s':samples[-1]['time'],'release_time_s':samples[release]['time'] if release is not None else None,
            'release_left':samples[release]['left'] if release is not None else None,
            'release_right':samples[release]['right'] if release is not None else None,
            'distance_left_m':float(movement[:,0].sum()),'distance_right_m':float(movement[:,1].sum()),
            'move_s':float(active.sum()*dt),'stop_s':float((~active).sum()*dt),
            'reverse_x_m':float(np.maximum(-np.diff(points[:,0,0]),0).sum()),'intervals':intervals}


def plot(record, folder):
    samples=record['samples']; table=record['config']['table']; pts=np.array([[s['left'],s['right']] for s in samples]); times=np.array([s['time'] for s in samples]);
    # Temporal decimation only for drawing; analysis and simulation use every sample.
    indices=np.unique(np.r_[np.arange(0,len(times),max(1,len(times)//1800)),len(times)-1])
    def render(path, title, xseries, yseries, labels, bounds=None):
        allx=np.concatenate(xseries); ally=np.concatenate(yseries)
        xmin,xmax=(float(allx.min()),float(allx.max())); ymin,ymax=(float(ally.min()),float(ally.max()))
        if bounds:
            xmin=min(xmin,bounds[0]); xmax=max(xmax,bounds[1]); ymin=min(ymin,bounds[2]); ymax=max(ymax,bounds[3])
        if xmax-xmin<1e-8: xmin-=.1; xmax+=.1
        if ymax-ymin<1e-8: ymin-=.1; ymax+=.1
        dx=xmax-xmin; dy=ymax-ymin; xmin-=.05*dx; xmax+=.05*dx; ymin-=.08*dy; ymax+=.08*dy
        def xy(x,y): return (75+760*(x-xmin)/(xmax-xmin),510-440*(y-ymin)/(ymax-ymin))
        svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="900" height="570"><rect width="900" height="570" fill="white"/><text x="20" y="28" font-family="sans-serif" font-size="16">{title}</text><rect x="75" y="70" width="760" height="440" fill="none" stroke="#777"/>']
        if bounds:
            x0,y0=xy(bounds[0],bounds[3]); x1,y1=xy(bounds[1],bounds[2]); svg.append(f'<rect x="{x0}" y="{y0}" width="{x1-x0}" height="{y1-y0}" fill="#e5d6bd"/>')
        for j,(x,y,(label,color)) in enumerate(zip(xseries,yseries,labels)):
            points=' '.join(f'{a:.2f},{b:.2f}' for a,b in (xy(xx,yy) for xx,yy in zip(x,y)))
            dash=' stroke-dasharray="6 4"' if j else ''
            svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"{dash}/><text x="{90+labels.index((label,color))*190}" y="50" fill="{color}" font-size="13">{label}</text>')
        for j in range(6):
            x=xmin+(xmax-xmin)*j/5; y=ymin+(ymax-ymin)*j/5
            px,py=xy(x,ymin); qx,qy=xy(xmin,y)
            svg.append(f'<text x="{px-20:.0f}" y="530" font-size="11">{x:.2f}</text><text x="12" y="{qy+4:.0f}" font-size="11">{y:.2f}</text>')
        svg.append('</svg>'); path.write_text(''.join(svg),encoding='utf-8')
    folder.mkdir(parents=True,exist_ok=True); colors=['#d22','#176ac0']; tx,ty=table['position']
    for name,axis in [('top',1),('side',2)]:
        bounds=(tx-table['depth']/2,tx+table['depth']/2,ty-table['width']/2,ty+table['width']/2) if axis==1 else (tx-table['depth']/2,tx+table['depth']/2,table['height']-table['thickness'],table['height'])
        render(folder/f'{name}.svg',f'{name.upper()} | horizontal X [m], vertical {"Y" if axis==1 else "Z"} [m]',[pts[indices,j,0] for j in range(2)],[pts[indices,j,axis] for j in range(2)],[('left',colors[0]),('right',colors[1])],bounds)
    for axis,name in enumerate('xyz'):
        render(folder/f'time_{name}.svg',f'{name.upper()} position [m] versus time [s]',[times[indices]]*2,[pts[indices,j,axis] for j in range(2)],[('left',colors[0]),('right',colors[1])])
    with (folder/'positions.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['time_s','left_x_m','left_y_m','left_z_m','right_x_m','right_y_m','right_z_m','left_grip','right_grip'])
        for s in samples: w.writerow([s['time'],*s['left'],*s['right'],*s['gripped']])



def plot_final(vertices, triangles, table, path):
    """Plot final mesh projected onto XY; color denotes height above tabletop."""
    tx,ty=table['position']; dx=table['depth']; dy=table['width']; z=table['height']
    lo=np.minimum(vertices[:,:2].min(axis=0),[tx-dx/2,ty-dy/2])-.05
    hi=np.maximum(vertices[:,:2].max(axis=0),[tx+dx/2,ty+dy/2])+.05
    scale=min(720/(hi[0]-lo[0]),480/(hi[1]-lo[1]))
    def xy(p): return (60+(p[0]-lo[0])*scale,535-(p[1]-lo[1])*scale)
    x0,y0=xy([tx-dx/2,ty+dy/2]); x1,y1=xy([tx+dx/2,ty-dy/2])
    parts=['<svg xmlns="http://www.w3.org/2000/svg" width="860" height="610"><rect width="100%" height="100%" fill="white"/><text x="20" y="24" font-size="16">Final mesh: top projection, color = triangle mean height above table</text>',
           f'<rect x="{x0}" y="{y0}" width="{x1-x0}" height="{y1-y0}" fill="#d6c3a7" stroke="#765"/>']
    for tri in sorted(triangles,key=lambda t:float(np.mean(vertices[t,2]))):
        p=vertices[tri]; height=float(np.mean(p[:,2])-z)
        color='#3689c9' if abs(height)<.025 else ('#e39831' if height<-.025 else '#c75667')
        points=' '.join(f'{x:.1f},{y:.1f}' for x,y in map(xy,p[:,:2]))
        parts.append(f'<polygon points="{points}" fill="{color}" fill-opacity=".65" stroke="#334" stroke-width=".35"/>')
    parts.append('<text x="20" y="585" font-size="13">Blue: within 25mm of table; orange: below; red: above. Projection is not a contact map.</text></svg>')
    path.write_text(''.join(parts),encoding='utf-8')

def evaluate_record(record):
    cfg,samples=check_recording(record); model,data,_=build(cfg); mids,eqids=ids(model)
    first=np.array([samples[0]['left'],samples[0]['right']])
    if not np.allclose(data.mocap_pos[mids],first,atol=1e-8): raise ValueError('Initial hands do not match configuration')
    mujoco.mj_forward(model,data); rest=data.flexvert_xpos.copy(); triangles=model.flex_elem.reshape(-1,3).copy()
    edges=np.unique(np.sort(np.concatenate((triangles[:,[0,1]],triangles[:,[1,2]],triangles[:,[2,0]])),axis=1),axis=0)
    lengths=np.linalg.norm(rest[edges[:,0]]-rest[edges[:,1]],axis=1)
    max_ratio=1.; floor=False; table=False; min_contact=0.; started=time.monotonic()
    for index,item in enumerate(samples[1:],1):
        data.mocap_pos[mids]=[item['left'],item['right']]; data.eq_active[eqids]=item['gripped']; mujoco.mj_step(model,data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all() or abs(data.time-item['time'])>1e-6: raise RuntimeError(f'Simulation unstable/reset at sample {index}')
        # Sample edge lengths every 10ms; the final point is included.
        if index%10==0 or index==len(samples)-1:
            v=data.flexvert_xpos; max_ratio=max(max_ratio,float(np.max(np.linalg.norm(v[edges[:,0]]-v[edges[:,1]],axis=1)/lengths)))
        for contact in data.contact[:data.ncon]:
            pair=(contact.geom1,contact.geom2)
            if -1 in pair:
                floor |= model.geom('floor').id in pair; table |= model.geom('table').id in pair
            min_contact=min(min_contact,float(contact.dist))
    mujoco.mj_forward(model,data); verts=data.flexvert_xpos.copy()
    metrics=evaluate(verts,triangles,cfg['table'],cfg['cloth']['radius'])
    metrics.update(max_edge_ratio_sampled=max_ratio,edge_sample_interval_s=.01,floor_contact=bool(floor),table_contact=bool(table),
                   min_contact_distance_m=min_contact,simulation_time=float(data.time),wall_seconds=time.monotonic()-started,
                   max_abs_joint_velocity=float(np.max(np.abs(data.qvel))),mujoco_version=mujoco.__version__)
    return metrics,verts,triangles


def main():
    p=argparse.ArgumentParser(); p.add_argument('--record',required=True); p.add_argument('--output',required=True); a=p.parse_args()
    record=load_record(a.record); out=Path(a.output); out.mkdir(parents=True,exist_ok=True)
    analysis=summary(record); (out/'analysis.json').write_text(json.dumps(analysis,indent=2)+'\n'); plot(record,out)
    print('Replaying physical simulation...',flush=True); metrics,verts,triangles=evaluate_record(record)
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    np.savez_compressed(out/'final_state.npz',vertices=verts,triangles=triangles)
    plot_final(verts,triangles,record['config']['table'],out/'final_top.svg')
    print(json.dumps(metrics,indent=2))
if __name__=='__main__': main()
