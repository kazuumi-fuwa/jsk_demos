#!/usr/bin/env python3
import argparse
from simulate_cloth import load_config, build, motion_stages
from cloth_visualization import write_plots

p=argparse.ArgumentParser(description='Export automatic target coordinates and XY/XZ plots')
p.add_argument('--config',required=True); p.add_argument('--output',default='simulation/results/trajectory')
a=p.parse_args()
cfg=load_config(a.config); model,data,attachments=build(cfg)
initial=data.mocap_pos[[model.body_mocapid[model.body(side).id] for side in ('left','right')]].copy()
write_plots(cfg,initial,motion_stages(cfg,initial),a.output)
print('Wrote stage_coordinates.csv, trajectory_top.svg and trajectory_side.svg to',a.output)
