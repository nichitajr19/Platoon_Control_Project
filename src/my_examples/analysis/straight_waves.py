#!/usr/bin/env python3
"""Space-time, speed, gap, and MPC diagnostics for a straight-track mcap bag.

  python3 straight_waves.py bags/<run_name> [--out figure.png]
"""
import argparse
import os
import re
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

PATH=np.array([[-2.3,-7.1],[10.5,11.7],[5.7,15.0],[-7.3,-4.3],[-2.3,-7.1]],float)
LIGHTS={'light_a':(1.97,-0.83),'light_b':(6.23,5.43)}
CAR_LENGTH=0.586


def project(x,y):
    best=(float('inf'),0.0); acc=0.0
    for a,b in zip(PATH[:-1],PATH[1:]):
        delta=b-a; length=np.linalg.norm(delta)
        t=np.clip(np.dot(np.array([x,y])-a,delta)/(length*length),0,1)
        dist=np.linalg.norm(np.array([x,y])-(a+t*delta))
        if dist<best[0]: best=(dist,acc+t*length)
        acc+=length
    return best[1]


def unwrap_rows(rows, initial_progress, path_length):
    """Turn closed-route projections into monotonic path progress for one car."""
    rows=np.asarray(rows,float).copy()
    if not len(rows): return rows
    rows[0,1]=initial_progress
    for i in range(1,len(rows)):
        dt=max(0.0,rows[i,0]-rows[i-1,0])
        expected=rows[i-1,1]+max(0.0,rows[i,2])*dt
        rows[i,1]+=round((expected-rows[i,1])/path_length)*path_length
    return rows


def read(path):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    data=defaultdict(list)
    while reader.has_next():
        topic,raw,stamp=reader.read_next(); sec=stamp*1e-9
        m=re.match(r'/([^/]+)/odometry/local$',topic)
        if m:
            msg=deserialize_message(raw,get_message(types[topic]))
            p=msg.pose.pose.position
            data[('car',m.group(1))].append((sec,project(p.x,p.y),msg.twist.twist.linear.x))
            continue
        m=re.match(r'/([^/]+)/(state|time_left)$',topic)
        if m:
            msg=deserialize_message(raw,get_message(types[topic]))
            value=msg.data
            data[(m.group(2),m.group(1))].append((sec,value))
            continue
        if topic=='/mpc/solve_time' or topic=='/mpc/max_slack':
            msg=deserialize_message(raw,get_message(types[topic]))
            data[(topic[5:], 'mpc')].append((sec,float(msg.data)))
    return {k:np.asarray(v,dtype=object if k[0]=='state' else float) for k,v in data.items()}


def intervals(samples, t0):
    if samples is None or not len(samples): return []
    samples=sorted(samples,key=lambda row:row[0]); out=[]; start=None
    for i,(stamp,state) in enumerate(samples):
        red=state in ('Rd','YG','YR')
        if red and start is None: start=stamp-t0
        if not red and start is not None:
            out.append((start,stamp-t0)); start=None
    if start is not None: out.append((start,samples[-1][0]-t0))
    return out


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--out'); args=ap.parse_args()
    data=read(args.bag)
    cars=sorted(k[1] for k in data if k[0]=='car')
    if not cars: raise SystemExit('No /<vehicle>/odometry/local messages found in bag')
    t0=min(data[('car',car)][0,0] for car in cars)
    path_length=float(np.linalg.norm(np.diff(PATH,axis=0),axis=1).sum())
    progress_by_car={}
    previous_initial=None
    for car in cars:
        rows=data[('car',car)]
        raw=float(rows[0,1])
        if previous_initial is None:
            initial=raw
        else:
            initial=raw+np.floor((previous_initial-raw-1e-6)/path_length)*path_length
        progress_by_car[car]=unwrap_rows(rows,initial,path_length)
        previous_initial=initial
    all_progress=np.concatenate([rows[:,1] for rows in progress_by_car.values()])
    lap_min=int(np.floor((float(all_progress.min())-path_length)/path_length))
    lap_max=int(np.ceil((float(all_progress.max())+path_length)/path_length))
    fig,axs=plt.subplots(4,1,figsize=(13,12),sharex=True,gridspec_kw={'height_ratios':[1.25,1,1,0.65]})
    colors=plt.get_cmap('viridis')(np.linspace(0.05,0.95,len(cars)))
    for name,(x,y) in LIGHTS.items():
        spos=project(x,y)
        for lap in range(lap_min,lap_max+1):
            axs[0].axhline(spos+lap*path_length,color='#555555',ls='--',lw=1,
                           label=f'{name} stop line' if lap==lap_min else None)
        for ta,tb in intervals(data.get(('state',name)),t0):
            axs[0].axvspan(ta,tb,color='#df4141',alpha=.14,lw=0)
    for k,car in enumerate(cars):
        rows=progress_by_car[car]; t=rows[:,0].astype(float)-t0; s=rows[:,1].astype(float); v=rows[:,2].astype(float)
        axs[0].plot(t,s,color=colors[k],lw=1.5,label=car)
        axs[1].plot(t,v,color=colors[k],lw=1.3,label=car)
        if k:
            lead=progress_by_car[cars[k-1]]
            gaps=np.interp(rows[:,0].astype(float),lead[:,0].astype(float),lead[:,1].astype(float))-s-CAR_LENGTH
            axs[2].plot(t,gaps,color=colors[k],lw=1.3,label=car)
    axs[0].set_ylabel('path progress s [m]'); axs[0].set_title(f'Straight platoon run: {os.path.basename(args.bag.rstrip("/"))}')
    axs[0].legend(ncol=3,fontsize=8,loc='best'); axs[0].grid(alpha=.25)
    axs[1].set_ylabel('speed [m/s]'); axs[1].grid(alpha=.25)
    axs[2].set_ylabel('bumper gap [m]'); axs[2].axhline(.3,color='black',ls=':',lw=1); axs[2].grid(alpha=.25)
    diag=False
    for key,label,color in [('solve_time','solve [ms]','#2878b5'),('max_slack','max slack [m]','#d17b0f')]:
        vals=data.get((key,'mpc'))
        if vals is not None and len(vals):
            axs[3].plot(vals[:,0].astype(float)-t0,vals[:,1].astype(float),label=label,color=color,lw=1.2); diag=True
    axs[3].set_ylabel('MPC diagnostics'); axs[3].set_xlabel('time [s]'); axs[3].grid(alpha=.25)
    if diag: axs[3].legend(loc='best',fontsize=8)
    else: axs[3].text(.5,.5,'No MPC diagnostics recorded',ha='center',va='center',transform=axs[3].transAxes,color='#666')
    fig.tight_layout(); out=args.out or args.bag.rstrip('/')+'.png'; fig.savefig(out,dpi=140)
    print('cars:',', '.join(cars)); print('figure:',out)

if __name__=='__main__': main()
