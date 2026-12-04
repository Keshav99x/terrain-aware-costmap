"""Why the cells a robot drives over were unknown in the terrain risk grid.

For bags from tools/run_slam_trial.bash (needs /terrain/risk_grid and /tf).
Each moving sample is classified by its cell in the risk grid published 1 s
earlier: known, dropped (published in some earlier grid, then gone), or
never seen. Reports time since dropped cells were last published (> 14 s
points at the 15 s stale timeout) and how many never-seen cells were driven
while reversing (the depth camera faces forward).
Usage: python3 tools/terrain_coverage_diag.py BAG_DIR [BAG_DIR ...]
"""
import sys, math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for bag in sys.argv[1:]:
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={t.name:t.type for t in r.get_all_topics_and_types()}
    grids=[];ob=[]
    while r.has_next():
        tp,d,st=r.read_next()
        if tp=='/terrain/risk_grid':
            m=deserialize_message(d,get_message(types[tp])); i=m.info
            a=np.array(m.data,dtype=np.int8).reshape(i.height,i.width); rows,cols=np.nonzero(a>=0)
            ox,oy=i.origin.position.x,i.origin.position.y
            keys=set(zip(np.floor((ox+(cols+0.5)*0.1)/0.1+1e-6).astype(int),np.floor((oy+(rows+0.5)*0.1)/0.1+1e-6).astype(int)))
            grids.append((st*1e-9,keys,ox,oy))
        elif tp=='/tf':
            m=deserialize_message(d,get_message(types[tp]))
            for t in m.transforms:
                if t.header.frame_id=='odom' and t.child_frame_id=='base_footprint':
                    q=t.transform.rotation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    ob.append((st*1e-9,t.transform.translation.x,t.transform.translation.y,yaw))
    ob=np.array(ob); gt=np.array([g[0] for g in grids])
    last_seen={}; gi=0; prev=None; cls={'known':0,'dropped':0,'never':0}; drop_dt=[]; never_back=0; never_t=[]; drop_inwin=0
    t0=ob[0,0]
    for t,x,y,yaw in ob[::10]:
        if prev is not None:
            dx,dy=x-prev[0],y-prev[1]
            if math.hypot(dx,dy)<0.01: continue
            fwd=dx*math.cos(yaw)+dy*math.sin(yaw)
        else: prev=(x,y); continue
        prev=(x,y)
        while gi<len(grids) and grids[gi][0]<=t-1.0:
            for k in grids[gi][1]: last_seen[k]=grids[gi][0]
            gi+=1
        key=(math.floor(x/0.1+1e-6),math.floor(y/0.1+1e-6))
        if gi>0 and key in grids[gi-1][1]: cls['known']+=1
        elif key in last_seen:
            cls['dropped']+=1; drop_dt.append(t-1.0-last_seen[key])
        else:
            cls['never']+=1; never_t.append(t-t0); never_back+= fwd<0
    n=sum(cls.values())
    print(bag.split('/')[-1], {k:f"{100*v/n:.0f}%" for k,v in cls.items()}, f"n={n}")
    d=np.array(drop_dt)
    if len(d): print(f"  dropped: time since last published, median {np.median(d):.1f} s, share >14 s (prune) {100*np.mean(d>14):.0f}%, share <2 s {100*np.mean(d<2):.0f}%")
    nt=np.array(never_t)
    if len(nt): print(f"  never-seen: driving backwards {100*never_back/len(nt):.0f}%, in first 10 s of motion {100*np.mean(nt<nt.min()+10):.0f}%")
