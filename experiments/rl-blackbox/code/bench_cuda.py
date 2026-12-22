import csv,time
import numpy as np
import torch as t
import warp as wp
from car_env import Car,ROOT

rows=[]
for n in (128,512,1536,2048):
    g=Car(n,"cuda",.005,evaluation=True,scenario=0)
    c=Car(1,"cpu",.005,evaluation=True,scenario=0)
    g.q[:]=g.tensor(c.q.numpy())
    g.v.zero_(); g.warm.zero_()
    c.warm.zero_()
    for i in range(25):
        current=.0012*np.sin(.3*i)
        c.ctrl[:]=current;g.ctrl[:]=current
        c.physics();g.physics()
    err=float(np.max(np.abs(g.q[0].cpu().numpy()-c.q[0].numpy())))
    t.cuda.synchronize()
    start=time.monotonic()
    for i in range(250):
        with wp.ScopedStream(g.stream):wp.capture_launch(g.graph)
    wp.synchronize_stream(g.stream)
    elapsed=time.monotonic()-start
    ov=getattr(g.wd,"overflow",None)
    rows.append((n,250,elapsed,250*n/elapsed,err,int(wp.to_torch(ov).count_nonzero()) if ov is not None else -1))
    print(rows[-1],flush=True)
with (ROOT/"runs/mjwarp_bench.csv").open("w",newline="") as f:
    z=csv.writer(f);z.writerow(["worlds","ticks","wall_s","control_samples_per_s","qpos_delta_125ms","overflow_worlds"]);z.writerows(rows)
