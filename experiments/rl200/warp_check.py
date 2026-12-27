"""在相同 4.2 模型上逐毫秒比较 CPU 与 Warp，单世界，按墙钟限占空比。"""

import math
import time

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

wp.config.quiet = True
wp.init()
wp.set_device("cuda:0")
model = mj.MjModel.from_xml_path("fitted.xml")
model.geom_friction[0, 0] = 0.68
gpu = mw.put_model(model)
result = []
for angle in (0.0, 1.071, -0.961):
    d = mj.MjData(model)
    d.qpos[2] = 0.03245
    d.qpos[3] = math.cos(angle / 2)
    d.qpos[5] = math.sin(angle / 2)
    if angle:
        for _ in range(180):
            mj.mj_step(model, d)
    g = mw.put_data(model, d, nworld=1, nconmax=32, njmax=144)
    wp.synchronize()
    rows = []
    for i in range(130):
        t = time.monotonic()
        tau = (
            0.01181419
            * np.sign(angle or 1)
            * (min(i // 5 / 9, 1) * 3.55 if angle else (0.30 if i < 50 else -0.3))
        )
        d.ctrl[:] = tau
        g.ctrl.fill_(float(tau))
        mw.step(gpu, g)
        wp.synchronize()
        mj.mj_step(model, d)
        q = g.qpos.numpy()[0]
        rows.append(
            [
                i,
                tau,
                d.qpos[0],
                q[0],
                2 * math.atan2(d.qpos[5], d.qpos[3]),
                2 * math.atan2(q[5], q[3]),
                d.ncon,
                int(g.nacon.numpy()[0]),
            ]
        )
        elapsed = time.monotonic() - t
        time.sleep(min(1, max(0.025, elapsed * 24)))
    result.extend(rows)
    print(angle, rows[-1], flush=True)
np.savetxt(
    "warp.csv",
    result,
    delimiter=",",
    header="ms,Nm,x_cpu,x_gpu,pitch_cpu,pitch_gpu,n_cpu,n_gpu",
)
