"""仅记录固定机位下电池外壳颜色区域的中心像素，不能作为力或精确里程。"""

import sys
import time

import av
import numpy as np

with (
    av.open(sys.argv[1], timeout=5) as stream,
    open(sys.argv[2], "w", buffering=1) as f,
):
    print("time,x,y,pixels", file=f)
    for k, frame in enumerate(stream.decode(video=0)):
        if k % 4:
            continue
        b = (
            frame.reformat(width=544, height=306, format="rgb24")
            .to_ndarray()
            .astype("i2")
        )
        r, g, p = b.transpose(2, 0, 1)
        j, i = np.where((r > 85) & (r - g > 33) & (p - g > 28) & (r - p < 70))
        if len(i) > 50:
            print(time.time(), np.median(i), np.median(j), len(i), sep=",", file=f)
