"""实车 MCU 摇杆回放。每段从零回零，空场下另测全幅。"""

import numpy as np

from joystick import limits, playback


def shapes():
    # 起步、匀速、快速回中均由 200 Hz 控制拍执行。
    for key, events in {
        "h": [(0.09, 0, 108), (0.14, 0, 105)],
        "q": [(0.18, 0, 92), (0.24, 0, 74)],
        "e": [(0.1, 0.42, 94), (0.095, -0.38, 102)],
        "n": [(0.13, 0, 68)],
        "c": [(0.265, 0, 97)],
    }.items():
        for inverted in [False, True]:
            start = 130
            for idx, (v, w, n) in enumerate(events):
                for sign in (1, -1):
                    k = key.upper() if inverted else key
                    s = sign * (-1 if inverted else 1)
                    amp = np.array([v, w]) / limits
                    raw = np.sign(amp) * (0.03 + 0.97 * abs(amp))
                    ramp = np.interp(np.arange(n + 1), [0, 13, n - 9, n], [0, 1, 1, 0])
                    u = playback(
                        s * ramp[:, None] * raw, np.random.default_rng(731 + n)
                    )
                    yield k, start, np.vstack((u, np.zeros((1, 2), "f")))
                    start += n + 362
    for sign, k in [(1, "t"), (-1, "T")]:
        t = np.arange(213)
        x = np.interp(t, [0, 12, 90, 109, 197, 212], [0, 1, 1, -1, -1, 0])
        u = playback(sign * x[:, None] * [0.239, 0], np.random.default_rng(33))
        yield k, 130, u


def render():
    keys = {}
    for key, start, u in shapes():
        keys.setdefault(key, []).append((start, u))
    code = "namespace sticks {struct point{float v,w;};\n"
    code += "inline void play(char key,unsigned tick,float& v,float& w){switch(key){\n"
    for key, tasks in keys.items():
        code += f"case '{key}':\n"
        for start, u in tasks:
            code += f"if(tick>={start} && tick<{start + len(u)}){{static constexpr point values[]={{"
            code += ",".join("{%.9ef,%.9ef}" % (f, r) for f, r in u)
            code += "};auto p=values[tick-%d];v=p.v;w=p.w;return;}\n" % start
        code += "break;\n"
    return "".join(keys), code + "}}}\n"
