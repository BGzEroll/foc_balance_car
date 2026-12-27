"""固件和实车对照共用的序列。每段的指令或电流结束后至少留 2 s。"""

import numpy as np

trials = {
    "o": [(0, 0, 0, 0, 0)] * 2,
    "w": [
        (120, 0.065, 0, 0, 0),
        (120, -0.065, 0, 0, 0),
        (100, 0, 0.32, 0, 0),
        (100, 0, -0.32, 0, 0),
        (140, 0.078, 0.34, 0, 0),
        (140, -0.078, -0.34, 0, 0),
    ],
    "k": [(340, v, 0, 0, 0) for v in (0.01, -0.01, 0.028, -0.028, 0.052, -0.052)],
    "d": [
        (170, 0.13, 0, 0, 0),
        (170, -0.13, 0, 0, 0),
        (145, 0.09, -0.42, 0, 0),
        (145, -0.09, 0.42, 0, 0),
    ],
    "p": [(18, 0, 0, a, a) for a in (0.17, -0.17, 0.32, -0.32)]
    + [(14, 0, 0, a, -a) for a in (0.17, -0.17)],
    "i": [
        (19, 0, 0, a, b)
        for a, b in [
            (0.24, 0),
            (-0.24, 0),
            (0, 0.24),
            (0, -0.24),
            (0.38, 0.38),
            (-0.38, -0.38),
        ]
    ],
    "g": [(320, v, 0, 0, 0) for v in (0.005, -0.005, 0.015, -0.015, 0.04, -0.04)],
    "y": [
        (90, 0.04, -0.24, 0, 0),
        (140, -0.057, 0.34, 0, 0),
        (165, 0.075, 0.19, 0, 0),
        (90, -0.063, 0, 0, 0),
    ],
}
for key, opp in [
    ("w", "W"),
    ("k", "K"),
    ("d", "D"),
    ("p", "P"),
    ("i", "I"),
    ("g", "G"),
]:
    trials[opp] = [(n, -v, -y, -l, -r) for n, v, y, l, r in trials[key]]


def events(key):
    start = 200
    for n, v, y, l, r in trials[key]:
        yield start, n, v, y, l, r
        start += n + 428


def stimulus(key):
    e = list(events(key))
    u = np.zeros((sum(b[0] + 428 for b in trials[key]) + 200, 7), "f")
    for i, n, v, w, l, r in e:
        u[i : i + n, :2] = v, w
        u[i : i + n, 4:6] = l, r
    return u


def header():
    s = """#pragma once
#include <stdint.h>
namespace road {
struct event {char key;uint32_t start,length;float v,w,left,right;};
constexpr event events[]={"""
    for k in trials:
        for i, n, v, w, l, r in events(k):
            s += "{'%s',%d,%d,%.8ff,%.8ff,%.8ff,%.8ff},\n" % (k, i, n, v, w, l, r)
    return s + "};}\n"
