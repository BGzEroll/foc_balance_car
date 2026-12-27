"""生成台架配置文件。每个标签保留在 npz 文件名中。"""
import sys
from pathlib import Path

def config(k,limit=.35,quiet=35,moving=55,switch=.5,b=440):
    return f'DOB {k/100:g} {limit:g} {quiet:g} {moving:g} {switch:g} {b:g}'

def trial(label,w,l,r,f,ms,d=0,hz=200,load=0,kib=1,mix=0):
    if d is None: d=(ms+99)//100
    return f'{label} LAB {w} {l:g} {r:g} {f:g} {ms} {d} {hz} {load} {kib} {mix}'

def screen():
    for k in (0,25,45,15,55,35,65):
        yield config(k)
        yield trial(f'p{k}',6,1,-1,1,5400,54)
        yield trial(f's{k}',4,.5,-.5,1,3600,36)
        yield trial(f'r{k}',5,-1,1,1,2600,26)
        yield trial(f'z{k}',1,-.08,.08,1,360,4)
        yield trial(f'm{k}',10,.10,-.10,1,350,4)
        yield trial(f'x{k}',0,-.10,.10,4,1200,12)

if __name__=='__main__':
    for x in screen():print(x)
