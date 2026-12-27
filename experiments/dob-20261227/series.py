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

def poles():
    for n,(q,m,v,b) in enumerate([(35,55,.5,440),(25,55,.5,440),(30,70,1.,440),(25,65,.5,440),(35,75,.5,440),(45,45,.5,440),(30,70,.25,440),(30,60,.5,420),(30,60,.5,440),(30,60,.5,460)]):
        key=f'o{n}_'
        yield config(65,.24,q,m,v,b)
        yield trial(key+'v',4,.5,-.5,1,2550,32)
        yield trial(key+'r',5,.6,-.6,1,2050,30)
        yield trial(key+'n',0,.00001,-.00001,5,950,14)

def joint():
    settings=[(0,.35,35,55,.5,440),(25,.35,35,55,.5,440),(60,.20,30,60,.5,440),
              (65,.24,25,65,.5,440),(65,.24,30,70,.25,440),(70,.24,30,65,.5,440),
              (62,.24,30,60,.5,420),(65,.27,30,65,.5,440),(55,.24,25,65,.5,440)]
    for idx,params in enumerate(settings):
        yield config(*params)
        for name,w,l,r,f,ms in [('lo',4,.1,-.1,1,3200),('hi',4,-.5,.5,1,2500),
               ('flip',5,.5,-.5,1.25,2400),('tiny',3,.12,-.12,2,1000),
               ('ramp',7,.48,-.48,1,2600)]:
            yield trial(f'j{idx}_{name}',w,l,r,f,ms,int(ms/85))

def adc_checks():
    yield config(0)
    for i in range(10):
        yield trial(f'zero{i}',0,0,0,4,115,1)
    for i,(l,r) in enumerate([(.4,0),(0,.4),(.4,-.4),(1.0,1.0)]):
        yield trial(f'move{i}',0,l,r,12,115,1)
    yield trial('hot3',0,2.8,-2.8,1,2000,20)
    yield 'OFF'
    for n in range(3):
        for j,(div,sample,order) in enumerate([(0,2,0),(0,2,1),(0,2,2),(0,3,0),(0,4,0),(1,2,0),(0,1,0)]):
            yield f'off{n}_{j} STATIC {div} {sample} {order}'
    for old in (1,0):
        for mag in (.45,.47,.475,.478,.48):
            yield f'angle{old}_{int(mag*1000)} MAP {mag} {old}'

def repeat():
    sets=[(0,.35,35,55),(25,.35,35,55),(65,.24,25,65),(70,.24,30,65),(65,.2,30,65)]
    for rep in range(2):
        for j in ([0,3,1,2,4] if rep==0 else [2,1,4,3,0]):
            yield config(*sets[j])
            key=f'u{rep}{j}_'
            sign=1-2*rep
            yield trial(key+'v',4,.2*sign,-.2*sign,1,3200,34)
            yield trial(key+'r',5,.6*sign,-.6*sign,1,2400,26)
            yield trial(key+'p',6,sign,-sign,1,5400,54)
            if not rep:
                for code in [1,10,13]:
                    yield trial(key+f'near{code}',code,.13,-.13,1,350,4)
                yield trial(key+'z',0,0,0,1,920,10)
        yield config(0)
        yield trial(f'equal{rep}',6,1.58*sign,-1.58*sign,1,5400,54)
