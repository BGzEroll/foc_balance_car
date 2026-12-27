import numpy as np
def nominal():
    return np.array([0,0,.68,.95,1,.5,4,0,.18,.075,1.2,8.15,0,.7,0,.113,5,0,0,0,1,0,0,0,1,.31831,1,14,14,-1.2,0,0,0,0,0,0],dtype='f')

def domain(r,level=0,unseen=False):
    c=nominal()
    if level:
        c[2:12]=r.uniform([.48,.89,.93,.15,1.5,-.022,.12,.045,-3,7.48],[.85,1.05,1.07,1,5.5,.022,.63,.092,3,8.22])
        c[15:17]=r.uniform([.1,3],[.125,10])
        c[19]=r.uniform(.0001,.0005)
        c[21:23]=r.uniform([-.024,-.05],[.014,.05])
        c[24]=r.integers(100000)
        c[25:27]=r.uniform([.25,.92],[.5,1.09])
        c[27:29]=r.choice([10,12,14,16] if not unseen else [9,13,17,19],2)
        c[29:34]=r.uniform([-3,.002,.004,-.1,.04],[3,.022,.023,.1,.14])
        if level>=2:
            c[8]=r.uniform(.24,.85)
            c[19]=r.uniform(.0002,.00085)
            c[30:32]=r.uniform([.009,.012],[.035,.035])
            c[21]=r.uniform(-.032,.015)
            c[22]=r.uniform(-.08,.08)
        if unseen:
            c[4]=r.choice([.885,1.105])
            c[26]=r.choice([.87,1.14])
    return c

