from pathlib import Path
import numpy as np
import json,csv
from scipy.signal import savgol_filter
root=Path(__file__).parent
step=2*np.pi/4096

def rms(x):return float(np.sqrt(np.mean(x*x)))
def longest(t,cond):
    starts,ends=np.where(np.diff(np.r_[False,cond,False]))[0].reshape(-1,2).T
    return max(t[ends-1]-t[starts],default=0.)
def read(file):
    with np.load(file) as z:
        m=json.loads(str(z['meta']))
        if not m['cmd'].startswith('LAB '):return
        k,limit,q,v,transition,b=map(float,m['dob'].split()[1:])
        wave,l,r,f,ms,d,hz,load,kib,mix=map(float,m['cmd'].split()[1:])
        for wheel,amp in zip('lr',(l,r)):
            if wheel not in z:continue
            x=z[wheel]
            side=0 if wheel=='l' else 1
            sign=int(m['ident'].split('dir=')[1].split(',')[side])
            if 'dt' in x.dtype.names:
                # 小于 20 ms 的细节另用高采样短段，长段只存原码、实际编码器时刻、Iq 与请求/补偿。
                u=x
                x=np.zeros(len(u),dtype=[('us','i4'),('age','i2'),('raw','u2')]+[(k,'f4') for k in 'iq id req comp ref speed dist bus'.split()])
                for column in ('raw','iq'):x[column]=u[column]
                x['us']=np.arange(len(u))*int(d)*100+u['dt']
                x['req']=u['req'].astype(float)*8
                x['comp']=u['comp'].astype(float)*4
                for column in ('ref','speed','dist','id','bus'):x[column]=np.nan
            t=x['us'].view('i4').astype(float)*1e-6
            te=t-x['age'].view('i2')*1e-6
            angle=np.unwrap(x['raw']*step)*sign
            meta=dict(batch=file.parent.name,name=file.stem,wheel=wheel,k=k,limit=limit,quiet=q,moving=v,transition=transition,b=b,wave=int(wave),amp=amp,hz=hz,freq=f,load=load,ms=ms)
            yield meta,t,te,angle,x
def series(t,a,period):
    return (np.interp(t+period/2,t,a)-np.interp(t-period/2,t,a))/period
def common(m,t,te,a,x):
    n=len(t)
    v=x['speed'].astype(float)
    d=x['dist']*.001;c=x['comp']*.001;req=x['req']*.001;ref=x['ref']*.001;iq=x['iq']*.001
    return dict(**m,n=n,dt=np.median(np.diff(t)),span=np.ptp(a),delta=a[-1]-a[0],v_rms=rms(v),v_peak=max(abs(v)),dist=rms(d),dist_pk=max(abs(d)),comp=rms(c),sat=np.mean(abs(c)>=m['limit']-.001),req=rms(req),iq=rms(iq),peak=max(abs(iq)),bias=iq.mean(),id=rms(x['id']*.001),err=rms(iq-ref),sum_error=max(abs(req+c-ref)),vbus_raw=x['bus'].mean(),age=np.mean(x['age'].view('i2')) if np.isfinite(d[0]) else np.nan)
def speed(m,t,te,a,x):
    cmd=m['amp']
    start=min(.5,t[-1]*.20)
    keep=(te>start)&(te<t[-1]-.12)
    s=te[keep];y=a[keep]
    err=y-y[0]-cmd*(s-s[0])
    v20=series(te,a,.02)[keep];v50=series(te,a,.05)[keep];v100=series(te,a,.1)[keep]
    # 停顿按带方向的前进量计算，阈值至少需要理想位移四码。反向回落也计入。
    tau=max(.05,step*4/abs(cmd))
    local=series(te,a,tau)[keep]*np.sign(cmd)
    stall=local<.2*abs(cmd)
    vel=x['speed'][keep].astype(float)
    offset=np.arange(-.035,.0351,.001)
    shift=offset[np.argmin([rms(vel-np.interp(s-i,s,v20)) for i in offset])] if np.isfinite(vel[0]) else np.nan
    return dict(mean=(y[-1]-y[0])/(s[-1]-s[0]),v20=rms(v20-cmd),v50=rms(v50-cmd),v100=rms(v100-cmd),vpeak=max(abs(v20)),traj=err.std(),range=np.ptp(err),stall=stall.mean(),long=longest(s,stall),delay=shift,quantile=np.percentile(abs(v20),95))
def pulses(m,t,te,a,x):
    # 固定时间片内以方向归一后的 0.06 rad 突破为准，另记初动与后续位移
    wave=m['wave']
    interval={6:.3,7:.65,1:1.,10:1.,13:1.,16:.55}[wave]
    for j in range(round(m['ms']/1000/interval) if wave in (6,7,16) else 1):
        window=(t>=j*interval)&(t<(j+1)*interval)
        req=x['req'].astype(float)*.001
        on=np.where(window & (abs(req)>.0001))[0]
        if len(on)<2:continue
        date=t[on[0]]
        sign=np.sign(req[on[0]])
        t0=np.where((te>=date-.028)&(te<date-.002))[0]
        if len(t0)<2:continue
        base=np.median(a[t0]);y=sign*(a-base)
        travel=y[on]
        vel=series(te,a,.02)*sign
        success=travel.max()>=.06
        idx=on[np.argmax(travel>=.06)] if success else on[-1]
        onset=on[np.argmax(travel>=.008)] if travel.max()>=.008 else None
        after=on[te[on]>date+.04]
        settle=on[t[on]>=t[on[-1]]-.03]
        iq=x['iq'].astype(float)*sign*.001
        c=x['comp'].astype(float)*sign*.001
        d=x['dist'].astype(float)*sign*.001
        release=window & (t>t[on[-1]]) & (t<t[on[-1]]+.025)
        yield dict(**m,j=j,sign=sign,angle=base%(2*np.pi),initial=x['raw'][on[0]],prior_v=np.median(vel[t0]),request=max(abs(req[on])),success=int(success),delay=(te[idx]-date)*1000 if success else np.nan,first=(te[onset]-date)*1000 if onset else np.nan,req_at=abs(req[idx]),iq_at=np.mean(iq[max(on[0],idx-1):idx+2]),travel=travel.max(),jump=np.max(vel[on])*.02,peak_v=max(vel[on]),peak_acc=max(((np.interp(te+.01,te,vel)-np.interp(te-.01,te,vel))/.02)[on]) if len(after) else 0,actual=iq[settle].mean(),dist=d[settle].mean(),comp=c[settle].mean(),sat=np.mean(abs(c[on])>=m['limit']-.001),rms=rms(iq[on]),peak=max(abs(iq[on])),still=np.ptp(a[settle]),off_c=max(abs(c[release]),default=0.))
def reversals(m,t,te,a,x):
    if m['wave']!=5:return
    h=.5/m['freq']
    for j in range(1,int(t[-1]/h)):
        edge=j*h;sign=np.sign(m['amp'])*(-1)**j
        v=series(te,a,.02)*sign
        active=(te>=edge)&(te<edge+h*.8)
        got=active&(v>=abs(m['amp'])*.5)
        yield dict(**m,j=j,success=int(got.any()),delay=1000*(te[got][0]-edge) if got.any() else np.nan,overshoot=max(v[active])-abs(m['amp']),back=max(0,-min((a[active]-np.interp(edge,te,a))*sign)),peak_iq=max(abs(x['iq'][active]))*.001)
def save(path,rows):
    if not rows:return
    with path.open('w') as f:
        writer=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
def analyze(files):
    c=[];s=[];p=[];r=[]
    for file in files:
        for m,t,te,a,x in read(file):
            c.append(common(m,t,te,a,x))
            if m['wave']==4 and m['amp']:s.append(dict(**c[-1],**{k:v for k,v in speed(m,t,te,a,x).items() if k not in c[-1]}))
            if m['wave'] in (6,7,1,10,13,16):p.extend(pulses(m,t,te,a,x))
            if m['wave']==5 and m['amp']:r.extend(reversals(m,t,te,a,x))
    return c,s,p,r
if __name__=='__main__':
    for name,rows in zip(['signals','speed','pulses','reversals'],analyze(sorted((root/'data').glob('*/*.npz')))):
        save(root/(name+'.csv'),rows)
        print(name,len(rows))
