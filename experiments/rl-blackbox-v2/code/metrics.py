"""Motion-aware scoring. Survival and successful motion are independent counters."""
import numpy as np
from tasks import command,COURSE_BANDS,COURSE_END

def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else np.nan

def settle(mask,length):
    if len(mask)<length:return np.nan
    indices=np.flatnonzero(np.convolve(mask,np.ones(length,dtype=np.int32),"valid")==length)
    return float(indices[0]) if len(indices) else np.nan

def ratio(x,y):
    denom=np.dot(x,x)
    return float(np.dot(x,y)/denom) if denom>1e-8 else np.nan

def transitions(actual,target,tm,dt,threshold):
    ix=np.flatnonzero(np.abs(np.diff(target,prepend=target[0]))>threshold)
    times=[];overs=[];attempted=0
    for i,end in zip(ix,np.r_[ix[1:],len(tm)]):
        if i+2>=end or (end-i)*dt<.12:continue
        if abs(target[i])<threshold:continue
        base=actual[i];goal=target[i]
        d=goal-base
        if abs(d)<.2*threshold:continue
        attempted+=1
        u=actual[i:end]
        hit=np.flatnonzero((u-base)*np.sign(d)>=.5*abs(d))
        if len(hit):times.append(float(hit[0]*dt))
        overs.append(float(np.maximum(0,(u-goal)*np.sign(d)).max()))
    return float(np.median(times)) if times else np.nan,len(times),attempted,max(overs,default=np.nan)

def score(raw,task,dt):
    n=round(task.duration/dt)
    active_data=np.flatnonzero(np.isfinite(raw[:,14]))
    if not len(active_data):raise ValueError("No accumulated state")
    z=raw[:active_data[-1]+1]
    failed=(z[:,12]>.5).any() or len(z)<n
    tm=np.arange(n)*dt
    u=command(task,tm)
    v=np.zeros(n);w=np.zeros(n);v[:len(z)]=z[:,1];w[:len(z)]=z[:,3]
    use=np.abs(u[:,0])>=.055;turn=np.abs(u[:,1])>=.18
    err=rms((v-u[:,0])[use]);yaw_err=rms((w-u[:,1])[turn])
    vr=rms(u[use,0]);wr=rms(u[turn,1])
    g=ratio(u[use,0],v[use]);gy=ratio(u[turn,1],w[turn])
    direction=float(np.mean(v[use]*np.sign(u[use,0])>.12*np.abs(u[use,0]))) if use.any() else np.nan
    turn_direction=float(np.mean(w[turn]*np.sign(u[turn,1])>.12*np.abs(u[turn,1]))) if turn.any() else np.nan
    stream=z[:,14:16];dx=stream[-1]-stream[0]
    path=float(np.linalg.norm(np.diff(stream,axis=0),axis=1).sum())
    hd=np.unwrap(z[:,6])-z[0,6];desired_yaw=float(u[:,1].sum()*dt)
    target_x=float(u[:,0].sum()*dt)
    final_x=float(dx[0]);position_error=float(np.linalg.norm(dx-[target_x,0]))
    yaw_error=float(abs(np.arctan2(np.sin(hd[-1]-desired_yaw),np.cos(hd[-1]-desired_yaw))))
    rv,nh,na,overs=transitions(z[:,1],u[:len(z),0],tm[:len(z)],dt,.085)
    rv_y,nh_y,na_y,overs_y=transitions(z[:,3],u[:len(z),1],tm[:len(z)],dt,.20)
    change=np.r_[False,np.abs(np.diff(u[:,0]))>.07]
    event=np.flatnonzero(change)
    cuts=np.zeros(n,bool)
    for k in event:cuts[k:min(n,k+round(.18/dt))]=True
    quiet=(~use)&(~turn)&(tm>=.6)
    braked=np.flatnonzero(np.r_[False,(np.abs(u[:-1,0])>.055)&(~use[1:])])
    brake_distance=brake_time=np.nan
    if len(braked):
        i=int(braked[-1]); seg=z[i:]
        if i>0 and len(seg)>.25/dt and abs(z[i-1,1])>.055:
            hit=settle(np.abs(seg[:,1])<.045,round(.25/dt))
            if np.isfinite(hit):
                brake_time=float(hit*dt)
                brake_distance=float(np.linalg.norm(seg[int(hit),14:16]-seg[0,14:16]))
    reversals=np.flatnonzero(np.r_[False,u[:-1,0]*u[1:,0]<-.004])
    crossed=[]
    reversal_windows=0
    for i in reversals:
        end=min(len(z),i+round(.8/dt))
        if end<=i:continue
        reversal_windows+=1
        hit=np.flatnonzero(np.sign(u[i,0])*z[i:end,1]>=.05)
        if len(hit):crossed.append(float(hit[0]*dt))
    settled=np.isfinite(brake_time)
    contact=z[:,31]>.5 if z.shape[1]>=32 else np.zeros(len(z),bool)
    recovery=np.nan
    if task.kind in ("recovery","impulse"):
        start=round((2.29 if task.kind=="impulse" else 0)/dt)
        q=z[start:]
        if len(q):
            ok=(~contact[start:])&(np.abs(q[:,4])<.18)&(np.abs(q[:,5])<.17)&(np.abs(q[:,1]-q[:,0])<.12)
            recovery=settle(ok,round(.35/dt))*dt
    bands=[]
    last=-1
    for a,b in COURSE_BANDS:
        hit=np.flatnonzero((z[:,14]>=a)&(z[:,14]<b)&(np.abs(z[:,15])<=.28)&(np.arange(len(z))>last))
        if len(hit):last=hit[0];bands.append(float(last*dt))
        else:break
    course_end=bool(len(bands)==len(COURSE_BANDS) and
                    ((z[last:,14]>=COURSE_END)&(np.abs(z[last:,15])<=.28)).any())
    # For active axes the ideal motionless reference has normalized RMS 1 and zero gain.
    motion=(not use.any() or (err<.83*vr and g>.48 and direction>.67))
    rotation=(not turn.any() or (yaw_err<.84*wr and gy>.55 and turn_direction>.70))
    task_done=True
    if task.kind=="course":
        task_done=course_end
    if task.kind=="position":
        task_done=position_error<=.085 and final_x>=.82*target_x and abs(z[-1,1])<.06 and yaw_error<.23
    if task.kind=="turn":
        task_done=yaw_error<.22 and abs(hd[-1])>=.82*abs(desired_yaw) and path<.31
    if task.kind in ("static",):
        task_done=path<.16 and position_error<.065 and yaw_error<.22
    if task.kind=="brake":
        task_done=settled and brake_time<=1.25 and brake_distance<=.38 and abs(z[-1,1])<.055
    if task.kind in ("recovery","impulse"):
        task_done=np.isfinite(recovery) and recovery<=1.8
    amp=phase=np.nan
    if task.kind=="sine" and use.any():
        angle=2*np.pi*(tm-.6)/task.period
        train=(tm>.6+task.period)&(tm<task.duration-1.)
        if train.sum()>5:
            mat=np.column_stack((np.sin(angle[train]),np.cos(angle[train]),np.ones(train.sum())))
            eq=np.linalg.lstsq(mat,v[train],rcond=None)[0]
            amp=float(np.hypot(*eq[:2])/task.amplitude)
            phase=float(-np.degrees(np.arctan2(eq[1],eq[0])))
    return dict(survived=int(not failed),passed=int(not failed and motion and rotation and task_done),
        motion_ok=int(motion),turn_ok=int(rotation),goal_ok=int(task_done),seconds=float(len(z)*dt),
        speed_rmse_active=err,velocity_static_reference=vr,speed_rmse_transition=rms((v-u[:,0])[cuts]),
        speed_zero_rmse=rms(v[quiet]),yaw_rmse_active=yaw_err,yaw_static_reference=wr,
        speed_gain=g,turn_gain=gy,direction_agreement=direction,turn_direction_agreement=turn_direction,
        phase_lag_deg=phase,sine_gain=amp,step_t50_s=rv,step_hit=nh,step_attempts=na,overshoot_m_s=overs,
        turn_t50_s=rv_y,turn_hit=nh_y,turn_attempts=na_y,turn_overshoot_rad_s=overs_y,
        brake_distance_m=brake_distance,brake_settle_s=brake_time,
        reversal_cross_s=float(np.median(crossed)) if crossed else np.nan,
        reversal_cross_count=len(crossed),reversal_windows=reversal_windows,
        position_error_m=position_error,max_progress_m=float(z[:,14].max()),world_x_final=final_x,
        commanded_distance_m=target_x,heading_error_rad=yaw_error,path_m=path,
        course_sections=len(bands),course_finished=int(course_end),recovery_s=recovery,
        tilt_peak_deg=float(np.degrees(np.abs(z[:,4]).max())),tilt_rms_deg=float(np.degrees(rms(z[:,4]))),
        roll_peak_deg=float(np.degrees(np.abs(z[:,5]).max())),roll_rms_deg=float(np.degrees(rms(z[:,5]))),
        heading_rms_rad=rms(np.arctan2(np.sin(hd-np.cumsum(u[:len(z),1])*dt),np.cos(hd-np.cumsum(u[:len(z),1])*dt))),
        contact_seconds=float(contact.sum()*dt),numerical_failure=int(z.shape[1]>32 and z[:,32].max()>.5),peak_iq_A=float(np.max(np.abs(z[:,10:12]))),
        current_near_rail=float(np.mean(np.abs(z[:,10:12])>=3.95)),current_slew_A_s=rms(np.diff(z[:,10:12],axis=0)/dt),
        iq2_A2s=float(np.square(z[:,10:12]).sum()*dt))
