"""Render every encoded scene frame from synchronized recorded 3D solver states."""
import argparse,json,subprocess,time
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image,ImageDraw,ImageFont
from imageio_ffmpeg import get_ffmpeg_exe
from OpenGL.GL import glGetString,GL_RENDERER
from plant import scene_xml
from tasks import TEST
from metrics import score

titles={"step":"原始速度阶跃","hard_step":"±0.54 m/s 加速和制动","rapid_reverse":"0.48 秒连续反向",
        "combined":"纵向与转向联合","large_recover":"大初始倾角恢复","course":"实物理赛道及检查点",
        "latency":"低电压、弱执行器和较大时延","support":"支撑姿态尝试","brake":"松杆制动",
        "slope":"5° 坡面","midrun_dynamics":"运行中驱动力变化","impulse":"外力恢复","position":"定位与停车"}
task_map={x.name:x for x in TEST}

def render(a):
    L=np.load(a.left);R=np.load(a.right)
    names=[s.split("@")[0] for s in a.scenes]
    assert all(s in L and s in R for s in names)
    WIDTH,HEIGHT=2560,1440
    xpad=36;panel_w=1208;panel_h=860;top=174
    font=ImageFont.truetype(a.font,32)
    title=ImageFont.truetype(a.font,52)
    small=ImageFont.truetype(a.font,26)
    muted="#9eb3cc"
    colors=["#73b8ff","#59e1bd"]
    p=subprocess.Popen([get_ffmpeg_exe(),"-y","-hide_banner","-loglevel","error",
        "-f","rawvideo","-pixel_format","rgb24","-video_size",f"{WIDTH}x{HEIGHT}",
        "-framerate",str(a.fps),"-i","-","-c:v","libx264","-preset","veryfast","-threads","6",
        "-crf","18","-pix_fmt","yuv420p","-movflags","+faststart",str(a.output)],stdin=subprocess.PIPE)
    total=0;models={};renderer=None;details=[]
    start=time.monotonic()
    def send(im):
        nonlocal total
        p.stdin.write(im.tobytes());total+=1
    def slate(name,lines,seconds):
        image=Image.new("RGB",(WIDTH,HEIGHT),"#101b2a")
        d=ImageDraw.Draw(image)
        d.text((140,245),name,font=title,fill="#f3f6ff")
        d.line((140,360,2400,360),fill=colors[1],width=4)
        for j,line in enumerate(lines):
            d.text((140,445+j*94),line,font=font,fill=muted)
        for i in range(round(seconds*a.fps)):send(image)
    def view(q,kind):
        nonlocal renderer
        if kind not in models:
            m=mj.MjModel.from_xml_string(scene_xml(kind,visualization=True))
            rw,rh=round(panel_w*a.scale),round(panel_h*a.scale)
            m.vis.global_.offwidth=rw;m.vis.global_.offheight=rh
            r=mj.Renderer(m,rh,rw)
            d=mj.MjData(m)
            c=mj.MjvCamera();c.type=mj.mjtCamera.mjCAMERA_FREE;c.azimuth=135;c.elevation=-24;c.distance=.60
            models[kind]=m,r,d,c
            renderer=glGetString(GL_RENDERER).decode()
        m,r,d,c=models[kind]
        d.qpos[:]=q;mj.mj_forward(m,d)
        c.lookat[:]=[q[0]+.04,q[1],.050]
        r.update_scene(d,camera=c)
        return Image.fromarray(r.render()).resize((panel_w,panel_h),Image.Resampling.BILINEAR)
    def plot(draw,trace,index,dt,sub,clr,col,lim,label):
        x0,y0,x1,y1=sub
        draw.rounded_rectangle(sub,radius=11,fill="#1b2b43")
        draw.text((x0+12,y0+5),label,font=small,fill=muted)
        mid=(y0+35+y1)*.5
        draw.line((x0+7,mid,x1-8,mid),fill="#576986",width=1)
        start=max(0,index-round(1.5/dt))
        for k,s in enumerate(col):
            ar=trace[start:index+1:3,s]*(.25 if s==10 else 1.)
            pts=[(x0+7+(x1-x0-14)*j/max(len(ar)-1,1),mid-np.clip(value/lim,-1,1)*.42*(y1-y0-32))
                 for j,value in enumerate(ar) if np.isfinite(value)]
            if len(pts)>1:draw.line(pts,fill=clr if k else "#8da0b7",width=2)
    slate("ZD2808 · 主动运动与姿态恢复",[
        "左栏原 LQI，右栏纯 Iq Actor。相同试验种子、原始摇杆指令与执行器约束。",
        "每帧由记录的求解器姿态重新绘制。失稳的画面在标记时刻停住。",
        "平衡存活、跟踪通过、全赛道穿越分别计数。"],4.)
    for order,spec in enumerate(a.scenes,1):
        name,sep,duration=spec.partition("@")
        task=task_map[name]
        l,r=[b[name][0] for b in (L,R)]
        shown=float(duration) if sep else task.duration
        dt=float(L["dt"])
        status=[]
        for tr in (l,r):
            stop=np.flatnonzero(np.isfinite(tr[:,14]))
            status.append((int(stop[-1])+1,bool((tr[stop,12]>.5).any())))
        verdicts=[score(tr,task,dt) for tr in (l,r)]
        label=lambda s: "通过" if s["passed"] else "存活 / 任务失败" if s["survived"] else "失稳"
        slate(f"{order:02d}  {titles.get(name,name)}",
              [f"固定复现种子的第一组轨迹   ·   物理场景 {task.variant}",
               f"全程验收   LQI {label(verdicts[0])}   ·   Actor {label(verdicts[1])}",
               f"摘录仿真前 {shown:.1f} s，等速播放。命令门槛与完整轨迹见报告。"],1.6)
        for i in range(round(shown*a.fps)):
            sec=i/a.fps
            im=Image.new("RGB",(WIDTH,HEIGHT),"#101b2a")
            draw=ImageDraw.Draw(im)
            draw.text((xpad,15),titles.get(name,name),font=title,fill="white")
            draw.text((2015,30),f"仿真 {sec:05.2f} s",font=font,fill=muted)
            for k,(tr,(end,fail)) in enumerate(zip((l,r),status)):
                j=min(int(sec/dt),end-1)
                ox=xpad+1280*k
                row=tr[j]
                im.paste(view(row[14:23],task.variant),(ox,top))
                label=["原项目 LQI + DOB","纯 Iq Actor"][k]
                if fail and sec>=end*dt:label+="  ·  失稳记录在此终止"
                draw.text((ox,top-46),label,font=font,fill="#ffab77" if fail and sec>=end*dt else colors[k])
                draw.text((ox,1050),f"v {row[1]:+.3f} / {row[0]:+.3f} m/s   俯仰 {np.degrees(row[4]):+.1f}°"
                          f"   Iq {row[10]:+.2f}/{row[11]:+.2f} A   X {row[14]:+.2f} m",
                          font=font,fill="#f2f5ff")
                plot(draw,tr,j,dt,(ox,1118,ox+605,1410),colors[k],(0,1),.65,"原始速度与实际前向速度")
                plot(draw,tr,j,dt,(ox+615,1118,ox+panel_w,1410),colors[k],(4,10),1.1,"俯仰 rad 与左轮 Iq / 4 A")
            send(im)
        details.append(dict(task=name,duration=shown,traces=str(a.left)+" | "+str(a.right)))
        print(order,name,total,round(time.monotonic()-start,1),renderer,flush=True)
    slate("如何阅读结果",["运动有效期间单独统计误差、方向一致性和响应幅度。",
         "失稳、停在途中、未到目标各自计数。姿态较小不能抵消没完成指令。"],4)
    p.stdin.close()
    if p.wait():raise RuntimeError("ffmpeg failed")
    a.output.with_suffix(".json").write_text(json.dumps(dict(width=WIDTH,height=HEIGHT,encoded_fps=a.fps,
            scene_render_fps=a.fps,views_per_frame=2,scale=a.scale,renderer=renderer,
            frames=total,duration=total/a.fps,seconds_rendered=time.monotonic()-start,scenes=details),ensure_ascii=False,indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--left",type=Path,required=True);p.add_argument("--right",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--font",required=True)
    p.add_argument("--fps",type=int,default=60);p.add_argument("--scale",type=float,default=.66)
    p.add_argument("--scenes",nargs="+",default=["hard_step@4","rapid_reverse@4","combined@4","large_recover@4","course@10","latency@4"])
    render(p.parse_args())
