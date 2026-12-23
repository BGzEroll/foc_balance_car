"""Native 1440p three-way comparison at a fixed redraw rate."""
import argparse
import json
import subprocess
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from imageio_ffmpeg import get_ffmpeg_exe
from OpenGL.GL import GL_RENDERER, glGetString
from PIL import Image, ImageDraw, ImageFont

from evaluate_v3 import score
from protocol import SUITES
from plant import scene_xml


TASKS={t.name:t for suite in SUITES.values() for t in suite}
TITLES={"hard_step":"高速阶跃与往返","rapid_reverse":"快速反拨","combined":"纵偏同时突变",
        "course":"完整赛道穿越","large_recover":"大倾角恢复","random_joystick":"不可预测摇杆",
        "left_drive_drop":"左轮驱动突降","battery_fade":"电压与驱动力缓降",
        "contact_pitch":"实际接触支撑尝试","long_switch":"持续多工况转换",
        "val_stationary":"独立静止训练验证"}


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--panel",action="append",required=True,help="中文名称=轨迹 NPZ")
    p.add_argument("--override",action="append",default=[],help="场景:栏索引:中文名称:轨迹NPZ")
    p.add_argument("--scenes",nargs="+",required=True)
    p.add_argument("--font",required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--fps",type=int,default=60)
    a=p.parse_args()
    width,height=2560,1440
    panels=[]
    for item in a.panel:
        label,path=item.split("=",1)
        panels.append((label,np.load(path),path))
    overrides={}
    for item in a.override:
        case,slot,label,path=item.split(":",3)
        overrides[case,int(slot)]=(label,np.load(path),path)
    pwidth=(width-44-18*(len(panels)-1))//len(panels)
    ph=805;top=145
    headline=ImageFont.truetype(a.font,54)
    font=ImageFont.truetype(a.font,29)
    mini=ImageFont.truetype(a.font,23)
    colors=("#78b9ed","#9de1aa","#f2a373")
    pproc=subprocess.Popen([get_ffmpeg_exe(),"-y","-hide_banner","-loglevel","error","-f","rawvideo",
        "-pixel_format","rgb24","-video_size",f"{width}x{height}","-framerate",str(a.fps),"-i","-",
        "-c:v","libx264","-preset","veryfast","-threads","5","-crf","18","-pix_fmt","yuv420p",
        "-movflags","+faststart",str(a.output)],stdin=subprocess.PIPE)
    cache={};gpu=None;frames=0;records=[];begin=time.monotonic()
    def send(img):
        nonlocal frames
        pproc.stdin.write(img.tobytes())
        frames+=1
    def slate(title,lines,seconds):
        img=Image.new("RGB",(width,height),"#111827")
        d=ImageDraw.Draw(img)
        d.text((100,265),title,font=headline,fill="#f4f6fa")
        for j,line in enumerate(lines):
            d.text((100,385+j*70),line,font=font,fill="#b7c6dc")
        for _ in range(round(seconds*a.fps)):
            send(img)
    def view(z,variant):
        nonlocal gpu
        if variant not in cache:
            m=mj.MjModel.from_xml_string(scene_xml(variant,visualization=True))
            m.vis.global_.offwidth=pwidth;m.vis.global_.offheight=ph
            d=mj.MjData(m);renderer=mj.Renderer(m,ph,pwidth)
            c=mj.MjvCamera();c.type=mj.mjtCamera.mjCAMERA_FREE
            c.azimuth=135;c.distance=.61;c.elevation=-24
            cache[variant]=(m,d,renderer,c)
            gpu=glGetString(GL_RENDERER).decode()
        m,d,r,c=cache[variant]
        d.qpos[:]=z[14:23]
        mj.mj_forward(m,d)
        c.lookat[:]=[z[14]+.043,z[15],.051]
        r.update_scene(d,camera=c)
        return Image.fromarray(r.render())
    def series(d,tr,i,x0,y0,columns,scale,dt,color,title):
        box=(x0,y0,x0+pwidth,y0+113)
        d.rounded_rectangle(box,radius=9,fill="#202c43")
        d.text((x0+9,y0+3),title,font=mini,fill="#bac8df")
        mid=y0+69
        d.line((x0+7,mid,x0+pwidth-8,mid),fill="#55617b",width=1)
        start=max(0,i-round(1.6/dt));n=max(1,i-start)
        for k,col in enumerate(columns):
            pairs=[(x0+8+(pwidth-18)*j/n,mid-35*np.clip(v/scale,-1,1))
                   for j,v in enumerate(tr[start:i+1,col]) if np.isfinite(v)]
            if len(pairs)>1:
                d.line(pairs,fill=color if k else "#a0aaba",width=2)
    slate("无传统教师的平衡车运动控制",
          ["基准、既有模仿与新策略使用同一 CAD 接触模型。", "轨迹显示原始指令、实际速度、姿态、电流和验收结果。"],3)
    for spec in a.scenes:
        key,_,window=spec.partition("@")
        task=TASKS[key]
        start,end=map(float,window.split(":")) if window else (0.,task.duration)
        label=TITLES.get(key,key)
        rows=[]
        for panel,default in enumerate(panels):
            name,data,path=overrides.get((key,panel),default)
            tr=data[key][0]
            dt=float(data["dt"])
            meta=score(tr,task,dt)
            last=int(np.flatnonzero(np.isfinite(tr[:,14]))[-1])
            rows.append((name,tr,dt,meta,last))
        slate(label,[f"{name}｜{'通过' if meta['passed'] else '未通过'}｜{'完整存活' if meta['survived'] else '失稳'}"
                     for name,_,_,meta,_ in rows],1.25)
        for j in range(round((end-start)*a.fps)):
            now=start+j/a.fps
            canvas=Image.new("RGB",(width,height),"#111827")
            dr=ImageDraw.Draw(canvas)
            dr.text((22,12),label,font=headline,fill="#f4f6fa")
            dr.text((2200,32),f"{now:05.2f} s",font=font,fill="#b7c6dc")
            for k,(name,tr,dt,meta,last) in enumerate(rows):
                i=min(round(now/dt),last)
                z=tr[i];x=22+k*(pwidth+18)
                canvas.paste(view(z,task.variant),(x,top))
                dr.text((x,95),name+(" · 已失稳" if not meta["survived"] and now>last*dt else ""),
                        font=font,fill=colors[k%len(colors)])
                dr.text((x,960),f"v {z[1]:+.2f} / {z[0]:+.2f} m/s    Iq {z[10]:+.2f}/{z[11]:+.2f} A",
                        font=mini,fill="#e7edf6")
                lean=np.degrees(np.arccos(np.clip(1-2*np.square(z[18:20]).sum(),-1,1)))
                dr.text((x,997),f"车身倾角 {lean:.1f}°    世界 X {z[14]:+.2f} m",font=mini,fill="#e7edf6")
                series(dr,tr,i,x,1040,(0,1),.75,dt,colors[k%len(colors)],"速度命令与世界速度")
                series(dr,tr,i,x,1167,(2,3),3.2,dt,colors[k%len(colors)],"偏航命令与实际转速")
                series(dr,tr,i,x,1295,(10,11),4.,dt,colors[k%len(colors)],"左右 Iq")
            send(canvas)
        records.append(dict(case=key,start=start,end=end,
            traces=[overrides.get((key,i),source)[2] for i,source in enumerate(panels)]))
        print(key,frames,round(time.monotonic()-begin,2),gpu,flush=True)
    pproc.stdin.close()
    if pproc.wait():
        raise RuntimeError("video encoding failed")
    a.output.with_suffix(".json").write_text(json.dumps(dict(width=width,height=height,fps=a.fps,frames=frames,
         gpu=gpu,seconds=time.monotonic()-begin,panels=[path for _,_,path in panels],scenes=records),ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
