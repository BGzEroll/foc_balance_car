"""Offline 3D videos use recorded generalized coordinates. No controller is run."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import time
import numpy as np
import mujoco as mj
from PIL import Image,ImageDraw,ImageFont
from imageio_ffmpeg import get_ffmpeg_exe
from car_env import model_xml,CASES,ROOT
from OpenGL.GL import glGetString,GL_RENDERER,GL_VENDOR

NAMES=("原地平衡","前后速度阶跃","正弦速度跟踪","快速反拨","急停","连续转向",
       "纵向与转向耦合","静止位置保持","重复外力","质量与质心改变","高时延与弱电机",
       "5° 坡面","低附着","接缝和凸起","组合赛道","连续扰动","大初始倾角",
       "高速往返","高强度复合","支撑姿态尝试")
SUB=("原始速度为零","同样的加速与制动指令","0.85 Hz 跟踪","每 0.48 秒换向",
     "检查松杆和停车位置","比对偏航角速度误差","连续偏航叠加前后反向","对比停车漂移",
     "固定物理时间施加扰动","改变车身质量、质心和惯量","同时降低电压与执行能力",
     "坡度参与轮地接触求解","摩擦系数 0.26","凸起约 2.5 mm","坡段、平台和局部低附着",
     "随机相位下的周期外力","从非零姿态恢复","±0.48 m/s","高速非平滑复合指令",
     "初始姿态约 52–57°")
BLUE="#65bbff";GREEN="#46dfbf";MUTED="#94a7bf";ORANGE="#f3b66c"
BG=(15,24,39)

def bind(path,width,height,font_path):
    font=ImageFont.truetype(font_path,int(18*width/1280))
    big=ImageFont.truetype(font_path,int(31*width/1280))
    small=ImageFont.truetype(font_path,int(14*width/1280))
    return font,big,small

def draw_graph(draw,region,trace,upto,dt,color,font,kind):
    x0,y0,x1,y1=region
    draw.rounded_rectangle(region,radius=6,fill="#192940")
    j0=max(0,upto-round(2.0/dt));end=min(len(trace),upto+1)
    if end-j0<2:return
    raw=trace[j0:end]
    refs=(0,1) if kind==0 else (4,10)
    title="速度   原始 / 实际" if kind==0 else "姿态 / 电流   俯仰与 IqL"
    draw.text((x0+8,y0+3),title,font=font,fill=MUTED)
    y0+=20
    ym=(y0+y1)/2
    draw.line((x0+3,ym,x1-3,ym),fill="#354964")
    lim=.53 if kind==0 else 1.
    for k,s in enumerate(refs):
        a=raw[:,s].copy()
        if kind==1 and k==1:a=a/4
        points=[]
        for i,y in enumerate(a):
            if np.isfinite(y):
                points.append((x0+4+(x1-x0-8)*(i/max(1,len(a)-1)),ym-np.clip(y/lim,-1,1)*(.44*(y1-y0))))
        if len(points)>1:draw.line(points,fill=color if k else "#788aa3",width=2)

def run(args):
    if args.plan:
        plan=json.loads(args.plan.read_text())
    else:
        plan=[dict(case=c,left=str(args.left),right=str(args.right),label="PC 仿真",slow=1.)
              for c in range(17)]
    output=args.output
    output.parent.mkdir(exist_ok=True,parents=True)
    font,large,small=bind(output,args.width,args.height,args.font)
    xpad=int(args.width*.018)
    middle=args.width//2
    yhead=int(args.height*.13)
    hview=int(args.height*.61)
    wview=middle-2*xpad
    bottom=yhead+hview
    renderers={}
    dt_cache={}
    writer=subprocess.Popen([get_ffmpeg_exe(),"-y","-hide_banner","-loglevel","error",
           "-f","rawvideo","-pixel_format","rgb24","-video_size",f"{args.width}x{args.height}",
           "-framerate",str(args.fps),"-i","-","-c:v","libx264","-preset","veryfast",
           "-threads","6","-crf","18","-pix_fmt","yuv420p","-movflags","+faststart",str(output)],
        stdin=subprocess.PIPE)
    start=time.monotonic()
    render_info=None
    frames=0
    def send(image):
        nonlocal frames
        writer.stdin.write(image.tobytes())
        frames+=1

    def render(q,case):
        nonlocal render_info
        variant={9:"payload",11:"slope",12:"slip",13:"bumps",14:"course"}.get(case,"flat")
        if variant not in renderers:
            m=mj.MjModel.from_xml_string(model_xml(variant,visualization=True))
            rw,rh=int(wview*args.render_scale),int(hview*args.render_scale)
            m.vis.global_.offwidth=rw
            m.vis.global_.offheight=rh
            r=mj.Renderer(m,rh,rw)
            d=mj.MjData(m); camera=mj.MjvCamera()
            camera.type=mj.mjtCamera.mjCAMERA_FREE
            camera.azimuth=138
            camera.elevation=-22
            camera.distance=.63
            renderers[variant]=m,r,d,camera
            msg=f"{glGetString(GL_VENDOR)!r} {glGetString(GL_RENDERER)!r}"
            if render_info is None:
                print("OpenGL",msg,flush=True)
                render_info=msg
        m,r,d,cam=renderers[variant]
        d.qpos[:]=q
        mj.mj_forward(m,d)
        cam.lookat[:]=[q[0]+.025,q[1],.051]
        r.update_scene(d,camera=cam)
        return Image.fromarray(r.render()).resize((wview,hview),Image.Resampling.BILINEAR)

    def title_page(heading,lines,seconds):
        card=Image.new("RGB",(args.width,args.height),BG)
        draw=ImageDraw.Draw(card)
        top=int(args.height*.22)
        draw.text((xpad*3,top),heading,font=large,fill="#ffffff")
        draw.line((xpad*3,top+60,args.width-xpad*3,top+60),fill=GREEN,width=2)
        for j,line in enumerate(lines):
            draw.text((xpad*3,top+93+j*41),line,font=font,fill=MUTED)
        for _ in range(round(seconds*args.fps)):send(card)

    title_page("ZD2808 平衡车 · 纯神经网络电流控制",
      ["传感器与状态估计 → Actor → 左右轮 Iq → 模拟电流环",
       "本片来自记录的 MuJoCo 三维轨迹。HIL 章节左右动作由真实 ESP32-S3 计算。",
       "左栏原 LQI，右栏候选策略。速度和转向误差相对于原始指令。"],6)
    for scene,entry in enumerate(plan):
        i=int(entry["case"]); label=entry.get("label","PC 仿真")
        packets=[]
        for which in ("left","right"):
            file=entry[which]
            if file not in dt_cache:
                dt_cache[file]=np.load(file)
            b=dt_cache[file]
            trail=b[str(i)][0]
            dt=float(b["dt"])
            valid=np.flatnonzero(np.isfinite(trail[:,14]))
            if not len(valid):raise ValueError(f"{file} case {i} has no poses")
            stop=valid[-1]+1
            failed=bool(np.any(trail[:stop,12]>.5))
            packets.append((trail,dt,stop,failed))
        clip=float(entry.get("seconds",max(len(z)*dt for z,dt,_,_ in packets)))
        slow=float(entry.get("slow",1))
        title_page(f"{scene+1:02d}  {NAMES[i]}",[label,SUB[i],
                    f"片段仿真时长 {clip:.1f} s   播放 {slow:g}×   两栏共享指令和时间基准"],2.0)
        cached={}; cached_frame={}
        for j in range(round(clip/slow*args.fps)):
            physical=j*slow/args.fps
            base=Image.new("RGB",(args.width,args.height),BG)
            draw=ImageDraw.Draw(base)
            draw.text((xpad,10),f"{NAMES[i]}  ·  {label}",font=large,fill="#f3f8ff")
            draw.text((args.width-int(args.width*.23),20),f"仿真时间 {physical:05.2f} s   ×{slow:g}",
                      font=font,fill=MUTED)
            for idx,(trail,dt,stop,failed) in enumerate(packets):
                frame=min(int(physical/dt),stop-1)
                row=trail[frame]
                x=xpad+idx*middle
                if j%args.render_every==0 and cached_frame.get(idx)!=frame:
                    cached[idx]=render(row[14:23],i);cached_frame[idx]=frame
                base.paste(cached[idx],(x,yhead))
                status=" · 越界，画面冻结" if failed and physical>=stop*dt else ""
                color=(BLUE,GREEN)[idx]
                title=("原 LQI + DOB","S3 上的 Actor" if "HIL" in label else "纯 Iq Actor")[idx]
                draw.text((x, yhead-26),title+status,font=font,fill=ORANGE if status else color)
                draw.text((x,bottom+5),
                    f"v {row[1]:+.3f}/{row[0]:+.3f} m/s   俯仰 {np.degrees(row[4]):+.1f}°   Iq {row[10]:+.2f}/{row[11]:+.2f} A",
                    font=small,fill="#f0f3f5")
                y1=bottom+int(args.height*.062);y2=args.height-int(args.height*.02)
                draw_graph(draw,(x,y1,x+wview//2-4,y2),trail,frame,dt,color,small,0)
                draw_graph(draw,(x+wview//2+3,y1,x+wview,y2),trail,frame,dt,color,small,1)
            send(base)
        print("scene",scene+1,NAMES[i],"frames",frames,"wall",round(time.monotonic()-start,2),flush=True)
    title_page("控制表现和部署",[
        "按原始命令评价速度与偏航，越界单独计数。",
        "报告保留两种接口的迟滞、未知载荷、坡道、低附着和失败轨迹。",
        "HIL 串口往返、MCU 内部推理和物理仿真时间分别记录。"],7)
    writer.stdin.close()
    if writer.wait()!=0:raise RuntimeError("ffmpeg encoding failed")
    output.with_suffix(".json").write_text(json.dumps(dict(renderer=render_info,frames=frames,
        fps=args.fps,render_every=args.render_every,render_scale=args.render_scale,size=[args.width,args.height],wall_s=time.monotonic()-start,plan=plan),
        ensure_ascii=False,indent=2))
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--left",type=Path)
    p.add_argument("--right",type=Path)
    p.add_argument("--plan",type=Path)
    p.add_argument("--font",default="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--width",type=int,default=1920)
    p.add_argument("--height",type=int,default=1080)
    p.add_argument("--fps",type=int,default=30)
    p.add_argument("--render-every",type=int,default=1)
    p.add_argument("--render-scale",type=float,default=1.)
    run(p.parse_args())
