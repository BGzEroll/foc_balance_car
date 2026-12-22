from pathlib import Path
import argparse,csv,subprocess
from PIL import Image,ImageDraw,ImageFont
from imageio_ffmpeg import get_ffmpeg_exe
p=argparse.ArgumentParser()
p.add_argument("main",type=Path);p.add_argument("output",type=Path)
p.add_argument("--font",required=True)
p.add_argument("--score",type=Path,required=True)
a=p.parse_args()
with a.score.open() as f: score=list(csv.DictReader(f))
def show(name):
    r=next(r for r in score if r["method"]==name)
    return f'{r["passed"]}/{r["trials"]} 通过 · {r["survived"]}/{r["trials"]} 完成'
w,h=2560,1440
i=Image.new("RGB",(w,h),(15,24,39));d=ImageDraw.Draw(i)
space=ImageFont.truetype(a.font,42);title=ImageFont.truetype(a.font,60)
d.text((150,185),"实测结论 · 均使用原始用户指令",font=title,fill="#edf5ff")
d.line((150,300,2400,300),fill="#46dfbf",width=4)
lines=[
    "三维公平对照   原 LQI: "+show("LQI_dob_v2"),
    "三维公平对照   纯 Iq Actor: "+show("raw128_s202_v2"),
    "快速反拨速度 RMS: 0.364 → 0.261 m/s，两者均超出跟踪门槛",
    "ESP32-S3    64 节点 FP32 推理 P99 155 µs",
    "真实传感器影子   200 Hz，估计与推理 P99 249 µs",
    "真实 S3 末次检查点：贴地 5° 坡面锁步持续 8 s",
    "纯 Actor 架构可运行。坡面、强延迟和支撑起立继续单独验证。"]
for j,k in enumerate(lines):
    d.text((150,395+104*j),k,font=space,fill="#a6b9cc" if j%2==0 else "#eef4fc")
tmp=a.output.parent
png=tmp/"end-summary.png"; card=tmp/"end-summary.mp4"; concat=tmp/"render-concat.txt"
i.save(png)
ff=get_ffmpeg_exe()
subprocess.run([ff,"-y","-hide_banner","-loglevel","error","-loop","1","-framerate","30","-i",str(png),
                "-t","12","-c:v","libx264","-preset","veryfast","-threads","6","-crf","18",
                "-pix_fmt","yuv420p","-movflags","+faststart",str(card)],check=True)
concat.write_text(f"file '{a.main.resolve()}'\nfile '{card.resolve()}'\n")
subprocess.run([ff,"-y","-hide_banner","-loglevel","error","-f","concat","-safe","0","-i",str(concat),
                "-c","copy","-movflags","+faststart",str(a.output)],check=True)
