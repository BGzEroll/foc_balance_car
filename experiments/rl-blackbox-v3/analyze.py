"""Compile episode statistics and plots without dropping failed or incomplete trials."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib import font_manager
import numpy as np


MEASURES=("speed_rmse_active","speed_gain","yaw_rmse_active","turn_gain","heading_rms_rad",
          "position_error_m","phase_lag_deg","sine_gain","brake_distance_m","recovery_s",
          "peak_iq_A","iq2_A2s","current_near_rail","quiet_world_speed_rms","zero_absolute_path_m",
          "pre_speed_rmse","post_speed_rmse","late_speed_rmse","adaptation_s","tilt_peak_deg","body_lean_peak_deg")


def write(path,rows):
    columns=list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,columns)
        w.writeheader();w.writerows(rows)


def values(rows,key):
    x=np.array([float(r[key]) for r in rows if r.get(key) not in ("",None)])
    return x[np.isfinite(x)]


def summary(groups):
    for keys,rows in sorted(groups.items()):
        m,part,*labels=keys
        output=dict(method=m,split=part,case=labels[0] if labels else "*",n=len(rows))
        for flag in ("passed","survived","numerical_failure"):
            output[flag]=int(values(rows,flag).sum())
        for key in MEASURES:
            x=values(rows,key)
            output[key]=float(x.mean()) if len(x) else np.nan
            if key in ("speed_rmse_active","quiet_world_speed_rms","adaptation_s"):
                output[key+"_p90"]=float(np.quantile(x,.9)) if len(x) else np.nan
        yield output


def main():
    p=argparse.ArgumentParser()
    p.add_argument("runs",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--font",type=Path)
    p.add_argument("--methods",nargs="*")
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    if a.font:
        font_manager.fontManager.addfont(a.font)
        plt.rcParams["font.family"]=font_manager.FontProperties(fname=a.font).get_name()
        if a.font.suffix.lower()==".otf":
            plt.rcParams["pdf.fonttype"]=3
    plt.rcParams.update({"axes.spines.right":False,"axes.spines.top":False,"axes.unicode_minus":False})
    cases,methods=defaultdict(list),defaultdict(list)
    allrows=[]
    for path in sorted((a.runs/"eval").glob("*.csv")):
        with path.open() as f:
            rows=list(csv.DictReader(f))
        trace_path=path.with_suffix(".npz")
        if trace_path.exists() and rows and "body_lean_peak_deg" not in rows[0]:
            with np.load(trace_path) as data:
                for case in {r["case"] for r in rows}:
                    lean=1.-2.*np.square(data[case][...,18:20]).sum(-1)
                    angles=np.degrees(np.arccos(np.clip(np.nanmin(lean,axis=1),-1.,1.)))
                    for row in rows:
                        if row["case"]==case:
                            row["body_lean_peak_deg"]=float(angles[int(row["repeats"])])
        for r in rows:
            allrows.append(r)
            cases[r["method"],r["split"],r["case"]].append(r)
            methods[r["method"],r["split"]].append(r)
    write(a.output/"episodes_all.csv",allrows)
    write(a.output/"case_summary.csv",list(summary(cases)))
    write(a.output/"method_summary.csv",list(summary(methods)))
    histories={}
    tr=[]
    for path in sorted(a.runs.glob("*/events.jsonl")):
        rows=[json.loads(l) for l in path.read_text().splitlines() if l.strip()]
        histories[path.parent.name]=rows
        batch=[r for r in rows if r["event"]=="train"]
        v=[r for r in rows if r["event"]=="validation"]
        if batch:
            tr.append(dict(run=path.parent.name,steps=int(rows[-1]["steps"]),wall_s=rows[-1]["wall_s"],
                        samples_per_s=float(np.median([r["sps"] for r in batch])),
                        max_torch_reserved_mib=max(r.get("allocated_mib",0) for r in batch),
                        peak_stage=max(r.get("level",0) for r in batch),
                        best_anchor=max((r["anchor"]["pass_rate"] for r in v),default=0.),
                        max_live=max((r["metrics"]["alive"] for r in v),default=0.)))
    write(a.output/"training_summary.csv",tr)
    with PdfPages(a.output/"第三阶段图表.pdf") as pdf:
        fig,axs=plt.subplots(2,2,figsize=(15,8),layout="constrained")
        for name,rows in histories.items():
            v=[r for r in rows if r["event"]=="validation"]
            if not v:
                continue
            x=[r["steps"]/1e6 for r in v]
            axs[0,0].plot(x,[r["metrics"]["alive"] for r in v],".-",label=name)
            axs[0,1].plot(x,[r["anchor"]["pass_rate"] for r in v],".-")
            axs[1,0].plot(x,[r["metrics"]["v_gain"] for r in v],".-")
            axs[1,1].plot(x,[r["metrics"]["level"] for r in v],".-")
        for ax,title in zip(axs.ravel(),("当前课程存活率","固定站立通过率","纵向指令有效增益","课程级别")):
            ax.set_title(title);ax.set_xlabel("环境步（百万）");ax.grid(alpha=.2)
        axs[0,0].legend(fontsize=6,ncol=2)
        pdf.savefig(fig);fig.savefig(a.output/"训练与课程.png",dpi=155);plt.close(fig)
        want=a.methods or []
        chosen=[(m,s,rs) for (m,s),rs in sorted(methods.items()) if s in ("test","final3") and m in want]
        if chosen:
            fig,ax=plt.subplots(figsize=(12,6),layout="constrained")
            labels=[f"{m} · {p}" for m,p,_ in chosen]
            survivors=[values(r,"survived").mean() for _,_,r in chosen]
            passed=[values(r,"passed").mean() for _,_,r in chosen]
            yy=np.arange(len(labels))
            ax.barh(yy,survivors,color="#bad5eb",label="存活")
            ax.barh(yy,passed,color="#42617e",height=.58,label="完成运动任务")
            ax.set_xlim(0,1.02);ax.set_yticks(yy,labels);ax.invert_yaxis()
            ax.set_xlabel("试验比例");ax.legend();ax.grid(axis="x",alpha=.2)
            pdf.savefig(fig);fig.savefig(a.output/"通过与存活.png",dpi=150);plt.close(fig)
        traces={m:np.load(a.runs/"eval"/(m+".npz")) for m in want if (a.runs/"eval"/(m+".npz")).exists()}
        cover=sorted(set().union(*(set(t.files)-{"dt"} for t in traces.values()))) if traces else []
        for case in cover:
            who=[(m,t) for m,t in traces.items() if case in t]
            if len(who)<2:
                continue
            fig,ax=plt.subplots(3,2,sharex=True,figsize=(13,8),layout="constrained")
            channels=((1,"速度 m/s",0),(3,"偏航角速度 rad/s",2),(4,"俯仰 rad",None),
                      (14,"世界 X m",None),(10,"左 Iq A",None),(11,"右 Iq A",None))
            for g,(k,title,target) in zip(ax.ravel(),channels):
                for i,(m,t) in enumerate(who):
                    z=t[case][0];step=float(t["dt"])
                    times=np.arange(len(z))*step
                    g.plot(times,z[:,k],label=m,lw=1.0)
                    if i==0 and target is not None:
                        g.plot(times,z[:,target],"k--",alpha=.4,lw=.9,label="原始指令")
                g.set_ylabel(title);g.grid(alpha=.18)
            ax[0,0].legend(fontsize=6,ncol=2)
            fig.suptitle(case)
            pdf.savefig(fig);plt.close(fig)
        grid_methods=[m for m in want if (m,"sweep") in methods]
        if grid_methods:
            fig,axes=plt.subplots(1,len(grid_methods),figsize=(3.8*len(grid_methods),4.4),layout="constrained",squeeze=False)
            for ax,m in zip(axes[0],grid_methods):
                grid=np.full((4,5),np.nan)
                for i,u in enumerate((.16,.30,.46,.62)):
                    for j,f in enumerate((.25,.50,.85,1.25,1.75)):
                        array=values(cases.get((m,"sweep",f"scan_{u:.2f}_{f:.2f}"),[]),"passed")
                        if len(array):
                            grid[i,j]=array.mean()
                            ax.text(j,i,f"{int(array.sum())}/{len(array)}",ha="center",va="center",fontsize=8)
                im=ax.imshow(grid,vmin=0,vmax=1,cmap="YlGn",aspect="auto")
                ax.set_xticks(range(5),[.25,.50,.85,1.25,1.75])
                ax.set_yticks(range(4),[.16,.30,.46,.62])
                ax.set(xlabel="命令 Hz",ylabel="幅值 m/s",title=m)
            fig.colorbar(im,ax=axes.ravel().tolist(),label="通过比例")
            pdf.savefig(fig);fig.savefig(a.output/"速度控制性能边界.png",dpi=150);plt.close(fig)
            fig,axes=plt.subplots(2,4,figsize=(14,6),layout="constrained",sharex=True)
            domain=(.25,.50,.85,1.25,1.75)
            for i,amp in enumerate((.16,.30,.46,.62)):
                axes[0,i].set_title(f"幅值 {amp:.2f} m/s")
                for m in grid_methods:
                    for j,metric in enumerate(("sine_gain","phase_lag_deg")):
                        ys=[]
                        for fr in domain:
                            rows=cases.get((m,"sweep",f"scan_{amp:.2f}_{fr:.2f}"),[])
                            vals=values([r for r in rows if int(r["survived"])],metric)
                            ys.append(float(np.median(vals)) if len(vals) else np.nan)
                        axes[j,i].plot(domain,ys,".-",label=m)
                axes[1,i].set_xlabel("命令 Hz")
                for ax in axes[:,i]:ax.grid(alpha=.2)
            axes[0,0].set_ylabel("基频增益");axes[1,0].set_ylabel("相位滞后 °")
            axes[0,0].legend(fontsize=6)
            pdf.savefig(fig);fig.savefig(a.output/"基频增益和相位.png",dpi=150);plt.close(fig)
        envelope=[m for m in want if (m,"envelope") in methods]
        if envelope:
            fig,axes=plt.subplots(1,len(envelope),figsize=(4.1*len(envelope),4.7),layout="constrained",squeeze=False)
            for ax,m in zip(axes[0],envelope):
                grid=np.full((3,3),np.nan)
                for j,d in enumerate((2,5,9)):
                    for i,hz in enumerate((80,180,380)):
                        vals=values(cases.get((m,"envelope",f"drive_d{d}_b{hz}"),[]),"passed")
                        if len(vals):
                            grid[i,j]=vals.mean()
                            ax.text(j,i,f"{int(vals.sum())}/{len(vals)}",ha="center",va="center")
                im=ax.imshow(grid,aspect="auto",vmin=0,vmax=1,cmap="YlGn")
                ax.set_xticks(range(3),(2,5,9));ax.set_yticks(range(3),(80,180,380))
                ax.set(xlabel="控制传输延迟 ms",ylabel="电流环带宽 Hz",title=m)
            fig.colorbar(im,ax=axes.ravel().tolist(),label="复合运动通过率")
            pdf.savefig(fig);fig.savefig(a.output/"执行器延迟及带宽.png",dpi=150);plt.close(fig)
        recovery_methods=[m for m,s in methods if s=="recovery"]
        if recovery_methods:
            fig,axes=plt.subplots(1,2,sharex=True,figsize=(13,4.8),layout="constrained")
            degrees=(48,62,76,89,96)
            for m in recovery_methods:
                trial_groups=[cases.get((m,"recovery",f"large_{i}"),[]) for i in degrees]
                for j,k in enumerate(("passed","survived")):
                    vals=[values(g,k) for g in trial_groups]
                    axes[j].plot(degrees,[v.mean() if len(v) else np.nan for v in vals],".-",label=m)
            for ax,title in zip(axes,("达到恢复门槛","存活至完整时长")):
                ax.set_xlabel("初始倾角测试上限 °");ax.set_ylabel("试验比例")
                ax.set_title(title);ax.grid(alpha=.2);ax.set_ylim(-.04,1.06)
            axes[0].legend(fontsize=7)
            pdf.savefig(fig);fig.savefig(a.output/"大倾角恢复.png",dpi=150);plt.close(fig)


if __name__=="__main__":
    main()
