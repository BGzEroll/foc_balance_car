"""Summaries retain failures, and energy comparisons use paired passing trials."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from tasks import TEST,SCREEN,SWEEP,STRESS,TRANSFER
from metrics import score

ROOT=Path(__file__).resolve().parents[1];RUN=ROOT/"runs"
plt.rcParams.update({"font.family":"Noto Sans CJK SC","axes.unicode_minus":False,
                     "pdf.fonttype":42,"axes.spines.top":False,"axes.spines.right":False})
M=("speed_rmse_active","velocity_static_reference","speed_gain","direction_agreement",
   "yaw_rmse_active","turn_gain","turn_direction_agreement","speed_rmse_transition","speed_zero_rmse",
   "phase_lag_deg","sine_gain","step_t50_s","reversal_cross_s","brake_distance_m","brake_settle_s",
   "position_error_m","heading_error_rad","course_sections","course_finished","recovery_s",
   "tilt_peak_deg","tilt_rms_deg","roll_peak_deg","roll_rms_deg","heading_rms_rad","peak_iq_A",
   "current_near_rail","current_slew_A_s","iq2_A2s","numerical_failure")
LABELS={"static":"静止","step":"阶跃","hard_step":"高速往返","brake":"制动","position":"定位",
        "sine":"正弦","reverse":"反向","rapid_reverse":"快速反向","turn90":"直角转向",
        "fast_turn":"高速转向","combined":"速度偏航复合","slope":"坡面","slope_reverse":"坡面反向",
        "slip":"薄附着","bumps":"接缝","course":"全程赛道","payload":"载荷","latency":"高时延",
        "impulse":"纵向扰动","side_impulse":"侧向扰动","recover":"恢复","large_recover":"大姿态恢复",
        "support":"支撑起立","long":"持续操控","midrun_dynamics":"中途改变执行能力"}

def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def write(p,rows):
    if rows:
        with p.open("w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def floats(rs,k):
    return np.array([float(r[k]) for r in rs if r.get(k)],dtype=float)
def mean(rs,k):
    z=floats(rs,k)
    return float(np.nanmean(z)) if np.isfinite(z).any() else np.nan

def rescore(method,rows):
    path=RUN/f"{method}.npz"
    if not path.exists() or not rows:return
    tasks={t.name:t for t in (*TEST,*SCREEN,*SWEEP,*STRESS,*TRANSFER)}
    with np.load(path) as bundle:
        if "dt" not in bundle:return
        updated={case:[score(t,tasks[case],float(bundle["dt"])) for t in bundle[case]]
                 for case in {r["case"] for r in rows} if case in bundle and case in tasks}
    for row in rows:
        if row["case"] in updated:row.update(updated[row["case"]][int(row["repeats"])])

def make():
    whole=[]
    for p in sorted(RUN.glob("*.csv")):
        if p.stem in ("episodes_all","method_summary","case_summary","tier_summary"):continue
        r=read(p)
        if r and "passed" in r[0] and "method" in r[0]:
            rescore(p.stem,r)
            whole+=r
    # Early rerun prior to electrical observation audit is kept as a separate diagnostic.
    for r in whole:
        if r["method"] in ("LQI_test","LQI_v2_test"):r["split"]="initial_baseline"
    fields=["method","split","case","kind","tier","repeats","seed","survived","passed","goal_ok",
            "motion_ok","turn_ok","seconds","speed_rmse_active","speed_gain"]
    fields+=sorted(set().union(*[set(r) for r in whole])-set(fields))
    with (RUN/"episodes_all.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(whole)
    gs=defaultdict(list);cs=defaultdict(list);ts=defaultdict(list)
    for r in whole:
        gs[r["method"],r["split"]].append(r)
        cs[r["method"],r["split"],r["case"]].append(r)
        ts[r["method"],r["split"],r["tier"]].append(r)
    def item(groups,cat):
        rows=[]
        for keys,rs in sorted(groups.items()):
            method,split,*detail=keys
            done=[r for r in rs if int(r["survived"])]
            passed=[r for r in rs if int(r["passed"])]
            rows.append(dict(method=method,split=split,**({cat:detail[0]} if detail else {}),
                         n=len(rs),survived=len(done),passed=len(passed),movement_failed=sum(1-int(r["motion_ok"]) for r in rs),
                         rotation_failed=sum(1-int(r["turn_ok"]) for r in rs),
                         numerical_failures=sum(int(r.get("numerical_failure",0) or 0) for r in rs),
                         duration_mean=mean(rs,"seconds"),**{key:mean(rs,key) for key in M},
                         passed_energy=mean(passed,"iq2_A2s")))
        return rows
    write(RUN/"method_summary.csv",item(gs,""));write(RUN/"case_summary.csv",item(cs,"case"))
    write(RUN/"tier_summary.csv",item(ts,"tier"))
    base={(r["case"],r["repeats"]):r for r in gs.get(("LQI_matched","test"),[]) if int(r["passed"])}
    fairness=[]
    for (name,phase),row in gs.items():
        if phase!="test" or name in ("LQI_matched","score_still","score_weak"):continue
        twin=[]
        for r in row:
            b=base.get((r["case"],r["repeats"]))
            if not b or not int(r["passed"]):continue
            # Also require comparable movement gain for the active axes.
            if any(np.isfinite(float(r[k])) and abs(float(r[k])-float(b[k]))>.14 for k in ("speed_gain","turn_gain")):
                continue
            twin.append((r,b))
        if twin:
            left,right=zip(*twin)
            fairness.append(dict(method=name,n=len(twin),actor_energy=mean(left,"iq2_A2s"),
                                 LQI_energy=mean(right,"iq2_A2s"),actor_pitch=mean(left,"tilt_rms_deg"),
                                 LQI_pitch=mean(right,"tilt_rms_deg")))
    write(RUN/"paired_effort.csv",fairness)
    train=[]
    for path in sorted((ROOT/"models").glob("*/train.csv")):
        rr=read(path)
        if not rr:continue
        train.append(dict(run=path.parent.name,steps=int(rr[-1]["steps"]),wall_s=float(rr[-1]["wall_s"]),
                          median_sps=float(np.median(floats(rr[3:] or rr,"sps"))),
                          numerical_fault_last=int(rr[-1].get("backend_fault_total",0)),
                          peak_cuda_reserved_mib=float(floats(rr,"torch_reserved_mib").max())))
    write(RUN/"training_summary.csv",train)
    return gs,cs,train,fairness

def figures(primary,gs,cs,train,fair):
    palette=["#28465f","#008879","#c36624","#635297"]
    with PdfPages(RUN/"阶段二图表.pdf") as pdf:
        fig,axs=plt.subplots(2,2,figsize=(12.5,8),layout="constrained")
        for j,summary in enumerate(train):
            name=summary["run"]
            if name in ("smoke","motion_warm101","legacy_warm101","motion_pair101","legacy_pair101","mlp96_s202","gru96_s202"):continue
            x=read(ROOT/"models"/name/"train.csv")
            xx=floats(x,"steps")/1e6
            for ax,k in zip(axs.ravel(),("command_projection","moving_rmse","falls_per_1000","kl")):
                v=floats(x,k)
                ax.plot(xx,v,label=name,lw=1.2)
        for ax,title in zip(axs.ravel(),("训练中原始速度投影增益","训练运动期间速度 RMSE m/s","每千步失稳/后端终止","PPO KL")):
            ax.set_title(title);ax.set_xlabel("百万环境步");ax.grid(alpha=.2)
        axs[0,0].legend(fontsize=6,ncol=2)
        pdf.savefig(fig);fig.savefig(RUN/"训练收敛.png",dpi=150);plt.close(fig)

        selections=sorted(RUN.glob("selected_screen_*.json"))
        if selections:
            fig,axs=plt.subplots(2,1,sharex=True,figsize=(11,7),layout="constrained")
            for path in selections:
                detail=json.loads(path.read_text());c=detail["candidates"]
                name=path.stem.removeprefix("selected_screen_")
                steps=[x["steps"]/1e6 for x in c]
                axs[0].plot(steps,[x["passed"]/x["total"] for x in c],".-",label=name)
                axs[1].plot(steps,[x["active_rmse"] for x in c],".-",label=name)
            axs[0].set_ylabel("严格任务通过率");axs[1].set_ylabel("活动 RMSE m/s")
            axs[1].set_xlabel("百万环境步")
            for ax in axs:ax.grid(alpha=.22)
            axs[0].legend(ncol=2,fontsize=8)
            pdf.savefig(fig);fig.savefig(RUN/"检查点独立验证.png",dpi=150);plt.close(fig)

        base="LQI_matched"
        chosen=[m for m in (base,"prior_terrain_s808",primary,"preview_physical") if (RUN/f"{m}.npz").exists()]
        sets={m:dict(np.load(RUN/f"{m}.npz")) for m in chosen}
        for task in TEST:
            if not any(task.name in b for b in sets.values()):continue
            fig,ax=plt.subplots(3,2,sharex=True,figsize=(11.7,8.3),layout="constrained")
            for a,(ref,col,scale,label) in zip(ax.ravel(),((0,1,1000,"速度 mm/s"),(2,3,180/np.pi,"转速 °/s"),
                 (None,4,180/np.pi,"俯仰 °"),(None,14,1,"世界 X m"),(None,10,1,"左 Iq A"),(None,11,1,"右 Iq A"))):
                for i,(method,data) in enumerate(sets.items()):
                    if task.name not in data:continue
                    z=data[task.name][0,::5]
                    tm=np.arange(len(z))*float(data["dt"])*5
                    if i==0 and ref is not None:a.plot(tm,z[:,ref]*scale,"--",color="#888888",label="原始指令")
                    a.plot(tm,z[:,col]*scale,color=palette[i],label=method,lw=1.25)
                a.grid(alpha=.18);a.set_ylabel(label)
            for a in ax[-1]:a.set_xlabel("时间 s")
            ax[0,0].legend(fontsize=7)
            fig.suptitle(LABELS[task.name]+" · 物理轨迹，失败后终止记录")
            pdf.savefig(fig);plt.close(fig)
        methods=[m for m in ("sweep_LQI","sweep_prior","sweep_primary") if (m,"sweep") in gs]
        if methods:
            fig,axs=plt.subplots(1,len(methods),figsize=(12,4.5),layout="constrained",squeeze=False)
            for ax,m in zip(axs[0],methods):
                val=np.full((4,5),np.nan)
                for i,a in enumerate((.16,.30,.46,.62)):
                    for j,hz in enumerate((.25,.50,.85,1.25,1.75)):
                        k=f"scan_{a:.2f}_{hz:.2f}"
                        rr=cs.get((m,"sweep",k),[])
                        if rr:val[i,j]=sum(int(r["passed"]) for r in rr)/len(rr)
                im=ax.imshow(val,vmin=0,vmax=1,cmap="YlGn",aspect="auto")
                for i in range(4):
                    for j in range(5):
                        if np.isfinite(val[i,j]):ax.text(j,i,f"{val[i,j]:.2f}",ha="center",va="center",fontsize=8)
                ax.set_title(m); ax.set_xticks(range(5),[.25,.50,.85,1.25,1.75]);ax.set_yticks(range(4),[.16,.30,.46,.62])
                ax.set_xlabel("指令 Hz");ax.set_ylabel("幅值 m/s")
            fig.colorbar(im,ax=axs.ravel().tolist(),label="严格通过比例")
            pdf.savefig(fig);fig.savefig(RUN/"动态边界.png",dpi=150);plt.close(fig)
            fig,axes=plt.subplots(2,4,sharex=True,figsize=(13,6),layout="constrained")
            hz=[.25,.50,.85,1.25,1.75]
            for i,a in enumerate((.16,.30,.46,.62)):
                axes[0,i].set_title(f"幅值 {a:.2f} m/s")
                for j,m in enumerate(methods):
                    blocks=[cs.get((m,"sweep",f"scan_{a:.2f}_{h:.2f}"),[]) for h in hz]
                    for k,key in enumerate(("sine_gain","phase_lag_deg")):
                        y=[mean([r for r in b if int(r["survived"])],key) for b in blocks]
                        axes[k,i].plot(hz,y,label=m,color=palette[j],marker="o",ms=4)
                for ax in axes[:,i]:ax.grid(alpha=.2)
                axes[1,i].set_xlabel("Hz")
            axes[0,0].set_ylabel("基频响应增益");axes[1,0].set_ylabel("相位滞后 °")
            axes[0,0].legend(fontsize=6)
            pdf.savefig(fig);fig.savefig(RUN/"幅频与相频.png",dpi=150);plt.close(fig)

        methods=[m for m in ("stress_LQI","stress_primary","stress_gru") if (m,"stress") in gs]
        if methods:
            fig,axes=plt.subplots(1,len(methods),figsize=(4.5*len(methods),4.6),layout="constrained",squeeze=False)
            for ax,name in zip(axes[0],methods):
                table=np.full((3,3),np.nan)
                for i,delay in enumerate((2,5,9)):
                    for j,kt in enumerate((70,85,100)):
                        rs=cs.get((name,"stress",f"drive_{delay}_{kt}"),[])
                        if rs:table[i,j]=mean(rs,"passed")
                        if rs:ax.text(j,i,f"{sum(int(r['passed']) for r in rs)}/{len(rs)}",ha="center",va="center")
                im=ax.imshow(table,vmin=0,vmax=1,cmap="YlGn",aspect="auto")
                ax.set(xlabel="额定 Kt 比例 %",ylabel="搬运时延 ms",title=name)
                ax.set_xticks(range(3),[70,85,100]);ax.set_yticks(range(3),[2,5,9])
            fig.colorbar(im,ax=axes.ravel().tolist(),label="严格通过比例")
            pdf.savefig(fig);fig.savefig(RUN/"驱动力与延迟.png",dpi=150);plt.close(fig)

        if fair:
            fig,ax=plt.subplots(figsize=(10,6),layout="constrained")
            for row in fair:
                x=row["actor_energy"]/row["LQI_energy"]
                y=row["actor_pitch"]-row["LQI_pitch"]
                ax.scatter(x,y,s=20+1.3*row["n"])
                ax.annotate(f"{row['method']} ({row['n']})",(x,y),xytext=(4,4),textcoords="offset points",fontsize=7)
            ax.axvline(1,ls=":",color="gray");ax.axhline(0,ls=":",color="gray")
            ax.grid(alpha=.18);ax.set_xscale("log")
            ax.set(xlabel="Actor / LQI 的电流平方积分",ylabel="Actor − LQI 的俯仰 RMS °",
                   title="只比较双方均通过且运动增益相近的配对试验")
            pdf.savefig(fig);fig.savefig(RUN/"配对电流与姿态.png",dpi=150);plt.close(fig)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--primary",default="test_responsive_teacher414")
    p.add_argument("--tables-only",action="store_true")
    p.add_argument("--font",type=Path,help="CJK font file when the font is unavailable in Matplotlib's cache")
    a=p.parse_args()
    if a.font:
        font_manager.fontManager.addfont(a.font)
        plt.rcParams["font.family"]=font_manager.FontProperties(fname=a.font).get_name()
        if a.font.suffix.lower()==".otf":plt.rcParams["pdf.fonttype"]=3
    gs,cs,train,fair=make()
    if not a.tables_only:figures(a.primary,gs,cs,train,fair)
