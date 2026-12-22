"""Compare full task outcomes separately from surviving trajectory error."""
import csv
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from car_env import ROOT,CASES
RUN=ROOT/"runs"
plt.rcParams.update({"font.family":"Noto Sans CJK SC","axes.unicode_minus":False,"pdf.fonttype":42})
LABELS=["静止","阶跃","正弦","反拨","急停","转向","复合","位置保持","扰动","载荷","延迟",
        "坡面","低摩擦","接缝","赛道","持续","倾角恢复","高速","激烈复合","支撑起立"]

def read(path):
    with path.open() as f:return list(csv.DictReader(f))

def write(path,rows):
    if not rows:return
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def figures(train, bycase):
    with PdfPages(RUN/"对照曲线.pdf") as pdf:
        fig,ax=plt.subplots(2,1,figsize=(11.7,8),sharex=True,layout="constrained")
        for name,rows in train.items():
            y=[r for r in rows if r["validation_completion"]]
            if not y:continue
            x=np.array([int(r["steps"])/1e6 for r in y])
            valid=np.array([float(r["validation_completion"]) for r in y])
            ax[0].plot(x,valid,".-",label=name)
            err=np.array([float(r["validation_speed_rmse_m_s"])*1000 for r in y])
            ax[1].plot(x[valid>.8],err[valid>.8],".-")
        ax[0].legend(ncol=3,fontsize=7)
        ax[0].set_ylabel("独立验证完成比例")
        ax[1].set_ylabel("速度 RMSE mm/s\n仅完成率 >80% 的检查点")
        ax[1].set_xlabel("环境步数（百万）")
        for p in ax:p.grid(alpha=.25)
        pdf.savefig(fig);fig.savefig(RUN/"收敛曲线.png",dpi=150);plt.close(fig)
        selections=("LQI_dob_v2","raw128_s202_v2","student64_v2","terrain_s808_v2")
        available={name:dict(np.load(RUN/f"{name}.npz")) for name in selections
                   if (RUN/f"{name}.npz").exists()}
        palette=["#244462","#117D6F","#D07129","#8273C2"]
        for i,label in enumerate(LABELS):
            fig,axs=plt.subplots(3,2,figsize=(11.7,8.3),sharex=True,layout="constrained")
            for ax,(target,actual,scale,name) in zip(axs.ravel(),(
                 (0,1,1000,"速度 mm/s"),(2,3,180/np.pi,"偏航角速度 °/s"),
                 (None,4,180/np.pi,"俯仰 °"),(None,5,180/np.pi,"横滚 °"),
                 (None,10,1,"左轮 Iq A"),(None,11,1,"右轮 Iq A"))):
                for j,(key,b) in enumerate(available.items()):
                    if str(i) not in b:continue
                    tr=b[str(i)][0,::4]
                    tm=np.arange(len(tr))*float(b["dt"])*4
                    if j==0 and target is not None:ax.plot(tm,tr[:,target]*scale,"--",color="gray",label="原始指令")
                    ax.plot(tm,tr[:,actual]*scale,color=palette[j],label=key)
                ax.grid(alpha=.2);ax.set_ylabel(name)
            axs[0,0].legend(fontsize=7,ncol=2)
            for ax in axs[-1]:ax.set_xlabel("时间 s")
            fig.suptitle(label+" · 固定种子的第一组轨迹，越界后截断")
            pdf.savefig(fig);plt.close(fig)

def main():
    training={}
    train_summary=[]
    for p in sorted((ROOT/"models").glob("*/train.csv")):
        rows=read(p)
        if not rows:continue
        name=p.parent.name
        training[name]=rows
        v=[r for r in rows if r["validation_reward"]]
        best=max(v,key=lambda x:float(x["validation_reward"])+2*float(x["validation_completion"]))
        last=rows[-1]
        train_summary.append(dict(run=name,steps=int(last["steps"]),wall_s=float(last["wall_s"]),
           median_update_sps=float(np.median([float(x["train_sps"]) for x in rows[2:]] or [0])),
           peak_reserved_MiB=max(float(x["gpu_reserved_mib"]) for x in rows),
           validation_best_step=best["steps"],validation_raw_speed_RMSE=best["validation_speed_rmse_m_s"],
           validation_completion=best["validation_completion"],critic_final_EV=last["value_ev"]))
    write(RUN/"training_summary.csv",train_summary)
    methods=[]
    episodes=[]
    cases=[]
    for p in sorted(RUN.glob("*.csv")):
        x=read(p)
        if not x or "survived" not in x[0]:continue
        if p.stem in ("episodes_all","method_summary","case_summary"):continue
        episodes+=x
        groups=defaultdict(list)
        for r in x:groups[r["case"]].append(r)
        def summarize(label,r):
            done=[a for a in r if a["survived"]=="1"]
            fields=("speed_rmse_m_s","yaw_rmse_rad_s","position_rmse_m","pitch_rms_deg",
                    "pitch_peak_deg","roll_peak_deg","wheel_current_peak_A",
                    "near_limit_fraction","current_squared_integral")
            return dict(method=p.stem,case=label,trials=len(r),survived=len(done),
                passed=sum(int(a["passed"]) for a in r),
                duration_mean_s=float(np.mean([float(a["seconds"]) for a in r])),
                **{k:float(np.mean([float(a[k]) for a in done])) if done else float("nan") for k in fields})
        methods.append(summarize("all",x))
        cases.extend(summarize(k,v) for k,v in groups.items())
    write(RUN/"episodes_all.csv",episodes)
    write(RUN/"method_summary.csv",methods)
    write(RUN/"case_summary.csv",cases)
    hardware=[]
    for p in sorted(RUN.glob("S3*.csv")):
        x=read(p)
        if not x or "inference_us" not in x[0]:continue
        for k in sorted({a.get("kernel","HIL") for a in x}):
            rows=[r for r in x if r.get("kernel","HIL")==k]
            a=np.array([float(r["inference_us"]) for r in rows])
            b=np.array([float(r["roundtrip_us"]) for r in rows])
            hardware.append(dict(run=p.stem,kernel=k,n=len(rows),mean_us=float(a.mean()),
                p50_us=float(np.percentile(a,50)),p95_us=float(np.percentile(a,95)),
                p99_us=float(np.percentile(a,99)),p999_us=float(np.percentile(a,99.9)),
                max_us=float(a.max()),rtt_median_us=float(np.median(b)),rtt_p99_us=float(np.percentile(b,99)),
                max_error=max(float(r["max_action_error"]) for r in rows)))
    write(RUN/"S3_performance.csv",hardware)
    probes=[]
    for line in (RUN/"S3_sensor_probe.log").read_text(errors="replace").splitlines():
        if line.startswith("SHADOW ") and line.split()[1].isdigit():
            probes.append([float(s) for s in line.split()[1:]])
    if probes:
        v=np.asarray(probes)
        stats=dict(samples=len(v),duration_s=(v[-1,0]-v[0,0])/1e6,
           frequency_Hz=(len(v)-1)*1e6/(v[-1,0]-v[0,0]),
           dt_p99_us=float(np.percentile(v[1:,1],99)),
           infer_p99_us=float(np.percentile(v[:,2],99)),task_p99_us=float(np.percentile(v[:,3],99)),
           pitch_std_deg=float(np.degrees(v[:,4].std())),
           gyro_std_rad_s=float(v[:,5].std()), speed_std_m_s=float(v[:,6].std()),
           actual_current_command_sent=False)
        (RUN/"shadow_summary.json").write_text(json.dumps(stats,indent=2))
    figures(training,cases)
    print("episodes",len(episodes),"train steps",sum(r["steps"] for r in train_summary),
          "hardware frames",sum(r["n"] for r in hardware),flush=True)

if __name__=="__main__":main()
