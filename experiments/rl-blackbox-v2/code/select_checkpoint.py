"""Select a checkpoint using only the frozen validation split."""
import argparse,csv,json,subprocess,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument("name")
p.add_argument("--n",type=int,default=4)
p.add_argument("--candidates",type=int,default=3)
args=p.parse_args()
folder=ROOT/"models"/args.name
paths=sorted(folder.glob("step-*.pt"),key=lambda p:int(p.stem.split("-")[1]))
if not paths:raise FileNotFoundError(folder)
steps=np.array([int(p.stem.split("-")[1]) for p in paths])
targets=np.linspace(.34,1,args.candidates)
indices=np.unique([int(np.argmin(np.abs(steps-steps[-1]*q))) for q in targets])
scores=[]
for i in indices:
    checkpoint=paths[i]
    label=f"val_{args.name}_{steps[i]}"
    path=ROOT/"runs"/f"{label}.csv"
    if not path.exists():
        subprocess.run([sys.executable,str(ROOT/"code/evaluate.py"),"--split","valid","--model",
                        str(checkpoint),"--name",label,"--n",str(args.n),"--no-traces"],check=True)
    with path.open() as f:rows=list(csv.DictReader(f))
    per={}
    for r in rows:per.setdefault(r["case"],[]).append(r)
    scores.append(dict(checkpoint=str(checkpoint.relative_to(ROOT)),steps=int(steps[i]),
         passed=sum(int(r["passed"]) for r in rows),survived=sum(int(r["survived"]) for r in rows),
         total=len(rows),case_pass={k:sum(int(r["passed"]) for r in v) for k,v in per.items()},
         grade_recovery_impulse=sum(int(r["passed"]) for k,v in per.items()
                                    if k in ("slope_val","impulse_val","recover_val") for r in v),
         active_rmse=float(np.nanmean([float(r["speed_rmse_active"]) for r in rows]))))
best=max(scores,key=lambda r:(r["passed"],r["grade_recovery_impulse"],r["survived"],-r["active_rmse"]))
result=dict(picked=best,candidates=scores,selection="validation only; total pass, terrain/recovery/impulse pass, survival, active RMS")
(ROOT/"runs"/f"selected_{args.name}.json").write_text(json.dumps(result,indent=2))
print(json.dumps(best))
