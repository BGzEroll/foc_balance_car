"""Select a checkpoint using only the frozen validation split."""
import argparse,csv,json,subprocess,sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument("name")
p.add_argument("--n",type=int,default=4)
p.add_argument("--candidates",type=int,default=3)
p.add_argument("--split",choices=("valid","screen"),default="valid")
p.add_argument("--workers",type=int,default=1)
args=p.parse_args()
folder=ROOT/"models"/args.name
paths=sorted(folder.glob("step-*.pt"),key=lambda p:int(p.stem.split("-")[1]))
if not paths:raise FileNotFoundError(folder)
steps=np.array([int(p.stem.split("-")[1]) for p in paths])
targets=np.linspace(.34,1,args.candidates)
indices=np.unique([int(np.argmin(np.abs(steps-steps[-1]*q))) for q in targets]) if args.candidates else range(len(paths))
def validate(i):
    checkpoint=paths[i]
    prefix="val" if args.split=="valid" else "screen"
    label=f"{prefix}_{args.name}_{steps[i]}"
    path=ROOT/"runs"/f"{label}.csv"
    if not path.exists():
        subprocess.run([sys.executable,str(ROOT/"code/evaluate.py"),"--split",args.split,"--model",
                        str(checkpoint),"--name",label,"--n",str(args.n),"--no-traces"],check=True)
    with path.open() as f:rows=list(csv.DictReader(f))
    per={}
    for r in rows:per.setdefault(r["case"],[]).append(r)
    return dict(checkpoint=str(checkpoint.relative_to(ROOT)),steps=int(steps[i]),
         passed=sum(int(r["passed"]) for r in rows),survived=sum(int(r["survived"]) for r in rows),
         total=len(rows),case_pass={k:sum(int(r["passed"]) for r in v) for k,v in per.items()},
         grade_recovery_impulse=sum(int(r["passed"]) for k,v in per.items()
                                    if k in ("slope_val","impulse_val","recover_val","terrain_screen","drive_screen") for r in v),
         active_rmse=float(np.nanmean([float(r["speed_rmse_active"]) for r in rows])))
with ThreadPoolExecutor(max_workers=args.workers) as workers:
    scores=list(workers.map(validate,indices))
best=max(scores,key=lambda r:(r["passed"],r["grade_recovery_impulse"],r["survived"],-r["active_rmse"]))
result=dict(picked=best,candidates=scores,selection="validation only; total pass, terrain/recovery/impulse pass, survival, active RMS")
dest=f"selected_{args.name}" if args.split=="valid" else f"selected_screen_{args.name}"
(ROOT/"runs"/f"{dest}.json").write_text(json.dumps(result,indent=2))
print(json.dumps(best))
