"""Validation-based curriculum and atomic checkpoint management, with no action teacher."""
import hashlib
import json
from pathlib import Path
import sys
import time

import torch


class Journal:
    def __init__(self, cfg):
        self.cfg=cfg
        self.path=Path(cfg.out)/cfg.name
        self.path.mkdir(parents=True,exist_ok=True)
        self.begin=time.monotonic()
        self.elapsed=0.
        repo=Path(__file__).resolve().parent
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(repo.glob("*.py"))}
        filename="resume_manifest.json" if cfg.resume else "manifest.json"
        (self.path/filename).write_text(json.dumps(dict(config=vars(cfg),argv=sys.argv,source_sha256=files,
            torch=torch.__version__,cuda=torch.version.cuda),ensure_ascii=False,indent=2)+"\n")

    def write(self,message):
        message=dict(message,wall_s=round(self.elapsed+time.monotonic()-self.begin,3))
        with (self.path/"events.jsonl").open("a") as f:
            print(json.dumps(message,allow_nan=False),file=f)
        print(message,flush=True)

    def save(self,name,**state):
        path=self.path/(name+".pt")
        state.update(config=vars(self.cfg),wall_s=self.elapsed+time.monotonic()-self.begin,
                     torch_rng=torch.get_rng_state(),
                     cuda_rng=torch.cuda.get_rng_state() if self.cfg.device=="cuda" else None,
                     origin=("rl_continuation" if self.cfg.parent else "random_no_teacher"))
        temp=path.with_suffix(".tmp")
        torch.save(state,temp)
        temp.replace(path)

    def restore(self,cfg):
        path=self.path/"latest.pt" if cfg.resume else Path(cfg.parent) if cfg.parent else None
        if path is None:
            return None
        saved=torch.load(path,map_location=cfg.device,weights_only=False)
        if saved["origin"] not in ("random_no_teacher","rl_continuation"):
            raise ValueError("Training accepts only phase-three pure RL checkpoints")
        if cfg.resume:
            self.elapsed=saved["wall_s"]
            torch.set_rng_state(saved["torch_rng"].cpu())
            if cfg.device=="cuda":
                torch.cuda.set_rng_state(saved["cuda_rng"].cpu())
        return saved


@torch.no_grad()
def criterion(make_world,actor,level,device,stated=False):
    # Each pass uses the same independent seed and generated command stream.
    env=make_world(level)
    h=actor.state(env.n,device)
    obs,_=env.observe3(True)
    living=torch.ones(env.n,device=device,dtype=torch.bool)
    errs=torch.zeros((env.n,2),device=device)
    ref=torch.zeros_like(errs)
    gain=torch.zeros_like(errs)
    quiet=torch.zeros_like(errs)
    life=torch.zeros(env.n,device=device)
    for _ in range(env.horizon):
        m,_,h=actor(obs,h)
        obs,_,_,fell,_,rec=env.controls(m.tanh())
        living&=~fell
        life+=living*env.dt
        command=rec[:,[0,2]]
        actual=rec[:,[1,3]]*living[:,None]
        active=command.abs()>env.tensor([.051,.16])
        errs+=(actual-command).square()*active
        ref+=command.square()*active
        gain+=actual*command*active
        quiet+=actual.square()*(~active)
        env.reset(fell)
        env.commands(fell)
        obs,_=env.observe3()
        h=h*(~fell)[:,None]
    ratio=(errs/ref.clamp_min(.001)).sqrt()
    projection=gain/ref.clamp_min(.001)
    motion=((ratio[:,0]<.84)&(projection[:,0]>.48))|(ref[:,0]<.003)
    yaw=((ratio[:,1]<.85)&(projection[:,1]>.50))|(ref[:,1]<.004)
    quiet_v=(quiet[:,0]/env.horizon).sqrt()
    standing=quiet_v<.065
    if level==0:
        standing &= env.q[:,0].abs()<.13
    success=living&motion&yaw&standing
    selected=ref[:,0]>.01
    score=(gain[:,0].sum()/ref[:,0].sum().clamp_min(.01)).item()
    active=ref>.01
    longitudinal=active[:,0]
    turning=active[:,1]
    return dict(level=level,n=env.n,alive=float(living.float().mean()),pass_rate=float(success.float().mean()),
                survival_s=float(life.mean()),
                v_gain=score,quiet_rms=float(quiet_v.mean()),
                longitudinal_ok=float(motion[longitudinal].float().mean()) if bool(longitudinal.any()) else 0.,
                yaw_ok=float(yaw[turning].float().mean()) if bool(turning.any()) else 0.,
                quiet_ok=float(standing.float().mean()),
                v_nrmse=float(ratio[selected,0].mean()) if bool(selected.any()) else 0.)


def checkpoint(actor,optimizer,critic,steps,level,world,score):
    return dict(actor=actor.state_dict(),critic=critic.state_dict(),optimizer=optimizer.state_dict(),
                steps=steps,level=level,world_rng=world.generator.get_state(),validation=score)
