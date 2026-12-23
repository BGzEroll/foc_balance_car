"""Inventory saved pure-RL policies and their ancestry."""
import argparse
import csv
import json
from pathlib import Path

import torch


def main():
    p=argparse.ArgumentParser()
    p.add_argument("runs",type=Path)
    p.add_argument("destination",type=Path)
    a=p.parse_args()
    torch.set_num_threads(1)
    rows=[]
    for name in sorted(a.runs.iterdir()):
        if not name.is_dir():
            continue
        for label in ("best.pt","latest.pt"):
            path=name/label
            if not path.is_file():
                continue
            content=torch.load(path,map_location="cpu",weights_only=False)
            cfg=content["config"]
            algo=("CEM" if "generation" in content else "SAC" if "target" in content else "PPO")
            state=content["actor"]
            fp32_bytes=sum(v.numel()*v.element_size() for key,v in state.items() if key!="logstd")
            rows.append(dict(run=name.name,checkpoint=label,algorithm=algo,origin=content["origin"],
              parent=cfg.get("parent"),seed=cfg["seed"],steps=content["steps"],kind=cfg.get("kind","mlp"),
              hz=cfg["hz"],width=cfg["width"],history=cfg["history"],actor_bytes=fp32_bytes,
              environment=cfg.get("variant","flat"),validation=json.dumps(content["validation"],ensure_ascii=False)))
    if rows:
        with a.destination.open("w",newline="") as f:
            w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)


if __name__=="__main__":
    main()
