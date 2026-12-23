"""Export a teacher-free inference graph, original weights, and a parity record."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from models import Actor


class Runtime(torch.nn.Module):
    def __init__(self,actor):
        super().__init__()
        self.actor=actor

    def forward(self,features,hidden):
        mu,_,next_hidden=self.actor(features,hidden)
        return 4.*mu.tanh(),next_hidden


def main():
    p=argparse.ArgumentParser()
    p.add_argument("checkpoint",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    torch.set_num_threads(1)
    torch.manual_seed(19)
    saved=torch.load(a.checkpoint,map_location="cpu",weights_only=False)
    cfg=saved["config"]
    d=19*(1+cfg["history"])
    actor=Actor(d,cfg["width"],cfg.get("kind","mlp"),cfg["std"],"target" in saved,cfg.get("symmetric",False),
                cfg.get("logstd_max",.05),cfg.get("identify",False))
    actor.load_state_dict(saved["actor"])
    graph=Runtime(actor.eval())
    h=actor.state(3,"cpu")
    sample=torch.zeros(3,d)
    script=torch.jit.trace(graph,(sample,h))
    a.out.mkdir(parents=True,exist_ok=True)
    script.save(str(a.out/"runtime-iq-fp32.pt"))
    script=torch.jit.load(str(a.out/"runtime-iq-fp32.pt"))
    native=h.clone(); exported=h.clone();error=0.
    with torch.inference_mode():
        for i,inputs in enumerate(torch.randn(400,3,d)):
            if i in (100,250):
                native[1]=0.;exported[1]=0.
            expect,native=graph(inputs,native)
            got,exported=script(inputs,exported)
            error=max(error,float((got-expect).abs().max()))
    assert error<2e-5,error
    weights={k:v.detach().numpy() for k,v in actor.named_parameters() if k!="logstd"}
    np.savez(a.out/"inference-weights.npz",**weights)
    metadata=dict(parent=cfg.get("parent"),origin=saved["origin"],steps=saved["steps"],
                  actor=cfg.get("kind","mlp"),width=cfg["width"],history_frames=cfg["history"],
                  symmetric=cfg.get("symmetric",False),identification=cfg.get("identify",False),
                  hz=cfg["hz"],input_shape=d,hidden_shape=h.shape[-1],output_ampere_limit=4.,
                  output_count=2,max_error_A=error,parity_checks=2400,
                  fp32_weights_bytes=sum(v.nbytes for v in weights.values()),
                  inputs=["5g_x","5g_y","g_z","pitch_rate/2","roll_rate/2","yaw_rate/2",
                          "encoder_speed/.30",".08*wheel_speed_difference","position_error/.25",
                          "sin(heading_error)","cos(heading_error)","velocity_command/.40",
                          "yaw_command/1.6","left_actual_Iq/4","right_actual_Iq/4",
                          "left_previous_Iq/4","right_previous_Iq/4","(bus_voltage-7.5)/1.5",
                          "(encoder_speed-velocity_command)/.40"])
    (a.out/"network.json").write_text(json.dumps(metadata,ensure_ascii=False,indent=2)+"\n")
    print(json.dumps(metadata,ensure_ascii=False))


if __name__=="__main__":
    main()
