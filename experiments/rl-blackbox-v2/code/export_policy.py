"""Export inference-only FP32 arrays and verify parity on episodes with memory resets."""
import argparse
import json
from pathlib import Path
import numpy as np
import torch as t
from plant import car_env
from train import Policy

OBS=["position_error_m","encoder_speed_m_s","pitch_rad","pitch_rate_rad_s","yaw_error_rad",
     "yaw_rate_rad_s","roll_rad","roll_rate_rad_s","wheel_speed_difference_m_s",
     "left_iq_A","right_iq_A","command_v_m_s","command_yaw_rad_s","bus_V_minus_7_5",
     "previous_left_target_over_4A","previous_right_target_over_4A"]

def sigmoid(a):
    return 1/(1+np.exp(-a))

def main():
    p=argparse.ArgumentParser()
    p.add_argument("checkpoint",type=Path)
    p.add_argument("destination",type=Path)
    a=p.parse_args()
    checkpoint=t.load(a.checkpoint,map_location="cpu",weights_only=False)
    cfg=checkpoint["args"]
    d=16*(1+cfg["history"]);width=cfg["width"];arch=cfg["arch"]
    t.set_num_threads(1)
    model=Policy(d,d+10,width,arch,cfg["std"])
    model.load_state_dict(checkpoint["model"])
    weights={name:value.detach().numpy() for name,value in model.state_dict().items()
             if name.startswith(("actor.","memory.","latent."))}
    def affine(x,name):
        return x@weights[f"{name}.weight"].T+weights[f"{name}.bias"]
    rng=np.random.default_rng(48831)
    obs=rng.normal(0,.9,(280,6,d)).astype(np.float32)
    hn=np.zeros((6,width),np.float32);ht=model.state(6,"cpu")
    expected=[];actual=[]
    with t.inference_mode():
        for j,x in enumerate(obs):
            if j in (78,173):
                hn[::2]=0.;ht[::2]=0.
            mu,ht=model.step(t.from_numpy(x),ht)
            expected.append(4*mu.tanh().numpy())
            if arch!="mlp":
                ix=x@weights["memory.weight_ih"].T+weights["memory.bias_ih"]
                hh=hn@weights["memory.weight_hh"].T+weights["memory.bias_hh"]
                ir,iz,inew=np.split(ix,3,axis=-1)
                hr,hz,hnew=np.split(hh,3,axis=-1)
                update=sigmoid(iz+hz)
                hn=(1-update)*np.tanh(inew+sigmoid(ir+hr)*hnew)+update*hn
                x=np.concatenate((x,affine(hn,"latent") if arch=="adapt" else hn),axis=-1)
            y=np.maximum(0,affine(x,"actor.0"));y=np.maximum(0,affine(y,"actor.2"))
            actual.append(4*np.tanh(affine(y,"actor.4")))
    diff=np.abs(np.asarray(actual)-np.asarray(expected))
    assert diff.max()<2e-5
    a.destination.mkdir(parents=True,exist_ok=True)
    np.savez(a.destination/"weights.npz",**weights)
    details=dict(architecture=arch,hidden_width=width,input_features=OBS,history_ms=[15*i for i in range(cfg["history"]+1)],
                 scale=car_env.SCALES,normalize_then_clip=6,actor_activation="ReLU, ReLU, tanh",
                 output_A=[4,4],gru_gate_order=["reset","update","new"],
                 gru_state=width if arch!="mlp" else 0,control_period_s=.005,
                 external_state_reset="Before first control step and after episode termination",
                 checkpoint=a.checkpoint.name,steps=checkpoint["steps"],seed=cfg["seed"],
                 fp32_weights_bytes=sum(x.nbytes for x in weights.values()),
                 macs=sum(x.size for x in weights.values() if x.ndim==2),
                 numpy_vs_torch_samples=int(diff.size),max_abs_current_error_A=float(diff.max()))
    (a.destination/"network.json").write_text(json.dumps(details,ensure_ascii=False,indent=2))
    print(json.dumps(details,ensure_ascii=False))

if __name__=="__main__":main()
