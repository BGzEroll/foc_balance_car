"""Export trained weights to the standalone RAM harness and portable C API."""
import argparse
import hashlib
import json
import numpy as np
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

p=argparse.ArgumentParser()
p.add_argument("source",type=Path)
p.add_argument("--install",action="store_true")
p.add_argument("--name")
args=p.parse_args()
model=np.load(args.source)
w=model["w0"]
width,n=w.shape
assert n%16==0 and width%4==0
history=n//16-1
data=args.source.read_bytes()
signature=hashlib.sha256(data).hexdigest()
tag=int(signature[:8],16)
dst=ROOT/"runs"/"export"/(args.name or args.source.parent.name)
dst.mkdir(parents=True,exist_ok=True)
def header():
    yield "#pragma once\n"
    yield f"#define ACTOR_WIDTH {width}\n#define ACTOR_HISTORY {history}\n#define ACTOR_INPUTS {n}\n"
    yield f"#define ACTOR_TAG 0x{tag:08x}u\n"
    for i in range(3):
        for key in (f"w{i}",f"b{i}"):
            v=model[key].astype(np.float32).ravel()
            yield f"static const float {key}[{len(v)}] = {{\n"
            for j in range(0,len(v),8):
                yield "    "+", ".join(float(x).hex()+"f" for x in v[j:j+8])+",\n"
            yield "};\n"
blob="".join(header())
(dst/"actor_params.h").write_text(blob)
(dst/"weights.npz").write_bytes(data)
meta=dict(architecture=[n,width,width,2],history_frames=history,history_period_ms=15,
          input_channels=["position_request_error_m","odom_speed_m_s","pitch_rad","pitch_rate_rad_s",
           "heading_request_error_rad","yaw_rate_rad_s","roll_rad","roll_rate_rad_s",
           "wheel_difference_rad_s_times_radius","Iq_left_A","Iq_right_A","raw_speed_m_s",
           "raw_yaw_rad_s","bus_V_minus_7p5","last_left_iq_norm","last_right_iq_norm"],
          normalized_by=[.12,.30,.16,2,.65,1.6,.20,2,1.5,4,4,.35,1.7,1.5,1,1],
          input_clip=[-6,6],output="Left/right tanh times 4 A, body forward signs; Id=0",
          activation="ReLU",sha256=signature,tag=tag)
(dst/"network.json").write_text(json.dumps(meta,indent=2))
if args.install:
    (ROOT/"hil/main/actor_params.h").write_text(blob)
print(dst,signature)
