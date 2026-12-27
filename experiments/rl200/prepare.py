"""从归档提取旧策略，原权重只用于无教师策略的初始化。"""

import hashlib
import json
import sys
from pathlib import Path

import torch

p = Path(sys.argv[1])
assert (
    hashlib.sha256(p.read_bytes()).hexdigest()
    == "4d3e069b35db0e2dd49b8f980fc5e7157ffe40a17b47c9e236dc826e238bf8d4"
)
data = torch.load(p, map_location="cpu", weights_only=True)
print(json.dumps({k: v.tolist() for k, v in data["actor"].items()}))
