"""在反馈续训前后做参数空间线搜索，然后继续联合 PPO。"""

from engine import model, np, out

p, cfg = model("candidateA/g024.npy")
q, _ = model("candidateB/g032.npy")
for j in [3, 5, 7]:
    d = out / f"middle{j}"
    d.mkdir(exist_ok=True)
    cfg.save(d)
    np.save(d / "start.npy", p + (q - p) * np.float32(j / 10))
