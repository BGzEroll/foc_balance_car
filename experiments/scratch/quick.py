import sys

from assess import model
from world import alive, nominal, np, out, run

for name in sys.argv[1:]:
    f = out / name
    p = np.load(f / "best.npy" if f.is_dir() else f)
    info = model(name)
    for pitch in (1.071, -0.961, 0):
        c = nominal()
        c[0] = pitch
        a = np.zeros((2250, 2), "f")
        a[600:820, 0] = 0.065
        a[1030:1250, 0] = -0.065
        a[1450:1580, 1] = 0.28
        a[1750:1890, 0] = 0.015
        y = run(p, c, a, *info)[0]
        if not alive(y, len(a)):
            print(name, pitch, "fail", len(y))
            continue
        print(
            name,
            pitch,
            np.round(
                [
                    np.ptp(y[:600, 17]),
                    np.argmax(y[:, 22]) / 200,
                    y[600:820, 18].mean(),
                    y[1030:1250, 18].mean(),
                    y[1450:1580, 20].mean(),
                    y[1750:1890, 18].mean(),
                    np.ptp(y[-200:, 17]),
                    y[-200:, 13:15].std(),
                    abs(y[-200:, 18]).mean(),
                ],
                4,
            ),
        )
