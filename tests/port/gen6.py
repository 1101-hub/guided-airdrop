"""Reference flights for check6.mjs: the site's 6-DOF canopy (docs/sixdof.js)
and its brains (docs/brain.js) must fly exactly what the paper's Python flies.
Sensor noise is switched off, so both sides fly the same drop. Run from the
repository root:

    python model/export_sixdof.py && python tests/port/gen6.py && node tests/port/check6.mjs
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "model"))
import merged as MG      # noqa: E402
import montecarlo as M   # noqa: E402
import sixdof as X       # noqa: E402

V, idp, p = X.setup(M.LOADING)
x_trim = idp["trim"]["x"]
tau, _ = X.path_lag(V, x_trim, p["v_h"] / p["R"])
CASES = [((0.0, 2.0), 40.0, 12.0), ((1.5, -0.8), 30.0, -6.0), ((-2.4, 0.5), 55.0, 4.0),
         ((0.3, 1.1), 22.0, 0.0), ((3.0, 0.0), 45.0, -12.0)]
out = []
for wind, h, bias in CASES:
    row = dict(wind=list(wind), h=h, bias=bias)
    for cfg in ("ekf", "merged", "oracle", "none"):
        kw = dict(height0=h, dt=M.DT, gps_noise=0.0, heading_noise_deg=0.0, gyro_noise_dps=0.0,
                  seed=1, predict_tau=tau, predict_rate="track")
        if cfg == "oracle":
            est, ctrl = None, None
            kw.update(wind_assumed=wind, heading_bias_deg=0.0)
        elif cfg == "none":
            est, ctrl = None, None
            kw.update(wind_assumed=(0.0, 0.0), heading_bias_deg=bias)
        else:
            est, ctrl = MG._arm(cfg, p)
            kw.update(wind_estimator=est, heading_bias_deg=bias)
        row[cfg] = X.simulate6(M.TARGET, wind, p, V, x_trim, controller=ctrl, **kw)["miss"]
    out.append(row)
json.dump(out, open(os.path.join(HERE, "six.json"), "w"), indent=1)
print("wrote tests/port/six.json:", len(out), "drops x 4 brains")
