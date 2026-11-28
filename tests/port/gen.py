"""Inputs for check.mjs: the site (docs/physics.js) must make exactly the
Python decisions.  Run from the repository root:

    python tests/port/gen.py && node tests/port/check.mjs
"""
import sys, json, numpy as np
import os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "model"))
import guidance as G, ekf as K, montecarlo as M
p = M.params(); rng = np.random.default_rng(42)
states, py = [], []
for _ in range(3000):
    s = [float(rng.uniform(-80, 80)), float(rng.uniform(-80, 80)), float(rng.uniform(-np.pi, np.pi))]
    w = [float(rng.uniform(-3, 3)), float(rng.uniform(-3, 3))]
    h = float(rng.uniform(1, 60)); side = float(rng.choice([-1.0, 1.0])); sig = float(rng.choice([0.0, 0.1, 0.5]))
    g = G.OutAndBackGuidance(p); g.side = side; g.wind_sigma = sig
    turn, alpha, d, B = g.command(s, M.TARGET, w, h)
    states.append(dict(s=s, w=w, h=h, side=side, sig=sig)); py.append([turn, alpha, g.side])
seqs = []
for _ in range(40):
    va0 = float(rng.uniform(3, 6)); f = K.WindEKF(va0=va0); meas = []
    w = rng.uniform(-3, 3, 2); b = rng.uniform(-0.2, 0.2); th = rng.uniform(-np.pi, np.pi)
    for k in range(300):
        th += rng.uniform(-0.05, 0.05)
        vg = va0 * np.array([np.cos(th), np.sin(th)]) + w + rng.normal(0, 0.25, 2)
        hm = float(th - b + rng.normal(0, 0.02)); meas.append([hm, float(vg[0]), float(vg[1])])
        f.update(hm, vg, 0.05)
    seqs.append(dict(va0=va0, meas=meas, x=f.x.tolist(), sig=f.wind_sigma()))
json.dump(dict(p=dict(vh=p["v_h"], vz=p["v_z"], R=p["R"]), states=states, py=py, seqs=seqs), open(os.path.join(HERE, "port.json"), "w"))
print("wrote", len(states), "states,", len(seqs), "EKF sequences")
