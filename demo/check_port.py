"""
Fly the C++ port (host/host.cpp built in single precision, as on the board) on the
300 test drops of the 6-DOF model (seed set 1, steady and gusty wind) and compare each
miss distance with the Python merged algorithm in model/merged.py.

    python check_port.py PATH/TO/brain_float.exe

Build the executable with any C++17 compiler, e.g.
    g++ -O2 host/host.cpp -o brain_float.exe
Needs model/_merged.npz (written by `python merged.py` in model/).
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import hil                      # noqa: E402
import montecarlo as M          # noqa: E402

exe = sys.argv[1]
z = np.load(os.path.join(HERE, "..", "model", "_merged.npz"), allow_pickle=True)
res = z["res"].item()
six = hil.setup()
print("C++ port, single precision, against the Python merged algorithm (6-DOF, seed set 1, N=150)")
for gusty in (False, True):
    env = "gusty" if gusty else "steady"
    ref = np.asarray(res[("6dof", env, 1, M.LOADING)]["merged"], float)
    brain = hil.ExeBrain(exe)
    miss = np.array([hil.fly(brain, d, gusty, six)[1] for d in M.draws(150, 1)])
    diff = np.abs(miss - ref)
    print("  %-6s python median %.3f m, 90th %.3f m | port median %.3f m, 90th %.3f m | "
          "drops differing by more than 1 mm: %d of 150 | largest difference %.2e m"
          % (env, np.median(ref), np.percentile(ref, 90), np.median(miss), np.percentile(miss, 90),
             int(np.sum(diff > 1e-3)), diff.max()))
