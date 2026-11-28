"""
Write numbers.tex: every result number in report.tex, parsed from the run
logs in ../figures. Nothing is typed by hand; a number the logs do not supply
comes out as ?? and is listed on stdout.

    cd report && python make_numbers.py && pdflatex report && pdflatex report
"""

import os
import re

from statistics import median

FIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "figures")
NUM = r"(-?\d+\.?\d*)"
OUT = {}
MISSING = []


def log(name):
    path = os.path.join(FIG, name)
    if not os.path.exists(path):
        MISSING.append("log " + name)
        return ""
    return open(path, encoding="utf-8", errors="replace").read()


def put(key, value, fmt="%.2f"):
    OUT[key] = fmt % value if isinstance(value, float) else str(value)


# ---- Table 1 and paired comparisons: montecarlo.py 150 1 -------------------
ROWS = {"No-estimate": "none", "EKF, original weave": "weave", "EKF": "ekf",
        "True wind, biased compass": "true", "Oracle": "oracle", "MPC": "mpc",
        "Loiter-exit": "loiter"}
mc = log("montecarlo_run.log")
for line in mc.splitlines():
    m = re.match(r"^\s{2}(.+?)\s+%s \(\s*%s-\s*%s\)\s+%s \+/- %s\s+%s\s+(\d+)%%" % ((NUM,) * 6), line)
    if m and m.group(1) in ROWS:
        k = ROWS[m.group(1)]
        med, lo, hi, mean, se, p90, five = m.groups()[1:]
        for suf, v in (("Med", med), ("Lo", lo), ("Hi", hi), ("Mean", mean), ("P", p90),
                       ("Five", five)):
            OUT["N%s%s" % (k, suf)] = v
PAIRS = {"out-and-back over original weave": "Weave", "out-and-back over loiter-exit": "Loiter",
         "out-and-back over MPC": "Mpc", "oracle over EKF (cost of estimating)": "Oracle",
         "hold over no hold": "Hold"}
for m in re.finditer(r"paired: (.+?)\s+closer in\s+(\d+)/\d+, median reduction %s m "
                     r"\(95%% CI %s-%s\)" % (NUM, NUM, NUM), mc):
    k = PAIRS.get(m.group(1).strip())
    if k:
        OUT["Np%sN" % k], OUT["Np%sMed" % k] = m.group(2), m.group(3)
        OUT["Np%sLo" % k], OUT["Np%sHi" % k] = m.group(4), m.group(5)
m = re.search(r"wind-estimate error at touchdown: median %s" % NUM, mc)
if m:
    OUT["NwindErr"] = m.group(1)
m = re.search(r"loiter-exit: \d+ misses beyond 5 m, all with W < %s m/s; median miss %s m" % (NUM, NUM), mc)
if m:
    OUT["NloiterTailW"] = "%.1f" % (float(m.group(1)) + 0.05)
    OUT["NloiterCalmMed"] = m.group(2)
m = re.search(r"EKF largest misses: %s m \(release %s m\), %s m \(release %s m\)" % ((NUM,) * 4), mc)
if m:
    OUT["NholdWorst"], OUT["NholdWorstH"] = m.group(1), "%.0f" % float(m.group(2))
    OUT["NholdSecond"], OUT["NholdSecondH"] = m.group(3), "%.0f" % float(m.group(4))

# ---- gusty -----------------------------------------------------------------
g = log("montecarlo_gusty_run.log")
for line in g.splitlines():
    m = re.match(r"^\s{2}(.+?)\s+%s \(\s*%s-\s*%s\)\s+%s \+/- %s\s+%s" % ((NUM,) * 6), line)
    if m and m.group(1) in ROWS:
        k = {"ekf": "Ekf", "mpc": "Mpc", "weave": "Weave", "loiter": "Loiter"}.get(ROWS[m.group(1)])
        if k:
            OUT["Ng%sMed" % k], OUT["Ng%sP" % k] = m.group(2), m.group(7)
for m in re.finditer(r"paired: (.+?)\s+closer in\s+(\d+)/\d+, median reduction %s m "
                     r"\(95%% CI %s-%s\)" % (NUM, NUM, NUM), g):
    k = {"hold over no hold": "Hold", "out-and-back over MPC": "Mpc"}.get(m.group(1).strip())
    if k:
        OUT["Ngp%sN" % k], OUT["Ngp%sMed" % k] = m.group(2), m.group(3)
        OUT["Ngp%sLo" % k], OUT["Ngp%sHi" % k] = m.group(4), m.group(5)

# ---- theory check: spiral.py -------------------------------------------------
m = re.search(r"largest disagreement before the orbit: %s" % NUM, log("spiral_run.log"))
if m:
    OUT["NdriftErr"] = m.group(1)

# ---- scaling: collapse.py, out-and-back, W/V = 0.45-0.75 ---------------------
c = log("collapse_run.log")
sec = c.split("OUT-AND-BACK WEAVE + EKF -- median miss")[-1].split("MPC + EKF")[0]
m = re.search(r"pooled k\s+" + r"\s+".join([NUM] * 7), sec)
if m:
    band = [float(x) for x in m.groups()[3:6]]
    OUT["NcollapseK"] = "%.2f--%.2f" % (min(band), max(band))
sp = re.search(r"metres\s+" + r"\s+".join([NUM] * 7) + r"\s+in R\s+" + r"\s+".join([NUM] * 7), sec)
if sp:
    met, inr = [float(x) for x in sp.groups()[3:6]], [float(x) for x in sp.groups()[10:13]]
    OUT["NcollapseSpreadM"] = "%.1f--%.1f" % (min(met), max(met))
    OUT["NcollapseSpreadR"] = ("%.1f" % max(inr)) if min(inr) == max(inr) else "%.1f--%.1f" % (min(inr), max(inr))
ex = re.search(r"exponent p in miss ~ R\^p, per ratio:\s+" + r"\s+".join([NUM] * 7), sec)
if ex:
    ps = [float(x) for x in ex.groups()[3:6]]
    OUT["NcollapseP"] = "%.2f$--$%.2f" % (min(ps), max(ps))

# ---- design line: design.py ----------------------------------------------------
dl = re.findall(r"^\s+%s\s+%s\s+%s\s+%s m\s+%s$" % ((NUM,) * 5), log("design_run.log"), re.M)
if dl:
    light = [float(row[3]) for row in dl if float(row[0]) <= 1.2]
    OUT["NdesignLight"] = "%.2f" % median(light) if light else "??"
    four = [row[3] for row in dl if abs(float(row[0]) - 4.0) < 1e-9]
    if four:
        OUT["NdesignFour"] = four[0]

# ---- robustness: robust.py ---------------------------------------------------
r = log("robust_run.log")
part_a = r.split("PART A")[-1].split("90th percentile")[0] if "PART A" in r else ""
for line in part_a.splitlines():
    m = re.match(r"^\s{2}(Out-and-back, lag-aware R|Out-and-back, predictive|Out-and-back|MPC|"
                 r"Loiter-exit)\s+(.*)$", line)
    if not m:
        continue
    meds = [x[0] for x in re.findall(r"%s \(%s-%s\)" % (NUM, NUM, NUM), m.group(2))]
    if len(meds) != 5:
        continue
    if m.group(1) == "Out-and-back":
        OUT["NlagZeroMed"], OUT["NlagHalfMed"], OUT["NlagOneMed"] = meds[0], meds[2], meds[3]
    elif m.group(1) == "Out-and-back, lag-aware R":
        OUT["NlagAwareHalfMed"], OUT["NlagAwareOneMed"] = meds[2], meds[3]
    elif m.group(1) == "Out-and-back, predictive":
        OUT["NpredQuarter"], OUT["NpredHalf"], OUT["NpredOne"], OUT["NpredOneHalf"] = meds[1:]
    elif m.group(1) == "MPC":
        OUT["NlagMpcHalf"], OUT["NlagMpcOne"] = meds[2], meds[3]
        OUT["NlagMpcOneHalf"] = meds[4]
    elif m.group(1) == "Loiter-exit":
        OUT["NlagLoiterHalf"], OUT["NlagLoiterOne"] = meds[2], meds[3]
p90 = r.split("90th percentile, m")[-1].split("paired, predictive")[0] if "PART A" in r else ""
for line in p90.splitlines():
    m = re.match(r"^\s{2}(Out-and-back, predictive|Out-and-back, lag-aware R|MPC)\s+(.*)$", line)
    if m:
        vals = re.findall(NUM, m.group(2))
        if len(vals) == 5:
            key = {"Out-and-back, predictive": "Pred", "Out-and-back, lag-aware R": "Aware",
                   "MPC": "Mpc"}[m.group(1)]
            OUT["N%sOneP" % key] = vals[3]
for m in re.finditer(r"vs (Out-and-back, lag-aware R|MPC)\s+tau (\d\.\d\d) s: closer in\s+(\d+)/\d+, "
                     r"median \+?%s m \(\+?%s to \+?%s\)" % (NUM, NUM, NUM), r):
    if m.group(2) in ("1.00", "1.50"):
        key = ("Mpc" if m.group(1) == "MPC" else "Aware") + ("One" if m.group(2) == "1.00" else "OneHalf")
        OUT["NpVs%sN" % key], OUT["NpVs%sMed" % key] = m.group(3), m.group(4)
        OUT["NpVs%sLo" % key], OUT["NpVs%sHi" % key] = m.group(5), m.group(6)
for pat, keys in (
        (r"Froude scale %s" % NUM, ("Nscale",)),
        (r"full size trims at %s m/s" % NUM, ("NtrimFull",)),
        (r"identified v_h %s m/s, v_z %s m/s, R %s m; full brake sinks %s m/s, banks %s deg, "
         r"sideslip %s deg" % ((NUM,) * 6),
         ("NsixVh", "NsixVz", "NsixR", "NsixTurnSink", "NsixBank", "NsixBeta")),
        (r"path lag %s s \(yaw %s s\); lag-aware R = %s m" % (NUM, NUM, NUM),
         ("NpathLag", "NyawLag", "NsixLagR"))):
    m = re.search(pat, r)
    if m:
        for k, v in zip(keys, m.groups()):
            OUT[k] = v
B = {"Oracle, identified R": "NsixOracleMed", "EKF, identified R": "NsixEkfMed",
     "EKF, lag-aware R": "NsixLagMed", "Loiter-exit, EKF": "NsixLoiterMed",
     "Oracle, lag-aware R": "NsixOracleLagMed", "Circle fit, lag-aware R": "NsixCircleLagMed",
     "Oracle, predictive": "NsixOraclePredMed", "EKF, predictive": "NsixPredMed"}
for line in r.split("PART B")[-1].splitlines():
    m = re.match(r"^\s{2}(.+?)\s{2,}%s \(" % NUM, line)
    if m and m.group(1).strip() in B:
        OUT[B[m.group(1).strip()]] = m.group(2)
if "NsixBeta" in OUT:
    OUT["NsixBeta"] = OUT["NsixBeta"].lstrip("-")     # quoted as a magnitude

# ---- tuning record -----------------------------------------------------------
t = log("tune_tau_run.log")
for tag, key in (("raw", "NtauRawOracle"), ("1.0", "NtauOneOracle")):
    m = re.search(r"^\s{2}%s\s+oracle\s+[\d.]+ / [\d.]+ / [\d.]+\s+%s" % (re.escape(tag), NUM), t, re.M)
    if m:
        OUT[key] = "%.2f" % abs(float(m.group(1)))
h = log("tune_hold_run.log")
for tag, key in (("off", "NholdOffP"), ("0.2 m/s", "NholdOnP")):
    m = re.search(r"^\s{2}%s\s+[\d./ ]+?\s{2,}[\d.]+/\s*[\d.]+/\s*%s/" % (re.escape(tag), NUM), h, re.M)
    if m:
        OUT[key] = m.group(1)

m = re.search(r"k 8\s+mean gain \+?%s m, SE %s" % (NUM, NUM), log("tune_k_run.log"))
if m:
    OUT["NkGain"], OUT["NkSE"] = "%.2f" % float(m.group(1)), "%.2f" % float(m.group(2))
m = re.search(r"kappa 0.75 mean gain \+?%s m, SE %s" % (NUM, NUM), log("robust_tune_run.log"))
if m:
    OUT["NkappaGain"], OUT["NkappaSE"] = "%.2f" % float(m.group(1)), "%.2f" % float(m.group(2))

# ---- Figure 1 caption: tracks.py ---------------------------------------------------
tk = log("tracks_run.log")
for tag, key in (("none", "NtracksNone"), ("ekf", "NtracksEkf")):
    m = re.search(r"^\s+%s\s+median miss %s m" % (tag, NUM), tk, re.M)
    if m:
        OUT[key] = m.group(1)

# ---- the one number from a direct call: sixdof.py sign -------------------------
m = re.search(r"landing points differ by %s m" % NUM, log("sixdof_sign_run.log"))
if m:
    OUT["NwindSign"] = "%.1f" % float(m.group(1))

# ---- the merged algorithm: merged.py (seed sets 1, 2), tune, ablate ---------------
# Macro names: Nmg + model (Kin, Six, Light, Heavy) + wind (St, Gu) + seed (One, Two)
# + config (Ekf, Skid, Mg, Or) + statistic (Med, Lo, Hi, P, Mean, Se); paired rows
# Pme (merged over EKF), Pms (over skid-aware), Pse (skid over EKF), Pmo (over oracle)
# + (N, Med, Lo, Hi, Mean, Se).
mg = log("merged_run.log")
MODEL = {"1.20": "Six", "0.80": "Light", "2.00": "Heavy"}
CFG = {"EKF (published law)": "Ekf", "Skid-aware filter": "Skid", "Merged algorithm": "Mg",
       "Oracle (true wind)": "Or"}
PAIR = {("merged", "ekf"): "Pme", ("merged", "skid"): "Pms", ("skid", "ekf"): "Pse",
        ("merged", "oracle"): "Pmo"}
SEED = {"1": "One", "2": "Two"}
m = re.search(r"full-brake sideslip %s deg.*beta/omega = %s s" % (NUM, NUM), mg)
if m:
    OUT["NmgBeta"], OUT["NmgKid"] = "%.1f" % float(m.group(1)), "%.2f" % float(m.group(2))
blocks = re.split(r"\n\s*\n", mg)
for blk in blocks:
    hd = re.match(r"\s*(kinematic model|6-DOF airframe, loading %s), (steady|gusty) wind, "
                  r"seed set (\d)" % NUM, blk)
    if not hd:
        continue
    pre = "Nmg%s%s%s" % ("Kin" if hd.group(1).startswith("kin") else MODEL[hd.group(2)],
                         "St" if hd.group(3) == "steady" else "Gu", SEED[hd.group(4)])
    for name, code in CFG.items():
        r_ = re.search(r"%s\s+%s \(\s*%s-\s*%s\)\s+%s\s+%s \+/- %s" % (re.escape(name), *(NUM,) * 6), blk)
        if r_:
            for suf, v in zip(("Med", "Lo", "Hi", "P", "Mean", "Se"), r_.groups()):
                OUT[pre + code + suf] = v
    for p_ in re.finditer(r"paired: (\w+)\s+over (\w+)\s+closer in\s+(\d+)/\d+, median reduction\s+%s m "
                          r"\(95%% CI\s+%s-\s*%s\), mean reduction\s+%s \+/- %s" % ((NUM,) * 5), blk):
        code = PAIR[(p_.group(1), p_.group(2))]
        for suf, v in zip(("N", "Med", "Lo", "Hi", "Mean", "Se"), p_.groups()[2:]):
            OUT[pre + code + suf] = v
    for lab, code in (("skid-aware filter", "Kskid"), ("merged bank", "Kbank")):
        k_ = re.search(r"k, %s: median %s s \(IQR %s to %s\); identified %s" % (lab, *(NUM,) * 4), blk)
        if k_:
            OUT[pre + code] = "%.2f" % float(k_.group(1))
            OUT[pre + code + "Lo"] = "%.2f" % float(k_.group(2))
            OUT[pre + code + "Hi"] = "%.2f" % float(k_.group(3))
            OUT[pre + "Kid"] = "%.2f" % float(k_.group(4))
    mu = re.search(r"gust-model weight at touchdown: median %s" % NUM, blk)
    if mu:
        OUT[pre + "Mu"] = mu.group(1)
    we = re.search(r"EKF %s, skid-aware %s, merged %s" % (NUM, NUM, NUM), blk)
    if we:
        for suf, v in zip(("WerrEkf", "WerrSkid", "WerrMg"), we.groups()):
            OUT[pre + suf] = v
for p_ in re.finditer(r"^\s+(kin|6dof)\s+(steady|gusty)\s+closer in\s+(\d+)/(\d+), median reduction\s+%s m "
                      r"\(95%% CI\s+%s-\s*%s\), mean reduction\s+%s \+/- %s" % ((NUM,) * 5), mg, re.M):
    pre = "NmgPool%s%s" % ("Kin" if p_.group(1) == "kin" else "Six", "St" if p_.group(2) == "steady" else "Gu")
    OUT["NmgPoolTotal"] = p_.group(4)
    for suf, v in zip(("N", "Med", "Lo", "Hi", "Mean", "Se"), p_.groups()[2:3] + p_.groups()[4:]):
        OUT[pre + suf] = v

LINE = r"median\s+%s\s+90th\s+%s\s+mean\s+%s(?:\s+\|\s+closer in\s+(\d+)/\d+, median red\s+%s \(\s*%s-\s*%s\), " \
       r"mean red\s+%s \+/- %s)?" % ((NUM,) * 3 + (NUM,) * 5)


def row(text, label):
    r_ = re.search(re.escape(label) + r"\s+" + LINE, text)
    return r_.groups() if r_ else None


tn = log("merged_tune_run.log")
sec = tn.split("gust model sigma")
if len(sec) == 3:
    rt, sg_gu, rest = sec
    sg_st, mem = rest.split("bank memory")
    for lab, key in (("EKF", "NtuneEkf"), ("rate filter 0.2 s", "NtuneRtTwo"),
                     ("rate filter 0.5 s", "NtuneRtFive"), ("rate filter 1.39 s", "NtuneRtLag"),
                     ("rate filter 2 s", "NtuneRtSlow")):
        g_ = row(rt, lab)
        if g_:
            OUT[key] = g_[0]
            if g_[3]:
                OUT[key + "Red"], OUT[key + "Se"] = g_[7], g_[8]
    for txt, env in ((sg_gu, "Gu"), (sg_st, "St")):
        for lab, key in (("sigma 0.3", "Low"), ("sigma 0.8", "Set"), ("sigma 1.2", "High")):
            g_ = row(txt, lab)
            if g_:
                OUT["NtuneSig%s%s" % (env, key)] = g_[7]
                OUT["NtuneSig%s%sSe" % (env, key)] = g_[8]
    for v, key in (("0.1", "One"), ("0.2", "Two"), ("0.3", "Three"), ("0.5", "Five"), ("0.8", "Eight")):
        k_ = re.search(r"rate filter %s s .*learned k median %s s" % (re.escape(v), NUM), rt)
        if k_:
            OUT["NtuneK" + key] = "%.2f" % float(k_.group(1))
    meds = [float(row(mem, "memory %d s" % v)[0]) for v in (2, 5, 10, 20) if row(mem, "memory %d s" % v)]
    if meds:
        OUT["NtuneMemLo"], OUT["NtuneMemHi"] = "%.2f" % min(meds), "%.2f" % max(meds)

ab = log("merged_ablate_run.log")
parts = ab.split("gusty wind (paired")
if len(parts) == 2:
    for txt, env in ((parts[0], "St"), (parts[1], "Gu")):
        for lab, key in (("EKF, no prediction", "EkfNp"), ("EKF, predictive", "Ekf"),
                         ("skid-aware, no prediction", "SkidNp"), ("skid-aware, predictive", "Skid"),
                         ("merged, no prediction", "MgNp"), ("merged, predictive", "Mg"),
                         ("skid held at identified k", "Kid"), ("skid held at reversed k", "Krev")):
            g_ = row(txt, lab)
            if g_:
                OUT["Nab%s%s" % (env, key)] = g_[0]
                OUT["Nab%s%sP" % (env, key)] = g_[1]

# ---- write ---------------------------------------------------------------------
NEEDED = re.findall(r"\\(N[A-Za-z]+)", open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                        "report.tex"), encoding="utf-8").read())
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "numbers.tex"), "w") as f:
    f.write("% Generated by make_numbers.py from ../figures/*_run.log. Do not edit.\n")
    for k in sorted(set(NEEDED)):
        if k not in OUT:
            MISSING.append(k)
        v = OUT.get(k, "??")
        if v.startswith("-"):
            v = "$-$" + v[1:]                      # a minus sign, not a hyphen
        f.write("\\newcommand{\\%s}{%s}\n" % (k, v))
print("numbers.tex: %d macros, %d missing" % (len(set(NEEDED)), len(MISSING)))
for k in MISSING:
    print("  missing:", k)
