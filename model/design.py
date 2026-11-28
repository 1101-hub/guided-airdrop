"""
The design chart: what should you actually build?

One number decides almost everything about a parafoil: WING LOADING, the
payload mass divided by the canopy area. From it follow

    airspeed      v ~ sqrt(loading)
    turn radius   R ~ v^2 ~ loading          (rises LINEARLY)
    sink rate     ~ v ~ sqrt(loading)

and those pull in opposite directions:

  * TOO LIGHT and the parafoil is slower than the wind. It cannot fly upwind
    at all, gets blown away, and no guidance helps. Hard failure.

  * TOO HEAVY and the turn radius grows. Since you cannot correct an error
    smaller than your own turning circle in the last seconds, turn radius is
    an accuracy FLOOR. It also cuts the time aloft, leaving less room to
    manoeuvre.

Combining the two gives the result that matters:

    loading needed to beat wind W   ~  W^2
    so the best achievable radius   ~  W^2

Accuracy is capped by the square of the wind speed, and the right design is
the LIGHTEST one that still penetrates the wind you expect -- with a margin,
not with a factor of ten. Over-building for wind you will not meet costs you
accuracy on every drop.
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

import parafoil as PF
import guidance as G
import sim as S
import ekf as K
import optctrl as OC

RAMP = LinearSegmentedColormap.from_list(
    "miss", ["#F7FBFC", "#CDE8EC", "#8FCBD4", "#3E9DAC", "#1C6B7C", "#0B3742"])
INK, INK2, INK3, LINE = "#12181C", "#46545C", "#74848C", "#DDE2E4"
ACC = "#F0407A"

CL, CD, BANK = 0.80, 0.27, 20.0


def median_miss(loading, wind_speed, n=12, height=30.0, seed=0, ctrl="outback"):
    """Median miss over n random drops at this loading and wind speed.

    ctrl picks the guidance law: "outback" (the flight controller, sim.py's
    default), "weave" (the original weave) or "mpc" (online optimal control).
    All use the EKF wind estimate, so only the guidance law differs.
    """
    E, vh, vz = PF.glide_state(loading, 1.0, CL, CD)
    if vh <= wind_speed * 1.02:
        return np.nan                       # cannot penetrate: hard failure
    R = PF.turn_radius(vh, bank_deg=BANK)
    params = dict(v_h=vh, v_z=vz, R=R)
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        d = rng.uniform(0, 2 * np.pi)
        w = [wind_speed * np.cos(d), wind_speed * np.sin(d)]
        f = K.WindEKF(va0=vh)
        law = {"outback": lambda: G.OutAndBackGuidance(params),
               "weave": lambda: G.WeaveGuidance(params),
               "mpc": lambda: OC.MPCGuidance(params, dt_sim=0.1)}[ctrl]()
        r = S.simulate((20.0, 10.0), w, params, height0=height,
                       wind_estimator=f, controller=law,
                       heading_bias_deg=rng.uniform(-12, 12), seed=int(seed * 997 + i))
        out.append(r["miss"])
    return float(np.median(out))


def grid(n_load=13, n_wind=11, n_drops=24, cache="_grid_outback.npz"):
    """Median miss over the loading x wind grid, flown by the flight controller."""
    import os
    if cache and os.path.exists(cache):
        z = np.load(cache)
        print("  loaded cached grid")
        return z["loads"], z["winds"], z["M"]
    loads = np.linspace(0.25, 2.5, n_load)
    winds = np.linspace(0.0, 4.0, n_wind)
    M = np.full((n_wind, n_load), np.nan)
    for i, w in enumerate(winds):
        for j, L in enumerate(loads):
            M[i, j] = median_miss(L, w, n=n_drops, seed=i * 100 + j)
        print("  wind %.1f m/s done" % w, flush=True)
    if cache:
        np.savez(cache, loads=loads, winds=winds, M=M)
    return loads, winds, M


def design_line(loads, winds, margin=1.35):
    """Lightest loading on the grid whose airspeed beats each wind by `margin`."""
    vh_of = np.array([PF.glide_state(L, 1.0, CL, CD)[1] for L in loads])
    out = []
    for w in winds:
        ok = loads[vh_of > w * margin]
        out.append(ok[0] if len(ok) else np.nan)
    return np.array(out)


def paper_chart(path_out="../figures/design_chart.png", n_drops=24):
    """The paper's Figure 3: the same grid as chart(), title-less, since the
    caption carries the text."""
    loads, winds, M = grid(n_drops=n_drops)
    fig, ax = plt.subplots(figsize=(5.93, 4.0), dpi=300)
    fig.patch.set_facecolor("white")
    masked = np.ma.masked_invalid(M)
    lv = np.linspace(0, 14.0, 21)
    cs = ax.contourf(loads, winds, masked, levels=lv, cmap=RAMP, extend="max")
    cl = ax.contour(loads, winds, masked, levels=[2, 4, 8, 12],
                    colors=INK, linewidths=.5, alpha=.5)
    ax.clabel(cl, fmt="%g m", fontsize=6.5, inline=True)
    ax.contourf(loads, winds, np.isnan(M).astype(float),
                levels=[0.5, 1.5], colors=["#EFF2F3"])
    vh_of = np.array([PF.glide_state(L, 1.0, CL, CD)[1] for L in loads])
    ax.plot(loads, vh_of, color="#C2185B", lw=1.6, zorder=5)
    ax.plot(design_line(loads, winds), winds, "--", color=INK, lw=1.1, zorder=5)
    ax.set_ylim(winds[0], winds[-1])
    ax.set_xlim(loads[0], loads[-1])
    ax.set_xlabel(r"Wing loading $m/S$ (kg m$^{-2}$)", fontsize=9)
    ax.set_ylabel(r"Wind speed $W$ (m s$^{-1}$)", fontsize=9)
    cb = fig.colorbar(cs, ax=ax, pad=.03, ticks=range(0, 15, 2))
    cb.set_label("median miss distance (m)", fontsize=8.5)
    cb.ax.tick_params(labelsize=7, colors=INK3)
    for sp in ax.spines.values():
        sp.set_color(LINE)
    ax.tick_params(colors=INK3, labelsize=7.5)
    fig.tight_layout()
    fig.savefig(path_out, facecolor="white")
    print("wrote", path_out)

    # The caption's numbers: the median miss along the dashed design line.
    # M is indexed [wind, loading].
    line = design_line(loads, winds)
    print("  along the design line (airspeed beats wind by 35%):")
    print("    wind   loading   R      median miss   in R")
    for i, (w, L) in enumerate(zip(winds, line)):
        if np.isnan(L):
            continue
        j = int(np.argmin(abs(loads - L)))
        vh = PF.glide_state(L, 1.0, CL, CD)[1]
        R = PF.turn_radius(vh, bank_deg=BANK)
        print("    %4.1f   %5.2f    %5.2f   %6.2f m      %5.2f" % (w, L, R, M[i, j], M[i, j] / R))
    big = np.argwhere(M > 8.0)
    if len(big):
        print("  median miss above 8 m only at loading >= %.2f kg/m^2 and wind <= %.1f m/s"
              % (loads[big[:, 1]].min(), winds[big[:, 0]].max()))


def chart(path_out="../figures/airdrop_design.png", n_load=13, n_wind=11,
          n_drops=24, cache="_grid_outback.npz"):
    loads, winds, M = grid(n_load, n_wind, n_drops, cache)

    fig, ax = plt.subplots(figsize=(9.0, 5.8), dpi=200)
    fig.patch.set_facecolor("white")

    masked = np.ma.masked_invalid(M)
    lv = np.linspace(0, min(np.nanmax(M), 16.0), 21)
    cs = ax.contourf(loads, winds, masked, levels=lv, cmap=RAMP, extend="max")
    cl = ax.contour(loads, winds, masked, levels=[2, 4, 6, 8, 12],
                    colors=INK, linewidths=.6, alpha=.45)
    ax.clabel(cl, fmt="%g m", fontsize=7.5, inline=True)

    # region the parafoil simply cannot fly in
    ax.contourf(loads, winds, np.isnan(M).astype(float),
                levels=[0.5, 1.5], colors=["#EFF2F3"])

    # the penetration boundary, airspeed == wind
    vh_of = np.array([PF.glide_state(L, 1.0, CL, CD)[1] for L in loads])
    ax.plot(loads, vh_of, color=ACC, lw=2.0, zorder=5)
    ax.set_ylim(winds[0], winds[-1])      # data range only -- the penetration
    ax.set_xlim(loads[0], loads[-1])      # curve leaves the top, which is fine
    ax.annotate("cannot fly here:\nairspeed is below wind speed",
                xy=(0.60, 3.45), xytext=(0.29, 3.60),
                color=ACC, fontsize=8.5, style="italic", zorder=6, va="top",
                arrowprops=dict(arrowstyle="->", color=ACC, lw=1.0))

    # the recommendation: lightest loading that still beats the wind with margin
    best_L = []
    for w in winds:
        ok = loads[np.array([PF.glide_state(L, 1.0, CL, CD)[1] for L in loads]) > w * 1.35]
        best_L.append(ok[0] if len(ok) else np.nan)
    ax.plot(best_L, winds, "--", color=INK, lw=1.4, zorder=5)
    ax.annotate("lightest design that still\nbeats the wind by 35%",
                xy=(best_L[3], winds[3]), xytext=(1.35, 0.95),
                fontsize=8.5, color=INK, zorder=6,
                arrowprops=dict(arrowstyle="->", color=INK, lw=1.0))

    ax.set_xlabel("Wing loading  (kg / m²)   =  payload mass ÷ canopy area",
                  fontsize=10, color=INK2, labelpad=8)
    ax.set_ylabel("Wind speed  (m/s)", fontsize=10, color=INK2, labelpad=8)
    ax.set_title("How accurately can it hit the target?",
                 fontsize=13.5, color=INK, weight="600", loc="left", pad=30)
    ax.text(0, 1.012, "median miss over %d drops per point · "
            "guidance using the EKF wind estimate · released at 30 m" % n_drops,
            transform=ax.transAxes, fontsize=8.5, color=INK3)

    cb = fig.colorbar(cs, ax=ax, pad=.02)
    cb.set_label("median miss  (m)", fontsize=9, color=INK2)
    cb.outline.set_edgecolor(LINE)
    for sp in ax.spines.values():
        sp.set_color(LINE)
    ax.tick_params(colors=INK3, labelsize=8.5)
    fig.tight_layout()
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("wrote", path_out)
    return loads, winds, M


def _compare_grid(n_load, n_wind, n_drops, height, cache):
    """Compute (loads, winds, M_weave, M_mpc) on a shared grid, with caching."""
    import os
    if cache and os.path.exists(cache):
        z = np.load(cache)
        print("  loaded cached compare grid")
        return z["loads"], z["winds"], z["Mw"], z["Mm"]

    loads = np.linspace(0.25, 2.5, n_load)
    winds = np.linspace(0.0, 4.0, n_wind)
    Mw = np.full((n_wind, n_load), np.nan)
    Mm = np.full((n_wind, n_load), np.nan)
    for i, w in enumerate(winds):
        for j, L in enumerate(loads):
            s = i * 100 + j
            Mw[i, j] = median_miss(L, w, n=n_drops, height=height, seed=s,
                                   ctrl="weave")
            Mm[i, j] = median_miss(L, w, n=n_drops, height=height, seed=s,
                                   ctrl="mpc")
        print("  wind %.2f m/s done" % w, flush=True)
    if cache:
        np.savez(cache, loads=loads, winds=winds, Mw=Mw, Mm=Mm)
    return loads, winds, Mw, Mm


def chart_compare(path_out="../figures/mpc_vs_weave_design.png",
                  n_load=9, n_wind=8, n_drops=10, height=30.0,
                  cache="_grid_compare.npz"):
    """Two design charts side by side: the weave heuristic against online
    optimal control (MPC), on the SAME loading x wind grid and colour scale.

    The point the pair makes at a glance: the feasible region (everything left
    of the pink penetration curve) is identical -- it is set by physics, not by
    guidance -- but inside it MPC's miss is uniformly lower, so better control
    buys accuracy without changing what you have to build.
    """
    loads, winds, Mw, Mm = _compare_grid(n_load, n_wind, n_drops, height, cache)

    vmax = min(np.nanmax([np.nanmax(Mw), np.nanmax(Mm)]), 16.0)
    lv = np.linspace(0, vmax, 21)
    vh_of = np.array([PF.glide_state(L, 1.0, CL, CD)[1] for L in loads])
    best_L = []
    for w in winds:
        ok = loads[vh_of > w * 1.35]
        best_L.append(ok[0] if len(ok) else np.nan)

    fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.6), dpi=200, sharey=True)
    fig.patch.set_facecolor("white")

    for ax, M, name, med in (
            (axes[0], Mw, "Original weave", np.nanmedian(Mw)),
            (axes[1], Mm, "Online optimal control  (MPC)", np.nanmedian(Mm))):
        masked = np.ma.masked_invalid(M)
        cs = ax.contourf(loads, winds, masked, levels=lv, cmap=RAMP, extend="max")
        cl = ax.contour(loads, winds, masked, levels=[2, 4, 6, 8, 12],
                        colors=INK, linewidths=.6, alpha=.45)
        ax.clabel(cl, fmt="%g m", fontsize=7, inline=True)
        ax.contourf(loads, winds, np.isnan(M).astype(float),
                    levels=[0.5, 1.5], colors=["#EFF2F3"])
        ax.plot(loads, vh_of, color=ACC, lw=2.0, zorder=5)
        ax.plot(best_L, winds, "--", color=INK, lw=1.3, zorder=5)
        ax.set_ylim(winds[0], winds[-1])
        ax.set_xlim(loads[0], loads[-1])
        ax.set_xlabel("Wing loading  (kg / m²)", fontsize=10, color=INK2,
                      labelpad=6)
        ax.set_title(name, fontsize=11.5, color=INK, weight="600", loc="left",
                     pad=18)
        ax.text(0, 1.012, "median miss over %d drops · released at %.0f m · "
                "overall median %.1f m" % (n_drops, height, med),
                transform=ax.transAxes, fontsize=8, color=INK3)
        for sp in ax.spines.values():
            sp.set_color(LINE)
        ax.tick_params(colors=INK3, labelsize=8.5)

    axes[0].set_ylabel("Wind speed  (m/s)", fontsize=10, color=INK2, labelpad=8)
    cb = fig.colorbar(cs, ax=axes, pad=.02, fraction=0.046)
    cb.set_label("median miss  (m)", fontsize=9, color=INK2)
    cb.outline.set_edgecolor(LINE)
    fig.suptitle("Same aircraft, two ways to steer it", fontsize=14,
                 color=INK, weight="600", x=0.075, ha="left", y=1.02)
    fig.savefig(path_out, facecolor="white", bbox_inches="tight")
    print("wrote", path_out)
    print("  median miss  weave %.2f m   mpc %.2f m"
          % (np.nanmedian(Mw), np.nanmedian(Mm)))
    return loads, winds, Mw, Mm


if __name__ == "__main__":
    import os
    import sys
    os.makedirs("../figures", exist_ok=True)
    mode = sys.argv[1] if len(sys.argv) > 1 else "chart"
    if mode == "compare":
        nl = int(sys.argv[2]) if len(sys.argv) > 2 else 9
        nw = int(sys.argv[3]) if len(sys.argv) > 3 else 8
        nd = int(sys.argv[4]) if len(sys.argv) > 4 else 10
        chart_compare(n_load=nl, n_wind=nw, n_drops=nd)
    else:
        chart()
        paper_chart()
