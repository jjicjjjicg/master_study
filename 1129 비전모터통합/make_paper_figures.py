"""논문용 그림 7~12 를 sd_results 의 기록에서 다시 그린다 → paper_figures/ (PNG 300 dpi + PDF).

    python make_paper_figures.py

쓰는 기록 (2026-11-29, G2 검지, 가상 상대). 다른 측정으로 바꾸려면 아래 폴더 이름만 바꾸면 된다.
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "sd_results")
OUT = os.path.join(HERE, "paper_figures")
E1 = "e1_stability_20261129_080817"
E2 = "e2_stiffness_20261129_081144"
E3_BEFORE = "e3_transparency_20261129_071558"      # 감는 방향이 '길이 목표'이던 제어기
E3_AFTER = "e3_transparency_20261129_084814"       # 지금 제어기
E4 = "e4_resistance_20261129_083444"
E6 = ["e6_frequency_20261129_085021", "e6_frequency_20261129_085137", "e6_frequency_20261129_085306"]
G = "G2"

BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"      # 색 순서 고정 (색각 이상에서도 구분되는 조합)
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
plt.rcParams.update({
    "font.family": "Arial", "font.size": 9, "axes.titlesize": 9.5, "axes.labelsize": 9, "legend.fontsize": 8,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.axisbelow": True, "lines.linewidth": 1.6, "legend.frameon": False, "figure.dpi": 110, "savefig.dpi": 300,
    "pdf.fonttype": 42,
})


def log(folder):
    return pd.read_csv(os.path.join(RES, folder, "log.csv"), encoding="utf-8-sig")


def table(folder, name):
    return pd.read_csv(os.path.join(RES, folder, name))


def meta(folder):
    return json.load(open(os.path.join(RES, folder, "meta.json"), encoding="utf-8"))


def save(fig, name):
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, name + ".png"), bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(OUT, name + ".pdf"), bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("saved", name)


def panel(ax, letter):
    ax.text(-0.02, 1.04, letter, transform=ax.transAxes, fontweight="bold", fontsize=10, ha="right", va="bottom")


# ─────────────────────────────────────────── 그림 7: 한 번에 한 텐던만 당긴다
def fig7():
    d = log(E2)
    r = d[(d["trial"] == "K10") & (d["level"] > 0.98)]
    t0 = r["t"].iloc[0]
    r = r[(r["t"] >= t0) & (r["t"] <= t0 + 10.0)]          # 목표 한 주기 (0.1 Hz)
    t = r["t"] - t0
    fig, ax = plt.subplots(3, 1, figsize=(6.3, 5.6), sharex=True, gridspec_kw=dict(hspace=0.2))
    ax[0].plot(t, r[f"{G}_q"], color=BLUE, label="finger bend $q$ (vision)")
    ax[0].plot(t, r["partner_q"], color=INK2, ls="--", lw=1.2, label="virtual partner $q_p$ (fixed wall)")
    ax[0].set_ylabel("bend (0 open, 1 full)")
    ax[0].legend(loc="upper right", ncol=1)
    ax[1].axhline(0, color=INK2, lw=0.7)
    ax[1].plot(t, r[f"{G}_F"], color=INK)
    ax[1].set_ylabel("spring force $F$ [N]")
    ax[1].text(0.01, 0.93, "$F>0$: flexion side    $F<0$: extension side", transform=ax[1].transAxes, color=INK2, fontsize=8, va="top")
    ax[2].plot(t, r[f"{G}_flex_N"].clip(lower=0), color=BLUE, label="FLEX tendon")
    ax[2].plot(t, r[f"{G}_ext_N"].clip(lower=0), color=ORANGE, label="EXT tendon")
    ax[2].set_ylabel("tension command [N]")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(loc="upper right", ncol=1)
    ax[2].annotate("0.9 N slack take-up\n(tendon not carrying $F$)", xy=(6.65, 0.9), xytext=(5.0, 2.3), fontsize=8, color=INK2,
                   arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
    for a, l in zip(ax, "abc"):
        panel(a, l)
    fig.align_ylabels(ax)
    both = float(((r[f"{G}_flex_N"] > 0.5) & (r[f"{G}_ext_N"] > 0.5)).mean())
    print(f"  fig7: K 10, both tendons > 0.5 N for {100 * both:.1f}% of the window")
    save(fig, "fig07_single_tendon_timeseries")


# ─────────────────────────────────────────── 그림 8: 강성 재현
def fig8():
    d = log(E2)
    res = table(E2, "e2_results.csv").set_index("K_set")
    fmax = meta(E2)["args"]["f_max"]
    Ks = [3, 6, 10]
    fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.9), sharex=True, sharey=True, gridspec_kw=dict(wspace=0.08))
    for a, K, c, l in zip(ax, Ks, (BLUE, ORANGE, AQUA), "abc"):
        r = d[(d["trial"] == f"K{K:g}") & (d["level"] > 0.98)]
        dq = (r["partner_q"] - r[f"{G}_q"]).to_numpy(float)
        net = (r[f"{G}_flex_N"] - r[f"{G}_ext_N"]).to_numpy(float)
        F = r[f"{G}_F"].to_numpy(float)
        m = (np.abs(dq) > 0.03) & (np.abs(F) < fmax - 0.05)       # 기울기 계산에 쓴 점 (불감대 근처·포화 제외)
        a.scatter(dq[~m][::3], net[~m][::3], s=3, color="#c9c8c2", linewidths=0, rasterized=True)
        a.scatter(dq[m][::3], net[m][::3], s=3, color=c, alpha=0.45, linewidths=0, rasterized=True)
        x = np.array([-0.45, 0.25])
        a.plot(x, K * x, color=INK, ls="--", lw=1.0, label="set $K$")
        a.plot(x, np.polyval(np.polyfit(dq[m], net[m], 1), x), color=c, lw=1.8, label="fit to applied")
        a.axhline(0, color=INK2, lw=0.6); a.axvline(0, color=INK2, lw=0.6)
        a.set_title(f"$K$ = {K} N per unit bend")
        a.text(0.97, 0.05, f"applied slope {res.loc[K, 'slope_applied']:.2f}\n= {100 * res.loc[K, 'ratio_applied']:.0f}% of set $K$",
               transform=a.transAxes, ha="right", va="bottom", fontsize=8)
        a.set_xlabel("bend difference $q_p - q$")
        a.legend(loc="upper left", handlelength=1.6)
        panel(a, l)
    ax[0].set_ylabel("net tension command\nFLEX $-$ EXT [N]")
    ax[0].set_ylim(-4.4, 3.2); ax[0].set_xlim(-0.48, 0.28)
    save(fig, "fig08_stiffness")


# ─────────────────────────────────────────── 그림 9: 저항 전달
def fig9():
    per = table(E4, "e4_per_rep.csv")
    K = meta(E4)["args"]["K"]
    rest, db = meta(E4)["args"]["c_lo"], 0.02
    loads = ["free", "soft", "stiff", "clamp"]
    kp = {"free": 0.0, "soft": 3.0, "stiff": 8.0, "clamp": np.inf}
    names = ["free\n($k_p$ = 0)", "soft\n($k_p$ = 3)", "stiff\n($k_p$ = 8)", "fixed\n($k_p$ = $\\infty$)"]
    x = np.arange(4)
    w = 0.34
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.1), gridspec_kw=dict(wspace=0.3))
    for j, (mode, c, lab) in enumerate((("bi", BLUE, "bilateral"), ("uni", ORANGE, "unilateral (no force to me)"))):
        g = per[per["mode"] == mode].groupby("load")
        mF, sF = g["F_felt_N"].mean().reindex(loads), g["F_felt_N"].std().reindex(loads)
        mP = g["partner_q"].mean().reindex(loads)
        xo = x + (j - 0.5) * (w + 0.03)
        ax[0].bar(xo, mF, w, color=c, label=lab, yerr=sF.fillna(0), error_kw=dict(ecolor=INK, lw=0.9, capsize=2.5))
        ax[1].bar(xo, mP, w, color=c, label=lab)
        for i, ld in enumerate(loads):
            pts = per[(per["mode"] == mode) & (per["load"] == ld)]
            ax[0].scatter(np.full(len(pts), xo[i]) + np.linspace(-0.07, 0.07, len(pts)), pts["F_felt_N"], s=9, color="white", edgecolors=INK, linewidths=0.7, zorder=3)
        if mode == "bi":
            myq = g["my_q"].mean().reindex(loads)
            pred = [(K * kp[l] / (K + kp[l]) if np.isfinite(kp[l]) else K) * (myq[l] - rest - db) for l in loads]
            ax[0].scatter(xo, pred, marker="_", s=260, color=INK, linewidths=1.8, zorder=4, label="series-spring prediction")
            for i in range(4):
                ax[0].text(xo[i], mF.iloc[i] + sF.fillna(0).iloc[i] + 0.12, f"{mF.iloc[i]:.2f}", ha="center", fontsize=8)
    ax[0].set_xticks(x, names); ax[0].set_ylabel("force received while holding [N]")
    ax[0].set_ylim(0, 4.6); ax[0].legend(loc="upper left")
    ax[0].grid(axis="x", visible=False)
    ax[1].axhline(rest, color=INK2, ls=":", lw=1.0)
    ax[1].text(3.45, rest + 0.025, "partner rest posture", ha="right", fontsize=8, color=INK2)
    ax[1].set_xticks(x, names); ax[1].set_ylabel("partner bend while I hold $q \\approx 0.6$")
    ax[1].set_ylim(0, 0.75); ax[1].grid(axis="x", visible=False)
    panel(ax[0], "a"); panel(ax[1], "b")
    save(fig, "fig09_resistance_transfer")


# ─────────────────────────────────────────── 그림 10: 주파수 응답
def fig10():
    runs = [table(f, "e6_results.csv") for f in E6]
    allr = pd.concat(runs)
    mean = allr.groupby("freq_hz")[["gain", "phase_deg", "saturated_share"]].mean()
    fig, ax = plt.subplots(2, 1, figsize=(4.2, 4.8), sharex=True, gridspec_kw=dict(hspace=0.2))
    for i, r in enumerate(runs):
        ax[0].scatter(r["freq_hz"], r["gain"], s=22, color="white", edgecolors=BLUE, linewidths=1.1, zorder=3, label="single run" if i == 0 else None)
        ax[1].scatter(r["freq_hz"], r["phase_deg"], s=22, color="white", edgecolors=BLUE, linewidths=1.1, zorder=3)
    ax[0].plot(mean.index, mean["gain"], color=BLUE, marker="o", ms=5, label="mean of 3 runs")
    ax[1].plot(mean.index, mean["phase_deg"], color=BLUE, marker="o", ms=5)
    for f, v in mean["gain"].items():
        ax[0].text(f * 1.07, v + (0.03 if f < 0.9 else -0.1), f"{v:.2f}", fontsize=8)
    for f, v in mean["phase_deg"].items():
        ax[1].text(f * 1.07, v + 6, f"{v:.0f}°", fontsize=8)
    ax[0].axhline(mean["gain"].iloc[0] / np.sqrt(2), color=INK2, ls=":", lw=1.0)
    ax[0].text(0.235, mean["gain"].iloc[0] / np.sqrt(2) - 0.065, "−3 dB from 0.25 Hz", fontsize=8, color=INK2)
    ax[0].set_ylabel("amplitude ratio  finger / partner"); ax[0].set_ylim(0, 1.05); ax[0].legend(loc="lower left")
    ax[1].set_ylabel("phase [deg]"); ax[1].set_ylim(-180, 0); ax[1].set_yticks([-180, -135, -90, -45, 0])
    ax[1].set_xlabel("partner motion frequency [Hz]")
    ax[1].set_xscale("log"); ax[1].set_xticks([0.25, 0.5, 1.0], ["0.25", "0.5", "1"]); ax[1].set_xlim(0.2, 1.3)
    ax[1].minorticks_off()
    panel(ax[0], "a"); panel(ax[1], "b")
    print("  fig10 saturation share (mean):", {k: round(v, 2) for k, v in mean["saturated_share"].items()})
    save(fig, "fig10_frequency_response")


# ─────────────────────────────────────────── 그림 11: 안정성
def fig11():
    tr = table(E1, "e1_trials.csv")
    tr = tr[~tr["trial"].str.contains("BASE")]
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.9), gridspec_kw=dict(wspace=0.28))
    for cond, c, lab in (("clamp", BLUE, "push against wall"), ("release", ORANGE, "sudden release")):
        r = tr[tr["cond"] == cond].sort_values("K")
        ax[0].plot(r["K"], r["hf_q_rms"], color=c, marker="o", ms=5, label=lab)
        ax[0].axhline(r["threshold"].iloc[0], color=c, ls="--", lw=1.0)
        ax[1].plot(r["K"], 100 * r["saturated_share"], color=c, marker="o", ms=5, label=lab)
    thr = tr.groupby("cond")["threshold"].first()
    ax[0].text(20.4, thr.max() + 0.002, "instability thresholds\n(4 × baseline)", ha="right", va="bottom", fontsize=8, color=INK2)
    ax[0].set_ylim(0, 0.075); ax[0].set_xlabel("stiffness $K$ [N per unit bend]")
    ax[0].set_ylabel("bend oscillation above 3 Hz (rms)"); ax[0].legend(loc="center left", bbox_to_anchor=(0.0, 0.52))
    ax[1].set_xlabel("stiffness $K$ [N per unit bend]"); ax[1].set_ylabel("time at the 4 N force limit [%]")
    ax[1].set_ylim(0, 50); ax[1].legend(loc="upper left")
    for a in ax:
        a.set_xticks([3, 6, 10, 15, 20])
    panel(ax[0], "a"); panel(ax[1], "b")
    save(fig, "fig11_stability")


# ─────────────────────────────────────────── 그림 12: 투명성, 수정 전후
def fig12():
    b = table(E3_BEFORE, "e3_results.csv"); a = table(E3_AFTER, "e3_results.csv")
    b, a = b[b["cond"] == "off"].sort_values("freq_hz"), a[a["cond"] == "off"].sort_values("freq_hz")
    x = np.arange(len(a)); w = 0.34
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.9), gridspec_kw=dict(wspace=0.3))
    for k, (col, ylab, scale, fmt) in enumerate((("resist_mean_N", "mean pulling command of the\nopposing tendon [N]", 1.0, "{:.2f}"),
                                                 ("resist_over_0p5N_share", "time the opposing tendon\npulled above 0.5 N [%]", 100.0, "{:.0f}"))):
        for j, (r, c, lab) in enumerate(((b, ORANGE, "take-up toward a length target"), (a, BLUE, "take-up with constant 0.9 N (final)"))):
            xo = x + (j - 0.5) * (w + 0.03)
            v = scale * r[col].to_numpy()
            ax[k].bar(xo, v, w, color=c, label=lab)
            for xi, vi in zip(xo, v):
                ax[k].text(xi, vi + 0.012 * scale * (0.42 if k == 0 else 0.35) * 2.6, fmt.format(vi), ha="center", fontsize=8)
        ax[k].set_xticks(x, [f"{f:g} Hz" for f in a["freq_hz"]]); ax[k].set_ylabel(ylab)
        ax[k].set_xlabel("finger motion frequency"); ax[k].grid(axis="x", visible=False)
    ax[0].set_ylim(0, 0.52); ax[1].set_ylim(0, 35)
    ax[0].legend(loc="upper left")
    panel(ax[0], "a"); panel(ax[1], "b")
    save(fig, "fig12_transparency_before_after")


if __name__ == "__main__":
    for f in (fig7, fig8, fig9, fig10, fig11, fig12):
        f()
    print("→", OUT)
