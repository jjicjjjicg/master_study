"""논문용 그림 4~6 → paper_figures/ (PNG 300 dpi + PDF).   python make_paper_figures_4to6.py

그림 4: 제어 구조 블록도
그림 5: 길이 지도 (굽힘 대 스풀 각도). 점은 E4 실험 기록이다 — 보정(calib) 때의 원자료는 저장되지 않아서 쓸 수 없다.
그림 6: 엔코더 + 텐던 지도로 추정한 굽힘 대 비전 굽힘 (이전 제어기 기록 run_20261129_041835)
"""
import json
import os

import matplotlib.colors
import numpy as np
import pandas as pd
from matplotlib.patches import FancyBboxPatch

from make_paper_figures import BLUE, ORANGE, INK, INK2, HERE, G, E4, log, save, panel, plt

FILL, FILL2 = "#eef4fc", "#f4f3ef"


def fig4():
    fig, ax = plt.subplots(figsize=(10.0, 5.6))
    ax.set_xlim(0, 104); ax.set_ylim(0, 60); ax.axis("off")

    def box(x, y, w, h, title, body="", fill=FILL):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.25,rounding_size=1.2", fc=fill, ec=INK2, lw=0.9))
        ax.text(x + w / 2, y + h - 1.6, title, ha="center", va="top", fontsize=8.6, fontweight="bold")
        if body:
            ax.text(x + w / 2, y + h - 5.4, body, ha="center", va="top", fontsize=7.3, color=INK2, linespacing=1.35)

    def arrow(p0, p1, text="", dx=0.0, dy=1.0, ha="center", va="bottom", color=INK):
        ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle="-|>", color=color, lw=1.1, shrinkA=0, shrinkB=0, mutation_scale=9))
        if text:
            ax.text((p0[0] + p1[0]) / 2 + dx, (p0[1] + p1[1]) / 2 + dy, text, ha=ha, va=va, fontsize=7.6)

    def line(pts, color=INK, ls="-"):
        ax.plot([q[0] for q in pts], [q[1] for q in pts], color=color, lw=1.1, ls=ls)

    # 위 줄: 비전 → 굽힘 → 스프링-댐퍼
    box(1, 35, 15, 12, "3 RGB-D cameras", "colour markers\non the finger joints", FILL2)
    box(21, 35, 16, 12, "Joint angles", "marker 3-D positions,\nMCP + PIP + DIP")
    box(42, 35, 16, 12, "Bend estimate", "median of 5, 6 Hz\nlow-pass, lead ≤ 80 ms")
    box(64, 35, 20, 12, "Spring-damper", "$F = K(q_p-q)+B(\\dot q_p-\\dot q)$\ndead band 0.02, $|F|\\leq 4$ N")
    arrow((16.3, 41), (20.7, 41)); arrow((37.3, 41), (41.7, 41)); arrow((58.3, 41), (63.7, 41), "$q,\\ \\dot q$")
    # 상대
    box(64, 52, 20, 6.5, "Partner", "", FILL2)
    ax.text(74, 53.3, "other glove or virtual finger", ha="center", fontsize=7.3, color=INK2)
    arrow((70, 51.7), (70, 47.3), "$q_p,\\ \\dot q_p$", dx=-1.0, dy=0, ha="right", va="center")
    arrow((78, 47.3), (78, 51.7), "$-F$", dx=1.0, dy=0, ha="left", va="center")
    # 아래 줄
    box(64, 17, 20, 11, "One-tendon selection", "$F>0$: FLEX pulls $F$\n$F<0$: EXT pulls $|F|$")
    arrow((74, 34.7), (74, 28.3), "$F$", dx=1.2, dy=1.7, ha="left", va="center")
    box(36, 17, 22, 11, "Slack follower", "unloaded tendon: take up at\n0.9 N, or pay out by spool\nvelocity control")
    box(64, 1, 20, 9.5, "Two motors + spools", "tension commands\n(current control)", FILL2)
    arrow((74, 16.7), (74, 10.8), "loaded tendon", dx=1.2, dy=0, ha="left", va="center")
    line([(47, 16.7), (47, 7.5)]); arrow((47, 7.5), (63.7, 7.5), "unloaded tendon", dy=0.5)
    box(4, 1, 20, 9.5, "Tendon glove, finger", "FLEX and EXT tendons", FILL2)
    arrow((63.7, 3.5), (24.3, 3.5), "tendon tension", dy=0.5)
    # 따라가기의 입력
    line([(50, 34.7), (50, 31.5)]); arrow((50, 31.5), (50, 28.3))
    ax.text(44.5, 31.6,"$q,\\ \\dot q$", fontsize=7.6, va="center")
    box(11, 17.5, 18, 10, "Tendon-length map", "$\\theta_{lo}(q)$, calibrated\nonce per finger", FILL2)
    arrow((29.3, 22.5), (35.7, 22.5))
    line([(84.3, 5.5), (93, 5.5), (93, 31.5), (55, 31.5), (55, 29.6)], color=INK2, ls="--")
    arrow((55, 29.6), (55, 28.3), color=INK2)
    ax.text(94, 18, "spool angle\nand speed\n(encoders)", fontsize=7.3, color=INK2, va="center")
    # 손가락 → 카메라
    line([(7, 10.8), (7, 31)], color=INK2, ls="--"); arrow((7, 31), (7, 34.7), color=INK2)
    ax.text(8.2, 30.5, "finger posture", fontsize=7.3, color=INK2, va="center")
    ax.text(1, 59, "Control loop 111 Hz; bend from vision at 59–97 Hz", fontsize=7.6, color=INK2, va="top")
    save(fig, "fig04_control_block_diagram")


def fig5():
    m = json.load(open(os.path.join(HERE, "sd_maps", f"{G}_I.json"), encoding="utf-8"))
    d = log(E4)
    d = d[(d["phase"] == "run") & (d[f"{G}_vision_ok"] == 1)]
    q = d[f"{G}_q"].to_numpy(float)
    cmap = matplotlib.colors.LinearSegmentedColormap.from_list("blue_seq", ["#b7d3f6", "#2a78d6", "#0d366b"])
    fig, ax = plt.subplots(1, 2, figsize=(7.6, 3.2), gridspec_kw=dict(wspace=0.62))
    for a, key, name, l in ((ax[0], "flex", "FLEX", "a"), (ax[1], "ext", "EXT", "b")):
        th = d[f"{G}_{key}_deg"].to_numpy(float)
        ten = d[f"{G}_{key}_N"].clip(lower=0).to_numpy(float)
        o = np.argsort(ten)[::3]                                  # 장력 큰 점이 위에 오게
        sc = a.scatter(q[o], th[o], c=ten[o], s=2.5, cmap=cmap, vmin=0, vmax=4, linewidths=0, rasterized=True)
        a.plot(m["q"], m[f"{key}_deg"], color=INK, lw=1.6, label="length map $\\theta_{lo}(q)$")
        a.set_xlabel("finger bend $q$ (vision)"); a.set_ylabel(f"{name} spool angle [deg]")
        a.set_xlim(-0.12, 1.0); a.legend(loc="upper left" if key == "flex" else "upper right")
        cb = fig.colorbar(sc, ax=a, pad=0.02, fraction=0.05); cb.set_label(f"{name} tension command [N]"); cb.outline.set_visible(False)
        panel(a, l)
        # 같은 굽힘에서 스풀 각도가 퍼진 폭 (5~95%)
        sel = (q > 0.35) & (q < 0.45)
        print(f"  fig5 {name}: spool angle spread at q 0.35-0.45 = {np.percentile(th[sel], 95) - np.percentile(th[sel], 5):.0f} deg (5-95%)")
    save(fig, "fig05_tendon_length_map")


def fig6():
    d = pd.read_csv(os.path.join(HERE, "run_logs", "run_20261129_041835.csv"), encoding="utf-8-sig", low_memory=False)
    t = d["unix_time_s"].to_numpy(float)
    v = sum(pd.to_numeric(d[f"vis_H1_index_{j}_rel"], errors="coerce") for j in ("MCP", "PIP", "DIP")).to_numpy(float)
    est = sum(pd.to_numeric(d[f"vis_H1_index_{j}_est"], errors="coerce") for j in ("MCP", "PIP", "DIP")).to_numpy(float) > 0
    vt = pd.to_numeric(d["vis_unix_time_s"], errors="coerce").to_numpy(float)
    ok = np.isfinite(v) & np.isfinite(vt)
    va = pd.Series(np.interp(t, vt[ok], v[ok])).rolling(5, center=True, min_periods=1).median().to_numpy()
    curl = pd.to_numeric(d["G2_I_curl"], errors="coerce").to_numpy(float)
    m = np.isfinite(va) & np.isfinite(curl) & ~est
    lo, hi = np.nanpercentile(va[m], 2), np.nanpercentile(va[m], 98)
    vn = (va - lo) / (hi - lo)
    e = (curl - vn)[m]
    rms, sd, p95 = float(np.sqrt(np.mean(e ** 2))), float(e.std()), float(np.percentile(np.abs(e), 95))
    tt = t - t[0]
    roll = pd.Series(vn).rolling(1500, min_periods=500).std().to_numpy()
    w0 = max(0.0, tt[int(np.nanargmax(roll))] - 20.0)             # 가장 많이 움직인 20 s
    w = (tt >= w0) & (tt <= w0 + 20.0)
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.0), gridspec_kw=dict(wspace=0.3, width_ratios=[1.45, 1]))
    ax[0].plot(tt[w] - w0, vn[w], color=BLUE, label="vision (marker joint angles)")
    ax[0].plot(tt[w] - w0, curl[w], color=ORANGE, label="encoders + tendon map")
    ax[0].set_xlabel("time [s]"); ax[0].set_ylabel("finger bend (normalised)"); ax[0].legend(loc="upper left")
    ax[0].set_ylim(-0.25, 1.6)
    ax[1].scatter(vn[m][::3], curl[m][::3], s=2.5, color=ORANGE, alpha=0.35, linewidths=0, rasterized=True)
    ax[1].plot([-0.1, 1.1], [-0.1, 1.1], color=INK, ls="--", lw=1.0, label="equal")
    ax[1].set_xlabel("bend from vision"); ax[1].set_ylabel("bend from encoders + tendon map")
    ax[1].set_xlim(-0.15, 1.15); ax[1].set_ylim(-0.15, 1.15); ax[1].set_aspect("equal"); ax[1].legend(loc="upper left")
    ax[1].text(0.97, 0.04, f"rms difference {rms:.3f}\n95th percentile {p95:.2f}", transform=ax[1].transAxes, ha="right", va="bottom", fontsize=8)
    panel(ax[0], "a"); panel(ax[1], "b")
    print(f"  fig6: n {m.sum()}, rms {rms:.3f}, sd {sd:.3f}, mean {e.mean():+.3f}, p95 {p95:.3f}, window starts {w0:.0f} s")
    save(fig, "fig06_encoder_vs_vision_bend")


if __name__ == "__main__":
    for f in (fig4, fig5, fig6):
        f()
