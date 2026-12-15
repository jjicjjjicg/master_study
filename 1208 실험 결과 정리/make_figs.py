"""검증 실험 1~6 의 그래프와 숫자를 원자료에서 다시 만든다 (검지, 장갑 G2, 손 H1).

실행:  python make_figs.py
결과:  각 실험 폴더의 fig*.png, 이 폴더의 numbers.json

원자료 (모두 저장소 안):
  1207 비전모터통합v2/maps/G2_I.json                     캘리브레이션 지도, 자유 지도
  1207 비전모터통합v2/logs/20261207_151639_calib_G2_I.csv 캘리브레이션 기록
  1207 비전모터통합v2/logs/20261207_193438_free.csv       auto-tensioning (자유 움직임)
  1207 비전모터통합v2/logs/20261207_195250_free.csv, 20261207_200517_free.csv   K 를 바꿔 가며 본 떨림
  1203 실험 셋업/4_손 접촉힘 평가/결과/f2_ramp_20261208_112602    장력 올리기 (움직이기 시작하는 장력)
  1203 실험 셋업/4_손 접촉힘 평가/결과/f1_press_20261208_100713   K 와 손끝 접촉힘
  1203 실험 셋업/4_손 접촉힘 평가/결과/f1_press_20261208_113101, f1_press_20261208_113755   작은 굽힘 차이 (K 20, K 15)
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
V2 = os.path.join(ROOT, "1207 비전모터통합v2")
RES = os.path.join(ROOT, "1203 실험 셋업", "4_손 접촉힘 평가", "결과")
DIRS = {1: "1_캘리브레이션_지도", 2: "2_Auto-tensioning", 3: "3_움직이기_시작하는_장력", 4: "4_진동_없는_K_범위", 5: "5_K와_손끝_접촉힘", 6: "6_미세한_움직임_감지"}

plt.rcParams.update({"font.family": ["Malgun Gothic", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#999999", "axes.labelcolor": "#191919", "xtick.color": "#666666", "ytick.color": "#666666", "axes.grid": True,
                     "grid.color": "#e6e6e6", "grid.linewidth": 0.8, "axes.titlesize": 12, "axes.titleweight": "bold", "legend.frameon": False, "savefig.dpi": 220})
C1, C2, C3, INK, MUTE = "#257de0", "#f47230", "#00b894", "#191919", "#666666"
G = "G2_I"
R = {}


def save(fig, n, name):
    os.makedirs(os.path.join(HERE, DIRS[n]), exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, DIRS[n], name))
    plt.close(fig)


def csv(*p, **kw):
    return pd.read_csv(os.path.join(*p), encoding="utf-8-sig", **kw)


# ───────────────────────── 1. 캘리브레이션 지도
m = json.load(open(os.path.join(V2, "maps", f"{G}.json"), encoding="utf-8"))
q = np.array(m["q"])
fF, eF, fE, eE = (np.array(m[k]) for k in ("flex_F", "ext_F", "flex_E", "ext_E"))
QV2 = float(m["q_full_deg"])                                          # 실험 1·2·4 (glove_v2): 굽힘 1.0 = 97.3°
Q12 = float(json.load(open(os.path.join(RES, "f2_ramp_20261208_112602", "meta.json"), encoding="utf-8"))["maps"][G]["q_full_deg"])   # 실험 3·5·6 (1203 평가 틀, 12/06 지도): 굽힘 1.0 = 136.6°
R["units"] = dict(q_range_deg_exp124=QV2, q_range_deg_exp356=Q12, K_exp356_to_exp124=QV2 / Q12)
cal = csv(V2, "logs", "20261207_151639_calib_G2_I.csv")
cal["q"] = (cal.vision_deg - m["q_zero_deg"]) / m["q_full_deg"]
cal = cal[cal.vision_ok == 1]
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
for ax, col, key, a_f, a_e, name in ((axs[0], "flex_deg", "FLEX", fF, eF, "FLEX 스풀 (굽히는 텐던)"), (axs[1], "ext_deg", "EXT", fE, eE, "EXT 스풀 (펴는 텐던)")):
    for ph, c in (("flex", C1), ("ext", C2)):
        x = cal[cal.phase == ph]
        ax.plot(x.q, x[col], ".", ms=2.5, color=c, alpha=0.25)
    ax.plot(q, a_f, color=C1, lw=2.2, label="굽힐 때 (FLEX 를 5.5 N 까지 당김)")
    ax.plot(q, a_e, color=C2, lw=2.2, label="펼 때 (EXT 를 5.5 N 까지 당김)")
    ax.set_title(name); ax.set_xlabel("굽힘 정도 q (0 = 폄, 1 = 최대 굽힘)"); ax.set_xlim(-0.08, 1.08)
axs[0].set_ylabel("스풀이 감긴 각 [°]  (클수록 많이 감김)"); axs[0].legend(fontsize=9, loc="upper left"); axs[1].legend(fontsize=9, loc="upper right")
axs[0].text(0.98, 0.04, "옅은 점 = 기록 하나하나, 굵은 선 = 지도 (21칸의 중앙값)", transform=axs[0].transAxes, ha="right", fontsize=8.5, color=MUTE)
save(fig, 1, "fig1a_calib_map.png")

fr = m["free"]
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
ax = axs[0]
ax.plot(q, fF, color=C1, lw=2, label="캘리브레이션 지도, 굽힐 때 (5.5 N)"); ax.plot(q, eF, color=C2, lw=2, label="캘리브레이션 지도, 펼 때 (5.5 N)")
ax.plot(q, fr["F"], color=C3, lw=2.6, label="자유 지도 (1.5 N 로 당기며 직접 움직임)")
ax.set_title("FLEX 스풀"); ax.set_xlabel("굽힘 정도 q (0 = 폄, 1 = 최대 굽힘)"); ax.set_ylabel("스풀이 감긴 각 [°]  (클수록 많이 감김)"); ax.legend(fontsize=8.5, loc="upper left")
ax = axs[1]
ax.plot(q, fE, color=C1, lw=2, label="캘리브레이션 지도, 굽힐 때"); ax.plot(q, eE, color=C2, lw=2, label="캘리브레이션 지도, 펼 때")
ax.plot(q, fr["E_ext"], color=C3, lw=2.6, label="자유 지도, 펼 때 (EXT 가 당김)"); ax.plot(q, fr["E_flex"], color=C3, lw=2.6, ls="--", label="자유 지도, 굽힐 때 (EXT 가 풀림)")
ax.set_title("EXT 스풀"); ax.set_xlabel("굽힘 정도 q (0 = 폄, 1 = 최대 굽힘)"); ax.legend(fontsize=8.5, loc="upper right"); ax.set_ylim(300, 1010)
save(fig, 1, "fig1b_free_map.png")
R["1_map"] = dict(bend_range_deg=m["q_full_deg"], bend_zero_deg=m["q_zero_deg"], flex_travel_deg=float(fF[-1] - fF[0]), ext_travel_deg=float(fE[0] - fE[-1]),
                  gap_flex_median=float(np.median(fF - eF)), gap_flex_max=float(np.max(fF - eF)), gap_ext_median=float(np.median(eE - fE)), gap_ext_max=float(np.max(eE - fE)),
                  free_flex_travel_deg=float(fr["F"][-1] - fr["F"][0]), free_ext_travel_deg=float(fr["E_ext"][0] - fr["E_ext"][-1]),
                  free_gap_ext_median=float(np.median(np.array(fr["E_ext"]) - np.array(fr["E_flex"]))), samples=m["samples"], free_samples=fr["samples"], date=m["date"], free_date=fr["date"])

# ───────────────────────── 2. Auto-tensioning
d = csv(V2, "logs", "20261207_193438_free.csv")
dt = d.dt.median()


def at_metrics(x):
    qv = x[f"{G}_q_vis"].interpolate(limit=10); qs = qv.rolling(15, center=True, min_periods=5).mean(); v = qs.diff(10) / (10 * dt)
    fl, ex, st = v > 0.15, v < -0.15, v.abs() < 0.03
    eFl = (x[f"{G}_flex_tgt"] - x[f"{G}_flex_deg"])[x[f"{G}_dir"] == "flex"]; eEx = (x[f"{G}_ext_tgt"] - x[f"{G}_ext_deg"])[x[f"{G}_dir"] == "ext"]
    return dict(seconds=float(len(x) * dt), dir_ok_flex=float((x.loc[fl, f"{G}_dir"] == "flex").mean()), dir_ok_ext=float((x.loc[ex, f"{G}_dir"] == "ext").mean()),
                short_flex_median_deg=float(eFl.median()), short_ext_median_deg=float(eEx.median()),
                tension_flex_N=float(x.loc[fl, f"{G}_flex_cmd"].clip(lower=0).mean()), tension_ext_N=float(x.loc[ex, f"{G}_ext_cmd"].clip(lower=0).mean()),
                opp_pull_flex=float((x.loc[fl, f"{G}_ext_cmd"] > 0.1).mean()), opp_pull_ext=float((x.loc[ex, f"{G}_flex_cmd"] > 0.1).mean()),
                still_both_zero=float(((x.loc[st, f"{G}_flex_cmd"].abs() < 0.05) & (x.loc[st, f"{G}_ext_cmd"].abs() < 0.05)).mean()), still_seconds=float(st.sum() * dt),
                moving_seconds=float((fl | ex).sum() * dt), vision_ok=float(x[f"{G}_vision_ok"].mean()), q_lo=float(qv.quantile(.02)), q_hi=float(qv.quantile(.98)))


R["2_auto_tensioning"] = dict(all_after_36s=at_metrics(d[d.t > 36].reset_index(drop=True)), final_gain_after_112s=at_metrics(d[d.t > 112].reset_index(drop=True)))
w = d[(d.t >= 118) & (d.t <= 132)]
fig, axs = plt.subplots(3, 1, figsize=(10.5, 5.2), sharex=True, gridspec_kw=dict(height_ratios=[1, 1.25, 1]))
axs[0].plot(w.t, w[f"{G}_q_vis"], color=INK, lw=2); axs[0].set_ylabel("굽힘 정도 q\n(0 폄, 1 굽힘)"); axs[0].set_title("검지를 스스로 굽혔다 폈다 한 14초 (당기는 힘 상한 1.5 N, 자유 지도)")
axs[1].plot(w.t, w[f"{G}_flex_deg"], color=C1, lw=2, label="FLEX 스풀"); axs[1].plot(w.t, w[f"{G}_flex_tgt"], color=C1, lw=1.2, ls="--", label="FLEX 목표 (지도)")
axs[1].plot(w.t, w[f"{G}_ext_deg"], color=C2, lw=2, label="EXT 스풀"); axs[1].plot(w.t, w[f"{G}_ext_tgt"], color=C2, lw=1.2, ls="--", label="EXT 목표 (지도)")
axs[1].set_ylabel("스풀이 감긴 각 [°]"); axs[1].legend(fontsize=8.5, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.22))
axs[2].plot(w.t, w[f"{G}_flex_cmd"], color=C1, lw=2, label="FLEX 지령"); axs[2].plot(w.t, w[f"{G}_ext_cmd"], color=C2, lw=2, label="EXT 지령")
axs[2].set_ylabel("텐던 장력 지령 [N]\n(- = 풀기)"); axs[2].set_xlabel("시간 [s]"); axs[2].legend(fontsize=8.5, ncol=2, loc="upper center", bbox_to_anchor=(0.5, 1.3))
save(fig, 2, "fig2a_timeseries.png")

x = d[d.t > 36]
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
for ax, side, col, c, title in ((axs[0], "flex", "flex", C1, "굽히는 중: FLEX 스풀이 지도를 따라가는 정도"), (axs[1], "ext", "ext", C2, "펴는 중: EXT 스풀이 지도를 따라가는 정도")):
    y = x[(x[f"{G}_dir"] == side) & (x[f"{G}_vision_ok"] == 1)]
    ax.plot(y[f"{G}_q_vis"], y[f"{G}_{col}_deg"], ".", ms=2.5, color=c, alpha=0.25)
    ax.plot([], [], "o", ms=5, color=c, label=f"점 하나 = 기록 하나의 실제 스풀 각 (목표와의 차이 중앙값 {R['2_auto_tensioning']['all_after_36s'][f'short_{side}_median_deg']:.0f}°)")
    ax.plot(q, fr["F"] if side == "flex" else fr["E_ext"], color=INK, lw=2, ls="--", label="목표 = 자유 지도")
    ax.set_title(title); ax.set_xlabel("굽힘 정도 q (비전, 0 = 폄, 1 = 최대 굽힘)"); ax.set_xlim(-0.08, 1.08); ax.legend(fontsize=8.5, loc="upper left" if side == "flex" else "upper right")
axs[0].set_ylabel("스풀이 감긴 각 [°]  (클수록 많이 감김)")
save(fig, 2, "fig2b_map_tracking.png")

# ───────────────────────── 3. 손가락이 움직이기 시작하는 장력 (장력 올리기, 3회)
RAMP = os.path.join(RES, "f2_ramp_20261208_112602")
lg = csv(RAMP, "log.csv", low_memory=False)
rows = []
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9), sharey=True)
for ax, side, sgn, title in ((axs[0], "flex", 1.0, "굽힘: FLEX 장력을 0.5 N/s 로 올림"), (axs[1], "ext", -1.0, "폄: EXT 장력을 0.5 N/s 로 올림")):
    for rep, c in ((1, C1), (2, C2), (3, C3)):
        r = lg[lg.trial == f"I_{side}_{rep}"]
        T = r[f"{G}_{side}_N"].to_numpy(float)
        qq = pd.Series(r[f"{G}_q"].to_numpy(float)).rolling(25, center=True, min_periods=1).median().to_numpy()
        n_up = int(np.argmax(T)) + 1
        T, qq = T[:n_up], qq[:n_up]
        q0 = float(np.median(qq[(T >= 0.2) & (T <= 1.0)]))

        def start(dq):
            below = np.where(sgn * (qq - q0) <= dq)[0]
            j = below[-1] + 1 if len(below) else 0
            return float(T[j]) if j < len(T) else float("nan")
        s = start(0.05)
        rows.append(dict(side=side, rep=rep, start_N=s, moved_deg=float(sgn * (qq[-1] - q0) * Q12), start_d003_N=start(0.03), start_d010_N=start(0.10), q0=q0, q_end=float(qq[-1]), moved=float(sgn * (qq[-1] - q0)),
                         vision_ok=float((r[f"{G}_vision_ok"] == 1).mean())))
        ax.plot(T, sgn * (qq - q0) * Q12, color=c, lw=2, label=f"{rep}회  ({s:.2f} N 부터)")
        ax.plot([s], [np.interp(s, T, sgn * (qq - q0) * Q12)], "o", ms=8, mfc="white", mec=c, mew=2)
    ax.axhline(0.05 * Q12, color=MUTE, lw=1, ls=":")
    ax.set_title(title); ax.set_xlabel(f"모터가 {'FLEX' if side == 'flex' else 'EXT'} 텐던을 당긴 힘 (지령) [N]"); ax.legend(fontsize=9.5, loc="upper left"); ax.set_xlim(0, 5.7)
axs[0].set_ylabel("손가락이 처음 자세에서 움직인 각 [°]"); axs[1].text(0.98, 0.04, "선 하나 = 시행 1회,  ○ = 움직이기 시작했다고 판정한 점", transform=axs[1].transAxes, ha="right", fontsize=8.5, color=MUTE); axs[0].text(0.15, 0.05 * Q12 + 2, f"기준 {0.05 * Q12:.1f}° (굽힘 0.05)", fontsize=8.5, color=MUTE)
save(fig, 3, "fig3_ramp.png")
rt = pd.DataFrame(rows)
R["3_start_tension"] = dict(trials=rt.round(3).to_dict("records"),
                            mean={s: {k: round(float(rt[rt.side == s][k].mean()), 3) for k in ("start_N", "start_d003_N", "start_d010_N", "moved")} for s in ("flex", "ext")},
                            min={s: round(float(rt[rt.side == s].start_N.min()), 3) for s in ("flex", "ext")}, max={s: round(float(rt[rt.side == s].start_N.max()), 3) for s in ("flex", "ext")})
F_START = float(rt[rt.side == "flex"].start_N.mean())
F_LO, F_HI = float(rt[rt.side == "flex"].start_N.min()), float(rt[rt.side == "flex"].start_N.max())

# ───────────────────────── 4. 떨림 없이 쓸 수 있는 K 범위 (상대 굽힘 0.5 고정, B = 0)


def kseg(fn, run):
    d = csv(V2, "logs", fn); p = csv(V2, "logs", fn[:-4] + "_params.csv", header=None, names=["t", "k", "v"])
    dt = d.dt.median(); fs = 1 / dt

    def col(n):
        kk = p[p.k == n]; return kk.v.values[np.searchsorted(kk.t.values, d.t.values, side="right") - 1]
    d["K"], d["B"] = col("k_vsd"), col("b_vsd")
    b, a = signal.butter(3, [12 / (fs / 2), 25 / (fs / 2)], "band")
    d["raw"] = d[f"{G}_flex_vel"].values                                  # FLEX 스풀 속도 그대로 [°/s]
    d["bp"] = signal.filtfilt(b, a, d["raw"].values)                      # 그중 1초에 12~25번 흔들리는 성분만
    d["seg"] = ((d.K != d.K.shift()) | (d.B != d.B.shift())).cumsum(); rows = []
    for sid, x in d.groupby("seg"):                                       # 구간 = 같은 K 를 8초 넘게 유지한 동안 (B = 0 만)
        if len(x) * dt < 8 or x.B.iloc[0] != 0: continue
        rows.append(dict(run=run, seg=int(sid), K=float(x.K.iloc[0]), seconds=float(len(x) * dt), vib_rms=float(x.bp.std()), raw_rms=float(np.sqrt(np.mean(x.raw ** 2)))))
    k = pd.DataFrame(rows); d["use"] = d.seg.isin(k.seg)
    return k, d


k1, d1 = kseg("20261207_195250_free.csv", 1); k2, d2 = kseg("20261207_200517_free.csv", 2)
XK = f"가상 스프링 세기 K [N / 굽힘 1.0]   (굽힘 1.0 = {QV2:.1f}°)"
FAINT = "#9aa0a6"

# 4a: K 별 스풀 속도. 왼쪽 = 속도 그대로, 오른쪽 = 그중 떨림 성분만. 옅은 점 = 기록 하나하나, 진한 점 = 구간의 평균 크기(RMS)
rng = np.random.default_rng(0)
fig, axs = plt.subplots(1, 2, figsize=(11.5, 4.5))
for ax, col, key, title, yl in ((axs[0], "raw", "raw_rms", "① 스풀 속도 그대로 (손가락을 움직인 것까지 포함)", "FLEX 스풀이 도는 속도의 크기 [°/s]"),
                                (axs[1], "bp", "vib_rms", "② 그중 빠른 떨림만 (1초에 12~25번 흔들리는 성분)", "스풀 속도 중 떨림 성분의 크기 [°/s]")):
    allv = np.concatenate([dd.loc[dd.use, col].abs().values for dd in (d1, d2)]); ymax = float(np.quantile(allv, 0.998)) * 1.08
    if col == "bp":
        ax.axvspan(4.5, 15.5, color=C3, alpha=0.10, lw=0); ax.axvspan(25.5, 41, color=C2, alpha=0.10, lw=0)
        ax.text(10, ymax * 0.95, "떨림 증가 작음", ha="center", va="top", color="#00735c", fontsize=9.5); ax.text(33.2, ymax * 0.95, "16 Hz 진동", ha="center", va="top", color="#b3470f", fontsize=9.5)
    for dd in (d1, d2):
        x = dd[dd.use].iloc[::2]
        ax.plot(x.K + rng.uniform(-0.38, 0.38, len(x)), x[col].abs(), ".", ms=2.2, color=FAINT, alpha=0.10, rasterized=True)
    ax.plot([], [], "o", ms=4, color=FAINT, label="옅은 점: 기록 하나하나 (약 0.01초마다)")
    ax.plot(k1.K, k1[key], "o", ms=7.5, color=C1, mec="white", mew=1.2, label="진한 점: 한 구간의 평균 크기 (RMS), 1차 실행")
    ax.plot(k2.K, k2[key], "s", ms=6.5, mfc="white", mec=C1, mew=1.9, label="네모: 한 구간의 평균 크기 (RMS), 2차 실행")
    ax.set_ylim(0, ymax); ax.set_xlim(-1.5, 41.5); ax.set_xlabel(XK); ax.set_ylabel(yl); ax.set_title(title)
    ax.legend(fontsize=8.5, loc="upper left" if col == "raw" else "center left", bbox_to_anchor=None if col == "raw" else (0.0, 0.72))
fig.text(0.5, 0.005, "구간 = 같은 K 를 8초 넘게 유지한 동안 (댐핑 B = 0).  검지, 상대 굽힘 0.5 고정.", ha="center", fontsize=9, color=MUTE)
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(os.path.join(HERE, DIRS[4], "fig4a_speed_vs_K.png")); plt.close(fig)

# 4c: K 별 4초 기록. 위 = 스풀 속도 그대로, 아래 = 그중 떨림 성분. 각 K 에서 떨림이 가장 컸던 4초를 골랐다
Ksel = [0, 5, 10, 15, 20, 25, 30, 35]
fig, axs = plt.subplots(2, len(Ksel), figsize=(14, 4.8), sharex=True, sharey="row")
for j, K_ in enumerate(Ksel):
    best = None
    for dd, kk in ((d1, k1), (d2, k2)):
        n = int(4.0 / dd.dt.median())
        for sid in kk[kk.K == K_].seg:
            x = dd[dd.seg == sid]; c = np.concatenate([[0.0], np.cumsum(x.bp.values ** 2)]); r = np.sqrt((c[n:] - c[:-n]) / n); i = int(np.argmax(r))
            if best is None or r[i] > best[0]: best = (float(r[i]), x.iloc[i:i + n])
    rms, x = best; tt = x.t.values - x.t.values[0]
    axs[0, j].plot(tt, x.raw, color=FAINT, lw=1.1); axs[1, j].plot(tt, x.bp, color=C1, lw=1.1)
    axs[0, j].set_title(f"K {K_}", fontsize=11); axs[1, j].set_title(f"떨림 크기 {rms:.0f} °/s", fontsize=9.5, fontweight="normal", color=INK)
    axs[1, j].set_xlabel("시간 [s]"); axs[1, j].set_xticks([0, 2, 4])
axs[0, 0].set_ylabel("스풀 속도 그대로\n[°/s]"); axs[1, 0].set_ylabel("그중 떨림 성분\n(12~25 Hz) [°/s]")
fig.suptitle("K 별 스풀 속도 4초 (각 K 에서 떨림이 가장 컸던 4초).  위: 속도 그대로,  아래: 그중 1초에 12~25번 흔들리는 성분만", fontsize=11.5, fontweight="bold")
save(fig, 4, "fig4c_traces.png")

# 4d: 떨림이 어느 빠르기에 있는가 (스펙트럼)
fig, ax = plt.subplots(figsize=(6.6, 4.1))
fs = 1 / d1.dt.median()
ax.axvspan(12, 25, color=MUTE, alpha=0.10, lw=0)
for lo, hi, lab, c in ((1, 10, "K 1~10", C3), (16, 25, "K 16~25", C1), (26, 35, "K 26~35", C2)):
    x = d1[(d1.K >= lo) & (d1.K <= hi)]; f_, P = signal.welch(x.raw.values - x.raw.mean(), fs, nperseg=256)
    ax.semilogy(f_[(f_ >= 4) & (f_ <= 40)], P[(f_ >= 4) & (f_ <= 40)], color=c, lw=2, label=lab)
ax.text(18.5, 3.2e4, "떨림 지표로 쓴 구간\n12~25 Hz", ha="center", va="top", fontsize=8.5, color=MUTE)
ax.annotate("16 Hz 봉우리", (16.4, 2.0e3), xytext=(22.5, 4.5e3), fontsize=9, color="#b3470f", arrowprops=dict(arrowstyle="-", color="#b3470f", lw=1))
ax.set_xlabel("떨림의 빠르기 [Hz]  (1초에 흔들리는 횟수)"); ax.set_ylabel("그 빠르기에서 스풀 속도가 흔들리는 세기\n[(°/s)² / Hz]"); ax.set_title("K 묶음별 스풀 속도 스펙트럼 (1차 실행)")
ax.legend(fontsize=9, loc="upper right", title="선 하나 = 그 K 범위의 기록 전체", title_fontsize=8.5); ax.set_ylim(0.5, 6e4)
save(fig, 4, "fig4d_spectrum.png")

# 4b: 손가락이 멈춘 자리. 진한 점 = 0.8초 넘게 멈춘 구간, 옅은 점 = 기준을 느슨하게 잡아(0.4초 이상, 속도 0.10/s 미만) 더 찾은 순간 (참고)
rest, brief = [], []
for dd, nm in ((d1, 1), (d2, 2)):
    dt_ = dd.dt.median(); fs = 1 / dt_
    b, a = signal.butter(2, 1.5 / (fs / 2)); qs = signal.filtfilt(b, a, dd[f"{G}_q"].values); v = np.gradient(qs, dt_)
    vmax = pd.Series(np.abs(v)).rolling(int(0.5 * fs), center=True, min_periods=1).max().values
    dd["qs"] = qs

    def stops(thr, mind):
        still = pd.Series(vmax < thr, index=dd.index); run = (still != still.shift()).cumsum(); out = []
        for _, y in dd[still & (dd.K > 0)].groupby(run):
            if len(y) * dt_ >= mind and y.K.nunique() == 1:
                out.append(dict(run=nm, K=float(y.K.iloc[0]), q=float(np.median(y.qs)), seconds=float(len(y) * dt_), t0=float(y.t.iloc[0]), t1=float(y.t.iloc[-1])))
        return out
    long_ = stops(0.06, 0.8); rest += long_
    brief += [s_ for s_ in stops(0.10, 0.4) if not any(s_["t0"] <= l["t1"] and l["t0"] <= s_["t1"] for l in long_)]
rest = pd.DataFrame(rest); brief = pd.DataFrame(brief)
fig, ax = plt.subplots(figsize=(7.0, 4.8))
Ks = np.linspace(1, 41, 200)
ax.axhline(0.5, color=INK, lw=1.2, ls="--", label="상대(가상 환자)의 굽힘 0.5")
ax.plot(Ks, np.clip(0.5 - 0.02 - F_START / Ks, 0, None), color=C2, lw=2, label=f"예상: 스프링 힘이 {F_START:.1f} N (실험 3) 이 될 때까지만 따라감")
ax.plot(brief.K, brief.q, "o", ms=5, mfc="none", mec=FAINT, mew=1.3, label="옅은 동그라미 = 잠깐(0.4초 이상) 거의 멈춘 순간 (참고: 스스로 멈춘 것일 수 있음)")
for nm, mk, kw, lab in ((1, "o", dict(color=C1), "진한 점 = 손가락이 0.8초 넘게 멈춰 있던 구간 하나 (1차 실행)"), (2, "s", dict(mfc="white", mec=C1, mew=1.8), "네모 = 같은 것, 2차 실행")):
    y = rest[rest.run == nm]; ax.plot(y.K, y.q, mk, ms=6.5, label=lab, **kw)
ax.set_xlabel(XK); ax.set_ylabel("손가락이 멈춘 굽힘 정도 q\n(0 = 폄, 1 = 최대 굽힘)"); ax.set_title("K 에 따라 손가락이 멈춘 자리 (검지)"); ax.set_ylim(-0.15, 0.75); ax.set_xlim(0, 42)
ax.legend(fontsize=8.5, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=1, frameon=False)
fig.text(0.5, 0.012, "K 마다 따로 잰 것이 아니다. 자유롭게 움직인 기록에서 손가락이 멈춘 순간만 골랐기 때문에, 멈춘 적이 없는 K 에는 점이 없다.", ha="center", fontsize=8.3, color=MUTE)
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(os.path.join(HERE, DIRS[4], "fig4b_rest_position.png")); plt.close(fig)
R["4_K_range"] = dict(run1=k1.round(2).to_dict("records"), run2=k2.round(2).to_dict("records"), rest=rest.round(3).to_dict("records"), rest_brief=brief.round(3).to_dict("records"))

# ───────────────────────── 5. K 와 손끝 접촉힘 (로드셀)
t = csv(RES, "f1_press_20261208_100713", "press_trials.csv")
c = t[t.block == "cmd"].reset_index(drop=True); c["up"] = (c.index % 11) <= 5; K = t[t.block == "K"]
pa = np.polyfit(t.flex_N, t.force_N, 1); pk = np.polyfit(K.K, K.force_N, 1)
pu = np.polyfit(c[c.up].flex_N, c[c.up].force_N, 1); pd_ = np.polyfit(c[~c.up].flex_N, c[~c.up].force_N, 1)
R["5_fingertip_force"] = dict(by_K=K.groupby("K").agg(cmd_N=("flex_N", "mean"), force_N=("force_N", "mean"), lo=("force_N", "min"), hi=("force_N", "max"), n=("force_N", "count")).round(2).reset_index().to_dict("records"),
                              by_depth_K20=c.groupby("depth").agg(cmd_N=("flex_N", "mean"), force_N=("force_N", "mean"), lo=("force_N", "min"), hi=("force_N", "max"), n=("force_N", "count")).round(2).reset_index().to_dict("records"),
                              fit_K=dict(slope=float(pk[0]), intercept=float(pk[1]), r2=float(np.corrcoef(K.K, K.force_N)[0, 1] ** 2)),
                              fit_cmd=dict(slope=float(pa[0]), x0_N=float(-pa[1] / pa[0]), r2=float(np.corrcoef(t.flex_N, t.force_N)[0, 1] ** 2), n=int(len(t)), slope_up=float(pu[0]), slope_down=float(pd_[0])),
                              finger_moved_max_deg=float(t.q_moved.abs().max() * Q12), loadcell_noise_N=float(t.force_sd_N.median()))
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
ax = axs[0]
ax.plot(K.K, K.force_N, "o", ms=7, color=C1, label="점 하나 = 누르기 1회 (K 마다 2회)")
xs = np.array([4, 20.4]); ax.plot(xs, np.polyval(pk, xs), color=MUTE, lw=1.2, ls="--", label=f"직선 맞춤  R² {R['5_fingertip_force']['fit_K']['r2']:.2f}")
for kk, m_ in K.groupby("K").force_N.mean().items(): ax.annotate(f"{m_:.2f} N", (kk, m_), textcoords="offset points", xytext=(10, -12), ha="left", fontsize=10, color=INK)
ax.set_xlabel(f"가상 스프링 세기 K [N / 굽힘 1.0]   (굽힘 1.0 = {Q12:.1f}°)"); ax.set_ylabel("손끝이 로드셀을 누른 힘 [N]"); ax.set_title(f"K 에 따른 손끝 힘 (검지, 굽힘 차이 0.4 = {0.4 * Q12:.0f}°)"); ax.set_xticks([5, 10, 15, 20]); ax.set_xlim(3, 23.5); ax.legend(fontsize=9, loc="upper left"); ax.set_ylim(-0.2, 2.6)
ax = axs[1]
ax.plot(c[c.up].flex_N, c[c.up].force_N, "o", ms=6.5, color=C1, label="점 하나 = 누르기 1회 (지령을 키워 가는 순서)"); ax.plot(c[~c.up].flex_N, c[~c.up].force_N, "s", ms=6, mfc="white", mec=C2, mew=1.8, label="네모 = 누르기 1회 (지령을 줄여 가는 순서)")
xs = np.array([1.0, 7.6]); ax.plot(xs, np.polyval(pa, xs), color=MUTE, lw=1.2, ls="--", label=f"손끝 힘 = {pa[0]:.2f} × (지령 - {-pa[1] / pa[0]:.1f} N)")
ax.set_xlabel("모터가 FLEX 텐던을 당긴 힘 (지령) [N]"); ax.set_ylabel("손끝이 로드셀을 누른 힘 [N]"); ax.set_title(f"텐던 장력에 따른 손끝 힘 (K 20, 굽힘 차이 {0.1 * Q12:.0f}~{0.4 * Q12:.0f}°)"); ax.legend(fontsize=9, loc="upper left"); ax.set_ylim(-0.2, 2.6)
save(fig, 5, "fig5_fingertip_force.png")

# ───────────────────────── 6. 작은 굽힘 차이가 손끝 힘으로 전달되는가


def small(folder):
    t = csv(RES, folder, "press_trials.csv")
    ok = (t.vision_ok >= 0.5) & (t.q_moved.abs() <= 0.05)              # 비전이 끊긴 시행, 손가락이 움직인 시행 제외
    g = t[ok].groupby("depth").agg(cmd_N=("flex_N", "mean"), force_N=("force_N", "mean"), lo=("force_N", "min"), hi=("force_N", "max"), n=("force_N", "count")).reset_index()
    return t[ok], g, list(t[~ok].trial)


t20, g20, x20 = small("f1_press_20261208_113101"); t15, g15, x15 = small("f1_press_20261208_113755")
noise = float(pd.concat([t20, t15]).force_sd_N.median())
R["6_small_difference"] = dict(K20=g20.round(2).to_dict("records"), K15=g15.round(2).to_dict("records"), excluded_K20=x20, excluded_K15=x15, loadcell_noise_N=noise,
                               finger_moved_max_deg=dict(K20=float(t20.q_moved.abs().max() * Q12), K15=float(t15.q_moved.abs().max() * Q12)))
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9), sharey=True)
ax = axs[0]
ax.axhspan(-noise, noise, color=MUTE, alpha=0.13, lw=0)
for g, c, mk, kw, lab, dx in ((g20, C1, "o", dict(), "K 20", -0.0012), (g15, C2, "s", dict(mfc="white", mew=1.8), "K 15", 0.0012)):
    ax.errorbar(g.depth + dx, g.force_N, yerr=[g.force_N - g.lo, g.hi - g.force_N], fmt=mk + "-", color=c, mec=c, lw=1.8, ms=6.5, capsize=3, label=f"{lab}  (점 = 평균, 막대 = 최소~최대)", **kw)
ax.text(0.204, -noise - 0.02, f"로드셀 잡음 ±{noise:.2f} N", fontsize=8.5, color=MUTE, va="top", ha="right")
ax.set_xlabel(f"상대와의 굽힘 차이   (1.0 = {Q12:.1f}°,  0.10 = {0.1 * Q12:.1f}°)"); ax.set_ylabel("손끝이 로드셀을 누른 힘 [N]"); ax.set_title("작은 굽힘 차이에서 나오는 손끝 힘 (검지)"); ax.legend(fontsize=9, loc="upper left")
ax.set_xticks([0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20]); ax.set_ylim(-0.25, 1.0)
ax = axs[1]
ax.axvspan(F_LO, F_HI, color=C3, alpha=0.13, lw=0)
ax.axhspan(-noise, noise, color=MUTE, alpha=0.13, lw=0)
ax.plot(t20.flex_N, t20.force_N, "o", ms=6, color=C1, label="K 20 (점 = 누르기 1회)"); ax.plot(t15.flex_N, t15.force_N, "s", ms=6, mfc="white", mec=C2, mew=1.8, label="K 15 (네모 = 누르기 1회)")
ax.text((F_LO + F_HI) / 2, 0.93, f"손가락이 굽기 시작하는 장력\n{F_LO:.1f}~{F_HI:.1f} N (실험 3)", ha="center", va="top", fontsize=8.5, color="#00735c")
ax.set_xlabel("모터가 FLEX 텐던을 당긴 힘 (지령) [N]"); ax.set_title("같은 시행을 텐던 장력으로 다시 그림"); ax.legend(fontsize=9, loc="upper left"); ax.set_xlim(0, 3.6)
save(fig, 6, "fig6_small_difference.png")

# ───────────────────────── 5b. 텐던을 몇 N 으로 당길 때부터 손끝 힘이 나오는가 (세 실행의 80회를 모아서)
from scipy import stats

tA = t[(t.vision_ok >= 0.5) & (t.q_moved.abs() <= 0.05)]
allp = pd.concat([tA.assign(run="A"), t20.assign(run="B"), t15.assign(run="C")], ignore_index=True)
base = allp[allp.flex_N < 1.0].force_N                                  # 기준: 지령 1 N 미만의 손끝 힘
edges = [0, 1.0, 1.5, 2.0, 3.0, 3.5, 4.5, 5.5, 8.0]
brow = []
for lo, hi in zip(edges[:-1], edges[1:]):
    x = allp[(allp.flex_N > lo) & (allp.flex_N <= hi)]
    brow.append(dict(lo=lo, hi=hi, n=int(len(x)), cmd_N=float(x.flex_N.mean()), cmd_min=float(x.flex_N.min()), cmd_max=float(x.flex_N.max()), force_N=float(x.force_N.mean()), sd=float(x.force_N.std()),
                     p_vs_base=float(stats.ttest_ind(x.force_N, base, equal_var=False).pvalue) if lo > 0 else float("nan"), n_over_015=int((x.force_N > 0.15).sum())))
bt = pd.DataFrame(brow)


def knee(x, y):
    """손끝 힘 = 기울기 × max(0, 지령 − T0) 를 가장 잘 맞추는 (T0, 기울기)."""
    best = None
    for T0 in np.arange(0.5, 3.5, 0.01):
        z = np.clip(x - T0, 0, None); sl = (z @ y) / (z @ z); sse = float(((y - sl * z) ** 2).sum())
        if best is None or sse < best[0]: best = (sse, float(T0), float(sl))
    return best


xa, ya = allp.flex_N.values, allp.force_N.values
sse, T0, SL = knee(xa, ya)
rng = np.random.default_rng(1); bs = np.array([knee(xa[i], ya[i])[1:] for i in (rng.integers(0, len(xa), len(xa)) for _ in range(2000))])
T0_lo, T0_hi = (float(v) for v in np.quantile(bs[:, 0], [.025, .975]))
R["5b_onset_tension"] = dict(n=int(len(allp)), n_by_run=allp.groupby("run").size().to_dict(), baseline=dict(n=int(len(base)), mean=float(base.mean()), sd=float(base.std())), bins=bt.round(4).to_dict("records"),
                             knee=dict(T0_N=T0, T0_ci95=[T0_lo, T0_hi], slope=SL, slope_ci95=[float(v) for v in np.quantile(bs[:, 1], [.025, .975])], resid_sd=float(np.sqrt(sse / (len(xa) - 2)))))
fig, axs = plt.subplots(1, 2, figsize=(11.5, 4.3))
for ax, xmax, ymax in ((axs[0], 7.7, 2.5), (axs[1], 3.7, 1.0)):
    ax.axhspan(-base.std(), base.std(), color=MUTE, alpha=0.13, lw=0)
    ax.axvspan(T0_lo, T0_hi, color=C3, alpha=0.13, lw=0)
    for run, mk, kw, lab in (("A", "^", dict(color=C3), "세모: 10:07 실행 (K 5~20), 누르기 1회"), ("B", "o", dict(color=C1), "점: 11:31 실행 (K 20), 누르기 1회"), ("C", "s", dict(mfc="white", mec=C2, mew=1.8), "네모: 11:37 실행 (K 15), 누르기 1회")):
        x = allp[allp.run == run]; ax.plot(x.flex_N, x.force_N, mk, ms=6, label=lab, **kw)
    xs = np.linspace(0, xmax, 200); ax.plot(xs, SL * np.clip(xs - T0, 0, None), color=INK, lw=1.6, ls="--", label=f"꺾인 직선: {T0:.1f} N 부터, 1 N 더 당길 때마다 {SL:.2f} N")
    ax.set_xlim(0, xmax); ax.set_ylim(-0.25, ymax); ax.set_xlabel("모터가 FLEX 텐던을 당긴 힘 (지령) [N]")
axs[0].set_ylabel("손끝이 로드셀을 누른 힘 [N]"); axs[0].set_title("전체 범위 (누르기 80회)"); axs[0].legend(fontsize=8.5, loc="upper left")
b2 = bt[bt.hi <= 3.5]
axs[1].errorbar(b2.cmd_N, b2.force_N, yerr=b2.sd, fmt="D", ms=7, color=INK, mfc="white", mew=1.6, capsize=3, lw=1.3, zorder=5)
axs[1].set_title("작은 힘 쪽을 확대"); axs[1].text(0.03, 0.96, "◇ = 구간 평균, 막대 = 표준편차", transform=axs[1].transAxes, va="top", fontsize=8.5, color=INK)
axs[1].text((T0_lo + T0_hi) / 2, 0.86, f"꺾이는 점 {T0:.1f} N\n(95 % {T0_lo:.1f}~{T0_hi:.1f} N)", ha="center", va="top", fontsize=8.5, color="#00735c")
axs[1].text(3.65, -base.std() - 0.02, f"지령 1 N 미만일 때의 흩어짐 ±{base.std():.2f} N", ha="right", va="top", fontsize=8.5, color=MUTE)
save(fig, 5, "fig5b_onset_tension.png")

json.dump(R, open(os.path.join(HERE, "numbers.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print(json.dumps({k: v for k, v in R.items() if k != "4_K_range"}, ensure_ascii=False, indent=1))
print(k1.round(1).to_string()); print(k2.round(1).to_string()); print(rest.round(2).to_string())
