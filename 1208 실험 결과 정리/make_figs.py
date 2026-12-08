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
axs[0].set_ylabel("스풀 각 [°]  (감는 방향 +)"); axs[0].legend(fontsize=9, loc="upper left"); axs[1].legend(fontsize=9, loc="upper right")
axs[0].text(0.98, 0.04, "옅은 점 = 측정, 굵은 선 = 지도 (21 칸)", transform=axs[0].transAxes, ha="right", fontsize=8.5, color=MUTE)
save(fig, 1, "fig1a_calib_map.png")

fr = m["free"]
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
ax = axs[0]
ax.plot(q, fF, color=C1, lw=2, label="캘리브레이션 지도, 굽힐 때 (5.5 N)"); ax.plot(q, eF, color=C2, lw=2, label="캘리브레이션 지도, 펼 때 (5.5 N)")
ax.plot(q, fr["F"], color=C3, lw=2.6, label="자유 지도 (1.5 N 로 당기며 직접 움직임)")
ax.set_title("FLEX 스풀"); ax.set_xlabel("굽힘 정도 q"); ax.set_ylabel("스풀 각 [°]  (감는 방향 +)"); ax.legend(fontsize=8.5, loc="upper left")
ax = axs[1]
ax.plot(q, fE, color=C1, lw=2, label="캘리브레이션 지도, 굽힐 때"); ax.plot(q, eE, color=C2, lw=2, label="캘리브레이션 지도, 펼 때")
ax.plot(q, fr["E_ext"], color=C3, lw=2.6, label="자유 지도, 펼 때 (EXT 가 당김)"); ax.plot(q, fr["E_flex"], color=C3, lw=2.6, ls="--", label="자유 지도, 굽힐 때 (EXT 가 풀림)")
ax.set_title("EXT 스풀"); ax.set_xlabel("굽힘 정도 q"); ax.legend(fontsize=8.5, loc="upper right"); ax.set_ylim(300, 1010)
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
axs[0].plot(w.t, w[f"{G}_q_vis"], color=INK, lw=2); axs[0].set_ylabel("굽힘 q (비전)"); axs[0].set_title("검지를 스스로 굽혔다 폈다 한 14초 (당기는 힘 상한 1.5 N, 자유 지도)")
axs[1].plot(w.t, w[f"{G}_flex_deg"], color=C1, lw=2, label="FLEX 스풀"); axs[1].plot(w.t, w[f"{G}_flex_tgt"], color=C1, lw=1.2, ls="--", label="FLEX 목표 (지도)")
axs[1].plot(w.t, w[f"{G}_ext_deg"], color=C2, lw=2, label="EXT 스풀"); axs[1].plot(w.t, w[f"{G}_ext_tgt"], color=C2, lw=1.2, ls="--", label="EXT 목표 (지도)")
axs[1].set_ylabel("스풀 각 [°]"); axs[1].legend(fontsize=8.5, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.22))
axs[2].plot(w.t, w[f"{G}_flex_cmd"], color=C1, lw=2, label="FLEX 지령"); axs[2].plot(w.t, w[f"{G}_ext_cmd"], color=C2, lw=2, label="EXT 지령")
axs[2].set_ylabel("지령 [N]  (- = 풀기)"); axs[2].set_xlabel("시간 [s]"); axs[2].legend(fontsize=8.5, ncol=2, loc="upper center", bbox_to_anchor=(0.5, 1.3))
save(fig, 2, "fig2a_timeseries.png")

x = d[d.t > 36]
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
for ax, side, col, c, title in ((axs[0], "flex", "flex", C1, "굽히는 중: FLEX 스풀이 지도를 따라가는 정도"), (axs[1], "ext", "ext", C2, "펴는 중: EXT 스풀이 지도를 따라가는 정도")):
    y = x[(x[f"{G}_dir"] == side) & (x[f"{G}_vision_ok"] == 1)]
    ax.plot(y[f"{G}_q_vis"], y[f"{G}_{col}_deg"], ".", ms=2.5, color=c, alpha=0.25)
    ax.plot([], [], "o", ms=5, color=c, label=f"실제 스풀 각 (목표와의 차이 중앙값 {R['2_auto_tensioning']['all_after_36s'][f'short_{side}_median_deg']:.0f}°)")
    ax.plot(q, fr["F"] if side == "flex" else fr["E_ext"], color=INK, lw=2, ls="--", label="목표 = 자유 지도")
    ax.set_title(title); ax.set_xlabel("굽힘 정도 q (비전)"); ax.set_xlim(-0.08, 1.08); ax.legend(fontsize=8.5, loc="upper left" if side == "flex" else "upper right")
axs[0].set_ylabel("스풀 각 [°]  (감는 방향 +)")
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
    ax.set_title(title); ax.set_xlabel(f"{'FLEX' if side == 'flex' else 'EXT'} 텐던 장력 지령 [N]"); ax.legend(fontsize=9.5, loc="upper left"); ax.set_xlim(0, 5.7)
axs[0].set_ylabel("처음 자세에서 움직인 각 [°]"); axs[0].text(0.15, 0.05 * Q12 + 2, f"기준 {0.05 * Q12:.1f}° (굽힘 0.05)", fontsize=8.5, color=MUTE)
save(fig, 3, "fig3_ramp.png")
rt = pd.DataFrame(rows)
R["3_start_tension"] = dict(trials=rt.round(3).to_dict("records"),
                            mean={s: {k: round(float(rt[rt.side == s][k].mean()), 3) for k in ("start_N", "start_d003_N", "start_d010_N", "moved")} for s in ("flex", "ext")},
                            min={s: round(float(rt[rt.side == s].start_N.min()), 3) for s in ("flex", "ext")}, max={s: round(float(rt[rt.side == s].start_N.max()), 3) for s in ("flex", "ext")})
F_START = float(rt[rt.side == "flex"].start_N.mean())
F_LO, F_HI = float(rt[rt.side == "flex"].start_N.min()), float(rt[rt.side == "flex"].start_N.max())

# ───────────────────────── 4. 떨림 없이 쓸 수 있는 K 범위 (상대 굽힘 0.5 고정, B = 0)


def kseg(fn):
    d = csv(V2, "logs", fn); p = csv(V2, "logs", fn[:-4] + "_params.csv", header=None, names=["t", "k", "v"])
    dt = d.dt.median(); fs = 1 / dt

    def col(n):
        kk = p[p.k == n]; return kk.v.values[np.searchsorted(kk.t.values, d.t.values, side="right") - 1]
    d["K"], d["B"] = col("k_vsd"), col("b_vsd")
    b, a = signal.butter(3, [12 / (fs / 2), 25 / (fs / 2)], "band")
    d["bp"] = signal.filtfilt(b, a, d[f"{G}_flex_vel"].values)
    d["seg"] = ((d.K != d.K.shift()) | (d.B != d.B.shift())).cumsum(); rows = []
    for _, x in d.groupby("seg"):
        if len(x) * dt < 8 or x.B.iloc[0] != 0: continue
        rows.append(dict(K=float(x.K.iloc[0]), seconds=float(len(x) * dt), vib_rms=float(x.bp.std())))
    return pd.DataFrame(rows), d


k1, d1 = kseg("20261207_195250_free.csv"); k2, d2 = kseg("20261207_200517_free.csv")
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.9))
ax = axs[0]
ax.axvspan(4.5, 15.5, color=C3, alpha=0.10, lw=0); ax.axvspan(25.5, 41, color=C2, alpha=0.10, lw=0)
ax.plot(k1.K, k1.vib_rms, "o", ms=6, color=C1, label="1차 실행 (449 s)"); ax.plot(k2.K, k2.vib_rms, "s", ms=6, mfc="white", mec=C1, mew=1.8, label="2차 실행 (265 s)")
ax.set_ylim(0, 150); ax.text(10, 139, "떨림 증가 작음", ha="center", color="#00735c", fontsize=9.5); ax.text(33.2, 139, "16 Hz 진동", ha="center", color="#b3470f", fontsize=9.5)
ax.set_xlabel(f"가상 스프링 K [N / 굽힘 1.0]   (굽힘 1.0 = {QV2:.1f}°)"); ax.set_ylabel("FLEX 스풀 속도의 12~25 Hz 성분 [°/s, RMS]"); ax.set_title("K 에 따른 떨림 (검지, B = 0)"); ax.legend(fontsize=9, loc="center left"); ax.set_xlim(-1, 41)
ax = axs[1]
fs = 1 / d1.dt.median()
for lo, hi, lab, c in ((1, 10, "K 1~10", C3), (16, 25, "K 16~25", C1), (26, 35, "K 26~35", C2)):
    x = d1[(d1.K >= lo) & (d1.K <= hi)]; f_, P = signal.welch(x[f"{G}_flex_vel"].values - x[f"{G}_flex_vel"].mean(), fs, nperseg=256)
    ax.semilogy(f_[(f_ >= 4) & (f_ <= 40)], P[(f_ >= 4) & (f_ <= 40)], color=c, lw=2, label=lab)
ax.set_xlabel("주파수 [Hz]"); ax.set_ylabel("FLEX 스풀 속도 스펙트럼 [(°/s)²/Hz]"); ax.set_title("K 묶음별 스펙트럼 (1차 실행)"); ax.legend(fontsize=9); ax.set_ylim(0.5, 6e4)
save(fig, 4, "fig4a_vibration.png")

rest = []
for dd, nm in ((d1, 1), (d2, 2)):
    dt_ = dd.dt.median(); fs = 1 / dt_
    b, a = signal.butter(2, 1.5 / (fs / 2)); qs = signal.filtfilt(b, a, dd[f"{G}_q"].values); v = np.gradient(qs, dt_)
    still = pd.Series(np.abs(v)).rolling(int(0.5 * fs), center=True, min_periods=1).max().values < 0.06
    dd["qs"], dd["still"] = qs, still
    run = (dd.still != dd.still.shift()).cumsum()
    for _, y in dd[dd.still & (dd.K > 0)].groupby(run):
        if len(y) * dt_ >= 0.8 and y.K.nunique() == 1:
            rest.append(dict(run=nm, K=float(y.K.iloc[0]), q=float(np.median(y.qs)), seconds=float(len(y) * dt_)))
rest = pd.DataFrame(rest)
fig, ax = plt.subplots(figsize=(6.4, 3.9))
Ks = np.linspace(1, 41, 200)
ax.axhline(0.5, color=INK, lw=1.2, ls="--", label="상대(가상 환자)의 굽힘 0.5")
ax.plot(Ks, np.clip(0.5 - 0.02 - F_START / Ks, 0, None), color=C2, lw=2, label=f"예상: 스프링 힘이 {F_START:.1f} N (실험 3) 이 될 때까지만 따라감")
for nm, mk, kw, lab in ((1, "o", dict(color=C1), "측정: 손에 힘을 빼고 멈춘 자리, 1차 실행"), (2, "s", dict(mfc="white", mec=C1, mew=1.8), "측정: 2차 실행")):
    y = rest[rest.run == nm]; ax.plot(y.K, y.q, mk, ms=6, label=lab, **kw)
ax.set_xlabel(f"가상 스프링 K [N / 굽힘 1.0]   (굽힘 1.0 = {QV2:.1f}°)"); ax.set_ylabel("손가락이 멈춘 굽힘 q"); ax.set_title("K 에 따라 손가락이 따라가서 멈춘 자리 (검지)"); ax.set_ylim(-0.15, 0.75); ax.set_xlim(0, 42)
ax.legend(fontsize=8.5, loc="upper left")
save(fig, 4, "fig4b_rest_position.png")
R["4_K_range"] = dict(run1=k1.round(2).to_dict("records"), run2=k2.round(2).to_dict("records"), rest=rest.round(3).to_dict("records"))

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
ax.plot(K.K, K.force_N, "o", ms=7, color=C1, label="측정 (조건당 2회)")
xs = np.array([4, 20.4]); ax.plot(xs, np.polyval(pk, xs), color=MUTE, lw=1.2, ls="--", label=f"직선 맞춤  R² {R['5_fingertip_force']['fit_K']['r2']:.2f}")
for kk, m_ in K.groupby("K").force_N.mean().items(): ax.annotate(f"{m_:.2f} N", (kk, m_), textcoords="offset points", xytext=(10, -12), ha="left", fontsize=10, color=INK)
ax.set_xlabel(f"가상 스프링 K [N / 굽힘 1.0]   (굽힘 1.0 = {Q12:.1f}°)"); ax.set_ylabel("손끝 접촉힘 [N]"); ax.set_title(f"K 에 따른 손끝 힘 (검지, 굽힘 차이 0.4 = {0.4 * Q12:.0f}°)"); ax.set_xticks([5, 10, 15, 20]); ax.set_xlim(3, 23.5); ax.legend(fontsize=9, loc="upper left"); ax.set_ylim(-0.2, 2.6)
ax = axs[1]
ax.plot(c[c.up].flex_N, c[c.up].force_N, "o", ms=6.5, color=C1, label="힘을 올릴 때"); ax.plot(c[~c.up].flex_N, c[~c.up].force_N, "s", ms=6, mfc="white", mec=C2, mew=1.8, label="힘을 내릴 때")
xs = np.array([1.0, 7.6]); ax.plot(xs, np.polyval(pa, xs), color=MUTE, lw=1.2, ls="--", label=f"손끝 힘 = {pa[0]:.2f} × (지령 - {-pa[1] / pa[0]:.1f} N)")
ax.set_xlabel("FLEX 텐던 장력 지령 [N]"); ax.set_ylabel("손끝 접촉힘 [N]"); ax.set_title(f"텐던 장력에 따른 손끝 힘 (K 20, 굽힘 차이 {0.1 * Q12:.0f}~{0.4 * Q12:.0f}°)"); ax.legend(fontsize=9, loc="upper left"); ax.set_ylim(-0.2, 2.6)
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
ax.set_xlabel(f"상대와의 굽힘 차이   (1.0 = {Q12:.1f}°,  0.10 = {0.1 * Q12:.1f}°)"); ax.set_ylabel("손끝 접촉힘 [N]"); ax.set_title("작은 굽힘 차이에서 나오는 손끝 힘 (검지)"); ax.legend(fontsize=9, loc="upper left")
ax.set_xticks([0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20]); ax.set_ylim(-0.25, 1.0)
ax = axs[1]
ax.axvspan(F_LO, F_HI, color=C3, alpha=0.13, lw=0)
ax.axhspan(-noise, noise, color=MUTE, alpha=0.13, lw=0)
ax.plot(t20.flex_N, t20.force_N, "o", ms=6, color=C1, label="K 20 (시행마다 한 점)"); ax.plot(t15.flex_N, t15.force_N, "s", ms=6, mfc="white", mec=C2, mew=1.8, label="K 15")
ax.text((F_LO + F_HI) / 2, 0.93, f"손가락이 굽기 시작하는 장력\n{F_LO:.1f}~{F_HI:.1f} N (실험 3)", ha="center", va="top", fontsize=8.5, color="#00735c")
ax.set_xlabel("FLEX 텐던 장력 지령 [N]"); ax.set_title("같은 시행을 텐던 장력으로 다시 그림"); ax.legend(fontsize=9, loc="upper left"); ax.set_xlim(0, 3.6)
save(fig, 6, "fig6_small_difference.png")

json.dump(R, open(os.path.join(HERE, "numbers.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print(json.dumps({k: v for k, v in R.items() if k != "4_K_range"}, ensure_ascii=False, indent=1))
print(k1.round(1).to_string()); print(k2.round(1).to_string()); print(rest.round(2).to_string())
