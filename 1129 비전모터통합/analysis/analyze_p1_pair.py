"""P1 (두 사람 안정성) 기록을 다시 분석한다.

  python analysis/analyze_p1_pair.py sd_results/p1_pair_stability_YYYYMMDD_HHMMSS [--calib sd_logs/..._calib_G1_I.csv sd_logs/..._calib_G2_I.csv] [--fig 그림.png]

시행마다
  - 지속 진동 여부: 굽힘 q 의 3 Hz 이상 성분(hf)의 크기와, 그 성분이 기준 크기(thr) 이상으로 방향을 바꾼 횟수(1.5 s 창 안 최대)
  - 추종: 두 손 비전이 모두 유효한 틱에서 q_환자 = a·q_치료사 + b 의 기울기 a, 상관, 평균 |q_치료사 − q_환자|
  - 결합력 지령: 평균 |F|, 상한에 걸린 시간 비율
  - 스풀 최대 속도, 비전 사용 가능 비율
보정 기록을 주면 '당기는 힘 대 굽힘'(장갑·손가락의 수동 부하)도 뽑는다.
출력: 표(화면, 폴더 안 p1_analysis.csv) 와 그림(선택).
"""
import argparse
import json
import math
import os

import numpy as np
import pandas as pd

HOLD, OSC, WIN, FC = 1.0, 8, 1.5, 3.0        # sd_validate_pair.py 의 판정과 같은 값


def hf_flips(t, q, thr, fc=FC, warm=1.0, win=WIN, hold=HOLD, osc=OSC):
    """sd_validate.hf_monitor 와 같은 계산. (전체 hf rms, 창 안 최대 방향 바뀜 수, 판정 시각 또는 None)"""
    x = None
    y1 = y2 = ms = over = T = 0.0
    sgn, flips, mx, ssum, n, stop = 0, [], 0, 0.0, 0, None
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if x is None:
            x = q[i]
        k = 1.0 / (1.0 + 2 * math.pi * fc * dt)
        n1 = k * (y1 + q[i] - x)
        n2 = k * (y2 + n1 - y1)
        x, y1, y2 = q[i], n1, n2
        ms += (y2 * y2 - ms) * min(1.0, dt / 0.3)
        T += dt
        if T < warm:
            continue
        ssum += y2 * y2
        n += 1
        over = over + dt if math.sqrt(ms) > thr else 0.0
        sg = 1 if y2 > thr else (-1 if y2 < -thr else 0)
        if sg and sg != sgn:
            if sgn:
                flips.append(T)
            sgn = sg
        flips = [f for f in flips if T - f <= win]
        mx = max(mx, len(flips))
        if stop is None and over >= hold and len(flips) >= osc:
            stop = T
    return math.sqrt(ssum / max(n, 1)), mx, stop


def analyze(folder):
    d = pd.read_csv(os.path.join(folder, "log.csv"), encoding="utf-8-sig", low_memory=False)
    meta = json.load(open(os.path.join(folder, "meta.json"), encoding="utf-8"))
    A, B = meta["roles"]["patient"], meta["roles"]["therapist"]
    fmax, thr = meta["args"]["f_max"], meta.get("thr", {})
    rows = []
    for tr in d.trial.dropna().unique():
        g = d[(d.trial == tr) & (d.phase == "run")]
        if len(g) < 200:
            continue
        act = tr.rsplit("_", 1)[0]
        ok = g[(g[f"{A}_vision_ok"] == 1) & (g[f"{B}_vision_ok"] == 1)]
        a, b = np.polyfit(ok[f"{B}_q"], ok[f"{A}_q"], 1) if len(ok) > 50 else (np.nan, np.nan)
        row = dict(trial=tr, action=act, K=float(g[f"{A}_K"].max()), base=tr.endswith("BASE"),
                   follow_slope=a, corr=np.corrcoef(ok[f"{A}_q"], ok[f"{B}_q"])[0, 1] if len(ok) > 50 else np.nan,
                   mean_abs_dq=float((ok[f"{B}_q"] - ok[f"{A}_q"]).abs().mean()),
                   q_range_patient=float(g[f"{A}_q"].max() - g[f"{A}_q"].min()), q_range_therapist=float(g[f"{B}_q"].max() - g[f"{B}_q"].min()),
                   F_mean_abs_N=float(g[f"{A}_F"].abs().mean()), saturated_share=float((g[f"{A}_F"].abs() >= fmax - 0.01).mean()),
                   spool_vmax_dps=float(g[[f"{x}_{y}_vel" for x in (A, B) for y in ("flex", "ext")]].abs().max().max()),
                   estop=int(g.estop.max()), flagged=int(g.flag.max()))
        for gl, role in ((A, "patient"), (B, "therapist")):
            th = max(0.01, thr.get(act, {}).get(gl, 0.01))
            rms, mx, stop = hf_flips(g.t.values, g[f"{gl}_q"].values, th)
            row.update({f"hf_rms_{role}": rms, f"thr_{role}": th, f"flips_max_{role}": mx, f"vision_ok_{role}": float(g[f"{gl}_vision_ok"].mean())})
            row[f"sustained_{role}"] = stop is not None
        rows.append(row)
    return pd.DataFrame(rows), d, meta, A, B


def load_curve(calib_csv, map_json):
    """보정 기록에서 '당기는 힘 T 일 때의 굽힘 q' (회별). 굽히는 동안 반대쪽은 풀어 주고 있으므로 이것은 장갑+손가락의 수동 부하선."""
    m = json.load(open(map_json, encoding="utf-8"))
    c = pd.read_csv(calib_csv, encoding="utf-8-sig")
    c["q"] = (pd.to_numeric(c.vision_deg, errors="coerce") - m["q_zero_deg"]) / m["q_full_deg"]
    Ts = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0]
    out = []
    for r, g in c[(c.phase == "flex") & (c.vision_ok == 1)].groupby("rep"):
        out.append({"rep": int(r), **{f"{T:g} N": float(np.interp(T, g.T_pull_N, g.q)) if g.T_pull_N.max() >= T else np.nan for T in Ts}})
    return pd.DataFrame(out)


def figure(df, d, A, B, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(1, 3, figsize=(11.5, 3.2), gridspec_kw=dict(width_ratios=[1, 1.25, 1.25]))
    lead = df[(df.action == "lead") & ~df.base].sort_values("K")
    rel = df[(df.action == "release") & ~df.base].sort_values("K")
    ax[0].plot(lead.K, lead.follow_slope, "o-", color="#1f4e79", label="follow slope (lead)")
    ax[0].set_xlabel("stiffness K [N per unit bend]"); ax[0].set_ylabel("patient / therapist bend slope", color="#1f4e79"); ax[0].set_ylim(0, 1.05)
    a2 = ax[0].twinx(); a2.spines["right"].set_visible(True)
    a2.plot(lead.K, 100 * lead.saturated_share, "s--", color="#c0504d", label="lead"); a2.plot(rel.K, 100 * rel.saturated_share, "^:", color="#c0504d", label="release")
    a2.set_ylabel("time at force limit [%]", color="#c0504d"); a2.set_ylim(0, 40)
    a2.legend(frameon=False, loc="upper left", title="at force limit", fontsize=8, title_fontsize=8)
    ax[0].set_title("(a) following and saturation", loc="left", fontsize=9)
    for k, (axx, name) in enumerate(zip(ax[1:], ("lead_K3", "lead_K15"))):
        g = d[(d.trial == name) & (d.phase == "run")]
        if not len(g):
            continue
        t = g.t - g.t.iloc[0]
        axx.plot(t, g[f"{B}_q"].where(g[f"{B}_vision_ok"] == 1), color="#7f7f7f", lw=1.2, label="therapist")
        axx.plot(t, g[f"{A}_q"].where(g[f"{A}_vision_ok"] == 1), color="#1f4e79", lw=1.2, label="patient")
        a3 = axx.twinx(); a3.spines["right"].set_visible(True)
        a3.plot(t, g[f"{A}_F"], color="#c0504d", lw=0.7, alpha=0.7); a3.set_ylim(-4.4, 4.4); a3.set_ylabel("coupling force command [N]", color="#c0504d")
        axx.set_ylim(-0.2, 1.3); axx.set_xlabel("time [s]"); axx.set_ylabel("normalized bend q")
        axx.set_title(f"({'bc'[k]}) therapist leads, K = {name.split('K')[-1]}", loc="left", fontsize=9)
        if k == 0:
            axx.legend(frameon=False, loc="upper left", ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=300)
    if path.lower().endswith(".png"):
        fig.savefig(path[:-4] + ".pdf")
    print("그림:", path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--calib", nargs="*", default=[], help="보정 기록 csv (파일 이름의 장갑·손가락으로 sd_maps 의 지도를 찾는다)")
    ap.add_argument("--fig", default=None)
    args = ap.parse_args()
    df, d, meta, A, B = analyze(args.folder)
    pd.set_option("display.width", 250, "display.max_columns", 40)
    show = ["trial", "K", "follow_slope", "corr", "mean_abs_dq", "saturated_share", "F_mean_abs_N", "hf_rms_patient", "flips_max_patient", "hf_rms_therapist",
            "flips_max_therapist", "spool_vmax_dps", "vision_ok_patient", "vision_ok_therapist", "estop"]
    print(f"환자 역할 {A}, 치료사 역할 {B}, 힘 상한 {meta['args']['f_max']} N, 판정: {HOLD:g} s 지속 + {WIN:g} s 안 {OSC}회 방향 바뀜")
    print(df[show].round(3).to_string(index=False))
    print("지속 진동으로 판정된 시행:", df[df.sustained_patient | df.sustained_therapist].trial.tolist() or "없음")
    df.to_csv(os.path.join(args.folder, "p1_analysis.csv"), index=False, encoding="utf-8-sig")
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for c in args.calib:
        parts = os.path.basename(c)[:-4].split("_")
        glove, finger = parts[-2], parts[-1]
        print(f"\n{glove} {finger}: 보정 중 FLEX 를 당기는 힘에 따른 굽힘 q ({os.path.basename(c)})")
        print(load_curve(c, os.path.join(here, "sd_maps", f"{glove}_{finger}.json")).round(2).to_string(index=False))
    if args.fig:
        figure(df, d, A, B, args.fig)


if __name__ == "__main__":
    main()
