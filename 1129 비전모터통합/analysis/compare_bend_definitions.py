"""굽힘 정의 후보 비교 (G2 검지, 2026-11-29 기록).   python analysis/compare_bend_definitions.py   (1129 비전모터통합 폴더에서)

쓰는 기록
  스윕  run_20261129_041339 : 모터가 검지를 5 N 으로 굽혀 유지, 펴기를 2번 (이전 제어기)
  자유  run_20261129_041835 : 착용자가 스스로 움직임 113 s
  비전 원자료는 results/<기록>/bend.csv (마커 3D 좌표 + 관절각), 모터 기록은 run_logs/<기록>.csv. 같은 PC 시계(unix_time_s)로 맞춘다.

후보
  A sum3       MCP + PIP + DIP 의 합 (지금 쓰는 정의)
  B pip_dip    PIP + DIP (잡음이 큰 MCP 를 뺌)
  C weighted   w·(MCP, PIP, DIP): 굽힘 텐던이 당기는 동안의 스풀 각도에 맞춘 가중합 (텐던이 감긴 길이에 해당하는 자세)
  D joint_mean 관절마다 0~1 로 정규화한 뒤 평균
  E tip_angle  손등 방향(손목 마커→MCP)과 MCP→손끝 방향 사이의 각 (마커 3개만 씀)
  F tip_dist   MCP 와 손끝 사이의 거리 (굽을수록 짧아짐)

모든 후보는 스윕 기록의 3~97% 범위를 0~1 로 놓고 비교한다 (제어기가 쓰는 정규화와 같은 방식).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(HERE, "analysis", "bend_def")
J = ("MCP", "PIP", "DIP")
NAMES = ["A sum3", "B pip_dip", "C weighted", "D joint_mean", "E tip_angle", "F tip_dist"]


def load(name):
    v = pd.read_csv(os.path.join(HERE, "results", name, "bend.csv"), encoding="utf-8-sig", low_memory=False)
    m = pd.read_csv(os.path.join(HERE, "run_logs", name + ".csv"), encoding="utf-8-sig", low_memory=False)
    tv = pd.to_numeric(v["frame_unix_time_s"] if "frame_unix_time_s" in v else v["unix_time_s"], errors="coerce").to_numpy(float)
    ok = np.isfinite(tv)
    v, tv = v[ok].reset_index(drop=True), tv[ok]
    tm = m["unix_time_s"].to_numpy(float)

    def at(col):                                           # 모터 기록 값을 비전 프레임 시각으로
        return np.interp(tv, tm, pd.to_numeric(m[col], errors="coerce").to_numpy(float))
    d = dict(t=tv - tv[0], flex=at("G2_I_flex_encoder_deg"), ext=at("G2_I_ext_encoder_deg"), fN=at("G2_I_flex_applied_cmd_N"), eN=at("G2_I_ext_applied_cmd_N"))
    for j in J:
        d[j] = pd.to_numeric(v[f"H1_index_{j}_rel"], errors="coerce").to_numpy(float)
        d[j + "_est"] = pd.to_numeric(v[f"H1_index_{j}_est"], errors="coerce").fillna(1).to_numpy(float) > 0
    P = {k: v[[f"H1_{c}_{a}" for a in "xyz"]].apply(pd.to_numeric, errors="coerce").to_numpy(float)
         for k, c in (("back", "back"), ("mcp", "index_MCP"), ("tip", "index_TIP"))}
    src = {k: v[f"H1_{c}_src"].astype(str).to_numpy() for k, c in (("mcp", "index_MCP"), ("tip", "index_TIP"))}
    a, b = P["mcp"] - P["back"], P["tip"] - P["mcp"]
    cosang = np.sum(a * b, axis=1) / (np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1))
    d["tip_angle"] = np.degrees(np.arccos(np.clip(cosang, -1, 1)))
    d["tip_dist"] = np.linalg.norm(b, axis=1)
    d["tip_est"] = np.isin(src["mcp"], ("est", "hold")) | np.isin(src["tip"], ("est", "hold")) | ~np.isfinite(d["tip_angle"])
    d["hz"] = len(tv) / (tv[-1] - tv[0])
    return d


def med5(x):
    return pd.Series(x).rolling(5, center=True, min_periods=1).median().to_numpy()


def speed(x, t, k=10):
    """|dx/dt| 를 앞뒤 k 프레임 차이로 (같은 시각이 겹친 프레임이 있어도 안전하게)."""
    x, n = med5(x), len(x)
    i0, i1 = np.clip(np.arange(n) - k, 0, n - 1), np.clip(np.arange(n) + k, 0, n - 1)
    return np.abs(x[i1] - x[i0]) / np.maximum(t[i1] - t[i0], 1e-3)


def candidates(d, w, rng):
    """→ {이름: (정규화 전 값, 추정 표시)}.  rng = 관절별 (lo, hi) (스윕에서 구함)"""
    est3 = d["MCP_est"] | d["PIP_est"] | d["DIP_est"]
    jm = np.mean([(d[j] - rng[j][0]) / (rng[j][1] - rng[j][0]) for j in J], axis=0)
    return {"A sum3": (d["MCP"] + d["PIP"] + d["DIP"], est3), "B pip_dip": (d["PIP"] + d["DIP"], d["PIP_est"] | d["DIP_est"]),
            "C weighted": (w[0] * d["MCP"] + w[1] * d["PIP"] + w[2] * d["DIP"], est3), "D joint_mean": (jm, est3),
            "E tip_angle": (d["tip_angle"], d["tip_est"]), "F tip_dist": (-d["tip_dist"], d["tip_est"])}


def segments(mask, t, min_s):
    out, s = [], None
    for i, m in enumerate(mask):
        if m and s is None:
            s = i
        if (not m or i == len(mask) - 1) and s is not None:
            if t[i - 1] - t[s] >= min_s:
                out.append((s, i))
            s = None
    return out


def detr_sd(x, chunk=140):
    """느린 변화를 뺀 흔들림: 약 2 s (140 프레임) 조각마다 직선을 빼고 잰 표준편차의 중앙값."""
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    out = []
    for i in range(0, max(1, len(x) - chunk + 1), chunk):
        c = x[i:i + chunk]
        if len(c) >= 20:
            k = np.arange(len(c))
            out.append(np.std(c - np.polyval(np.polyfit(k, c, 1), k)))
    return float(np.median(out)) if out else float("nan")


def main():
    os.makedirs(OUT, exist_ok=True)
    sw, fr = load("run_20261129_041339"), load("run_20261129_041835")
    spd = speed(sw["flex"], sw["t"])
    okj = ~(sw["MCP_est"] | sw["PIP_est"] | sw["DIP_est"]) & np.all([np.isfinite(sw[j]) for j in J], axis=0)
    # C 의 가중치: 굽힘 텐던이 당기는 동안(지령 1 N 이상, 폄 텐던은 풀림) 스풀 각도 = w·관절각 + 상수
    pull = okj & (sw["fN"] > 1.0) & (sw["eN"] < 0.3)
    X = np.column_stack([sw[j][pull] for j in J] + [np.ones(pull.sum())])
    coef = np.linalg.lstsq(X, sw["flex"][pull], rcond=None)[0]
    w = coef[:3] / coef[:3].sum() * 3.0                     # 합이 3 이 되게 (같은 가중치면 A 와 같아짐)
    rng = {j: (np.nanpercentile(sw[j][okj], 3), np.nanpercentile(sw[j][okj], 97)) for j in J}
    print(f"스윕 {sw['hz']:.0f} Hz, 자유 {fr['hz']:.0f} Hz.  C 의 가중치 (MCP, PIP, DIP) = {np.round(w, 2)}  [스풀 °/관절 °: {np.round(coef[:3], 2)}],  n {pull.sum()}")
    cs, cf = candidates(sw, w, rng), candidates(fr, w, rng)
    hold = segments((sw["flex"] > 800) & (spd < 40), sw["t"], 3.0)           # 5 N 으로 끝까지 굽힌 뒤 굽은 채 머문 구간 (스풀이 감긴 채 멈춤)
    rest = segments((sw["fN"] < 0.2) & (sw["eN"] < 0.2) & (spd < 15) & (sw["t"] > sw["t"][-1] - 22), sw["t"], 3.0)
    print("유지 구간 [s]:", [(round(sw['t'][a], 1), round(sw['t'][b - 1], 1)) for a, b in hold], " 쉬는 구간:", [(round(sw['t'][a], 1), round(sw['t'][b - 1], 1)) for a, b in rest])
    rows = []
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.6))
    for ax, name in zip(axes.ravel(), NAMES):
        raw, est = cs[name]
        good = ~est & np.isfinite(raw)
        lo, hi = np.nanpercentile(raw[good], 3), np.nanpercentile(raw[good], 97)
        q = (raw - lo) / (hi - lo)
        rawf, estf = cf[name]
        qf = (rawf - lo) / (hi - lo)
        row = dict(definition=name, range_raw=round(float(hi - lo), 1))
        # 1) 쉬는 자세의 흔들림
        row["rest_noise_q"] = float(np.median([detr_sd(q[a:b][good[a:b]]) for a, b in rest])) if rest else float("nan")
        # 2) 같은 5 N 유지 두 번의 재현성
        hm = [float(np.nanmean(q[a:b][good[a:b]])) for a, b in hold]
        row["hold_means"] = " / ".join(f"{x:.2f}" for x in hm)
        row["hold_repeat_diff_q"] = float(max(hm) - min(hm)) if len(hm) >= 2 else float("nan")      # 같은 굽힘 유지 구간들 사이의 최대 차이
        row["hold_drift_sd_q"] = float(np.mean([np.nanstd(q[a:b][good[a:b]]) for a, b in hold])) if hold else float("nan")
        # 3) 굽힘 텐던이 당기는 동안 스풀 각도와의 관계 (텐던이 정하는 자세를 얼마나 일대일로 나타내나)
        m = pull & good
        k = np.polyfit(sw["flex"][m], q[m], 1)
        res = q[m] - np.polyval(k, sw["flex"][m])
        row["R2_vs_flex_spool"] = float(1 - res.var() / q[m].var())
        row["resid_sd_q"] = float(res.std())
        # 4) 가려져 추정한 비율 (자유 움직임)
        row["estimated_share_free"] = float(estf.mean())
        # 5) 자유 움직임에서 한 프레임에 튀는 크기
        gf = ~estf & np.isfinite(qf)
        dq = np.abs(np.diff(qf))[gf[1:] & gf[:-1]]
        row["step_p99_q"] = float(np.percentile(dq, 99))
        row["step_max_q"] = float(dq.max())
        still = segments(gf & (speed(np.nan_to_num(qf), fr["t"]) < 0.05), fr["t"], 0.8)
        row["still_noise_free_q"] = float(np.median([detr_sd(qf[a:b]) for a, b in still])) if still else float("nan")
        rows.append(row)
        ax.plot(sw["flex"][m], q[m], ".", ms=2, color="#2a78d6", label="FLEX pulling")
        e = good & (sw["eN"] > 1.0)
        ax.plot(sw["flex"][e], q[e], ".", ms=2, color="#eb6834", label="EXT pulling")
        ax.set_title(f"{name}   R² {row['R2_vs_flex_spool']:.3f}   rest sd {row['rest_noise_q']:.4f}", fontsize=9)
        ax.set_xlabel("FLEX spool angle [deg]"); ax.set_ylabel("normalised bend"); ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "bend_definitions_vs_spool.png"), dpi=130); plt.close(fig)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(OUT, "bend_definitions.csv"), index=False)
    pd.set_option("display.width", 250); pd.set_option("display.max_columns", 20)
    print(res.round(4).to_string(index=False))
    # 관절별 잡음 (어느 관절이 흔들리나)
    print("관절별 쉬는 자세 흔들림 [°]:", {j: round(float(np.median([detr_sd(sw[j][a:b][okj[a:b]]) for a, b in rest])), 2) for j in J} if rest else "-",
          " 자유 움직임 추정 비율:", {j: round(float(fr[j + '_est'].mean()), 3) for j in J}, " 손끝/MCP 마커:", round(float(fr["tip_est"].mean()), 3))
    # 5 N 유지 두 번의 관절각
    for a, b in hold:
        print("  유지 %.0f~%.0f s: " % (sw["t"][a], sw["t"][b - 1]) + ", ".join(f"{j} {np.nanmean(sw[j][a:b][okj[a:b]]):.1f}" for j in J)
              + f", tip_angle {np.nanmean(sw['tip_angle'][a:b]):.1f}, tip_dist {np.nanmean(sw['tip_dist'][a:b]):.1f} mm")
    print("→", OUT)


if __name__ == "__main__":
    sys.exit(main())
