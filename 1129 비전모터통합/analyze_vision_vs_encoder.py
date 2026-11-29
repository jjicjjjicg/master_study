"""
analyze_vision_vs_encoder.py — 같이 기록한 '비전 굽힘각'과 '모터 엔코더'를 시간으로 맞춰 비교하고,
비전 굽힘각을 0~1 로 정규화하는 방법 몇 가지를 엔코더 기준으로 평가한다.

입력 (같은 이름으로 저장됨: 모터 화면 '기록 시작' → 비전 녹화도 같이 시작)
  run_logs/<이름>.csv          모터 기록 (125Hz): unix_time_s, G1_I_flex_encoder_deg, G1_I_curl, ...
  results/<이름>/bend.csv      비전 기록 (카메라 속도): frame_unix_time_s, H1_index_PIP_rel, ..., H1_index_PIP_est

하는 일 (손가락마다)
  1) 시간 맞추기: 두 기록은 같은 PC 시계. 남는 지연(카메라 노출·전송, 보통 30~80ms)은 두 신호의 변화량이 가장 잘 겹치는
     시간차를 찾아서 보정 → 비전 값을 모터 시각으로 보간
  2) 기준(target): 모터 쪽 curl (텐던 지도가 있을 때) 또는 FLEX 엔코더 각도를 2~98% 범위로 0~1 로 만든 값
  3) 정규화 후보를 기준과 비교 (R², RMSE, 순위 상관, 굽힘/폄 사이 차이 = 히스테리시스)
       A  O/K 기준 curl       : step4 의 O(편 손), K(주먹) 로 만든 값 (bend.csv 의 curl 열. O/K 를 눌렀을 때만)
       B  합(total) min-max   : 관절 각도 합을 이 기록의 2~98% 범위로 0~1
       C  관절별 min-max 평균 : 관절마다 0~1 로 만든 뒤 평균 (관절마다 움직임 범위가 달라도 같은 비중)
       D  가중합 (최소제곱)   : target ≈ w1·MCP + w2·PIP + w3·DIP + b  → 어떤 관절이 엔코더와 가장 관련 있는지 (가중치)
       E  PIP 만 min-max      : 가장 잘 보이는 관절 하나만
  4) 추정값(마커가 가려져 예측한 값, *_est = 1)을 뺀 경우도 따로 계산

출력: analysis/<이름>/  summary.txt, summary.json, <손>_<손가락>.png

실행 (아나콘다 glove_live 환경):
    python analyze_vision_vs_encoder.py                      # 가장 최근 기록
    python analyze_vision_vs_encoder.py run_20261129_153000
    python analyze_vision_vs_encoder.py --map G1:H1 G2:H2    # 장갑 ↔ 비전 손 이름 짝 (기본 G1:H1 G2:H2)
    python analyze_vision_vs_encoder.py --motor <csv> --vision <bend.csv>
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
FINGER = {"T": "thumb", "I": "index", "M": "middle"}
JOINTS = {"thumb": ["MCP", "IP"], "index": ["MCP", "PIP", "DIP"], "middle": ["MCP", "PIP", "DIP"]}


def num(df, col):
    return pd.to_numeric(df[col], errors="coerce").to_numpy(float) if col in df.columns else None


def minmax(x, lo=2, hi=98, ref=None):
    r = x if ref is None else ref
    r = r[np.isfinite(r)]
    if r.size < 10:
        return np.full_like(x, np.nan)
    a, b = np.percentile(r, [lo, hi])
    return (x - a) / (b - a) if b - a > 1e-6 else np.full_like(x, np.nan)


def best_lag(t, a, b, max_lag=0.5, fs=100.0):
    """b(비전)가 a(엔코더)보다 몇 초 늦는지. 변화량끼리 상관이 가장 큰 시간차. 반환 (lag_s, 상관)"""
    g = np.arange(t[0], t[-1], 1.0 / fs)
    ok = np.isfinite(a) & np.isfinite(b)
    if ok.sum() < 200 or g.size < 400:
        return 0.0, float("nan")
    da = np.gradient(np.interp(g, t[ok], a[ok]))
    db = np.gradient(np.interp(g, t[ok], b[ok]))
    da, db = da - da.mean(), db - db.mean()
    if da.std() < 1e-9 or db.std() < 1e-9:
        return 0.0, float("nan")
    best = (0.0, -np.inf)
    n = int(max_lag * fs)
    for k in range(-n // 3, n + 1):
        x, y = (da[:-k], db[k:]) if k > 0 else ((da[-k:], db[:k]) if k < 0 else (da, db))
        c = abs(float(np.mean(x * y))) / (x.std() * y.std() + 1e-12)
        if c > best[1]:
            best = (k / fs, c)
    return best


def score(pred, y, flexing):
    ok = np.isfinite(pred) & np.isfinite(y)
    if ok.sum() < 50:
        return None
    p, t = pred[ok], y[ok]
    a, b = np.polyfit(p, t, 1)                      # 눈금(기울기·오프셋)은 맞춘 뒤 모양만 평가
    res = t - (a * p + b)
    r2 = 1 - res.var() / (t.var() + 1e-12)
    rk = np.corrcoef(np.argsort(np.argsort(p)), np.argsort(np.argsort(t)))[0, 1]
    # 히스테리시스: 같은 target 구간에서 굽힐 때와 펼 때 예측값 차이 (target 범위 대비)
    f = flexing[ok]
    hyst = []
    for lo in np.linspace(0.1, 0.8, 8):
        s = (t >= lo) & (t < lo + 0.1)
        if (s & f).sum() >= 10 and (s & ~f).sum() >= 10:
            hyst.append(abs(np.mean((a * p + b)[s & f]) - np.mean((a * p + b)[s & ~f])))
    return dict(r2=float(r2), rmse=float(np.sqrt(np.mean(res ** 2))), rank_corr=float(rk),
                hysteresis=float(np.mean(hyst)) if hyst else None, n=int(ok.sum()), gain=float(a), offset=float(b))


def analyse_finger(mot, vis, G, H, fid, out_dir, lines):
    fk = FINGER[fid]
    tm = num(mot, "unix_time_s")
    enc = num(mot, f"{G}_{fid}_flex_encoder_deg")
    ext = num(mot, f"{G}_{fid}_ext_encoder_deg")
    curl_m = num(mot, f"{G}_{fid}_curl")
    ready = num(mot, f"{G}_{fid}_map_ready")
    if enc is None or not np.isfinite(enc).any():
        return None
    tv = num(vis, "frame_unix_time_s")
    if tv is None:
        tv = num(vis, "unix_time_s")
    keep = np.concatenate([[True], np.diff(tv) > 1e-4])
    J = {}
    for jn in JOINTS[fk]:
        a = num(vis, f"{H}_{fk}_{jn}_rel")
        if a is None:
            return None
        e = num(vis, f"{H}_{fk}_{jn}_est")
        J[jn] = (a[keep], np.zeros(keep.sum()) if e is None else np.nan_to_num(e[keep]))
    cv = num(vis, f"{H}_{fk}_curl")
    tv = tv[keep]
    if len(tv) < 100:
        return None
    total_v = np.sum([J[j][0] for j in J], axis=0)
    # ---- 1) 시간차
    sel = (tm >= tv[0]) & (tm <= tv[-1]) & np.isfinite(enc)
    if sel.sum() < 300:
        lines.append(f"[{G}/{H} {fk}] 두 기록이 겹치는 시간이 거의 없음 (모터 {tm[0]:.1f}~{tm[-1]:.1f}, 비전 {tv[0]:.1f}~{tv[-1]:.1f})")
        return None
    t = tm[sel]
    okv = np.isfinite(total_v)
    lag, lag_c = best_lag(t, enc[sel], np.interp(t, tv[okv], total_v[okv]))
    at = lambda x: np.interp(t + lag, tv[np.isfinite(x)], x[np.isfinite(x)]) if np.isfinite(x).sum() > 10 else np.full(t.size, np.nan)
    A = {jn: at(J[jn][0]) for jn in J}
    est = np.max([np.interp(t + lag, tv, J[jn][1]) for jn in J], axis=0) > 0.5
    total = np.sum(list(A.values()), axis=0)
    e, x = enc[sel], ext[sel] if ext is not None else None
    # ---- 2) 기준
    use_map = ready is not None and np.nanmean(ready[sel]) > 0.9 and curl_m is not None and np.nanstd(curl_m[sel]) > 0.02
    sign = 1.0 if np.corrcoef(e, np.nan_to_num(total, nan=np.nanmean(total)))[0, 1] >= 0 else -1.0
    y = curl_m[sel] if use_map else minmax(sign * e)
    target_name = "motor curl (tendon map)" if use_map else "FLEX encoder (2-98% → 0-1)"
    de = np.gradient(np.convolve(y, np.ones(15) / 15, mode="same"))
    flexing = de > 0
    # ---- 3) 후보
    X = np.stack([A[jn] for jn in A], axis=1)
    okx = np.isfinite(X).all(1) & np.isfinite(y)
    w = np.linalg.lstsq(np.c_[X[okx], np.ones(okx.sum())], y[okx], rcond=None)[0] if okx.sum() > 50 else None
    cands = {
        "A O/K curl": at(cv[keep]) if cv is not None and np.isfinite(cv).sum() > 50 else np.full(t.size, np.nan),
        "B total min-max": minmax(total),
        "C per-joint min-max mean": np.mean([minmax(A[jn]) for jn in A], axis=0),
        "D weighted sum (lstsq)": X @ w[:-1] + w[-1] if w is not None else np.full(t.size, np.nan),
    }
    if "PIP" in A:
        cands["E PIP only min-max"] = minmax(A["PIP"])
    res = {k: dict(all=score(v, y, flexing), seen=score(np.where(est, np.nan, v), y, flexing)) for k, v in cands.items()}
    span = {jn: [float(np.nanpercentile(A[jn], 2)), float(np.nanpercentile(A[jn], 98))] for jn in A}
    out = dict(glove=G, hand=H, finger=fk, target=target_name, lag_ms=round(lag * 1000, 1), lag_corr=None if not np.isfinite(lag_c) else round(lag_c, 3),
               duration_s=round(float(t[-1] - t[0]), 1), est_share=round(float(est.mean()), 3), enc_range_deg=[float(np.nanmin(e)), float(np.nanmax(e))],
               joint_range_deg=span, lstsq_weights=None if w is None else {jn: float(w[i]) for i, jn in enumerate(A)}, candidates=res)
    # ---- 글
    lines.append(f"\n[{G} ↔ {H}  {fk}]  겹친 시간 {out['duration_s']}s,  기준 = {target_name}")
    lines.append(f"  비전 지연 {out['lag_ms']:.0f} ms (변화량 상관 {lag_c:.2f}),  추정값(*) 비율 {est.mean() * 100:.0f}%,  FLEX 엔코더 범위 {np.nanmin(e):.0f}~{np.nanmax(e):.0f}°")
    lines.append("  관절 각도 범위(2~98%): " + ",  ".join(f"{jn} {a:.0f}~{b:.0f}°" for jn, (a, b) in span.items()))
    if w is not None:
        tot = sum(abs(w[i]) * (span[jn][1] - span[jn][0]) for i, jn in enumerate(A)) + 1e-9
        lines.append("  가중합에서 각 관절이 차지하는 비중: " + ",  ".join(
            f"{jn} {abs(w[i]) * (span[jn][1] - span[jn][0]) / tot * 100:.0f}%" for i, jn in enumerate(A)))
    lines.append(f"  {'후보':28s} {'R2':>6s} {'RMSE':>6s} {'순위상관':>7s} {'히스테리시스':>10s}   | 추정값 뺀 경우 R2 / RMSE")
    for k, r in res.items():
        a, s_ = r["all"], r["seen"]
        if a is None:
            lines.append(f"  {k:28s}   (값 없음)")
            continue
        hy = "   -" if a["hysteresis"] is None else f"{a['hysteresis']:.3f}"
        lines.append(f"  {k:28s} {a['r2']:6.3f} {a['rmse']:6.3f} {a['rank_corr']:7.3f} {hy:>10s}   | "
                     + ("-" if s_ is None else f"{s_['r2']:.3f} / {s_['rmse']:.3f}"))
    # ---- 그림
    tt = t - t[0]
    fig, ax = plt.subplots(2, 2, figsize=(15, 9))
    a0 = ax[0, 0]
    for jn in A:
        a0.plot(tt, A[jn], lw=1, label=f"vision {jn}")
    a0.plot(tt, total, "k", lw=1.2, label="vision total")
    a0.fill_between(tt, a0.get_ylim()[0], a0.get_ylim()[1], where=est, color="0.85", lw=0, label="estimated (marker hidden)")
    a0b = a0.twinx()
    a0b.plot(tt, e, "r", lw=1, alpha=0.7)
    a0b.set_ylabel("FLEX encoder (deg)", color="r")
    a0.set_xlabel("time (s)"); a0.set_ylabel("vision angle (deg, rel. to open)"); a0.legend(fontsize=7, loc="upper left")
    a0.set_title(f"{G} / {H} {fk}: time series (vision shifted by {lag * 1000:.0f} ms)")
    a1 = ax[0, 1]
    a1.scatter(e[est], total[est], s=2, c="0.8", label="estimated")
    a1.scatter(e[flexing & ~est], total[flexing & ~est], s=2, c="tab:blue", label="flexing")
    a1.scatter(e[~flexing & ~est], total[~flexing & ~est], s=2, c="tab:orange", label="extending")
    a1.set_xlabel("FLEX encoder (deg)"); a1.set_ylabel("vision total (deg)"); a1.legend(fontsize=8, markerscale=4)
    a1.set_title("vision total vs encoder (loop width = hysteresis)")
    a2 = ax[1, 0]
    for k, v in cands.items():
        r = res[k]["all"]
        if r is not None:
            a2.plot(tt, r["gain"] * v + r["offset"], lw=1, label=f"{k}  R2={r['r2']:.2f}")
    a2.plot(tt, y, "k", lw=1.5, label="target")
    a2.set_xlabel("time (s)"); a2.set_ylabel("normalised (scaled to target)"); a2.legend(fontsize=7)
    a2.set_title(f"normalisation candidates vs target: {target_name}")
    a3 = ax[1, 1]
    bestk = max((k for k in res if res[k]["all"]), key=lambda k: res[k]["all"]["r2"], default=None)
    if bestk:
        r = res[bestk]["all"]
        p = r["gain"] * cands[bestk] + r["offset"]
        a3.scatter(y[est], p[est], s=2, c="0.8", label="estimated")
        a3.scatter(y[~est], p[~est], s=2, c="tab:green", label="seen")
        a3.plot([0, 1], [0, 1], "k--", lw=1)
        a3.set_title(f"best: {bestk}  (R2 {r['r2']:.3f}, RMSE {r['rmse']:.3f})"); a3.legend(fontsize=8, markerscale=4)
    a3.set_xlabel("target"); a3.set_ylabel("vision (scaled)")
    fig.tight_layout()
    fig.savefig(out_dir / f"{H}_{fk}.png", dpi=110)
    plt.close(fig)
    out["best"] = bestk
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?", help="기록 이름 (run_YYYYmmdd_HHMMSS). 없으면 run_logs 에서 가장 최근")
    ap.add_argument("--motor", help="모터 CSV 경로 (기본 run_logs/<이름>.csv)")
    ap.add_argument("--vision", help="비전 bend.csv 경로 (기본 results/<이름>/bend.csv)")
    ap.add_argument("--map", nargs="*", default=["G1:H1", "G2:H2"], help="장갑:비전 손 이름")
    ap.add_argument("--out", help="결과 폴더 (기본 analysis/<이름>)")
    args = ap.parse_args()
    name = args.name
    if not name and not args.motor:
        logs = sorted((HERE / "run_logs").glob("run_*.csv"))
        if not logs:
            print("run_logs/ 에 기록이 없음. 모터 프로그램에서 '기록 시작/정지' 를 먼저.")
            return
        name = logs[-1].stem
    mp = Path(args.motor) if args.motor else HERE / "run_logs" / f"{name}.csv"
    vp = Path(args.vision) if args.vision else HERE / "results" / name / "bend.csv"
    name = name or mp.stem
    for p in (mp, vp):
        if not p.is_file():
            print("파일 없음:", p)
            return
    mot = pd.read_csv(mp, encoding="utf-8-sig", low_memory=False)
    vis = pd.read_csv(vp, encoding="utf-8-sig", low_memory=False)
    out_dir = Path(args.out) if args.out else HERE / "analysis" / name
    out_dir.mkdir(parents=True, exist_ok=True)
    tm, tv = num(mot, "unix_time_s"), num(vis, "frame_unix_time_s")
    lines = [f"기록 {name}", f"  모터: {mp.name}  {len(mot)}줄, {len(mot) / max(tm[-1] - tm[0], 1e-6):.0f} Hz, {tm[-1] - tm[0]:.1f}s",
             f"  비전: {vp.parent.name}/{vp.name}  {len(vis)}줄, {len(vis) / max(tv[-1] - tv[0], 1e-6):.0f} Hz, {tv[-1] - tv[0]:.1f}s"]
    age = num(mot, "vis_age_s")
    if age is not None and np.isfinite(age).any():
        lines.append(f"  모터가 받은 비전 값의 나이: 중앙값 {np.nanmedian(age) * 1000:.0f} ms, 95% {np.nanpercentile(age, 95) * 1000:.0f} ms")
    results = []
    for pair in args.map:
        G, H = pair.split(":")
        for fid in ("T", "I", "M"):
            r = analyse_finger(mot, vis, G, H, fid, out_dir, lines)
            if r:
                results.append(r)
    if not results:
        lines.append("\n비교할 손가락이 없음 (엔코더 열이 비었거나, 비전 손 이름이 다름 → --map 확인)")
    txt = "\n".join(lines)
    print(txt)
    (out_dir / "summary.txt").write_text(txt, encoding="utf-8")
    (out_dir / "summary.json").write_text(json.dumps(results, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"\n저장: {out_dir}")


if __name__ == "__main__":
    main()
