"""
vision_metrics.py — 실험 로그에 같이 기록된 비전(마커 굽힘각)의 성능을 숫자로 정리한다.

모든 실험(E0–E7)은 실행 중에 비전 프로그램(1129 비전모터통합/step4_finger_bend_3d.py)이 켜져 있으면
  - log.csv 끝에 vis_* 열(비전 각도, 그 값의 카메라 프레임 시각, 나이, 추정 여부)을 같이 기록하고
  - 비전 녹화를 같은 이름으로 시작/정지시킨다 (비전 폴더의 results/<실험 폴더 이름>/).
실험 분석이 끝나면 이 모듈이 자동으로 불려서 vision_summary.md / vision_summary.json / vision_check.png 를 만든다.

지표
  1) 연결·속도   : 로그 중 비전 값이 있던 비율, 비전 갱신 속도(Hz), 갱신 간격(중앙값/95%/최대)
  2) 지연        : 카메라가 프레임을 받은 시각 → 제어 루프가 그 각도를 읽은 시각 (vis_age_s)
                   + 엔코더 curl 과 비전 각도의 변화가 가장 잘 겹치는 시간차(카메라 노출·전송까지 포함한 전체 지연)
  3) 추적        : 관절별 '추정값' 비율(마커가 가려져 예측한 값), 마커별 출처(2대 이상 / 1대 / 안 보임)
  4) 정밀도      : 손이 멈춰 있는 구간에서 비전 각도의 흔들림(표준편차, °) = 잡음 크기
  5) 연속성      : 한 번 갱신에 가장 크게 변한 각도, 변화 속도 95%/최대 (°/s)
  6) 엔코더 일치 : 비전 관절각 합 ↔ 엔코더 curl 직선 관계의 R², 잔차(°), 기울기(°/curl = E7 의 --deg-per-curl)
  7) 카메라      : (비전 녹화 폴더가 있으면) 카메라별 fps, 프레임 누락, 프레임→각도 계산 시간

따로 실행:
    python vision_metrics.py results/e2_stiffness_xxx [--hand H1] [--glove G2]
"""

import os
import glob
import json
import argparse

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FINGER = {"T": "thumb", "I": "index", "M": "middle"}
JOINTS = {"thumb": ["MCP", "IP"], "index": ["MCP", "PIP", "DIP"], "middle": ["MCP", "PIP", "DIP"]}
MARKERS = {"thumb": ["TIP", "IP", "MCP"], "index": ["TIP", "DIP", "PIP", "MCP"], "middle": ["TIP", "DIP", "PIP", "MCP"]}


def _num(df, col):
    return pd.to_numeric(df[col], errors="coerce").to_numpy(float) if col in df.columns else None


def _pct(x, q):
    x = x[np.isfinite(x)]
    return float(np.percentile(x, q)) if x.size else float("nan")


def _best_lag(t, a, b, max_lag=0.4, fs=100.0):
    """b(비전)가 a(엔코더)보다 몇 초 늦는지: 변화량 상관이 가장 큰 시간차. (lag_s, 상관)"""
    ok = np.isfinite(a) & np.isfinite(b)
    if ok.sum() < 300:
        return float("nan"), float("nan")
    g = np.arange(t[ok][0], t[ok][-1], 1.0 / fs)
    da, db = np.gradient(np.interp(g, t[ok], a[ok])), np.gradient(np.interp(g, t[ok], b[ok]))
    da, db = da - da.mean(), db - db.mean()
    if da.std() < 1e-9 or db.std() < 1e-9:
        return float("nan"), float("nan")
    best = (float("nan"), -np.inf)
    n = int(max_lag * fs)
    for k in range(-n // 4, n + 1):
        x, y = (da[:-k], db[k:]) if k > 0 else ((da[-k:], db[:k]) if k < 0 else (da, db))
        c = abs(float(np.mean(x * y))) / (x.std() * y.std() + 1e-12)
        if c > best[1]:
            best = (k / fs, c)
    return best


def report(folder, hand=None, glove="G2", quiet=False):
    """folder: 실험 결과 폴더 (log.csv, meta.json). 비전 열이 없으면 None."""
    logp = os.path.join(folder, "log.csv")
    if not os.path.isfile(logp):
        return None
    df = pd.read_csv(logp, encoding="utf-8-sig", low_memory=False)
    if "vis_unix_time_s" not in df.columns:
        return None
    meta = {}
    mp = os.path.join(folder, "meta.json")
    if os.path.isfile(mp):
        with open(mp, "r", encoding="utf-8") as fp:
            meta = json.load(fp)
    fid = meta.get("finger", "I")
    fk = FINGER.get(fid, "index")
    hand = hand or meta.get("args", {}).get("vision_hand") or "H1"
    t = _num(df, "unix_time_s")
    vt = _num(df, "vis_unix_time_s")
    age = _num(df, "vis_age_s")
    have = np.isfinite(vt)
    out = {"folder": os.path.basename(os.path.normpath(folder)), "hand": hand, "finger": fk, "glove": glove,
           "log_rows": int(len(df)), "vision_rows_share": float(have.mean()) if len(df) else 0.0}
    lines = [f"# 비전 성능 ({out['folder']})", "",
             f"비전 손 {hand} · 손가락 {fk} · 비교한 장갑 {glove} (엔코더 curl)", ""]
    if have.sum() < 50:
        lines += ["비전 값이 거의 없음 → 비전 프로그램(step4)이 켜져 있었는지 확인.", ""]
        _write(folder, lines, out, quiet)
        return out
    fresh = have & (age < 1.0)                        # 1초 넘게 안 바뀐 값 = 비전이 멈춘 것
    out["vision_live_share"] = float(fresh.mean())
    # ---- 1) 갱신 속도 / 간격 : 비전 프레임 시각이 바뀐 순간들
    ch = np.concatenate([[True], np.diff(np.where(have, vt, -1.0)) > 1e-4]) & have
    ft = vt[ch]
    gaps = np.diff(ft)
    gaps = gaps[(gaps > 0) & (gaps < 5)]
    out.update(update_hz=float(1.0 / np.median(gaps)) if gaps.size else float("nan"),
               update_interval_ms=dict(median=_pct(gaps, 50) * 1e3, p95=_pct(gaps, 95) * 1e3, max=float(gaps.max() * 1e3) if gaps.size else float("nan")),
               gaps_over_100ms=int((gaps > 0.1).sum()),
               duration_s=float(t[-1] - t[0]))
    # ---- 2) 지연
    a_ok = age[fresh]
    out["age_ms"] = dict(median=_pct(a_ok, 50) * 1e3, p95=_pct(a_ok, 95) * 1e3, max=float(np.nanmax(a_ok) * 1e3) if a_ok.size else float("nan"))
    lines += ["## 1) 연결·속도·지연", "",
              f"- 기록 {out['duration_s']:.0f}s 중 비전 값이 살아 있던 비율: {out['vision_live_share'] * 100:.1f}%",
              f"- 비전 갱신 속도: {out['update_hz']:.1f} Hz  (간격 중앙값 {out['update_interval_ms']['median']:.0f} ms, 95% {out['update_interval_ms']['p95']:.0f} ms, "
              f"최대 {out['update_interval_ms']['max']:.0f} ms, 100 ms 넘게 끊긴 횟수 {out['gaps_over_100ms']})",
              f"- 프레임을 받은 뒤 제어 루프가 그 각도를 읽기까지(값의 나이): 중앙값 {out['age_ms']['median']:.0f} ms, 95% {out['age_ms']['p95']:.0f} ms, 최대 {out['age_ms']['max']:.0f} ms",
              "  (제어 루프는 8 ms 마다 가장 최근 값을 읽으므로, 나이에는 '다음 프레임을 기다리는 시간'이 포함됨)", ""]
    # ---- 관절 각도
    J, E = {}, {}
    for jn in JOINTS[fk]:
        a = _num(df, f"vis_{hand}_{fk}_{jn}_rel")
        if a is None or not np.isfinite(a).any():
            a = _num(df, f"vis_{hand}_{fk}_{jn}_deg")
        e = _num(df, f"vis_{hand}_{fk}_{jn}_est")
        if a is not None:
            J[jn] = a
            E[jn] = np.nan_to_num(e) > 0.5 if e is not None else np.zeros(len(df), bool)
    if not J or not any(np.isfinite(v).any() for v in J.values()):
        lines += [f"비전 손 이름 {hand} 의 {fk} 각도가 없음 → --vision-hand 확인 (두 손이면 H1/H2).", ""]
        _write(folder, lines, out, quiet)
        return out
    total = np.sum([J[j] for j in J], axis=0)
    est_any = np.any([E[j] for j in E], axis=0)
    # ---- 3) 추적
    out["est_share"] = {jn: float(E[jn][fresh].mean()) for jn in E}
    lines += ["## 2) 추적 (마커가 가려져 예측한 값의 비율)", "",
              "- " + ",  ".join(f"{jn} {v * 100:.1f}%" for jn, v in out["est_share"].items()), ""]
    # ---- 4) 정밀도: 엔코더가 멈춘 구간에서의 흔들림
    curl = _num(df, f"{glove}_curl")
    cv = _num(df, f"{glove}_curl_vel")
    noise = {}
    fv, ev = _num(df, f"{glove}_flex_vel"), _num(df, f"{glove}_ext_vel")
    has_curl = curl is not None and cv is not None and np.nanstd(curl[fresh]) > 0.02
    if has_curl or (fv is not None and ev is not None):
        if has_curl:
            still = (np.abs(cv) < 0.02) & fresh & ~est_any
            still_def = "엔코더 curl 속도 < 0.02/s"
        else:               # 지도를 안 쓰는 실험(E0): curl 이 없으므로 두 스풀이 다 멈춘 구간으로 판단
            still = (np.abs(fv) < 3.0) & (np.abs(ev) < 3.0) & fresh & ~est_any
            still_def = "두 스풀 속도 < 3°/s"
        seg, start = [], None
        for i, s_ in enumerate(still):
            if s_ and start is None:
                start = i
            if (not s_ or i == len(still) - 1) and start is not None:
                if t[i - 1] - t[start] >= 0.6:
                    seg.append((start, i))
                start = None
        for jn in list(J) + ["total"]:
            x = total if jn == "total" else J[jn]
            sd = []
            for a_, b_ in seg:
                xs, ts = x[a_:b_], t[a_:b_]
                ok = np.isfinite(xs)
                if ok.sum() > 20:
                    sd.append(float(np.std(xs[ok] - np.polyval(np.polyfit(ts[ok] - ts[ok][0], xs[ok], 1), ts[ok] - ts[ok][0]))))
            noise[jn] = float(np.median(sd)) if sd else float("nan")
        out["static_noise_deg"] = noise
        out["static_segments"] = len(seg)
        lines += ["## 3) 정밀도 (손이 멈춘 구간에서 각도가 흔들린 크기, 표준편차)", "",
                  f"- 멈춘 구간 {len(seg)}개 ({still_def} 가 0.6 s 이상, 추정값 제외)",
                  "- " + ",  ".join(f"{jn} {v:.2f}°" for jn, v in noise.items()), ""]
    # ---- 5) 연속성
    step = {}
    for jn in J:
        x = J[jn][ch]
        d = np.abs(np.diff(x))
        dt = np.diff(ft)
        okd = np.isfinite(d) & (dt > 0) & (dt < 0.2)
        step[jn] = dict(max_step_deg=float(d[okd].max()) if okd.any() else float("nan"),
                        rate_p95=_pct((d / np.maximum(dt, 1e-3))[okd], 95), rate_max=float((d / np.maximum(dt, 1e-3))[okd].max()) if okd.any() else float("nan"))
    out["continuity"] = step
    lines += ["## 4) 연속성 (갱신 한 번에 변한 양)", "",
              "| 관절 | 가장 큰 한 번 변화 [°] | 변화 속도 95% [°/s] | 최대 [°/s] |", "| --- | --- | --- | --- |"]
    lines += [f"| {jn} | {v['max_step_deg']:.1f} | {v['rate_p95']:.0f} | {v['rate_max']:.0f} |" for jn, v in step.items()]
    lines.append("")
    # ---- 6) 엔코더와 일치
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    if curl is not None and np.nanstd(curl[fresh]) > 0.02:
        lag, lc = _best_lag(t, curl, total)
        if not (np.isfinite(lc) and lc >= 0.3):       # 두 신호가 거의 무관 (다른 손을 봤거나 움직임 부족) → 시간차를 믿지 않음
            lag = float("nan")
        lag0 = lag if np.isfinite(lag) else 0.0
        okv = np.isfinite(total)
        tv_al = np.interp(t + lag0, t[okv], total[okv])            # 비전을 lag 만큼 앞당김
        m = fresh & np.isfinite(curl) & np.isfinite(tv_al)
        ms = m & ~np.interp(t + lag0, t, est_any.astype(float)).astype(bool)
        res = {}
        for name, sel in (("all", m), ("seen_only", ms)):
            if sel.sum() > 100:
                k, b = np.polyfit(curl[sel], tv_al[sel], 1)
                r = tv_al[sel] - (k * curl[sel] + b)
                res[name] = dict(deg_per_curl=float(k), offset_deg=float(b), r2=float(1 - r.var() / (tv_al[sel].var() + 1e-12)),
                                 resid_sd_deg=float(r.std()), resid_p95_deg=float(np.percentile(np.abs(r), 95)), n=int(sel.sum()))
        out["encoder_agreement"] = dict(total_lag_ms=None if not np.isfinite(lag) else lag * 1e3,
                                        lag_corr=None if not np.isfinite(lc) else float(lc), **res)
        lines += ["## 5) 엔코더(curl)와 일치", "",
                  f"- 비전이 엔코더보다 늦은 시간(변화가 가장 잘 겹치는 시간차): {lag0 * 1e3:.0f} ms (상관 {lc:.2f})"
                  if np.isfinite(lag) else f"- 시간차: 못 구함 (두 신호의 변화가 겹치지 않음, 상관 {lc:.2f} — 움직임이 부족하거나 비전이 다른 손을 봄)"]
        for name, lab in (("all", "전체"), ("seen_only", "추정값 제외")):
            if name in res:
                r = res[name]
                lines.append(f"- {lab}: 관절각 합 = {r['deg_per_curl']:.1f} °/curl × curl + {r['offset_deg']:.1f}°,  R² {r['r2']:.3f},  "
                             f"잔차 표준편차 {r['resid_sd_deg']:.1f}°,  95% {r['resid_p95_deg']:.1f}°")
        lines += ["  (°/curl 값이 E7 의 --deg-per-curl. 잔차에는 비전 오차뿐 아니라 텐던 늘어남·지도 오차도 들어 있음)", ""]
        tt = t - t[0]
        ax[0].plot(tt, total, "k", lw=0.8, label=f"vision {fk} total [deg]")
        ax[0].fill_between(tt, np.nanmin(total), np.nanmax(total), where=est_any & have, color="0.85", lw=0, label="estimated")
        a2 = ax[0].twinx()
        a2.plot(tt, curl, "r", lw=0.8, alpha=0.7)
        a2.set_ylabel(f"{glove} curl (encoder)", color="r")
        ax[0].set_xlabel("time [s]"); ax[0].set_ylabel("vision angle sum [deg]"); ax[0].legend(fontsize=7, loc="upper left")
        ax[0].set_title("vision vs encoder")
        ax[1].scatter(curl[m & ~ms], tv_al[m & ~ms], s=2, c="0.8", label="estimated")
        ax[1].scatter(curl[ms], tv_al[ms], s=2, c="tab:blue", label="seen")
        if "all" in res:
            xs = np.linspace(np.nanmin(curl[m]), np.nanmax(curl[m]), 10)
            ax[1].plot(xs, res["all"]["deg_per_curl"] * xs + res["all"]["offset_deg"], "r-", lw=1,
                       label=f"{res['all']['deg_per_curl']:.0f} deg/curl, R2 {res['all']['r2']:.2f}")
        ax[1].set_xlabel(f"{glove} curl"); ax[1].set_ylabel("vision angle sum [deg]"); ax[1].legend(fontsize=7, markerscale=4)
        ax[1].set_title(f"agreement (vision shifted {lag0 * 1e3:.0f} ms)")
    else:
        lines += ["## 5) 엔코더(curl)와 일치", "", "- 엔코더 curl 이 거의 안 움직여서 비교하지 않음", ""]
        ax[0].plot(t - t[0], total, "k", lw=0.8); ax[0].set_title("vision angle sum [deg]"); ax[0].set_xlabel("time [s]")
    ax[2].hist(a_ok * 1e3, bins=40, range=(0, max(150.0, _pct(a_ok, 99) * 1e3)), color="tab:green", alpha=0.7, label="age when read [ms]")
    ax[2].hist(gaps * 1e3, bins=40, range=(0, max(150.0, _pct(a_ok, 99) * 1e3)), color="tab:orange", alpha=0.5, label="update interval [ms]")
    ax[2].set_xlabel("ms"); ax[2].set_title("vision timing"); ax[2].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "vision_check.png"), dpi=110)
    plt.close(fig)
    # ---- 7) 카메라 (비전 녹화 폴더)
    rdir = meta.get("vision_rec_dir")
    if rdir and os.path.isdir(rdir):
        cams = {}
        for f in sorted(glob.glob(os.path.join(rdir, "frames_*.jsonl"))):
            ts = []
            with open(f, "r", encoding="utf-8") as fp:
                for ln in fp:
                    try:
                        ts.append(json.loads(ln)["t"])
                    except (ValueError, KeyError):
                        pass
            ts = np.array(ts)
            if ts.size > 10:
                d = np.diff(ts)
                cams[os.path.basename(f)[7:-6]] = dict(frames=int(ts.size), fps=float((ts.size - 1) / (ts[-1] - ts[0])),
                                                       interval_p95_ms=float(np.percentile(d, 95) * 1e3), longest_gap_ms=float(d.max() * 1e3),
                                                       missed_frames=int(np.sum(np.round(d / np.median(d)) - 1)))
        out["cameras"] = cams
        bp = os.path.join(rdir, "bend.csv")
        if os.path.isfile(bp):
            b = pd.read_csv(bp, encoding="utf-8-sig", low_memory=False)
            ut, fu = _num(b, "unix_time_s"), _num(b, "frame_unix_time_s")
            if ut is not None and fu is not None and len(b) > 10:
                out["fusion"] = dict(rows=int(len(b)), hz=float((len(b) - 1) / max(ut[-1] - ut[0], 1e-6)),
                                     compute_ms=dict(median=_pct(ut - fu, 50) * 1e3, p95=_pct(ut - fu, 95) * 1e3))
            src = {}
            for mk in MARKERS[fk]:
                col = f"{hand}_{fk}_{mk}_src"
                if col in b.columns:
                    v = b[col].astype(str)
                    src[mk] = dict(two_plus_cameras=float((v == "stereo").mean()), one_camera=float(v.isin(["1cam", "ray", "ref", "palm", "D435", "D435IF"]).mean()),
                                   hidden=float(v.isin(["hold", "est"]).mean()))
            out["marker_source"] = src
        lines += ["## 6) 카메라·계산 (비전 녹화 폴더)", "", f"- 폴더: {rdir}"]
        for s_, c in cams.items():
            lines.append(f"- 카메라 {s_}: {c['fps']:.1f} fps, 간격 95% {c['interval_p95_ms']:.0f} ms, 가장 긴 간격 {c['longest_gap_ms']:.0f} ms, 빠진 프레임 약 {c['missed_frames']}")
        if "fusion" in out:
            lines.append(f"- 각도 계산: {out['fusion']['hz']:.1f} 회/초, 프레임을 받은 뒤 각도가 나오기까지 중앙값 {out['fusion']['compute_ms']['median']:.0f} ms, 95% {out['fusion']['compute_ms']['p95']:.0f} ms")
        if out.get("marker_source"):
            lines += ["", "| 마커 | 2대 이상이 봄 | 1대만 봄 | 안 보임(예측) |", "| --- | --- | --- | --- |"]
            lines += [f"| {mk} | {v['two_plus_cameras'] * 100:.0f}% | {v['one_camera'] * 100:.0f}% | {v['hidden'] * 100:.0f}% |" for mk, v in out["marker_source"].items()]
        lines.append("")
    else:
        lines += ["## 6) 카메라·계산", "", "- 비전 녹화 폴더 정보가 없음 (비전이 녹화를 시작하지 못했거나 --sim)", ""]
    _write(folder, lines, out, quiet)
    return out


def _write(folder, lines, out, quiet):
    with open(os.path.join(folder, "vision_summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    with open(os.path.join(folder, "vision_summary.json"), "w", encoding="utf-8") as fp:
        json.dump(out, fp, ensure_ascii=False, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    if not quiet:
        print("\n" + "\n".join(lines))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--hand", default=None)
    ap.add_argument("--glove", default="G2")
    a = ap.parse_args()
    if report(a.folder, a.hand, a.glove) is None:
        print("이 폴더의 log.csv 에는 비전 열(vis_*)이 없음")
