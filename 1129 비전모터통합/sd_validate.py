"""
sd_validate.py — 새 양방향 스프링-댐퍼(bilateral_sd.py)의 검증 실험. 혼자(장갑 1개 + 가상 상대) 할 수 있는 것들.

  e1  안정성      K 를 올려 가며 떨림이 시작되는 지점 (벽 밀기 / 힘 툭 빼기)
  e2  강성        설정한 K 가 실제로 얼마의 강성으로 나오는가 (벽을 천천히 밀었다 풀기)
  e3  투명성      스프링이 없을 때 손가락이 얼마나 자유로운가 (따라가는 텐던의 저항, 따라가기 오차)
  e4  저항 전달   상대의 강성이 바뀌면 내가 받는 힘이 달라지는가 (양방향 vs 단방향)
  e6  주파수 응답 움직이는 상대를 내 손가락이 어느 속도까지 따라가는가 (손 힘을 빼고)
  report <폴더>   분석만 다시

모든 실험은 같은 순서로 시작한다: 늘어짐 감기 + 0점(손가락을 편 채 2~3초) → 힘 없이 따라가기 → 시행들.
시행마다 창 맨 위에 할 일이 나오고, 검은 선이 있으면 그 선(목표 굽힘)을 파란 막대로 따라간다. Space/Esc = 정지.
결과: sd_results/<실험>_<시각>/  log.csv, meta.json, summary.md, 그림(png). 비전 성능(속도·끊김·튐·멈춘 구간 흔들림)도 summary 에 같이 나온다.

K 단위는 N / 굽힘 1.0 (전체 범위), B 는 N·s / 굽힘 1.0. 힘은 전부 모터 지령 기준 (손끝 힘은 케이블 마찰만큼 작다).

실행 (비전을 먼저 켜고 O, 길이 지도 run_sd_calib.bat 이 있어야 함):
    python sd_validate.py e1 --K 3 6 10 15 20
    python sd_validate.py e2 --K 3 6 10
    python sd_validate.py e3
    python sd_validate.py e4 --K 8
    python sd_validate.py e6 --K 10
    python sd_validate.py e1 --sim --no-gui          # 하드웨어 없이 흐름만
"""

import argparse
import json
import math
import os
import threading
import time

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import bilateral_sd as sd

HERE = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3})


# ═══════════════════════════════════════════════════════ 실행 틀
def common(p):
    sd.add_ctrl_opts(p)
    p.add_argument("--glove", default="G2", choices=("G1", "G2"))
    p.add_argument("--finger", default="I", choices=("I", "M", "T"))
    p.add_argument("--hand", default="H1")
    p.add_argument("--sim", action="store_true")
    p.add_argument("--no-gui", action="store_true")
    p.add_argument("--f-max", type=float, default=4.0, help="스프링-댐퍼 힘 상한 [N]")
    p.add_argument("--out", default=os.path.join(HERE, "sd_results"))
    p.add_argument("--tau", type=float, default=0.05, help="B = tau × K  (댐퍼를 K 에 비례시킴) [s]")
    p.add_argument("--ready", type=float, default=4.0, help="시행 전 준비 시간 [s]")


class Exp:
    def __init__(self, name, args):
        self.name, self.args = name, args
        keep_K, keep_dur = getattr(args, "K", None), getattr(args, "duration", None)   # 실험 인자는 그대로 두고, 제어기에는 0 으로 시작
        args.pair, args.duration = None, 0.0
        args.K = args.B = 0.0
        args.partner = "clamp:0.3"
        self.outdir = os.path.join(args.out, f"{name}_{time.strftime('%Y%m%d_%H%M%S')}")
        os.makedirs(self.outdir, exist_ok=True)
        self.run = sd.SpringRun(args, log_path=os.path.join(self.outdir, "log.csv"), name=name)
        self.g = self.run.names[0]
        args.K, args.duration = keep_K, keep_dur
        self.meta = dict(experiment=name, start=time.strftime("%Y-%m-%d %H:%M:%S"), sim=bool(args.sim),
                         args={k: v for k, v in vars(args).items() if k not in ("fn",)},
                         map={k: self.run.rig.fingers[self.g].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date", "hyst_flex_deg", "hyst_ext_deg")},
                         constants={k: getattr(sd, k) for k in ("PERIOD", "DEADBAND", "F_RATE", "T_FOLLOW", "T_PAYOUT", "T_TAUT", "VIS_FC", "VIS_SLEW", "LEAD_S")},
                         ctrl=dict(sd.CTRL))
        self.trials = []

    def trial(self, name, cond, msg, seconds, K=None, B=None, spring=True, target=None, monitor=None):
        """한 시행: 준비 시간 → seconds 동안 진행. 반환 False 면 중단(정지)."""
        r = self.run
        r.spring(False)
        r.set_target(None)
        if K is not None:
            r.set_gains(K=K, B=B if B is not None else self.args.tau * K)
        for i in range(int(self.args.ready), 0, -1):
            r.msg = f"[다음: {msg}]  {i}초 뒤 시작"
            if not r.wait(1.0):
                return False
        r.flag = 0
        r.monitors[:] = [monitor] if monitor else []
        r.label(trial=name, cond=cond)
        r.set_target(target)
        r.spring(spring)
        r.event("TRIAL_START")
        t0 = time.perf_counter()
        ok = True
        while time.perf_counter() - t0 < seconds:
            r.msg = f"{msg}   (남은 시간 {seconds - (time.perf_counter() - t0):.0f}초)" + ("   ※ 떨림 감지 → 스프링 끔" if r.flag else "")
            if not r.wait(0.1):
                ok = False
                break
        r.event("TRIAL_END")
        r.label(trial="", cond="")
        r.monitors[:] = []
        r.spring(False)
        r.set_target(None)
        self.trials.append(dict(trial=name, cond=cond, K=r.K[self.g], B=r.B[self.g], flag=int(r.flag)))
        return ok and r.wait(1.0)

    def go(self, protocol, title):
        r = self.run
        done = {}

        def worker():
            try:
                if r.wait_ready():
                    protocol(self)
                    done["ok"] = True
            except Exception:                      # noqa: BLE001
                import traceback
                traceback.print_exc()
            finally:
                r.msg = "끝"
                time.sleep(0.3)
                r.rig.running = False
        r.start()
        th = threading.Thread(target=worker, daemon=True)
        th.start()
        if not self.args.no_gui:
            try:
                sd.gui(r.rig, r.bars, title)
            except Exception as e:                 # noqa: BLE001
                print(f"(창을 띄울 수 없음: {e})")
        try:
            while th.is_alive():
                th.join(timeout=0.2)
        except KeyboardInterrupt:
            r.rig.stop("Ctrl+C")
        r.close()
        self.meta.update(trials=self.trials, estop=r.rig.estop_msg, completed=bool(done.get("ok")), loop_hz=round(r.rig.hz, 1))
        with open(os.path.join(self.outdir, "meta.json"), "w", encoding="utf-8") as fp:
            json.dump(self.meta, fp, ensure_ascii=False, indent=1, default=str)
        print("결과 폴더:", self.outdir)
        return self.outdir


# ═══════════════════════════════════════════════════════ 신호 처리 / 공통 분석
def load(folder):
    d = pd.read_csv(os.path.join(folder, "log.csv"), encoding="utf-8-sig", low_memory=False)
    for c in ("trial", "cond", "event", "phase"):
        d[c] = d[c].fillna("").astype(str)
    with open(os.path.join(folder, "meta.json"), "r", encoding="utf-8") as fp:
        meta = json.load(fp)
    g = [c[:-2] for c in d.columns if c.endswith("_q") and not c.startswith("partner") and "true" not in c][0]
    return d, meta, g


def uniform(t, x, fs=200.0):
    tu = np.arange(t[0], t[-1], 1.0 / fs)
    return tu, np.interp(tu, t, x)


def highpass2(x, fs, fc=3.0):
    a = 1.0 / (1.0 + 2 * math.pi * fc / fs)
    y = np.zeros_like(x)
    z = np.zeros_like(x)
    for i in range(1, len(x)):
        y[i] = a * (y[i - 1] + x[i] - x[i - 1])
        z[i] = a * (z[i - 1] + y[i] - y[i - 1])
    return z


def sine_fit(t, x, f):
    w = 2 * math.pi * f
    M = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t)])
    s, c, o = np.linalg.lstsq(M, x, rcond=None)[0]
    return math.hypot(s, c), math.atan2(c, s), o


def md_table(df, fmt="{:.3g}"):
    cols = list(df.columns)
    out = ["| " + " | ".join(cols) + " |", "| " + " | ".join("---" for _ in cols) + " |"]
    for _, r in df.iterrows():
        out.append("| " + " | ".join(("" if (isinstance(v, float) and v != v) else fmt.format(v)) if isinstance(v, (float, np.floating)) else str(v)
                                    for v in (r[c] for c in cols)) + " |")
    return "\n".join(out)


def vision_stats(d, g, meta):
    """비전 성능: 사용 가능 비율, 갱신 속도, 끊김, 튐, 멈춘 구간 흔들림."""
    r = d[d["phase"] == "run"]
    if len(r) < 100:
        return "(기록이 너무 짧음)", {}
    t = r["unix_time_s"].to_numpy()
    v = r[f"{g}_vision_deg"].to_numpy(float)
    ch = np.concatenate([[False], np.diff(v) != 0]) & np.isfinite(v)
    iv = np.diff(t[ch])
    iv = iv[(iv > 0) & (iv < 2)]
    q = r[f"{g}_q"].to_numpy(float)
    qd = r[f"{g}_qd"].to_numpy(float)
    dq = np.abs(np.diff(q))
    full = (meta.get("map") or {}).get("q_full_deg") or float("nan")
    still = (np.abs(qd) < 0.03) & (r[f"{g}_vision_ok"].to_numpy() == 1)
    sds, start = [], None
    for i, s_ in enumerate(still):
        if s_ and start is None:
            start = i
        if (not s_ or i == len(still) - 1) and start is not None:
            if t[i - 1] - t[start] >= 0.6:
                seg = q[start:i]
                sds.append(float(np.std(seg - np.polyval(np.polyfit(np.arange(len(seg)), seg, 1), np.arange(len(seg))))))
            start = None
    out = dict(ok_share=float(r[f"{g}_vision_ok"].mean()), mismatch_share=float(r[f"{g}_mismatch"].mean()),
               update_hz=float(1 / np.median(iv)) if iv.size else float("nan"),
               interval_p95_ms=float(np.percentile(iv, 95) * 1e3) if iv.size else float("nan"),
               gaps_over_100ms=int((iv > 0.1).sum()), q_steps_over_0p05=int((dq > 0.05).sum()), q_step_max=float(dq.max()),
               still_noise_q=float(np.median(sds)) if sds else float("nan"), still_segments=len(sds),
               loop_hz=float(1 / r["dt"].median()), loop_dt_p95_ms=float(r["dt"].quantile(0.95) * 1e3))
    txt = (f"- 제어 주기 {out['loop_hz']:.0f} Hz (95% {out['loop_dt_p95_ms']:.0f} ms 이내)\n"
           f"- 비전 사용 가능 {out['ok_share'] * 100:.1f}%,  비전이 틀렸다고 보고 힘을 내린 시간 {out['mismatch_share'] * 100:.1f}%\n"
           f"- 비전 갱신 {out['update_hz']:.0f} Hz (간격 95% {out['interval_p95_ms']:.0f} ms, 100 ms 넘게 끊긴 횟수 {out['gaps_over_100ms']})\n"
           f"- 굽힘 값이 한 틱에 0.05 넘게 뛴 횟수 {out['q_steps_over_0p05']} (최대 {out['q_step_max']:.3f})\n"
           f"- 멈춘 구간({out['still_segments']}개)의 굽힘 흔들림(표준편차): {out['still_noise_q']:.4f}"
           + (f" = {out['still_noise_q'] * full:.2f}°" if full == full else ""))
    return txt, out


def write_summary(folder, title, blocks, data):
    d, meta, g = load(folder)
    vt, vd = vision_stats(d, g, meta)
    lines = [f"# {title}", "", f"폴더 {os.path.basename(folder)} · 시작 {meta.get('start')} · {'가상 모델(--sim)' if meta.get('sim') else '실제 장갑'}"
             + ("" if meta.get("completed") else "  · **끝까지 진행되지 않음**") + (f"  · 정지: {meta['estop']}" if meta.get("estop") else ""), ""]
    for head, body in blocks:
        lines += [f"## {head}", "", md_table(body) if isinstance(body, pd.DataFrame) else str(body), ""]
    lines += ["## 비전·제어 주기", "", vt, ""]
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    with open(os.path.join(folder, "summary.json"), "w", encoding="utf-8") as fp:
        json.dump(dict(result=data, vision=vd), fp, ensure_ascii=False, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    print("\n" + "\n".join(lines))


def trials_of(d):
    return [t for t in dict.fromkeys(d["trial"]) if t]


# ═══════════════════════════════════════════════════════ E1 안정성
def hf_monitor(thr, stats, g, fc=3.0, hold=0.25, warm=1.0, osc=0, osc_win=1.0):
    """내 굽힘 q 의 3 Hz 이상 성분 크기를 재고, thr 을 hold 초 넘으면 스프링을 끈다 (thr=None 이면 재기만).
    osc > 0 이면 거기에 더해, 최근 osc_win 초 안에 그 성분이 thr 을 넘는 크기로 osc 번 이상 방향을 바꿨을 때만 끈다.
    (2026-11-30 P1: 가만히 있던 손가락이 한 번 움직이기만 해도 '불안정'으로 잡혔다 — 한 번의 빠른 움직임과 진동을 가르기 위함)"""
    st = dict(x=None, y1=0.0, y2=0.0, ms=0.0, over=0.0, t=0.0, sgn=0, flips=[])
    stats.update(sum=0.0, n=0, peak=0.0)

    def mon(run, dt):
        q = run.rig.fingers[g].est.q
        if st["x"] is None:
            st["x"] = q
        k = 1.0 / (1.0 + 2 * math.pi * fc * dt)
        y1 = k * (st["y1"] + q - st["x"])
        y2 = k * (st["y2"] + y1 - st["y1"])
        st.update(x=q, y1=y1, y2=y2)
        st["ms"] += (y2 * y2 - st["ms"]) * min(1.0, dt / 0.3)
        st["t"] += dt
        if st["t"] < warm:
            return
        rms = math.sqrt(st["ms"])
        stats["sum"] += y2 * y2
        stats["n"] += 1
        stats["peak"] = max(stats["peak"], rms)
        if thr is None or run.flag:
            return
        st["over"] = st["over"] + dt if rms > thr else 0.0
        if osc:
            sg = 1 if y2 > thr else (-1 if y2 < -thr else 0)
            if sg and sg != st["sgn"]:
                if st["sgn"]:
                    st["flips"].append(st["t"])
                st["sgn"] = sg
            st["flips"] = [x for x in st["flips"] if st["t"] - x <= osc_win]
            stats["flips"] = max(stats.get("flips", 0), len(st["flips"]))
            if len(st["flips"]) < osc:
                return
        if st["over"] >= hold:
            run.flag = 1
            run.event("UNSTABLE_STOP")
            run.spring(False)
    return mon


E1_MSG = {"clamp": "벽(빨간 막대)을 넘겨 굽히는 쪽으로 밀었다 풀기를 반복", "release": "크게 굽혀 버티다가 손가락 힘을 '툭' 빼기 (3~4번)"}


def e1(args):
    ex = Exp("e1_stability", args)

    def protocol(ex):
        ex.meta["thr"] = {}
        for cond in args.conditions:
            ex.run.set_partner(f"clamp:{args.wall}")
            stats = {}
            Kb = min(args.K)
            if not ex.trial(f"{cond}_BASE", cond, f"[기준] {E1_MSG[cond]}  K {Kb:g}", args.duration, K=Kb, monitor=hf_monitor(None, stats, ex.g)):
                return
            floor = math.sqrt(stats["sum"] / stats["n"]) if stats.get("n") else 0.0
            thr = max(args.thr_min, args.thr_mult * floor)
            ex.meta["thr"][cond] = dict(floor=floor, thr=thr)
            print(f"[{cond}] 바닥값 {floor:.4f} → 기준값 {thr:.4f}")
            stop_at = math.inf
            for K in sorted(args.K):
                if K > stop_at:
                    print(f"[{cond}] K {K:g} 건너뜀 (더 작은 K 에서 불안정)")
                    continue
                if not ex.trial(f"{cond}_K{K:g}", cond, f"{E1_MSG[cond]}  K {K:g}", args.duration, K=K, monitor=hf_monitor(thr, {}, ex.g)):
                    return
                if ex.trials[-1]["flag"]:
                    stop_at = K
    report_e1(ex.go(protocol, "E1 안정성"))


def report_e1(folder):
    d, meta, g = load(folder)
    rows = []
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8))
    for tr in trials_of(d):
        r = d[d["trial"] == tr]
        if len(r) < 100:
            continue
        t, q, F = r["t"].to_numpy(), r[f"{g}_q"].to_numpy(float), r[f"{g}_F"].to_numpy(float)
        tu, qu = uniform(t, q)
        _, Fu = uniform(t, F)
        hq, hF = highpass2(qu, 200.0)[200:], highpass2(Fu, 200.0)[200:]
        X = np.abs(np.fft.rfft((qu - qu.mean()) * np.hanning(len(qu))))
        fr = np.fft.rfftfreq(len(qu), 1 / 200.0)
        m = fr >= 2.0
        cond = r["cond"].iloc[0]
        thr = (meta.get("thr", {}).get(cond) or {}).get("thr", float("nan"))
        rows.append(dict(trial=tr, cond=cond, K=float(r[f"{g}_K"].iloc[-1]), B=float(r[f"{g}_B"].iloc[-1]),
                         stable="N" if (r["flag"] == 1).any() else "Y", hf_q_rms=float(np.sqrt(np.mean(hq ** 2))), threshold=thr,
                         hf_F_rms_N=float(np.sqrt(np.mean(hF ** 2))), peak_hz=float(fr[m][np.argmax(X[m])]) if m.any() else float("nan"),
                         F_abs_max_N=float(np.abs(F).max()), saturated_share=float((np.abs(F) >= meta["args"]["f_max"] - 0.01).mean()),
                         q_range=float(q.max() - q.min())))
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "e1_trials.csv"), index=False)
    run = res[~res["trial"].str.endswith("_BASE")] if len(res) else res
    for cond, mk in (("clamp", "o-"), ("release", "s--")):
        r = run[run["cond"] == cond].sort_values("K") if len(run) else run
        if len(r):
            axes[0].plot(r["K"], r["hf_q_rms"], mk, label=cond)
            axes[1].plot(r["K"], r["hf_F_rms_N"], mk, label=cond)
            bad = r[r["stable"] == "N"]
            axes[0].plot(bad["K"], bad["hf_q_rms"], "rx", ms=12)
            if r["threshold"].notna().any():
                axes[0].axhline(r["threshold"].iloc[0], color="k", ls=":", lw=0.8)
    axes[0].set_xlabel("K [N per unit bend]"); axes[0].set_ylabel("bend vibration (>3 Hz rms)"); axes[0].set_title("E1: vibration vs K (x = stopped as unstable)"); axes[0].legend()
    axes[1].set_xlabel("K [N per unit bend]"); axes[1].set_ylabel("force vibration (>3 Hz rms) [N]"); axes[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(folder, "e1_stability.png"), dpi=130); plt.close(fig)
    blocks = [("시행별", res.round(4) if len(res) else "(시행 없음)")]
    if len(run):
        ok = run[run["stable"] == "Y"].groupby("cond")["K"].max().rename("K_max_stable").reset_index()
        blocks.append(("조건별 최대 안정 K", ok))
    blocks.append(("읽는 법", "hf_q_rms = 내 굽힘의 3 Hz 이상 성분 크기. 기준값(기준 시행 바닥값 × 배수)을 0.25 s 넘으면 불안정으로 보고 스프링을 끔. "
                             "saturated_share 가 크면 힘 상한(--f-max)에 걸려 있던 것 → 그 K 에서는 스프링이 아니라 일정한 힘에 가깝다. "
                             "K 를 굽힘 1.0 당 N 으로 정의했으므로 K 10 = 굽힘 차이 10% 에 1 N."))
    write_summary(folder, "E1 안정성", blocks, dict(trials=rows))


# ═══════════════════════════════════════════════════════ E2 강성
def triangle(lo, hi, period):
    def f(t):
        ph = (t % period) / period
        return lo + (hi - lo) * (2 * ph if ph < 0.5 else 2 * (1 - ph))
    return f


def e2(args):
    ex = Exp("e2_stiffness", args)

    def protocol(ex):
        ex.run.set_partner(f"clamp:{args.wall}")
        per = 1.0 / args.freq
        for K in args.K:
            if not ex.trial(f"K{K:g}", "clamp", f"검은 선을 천천히 따라가세요  K {K:g}", per * args.cycles, K=K, B=0.0 if args.no_damping else None,
                            target=triangle(args.c_lo, args.c_hi, per)):
                return
    report_e2(ex.go(protocol, "E2 강성"))


def report_e2(folder):
    d, meta, g = load(folder)
    rows = []
    trs = trials_of(d)
    fig, axes = plt.subplots(1, max(1, len(trs)), figsize=(4.2 * max(1, len(trs)), 3.8), squeeze=False)
    for ax, tr in zip(axes[0], trs):
        r = d[(d["trial"] == tr) & (d["level"] > 0.98)]
        if len(r) < 100:
            continue
        K = float(r[f"{g}_K"].iloc[-1])
        dq = (r["partner_q"] - r[f"{g}_q"]).to_numpy(float)                 # + → 내가 덜 굽음 → 굽힘 쪽 힘
        F = r[f"{g}_F"].to_numpy(float)
        net = (r[f"{g}_flex_N"] - r[f"{g}_ext_N"]).to_numpy(float)          # 실제 적용된 지령의 차 (따라가는 텐던 지령 포함)
        fmax = meta["args"]["f_max"]
        m = (np.abs(dq) > sd.DEADBAND + 0.01) & (np.abs(F) < fmax - 0.05)
        kF = float(np.polyfit(dq[m], F[m], 1)[0]) if m.sum() > 30 else float("nan")
        kN = float(np.polyfit(dq[m], net[m], 1)[0]) if m.sum() > 30 else float("nan")
        res = net[m] - np.polyval(np.polyfit(dq[m], net[m], 1), dq[m]) if m.sum() > 30 else np.array([np.nan])
        rows.append(dict(K_set=K, slope_F=kF, ratio_F=kF / K if K else float("nan"), slope_applied=kN, ratio_applied=kN / K if K else float("nan"),
                         applied_scatter_N=float(np.nanstd(res)), dq_range=float(dq.max() - dq.min()), F_abs_max_N=float(np.abs(F).max()),
                         track_rmse=float(np.sqrt(np.nanmean((r[f"{g}_q"] - r["ref"]) ** 2))),
                         both_tendons_over_0p5N=float(((r[f"{g}_flex_N"] > 0.5) & (r[f"{g}_ext_N"] > 0.5)).mean())))
        ax.plot(dq, net, ".", ms=1.5, color="0.6", label="applied (flex − ext)")
        ax.plot(dq, F, ".", ms=1.5, color="tab:blue", label="spring-damper command")
        xs = np.linspace(dq.min(), dq.max(), 20)
        ax.plot(xs, K * (xs - np.clip(xs, -sd.DEADBAND, sd.DEADBAND)), "k--", lw=1, label=f"set K = {K:g}")
        ax.set_title(f"E2  K={K:g}  slope {kF:.1f} / applied {kN:.1f}"); ax.set_xlabel("partner bend − my bend"); ax.set_ylabel("force [N] (+ = flexion side)"); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(folder, "e2_stiffness.png"), dpi=130); plt.close(fig)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "e2_results.csv"), index=False)
    write_summary(folder, "E2 강성", [("K 별", res.round(3) if len(res) else "(시행 없음)"),
                  ("읽는 법", "slope_F = 스프링-댐퍼 지령이 굽힘 차이에 대해 낸 기울기 (설정 K 와 같아야 함). slope_applied = 두 텐던에 실제로 적용된 지령의 차 "
                              "(힘이 없는 텐던이 길이를 따라가며 낸 지령까지 포함) → 손가락이 받는 순 지령. applied_scatter 는 그 직선에서 벗어난 정도. "
                              "힘은 모터 지령 기준이라 손끝 힘은 케이블 마찰(기동 1.4~1.7 N)만큼 다르다. 힘 상한에 걸린 구간과 차이 0.03 안쪽은 기울기 계산에서 뺌.")],
                  dict(rows=rows))


# ═══════════════════════════════════════════════════════ E3 투명성
def sine(mid, amp, f, lead=1.5):
    return lambda t: mid + min(1.0, t / lead) * amp * math.sin(2 * math.pi * f * t)


def e3(args):
    ex = Exp("e3_transparency", args)

    def protocol(ex):
        for cond in args.conds:
            for fr in args.freqs:
                dur = args.cycles / fr + 1.5
                if cond == "off":
                    ok = ex.trial(f"off_f{fr:g}", "off", f"스프링 없음: 검은 선을 따라가세요 ({fr:g} Hz)", dur, K=0.0, B=0.0, spring=False,
                                  target=sine(args.mid, args.amp, fr))
                else:
                    ex.run.set_partner("free")
                    ok = ex.trial(f"free_f{fr:g}", "free", f"자유로운 상대와 연결: 검은 선을 따라가세요 ({fr:g} Hz)", dur, K=args.K,
                                  target=sine(args.mid, args.amp, fr))
                if not ok:
                    return
    report_e3(ex.go(protocol, "E3 투명성"))


def report_e3(folder):
    d, meta, g = load(folder)
    rows = []
    for tr in trials_of(d):
        r = d[d["trial"] == tr]
        r = r[r["t"] >= r["t"].iloc[0] + 1.5]
        if len(r) < 100:
            continue
        cond, fr = tr.split("_f")
        qd = r[f"{g}_qd"].to_numpy(float)
        fN, eN = r[f"{g}_flex_N"].to_numpy(float), r[f"{g}_ext_N"].to_numpy(float)
        resist = np.where(qd > 0.05, eN, np.where(qd < -0.05, fN, np.nan))       # 움직임을 막는 쪽 텐던의 지령 (+ = 당김)
        # 따라가기 오차는 '풀어 주는 방향(pay)'일 때만 의미가 있다. 감는 방향(take)의 목표는 '가장 많이 감긴 길이'라서
        # 텐던이 팽팽해지면 거기까지 못 가는 게 정상이다 (그때는 팽팽한지 = taut 비율로 본다).
        pf, pe = (r[f"{g}_flex_mode"] == "pay").to_numpy(), (r[f"{g}_ext_mode"] == "pay").to_numpy()
        ef = (r[f"{g}_flex_tgt_deg"] - r[f"{g}_flex_deg"]).to_numpy(float)[pf]
        ee = (r[f"{g}_ext_tgt_deg"] - r[f"{g}_ext_deg"]).to_numpy(float)[pe]
        ef = ef if len(ef) else np.array([np.nan])
        ee = ee if len(ee) else np.array([np.nan])
        blocked_f = float(np.mean(ef > 60)) if np.isfinite(ef).any() else float("nan")     # 풀어 줘야 하는데 60° 넘게 덜 풀린 시간 = 손가락을 막고 있던 시간
        blocked_e = float(np.mean(ee > 60)) if np.isfinite(ee).any() else float("nan")
        row = dict(cond=cond, freq_hz=float(fr), resist_mean_N=float(np.nanmean(np.clip(resist, 0, None))),
                   resist_p95_N=float(np.nanpercentile(np.clip(resist, 0, None), 95)) if np.isfinite(resist).any() else float("nan"),
                   resisting_tendon_paying_out_share=float(np.nanmean(resist < -0.05)),
                   payout_err_flex_rms_deg=float(np.sqrt(np.nanmean(ef ** 2))), payout_err_ext_rms_deg=float(np.sqrt(np.nanmean(ee ** 2))),
                   payout_late_flex_share=blocked_f, payout_late_ext_share=blocked_e,
                   resist_over_0p5N_share=float(np.nanmean(np.where(np.isfinite(resist), resist > 0.5, np.nan))),
                   track_rmse=float(np.sqrt(np.nanmean((r[f"{g}_q"] - r["ref"]) ** 2))), q_amp=float((r[f"{g}_q"].quantile(.98) - r[f"{g}_q"].quantile(.02)) / 2),
                   F_abs_mean_N=float(r[f"{g}_F"].abs().mean()))
        if cond == "free":
            tu, qu = uniform(r["t"].to_numpy(), r[f"{g}_q"].to_numpy(float))
            _, pu = uniform(r["t"].to_numpy(), r["partner_q"].to_numpy(float))
            A, pa, _ = sine_fit(tu, qu, float(fr)); Ap, pp, _ = sine_fit(tu, pu, float(fr))
            row.update(partner_amp_ratio=Ap / A if A > 0 else float("nan"), partner_lag_deg=math.degrees((pa - pp + math.pi) % (2 * math.pi) - math.pi))
        rows.append(row)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "e3_results.csv"), index=False)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for cond, mk in (("off", "o-"), ("free", "s--")):
        r = res[res["cond"] == cond].sort_values("freq_hz") if len(res) else res
        if len(r):
            ax[0].plot(r["freq_hz"], r["resist_mean_N"], mk, label=f"{cond} mean"); ax[0].plot(r["freq_hz"], r["resist_p95_N"], mk, alpha=0.4, label=f"{cond} p95")
            ax[1].plot(r["freq_hz"], r["payout_err_flex_rms_deg"], mk, label=f"{cond} FLEX"); ax[1].plot(r["freq_hz"], r["payout_err_ext_rms_deg"], mk, alpha=0.5, label=f"{cond} EXT")
    ax[0].set_xlabel("movement frequency [Hz]"); ax[0].set_ylabel("command on the resisting tendon [N]"); ax[0].set_title("E3 residual resistance"); ax[0].legend(fontsize=7)
    ax[1].set_xlabel("movement frequency [Hz]"); ax[1].set_ylabel("pay-out error rms [deg]"); ax[1].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(folder, "e3_transparency.png"), dpi=130); plt.close(fig)
    write_summary(folder, "E3 투명성", [("조건·속도별", res.round(3) if len(res) else "(시행 없음)"),
                  ("읽는 법", "resist = 움직임을 막는 쪽 텐던(굽힐 때 EXT, 펼 때 FLEX)에 걸린 당기는 지령. 0 에 가까울수록 자유롭다 (풀어 주는 중이면 0 으로 셈). "
                              "resisting_tendon_paying_out_share = 그 텐던이 풀기 지령을 받던 시간 비율. resist_over_0p5N_share = 그 텐던이 0.5 N 넘게 당기던 시간 비율. "
                              "payout_err = 풀어 줘야 하는 텐던의 스풀이 목표 길이에서 벗어난 정도, payout_late = 60° 넘게 덜 풀려 있던 시간 비율 (손가락을 막는 쪽). "
                              "free 조건의 partner_amp_ratio 는 가상 상대가 내 움직임을 따라온 비율.")], dict(rows=rows))


# ═══════════════════════════════════════════════════════ E4 저항 전달
def hold_cycle(lo, hi, up=2.0, hold=2.0, down=2.0, rest=1.5):
    per = up + hold + down + rest

    def f(t):
        t = t % per
        if t < up:
            return lo + (hi - lo) * t / up
        t -= up
        if t < hold:
            return hi
        t -= hold
        if t < down:
            return hi - (hi - lo) * t / down
        return lo
    return f, per, up, hold


def e4(args):
    ex = Exp("e4_resistance", args)
    func, per, up, hold = hold_cycle(args.c_lo, args.c_hi)
    ex.meta["cycle"] = dict(period=per, up=up, hold=hold)

    def protocol(ex):
        for item in args.loads:
            name, val = item.split("=")
            for mode in args.modes:
                ex.run.set_partner(f"clamp:{args.c_lo}" if val == "inf" else f"spring:{float(val)}:{args.c_lo}")
                ex.run.partner_gain = None if mode == "bi" else args.K
                Kme = args.K if mode == "bi" else 0.0
                if not ex.trial(f"{name}_{mode}", val, f"상대 '{name}' / {'양방향' if mode == 'bi' else '단방향(나는 힘을 안 받음)'}: 검은 선을 따라가세요",
                                per * args.reps, K=Kme, B=None if mode == "bi" else 0.0, target=func):
                    ex.run.partner_gain = None
                    return
                ex.run.partner_gain = None
    report_e4(ex.go(protocol, "E4 저항 전달"))


def report_e4(folder):
    d, meta, g = load(folder)
    cy = meta.get("cycle", dict(period=7.5, up=2.0, hold=2.0))
    rows = []
    for tr in trials_of(d):
        r = d[d["trial"] == tr]
        t = (r["t"] - r["t"].iloc[0]).to_numpy()
        ph = t % cy["period"]
        hold = (ph > cy["up"] + 0.3 * cy["hold"]) & (ph < cy["up"] + cy["hold"])
        rep = (t // cy["period"]).astype(int)
        name, mode = tr.rsplit("_", 1)
        for k in np.unique(rep[hold]):
            m = hold & (rep == k)
            if m.sum() < 10:
                continue
            rows.append(dict(load=name, stiffness=r["cond"].iloc[0], mode=mode, rep=int(k) + 1,
                             F_felt_N=float(-r[f"{g}_F"].to_numpy(float)[m].mean()),            # + = 펴는 쪽으로 되당김 (저항)
                             ext_cmd_N=float(r[f"{g}_ext_N"].to_numpy(float)[m].mean()),
                             my_q=float(r[f"{g}_q"].to_numpy(float)[m].mean()), partner_q=float(r["partner_q"].to_numpy(float)[m].mean())))
    per = pd.DataFrame(rows)
    per.to_csv(os.path.join(folder, "e4_per_rep.csv"), index=False)
    if per.empty:
        write_summary(folder, "E4 저항 전달", [("결과", "(시행 없음)")], {})
        return
    agg = per.groupby(["load", "stiffness", "mode"], sort=False).agg(F_felt_N=("F_felt_N", "mean"), sd=("F_felt_N", "std"), my_q=("my_q", "mean"),
                                                                       partner_q=("partner_q", "mean"), n=("rep", "count")).reset_index()
    loads = list(dict.fromkeys(agg["load"]))
    x = np.arange(len(loads))
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for i, (mode, col, lab) in enumerate((("bi", "#1565c0", "bilateral"), ("uni", "#9e9e9e", "unilateral"))):
        r = agg[agg["mode"] == mode].set_index("load").reindex(loads)
        if r["F_felt_N"].notna().any():
            ax[0].bar(x + (i - 0.5) * 0.38, r["F_felt_N"], 0.38, yerr=r["sd"], capsize=3, color=col, label=lab)
            ax[1].plot(x, r["partner_q"], "o-", color=col, label=lab)
    ax[0].set_xticks(x, loads); ax[0].set_ylabel("resisting force in hold [N]"); ax[0].set_title("E4 force felt vs partner stiffness"); ax[0].legend()
    ax[1].set_xticks(x, loads); ax[1].set_ylabel("partner bend in hold"); ax[1].axhline(meta["args"]["c_hi"], color="k", ls=":", lw=1); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(folder, "e4_resistance.png"), dpi=130); plt.close(fig)
    write_summary(folder, "E4 저항 전달", [("상대·모드별 (유지 구간 평균)", agg.round(3)),
                  ("읽는 법", "양방향이면 상대가 단단할수록 상대는 덜 끌려오고(partner_q 작아짐) 내가 받는 저항(F_felt)이 커져야 한다. "
                              "단방향은 나는 힘을 안 받으므로 F_felt 가 0 근처로 평평해야 한다. 상대 강성 단위는 N / 굽힘 1.0.")], dict(per_rep=rows))


# ═══════════════════════════════════════════════════════ E6 주파수 응답
def e6(args):
    ex = Exp("e6_frequency", args)

    def protocol(ex):
        for fr in args.freqs:
            ex.run.set_partner(f"sine:{args.mid}:{args.amp}:{fr}")
            dur = max(args.cycles / fr, args.min_time) + 2.0
            if not ex.trial(f"f{fr:g}", "sine", f"손 힘을 빼세요 — 상대가 {fr:g} Hz 로 움직입니다", dur, K=args.K):
                return
    report_e6(ex.go(protocol, "E6 주파수 응답"))


def report_e6(folder):
    d, meta, g = load(folder)
    rows = []
    for tr in trials_of(d):
        r = d[d["trial"] == tr]
        r = r[r["t"] >= r["t"].iloc[0] + 2.5]
        if len(r) < 150:
            continue
        fr = float(tr[1:])
        tu, qu = uniform(r["t"].to_numpy(), r[f"{g}_q"].to_numpy(float))
        _, pu = uniform(r["t"].to_numpy(), r["partner_q"].to_numpy(float))
        A, pa, _ = sine_fit(tu, qu, fr); Ap, pp, _ = sine_fit(tu, pu, fr)
        rows.append(dict(freq_hz=fr, partner_amp=Ap, my_amp=A, gain=A / Ap if Ap > 0 else float("nan"),
                         gain_db=20 * math.log10(A / Ap) if A > 0 and Ap > 0 else float("nan"),
                         phase_deg=math.degrees((pa - pp + math.pi) % (2 * math.pi) - math.pi),
                         F_abs_max_N=float(r[f"{g}_F"].abs().max()), saturated_share=float((r[f"{g}_F"].abs() >= meta["args"]["f_max"] - 0.01).mean())))
    res = pd.DataFrame(rows).sort_values("freq_hz") if rows else pd.DataFrame()
    res.to_csv(os.path.join(folder, "e6_results.csv"), index=False)
    bw = float("nan")
    if len(res) >= 2:
        gdb, f = res["gain_db"].to_numpy(), res["freq_hz"].to_numpy()
        ref = gdb[0]
        below = np.where(gdb < ref - 3)[0]
        if len(below) and below[0] > 0:
            i = below[0]
            bw = float(np.interp(ref - 3, [gdb[i], gdb[i - 1]], [f[i], f[i - 1]]))
        fig, ax = plt.subplots(2, 1, figsize=(5.4, 5.2), sharex=True)
        ax[0].semilogx(f, gdb, "o-"); ax[0].axhline(ref - 3, color="k", ls=":", lw=1); ax[0].set_ylabel("gain my/partner [dB]"); ax[0].set_title(f"E6 (K={meta['args']['K']:g})  −3 dB from lowest freq ≈ {bw:.2f} Hz")
        ax[1].semilogx(f, res["phase_deg"], "o-"); ax[1].set_ylabel("phase [deg]"); ax[1].set_xlabel("frequency [Hz]")
        fig.tight_layout(); fig.savefig(os.path.join(folder, "e6_bode.png"), dpi=130); plt.close(fig)
    write_summary(folder, "E6 주파수 응답", [("주파수별", res.round(3) if len(res) else "(시행 없음)"),
                  ("대역폭", f"가장 낮은 주파수의 이득에서 3 dB 떨어지는 주파수 ≈ {bw:.2f} Hz"),
                  ("읽는 법", "gain = 내 손가락 진폭 ÷ 상대 진폭. 손가락을 움직이려면 스프링 힘이 기동 마찰(1.4~1.7 N)을 넘어야 하므로, "
                              "K × 진폭이 그보다 작으면 낮은 주파수에서도 gain 이 1 보다 훨씬 작다. saturated_share 가 크면 힘 상한에 걸린 것.")],
                  dict(rows=rows, bandwidth_hz=bw))


# ═══════════════════════════════════════════════════════ E7 지각 역치
E7_KEYS = {"Up": "flex", "f": "flex", "F": "flex", "Down": "ext", "e": "ext", "E": "ext", "n": "none", "N": "none", "0": "none"}


def e7(args):
    """가상 상대가 조금 움직였을 때 착용자가 느끼는가 (치료사가 환자의 2~3° 움직임을 느껴야 한다는 요구).
    착용자는 눈을 가리고 소음을 듣고 힘을 뺀다. 화면과 키보드는 실험자만 본다.
    한 시행: 무작위 대기 → 상대가 ramp 초에 걸쳐 정해진 각도만큼 움직임 → hold 초 유지 → 돌아옴 → 실험자가 '느꼈나요? 어느 쪽?' 을 묻고 답을 누른다.
       ↑ 또는 F = 굽힘 쪽으로 느낌,  ↓ 또는 E = 펴는 쪽으로 느낌,  N 또는 0 = 못 느낌"""
    import queue
    import random
    if args.deadband is not None:
        sd.DEADBAND = args.deadband                       # 불감대를 바꿔서 해 볼 때 (기록의 constants 에 남는다)
    ex = Exp("e7_perception", args)
    keys = queue.Queue()
    ex.run.rig.on_key = lambda k: keys.put(k)
    full = ex.run.rig.fingers[ex.g].map.get("q_full_deg") or 150.0
    answers = []
    ex.meta["answers"], ex.meta["q_full_deg"] = answers, full

    def protocol(ex):
        r = ex.run
        r.set_partner(f"clamp:{args.base}")
        r.set_gains(K=args.K, B=args.tau * args.K)
        order = [(sgn, deg) for deg in args.degs for sgn in (+1, -1) for _ in range(args.reps)]
        random.shuffle(order)
        r.spring(True)
        r.msg = "착용자: 눈을 가리고 힘을 빼세요.  잠시 뒤 시작합니다"
        if not r.wait(6.0):
            return
        for i, (sgn, deg) in enumerate(order):
            name = f"t{i + 1:03d}_{'flex' if sgn > 0 else 'ext'}_{deg:g}"
            r.label(trial=name, cond="flex" if sgn > 0 else "ext")
            r.msg = f"[{i + 1}/{len(order)}]  대기 중 (착용자는 힘을 뺀 채로)"
            if not r.wait(random.uniform(args.wait_min, args.wait_max)):
                return
            dq = sgn * deg / full
            pt = r.partner
            with r.rig.lock:
                pt.rate, pt.goal = max(abs(dq) / args.ramp, 1e-6), args.base + dq
            r.event("STIM_ON")
            if not r.wait(args.ramp + args.hold):
                return
            with r.rig.lock:
                pt.goal = args.base
            r.event("STIM_OFF")
            if not r.wait(args.ramp + 0.3):
                return
            while not keys.empty():
                keys.get_nowait()
            ans = None
            if args.sim:                                    # 흐름 확인용: 힘 지령이 0.5 N 넘게 바뀔 만한 자극만 맞게 '느낌'
                felt = args.K * max(0.0, abs(dq) - sd.DEADBAND) > 0.5
                ans = ("flex" if sgn > 0 else "ext") if felt else "none"
            t_end = time.perf_counter() + 60.0
            while ans is None and time.perf_counter() < t_end:
                r.msg = f"[{i + 1}/{len(order)}]  실험자: 답을 누르세요   ↑/F = 굽힘 쪽으로 느낌    ↓/E = 펴는 쪽으로 느낌    N/0 = 못 느낌"
                if r.rig.estop or not r.rig.running:
                    return
                try:
                    ans = E7_KEYS.get(keys.get(timeout=0.05))
                except queue.Empty:
                    pass
            answers.append(dict(index=i + 1, trial=name, direction="flex" if sgn > 0 else "ext", deg=deg, dq=dq, answer=ans or ""))
            ex.trials.append(dict(trial=name, cond="flex" if sgn > 0 else "ext", K=args.K, B=args.tau * args.K, flag=0))
            r.label(trial="", cond="")
    report_e7(ex.go(protocol, "E7 지각 역치  (화면·키보드는 실험자만)"))


def thr75(x, p, level=0.75):
    """감지율이 level 을 처음 넘는 변위 (이웃 두 점 사이 직선 보간). 넘지 않으면 nan."""
    for i in range(1, len(x)):
        if p[i] >= level > p[i - 1]:
            return float(x[i - 1] + (level - p[i - 1]) * (x[i] - x[i - 1]) / (p[i] - p[i - 1]))
    return float(x[0]) if len(x) and p[0] >= level else float("nan")


def report_e7(folder):
    d, meta, g = load(folder)
    ans = pd.DataFrame(meta.get("answers") or [])
    if ans.empty:
        return write_summary(folder, "E7 지각 역치", [("결과", "(답 기록 없음)")], {})
    # 자극 동안 결합력 지령이 얼마나 바뀌었나, 손가락이 실제로 움직였나
    dF, dQ = [], []
    for tr in ans["trial"]:
        r = d[d["trial"] == tr]
        on, off = r.index[r["event"] == "STIM_ON"], r.index[r["event"] == "STIM_OFF"]
        if len(on) and len(off):
            pre, hold = d.loc[on[0] - 30:on[0]], d.loc[off[0] - 60:off[0]]
            dF.append(float(hold[f"{g}_F"].mean() - pre[f"{g}_F"].mean()))
            dQ.append(float(hold[f"{g}_q"].mean() - pre[f"{g}_q"].mean()))
        else:
            dF.append(float("nan")); dQ.append(float("nan"))
    ans["dF_cmd_N"], ans["dq_finger"] = dF, dQ
    ans["felt"] = (ans["answer"].isin(["flex", "ext"])).astype(int)
    ans["dir_correct"] = (ans["answer"] == ans["direction"]).astype(int)
    ans.to_csv(os.path.join(folder, "e7_answers.csv"), index=False)
    full = meta.get("q_full_deg") or float("nan")
    rows = []
    for (deg, dr), x in ans.groupby(["deg", "direction"]):
        rows.append(dict(deg=deg, direction=dr, n=len(x), felt_rate=float(x["felt"].mean()), direction_correct_rate=float(x["dir_correct"].mean()),
                         dF_cmd_abs_N=float(x["dF_cmd_N"].abs().mean()), finger_moved_deg=float(x["dq_finger"].abs().mean() * full)))
    res = pd.DataFrame(rows).sort_values(["direction", "deg"])
    pooled = ans.groupby("deg").agg(n=("felt", "count"), felt_rate=("felt", "mean"), direction_correct_rate=("dir_correct", "mean"),
                                    dF_cmd_abs_N=("dF_cmd_N", lambda v: float(np.abs(v).mean()))).reset_index()
    fa = float(pooled.loc[pooled["deg"] == 0, "felt_rate"].iloc[0]) if (pooled["deg"] == 0).any() else float("nan")
    st = pooled[pooled["deg"] > 0].sort_values("deg")
    thr = dict(pooled_felt=thr75(st["deg"].to_numpy(float), st["felt_rate"].to_numpy(float)),
               pooled_direction_correct=thr75(st["deg"].to_numpy(float), st["direction_correct_rate"].to_numpy(float)))
    for dr, x in res[res["deg"] > 0].groupby("direction"):
        thr[f"{dr}_felt"] = thr75(x["deg"].to_numpy(float), x["felt_rate"].to_numpy(float))
    fig, ax = plt.subplots(figsize=(5.4, 3.8))
    for dr, x in res.groupby("direction"):
        ax.plot(x["deg"], x["felt_rate"], "o-", label=f"{dr}: felt")
    ax.plot(pooled["deg"], pooled["direction_correct_rate"], "k^--", ms=4, lw=1, label="pooled: felt with correct direction")
    ax.axhline(0.75, color="k", ls=":", lw=1); ax.set_ylim(-0.03, 1.03)
    ax.set_xlabel("partner displacement [deg of joint-angle sum]"); ax.set_ylabel("response rate"); ax.legend(fontsize=7)
    ax.set_title(f"E7 (K={meta['args']['K']:g}, dead band {meta['constants']['DEADBAND']:g})")
    fig.tight_layout(); fig.savefig(os.path.join(folder, "e7_perception.png"), dpi=130); plt.close(fig)
    write_summary(folder, "E7 지각 역치", [("변위별 (두 방향 합침)", pooled.round(3)), ("방향·변위별", res.round(3)),
                  ("75% 역치 [°]", "  ".join(f"{k}: {v:.2f}" for k, v in thr.items()) + f"\n\n자극이 없을 때(0°) '느꼈다'고 답한 비율: {fa:.2f}"),
                  ("읽는 법", "felt_rate = 움직임을 느꼈다고 답한 비율, direction_correct_rate = 방향까지 맞힌 비율. 역치 = 그 비율이 75% 를 처음 넘는 변위 "
                              "(nan = 시험한 범위에서 넘지 않음). 0° 에서 felt_rate 가 높으면 짐작으로 답한 것이므로 역치를 믿을 수 없다. "
                              "dF_cmd_abs = 자극 동안 결합력 지령이 바뀐 크기 (불감대 때문에 작은 변위에서는 0 에 가깝다). "
                              "finger_moved = 그동안 손가락이 실제로 움직인 각도 (비전).")],
                  dict(rows=rows, threshold_deg=thr, false_alarm_rate=fa))


REPORTS = dict(e1_stability=report_e1, e2_stiffness=report_e2, e3_transparency=report_e3, e4_resistance=report_e4, e6_frequency=report_e6,
               e7_perception=report_e7)


def cmd_report(args):
    name = os.path.basename(os.path.normpath(args.folder)).rsplit("_", 2)[0]
    REPORTS[name](args.folder)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("e1"); common(p)
    p.add_argument("--K", type=float, nargs="+", default=[3, 6, 10, 15, 20])
    p.add_argument("--conditions", nargs="+", default=["clamp", "release"], choices=["clamp", "release"])
    p.add_argument("--wall", type=float, default=0.3)
    p.add_argument("--duration", type=float, default=10.0)
    p.add_argument("--thr-mult", type=float, default=4.0, help="불안정 기준 = 기준 시행 바닥값 × 이 배수")
    p.add_argument("--thr-min", type=float, default=0.004)
    p.set_defaults(fn=e1)
    p = sub.add_parser("e2"); common(p)
    p.add_argument("--K", type=float, nargs="+", default=[3, 6, 10])
    p.add_argument("--wall", type=float, default=0.3)
    p.add_argument("--c-lo", type=float, default=0.1); p.add_argument("--c-hi", type=float, default=0.7)
    p.add_argument("--freq", type=float, default=0.1); p.add_argument("--cycles", type=int, default=2)
    p.add_argument("--no-damping", action="store_true", help="B = 0 으로 (강성만 볼 때)")
    p.set_defaults(fn=e2)
    p = sub.add_parser("e3"); common(p)
    p.add_argument("--K", type=float, default=6.0)
    p.add_argument("--conds", nargs="+", default=["off", "free"], choices=["off", "free"])
    p.add_argument("--freqs", type=float, nargs="+", default=[0.25, 0.5, 1.0])
    p.add_argument("--mid", type=float, default=0.4); p.add_argument("--amp", type=float, default=0.25); p.add_argument("--cycles", type=int, default=5)
    p.set_defaults(fn=e3)
    p = sub.add_parser("e4"); common(p)
    p.add_argument("--K", type=float, default=8.0)
    p.add_argument("--loads", nargs="+", default=["free=0", "soft=3", "stiff=8", "clamp=inf"], help="이름=강성 [N/굽힘], inf = 고정")
    p.add_argument("--modes", nargs="+", default=["bi", "uni"], choices=["bi", "uni"])
    p.add_argument("--c-lo", type=float, default=0.1); p.add_argument("--c-hi", type=float, default=0.6); p.add_argument("--reps", type=int, default=3)
    p.set_defaults(fn=e4)
    p = sub.add_parser("e6"); common(p)
    p.add_argument("--K", type=float, default=10.0)
    p.add_argument("--freqs", type=float, nargs="+", default=[0.25, 0.5, 1.0, 1.5, 2.0])
    p.add_argument("--mid", type=float, default=0.4); p.add_argument("--amp", type=float, default=0.2)
    p.add_argument("--cycles", type=int, default=6); p.add_argument("--min-time", type=float, default=6.0)
    p.set_defaults(fn=e6)
    p = sub.add_parser("e7"); common(p)
    p.add_argument("--K", type=float, default=20.0)
    p.add_argument("--degs", type=float, nargs="+", default=[0, 1, 2, 3, 5, 8], help="상대가 움직이는 각도 [관절각 합, °]")
    p.add_argument("--reps", type=int, default=8, help="각도·방향마다 시행 수 (기본 8 → 96회)")
    p.add_argument("--base", type=float, default=0.3); p.add_argument("--ramp", type=float, default=0.3); p.add_argument("--hold", type=float, default=1.0)
    p.add_argument("--wait-min", type=float, default=2.0); p.add_argument("--wait-max", type=float, default=5.0)
    p.add_argument("--deadband", type=float, default=None, help="불감대를 이 값으로 바꿔서 실행 (기본: 제어기 값 0.02 그대로)")
    p.set_defaults(fn=e7)
    p = sub.add_parser("report")
    p.add_argument("folder")
    p.set_defaults(fn=cmd_report)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
