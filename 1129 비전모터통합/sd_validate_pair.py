"""
sd_validate_pair.py — 두 사람이 장갑을 하나씩 끼고 하는 검증 실험 (P1~P6).  제어기는 bilateral_sd.py 의 --pair 모드.

역할:  --pair 의 첫째 = 환자 역할(A),  둘째 = 치료사 역할(B).   기본  --pair G1:H1 G2:H2
       (H1/H2 는 비전 화면에 나오는 손 이름. 어느 손이 어느 장갑인지 비전 창에서 확인하고 맞출 것)

하기 전에
  1) 비전을 두 손으로 켠다:      run_vision.bat --hands 2      (두 손을 편 채 O)
  2) 두 장갑 모두 길이 지도:     run_sd_calib.bat --glove G1 --hand H1     /     run_sd_calib.bat --glove G2 --hand H2
     (장갑을 다시 끼거나 사람이 바뀌면 다시)
  3) 먼저 약하게 연결해 본다:    run_sd_pair.bat --K 3 --B 0.15

실험   (run_sd_pair_exp.bat p1  처럼 실행.  Space/Esc = 즉시 정지)
  p1  안정성      K 를 올리며 두 장갑의 떨림(3 Hz 이상)을 본다. 넘으면 스프링을 끄고 더 큰 K 는 건너뜀
  p2  대칭성·강성  한 사람이 0.1↔0.6 을 천천히 왕복, 다른 사람은 가만히. 두 장갑의 순 장력 지령 기울기와 그 비
  p3  움직임 전달  이끄는 사람이 사인 목표를 따라가고 따르는 사람은 힘을 뺀다. 양쪽 방향. 진폭비·위상
  p4  저항 전달    치료사 역할이 굽혀 유지, 환자 역할이 힘 빼기/약하게/세게 버티기. 양방향 대 단방향(치료사 쪽 K = 0)
  p5  저항 식별    치료사 역할은 눈을 가린다. 시행 뒤 실험자가 치료사 역할의 답(1/2/3)을 창에서 누른다
  p6  저항 시작 감지  환자 역할이 무작위 시각에 버티기 시작 → 치료사 역할이 알아채면 Enter
  report <폴더>   분석만 다시

결과: sd_results/<실험>_<시각>/  (log.csv, meta.json, summary.md, 결과 csv, 그림)
힘은 모두 '지령'이다 (결합력 지령, 모터 쪽 장력 지령). 손끝 힘 센서(FSR)는 이 프로그램에 포함되어 있지 않다.

하드웨어 없이 흐름만:  python sd_validate_pair.py p3 --sim --no-gui
상태: 2026-11-30 작성. 가상 모델(--sim)로만 확인함. 실제 두 장갑으로는 아직 돌리지 않음 → 처음에는 낮은 K 로.
"""
import argparse
import json
import math
import os
import queue
import random
import threading
import time

import numpy as np
import pandas as pd

import sd_validate as V

sd, plt = V.sd, V.plt
HERE = V.HERE
LEVEL_KO = {"relax": "힘 빼기", "weak": "약하게 버티기", "strong": "세게 버티기"}


def common(p):
    sd.add_ctrl_opts(p)
    p.add_argument("--pair", nargs=2, default=["G1:H1", "G2:H2"], metavar="GLOVE:HAND", help="첫째 = 환자 역할, 둘째 = 치료사 역할")
    p.add_argument("--finger", default="I", choices=("I", "M", "T"))
    p.add_argument("--sim", action="store_true")
    p.add_argument("--no-gui", action="store_true")
    p.add_argument("--f-max", type=float, default=4.0, help="스프링-댐퍼 힘 상한 [N]")
    p.add_argument("--out", default=os.path.join(HERE, "sd_results"))
    p.add_argument("--tau", type=float, default=0.05, help="B = tau × K [s]")
    p.add_argument("--ready", type=float, default=10.0, help="시행 전 준비 시간 [s] (지시문을 읽는 시간)")


# ═══════════════════════════════════════════════════════ 실험 틀
class PairExp(V.Exp):
    def __init__(self, name, args):                                      # noqa: super().__init__ 는 한 장갑용이라 부르지 않는다
        self.name, self.args = name, args
        keep = {k: getattr(args, k, None) for k in ("K", "duration")}
        args.duration, args.K, args.B = 0.0, 0.0, 0.0
        args.K1 = args.K2 = args.B1 = args.B2 = None
        args.partner, args.glove, args.hand = "clamp:0.3", None, None
        self.outdir = os.path.join(args.out, f"{name}_{time.strftime('%Y%m%d_%H%M%S')}")
        os.makedirs(self.outdir, exist_ok=True)
        self.run = sd.SpringRun(args, log_path=os.path.join(self.outdir, "log.csv"), name=name)
        self.A, self.B = self.run.names                                  # A = 환자 역할, B = 치료사 역할
        self.g = self.A
        self.hand = {g: x.split(":")[1] for g, x in zip(self.run.names, args.pair)}
        for k, v in keep.items():
            setattr(args, k, v)
        fg = self.run.rig.fingers
        self.meta = dict(experiment=name, start=time.strftime("%Y-%m-%d %H:%M:%S"), sim=bool(args.sim), pair=True,
                         roles=dict(patient=self.A, therapist=self.B), hands=self.hand,
                         args={k: v for k, v in vars(args).items() if k not in ("fn",)},
                         map={k: fg[self.A].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date")},
                         maps={g: {k: fg[g].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date", "hyst_flex_deg", "hyst_ext_deg")} for g in self.run.names},
                         constants={k: getattr(sd, k) for k in ("PERIOD", "DEADBAND", "F_RATE", "T_TAKE", "T_PAYOUT", "VIS_FC", "VIS_SLEW", "F_HANDOVER", "V_AGON")},
                         ctrl=dict(sd.CTRL))
        self.trials = []
        self.keys = queue.Queue()
        self.run.rig.on_key = lambda k: self.keys.put((time.perf_counter(), k))

    def role(self, g):
        return "환자 역할" if g == self.A else "치료사 역할"

    def sim_human(self, g, func):
        """--sim: 가상 사람의 의도를 바꾼다. func(t) → 가려는 굽힘 (None = 힘 뺌), t = 지금부터의 시간."""
        if not self.args.sim:
            return
        rg = self.run.rig.rigs[self.hand[g]]
        t0 = rg.t
        rg.human = (lambda t: None) if func is None else (lambda t, f=func, t0=t0: f(t - t0))

    def trial(self, name, cond, msg, seconds, K=None, gains=None, spring=True, target=None, lead=None, monitor=None, sim=None, ready=None, during=None):
        """한 시행. K: 두 장갑 같은 강성 (B = tau × K). gains: {장갑: K} 로 장갑마다 다르게 (단방향 = 치료사 쪽 0).
        lead: 목표선을 따라갈 장갑. sim: {장갑: 함수 또는 None}. during(t): 시행 중 0.05 s 마다 불림, False 를 돌려주면 시행 끝."""
        r, a = self.run, self.args
        r.spring(False)
        r.set_target(None)
        gains = gains if gains is not None else ({g: K for g in r.names} if K is not None else None)
        if gains is not None:
            with r.rig.lock:
                for g, k in gains.items():
                    r.K[g], r.B[g] = k, a.tau * k
        for g in r.names:
            self.sim_human(g, None)
        for i in range(int(a.ready if ready is None else ready), 0, -1):
            r.msg = f"[다음: {msg}]  {i}초 뒤 시작"
            if not r.wait(1.0):
                return False
        r.flag = 0
        r.monitors[:] = [monitor] if monitor else []
        r.label(trial=name, cond=cond)
        r.target_row = r.names.index(lead) if lead else 0
        r.set_target(target)
        for g, f in (sim or {}).items():
            self.sim_human(g, f)
        r.spring(spring)
        r.event("TRIAL_START")
        t0 = time.perf_counter()
        ok = True
        while time.perf_counter() - t0 < seconds:
            el = time.perf_counter() - t0
            r.msg = f"{msg}   (남은 시간 {seconds - el:.0f}초)" + ("   ※ 떨림 감지 → 스프링 끔" if r.flag else "")
            if during is not None and during(el) is False:
                break
            if not r.wait(0.05):
                ok = False
                break
        r.event("TRIAL_END")
        r.label(trial="", cond="")
        r.monitors[:] = []
        r.spring(False)
        r.set_target(None)
        for g in r.names:
            self.sim_human(g, None)
        self.trials.append(dict(trial=name, cond=cond, flag=int(r.flag), **{f"K_{g}": r.K[g] for g in r.names}))
        return ok and r.wait(1.0)

    def wait_key(self, allowed, timeout, msg):
        """창에서 키 하나를 기다린다. 반환 (키, 누른 시각) 또는 (None, None). 정지되면 (False, None)."""
        while not self.keys.empty():
            self.keys.get_nowait()
        t_end = time.perf_counter() + timeout
        while time.perf_counter() < t_end:
            self.run.msg = msg
            if self.run.rig.estop or not self.run.rig.running:
                return False, None
            try:
                t, k = self.keys.get(timeout=0.05)
            except queue.Empty:
                continue
            if k in allowed:
                return k, t
        return None, None


def cosine_sweep(lo, hi, per):
    return lambda t: lo + (hi - lo) * 0.5 * (1.0 - math.cos(2 * math.pi * t / per))


def load_pair(folder):
    d, meta, _ = V.load(folder)
    A, B = meta["roles"]["patient"], meta["roles"]["therapist"]
    return d, meta, A, B


def write_summary(folder, title, blocks, data):
    d, meta, A, B = load_pair(folder)
    lines = [f"# {title}", "", f"폴더 {os.path.basename(folder)} · 시작 {meta.get('start')} · {'가상 모델(--sim)' if meta.get('sim') else '실제 장갑 두 개'}"
             f" · 환자 역할 {A}({meta['hands'][A]}), 치료사 역할 {B}({meta['hands'][B]})"
             + ("" if meta.get("completed") else "  · **끝까지 진행되지 않음**") + (f"  · 정지: {meta['estop']}" if meta.get("estop") else ""), ""]
    for head, body in blocks:
        lines += [f"## {head}", "", V.md_table(body) if isinstance(body, pd.DataFrame) else str(body), ""]
    vis = {}
    for g in (A, B):
        txt, vd = V.vision_stats(d, g, dict(map=(meta.get("maps") or {}).get(g) or {}))
        lines += [f"## 비전·제어 주기 ({g})", "", txt, ""]
        vis[g] = vd
    lines += ["## 주의", "", "힘은 모두 지령(결합력 지령, 모터 쪽 장력 지령)이다. 손끝 힘은 재지 않았다.", ""]
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    with open(os.path.join(folder, "summary.json"), "w", encoding="utf-8") as fp:
        json.dump(dict(result=data, vision=vis), fp, ensure_ascii=False, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    print("\n" + "\n".join(lines))


# ═══════════════════════════════════════════════════════ P1 안정성
P1_MSG = {"lead": "치료사 역할: 크게 굽혔다 펴기 반복 / 환자 역할: 힘 빼고 따라가기",
          "release": "두 사람: 굽힌 채 서로 맞서 버티다가 → 환자 역할이 힘을 '툭' 빼기 (3~4번)"}


def p1(args):
    ex = PairExp("p1_pair_stability", args)

    def protocol(ex):
        A, B = ex.A, ex.B
        ex.meta["thr"] = {}
        for act in args.actions:
            sim = {B: V.sine(0.4, 0.3, 0.4), A: None} if act == "lead" else {B: (lambda t: 0.7), A: (lambda t: 0.2 if (t % 3.0) < 1.5 else None)}
            st = {A: {}, B: {}}
            mon0 = [V.hf_monitor(None, st[g], g) for g in (A, B)]
            Kb = min(args.K)
            if not ex.trial(f"{act}_BASE", act, f"[기준] {P1_MSG[act]}  K {Kb:g}", args.duration, K=Kb, sim=sim, monitor=lambda r, dt: [m(r, dt) for m in mon0]):
                return
            thr = {g: max(args.thr_min, args.thr_mult * (math.sqrt(st[g]["sum"] / st[g]["n"]) if st[g].get("n") else 0.0)) for g in (A, B)}
            ex.meta["thr"][act] = thr
            print(f"[{act}] 기준값 {thr}")
            stop_at = math.inf
            for K in sorted(args.K):
                if K > stop_at:
                    print(f"[{act}] K {K:g} 건너뜀 (더 작은 K 에서 불안정)")
                    continue
                mons = [V.hf_monitor(thr[g], {}, g, hold=args.hold, osc=args.osc, osc_win=1.5) for g in (A, B)]
                if not ex.trial(f"{act}_K{K:g}", act, f"{P1_MSG[act]}  K {K:g}", args.duration, K=K, sim=sim, monitor=lambda r, dt, mons=mons: [m(r, dt) for m in mons]):
                    return
                if ex.trials[-1]["flag"]:
                    stop_at = K
    report_p1(ex.go(protocol, "P1 두 사람 안정성"))


def report_p1(folder):
    d, meta, A, B = load_pair(folder)
    fmax = meta["args"]["f_max"]
    rows = []
    for tr in V.trials_of(d):
        r = d[d["trial"] == tr]
        if len(r) < 200:
            continue
        act = tr.rsplit("_", 1)[0]
        row = dict(trial=tr, action=act, K=float(r[f"{A}_K"].iloc[-1]), stable="N" if (r["flag"] == 1).any() else "Y")
        for g in (A, B):
            _, qu = V.uniform(r["t"].to_numpy(), r[f"{g}_q"].to_numpy(float))
            hq = V.highpass2(qu, 200.0)[200:]
            row[f"hf_q_rms_{g}"] = float(np.sqrt(np.mean(hq ** 2)))
            row[f"thr_{g}"] = (meta.get("thr", {}).get(act) or {}).get(g, float("nan")) if "BASE" not in tr else float("nan")
            row[f"sat_{g}"] = float((r[f"{g}_F"].abs() >= fmax - 0.01).mean())
            row[f"q_range_{g}"] = float(r[f"{g}_q"].max() - r[f"{g}_q"].min())
        rows.append(row)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "p1_trials.csv"), index=False)
    kmax = {}
    if len(res):
        for act, x in res[~res["trial"].str.contains("BASE")].groupby("action"):
            ok = x[x["stable"] == "Y"]["K"]
            kmax[act] = float(ok.max()) if len(ok) else float("nan")
    write_summary(folder, "P1 두 사람 안정성", [("시행별", res.round(4) if len(res) else "(시행 없음)"), ("동작별 최대 안정 K (시험한 범위 안)", str(kmax)),
                  ("읽는 법", "hf_q_rms = 굽힘의 3 Hz 이상 성분 크기 (장갑마다). 어느 한쪽이라도 기준(thr = 기준 시행 바닥값 × 배수)을 1 s 계속 넘고, 그 성분이 최근 1.5초 안에 기준 크기 이상으로 8번 넘게 방향을 바꾸면(= 떨림이 이어지면) 스프링을 끄고 "
                              "더 큰 K 는 건너뜀. sat = 결합력 지령이 상한에 걸려 있던 시간 비율.")], dict(rows=rows, k_max_stable=kmax))


# ═══════════════════════════════════════════════════════ P2 대칭성·구현 강성
def p2(args):
    ex = PairExp("p2_pair_symmetry", args)
    per = 1.0 / args.freq

    def protocol(ex):
        for mover, still in ((ex.B, ex.A), (ex.A, ex.B)):
            if not ex.trial(f"move_{mover}", mover, f"{ex.role(mover)}: 검은 선을 천천히 따라가기 / {ex.role(still)}: 손가락을 그 자리에 유지  (K {args.K:g})",
                            per * args.cycles, K=args.K, target=cosine_sweep(args.c_lo, args.c_hi, per), lead=mover,
                            sim={mover: cosine_sweep(args.c_lo, args.c_hi, per), still: (lambda t: 0.3)}):
                return
    report_p2(ex.go(protocol, "P2 대칭성과 구현 강성"))


def report_p2(folder):
    d, meta, A, B = load_pair(folder)
    fmax, rows = meta["args"]["f_max"], []
    trs = V.trials_of(d)
    fig, axes = plt.subplots(1, max(1, len(trs)), figsize=(4.4 * max(1, len(trs)), 3.8), squeeze=False)
    for ax, tr in zip(axes[0], trs):
        r = d[(d["trial"] == tr) & (d["level"] > 0.98)]
        if len(r) < 100:
            continue
        row = dict(trial=tr, mover=tr.split("_", 1)[1])
        for g, o, col in ((A, B, "tab:blue"), (B, A, "tab:orange")):
            dq = (r[f"{o}_q"] - r[f"{g}_q"]).to_numpy(float)            # 이 장갑이 보는 굽힘 차이 (+ → 굽힘 쪽 힘)
            F = r[f"{g}_F"].to_numpy(float)
            net = (r[f"{g}_flex_N"] - r[f"{g}_ext_N"]).to_numpy(float)
            m = (np.abs(dq) > sd.DEADBAND + 0.01) & (np.abs(F) < fmax - 0.05)
            K = float(r[f"{g}_K"].iloc[-1])
            row[f"K_{g}"] = K
            row[f"slope_F_{g}"] = float(np.polyfit(dq[m], F[m], 1)[0]) if m.sum() > 30 else float("nan")
            row[f"slope_net_{g}"] = float(np.polyfit(dq[m], net[m], 1)[0]) if m.sum() > 30 else float("nan")
            row[f"both_over_0p5N_{g}"] = float(((r[f"{g}_flex_N"] > 0.5) & (r[f"{g}_ext_N"] > 0.5)).mean())
            row[f"dq_range_{g}"] = float(dq.max() - dq.min())
            ax.plot(dq[::2], net[::2], ".", ms=1.5, color=col, label=f"{g} net (slope {row[f'slope_net_{g}']:.1f})")
        row["net_slope_ratio_B_over_A"] = row[f"slope_net_{B}"] / row[f"slope_net_{A}"] if row[f"slope_net_{A}"] else float("nan")
        row["F_sum_rms_N"] = float(np.sqrt(np.mean((r[f"{A}_F"] + r[f"{B}_F"]) ** 2)))      # 결합력 지령은 크기가 같고 방향이 반대여야 → 합이 0
        rows.append(row)
        xs = np.linspace(-0.5, 0.5, 20)
        ax.plot(xs, row[f"K_{A}"] * (xs - np.clip(xs, -sd.DEADBAND, sd.DEADBAND)), "k--", lw=1, label="set K")
        ax.set_title(f"P2  {tr}"); ax.set_xlabel("other bend − own bend"); ax.set_ylabel("net tension command [N]"); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(folder, "p2_symmetry.png"), dpi=130); plt.close(fig)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "p2_results.csv"), index=False)
    write_summary(folder, "P2 대칭성과 구현 강성", [("시행별", res.round(3) if len(res) else "(시행 없음)"),
                  ("읽는 법", "slope_F = 결합력 지령의 기울기, slope_net = 두 텐던 적용 장력 지령 차(굽힘 − 폄)의 기울기 (각 장갑이 보는 굽힘 차이에 대해). "
                              "net_slope_ratio = 치료사 쪽 ÷ 환자 쪽 (1 이면 대칭). F_sum_rms = 두 결합력 지령의 합의 실효값 (0 이면 크기가 같고 방향이 반대). "
                              "불감대 근처(0.03 안)와 포화 구간은 기울기에서 뺌.")], dict(rows=rows))


# ═══════════════════════════════════════════════════════ P3 움직임 전달
def p3(args):
    ex = PairExp("p3_pair_motion", args)

    def protocol(ex):
        for leader, follower in ((ex.B, ex.A), (ex.A, ex.B)):
            for fr in args.freqs:
                tgt = V.sine(args.mid, args.amp, fr)
                if not ex.trial(f"lead_{leader}_f{fr:g}", leader, f"{ex.role(leader)}: 검은 선 따라가기 ({fr:g} Hz) / {ex.role(follower)}: 눈 감고 힘 빼기  (K {args.K:g})",
                                args.cycles / fr + 2.0, K=args.K, target=tgt, lead=leader, sim={leader: tgt, follower: None}):
                    return
    report_p3(ex.go(protocol, "P3 움직임의 전달"))


def report_p3(folder):
    d, meta, A, B = load_pair(folder)
    fmax, rows = meta["args"]["f_max"], []
    for tr in V.trials_of(d):
        r = d[d["trial"] == tr]
        r = r[r["t"] >= r["t"].iloc[0] + 2.0]
        if len(r) < 150:
            continue
        _, leader, ftxt = tr.split("_")
        fr = float(ftxt[1:])
        follower = A if leader == B else B
        tu, ql = V.uniform(r["t"].to_numpy(), r[f"{leader}_q"].to_numpy(float))
        _, qf = V.uniform(r["t"].to_numpy(), r[f"{follower}_q"].to_numpy(float))
        Al, pl, _ = V.sine_fit(tu, ql, fr)
        Af, pf, _ = V.sine_fit(tu, qf, fr)
        rows.append(dict(direction="therapist→patient" if leader == B else "patient→therapist", leader=leader, freq_hz=fr, leader_amp=Al, follower_amp=Af,
                         gain=Af / Al if Al > 0 else float("nan"), phase_deg=math.degrees((pf - pl + math.pi) % (2 * math.pi) - math.pi),
                         F_abs_max_N=float(r[f"{follower}_F"].abs().max()), saturated_share=float((r[f"{follower}_F"].abs() >= fmax - 0.01).mean()),
                         track_rmse_leader=float(np.sqrt(np.nanmean((r[f"{leader}_q"] - r["ref"]) ** 2)))))
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "p3_results.csv"), index=False)
    if len(res):
        fig, ax = plt.subplots(2, 1, figsize=(5.4, 5.2), sharex=True)
        for dr, x in res.groupby("direction"):
            x = x.sort_values("freq_hz")
            ax[0].semilogx(x["freq_hz"], x["gain"], "o-", label=dr); ax[1].semilogx(x["freq_hz"], x["phase_deg"], "o-", label=dr)
        ax[0].set_ylabel("amplitude ratio follower / leader"); ax[0].legend(fontsize=7); ax[0].set_title(f"P3 (K={meta['args']['K']:g})")
        ax[1].set_ylabel("phase [deg]"); ax[1].set_xlabel("frequency [Hz]")
        fig.tight_layout(); fig.savefig(os.path.join(folder, "p3_motion.png"), dpi=130); plt.close(fig)
    write_summary(folder, "P3 움직임의 전달", [("방향·주파수별", res.round(3) if len(res) else "(시행 없음)"),
                  ("읽는 법", "gain = 따르는 사람의 굽힘 진폭 ÷ 이끄는 사람의 진폭, phase = 따르는 사람의 위상 − 이끄는 사람의 위상. "
                              "therapist→patient 는 치료사의 안내가 전달되는 정도, patient→therapist 는 환자의 움직임이 치료사에게 돌아오는 정도. 처음 2초 제외.")], dict(rows=rows))


# ═══════════════════════════════════════════════════════ P4 저항 전달
def hold_rows(r, cy, A, B, extra):
    t = (r["t"] - r["t"].iloc[0]).to_numpy()
    ph = t % cy["period"]
    hold = (ph > cy["up"] + 0.3 * cy["hold"]) & (ph < cy["up"] + cy["hold"])
    rep = (t // cy["period"]).astype(int)
    out = []
    for k in np.unique(rep[hold]):
        m = hold & (rep == k)
        if m.sum() < 10:
            continue
        out.append(dict(**extra, rep=int(k) + 1, F_therapist_N=float(-r[f"{B}_F"].to_numpy(float)[m].mean()),      # + = 펴는 쪽으로 되당김 (저항)
                        F_patient_N=float(r[f"{A}_F"].to_numpy(float)[m].mean()),                                  # + = 굽히는 쪽으로 끌림
                        q_therapist=float(r[f"{B}_q"].to_numpy(float)[m].mean()), q_patient=float(r[f"{A}_q"].to_numpy(float)[m].mean())))
    return out


def p4(args):
    ex = PairExp("p4_pair_resistance", args)
    func, per, up, hold = V.hold_cycle(args.c_lo, args.c_hi)
    ex.meta["cycle"] = dict(period=per, up=up, hold=hold)

    def protocol(ex):
        A, B = ex.A, ex.B
        for mode in args.modes:
            for lv in args.levels:
                gains = {A: args.K, B: args.K if mode == "bi" else 0.0}
                if not ex.trial(f"{lv}_{mode}", mode, f"[{'양방향' if mode == 'bi' else '단방향(치료사는 힘을 안 받음)'}]  치료사 역할: 검은 선 따라 굽혀 유지 / "
                                f"환자 역할: {LEVEL_KO.get(lv, lv)}", per * args.reps, gains=gains, target=func, lead=B,
                                sim={B: func, A: None if lv == "relax" else (lambda t: args.c_lo)}):
                    return
    report_p4(ex.go(protocol, "P4 저항의 전달"))


def report_p4(folder):
    d, meta, A, B = load_pair(folder)
    cy = meta.get("cycle", dict(period=7.5, up=2.0, hold=2.0))
    rows = []
    for tr in V.trials_of(d):
        lv, mode = tr.rsplit("_", 1)
        rows += hold_rows(d[d["trial"] == tr], cy, A, B, dict(level=lv, mode=mode))
    per = pd.DataFrame(rows)
    per.to_csv(os.path.join(folder, "p4_per_rep.csv"), index=False)
    if per.empty:
        return write_summary(folder, "P4 저항의 전달", [("결과", "(시행 없음)")], {})
    g = per.groupby(["mode", "level"], sort=False)
    res = g.agg(F_therapist_N=("F_therapist_N", "mean"), sd=("F_therapist_N", "std"), F_patient_N=("F_patient_N", "mean"),
                q_therapist=("q_therapist", "mean"), q_patient=("q_patient", "mean"), n=("rep", "count")).reset_index()
    levels = list(dict.fromkeys(per["level"]))
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    x = np.arange(len(levels))
    for j, (mode, lab) in enumerate((("bi", "bilateral"), ("uni", "unilateral"))):
        s = res[res["mode"] == mode].set_index("level").reindex(levels)
        if s["F_therapist_N"].notna().any():
            ax[0].bar(x + (j - 0.5) * 0.36, s["F_therapist_N"], 0.34, yerr=s["sd"].fillna(0), label=lab)
            ax[1].bar(x + (j - 0.5) * 0.36, s["q_patient"], 0.34, label=lab)
    ax[0].set_xticks(x, levels); ax[0].set_ylabel("therapist-side coupling force command in hold [N]"); ax[0].legend(); ax[0].set_title(f"P4 (K={meta['args']['K']:g})")
    ax[1].set_xticks(x, levels); ax[1].set_ylabel("patient-role bend in hold"); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(folder, "p4_resistance.png"), dpi=130); plt.close(fig)
    write_summary(folder, "P4 저항의 전달", [("모드·저항 단계별 (유지 구간 뒤쪽 70% 평균)", res.round(3)),
                  ("읽는 법", "F_therapist = 치료사 역할 쪽 결합력 지령 (+ = 펴는 쪽으로 되당김). 양방향이면 환자 역할이 세게 버틸수록 커져야 하고, "
                              "단방향(치료사 쪽 K = 0)은 구조상 0 이다. q_patient = 유지하는 동안 환자 역할의 굽힘 (세게 버틸수록 덜 끌려옴).")],
                  dict(rows=res.to_dict("records")))


# ═══════════════════════════════════════════════════════ P5 저항 식별
def binom_p(k, n, p0):
    """우연 수준 p0 에서 정답이 k 개 이상 나올 확률 (한쪽 이항 검정)."""
    return float(sum(math.comb(n, i) * p0 ** i * (1 - p0) ** (n - i) for i in range(k, n + 1)))


def p5(args):
    ex = PairExp("p5_pair_identify", args)
    func, per, up, hold = V.hold_cycle(args.c_lo, args.c_hi)
    ex.meta["cycle"] = dict(period=per, up=up, hold=hold)
    answers = []
    ex.meta["answers"] = answers

    def protocol(ex):
        A, B = ex.A, ex.B
        keymap = {str(i + 1): lv for i, lv in enumerate(args.levels)}
        for blk in args.blocks:
            order = [lv for lv in args.levels for _ in range(args.reps)]
            random.shuffle(order)
            ex.run.msg = f"[{'양방향' if blk == 'bi' else '단방향'} 블록 시작]  치료사 역할은 눈을 가리고 소음 이어폰을 씁니다"
            if not ex.run.wait(4.0):
                return
            for i, lv in enumerate(order):
                gains = {A: args.K, B: args.K if blk == "bi" else 0.0}
                if not ex.trial(f"{blk}_{i + 1:02d}_{lv}", blk, f"[{blk} {i + 1}/{len(order)}]  환자 역할: {LEVEL_KO.get(lv, lv)}  /  치료사 역할: 굽혀 유지",
                                per, gains=gains, target=func, lead=B, ready=3, sim={B: func, A: None if lv == "relax" else (lambda t: args.c_lo)}):
                    return
                if args.sim:
                    k = str(args.levels.index(lv) + 1) if random.random() < (0.75 if blk == "bi" else 0.34) else random.choice(list(keymap))
                else:
                    k, _ = ex.wait_key(set(keymap), 60.0, "실험자: 치료사 역할의 답을 누르세요   " + "   ".join(f"{k} = {LEVEL_KO.get(v, v)}" for k, v in keymap.items()))
                    if k is False:
                        return
                answers.append(dict(block=blk, index=i + 1, truth=lv, answer=keymap.get(k) if k else "", correct=int(bool(k) and keymap[k] == lv)))
    report_p5(ex.go(protocol, "P5 저항 식별"))


def report_p5(folder):
    d, meta, A, B = load_pair(folder)
    ans = pd.DataFrame(meta.get("answers") or [])
    if ans.empty:
        return write_summary(folder, "P5 저항 식별", [("결과", "(답 기록 없음)")], {})
    cy = meta.get("cycle", dict(period=7.5, up=2.0, hold=2.0))
    F = {}
    for tr in V.trials_of(d):
        h = hold_rows(d[d["trial"] == tr], cy, A, B, {})
        if h:
            blk, idx, _ = tr.split("_", 2)
            F[(blk, int(idx))] = h[0]["F_therapist_N"]
    ans["F_therapist_N"] = [F.get((b, i), float("nan")) for b, i in zip(ans["block"], ans["index"])]
    ans.to_csv(os.path.join(folder, "p5_answers.csv"), index=False)
    levels = meta["args"]["levels"]
    rows, blocks = [], []
    for blk, x in ans.groupby("block", sort=False):
        n, k = len(x), int(x["correct"].sum())
        rows.append(dict(block=blk, n=n, correct=k, accuracy=k / n, chance=1 / len(levels), p_binomial_one_sided=binom_p(k, n, 1 / len(levels))))
        cm = pd.crosstab(x["truth"], x["answer"]).reindex(index=levels, columns=levels, fill_value=0)
        blocks.append((f"혼동 행렬 ({blk}) — 행: 실제, 열: 답", cm.reset_index()))
    res = pd.DataFrame(rows)
    write_summary(folder, "P5 저항 식별", [("블록별 정답률", res.round(4))] + blocks +
                  [("읽는 법", "p_binomial = 우연 수준(1/단계 수)에서 이만큼 이상 맞힐 확률. 한 사람·한 블록의 값이며 모집단에 대한 검정이 아니다. "
                               "남은 소리·진동 단서가 있을 수 있다.")], dict(rows=rows))


# ═══════════════════════════════════════════════════════ P6 저항의 시작 감지
P6_COND = {"bi_blind": ("bi", "치료사 역할: 눈 가림"), "uni_seen": ("uni", "치료사 역할: 눈으로 봄"), "bi_seen": ("bi", "치료사 역할: 눈으로 봄")}


def p6(args):
    ex = PairExp("p6_pair_onset", args)
    trials = []
    ex.meta["onset_trials"] = trials

    def protocol(ex):
        A, B = ex.A, ex.B
        tgt = V.sine(args.mid, args.amp, args.freq)
        for cond in args.conds:
            mode, how = P6_COND[cond]
            ex.run.msg = f"[조건 {cond}]  {how}.  치료사 역할은 저항을 느끼면 바로 Enter"
            if not ex.run.wait(5.0):
                return
            for i in range(args.reps):
                t_cue = random.uniform(args.cue_min, args.cue_max)
                st = dict(cue=None, press=None, early=0)
                while not ex.keys.empty():
                    ex.keys.get_nowait()

                def during(el, st=st, t_cue=t_cue):
                    if st["cue"] is None and el >= t_cue:
                        st["cue"] = time.perf_counter()
                        ex.run.event("CUE")
                        ex.sim_human(A, lambda t: args.mid - args.amp)
                    try:
                        while True:
                            t, k = ex.keys.get_nowait()
                            if k in ("Return", "KP_Enter"):
                                if st["cue"] is None:
                                    st["early"] += 1
                                    ex.run.event("EARLY_PRESS")
                                elif st["press"] is None:
                                    st["press"] = t
                                    ex.run.event("PRESS")
                    except queue.Empty:
                        pass
                    if args.sim and st["cue"] is not None and st["press"] is None and mode == "bi" and time.perf_counter() - st["cue"] > 0.8:
                        st["press"] = time.perf_counter()
                    if st["cue"] is not None:
                        ex.run.msg = "■■■  환자 역할: 지금부터 버티세요  ■■■"
                        if st["press"] is not None or time.perf_counter() - st["cue"] > args.window:
                            return False
                    return True
                gains = {A: args.K, B: args.K if mode == "bi" else 0.0}
                ok = ex.trial(f"{cond}_{i + 1:02d}", cond, f"[{cond} {i + 1}/{args.reps}]  치료사 역할: 검은 선 따라 이끌기 / 환자 역할: 힘 빼고 따라가다가 신호가 뜨면 버티기",
                              args.cue_max + args.window + 1.0, gains=gains, target=tgt, lead=B, ready=3, sim={B: tgt, A: None}, during=during)
                trials.append(dict(cond=cond, index=i + 1, cue_s=t_cue, detected=int(st["press"] is not None),
                                   rt_s=(st["press"] - st["cue"]) if st["press"] is not None and st["cue"] is not None else float("nan"), early_presses=st["early"]))
                if not ok:
                    return
    report_p6(ex.go(protocol, "P6 저항의 시작 감지"))


def report_p6(folder):
    d, meta, A, B = load_pair(folder)
    tr = pd.DataFrame(meta.get("onset_trials") or [])
    if tr.empty:
        return write_summary(folder, "P6 저항의 시작 감지", [("결과", "(시행 없음)")], {})
    tr.to_csv(os.path.join(folder, "p6_trials.csv"), index=False)
    res = tr.groupby("cond", sort=False).agg(n=("detected", "count"), detection_rate=("detected", "mean"), rt_median_s=("rt_s", "median"),
                                             rt_min_s=("rt_s", "min"), rt_max_s=("rt_s", "max"), early_presses=("early_presses", "sum")).reset_index()
    write_summary(folder, "P6 저항의 시작 감지", [("조건별", res.round(3)),
                  ("읽는 법", f"신호 뒤 {meta['args']['window']:g}초 안에 Enter 를 누르면 감지. rt 에는 키를 누르는 운동 시간이 들어 있으므로 조건 사이의 차이로 본다. "
                              "early_presses = 신호 전에 누른 횟수. 환자 역할이 신호를 보고 버티기 시작하는 데 걸리는 시간도 rt 에 포함된다.")],
                  dict(rows=res.to_dict("records")))


# ═══════════════════════════════════════════════════════ 명령줄
REPORTS = dict(p1_pair_stability=report_p1, p2_pair_symmetry=report_p2, p3_pair_motion=report_p3, p4_pair_resistance=report_p4,
               p5_pair_identify=report_p5, p6_pair_onset=report_p6)


def cmd_report(args):
    REPORTS[os.path.basename(os.path.normpath(args.folder)).rsplit("_", 2)[0]](args.folder)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("p1"); common(p)
    p.add_argument("--K", type=float, nargs="+", default=[3, 6, 10, 15])
    p.add_argument("--actions", nargs="+", default=["lead", "release"], choices=["lead", "release"])
    p.add_argument("--duration", type=float, default=10.0)
    p.add_argument("--thr-mult", type=float, default=4.0); p.add_argument("--thr-min", type=float, default=0.01)
    p.add_argument("--osc", type=int, default=8, help="불안정 판정에 필요한 방향 바뀜 횟수 (최근 1.5초, 기준 크기 이상). 0 = 크기만 봄")
    p.add_argument("--hold", type=float, default=1.0, help="기준을 이 시간[s] 계속 넘어야 불안정으로 봄")
    p.set_defaults(fn=p1)
    p = sub.add_parser("p2"); common(p)
    p.add_argument("--K", type=float, default=6.0)
    p.add_argument("--c-lo", type=float, default=0.1); p.add_argument("--c-hi", type=float, default=0.6)
    p.add_argument("--freq", type=float, default=0.1); p.add_argument("--cycles", type=int, default=2)
    p.set_defaults(fn=p2)
    p = sub.add_parser("p3"); common(p)
    p.add_argument("--K", type=float, default=10.0)
    p.add_argument("--freqs", type=float, nargs="+", default=[0.25, 0.5, 1.0])
    p.add_argument("--mid", type=float, default=0.4); p.add_argument("--amp", type=float, default=0.2); p.add_argument("--cycles", type=int, default=5)
    p.set_defaults(fn=p3)
    p = sub.add_parser("p4"); common(p)
    p.add_argument("--K", type=float, default=8.0)
    p.add_argument("--levels", nargs="+", default=["relax", "weak", "strong"])
    p.add_argument("--modes", nargs="+", default=["bi", "uni"], choices=["bi", "uni"])
    p.add_argument("--c-lo", type=float, default=0.1); p.add_argument("--c-hi", type=float, default=0.6); p.add_argument("--reps", type=int, default=3)
    p.set_defaults(fn=p4)
    p = sub.add_parser("p5"); common(p)
    p.add_argument("--K", type=float, default=8.0)
    p.add_argument("--levels", nargs="+", default=["relax", "weak", "strong"])
    p.add_argument("--blocks", nargs="+", default=["bi", "uni"], choices=["bi", "uni"], help="블록 순서 (쌍마다 바꿀 것)")
    p.add_argument("--reps", type=int, default=6, help="단계마다 시행 수")
    p.add_argument("--c-lo", type=float, default=0.1); p.add_argument("--c-hi", type=float, default=0.6)
    p.set_defaults(fn=p5)
    p = sub.add_parser("p6"); common(p)
    p.add_argument("--K", type=float, default=8.0)
    p.add_argument("--conds", nargs="+", default=["bi_blind", "uni_seen", "bi_seen"], choices=list(P6_COND))
    p.add_argument("--reps", type=int, default=10)
    p.add_argument("--freq", type=float, default=0.25); p.add_argument("--mid", type=float, default=0.4); p.add_argument("--amp", type=float, default=0.2)
    p.add_argument("--cue-min", type=float, default=5.0); p.add_argument("--cue-max", type=float, default=12.0); p.add_argument("--window", type=float, default=4.0)
    p.set_defaults(fn=p6)
    p = sub.add_parser("report")
    p.add_argument("folder")
    p.set_defaults(fn=cmd_report)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
