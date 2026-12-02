"""
sd_task.py — 예비 실험: 두 사람이 장갑을 끼고, 환자 역할이 물체를 집어 옮기고 놓는다. 손가락 여러 개(기본 엄지·검지·중지)를 동시에 연결.

역할:  --pair 의 첫째 = 환자 역할(A),  둘째 = 치료사 역할(B).   기본  --pair G1:H1 G2:H2
연결:  같은 손가락끼리 (A 엄지 ↔ B 엄지, A 검지 ↔ B 검지, A 중지 ↔ B 중지), 손가락마다 따로 스프링-댐퍼. 제어 방식은 bilateral_sd.py 와 같다.

하기 전에 (비전은 run_vision.bat --hands 2)
  쓰는 손가락마다, 두 장갑 모두 길이 지도가 있어야 한다:
     run_sd_calib.bat --glove G1 --finger T --hand H1      (T = 엄지, I = 검지, M = 중지.  G2 는 --hand H2)
  엄지가 비전에서 자주 가려지면 시작 단계(0점)에서 멈춘다 → 그때는  --fingers I M  처럼 빼고 한다.

조건 (기본 순서 none → uni → bi, 조건마다 --reps 회)
  none  연결 없음 (두 장갑 모두 힘 없이 따라가기만)      → 장갑만으로 과제가 얼마나 걸리나 (기준)
  uni   단방향: 환자 역할만 힘을 받음, 치료사 역할은 힘을 안 받음
  bi    양방향: 두 사람 모두 힘을 받음

한 시행
  1) 두 사람 모두 손을 편다. 무작위로 1~3초 뒤 화면에 '시작'이 뜬다 (환자 역할만 화면을 본다).
  2) 환자 역할: 물체를 집어 → 옮겨 → 놓고 → 손을 편다.  그다음 다른 손으로  S (성공)  또는  F (떨어뜨림·실패)  를 누른다.
  3) 치료사 역할: 눈을 가리고 힘을 뺀다. 환자 역할이 '집는 것'이 느껴지면 바로 다른 손으로 Enter 를 누른다 (세 조건 모두 같은 지시).
     none, uni 에서는 치료사 역할에게 힘이 가지 않으므로 누르지 못하는 것이 정상이고, 이것이 비교 기준이 된다.

지표 (sd_results/task_pick_place_<시각>/)
  과제: 성공률, '시작'부터 S/F 까지의 시간
  전달: 환자 역할이 집기 시작한 순간(굽힘이 기준보다 --onset 만큼 커진 때)을 치료사 역할이 알아챈 비율과 지연, 그 전에 잘못 누른 횟수
  움직임: 치료사 역할의 손가락이 따라 움직인 범위, 두 사람 굽힘의 상관, 손가락별 결합력 지령
힘은 모두 지령이다. 물체를 쥔 힘은 재지 않는다.

    python sd_task.py --K 6                       (run_sd_task.bat --K 6)
    python sd_task.py --fingers I M --conds bi none
    python sd_task.py report <폴더>
    python sd_task.py --sim --no-gui --reps 2     하드웨어 없이 흐름만

상태: 2026-11-30 작성. 가상 모델(--sim)로만 확인. 손가락 여러 개를 실제 모터로 동시에 돌린 적은 없다 → 처음엔 K 를 낮게(3~6).
"""
import argparse
import json
import math
import os
import queue
import random
import sys
import time

import numpy as np
import pandas as pd

import sd_validate as V

sd, plt = V.sd, V.plt
HERE = V.HERE
FNAME = {"T": "엄지", "I": "검지", "M": "중지"}
COND_KO = {"none": "연결 없음", "uni": "단방향 (치료사 역할은 힘을 안 받음)", "bi": "양방향"}


class TaskRun(sd.SpringRun):
    """손가락 여러 개를 같은 손가락끼리 묶는 실행. 0점·따라가기·기록은 SpringRun 의 것을 그대로 쓴다."""

    def __init__(self, args, log_path=None, name="task"):          # noqa: SpringRun.__init__ 는 손가락 하나용이라 부르지 않는다
        self.args, self.pair = args, True
        units = [tuple(x.split(":")) for x in args.pair]
        self.rig = sd.Rig(args, units, fingers=args.fingers)
        sd.F_MAX = args.f_max
        self.gA, self.gB = units[0][0], units[1][0]
        self.hand = {g: h for g, h in units}
        for g, h in units:
            for fid in args.fingers:
                f = self.rig.add_finger(g, h, sd.load_map(g, fid, args.sim), (lambda t: None) if args.sim else None, finger=fid)
                z, orig = f.map.get("q_zero_deg", 0.0), f.est.total_deg      # 굽힘 0점: 지도 만들 때의 편 자세 각도를 뺀다

                def shifted(orig=orig, z=z):
                    v = orig()
                    return None if v is None else (v[0], v[1] - z, v[2])
                f.est.total_deg = shifted
        # 기록(header/log_row)의 '--sim 전용 열'은 손가락 하나를 가정하므로 끈다 (rig 은 자기 args 를 따로 갖고 있어 영향 없음)
        self.args = argparse.Namespace(**vars(args))
        self.args.sim = False
        self.names = list(self.rig.fingers)                           # G1_T, G1_I, G1_M, G2_T, ...
        self.K = {n: 0.0 for n in self.names}
        self.B = {n: 0.0 for n in self.names}
        self.partner, self.partner_gain = None, None
        self.spring_on, self.level = True, 0.0
        self.phase, self.t = "takeup", 0.0
        self.labels = dict(trial="", cond="", event="")
        self.msg = ""
        self.target, self.target_t0, self.target_row, self.ref = None, 0.0, 0, float("nan")
        self.flag, self.monitors = 0, []
        self.duration = 0.0
        self.log_path, self.name, self.thread = log_path, name, None

    def set_gains_role(self, KA, KB, tau):
        with self.rig.lock:
            for fid in self.args.fingers:
                a, b = f"{self.gA}_{fid}", f"{self.gB}_{fid}"
                self.K[a], self.B[a] = KA, tau * KA
                self.K[b], self.B[b] = KB, tau * KB

    def couple(self, fs, dt, vis):
        """같은 손가락끼리 스프링-댐퍼. 한 손가락의 비전이 끊겨도 다른 손가락은 계속 연결한다."""
        fg = self.rig.fingers
        for fid in self.args.fingers:
            na, nb = f"{self.gA}_{fid}", f"{self.gB}_{fid}"
            fa, fb = fg[na], fg[nb]
            ok = fa.est.ok and fb.est.ok
            for f, o, n in ((fa, fb, na), (fb, fa, nb)):
                d = o.est.q - f.est.q
                d -= max(-sd.DEADBAND, min(sd.DEADBAND, d))
                F = self.level * (self.K[n] * d + self.B[n] * (o.est.qd - f.est.qd))
                f.control(max(-sd.F_MAX, min(sd.F_MAX, F)), dt, ok)

    def bars(self):
        rig, rows = self.rig, []
        for fid in self.args.fingers:
            for g, who in ((self.gA, "환자"), (self.gB, "치료사")):
                f = rig.fingers[f"{g}_{fid}"]
                rows.append((f"{FNAME[fid]} {who}", f.est.q, "#1565c0" if g == self.gA else "#2e7d32",
                             f"{f.est.q:.2f} {f.F:+.1f}N" + ("" if f.est.ok else " !")))
        if rig.estop:
            info = "정지: " + rig.estop_msg
        elif self.phase == "takeup":
            info = getattr(self, "zero_wait", "") or "두 사람 모두 손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)"
        elif self.phase == "settle":
            info = "힘 없이 따라가는 중 — 손가락을 조금 움직여 보세요"
        else:
            info = self.msg or f"{rig.hz:.0f} Hz"
        bad = [(n, rig.fingers[n].est.why) for n in self.names if not rig.fingers[n].est.ok]
        if bad:
            info += f"   [{bad[0][0]} 비전 없음: {bad[0][1]}]"
        return rows, info, None, 0


class TaskExp(V.Exp):
    def __init__(self, args):                                           # noqa: V.Exp.__init__ 는 손가락 하나용
        self.name, self.args = "task_pick_place", args
        args.duration, args.finger, args.partner, args.glove, args.hand = 0.0, args.fingers[0], "clamp:0.3", None, None
        self.outdir = os.path.join(args.out, f"{self.name}_{time.strftime('%Y%m%d_%H%M%S')}")
        os.makedirs(self.outdir, exist_ok=True)
        self.run = TaskRun(args, log_path=os.path.join(self.outdir, "log.csv"), name=self.name)
        r = self.run
        self.g = r.names[0]
        fg = r.rig.fingers
        self.meta = dict(experiment=self.name, start=time.strftime("%Y-%m-%d %H:%M:%S"), sim=bool(args.sim), pair=True, fingers=list(args.fingers),
                         roles=dict(patient=r.gA, therapist=r.gB), hands=r.hand,
                         args={k: v for k, v in vars(args).items() if k not in ("fn",)},
                         map={k: fg[self.g].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date")},
                         maps={n: {k: fg[n].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date")} for n in r.names},
                         constants={k: getattr(sd, k) for k in ("PERIOD", "DEADBAND", "F_RATE", "T_TAKE", "T_PAYOUT", "VIS_FC", "F_HANDOVER", "V_AGON")},
                         ctrl=dict(sd.CTRL))
        self.trials = []
        self.keys = queue.Queue()
        r.rig.on_key = lambda k: self.keys.put((r.rig_time(), k))

    def sim_all(self, g, func):
        if not self.args.sim:
            return
        for fid in self.args.fingers:
            rg = self.run.rig.rigs[(self.run.hand[g], fid)]
            t0 = rg.t
            rg.human = (lambda t: None) if func is None else (lambda t, f=func, t0=t0: f(t - t0))


def run_task(args):
    ex = TaskExp(args)
    records = []
    ex.meta["task_trials"] = records

    def protocol(ex):
        r, a = ex.run, ex.args
        for cond in a.conds:
            KA, KB = {"none": (0.0, 0.0), "uni": (a.K, 0.0), "bi": (a.K, a.K)}[cond]
            r.spring(False)
            r.set_gains_role(KA, KB, a.tau)
            r.msg = f"[조건: {COND_KO[cond]}]  두 사람 모두 손을 펴세요.  치료사 역할은 눈을 가립니다"
            if not r.wait(4.0):
                return
            r.spring(True)
            if not r.wait(2.5):
                return
            for i in range(a.reps):
                name = f"{cond}_{i + 1:02d}"
                ex.sim_all(r.gA, None)
                r.label(trial=name, cond=cond)
                r.msg = f"[{COND_KO[cond]} {i + 1}/{a.reps}]  준비 — 환자 역할: 손을 펴고 기다리세요"
                if not r.wait(random.uniform(a.wait_min, a.wait_max)):
                    return
                while not ex.keys.empty():
                    ex.keys.get_nowait()
                t_go = r.rig_time()
                r.event("GO")
                ex.sim_all(r.gA, lambda t: 0.6 if 0.3 < t < 2.5 else 0.05)
                presses, result, t_done = [], "", float("nan")
                while r.rig_time() - t_go < a.timeout:
                    r.msg = f"[{COND_KO[cond]} {i + 1}/{a.reps}]  ■ 시작 ■  집어서 → 옮기고 → 놓고 → 손 펴기.   끝나면  S = 성공   F = 실패"
                    if r.rig.estop or not r.rig.running:
                        return
                    try:
                        t, k = ex.keys.get(timeout=0.02)
                    except queue.Empty:
                        t, k = None, None
                    if k in ("Return", "KP_Enter"):
                        presses.append(t)
                        r.event("PRESS")
                    elif k in ("s", "S", "f", "F"):
                        result, t_done = ("success" if k in "sS" else "fail"), t
                        break
                    if a.sim:
                        el = r.rig_time() - t_go
                        if cond == "bi" and not presses and el > 1.2:
                            presses.append(r.rig_time())
                        if el > 3.5:
                            result, t_done = "success", r.rig_time()
                            break
                r.event("DONE")
                ex.sim_all(r.gA, None)
                records.append(dict(trial=name, cond=cond, index=i + 1, t_go=t_go, t_done=t_done, result=result or "timeout", presses=presses))
                ex.trials.append(dict(trial=name, cond=cond, K=KA, B=a.tau * KA, flag=0))
                r.label(trial="", cond="")
                if not r.wait(1.0):
                    return
            r.spring(False)
    report(ex.go(protocol, "예비 실험: 집어서 옮기기  (화면은 환자 역할만)"))


def report(folder):
    d, meta, _ = V.load(folder)
    A, B, fids = meta["roles"]["patient"], meta["roles"]["therapist"], meta["fingers"]
    a = meta["args"]
    rec = meta.get("task_trials") or []
    if not rec:
        print("(시행 기록 없음)")
        return
    t = d["t"].to_numpy(float)
    qA = np.nanmean([d[f"{A}_{f}_q"].to_numpy(float) for f in fids], axis=0)          # 환자 역할 손가락들의 평균 굽힘
    rows, fig_done = [], {}
    fig, axes = plt.subplots(1, max(1, len(a["conds"])), figsize=(4.6 * max(1, len(a["conds"])), 3.6), squeeze=False, sharey=True)
    for rc in rec:
        t0 = rc["t_go"]
        t1 = rc["t_done"] if rc["t_done"] == rc["t_done"] else t0 + a["timeout"]
        m = (t >= t0) & (t <= t1)
        pre = (t >= t0 - 0.5) & (t < t0)
        base = float(np.nanmedian(qA[pre])) if pre.any() else float("nan")
        over = np.where(m & (qA > base + a["onset"]))[0]
        onset = float(t[over[0]]) if len(over) else float("nan")
        release = float(t[over[-1]]) if len(over) else float("nan")
        pr = [p for p in rc["presses"] if p is not None]
        hit = [p for p in pr if onset == onset and onset - 0.2 <= p <= onset + a["window"]]
        early = [p for p in pr if onset != onset or p < onset - 0.2]
        row = dict(trial=rc["trial"], cond=rc["cond"], result=rc["result"], task_time_s=float(t1 - t0) if rc["result"] != "timeout" else float("nan"),
                   grasp_onset_s=onset - t0, grasp_hold_s=release - onset, peak_bend_A=float(np.nanmax(qA[m]) - base) if m.any() else float("nan"),
                   detected=int(bool(hit)), latency_s=(hit[0] - onset) if hit else float("nan"), early_presses=len(early), n_presses=len(pr))
        for f in fids:
            xa, xb = d[f"{A}_{f}_q"].to_numpy(float)[m], d[f"{B}_{f}_q"].to_numpy(float)[m]
            ok = np.isfinite(xa) & np.isfinite(xb)
            row[f"{f}_range_A"] = float(np.ptp(xa[ok])) if ok.sum() > 5 else float("nan")
            row[f"{f}_range_B"] = float(np.ptp(xb[ok])) if ok.sum() > 5 else float("nan")
            row[f"{f}_corr_AB"] = float(np.corrcoef(xa[ok], xb[ok])[0, 1]) if ok.sum() > 20 and np.std(xa[ok]) > 1e-4 and np.std(xb[ok]) > 1e-4 else float("nan")
            row[f"{f}_F_B_peak_N"] = float(np.nanmax(np.abs(d[f"{B}_{f}_F"].to_numpy(float)[m]))) if m.any() else float("nan")
            row[f"{f}_F_A_peak_N"] = float(np.nanmax(np.abs(d[f"{A}_{f}_F"].to_numpy(float)[m]))) if m.any() else float("nan")
            row[f"{f}_vision_ok"] = float(min(d[f"{A}_{f}_vision_ok"].to_numpy(float)[m].mean(), d[f"{B}_{f}_vision_ok"].to_numpy(float)[m].mean())) if m.any() else float("nan")
        rows.append(row)
        if rc["cond"] not in fig_done and rc["result"] == "success" and rc["cond"] in a["conds"]:      # 조건마다 첫 성공 시행을 그림으로
            ax = axes[0][a["conds"].index(rc["cond"])]
            w = (t >= t0 - 0.5) & (t <= t1 + 0.3)
            qB = np.nanmean([d[f"{B}_{f}_q"].to_numpy(float) for f in fids], axis=0)
            ax.plot(t[w] - t0, qA[w], color="#2a78d6", label="patient role (mean of fingers)")
            ax.plot(t[w] - t0, qB[w], color="#eb6834", label="therapist role")
            if onset == onset:
                ax.axvline(onset - t0, color="k", ls=":", lw=1)
            for p in pr:
                ax.axvline(p - t0, color="#1baf7a", lw=1.2)
            ax.set_title(f"{rc['cond']}  ({rc['trial']})"); ax.set_xlabel("time from start cue [s]")
            fig_done[rc["cond"]] = True
    axes[0][0].set_ylabel("normalised bend"); axes[0][0].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(folder, "task_example.png"), dpi=130); plt.close(fig)
    per = pd.DataFrame(rows)
    per.to_csv(os.path.join(folder, "task_trials.csv"), index=False)
    summ = []
    for cond, x in per.groupby("cond", sort=False):
        s = dict(cond=cond, n=len(x), success_rate=float((x["result"] == "success").mean()), task_time_median_s=float(x["task_time_s"].median()),
                 detection_rate=float(x["detected"].mean()), latency_median_s=float(x["latency_s"].median()), early_presses=int(x["early_presses"].sum()))
        for f in fids:
            s[f"{f}_range_B"] = float(x[f"{f}_range_B"].mean())
            s[f"{f}_corr_AB"] = float(x[f"{f}_corr_AB"].mean())
            s[f"{f}_F_B_peak_N"] = float(x[f"{f}_F_B_peak_N"].mean())
        summ.append(s)
    res = pd.DataFrame(summ)
    res.to_csv(os.path.join(folder, "task_summary.csv"), index=False)
    lines = ["# 예비 실험: 집어서 옮기기", "", f"폴더 {os.path.basename(folder)} · 시작 {meta.get('start')} · {'가상 모델(--sim)' if meta.get('sim') else '실제 장갑 두 개'}"
             f" · 환자 역할 {A}, 치료사 역할 {B} · 손가락 {', '.join(FNAME[f] for f in fids)} · K {a['K']:g}"
             + ("" if meta.get("completed") else "  · **끝까지 진행되지 않음**") + (f"  · 정지: {meta['estop']}" if meta.get("estop") else ""), "",
             "## 조건별", "", V.md_table(res.round(3)), "",
             "## 읽는 법", "",
             "task_time = '시작'부터 S/F 를 누를 때까지 (누르는 시간 포함 → 조건 사이의 차이로 본다). "
             f"detection_rate = 환자 역할이 집기 시작한 순간(평균 굽힘이 기준보다 {a['onset']:g} 커진 때)의 0.2초 전부터 {a['window']:g}초 뒤 사이에 치료사 역할이 Enter 를 누른 시행의 비율. "
             "none 과 uni 에서는 치료사 역할에게 힘이 가지 않으므로 0 에 가까워야 한다 (높으면 소리·진동·짐작으로 누른 것). "
             "range_B = 그동안 치료사 역할의 손가락이 움직인 범위, corr_AB = 두 사람 굽힘의 상관, F_B_peak = 치료사 역할 쪽 결합력 지령의 최댓값. "
             "한 쌍의 예비 결과이며 힘은 모두 지령이다.", ""]
    r = d[d["phase"] == "run"]
    if len(r) > 100:
        lines += ["## 제어 주기·비전", "", f"- 제어 주기 {1 / r['dt'].median():.0f} Hz (95% {r['dt'].quantile(0.95) * 1e3:.0f} ms 이내)"]
        for n in [f"{g}_{f}" for g in (A, B) for f in fids]:
            lines.append(f"- {n}: 비전 사용 가능 {100 * r[f'{n}_vision_ok'].mean():.1f}%")
        lines.append("")
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    print("\n" + "\n".join(lines))


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "report":
        return report(sys.argv[2])
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--pair", nargs=2, default=["G1:H1", "G2:H2"], metavar="GLOVE:HAND", help="첫째 = 환자 역할, 둘째 = 치료사 역할")
    p.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    p.add_argument("--K", type=float, default=6.0)
    p.add_argument("--tau", type=float, default=0.05, help="B = tau × K [s]")
    p.add_argument("--f-max", type=float, default=4.0, help="손가락마다의 결합력 지령 상한 [N]")
    p.add_argument("--conds", nargs="+", default=["none", "uni", "bi"], choices=["none", "uni", "bi"])
    p.add_argument("--reps", type=int, default=10)
    p.add_argument("--timeout", type=float, default=15.0, help="한 시행의 최대 시간 [s]")
    p.add_argument("--wait-min", type=float, default=1.0); p.add_argument("--wait-max", type=float, default=3.0)
    p.add_argument("--onset", type=float, default=0.12, help="집기 시작으로 보는 굽힘 증가량")
    p.add_argument("--window", type=float, default=2.0, help="집기 시작 뒤 이 시간 안에 누르면 감지로 봄 [s]")
    p.add_argument("--sim", action="store_true"); p.add_argument("--no-gui", action="store_true")
    p.add_argument("--out", default=os.path.join(HERE, "sd_results"))
    sd.add_ctrl_opts(p)
    args = p.parse_args()
    run_task(args)


if __name__ == "__main__":
    main()
