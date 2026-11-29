"""
E1. 안정성 — 떨림 없이 쓸 수 있는 (환자 K, 치료사 K) 영역

떨림 판정은 눈이 아니라 엔코더로 한다:
  두 장갑의 curl 차이 → 3 Hz 이상 성분만 남김(2차 고역 통과) → 그 크기(RMS)가 기준값을 0.25 s 넘으면 불안정.
  불안정이면 결합을 자동으로 끄고(flag=1) 다음 조건으로 넘어간다.

기준값은 장갑마다 다르므로 직접 잰다 (--thr 를 주지 않으면 자동):
  조건마다 가장 작은 K 로 '기준 시행'을 먼저 하고, 그때의 크기(바닥값) × --thr-mult 를 기준값으로 쓴다.

모드 (--mode):
  pair    (기본) 환자 K × 치료사 K 격자. B 는 규칙으로 정한다:  B = B0 · sqrt(K / K0)
  bsweep  기준점 K0 에서 B 만 바꿔 본다 → 가장 빨리 멈추는 B 를 B0 로 고른다 (pair 전에 한 번)
  kb      (이전 방식) 양쪽 같은 K 로 K × B 격자

동작 조건 (--conditions):
  free    : 치료사가 굽혔다 폈다
  clamp   : 환자 쪽 고정, 치료사가 밀었다 풀기
  release : 치료사가 크게 굽혔다가 힘을 '툭' 빼기 (가장 불안정해지기 쉬움)

안전:
  - K 는 작은 값부터. 어떤 (K1, K2) 가 불안정이면 둘 다 그 이상인 칸은 건너뛴다.
  - Space/Esc(가이드 창) 또는 Ctrl+C = 비상정지

혼자, 장갑 하나로 (다른 쪽은 가상 손가락):
  python e1_stability.py --virtual-patient --finger I --params params.json --mode bsweep
  python e1_stability.py --virtual-patient --finger I --params params.json --B0 <위에서 고른 값>
하드웨어 없이 흐름만 확인:
  python e1_stability.py --sim --no-gui --K 0.05 0.1 --duration 4
분석만 다시:
  python e1_stability.py --analyze-only results/e1_stability_xxxx
"""

import os
import math
import argparse

import numpy as np
import pandas as pd

import exp_common as ec
import analysis_common as ac

FC = 3.0          # 떨림으로 보는 주파수 하한 [Hz]
HOLD = 0.25       # 기준값을 이 시간 넘게 넘으면 불안정 [s]
# 코드에 들어 있는 프리셋 (환자 K, 치료사 K) — 안정 영역 그림에 같이 표시
PRESETS = {"patient-led": (0.0, 0.15), "therapist-led": (0.10, 0.06), "constrained": (0.20, 0.10)}


def b_for(K, a):
    """K 에 맞는 B. sqrt: 감쇠비를 일정하게 (B = 2ζ√(K·m) 에서 m 을 모르므로 기준점 하나로 맞춤)."""
    if K <= 0:
        return 0.0
    if a.b_rule == "sqrt":
        return a.B0 * math.sqrt(K / a.K0)
    if a.b_rule == "linear":
        return a.B0 * K / a.K0
    return a.B0


def hp_monitor(thr, stats, fc=FC, hold=HOLD, warm=1.0):
    """curl 차이의 고주파(2차 고역 통과) 크기를 재고, thr 을 hold 초 넘으면 결합을 끈다.
    stats 에는 warm 초 이후의 제곱합/개수/최댓값을 쌓는다 (바닥값 계산용). thr=None 이면 재기만 한다."""
    st = {"x1": None, "y1": 0.0, "y2": 0.0, "ms": 0.0, "over": 0.0, "t": 0.0}
    stats.update(sum=0.0, n=0, peak=0.0)

    def mon(ctl, dt):
        e = ctl.finger("G1").curl - ctl.finger("G2").curl
        if st["x1"] is None:
            st["x1"] = e
        k = 1.0 / (1.0 + 2 * math.pi * fc * dt)
        y1 = k * (st["y1"] + e - st["x1"])
        y2 = k * (st["y2"] + y1 - st["y1"])
        st["x1"], st["y1"], st["y2"] = e, y1, y2
        st["ms"] += (y2 * y2 - st["ms"]) * min(1.0, dt / 0.3)
        st["t"] += dt
        if st["t"] < warm:
            return
        rms = math.sqrt(st["ms"])
        stats["sum"] += y2 * y2
        stats["n"] += 1
        stats["peak"] = max(stats["peak"], rms)
        if thr is None:
            return
        on = ctl.finger("G1").coupling_enabled or ctl.finger("G2").coupling_enabled
        st["over"] = st["over"] + dt if (on and rms > thr) else 0.0
        if st["over"] >= hold:
            ctl.flag = 1
            ctl.labels["event"] = "UNSTABLE_STOP"
            ctl.stop_all()
    return mon


INSTR_PV = {
    "free": "천천히~보통 속도로 굽혔다 폈다 하세요 (상대: 가상 손가락)",
    "clamp": "상대(가상)는 고정 상태. 굽히는 방향으로 밀었다 풀기를 반복하세요",
    "release": "크게 굽혀 힘을 받은 상태에서 손가락 힘을 '툭' 빼기를 3~4회 하세요",
}
INSTR_2P = {
    "free": "두 사람 모두 글러브 착용, 치료사가 천천히~보통 속도로 굽혔다 폈다 하세요",
    "clamp": "환자 쪽(G1) 손가락을 고정 블록에 묶고, 치료사가 굽히는 방향으로 밀었다 풀기를 반복하세요",
    "release": "치료사가 크게 굽혀 힘을 받은 상태에서 손가락 힘을 '툭' 빼기를 3~4회 하세요",
}


def _run_trial(s, cond, trial, K1, B1, K2, B2, thr, msg):
    """한 시행. (불안정 여부, 고주파 크기 RMS) 를 돌려준다."""
    a = s.args
    stats = {}
    s.label(phase="E1", trial=trial, cond=cond, msg=f"{cond}: {msg}")
    s.set_gains(KC1=K1, BC1=B1, KC2=K2, BC2=B2)
    s.ctl.flag = 0
    _sim_behaviour(s, cond)
    with s.ctl.lock:
        s.ctl.monitors[:] = [hp_monitor(thr, stats)]
    if a.auto:
        s.enable("G1", "auto")
        s.enable("G2", "auto")
    s.enable("G1", "coupling")
    s.enable("G2", "coupling")
    s.event("TRIAL_START")
    print(f"\n[{trial}] 환자 K {K1:g} B {B1:.4g} | 치료사 K {K2:g} B {B2:.4g} | 기준 {thr:.4g} | {a.duration:.0f}s")
    ok = s.wait(a.duration, show="진행")
    s.end_trial()
    unstable = s.ctl.flag == 1 or not ok
    s.disable_all()
    if not ok:
        s.clear_estop_interactive()
    rms = math.sqrt(stats["sum"] / stats["n"]) if stats.get("n") else float("nan")
    print(f"  떨림 크기(>3 Hz RMS) {rms:.4f}  최대 {stats.get('peak', float('nan')):.4f}"
          + ("  → 불안정" if unstable else ""))
    if a.feel and not s.sim:
        ans = input("  손에서 떨림을 느꼈나요? [y/N] ").strip().lower()
        s.meta.setdefault("feel", {})[trial] = ans.startswith("y")
    s.wait(a.rest)
    return unstable, rms


def protocol(s):
    a = s.args
    if not a.auto and not s.sim:
        print("\n!! --auto 없이 실행 중: Auto-tensioning 이 꺼져 있습니다. 지령 0 N 인 모터는 손가락이 끌어도 거의 안 돌아가므로")
        print("   손가락을 움직이기 어렵고, 두 텐던이 지도에서 벗어나 양쪽에서 동시에 당겨질 수 있습니다. 보통은 --auto 를 붙이세요.")
        if input("   그래도 계속할까요? [y/N] ").strip().lower() != "y":
            return
    s.run_zero()
    instr = INSTR_PV if s.pv else INSTR_2P
    K1s = sorted(a.K1 if a.K1 else a.K)
    K2s = sorted(a.K2 if a.K2 else a.K)
    s.meta["grid"] = {"mode": a.mode, "K1": K1s, "K2": K2s, "B": a.B, "K0": a.K0, "B0": a.B0,
                      "b_rule": a.b_rule, "conditions": a.conditions, "duration": a.duration}
    s.meta["thr"] = {}
    s.meta["floor"] = {}

    for cond in a.conditions:
        s.ask(f"[조건 {cond}] {instr[cond]}")
        # ── 기준 시행: 가장 작은 K 에서 바닥값을 재고 기준값을 정한다 ──
        if a.thr is None:
            Kb = a.K_base if a.K_base else min([k for k in K1s + K2s if k > 0] or [a.K0])
            _, floor = _run_trial(s, cond, f"{cond}_BASE", Kb, b_for(Kb, a), Kb, b_for(Kb, a),
                                  a.thr_safety, instr[cond])
            if not (floor == floor) or floor <= 0:
                floor = a.thr_min / a.thr_mult
            thr = min(a.thr_safety, max(a.thr_min, a.thr_mult * floor))
            s.meta["floor"][cond] = floor
            print(f"  [{cond}] 바닥값 {floor:.4f} × {a.thr_mult:g} → 기준값 {thr:.4f}")
        else:
            thr = a.thr
        s.meta["thr"][cond] = thr
        s.save_meta()

        if a.mode == "pair":
            pairs = [(k1, k2) for k1 in K1s for k2 in K2s if (k1 > 0 or k2 > 0)]
            pairs.sort(key=lambda p: (p[0] + p[1], max(p)))
            bad = []
            for k1, k2 in pairs:
                if any(k1 >= u1 and k2 >= u2 for u1, u2 in bad):
                    print(f"  [{cond} Kp{k1:g} Kt{k2:g}] 건너뜀 (더 작은 조합에서 불안정)")
                    continue
                un, _ = _run_trial(s, cond, f"{cond}_Kp{k1:g}_Kt{k2:g}", k1, b_for(k1, a), k2, b_for(k2, a),
                                   thr, instr[cond])
                if un:
                    bad.append((k1, k2))
        elif a.mode == "bsweep":
            for B in sorted(a.B):
                _run_trial(s, cond, f"{cond}_B{B:g}", a.K0, B, a.K0, B, thr, instr[cond])
        else:                                   # kb: 양쪽 같은 K, K × B 격자
            for B in a.B:
                stop_at = math.inf
                for K in sorted(a.K):
                    if K > stop_at:
                        print(f"  [{cond} K{K:g} B{B:g}] 건너뜀 (더 작은 K 에서 불안정)")
                        continue
                    un, _ = _run_trial(s, cond, f"{cond}_K{K:g}_B{B:g}", K, B, K, B, thr, instr[cond])
                    if un:
                        stop_at = K


def _sim_behaviour(s, cond):
    if not s.pv:
        return
    p1 = s.ctl.sim.get("G1", s.fid)              # 가상 환자
    p1.mode, p1.k, p1.c_rest = "free", s.args.patient_k, 0.0
    if cond == "clamp":
        p1.mode, p1.clamp_c = "clamp", 0.2
    if not s.sim:
        return
    p2 = s.ctl.sim.get("G2", s.fid)              # (sim 전용) 가상 치료사
    p2.mode = "human"
    t0 = s.ctl.t_now
    if cond == "free":
        p2.human_ref = lambda t: 0.4 + 0.3 * math.sin(2 * math.pi * 0.5 * (t - t0))
    elif cond == "clamp":
        p2.human_ref = lambda t: 0.3 + 0.25 * (1 + math.sin(2 * math.pi * 0.3 * (t - t0)))
    else:
        p2.k, p2.c_rest = 3.0, 0.0       # 힘을 빼면 글러브 탄성으로 펴지는 손

        def ref(t):                      # 2.5 s 주기로 힘 빼기
            ph = (t - t0) % 2.5
            p2.kh = 10.0 if ph < 1.8 else 0.0
            return 0.8
        p2.human_ref = ref


# ── 분석 ──

def _settle(on, hp, fs, thr):
    """힘을 뺀 뒤 떨림이 기준값의 절반 아래로 0.3 s 유지될 때까지 걸린 시간의 중앙값 [s]."""
    env = pd.Series(np.abs(hp)).rolling(int(0.2 * fs), min_periods=1).max().to_numpy()
    _, v = ac.uniform(on, ["G2_curl_vel"], fs)
    vel = v["G2_curl_vel"]
    fall = np.where((vel[1:] < -0.5) & (vel[:-1] >= -0.5))[0]
    st, last = [], -1e9
    for k0 in fall:
        if (k0 - last) / fs < 1.0:
            continue
        last = k0
        calm = env[k0:] < thr / 2
        hold = int(0.3 * fs)
        for j in range(len(calm) - hold):
            if calm[j:j + hold].all():
                st.append(j / fs)
                break
    return float(np.median(st)) if st else float("nan")


def analyze(folder, thr_arg=None):
    folder, logp, meta = ac.resolve_run(folder)
    df = ac.load_log(logp)
    df = df[df["trial"] != ""]
    grid = meta.get("grid", {})
    mode = grid.get("mode", "kb")
    thr_by = meta.get("thr", {})
    feel = meta.get("feel", {})
    fs = 200.0
    rows = []
    for trial, d in df.groupby("trial", sort=False):
        cond = d["cond"].iloc[0]
        thr = thr_arg if thr_arg is not None else float(thr_by.get(cond, 0.03))
        on = d[(d["G1_cpl_on"] == 1) | (d["G2_cpl_on"] == 1)]
        if len(on) < 20:
            on = d
        tu, sig = ac.uniform(on, ["G1_curl", "G2_curl"], fs)
        e = sig["G1_curl"] - sig["G2_curl"] if len(tu) else np.array([])
        hp = ac.highpass(ac.highpass(e, fs, FC), fs, FC) if len(e) else e
        hp_use = hp[int(1.0 * fs):] if len(hp) > int(1.5 * fs) else hp
        fpk, apk = ac.osc_peak(e, fs, 2.0)
        unstable = bool((d["flag"] == 1).any() or (d["estop"] == 1).any())
        settle = _settle(on, hp, fs, thr) if (cond == "release" and len(hp)) else float("nan")
        rows.append(dict(
            trial=trial, cond=cond, base=trial.endswith("_BASE"),
            K_patient=float(d["KC1"].iloc[-1]), B_patient=float(d["BC1"].iloc[-1]),
            K_therapist=float(d["KC2"].iloc[-1]), B_therapist=float(d["BC2"].iloc[-1]),
            stable="N" if unstable else "Y", thr=thr,
            hp_rms=float(np.sqrt(np.mean(hp_use ** 2))) if len(hp_use) else np.nan,
            osc_hz=fpk, osc_amp=apk, settle_s=settle,
            felt=("" if trial not in feel else ("Y" if feel[trial] else "N")),
            dur_s=float(d["t"].iloc[-1] - d["t"].iloc[0])))
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "e1_trials.csv"), index=False)
    run = res[~res["base"]]
    base = res[res["base"]]

    import matplotlib.pyplot as plt
    conds = list(dict.fromkeys(res["cond"]))
    blocks = []
    if len(base):
        b = base[["cond", "K_patient", "hp_rms", "thr"]].rename(
            columns={"K_patient": "K_base", "hp_rms": "floor_rms", "thr": "threshold"})
        blocks.append(("기준 시행 (바닥값과 기준값)", b.round(4)))

    if mode == "pair" and len(run):
        fig, axes = plt.subplots(1, len(conds), figsize=(4.4 * len(conds), 4.0), squeeze=False)
        for ax, c in zip(axes[0], conds):
            r = run[run["cond"] == c]
            for st, col, mk, lab in (("Y", "#2e7d32", "o", "stable"), ("N", "#c62828", "x", "unstable")):
                q = r[r["stable"] == st]
                ax.scatter(q["K_patient"], q["K_therapist"], c=col, marker=mk, s=70, label=lab)
            for i, (name, (kp, kt)) in enumerate(PRESETS.items()):
                ax.scatter([kp], [kt], marker="*", s=160, facecolors="none", edgecolors="#1558C0",
                           linewidths=1.4, label="preset" if i == 0 else None)
                ax.annotate(name, (kp, kt), textcoords="offset points", xytext=(6, 6), fontsize=7)
            ax.set_title(f"E1 stable region — {c}")
            ax.set_xlabel("K patient  [N / spool deg]")
            ax.set_ylabel("K therapist  [N / spool deg]")
            ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.18), ncol=3, frameon=False)
        ac.savefig(fig, folder, "e1_stability_map.png")
        blocks.append(("시행별 결과", run[["cond", "K_patient", "K_therapist", "B_patient", "B_therapist",
                                       "stable", "hp_rms", "osc_hz", "settle_s", "felt"]].round(4)))
        eq = run[(run["K_patient"] == run["K_therapist"]) & (run["stable"] == "Y")]
        if len(eq):
            blocks.append(("조건별 최대 안정 K (양쪽 같을 때)",
                           eq.groupby("cond")["K_patient"].max().rename("K_max_stable").reset_index()))
        allc = run.groupby(["K_patient", "K_therapist"])["stable"].apply(lambda x: (x == "Y").all()).reset_index()
        allc = allc.rename(columns={"stable": "stable_in_all_conditions"})
        blocks.append(("모든 조건에서 안정한 조합", allc))
    elif mode == "bsweep" and len(run):
        fig, axes = plt.subplots(1, 2, figsize=(8.4, 3.4))
        for c in conds:
            r = run[run["cond"] == c].sort_values("B_therapist")
            axes[0].plot(r["B_therapist"], r["hp_rms"], "o-", label=c)
            if r["settle_s"].notna().any():
                axes[1].plot(r["B_therapist"], r["settle_s"], "o-", label=c)
        axes[0].set_xlabel("B  [N·s / spool deg]")
        axes[0].set_ylabel("vibration size (>3 Hz RMS)  [curl]")
        axes[0].legend()
        axes[1].set_xlabel("B  [N·s / spool deg]")
        axes[1].set_ylabel("settle time after release  [s]")
        if axes[1].lines:
            axes[1].legend()
        ac.savefig(fig, folder, "e1_bsweep.png")
        blocks.append(("B 별 결과 (K = K0)", run[["cond", "B_therapist", "stable", "hp_rms", "osc_hz",
                                               "settle_s", "felt"]].rename(columns={"B_therapist": "B"}).round(4)))
        ok = run[run["stable"] == "Y"]
        key = "settle_s" if ok["settle_s"].notna().any() else "hp_rms"
        if len(ok):
            best = ok.groupby("B_therapist")[key].mean().idxmin()
            blocks.append(("추천 B0", f"K0 = {grid.get('K0')} 에서 {key} 가 가장 작은 B = {best:g}. "
                                     f"pair 모드에서 --B0 {best:g} 로 넘긴다."))
    elif len(run):
        fig, axes = plt.subplots(1, len(conds), figsize=(4.0 * len(conds), 3.4), squeeze=False)
        for ax, c in zip(axes[0], conds):
            r = run[run["cond"] == c]
            for st, col, mk, lab in (("Y", "#2e7d32", "o", "stable"), ("N", "#c62828", "x", "unstable")):
                q = r[r["stable"] == st]
                ax.scatter(q["K_patient"], q["B_patient"], c=col, marker=mk, s=60, label=lab)
            ax.set_title(f"E1 stability — {c}")
            ax.set_xlabel("K  [N / spool deg]")
            ax.set_ylabel("B  [N·s / spool deg]")
            ax.legend(loc="upper left")
        ac.savefig(fig, folder, "e1_stability_map.png")
        blocks.append(("시행별 결과", run[["cond", "K_patient", "B_patient", "stable", "hp_rms", "osc_hz",
                                       "settle_s", "felt"]].round(4)))

    hz = meta.get("hz_last", "?")
    vp = "가상 환자 모드: 환자 쪽은 이상적인 가상 손가락이라 결과는 실제로 낀 장갑 쪽 한계다. " \
        if (meta.get("virtual_patient") or meta.get("sim")) else ""
    blocks.append(("메모", f"제어 주기 ≈ {hz} Hz. 판정: curl 차이의 {FC:g} Hz 이상 성분 RMS 가 기준값을 {HOLD:g} s 넘으면 불안정. "
                         f"{vp}K 단위는 스풀 각도 기준 N/deg (× 지도 스팬 → N/curl)."))
    ac.write_summary(folder, "E1 안정성", blocks, {"trials": rows, "thr": thr_by, "floor": meta.get("floor", {})})
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ec.add_common_args(ap)
    ap.add_argument("--mode", default="pair", choices=["pair", "bsweep", "kb"])
    ap.add_argument("--K", type=float, nargs="+", default=[0.02, 0.05, 0.1, 0.2], help="K 단계 (양쪽 공통)")
    ap.add_argument("--K1", type=float, nargs="+", default=None, help="환자 K 단계 (없으면 --K)")
    ap.add_argument("--K2", type=float, nargs="+", default=None, help="치료사 K 단계 (없으면 --K)")
    ap.add_argument("--B", type=float, nargs="+", default=[0.0, 0.001, 0.002, 0.004],
                    help="bsweep / kb 모드에서 바꿔 볼 B")
    ap.add_argument("--K0", type=float, default=0.1, help="B 규칙의 기준점 K")
    ap.add_argument("--B0", type=float, default=0.002, help="B 규칙의 기준점 B (K0 에서의 B)")
    ap.add_argument("--b-rule", default="sqrt", choices=["sqrt", "linear", "fixed"],
                    help="sqrt: B=B0·√(K/K0), linear: B=B0·K/K0, fixed: B=B0")
    ap.add_argument("--conditions", nargs="+", default=["free", "clamp", "release"],
                    choices=["free", "clamp", "release"])
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--rest", type=float, default=2.0)
    ap.add_argument("--thr", type=float, default=None,
                    help="불안정 기준값 [curl]. 주지 않으면 기준 시행에서 자동으로 정한다")
    ap.add_argument("--thr-mult", type=float, default=4.0, help="기준값 = 바닥값 × 이 배수")
    ap.add_argument("--thr-min", type=float, default=0.005, help="기준값 하한 [curl]")
    ap.add_argument("--thr-safety", type=float, default=0.10, help="기준 시행 때 쓰는 안전 상한이자 기준값 상한 [curl]")
    ap.add_argument("--K-base", type=float, default=None, help="기준 시행의 K (없으면 격자의 가장 작은 K)")
    ap.add_argument("--feel", action="store_true", help="시행마다 '손에서 떨림을 느꼈는가'를 물어 기록")
    ap.add_argument("--auto", action="store_true", help="Auto-tensioning 도 같이 켬 (params 의 PID 사용)")
    ap.add_argument("--patient-k", type=float, default=3.0, help="가상 환자 수동 강성 [N/curl]")
    a = ap.parse_args()
    if a.analyze_only:
        analyze(a.analyze_only, a.thr)
        return
    s = ec.Session("e1_stability", a)
    try:
        ec.run_protocol(s, protocol, gui=not a.no_gui)
    finally:
        s.close()
    analyze(s.outdir, a.thr)


if __name__ == "__main__":
    main()
