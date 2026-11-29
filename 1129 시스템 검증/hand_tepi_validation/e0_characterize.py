"""
E0. 기초 특성화 — 이후 모든 실험의 단위 환산

  tension    : 추를 매달아 '전류 지령 장력 → 실제 장력' 보정식과 모터·스풀 마찰을 구한다
               (장력센서 없이: 올라가기 시작하는 장력 T_up, 내려가기 시작하는 장력 T_down
                → 가운데값 = 추 무게, 반폭 = 마찰)
  friction   : 글러브를 더미 손가락에 끼운 무부하 상태에서 굽힘/폄 기동 마찰(breakaway)
  resolution : 지도 + 엔코더 사양으로 해상도 계산, (선택) 비전 각도와 curl 회귀 → deg/curl

예)
  python e0_characterize.py tension  --glove G1 --finger I --tendon FLEX --mass 0.1 0.2 0.5 --reps 3
  python e0_characterize.py friction --glove G1 --finger I --reps 5
  python e0_characterize.py resolution --glove G1 --finger I
  python e0_characterize.py merge results/e0_tension_*/tension_cal.json -o tension_cal_all.json
  python e0_characterize.py resolution --glove G2 --finger I --log results/e3_xxx --vision vision.csv --vision-col index_pip_mcp_sum
"""

import os
import sys
import json
import time
import argparse

import numpy as np

import exp_common as ec
import analysis_common as ac

G = 9.81


# ── 공통: 수동 지령으로 한 모터 램프 ──

def _manual(ctl, f, which, T):
    with ctl.lock:
        ctl.manual = (T, 0.0) if which == "FLEX" else (0.0, T)
        ctl.manual_on = True


def _motor(f, which):
    return f.flex if which == "FLEX" else f.ext


def ramp_until_move(s, f, which, T0, rate, T_cap, move_deg, direction=None, ref_deg=None):
    """T0 에서 rate [N/s] 로 올리거나(rate>0) 내리면서(rate<0) 엔코더가 move_deg 움직이는 순간의 적용 장력.
    direction 이 주어지면 그 부호 방향 이동만 인정. 반환 (T_at_move, 이동 부호, 이동 시작 기준 deg) 또는 None."""
    ctl = s.ctl
    m = _motor(f, which)
    start = m.deg if ref_deg is None else ref_deg
    T = T0
    t_last = time.perf_counter()
    while True:
        now = time.perf_counter()
        T += rate * (now - t_last)
        t_last = now
        if (rate > 0 and T > T_cap) or (rate < 0 and T < 0.0):
            return None
        _manual(ctl, f, which, max(0.0, T))
        d = m.deg - start
        if direction is None and abs(d) >= move_deg:
            return m.applied_N, (1 if d > 0 else -1), start
        if direction is not None and direction * d >= move_deg:
            return m.applied_N, direction, start
        if ctl.estop:
            return None
        if direction is not None and rate < 0:
            # 내리는 중에는 기준을 '가장 많이 감긴 위치'로 갱신 (탄성 되돌림 오판 방지)
            if -direction * d > 0:
                start = m.deg
        time.sleep(0.01)


def _hold(s, f, which, T, sec):
    _manual(s.ctl, f, which, T)
    time.sleep(sec)


def setup_manual(s, gs):
    f = s.ctl.finger(gs)
    with s.ctl.lock:
        s.ctl.stop_all()
        s.ctl.mode = "map"
        s.ctl.cal_finger = f
        s.ctl.manual = (0.0, 0.0)
        s.ctl.manual_on = True
    return f


# ── tension ──

def cmd_tension(args):
    s = ec.Session("e0_tension", args, need_maps=False)
    key = f"{args.glove}_{args.finger}_{args.tendon}"
    rows = []
    try:
        f = setup_manual(s, args.glove)
        s.ask(f"[{key}] 글러브에서 이 텐던을 빼고, 모터 출구 직후 케이블에 추를 매달 준비를 하세요.\n"
              f"  추는 바닥/받침에 살짝 닿아 쉬는 상태에서 시작합니다. 최대 지령 {args.t_cap:.1f} N.")
        for mass in args.mass:
            W = mass * G
            s.ask(f"{mass*1000:.0f} g 추를 거세요 (W = {W:.2f} N)")
            if s.sim:
                s.ctl.sim.weights[key] = {"W": W, "Ff": 0.35, "x": 0.0}
            for r in range(args.reps):
                s.label(phase="tension", trial=f"{mass}kg_r{r+1}")
                _hold(s, f, args.tendon, 0.0, 1.0)
                up = ramp_until_move(s, f, args.tendon, 0.0, args.rate, min(args.t_cap, W * 2 + 2),
                                     args.move_deg)
                if up is None:
                    print("  올라가지 않음 (상한 도달) — 건너뜀")
                    _hold(s, f, args.tendon, 0.0, 1.0)
                    continue
                T_up, sgn, _ = up
                _hold(s, f, args.tendon, T_up, 0.5)
                dn = ramp_until_move(s, f, args.tendon, T_up, -args.rate, args.t_cap,
                                     args.move_deg / 2, direction=-sgn)
                T_dn = dn[0] if dn else float("nan")
                _hold(s, f, args.tendon, 0.0, 1.5)
                rows.append(dict(mass_kg=mass, W_N=W, rep=r + 1, T_up=T_up, T_down=T_dn))
                print(f"  {mass} kg r{r+1}: T_up={T_up:.2f}  T_down={T_dn:.2f}  (지령 N-eq)")
            if s.sim:
                s.ctl.sim.weights.pop(key, None)
    finally:
        s.close()
    analyze_tension(s.outdir, rows, key)


def analyze_tension(folder, rows, key):
    import pandas as pd
    import matplotlib.pyplot as plt
    if not rows:
        print("데이터 없음")
        return
    df = pd.DataFrame(rows)
    df.to_csv(os.path.join(folder, "tension_points.csv"), index=False)
    g = df.groupby("W_N").agg(T_up=("T_up", "mean"), T_down=("T_down", "mean"), n=("rep", "count")).reset_index()
    g["T_mid"] = (g["T_up"] + g["T_down"]) / 2
    g["friction_N"] = (g["T_up"] - g["T_down"]) / 2
    ok = g.dropna()
    alpha, beta = np.polyfit(ok["W_N"], ok["T_mid"], 1) if len(ok) >= 2 else (1.0, 0.0)
    pred = alpha * ok["W_N"] + beta
    r2 = 1 - np.sum((ok["T_mid"] - pred) ** 2) / max(1e-12, np.sum((ok["T_mid"] - ok["T_mid"].mean()) ** 2))
    fric = float(ok["friction_N"].mean())

    fig, ax = plt.subplots(figsize=(4.8, 3.6))
    ax.errorbar(g["W_N"], g["T_mid"], yerr=g["friction_N"], fmt="o", capsize=4, label="T_mid ± friction")
    xs = np.linspace(0, g["W_N"].max() * 1.1, 20)
    ax.plot(xs, alpha * xs + beta, "-", label=f"fit: {alpha:.3f}·W + {beta:.3f}")
    ax.plot(xs, xs, "k:", label="ideal (cmd = true)")
    ax.set_xlabel("Hanging weight W [N]")
    ax.set_ylabel("Commanded tension [N-eq]")
    ax.set_title(f"E0 current→tension: {key}")
    ax.legend()
    ac.savefig(fig, folder, "tension_cal.png")

    cal = {"motors": {key: {"alpha": float(alpha), "beta": float(beta), "r2": float(r2), "friction_N": fric}},
           "note": "T_cmd = alpha * T_true + beta. 보정 장력 = (T_cmd - beta) / alpha"}
    with open(os.path.join(folder, "tension_cal.json"), "w", encoding="utf-8") as fp:
        json.dump(cal, fp, indent=2)
    ac.write_summary(folder, f"E0 전류→장력 보정 ({key})", [
        ("추별 결과 [N]", g.round(3)),
        ("보정식", f"T_cmd = {alpha:.3f} × T_true + {beta:.3f}  (R² = {r2:.3f})\n\n"
                  f"평균 마찰(반폭) = {fric:.3f} N\n\n"
                  f"여러 모터 결과는 tension_cal.json 의 motors 를 하나로 합쳐 --cal 로 넘기면 됩니다."),
    ], cal)


# ── friction ──
# 한 번의 왕복 (손은 힘을 뺀 채로, 자세를 직접 잡을 필요 없음). 캘리브레이션 sweep 과 같은 방식으로 반대쪽을 풀어 준다.
#   0) 늘어짐 감기 : 양쪽 텐던을 작은 장력(--t-takeup)으로 잠깐 당겼다가 0 으로
#   1) 굽힘        : FLEX 를 천천히 올림. EXT 는 'FLEX 가 감긴 만큼만' 풀어 줌 (--payout-ext, 예산 = 비율 × 감긴 양 + 여유)
#   2) 굽힘 풀기   : FLEX 를 천천히 0 N 으로 (--release-rate)
#   3) 폄          : EXT 를 천천히 올림. FLEX 는 '굽힐 때 감은 만큼만' 풀어 줌 (--payout-flex)
#   4) 폄 풀기     : EXT 를 천천히 0 N 으로
# 왜 풀어 줘야 하나 (2026-11-29 02:35 기록): 지령 0 N 인 모터는 손가락이 끌어도 거의 안 돌아간다 (스풀이 사실상 잠김).
#   EXT 5 N 으로 펴는 동안 FLEX 스풀은 881° → 836° 밖에 안 풀림 → 손가락이 두 텐던 사이에 끼어 아프고 펴지지도 않음.
# 왜 예산을 두나 (02:26 기록): 텐던이 팽팽하지 않은데 풀기 지령만 주면 스풀이 혼자 계속 풀린다 (0.2 N → 3초에 2000°).
#   그래서 '당기는 쪽이 움직인 만큼만' 풀고, 그보다 앞서면 풀기를 멈춘다.
# 기동 장력(손가락이 움직이기 시작한 장력) 구하는 법 — 반대쪽을 풀어 주므로 반대쪽 엔코더로는 판정할 수 없다:
#   (a) 꺾이는 점: 당기는 쪽 스풀 각도는 처음엔 케이블/장갑 탄성만큼 천천히 늘다가, 손가락이 움직이면 훨씬 빨리 는다.
#       '장력–스풀 각도' 곡선을 두 직선으로 맞춰 꺾이는 장력을 찾는다 (기울기가 2배 이상 커질 때만 인정).
#   (b) 비전: 관절각 합(0.3 s 중앙값)이 --vis-move-deg 넘게 변해 0.3 s 유지된 순간의 장력 (비전이 켜져 있을 때).

VIS_FINGER = {"I": "index", "M": "middle", "T": "thumb"}
PAYOUT_MARGIN_DEG = 40.0          # 풀기 여유 (제어 코드 sweep 의 EXT_PAYOUT_MARGIN_DEG 와 같은 값)


def vision_total(s):
    """비전이 본 이 손가락의 관절각 합 [deg]. 비전이 없거나 값이 오래됐으면 None."""
    rx = getattr(s, "vision", None)
    if rx is None or rx.latest is None:
        return None
    msg, _ = rx.latest
    if time.time() - msg.get("t", 0) > 0.3:
        return None
    d = msg.get("hands", {}).get(getattr(s.args, "vision_hand", "H1"), {}).get(VIS_FINGER.get(s.fid, "index"))
    if not d:
        return None
    vals = [a if a is not None else b for a, b in zip(d["rel"], d["deg"])]
    return None if any(v is None for v in vals) else float(sum(vals))


def _set(ctl, fN, eN):
    """수동 지령 (FLEX, EXT) [N]. 음수 = 풀기 지령."""
    with ctl.lock:
        ctl.manual = (fN, eN)
        ctl.manual_on = True


def _ramp_to(s, which, T_from, T_to, rate):
    """당기는 쪽 장력을 T_from → T_to 로 rate [N/s] 로 바꿈 (반대쪽은 0 N)."""
    T, t_last = T_from, time.perf_counter()
    while abs(T - T_to) > 1e-3 and not s.ctl.estop:
        now = time.perf_counter()
        step = rate * (now - t_last)
        t_last = now
        T = min(T_to, T + step) if T_to > T else max(T_to, T - step)
        _set(s.ctl, T if which == "FLEX" else 0.0, T if which == "EXT" else 0.0)
        time.sleep(0.01)
    _set(s.ctl, T_to if which == "FLEX" else 0.0, T_to if which == "EXT" else 0.0)


def _ramp_both_to_zero(s, T, sec=0.5):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < sec:
        v = T * (1 - (time.perf_counter() - t0) / sec)
        _set(s.ctl, v, v)
        time.sleep(0.01)
    _set(s.ctl, 0.0, 0.0)


def pull_phase(s, f, which, rate, T_cap, travel_deg, payout, payout_ok, t_taut=0.5):
    """which 쪽을 0 N 에서 천천히 올린다. 반대쪽은 payout_ok(당긴 쪽이 감긴 양, 반대쪽이 풀린 양) 이 참인 동안만
    payout [N-eq] 로 풀어 준다. 당기는 쪽 스풀이 travel_deg 감기거나 T_cap 에 닿으면 끝.
    반환 (표본 배열 [t, 장력, 당긴 쪽 감긴 양, 반대쪽 풀린 양, 비전 각도], 끝 장력, 목표 이동량 도달 여부)."""
    ctl = s.ctl
    anta = f.ext if which == "FLEX" else f.flex
    agon = f.flex if which == "FLEX" else f.ext
    _set(ctl, 0.0, 0.0)
    time.sleep(0.4)
    # 먼저 당기는 쪽의 늘어짐을 감는다 (t_taut 로 당겨서 스풀이 멈출 때까지). 2026-11-29 02:45 기록: 굽힐 때 EXT 를 풀어 준 만큼
    # EXT 가 늘어져 있어서, 폄 시험이 0.35 N 에서 350° 를 헛감고 '다 움직였다'고 끝나 버렸다 → 팽팽해진 뒤부터 잰다.
    a_slack = agon.deg
    _set(ctl, t_taut if which == "FLEX" else 0.0, t_taut if which == "EXT" else 0.0)
    t_tk, calm = time.perf_counter(), 0.0
    while time.perf_counter() - t_tk < 6.0 and not ctl.estop:
        time.sleep(0.05)
        calm = calm + 0.05 if abs(agon.vel) < 20.0 else 0.0
        if calm >= 0.4 and time.perf_counter() - t_tk >= 0.8:
            break
    slack = abs(agon.deg - a_slack)
    a0, n0 = agon.deg, anta.deg
    T, t0 = t_taut, time.perf_counter()
    t_last = t0
    rows, reached = [], False
    while T < T_cap and not ctl.estop:
        now = time.perf_counter()
        T += rate * (now - t_last)
        t_last = now
        wound, unw = abs(agon.deg - a0), abs(anta.deg - n0)
        po = -payout if (payout > 0 and payout_ok(wound, unw)) else 0.0
        _set(ctl, T if which == "FLEX" else po, T if which == "EXT" else po)
        v = vision_total(s)
        rows.append((now - t0, agon.applied_N, wound, unw, float("nan") if v is None else v))
        if wound >= travel_deg:
            reached = True
            break
        time.sleep(0.01)
    _set(ctl, T if which == "FLEX" else 0.0, T if which == "EXT" else 0.0)     # 풀기는 여기서 끝
    time.sleep(0.3)
    return np.array(rows, float).reshape(-1, 5), T, reached, slack


def onset_tension(T, x, deg=5.0):
    """팽팽해진 뒤 당기는 쪽 스풀이 처음 deg 만큼 돈 순간의 장력 (스풀이 돌기 시작한 장력)."""
    i = np.nonzero(x >= deg)[0]
    return float(T[i[0]]) if len(i) else float("nan")


def knee_tension(T, x):
    """장력 T 에 대한 스풀 각도 x 를 '꺾인 직선'(x = a·T + c + b·max(0, T − Tb))으로 맞춰 꺾이는 장력 Tb 를 찾는다.
    꺾인 뒤 기울기가 앞의 2배 이상일 때만 인정. 반환 (Tb, 앞 기울기 deg/N, 뒤 기울기 deg/N)."""
    ok = np.isfinite(T) & np.isfinite(x)
    T, x = T[ok], x[ok]
    if T.size < 40 or T.max() - T.min() < 0.3:
        return float("nan"), float("nan"), float("nan")
    best = (np.inf, float("nan"), 0.0, 0.0)
    for Tb in np.linspace(T.min() + 0.1 * (T.max() - T.min()), T.max() - 0.1 * (T.max() - T.min()), 60):
        M = np.column_stack([T, np.ones_like(T), np.maximum(0.0, T - Tb)])
        coef, *_ = np.linalg.lstsq(M, x, rcond=None)
        sse = float(np.sum((M @ coef - x) ** 2))
        if sse < best[0]:
            best = (sse, float(Tb), float(coef[0]), float(coef[0] + coef[2]))
    _, Tb, k1, k2 = best
    if not (k2 > 2.0 * max(k1, 1e-6) and k2 > 5.0):
        return float("nan"), k1, k2
    return Tb, k1, k2


def vision_break(rows, vis_deg, win=0.3):
    """비전 관절각 합이 처음 값에서 vis_deg 넘게 변해 win 초 유지된 순간의 장력. 없으면 nan. (장력, 처음 각도, 끝 각도)"""
    t, T, v = rows[:, 0], rows[:, 1], rows[:, 4]
    if np.isfinite(v).sum() < 20:
        return float("nan"), float("nan"), float("nan")
    vm = np.array([np.nanmedian(v[(t >= ti - win) & (t <= ti)]) if np.isfinite(v[(t >= ti - win) & (t <= ti)]).any() else np.nan
                   for ti in t])
    v0 = np.nanmedian(v[t <= t[0] + 0.6])
    v1 = np.nanmedian(v[t >= t[-1] - 0.4])
    over = np.abs(vm - v0) >= vis_deg
    for i in np.nonzero(over)[0]:
        j = np.searchsorted(t, t[i] + win)
        if j < len(t) and np.all(over[i:j + 1]):
            return float(T[i]), float(v0), float(v1)
    return float("nan"), float(v0), float(v1)


def _map_span(args):
    """지도에서 (FLEX 스풀 스팬, EXT 스풀 스팬) [deg]. 지도가 없으면 None."""
    try:
        with open(os.path.join(args.map_dir, f"{args.glove}.json"), "r", encoding="utf-8") as fp:
            last = json.load(fp)["fingers"][args.finger]["raw_flexion"][-1]
        return abs(float(last[1])), abs(float(last[2]))
    except Exception:                                    # noqa: BLE001
        return None


def cmd_friction(args):
    s = ec.Session("e0_friction", args, need_maps=False)
    rows, curves = [], {}
    span = (ec.SimPlant.SF, ec.SimPlant.SE) if args.sim else _map_span(args)
    if span is None:
        print("(지도를 못 읽음 → 스팬 750° 로 가정. --map-dir 확인)")
        span = (750.0, 750.0)
    sf, se = span
    ratio_ef = se / max(sf, 1.0)                         # FLEX 1° 감길 때 EXT 가 풀려야 하는 양
    trav = {"FLEX": sf * args.travel, "EXT": se * args.travel}
    try:
        f = setup_manual(s, args.glove)
        if s.sim:
            sim_f = s.ctl.sim.get(args.glove, args.finger)
            sim_f.mode, sim_f.k, sim_f.fric, sim_f.c_rest = "free", 0.0, 0.6, 0.0
        s.ask(f"[{args.glove}-{args.finger}] 장갑을 끼고 손가락을 편 채 손 힘을 완전히 빼세요.\n"
              f"  모터가 천천히 굽혔다가(최대 {args.t_cap:.1f} N) 풀고, 다시 폅니다(최대 {args.t_cap_ext:.1f} N). "
              f"{args.reps}회 반복. 불편하면 Space/Esc.")
        for r in range(args.reps):
            if s.ctl.estop:
                break
            # 0) 늘어짐 감기: 두 스풀이 멈출 때까지 (최소 1 s, 최대 6 s)
            s.label(phase="friction", trial=f"takeup_r{r+1}", msg=f"{r+1}/{args.reps}: 텐던 늘어짐 감는 중")
            _set(s.ctl, args.t_takeup, args.t_takeup)
            t_tk, calm = time.perf_counter(), 0.0
            while time.perf_counter() - t_tk < 6.0 and not s.ctl.estop:
                time.sleep(0.05)
                calm = calm + 0.05 if max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0 else 0.0
                if calm >= 0.4 and time.perf_counter() - t_tk >= 1.0:
                    break
            _ramp_both_to_zero(s, args.t_takeup)
            time.sleep(0.8)
            flex_start = f.flex.deg                      # 이번 굽힘의 시작점 (폄 때 FLEX 를 여기까지만 되푼다)
            for which in ("FLEX", "EXT"):
                s.label(phase="friction", trial=f"{which}_r{r+1}",
                        msg=f"{r+1}/{args.reps}: {'굽히는' if which == 'FLEX' else '펴는'} 중 — 힘 빼고 가만히")
                s.event("PULL_START")
                if which == "FLEX":
                    ok_fn = lambda wound, unw: unw < ratio_ef * wound + PAYOUT_MARGIN_DEG
                    data, T, reached, slack = pull_phase(s, f, "FLEX", args.rate, args.t_cap, trav["FLEX"], args.payout_ext,
                                                         ok_fn, args.t_takeup)
                    flex_sign = 1.0 if f.flex.deg >= flex_start else -1.0
                else:
                    ok_fn = lambda wound, unw: flex_sign * (f.flex.deg - flex_start) > -PAYOUT_MARGIN_DEG
                    data, T, reached, slack = pull_phase(s, f, "EXT", args.rate, args.t_cap_ext, trav["EXT"], args.payout_flex,
                                                         ok_fn, args.t_takeup)
                s.event("PULL_END")
                s.label(trial=f"{which}_release_r{r+1}", msg=f"{r+1}/{args.reps}: 천천히 푸는 중")
                _ramp_to(s, which, T, 0.0, args.release_rate)            # 다음 동작 전에 천천히 0 N 으로
                time.sleep(args.settle)
                Tk, k1, k2 = knee_tension(data[:, 1], data[:, 2]) if len(data) else (float("nan"),) * 3
                Tv, v0, v1 = vision_break(data, args.vis_move_deg) if len(data) else (float("nan"),) * 3
                To = onset_tension(data[:, 1], data[:, 2]) if len(data) else float("nan")
                res = dict(tendon=which, rep=r + 1, T_onset=To, T_break_knee=Tk, T_break_vision=Tv, T_end=float(T),
                           slack_taken_deg=float(slack),
                           wound_deg=float(data[-1, 2]) if len(data) else float("nan"),
                           antagonist_unwound_deg=float(data[-1, 3]) if len(data) else float("nan"),
                           reached=bool(reached), slope_before_deg_per_N=k1, slope_after_deg_per_N=k2,
                           vis_before=v0, vis_end=v1, vis_change_deg=v1 - v0)
                rows.append(res)
                curves[f"{which}_r{r+1}"] = data
                print(f"  {which} r{r+1}: 스풀 돌기 시작 {To:.2f} N,  기동 {Tk:.2f} N (꺾이는 점) / {Tv:.2f} N (비전),  끝 {T:.2f} N,  "
                      f"먼저 감은 늘어짐 {slack:.0f}°,  "
                      f"감긴 양 {res['wound_deg']:.0f}°, 반대쪽 풀린 양 {res['antagonist_unwound_deg']:.0f}°"
                      + ("" if reached else " (목표 이동량 못 채움)")
                      + (f",  비전 각도 변화 {v1 - v0:+.0f}°" if v1 == v1 and v0 == v0 else ""))
            s.end_trial()
    finally:
        s.close()
    import pandas as pd
    import matplotlib.pyplot as plt
    df = pd.DataFrame(rows)
    if df.empty:
        print("데이터 없음")
        return
    df.to_csv(os.path.join(s.outdir, "friction_points.csv"), index=False)
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
    for ax, which in zip(axes, ("FLEX", "EXT")):
        for name, d in curves.items():
            if name.startswith(which) and len(d):
                ax.plot(d[:, 1], d[:, 2], lw=0.9, label=name)
        for _, r_ in df[df["tendon"] == which].iterrows():
            if r_["T_break_knee"] == r_["T_break_knee"]:
                ax.axvline(r_["T_break_knee"], color="k", ls=":", lw=0.8)
        ax.set_xlabel(f"{which} tension command [N]")
        ax.set_ylabel(f"{which} spool wound [deg]")
        ax.set_title(f"E0 friction: {which} pull (dotted = knee)")
        ax.legend(fontsize=7)
    ac.savefig(fig, s.outdir, "friction_curves.png")
    g = df.groupby("tendon").agg(onset_median=("T_onset", "median"), slack_deg=("slack_taken_deg", "median"),
                                 knee_median=("T_break_knee", "median"), knee_sd=("T_break_knee", "std"),
                                 knee_n=("T_break_knee", "count"), vision_median=("T_break_vision", "median"),
                                 vision_n=("T_break_vision", "count"), T_end_mean=("T_end", "mean"),
                                 reached=("reached", "sum"), vis_change_deg=("vis_change_deg", "median")).reset_index()
    brk = {}
    for _, r_ in g.iterrows():
        v = r_["knee_median"] if r_["knee_median"] == r_["knee_median"] else r_["vision_median"]
        brk[r_["tendon"]] = None if v != v else float(v)
    data = {"glove": args.glove, "finger": args.finger, "payout_ext_N": args.payout_ext, "payout_flex_N": args.payout_flex,
            "travel_target_deg": trav, "breakaway_N": brk}
    with open(os.path.join(s.outdir, "friction.json"), "w", encoding="utf-8") as fp:
        json.dump(data, fp, indent=2)
    ac.write_summary(s.outdir, f"E0 기동 마찰 ({args.glove}-{args.finger})", [
        ("기동 장력 [N-eq]", g.round(3)),
        ("시행별", df.round(2)),
        ("조건", f"반대쪽 풀기: 굽힐 때 EXT {args.payout_ext:g} N, 펼 때 FLEX {args.payout_flex:g} N (당기는 쪽이 움직인 만큼만). "
                 f"장력 상승 {args.rate:g} N/s, 상한 굽힘 {args.t_cap:g} N / 폄 {args.t_cap_ext:g} N."),
        ("읽는 법", "onset = 팽팽해진 뒤 당기는 쪽 스풀이 돌기 시작한 장력 (5°). slack = 그 전에 헛감은 늘어짐. knee = '장력–스풀 각도' 곡선이 꺾이는 장력 (그 전에는 케이블·장갑 탄성만 늘어나고, 그 뒤부터 손가락이 움직임). "
                  "vision = 비전 관절각 합이 변하기 시작한 장력. 둘이 비슷하면 믿을 만함. 이 값보다 작은 결합력은 손가락을 움직이지 못한다 "
                  "= 느낄 수 있는 힘의 바닥. 굽힘/폄 차이가 라우팅 마찰 비대칭. slope_before = 움직이기 전 탄성(°/N). "
                  "reached 가 시행 수보다 작으면 상한 안에서 목표만큼 못 움직인 것 → --travel 을 줄이거나 상한을 올릴 것."),
    ], data)


# ── resolution ──

def cmd_resolution(args):
    mod = ec.load_control_module(args.ctrl)
    path = os.path.join(args.map_dir, f"{args.glove}.json")
    if args.sim:
        sf, se = ec.SimPlant.SF, ec.SimPlant.SE
    else:
        with open(path, "r", encoding="utf-8") as fp:
            saved = json.load(fp)["fingers"][args.finger]
        m = mod.TendonMap()
        m.load_data(saved)
        sf, se = m._sf, m._se
    cnt_deg = 360.0 / (mod.ENCODER_PPR * 4)
    res = {
        "glove": args.glove, "finger": args.finger,
        "spool_deg_per_count": cnt_deg,
        "cable_mm_per_count": cnt_deg * mod.DEG_TO_MM,
        "flex_span_deg": sf, "ext_span_deg": se,
        "rom_mm_flex": abs(sf) * mod.DEG_TO_MM,
        "curl_per_count_flex": cnt_deg / abs(sf),
        "curl_per_count_ext": cnt_deg / abs(se),
        "control_period_s": mod.CTRL_PERIOD,
    }
    blocks = [("엔코더·지도 기반 해상도", "\n".join(f"- {k}: {v:.5g}" if isinstance(v, float) else f"- {k}: {v}"
                                          for k, v in res.items()))]
    os.makedirs(args.out, exist_ok=True)
    folder = os.path.join(args.out, f"e0_resolution_{args.glove}{args.finger}_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(folder, exist_ok=True)

    if args.log and args.vision:
        _, logp, _ = ac.resolve_run(args.log)
        df = ac.load_log(logp)
        df = ac.attach_vision(df, args.vision, args.vision_col)
        c = df[f"{args.glove}_curl"].to_numpy(float)
        v = df["vision_deg"].to_numpy(float)
        ok = ~(np.isnan(c) | np.isnan(v))
        if ok.sum() > 20:
            k, b = np.polyfit(c[ok], v[ok], 1)
            pred = k * c[ok] + b
            r2 = 1 - np.sum((v[ok] - pred) ** 2) / np.sum((v[ok] - v[ok].mean()) ** 2)
            resid = float(np.std(v[ok] - pred))
            res.update(deg_per_curl=float(k), vision_offset_deg=float(b), vision_r2=float(r2),
                       vision_resid_sd_deg=resid,
                       joint_deg_per_count=float(k * res["curl_per_count_flex"]))
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(4.6, 3.6))
            ax.plot(c[ok][::5], v[ok][::5], ".", ms=2, alpha=0.5, label="samples")
            xs = np.linspace(np.nanmin(c[ok]), np.nanmax(c[ok]), 20)
            ax.plot(xs, k * xs + b, "r-", label=f"{k:.1f} deg/curl, R²={r2:.2f}")
            ax.set_xlabel(f"{args.glove} curl (encoder map)")
            ax.set_ylabel(f"Vision {args.vision_col} [deg]")
            ax.legend()
            ac.savefig(fig, folder, "curl_vs_vision.png")
            blocks.append(("비전 대비 curl", f"- deg_per_curl = {k:.2f} (R² {r2:.3f}, 잔차 SD {resid:.2f}°)\n"
                                           f"- 관절각 해상도 ≈ {res['joint_deg_per_count']:.3f}°/count\n"
                                           f"- E7 의 --deg-per-curl 에 이 값을 넣으세요."))
    with open(os.path.join(folder, "resolution.json"), "w", encoding="utf-8") as fp:
        json.dump(res, fp, indent=2)
    ac.write_summary(folder, f"E0 해상도 ({args.glove}-{args.finger})", blocks, res)


def cmd_merge(args):
    allm = {}
    for p in args.files:
        with open(p, "r", encoding="utf-8") as fp:
            allm.update(json.load(fp).get("motors", {}))
    with open(args.output, "w", encoding="utf-8") as fp:
        json.dump({"motors": allm, "note": "T_cmd = alpha * T_true + beta"}, fp, indent=2)
    print(f"{len(allm)}개 모터 → {args.output}: {', '.join(allm)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    t = sub.add_parser("tension")
    ec.add_common_args(t)
    t.add_argument("--glove", default="G1", choices=("G1", "G2"))
    t.add_argument("--tendon", default="FLEX", choices=("FLEX", "EXT"))
    t.add_argument("--mass", type=float, nargs="+", default=[0.1, 0.2, 0.5], help="kg")
    t.add_argument("--reps", type=int, default=3)
    t.add_argument("--rate", type=float, default=0.3, help="N/s 램프 속도")
    t.add_argument("--move-deg", type=float, default=4.0, help="움직임 판정 스풀 각도")
    t.add_argument("--t-cap", type=float, default=12.0, help="지령 상한 N (IRB 20 N 이하)")
    t.set_defaults(fn=cmd_tension)

    fr = sub.add_parser("friction")
    ec.add_common_args(fr)
    fr.add_argument("--glove", default="G1", choices=("G1", "G2"))
    fr.add_argument("--reps", type=int, default=5)
    fr.add_argument("--rate", type=float, default=0.2, help="당기는 장력을 올리는 속도 [N/s]")
    fr.add_argument("--release-rate", type=float, default=0.5, help="당긴 장력을 0 으로 푸는 속도 [N/s]")
    fr.add_argument("--travel", type=float, default=0.35,
                    help="당기는 쪽 스풀이 지도 스팬의 이 비율만큼 감기면 끝 (0.35 = ROM 의 약 35%%)")
    fr.add_argument("--t-cap", type=float, default=5.0, help="굽힘(FLEX) 장력 상한 [N]")
    fr.add_argument("--t-cap-ext", type=float, default=4.0, help="폄(EXT) 장력 상한 [N]")
    fr.add_argument("--payout-ext", type=float, default=0.2, help="굽힐 때 EXT 를 풀어 주는 지령 [N-eq] (sweep 의 'Ext 풀기')")
    fr.add_argument("--payout-flex", type=float, default=0.3, help="펼 때 FLEX 를 풀어 주는 지령 [N-eq] (sweep 의 'Flex 풀기')")
    fr.add_argument("--vis-move-deg", type=float, default=8.0, help="비전으로 기동을 볼 때의 관절각 합 변화 [deg]")
    fr.add_argument("--t-takeup", type=float, default=0.5, help="매 회 시작 때 양쪽 텐던 늘어짐을 감는 장력 [N]")
    fr.add_argument("--settle", type=float, default=1.0, help="풀고 난 뒤 기다리는 시간 [s]")
    fr.set_defaults(fn=cmd_friction)

    rs = sub.add_parser("resolution")
    ec.add_common_args(rs)
    rs.add_argument("--glove", default="G1", choices=("G1", "G2"))
    rs.add_argument("--log", default=None, help="curl 이 기록된 실험 로그 (비전 회귀용)")
    rs.add_argument("--vision", default=None, help="비전 CSV (unix_time_s + 각도 열)")
    rs.add_argument("--vision-col", default="angle_deg")
    rs.set_defaults(fn=cmd_resolution)

    mg = sub.add_parser("merge", help="모터별 tension_cal.json 합치기")
    mg.add_argument("files", nargs="+")
    mg.add_argument("-o", "--output", default="tension_cal_all.json")
    mg.set_defaults(fn=cmd_merge)

    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
