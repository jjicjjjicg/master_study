"""
integrated_eval.py — 단계 3: 비전-모터 통합 시스템 평가 (제어 주기, auto-tensioning, 양방향 제어의 부드러움, K 대 힘)

  timing    S1 제어 주기: 힘 없이 따라가기만 하며 손가락을 자유롭게 움직임 (채널 수를 바꿔 가며 반복 → compare)
  tension   S2 auto-tensioning: 스프링 없이 목표선을 따라 굽혔다 펴기 (0.25 / 0.5 / 1 Hz) — 힘이 없는 텐던이 굽힘을 따라오는가
  smooth    S3 양방향 제어의 부드러움: '밀면 밀리는' 가상 상대와 연결하고 굽혀서 버텼다 펴기. --ab 면 제어 옵션(기본 ↔ ctrl-v2)을 번갈아
  kforce    S4 K 대 힘: 고정된 벽(가상 상대)을 천천히 밀었다 풀기, K 를 바꿔 가며 — 설정 K 만큼의 힘이 모터 지령으로 나가는가
  report <폴더>          다시 분석 (기본: 가장 최근)
  compare <폴더> ...     결과 나란히 비교

비전(start_vision.bat)을 먼저 켜고 손을 편 채 O. 쓰는 손가락마다 길이 지도가 있어야 함 (단계 2 의 calib).
    python integrated_eval.py timing  --fingers T I M
    python integrated_eval.py timing  --fingers T I M --also-open G1        # 안 낀 장갑의 채널까지 열어 12채널일 때의 주기
    python integrated_eval.py tension --fingers T I M
    python integrated_eval.py smooth  --fingers I --K 8 --ab
    python integrated_eval.py kforce  --fingers I --Ks 3 6 10 15
    (어느 명령이든 --sim --no-gui 를 붙이면 하드웨어 없이 흐름만)
결과: 이 폴더의 결과/ 아래.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import evalkit as ek                    # noqa: E402

OUT = os.path.join(HERE, "결과")
pd, np, plt = ek.pd, ek.np, ek.plt


# ═══════════════════════════════════════════════════════ S1 제어 주기
def cmd_timing(a, _):
    def protocol(ex):
        ex.trial("follow", "follow", "힘 없이 따라가기: 손가락을 자유롭게 굽혔다 펴세요 (천천히 ↔ 빠르게 섞어서)", a.seconds, spring=False,
                 human=ek.sine(0.4, 0.3, 0.5))
    report(ek.run_experiment("s1_timing", a, OUT, protocol, "S1 제어 주기"))


# ═══════════════════════════════════════════════════════ S2 auto-tensioning
def cmd_tension(a, _):
    def protocol(ex):
        for fr in a.freqs:
            if not ex.trial(f"off_f{fr:g}", "off", f"스프링 없음: 목표(검은 막대)를 따라 굽혔다 펴세요 ({fr:g} Hz)", a.cycles / fr + 1.5, spring=False,
                            target=ek.sine(a.mid, a.amp, fr), info=dict(freq=fr)):
                return
    report(ek.run_experiment("s2_tension", a, OUT, protocol, "S2 auto-tensioning (스프링 없음)"))


# ═══════════════════════════════════════════════════════ S3 양방향 제어의 부드러움
def partner_b(a, K):
    """가상 상대(질량 0.25, 스프링 partner_k)의 감쇠. --partner-b 가 없으면 결합 스프링 K 와 합쳐 딱 안 출렁이는 값(임계 감쇠 × --partner-zeta).
    (2026-12-06: 감쇠 1.0 으로는 상대가 1.5~1.7 Hz 로 출렁였다 — 중지 K 15: 상대가 1.5 초 사이에 0.38 → 0.58 → 0.23 → 0.87,
     그 힘이 내 손가락을 다시 끌어 화면 막대가 왔다 갔다 함. 임계 감쇠는 2·sqrt((K + partner_k)·질량) = K 15 에서 4.5, K 25 에서 5.5)"""
    if a.partner_b is not None:
        return a.partner_b
    return a.partner_zeta * 2.0 * ((K + a.partner_k) * 0.25) ** 0.5


def cmd_smooth(a, _):
    sd, _V = ek._ctrl()
    func, per = ek.hold_cycle(a.c_lo, a.c_hi, a.up, a.hold, a.down, a.rest)
    base = dict(taut_hold=False, soft_switch=0.0, pay_assist=0.0, fol_db_flex=None, enc_switch=0.0, ext_passive=False, pay_lead=0.0)
    cur = dict(sd.CTRL)                                                  # 명령줄에서 준 옵션 (--ctrl-v2 등)

    def protocol(ex):
        cur.update(sd.CTRL)
        blocks = [("base", base), ("v2", dict(sd.CTRL_V2))] * a.blocks if a.ab else [("cur", dict(cur))] * a.blocks
        ex.meta.update(cycle=dict(period=per, up=a.up, hold=a.hold, down=a.down, rest=a.rest, lo=a.c_lo, hi=a.c_hi), ab=bool(a.ab))
        names = ex.run.names
        for i, (opt, ctrl) in enumerate(blocks):
            tag = {"base": "옵션 없음", "v2": "ctrl-v2", "cur": ""}[opt]
            if not ex.trial(f"b{i + 1:02d}_{opt}", opt, f"상대(밀면 밀림)와 연결 {tag}: 목표를 따라 굽혀서 버텼다가 천천히 펴세요", per * a.reps,
                            gains={g: ek.finger_K(a, g) for g in names}, partners={g: f"spring:{a.partner_k}:{a.c_lo}:{partner_b(a, ek.finger_K(a, g)):.2f}" for g in names},
                            target=func, info=dict(block=i + 1, opt=opt), ctrl=ctrl):
                return
    report(ek.run_experiment("s3_smooth", a, OUT, protocol, "S3 양방향 제어의 부드러움"))


def smooth_extra(res, d, meta):
    """폄 구간만 따로: 버티다가 펴기 시작할 때 '뚝' 끊기는가 (README 의 문제 구간)."""
    cy = meta.get("cycle")
    if not cy or not len(res):
        return []
    rows = []
    for tr in [t for t in dict.fromkeys(d["trial"]) if t]:
        r = d[d["trial"] == tr]
        t = (r["t"] - r["t"].iloc[0]).to_numpy(float)
        ph = t % cy["period"]
        down = (ph >= cy["up"] + cy["hold"] - 0.3) & (ph < cy["up"] + cy["hold"] + cy["down"] + 0.5)
        hold = (ph >= cy["up"] + 0.3 * cy["hold"]) & (ph < cy["up"] + cy["hold"])
        for g in [c[:-len("_vision_deg")] for c in d.columns if c.endswith("_vision_deg")]:
            q, fN = r[f"{g}_q"].to_numpy(float), r[f"{g}_flex_N"].to_numpy(float)
            F = r[f"{g}_F"].to_numpy(float)
            if down.sum() < 50:
                continue
            rep = (t // cy["period"]).astype(int)
            sj, drop, lag = [], [], []
            for k in np.unique(rep[down]):
                m = down & (rep == k)
                if m.sum() < 30:
                    continue
                sm = ek.smooth_metrics(t[m], q[m])
                sj.append(sm["stall_jumps_per_min"] * (t[m][-1] - t[m][0]) / 60.0)
                drop.append(float(np.max(-np.diff(np.clip(fN[m], 0, None)))) if m.sum() > 2 else np.nan)   # FLEX 가 '당기던 힘'이 한 틱에 떨어진 최대 크기 (풀기 지령은 뺌)
                err = (r["ref"].to_numpy(float)[m] - q[m])
                lag.append(float(np.nanmax(-err)))                                           # 목표가 내려가는데 손가락이 못 내려온 최대 차이
            rows.append(dict(trial=tr, opt=r["cond"].iloc[0], finger=g, ext_stall_jumps_per_rep=float(np.mean(sj)) if sj else np.nan,
                             flex_cmd_drop_max_N=float(np.nanmean(drop)) if drop else np.nan, ext_lag_max=float(np.nanmean(lag)) if lag else np.nan,
                             hold_F_mean_N=float(np.mean(F[hold])) if hold.any() else np.nan,
                             hold_flex_N=float(np.mean(fN[hold])) if hold.any() else np.nan,
                             hold_ext_N=float(np.mean(r[f"{g}_ext_N"].to_numpy(float)[hold])) if hold.any() else np.nan,
                             hold_q_sd=float(np.std(q[hold])) if hold.any() else np.nan))
    per = pd.DataFrame(rows)
    out = [("폄 구간 (버티다 펴기)", per.round(3)),
           ("읽는 법", "ext_stall_jumps_per_rep = 펴는 동안 '멈췄다 툭' 한 횟수(1회 반복당). flex_cmd_drop_max = 펴는 동안 FLEX 가 당기던 힘이 한 틱에 떨어진 최대 크기 "
                     "(11/30 기록에서는 0.9 → 0 N 이 원인이었음. soft-switch 가 켜지면 작아져야 함). ext_lag_max = 목표선이 내려가는데 손가락이 덜 내려온 최대 차이(굽힘 단위). "
                     "hold_* = 굽혀서 버티는 구간의 평균: hold_F 는 스프링 힘(− = 폄 쪽으로 되당김), hold_flex_N 은 그동안 FLEX 에 남아 있는 지령(작을수록 좋음), hold_q_sd 는 버티는 동안의 떨림.")]
    if len(per) and per["opt"].nunique() > 1:
        num = [c for c in per.columns if c not in ("trial", "opt", "finger")]
        agg = per.groupby(["finger", "opt"], sort=False)[num].mean().reset_index()
        keys = [c for c in ("stall_jumps_per_min", "hf_ratio", "sparc", "flex_cmd_steps_per_s", "resist_mean_N", "payout_late_flex_share", "track_rmse") if c in res.columns]
        agg2 = res.groupby(["finger", "cond"], sort=False)[keys].mean().reset_index().rename(columns={"cond": "opt"})
        out.append(("옵션별 평균 (기본 ↔ ctrl-v2)", agg.merge(agg2, on=["finger", "opt"], how="left").round(3)))
    return out


# ═══════════════════════════════════════════════════════ S4 K 대 힘
def cmd_kforce(a, _):
    per = 1.0 / a.freq

    def protocol(ex):
        names = ex.run.names
        for K in a.Ks:
            if not ex.trial(f"K{K:g}", "clamp", f"고정된 벽(굽힘 {a.wall:g}): 목표를 천천히 따라가며 밀었다 푸세요  K {K:g}", per * a.cycles,
                            gains={g: K for g in names}, partners={g: f"clamp:{a.wall}" for g in names},
                            target=ek.triangle(a.c_lo, a.c_hi, per), info=dict(K_set=K)):
                return
    report(ek.run_experiment("s4_kforce", a, OUT, protocol, "S4 K 대 힘"))


def kforce_extra(res, d, meta):
    if not len(res) or "slope_F" not in res:
        return []
    r = res[res["K"] > 0]
    try:
        names = list(dict.fromkeys(r["finger"]))
        fmax = (meta.get("args") or {}).get("f_max", 4.0)
        db = (meta.get("constants") or {}).get("DEADBAND", 0.02)
        fig, axes = plt.subplots(1, len(names) + 1, figsize=(4.4 * (len(names) + 1), 3.8), squeeze=False)
        for ax, g in zip(axes[0], names):
            cols = plt.cm.viridis(np.linspace(0.1, 0.9, max(1, r["trial"].nunique())))
            for c, tr in zip(cols, dict.fromkeys(r["trial"])):
                x = d[(d["trial"] == tr) & (d["level"] > 0.98)]
                pq, _ = ek.partner_cols(x, g)
                dq = pq - x[f"{g}_q"].to_numpy(float)
                K = float(x[f"{g}_K"].iloc[-1])
                ax.plot(dq, (x[f"{g}_flex_N"] - x[f"{g}_ext_N"]).to_numpy(float), ".", ms=1.2, color=c, alpha=0.5)
                xs = np.linspace(np.nanmin(dq), np.nanmax(dq), 30)
                ax.plot(xs, np.clip(K * (xs - np.clip(xs, -db, db)), -fmax, fmax), "-", lw=1, color=c, label=f"K {K:g} (set)")
            ax.set_title(f"{g}: applied command (FLEX − EXT) vs bend difference"); ax.set_xlabel("partner bend − my bend"); ax.set_ylabel("command [N]"); ax.legend(fontsize=7)
        ax = axes[0][-1]
        for g in names:
            x = r[r["finger"] == g]
            ax.plot(x["K"], x["slope_F"], "o-", label=f"{g} spring-damper command")
            ax.plot(x["K"], x["slope_applied"], "s--", label=f"{g} applied")
        lim = [0, float(r["K"].max()) * 1.1]
        ax.plot(lim, lim, "k:", lw=1)
        ax.set_xlabel("K set [N per full bend]"); ax.set_ylabel("measured slope"); ax.set_title("set K vs measured slope"); ax.legend(fontsize=7)
        fig.tight_layout(); fig.savefig(os.path.join(meta["_folder"], "kforce.png"), dpi=130); plt.close(fig)
    except Exception as e:                                               # noqa: BLE001
        print(f"(kforce 그림 실패: {e})")
    tab = r[["finger", "K", "slope_F", "ratio_F", "slope_applied", "ratio_applied", "F_abs_max_N", "saturated_share", "agon_delivery", "cocontract_share"]]
    return [("K 별 요약", tab.round(3)),
            ("판정", "ratio_F 0.9~1.1 이면 설정한 K 대로 지령이 계산된 것. ratio_applied 가 그보다 작으면 실제 출력 단계(넘겨받기 상한 F_HANDOVER 1.2 N, 과속 감쇠, 변화율 제한)에서 깎인 것. "
                     "K × (목표가 벽을 넘는 최대 깊이) 가 힘 상한(--f-max)을 넘는 K 에서는 saturated_share 가 커지고 기울기가 눕는 게 정상. "
                     "여기까지는 '모터 지령'이다. 손끝에 실제로 걸리는 힘은 단계 4 (로드셀)에서 잰다.")]


# ═══════════════════════════════════════════════════════ 분석
def report(folder):
    d, meta, _ = ek.load_log(folder)
    kind = meta.get("experiment", os.path.basename(folder))
    if kind.startswith("s1"):
        def extra(res, d_, meta_):
            return [("읽는 법", "제어 주기 목표는 125 Hz(8 ms). 채널 수(손가락 수 × 2, --also-open 포함)를 바꿔 가며 잰 결과를 compare 로 나란히 본다. "
                              "판정: 중앙값 100 Hz 이상, 99% 가 12 ms 이내, 40 ms 넘긴 틱 0회.")]
        return ek.analyze_ctrl(folder, "S1 제어 주기", groups=["움직임", "장력 (auto-tensioning)"], extra_blocks=extra)
    if kind.startswith("s2"):
        return ek.analyze_ctrl(folder, "S2 auto-tensioning (스프링 없음)", groups=["움직임", "장력 (auto-tensioning)", "부드러움"])
    if kind.startswith("s3"):
        return ek.analyze_ctrl(folder, "S3 양방향 제어의 부드러움", groups=["부드러움", "장력 (auto-tensioning)", "힘 (K → 모터 지령)"], extra_blocks=smooth_extra)
    if kind.startswith("s4"):
        def extra(res, d_, meta_):
            meta_ = dict(meta_, _folder=folder)
            return kforce_extra(res, d_, meta_)
        return ek.analyze_ctrl(folder, "S4 K 대 힘", groups=["힘 (K → 모터 지령)", "부드러움"], extra_blocks=extra)
    return ek.analyze_ctrl(folder)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("timing"); ek.add_run_opts(c, K=0.0)
    c.add_argument("--seconds", type=float, default=40.0); c.set_defaults(fn=cmd_timing)
    c = sub.add_parser("tension"); ek.add_run_opts(c, K=0.0)
    c.add_argument("--freqs", type=float, nargs="+", default=[0.25, 0.5, 1.0]); c.add_argument("--mid", type=float, default=0.4)
    c.add_argument("--amp", type=float, default=0.25); c.add_argument("--cycles", type=float, default=5); c.set_defaults(fn=cmd_tension)
    c = sub.add_parser("smooth"); ek.add_run_opts(c, K=8.0)
    c.add_argument("--ab", action="store_true", help="블록마다 제어 옵션을 기본 ↔ ctrl-v2 로 번갈아 (같은 착용 상태에서 비교)")
    c.add_argument("--blocks", type=int, default=2, help="블록 수 (--ab 면 기본·v2 쌍의 수)"); c.add_argument("--reps", type=int, default=4, help="블록마다 반복 횟수")
    c.add_argument("--partner-k", type=float, default=5.0, help="가상 상대의 강성 [N / 굽힘] (클수록 단단함)")
    c.add_argument("--partner-b", type=float, default=None, help="가상 상대의 감쇠 [N·s / 굽힘] (기본: 출렁이지 않는 값을 K 에서 계산)")
    c.add_argument("--partner-zeta", type=float, default=1.2, help="--partner-b 를 안 줄 때 감쇠비 (1 = 임계 감쇠, 클수록 느리고 묵직함)")
    c.add_argument("--c-lo", type=float, default=0.1); c.add_argument("--c-hi", type=float, default=0.6)
    c.add_argument("--up", type=float, default=2.0); c.add_argument("--hold", type=float, default=2.0); c.add_argument("--down", type=float, default=2.0); c.add_argument("--rest", type=float, default=2.0)
    c.set_defaults(fn=cmd_smooth)
    c = sub.add_parser("kforce"); ek.add_run_opts(c, K=0.0)
    c.add_argument("--Ks", type=float, nargs="+", default=[3, 6, 10, 15]); c.add_argument("--wall", type=float, default=0.3)
    c.add_argument("--c-lo", type=float, default=0.1); c.add_argument("--c-hi", type=float, default=0.7)
    c.add_argument("--freq", type=float, default=0.1); c.add_argument("--cycles", type=float, default=2); c.set_defaults(fn=cmd_kforce)
    c = sub.add_parser("report"); c.add_argument("folder", nargs="?", default="latest"); c.set_defaults(fn=lambda a, r: report(ek.resolve(OUT, a.folder, "s")))
    c = sub.add_parser("compare"); c.add_argument("folders", nargs="+")
    c.set_defaults(fn=lambda a, r: ek.compare([ek.resolve(OUT, f) for f in a.folders], by=("finger",), out=os.path.join(OUT, f"compare_{ek.stamp()}.csv")))
    args = ap.parse_args()
    args.fn(args, None)


if __name__ == "__main__":
    main()
