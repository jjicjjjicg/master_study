"""
motor_check.py — 단계 2: 모터 제어 방식 점검 (엄지·검지·중지의 굽힘/폄이 되는가, 길이 지도가 제대로 만들어지는가, 모터가 움직일 때 부드러운가)

  calib          손가락마다 길이 지도 만들기(= 모터가 굽혔다 펴기 3번)를 차례로 실행하고, 그 기록을 분석   → M1
  calib-report   이미 있는 길이 지도 기록만 다시 분석
  drive          손 힘을 빼고, 가상 상대(사인)가 스프링으로 내 손가락을 끌고 다니게 함 (손가락 하나씩 → 같이)  → M2
  report <폴더>  drive 결과 다시 분석          compare <폴더> <폴더> ...  결과 나란히 비교 (예: 기본 vs --ctrl-v2)

비전(start_vision.bat)을 먼저 켜고 손을 편 채 O. 모터 UI(motor_glove_cal)는 꺼 둘 것.
    python motor_check.py calib --glove G2 --hand H1 --fingers T I M
    python motor_check.py drive --glove G2 --hand H1 --fingers T I M --K 8
    python motor_check.py drive --ctrl-v2                      # 폄 끊김 대책 옵션을 켜고 같은 실험
    python motor_check.py drive --sim --no-gui                 # 하드웨어 없이 흐름만
결과: 이 폴더의 결과/ 아래.  설명: 제어방식_설명.md, 실험계획.md
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import evalkit as ek                    # noqa: E402

OUT = os.path.join(HERE, "결과")
pd, np, plt = ek.pd, ek.np, ek.plt


# ═══════════════════════════════════════════════════════ M1 길이 지도 (모터가 굽혔다 펴기)
def calib_logs(glove, finger, after=0.0):
    pat = os.path.join(ek.CTRL_DIR, "sd_logs", f"*_calib_{glove}_{finger}.csv")
    return sorted((p for p in glob.glob(pat) if os.path.getmtime(p) >= after), key=os.path.getmtime)


def calib_summary(items, outdir, title):
    """items: [(장갑, 손가락, 기록 경로)] → 손가락별 표 + summary.md"""
    aggs, blocks = [], []
    for glove, fid, path in items:
        res, agg = ek.analyze_calib(path, outdir, glove, fid)
        if agg:
            aggs.append(agg)
            blocks += [f"### {glove} {ek.FNAME.get(fid, fid)}  ({os.path.basename(path)})", "", ek.md_table(res.round(2)), ""]
        else:
            blocks += [f"### {glove} {ek.FNAME.get(fid, fid)}: 회차가 기록되지 않음 ({os.path.basename(path)})", ""]
        mp = os.path.join(ek.CTRL_DIR, "sd_maps", f"{glove}_{fid}.json")
        if os.path.isfile(mp):
            shutil.copy2(mp, os.path.join(outdir, f"map_{glove}_{fid}.json"))
    tab = pd.DataFrame(aggs)
    lines = [f"# {title}", "", "## 손가락별 요약", "", ek.md_table(tab.round(2)), "",
             "rom = 모터가 당겨서 굽힌 범위(비전 관절각 합, °)와 회차 사이 표준편차. flex_T50/T90 = 그 범위의 50%/90% 까지 굽히는 데 든 FLEX 지령 [N]. "
             "ext_T50 = 폄 쪽으로 절반 돌아오는 데 든 EXT 지령. residual_pct = EXT 로 끝까지 당긴 뒤에도 남은 굽힘 (범위 대비 %). "
             "spring_back = FLEX 를 놓았을 때 저절로 펴진 양(°). stall_jumps = 모터가 당기는 동안 '멈췄다 툭' 한 횟수(합). "
             "vision_spikes = 비전 굽힘이 주변 값에서 20° 넘게 잠깐 튄 횟수 (그림 1번 칸의 옅은 선. 범위 계산에서는 뺌). loop_hz = 보정 중 제어 주기.", "",
             "## 판정 기준 (실험계획.md 와 같음)", "",
             "- 굽힘: rom 이 사람이 스스로 굽히는 범위의 70% 이상, 회차 사이 표준편차 10° 이하",
             "- 폄: residual_pct 15% 이하 (EXT 가 손가락을 다시 펴 줌)",
             "- 부드러움: stall_jumps 0~1, 그림에서 굽힘 곡선이 계단 없이 이어짐",
             "- 지도: 길이 지도가 저장됨 ('보정 실패' / '※ 주의' 없음), 그림 3번째 칸의 FLEX 는 오른쪽 위로, EXT 는 오른쪽 아래로", "",
             "## 회차별", ""] + blocks
    with open(os.path.join(outdir, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    tab.to_csv(os.path.join(outdir, "calib_summary.csv"), index=False, encoding="utf-8-sig")
    print("\n" + "\n".join(lines))
    print("\n결과 폴더:", outdir)


def cmd_calib(args, rest):
    outdir = os.path.join(OUT, f"m1_calib_{args.glove}_{ek.stamp()}")
    os.makedirs(outdir, exist_ok=True)
    items = []
    for fid in args.fingers:
        mp = os.path.join(ek.CTRL_DIR, "sd_maps", f"{args.glove}_{fid}.json")
        if os.path.isfile(mp):                                           # 지금 지도는 남겨 둔다 (새 지도가 덮어씀)
            os.makedirs(os.path.join(outdir, "maps_before"), exist_ok=True)
            shutil.copy2(mp, os.path.join(outdir, "maps_before", os.path.basename(mp)))
        print(f"\n===== {args.glove} {ek.FNAME[fid]} ({fid}) =====")
        print("비전 화면에서 이 손가락 마커가 다 보이는지 확인하고, 손가락을 편 채 힘을 빼세요.")
        ans = input("Enter = 시작,  s = 이 손가락 건너뜀,  q = 그만 : ").strip().lower()
        if ans == "q":
            break
        if ans == "s":
            continue
        t0 = time.time() - 1.0
        cmd = [sys.executable, "bilateral_sd.py", "calib", "--glove", args.glove, "--finger", fid, "--hand", args.hand] + rest
        print(" ".join(cmd))
        subprocess.call(cmd, cwd=ek.CTRL_DIR)
        new = calib_logs(args.glove, fid, after=t0)
        if new:
            items.append((args.glove, fid, new[-1]))
        else:
            print(f"({fid}: 새 보정 기록이 없음 — 시작 전에 멈췄거나 --sim)")
    if items:
        calib_summary(items, outdir, f"M1 모터가 굽혔다 펴기 (길이 지도) — {args.glove}")
    else:
        print("분석할 기록이 없음")


def cmd_calib_report(args, rest):
    items = []
    if args.logs:
        for p in args.logs:
            base = os.path.splitext(os.path.basename(p))[0].split("_calib_")[-1].split("_")
            items.append((base[0] if base else "", base[1] if len(base) > 1 else "", p))
    else:
        for fid in args.fingers:
            L = calib_logs(args.glove, fid)
            if L:
                items.append((args.glove, fid, L[-1]))
    if not items:
        print("보정 기록이 없음 (sd_logs/*_calib_*.csv)")
        return
    outdir = os.path.join(OUT, f"m1_calib_report_{ek.stamp()}")
    os.makedirs(outdir, exist_ok=True)
    calib_summary(items, outdir, "M1 모터가 굽혔다 펴기 (길이 지도) — 기존 기록 분석")


# ═══════════════════════════════════════════════════════ M2 모터가 끌고 다니기 (손 힘 뺌)
def cmd_drive(args, rest):
    a = args

    def protocol(ex):
        names = ex.run.names
        seq = [[g] for g in names] + ([names] if (len(names) > 1 and not a.no_all) else [])
        for group in seq:
            label = group[0].split("_")[1] if len(group) == 1 else "ALL"
            who = ek.FNAME[label] if label in ek.FNAME else "세 손가락 같이"
            for fr in a.freqs:
                dur = max(a.cycles / fr, a.min_time) + 2.0
                ok = ex.trial(f"{label}_f{fr:g}", "single" if len(group) == 1 else "all",
                              f"손 힘을 빼세요 — 모터가 {who} 을(를) {fr:g} Hz 로 굽혔다 폅니다", dur,
                              gains={g: ek.finger_K(a, g) for g in group}, partners={g: f"sine:{a.mid}:{a.amp}:{fr}" for g in group},
                              human=None, info=dict(freq=fr, driven=label))
                if not ok:
                    return
    folder = ek.run_experiment("m2_drive", a, OUT, protocol, "M2 모터가 끌고 다니기 (손 힘을 뺄 것)")
    report_drive(folder)


def report_drive(folder):
    def extra(res, d, meta):
        if not len(res):
            return []
        a = meta.get("args", {})
        hi, lo = a.get("mid", 0.4) + a.get("amp", 0.25), a.get("mid", 0.4) - a.get("amp", 0.25)
        rows, cross = [], []
        tinfo = {t["trial"]: t for t in meta.get("trials", [])}
        for _, r in res.iterrows():
            drv = tinfo.get(r["trial"], {}).get("driven", "")
            fid = str(r["finger"]).split("_")[-1]
            if drv in (fid, "ALL"):
                rows.append(dict(trial=r["trial"], finger=r["finger"], freq_hz=r["freq_hz"], flex_reach=r["q_hi"], flex_shortfall=hi - r["q_hi"],
                                 ext_reach=r["q_lo"], ext_shortfall=r["q_lo"] - lo, gain=r["gain"], phase_deg=r["phase_deg"],
                                 stall_jumps_per_min=r["stall_jumps_per_min"], agon_delivery=r["agon_delivery"], saturated_share=r["saturated_share"]))
            else:
                cross.append(dict(trial=r["trial"], driven=drv, other_finger=r["finger"], moved_range=r["q_range"]))
        out = [("굽힘·폄 도달 (모터가 끈 손가락)", pd.DataFrame(rows).round(3)),
               ("읽는 법", f"상대는 굽힘 {lo:.2f} ~ {hi:.2f} 사이를 움직인다. flex_shortfall = 굽힘 쪽에서 못 따라간 양, ext_shortfall = 폄 쪽에서 못 돌아온 양 (굽힘 단위 0~1). "
                         "둘 다 0.1 이하, gain 0.7 이상이면 그 방향으로 잘 움직이는 것. 폄 쪽만 크게 남으면 EXT 텐던·지도 문제. "
                         "힘은 K × 차이라서 차이가 있어야 힘이 난다 → K 가 작으면 shortfall 이 커지는 건 정상 (기동 마찰 0.6~0.9 N 을 넘어야 움직임).")]
        if cross:
            out.append(("다른 손가락이 딸려 움직인 양 (한 손가락만 끌 때)", pd.DataFrame(cross).round(3)))
        return out
    ek.analyze_ctrl(folder, "M2 모터가 끌고 다니기", groups=["움직임", "부드러움", "힘 (K → 모터 지령)"], extra_blocks=extra)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calib", help="손가락마다 길이 지도 만들기 + 분석 (남는 인자는 bilateral_sd.py calib 에 그대로 넘김. 예: --reps 3 --t-cap 4.5)")
    c.add_argument("--glove", default="G2", choices=("G1", "G2")); c.add_argument("--hand", default="H1")
    c.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    c.set_defaults(fn=cmd_calib)
    c = sub.add_parser("calib-report", help="기존 보정 기록 분석 (기본: 손가락마다 가장 최근 기록)")
    c.add_argument("logs", nargs="*"); c.add_argument("--glove", default="G2", choices=("G1", "G2"))
    c.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    c.set_defaults(fn=cmd_calib_report)
    c = sub.add_parser("drive", help="가상 상대가 손가락을 끌고 다님 (손 힘 뺌)")
    ek.add_run_opts(c, K=8.0)
    c.add_argument("--freqs", type=float, nargs="+", default=[0.2, 0.5]); c.add_argument("--mid", type=float, default=0.4); c.add_argument("--amp", type=float, default=0.25)
    c.add_argument("--cycles", type=float, default=4); c.add_argument("--min-time", type=float, default=10.0)
    c.add_argument("--no-all", action="store_true", help="손가락 하나씩만 (같이 움직이는 시행은 뺌)")
    c.set_defaults(fn=cmd_drive)
    c = sub.add_parser("report"); c.add_argument("folder", nargs="?", default="latest"); c.set_defaults(fn=lambda a, r: report_drive(ek.resolve(OUT, a.folder, "m2_")))
    c = sub.add_parser("compare"); c.add_argument("folders", nargs="+")
    c.set_defaults(fn=lambda a, r: ek.compare([ek.resolve(OUT, f) for f in a.folders], by=("finger",), out=os.path.join(OUT, f"compare_{ek.stamp()}.csv")))
    args, rest = ap.parse_known_args()
    if rest and args.cmd != "calib":
        ap.error("알 수 없는 인자: " + " ".join(rest))
    args.fn(args, rest)


if __name__ == "__main__":
    main()
