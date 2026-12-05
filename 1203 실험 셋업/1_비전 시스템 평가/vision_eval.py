"""
vision_eval.py — 단계 1: 비전 시스템 평가 (모터 없이, 비전 프로그램만 켜고)

  record <시험>   안내에 따라 녹화하고 바로 분석. 비전 프로그램에 '녹화 시작/정지'를 보내고, 구간마다 시각을 남긴다.
      static    V1 정지: 편 손 / 물체 쥔 손 / 주먹을 가만히            → 마커 3D 흔들림(정밀도), 각도 잡음, 마디 길이
      rotate    V2 회전: 자세를 굳힌 채 손목 돌리기·꺾기·옮기기        → 손을 돌려도 굽힘각이 유지되는가, 가림 비율
      dynamic   V3 동작: 굽혔다 펴기(느리게/빠르게/손가락별/집기)       → 가림(est) 비율, 튐, 순서 바로잡기 횟수
      twohand   V4 두 손: 한 손만 움직이기, 가까이, 엇갈리기            → 두 손 구분 (다른 손 각도가 딸려 움직이는가, 손이 바뀌는가)
      angle     V5 각도 정확도: 알고 있는 각도(각도기·각도 카드)에 맞춰 놓고 비교   --joint index_PIP --angles 0 30 60 90
      repeat    V6 반복성: 같은 물체를 쥐었다 펴기 10번                → 같은 자세에서 같은 각도가 나오는가
  report [이름]   분석만 다시 (기본: 가장 최근).  이름 = 결과/ 안의 폴더 이름, 또는 비전 녹화 폴더 이름(rec_...)
  card            각도 카드(0~120°, 15° 간격) 그림 만들기 → 인쇄해서 V5 에 사용

실행 전: start_vision.bat (두 손이면 start_vision.bat --hands 2 --back-colors red green) → 손을 편 채 O.
         모터 프로그램은 모두 꺼 둘 것 (비전 값을 받는 포트를 이 스크립트가 잠깐 씀).
속도·지연은 모든 녹화에서 같이 계산된다 (갱신 속도, 간격, 카메라 촬영 → 각도 계산까지의 시간, 프레임 누락).
결과: 이 폴더의 결과/<이름>/ (summary.md, 표 csv, 그림).  비전 원본 녹화는 '1129 비전모터통합/results/<이름>/'.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import evalkit as ek                    # noqa: E402

OUT = os.path.join(HERE, "결과")
REC_DIR = os.path.join(ek.CTRL_DIR, "results")
TRUTH = os.path.join(HERE, "marker_truth.json")
pd, np, plt = ek.pd, ek.np, ek.plt
NAN = float("nan")
POINTS = {"thumb": ["TIP", "IP", "MCP"], "index": ["TIP", "DIP", "PIP", "MCP"], "middle": ["TIP", "DIP", "PIP", "MCP"]}
JOINTS = {"thumb": ["MCP", "IP"], "index": ["MCP", "PIP", "DIP"], "middle": ["MCP", "PIP", "DIP"]}
FK = ("thumb", "index", "middle")
SKIP = 0.6          # s  구간 처음 이만큼은 분석에서 뺌 (자세를 바꾸는 중)

# ═══════════════════════════════════════════════════════ 시험 구성: (구간 이름, 초, 안내, 삑 소리 간격 또는 None)
def protocols(a):
    P = {}
    P["static"] = [("open", 15, "손을 쫙 펴서 작업 영역 가운데에 가만히 (책상에 올려 두면 가장 좋음)", None),
                   ("grip", 15, "물체(컵·원통)를 쥔 채 가만히", None),
                   ("fist", 15, "주먹을 쥔 채 가만히", None)]
    rot = []
    for pose, how in (("open", "손을 편 자세 (자·책 같은 판에 손가락을 붙이고)"), ("grip", "물체를 쥔 자세")):
        rot += [(f"{pose}_still", 6, f"{how} 로 가만히 — 이 자세를 끝까지 그대로 유지", None),
                (f"{pose}_roll", 20, "자세 그대로, 손목을 돌리기 (손바닥이 왼쪽↔오른쪽을 보게, 천천히 ±45°)", None),
                (f"{pose}_pitch", 20, "자세 그대로, 손목을 위아래로 꺾기 (천천히 ±30°)", None),
                (f"{pose}_move", 20, "자세 그대로, 작업 영역 안에서 앞뒤·좌우·위아래로 옮기기", None)]
    P["rotate"] = rot
    P["dynamic"] = [("all_slow", 32, "세 손가락을 같이, 삑 소리마다 굽힘 ↔ 폄 (끝까지, 천천히)", 2.0),
                    ("all_fast", 20, "세 손가락을 같이, 삑 소리마다 굽힘 ↔ 폄 (빠르게)", 0.5),
                    ("thumb", 16, "엄지만 굽혔다 펴기", 1.0), ("index", 16, "검지만 굽혔다 펴기", 1.0), ("middle", 16, "중지만 굽혔다 펴기", 1.0),
                    ("pinch", 20, "엄지-검지로 집었다 놓기", 1.0), ("grasp", 20, "물체를 쥐었다 놓기 (세 손가락)", 1.5)]
    P["twohand"] = [("both_still", 10, "두 손 모두 편 채 가만히 (20 cm 쯤 떨어뜨려서)", None),
                    ("h1_moves", 20, "H1(화면 왼쪽 칸) 손만 굽혔다 펴기, H2 는 가만히", 1.0),
                    ("h2_moves", 20, "H2 손만 굽혔다 펴기, H1 은 가만히", 1.0),
                    ("near_h1_moves", 20, "두 손을 5 cm 안으로 붙이고, H1 만 굽혔다 펴기", 1.0),
                    ("near_h2_moves", 20, "두 손을 붙인 채, H2 만 굽혔다 펴기", 1.0),
                    ("cross", 25, "두 손을 서로 엇갈려 지나가게 / 위아래로 겹치게 (손가락은 편 채)", None),
                    ("both_move", 20, "두 손 모두 굽혔다 펴기 (서로 다른 박자로)", None)]
    rep = []
    for i in range(1, a.reps + 1):
        rep += [(f"grip_{i:02d}", 4, f"[{i}/{a.reps}] 물체를 쥐고 가만히", None), (f"open_{i:02d}", 4, f"[{i}/{a.reps}] 손을 펴고 가만히", None)]
    P["repeat"] = rep
    return P


def beep(f=880, ms=120):
    try:
        import winsound
        winsound.Beep(f, ms)
    except Exception:                                    # noqa: BLE001
        pass


def countdown(sec, text, tick=None):
    t0 = time.time()
    nb = 0
    while True:
        el = time.time() - t0
        if el >= sec:
            break
        sys.stdout.write(f"\r   {text}  남은 시간 {sec - el:4.1f} s   ")
        sys.stdout.flush()
        if tick and el >= nb * tick:
            beep(700, 60)
            nb += 1
        time.sleep(0.05)
    sys.stdout.write("\r" + " " * 110 + "\r")


def cmd_record(a):
    from vision_link import VisionReceiver, send_command
    rx = VisionReceiver()
    if not rx.ok:
        print(f"비전 수신 포트를 열 수 없음 ({rx.error}) — 모터 프로그램(실험)이 켜져 있으면 끄세요.")
        return
    rx.start()
    time.sleep(2.2)
    msg = rx.latest[0] if rx.latest else None
    if msg is None or rx.hz < 5:
        print("비전 값이 안 들어옴 → start_vision.bat 을 먼저 켜세요." + ("" if a.force else "  (그래도 진행하려면 --force)"))
        if not a.force:
            rx.stop()
            return
    else:
        hands = msg.get("hands", {})
        print(f"비전 연결됨: {rx.hz:.0f} Hz, 손 {list(hands)}")
        for h, fs in hands.items():
            miss = [fk for fk, v in fs.items() if any(x is None for x in v.get("rel", [None]))]
            if miss:
                print(f"  ※ {h}: {', '.join(miss)} 각도가 아직 없음 (마커가 다 보이는지, 손가락을 한두 번 굽혔다 폈는지 확인)")
    name = f"veval_{a.test}_{ek.stamp()}"
    outdir = os.path.join(OUT, name)
    os.makedirs(outdir, exist_ok=True)
    segs = []
    proto = dict(name=name, test=a.test, note=a.note, start=time.strftime("%Y-%m-%d %H:%M:%S"), segments=segs,
                 args={k: v for k, v in vars(a).items() if k != "fn"})
    print(f"\n=== {a.test} 녹화: {name} ===  (중단: Ctrl+C)")
    send_command("rec_start", name=name)
    time.sleep(1.0)
    try:
        if a.test == "angle":
            proto.update(joint=a.joint, hand=a.hand)
            print(f"관절 {a.hand} {a.joint} 을(를) 각도기/각도 카드로 맞춥니다. 다른 관절은 편하게 둬도 됩니다.")
            for rep in range(a.reps_angle):
                for ang in a.angles:
                    input(f"  [{rep + 1}/{a.reps_angle}] {a.joint} 을(를) {ang:g}° 로 맞추고 가만히 → Enter ")
                    countdown(1.5, "가만히…")
                    beep()
                    t0 = time.time()
                    countdown(a.hold, f"{ang:g}° 기록 중")
                    segs.append(dict(label=f"ang_{ang:g}_r{rep + 1}", t0=t0, t1=time.time(), truth=float(ang)))
                    beep(1200, 80)
        else:
            for label, sec, text, tick in protocols(a)[a.test]:
                print(f"\n▶ 다음: {text}")
                countdown(a.prep, "준비")
                beep()
                t0 = time.time()
                countdown(sec * a.scale, f"[{label}] {text}", tick)
                segs.append(dict(label=label, t0=t0, t1=time.time(), text=text))
                beep(1200, 80)
    except KeyboardInterrupt:
        print("\n(중단됨 — 지금까지 기록한 구간만 분석)")
        proto["aborted"] = True
    finally:
        send_command("rec_stop")
        rx.stop()
        with open(os.path.join(outdir, "protocol.json"), "w", encoding="utf-8") as fp:
            json.dump(proto, fp, ensure_ascii=False, indent=1)
    print("녹화 끝. 비전이 파일을 닫을 때까지 잠깐 기다립니다…")
    time.sleep(2.5)
    report(name)


# ═══════════════════════════════════════════════════════ 읽기
def find_rec(name):
    """결과 폴더 이름 → (비전 녹화 폴더, 결과 폴더, protocol)"""
    if name in (None, "", "latest"):
        c = [n for n in os.listdir(OUT) if os.path.isfile(os.path.join(OUT, n, "protocol.json"))] if os.path.isdir(OUT) else []
        if not c:
            raise SystemExit("결과/ 에 녹화가 없음. record 를 먼저 하거나 비전 녹화 폴더 이름(rec_...)을 주세요.")
        name = max(c, key=lambda n: os.path.getmtime(os.path.join(OUT, n)))
    name = os.path.basename(os.path.normpath(name))
    outdir = os.path.join(OUT, name)
    proto = {}
    pp = os.path.join(outdir, "protocol.json")
    if os.path.isfile(pp):
        with open(pp, "r", encoding="utf-8") as fp:
            proto = json.load(fp)
    rec = os.path.join(REC_DIR, name)
    if not os.path.isfile(os.path.join(rec, "bend.csv")):                # 같은 이름이 있으면 비전이 뒤에 시각을 붙인다
        c = [n for n in os.listdir(REC_DIR) if n.startswith(name) and os.path.isfile(os.path.join(REC_DIR, n, "bend.csv"))] if os.path.isdir(REC_DIR) else []
        if not c:
            raise SystemExit(f"비전 녹화가 없음: {rec}\\bend.csv  (비전 프로그램이 켜져 있었는지 확인)")
        rec = os.path.join(REC_DIR, sorted(c)[-1])
    os.makedirs(outdir, exist_ok=True)
    return rec, outdir, proto


def load_bend(rec):
    d = pd.read_csv(os.path.join(rec, "bend.csv"), encoding="utf-8-sig", low_memory=False)
    hands = [c[:-len("_back_x")] for c in d.columns if c.endswith("_back_x")]
    for c in d.columns:
        if not c.endswith("_src") and not c.endswith("_band") and c != "frame":
            d[c] = pd.to_numeric(d[c], errors="coerce")
    return d, hands


def finger_arrays(d, h, fk):
    """그 손가락의: 관절 rel 각도 (n×J), est (n×J), 관절각 합(모든 관절이 있고 추정이 아닐 때만), 유효 여부"""
    rel = np.column_stack([d[f"{h}_{fk}_{j}_rel"].to_numpy(float) for j in JOINTS[fk]])
    est = np.column_stack([d[f"{h}_{fk}_{j}_est"].to_numpy(float) for j in JOINTS[fk]])
    have = np.isfinite(rel).all(axis=1)
    valid = have & (est == 0).all(axis=1)
    total = np.where(have, np.nansum(rel, axis=1), np.nan)
    return rel, est, total, valid, have


def marker_xyz(d, h, fk, pn):
    return np.column_stack([d[f"{h}_{fk}_{pn}_{a}"].to_numpy(float) for a in "xyz"])


def back_xyz(d, h):
    return np.column_stack([d[f"{h}_back_{a}"].to_numpy(float) for a in "xyz"])


def hand_frames(d, h):
    """손 좌표축 (n×3×3): 손등 마커 → 검지·중지 MCP 가운데 방향(u), 손등 면의 법선(nrm). 마커가 없으면 nan."""
    B, A, C = back_xyz(d, h), marker_xyz(d, h, "index", "MCP"), marker_xyz(d, h, "middle", "MCP")
    u = (A + C) / 2 - B
    n = np.cross(A - B, C - B)
    with np.errstate(invalid="ignore", divide="ignore"):
        u = u / np.linalg.norm(u, axis=1, keepdims=True)
        n = n / np.linalg.norm(n, axis=1, keepdims=True)
        v = np.cross(n, u)
        v = v / np.linalg.norm(v, axis=1, keepdims=True)
    return np.stack([u, v, n], axis=2)                    # 열 = 축


def rot_angle(R, Rref):
    """R (n×3×3) 이 Rref (3×3) 에서 돌아간 각도 [deg]"""
    M = np.einsum("ij,njk->nik", Rref.T, R)
    tr = np.trace(M, axis1=1, axis2=2)
    return np.degrees(np.arccos(np.clip((tr - 1) / 2, -1, 1)))


def mean_frame(R):
    R = R[np.isfinite(R).all(axis=(1, 2))]
    if len(R) < 5:
        return None
    U, _, Vt = np.linalg.svd(np.mean(R, axis=0))
    M = U @ Vt
    if np.linalg.det(M) < 0:
        U[:, -1] *= -1
        M = U @ Vt
    return M


# ═══════════════════════════════════════════════════════ 속도·지연
def rate_stats(d, rec):
    wt, ft = d["unix_time_s"].to_numpy(float), d["frame_unix_time_s"].to_numpy(float)
    dur = float(wt[-1] - wt[0]) if len(wt) > 1 else 0.0
    out = dict(duration_s=dur, rows=int(len(d)), compute_hz=float(len(d) / dur) if dur > 0 else NAN)
    uf = np.unique(ft[np.isfinite(ft)])
    iv = np.diff(uf)
    iv = iv[iv > 0]
    if len(iv) > 10:
        out.update(new_frame_hz=float(len(uf) / dur), interval_median_ms=float(np.median(iv) * 1e3), interval_p95_ms=float(np.percentile(iv, 95) * 1e3),
                   interval_p99_ms=float(np.percentile(iv, 99) * 1e3), interval_max_ms=float(iv.max() * 1e3),
                   gaps_over_50ms=int((iv > 0.05).sum()), gaps_over_100ms=int((iv > 0.1).sum()))
    lat = (wt - ft) * 1e3
    lat = lat[np.isfinite(lat)]
    if len(lat):
        out.update(proc_latency_median_ms=float(np.median(lat)), proc_latency_p95_ms=float(np.percentile(lat, 95)), proc_latency_max_ms=float(lat.max()))
    cams = {}
    rp = os.path.join(rec, "raw_obs.jsonl")
    if os.path.isfile(rp):                                # 카메라별: 촬영 시각(ts) → 계산 시각(ut), 프레임 번호(seq)
        with open(rp, "r", encoding="utf-8") as fp:
            for line in fp:
                try:
                    o = json.loads(line)
                except ValueError:
                    continue
                for s, c in o.get("cams", {}).items():
                    cams.setdefault(s, []).append((o.get("ut", NAN), c.get("ts", NAN), c.get("seq", -1)))
    rows = []
    for s, L in cams.items():
        A = np.array(L, float)
        _, idx = np.unique(A[:, 2], return_index=True)
        U = A[np.sort(idx)]                               # 프레임마다 처음 쓰인 줄
        age = (U[:, 0] - U[:, 1] / 1e3) * 1e3
        age = age[np.isfinite(age) & (np.abs(age) < 2000)]
        seq = U[:, 2]
        span = seq.max() - seq.min() + 1
        cd = float(U[-1, 0] - U[0, 0])
        rows.append(dict(camera=s, fps=float(len(U) / cd) if cd > 0 else NAN, frames=int(len(U)), missed_frames=int(span - len(U)),
                         missed_share=float((span - len(U)) / span) if span > 0 else NAN,
                         capture_to_angle_median_ms=float(np.median(age)) if len(age) else NAN,
                         capture_to_angle_p95_ms=float(np.percentile(age, 95)) if len(age) else NAN))
    return out, pd.DataFrame(rows)


# ═══════════════════════════════════════════════════════ 구간별 지표
def seg_mask(d, s):
    ft = d["frame_unix_time_s"].to_numpy(float)
    return (ft >= s["t0"] + SKIP) & (ft <= s["t1"])


def seg_lengths(d, h, fk, m):
    """이웃 마커 사이 거리 [mm] 의 (평균, 표준편차) — 손끝 쪽부터, 마지막은 MCP~손등"""
    out = {}
    pts = [marker_xyz(d, h, fk, p)[m] for p in POINTS[fk]] + [back_xyz(d, h)[m]]
    names = POINTS[fk] + ["back"]
    for i in range(len(pts) - 1):
        L = np.linalg.norm(pts[i] - pts[i + 1], axis=1)
        L = L[np.isfinite(L)]
        out[f"{names[i]}-{names[i + 1]}"] = (float(np.mean(L)), float(np.std(L)), float(np.ptp(L))) if len(L) > 5 else (NAN, NAN, NAN)
    return out


def base_rows(d, hands, segs):
    """모든 시험 공통: 구간 × 손 × 손가락 — 유효 비율, 가림, 각도 통계, 마커 흔들림, 마디 길이 변동, 튐, 순서 바로잡기"""
    rows = []
    ft = d["frame_unix_time_s"].to_numpy(float)
    for s in segs:
        m = seg_mask(d, s)
        if m.sum() < 10:
            continue
        for h in hands:
            for fk in FK:
                rel, est, total, valid, have = finger_arrays(d, h, fk)
                x = total[m & valid]
                jit = []
                srcs = []
                for p in POINTS[fk]:
                    P = marker_xyz(d, h, fk, p)[m]
                    P = P[np.isfinite(P).all(axis=1)]
                    if len(P) > 5:
                        jit.append(float(np.sqrt(np.mean(np.sum((P - np.median(P, axis=0)) ** 2, axis=1)))))
                    srcs += list(d[f"{h}_{fk}_{p}_src"].astype(str).to_numpy()[m])
                srcs = np.array(srcs)
                SL = seg_lengths(d, h, fk, m)
                dr = np.abs(np.diff(rel[m], axis=0))
                dtf = np.diff(ft[m])
                jump = int(np.sum((dr > 20.0).any(axis=1) & (dtf < 0.12))) if len(dr) else 0
                ro = d[f"{h}_{fk}_reorder"].to_numpy(float)[m] if f"{h}_{fk}_reorder" in d.columns else np.array([np.nan])
                row = dict(segment=s["label"], hand=h, finger=fk, n=int(m.sum()),
                           valid_share=float(valid[m].mean()), est_share=float((est[m] > 0).any(axis=1).mean()), no_angle_share=float((~have[m]).mean()),
                           stereo_share=float(np.mean(srcs == "stereo")) if len(srcs) else NAN,
                           hold_est_share=float(np.mean(np.isin(srcs, ("hold", "est")))) if len(srcs) else NAN,
                           total_mean_deg=float(np.mean(x)) if len(x) else NAN, total_sd_deg=float(np.std(x)) if len(x) else NAN,
                           total_lo_deg=float(np.percentile(x, 2)) if len(x) else NAN, total_hi_deg=float(np.percentile(x, 98)) if len(x) else NAN,
                           joint_sd_max_deg=float(np.nanmax(np.nanstd(rel[m & valid], axis=0))) if (m & valid).sum() > 5 else NAN,
                           marker_jitter_mm=float(np.mean(jit)) if jit else NAN,
                           seglen_sd_max_mm=float(np.nanmax([v[1] for v in SL.values()])) if SL else NAN,
                           seglen_range_max_mm=float(np.nanmax([v[2] for v in SL.values()])) if SL else NAN,
                           angle_jumps=jump, reorders=float(np.nanmax(ro) - np.nanmin(ro)) if np.isfinite(ro).any() else NAN)
                rows.append(row)
    return pd.DataFrame(rows)


# ═══════════════════════════════════════════════════════ 시험별 분석
def an_static(d, hands, segs, base, outdir):
    tab = base[["segment", "hand", "finger", "valid_share", "marker_jitter_mm", "total_sd_deg", "joint_sd_max_deg", "seglen_sd_max_mm", "stereo_share"]]
    blocks = [("V1 정지: 마커·각도 흔들림", tab.round(3)),
              ("읽는 법", "marker_jitter = 가만히 있을 때 마커 3D 위치가 중앙값에서 벗어난 거리의 RMS [mm] (정밀도). total_sd = 관절각 합의 표준편차 [°], joint_sd_max = 관절 중 가장 큰 표준편차. "
                        "seglen_sd_max = 이웃 마커 사이 거리의 표준편차(마커 위치가 서로 따로 흔들리는 정도). stereo_share = 두 카메라 삼각측량으로 잡힌 마커 비율.")]
    if os.path.isfile(TRUTH):                             # 자로 잰 마커 간격과 비교 (절대 정확도)
        with open(TRUTH, "r", encoding="utf-8") as fp:
            truth = json.load(fp)
        rows = []
        for s in segs:
            if not s["label"].startswith("open"):
                continue
            m = seg_mask(d, s)
            for h in hands:
                for fk in FK:
                    tr = (truth.get(h) or {}).get(fk) or {}
                    for k, (mu, sdv, _) in seg_lengths(d, h, fk, m).items():
                        if tr.get(k) is not None and mu == mu:
                            rows.append(dict(hand=h, finger=fk, pair=k, ruler_mm=float(tr[k]), vision_mm=mu, error_mm=mu - float(tr[k]), sd_mm=sdv))
        if rows:
            t2 = pd.DataFrame(rows)
            blocks += [("마커 간격: 자로 잰 값 대 비전 (편 손)", t2.round(2)),
                       ("요약", f"오차 평균 {t2['error_mm'].mean():+.2f} mm, 절대 오차 평균 {t2['error_mm'].abs().mean():.2f} mm, 최대 {t2['error_mm'].abs().max():.2f} mm "
                               f"({len(t2)}개 간격). 자로 잰 값 자체의 오차(±0.5~1 mm)를 감안할 것.")]
    else:
        blocks.append(("마커 간격 정확도", "marker_truth.json 이 없어 건너뜀. 편 손에서 이웃 마커 중심 사이 거리를 자(버니어)로 재서 marker_truth_template.json 을 채우고 "
                                      "marker_truth.json 으로 저장한 뒤 report 를 다시 하면 비전 값과 비교한다."))
    return blocks


def an_rotate(d, hands, segs, base, outdir):
    rows, bins_rows = [], []
    edges = [0, 15, 30, 45, 60, 180]
    fig, axes = plt.subplots(len(hands), 2, figsize=(11, 3.6 * len(hands)), squeeze=False)
    for hi, h in enumerate(hands):
        R = hand_frames(d, h)
        Bk = back_xyz(d, h)
        for pi, pose in enumerate(("open", "grip")):
            still = [s for s in segs if s["label"] == f"{pose}_still"]
            mov = [s for s in segs if s["label"].startswith(pose + "_") and not s["label"].endswith("_still")]
            if not still or not mov:
                continue
            ms = seg_mask(d, still[0])
            Rref = mean_frame(R[ms])
            pref = np.nanmedian(Bk[ms], axis=0)
            if Rref is None:
                continue
            ang = rot_angle(R, Rref)
            ax = axes[hi][pi]
            for fk, col in zip(FK, ("#d81b60", "#1565c0", "#f9a825")):
                rel, est, total, valid, have = finger_arrays(d, h, fk)
                ref_total = np.nanmedian(total[ms & valid]) if (ms & valid).sum() > 5 else NAN
                ref_rel = np.nanmedian(rel[ms & valid], axis=0) if (ms & valid).sum() > 5 else np.full(rel.shape[1], NAN)
                allm = np.zeros(len(d), bool)
                for s in mov:
                    m = seg_mask(d, s)
                    allm |= m
                    ok = m & valid & np.isfinite(ang)
                    dev = total[ok] - ref_total
                    jd = np.abs(rel[ok] - ref_rel)
                    slope = float(np.polyfit(ang[ok], np.abs(dev), 1)[0] * 10) if ok.sum() > 30 and np.ptp(ang[ok]) > 5 else NAN
                    rows.append(dict(hand=h, pose=pose, segment=s["label"], finger=fk, ref_total_deg=float(ref_total),
                                     rot_p95_deg=float(np.nanpercentile(ang[m], 95)) if np.isfinite(ang[m]).any() else NAN,
                                     moved_p95_mm=float(np.nanpercentile(np.linalg.norm(Bk[m] - pref, axis=1), 95)) if np.isfinite(Bk[m]).any() else NAN,
                                     dev_mean_deg=float(np.mean(dev)) if len(dev) else NAN, dev_abs_mean_deg=float(np.mean(np.abs(dev))) if len(dev) else NAN,
                                     dev_abs_p95_deg=float(np.percentile(np.abs(dev), 95)) if len(dev) else NAN,
                                     joint_dev_p95_deg=float(np.nanmax(np.percentile(jd, 95, axis=0))) if len(jd) else NAN,
                                     dev_per_10deg_rot=slope, valid_share=float(valid[m].mean()), est_share=float((est[m] > 0).any(axis=1).mean())))
                okall = allm & np.isfinite(ang)
                for lo, hi_ in zip(edges[:-1], edges[1:]):
                    b = okall & (ang >= lo) & (ang < hi_)
                    bv = b & valid
                    if b.sum() < 15:
                        continue
                    dv = np.abs(total[bv] - ref_total)
                    bins_rows.append(dict(hand=h, pose=pose, finger=fk, rot_bin=f"{lo}-{hi_ if hi_ < 180 else '+'}", n=int(b.sum()),
                                          valid_share=float(valid[b].mean()), dev_abs_mean_deg=float(np.mean(dv)) if len(dv) else NAN,
                                          dev_abs_p95_deg=float(np.percentile(dv, 95)) if len(dv) else NAN))
                okp = okall & valid
                ax.plot(ang[okp], total[okp] - ref_total, ".", ms=1.5, color=col, label=fk)
            ax.axhline(0, color="k", lw=0.8)
            ax.set_title(f"{h} {pose} pose: bend-angle change vs hand rotation"); ax.set_xlabel("hand rotation from the still pose [deg]")
            ax.set_ylabel("joint-angle sum − still value [deg]"); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "rotate.png"), dpi=130); plt.close(fig)
    t1, t2 = pd.DataFrame(rows), pd.DataFrame(bins_rows)
    t1.to_csv(os.path.join(outdir, "rotate_segments.csv"), index=False, encoding="utf-8-sig")
    t2.to_csv(os.path.join(outdir, "rotate_bins.csv"), index=False, encoding="utf-8-sig")
    sl = base[~base["segment"].str.endswith("_still")][["segment", "hand", "finger", "seglen_sd_max_mm", "seglen_range_max_mm", "angle_jumps", "reorders"]]
    return [("V2 회전: 자세를 굳힌 채 움직였을 때 굽힘각 변화", t1.round(2)),
            ("회전 각도 구간별", t2.round(2)),
            ("마디 길이 변동 (자세가 그대로면 일정해야 함)", sl.round(2)),
            ("읽는 법", "기준 = 같은 자세로 가만히 있던 구간(_still)의 값. rot_p95 = 그 구간에서 손이 돌아간 각도(손등 마커·검지 MCP·중지 MCP 로 만든 손 좌표축 기준), moved_p95 = 손등 마커가 옮겨 간 거리. "
                      "dev = 관절각 합이 기준에서 달라진 양 (자세가 그대로였다면 0 이어야 함 → 이 값이 '손을 돌릴 때 생기는 각도 오차'). dev_per_10deg_rot = 10° 더 돌릴 때마다 늘어나는 오차. "
                      "판정 예: 30° 까지 돌렸을 때 dev_abs_p95 가 관절각 합 기준 10° (전체 범위의 약 6%) 이하. 실제로 손가락이 조금 움직인 것도 dev 에 섞이므로 판·물체로 자세를 굳힐 것.")]


def an_dynamic(d, hands, segs, base, outdir):
    tab = base[["segment", "hand", "finger", "valid_share", "est_share", "no_angle_share", "stereo_share", "hold_est_share", "total_lo_deg", "total_hi_deg",
                "angle_jumps", "reorders", "seglen_range_max_mm"]].copy()
    tab["rom_deg"] = tab["total_hi_deg"] - tab["total_lo_deg"]
    ft = d["frame_unix_time_s"].to_numpy(float)
    t0 = segs[0]["t0"]
    fig, axes = plt.subplots(len(hands) * 3, 1, figsize=(13, 2.3 * 3 * len(hands)), squeeze=False, sharex=True)
    for hi, h in enumerate(hands):
        for fi, fk in enumerate(FK):
            ax = axes[hi * 3 + fi][0]
            rel, est, total, valid, have = finger_arrays(d, h, fk)
            ax.plot(ft - t0, total, color="#1565c0", lw=0.8)
            ax.fill_between(ft - t0, 0, 1, where=(est > 0).any(axis=1) | ~have, color="#ef5350", alpha=0.35, transform=ax.get_xaxis_transform())
            for s in segs:
                ax.axvline(s["t0"] - t0, color="k", lw=0.5, ls=":")
                if fi == 0:
                    ax.text(s["t0"] - t0, 1.02, s["label"], transform=ax.get_xaxis_transform(), fontsize=7)
            ax.set_ylabel(f"{h} {fk}\nangle sum [deg]")
    axes[-1][0].set_xlabel("time [s]   (red = marker hidden: estimated or missing)")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "dynamic.png"), dpi=120); plt.close(fig)
    return [("V3 동작: 가림·튐", tab.round(3)),
            ("읽는 법", "valid_share = 모든 관절각이 실제 마커로 나온 프레임 비율 (제어기가 쓸 수 있는 비율). est_share = 어느 관절이든 추정값(가려짐)이던 비율 = occlusion 비율. "
                      "no_angle_share = 각도가 아예 안 나온 비율. hold_est_share = 마커 단위로 '직전 위치 유지/추정'이던 비율. rom = 관절각 합의 범위(2~98%). "
                      "angle_jumps = 한 프레임에 어느 관절이 20° 넘게 뛴 횟수. reorders = 마커 순서를 바로잡은 횟수(v2). seglen_range_max = 마디 길이가 변한 폭(크면 마커가 바뀌어 잡힌 것).")]


def an_twohand(d, hands, segs, base, outdir):
    if len(hands) < 2:
        return [("V4 두 손", "녹화에 손이 하나뿐임 → start_vision.bat --hands 2 --back-colors red green 으로 켜고 다시.")]
    h1, h2 = hands[:2]
    B1, B2 = back_xyz(d, h1), back_xyz(d, h2)
    dist = np.linalg.norm(B1 - B2, axis=1)
    rows, sw = [], []
    base_sd = {}
    for s in segs:
        m = seg_mask(d, s)
        if m.sum() < 10:
            continue
        # 손이 바뀜: 이번 프레임의 H1 손등이 직전 프레임의 H2 손등에 더 가까움 (두 손이 8 cm 넘게 떨어져 있을 때만)
        idx = np.where(m)[0]
        idx = idx[idx > 0]
        p1, p2, c1 = B1[idx - 1], B2[idx - 1], B1[idx]
        okk = np.isfinite(p1).all(1) & np.isfinite(p2).all(1) & np.isfinite(c1).all(1) & (np.linalg.norm(p1 - p2, axis=1) > 80)
        swaps = int(np.sum(okk & (np.linalg.norm(c1 - p2, axis=1) < np.linalg.norm(c1 - p1, axis=1))))
        jumps = [int(np.sum(np.linalg.norm(np.diff(B[m], axis=0), axis=1) > 60)) for B in (B1, B2)]
        sw.append(dict(segment=s["label"], hand_dist_min_mm=float(np.nanmin(dist[m])) if np.isfinite(dist[m]).any() else NAN,
                       hand_dist_median_mm=float(np.nanmedian(dist[m])) if np.isfinite(dist[m]).any() else NAN, hand_swaps=swaps,
                       back_jumps_h1=jumps[0], back_jumps_h2=jumps[1],
                       back_seen_h1=float(np.isfinite(B1[m]).all(1).mean()), back_seen_h2=float(np.isfinite(B2[m]).all(1).mean())))
        mover = h1 if "h1_moves" in s["label"] else (h2 if "h2_moves" in s["label"] else None)
        for fk in FK:
            T = {h: finger_arrays(d, h, fk) for h in (h1, h2)}
            for h in (h1, h2):
                x = T[h][2][m & T[h][3]]
                if s["label"] == "both_still":
                    base_sd[(h, fk)] = float(np.std(x)) if len(x) > 5 else NAN
            if mover:
                still = h2 if mover == h1 else h1
                both = m & T[h1][3] & T[h2][3]
                xs, xm = T[still][2][both], T[mover][2][both]
                st = T[still][2][m & T[still][3]]
                cc = float(np.corrcoef(xs, xm)[0, 1]) if len(xs) > 30 and np.std(xs) > 1e-6 and np.std(xm) > 1e-6 else NAN
                rows.append(dict(segment=s["label"], finger=fk, moving=mover, still=still, mover_range_deg=float(np.ptp(xm)) if len(xm) else NAN,
                                 still_sd_deg=float(np.std(st)) if len(st) > 5 else NAN, still_baseline_sd_deg=base_sd.get((still, fk), NAN),
                                 still_max_dev_deg=float(np.max(np.abs(st - np.median(st)))) if len(st) > 5 else NAN,
                                 corr_still_vs_mover=cc, crosstalk_pct=float(100 * np.std(xs) / np.std(xm)) if len(xs) > 30 and np.std(xm) > 1 else NAN,
                                 still_valid_share=float(T[still][3][m].mean()), mover_valid_share=float(T[mover][3][m].mean())))
    t1, t2 = pd.DataFrame(rows), pd.DataFrame(sw)
    t1.to_csv(os.path.join(outdir, "twohand_crosstalk.csv"), index=False, encoding="utf-8-sig")
    t3 = base[["segment", "hand", "finger", "valid_share", "est_share", "angle_jumps", "reorders", "seglen_range_max_mm"]]
    return [("V4 두 손: 한 손만 움직일 때 다른 손", t1.round(3)),
            ("손 구분", t2.round(3)),
            ("구간별 유효·가림", t3.round(3)),
            ("읽는 법", "still_sd = 가만히 있던 손의 관절각 합 표준편차 (still_baseline_sd = 두 손 다 가만히 있을 때 값과 비교). still_max_dev = 그 손 각도가 가장 크게 튄 양. "
                      "crosstalk_pct = 가만히 있던 손의 변동 ÷ 움직인 손의 변동 × 100 (0 에 가까워야 함). corr = 두 손 각도의 상관 (0 에 가까워야 함). "
                      "hand_swaps = 손등 마커가 다른 손 것으로 바뀐 프레임 수, back_jumps = 손등 마커가 한 프레임에 6 cm 넘게 뛴 횟수 (둘 다 0 이어야 함). "
                      "판정 예: 붙여 놓고 움직여도 still_max_dev < 15°, crosstalk < 10%, hand_swaps 0.")]


def an_repeat(d, hands, segs, base, outdir):
    rows = []
    for s in segs:
        ms = (d["frame_unix_time_s"].to_numpy(float) >= s["t0"] + 0.4 * (s["t1"] - s["t0"])) & (d["frame_unix_time_s"].to_numpy(float) <= s["t1"])
        pose = s["label"].split("_")[0]
        for h in hands:
            for fk in FK:
                rel, est, total, valid, have = finger_arrays(d, h, fk)
                ok = ms & valid
                if ok.sum() < 5:
                    continue
                row = dict(pose=pose, rep=s["label"], hand=h, finger=fk, total_deg=float(np.median(total[ok])))
                for j, jn in enumerate(JOINTS[fk]):
                    row[f"{jn}_deg"] = float(np.median(rel[ok, j]))
                rows.append(row)
    per = pd.DataFrame(rows)
    if not len(per):
        return [("V6 반복성", "(유효한 구간 없음)")]
    per.to_csv(os.path.join(outdir, "repeat_per_rep.csv"), index=False, encoding="utf-8-sig")
    agg = per.groupby(["pose", "hand", "finger"], sort=False).agg(n=("total_deg", "count"), total_mean_deg=("total_deg", "mean"), total_sd_deg=("total_deg", "std"),
                                                                 total_range_deg=("total_deg", lambda x: float(x.max() - x.min()))).reset_index()
    return [("V6 반복성: 같은 자세로 돌아왔을 때의 각도", agg.round(2)),
            ("읽는 법", "같은 물체를 같은 방식으로 쥐면 같은 각도가 나와야 한다. total_sd = 반복 사이 표준편차(사람이 매번 조금 다르게 쥐는 것도 포함 → 위쪽 한계). "
                      "open 자세의 total_mean 이 0 에서 벗어나 있으면 O(편 손 기준)를 다시 누를 것.")]


def an_angle(d, hands, segs, proto, outdir):
    h, joint = proto.get("hand", hands[0]), proto.get("joint", "index_PIP")
    fk, jn = joint.split("_")
    rows = []
    for s in segs:
        ms = seg_mask(d, s)
        for kind in ("rel", "deg"):
            x = d[f"{h}_{fk}_{jn}_{kind}"].to_numpy(float)[ms]
            e = d[f"{h}_{fk}_{jn}_est"].to_numpy(float)[ms]
            x = x[np.isfinite(x) & (e == 0)]
            if kind == "rel":
                row = dict(label=s["label"], truth_deg=s.get("truth", NAN), n=int(len(x)))
            row[f"vision_{kind}_deg"] = float(np.median(x)) if len(x) else NAN
            row[f"sd_{kind}_deg"] = float(np.std(x)) if len(x) else NAN
        row["error_deg"] = row["vision_rel_deg"] - row["truth_deg"]
        rows.append(row)
    t = pd.DataFrame(rows)
    t.to_csv(os.path.join(outdir, "angle_accuracy.csv"), index=False, encoding="utf-8-sig")
    ok = t.dropna(subset=["vision_rel_deg", "truth_deg"])
    txt = "(유효한 자세 없음)"
    if len(ok) >= 3 and ok["truth_deg"].nunique() >= 3:
        p = np.polyfit(ok["truth_deg"], ok["vision_rel_deg"], 1)
        fit = np.polyval(p, ok["truth_deg"])
        r2 = 1 - np.sum((ok["vision_rel_deg"] - fit) ** 2) / max(np.sum((ok["vision_rel_deg"] - ok["vision_rel_deg"].mean()) ** 2), 1e-9)
        rep_sd = ok.groupby("truth_deg")["vision_rel_deg"].std().mean()
        txt = (f"- 오차(비전 − 기준): 평균 {ok['error_deg'].mean():+.1f}°, RMSE {np.sqrt(np.mean(ok['error_deg'] ** 2)):.1f}°, 최대 {ok['error_deg'].abs().max():.1f}°\n"
               f"- 직선 맞춤: 비전 = {p[0]:.3f} × 기준 {p[1]:+.1f}°,  R² {r2:.3f},  직선에서 벗어난 정도(RMS) {np.sqrt(np.mean((ok['vision_rel_deg'] - fit) ** 2)):.1f}°\n"
               + (f"- 같은 각도를 다시 맞췄을 때의 표준편차(평균) {rep_sd:.1f}°" if rep_sd == rep_sd else ""))
        fig, ax = plt.subplots(figsize=(4.6, 4.2))
        ax.plot(ok["truth_deg"], ok["vision_rel_deg"], "o", color="#1565c0")
        xs = np.linspace(ok["truth_deg"].min(), ok["truth_deg"].max(), 10)
        ax.plot(xs, xs, "k:", lw=1, label="ideal"); ax.plot(xs, np.polyval(p, xs), "-", color="#c62828", lw=1, label=f"fit slope {p[0]:.2f}")
        ax.set_xlabel("reference angle [deg]"); ax.set_ylabel("vision angle (rel) [deg]"); ax.set_title(f"{h} {joint}"); ax.legend()
        fig.tight_layout(); fig.savefig(os.path.join(outdir, "angle_accuracy.png"), dpi=130); plt.close(fig)
    return [(f"V5 각도 정확도: {h} {joint}", t.round(2)), ("요약", txt),
            ("읽는 법", "기준 = 각도기/각도 카드로 맞춘 각도. 비전 각도는 마커(피부 위)로 재므로 관절 중심 각도와 일정한 차이가 날 수 있다 → 기울기(1 에 가까운지)와 직선에서 벗어난 정도를 본다. "
                      "제어에는 관절각 합을 0~1 로 정규화해 쓰므로, 절대 오차보다 직선성·반복성이 중요하다.")]


# ═══════════════════════════════════════════════════════ 보고서
def report(name):
    rec, outdir, proto = find_rec(name)
    d, hands = load_bend(rec)
    if len(d) < 30:
        raise SystemExit(f"녹화가 너무 짧음 ({len(d)} 줄): {rec}")
    ft = d["frame_unix_time_s"].to_numpy(float)
    segs = proto.get("segments") or [dict(label="all", t0=float(np.nanmin(ft)) - SKIP, t1=float(np.nanmax(ft)))]
    test = proto.get("test", "free")
    rs, cams = rate_stats(d, rec)
    base = base_rows(d, hands, segs)
    base.to_csv(os.path.join(outdir, "segments.csv"), index=False, encoding="utf-8-sig")
    lines = [f"# 비전 평가: {test}", "", f"녹화 {os.path.basename(rec)} · {proto.get('start', '')} · 손 {', '.join(hands)} · 좌표 {d['frame'].iloc[0]}"
             + (f" · 메모: {proto['note']}" if proto.get("note") else "") + ("  · **중간에 멈춤**" if proto.get("aborted") else ""), "",
             "## 속도·지연 (실시간 제어에 맞는가)", "",
             f"- 각도 계산 {rs.get('compute_hz', NAN):.1f} 회/초, 새 카메라 프레임이 반영된 횟수 {rs.get('new_frame_hz', NAN):.1f} 회/초  (녹화 {rs['duration_s']:.0f} s)",
             f"- 새 정보 간격: 중앙값 {rs.get('interval_median_ms', NAN):.1f} ms · 95% {rs.get('interval_p95_ms', NAN):.1f} ms · 99% {rs.get('interval_p99_ms', NAN):.1f} ms · "
             f"최대 {rs.get('interval_max_ms', NAN):.0f} ms · 50 ms 넘게 빈 횟수 {rs.get('gaps_over_50ms', 0)} · 100 ms 넘게 {rs.get('gaps_over_100ms', 0)}",
             f"- 프레임을 받은 뒤 각도가 나오기까지: 중앙값 {rs.get('proc_latency_median_ms', NAN):.1f} ms · 95% {rs.get('proc_latency_p95_ms', NAN):.1f} ms · 최대 {rs.get('proc_latency_max_ms', NAN):.0f} ms", ""]
    if len(cams):
        lines += [ek.md_table(cams.round(2)), "",
                  "capture_to_angle = 카메라가 찍은 시각(장치 시각 ts) → 그 프레임으로 각도를 계산한 시각. 카메라 시계와 PC 시계의 차이가 섞이므로 대략값. "
                  "missed_frames = 카메라 프레임 번호가 건너뛴 수 (계산이 못 따라간 프레임).", ""]
    cap =float(cams["capture_to_angle_median_ms"].median()) if len(cams) and cams["capture_to_angle_median_ms"].notna().any() else NAN
    budget = (cap if cap == cap else rs.get("proc_latency_median_ms", NAN)) + 4.0          # + 제어 루프가 집어 가기까지 평균 반 틱
    lines += [f"**지연 예산**: 촬영 → 각도 {cap:.0f} ms + 제어 루프가 읽기까지 평균 4 ms ≈ **{budget:.0f} ms**. "
              f"이 지연이 만드는 위상 지연: 1 Hz 움직임에서 {360 * 1.0 * budget / 1e3:.0f}°, 2 Hz 에서 {360 * 2.0 * budget / 1e3:.0f}°. "
              "제어기는 30 ms + 프레임 나이만큼 굽힘을 앞당겨 보상하고(최대 80 ms), 150 ms 넘게 오래된 값은 쓰지 않는다. "
              "판정 예: 새 정보 30 회/초 이상, 간격 99% 가 66 ms(두 프레임) 이내, 100 ms 넘는 빈틈 0, 지연 예산 80 ms 이내.", ""]
    occ = base.groupby(["hand", "finger"], sort=False).apply(
        lambda x: pd.Series(dict(valid_share=np.average(x["valid_share"], weights=x["n"]), est_share=np.average(x["est_share"], weights=x["n"]),
                                 no_angle_share=np.average(x["no_angle_share"], weights=x["n"]), stereo_share=np.average(x["stereo_share"], weights=x["n"]),
                                 angle_jumps=x["angle_jumps"].sum(), reorders=x["reorders"].sum()))).reset_index() if len(base) else pd.DataFrame()
    lines += ["## 가림(occlusion)·유효 비율 (녹화 전체)", "", ek.md_table(occ.round(3)), "",
              "valid = 모든 관절각이 실제 마커에서 나온 비율, est = 가려져 추정한 관절이 있던 비율, no_angle = 각도 없음, stereo = 두 카메라로 잡힌 마커 비율.", ""]
    # 검은 띠(PIP 표시, 비전을 --band 또는 --band-check 로 켠 녹화): 띠가 보인 마커가 어느 칸으로 들어갔나
    brow = []
    for h in hands:
        for fk in ("thumb", "index", "middle"):
            c = f"{h}_{fk}_band"
            if c in d.columns:
                s = d[c].fillna("").astype(str)
                seen = s[s != ""]
                if len(seen):
                    vc = seen.value_counts()
                    want = "MCP" if fk == "thumb" else "PIP"          # 띠를 그린 마커: 엄지 = MCP, 검지·중지 = PIP
                    brow.append(dict(hand=h, finger=fk, band_marker=want, frames_with_band=int(len(seen)), band_seen_share=float(len(seen) / len(d)),
                                     in_place_share=float(vc.get(want, 0) / len(seen)), **{f"on_{k}": int(vc.get(k, 0)) for k in ("MCP", "PIP", "IP", "DIP", "TIP")}))
    if brow:
        lines += ["## 검은 띠 (PIP 표시)", "", ek.md_table(pd.DataFrame(brow).round(3)), "",
                  "band_seen_share = 띠가 보인 프레임 비율. in_place_share = 띠가 보인 마커가 제자리(band_marker 칸)에 들어간 비율. "
                  "비전을 `--band-check` 로 켰다면 이 값이 '순서가 맞은 비율'이고(띠를 순서에 안 씀), `--band` 로 켰다면 띠로 바로잡은 뒤의 값이라 100% 에 가까워야 한다.", ""]
    fn = dict(static=an_static, rotate=an_rotate, dynamic=an_dynamic, twohand=an_twohand, repeat=an_repeat).get(test)
    try:
        blocks = an_angle(d, hands, segs, proto, outdir) if test == "angle" else (fn(d, hands, segs, base, outdir) if fn else [])
    except Exception as e:                                # noqa: BLE001
        import traceback
        traceback.print_exc()
        blocks = [("시험별 분석 실패", str(e))]
    if test in ("free", "angle"):
        blocks.append(("구간별 (공통 지표)", base.round(3)))
    for head, body in blocks:
        lines += [f"## {head}", "", ek.md_table(body) if isinstance(body, pd.DataFrame) else str(body), ""]
    try:
        overview_plot(d, hands, segs, outdir)
    except Exception as e:                                # noqa: BLE001
        print(f"(그림 실패: {e})")
    with open(os.path.join(outdir, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    with open(os.path.join(outdir, "summary.json"), "w", encoding="utf-8") as fp:
        json.dump(dict(rate=rs, cameras=cams.to_dict("records"), segments=base.to_dict("records")), fp, ensure_ascii=False, indent=1, default=ek.jdefault)
    print("\n" + "\n".join(lines))
    print("\n결과 폴더:", outdir)
    return outdir


def overview_plot(d, hands, segs, outdir):
    ft = d["frame_unix_time_s"].to_numpy(float)
    t0 = float(np.nanmin(ft))
    fig, axes = plt.subplots(len(hands) + 1, 1, figsize=(13, 2.6 * (len(hands) + 1)), squeeze=False)
    for hi, h in enumerate(hands):
        ax = axes[hi][0]
        for fk, col in zip(FK, ("#d81b60", "#1565c0", "#f9a825")):
            rel, est, total, valid, have = finger_arrays(d, h, fk)
            ax.plot(ft - t0, np.where(valid, total, np.nan), color=col, lw=0.9, label=fk)
            ax.plot(ft - t0, np.where(~valid & have, total, np.nan), color=col, lw=0.6, alpha=0.35)
        for s in segs:
            ax.axvline(s["t0"] - t0, color="k", lw=0.5, ls=":")
            ax.text(s["t0"] - t0, 1.02, s["label"], transform=ax.get_xaxis_transform(), fontsize=6, rotation=20)
        ax.set_ylabel(f"{h} joint-angle sum [deg]"); ax.legend(fontsize=7, loc="upper right")
    ax = axes[-1][0]
    uf = np.unique(ft[np.isfinite(ft)])
    if len(uf) > 2:
        ax.plot(uf[1:] - t0, np.diff(uf) * 1e3, lw=0.5, color="#455a64")
    ax.axhline(33.3, color="k", ls=":", lw=0.8)
    ax.set_ylabel("interval between new frames [ms]"); ax.set_xlabel("time [s]   (faint line = estimated while a marker was hidden)")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "overview.png"), dpi=120); plt.close(fig)


def cmd_card(a):
    """각도 카드: 한 점에서 0~120° 로 뻗는 선. 인쇄해서 손가락 옆면에 대고 관절을 그 각도에 맞춘다."""
    plt.rcParams["font.family"] = "Malgun Gothic"         # 한글 글자
    plt.rcParams["axes.unicode_minus"] = False
    fig = plt.figure(figsize=(8.27, 11.69))               # A4
    ax = fig.add_axes([0.05, 0.05, 0.9, 0.9])
    ax.set_aspect("equal"); ax.axis("off")
    for k, y0 in enumerate((0.0, -1.35)):                 # 두 개 (하나는 잘라 쓰기)
        ax.plot([-1.0, 0], [y0, y0], color="k", lw=2)
        for ang in range(0, 121, 15):
            r = math.radians(ang)
            ax.plot([0, math.cos(r)], [y0, y0 - math.sin(r)], color="k", lw=1.2 if ang % 30 else 2)
            ax.text(1.07 * math.cos(r), y0 - 1.07 * math.sin(r), f"{ang}°", ha="center", va="center", fontsize=11)
        ax.plot(0, y0, "o", color="#c62828", ms=6)
        ax.text(-0.98, y0 + 0.05, "몸쪽 마디를 이 선에 맞춤 (관절 중심 = 빨간 점)", fontsize=9)
    ax.set_xlim(-1.1, 1.25); ax.set_ylim(-2.6, 0.25)
    p =os.path.join(HERE, "angle_card.png")
    fig.savefig(p, dpi=200); plt.close(fig)
    print("각도 카드:", p, "(A4 로 인쇄. 굽힘 각도 0° = 쭉 편 것)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("test", choices=["static", "rotate", "dynamic", "twohand", "angle", "repeat"])
    r.add_argument("--prep", type=float, default=4.0, help="구간 사이 준비 시간 [s]")
    r.add_argument("--scale", type=float, default=1.0, help="구간 길이 배율 (0.5 = 절반)")
    r.add_argument("--reps", type=int, default=10, help="repeat: 반복 횟수")
    r.add_argument("--joint", default="index_PIP", help="angle: 잴 관절 (thumb_MCP/IP, index_MCP/PIP/DIP, middle_MCP/PIP/DIP)")
    r.add_argument("--hand", default="H1", help="angle: 손 이름")
    r.add_argument("--angles", type=float, nargs="+", default=[0, 30, 60, 90], help="angle: 맞출 각도들 [°]")
    r.add_argument("--reps-angle", type=int, default=2, help="angle: 각도 세트 반복 횟수")
    r.add_argument("--hold", type=float, default=4.0, help="angle: 자세마다 기록 시간 [s]")
    r.add_argument("--note", default=""); r.add_argument("--force", action="store_true")
    r.set_defaults(fn=cmd_record)
    r = sub.add_parser("report"); r.add_argument("name", nargs="?", default="latest"); r.set_defaults(fn=lambda a: report(a.name))
    r = sub.add_parser("card"); r.set_defaults(fn=cmd_card)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
