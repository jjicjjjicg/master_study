"""
contact_force.py — 단계 4: 손 접촉힘 평가 (로드셀 1개, 혼자)

로드셀은 '로드셀 설정/realtime_data_arduino' 의 아두이노가 보내는 값(영점 대비 전압 변화 mV, 한 줄에 하나, 115200 bps)을 그대로 읽는다.
  ※ 포트를 열면 아두이노가 다시 시작하면서 영점을 잡는다 → 포트를 여는 순간에는 로드셀에 아무것도 올리지 말 것.

  monitor                로드셀 값 보기 + 저장 (설치·영점 확인)
  calib --weights 0 50 100 200 500      추(g)를 올려 가며 mV → N 환산값 만들기  → loadcell_calib.json
  press                  손끝을 로드셀에 댄 채(손가락은 못 움직임) 가상 벽을 손가락보다 더 굽힌 곳에 둠 → 스프링이 FLEX 를 당겨 손끝이 로드셀을 누름
                         블록 1 (cmd): K 고정, 벽 깊이를 바꿔 지령 힘을 계단으로 올렸다 내림  → 모터 지령 대 손끝 힘
                         블록 2 (K)  : 벽 깊이 고정, K 를 바꿈                              → K 대 손끝 힘
  report [폴더]          press 결과 다시 분석
  ramp                   (2026-12-08) 힘을 뺀 손에서 FLEX → EXT 장력을 천천히 올려 손가락이 움직이기 시작하는 장력을 반복해서 잼 (로드셀 없음, 지도는 고치지 않음)
  ramp-report [폴더]     ramp 결과 다시 분석

    python contact_force.py monitor --port COM4
    python contact_force.py calib --port COM4 --weights 0 50 100 200 500
    python contact_force.py press --port COM4 --glove G2 --hand H1 --finger I
    python contact_force.py press --sim --no-gui            # 하드웨어·로드셀 없이 흐름만
    python contact_force.py ramp --glove G2 --hand H1 --fingers T I M --reps 3
비전(start_vision.bat)을 먼저 켜고 O, 그 손가락의 길이 지도가 있어야 한다. 결과: 이 폴더의 결과/.
"""
import argparse
import csv
import json
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import evalkit as ek                    # noqa: E402

OUT = os.path.join(HERE, "결과")
CALIB = os.path.join(HERE, "loadcell_calib.json")
pd, np, plt = ek.pd, ek.np, ek.plt
NAN = float("nan")
G = 9.80665


# ═══════════════════════════════════════════════════════ 로드셀 읽기
class Loadcell(threading.Thread):
    """아두이노가 보내는 mV 값을 읽어 (PC 시각, mV) 로 저장. 제어 기록(unix_time_s)과 같은 시계라 나중에 시각으로 맞춘다."""

    def __init__(self, port, path, baud=115200):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.path, self.running = path, True
        self.latest, self.n, self.t_last = NAN, 0, 0.0
        self.buf = []                                    # 최근 값 (시각, mV)
        self.lock = threading.Lock()

    def run(self):
        with open(self.path, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.writer(fp)
            w.writerow(["unix_time_s", "delta_mV"])
            while self.running:
                try:
                    line = self.ser.readline().decode("ascii", errors="ignore").strip()
                except Exception:                        # noqa: BLE001
                    break
                if not line:
                    continue
                try:
                    v = float(line)
                except ValueError:
                    continue
                t = time.time()
                w.writerow([f"{t:.4f}", v])
                with self.lock:
                    self.latest, self.t_last = v, t
                    self.n += 1
                    self.buf.append((t, v))
                    del self.buf[:-2000]
                if self.n % 50 == 0:
                    fp.flush()
        try:
            self.ser.close()
        except Exception:                                # noqa: BLE001
            pass

    def mean(self, seconds):
        """최근 seconds 초의 평균과 표준편차"""
        with self.lock:
            x = [v for (t, v) in self.buf if t >= time.time() - seconds]
        return (float(np.mean(x)), float(np.std(x)), len(x)) if x else (NAN, NAN, 0)

    def stop(self):
        self.running = False


def open_loadcell(port, path):
    print(f"로드셀 {port} 여는 중 — 로드셀에 아무것도 올리지 마세요 (아두이노가 영점을 잡는 중, 약 5초)")
    lc = Loadcell(port, path)
    lc.start()
    t0 = time.time()
    while time.time() - t0 < 8.0 and lc.n < 20:
        time.sleep(0.1)
    if lc.n < 20:
        lc.stop()
        raise SystemExit(f"로드셀 값이 안 들어옴 ({port}). 포트 번호, 아두이노 연결, 다른 프로그램(realtime_data.py·시리얼 모니터)이 포트를 쓰고 있지 않은지 확인.")
    time.sleep(1.0)
    return lc


def load_calib():
    if os.path.isfile(CALIB):
        with open(CALIB, "r", encoding="utf-8") as fp:
            return json.load(fp)
    return None


def cmd_monitor(a, _):
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, f"loadcell_{ek.stamp()}.csv")
    lc = open_loadcell(a.port, path)
    cal = load_calib()
    k = cal["N_per_mV"] if cal else None
    print("저장:", path, "  (Ctrl+C 로 끝)")
    try:
        t0, n0 = time.time(), lc.n
        while True:
            time.sleep(0.5)
            m, s, n = lc.mean(0.5)
            rate = (lc.n - n0) / max(time.time() - t0, 1e-6)
            sys.stdout.write(f"\r  {m:8.3f} mV  (±{s:.3f})" + (f"  = {m * k:7.3f} N" if k else "  (환산값 없음 → calib)") + f"   {rate:.0f} 개/초   ")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    lc.stop()
    time.sleep(0.4)
    d = pd.read_csv(path, encoding="utf-8-sig")
    if len(d) > 20:
        dt = np.diff(d["unix_time_s"])
        print(f"\n표본 {len(d)}개, 평균 {1 / np.mean(dt):.1f} 개/초, 잡음(표준편차) {d['delta_mV'].std():.3f} mV" + (f" = {d['delta_mV'].std() * k:.3f} N" if k else ""))


def cmd_calib(a, _):
    os.makedirs(OUT, exist_ok=True)
    lc = open_loadcell(a.port, os.path.join(OUT, f"loadcell_calib_{ek.stamp()}.csv"))
    pts = []
    print("추를 로드셀의 '손끝이 닿을 자리'에 올립니다. 올린 뒤 흔들림이 멈추면 Enter.")
    for rep in range(a.reps):
        for w in a.weights:
            input(f"  [{rep + 1}/{a.reps}] {w:g} g 올리고 Enter (0 = 아무것도 없음) ")
            time.sleep(1.0 + a.seconds)
            m, s, n = lc.mean(a.seconds)
            pts.append(dict(weight_g=float(w), force_N=float(w) / 1000 * G, mV=m, sd_mV=s, n=n))
            print(f"      {m:.3f} mV (±{s:.3f}, {n}개)")
    lc.stop()
    t = pd.DataFrame(pts)
    p = np.polyfit(t["mV"], t["force_N"], 1)
    fit = np.polyval(p, t["mV"])
    r2 = 1 - np.sum((t["force_N"] - fit) ** 2) / max(np.sum((t["force_N"] - t["force_N"].mean()) ** 2), 1e-12)
    res = dict(N_per_mV=float(p[0]), offset_N=float(p[1]), r2=float(r2), rmse_N=float(np.sqrt(np.mean((t["force_N"] - fit) ** 2))),
               max_err_N=float(np.max(np.abs(t["force_N"] - fit))), noise_N=float(t["sd_mV"].mean() * abs(p[0])),
               date=time.strftime("%Y-%m-%d %H:%M:%S"), port=a.port, points=pts)
    with open(CALIB, "w", encoding="utf-8") as fp:
        json.dump(res, fp, ensure_ascii=False, indent=1)
    fig, ax = plt.subplots(figsize=(4.6, 4))
    ax.plot(t["mV"], t["force_N"], "o"); xs = np.linspace(t["mV"].min(), t["mV"].max(), 10); ax.plot(xs, np.polyval(p, xs), "-", lw=1)
    ax.set_xlabel("load cell output change [mV]"); ax.set_ylabel("applied force [N]"); ax.set_title(f"{p[0]:.4f} N/mV   R² {r2:.4f}")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "loadcell_calib.png"), dpi=130); plt.close(fig)
    print(f"\n환산값 {p[0]:.5f} N/mV (R² {r2:.4f}, 직선에서 벗어난 정도 RMS {res['rmse_N']:.3f} N, 최대 {res['max_err_N']:.3f} N, 잡음 {res['noise_N']:.3f} N)")
    print("저장:", CALIB)
    if r2 < 0.995:
        print("※ R² 가 낮음: 추를 올린 자리가 매번 달랐거나, 로드셀이 흔들렸거나, 측정 범위를 넘었을 수 있음. 다시 해 볼 것.")


# ═══════════════════════════════════════════════════════ 비전 같이 켜기
def ensure_vision(rig):
    """(2026-12-08) 비전 프로그램이 꺼져 있으면 같이 켠다 (1207 v2 의 run.bat 과 같은 옵션: 손등 빨강, --band)."""
    rx = getattr(rig, "rx", None)

    def alive(wait):
        t0 = time.time()
        while time.time() - t0 < wait:
            cur = getattr(rx, "latest", None)
            if cur is not None and time.time() - cur[1] < 1.0:
                return True
            time.sleep(0.1)
        return False

    if alive(1.5):
        print("비전: 이미 켜져 있음")
        return
    ek.cmd_vision(["--back-color", "red", "--band"])
    print("비전 창이 뜨는 중… (카메라가 켜질 때까지 기다립니다)")
    if not alive(90.0):
        print("※ 비전 값이 아직 안 들어옵니다. 비전 창을 확인하세요.")
    input("비전 창에서 손을 편 채 O 를 눌러 등록한 뒤, 이 창에서 Enter ")


# ═══════════════════════════════════════════════════════ 눌러 보기
def cmd_press(a, _):
    a.fingers = [a.finger]
    lc_holder = {}

    def protocol(ex):
        r = ex.run
        g = r.names[0]
        f = r.rig.fingers[g]
        seq = []
        if "cmd" in a.blocks:
            ds = sorted(a.depths)
            for d_ in ds + ds[-2::-1]:                                    # 올렸다가 내림 (이력 확인)
                seq.append(("cmd", a.K, d_))
        if "K" in a.blocks:
            for K in a.Ks:
                seq.append(("K", K, a.depth))
        seq = seq * a.reps
        ex.meta.update(press=dict(hold=a.hold, sequence=seq), loadcell_port=a.port, loadcell_calib=load_calib())
        # (2026-12-08) 3초로는 손끝을 로드셀에 올려놓기에 모자랐다 (첫 시행이 손을 옮기는 도중에 시작됨) → --place 초 동안 남은 시간을 보여 주며 기다린다
        for left in range(int(a.place), 0, -1):
            r.msg = f"손끝을 로드셀에 올려놓으세요 — {left}초 뒤 시작 (힘은 빼고, 손가락·손을 움직이지 않기)"
            if not r.wait(1.0):
                return
        deg_ref = f.flex.deg                                              # 손끝을 올려놓은 직후의 FLEX 스풀 각 (당기기 전)

        def release():
            """(2026-12-08) 시행이 끝나면 FLEX 를 처음 자리까지 풀어 준다. FLEX 스풀은 0 N 으로 놓아도 그 자리에 남아서,
            09:47 실행에서는 당긴 힘이 다음 시행까지 손끝에 남았다 (쉬는 구간의 손끝 힘 0 → 최대 1.9 N). 그러면 '시행 직전을 0 으로' 보는 분석이 틀어진다."""
            if a.release <= 0:
                return True

            def mon(run, dt):
                e = f.flex.deg - (deg_ref + 5.0)
                f.ext.target_N = 0.0
                f.flex.target_N = -a.release * min(1.0, e / 30.0) if e > 0 else 0.0
            r.spring(False)
            r.monitors[:] = [mon]
            t0 = time.perf_counter()
            ok = True
            while time.perf_counter() - t0 < 4.0 and f.flex.deg > deg_ref + 8.0:
                r.msg = "FLEX 푸는 중 — 손끝은 로드셀에 그대로"
                if not r.wait(0.1):
                    ok = False
                    break
            r.monitors[:] = []
            return ok

        for i, (blk, K, depth) in enumerate(seq):
            q0 = f.est.q
            wall = min(1.1, q0 + depth)
            Fexp = min(a.f_max, K * max(0.0, depth - ex.sd.DEADBAND))
            if not ex.trial(f"p{i + 1:02d}_{blk}_K{K:g}_d{depth:g}", blk, f"[{i + 1}/{len(seq)}] 누르는 중 — 손가락 힘은 빼고 가만히  (K {K:g}, 지령 약 {Fexp:.1f} N)", a.hold,
                            gains={g: K}, partners={g: f"clamp:{wall}"}, human=(lambda t, q0=q0: q0),
                            info=dict(block=blk, K_set=K, depth=depth, q0=q0, wall=wall, F_expected=Fexp)):
                return
            if not release():
                return

    _, MultiExp = ek.make_classes()
    ex = MultiExp("f1_press", a, OUT)
    if not a.sim and not a.no_vision:
        ensure_vision(ex.run.rig)
    if a.port and not a.sim:
        lc_holder["lc"] = open_loadcell(a.port, os.path.join(ex.outdir, "loadcell.csv"))
    else:
        print("(로드셀 포트를 주지 않음 → 모터 지령만 기록. 로드셀을 따로 기록했다면 report --loadcell <csv> 로 합칠 수 있음)")
    try:
        if a.ready < 3.0:
            a.ready = 3.0                                                 # 시행 사이 쉬는 구간이 로드셀 기준값이 된다
        folder = ex.go(protocol, "F1 손끝 접촉힘 (손끝을 로드셀에 댄 채 가만히)")
    finally:
        if lc_holder.get("lc"):
            lc_holder["lc"].stop()
            time.sleep(0.5)
    report(folder)


def report(folder, loadcell=None):
    d, meta, names = ek.load_log(folder)
    g = names[0]
    lp = loadcell or os.path.join(folder, "loadcell.csv")
    L = pd.read_csv(lp, encoding="utf-8-sig") if os.path.isfile(lp) else None
    cal = meta.get("loadcell_calib") or load_calib()
    k = cal["N_per_mV"] if cal else NAN
    tinfo = {t["trial"]: t for t in meta.get("trials", [])}
    hold = (meta.get("press") or {}).get("hold", 5.0)
    rows = []
    b0 = [None]
    for tr in [t for t in dict.fromkeys(d["trial"]) if t]:
        r = d[d["trial"] == tr]
        if len(r) < 50:
            continue
        info = tinfo.get(tr, {})
        t = r["t"].to_numpy(float)
        ut = r["unix_time_s"].to_numpy(float)
        pl = (r["level"].to_numpy(float) > 0.98) & (t >= t[0] + 0.45 * hold)          # 힘이 다 올라간 뒤의 구간
        if pl.sum() < 20:
            continue
        pq, _ = ek.partner_cols(r, g)
        row = dict(trial=tr, block=info.get("block", r["cond"].iloc[0]), K=float(r[f"{g}_K"].iloc[-1]), depth=info.get("depth", NAN),
                   F_cmd_N=float(r[f"{g}_F"].to_numpy(float)[pl].mean()), flex_N=float(r[f"{g}_flex_N"].to_numpy(float)[pl].mean()),
                   ext_N=float(r[f"{g}_ext_N"].to_numpy(float)[pl].mean()), q=float(r[f"{g}_q"].to_numpy(float)[pl].mean()),
                   q_moved=float(r[f"{g}_q"].to_numpy(float)[pl].mean() - info.get("q0", NAN)), bend_diff=float((pq - r[f"{g}_q"].to_numpy(float))[pl].mean()),
                   vision_ok=float((r[f"{g}_vision_ok"] == 1).mean()))
        row.update(force_mV=NAN, force_N=NAN, force_sd_N=NAN, rise_10_90_s=NAN, delay_s=NAN, pre_N=NAN, force_abs_N=NAN)
        if L is not None and len(L) > 20:
            lt, lv = L["unix_time_s"].to_numpy(float), L["delta_mV"].to_numpy(float)
            base = lv[(lt >= ut[0] - 1.5) & (lt < ut[0] - 0.1)]
            plat = lv[(lt >= ut[pl][0]) & (lt <= ut[pl][-1])]
            if len(base) > 5 and len(plat) > 5:
                b = float(np.median(base))
                if b0[0] is None:
                    b0[0] = b                                              # 첫 시행 직전 = 손끝만 올려놓은 상태
                # pre_N = 이 시행 직전에 손끝에 남아 있던 힘 (0 에 가까워야 함), force_abs_N = 첫 시행 직전을 0 으로 본 손끝 힘
                row.update(pre_N=float((b - b0[0]) * k), force_abs_N=float((np.mean(plat) - b0[0]) * k))
                row.update(force_mV=float(np.mean(plat) - b), force_N=float((np.mean(plat) - b) * k), force_sd_N=float(np.std(plat) * abs(k)))
                seg = (lt >= ut[0]) & (lt <= ut[-1])
                x, tt = lv[seg] - b, lt[seg] - ut[0]
                amp = np.mean(plat) - b
                if abs(amp) > 5 * max(np.std(base), 1e-6) and len(x) > 10:
                    xn = x / amp
                    i10, i90 = np.where(xn >= 0.1)[0], np.where(xn >= 0.9)[0]
                    if len(i10) and len(i90):
                        row["rise_10_90_s"] = float(tt[i90[0]] - tt[i10[0]])
                        Fc = r[f"{g}_F"].to_numpy(float)
                        c10 = np.where(Fc >= 0.1 * row["F_cmd_N"])[0]
                        if len(c10):
                            row["delay_s"] = float(tt[i10[0]] - (ut[c10[0]] - ut[0]))      # 지령이 10% 오른 뒤 손끝 힘이 10% 오르기까지
        rows.append(row)
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "press_trials.csv"), index=False, encoding="utf-8-sig")
    blocks = [("시행별 (힘이 다 올라간 뒤의 평균)", res.round(3))]
    have = len(res) and res["force_N"].notna().sum() >= 3
    if have:
        ok = res.dropna(subset=["force_N"])
        txt = []
        c = ok[ok["block"] == "cmd"]
        if len(c) >= 3:
            p = np.polyfit(c["flex_N"], c["force_N"], 1)
            fit = np.polyval(p, c["flex_N"])
            r2 = 1 - np.sum((c["force_N"] - fit) ** 2) / max(np.sum((c["force_N"] - c["force_N"].mean()) ** 2), 1e-12)
            dead = -p[1] / p[0] if abs(p[0]) > 1e-6 else NAN
            half = len(c) // 2 + 1
            up, dn = c.iloc[:half], c.iloc[half:]
            hys = NAN
            if len(dn):
                m = up.merge(dn, on="depth", suffixes=("_up", "_dn"))
                hys = float((m["force_N_dn"] - m["force_N_up"]).mean()) if len(m) else NAN
            txt.append(f"- 모터 지령 대 손끝 힘 (블록 cmd): 손끝 힘 = {p[0]:.3f} × FLEX 지령 {p[1]:+.3f} N,  R² {r2:.3f}  → 전달 비율 {p[0] * 100:.0f}%, "
                       f"힘이 나오기 시작하는 지령(마찰로 잃는 양) 약 {dead:.2f} N, 내릴 때 − 올릴 때 차이(이력) {hys:+.2f} N")
        kk = ok[ok["block"] == "K"]
        if len(kk) >= 3:
            p2 = np.polyfit(kk["K"], kk["force_N"], 1)
            fit2 = np.polyval(p2, kk["K"])
            r22 = 1 - np.sum((kk["force_N"] - fit2) ** 2) / max(np.sum((kk["force_N"] - kk["force_N"].mean()) ** 2), 1e-12)
            txt.append(f"- K 대 손끝 힘 (블록 K, 벽 깊이 {kk['depth'].iloc[0]:g}): 손끝 힘 = {p2[0]:.3f} × K {p2[1]:+.3f} N,  R² {r22:.3f}  "
                       f"(이론: 지령 = K × (깊이 − 불감대 0.02) → 기울기 {kk['depth'].iloc[0] - 0.02:.2f} × 전달 비율)")
        txt.append(f"- 손끝 힘이 오르는 시간(10→90%) 중앙값 {ok['rise_10_90_s'].median():.2f} s, 지령 대비 지연 중앙값 {ok['delay_s'].median():.2f} s "
                   "(지령 자체가 2 s 에 걸쳐 켜지고 40 N/s 로 제한되므로 '계단 응답'은 아님)")
        txt.append(f"- 같은 조건 반복의 표준편차(평균) {ok.groupby(['block', 'K', 'depth'])['force_N'].std().mean():.3f} N")
        blocks.append(("요약", "\n".join(txt)))
        fig, ax = plt.subplots(1, 3, figsize=(14, 4))
        for blk, mk in (("cmd", "o"), ("K", "s")):
            x = ok[ok["block"] == blk]
            ax[0].plot(x["flex_N"], x["force_N"], mk, label=f"block {blk}")
        lim = [0, float(ok["flex_N"].max()) * 1.1]
        ax[0].plot(lim, lim, "k:", lw=1, label="1:1")
        ax[0].set_xlabel("FLEX tension command [N]"); ax[0].set_ylabel("fingertip force (load cell) [N]"); ax[0].set_title("command vs fingertip force"); ax[0].legend(fontsize=7)
        if len(kk):
            ax[1].plot(kk["K"], kk["force_N"], "s", label="fingertip force"); ax[1].plot(kk["K"], kk["flex_N"], "x", color="0.5", label="FLEX command")
        ax[1].set_xlabel("K [N per full bend]"); ax[1].set_ylabel("force [N]"); ax[1].set_title("K vs force"); ax[1].legend(fontsize=7)
        lt, lv = L["unix_time_s"].to_numpy(float), L["delta_mV"].to_numpy(float)
        u0 = d["unix_time_s"].iloc[0]
        ax[2].plot(d["unix_time_s"] - u0, d[f"{g}_flex_N"], color="#2e7d32", lw=0.8, label="FLEX command [N]")
        ax[2].plot(lt - u0, (lv - np.median(lv[:50])) * k, color="#c62828", lw=0.8, label="load cell [N] (from start value)")
        ax[2].set_xlabel("time [s]"); ax[2].set_title("time course"); ax[2].legend(fontsize=7)
        fig.tight_layout(); fig.savefig(os.path.join(folder, "press.png"), dpi=130); plt.close(fig)
    else:
        blocks.append(("로드셀", "로드셀 기록이 없거나 환산값(loadcell_calib.json)이 없어 손끝 힘은 비어 있음. 모터 지령만 정리함."))
    blocks.append(("읽는 법", "F_cmd = 스프링-댐퍼 힘 지령, flex_N = FLEX 모터에 실제 나간 장력 지령, force_N = 로드셀로 잰 손끝 힘 (시행 직전 1.5 s 를 0 으로 봄). "
                           "bend_diff = 벽 − 손가락 굽힘 (손가락이 눌리며 조금 움직이면 줄어든다 → q_moved). 손끝 힘은 손가락 자세·로드셀에 닿는 각도에 따라 달라지므로 자세를 사진으로 남길 것. "
                           "텐던 장력과 손끝 힘은 모멘트 팔 비율만큼 다르므로 전달 비율이 100% 가 아닌 게 정상이다 (값이 '일정하고 직선인지'가 중요)."))
    ek.analyze_ctrl(folder, "F1 손끝 접촉힘", groups=["힘 (K → 모터 지령)"], extra_blocks=lambda res_, d_, m_: blocks, max_plots=4)


# ═══════════════════════════════════════════════════════ 장력 올리기 (손가락이 움직이기 시작하는 장력)
def cmd_ramp(a, _):
    """(2026-12-08) 힘을 뺀 손에서 FLEX → EXT 텐던 장력을 천천히 올려, 굽힘이 변하기 시작하는 장력을 손가락마다 여러 번 잰다.
    캘리브레이션 기록(손가락당 1회)으로만 보던 값을 반복해서 재기 위한 것. 길이 지도는 읽기만 하고 고치지 않는다."""
    a.t_max = min(a.t_max, 8.0)                                       # 8 N = 스프링-댐퍼 힘 상한과 같은 값 (모터 전류 1.95 A)

    def protocol(ex):
        r = ex.run
        fg = r.rig.fingers
        st = dict(g=None, side="rest", t0=0.0, boost=0.0)
        ref = {}
        ex.meta.update(ramp=dict(t_max=a.t_max, rate=a.rate, reps=a.reps, top=a.top, rest=a.rest, release=a.release, down=a.down, pay_speed=a.pay_speed))

        def mon(run, dt):                                                 # 제어기가 정한 지령을 덮어쓴다 (스프링 꺼짐). 재는 손가락 말고는 양쪽 0 N
            for g in r.names:
                f = fg[g]
                fl = ex_ = 0.0
                if g == st["g"]:
                    T = min(a.t_max, a.rate * (time.perf_counter() - st["t0"]))
                    rf, re = ref.get(g, (f.flex.deg, f.ext.deg))
                    if st["side"] == "flex":
                        fl = T
                    elif st["side"] == "ext":
                        ex_ = T
                    elif st["side"] in ("down_flex", "down_ext"):
                        # (2026-12-08 11:26 실행) 맨 위(5.5 N)에서 한 번에 0 으로 놓았더니 늘어났던 텐던이 스풀을 되감아 중지 EXT 가 4004 °/s → 과속 정지.
                        # 그래서 장력을 --down N/s 로 천천히 내린다.
                        Td = max(0.0, a.t_max - a.down * (time.perf_counter() - st["t0"]))
                        fl, ex_ = (Td, 0.0) if st["side"] == "down_flex" else (0.0, Td)
                    elif st["side"] == "pay_flex":
                        # FLEX 스풀은 0 N 으로 놓아도 그 자리에 남는다 → 편 자세의 자리까지 풀어 줌 (안 풀면 EXT 가 FLEX 모터를 끌고 가야 해서 폄이 무거워진다).
                        # 같은 실행에서 중지 FLEX 는 -0.4 N 으로는 584° 에서 멈춰 버렸다 → 멈춰 있으면 힘을 조금씩 더하고(+0.6 N 까지), 풀리는 속도가 --pay-speed 에 가까워지면 힘을 줄인다.
                        e = f.flex.deg - (rf + 5.0)
                        if e > 0:
                            v = max(0.0, -f.flex.vel)
                            # (11:46 실행) 0.4 N 으로는 엄지 100 °/s, 중지 25 °/s 로만 풀려 8초 안에 못 끝났다 (엄지 332°, 중지 953° 남음) → 기본 0.9 N (v2 의 FLEX 풀기 상한과 같음), 느리면 힘을 더함
                            st["boost"] = min(0.6, st["boost"] + 0.6 * dt) if (v < 200.0 and e > 20.0) else max(0.0, st["boost"] - 2.0 * dt)
                            fl = -(a.release * min(1.0, e / 60.0) + st["boost"]) * max(0.0, 1.0 - v / a.pay_speed)
                f.flex.target_N, f.ext.target_N = fl, ex_

        def run_for(side, sec, msg):
            st.update(side=side, t0=time.perf_counter())
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < sec:
                r.msg = f"{msg}   (남은 시간 {sec - (time.perf_counter() - t0):.0f}초)"
                if not r.wait(0.1):
                    return False
            return True

        def let_go(side, g):
            """장력을 천천히 내린 뒤, FLEX 였다면 스풀을 편 자세의 자리까지 풀어 준다. EXT 는 손으로 쉽게 끌려나오므로 0 N 으로 둔다."""
            f = fg[g]
            if not run_for("down_" + side, a.t_max / a.down + 0.3, "장력 내리는 중 — 힘 빼고 가만히"):
                return False
            if side == "flex":
                st.update(side="pay_flex", boost=0.0)
                t0 = time.perf_counter()
                while time.perf_counter() - t0 < 8.0 and f.flex.deg > ref[g][0] + 30.0:      # 30° 안쪽이면 다 풀린 것으로 본다 (스풀 이동량 600~1400° 에 비해 작음)
                    r.msg = "FLEX 텐던 푸는 중 — 힘 빼고 가만히"
                    if not r.wait(0.1):
                        return False
            st.update(side="rest")
            return True

        r.spring(False)
        r.monitors[:] = [mon]
        for left in range(int(a.place), 0, -1):
            r.msg = f"손을 편 채 힘을 빼고 가만히 두세요 — {left}초 뒤 시작"
            if not r.wait(1.0):
                return
        n, i = len(r.names) * a.reps * 2, 0
        for g in r.names:
            fid, f = g.split("_")[1], fg[g]
            st.update(g=g, side="rest")
            if not r.wait(1.5):
                return
            ref[g] = (f.flex.deg, f.ext.deg)                              # 편 자세에서의 스풀 각 (당기기 전)
            for rep in range(1, a.reps + 1):
                for side, word in (("flex", "굽히는"), ("ext", "펴는")):
                    i += 1
                    r.msg = f"[{i}/{n}] 다음: {ek.FNAME[fid]} {word} 쪽 — 힘 빼고 가만히"
                    if not r.wait(a.rest):
                        return
                    name = f"{fid}_{side}_{rep}"
                    q0 = f.est.q
                    r.label(trial=name, cond=side)
                    r.event("TRIAL_START")
                    ok = run_for(side, a.t_max / a.rate + a.top, f"[{i}/{n}] {ek.FNAME[fid]} {word} 쪽 장력을 올리는 중 (최대 {a.t_max:g} N) — 힘 빼고 가만히")
                    r.event("TRIAL_END")
                    r.label(trial="", cond="")
                    ex.trials.append(dict(trial=name, cond=side, finger=g, rep=rep, q0=q0, q_end=f.est.q, flex_left_deg=None))
                    if not ok or not let_go(side, g):
                        return
                    ex.trials[-1]["flex_left_deg"] = float(f.flex.deg - ref[g][0])      # 풀고 난 뒤 FLEX 스풀이 편 자세 자리에서 얼마나 남았나 (크면 덜 풀린 것)
        r.monitors[:] = []

    _, MultiExp = ek.make_classes()
    ex = MultiExp("f2_ramp", a, OUT)
    if not a.sim and not a.no_vision:
        ensure_vision(ex.run.rig)
    folder = ex.go(protocol, "F2 손가락이 움직이기 시작하는 장력 (힘을 빼고 가만히)")
    ramp_report(folder)


def ramp_report(folder):
    d, meta, names = ek.load_log(folder)
    info = meta.get("ramp") or {}
    rows, curves = [], []
    for t in meta.get("trials", []):
        g, side = t.get("finger"), t.get("cond")
        r = d[d["trial"] == t.get("trial")]
        if g is None or len(r) < 50:
            continue
        sgn = 1.0 if side == "flex" else -1.0
        T = r[f"{g}_{side}_N"].to_numpy(float)
        q = pd.Series(r[f"{g}_q"].to_numpy(float)).rolling(25, center=True, min_periods=1).median().to_numpy()
        n_up = int(np.argmax(T)) + 1                                      # 올라가는 구간만 (맨 위에서 머무는 구간 제외)
        T, q = T[:n_up], q[:n_up]
        base = q[(T >= 0.2) & (T <= 1.0)]
        if len(base) < 10:
            continue
        q0 = float(np.median(base))

        def start(dq):
            """굽힘이 처음 자세에서 dq 넘게 변한 뒤 다시 돌아오지 않는 첫 장력. 끝까지 안 변하면 NaN."""
            below = np.where(sgn * (q - q0) <= dq)[0]
            j = below[-1] + 1 if len(below) else 0
            return float(T[j]) if j < len(T) else NAN
        rows.append(dict(trial=t["trial"], finger=g.split("_")[1], side=side, rep=t.get("rep"), start_N=start(0.05), start_N_d003=start(0.03), start_N_d010=start(0.10),
                         q0=q0, q_end=float(q[-1]), moved=float(sgn * (q[-1] - q0)), vision_ok=float((r[f"{g}_vision_ok"] == 1).mean()),
                         flex_deg_start=float(r[f"{g}_flex_deg"].iloc[0]), ext_deg_start=float(r[f"{g}_ext_deg"].iloc[0])))
        curves.append((g.split("_")[1], side, T, q, rows[-1]["start_N"], q0))
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(folder, "ramp_trials.csv"), index=False, encoding="utf-8-sig")
    if not len(res):
        print("분석할 시행이 없음:", folder)
        return
    sm = res.groupby(["finger", "side"]).agg(n=("start_N", "count"), start_mean_N=("start_N", "mean"), start_min_N=("start_N", "min"), start_max_N=("start_N", "max"),
                                             d003_mean_N=("start_N_d003", "mean"), d010_mean_N=("start_N_d010", "mean"), moved_mean=("moved", "mean"),
                                             vision_ok=("vision_ok", "mean")).reset_index()
    col = {"T": "#00b894", "I": "#257de0", "M": "#f47230"}
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for fid, side, T, q, s, q0 in curves:
        k = 0 if side == "flex" else 1
        ax[k].plot(T, q - q0, color=col.get(fid, "0.3"), lw=1.2, alpha=0.8)
        if s == s:
            ax[k].plot([s], [np.interp(s, T, q - q0)], "o", ms=6, mfc="white", mec=col.get(fid, "0.3"), mew=1.5)
    for k, name in ((0, "FLEX"), (1, "EXT")):
        for fid in dict.fromkeys(c[0] for c in curves):
            ax[k].plot([], [], color=col.get(fid, "0.3"), lw=2, label=fid)
        ax[k].set_xlabel(f"{name} tension command [N]"); ax[k].set_title(f"{name} ramp ({info.get('rate', NAN):g} N/s): bend change from start"); ax[k].grid(alpha=0.3); ax[k].legend(fontsize=8)
    ax[0].set_ylabel("bend q - q at start")
    fig.tight_layout(); fig.savefig(os.path.join(folder, "ramp.png"), dpi=130); plt.close(fig)
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write(f"# F2 손가락이 움직이기 시작하는 장력\n\n{meta.get('start', '')}  장갑 {meta.get('glove')}  손가락 {' '.join(meta.get('fingers', []))}"
                 f"{'  (가상 손가락 --sim)' if meta.get('sim') else ''}\n\n"
                 f"장력을 {info.get('rate', NAN):g} N/s 로 {info.get('t_max', NAN):g} N 까지 올림, 손가락·방향마다 {info.get('reps', '?')}회. "
                 "start_N = 굽힘이 처음 자세(장력 0.2~1.0 N 구간의 중앙값)에서 0.05 넘게 변한 뒤 돌아오지 않는 첫 장력. d003·d010 = 기준을 0.03, 0.10 으로 바꿨을 때. "
                 "moved = 끝까지 올렸을 때 굽힘이 변한 양. 값이 비어 있으면 끝까지 그만큼 움직이지 않은 것.\n\n"
                 "## 손가락·방향별\n\n" + ek.md_table(sm.round(3)) + "\n\n## 시행별\n\n" + ek.md_table(res.round(3)) + "\n\n![](ramp.png)\n")
    print("\n" + sm.round(2).to_string(index=False))
    print("결과:", folder)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("monitor"); c.add_argument("--port", default="COM4"); c.set_defaults(fn=cmd_monitor)
    c = sub.add_parser("calib"); c.add_argument("--port", default="COM4")
    c.add_argument("--weights", type=float, nargs="+", default=[0, 50, 100, 200, 500], help="올릴 추 [g] (0 포함)")
    c.add_argument("--reps", type=int, default=2); c.add_argument("--seconds", type=float, default=3.0); c.set_defaults(fn=cmd_calib)
    c = sub.add_parser("press"); ek.add_run_opts(c, K=10.0)
    c.add_argument("--finger", default="I", choices=["T", "I", "M"]); c.add_argument("--port", default="", help="로드셀 아두이노 포트 (예: COM4). 없으면 모터 지령만")
    c.add_argument("--blocks", nargs="+", default=["cmd", "K"], choices=["cmd", "K"])
    c.add_argument("--depths", type=float, nargs="+", default=[0.07, 0.12, 0.17, 0.22, 0.32], help="블록 cmd: 벽을 손가락보다 얼마나 더 굽힌 곳에 둘지 (지령 = K × (깊이 − 0.02))")
    c.add_argument("--Ks", type=float, nargs="+", default=[4, 8, 12, 16], help="블록 K: K 값들"); c.add_argument("--depth", type=float, default=0.2, help="블록 K: 벽 깊이")
    c.add_argument("--hold", type=float, default=6.0, help="한 번 누르는 시간 [s] (앞 2초는 힘이 올라가는 중)"); c.add_argument("--reps", type=int, default=2)
    c.add_argument("--no-vision", action="store_true", help="비전 프로그램을 같이 켜지 않음")
    c.add_argument("--release", type=float, default=0.4, help="시행이 끝날 때마다 FLEX 를 처음 자리까지 풀어 주는 힘 [N] (0 = 안 함)")
    c.add_argument("--place", type=float, default=15.0, help="0점을 잡은 뒤 손끝을 로드셀에 올려놓을 시간 [s]")
    c.set_defaults(fn=cmd_press)
    c = sub.add_parser("report"); c.add_argument("folder", nargs="?", default="latest"); c.add_argument("--loadcell", default=None, help="따로 기록한 로드셀 csv (unix_time_s, delta_mV)")
    c.set_defaults(fn=lambda a, r: report(ek.resolve(OUT, a.folder, "f1_"), a.loadcell))
    c = sub.add_parser("ramp"); ek.add_run_opts(c, K=0.0)
    c.add_argument("--t-max", type=float, default=5.5, help="올릴 최대 장력 [N] (8 까지)"); c.add_argument("--rate", type=float, default=0.5, help="장력을 올리는 빠르기 [N/s]")
    c.add_argument("--reps", type=int, default=3, help="손가락·방향마다 반복 횟수"); c.add_argument("--top", type=float, default=1.0, help="맨 위에서 머무는 시간 [s]")
    c.add_argument("--rest", type=float, default=2.0, help="올리기 전 쉬는 시간 [s]"); c.add_argument("--release", type=float, default=0.9, help="끝난 뒤 FLEX 텐던을 처음 자리까지 풀어 주는 힘 [N]")
    c.add_argument("--place", type=float, default=5.0, help="시작 전 기다리는 시간 [s]"); c.add_argument("--no-vision", action="store_true", help="비전 프로그램을 같이 켜지 않음")
    c.add_argument("--down", type=float, default=3.0, help="맨 위에서 장력을 내리는 빠르기 [N/s]"); c.add_argument("--pay-speed", type=float, default=600.0, help="FLEX 를 풀 때 스풀 속도 상한 [deg/s]")
    c.set_defaults(fn=cmd_ramp)
    c = sub.add_parser("ramp-report"); c.add_argument("folder", nargs="?", default="latest")
    c.set_defaults(fn=lambda a, r: ramp_report(ek.resolve(OUT, a.folder, "f2_")))
    args = ap.parse_args()
    args.fn(args, None)


if __name__ == "__main__":
    main()
