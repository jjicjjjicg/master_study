"""
evalkit.py — 1203 실험 셋업 공통 모듈 (단계 1~4 의 스크립트가 같이 씀)

  · 제어 코드는 '1129 비전모터통합' 폴더의 것을 그대로 불러 쓴다 (bilateral_sd.py, sd_validate.py). 이 폴더에는 복사본을 두지 않는다.
  · MultiRun / MultiExp : 장갑 하나의 손가락 여러 개(엄지·검지·중지)를 손가락마다 가상 상대와 연결해 돌리는 실행 틀.
                          제어 계산(Finger.control, follower, 0점, 안전 정지)은 bilateral_sd 의 것을 그대로 쓴다.
  · analyze_ctrl(folder) : 제어 기록(log.csv) 분석 — 제어 주기, 비전 갱신·지연, 시행×손가락별 움직임·부드러움·장력·힘 지표.
                           sd_validate.py 가 만든 옛 기록(손가락 하나)도 같은 함수로 읽는다.
  · analyze_calib(path)  : 길이 지도 만들기 기록(sd_logs/*_calib_*.csv) 분석 — 모터가 굽히고 펴는 동작이 되는지.

  python evalkit.py vision [옵션]     비전 v2 프로그램을 새 창으로 켬 (start_vision.bat 이 부름)
"""
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CTRL_DIR = os.path.join(os.path.dirname(HERE), "1129 비전모터통합")
VISION_PY = r"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe"
VISION_SCRIPT = "step4_finger_bend_3d_v2.py"
if CTRL_DIR not in sys.path:
    sys.path.insert(0, CTRL_DIR)

import numpy as np                      # noqa: E402
import pandas as pd                     # noqa: E402
import matplotlib                       # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt         # noqa: E402

import warnings                         # noqa: E402
warnings.simplefilter("ignore", RuntimeWarning)      # 빈 구간의 평균 등 (표에는 빈칸으로 나온다)
warnings.simplefilter("ignore", FutureWarning)
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3})
FNAME = {"T": "엄지", "I": "검지", "M": "중지"}
FEN = {"T": "thumb", "I": "index", "M": "middle"}
NAN = float("nan")


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


# ═══════════════════════════════════════════════════════ 작은 도구
def md_table(df, fmt="{:.3g}"):
    if df is None or len(df) == 0:
        return "(없음)"
    cols = list(df.columns)
    out = ["| " + " | ".join(str(c) for c in cols) + " |", "| " + " | ".join("---" for _ in cols) + " |"]
    for _, r in df.iterrows():
        cells = []
        for c in cols:
            v = r[c]
            if isinstance(v, (float, np.floating)):
                cells.append("" if v != v else fmt.format(v))
            else:
                cells.append(str(v))
        out.append("| " + " | ".join(cells) + " |")
    return "\n".join(out)


def jdefault(o):
    return o.item() if hasattr(o, "item") else str(o)


def uniform(t, x, fs=100.0):
    """고르지 않은 시각의 신호를 fs 로 다시 뽑음 (nan 은 이웃으로 채움)."""
    t, x = np.asarray(t, float), np.asarray(x, float)
    ok = np.isfinite(t) & np.isfinite(x)
    if ok.sum() < 3:
        return np.array([]), np.array([])
    tu = np.arange(t[ok][0], t[ok][-1], 1.0 / fs)
    return tu, np.interp(tu, t[ok], x[ok])


def lowpass(x, fs, fc):
    """앞뒤로 한 번씩 거는 1차 저역 필터 (위상 지연 없음)."""
    if len(x) < 3:
        return np.asarray(x, float)
    a = (1.0 / fs) / (1.0 / fs + 1.0 / (2 * math.pi * fc))
    y = np.array(x, float)
    for i in range(1, len(y)):
        y[i] = y[i - 1] + a * (y[i] - y[i - 1])
    for i in range(len(y) - 2, -1, -1):
        y[i] = y[i + 1] + a * (y[i] - y[i + 1])
    return y


def sine_fit(t, x, f):
    w = 2 * math.pi * f
    M = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t)])
    s, c, o = np.linalg.lstsq(M, x, rcond=None)[0]
    return math.hypot(s, c), math.atan2(c, s), o


def sparc(v, fs, fc=10.0, amp_th=0.05):
    """SPARC (spectral arc length, Balasubramanian 2015). 속도 신호 v. 0 에 가까울수록(덜 음수) 부드럽다.
    같은 과제·같은 길이의 시행끼리만 비교할 것."""
    v = np.asarray(v, float)
    if len(v) < 16 or not np.isfinite(v).all() or np.max(np.abs(v)) < 1e-9:
        return NAN
    nfft = int(2 ** (math.ceil(math.log2(len(v))) + 4))
    f = np.arange(nfft) * fs / nfft
    Mf = np.abs(np.fft.fft(v, nfft))
    Mf = Mf / Mf.max()
    sel = f <= fc
    f, Mf = f[sel], Mf[sel]
    idx = np.where(Mf >= amp_th)[0]
    if len(idx) < 2:
        return NAN
    f, Mf = f[idx[0]:idx[-1] + 1], Mf[idx[0]:idx[-1] + 1]
    return float(-np.sum(np.sqrt((np.diff(f) / (f[-1] - f[0])) ** 2 + np.diff(Mf) ** 2)))


def smooth_metrics(t, q, fs=100.0, v_stall=0.06, t_stall=0.15, jump=0.08, t_jump=0.12):
    """굽힘 q(t) (0~1) 의 부드러움 지표.
      sparc            : 전체 구간 속도의 SPARC
      hf_ratio         : 속도의 3 Hz 이상 성분 RMS ÷ 속도 RMS (떨림·끊김이 많을수록 큼)
      vel_peaks_per_s  : 속도 크기의 봉우리 수 ÷ 시간 (사인 움직임이면 2 × 주파수가 이상적)
      stall_jumps_per_min : '멈췄다가 툭' 횟수 — t_stall 넘게 거의 멈춰 있다가(|q̇| < v_stall) 그 직후 t_jump 안에 jump 넘게 움직임
    """
    tu, qu = uniform(t, q, fs)
    out = dict(sparc=NAN, hf_ratio=NAN, vel_peaks_per_s=NAN, stall_jumps_per_min=NAN, move_time_s=0.0)
    if len(tu) < int(2 * fs):
        return out
    qs = lowpass(qu, fs, 8.0)
    v = np.gradient(qs, 1.0 / fs)
    vl = lowpass(v, fs, 3.0)
    rms = float(np.sqrt(np.mean(v ** 2)))
    out["sparc"] = sparc(v, fs)
    out["hf_ratio"] = float(np.sqrt(np.mean((v - vl) ** 2)) / rms) if rms > 1e-6 else NAN
    sp = np.abs(lowpass(v, fs, 6.0))
    moving = sp > v_stall
    out["move_time_s"] = float(moving.sum() / fs)
    pk = (sp[1:-1] > sp[:-2]) & (sp[1:-1] >= sp[2:]) & (sp[1:-1] > max(0.1, 0.15 * np.percentile(sp, 98)))
    out["vel_peaks_per_s"] = float(pk.sum() / (len(tu) / fs))
    n, i, ns, nj = 0, 0, int(t_stall * fs), int(t_jump * fs)
    while i < len(sp) - nj:
        if not moving[i]:
            j = i
            while j < len(sp) and not moving[j]:
                j += 1
            if j - i >= ns and j + nj < len(qs) and abs(qs[min(j + nj, len(qs) - 1)] - qs[j]) >= jump:
                n += 1
            i = j + 1
        else:
            i += 1
    out["stall_jumps_per_min"] = float(n / (len(tu) / fs) * 60.0)
    return out


def timing_stats(dt):
    """제어 루프 dt [s] 배열 → 주기 통계."""
    dt = np.asarray(dt, float)
    dt = dt[np.isfinite(dt) & (dt > 0)]
    if len(dt) < 50:
        return {}
    return dict(n_ticks=int(len(dt)), loop_hz_median=float(1 / np.median(dt)), loop_hz_mean=float(1 / np.mean(dt)),
                dt_median_ms=float(np.median(dt) * 1e3), dt_p95_ms=float(np.percentile(dt, 95) * 1e3), dt_p99_ms=float(np.percentile(dt, 99) * 1e3),
                dt_max_ms=float(dt.max() * 1e3), jitter_sd_ms=float(np.std(dt) * 1e3),
                over_12ms_share=float(np.mean(dt > 0.012)), over_20ms_share=float(np.mean(dt > 0.020)), over_40ms_count=int(np.sum(dt > 0.040)))


def xcorr_lag(t, a, b, fs=200.0, max_lag=0.30, win=0.04):
    """b 가 a 보다 몇 초 늦는가 (+ = b 가 늦음). a, b 는 같은 시각 t 의 신호. (지연, 상관) 을 돌려줌."""
    tu, au = uniform(t, a, fs)
    _, bu = uniform(t, b, fs)
    n = min(len(au), len(bu))
    if n < int(4 * fs):
        return NAN, NAN
    k = max(1, int(win * fs))
    ker = np.ones(k) / k
    da = np.convolve(np.gradient(au[:n], 1 / fs), ker, mode="same")
    db = np.convolve(np.gradient(bu[:n], 1 / fs), ker, mode="same")
    da, db = da - da.mean(), db - db.mean()
    den = float(np.sqrt(np.sum(da ** 2) * np.sum(db ** 2)))
    if den < 1e-9:
        return NAN, NAN
    L = int(max_lag * fs)
    lags = np.arange(-L // 3, L + 1)
    cc = np.array([np.sum(da[max(0, -l):n - max(0, l)] * db[max(0, l):n - max(0, -l)]) for l in lags]) / den
    i = int(np.argmax(cc))
    if 0 < i < len(cc) - 1:                                 # 포물선으로 봉우리 위치를 조금 더 정확히
        y0, y1, y2 = cc[i - 1], cc[i], cc[i + 1]
        d = (y0 - y2) / (2 * (y0 - 2 * y1 + y2)) if abs(y0 - 2 * y1 + y2) > 1e-12 else 0.0
    else:
        d = 0.0
    return float((lags[i] + d) / fs), float(cc[i])


# ═══════════════════════════════════════════════════════ 실행 틀 (장갑 하나, 손가락 여러 개, 손가락마다 가상 상대)
def _ctrl():
    import bilateral_sd as sd
    import sd_validate as V
    return sd, V


def add_run_opts(p, K=8.0):
    """단계 2·3·4 의 실험 명령이 같이 쓰는 옵션."""
    sd, _ = _ctrl()
    p.add_argument("--glove", default="G2", choices=("G1", "G2"), help="내가 낀 장갑")
    p.add_argument("--hand", default="H1", help="그 장갑을 낀 손의 비전 이름 (한 손이면 H1)")
    p.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"], help="쓸 손가락 (T 엄지, I 검지, M 중지)")
    p.add_argument("--K", type=float, default=K, help="스프링 [N / 굽힘 1.0]")
    for _f, _n in (("T", "엄지"), ("I", "검지"), ("M", "중지")):                 # 손가락별 K (안 주면 --K). 엄지는 3.5 N 부터 움직여서 더 큰 K 가 필요하다
        p.add_argument(f"--K-{_f}", type=float, default=None, dest=f"K_{_f}", metavar="K", help=f"{_n}만 다른 K")
    p.add_argument("--tau", type=float, default=0.05, help="B = tau × K [s]")
    p.add_argument("--vsd", action="store_true", help="새 텐던 제어 (bilateral_vsd.py: 힘 미리 더하기 + 위치 서보 + 막힘 풀기). --ctrl-v2 등 예전 옵션은 무시됨")
    p.add_argument("--ff", type=float, default=None, help="--vsd: 움직이는 데 드는 장력 중 미리 더하는 비율 (기본 0.7, 0 = 끔)")
    p.add_argument("--enc-q", action="store_true", help="--vsd: 굽힘을 EXT 엔코더(빠름)로 읽고 비전으로 천천히 바로잡음. EXT 는 약한 일정 장력으로 늘 팽팽하게")
    p.add_argument("--t-sense", type=float, default=None, help="--enc-q: EXT 를 팽팽하게 두는 장력 [N] (기본 0.5)")
    p.add_argument("--slack-flex", type=float, default=None, help="--vsd: FLEX 를 지도보다 덜 감아 두는 여유 [스풀 °] (기본 40, 0 = 여유 없음)")
    p.add_argument("--sim2", action="store_true", help="--sim 과 같이: 장갑에서 본 마찰·문턱을 넣은 가상 손가락")
    p.add_argument("--f-max", type=float, default=8.0, help="스프링-댐퍼 힘 상한 [N] (2026-12-06: 4 → 8. 엄지는 3.5 N 부터 굽기 시작해 6.5 N 에서 다 굽는다. 8 N = 모터 전류 1.95 A)")
    p.add_argument("--ready", type=float, default=4.0, help="시행 전 준비 시간 [s]")
    p.add_argument("--also-open", nargs="*", default=[], choices=["G1", "G2"],
                   help="안 낀 장갑의 모터 채널도 같이 열어 둠 (지령은 0). 채널 12개일 때의 제어 주기를 혼자 잴 때")
    p.add_argument("--sim", action="store_true", help="하드웨어 없이 가상 손가락으로 (흐름 확인용)")
    p.add_argument("--no-gui", action="store_true")
    p.add_argument("--note", default="", help="결과에 남길 메모 (예: 장갑 다시 낌, 조명)")
    sd.add_ctrl_opts(p)


def make_classes():
    sd, V = _ctrl()

    class MultiRun(sd.SpringRun):
        """장갑 하나의 손가락 여러 개. 손가락마다 가상 상대(VirtualPartner)와 스프링-댐퍼로 연결한다.
        0점·따라가기·기록 틀은 SpringRun 것을 그대로 쓰고, 연결(couple)만 손가락별로 한다."""

        def __init__(self, args, log_path=None, name="eval"):          # noqa: SpringRun.__init__ 는 손가락 하나용
            import argparse
            self.args, self.pair = args, False
            if getattr(args, "vsd", False) and not getattr(sd, "_vsd_on", False):
                import bilateral_vsd
                bilateral_vsd.install(sd, args)
                sd._vsd_on = True
            if getattr(args, "sim2", False) and args.sim and not getattr(sd, "_sim2_on", False):
                import bilateral_vsd
                bilateral_vsd.install_sim(sd)
                sd._sim2_on = True
            extra = [g for g in (getattr(args, "also_open", None) or []) if g != args.glove]
            self.rig = sd.Rig(args, [(args.glove, args.hand)] + [(g, "--") for g in extra], fingers=list(args.fingers))
            self.rig.multi = True                                       # 손가락이 하나여도 이름을 '장갑_손가락' 으로
            sd.F_MAX = args.f_max
            self.glove, self.hand_name = args.glove, args.hand
            for fid in args.fingers:
                f = self.rig.add_finger(args.glove, args.hand, sd.load_map(args.glove, fid, args.sim), (lambda t: None) if args.sim else None, finger=fid)
                z, orig = f.map.get("q_zero_deg", 0.0), f.est.total_deg  # 굽힘 0점: 지도 만들 때의 편 자세 각도를 뺀다

                def shifted(orig=orig, z=z):
                    v = orig()
                    return None if v is None else (v[0], v[1] - z, v[2])
                f.est.total_deg = shifted
            self.names = list(self.rig.fingers)                         # G2_T, G2_I, G2_M
            flat = dict(q=[0.0, 1.0], flex_deg=[0.0, 1.0], ext_deg=[0.0, -1.0], q_full_deg=1.0)
            for g in extra:                                             # 채널만 열어 두는 장갑: 읽기 + 지령 0 (제어하지 않음)
                for fid in args.fingers:
                    self.rig.add_finger(g, "--", flat, (lambda t: None) if args.sim else None, finger=fid)
            self.args = argparse.Namespace(**vars(args))                # 기록의 '--sim 전용 열'은 손가락 하나를 가정하므로 끈다
            self.args.sim = False
            self.K = {n: 0.0 for n in self.names}
            self.B = {n: 0.0 for n in self.names}
            self.partners = {n: sd.VirtualPartner("free") for n in self.names}
            self.partner, self.partner_gain = None, None
            self.spring_on, self.level = True, 0.0
            self.phase, self.t = "takeup", 0.0
            self.labels = dict(trial="", cond="", event="")
            self.msg = ""
            self.target, self.target_t0, self.target_row, self.ref = None, 0.0, 0, float("nan")
            self.flag, self.monitors = 0, []
            self.duration = 0.0
            self.log_path, self.name, self.thread = log_path, name, None

        def couple(self, fs, dt, vis):
            """손가락마다 자기 가상 상대와 스프링-댐퍼. 한 손가락의 비전이 끊겨도 다른 손가락은 계속한다."""
            for g in self.names:
                f, pt = self.rig.fingers[g], self.partners[g]
                ok = f.est.ok
                d = pt.q - f.est.q
                d -= max(-sd.DEADBAND, min(sd.DEADBAND, d))
                F = self.level * (self.K[g] * d + self.B[g] * (pt.qd - f.est.qd))
                f.control(max(-sd.F_MAX, min(sd.F_MAX, F)), dt, ok)
                pt.step(-f.F if (ok and not f.mismatch) else 0.0, dt)

        def header(self):
            return super().header() + [f"{g}_{v}" for g in self.names for v in ("pq", "pqd", "pkind")]

        def log_row(self, dt, now):
            row = super().log_row(dt, now)
            for g in self.names:
                pt = self.partners[g]
                row += [pt.q, pt.qd, pt.kind]
            return row

        def bars(self):
            rig, rows = self.rig, []
            ref = self.ref if self.ref == self.ref else None
            if ref is not None:
                rows.append(("목표", ref, "#111111", f"{ref:.2f}"))
            for g in self.names:
                f = rig.fingers[g]
                fid = g.split("_")[1]
                rows.append((f"{FNAME[fid]} 굽힘", f.est.q, "#1565c0", f"{f.est.q:.2f} {f.F:+.1f}N" + ("" if f.est.ok else " !")))
                if self.K[g] > 0:
                    rows.append((f"{FNAME[fid]} 상대", self.partners[g].q, "#c62828", f"{self.partners[g].q:.2f}"))
            if rig.estop:
                info = "정지: " + rig.estop_msg
            elif self.phase == "takeup":
                info = getattr(self, "zero_wait", "") or "손가락을 모두 편 채 힘을 빼세요 (늘어짐 감는 중)"
            elif self.phase == "settle":
                info = "힘 없이 따라가는 중 — 손가락을 조금 움직여 보세요"
            else:
                info = self.msg or f"{rig.hz:.0f} Hz"
            bad = [(g, rig.fingers[g].est.why) for g in self.names if not rig.fingers[g].est.ok]
            if bad:
                info += f"   [{bad[0][0]} 비전 없음: {bad[0][1]}]"
            return rows, info, None, 0

    class MultiExp(V.Exp):
        """MultiRun 으로 하는 실험 한 번. go() (창·스레드·meta 저장)는 sd_validate.Exp 의 것을 그대로 쓴다."""

        def __init__(self, name, args, outroot):                        # noqa: V.Exp.__init__ 는 손가락 하나용
            self.name, self.args = name, args
            args.pair, args.duration, args.partner, args.finger = None, 0.0, "free", args.fingers[0]
            self.outdir = os.path.join(outroot, f"{name}_{stamp()}")
            os.makedirs(self.outdir, exist_ok=True)
            self.run = MultiRun(args, log_path=os.path.join(self.outdir, "log.csv"), name=name)
            r = self.run
            self.g = r.names[0]
            fg = r.rig.fingers
            self.meta = dict(experiment=name, start=time.strftime("%Y-%m-%d %H:%M:%S"), sim=bool(args.sim), multi=True,
                             glove=args.glove, hand=args.hand, fingers=list(args.fingers), names=list(r.names), note=getattr(args, "note", ""),
                             args={k: v for k, v in vars(args).items() if k not in ("fn",)},
                             maps={n: {k: fg[n].map.get(k) for k in ("q_zero_deg", "q_full_deg", "date", "hyst_flex_deg", "hyst_ext_deg")} for n in r.names},
                             constants={k: getattr(sd, k) for k in ("PERIOD", "DEADBAND", "F_RATE", "F_BLEND", "T_TAKE", "T_TAUT", "T_FOLLOW", "T_PAYOUT",
                                                                    "VIS_FC", "VIS_SLEW", "VIS_LATENCY", "VIS_MAX_AGE", "LEAD_S", "F_HANDOVER", "V_AGON", "GIVE_WAY_N")},
                             ctrl=dict(sd.CTRL), n_motor_channels=2 * len(fg))
            self.trials = []
            self.sd = sd

        def sim_human(self, func):
            """--sim 일 때만: 가상 사람이 func(t) 를 따라 움직이게 (None = 힘 뺌)."""
            if not self.args.sim:
                return
            r = self.run
            for fid in self.args.fingers:
                rg = r.rig.rigs[(r.hand_name, fid)]
                t0 = rg.t
                rg.human = (lambda t: None) if func is None else (lambda t, f=func, t0=t0: f(t - t0))

        def trial(self, name, cond, msg, seconds, gains=None, partners=None, spring=True, target=None, info=None, human="target", ctrl=None):
            """한 시행. gains {손가락 이름: K} (없는 손가락은 0 = 따라가기만), partners {손가락 이름: 'sine:0.4:0.25:0.5' 같은 상대}.
            human: --sim 에서 가상 사람이 할 일 ('target' = 목표선 따라가기, None = 힘 뺌, 함수 = 그 궤적).
            ctrl: 이 시행 동안 쓸 제어 옵션(dict, bilateral_sd.CTRL 의 키). None = 건드리지 않음."""
            sd, r, a = self.sd, self.run, self.args
            r.spring(False)
            r.set_target(None)
            self.sim_human(None)
            if ctrl is not None:
                with r.rig.lock:
                    sd.CTRL.update(taut_hold=False, soft_switch=0.0, pay_assist=0.0, fol_db_flex=None, enc_switch=0.0, ext_passive=False, pay_lead=0.0)
                    sd.CTRL.update(ctrl)
            for i in range(int(a.ready), 0, -1):
                r.msg = f"[다음: {msg}]  {i}초 뒤 시작"
                if not r.wait(1.0):
                    return False
            with r.rig.lock:
                for g in r.names:
                    K = float((gains or {}).get(g, 0.0))
                    r.K[g], r.B[g] = K, a.tau * K
                    r.partners[g] = sd.VirtualPartner((partners or {}).get(g, "free"))
            r.flag = 0
            r.monitors[:] = []
            r.label(trial=name, cond=cond)
            r.set_target(target)
            self.sim_human(target if human == "target" else human)
            r.spring(spring)
            r.event("TRIAL_START")
            t0 = time.perf_counter()
            ok = True
            while time.perf_counter() - t0 < seconds:
                r.msg = f"{msg}   (남은 시간 {seconds - (time.perf_counter() - t0):.0f}초)"
                if not r.wait(0.1):
                    ok = False
                    break
            r.event("TRIAL_END")
            r.label(trial="", cond="")
            r.spring(False)
            r.set_target(None)
            self.sim_human(None)
            rec = dict(trial=name, cond=cond, seconds=seconds, gains={g: float((gains or {}).get(g, 0.0)) for g in r.names},
                       partners={g: (partners or {}).get(g, "free") for g in r.names}, ctrl=dict(sd.CTRL), spring=bool(spring))
            rec.update(info or {})
            self.trials.append(rec)
            return ok and r.wait(1.0)

    return MultiRun, MultiExp


def run_experiment(name, args, outroot, protocol, title):
    """실험 한 번 실행 → 결과 폴더. protocol(ex) 안에서 ex.trial(...) 을 차례로 부른다."""
    _, MultiExp = make_classes()
    ex = MultiExp(name, args, outroot)
    return ex.go(protocol, title)


def triangle(lo, hi, period):
    def f(t):
        ph = (t % period) / period
        return lo + (hi - lo) * (2 * ph if ph < 0.5 else 2 * (1 - ph))
    return f


def finger_K(a, name):
    """손가락 name ('G2_T' 등) 에 쓸 K: --K-T / --K-I / --K-M 이 있으면 그 값, 없으면 --K."""
    v = getattr(a, "K_" + str(name)[-1], None)
    return a.K if v is None else v


def sine(mid, amp, f, lead=1.5):
    return lambda t: mid + min(1.0, t / lead) * amp * math.sin(2 * math.pi * f * t - math.pi / 2) * (1.0 if t > 0 else 0.0)


def hold_cycle(lo, hi, up=2.0, hold=2.0, down=2.0, rest=2.0):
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
    return f, per


# ═══════════════════════════════════════════════════════ 제어 기록 분석
def load_log(folder):
    d = pd.read_csv(os.path.join(folder, "log.csv"), encoding="utf-8-sig", low_memory=False)
    for c in ("trial", "cond", "event", "phase"):
        if c in d.columns:
            d[c] = d[c].fillna("").astype(str)
    meta = {}
    mp = os.path.join(folder, "meta.json")
    if os.path.isfile(mp):
        with open(mp, "r", encoding="utf-8") as fp:
            meta = json.load(fp)
    names = [c[:-len("_vision_deg")] for c in d.columns if c.endswith("_vision_deg")]
    return d, meta, names


def partner_cols(d, g):
    """상대 굽힘 열 (새 기록: 손가락별 pq / 옛 기록: partner_q 하나)."""
    if f"{g}_pq" in d.columns:
        return d[f"{g}_pq"].to_numpy(float), d[f"{g}_pkind"].astype(str).to_numpy()
    if "partner_q" in d.columns:
        return d["partner_q"].to_numpy(float), d["partner_kind"].astype(str).to_numpy()
    return np.full(len(d), NAN), np.array([""] * len(d))


def vision_in_loop(r, g, full_deg=NAN):
    """제어 루프가 본 비전: 쓸 수 있던 비율, 새 값이 들어온 간격, 끊김, 튐, 멈춘 구간 흔들림, 엔코더 대비 지연."""
    t = r["unix_time_s"].to_numpy(float)
    v = r[f"{g}_vision_deg"].to_numpy(float)
    ok = r[f"{g}_vision_ok"].to_numpy(float) == 1
    ch = np.concatenate([[False], np.diff(v) != 0]) & np.isfinite(v)
    iv = np.diff(t[ch])
    iv = iv[(iv > 0) & (iv < 2)]
    q = r[f"{g}_q"].to_numpy(float)
    qd = r[f"{g}_qd"].to_numpy(float)
    dq = np.abs(np.diff(q))
    still = (np.abs(qd) < 0.03) & ok
    sds, start = [], None
    for i, s_ in enumerate(still):
        if s_ and start is None:
            start = i
        if (not s_ or i == len(still) - 1) and start is not None:
            if t[i - 1] - t[start] >= 0.6:
                seg = q[start:i]
                sds.append(float(np.std(seg - np.polyval(np.polyfit(np.arange(len(seg)), seg, 1), np.arange(len(seg))))))
            start = None
    lag, cc = xcorr_lag(r["t"].to_numpy(float), r[f"{g}_flex_deg"].to_numpy(float), v)
    gaps = []                                                         # 비전을 못 쓴 구간의 길이
    i = 0
    while i < len(ok):
        if not ok[i]:
            j = i
            while j < len(ok) and not ok[j]:
                j += 1
            gaps.append(t[min(j, len(t) - 1)] - t[i])
            i = j
        else:
            i += 1
    out = dict(finger=g, vision_ok_share=float(ok.mean()), mismatch_share=float(r[f"{g}_mismatch"].mean()),
               update_hz=float(ch.sum() / max(t[-1] - t[0], 1e-6)),            # 1초에 새 값이 들어온 횟수 (평균)
               interval_p95_ms=float(np.percentile(iv, 95) * 1e3) if iv.size else NAN,
               interval_max_ms=float(iv.max() * 1e3) if iv.size else NAN,
               gaps_over_100ms=int((iv > 0.1).sum()), lost_events=len(gaps), lost_longest_s=float(max(gaps)) if gaps else 0.0,
               q_steps_over_0p05=int((dq > 0.05).sum()), q_step_max=float(dq.max()) if len(dq) else NAN,
               still_noise_q=float(np.median(sds)) if sds else NAN,
               still_noise_deg=float(np.median(sds) * full_deg) if (sds and full_deg == full_deg) else NAN,
               lag_vs_flex_encoder_ms=lag * 1e3 if (lag == lag and cc >= 0.5) else NAN, lag_corr=cc)
    return out


def trial_metrics(r, g, tr_info, sd_const, fmax):
    """시행 하나 × 손가락 하나의 지표. r = 그 시행의 기록 (준비 구간 뺀 것)."""
    DEADBAND = sd_const.get("DEADBAND", 0.02)
    t = r["t"].to_numpy(float)
    q = r[f"{g}_q"].to_numpy(float)
    qd = r[f"{g}_qd"].to_numpy(float)
    F = r[f"{g}_F"].to_numpy(float)
    fN, eN = r[f"{g}_flex_N"].to_numpy(float), r[f"{g}_ext_N"].to_numpy(float)
    fc, ec = r[f"{g}_flex_cmd_N"].to_numpy(float), r[f"{g}_ext_cmd_N"].to_numpy(float)
    K = float(r[f"{g}_K"].iloc[-1])
    pq, pk = partner_cols(r, g)
    lev = r["level"].to_numpy(float)
    ref = r["ref"].to_numpy(float)
    dur = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    m = dict(finger=g, K=K, partner=str(pk[-1]) if len(pk) else "", dur_s=dur,
             vision_ok=float((r[f"{g}_vision_ok"] == 1).mean()), mismatch=float(r[f"{g}_mismatch"].mean()))
    # ── 움직임
    m.update(q_lo=float(np.nanpercentile(q, 2)), q_hi=float(np.nanpercentile(q, 98)))
    m["q_range"] = m["q_hi"] - m["q_lo"]
    m["track_rmse"] = float(np.sqrt(np.nanmean((q - ref) ** 2))) if np.isfinite(ref).mean() > 0.5 else NAN
    freq = tr_info.get("freq")
    m["freq_hz"] = float(freq) if freq else NAN
    m["gain"] = m["phase_deg"] = m["partner_amp"] = m["my_amp"] = NAN
    if freq and len(t) > 100:
        skip = t >= t[0] + min(2.5, 0.3 * dur)
        tu, qu = uniform(t[skip], q[skip], 200.0)
        src = pq if (K > 0 and np.isfinite(pq).mean() > 0.5 and np.nanstd(pq) > 1e-3) else ref
        _, su = uniform(t[skip], src[skip], 200.0)
        if len(tu) > 200 and len(su) == len(tu):
            A, pa, _ = sine_fit(tu, qu, float(freq))
            As, ps, _ = sine_fit(tu, su, float(freq))
            m.update(my_amp=A, partner_amp=As, gain=A / As if As > 1e-6 else NAN,
                     phase_deg=math.degrees((pa - ps + math.pi) % (2 * math.pi) - math.pi))
    # ── 부드러움
    m.update(smooth_metrics(t, q))
    steps = lambda x: float(np.sum(np.abs(np.diff(x)) > 0.3) / max(dur, 1e-6))          # 한 틱에 0.3 N 넘게 바뀐 횟수/초
    flips = lambda col: float(np.sum(r[col].to_numpy()[1:] != r[col].to_numpy()[:-1]) / max(dur, 1e-6))
    m.update(flex_cmd_steps_per_s=steps(fN), ext_cmd_steps_per_s=steps(eN),
             flex_mode_flips_per_s=flips(f"{g}_flex_mode"), ext_mode_flips_per_s=flips(f"{g}_ext_mode"),
             F_sign_flips_per_s=float(np.sum(np.diff(np.sign(np.where(np.abs(F) > 0.2, F, 0.0))) != 0) / max(dur, 1e-6)))
    # ── 장력 (auto-tensioning: 힘이 없는 텐던이 굽힘을 따라가는가)
    resist = np.where(qd > 0.05, eN, np.where(qd < -0.05, fN, np.nan))                  # 움직임을 막는 쪽 텐던의 지령
    rc = np.clip(resist, 0, None)
    pf, pe = (r[f"{g}_flex_mode"] == "pay").to_numpy(), (r[f"{g}_ext_mode"] == "pay").to_numpy()
    ef = (r[f"{g}_flex_tgt_deg"] - r[f"{g}_flex_deg"]).to_numpy(float)
    ee = (r[f"{g}_ext_tgt_deg"] - r[f"{g}_ext_deg"]).to_numpy(float)
    nz = lambda x: x if len(x) else np.array([np.nan])
    efp, eep = nz(ef[pf]), nz(ee[pe])
    has = np.isfinite(resist).any()
    m.update(resist_mean_N=float(np.nanmean(rc)) if has else NAN, resist_p95_N=float(np.nanpercentile(rc, 95)) if has else NAN,
             resist_over_0p5N_share=float(np.nanmean(np.where(np.isfinite(resist), resist > 0.5, np.nan))) if has else NAN,
             payout_err_flex_rms_deg=float(np.sqrt(np.nanmean(efp ** 2))), payout_err_ext_rms_deg=float(np.sqrt(np.nanmean(eep ** 2))),
             payout_late_flex_share=float(np.mean(efp > 60)) if np.isfinite(efp).any() else NAN,      # 60° 넘게 덜 풀림 = 손가락을 막음
             payout_late_ext_share=float(np.mean(eep > 60)) if np.isfinite(eep).any() else NAN,
             over_paid_flex_share=float(np.mean(efp < -150)) if np.isfinite(efp).any() else NAN,      # 150° 넘게 더 풀림 = 늘어짐
             over_paid_ext_share=float(np.mean(eep < -150)) if np.isfinite(eep).any() else NAN,
             cocontract_share=float(np.mean((fN > 0.5) & (eN > 0.5))),
             flex_take_share=float(np.mean(~pf)), ext_take_share=float(np.mean(~pe)),
             flex_taut_share=float(r[f"{g}_flex_taut"].mean()), ext_taut_share=float(r[f"{g}_ext_taut"].mean()),
             flex_N_mean=float(fN.mean()), ext_N_mean=float(eN.mean()))
    # ── 힘 (K 에 맞는 힘이 모터 지령으로 나가는가)
    m.update(F_abs_mean_N=float(np.mean(np.abs(F))), F_abs_p95_N=float(np.percentile(np.abs(F), 95)), F_abs_max_N=float(np.abs(F).max()),
             saturated_share=float(np.mean(np.abs(F) >= fmax - 0.01)))
    m["slope_F"] = m["ratio_F"] = m["slope_applied"] = m["ratio_applied"] = m["applied_scatter_N"] = NAN
    m["agon_delivery"] = m["antag_over_0p3N_share"] = m["cmd_follow_err_N"] = NAN
    dq = pq - q
    if K > 0 and np.isfinite(dq).mean() > 0.5:
        sel = (lev > 0.98) & (np.abs(dq) > DEADBAND + 0.01) & (np.abs(F) < fmax - 0.05) & np.isfinite(dq)
        if sel.sum() > 30 and np.ptp(dq[sel]) > 0.03:
            net = fN - eN
            pF, pN = np.polyfit(dq[sel], F[sel], 1), np.polyfit(dq[sel], net[sel], 1)
            m.update(slope_F=float(pF[0]), ratio_F=float(pF[0] / K), slope_applied=float(pN[0]), ratio_applied=float(pN[0] / K),
                     applied_scatter_N=float(np.std(net[sel] - np.polyval(pN, dq[sel]))))
    big = np.abs(F) > 0.6
    if big.sum() > 20:
        ag = np.where(F > 0, fN, eN)[big]
        an = np.where(F > 0, eN, fN)[big]
        m.update(agon_delivery=float(np.median(ag / np.abs(F[big]))), antag_over_0p3N_share=float(np.mean(an > 0.3)))
    m["cmd_follow_err_N"] = float(np.sqrt(np.mean(np.concatenate([fN - fc, eN - ec]) ** 2)))      # 지령 → 실제 출력 (램프 제한 때문에 생기는 차이)
    return m


GROUPS = {
    "움직임": ["trial", "finger", "K", "partner", "freq_hz", "q_lo", "q_hi", "q_range", "gain", "phase_deg", "track_rmse", "vision_ok"],
    "부드러움": ["trial", "finger", "K", "sparc", "hf_ratio", "vel_peaks_per_s", "stall_jumps_per_min", "flex_cmd_steps_per_s", "ext_cmd_steps_per_s",
             "flex_mode_flips_per_s", "ext_mode_flips_per_s"],
    "장력 (auto-tensioning)": ["trial", "finger", "K", "resist_mean_N", "resist_p95_N", "resist_over_0p5N_share", "payout_late_flex_share", "payout_late_ext_share",
                             "payout_err_flex_rms_deg", "payout_err_ext_rms_deg", "over_paid_flex_share", "over_paid_ext_share", "cocontract_share"],
    "힘 (K → 모터 지령)": ["trial", "finger", "K", "slope_F", "ratio_F", "slope_applied", "ratio_applied", "applied_scatter_N", "F_abs_p95_N", "saturated_share",
                         "agon_delivery", "antag_over_0p3N_share", "cmd_follow_err_N"],
}
READ_ME = {
    "움직임": "q = 굽힘 0~1. gain/phase = 내 손가락 ÷ 상대(상대가 없으면 목표선)의 진폭 비와 위상(− = 내가 늦음). track_rmse = 목표선과의 차이.",
    "부드러움": "sparc 는 0 에 가까울수록 부드럽다(같은 과제끼리만 비교). hf_ratio = 속도의 3 Hz 이상 성분 비율. vel_peaks_per_s 는 사인이면 2×주파수가 이상적. "
            "stall_jumps_per_min = 0.15 s 넘게 멈췄다가 0.12 s 안에 굽힘 0.08 넘게 '툭' 움직인 횟수. cmd_steps = 한 틱에 지령이 0.3 N 넘게 바뀐 횟수/초, mode_flips = 감기↔풀기 전환/초.",
    "장력 (auto-tensioning)": "resist = 움직임을 막는 쪽 텐던(굽힐 때 EXT, 펼 때 FLEX)에 걸린 당기는 지령 [N] (0 에 가까울수록 자유로움). "
                           "payout_late = 풀어 줘야 하는 텐던이 목표보다 60° 넘게 덜 풀려 있던 시간 비율(손가락을 막음), over_paid = 150° 넘게 더 풀린 시간 비율(늘어짐). "
                           "payout_err = 풀기 방향일 때 스풀 각도와 목표(길이 지도)의 차이. cocontract = 두 텐던이 동시에 0.5 N 넘게 당긴 시간 비율.",
    "힘 (K → 모터 지령)": "slope_F = 굽힘 차이에 대한 스프링-댐퍼 지령의 기울기 (설정 K 와 같아야 함 → ratio_F ≈ 1). slope_applied = 두 텐던에 실제 나간 지령의 차(FLEX−EXT)의 기울기. "
                        "agon_delivery = 힘을 싣는 텐던의 실제 출력 ÷ |F| (1 이면 그대로 나감. 넘겨받기 제한·과속 감쇠가 걸리면 작아짐). "
                        "antag_over_0p3N = 그동안 반대쪽 텐던이 0.3 N 넘게 당기던 시간 비율(두 텐던이 싸움). saturated = 힘 상한에 걸린 비율. 힘은 모두 모터 지령 기준(손끝 힘은 단계 4).",
}


def analyze_ctrl(folder, title=None, groups=None, extra_blocks=None, max_plots=14):
    """제어 기록 한 폴더 분석 → summary.md, metrics.csv, timing.json, 그림. (per-trial 지표 DataFrame, 요약 dict) 를 돌려줌."""
    d, meta, names = load_log(folder)
    run = d[d["phase"] == "run"]
    consts = meta.get("constants", {})
    fmax = (meta.get("args") or {}).get("f_max", 4.0)
    tinfo = {t.get("trial"): t for t in (meta.get("trials") or []) if isinstance(t, dict)}
    lines = [f"# {title or meta.get('experiment', os.path.basename(folder))}", "",
             f"폴더 {os.path.basename(folder)} · 시작 {meta.get('start', '?')} · {'가상 모델(--sim)' if meta.get('sim') else '실제 장갑'}"
             f" · 손가락 {', '.join(names)} · 모터 채널 {meta.get('n_motor_channels', 2 * len(names))}개"
             + ("" if meta.get("completed", True) else "  · **끝까지 진행되지 않음**") + (f"  · 정지: {meta['estop']}" if meta.get("estop") else ""), ""]
    ctrl = meta.get("ctrl") or {}
    if any(v not in (False, 0.0, None) for v in ctrl.values()):
        lines += [f"제어 옵션: {ctrl}", ""]
    if meta.get("note"):
        lines += [f"메모: {meta['note']}", ""]
    summary = dict(folder=folder)
    # ── 제어 주기
    tm = timing_stats(run["dt"]) if len(run) else {}
    summary["timing"] = tm
    if tm:
        lines += ["## 제어 주기", "",
                  f"- 중앙값 {tm['loop_hz_median']:.0f} Hz (dt {tm['dt_median_ms']:.2f} ms), 평균 {tm['loop_hz_mean']:.0f} Hz, 목표 {1 / consts.get('PERIOD', 0.008):.0f} Hz",
                  f"- dt 95% {tm['dt_p95_ms']:.1f} ms · 99% {tm['dt_p99_ms']:.1f} ms · 최대 {tm['dt_max_ms']:.1f} ms · 흔들림(표준편차) {tm['jitter_sd_ms']:.2f} ms",
                  f"- 12 ms 넘긴 틱 {tm['over_12ms_share'] * 100:.2f}% · 20 ms 넘긴 틱 {tm['over_20ms_share'] * 100:.2f}% · 40 ms 넘긴 틱 {tm['over_40ms_count']}회"
                  "  (기록의 dt 는 50 ms 에서 잘린다)", ""]
    # ── 비전 (제어 루프가 본 것)
    vrows = []
    for g in names:
        if len(run) > 200:
            full = (meta.get("maps") or {}).get(g, meta.get("map") or {}).get("q_full_deg") or NAN
            vrows.append(vision_in_loop(run, g, full))
    vis = pd.DataFrame(vrows)
    summary["vision"] = vrows
    if len(vis):
        lines += ["## 비전 (제어 루프가 받은 값)", "", md_table(vis.round(3)), "",
                  "update_hz = 새 비전 값이 들어온 속도. lost = 비전을 못 써서 힘을 내린 구간(0.3 s 넘게 끊김·추정값·범위 밖). "
                  "lag_vs_flex_encoder = FLEX 스풀이 움직인 뒤 비전 각도가 따라 움직이기까지의 시간(상관이 가장 큰 지연. lag_corr 가 0.5 보다 작으면 빈칸). "
                  "모터가 손가락을 끄는 시행(M2 drive)에서만 의미가 있고, 텐던이 늘어나는 만큼도 지연으로 잡히므로 '카메라~제어' 지연의 위쪽 한계로 본다.", ""]
    # ── 시행별
    rows = []
    trials = [t for t in dict.fromkeys(d["trial"]) if t]
    for tr in trials:
        r = d[d["trial"] == tr]
        if len(r) < 150:
            continue
        info = dict(tinfo.get(tr, {}))
        if "freq" not in info and "_f" in tr:                          # 옛 기록: 이름에서 주파수
            try:
                info["freq"] = float(tr.rsplit("_f", 1)[1])
            except ValueError:
                pass
        elif "freq" not in info and tr[:1] == "f":
            try:
                info["freq"] = float(tr[1:])
            except ValueError:
                pass
        for g in names:
            try:
                m = trial_metrics(r, g, info, consts, fmax)
            except Exception as e:                                      # noqa: BLE001
                print(f"({tr} {g} 분석 실패: {e})")
                continue
            m.update(trial=tr, cond=r["cond"].iloc[0], **{k: v for k, v in info.items() if k in ("block", "opt", "driven", "rep")})
            rows.append(m)
    res = pd.DataFrame(rows)
    if len(res):
        front = [c for c in ("trial", "cond", "finger", "K", "partner") if c in res.columns]
        res = res[front + [c for c in res.columns if c not in front]]
        res.to_csv(os.path.join(folder, "metrics.csv"), index=False, encoding="utf-8-sig")
        for head in (groups or list(GROUPS)):
            cols = [c for c in GROUPS[head] if c in res.columns]
            lines += [f"## {head}", "", md_table(res[cols].round(3)), "", READ_ME[head], ""]
    for head, body in (extra_blocks(res, d, meta) if extra_blocks else []):
        lines += [f"## {head}", "", md_table(body) if isinstance(body, pd.DataFrame) else str(body), ""]
    # ── 그림
    try:
        _plots(folder, d, run, names, trials[:max_plots], tm)
    except Exception as e:                                              # noqa: BLE001
        print(f"(그림 실패: {e})")
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))
    summary["trials"] = rows
    with open(os.path.join(folder, "summary.json"), "w", encoding="utf-8") as fp:
        json.dump(summary, fp, ensure_ascii=False, indent=1, default=jdefault)
    print("\n" + "\n".join(lines))
    print("\n결과 폴더:", folder)
    return res, summary


def _plots(folder, d, run, names, trials, tm):
    if tm:
        dt = run["dt"].to_numpy(float) * 1e3
        fig, ax = plt.subplots(1, 2, figsize=(10, 3.2))
        ax[0].hist(np.clip(dt, 0, 30), bins=120, color="#1565c0")
        ax[0].axvline(8, color="k", ls=":", lw=1)
        ax[0].set_yscale("log"); ax[0].set_xlabel("loop dt [ms] (clipped at 30)"); ax[0].set_ylabel("ticks"); ax[0].set_title(f"control period  median {tm['dt_median_ms']:.2f} ms")
        ax[1].plot(run["t"].to_numpy(float), dt, lw=0.4, color="#1565c0")
        ax[1].set_xlabel("time [s]"); ax[1].set_ylabel("loop dt [ms]"); ax[1].set_title("dt over time")
        fig.tight_layout(); fig.savefig(os.path.join(folder, "timing.png"), dpi=130); plt.close(fig)
    for tr in trials:
        r = d[d["trial"] == tr]
        if len(r) < 150:
            continue
        t = r["t"].to_numpy(float) - r["t"].iloc[0]
        fig, axes = plt.subplots(3, len(names), figsize=(4.6 * len(names), 6.4), squeeze=False, sharex=True)
        for j, g in enumerate(names):
            pq, _ = partner_cols(r, g)
            ax = axes[0][j]
            ax.plot(t, r[f"{g}_q"], color="#1565c0", label="my bend q")
            if np.isfinite(pq).any() and float(r[f"{g}_K"].iloc[-1]) > 0:
                ax.plot(t, pq, color="#c62828", lw=1, label="partner")
            if np.isfinite(r["ref"]).any():
                ax.plot(t, r["ref"], color="k", lw=1, ls="--", label="target")
            bad = r[f"{g}_vision_ok"].to_numpy(float) != 1
            if bad.any():
                ax.fill_between(t, 0, 1, where=bad, color="#ffcc80", alpha=0.5, transform=ax.get_xaxis_transform(), label="vision lost")
            ax.set_title(f"{tr}  {g}  K={float(r[f'{g}_K'].iloc[-1]):g}"); ax.set_ylabel("bend (0-1)"); ax.legend(fontsize=6, loc="upper right")
            ax = axes[1][j]
            ax.plot(t, r[f"{g}_F"], color="k", lw=1, label="spring-damper F (+flex)")
            ax.plot(t, r[f"{g}_flex_N"], color="#2e7d32", lw=0.9, label="FLEX applied")
            ax.plot(t, -r[f"{g}_ext_N"], color="#ef6c00", lw=0.9, label="− EXT applied")
            ax.set_ylabel("command [N]"); ax.legend(fontsize=6, loc="upper right")
            ax = axes[2][j]
            ax.plot(t, r[f"{g}_flex_deg"], color="#2e7d32", label="FLEX spool")
            ax.plot(t, r[f"{g}_flex_tgt_deg"], color="#2e7d32", ls=":", lw=1, label="FLEX target")
            ax.plot(t, r[f"{g}_ext_deg"], color="#ef6c00", label="EXT spool")
            ax.plot(t, r[f"{g}_ext_tgt_deg"], color="#ef6c00", ls=":", lw=1, label="EXT target")
            tk = (r[f"{g}_flex_mode"] == "take").to_numpy()
            ax.fill_between(t, 0, 0.04, where=tk, color="#2e7d32", alpha=0.6, transform=ax.get_xaxis_transform())
            tk = (r[f"{g}_ext_mode"] == "take").to_numpy()
            ax.fill_between(t, 0.05, 0.09, where=tk, color="#ef6c00", alpha=0.6, transform=ax.get_xaxis_transform())
            ax.set_ylabel("spool [deg]  (bars: take-up mode)"); ax.set_xlabel("time [s]"); ax.legend(fontsize=6, loc="upper right")
        fig.tight_layout()
        safe = "".join(c if (c.isalnum() or c in "-_.") else "_" for c in tr)
        fig.savefig(os.path.join(folder, f"trial_{safe}.png"), dpi=110); plt.close(fig)


COMPARE_COLS = ["q_range", "gain", "phase_deg", "track_rmse", "sparc", "hf_ratio", "stall_jumps_per_min", "flex_cmd_steps_per_s", "ext_cmd_steps_per_s",
                "resist_mean_N", "resist_p95_N", "payout_late_flex_share", "payout_late_ext_share", "cocontract_share", "ratio_F", "ratio_applied",
                "agon_delivery", "antag_over_0p3N_share", "vision_ok"]


def compare(folders, by=("finger",), cols=None, out=None):
    """결과 폴더 여러 개를 나란히 (예: 옵션 없음 vs --ctrl-v2, 손가락 1개 vs 3개). 폴더마다 metrics.csv 의 평균."""
    rows = []
    for f in folders:
        mp = os.path.join(f, "metrics.csv")
        if not os.path.isfile(mp):
            print(f"({f}: metrics.csv 없음 → 먼저 report)")
            continue
        m = pd.read_csv(mp, encoding="utf-8-sig")
        meta, summ = {}, {}
        for nm, dst in (("meta.json", meta), ("summary.json", summ)):
            p = os.path.join(f, nm)
            if os.path.isfile(p):
                with open(p, "r", encoding="utf-8") as fp:
                    dst.update(json.load(fp))
        ctrl = meta.get("ctrl") or {}
        tag = "ctrl-v2" if ctrl.get("taut_hold") and ctrl.get("pay_assist") else ("옵션 일부" if any(v not in (False, 0.0, None) for v in ctrl.values()) else "기본")
        keys = [k for k in by if k in m.columns]
        for kv, x in (m.groupby(keys, sort=False) if keys else [((), m)]):
            kv = kv if isinstance(kv, tuple) else (kv,)
            row = dict(folder=os.path.basename(f), ctrl=tag, loop_hz=(summ.get("timing") or {}).get("loop_hz_median", NAN),
                       dt_p99_ms=(summ.get("timing") or {}).get("dt_p99_ms", NAN), **dict(zip(keys, kv)))
            for c in (cols or COMPARE_COLS):
                if c in x.columns:
                    row[c] = float(pd.to_numeric(x[c], errors="coerce").mean())
            rows.append(row)
    res = pd.DataFrame(rows)
    txt = md_table(res.round(3))
    print(txt)
    if out and len(res):
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        res.to_csv(out, index=False, encoding="utf-8-sig")
        with open(os.path.splitext(out)[0] + ".md", "w", encoding="utf-8") as fp:
            fp.write("# 결과 비교\n\n" + txt + "\n")
        print("저장:", out)
    return res


def latest(root, prefix=""):
    """root 안에서 prefix 로 시작하는 가장 최근 결과 폴더."""
    c = [os.path.join(root, n) for n in os.listdir(root) if n.startswith(prefix) and os.path.isfile(os.path.join(root, n, "log.csv"))] if os.path.isdir(root) else []
    return max(c, key=os.path.getmtime) if c else None


def resolve(root, arg, prefix=""):
    """'latest' / 폴더 이름 / 전체 경로 → 폴더."""
    if arg in (None, "", "latest"):
        f = latest(root, prefix)
        if f is None:
            raise SystemExit(f"{root} 에 결과 폴더가 없음")
        return f
    return arg if os.path.isdir(arg) else os.path.join(root, arg)


# ═══════════════════════════════════════════════════════ 길이 지도 만들기 기록 분석
def analyze_calib(path, outdir, glove="", finger=""):
    """sd_logs/*_calib_<장갑>_<손가락>.csv → 회차별: 굽힘 범위, 굽히는 데 든 장력, 폄 뒤 남은 굽힘, 스풀 이동, 끊김."""
    d = pd.read_csv(path, encoding="utf-8-sig")
    d["phase"] = d["phase"].astype(str)
    v = pd.to_numeric(d["vision_deg"], errors="coerce").to_numpy(float)
    ok = d["vision_ok"].to_numpy(float) == 1
    v_raw = np.where(ok, v, np.nan)
    # 비전이 잠깐 튄 값(마커 순서가 꼬인 순간 등)은 굽힘 범위 계산에서 빼고, 횟수는 따로 센다
    v = pd.Series(v_raw).rolling(41, center=True, min_periods=5).median().to_numpy()
    spike = np.isfinite(v_raw) & np.isfinite(v) & (np.abs(v_raw - v) > 20.0)
    spike_start = spike & ~np.concatenate([[False], spike[:-1]])
    t = d["t"].to_numpy(float)
    rows = []
    for rep in sorted(x for x in d["rep"].unique() if x > 0):
        R = d["rep"].to_numpy() == rep
        seg = {ph: R & (d["phase"].to_numpy() == ph) for ph in ("flex", "flex_release", "ext", "ext_release")}
        if seg["flex"].sum() < 30:
            continue
        v0 = np.nanmedian(v[seg["flex"]][:20])
        vmax = np.nanmax(v[seg["flex"] | seg["flex_release"]]) if np.isfinite(v[seg["flex"] | seg["flex_release"]]).any() else NAN
        rom = vmax - v0
        row = dict(rep=int(rep), open_deg=float(v0), flexed_deg=float(vmax), rom_deg=float(rom))
        T = d["T_pull_N"].to_numpy(float)

        def t_at(mask, level, rising=True):
            idx = np.where(mask & np.isfinite(v))[0]
            if not len(idx) or not rom > 5:
                return NAN
            hit = idx[(v[idx] - v0) >= level * rom] if rising else idx[(v[idx] - v0) <= level * rom]
            return float(T[hit[0]]) if len(hit) else NAN
        row.update(flex_T_at_10pct_N=t_at(seg["flex"], 0.1), flex_T_at_50pct_N=t_at(seg["flex"], 0.5), flex_T_at_90pct_N=t_at(seg["flex"], 0.9),
                   flex_T_end_N=float(T[seg["flex"]].max()))
        relax = v[seg["flex_release"]]
        row["spring_back_deg"] = float(vmax - np.nanmedian(relax[-20:])) if np.isfinite(relax).sum() > 20 else NAN      # FLEX 를 놓았을 때 저절로 펴진 양
        if seg["ext"].sum() > 30:
            ve = v[seg["ext"] | seg["ext_release"]]
            vend = np.nanmedian(ve[-30:]) if np.isfinite(ve).sum() > 30 else NAN
            row.update(ext_T_at_50pct_N=t_at(seg["ext"], 0.5, False), ext_T_at_10pct_N=t_at(seg["ext"], 0.1, False), ext_T_end_N=float(T[seg["ext"]].max()),
                       residual_deg=float(vend - v0), residual_pct=float((vend - v0) / rom * 100) if rom > 5 else NAN)
        fd, ed = d["flex_deg"].to_numpy(float), d["ext_deg"].to_numpy(float)
        row.update(flex_spool_travel_deg=float(np.ptp(fd[R])), ext_spool_travel_deg=float(np.ptp(ed[R])),
                   vision_ok_share=float(ok[R].mean()), vision_spikes=int(spike_start[R].sum()))
        for ph, key in (("flex", "flex"), ("ext", "ext")):                # 모터가 움직이는 동안의 끊김
            mk = seg[ph] & np.isfinite(v)
            if mk.sum() > 100 and rom > 5:
                sm = smooth_metrics(t[mk], (v[mk] - v0) / rom)
                row[f"{key}_stall_jumps"] = float(round(sm["stall_jumps_per_min"] * (t[mk][-1] - t[mk][0]) / 60.0))
                row[f"{key}_hf_ratio"] = sm["hf_ratio"]
                row[f"{key}_peak_speed_deg_s"] = float(np.nanmax(np.abs(np.gradient(lowpass(uniform(t[mk], v[mk])[1], 100.0, 6.0), 0.01))))
        rows.append(row)
    res = pd.DataFrame(rows)
    os.makedirs(outdir, exist_ok=True)
    base = os.path.splitext(os.path.basename(path))[0]
    res.to_csv(os.path.join(outdir, f"{base}_reps.csv"), index=False, encoding="utf-8-sig")
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    ax[0].plot(t, v_raw, color="#90caf9", lw=0.8, label="vision raw")
    ax[0].plot(t, v, color="#1565c0", lw=1, label="vision joint-angle sum, spikes removed [deg]")
    ax0b = ax[0].twinx()
    ax0b.plot(t, d["flex_cmd_N"], color="#2e7d32", lw=0.8, label="FLEX cmd"); ax0b.plot(t, d["ext_cmd_N"], color="#ef6c00", lw=0.8, label="EXT cmd")
    ax0b.set_ylabel("command [N]"); ax0b.grid(False); ax0b.legend(fontsize=7, loc="upper right")
    ax[0].set_xlabel("time [s]"); ax[0].set_ylabel("bend [deg]"); ax[0].set_title(f"{base}"); ax[0].legend(fontsize=7, loc="upper left")
    cols = plt.cm.viridis(np.linspace(0.1, 0.9, max(1, len(rows))))
    for c, row in zip(cols, rows):
        R = d["rep"].to_numpy() == row["rep"]
        mf = R & np.isin(d["phase"].to_numpy(), ("flex", "flex_release"))
        me = R & np.isin(d["phase"].to_numpy(), ("ext", "ext_release"))
        ax[1].plot(d["flex_cmd_N"].to_numpy(float)[mf], v[mf], color=c, lw=1, label=f"rep {row['rep']} FLEX pull")
        ax[1].plot(-d["ext_cmd_N"].to_numpy(float)[me], v[me], color=c, lw=1, ls="--")
        ax[2].plot(v[R], d["flex_deg"].to_numpy(float)[R], color=c, lw=0.8)
        ax[2].plot(v[R], d["ext_deg"].to_numpy(float)[R], color=c, lw=0.8, ls="--")
    ax[1].set_xlabel("pull command [N]   (+ FLEX, − EXT dashed)"); ax[1].set_ylabel("bend [deg]"); ax[1].set_title("bend vs tension command"); ax[1].legend(fontsize=7)
    ax[2].set_xlabel("bend [deg]"); ax[2].set_ylabel("spool angle [deg]  (solid FLEX, dashed EXT)"); ax[2].set_title("tendon length vs bend (hysteresis)")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, f"{base}.png"), dpi=120); plt.close(fig)
    tm = timing_stats(np.diff(t))
    agg = {}
    if len(res):
        agg = dict(glove=glove, finger=finger, log=os.path.basename(path), reps=len(res), rom_mean_deg=float(res["rom_deg"].mean()), rom_sd_deg=float(res["rom_deg"].std(ddof=0)),
                   flex_T50_N=float(res["flex_T_at_50pct_N"].mean()), flex_T90_N=float(res["flex_T_at_90pct_N"].mean()),
                   ext_T50_N=float(res["ext_T_at_50pct_N"].mean()) if "ext_T_at_50pct_N" in res else NAN,
                   residual_pct=float(res["residual_pct"].mean()) if "residual_pct" in res else NAN,
                   spring_back_deg=float(res["spring_back_deg"].mean()),
                   flex_stall_jumps=float(res.get("flex_stall_jumps", pd.Series([NAN])).sum()), ext_stall_jumps=float(res.get("ext_stall_jumps", pd.Series([NAN])).sum()),
                   vision_ok_share=float(ok.mean()), vision_spikes=int(spike_start.sum()), loop_hz=tm.get("loop_hz_median", NAN))
    return res, agg


# ═══════════════════════════════════════════════════════ 비전 켜기
def cmd_vision(argv):
    """비전 v2 를 새 창으로 켠다. 인자는 그대로 넘김 (없으면 한 손, 손등 빨강)."""
    args = list(argv) or ["--back-color", "red"]
    if "--back-color" not in args and "--back-colors" not in args:
        args = ["--back-color", "red"] + args
    if not os.path.isfile(VISION_PY):
        print("비전용 파이썬이 없음:", VISION_PY)
        return
    print("비전 실행:", VISION_SCRIPT, " ".join(args))
    subprocess.Popen([VISION_PY, VISION_SCRIPT] + args, cwd=CTRL_DIR, creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0))


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "vision":
        cmd_vision(sys.argv[2:])
    else:
        print(__doc__)
