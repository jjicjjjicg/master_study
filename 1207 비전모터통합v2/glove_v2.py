"""
glove_v2.py — 텐던 장갑 v2 (2026-12-07):  ① 캘리브레이션  ② 자유 움직임 (가상 스프링 연결 없이, 텐던이 늘어지지 않게 따라가기)

실행:  run.bat                         (비전 프로그램이 꺼져 있으면 같이 켠다)
       run.bat --fingers I             (쓸 손가락만)
       run.bat --sim                   (하드웨어 없이 가상 손가락으로 흐름만)

생각 (사용자 지시 2026-12-07)
  · 평소 제어는 모터 엔코더로 한다 (약 100 Hz, 지연 없음). 비전은 캘리브레이션의 기준이고, 실행 중에는 '확인·바로잡기'에만 쓴다.
  · 굽힐 때와 펼 때 같은 굽힘에서도 스풀 각도가 다르다 → 지도를 굽힘용 / 폄용 따로 만든다.
  · 굽히는 중:  EXT 는 손가락이 끌어내게 둔다(0 N) = 센서.  FLEX 는 굽힘 지도의 위치를 PID 로 따라가며 늘어짐을 거둔다.
    펴는 중  :  FLEX 는 폄 지도의 위치보다 조금 앞서(여유) 풀어 준다.  EXT 는 폄 지도의 위치를 PID 로 따라가며 늘어짐을 거둔다.
    거두는 힘은 작게 제한한다 (기본 0.7 N, 스풀 마찰을 빼면 텐던에는 그보다 작게 걸린다). 지도는 5 N 넘게 당기며 잰 것이라 '팽팽한 길이'보다 더 감긴 값이다 → 제한이 없으면 모터가 손가락을 끈다.

지도 (maps/<장갑>_<손가락>.json)
  q = (비전 관절각 합 − 편 자세) / 굽힌 범위,  0 = 편 자세, 1 = 끝까지 굽힘
  flex_F[q], flex_E[q] : 굽히는 동안의 FLEX / EXT 스풀 각도   (FLEX 가 당기고 EXT 는 0 N 으로 끌려 나옴)
  ext_F[q],  ext_E[q]  : 펴는 동안의 FLEX / EXT 스풀 각도     (EXT 가 당기고 FLEX 는 약하게 풀어 줌)

캘리브레이션 순서 (손은 힘을 뺀다)
  늘어짐 감기(양쪽 0.8 N) → 스풀 0점 → EXT 로 끝까지 폄 → 0 N → 쉼 → [편 자세 기준]
  → 굽힘(FLEX 를 천천히 최대 장력까지, EXT 0 N) → 버팀 → 0 N → 쉼 → 폄(EXT 를 천천히 최대 장력까지) → 0 N → 쉼   (연습 n 회 + 기록 n 회)

하드웨어 입출력·비전 수신·가상 손가락은 '1129 비전모터통합' 의 bilateral_sd.py / motor_glove_cal.py / vision_link.py 를 그대로 불러 쓴다.
상태: 2026-12-07 작성. 가상 손가락(--sim)에서만 확인했다. 실제 모터에서는 아직 돌려 보지 않았다.
"""
import argparse
import collections
import csv
import json
import math
import os
import statistics
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OLD = os.path.join(os.path.dirname(HERE), "1129 비전모터통합")
sys.path.insert(0, OLD)
import bilateral_sd as sd          # noqa: E402

MAP_DIR = os.path.join(HERE, "maps")
LOG_DIR = os.path.join(HERE, "logs")
VISION_PY = r"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe"
VISION_SCRIPT = "step4_finger_bend_3d_v2.py"
NAMES = {"T": "엄지", "I": "검지", "M": "중지"}
QS = [i / 20 for i in range(21)]

# 화면에서 바꿀 수 있는 값 (이름, 기본값, 설명)
CAL_PARAMS = [("t_flex", 5.5, "굽힘 최대 장력 [N] (엄지 6.5)"), ("t_ext", 5.5, "폄 최대 장력 [N]"), ("rate", 0.5, "장력 올리는 속도 [N/s]"),
              ("hold", 3.0, "최대 장력에서 버팀 [s]"), ("release", 1.5, "0 N 으로 푸는 속도 [N/s]"), ("rest", 5.0, "0 N 으로 쉬는 시간 [s]"),
              ("warmup", 0, "연습 횟수 (기록 안 함)"), ("reps", 1, "기록 횟수"), ("pay_flex", 0.35, "펴는 동안 FLEX 풀기 [N]"),
              ("pay_lead", 100.0, "FLEX 가 손가락보다 앞서 풀려도 되는 양 [°]")]
T_TAKE_MAX = 2.0        # N  거두는 힘 상한의 한계. 손가락은 2.2 N(중지)~3.3 N(엄지) 부터 움직이기 시작한다 → 그보다 작아야 모터가 손가락을 끌지 않는다
# (2026-12-07 19:34 실행에서 사용자가 정한 값으로 고정: 자유 지도(1.5 N 으로 만든 것), 힘 상한 1.5, P 0.015, I 0, D 0.000267)
RUN_PARAMS = [("use_free", 1, "따라갈 지도: 1 = 자유 지도, 0 = 캘리 지도"), ("t_take", 1.5, "늘어짐 거두는 힘 상한 [N] (최대 2.0)"), ("kp", 0.015, "위치 P [N/°]"), ("ki", 0.0, "위치 I [N/(°·s)]"), ("kd", 0.000267, "위치 D [N/(°/s)]"),
              ("margin", 0.0, "팽팽한 길이보다 덜 감아 두는 여유 [°] (0 = 여유 없음)"),
              ("lead", 15.0, "펼 때 FLEX 를 그보다 더 풀어 두는 양 [°]"), ("u_pay", 0.9, "FLEX 풀기 힘 상한 [N]"),
              ("v_th", 40.0, "방향 판정: 스풀 속도 [°/s]"), ("qd_th", 0.10, "방향 판정: 비전 굽힘 속도 [1/s]"),
              ("tau_vis", 0.5, "비전으로 바로잡는 시간 [s] (0 = 비전 안 씀)"), ("idle_s", 0.25, "멈춤으로 보는 시간 [s]"),
              ("rest_s", 0.5, "멈춘 뒤 이 시간만 거두고 힘을 뺌 [s] (-1 = 계속 당김)"),
              ("po_ext", 0.2, "굽히는 중 EXT 를 지도에 맞춰 풀어 주는 힘의 상한 [N] (0 = 끔, 최대 0.6)"),
              ("pre_n", 2.0, "시작할 때 FLEX → EXT 를 차례로 이 힘으로 당겨 둠 [N] (0 = 안 함)"),
              ("k_vsd", 0.0, "가상 스프링 K [N/굽힘] (0 = 끔). 힘 = K × (가상 환자 굽힘 − 내 굽힘)"), ("b_vsd", 0.0, "가상 댐퍼 B [N·s/굽힘]"),
              ("q_p", 0.5, "가상 환자의 굽힘 (0 = 편 자세, 1 = 다 굽힘)"), ("f_max", 5.0, "가상 스프링 힘 상한 [N] (최대 8)")]
VSD_DB, VSD_SLEW, VSD_FMAX = 0.02, 40.0, 8.0    # 굽힘 차이가 이 안이면 힘 0 / 스프링 힘 변화율 상한 [N/s] / 힘 상한의 한계 [N]
QUIET = 0.3                         # s  모터에 힘을 준 뒤 이 시간 동안은 그 스풀의 풀림을 손가락 움직임으로 보지 않는다 (장갑 되튐)
EXT_SLACK_MAX = 120.0               # deg 굽히는 중 EXT 를 지도보다 이만큼 넘게는 풀지 않는다
FRIC_EXT = 0.06                     # N   EXT 스풀을 풀 때 더해 주는 마찰 몫
EXT_SOFT = 60.0                     # deg 펴는 중 EXT: 폄 지도까지 이만큼 남으면 힘을 줄이기 시작
PRE_RAMP, PRE_HOLD = 0.6, 1.5       # s  미리 당기기: 올리는 시간, 버티는 시간 (내리는 시간도 PRE_RAMP)
V_TAKE0 = 1500.0        # °/s  일정한 힘으로 거둘 때: 힘 = 상한 × (1 − 감는 속도 / V_TAKE0). 속도 0 에서 전부, 1500°/s 에서 0.
#   (2026-12-07 16:44 기록: 속도 500~1200°/s 사이에서 힘을 100% → 0 으로 깎았더니 (0.0029 N/(°/s)) 늘어진 EXT 를 2 N 으로 감을 때
#    지령이 2 → 0 → 2 N 으로 0.09 초마다 오르내렸다 = 약 11 Hz 진동. 기울기를 절반 아래(2 N 일 때 0.0013)로 낮추고, 아래의 지령 변화율 제한을 같이 둔다.)
SLEW_UP, SLEW_DOWN = 12.0, 80.0     # N/s  지령이 커지는 / 작아지는 속도 상한 (방향이 바뀔 때 힘이 한 틱에 켜지고 꺼지지 않게)
DIR_HOLD = 0.15         # s    방향이 바뀐 뒤 이 시간 안에는 다시 바꾸지 않음 (검지: 75 번 중 18 번이 0.15 초도 못 가고 다시 바뀌었다)
FRIC_FLEX, DB = 0.25, 12.0          # FLEX 스풀이 풀리기 시작하는 힘 [N], 그 보상을 줄이는 오차 폭 [°]
SLOPE_MIN = (40.0, 100.0)           # EXT 지도 기울기 |dθ/dq| 가 이 사이에서 엔코더 비중 0 → 1
T_CAL = 0.8
OVERSPEED = 4000.0


def interp(ys, q):
    return sd.interp(QS, ys, q)


def map_path(glove, fid):
    return os.path.join(MAP_DIR, f"{glove}_{fid}.json")


def load_map(glove, fid):
    p = map_path(glove, fid)
    if not os.path.isfile(p):
        return None
    with open(p, "r", encoding="utf-8") as fp:
        return json.load(fp)


def sim_map():
    return dict(q=QS, flex_F=[1200 * q + 150 for q in QS], flex_E=[-1600 * q for q in QS], ext_F=[1200 * q for q in QS], ext_E=[-1600 * q + 150 for q in QS],
                q_zero_deg=0.0, q_full_deg=170.0, sim=True)


def build_map(rows, v_open, v_full):
    """rows: (단계 'flex'|'rel'|'ext', 비전 각도, FLEX°, EXT°).  → 방향별 지도. 실패하면 (None, 이유).
       굽힘 지도 (flex_F, flex_E) : FLEX 가 당기는 동안. EXT 는 0 N 으로 끌려 나온 위치 = 힘 없이 팽팽한 EXT 길이
       폄 지도   ext_F            : FLEX 를 푸는 동안(장갑 탄성으로 펴짐) + EXT 가 당기는 동안 = 힘이 빠진 FLEX 길이
                 ext_E            : EXT 가 당기는 동안만 (FLEX 를 푸는 동안의 EXT 는 0 N 이라 늘어져 있다 → 쓰지 않음).
                                    손가락이 그 전에 이미 펴져 버려 비는 구간은 '굽힘 지도의 EXT + 두 지도의 차이(중앙값)' 로 채운다."""
    full = v_full - v_open
    if full < 30:
        return None, f"굽힌 범위가 너무 작음 ({full:.0f}°). 비전 각도와 손가락이 실제로 굽었는지 확인"
    pts = [(p, (v - v_open) / full, f, e) for p, v, f, e in rows if (v - v_open) / full <= 1.12]

    def col(phases, k, need=6):
        arr = []
        for q in QS:
            sel = [r[k] for r in pts if r[0] in phases and abs(r[1] - q) <= 0.04]
            arr.append(statistics.median(sel) if len(sel) >= 5 else None)
        return arr

    def fill(arr, up):
        known = [(i, v) for i, v in enumerate(arr) if v is not None]
        if len(known) < 6:
            return None
        arr = [v if v is not None else sd.interp([i for i, _ in known], [w for _, w in known], i) for i, v in enumerate(arr)]
        if up:                                          # FLEX: 굽힐수록 감김
            for i in range(len(arr) - 2, -1, -1):
                arr[i] = min(arr[i], arr[i + 1])
        else:                                           # EXT: 굽힐수록 풀림
            for i in range(1, len(arr)):
                arr[i] = min(arr[i], arr[i - 1])
        return [round(v, 1) for v in arr]

    out = dict(flex_F=fill(col(("flex",), 2), True), flex_E=fill(col(("flex",), 3), False), ext_F=fill(col(("rel", "ext"), 2), True))
    for k, name in (("flex_F", "굽힘"), ("flex_E", "굽힘"), ("ext_F", "폄")):
        if out[k] is None:
            return None, f"{name} 기록이 비어 있는 구간이 많음 (비전이 끊겼거나 손가락이 거의 안 움직임)"
    raw = col(("ext",), 3)
    diff = [v - b for v, b in zip(raw, out["flex_E"]) if v is not None]
    off = statistics.median(diff) if diff else 0.0
    ee = [v if v is not None else b + off for v, b in zip(raw, out["flex_E"])]
    for i in range(1, len(ee)):
        ee[i] = min(ee[i], ee[i - 1])
    out["ext_E"] = [round(v, 1) for v in ee]
    out["ext_E_measured"] = sum(v is not None for v in raw)
    out.update(q=QS, q_zero_deg=round(v_open, 1), q_full_deg=round(full, 1), samples=len(rows), date=time.strftime("%Y-%m-%d %H:%M:%S"), version=2)
    return out, ""


def learn_free(rows, t_take):
    """자유 움직임 기록에서 '약한 힘으로 팽팽할 때'의 스풀 각도를 뽑는다 → (지도 dict, 이유).
    rows: (방향 dir, 그 방향이 된 뒤 지난 시간, 비전 굽힘 q, FLEX°, EXT°, FLEX 지령, EXT 지령, FLEX 속도, EXT 속도)
      F      : 굽히는 중, FLEX 를 일정한 힘으로 거두는 동안의 FLEX 각도. 굽힘 구간마다 많이 감긴 쪽(위 25% 지점) = 팽팽할 때
      E_flex : 굽히는 중, 0 N 으로 끌려 나오는 EXT 각도 (중앙값)
      E_ext  : 펴는 중, EXT 를 일정한 힘으로 거두는 동안의 EXT 각도. 많이 감긴 쪽(위 25% 지점)
    5.5 N 으로 당기며 만든 지도와 달리 장갑·텐던이 늘어난 몫이 거의 없다 → 이 위치는 약한 힘으로 닿을 수 있다."""
    sel = dict(F=[(r[2], r[3]) for r in rows if r[0] == "flex" and r[1] > 0.15 and r[5] >= 0.5 * t_take],
               E_flex=[(r[2], r[4]) for r in rows if r[0] == "flex" and r[1] > 0.10],
               E_ext=[(r[2], r[4]) for r in rows if r[0] == "ext" and r[1] > 0.15 and r[6] >= 0.5 * t_take])
    out = {}
    for k, pts in sel.items():
        arr = []
        for q in QS:
            v = [y for x, y in pts if abs(x - q) <= 0.04]
            v.sort()
            arr.append(v[int((0.5 if k == "E_flex" else 0.75) * (len(v) - 1))] if len(v) >= 8 else None)
        known = [(QS[i], v) for i, v in enumerate(arr) if v is not None]
        if len(known) < 8:
            return None, f"기록이 모자람 ({k}: 21 구간 중 {len(known)}). 편 자세부터 끝까지 천천히 서너 번 굽혔다 펴 주세요"
        n = len(known)                                  # 못 가 본 구간은 가 본 구간의 기울기로 이어 붙임
        mx, my = sum(x for x, _ in known) / n, sum(y for _, y in known) / n
        slope = sum((x - mx) * (y - my) for x, y in known) / max(1e-9, sum((x - mx) ** 2 for x, _ in known))
        lo_q, hi_q = known[0], known[-1]
        full = []
        for i, q in enumerate(QS):
            if arr[i] is not None:
                full.append(arr[i])
            elif q < lo_q[0]:
                full.append(lo_q[1] + slope * (q - lo_q[0]))
            elif q > hi_q[0]:
                full.append(hi_q[1] + slope * (q - hi_q[0]))
            else:
                full.append(sd.interp([x for x, _ in known], [y for _, y in known], q))
        if k == "F":
            for i in range(len(full) - 2, -1, -1):
                full[i] = min(full[i], full[i + 1])
        else:
            for i in range(1, len(full)):
                full[i] = min(full[i], full[i - 1])
        out[k] = [round(v, 1) for v in full]
        out[k + "_n"] = n
    out.update(date=time.strftime("%Y-%m-%d %H:%M:%S"), t_take=t_take, samples=len(rows))
    return out, ""


class Vis:
    """비전 관절각 합 [deg]: 새 표본만 모아 중앙값 5 + 저역 필터. deg, 속도 dps."""

    def __init__(self, est):
        self.est, self.seq, self.buf = est, None, collections.deque(maxlen=5)
        self.deg, self.dps, self.t = float("nan"), 0.0, 0.0
        self.new = False

    def update(self):
        e = self.est
        self.new = False
        if e.seq != self.seq and e.raw_deg == e.raw_deg:
            self.seq = e.seq
            self.buf.append(e.raw_deg)
            x = statistics.median(self.buf)
            if self.deg != self.deg:
                self.deg = x
            else:
                dt = min(0.1, max(1e-3, e.t_frame - self.t))
                a = dt / (dt + 1.0 / (2 * math.pi * 6.0))
                new = self.deg + a * (x - self.deg)
                self.dps += min(1.0, dt / 0.06) * ((new - self.deg) / dt - self.dps)
                self.deg = new
            self.t = e.t_frame
            self.new = True
        if not e.ok:
            self.dps *= 0.9
        return e.ok and self.deg == self.deg


class Unit:
    """손가락 하나: 모터 2개 + 비전 + 지도 + 자유 움직임 제어 상태."""

    def __init__(self, f, fid, key):
        self.f, self.fid, self.key = f, fid, key
        self.vis = Vis(f.est)
        self.vok = False
        self.map = None
        self.learn = False
        self.reset()

    def reset(self):
        self.dir, self.cand, self.cand_t, self.still_t = "idle", None, 0.0, 0.0
        self.dir_t = 0.0                      # 지금 방향이 된 뒤 지난 시간
        self.last = None                      # 마지막으로 움직인 방향 (멈춘 동안 그쪽 텐던을 계속 거둠)
        self.q, self.qd, self.w = 0.0, 0.0, 0.0
        self.prev_e = None
        self.I = {"flex": 0.0, "ext": 0.0}
        self.tgt = [float("nan"), float("nan")]
        self.cmd = [0.0, 0.0]
        self.out = [0.0, 0.0]
        self.fv = 0.0                         # 가상 스프링 힘 [N] (+ = 굽히는 쪽 → FLEX, − = 펴는 쪽 → EXT)
        self.anc = None                       # 펴기 시작한 순간의 (FLEX 각, 지도 값)
        self.anc_e = None                     # 굽히기 시작한 순간의 (EXT 각, 지도 값)
        self.quiet = [QUIET, QUIET]           # 각 모터에 힘을 주지 않은 지 지난 시간 [s]
        self.qv = float("nan")

    # ── 굽힘 추정: EXT 엔코더(빠름) + 비전(천천히 바로잡음) ──
    def estimate(self, P, dt, vis_ok):
        m, f = self.map, self.f
        self.qv = (self.vis.deg - m["q_zero_deg"]) / m["q_full_deg"] if vis_ok else float("nan")
        if self.prev_e is None:
            self.prev_e = f.ext.deg
            if vis_ok:
                self.q = self.qv
        h = 0.03
        fm = m.get("free") if not self.learn else None
        em = (fm["E_ext"] if self.dir == "ext" else fm["E_flex"]) if fm else m["flex_E"]
        slope = (interp(em, self.q + h) - interp(em, self.q - h)) / (2 * h)
        w = max(0.0, min(1.0, (abs(slope) - SLOPE_MIN[0]) / (SLOPE_MIN[1] - SLOPE_MIN[0]))) if slope < 0 else 0.0
        if fm and self.dir == "ext" and vis_ok and P["tau_vis"] > 0:
            w = 0.0     # (자유 지도) 펴는 중에는 어느 엔코더도 손가락을 따라오지 않는다 (EXT 는 거두는 중, FLEX 는 풀어 주는 중) → 굽힘은 비전으로
        d = f.ext.deg - self.prev_e
        self.prev_e = f.ext.deg
        q = self.q + (max(-0.2, min(0.2, w * d / slope)) if w > 0 else 0.0)
        qd = w * f.ext.vel / slope if w > 0 else 0.0
        if vis_ok and P["tau_vis"] > 0:
            tau = 0.03 + (P["tau_vis"] - 0.03) * w
            q += (self.qv - q) * min(1.0, dt / tau)
            qd += (1.0 - w) * self.vis.dps / m["q_full_deg"]
        # 펴는 중에는 EXT 가 늘어져 있는 동안 엔코더가 손가락을 못 따라간다 (늦는 쪽으로만 틀림) → 비전이 더 펴졌다고 하면 비전을 따른다
        if self.dir == "ext" and vis_ok and P["tau_vis"] > 0:
            q = min(q, self.qv + min(0.0, self.vis.dps / m["q_full_deg"]) * 0.06)
        self.q = max(-0.1, min(1.15, q))
        self.qd += min(1.0, dt / 0.03) * (qd - self.qd)
        self.w = w

    # ── 방향 판정 ──
    def direction(self, P, dt, vis_ok):
        f = self.f
        qdv = self.vis.dps / self.map["q_full_deg"] if vis_ok else 0.0
        # 굽힘: EXT 가 끌려 나옴(엔코더) 또는 비전이 굽는 것을 봄
        # 폄  : 비전이 펴지는 것을 봄 / FLEX 가 (풀기 지령 없이) 끌려 나옴 / 이미 펴는 중이고 EXT 가 계속 감김
        # (2026-12-07 17:44 기록) 손가락이 가만히 있는데도 방향이 분당 90~150 번 바뀌었다: 모터가 당겼다 놓으면 장갑이 되튀며 스풀이 풀리는데,
        # 그것을 '손가락이 끌어냄' 으로 읽었다 (검지 EXT, 엄지 FLEX). → 그 모터에 힘을 준 뒤 QUIET 초 동안은 그 모터의 풀림을 방향 신호로 쓰지 않는다.
        c_flex = (self.quiet[1] >= QUIET and f.ext.vel < -P["v_th"]) or qdv > P["qd_th"]
        c_ext = (qdv < -P["qd_th"] or (self.cmd[0] >= 0.0 and self.quiet[0] >= QUIET and f.flex.vel < -P["v_th"])
                 or (self.dir == "ext" and f.ext.vel > P["v_th"]))
        if c_flex and c_ext:                                          # 둘 다면 비전이 본 쪽, 비전이 조용하면 EXT 엔코더 쪽
            c_flex, c_ext = (qdv >= 0.0), (qdv < 0.0)
        cue = "flex" if c_flex else ("ext" if c_ext else None)
        if cue is None:
            self.still_t += dt
            self.cand = None
            if self.still_t >= P["idle_s"]:
                self.dir = "idle"
        else:
            self.still_t = 0.0
            if cue == self.dir:
                self.cand = None
            elif cue != self.cand:
                self.cand, self.cand_t = cue, 0.0
            else:
                self.cand_t += dt
                if self.cand_t >= 0.03 and (self.dir == "idle" or self.dir_t >= DIR_HOLD):
                    self.dir, self.last, self.cand = cue, cue, None
                    self.I = {"flex": 0.0, "ext": 0.0}
                    self.dir_t = 0.0

    def _pay_ext(self, P, em):
        """굽히는 중 끌려 나오는 EXT 를 지도에 맞춰 풀어 준다 (펴는 중의 FLEX 와 같은 규칙).
        굽히기 시작한 자리에서부터 지도가 말하는 변화량만큼, lead 만큼 앞서 푼다. 힘은 po_ext 까지.
        굽힘은 비전 값으로 본다 (엔코더로 읽은 굽힘은 EXT 자신에게서 나온 것이라, 그것을 따라 풀면 혼자 계속 풀린다). 비전이 없으면 안 한다."""
        if P["po_ext"] <= 0.0 or self.dir != "flex" or self.qv != self.qv:
            return 0.0
        qa = self.qv + max(0.0, self.vis.dps / self.map["q_full_deg"]) * 0.05
        t_abs = min(interp(em, self.qv), interp(em, qa)) - P["margin"]
        if self.anc_e is None:
            self.anc_e = (self.f.ext.deg, t_abs)
        # 지도보다 EXT_SLACK_MAX 넘게는 풀지 않는다 (왕복마다 조금씩 더 풀려 쌓이는 것 방지: 시뮬레이션에서 po_ext 0.6, 0.5 Hz 일 때 EXT 가 4000° 풀렸다)
        self.tgt[1] = max(t_abs - EXT_SLACK_MAX, min(t_abs, self.anc_e[0] + (t_abs - self.anc_e[1])) - P["lead"])
        e = self.tgt[1] - self.f.ext.deg
        if e >= 0:
            return 0.0
        return min(0.0, max(-min(0.6, P["po_ext"]), P["kp"] * e - P["kd"] * self.f.ext.vel + FRIC_EXT * math.tanh(e / DB)))

    def _pay_tgt(self, P, t_abs):
        """펴는 중 FLEX 를 풀어 줄 목표. (2026-12-07 18:42 기록) FLEX 는 약한 힘으로는 지도(5.5 N 으로 만든 것)만큼 감기지 못해 늘 지도보다 34~94° 덜 감겨 있었다
        → '지도보다 감겨 있을 때만 푼다' 는 규칙이 펴는 시간의 6~16 % 만 걸렸고, 나머지는 손가락이 FLEX 스풀을 직접 끌었다 (폄이 힘든 까닭).
        → 펴기 시작한 자리에서부터 지도가 말하는 변화량만큼 풀어 준다 (지도의 절대 위치가 아니라 변화량을 따름). 지도보다 감겨 있으면 예전처럼 지도 위치까지."""
        if self.anc is None:
            self.anc = (self.f.flex.deg, t_abs)
        return min(t_abs, self.anc[0] + (t_abs - self.anc[1])) - P["lead"]

    def _take(self, P, name, m, target, dt):
        """늘어짐 거두기: 지도 위치를 PID 로 따라감. 감는 방향만, 힘은 t_take 까지."""
        e = target - m.deg
        if e <= 0.0:                                                  # 이미 목표만큼 감겨 있음 → 힘 0 (기본 장력 없음)
            self.I[name] = 0.0
            return 0.0
        self.I[name] = max(0.0, min(P["t_take"], self.I[name] + P["ki"] * e * dt))
        return max(0.0, min(P["t_take"], P["kp"] * e + self.I[name] - P["kd"] * max(0.0, m.vel)))

    def control(self, P, dt, vis_ok):
        self._control(P, dt, vis_ok)
        for i, mtr in enumerate((self.f.flex, self.f.ext)):          # 지령 변화율 제한
            c, o = self.cmd[i], self.out[i]
            c = min(c, o + SLEW_UP * dt) if abs(c) > abs(o) else (max(c, o - SLEW_DOWN * dt) if c < o else min(c, o + SLEW_DOWN * dt))
            self.out[i] = self.cmd[i] = c
        # ── 가상 스프링-댐퍼 (K 범위 찾기용): 가상 환자는 q_p 에 가만히 있다. 힘 = K × (q_p − 내 굽힘) − B × 내 굽힘 속도.
        #    1015_v9 와 같은 규칙: 당겨야 하는 쪽 텐던 하나에만, 늘어짐 거두기 지령 위에 더한다.
        F = 0.0
        if P["k_vsd"] > 0.0 and not self.learn:
            dq = P["q_p"] - self.q
            dq = 0.0 if abs(dq) <= VSD_DB else dq - math.copysign(VSD_DB, dq)
            lim = min(VSD_FMAX, P["f_max"])
            F = max(-lim, min(lim, P["k_vsd"] * dq - P["b_vsd"] * self.qd))
        self.fv += max(-VSD_SLEW * dt, min(VSD_SLEW * dt, F - self.fv))
        self.apply()
        for i in (0, 1):
            self.quiet[i] = self.quiet[i] + dt if self.total(i) < 0.1 else 0.0   # 감는 힘만 센다 (풀어 주는 지령은 되튐을 만들지 않음)

    def total(self, i):
        return self.cmd[i] + (max(0.0, self.fv) if i == 0 else max(0.0, -self.fv))

    def apply(self):
        self.f.flex.target_N, self.f.ext.target_N = self.total(0), self.total(1)

    def _control(self, P, dt, vis_ok):
        m, f = self.map, self.f
        # 비전 값이 지도 범위를 크게 벗어나면 (마커가 잘못 잡힘: 편 손에서 −0.2~−0.5, 주먹에서 1.2~2.0 이 0.5 초씩 나왔다) 그 동안은 비전을 쓰지 않는다
        # (16:44 기록: 검지는 편 손에서 −0.14~−0.15 가 정상 값이었다 → −0.15 에서 자르면 편 자세마다 비전이 꺼짐. 한계를 넓힘)
        if vis_ok and not (-0.3 <= (self.vis.deg - m["q_zero_deg"]) / m["q_full_deg"] <= 1.3):
            vis_ok = False
        self.estimate(P, dt, vis_ok)
        self.direction(P, dt, vis_ok)
        self.dir_t += dt
        q = self.q
        cf = ce = 0.0
        if self.dir != "ext":
            self.anc = None
        if self.dir != "flex":
            self.anc_e = None
        P = dict(P, t_take=min(T_TAKE_MAX, P["t_take"]))
        fm = m.get("free") if (not self.learn and P["use_free"] >= 0.5) else None
        if fm:
            # ── 자유 지도가 있을 때: 두 텐던 모두 '약한 힘으로 팽팽한 길이 − 여유' 를 위치 PID 로 따라간다. 목표에 닿으면 힘 0.
            #    굽히는 중: EXT 는 0 N (손가락이 끌어냄).   펴는 중: FLEX 는 목표보다 감겨 있으면 풀어 줌.   멈춤: 둘 다 목표까지만 거둠.
            tF = interp(fm["F"], q) - P["margin"]
            tE = interp(fm["E_ext"] if self.dir == "ext" else fm["E_flex"], q) - P["margin"]
            self.tgt = [tF, tE]
            if self.dir != "ext":
                cf = self._take(P, "flex", f.flex, tF, dt)
            if self.dir != "flex":
                ce = self._take(P, "ext", f.ext, tE, dt)
            else:
                ce = self._pay_ext(P, fm["E_flex"])
            if self.dir == "ext":
                qa = q + min(0.0, self.qd) * 0.05
                self.tgt[0] = self._pay_tgt(P, min(tF, interp(fm["F"], qa) - P["margin"]))
                e = self.tgt[0] - f.flex.deg
                if e < 0:
                    cf = min(0.0, max(-P["u_pay"], P["kp"] * e - P["kd"] * f.flex.vel + FRIC_FLEX * math.tanh(e / DB)))
            self.cmd = [cf, ce]
            f.flex.target_N, f.ext.target_N = cf, ce
            return
        if self.learn:
            # ── 자유 지도 만들기: 지도 위치와 상관없이 일정한 약한 힘으로 거둔다 (팽팽해지면 스풀이 멈춘다 → 그 위치를 기록)
            side = self.dir if self.dir != "idle" else self.last
            self.tgt = [float("nan"), float("nan")]
            if side == "flex":
                cf = P["t_take"] * max(0.0, 1.0 - max(0.0, f.flex.vel) / V_TAKE0)
            elif side == "ext":
                ce = P["t_take"] * max(0.0, 1.0 - max(0.0, f.ext.vel) / V_TAKE0)
                if self.dir == "ext":
                    self.tgt[0] = interp(m["ext_F"], q) - P["lead"]
                    e = self.tgt[0] - f.flex.deg
                    if e < 0:
                        cf = min(0.0, max(-P["u_pay"], P["kp"] * e - P["kd"] * f.flex.vel + FRIC_FLEX * math.tanh(e / DB)))
            self.cmd = [cf, ce]
            f.flex.target_N, f.ext.target_N = cf, ce
            return
        side = self.dir if self.dir != "idle" else self.last
        self.tgt = [float("nan"), float("nan")]
        if side == "flex":                                            # 굽히는 중: EXT 0 N (손가락이 끌어냄), FLEX 는 굽힘 지도를 따라 거둠
            self.tgt[0] = interp(m["flex_F"], q) - P["margin"]
            cf = self._take(P, "flex", f.flex, self.tgt[0], dt)
            ce = self._pay_ext(P, m["flex_E"])
        elif side == "ext":                                           # 펴는 중: FLEX 는 폄 지도보다 lead 만큼 앞서 풀어 줌, EXT 는 폄 지도를 따라 거둠
            self.tgt[1] = interp(m["ext_E"], q) - P["margin"]
            if self.dir == "ext":                                     # 움직이는 동안은 일정한 힘으로 거둔다 (굽힘을 EXT 로 읽으므로 위치 목표가 EXT 자신을 따라간다)
                ce = P["t_take"] * max(0.0, 1.0 - max(0.0, f.ext.vel) / V_TAKE0)
                # (17:44 기록) 검지·중지 EXT 가 폄 지도보다 120~260° 더 감겼다 (편 손에서 계속 2 N 으로 당김). → 지도 위치에 가까워지면 힘을 줄이고, 넘으면 0.
                ce *= max(0.0, min(1.0, (self.tgt[1] - f.ext.deg) / EXT_SOFT))
            else:
                ce = self._take(P, "ext", f.ext, self.tgt[1], dt)
            if self.dir == "ext":
                qa = q + min(0.0, self.qd) * 0.05
                self.tgt[0] = self._pay_tgt(P, min(interp(m["ext_F"], q), interp(m["ext_F"], qa)))
                e = self.tgt[0] - f.flex.deg
                if e < 0:
                    cf = max(-P["u_pay"], P["kp"] * e - P["kd"] * f.flex.vel + FRIC_FLEX * math.tanh(e / DB))
                    cf = min(0.0, cf)
        self.cmd = [cf, ce]
        f.flex.target_N, f.ext.target_N = cf, ce


class Core:
    """제어 스레드. mode: idle | calib | zero | free"""

    def __init__(self, args):
        self.args = args
        if args.sim:
            import bilateral_vsd
            bilateral_vsd.install_sim(sd)
        a = argparse.Namespace(sim=args.sim, finger=args.fingers[0])
        self.rig = sd.Rig(a, [(args.glove, args.hand)], fingers=args.fingers if len(args.fingers) > 1 else None)
        self.units = {}
        flat = dict(q=[0.0, 1.0], flex_deg=[0.0, 1.0], ext_deg=[0.0, -1.0], q_full_deg=1.0)
        for fid in args.fingers:
            f = self.rig.add_finger(args.glove, args.hand, flat, (lambda t: None) if args.sim else None, fid)
            u = Unit(f, fid, f"{args.glove}_{fid}")
            u.map = sim_map() if args.sim else load_map(args.glove, fid)
            self.units[fid] = u
        self.rig.safety = self.safety
        self.mode, self.msg, self.t = "idle", "대기", 0.0
        self.learn, self.learn_rows = False, {}
        self.CP = {k: v for k, v, _ in CAL_PARAMS}
        self.RP = {k: v for k, v, _ in RUN_PARAMS}
        self.cal = None
        self.active = []
        self.log_fp = self.log_w = None
        self.th = threading.Thread(target=lambda: self.rig.loop(self.step), daemon=True)

    def start(self):
        self.th.start()

    def safety(self):
        for u in self.units.values():
            for m, n in ((u.f.flex, "FLEX"), (u.f.ext, "EXT")):
                if abs(m.vel) > OVERSPEED:
                    return f"{u.key} {n} 스풀 과속 {abs(m.vel):.0f}°/s"
                if self.mode in ("free", "calib") and abs(m.deg) > 4000:
                    return f"{u.key} {n} 스풀이 너무 많이 돎 ({m.deg:.0f}°)"
        return None

    def set_human(self, fid, fn):
        if self.args.sim:
            key = (self.args.hand, fid) if self.rig.multi else self.args.hand
            r = self.rig.rigs[key]
            t0 = r.t
            r.human = (lambda t: fn(t - t0))                       # fn 의 시간은 지금부터 0

    # ── 명령 (UI 스레드에서 부름) ──
    def stop(self, msg="정지"):
        with self.rig.lock:
            was = self.mode
            self.mode, self.msg = "idle", msg
            self.close_log()
            if was == "free" and getattr(self, "learn", False):
                self.learn = False
                self.msg = self.finish_learn()

    def finish_learn(self):
        out = []
        for u in self.active:
            u.learn = False
            fm, why = learn_free(self.learn_rows.get(u.fid, []), self.RP["t_take"])
            if fm is None:
                out.append(f"{NAMES[u.fid]} 실패: {why}")
                continue
            u.map["free"] = fm
            if not self.args.sim:
                with open(map_path(self.args.glove, u.fid), "w", encoding="utf-8") as fp:
                    json.dump(u.map, fp, indent=1, ensure_ascii=False)
            out.append(f"{NAMES[u.fid]} 자유 지도 저장 (FLEX {fm['F'][0]:.0f}→{fm['F'][-1]:.0f}°, EXT {fm['E_flex'][0]:.0f}→{fm['E_flex'][-1]:.0f}°)")
        return " | ".join(out)

    def start_calib(self, fid):
        with self.rig.lock:
            u = self.units[fid]
            self.cal = dict(u=u, ph="takeup", t=0.0, T=0.0, cyc=0, rows=[], vbuf=collections.deque(maxlen=7), v=float("nan"), hold=[], holds=[],
                            v_open=0.0, f_zero=0.0, e_zero=0.0, cap_t=0.0, rest_t=0.0, pre="pull", lead_x=0.0, vhist=collections.deque(),
                            v_ext0=0.0, f_ext0=0.0, v_hold=0.0, open_t=0.0, table=[], result="")
            self.set_human(fid, lambda t: None)                     # (가상 손가락) 힘을 뺌
            self.open_log(f"calib_{u.key}", ["t", "phase", "cycle", "T", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "flex_vel", "ext_vel", "vision_deg", "vision_ok"])
            self.mode, self.t, self.msg = "calib", 0.0, f"{NAMES[fid]}: 손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)"

    def start_free(self, fids, learn=False):
        with self.rig.lock:
            self.active = [self.units[f] for f in fids if self.units[f].map]
            if not self.active:
                self.msg = "지도가 없습니다 → 먼저 캘리브레이션"
                return
            self.learn, self.learn_rows = learn, {u.fid: [] for u in self.active}
            for u in self.active:
                u.reset()
                u.learn = learn
            hdr = ["t", "dt"]
            for u in self.active:
                hdr += [f"{u.key}_{c}" for c in ("dir", "q", "q_vis", "w_enc", "vision_ok", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "flex_tgt", "ext_tgt", "flex_vel", "ext_vel", "F_vsd")]
            if self.args.sim:
                hdr += [f"{u.key}_{c}" for u in self.active for c in ("true_q", "true_flex_N", "true_ext_N", "slack_flex", "slack_ext")]
            self.open_log("free", hdr)
            self.mode, self.t, self.msg = "zero", 0.0, "손가락을 편 채 힘을 빼세요 (늘어짐 감고 0점 잡는 중)"

    def open_log(self, name, header):
        self.close_log()
        if self.args.no_log:
            return
        os.makedirs(LOG_DIR, exist_ok=True)
        self.log_path = os.path.join(LOG_DIR, time.strftime(f"%Y%m%d_%H%M%S_{name}.csv"))
        self.log_fp = open(self.log_path, "w", newline="", encoding="utf-8-sig")
        self.log_w = csv.writer(self.log_fp)
        self.log_w.writerow(header)
        self.par_last = {}
        self.note_params()

    def align(self):
        """0점: 지금 굽힘(비전)에 맞는 지도 위치로 엔코더를 맞춘다."""
        for u in self.active:
            q0 = max(0.0, min(0.3, (u.vis.deg - u.map["q_zero_deg"]) / u.map["q_full_deg"])) if u.vok else 0.0
            for m, ys in ((u.f.flex, u.map["ext_F"]), (u.f.ext, u.map["flex_E"])):
                m.zero()
                # (2026-12-07 고침) 지도의 값 그대로 맞춘다. 지도의 편 자세 값은 0 이 아니다 (EXT 로 먼저 편 뒤의 위치: 검지 EXT 714°).
                # 전에는 편 자세를 0 으로 두어 EXT 가 지도보다 640~1080° 낮게 읽혔고, 멈춰 있는 동안 EXT 를 계속 감으려 했다.
                d0 = interp(ys, q0)
                m.offset -= d0 * m.enc_sign
                m.deg = m._prev = d0
            u.reset()

    def note_params(self):
        """설정 값을 기록 옆의 *_params.csv 에 남긴다 (시작할 때 전부, 그 뒤로는 바뀐 것만).  열: 실행 시각 t, 이름, 값"""
        if not self.log_fp or not self.log_path.endswith("free.csv"):
            return
        with open(self.log_path[:-4] + "_params.csv", "a", newline="", encoding="utf-8-sig") as fp:
            w = csv.writer(fp)
            for k, v in self.RP.items():
                if self.par_last.get(k) != v:
                    w.writerow([f"{self.t if self.mode == 'free' else 0.0:.2f}", k, v])
                    self.par_last[k] = v

    def close_log(self):
        if self.log_fp:
            self.log_fp.close()
        self.log_fp = self.log_w = None

    def write(self, row):
        if self.log_w:
            self.log_w.writerow([f"{v:.4f}" if isinstance(v, float) else v for v in row])

    # ── 제어 루프 ──
    def step(self, dt, now):
        self.t += dt
        for u in self.units.values():
            u.vok = u.vis.update()
            u.f.flex.target_N = u.f.ext.target_N = 0.0
        if self.mode == "calib":
            self.step_calib(dt)
        elif self.mode == "zero":
            T = min(T_CAL, T_CAL * self.t / 1.5)
            for u in self.active:
                u.f.flex.target_N = u.f.ext.target_N = T
            if self.t > 2.5 and all(max(abs(u.f.flex.vel), abs(u.f.ext.vel)) < 20.0 for u in self.active):
                bad = [u for u in self.active if not u.vok]
                if bad:
                    self.msg = f"비전 기다리는 중 ({bad[0].f.est.why})"
                else:
                    self.align()
                    self.mode, self.t = "pre", 0.0
        elif self.mode == "pre":
            # (2026-12-07, 사용자 제안) 0점을 잡은 뒤 FLEX 를, 이어서 EXT 를 pre_n [N] 으로 한 번씩 당겼다 놓는다 → 장갑 안의 늘어짐을 미리 없앤 채 시작.
            # 손가락이 움직이기 시작하는 힘(2.2~3.3 N)보다 작게 (최대 2 N). 스풀은 0 N 으로 놓아도 그 자리에 남는다. 늘어진 텐던을 감는 동안은 속도에 따라 힘을 줄인다.
            T = min(T_TAKE_MAX, self.RP["pre_n"])
            one = 2 * PRE_RAMP + PRE_HOLD
            if T <= 0 or self.learn or self.t >= 2 * one:
                if T > 0 and not self.learn:
                    self.align()                                   # 당겨서 늘어짐을 뺀 지금 자리를 지도의 자리로 다시 맞춘다
                self.mode, self.t = "free", 0.0
                none = [NAMES[u.fid] for u in self.active if not u.map.get("free")]
                self.msg = ("자유 지도 만들기: 편 자세부터 끝까지 천천히 서너 번 굽혔다 펴고 '정지'" if self.learn else
                            "자유 움직임: 편하게 굽혔다 펴 보세요" + (f"   (자유 지도 없음: {', '.join(none)} → 예전 방식)" if none else ""))
            else:
                side, tt = (0, self.t) if self.t < one else (1, self.t - one)
                a = min(1.0, tt / PRE_RAMP, max(0.0, (one - tt) / PRE_RAMP))
                self.msg = f"시작 전 당기기: {'FLEX' if side == 0 else 'EXT'} {T:.1f} N — 힘 빼고 가만히"
                for u in self.active:
                    m = u.f.flex if side == 0 else u.f.ext
                    m.target_N = T * a * max(0.0, 1.0 - max(0.0, m.vel) / V_TAKE0)
        elif self.mode == "free":
            row = [self.t, dt]
            for u in self.active:
                u.control(self.RP, dt, u.vok)
                # (2026-12-07) 손가락이 멈춰 있으면 힘을 뺀다: 멈춘 뒤 rest_s 초 동안은 늘어짐을 거두고, 그 뒤 0.3 초에 걸쳐 두 텐던 모두 0 N.
                # 스풀은 0 N 이어도 마찰 때문에 그 자리에 남으므로 거둔 길이는 유지된다. (전에는 목표에 못 닿은 채 멈춘 동안에도 상한 힘으로 계속 당겼다)
                if u.dir == "idle" and not self.learn and self.RP["rest_s"] >= 0:
                    k = max(0.0, min(1.0, 1.0 - (u.still_t - self.RP["idle_s"] - self.RP["rest_s"]) / 0.3))
                    u.cmd = [u.cmd[0] * k, u.cmd[1] * k]
                    u.apply()                                      # 가상 스프링 힘은 멈춰 있어도 그대로 둔다
                if self.learn and u.vok and u.qv == u.qv and -0.05 <= u.qv <= 1.1:
                    self.learn_rows[u.fid].append((u.dir, u.dir_t, u.qv, u.f.flex.deg, u.f.ext.deg, u.cmd[0], u.cmd[1], u.f.flex.vel, u.f.ext.vel))
                row += [u.dir, u.q, u.qv, u.w, int(u.vok), u.cmd[0], u.cmd[1], u.f.flex.deg, u.f.ext.deg, u.tgt[0], u.tgt[1], u.f.flex.vel, u.f.ext.vel, u.fv]
            if self.args.sim:
                for u in self.active:
                    r = self.rig.rigs[(self.args.hand, u.fid) if self.rig.multi else self.args.hand]
                    row += [r.q, r.tension(0), r.tension(1), r.SF * r.q - r.th[0], r.SE * r.q - r.th[1]]
            self.write(row)
        return True

    def step_calib(self, dt):
        c, P = self.cal, self.CP
        u = c["u"]
        f, est = u.f, u.f.est
        c["t"] += dt
        if est.ok and (not c["vbuf"] or est.raw_deg != c["vbuf"][-1]):
            c["vbuf"].append(est.raw_deg)
            c["v"] = statistics.median(c["vbuf"])
        ph, fN, eN = c["ph"], 0.0, 0.0
        n_all = int(P["warmup"]) + int(P["reps"])
        tag = f"{NAMES[u.fid]} {c['cyc']}/{n_all}" + (" (연습)" if 0 < c["cyc"] <= int(P["warmup"]) else "")

        def go(p, msg=None):
            c.update(ph=p, t=0.0)
            if msg:
                self.msg = msg

        if ph == "takeup":
            fN = eN = min(T_CAL, T_CAL * c["t"] / 1.5)
            if c["t"] > 2.5 and max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0:
                f.flex.zero()
                f.ext.zero()
                c.update(T=0.0, cap_t=0.0, rest_t=0.0, pre="pull")
                go("pre_ext", f"{NAMES[u.fid]}: 먼저 펴는 중 (편 자세 기준 만들기) — 힘 빼고 가만히")
        elif ph == "pre_ext":
            if c["pre"] == "pull":
                c["T"] = min(P["t_ext"], c["T"] + P["rate"] * dt)
                c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_ext"] else 0.0
                if c["cap_t"] >= P["hold"]:
                    c["pre"] = "release"
            else:
                c["T"] = max(0.0, c["T"] - P["release"] * dt)
                c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
                if c["T"] <= 0:
                    self.msg = f"{NAMES[u.fid]}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤 굽힘"
                if c["rest_t"] >= P["rest"]:
                    if not est.ok:
                        self.msg = "비전 기다리는 중: " + est.why
                    else:
                        c.update(f_zero=f.flex.deg, e_zero=f.ext.deg, v_open=c["v"])
                        go("next")
            eN = c["T"]
        elif ph == "next":
            if c["cyc"] >= n_all:
                self.finish_calib()
                return
            c["cyc"] += 1
            c.update(T=0.0, cap_t=0.0, rest_t=0.0, hold=[])
            go("flex")
        elif ph == "flex":
            self.msg = f"{tag}: 굽히는 중 — 힘 빼고 가만히"
            c["T"] = min(P["t_flex"], c["T"] + P["rate"] * dt)
            fN = c["T"]                                             # EXT 는 0 N (손가락이 끌어냄)
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_flex"] else 0.0
            if est.ok and c["cap_t"] > 0:
                c["hold"].append(est.raw_deg)
            if c["cap_t"] >= P["hold"] or f.flex.deg - c["f_zero"] > 3000:
                c["v_hold"] = statistics.median(c["hold"]) if len(c["hold"]) >= 10 else c["v"]
                c["holds"].append(c["v_hold"])
                go("flex_release", f"{tag}: 천천히 푸는 중")
        elif ph == "flex_release":
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            fN = c["T"]
            c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
            if c["T"] <= 0:
                self.msg = f"{tag}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤 폄"
            if c["rest_t"] >= P["rest"]:
                c["vhist"].clear()
                c.update(T=0.0, cap_t=0.0, rest_t=0.0, open_t=0.0, lead_x=0.0, v_ext0=c["v"], f_ext0=f.flex.deg - c["f_zero"])
                go("ext")
        elif ph == "ext":
            self.msg = f"{tag}: 펴는 중 — 힘 빼고 가만히"
            c["T"] = min(P["t_ext"], c["T"] + P["rate"] * dt)
            eN = c["T"]
            rom = max(20.0, c["v_hold"] - c["v_open"])
            above = f.flex.deg - c["f_zero"]
            left = min(1.0, max(0.0, (c["v"] - c["v_open"]) / max(15.0, c["v_ext0"] - c["v_open"])))
            floor_f = max(-40.0, c["f_ext0"] * left - P["pay_lead"] - c["lead_x"])
            c["vhist"].append((c["t"], c["v"]))
            while len(c["vhist"]) > 2 and c["t"] - c["vhist"][0][0] > 0.4:
                c["vhist"].popleft()
            moving = (c["vhist"][0][1] - c["v"]) >= 2.0
            still_bent = (c["v"] - c["v_open"]) > 0.12 * rom
            if still_bent and not moving and c["T"] >= 2.0:          # EXT 가 2 N 넘게 당기는데 멈춰 있으면 FLEX 를 조금씩 더 풀어 줌
                c["lead_x"] = min(700.0, c["lead_x"] + 150.0 * dt)
            if P["pay_flex"] > 0 and still_bent and c["T"] >= 0.5 and above > floor_f:
                fN = -P["pay_flex"]
            opened = est.ok and (est.raw_deg - c["v_open"]) <= 0.12 * rom
            c["open_t"] = c["open_t"] + dt if opened else 0.0
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_ext"] else 0.0
            if (c["open_t"] >= 0.5 and c["t"] > 1.5) or (c["cap_t"] >= P["hold"] and not moving) or c["cap_t"] >= 15.0:
                go("ext_release", f"{tag}: 천천히 푸는 중")
        elif ph == "ext_release":
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            eN = c["T"]
            c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
            if c["T"] <= 0:
                self.msg = f"{tag}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 쉼"
                if f.flex.deg - c["f_zero"] > 40.0:                 # 쉬는 동안 두 스풀을 편 자세 위치로 되돌림
                    fN = -max(P["pay_flex"], 0.35)
                if f.ext.deg - c["e_zero"] > 40.0:
                    eN = -0.35
            if c["rest_t"] >= P["rest"]:
                rom = max(20.0, c["v_hold"] - c["v_open"])
                c["table"].append((c["cyc"], c["v_open"], c["v_hold"], c["v"], 100.0 * (c["v"] - c["v_open"]) / rom))
                go("next")
        f.flex.target_N, f.ext.target_N = fN, eN
        # 지도에 쓰는 기록: 굽히는 동안 = 굽힘 지도.  FLEX 를 푸는 동안(장갑 탄성으로 펴짐) + EXT 로 펴는 동안 = 폄 지도
        # (EXT 가 당기는 구간은 EXT 가 팽팽해진 뒤만: 1 N 넘게 당기고 스풀이 헛돌지 않을 때. 늘어진 EXT 를 감는 동안은 손가락 위치와 무관)
        slack_wind = ph == "ext" and (c["T"] < 1.0 or abs(f.ext.vel) > 300.0)
        if ph in ("flex", "flex_release", "ext") and est.ok and c["cyc"] > int(P["warmup"]) and not slack_wind:
            c["rows"].append(({"flex": "flex", "flex_release": "rel", "ext": "ext"}[ph], est.raw_deg, f.flex.deg, f.ext.deg))
        self.write([self.t, ph, c["cyc"], c["T"], fN, eN, f.flex.deg, f.ext.deg, f.flex.vel, f.ext.vel, est.raw_deg if est.raw_deg == est.raw_deg else "", int(est.ok)])

    def finish_calib(self):
        c = self.cal
        u = c["u"]
        self.close_log()
        self.mode = "idle"
        lines = ["회 | 편 자세 | 최대 굽힘 | 폄 뒤 | 남은 굽힘"] + [f"{a:2d} | {b:6.0f}° | {d:7.0f}° | {e:4.0f}° | {g:4.0f}%" for a, b, d, e, g in c["table"]]
        rec = c["holds"][int(self.CP["warmup"]):]
        if len(c["rows"]) < 200 or not rec:
            c["result"] = "\n".join(lines + [f"실패: 기록 {len(c['rows'])}개 (비전 확인)"])
            self.msg = "캘리브레이션 실패 (기록 부족)"
            return
        m, why = build_map(c["rows"], c["v_open"], statistics.median(rec))
        if m is None:
            c["result"] = "\n".join(lines + ["실패: " + why])
            self.msg = "캘리브레이션 실패: " + why
            return
        m.update(glove=self.args.glove, finger=u.fid, hand=self.args.hand, params=dict(self.CP), sim=bool(self.args.sim))
        if not self.args.sim:
            os.makedirs(MAP_DIR, exist_ok=True)
            with open(map_path(self.args.glove, u.fid), "w", encoding="utf-8") as fp:
                json.dump(m, fp, indent=1, ensure_ascii=False)
        u.map = m
        gap_f = statistics.median(a - b for a, b in zip(m["flex_F"], m["ext_F"]))
        gap_e = statistics.median(b - a for a, b in zip(m["flex_E"], m["ext_E"]))
        lines += [f"굽힘 범위 {m['q_zero_deg']:.0f} ~ {m['q_zero_deg'] + m['q_full_deg']:.0f}°",
                  f"FLEX: 굽힐 때 {m['flex_F'][0]:.0f} → {m['flex_F'][-1]:.0f}°,  펼 때 {m['ext_F'][0]:.0f} → {m['ext_F'][-1]:.0f}°   (차이 중앙값 {gap_f:.0f}°)",
                  f"EXT : 굽힐 때 {m['flex_E'][0]:.0f} → {m['flex_E'][-1]:.0f}°,  펼 때 {m['ext_E'][0]:.0f} → {m['ext_E'][-1]:.0f}°   (차이 중앙값 {gap_e:.0f}°)",
                  f"폄 지도의 EXT: 21 구간 중 {m['ext_E_measured']} 구간이 실제 기록 (나머지는 굽힘 지도에서 옮겨 채움)",
                  "저장: " + (map_path(self.args.glove, u.fid) if not self.args.sim else "(--sim 은 저장하지 않음)")]
        c["result"] = "\n".join(lines)
        self.msg = f"{NAMES[u.fid]} 캘리브레이션 끝"

    def close(self):
        self.stop()
        self.rig.running = False
        self.th.join(timeout=2.0)
        self.rig.close()


# ═══════════════════════════════════════════════════════ 비전 같이 켜기
def vision_alive(rx, wait=1.2):
    t0 = time.time()
    while time.time() - t0 < wait:
        cur = getattr(rx, "latest", None)
        if cur is not None and time.time() - cur[1] < 1.0:
            return True
        time.sleep(0.1)
    return False


def launch_vision(extra):
    if not os.path.isfile(VISION_PY):
        print("비전용 파이썬이 없음:", VISION_PY)
        return False
    args = list(extra)
    if "--back-color" not in args and "--back-colors" not in args:
        args = ["--back-color", "red"] + args
    print("비전 실행:", VISION_SCRIPT, " ".join(args))
    subprocess.Popen([VISION_PY, VISION_SCRIPT] + args, cwd=OLD, creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0))
    return True


# ═══════════════════════════════════════════════════════ 화면
def run_ui(core, args):
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title(f"텐던 장갑 v2 — {args.glove} / {args.hand}" + ("   [가상 손가락]" if args.sim else "") + "     (Space/Esc = 비상정지)")
    root.geometry("1040x760")
    font, mono = ("맑은 고딕", 10), ("Consolas", 10)
    top = ttk.Frame(root, padding=6)
    top.pack(fill="x")
    status = tk.StringVar()
    tk.Label(top, textvariable=status, font=("맑은 고딕", 12, "bold"), anchor="w").pack(side="left", fill="x", expand=True)
    info = tk.StringVar()
    tk.Label(top, textvariable=info, font=mono).pack(side="right")
    bar = ttk.Frame(root, padding=(6, 0))
    bar.pack(fill="x")

    def estop(_=None):
        core.rig.stop("사용자")
        core.stop("비상정지")

    def clear():
        with core.rig.lock:
            core.rig.estop, core.rig.estop_msg = False, ""
            core.msg = "대기"
    tk.Button(bar, text="비상정지 (Space)", bg="#c62828", fg="white", font=font, command=estop).pack(side="left")
    ttk.Button(bar, text="정지 해제", command=clear).pack(side="left", padx=6)
    ttk.Button(bar, text="비전 켜기", command=lambda: launch_vision(args.vision_args)).pack(side="left")
    root.bind("<space>", estop)
    root.bind("<Escape>", estop)
    nb = ttk.Notebook(root)
    nb.pack(fill="both", expand=True, padx=6, pady=6)

    def param_grid(parent, spec, store):
        vars_ = {}
        for i, (k, v, desc) in enumerate(spec):
            ttk.Label(parent, text=desc, font=font).grid(row=i, column=0, sticky="w", padx=4, pady=1)
            var = tk.StringVar(value=str(v))
            ent = ttk.Entry(parent, textvariable=var, width=8)
            ent.grid(row=i, column=1, padx=4)
            vars_[k] = var

        def apply():
            with core.rig.lock:
                for k, var in vars_.items():
                    try:
                        store[k] = float(var.get())
                    except ValueError:
                        var.set(str(store[k]))
                if store is core.RP:
                    core.note_params()
        return apply, vars_

    # ── 탭 1: 캘리브레이션 ──
    t1 = ttk.Frame(nb, padding=6)
    nb.add(t1, text=" 1. 캘리브레이션 ")
    left = ttk.Frame(t1)
    left.pack(side="left", fill="y")
    sel = tk.StringVar(value=args.fingers[0])
    row = ttk.Frame(left)
    row.pack(anchor="w")
    for fid in args.fingers:
        ttk.Radiobutton(row, text=NAMES[fid], value=fid, variable=sel).pack(side="left", padx=4)
    pf = ttk.LabelFrame(left, text="설정", padding=4)
    pf.pack(anchor="w", pady=6)
    apply_cal, _ = param_grid(pf, CAL_PARAMS, core.CP)

    def do_cal():
        apply_cal()
        if core.rig.estop:
            return
        core.start_calib(sel.get())
    row = ttk.Frame(left)
    row.pack(anchor="w")
    ttk.Button(row, text="시작", command=do_cal).pack(side="left", padx=2)
    ttk.Button(row, text="중단", command=lambda: core.stop("중단")).pack(side="left", padx=2)
    res = tk.Text(left, width=62, height=11, font=("Consolas", 9))
    res.pack(anchor="w", pady=6)
    cv1 = tk.Canvas(t1, background="white", width=520, height=600)
    cv1.pack(side="left", fill="both", expand=True, padx=6)

    # ── 탭 2: 자유 움직임 ──
    t2 = ttk.Frame(nb, padding=6)
    nb.add(t2, text=" 2. 자유 움직임 ")
    left2 = ttk.Frame(t2)
    left2.pack(side="left", fill="y")
    chk = {fid: tk.BooleanVar(value=True) for fid in args.fingers}
    row = ttk.Frame(left2)
    row.pack(anchor="w")
    for fid in args.fingers:
        ttk.Checkbutton(row, text=NAMES[fid], variable=chk[fid]).pack(side="left", padx=4)
    pf2 = ttk.LabelFrame(left2, text="설정 (바꾼 뒤 '적용')", padding=4)
    pf2.pack(anchor="w", pady=6)
    apply_run, run_vars = param_grid(pf2, RUN_PARAMS, core.RP)

    def do_free(learn=False):
        apply_run()
        if core.rig.estop:
            return
        fids = [f for f in args.fingers if chk[f].get()]
        if args.sim:                                               # 가상 손가락: 0.25 Hz 로 스스로 굽혔다 폄
            for f in fids:
                core.set_human(f, lambda t: 0.0 if t < 4 else 0.45 + 0.4 * math.sin(2 * math.pi * 0.25 * (t - 4) - math.pi / 2))
        core.start_free(fids, learn)
    row = ttk.Frame(left2)
    row.pack(anchor="w")
    ttk.Button(row, text="① 자유 지도 만들기", command=lambda: do_free(True)).pack(side="left", padx=2)
    ttk.Button(row, text="② 0점 잡고 시작", command=do_free).pack(side="left", padx=2)
    ttk.Button(row, text="적용", command=apply_run).pack(side="left", padx=2)
    ttk.Button(row, text="정지", command=lambda: core.stop("정지")).pack(side="left", padx=2)
    # 방향키로 조절: ←/→ 로 값을 고르고, ↑ 는 25 % 올림, ↓ 는 20 % 내림. 바로 적용되고 *_params.csv 에 남는다.
    TUNE = [("t_take", "힘 상한", 0.2, T_TAKE_MAX), ("kp", "P", 0.001, 0.05), ("ki", "I", 0.0, 0.2), ("kd", "D", 0.0, 0.003), ("margin", "여유", 0.0, 400.0), ("po_ext", "EXT 풀기", 0.0, 0.6),
            ("k_vsd", "스프링 K", 0.0, 60.0), ("b_vsd", "댐퍼 B", 0.0, 5.0), ("q_p", "가상 환자 굽힘", 0.0, 1.0)]
    tune_i = [0]
    tune_txt = tk.StringVar()

    def tune_show():
        k, nm, _, _ = TUNE[tune_i[0]]
        tune_txt.set(f"방향키 조절:  ←/→ 고르기   ↑ 올림  ↓ 내림      지금: {nm} = {core.RP[k]:g}")

    def tune_sel(d):
        tune_i[0] = (tune_i[0] + d) % len(TUNE)
        tune_show()

    def tune_step(up):
        k, nm, lo, hi = TUNE[tune_i[0]]
        apply_run()
        v = core.RP[k]
        if k == "margin":
            v = v + (20.0 if up else -20.0)
        elif k == "po_ext":
            v = v + (0.05 if up else -0.05)
        elif k == "q_p":
            v = v + (0.1 if up else -0.1)
        elif k == "k_vsd":
            v = v + (1.0 if up else -1.0)
        elif k == "b_vsd":
            v = v + (0.05 if up else -0.05)
        else:
            v = (v * 1.25 if up else v * 0.8) if v > 0 else (0.002 if up else 0.0)
        v = float(f"{max(lo, min(hi, v)):.3g}")
        run_vars[k].set(str(v))
        apply_run()
        tune_show()
    root.bind("<Up>", lambda e: tune_step(True))
    root.bind("<Down>", lambda e: tune_step(False))
    root.bind("<Left>", lambda e: tune_sel(-1))
    root.bind("<Right>", lambda e: tune_sel(1))
    tk.Label(left2, textvariable=tune_txt, font=("맑은 고딕", 10, "bold"), fg="#1565c0").pack(anchor="w", pady=(8, 0))
    tune_show()
    ttk.Label(left2, text="① 자유 지도 만들기 (장갑을 다시 끼면 다시): 일정한 약한 힘으로 거두는 동안\n   편 자세부터 끝까지 천천히 서너 번 굽혔다 펴고 '정지' → 약한 힘으로 팽팽한 길이를 저장\n"
                          "② 자유 움직임: 두 텐던이 그 길이를 위치 PID 로 따라감. 닿으면 힘 0\n   굽히는 중 EXT 는 0 N, 펴는 중 FLEX 는 풀어 줌\n굽힘 = 굽힐 때 EXT 엔코더, 펼 때 비전",
              font=("맑은 고딕", 9), foreground="#555", justify="left").pack(anchor="w", pady=8)
    cv2 = tk.Canvas(t2, background="white", width=560, height=600)
    cv2.pack(side="left", fill="both", expand=True, padx=6)

    def hbar(cv, x, y, w, frac, col, label, txt):
        cv.create_text(x - 6, y, text=label, anchor="e", font=("맑은 고딕", 9))
        cv.create_rectangle(x, y - 8, x + w, y + 8, outline="#ccc", fill="#f3f5f7")
        if frac == frac:
            cv.create_rectangle(x, y - 8, x + w * max(0.0, min(1.0, frac)), y + 8, outline="", fill=col)
        cv.create_text(x + w + 6, y, text=txt, anchor="w", font=("Consolas", 9))

    def draw_map(cv, m, x0, y0, w, h, live=None, rows=None):
        """왼쪽 FLEX, 오른쪽 EXT. 가로 = 굽힘 q, 세로 = 스풀 각도. 진한 선 = 굽힐 때, 연한 선 = 펼 때."""
        for j, (ka, kb, name, col) in enumerate((("flex_F", "ext_F", "FLEX 스풀 [°]", "#2e7d32"), ("flex_E", "ext_E", "EXT 스풀 [°]", "#c62828"))):
            xa, wa = x0 + j * (w / 2 + 10), w / 2 - 20
            cv.create_rectangle(xa, y0, xa + wa, y0 + h, outline="#bbb")
            cv.create_text(xa + 4, y0 - 10, text=name + "   진한 선 = 굽힐 때, 점선 = 펼 때", anchor="w", font=("맑은 고딕", 9), fill=col)
            vals = (list(m[ka]) + list(m[kb])) if m else []
            if rows:
                vals += [r[2 + j] for r in rows]
            if live:
                vals.append(live[1 + j])
            if not vals:
                continue
            lo, hi = min(vals), max(vals)
            hi = hi if hi - lo > 50 else lo + 50
            X = lambda q: xa + wa * max(-0.05, min(1.1, q)) / 1.15 + wa * 0.05 / 1.15      # noqa: E731
            Y = lambda v: y0 + h - h * (v - lo) / (hi - lo)                                # noqa: E731
            cv.create_text(xa + 3, y0 + 8, text=f"{hi:.0f}", anchor="w", font=("Consolas", 8))
            cv.create_text(xa + 3, y0 + h - 8, text=f"{lo:.0f}", anchor="w", font=("Consolas", 8))
            if rows:
                for r in rows:
                    cv.create_rectangle(X(r[1]) - 1, Y(r[2 + j]) - 1, X(r[1]) + 1, Y(r[2 + j]) + 1, outline="", fill="#999" if r[0] == "flex" else "#dbb")
            if m:
                for k, dash, wd in ((ka, None, 3), (kb, (4, 3), 2)):
                    pts = [c for q, v in zip(QS, m[k]) for c in (X(q), Y(v))]
                    cv.create_line(*pts, fill=col, width=wd, dash=dash)
            if live and live[0] == live[0]:
                cv.create_oval(X(live[0]) - 5, Y(live[1 + j]) - 5, X(live[0]) + 5, Y(live[1 + j]) + 5, outline="#111", width=2)

    last_result = [None]

    def tick():
        rig = core.rig
        status.set(("정지: " + rig.estop_msg) if rig.estop else core.msg)
        rx = rig.rx
        info.set(f"제어 {rig.hz:4.0f} Hz   비전 {getattr(rx, 'hz', 0):4.0f} Hz")
        cur = nb.index(nb.select())
        if cur == 0:
            cv1.delete("all")
            u = core.units[sel.get()]
            c = core.cal if (core.cal and core.cal["u"] is u) else None
            deg = u.f.est.raw_deg
            hbar(cv1, 110, 20, 300, deg / 200.0, "#1565c0", "비전 굽힘", f"{deg:.0f}°" + ("" if u.f.est.ok else f"  [{u.f.est.why}]"))
            hbar(cv1, 110, 44, 300, abs(u.f.flex.deg) / 1500.0, "#2e7d32", "FLEX 스풀", f"{u.f.flex.deg:.0f}°  {u.f.flex.applied_N:+.2f} N")
            hbar(cv1, 110, 68, 300, abs(u.f.ext.deg) / 1500.0, "#c62828", "EXT 스풀", f"{u.f.ext.deg:.0f}°  {u.f.ext.applied_N:+.2f} N")
            rows = None
            live = None
            if c and core.mode == "calib" and c["rows"]:
                vo, full = c["v_open"], max(20.0, (c["v_hold"] or 0) - c["v_open"]) if c["holds"] else 150.0
                step_ = max(1, len(c["rows"]) // 400)
                rows = [(p, (v - vo) / full, f_, e_) for p, v, f_, e_ in c["rows"][::step_]]
                live = ((deg - vo) / full, u.f.flex.deg, u.f.ext.deg)
            elif u.map and deg == deg:
                live = ((deg - u.map["q_zero_deg"]) / u.map["q_full_deg"], u.f.flex.deg, u.f.ext.deg) if core.mode == "free" else None
            draw_map(cv1, None if (c and core.mode == "calib") else u.map, 20, 120, 500, 430, live, rows)
            cv1.create_text(20, 570, anchor="w", font=("맑은 고딕", 9), fill="#555",
                            text="가로 = 굽힘 (0 편 자세 ~ 1 끝까지 굽힘).  회색 점 = 굽히는 동안의 기록, 연한 점 = 펴는 동안의 기록" if rows else
                            ("지도 없음 → '시작'" if not u.map else f"지도: {u.map.get('date', '')}   굽힘 범위 {u.map['q_full_deg']:.0f}°"))
            if c and c["result"] != last_result[0]:
                last_result[0] = c["result"]
                res.delete("1.0", "end")
                res.insert("end", c["result"])
        else:
            cv2.delete("all")
            y = 24
            for fid in args.fingers:
                u = core.units[fid]
                on = core.mode in ("free", "zero", "pre") and u in core.active
                cv2.create_text(10, y, anchor="w", font=("맑은 고딕", 11, "bold"),
                                text=f"{NAMES[fid]}   " + ("지도 없음" if not u.map else (({"flex": "굽히는 중", "ext": "펴는 중", "idle": "멈춤"}[u.dir]) if on and core.mode == "free" else "—")),
                                fill={"flex": "#2e7d32", "ext": "#c62828"}.get(u.dir, "#333") if on else "#999")
                y += 24
                if u.map:
                    qv = (u.f.est.raw_deg - u.map["q_zero_deg"]) / u.map["q_full_deg"]
                    hbar(cv2, 150, y, 280, u.q if on else float("nan"), "#6a1b9a", "굽힘 (엔코더)", f"{u.q:5.2f}   엔코더 비중 {u.w:.1f}   스프링 {u.fv:+.1f} N" if on else "")
                    hbar(cv2, 150, y + 22, 280, qv, "#1565c0", "굽힘 (비전)", f"{qv:5.2f}" + ("" if u.f.est.ok else "  [비전 없음]"))
                    for k, (m_, nm, col) in enumerate(((u.f.flex, "FLEX", "#2e7d32"), (u.f.ext, "EXT", "#c62828"))):
                        tg = u.tgt[k]
                        hbar(cv2, 150, y + 44 + 22 * k, 280, abs(m_.applied_N) / 1.0, col if m_.applied_N >= 0 else "#888", f"{nm} 지령",
                             f"{m_.applied_N:+.2f} N   {m_.deg:6.0f}°" + (f" → 목표 {tg:6.0f}°" if tg == tg and on else ""))
                y += 100
            cv2.create_text(10, y + 6, anchor="w", font=("맑은 고딕", 9), fill="#555",
                            text="지령 막대: 색 = 감는 힘, 회색 = 푸는 힘 (1 N 이 가득).  기록은 logs 폴더에 저장됩니다.")
        root.after(60, tick)

    def on_close():
        core.close()
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", on_close)
    if args.ui_test:                                               # 화면 점검용 (--sim): 자유 움직임 → 캘리브레이션 → 닫기
        root.after(1000, lambda: (nb.select(1), do_free()))
        root.after(int(args.ui_test * 500), lambda: (nb.select(0), core.CP.update(rate=3.0, rest=0.5, hold=0.5), core.start_calib(sel.get())))
        root.after(int(args.ui_test * 1000), on_close)
    tick()
    root.mainloop()


def selftest(core, args):
    """--selftest (--sim 과 같이): 화면 없이 캘리브레이션 1회 + 자유 움직임 30초. 숫자만 출력."""
    import pandas as pd
    core.CP.update(rest=1.0, rate=1.0)
    for kv in args.set or []:
        k, v = kv.split("=")
        core.RP[k] = float(v)
    for fid in args.fingers:
        core.start_calib(fid)
        while core.mode == "calib" and not core.rig.estop:
            time.sleep(0.2)
        print(core.msg)
        print(core.cal["result"])
    if not args.no_learn:
        for fid in args.fingers:
            core.set_human(fid, lambda t: 0.0 if t < 4 else 0.5 + 0.5 * math.sin(2 * math.pi * 0.2 * (t - 4) - math.pi / 2))
        core.start_free(args.fingers, learn=True)
        t0 = time.time()
        while time.time() - t0 < 30 and not core.rig.estop:
            time.sleep(0.2)
        core.stop()
        print(core.msg)
    for hz in (0.25, 0.5, 1.0):
        for fid in args.fingers:
            core.set_human(fid, lambda t, hz=hz: 0.0 if t < 4 else 0.45 + 0.4 * math.sin(2 * math.pi * hz * (t - 4) - math.pi / 2))
        core.start_free(args.fingers)
        t0 = time.time()
        while time.time() - t0 < 24 and not core.rig.estop:
            time.sleep(0.2)
        path = core.log_path
        core.stop()
        d = pd.read_csv(path, encoding="utf-8-sig")
        d = d[d.t > 8]
        for u in core.active:
            k = u.key
            fl = d[f"{k}_dir"] == "flex"
            ex = d[f"{k}_dir"] == "ext"
            print(f"{hz:4.2f} Hz {k}: 굽힘 오차(엔코더−실제) RMS {((d[f'{k}_q'] - d[f'{k}_true_q']) ** 2).mean() ** 0.5:.3f},  "
                  f"방향 맞음 {100 * ((fl & (d[f'{k}_true_q'].diff() > 0)) | (ex & (d[f'{k}_true_q'].diff() < 0))).sum() / max(1, (d[f'{k}_true_q'].diff().abs() > 1e-4).sum()):.0f}%,  "
                  f"굽힐 때 EXT 저항 {d.loc[fl, f'{k}_true_ext_N'].mean():.2f} N,  펼 때 FLEX 저항 {d.loc[ex, f'{k}_true_flex_N'].mean():.2f} N,  "
                  f"늘어짐 중앙값 FLEX {d[f'{k}_slack_flex'].clip(lower=0).median():.0f}° / EXT {d[f'{k}_slack_ext'].clip(lower=0).median():.0f}°,  "
                  f"지령 평균 FLEX {d[f'{k}_flex_cmd'].clip(lower=0).mean():.2f} / EXT {d[f'{k}_ext_cmd'].clip(lower=0).mean():.2f} N,  "
                  f"늘어짐 95% FLEX {d[f'{k}_slack_flex'].clip(lower=0).quantile(0.95):.0f}° / EXT {d[f'{k}_slack_ext'].clip(lower=0).quantile(0.95):.0f}°")
    if core.rig.estop:
        print("정지:", core.rig.estop_msg)


def main():
    ap = argparse.ArgumentParser(description="텐던 장갑 v2: 캘리브레이션 + 자유 움직임")
    ap.add_argument("--glove", default="G2")
    ap.add_argument("--hand", default="H1")
    ap.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    ap.add_argument("--sim", action="store_true", help="하드웨어 없이 가상 손가락으로")
    ap.add_argument("--no-vision", action="store_true", help="비전 프로그램을 같이 켜지 않음")
    ap.add_argument("--vision-args", nargs=argparse.REMAINDER, default=["--band"], help="비전 프로그램에 넘길 인자 (기본 --band). 맨 뒤에 쓸 것")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--no-learn", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--set", nargs="*", help=argparse.SUPPRESS)
    ap.add_argument("--ui-test", type=float, default=0.0, help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.sim:                                                   # 가상 실행은 실제 지도·기록을 덮어쓰지 않게 따로 둔다
        global MAP_DIR, LOG_DIR
        MAP_DIR, LOG_DIR = os.path.join(HERE, "sim_out", "maps"), os.path.join(HERE, "sim_out", "logs")
    core = Core(args)
    if not args.sim and not args.no_vision and not vision_alive(core.rig.rx):
        launch_vision(args.vision_args)
    core.start()
    try:
        if args.selftest:
            selftest(core, args)
        else:
            run_ui(core, args)
    finally:
        core.close()


if __name__ == "__main__":
    main()
