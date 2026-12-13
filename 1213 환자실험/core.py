"""
core.py — 1213 통합 프로그램의 제어 부분 (화면 없음).  화면은 glove_app.py.

하는 일 (mode)
  jog      ① 동작 확인: 지도 없이 FLEX / EXT 를 정해진 힘까지 천천히 당겨 본다 (손으로 누르는 동안 / 자동 점검)
  calib    ② 캘리브레이션: 길이 지도(늘어짐 보상용, 손가락마다 하나) + 그 기록에서 '손가락이 움직이기 시작하는 장력'(데드존)을 같이 뽑는다
  dz       ② 데드존만 다시 재기 (1203 의 f2_ramp 와 같은 방법: 0.5 N/s 로 올리며 굽힘이 범위의 5 % 넘게 변하는 장력)
  zero→pre→free
           ③ 확인: 자유 움직임 (연결 없음). 스풀이 지도를 얼마나 따라가는지 (오차 = 지도 각도 − 실제 각도, RMSE)
           ④ 양방향: 같은 자유 움직임 위에 스프링-댐퍼 힘을 더한다
                두 장갑 :  F_환자 = K (q_치료사 − q_환자) + B (q̇_치료사 − q̇_환자),   F_치료사 = −(같은 식)
                가상 상대:  F = K (q_목표 − q) + B (q̇_목표 − q̇)
                데드존 보상(켰을 때): 당기는 텐던에  비율 × tanh(|F| / 0.4) × w × T_dz  를 더한다 (w: 손가락이 F 반대로 움직이는 중이면 0)
  release  정지할 때 걸려 있던 힘을 3 N/s 로 내린다 (한 번에 0 으로 놓으면 늘어났던 텐던이 스풀을 되감아 과속 정지가 났었다: 12/08 11:26)

지도는 하나 (2026-12-13 사용자 지시: 굽힘용/폄용/자유 지도로 나누지 않는다)  → 아래 one_map()
  텐던마다 곡선 하나: F[q] = FLEX 스풀 각도, E[q] = EXT 스풀 각도 (q = 굽힘 0~1). 굽힐 때도 펼 때도 같은 곡선을 위치제어로 따라간다 (힘은 데드존보다 작게).
  캘리브레이션에서는 '세게 당기지 않은 쪽 텐던'의 기록으로 만든다 (FLEX = 펴는 동안, EXT = 굽히는 동안).
    세게 당긴 쪽의 기록은 텐던·장갑이 늘어난 몫이 들어 있어 약한 힘으로는 그 위치까지 감을 수 없다 → 지도에 쓰지 않는다.
  '지도 다듬기'(직접 굽혔다 펴는 동안 약한 힘으로 거둠)를 하면 같은 지도를 그 기록으로 바꾼다. EXT 는 굽힐 때/펼 때 기록의 가운데.

그대로 불러 쓰는 것 (고치지 않음)
  1207 비전모터통합v2/glove_v2.py : 손가락 하나의 자유 움직임 제어(Unit), 지도 만들기(build_map, learn_free), 설정 기본값
  1129 비전모터통합/bilateral_sd.py, motor_glove_cal.py, vision_link.py : 모터·엔코더 입출력, 비전 수신, 가상 손가락

상태: 2026-12-13 작성. 가상 손가락(--sim)과, 실제 카메라의 '비전만 확인'(--no-motor)에서만 돌려 봤다. 실제 모터에서는 아직 돌려 보지 않았다.
"""
import argparse
import collections
import csv
import json
import math
import os
import statistics
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OLD = os.path.join(ROOT, "1129 비전모터통합")
V2 = os.path.join(ROOT, "1207 비전모터통합v2")
for _p in (OLD, V2):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import bilateral_sd as sd          # noqa: E402
import glove_v2 as g2              # noqa: E402
from vision_link import JOINTS     # noqa: E402

NAMES = g2.NAMES                   # {"T": "엄지", "I": "검지", "M": "중지"}
QS = g2.QS
NAN = float("nan")
MAP_FALLBACK = os.path.join(V2, "maps")          # 이 폴더에 지도가 없으면 12/07 지도를 읽기만 한다 (저장은 늘 이 폴더에)

# 손가락이 움직이기 시작하는 장력 [N] (FLEX, EXT) 의 기본값. 2026-12-08 장갑 G2 에서 잰 값 (검지 3회 평균, 중지 1회, 엄지는 2.7~5.0 으로 흩어짐).
# 사람·착용 상태마다 다르므로 ② 캘리브레이션에서 다시 재서 maps/deadzone.json 에 저장한 값을 쓴다.
DZ_DEFAULT = {"T": (3.3, 2.3), "I": (2.2, 1.5), "M": (3.0, 1.6)}
DZ_DQ = 0.05                       # 굽힘이 범위의 5 % 넘게 변하고 다시 돌아오지 않는 첫 장력 (f2_ramp 의 기준과 같음. 검지 136.6° 범위에서 6.8°)
DZ_LIMIT = (0.3, 7.0)              # 이 밖의 값은 잘못 잰 것으로 보고 쓰지 않는다
F_ENG, QD_LEAD = 0.4, 0.15         # 데드존 보상: |F| 가 0.4 N 이면 76 % 가 들어감 / 손가락이 F 반대로 이보다 빨리 움직이면 보상 0  (bilateral_vsd 와 같은 값)

JOG_TMAX = 6.0                     # N    ① 동작 확인에서 당기는 힘의 한계
JOG_UP, JOG_DOWN = 1.5, 3.0        # N/s  올리는 / 내리는 빠르기
PAY_N, PAY_SPEED = 0.9, 600.0      # FLEX 스풀을 편 자세 자리까지 풀어 주는 힘 [N], 푸는 속도 상한 [°/s]  (f2_ramp 와 같은 값)
REL_RATE = 3.0                     # N/s  정지할 때 힘을 내리는 빠르기 (f2_ramp 에서 과속 없이 쓴 값)
T_CAL = g2.T_CAL                   # 0.8 N  늘어짐만 감는 힘
SPOOL_LIMIT = 4000.0               # °    스풀이 이보다 많이 돌면 정지

# 양방향 연결 설정 (화면의 슬라이더가 바꾼다)
LINK_DEFAULT = dict(K=5.0, B=0.3, f_max=5.0, dz_on=0, dz_gain=0.7, two_way=1, on=1,
                    q_p=0.5, auto=0, auto_lo=0.15, auto_hi=0.75, auto_period=6.0)
K_MAX, B_MAX = 30.0, 3.0

# 기록 (화면 그래프용, 초당 25 개): 아래 순서의 튜플
H_T, H_Q, H_TGT, H_F, H_QV, H_FDEG, H_EDEG, H_FMAP, H_EMAP, H_FN, H_EN = range(11)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def ramp(x, target, up, down):
    return min(target, x + up) if target > x else max(target, x - down)


def onset(rows, sgn):
    """rows: [(장력 T, 굽힘 q)] (장력을 올리는 동안).  굽힘이 처음 자세에서 DZ_DQ 넘게 변한 뒤 다시 돌아오지 않는 첫 장력 [N]. 못 구하면 None.
    1203 의 contact_force.ramp_report 와 같은 계산: 굽힘은 25 표본 중앙값, 처음 자세 = 장력 0.2~1.0 N 사이의 중앙값.
    (1213 추가) 손가락이 끝내 2 × DZ_DQ (범위의 10 %) 도 움직이지 않았으면 재지 못한 것으로 본다
    → 이미 다 펴진 손가락을 EXT 로 당겼을 때 비전 잡음이 5 % 선을 스치는 것을 데드존으로 잘못 읽지 않게."""
    if len(rows) < 50:
        return None
    T = [r[0] for r in rows]
    q = [r[1] for r in rows]
    q = [statistics.median(q[max(0, i - 12):i + 13]) for i in range(len(q))]
    n_up = T.index(max(T)) + 1
    T, q = T[:n_up], q[:n_up]
    base = [b for a, b in zip(T, q) if 0.2 <= a <= 1.0]
    if len(base) < 10:
        return None
    q0 = statistics.median(base)
    if max(sgn * (x - q0) for x in q) < 2 * DZ_DQ:
        return None                                          # 거의 안 움직임 (이미 끝까지 가 있는 손가락 등)
    below = [i for i in range(len(q)) if sgn * (q[i] - q0) <= DZ_DQ]
    j = below[-1] + 1 if below else 0
    if j >= len(T):
        return None                                          # 끝까지 5 % 를 넘지 못함
    return T[j] if DZ_LIMIT[0] <= T[j] <= DZ_LIMIT[1] else None


def _mono(arr, up):
    """FLEX 는 굽힐수록 감기고(up), EXT 는 굽힐수록 풀린다 → 그 방향으로만 변하게 다듬는다."""
    a = list(arr)
    if up:
        for i in range(len(a) - 2, -1, -1):
            a[i] = min(a[i], a[i + 1])
    else:
        for i in range(1, len(a)):
            a[i] = min(a[i], a[i - 1])
    return [round(v, 1) for v in a]


def one_map(m, learned=None):
    """지도를 하나로: m["one"] = dict(F, E, src, date) 를 만들고 (없을 때), glove_v2 의 제어가 이 곡선만 따라가게 한다. m 을 고쳐서 돌려준다.
      src "calib"   : 캘리브레이션에서 세게 당기지 않은 쪽의 기록  (F = 펴는 동안의 FLEX, E = 굽히는 동안의 EXT)
      src "refined" : '지도 다듬기' 기록 (learned = g2.learn_free 결과).  F = 굽히는 동안 약한 힘으로 거둔 FLEX,
                      E = 굽힐 때(끌려 나감)와 펼 때(거둠) EXT 기록의 가운데.  gap_E = 그 둘의 차이(중앙값, 참고용)
      (12/07 형식의 지도에 자유 지도가 들어 있으면 그것을 다듬은 지도로 읽는다)
    glove_v2.Unit 은 m["free"] 가 있으면 그 곡선을 위치제어로 따라간다 → 같은 곡선을 굽힐 때용·펼 때용 자리에 모두 넣는다.
    m["ext_F"], m["flex_E"] (캘리브레이션 기록)는 0점을 맞출 때의 기준으로만 남긴다 (12/07 과 같은 0점 → 다듬은 지도와 스풀 각도의 기준이 이어진다)."""
    if m is None:
        return None
    src = learned or (m.get("free") if "one" not in m else None)
    if src:
        gap = statistics.median(a - b for a, b in zip(src["E_ext"], src["E_flex"]))
        m["one"] = dict(F=_mono(src["F"], True), E=_mono([(a + b) / 2 for a, b in zip(src["E_flex"], src["E_ext"])], False),
                        src="refined", date=src.get("date", ""), gap_E=round(gap, 1), t_take=src.get("t_take"))
    elif "one" not in m:
        m["one"] = dict(F=list(m["ext_F"]), E=list(m["flex_E"]), src="calib", date=m.get("date", ""))
    o = m["one"]
    m["free"] = dict(F=o["F"], E_flex=o["E"], E_ext=o["E"], date=o.get("date", ""), t_take=o.get("t_take"))
    return m


class Unit(g2.Unit):
    """손가락 하나 (glove_v2 의 Unit 에 장갑·손·역할·데드존·연결 힘을 더한 것)."""

    def __init__(self, f, fid, key, glove, hand):
        self.glove, self.hand = glove, hand
        self.role = ""                                        # "치료사" | "환자" | ""
        self.dz = list(DZ_DEFAULT[fid])                       # [FLEX, EXT] 움직이기 시작하는 장력 [N]
        self.dz_src = "기본값 (12/08 G2)"
        self.hist = collections.deque(maxlen=450)             # 18 초 (25 개/초)
        self.stat = dict(n=0, sF=0.0, sE=0.0, bF=0.0, bE=0.0)
        self.map_from = ""
        super().__init__(f, fid, key)

    @property
    def label(self):
        return f"{self.glove} {NAMES[self.fid]}"

    def reset(self):
        super().reset()
        self.link = None                                      # (상대 굽힘, 상대 굽힘 속도) 또는 None
        self.F_k = 0.0                                        # 스프링-댐퍼 힘 [N] (+ 굽힘 쪽)
        self.F_dz = 0.0                                       # 그 위에 더한 데드존 보상 [N]
        self.map_now = [NAN, NAN]                             # 지금 굽힘에서 지도가 말하는 스풀 각도 (FLEX, EXT)

    def qv_now(self):
        """비전만으로 본 굽힘 (0 = 편 자세, 1 = 끝까지). 지도가 없거나 비전이 없으면 nan."""
        m = self.map
        if not m or not self.vok:
            return NAN
        return (self.vis.deg - m["q_zero_deg"]) / m["q_full_deg"]

    def map_angles(self):
        """지금 굽힘 q 에서 지도가 말하는 (FLEX, EXT) 스풀 각도."""
        o = self.map["one"]
        return g2.interp(o["F"], self.q), g2.interp(o["E"], self.q)

    def control(self, P, L, dt, vis_ok, level=0.0):
        """자유 움직임(늘어짐 거두기)은 glove_v2 그대로. 그 위에 연결 힘(스프링-댐퍼 + 데드존 보상)을 당기는 쪽 텐던 하나에 더한다."""
        self._control(P, dt, vis_ok)
        for i in (0, 1):                                      # 지령 변화율 제한 (glove_v2 와 같음)
            c, o = self.cmd[i], self.out[i]
            c = min(c, o + g2.SLEW_UP * dt) if abs(c) > abs(o) else (max(c, o - g2.SLEW_DOWN * dt) if c < o else min(c, o + g2.SLEW_DOWN * dt))
            self.out[i] = self.cmd[i] = c
        F = Fk = add = 0.0
        if self.link is not None and level > 0.0 and not self.learn:
            q_o, qd_o = self.link
            dq = q_o - self.q
            dq = 0.0 if abs(dq) <= g2.VSD_DB else dq - math.copysign(g2.VSD_DB, dq)      # 굽힘 차이 0.02 안쪽은 힘 0
            lim = min(g2.VSD_FMAX, L["f_max"])
            Fk = clamp(level * (L["K"] * dq + L["B"] * (qd_o - self.qd)), -lim, lim)
            if L["dz_on"] and Fk != 0.0:
                w = clamp(1.0 + math.copysign(1.0, Fk) * self.qd / QD_LEAD, 0.0, 1.0)
                add = clamp(L["dz_gain"], 0.0, 1.0) * math.tanh(abs(Fk) / F_ENG) * w * self.dz[0 if Fk > 0 else 1]
                add = min(add, lim - abs(Fk))
            F = math.copysign(abs(Fk) + add, Fk)
        self.F_k, self.F_dz = Fk, math.copysign(add, Fk) if add else 0.0
        self.fv += clamp(F - self.fv, -g2.VSD_SLEW * dt, g2.VSD_SLEW * dt)
        self.apply()
        for i in (0, 1):
            self.quiet[i] = self.quiet[i] + dt if self.total(i) < 0.1 else 0.0


class Core:
    """제어 스레드.  mode: idle | jog | calib | dz | zero | pre | free | release"""

    def __init__(self, cfg):
        """cfg: sim(bool), no_motor(bool), gloves [(장갑, 비전 손)], fingers ["T","I","M"], patient(환자 장갑 이름 또는 ""), no_log(bool)"""
        self.cfg = cfg
        self.sim = bool(cfg.sim)
        base = os.path.join(HERE, "sim_out") if self.sim else HERE          # 가상 실행은 실제 지도·기록을 건드리지 않는다
        self.map_dir, self.log_dir = os.path.join(base, "maps"), os.path.join(base, "logs")
        if len({h for _, h in cfg.gloves}) != len(cfg.gloves) or len({g for g, _ in cfg.gloves}) != len(cfg.gloves):
            raise ValueError("장갑마다 서로 다른 비전 손(H1/H2)을 골라야 합니다")
        if self.sim and not hasattr(sd.SimRig, "FRICS"):
            import bilateral_vsd
            bilateral_vsd.install_sim(sd)
        a = argparse.Namespace(sim=self.sim, finger=cfg.fingers[0])
        self.no_motor = bool(getattr(cfg, "no_motor", False)) and not self.sim
        load_hw = sd.load_hw
        if self.no_motor:                                     # 비전만 확인: 모터 장치(DAQ)를 열지 않는다. 비전 수신은 실제 그대로.
            def _no_daq():
                hw = load_hw()
                hw.DAQ_AVAILABLE = False
                return hw
            sd.load_hw = _no_daq
        try:
            self.rig = sd.Rig(a, list(cfg.gloves), fingers=list(cfg.fingers))
        finally:
            sd.load_hw = load_hw
        self.rig.multi = True                                 # 이름을 늘 '장갑_손가락' 으로 (손가락이 하나여도)
        self.units = {}
        flat = dict(q=[0.0, 1.0], flex_deg=[0.0, 1.0], ext_deg=[0.0, -1.0], q_full_deg=1.0)
        dz_all = self.load_dz()
        for glove, hand in cfg.gloves:
            for fid in cfg.fingers:
                f = self.rig.add_finger(glove, hand, flat, (lambda t: None) if self.sim else None, fid)
                u = Unit(f, fid, f"{glove}_{fid}", glove, hand)
                if len(cfg.gloves) > 1:
                    u.role = "환자" if glove == cfg.patient else "치료사"
                u.map, u.map_from = self.load_map(glove, fid)
                d = dz_all.get(u.key)
                if d:
                    u.dz, u.dz_src = [float(d["flex"]), float(d["ext"])], d.get("src", "")
                self.units[u.key] = u
        self.rig.safety = self.safety
        self.mode, self.msg, self.t = "idle", "대기", 0.0
        self.clock = 0.0
        self.CP = {k: v for k, v, _ in g2.CAL_PARAMS}
        self.RP = {k: v for k, v, _ in g2.RUN_PARAMS}
        self.RP["use_free"] = 1                               # 늘 '하나의 지도'(m["free"] 자리에 넣어 둔 것)를 따라간다
        self.LP = dict(LINK_DEFAULT)
        self.active, self.learn, self.learn_rows = [], False, {}
        self.link, self.pairs, self.level, self.vis_bad = None, [], 0.0, 0.0
        self.qp, self.qpd = NAN, 0.0
        self.cal, self.cal_queue, self.cal_result = None, [], ""
        self.report = ""                                      # 마지막 캘리브레이션 / 데드존 / 지도 다듬기 결과 (화면의 결과 칸)
        self.jog, self.jog_res = None, {}
        self.dzs, self.dz_result = None, ""
        self.rel, self.rel_msg = [], ""
        self.log_fp = self.log_w = None
        self.log_path = ""
        self._hist_t = 0.0
        self.th = threading.Thread(target=lambda: self.rig.loop(self.step), daemon=True)

    # ── 파일 ──
    def map_path(self, glove, fid):
        return os.path.join(self.map_dir, f"{glove}_{fid}.json")

    def load_map(self, glove, fid):
        """(지도, 어디서 읽었나).  이 폴더 → 없으면 1207 폴더(읽기만).  가상 실행은 가상 지도."""
        cands = [(self.map_path(glove, fid), "")]
        if not self.sim:
            cands.append((os.path.join(MAP_FALLBACK, f"{glove}_{fid}.json"), "1207 폴더의 지도"))
        for p, tag in cands:
            if os.path.isfile(p):
                try:
                    with open(p, "r", encoding="utf-8") as fp:
                        return one_map(json.load(fp)), tag
                except (OSError, ValueError) as e:
                    print("지도 읽기 실패:", p, e)
        return (one_map(g2.sim_map()), "가상 지도") if self.sim else (None, "")

    def save_map(self, u):
        os.makedirs(self.map_dir, exist_ok=True)
        with open(self.map_path(u.glove, u.fid), "w", encoding="utf-8") as fp:
            json.dump(u.map, fp, indent=1, ensure_ascii=False)
        u.map_from = ""

    def dz_path(self):
        return os.path.join(self.map_dir, "deadzone.json")

    def load_dz(self):
        try:
            with open(self.dz_path(), "r", encoding="utf-8") as fp:
                return json.load(fp)
        except (OSError, ValueError):
            return {}

    def save_dz(self, u, src):
        u.dz_src = src
        d = self.load_dz()
        d[u.key] = dict(flex=round(u.dz[0], 2), ext=round(u.dz[1], 2), src=src, date=time.strftime("%Y-%m-%d %H:%M:%S"))
        os.makedirs(self.map_dir, exist_ok=True)
        with open(self.dz_path(), "w", encoding="utf-8") as fp:
            json.dump(d, fp, indent=1, ensure_ascii=False)

    def set_dz(self, key, flex, ext):
        """화면에서 직접 고친 값."""
        with self.rig.lock:
            u = self.units[key]
            u.dz = [clamp(float(flex), 0.0, DZ_LIMIT[1]), clamp(float(ext), 0.0, DZ_LIMIT[1])]
            self.save_dz(u, "직접 입력")

    def open_log(self, name, header):
        self.close_log()
        if getattr(self.cfg, "no_log", False):
            return
        os.makedirs(self.log_dir, exist_ok=True)
        self.log_path = os.path.join(self.log_dir, time.strftime(f"%Y%m%d_%H%M%S_{name}.csv"))
        self.log_fp = open(self.log_path, "w", newline="", encoding="utf-8-sig")
        self.log_w = csv.writer(self.log_fp)
        self.log_w.writerow(header)

    def close_log(self):
        if self.log_fp:
            self.log_fp.close()
        self.log_fp = self.log_w = None

    def write(self, row):
        if self.log_w:
            self.log_w.writerow([f"{v:.4f}" if isinstance(v, float) else v for v in row])

    # ── 공통 ──
    def start(self):
        self.th.start()

    def safety(self):
        for u in self.units.values():
            for i, (m, n) in enumerate(((u.f.flex, "FLEX"), (u.f.ext, "EXT"))):
                if abs(m.vel) > g2.OVERSPEED:
                    return f"{u.label} {n} 스풀 과속 {abs(m.vel):.0f}°/s"
                # 스풀이 돈 양: 0점을 잡는 단계(캘리·자유 움직임)는 0점에서부터, 0점을 안 잡는 단계(동작 확인·데드존)는 시작한 자리에서부터
                if self.mode in ("calib", "pre", "free"):
                    travel = abs(m.deg)
                elif self.mode == "jog" and self.jog and u.key in self.jog["ref"]:
                    travel = abs(m.deg - self.jog["ref"][u.key][i])
                elif self.mode == "dz" and self.dzs and self.dzs["ref"] and u is self.dzs["units"][self.dzs["i"]]:
                    travel = abs(m.deg - self.dzs["ref"][i])
                else:
                    travel = 0.0
                if travel > SPOOL_LIMIT:
                    return f"{u.label} {n} 스풀이 너무 많이 돎 ({travel:.0f}°)"
        return None

    def set_human(self, key, fn):
        """(가상 손가락) 사람이 가려는 굽힘 fn(t). None 을 돌려주면 힘을 뺀 손."""
        if self.sim:
            u = self.units[key]
            r = self.rig.rigs[(u.hand, u.fid)]
            t0, q0 = r.t, r.q

            def human(t):
                # 가상 손이 지금 자세에서 새 움직임으로 순간이동하지 않게 처음 3 초는 이어 붙인다
                # (순간이동하면 줄이 한 번에 딸려 나가 '스풀 과속' 안전 정지가 걸린다 — 실제 손은 그렇게 못 움직인다)
                v = fn(t - t0)
                return v if v is None else q0 + (v - q0) * min(1.0, (t - t0) / 3.0)
            r.human = human

    def busy(self):
        return self.mode != "idle"

    def stop(self, msg="정지"):
        """걸려 있던 힘을 천천히 내린 뒤 대기로. (비상정지는 rig.stop → 즉시 0)"""
        with self.rig.lock:
            was = self.mode
            if was in ("idle", "release"):
                return
            if was == "free" and self.learn:
                msg = self.finish_learn()
            self.learn = False
            self.cal_queue = []
            self.close_log()
            self.level = 0.0
            for u in self.units.values():
                u.link = None
                u.fv = u.F_k = u.F_dz = 0.0
            self.rel = [[m, m.applied_N] for u in self.units.values() for m in (u.f.flex, u.f.ext) if abs(m.applied_N) > 0.02]
            self.rel_msg = msg
            self.mode, self.msg = ("release", msg + " (힘 내리는 중)") if self.rel else ("idle", msg)

    def halt(self, msg="대기"):
        """바로 대기로 (힘을 내리는 단계 없이). 비상정지와 '정지 해제' 가 쓴다 → 정지를 풀었을 때 하던 동작이 저절로 이어지지 않는다."""
        with self.rig.lock:
            self.learn = False
            self.cal_queue, self.rel = [], []
            self.close_log()
            self.level = 0.0
            for u in self.units.values():
                u.learn = False
                u.link = None
                u.fv = u.F_k = u.F_dz = 0.0
            self.mode, self.msg = "idle", msg

    def close(self):
        with self.rig.lock:
            self.close_log()
            self.mode = "idle"
        self.rig.running = False
        if self.th.is_alive():
            self.th.join(timeout=2.0)
        self.rig.close()

    # ── 비전 요약 (화면용) ──
    def vision_snapshot(self):
        """{"hz", "age", "has_mk", "hands": {"H1": {"seen", "back", "fingers": {"index": {"deg", "st": [...], "names": [...]}}}}}
        st: 0 = 보임, 1 = 잠깐 가려짐, 2 = 안 보임.  새 비전(vision_1213)이면 마커별, 기존 비전이면 관절별(est).
        손가락의 est = 각도가 추정값인가 (모터 쪽은 추정값을 쓰지 않는다), 손의 sign = 굽힘 방향을 알아냈는가 (새 비전만, 모르면 None)."""
        rx = self.rig.rx
        cur = getattr(rx, "latest", None)
        out = dict(hz=getattr(rx, "hz", 0.0), age=None, has_mk=False, hands={})
        if cur is None:
            return out
        msg = cur[0]
        out["age"] = time.time() - msg.get("t", cur[1])
        mk = msg.get("mk")
        out["has_mk"] = mk is not None
        for hn, fs in msg.get("hands", {}).items():
            hm = (mk or {}).get(hn)
            H = dict(seen=True, back=None, sign=None, fingers={})
            for fk, js in JOINTS.items():
                d = fs.get(fk)
                if d is None:
                    continue
                rel = [v for v in d.get("rel", []) if v is not None]
                tot = sum(rel) if len(rel) == len(js) else None
                if hm is not None:
                    names, stt = list(js) + ["끝"], list(hm.get(fk, []))
                else:
                    names = list(js)
                    stt = [2 if v is None else (1 if e else 0) for v, e in zip(d.get("rel", []), d.get("est", []))]
                if stt and all(v >= 2 for v in stt):
                    tot = None                                  # 마커가 하나도 안 보이면 남아 있던 옛 각도는 보여 주지 않는다
                H["fingers"][fk] = dict(deg=tot, st=stt, names=names, est=bool(any(d.get("est", []))))
            if hm is not None:
                H["seen"], H["back"], H["sign"] = bool(hm.get("seen", 1)), hm.get("back"), hm.get("sign")
            else:
                H["seen"] = any(s < 2 for f in H["fingers"].values() for s in f["st"]) if H["fingers"] else False
            out["hands"][hn] = H
        return out

    @staticmethod
    def vision_why(u):
        """이 손가락의 비전 값을 못 쓰는 이유 (화면용, 짧게). 쓸 수 있으면 ""."""
        e = u.f.est
        if e.ok:
            return ""
        w = getattr(e, "why", "") or ""
        for key, txt in (("안 켜져", "비전 꺼짐"), ("멈춤", "비전 멈춤"), ("가 없음", "비전에 이 손이 없음"), ("아직 없음", "손·마커가 안 보임"),
                         ("추정", "마커 가려짐 또는 굽힘 방향 학습 전"), ("범위", "값이 범위 밖")):
            if key in w:
                return txt
        return "비전 없음"

    # ═══════════════════════════════════════════════════ ① 동작 확인
    def start_jog(self, keys, act, T):
        """act: "flex" 굽히기 | "ext" 펴기 | "release" 힘 빼기 | "auto" 자동 점검"""
        with self.rig.lock:
            if self.rig.estop:
                return
            us = [self.units[k] for k in keys if k in self.units]
            if self.mode == "jog" and self.jog["act"] != "auto" and act != "auto":
                self.jog.update(act=act, T=clamp(T, 0.5, JOG_TMAX), t=0.0)          # 누르는 동안: 같은 손가락들에 계속
                self.msg = {"flex": "굽히는 중 (FLEX 당김)", "ext": "펴는 중 (EXT 당김)", "release": "힘 빼는 중"}[act]
                return
            if self.mode != "idle":
                self.msg = "먼저 '정지' 또는 '힘 빼기'"
                return
            if not us or act == "release":
                self.msg = "손가락을 고르세요" if not us else "대기"
                return
            self.jog = dict(units=us, act=act, T=clamp(T, 0.5, JOG_TMAX), t=0.0, i=0, ph="takeup", pt=0.0, Tc=0.0, hold=0.0, r={},
                            cur={u.key: [0.0, 0.0] for u in us}, ref={u.key: (u.f.flex.deg, u.f.ext.deg) for u in us},
                            boost={u.key: dict(boost=0.0) for u in us})
            if act == "auto":
                for u in us:
                    self.jog_res.pop(u.key, None)
            self.open_log("check", ["t", "unit", "act", "phase", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "vision_deg", "vision_ok"])
            self.mode, self.t = "jog", 0.0
            self.msg = "자동 점검 시작 — 힘 빼고 가만히" if act == "auto" else {"flex": "굽히는 중 (FLEX 당김)", "ext": "펴는 중 (EXT 당김)"}[act]

    def pay_flex(self, u, ref_deg, dt, st):
        """FLEX 스풀을 ref_deg 자리까지 풀어 주는 지령 (≤ 0).  FLEX 스풀은 0 N 으로 놓아도 그 자리에 남는다 → 안 풀면 EXT 가 FLEX 모터를 끌고 가야 한다.
        (f2_ramp 와 같은 규칙: 멈춰 있으면 힘을 조금씩 더하고(+0.6 N 까지), 풀리는 속도가 PAY_SPEED 에 가까워지면 줄인다)"""
        e = u.f.flex.deg - (ref_deg + 5.0)
        if e <= 0:
            st["boost"] = 0.0
            return 0.0
        v = max(0.0, -u.f.flex.vel)
        st["boost"] = min(0.6, st["boost"] + 0.6 * dt) if (v < 200.0 and e > 20.0) else max(0.0, st["boost"] - 2.0 * dt)
        return -(PAY_N * min(1.0, e / 60.0) + st["boost"]) * max(0.0, 1.0 - v / PAY_SPEED)

    def step_jog(self, dt):
        j = self.jog
        j["t"] += dt
        if j["act"] == "auto":
            return self.step_jog_auto(dt)
        busy = False
        for u in j["units"]:
            Tf, Te = j["cur"][u.key]
            rf = j["ref"][u.key][0]
            tf = j["T"] if j["act"] == "flex" else 0.0
            te = j["T"] if j["act"] == "ext" else 0.0
            if Te > 0.2:
                tf = min(tf, Tf)                               # 반대쪽을 먼저 내린 뒤에 올린다 (두 텐던이 같이 당기지 않게)
            if Tf > 0.2:
                te = min(te, Te)
            Tf, Te = ramp(Tf, tf, JOG_UP * dt, JOG_DOWN * dt), ramp(Te, te, JOG_UP * dt, JOG_DOWN * dt)
            j["cur"][u.key] = [Tf, Te]
            fN = Tf
            if Tf <= 0.0 and ((j["act"] == "ext" and Te >= 0.5) or j["act"] == "release"):
                fN = self.pay_flex(u, rf, dt, j["boost"][u.key])
            u.f.flex.target_N, u.f.ext.target_N = fN, Te
            busy = busy or Tf > 0 or Te > 0 or (fN < 0 and u.f.flex.deg > rf + 40.0)
            self.write([self.t, u.key, j["act"], "", fN, Te, u.f.flex.deg, u.f.ext.deg, u.vis.deg, int(u.vok)])
        if j["act"] == "release" and (not busy or j["t"] > 10.0):
            self.close_log()
            self.mode, self.msg = "idle", "힘을 뺐습니다"

    def step_jog_auto(self, dt):
        """손가락 하나씩: 늘어짐 감기 → EXT 로 폄 → FLEX 로 굽힘 → EXT 로 다시 폄.  스풀이 돌았는지, 손가락(비전)이 움직였는지 적는다."""
        j = self.jog
        u = j["units"][j["i"]]
        f, T, ph, r = u.f, j["T"], j["ph"], j["r"]
        j["pt"] += dt
        fN = eN = 0.0
        vd = u.vis.deg if u.vok else NAN

        def go(p):
            j.update(ph=p, pt=0.0, hold=0.0)

        if ph == "takeup":
            fN = eN = min(T_CAL, T_CAL * j["pt"] / 1.5)
            self.msg = f"{u.label}: 늘어짐 감는 중 — 힘 빼고 가만히"
            if j["pt"] > 2.5 and max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0:
                r.clear()
                r.update(f0=f.flex.deg, e0=f.ext.deg)
                j["Tc"] = 0.0
                go("ext1")
        elif ph in ("ext1", "flex", "ext2"):
            j["Tc"] = min(T, j["Tc"] + JOG_UP * dt)
            if ph == "flex":
                fN = j["Tc"]
                self.msg = f"{u.label}: 굽히는 중 (FLEX {j['Tc']:.1f} N)"
            else:
                eN = j["Tc"]
                if ph == "ext2" and eN >= 0.5:
                    fN = self.pay_flex(u, r["f0"], dt, j["boost"][u.key])
                self.msg = f"{u.label}: 펴는 중 (EXT {j['Tc']:.1f} N)"
            if j["Tc"] >= T:
                j["hold"] += dt
            if j["hold"] >= 1.5:
                n = {"ext1": "1", "flex": "2", "ext2": "3"}[ph]
                r.update({"f" + n: f.flex.deg, "e" + n: f.ext.deg, "v" + n: vd})
                go(ph + "_rel")
        elif ph in ("ext1_rel", "flex_rel", "ext2_rel"):
            j["Tc"] = max(0.0, j["Tc"] - JOG_DOWN * dt)
            if ph == "flex_rel":
                fN = j["Tc"]
            else:
                eN = j["Tc"]
            self.msg = f"{u.label}: 힘 내리는 중"
            if j["Tc"] <= 0.0 and j["pt"] > 0.8:
                if ph == "ext1_rel":
                    go("flex")
                elif ph == "flex_rel":
                    go("ext2")
                else:
                    self.jog_res[u.key] = self.jog_result(r)
                    j["i"] += 1
                    if j["i"] >= len(j["units"]):
                        self.close_log()
                        ok = all(self.jog_res[x.key]["ok"] for x in j["units"])
                        self.mode, self.msg = "idle", "자동 점검 끝: " + ("모두 정상" if ok else "확인할 항목이 있습니다 (표를 보세요)")
                        return
                    go("takeup")
        f.flex.target_N, f.ext.target_N = fN, eN
        self.write([self.t, u.key, "auto", ph, fN, eN, f.flex.deg, f.ext.deg, vd, int(u.vok)])

    @staticmethod
    def jog_result(r):
        """자동 점검 한 손가락의 결과.  FLEX 로 당겼을 때 FLEX 스풀이 감겼나 / 손가락이 굽었나(비전) / EXT 로 당겼을 때 EXT 스풀이 감겼나 / 손가락이 펴졌나."""
        d_f = r["f2"] - r["f1"]                                # 굽히는 동안 FLEX 스풀이 감긴 양
        d_e = r["e3"] - r["e2"]                                # 다시 펴는 동안 EXT 스풀이 감긴 양
        vis = all(r[k] == r[k] for k in ("v1", "v2", "v3"))
        bend = r["v2"] - r["v1"] if vis else NAN
        back = r["v2"] - r["v3"] if vis else NAN
        out = dict(flex_spool=d_f, ext_spool=d_e, bend=bend, back=back, vis=vis,
                   flex_ok=d_f > 100.0, ext_ok=d_e > 100.0, bend_ok=vis and bend >= 20.0, back_ok=vis and bend >= 20.0 and back >= 0.6 * bend)
        out["ok"] = out["flex_ok"] and out["ext_ok"] and out["bend_ok"] and out["back_ok"]
        return out

    # ═══════════════════════════════════════════════════ ② 캘리브레이션 (지도 + 데드존)
    def start_calib(self, keys):
        """고른 손가락을 차례로."""
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return
            q = [k for k in keys if k in self.units]
            if not q:
                self.msg = "손가락을 고르세요"
                return
            self.cal_queue = q[1:]
            self.cal_result = self.report = ""
            self._begin_calib(q[0])

    def _begin_calib(self, key):
        u = self.units[key]
        self.cal = dict(u=u, ph="takeup", t=0.0, T=0.0, cyc=0, rows=[], vbuf=collections.deque(maxlen=7), v=NAN, hold=[], holds=[],
                        v_open=0.0, f_zero=0.0, e_zero=0.0, cap_t=0.0, rest_t=0.0, pre="pull", lead_x=0.0, vhist=collections.deque(),
                        v_ext0=0.0, f_ext0=0.0, v_hold=0.0, open_t=0.0, table=[], result="", ramp=dict(flex=[], ext=[]))
        self.set_human(key, lambda t: None)
        self.open_log(f"calib_{u.key}", ["t", "phase", "cycle", "T", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "flex_vel", "ext_vel", "vision_deg", "vision_ok"])
        self.mode, self.t, self.msg = "calib", 0.0, f"{u.label}: 손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)"

    def step_calib(self, dt):
        """glove_v2.Core.step_calib 와 같은 순서 (2026-12-07 에 장갑에서 쓴 것). 더한 것: 장력을 올리는 동안의 (장력, 비전 각도)를 따로 모은다 → 데드존."""
        c, P = self.cal, self.CP
        u = c["u"]
        f, est = u.f, u.f.est
        c["t"] += dt
        if est.ok and (not c["vbuf"] or est.raw_deg != c["vbuf"][-1]):
            c["vbuf"].append(est.raw_deg)
            c["v"] = statistics.median(c["vbuf"])
        ph, fN, eN = c["ph"], 0.0, 0.0
        n_all = int(P["warmup"]) + int(P["reps"])
        tag = f"{u.label} {c['cyc']}/{n_all}" + (" (연습)" if 0 < c["cyc"] <= int(P["warmup"]) else "")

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
                go("pre_ext", f"{u.label}: 먼저 펴는 중 (편 자세 기준 만들기) — 힘 빼고 가만히")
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
                    self.msg = f"{u.label}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤 굽힘"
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
            self.msg = f"{tag}: 굽히는 중 (FLEX {c['T']:.1f} N) — 힘 빼고 가만히"
            c["T"] = min(P["t_flex"], c["T"] + P["rate"] * dt)
            fN = c["T"]
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_flex"] else 0.0
            if est.ok and c["cap_t"] > 0:
                c["hold"].append(est.raw_deg)
            if est.ok and c["cap_t"] <= 0 and c["cyc"] > int(P["warmup"]):
                c["ramp"]["flex"].append((c["T"], est.raw_deg))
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
            self.msg = f"{tag}: 펴는 중 (EXT {c['T']:.1f} N) — 힘 빼고 가만히"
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
            if still_bent and not moving and c["T"] >= 2.0:
                c["lead_x"] = min(700.0, c["lead_x"] + 150.0 * dt)
            if P["pay_flex"] > 0 and still_bent and c["T"] >= 0.5 and above > floor_f:
                fN = -P["pay_flex"]
            if est.ok and c["T"] < P["t_ext"] and c["cyc"] > int(P["warmup"]):
                c["ramp"]["ext"].append((c["T"], est.raw_deg))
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
                if f.flex.deg - c["f_zero"] > 40.0:
                    fN = -max(P["pay_flex"], 0.35)
                if f.ext.deg - c["e_zero"] > 40.0:
                    eN = -0.35
            if c["rest_t"] >= P["rest"]:
                rom = max(20.0, c["v_hold"] - c["v_open"])
                c["table"].append((c["cyc"], c["v_open"], c["v_hold"], c["v"], 100.0 * (c["v"] - c["v_open"]) / rom))
                go("next")
        f.flex.target_N, f.ext.target_N = fN, eN
        slack_wind = ph == "ext" and (c["T"] < 1.0 or abs(f.ext.vel) > 300.0)
        if ph in ("flex", "flex_release", "ext") and est.ok and c["cyc"] > int(P["warmup"]) and not slack_wind:
            c["rows"].append(({"flex": "flex", "flex_release": "rel", "ext": "ext"}[ph], est.raw_deg, f.flex.deg, f.ext.deg))
        self.write([self.t, ph, c["cyc"], c["T"], fN, eN, f.flex.deg, f.ext.deg, f.flex.vel, f.ext.vel, est.raw_deg if est.raw_deg == est.raw_deg else "", int(est.ok)])

    def finish_calib(self):
        c = self.cal
        u = c["u"]
        self.close_log()
        lines = [f"■ {u.label}", "회 | 편 자세 | 최대 굽힘 | 폄 뒤 | 남은 굽힘"] + [f"{a:2d} | {b:6.0f}° | {d:7.0f}° | {e:4.0f}° | {g:4.0f}%" for a, b, d, e, g in c["table"]]
        rec = c["holds"][int(self.CP["warmup"]):]
        m, why = (None, f"기록 {len(c['rows'])}개 (비전 확인)") if (len(c["rows"]) < 200 or not rec) else g2.build_map(c["rows"], c["v_open"], statistics.median(rec))
        if m is None:
            lines.append("실패: " + why)
            self.msg = f"{u.label} 캘리브레이션 실패: {why}"
        else:
            m.update(glove=u.glove, finger=u.fid, hand=u.hand, params=dict(self.CP), sim=self.sim)
            was_refined = ((u.map or {}).get("one") or {}).get("src") == "refined"
            u.map = one_map(m)
            self.save_map(u)
            o = m["one"]
            gap_f = statistics.median(a - b for a, b in zip(m["flex_F"], m["ext_F"]))
            gap_e = statistics.median(b - a for a, b in zip(m["flex_E"], m["ext_E"]))
            lines += [f"굽힘 범위 {m['q_zero_deg']:.0f} ~ {m['q_zero_deg'] + m['q_full_deg']:.0f}°",
                      f"지도 (편 자세 → 다 굽힘):  FLEX {o['F'][0]:.0f} → {o['F'][-1]:.0f}°,   EXT {o['E'][0]:.0f} → {o['E'][-1]:.0f}°",
                      f"참고: 세게 당기는 동안에는 FLEX {gap_f:+.0f}°, EXT {gap_e:+.0f}° 더 감겼음 (늘어난 몫 → 지도에 안 씀)"]
            if was_refined:
                lines.append("※ 전에 다듬은 지도는 새 캘리브레이션 지도로 바뀌었습니다 → 필요하면 '② 지도 다듬기' 를 다시")
            # 데드존: 장력을 올리는 동안 굽힘이 범위의 5 % 넘게 변한 첫 장력
            full = m["q_full_deg"]
            got = []
            for i, (side, sgn) in enumerate((("flex", 1.0), ("ext", -1.0))):
                v = onset([(T, (deg - c["v_open"]) / full) for T, deg in c["ramp"][side]], sgn)
                if v is not None:
                    u.dz[i] = v
                    got.append(f"{side.upper()} {v:.1f} N")
                else:
                    got.append(f"{side.upper()} 못 잼 → {u.dz[i]:.1f} N 그대로" + (" (FLEX 를 풀자 손가락이 이미 거의 펴짐)" if side == "ext" else ""))
            self.save_dz(u, "캘리브레이션 " + time.strftime("%m-%d %H:%M"))
            lines.append("움직이기 시작하는 장력(데드존): " + ",  ".join(got))
            lines.append("저장: " + self.map_path(u.glove, u.fid))
            self.msg = f"{u.label} 캘리브레이션 끝"
        c["result"] = "\n".join(lines)
        self.cal_result = (self.cal_result + "\n\n" if self.cal_result else "") + c["result"]
        self.report = self.cal_result
        if self.cal_queue and m is not None:
            self._begin_calib(self.cal_queue.pop(0))
        else:
            self.cal_queue = []
            self.mode = "idle"

    # ── 데드존만 다시 재기 ──
    def start_dz(self, keys, t_max=5.5, rate=0.5):
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return
            us = [self.units[k] for k in keys if k in self.units and self.units[k].map]
            if not us:
                self.msg = "지도가 있는 손가락을 고르세요 (지도가 없으면 먼저 ① 캘리브레이션)"
                return
            self.dzs = dict(units=us, i=0, ph="rest0", pt=0.0, T=0.0, t_max=clamp(t_max, 2.0, 7.0), rate=clamp(rate, 0.2, 1.0),
                            rows=dict(flex=[], ext=[]), ref=None, boost=dict(boost=0.0), top=0.0, base=[])
            self.dz_result = self.report = ""
            for u in us:
                self.set_human(u.key, lambda t: None)
            self.open_log("deadzone", ["t", "unit", "phase", "T", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "q_vis", "vision_ok"])
            self.mode, self.t, self.msg = "dz", 0.0, "데드존 재기 — 손을 편 채 힘을 빼고 가만히"

    def step_dz(self, dt):
        s = self.dzs
        u = s["units"][s["i"]]
        f, ph = u.f, s["ph"]
        s["pt"] += dt
        fN = eN = 0.0
        qv = u.qv_now()

        def go(p):
            s.update(ph=p, pt=0.0, top=0.0)

        if ph in ("rest0", "rest1"):
            self.msg = f"{u.label}: 힘 빼고 가만히 — {max(0.0, 2.0 - s['pt']):.0f}초 뒤 {'굽히는' if ph == 'rest0' else '펴는'} 쪽"
            if s["pt"] >= 2.0:
                if ph == "rest0":
                    s["ref"] = (f.flex.deg, f.ext.deg)
                    s["rows"] = dict(flex=[], ext=[])
                s.update(T=0.0, base=[])
                go("flex" if ph == "rest0" else "ext")
        elif ph in ("flex", "ext"):
            sgn = 1.0 if ph == "flex" else -1.0
            s["T"] = min(s["t_max"], s["T"] + s["rate"] * dt)
            if ph == "flex":
                fN = s["T"]
            else:
                eN = s["T"]
            self.msg = f"{u.label}: {'굽히는' if ph == 'flex' else '펴는'} 쪽 장력 올리는 중 ({s['T']:.1f} N) — 힘 빼고 가만히"
            if qv == qv:
                s["rows"][ph].append((s["T"], qv))
                if 0.2 <= s["T"] <= 1.0:
                    s["base"].append(qv)
            moved = sgn * (qv - statistics.median(s["base"])) if (len(s["base"]) >= 10 and qv == qv) else 0.0
            s["top"] = s["top"] + dt if (moved >= 0.15 or s["T"] >= s["t_max"]) else 0.0       # 충분히 움직였으면(15 %) 더 올리지 않는다
            if s["top"] >= (0.3 if moved >= 0.15 else 1.0):
                go("down_" + ph)
        elif ph in ("down_flex", "down_ext"):
            s["T"] = max(0.0, s["T"] - JOG_DOWN * dt)
            if ph == "down_flex":
                fN = s["T"]
            else:
                eN = s["T"]
            self.msg = f"{u.label}: 장력 내리는 중"
            if s["T"] <= 0.0 and s["pt"] > 0.5:
                if ph == "down_flex":
                    s["boost"]["boost"] = 0.0
                    go("pay")
                else:
                    self._finish_dz_unit(u)
                    return
        elif ph == "pay":
            fN = self.pay_flex(u, s["ref"][0], dt, s["boost"])
            self.msg = f"{u.label}: FLEX 텐던 푸는 중"
            if s["pt"] >= 8.0 or f.flex.deg <= s["ref"][0] + 30.0:
                go("rest1")
        f.flex.target_N, f.ext.target_N = fN, eN
        self.write([self.t, u.key, ph, s["T"], fN, eN, f.flex.deg, f.ext.deg, qv, int(u.vok)])

    def _finish_dz_unit(self, u):
        s = self.dzs
        got = []
        for i, (side, sgn) in enumerate((("flex", 1.0), ("ext", -1.0))):
            v = onset(s["rows"][side], sgn)
            if v is not None:
                got.append(f"{side.upper()} {u.dz[i]:.1f} → {v:.1f} N")
                u.dz[i] = v
            else:
                got.append(f"{side.upper()} 못 잼 ({len(s['rows'][side])}개 기록, 손가락이 10 % 넘게 움직이지 않음) → {u.dz[i]:.1f} N 그대로")
        self.save_dz(u, "다시 잼 " + time.strftime("%m-%d %H:%M"))
        self.dz_result = (self.dz_result + "\n" if self.dz_result else "") + f"■ {u.label}: " + ",  ".join(got)
        self.report = "데드존 다시 잰 결과 (굽힘이 범위의 5 % 넘게 변하기 시작한 장력)\n" + self.dz_result
        s["i"] += 1
        if s["i"] >= len(s["units"]):
            self.close_log()
            self.mode, self.msg = "idle", "데드존 재기 끝"
        else:
            s.update(ph="rest0", pt=0.0, T=0.0)

    # ═══════════════════════════════════════════════════ ③ 자유 움직임 / ④ 양방향
    def start_free(self, keys, learn=False, link=None):
        """link: None = 연결 없음 (③ 확인, 지도 다듬기) | "virtual" = 가상 상대 | "pair" = 두 장갑 (치료사 ↔ 환자)"""
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return False
            self.active = [self.units[k] for k in keys if k in self.units and self.units[k].map]
            self.pairs = []
            if link == "pair":
                pat = [u for u in self.active if u.role == "환자"]
                self.pairs = [(self.units[f"{g}_{p.fid}"], p) for p in pat for g, _ in self.cfg.gloves
                              if g != p.glove and f"{g}_{p.fid}" in self.units and self.units[f"{g}_{p.fid}"] in self.active]
                if not self.pairs:
                    self.msg = "두 장갑에 같은 손가락의 지도가 모두 있어야 합니다 → ② 캘리브레이션"
                    return False
                self.active = [u for pr in self.pairs for u in pr]
            if not self.active:
                self.msg = "지도가 없습니다 → 먼저 ② 캘리브레이션"
                return False
            self.learn, self.learn_rows, self.link = learn, {u.key: [] for u in self.active}, link
            self.level, self.vis_bad, self.qp, self.qpd = 0.0, 0.0, NAN, 0.0
            for u in self.active:
                u.reset()
                u.learn = learn
                u.hist.clear()
            self.reset_stats()
            hdr = ["t", "dt", "link", "level", "K", "B", "f_max", "dz_on", "dz_gain", "q_virtual"]
            cols = ("dir", "q", "q_vis", "q_target", "w_enc", "vision_ok", "F_total", "F_spring", "F_deadzone", "flex_cmd", "ext_cmd", "flex_N", "ext_N",
                    "flex_deg", "ext_deg", "flex_tgt", "ext_tgt", "flex_map", "ext_map", "flex_vel", "ext_vel")
            for u in self.active:
                hdr += [f"{u.key}_{c}" for c in cols]
            if self.sim:
                hdr += [f"{u.key}_{c}" for u in self.active for c in ("true_q", "true_flex_N", "true_ext_N")]
            self.open_log("learn" if learn else ("free" if link is None else "bilateral_" + link), hdr)
            self.mode, self.t, self.msg = "zero", 0.0, "손가락을 편 채 힘을 빼세요 (늘어짐 감고 0점 잡는 중)"
            return True

    def reset_stats(self):
        with self.rig.lock:
            for u in self.units.values():
                u.stat = dict(n=0, sF=0.0, sE=0.0, bF=0.0, bE=0.0)

    def align(self):
        """0점: 지금 굽힘(비전)에 맞는 지도 위치로 엔코더를 맞춘다. (glove_v2 와 같음)"""
        for u in self.active:
            q0 = clamp((u.vis.deg - u.map["q_zero_deg"]) / u.map["q_full_deg"], 0.0, 0.3) if u.vok else 0.0
            for m, ys in ((u.f.flex, u.map["ext_F"]), (u.f.ext, u.map["flex_E"])):
                m.zero()
                d0 = g2.interp(ys, q0)
                m.offset -= d0 * m.enc_sign
                m.deg = m._prev = d0
            u.reset()

    def finish_learn(self):
        out = []
        for u in self.active:
            u.learn = False
            fm, why = g2.learn_free(self.learn_rows.get(u.key, []), self.RP["t_take"])
            if fm is None:
                out.append(f"{u.label} 실패: {why}")
                continue
            o = one_map(u.map, learned=fm)["one"]
            self.save_map(u)
            out.append(f"{u.label} 지도를 다듬어 저장 (FLEX {o['F'][0]:.0f}→{o['F'][-1]:.0f}°, EXT {o['E'][0]:.0f}→{o['E'][-1]:.0f}°.  EXT 는 굽힐 때/펼 때 기록의 가운데, 둘의 차이 {o['gap_E']:+.0f}°)")
        self.report = "지도 다듬기 결과\n" + "\n".join("■ " + x for x in out)
        return " | ".join(out)

    def step_free(self, dt):
        P, L = self.RP, self.LP
        if self.link:
            bad = any(not u.vok for u in self.active)
            self.vis_bad = self.vis_bad + dt if bad else 0.0
            want = 1.0 if (L["on"] and self.vis_bad < 0.5) else 0.0     # 비전이 0.5 초 넘게 끊기면 연결 힘을 내린다
            self.level = min(want, self.level + dt / 2.0) if want > self.level else max(want, self.level - dt / 0.5)
            if self.link == "pair":
                for a, b in self.pairs:                                 # a = 치료사, b = 환자
                    a.link = (b.q, b.qd) if L["two_way"] else None
                    b.link = (a.q, a.qd)
            else:
                if L["auto"]:
                    mid, amp = 0.5 * (L["auto_lo"] + L["auto_hi"]), 0.5 * (L["auto_hi"] - L["auto_lo"])
                    w = 2 * math.pi / max(2.0, L["auto_period"])
                    qp = mid - amp * math.cos(w * self.t)
                    self.qpd = amp * w * math.sin(w * self.t)
                else:
                    qp = clamp(L["q_p"], 0.0, 1.0)
                    self.qpd = 0.0
                self.qp = qp
                for u in self.active:
                    u.link = (qp, self.qpd)
            if self.vis_bad >= 0.5:
                self.msg = "비전이 끊겨 연결 힘을 내렸습니다 (마커 확인)"
            elif self.msg.startswith("비전이 끊겨"):
                self.msg = "양방향 연결 중"
        row = [self.t, dt, self.link or "", self.level, L["K"], L["B"], L["f_max"], int(L["dz_on"]), L["dz_gain"], self.qp]
        for u in self.active:
            u.control(P, L, dt, u.vok, self.level if self.link else 0.0)
            # 손가락이 멈춰 있으면 늘어짐 거두는 힘을 뺀다 (glove_v2 와 같음). 연결 힘은 그대로 둔다.
            if u.dir == "idle" and not self.learn and P["rest_s"] >= 0:
                k = clamp(1.0 - (u.still_t - P["idle_s"] - P["rest_s"]) / 0.3, 0.0, 1.0)
                u.cmd = [u.cmd[0] * k, u.cmd[1] * k]
                u.apply()
            if self.learn and u.vok and u.qv == u.qv and -0.05 <= u.qv <= 1.1:
                self.learn_rows[u.key].append((u.dir, u.dir_t, u.qv, u.f.flex.deg, u.f.ext.deg, u.cmd[0], u.cmd[1], u.f.flex.vel, u.f.ext.vel))
            mF, mE = u.map_angles()
            u.map_now = [mF, mE]
            if u.dir != "idle" and not self.learn:              # 늘어짐 추종 오차 = 지도 각도 − 실제 스풀 각도 (움직이는 동안만 센다)
                s = u.stat
                eF, eE = mF - u.f.flex.deg, mE - u.f.ext.deg
                s["n"] += 1
                s["sF"] += eF * eF
                s["sE"] += eE * eE
                s["bF"] += eF
                s["bE"] += eE
            row += [u.dir, u.q, u.qv, u.link[0] if u.link else NAN, u.w, int(u.vok), u.fv, u.F_k, u.F_dz, u.cmd[0], u.cmd[1], u.f.flex.applied_N, u.f.ext.applied_N,
                    u.f.flex.deg, u.f.ext.deg, u.tgt[0], u.tgt[1], mF, mE, u.f.flex.vel, u.f.ext.vel]
        if self.sim:
            for u in self.active:
                r = self.rig.rigs[(u.hand, u.fid)]
                row += [r.q, r.tension(0), r.tension(1)]
        self.write(row)

    # ═══════════════════════════════════════════════════ 제어 루프
    def step(self, dt, now):
        self.t += dt
        self.clock += dt
        for u in self.units.values():
            u.vok = u.vis.update()
            u.f.flex.target_N = u.f.ext.target_N = 0.0
        mode = self.mode
        if mode == "jog":
            self.step_jog(dt)
        elif mode == "calib":
            self.step_calib(dt)
        elif mode == "dz":
            self.step_dz(dt)
        elif mode == "zero":
            T = min(T_CAL, T_CAL * self.t / 1.5)
            for u in self.active:
                u.f.flex.target_N = u.f.ext.target_N = T
            if self.t > 2.5 and all(max(abs(u.f.flex.vel), abs(u.f.ext.vel)) < 20.0 for u in self.active):
                bad = [u for u in self.active if not u.vok]
                if bad:
                    self.msg = f"비전 기다리는 중 — {bad[0].label}: {bad[0].f.est.why}"
                else:
                    self.align()
                    self.mode, self.t = "pre", 0.0
        elif mode == "pre":
            # 0점을 잡은 뒤 FLEX → EXT 를 한 번씩 pre_n [N] 으로 당겼다 놓아 장갑 안의 늘어짐을 미리 없앤다 (glove_v2 와 같음, 최대 2 N)
            T = min(g2.T_TAKE_MAX, self.RP["pre_n"])
            one = 2 * g2.PRE_RAMP + g2.PRE_HOLD
            if T <= 0 or self.learn or self.t >= 2 * one:
                if T > 0 and not self.learn:
                    self.align()
                self.mode, self.t = "free", 0.0
                if self.learn:
                    self.msg = "지도 다듬기: 편 자세부터 끝까지 천천히 서너 번 굽혔다 펴고 '정지'"
                elif self.link:
                    self.msg = "양방향 연결 중"
                else:
                    self.msg = "자유 움직임: 편하게 굽혔다 펴 보세요"
            else:
                side, tt = (0, self.t) if self.t < one else (1, self.t - one)
                a = min(1.0, tt / g2.PRE_RAMP, max(0.0, (one - tt) / g2.PRE_RAMP))
                self.msg = f"시작 전 당기기: {'FLEX' if side == 0 else 'EXT'} {T:.1f} N — 힘 빼고 가만히"
                for u in self.active:
                    m = u.f.flex if side == 0 else u.f.ext
                    m.target_N = T * a * max(0.0, 1.0 - max(0.0, m.vel) / g2.V_TAKE0)
        elif mode == "free":
            self.step_free(dt)
        elif mode == "release":
            left = False
            for it in self.rel:
                it[1] -= math.copysign(min(abs(it[1]), REL_RATE * dt), it[1])
                it[0].target_N = it[1]
                left = left or abs(it[1]) > 1e-6
            if not left:
                self.mode, self.msg, self.rel = "idle", self.rel_msg, []
        # 화면 그래프용 기록 (초당 25 개)
        if self.clock - self._hist_t >= 0.04:
            self._hist_t = self.clock
            run = self.mode == "free"
            for u in self.units.values():
                on = run and u in self.active
                qv = u.qv_now()
                u.hist.append((self.clock, u.q if on else qv, u.link[0] if (on and u.link) else NAN, u.fv if on else 0.0, qv,
                               u.f.flex.deg, u.f.ext.deg, u.map_now[0] if on else NAN, u.map_now[1] if on else NAN,
                               u.f.flex.applied_N, u.f.ext.applied_N))
        return True


# ═══════════════════════════════════════════════════════ 화면 없이 한 바퀴 (--sim --selftest)
def selftest(core):
    """가상 손가락으로: 자동 점검 → 캘리브레이션(+데드존) → 지도 다듬기 → 자유 움직임 → 데드존 다시 재기 → 가상 상대 → (장갑 2개면) 두 장갑 연결. 숫자만 출력."""
    keys = list(core.units)
    sine = lambda hz, lo=0.05, hi=0.85: (lambda t: 0.0 if t < 4 else 0.5 * (lo + hi) - 0.5 * (hi - lo) * math.cos(2 * math.pi * hz * (t - 4)))   # noqa: E731

    def wait(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout and not core.rig.estop:
            if cond():
                return True
            time.sleep(0.1)
        return False

    def idle():
        return core.mode == "idle"

    def tail(n=6.0):
        """기록의 마지막 n 초: 손가락별 (굽힘, 목표, 힘) 목록"""
        with core.rig.lock:
            return {u.key: [h for h in u.hist if h[H_T] >= core.clock - n] for u in core.units.values()}

    print("\n[1] 자동 점검")
    core.start_jog(keys, "auto", 4.0)
    wait(idle, 40 * len(keys))
    print(" ", core.msg)
    for k, r in core.jog_res.items():
        print(f"   {k}: FLEX 스풀 {r['flex_spool']:+.0f}°  굽힘 {r['bend']:+.0f}°  EXT 스풀 {r['ext_spool']:+.0f}°  폄 {r['back']:+.0f}°  → {'정상' if r['ok'] else '확인 필요'}")

    print("\n[2] 캘리브레이션 (지도 + 데드존)")
    core.CP.update(rest=1.0, rate=1.0, hold=1.0)
    core.start_calib(keys)
    wait(idle, 60 * len(keys))
    print(" ", core.msg)
    print(core.cal_result)

    print("\n[3] 지도 다듬기 (가상 손가락이 0.08 Hz 로 천천히 굽혔다 폄, 45 초)")
    for k in keys:
        core.set_human(k, sine(0.08, 0.0, 1.0))
    core.start_free(keys, learn=True)
    time.sleep(45)
    core.stop()
    wait(idle, 5)
    print(" ", core.msg)

    for u in core.units.values():
        print(f"   {u.key}: 지도 = {u.map['one']['src']},  FLEX {u.map['one']['F'][0]:.0f}→{u.map['one']['F'][-1]:.0f}°,  EXT {u.map['one']['E'][0]:.0f}→{u.map['one']['E'][-1]:.0f}°")

    print("\n[4] 자유 움직임 — 늘어짐 추종 (0.25 Hz, 24 초)")
    for k in keys:
        core.set_human(k, sine(0.25))
    core.start_free(keys)
    time.sleep(24)
    for u in core.units.values():
        s = u.stat
        if s["n"]:
            print(f"   {u.key}: RMSE FLEX {math.sqrt(s['sF'] / s['n']):.0f}°  EXT {math.sqrt(s['sE'] / s['n']):.0f}°   평균 FLEX {s['bF'] / s['n']:+.0f}°  EXT {s['bE'] / s['n']:+.0f}°   (표본 {s['n']})")
    core.stop()
    wait(idle, 5)

    print("\n[5] 데드존만 다시 재기")
    core.start_dz(keys[:1])
    wait(idle, 90)
    print(" ", core.msg)
    print(core.dz_result)

    print("\n[6] 가상 상대 (목표 0.6 에 고정, K 10, B 0.3) — 힘을 뺀 가상 손가락이 따라가는지")
    for k in keys:
        core.set_human(k, lambda t: None)
    core.LP.update(K=10.0, B=0.3, q_p=0.6, auto=0, dz_on=0)
    core.start_free(keys, link="virtual")
    time.sleep(16)
    for k, hs in tail(3.0).items():
        if hs:
            print(f"   {k}: 보상 끔  굽힘 {statistics.mean(h[H_Q] for h in hs):.2f} (목표 0.60)  힘 {statistics.mean(h[H_F] for h in hs):+.2f} N")
    core.LP.update(dz_on=1)
    time.sleep(8)
    for k, hs in tail(3.0).items():
        if hs:
            print(f"   {k}: 보상 켬  굽힘 {statistics.mean(h[H_Q] for h in hs):.2f} (목표 0.60)  힘 {statistics.mean(h[H_F] for h in hs):+.2f} N")
    core.LP.update(dz_on=0)
    core.stop()
    wait(idle, 5)

    if len(core.cfg.gloves) > 1:
        print("\n[7] 두 장갑 (치료사 가상 손가락이 0.2 Hz 로 움직임, 환자는 힘을 뺌, K 10, B 0.3, 30 초)")
        for u in core.units.values():
            core.set_human(u.key, sine(0.2, 0.1, 0.7) if u.role == "치료사" else (lambda t: None))
        core.LP.update(K=10.0, B=0.3, two_way=1)
        ok = core.start_free(keys, link="pair")
        print("   시작:", ok, core.msg)
        time.sleep(30)
        hs = tail(15.0)
        for a, b in core.pairs:
            n = min(len(hs[a.key]), len(hs[b.key]))
            if n:
                qa = [h[H_Q] for h in hs[a.key][-n:]]
                qb = [h[H_Q] for h in hs[b.key][-n:]]
                err = math.sqrt(sum((x - y) ** 2 for x, y in zip(qa, qb)) / n)
                print(f"   {a.key} → {b.key}: 치료사 {min(qa):.2f}~{max(qa):.2f}, 환자 {min(qb):.2f}~{max(qb):.2f},  굽힘 차이 RMSE {err:.3f},  환자 쪽 힘 최대 {max(abs(h[H_F]) for h in hs[b.key]):.1f} N")
        core.stop()
        wait(idle, 5)
    if core.rig.estop:
        print("정지:", core.rig.estop_msg)
    print("\n기록 폴더:", core.log_dir)
