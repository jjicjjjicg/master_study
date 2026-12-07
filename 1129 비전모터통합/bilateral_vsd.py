"""
bilateral_vsd.py — 가상 스프링-댐퍼 결합의 '텐던 쪽' 제어를 새로 쓴 것 (2026-12-06 밤).  실험 명령에 --vsd 를 붙이면 쓴다.

기존 bilateral_sd.Finger.control (follower: 감기/풀기 모드 전환 + 옵션 6개) 대신 아래 세 덩어리만 둔다.
결합 힘 F = K·(q_상대 − q) + B·(q̇_상대 − q̇) 를 만드는 부분, 0점·기록·안전 정지·화면은 bilateral_sd / evalkit 것을 그대로 쓴다.

  ① 힘 싣기 (양방향 전달)
       F > 0 → FLEX 장력,  F < 0 → EXT 장력.
       손가락·장갑은 장력이 어느 값을 넘어야 움직인다 (보정 기록: 검지·중지 2~3 N, 엄지 3.5 N 부터 굽기 시작, 굽을수록 더 필요).
       그 '움직이는 데 드는 장력' T_need(q) 의 일부(--ff, 기본 0.7)를 F 의 방향으로 미리 더한다:
           T = |F| + ff · tanh(|F| / F_ENG) · w · T_need(q)       (w: 손가락이 F 와 반대로 움직이는 중이면 0 → 끄는 쪽은 K 그대로 느낌)
       → 작은 굽힘 차이(작은 F)도 문턱을 넘겨 전달된다. ff < 1 이라 F = 0 이면 손가락을 혼자 움직이지 못한다.
  ② 텐던 서보 (자발적 움직임 보존)
       두 텐던 모두 항상 '지금 굽힘에 맞는 길이 − 여유' 를 위치 서보로 따라간다 (모드 전환 없음):
           θ* = min(lo(q), lo(q + q̇·τ)) − slack − lead        (lo = 길이 지도, τ 만큼 앞을 내다보고 먼저 풀어 줌)
           u  = sat( Kp·e + Kd·(θ̇* − θ̇) + fric·tanh(e / db) ),   e = θ* − θ
       감는 쪽 힘은 U_TAKE (손가락이 움직이는 문턱보다 훨씬 작게) 까지만, 푸는 쪽은 스풀 마찰을 이길 만큼.
       위치 서보라서 목표에 닿으면 멈춘다 (예전처럼 풀기 지령으로 스풀이 헛돌아 수백 도 지나치지 않는다).
       힘을 싣는 텐던은 F 가 커질수록 서보를 끄고(①의 장력만), 반대쪽 텐던은 서보로 비켜 준다.
  ③ 막힘 풀기 (지도가 틀린 만큼을 스스로 고침)
       결합 힘이 한쪽으로 F_STALL 넘게 당기는데 손가락이 멈춰 있으면 = 반대쪽 텐던이 막고 있다 →
       그 텐던의 lead 를 늘린다 (LEAD_RATE °/s, 최대 LEAD_MAX). 움직이면 멈추고, 아주 천천히(LEAD_DECAY) 되돌린다.
       (엄지: FLEX 가 지도보다 80~130° 더 풀려 있어도 EXT 8 N 으로 안 펴졌다. 0 N 이어도 텐던이 팽팽한 채 남기 때문.)

제어로 푸는 것 / 파라미터 범위로 정할 것의 구분은 README 의 '2026-12-06 VSD 제어' 절.
아직 실제 모터에서 돌려 보지 않았다 (--sim, --sim2 에서만 확인).
"""
import math

# ── ① 힘 싣기 ──
# 움직이는 데 드는 FLEX 장력 T_need(q) = T0 + k·q  [N]  (2026-12-06 보정 기록의 '굽힘 vs 당기는 힘' 에서 읽음. 장갑·착용 상태가 바뀌면 다시 볼 것)
FF_FLEX = {"T": (3.3, 2.8), "I": (2.6, 2.9), "M": (2.2, 3.2)}
FF_EXT = 0.8            # N   펴는 데 드는 EXT 장력 (FLEX 가 풀려 있으면 0.8 N 으로 바로 펴졌다)
FF_GAIN = 0.7           # 위 값 중 미리 더하는 비율 (--ff). 1 에 가까울수록 작은 움직임이 잘 전달되지만 넘기면 혼자 움직인다
QD_LEAD = 0.15          # 1/s  손가락이 F 반대쪽으로 이보다 빨리 움직이면 미리 더하기 0 (멈춰 있거나 F 쪽으로 움직이면 전부)
F_ENG = 0.4             # N   |F| 가 이 정도면 ff 의 76 % 가 들어감 (0 근처에서 지령이 뒤집히며 떨지 않게 부드럽게)
# ── ② 텐던 서보 ──
SLACK = {"flex": 40.0, "ext": 20.0}       # deg  지도보다 이만큼 덜 감긴 곳을 따라감 (손가락을 당기지 않게)
KP = 0.006              # N/deg       위치 오차 → 힘
KD = 0.0004             # N/(deg/s)   속도 오차 → 힘
FRIC = {"flex": 0.25, "ext": 0.05}        # N    스풀이 돌기 시작하는 힘 (FLEX 는 0.15 N 으로 거의 안 풀리고 0.3 N 에서 풀림, EXT 는 손가락이 끌어냄)
DB = 12.0               # deg  오차가 이 안이면 마찰 보상을 줄임 (목표 근처에서 떨지 않게)
U_TAKE = 0.45           # N    감는 방향 힘의 상한 (손가락이 움직이는 2 N 보다 훨씬 작게)
U_PAY = {"flex": 0.9, "ext": 0.35}        # N    푸는 방향 힘의 상한
V_FF_MAX = 2500.0       # deg/s  손가락 속도에서 온 스풀 속도 목표의 상한
TAU_AHEAD = 0.08        # s    푸는 쪽은 이만큼 앞의 굽힘을 내다봄 (비전 지연만큼 먼저 풀어 줌)
# ── ③ 막힘 풀기 ──
F_STALL = 1.5           # N    결합 힘이 이보다 큰데
QD_STALL = 0.08         # 1/s  굽힘 속도가 이보다 작으면 '막혀 있음'
LEAD_RATE = 400.0       # deg/s  막혀 있는 동안 반대쪽 텐던 목표를 더 내리는 속도
LEAD_MAX = 600.0        # deg
LEAD_DECAY = 15.0       # deg/s  막히지 않을 때 되돌리는 속도 (느리게: 한 번 배운 값은 다음 왕복에도 쓴다)
# ── ④ 엔코더로 굽힘 읽기 (--enc-q, 2026-12-07) ──
# EXT 텐던을 약한 일정 장력(T_SENSE)으로 늘 팽팽하게 두면 EXT 스풀은 손가락을 그대로 따라 돈다 (굽히면 끌려 나오고, 펴면 감긴다) = 줄자.
# 굽힘 q 는 'EXT 엔코더의 변화량 ÷ 지도의 기울기' 로 매 제어 주기(약 100 Hz, 지연 없음) 갱신하고, 비전 값 쪽으로 TAU_FUSE 에 걸쳐 천천히 끌어당긴다
# (엔코더 = 빠른 변화, 비전 = 절대 위치). EXT 가 세게 당기는 중(텐던이 늘어남)이거나 지도가 평평한 구간에서는 엔코더를 믿지 않고 비전만 쓴다.
T_SENSE = 0.5           # N    EXT 를 팽팽하게 두는 장력 (--t-sense). 스풀이 감기기 시작하는 힘보다 조금 크게, 손가락이 움직이는 2 N 보다 훨씬 작게
KD_SENSE = 0.0005       # N/(deg/s)  늘어진 EXT 를 감을 때 너무 빨리 돌지 않게
TAU_FUSE = 0.4          # s    비전 쪽으로 끌어당기는 시간
SLOPE_MIN = (40.0, 100.0)   # deg  지도 기울기 |dEXT/dq| 가 이 사이에서 엔코더 비중 0 → 1 (평평한 구간에서는 스풀 각도로 굽힘을 알 수 없다)
T_TRUST = (0.8, 1.6)    # N    EXT 지령이 이 사이에서 엔코더 비중 1 → 0
ENC_Q = False
# ── 결합 ──
DEADBAND = 0.004        # 굽힘 차이가 이 안이면 힘 0 (기존 0.02 → 작은 움직임도 전달. 비전 잡음 0.001 보다는 큼)


class FusedEst:
    """비전 추정기(BendEstimator)를 감싼 것: q, qd 만 '엔코더 + 비전' 값으로 바꾸고 나머지(ok, raw_deg, why …)는 그대로 넘긴다."""

    def __init__(self, inner):
        self.__dict__["inner"] = inner
        self.__dict__["q"] = inner.q
        self.__dict__["qd"] = 0.0
        self.__dict__["w"] = 0.0
        self.__dict__["prev"] = None

    def __getattr__(self, k):
        return getattr(self.inner, k)

    def __setattr__(self, k, v):
        if k in ("q", "qd", "w", "prev"):
            self.__dict__[k] = v
        else:
            setattr(self.inner, k, v)

    def reset(self):
        self.prev = None
        self.q, self.qd = self.inner.q, 0.0

    def fuse(self, sd, lmap, ext, dt):
        v = self.inner
        if self.prev is None or dt <= 0:
            self.prev = ext.deg
            self.q, self.qd, self.w = v.q, v.qd, 0.0
            return
        qs, lo = lmap["q"], lmap["ext_deg"]
        h = 0.03
        slope = (sd.interp(qs, lo, self.q + h) - sd.interp(qs, lo, self.q - h)) / (2 * h)      # 굽힐수록 EXT 는 풀린다 → 음수
        ws = max(0.0, min(1.0, (abs(slope) - SLOPE_MIN[0]) / (SLOPE_MIN[1] - SLOPE_MIN[0])))
        wt = 1.0 - max(0.0, min(1.0, (ext.applied_N - T_TRUST[0]) / (T_TRUST[1] - T_TRUST[0])))
        w = ws * wt if slope < 0 else 0.0
        d = ext.deg - self.prev
        self.prev = ext.deg
        dq = w * d / slope if w > 0 else 0.0
        dq = max(-0.2, min(0.2, dq))
        q = self.q + dq
        qd_e = ext.vel / slope if w > 0 else 0.0
        if v.ok:
            tau = 0.03 + (TAU_FUSE - 0.03) * w
            q += (v.q - q) * min(1.0, dt / tau)
            qd = w * qd_e + (1.0 - w) * v.qd
        else:
            qd = w * qd_e
        self.q = max(sd.VIS_Q_MIN, min(sd.VIS_Q_MAX, q))
        self.qd += min(1.0, dt / 0.03) * (qd - self.qd)
        self.w = w


def install(sd, args=None):
    """bilateral_sd 모듈(sd)의 Finger 를 VSD 제어로 바꾼다. Rig 를 만들기 전에 부를 것."""
    global FF_GAIN, ENC_Q, T_SENSE
    if args is not None and getattr(args, "ff", None) is not None:
        FF_GAIN = float(args.ff)
    if args is not None and getattr(args, "enc_q", False):
        ENC_Q = True
    if args is not None and getattr(args, "t_sense", None) is not None:
        T_SENSE = float(args.t_sense)
    if args is not None and getattr(args, "slack_flex", None) is not None:
        SLACK["flex"] = float(args.slack_flex)
    sd.DEADBAND = DEADBAND
    base = sd.Finger

    class VSDFinger(base):
        def __init__(self, hw, bank, glove, fid, est, lmap):
            super().__init__(hw, bank, glove, fid, FusedEst(est) if ENC_Q else est, lmap)
            self.fid = fid
            self.lead = {"flex": 0.0, "ext": 0.0}
            self.ff_now = 0.0

        def set_zero(self, q=0.0):
            super().set_zero(q)
            if ENC_Q:
                self.est.reset()                                # 0점을 잡으면 스풀 각도가 한 번에 바뀐다 → 그 변화를 굽힘으로 읽지 않게

        def read(self, dt, now):
            super().read(dt, now)
            if ENC_Q:
                self.est.fuse(sd, self.map, self.ext, dt)

        def _sense(self):
            """EXT: 약한 일정 장력으로 팽팽하게 (늘어진 텐던을 감을 때만 속도에 따라 줄임). 손가락이 굽으면 그대로 끌려 나온다."""
            self.mode[id(self.ext)] = "take"
            self.taut[id(self.ext)] = None
            return max(0.0, T_SENSE - KD_SENSE * max(0.0, self.ext.vel)), self.ext.deg

        def _servo(self, m, name, q, qd, dt, give_way):
            qs, lo = self.map["q"], self.map[name + "_deg"]
            ahead = sd.interp(qs, lo, q + qd * TAU_AHEAD)
            tgt = min(sd.interp(qs, lo, q), ahead) - SLACK[name] - self.lead[name]
            h = 0.02
            v_ff = (sd.interp(qs, lo, q + h) - sd.interp(qs, lo, q - h)) / (2 * h) * qd
            v_ff = max(-V_FF_MAX, min(V_FF_MAX, v_ff))
            e = tgt - m.deg
            u = KP * e + KD * (v_ff - m.vel) + FRIC[name] * math.tanh(e / DB)
            u = max(-U_PAY[name], min(U_TAKE, u))
            self.mode[id(m)] = "take" if e > DB else "pay"       # 기록용 (예전 열 이름과 같은 뜻)
            self.taut[id(m)] = None
            return u, tgt

        def control(self, F_des, dt, vision_ok):
            q, qd = self.est.q, self.est.qd
            self.mismatch = False
            if not vision_ok:
                F_des = 0.0
            lim = sd.F_RATE * dt
            self.F = max(self.F - lim, min(self.F + lim, F_des))
            F = self.F
            # ③ 막힘 풀기: 힘이 당기는 쪽의 반대 텐던
            blk = "ext" if F > 0 else "flex"
            if vision_ok and abs(F) >= F_STALL and abs(qd) < QD_STALL:
                self.lead[blk] = min(LEAD_MAX, self.lead[blk] + LEAD_RATE * dt)
            for name in ("flex", "ext"):
                if not (name == blk and abs(F) >= F_STALL):
                    self.lead[name] = max(0.0, self.lead[name] - LEAD_DECAY * dt)
            # ② 텐던 서보
            if vision_ok:
                uf, self.tgt[0] = self._servo(self.flex, "flex", q, qd, dt, F < 0)
                ue, self.tgt[1] = self._sense() if ENC_Q else self._servo(self.ext, "ext", q, qd, dt, F > 0)
            else:
                uf = ue = 0.0                                   # 비전 없음: 힘 0, 스풀은 그 자리
            # ① 힘 싣기
            s = math.tanh(abs(F) / F_ENG)
            if F >= 0.0:
                t0, k = FF_FLEX.get(self.fid, (2.5, 3.0))
                need = t0 + k * max(0.0, min(1.0, q))
            else:
                need = FF_EXT
            # 손가락이 F 와 반대로 움직이는 중(= 이 사람이 상대를 끌고 가는 중)에는 미리 더하지 않는다. 더하면 끄는 사람에게 K 보다 무겁게 느껴진다.
            w = max(0.0, min(1.0, 1.0 + math.copysign(1.0, F) * qd / QD_LEAD))
            self.ff_now = FF_GAIN * s * w * need if vision_ok else 0.0
            T = min(sd.F_MAX, abs(F) + self.ff_now)
            ag = self.flex if F >= 0.0 else self.ext
            v = ag.vel                                           # 늘어진 텐던을 너무 빨리 감지 않게 (기존과 같은 감쇠)
            T *= max(0.0, min(1.0, 1.0 - (v - sd.V_AGON) / sd.V_AGON_W))
            if F >= 0.0:
                cf, ce = T + (1.0 - s) * max(0.0, uf), ue
            else:
                cf, ce = uf, T + (1.0 - s) * max(0.0, ue)
            self.cmd = [cf, ce]
            self.flex.target_N, self.ext.target_N = cf, ce

    sd.Finger = VSDFinger
    print(f"[VSD 제어] 힘 미리 더하기 ff = {FF_GAIN:g},  여유 FLEX {SLACK['flex']:g}° / EXT {SLACK['ext']:g}°,  결합 불감대 {DEADBAND:g}"
          + (f"\n[VSD 제어] 굽힘 = EXT 엔코더(빠름) + 비전(천천히 바로잡음).  EXT 는 {T_SENSE:g} N 으로 늘 팽팽하게" if ENC_Q else ""))
    return VSDFinger


def install_sim(sd):
    """--sim2: 2026-12-06 에 장갑에서 본 성질을 넣은 가상 손가락 (기존 --sim 은 양쪽 스풀 마찰 0.6 N, 손가락은 힘 없이도 움직임).
         · FLEX 스풀 마찰 0.25 N, EXT 0.06 N
         · 손가락은 펴지려는 힘 (1.0 + 3.0·q) N 과 마찰 1.2 N 이 있어, FLEX 장력이 약 2.2 N 을 넘어야 굽기 시작
       숫자는 어림값이다. 제어기끼리 비교하는 데만 쓰고, 절대값은 믿지 않는다."""
    base = sd.SimRig

    class SimRig2(base):
        FRICS = (0.25, 0.06)

        def step(self, dt):
            self.t += dt
            n = 8
            h = dt / n
            for _ in range(n):
                T = [self.tension(0), self.tension(1)]
                for i, m in enumerate((self.f.flex, self.f.ext)):
                    net = m.applied_N - T[i]
                    fr = self.FRICS[i]
                    v = 0.0 if abs(net) < fr else (net - math.copysign(fr, net)) * 2500.0
                    self.th[i] += v * h
                F = self.tension(0) - self.tension(1)
                if self.human is not None:
                    tgt = self.human(self.t)
                    if tgt is not None:
                        F += max(-8.0, min(8.0, 40.0 * (tgt - self.q) - 2.0 * self.qd))
                F -= 1.0 + 3.0 * self.q                           # 펴지려는 힘 (편 자세 q = 0 에서는 아래의 0~1 제한이 받침 노릇)
                F -= 1.0 * self.qd
                if abs(self.qd) < 1e-3 and abs(F) < 1.2:
                    self.qd = 0.0
                else:
                    F -= math.copysign(1.2, self.qd if self.qd else F)
                    self.qd += 5.0 * F * h
                self.q = max(0.0, min(1.0, self.q + self.qd * h))
                if self.q in (0.0, 1.0):
                    self.qd = 0.0
            for i, m in enumerate((self.f.flex, self.f.ext)):
                m.deg_raw = self.th[i] * getattr(m, "enc_sign", 1)

    sd.SimRig = SimRig2
    print("[sim2] 장갑에서 본 마찰·문턱을 넣은 가상 손가락")
    return SimRig2
