"""
hand_fit.py — 등록한 손 뼈대를 모든 카메라의 마커 관측(광선)에 직접 끼워 맞춤 (2026-12-03, 시험판. numpy 만 씀)

지금 방식(common_hand_geom_v2.HandModel)은 마커마다 3D 점을 먼저 만들고(삼각측량, 안 되면 한 카메라 depth·추정) 그 점들로 각도를 잰다.
한 카메라로만 보이는 마커의 3D 가 틀리면 뼈대가 엉뚱해지고, 손바닥 방향을 간격이 좁은 세 점으로 정해서 MCP 각도가 손목 회전에 민감했다.

여기서는 순서를 바꾼다: 뼈대(치수 고정) → 각 카메라에서 보일 위치 예측 → 검출된 마커와 맞춤.
  · 변수: 손 전체의 방향 R·위치 t (6) + 검지·중지 각각 [MCP 굽힘, MCP 벌림, PIP, DIP] (8) = 14 개. 엄지는 마디 길이를 지키는 점 3개 (9).
  · 마디 길이·손바닥 치수는 O(편 손)에서 등록한 값 그대로 → 마디가 늘어나거나 관절이 거꾸로 꺾인 모양은 나올 수 없다.
    (굽히면 관절 위 마커 사이가 늘어나는 것은 L = L0 + STRETCH_H·(tan(θa/2) + tan(θb/2)) 로 넣음. 녹화에서 90° 에 5~10 mm)
  · 관측 = 카메라 중심에서 마커 방향으로 가는 광선. 오차 = 뼈대 점과 광선 사이 거리 [mm]. depth 는 쓰지 않는다 (작은 마커에서 자주 틀림).
    한 카메라로만 보이는 마커도 그대로 쓰인다. 두 카메라면 저절로 삼각측량과 같은 효과.
  · 어느 검출이 어느 마커인가: 뼈대의 예측 위치에 가장 가까운 같은 색 검출 (두 손을 한꺼번에, 카메라마다). 손 나누기·순서 정하기가 따로 없다.
  · 각도: 검지·중지는 변수 θ 가 곧 '편 손 기준 굽힘각'(rel). 손바닥 방향은 손가락 마커 전체가 같이 정한다.

쓰는 법 (재생 도구 vision_replay.py / step4 --fit 가 같은 식으로 부름)
    fit = MultiFit(["H1", "H2"], back_colors=["red", "green"])
    fit.register(i, hand_model)            # O 등록이 끝난 직후, 마커가 다 보이는 편 손에서
    fit.step(obs)                          # obs = {카메라 이름: {색: [dict(o=카메라 위치, d=방향 단위벡터)]}}  (기준 카메라 좌표, mm)
    fit.hands[i].rel_deg("index") → [MCP, PIP, DIP],  .points("index") → (4,3) 손끝→뿌리,  .est("index") → [bool]*3,  .ok
"""
import math

import numpy as np

HINGE = ("index", "middle")
COLOR = {"thumb": "pink", "index": "blue", "middle": "yellow"}
STRETCH_H = 4.0                      # mm   굽힘에 따라 마커 사이가 늘어나는 양의 계수
LIM = np.radians([[-35, 105], [-20, 20], [-20, 120], [-25, 100]])      # MCP 굽힘, MCP 벌림, PIP, DIP (편 손 기준)
HUBER = 6.0                          # mm   이보다 먼 관측은 덜 믿음 (잘못 짝지은 검출)
GATE = 28.0                          # mm   예측 위치에서 이 안의 검출만 그 마커로 봄
GATE_LOST = 55.0                     # mm   놓친 뒤 다시 잡을 때
W_TIME_Q = 60.0                      # 관절각이 직전 예측에서 벗어나는 것에 대한 약한 벌점 [mm²/rad²] (관측이 없는 관절을 붙잡아 둠)
W_ABD = 400.0                        # 벌림각을 0 쪽으로 [mm²/rad²]
W_LEN = 4.0                          # 엄지 마디 길이 지키기 (가중)
ITERS = 6
MISS_EST = 3                         # 관절에 쓰인 마커가 이 프레임 넘게 안 보이면 그 각도는 '추정'


def unit(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def rod(axis, ang):
    """축(단위벡터) 둘레 회전 행렬"""
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def kabsch(A, B):
    """A(로컬) → B(세계) 로 가는 R, t  (B ≈ R A + t)"""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


class HandFit:
    """손 하나. 마커 번호: 0 손등, 1~4 검지 MCP·PIP·DIP·TIP, 5~8 중지 MCP·PIP·DIP·TIP, 9~11 엄지 MCP·IP·TIP"""
    NM = 12

    def __init__(self, name, back_color):
        self.name, self.back_color = name, back_color
        self.ready = False
        self.colors = [back_color] + [COLOR["index"]] * 4 + [COLOR["middle"]] * 4 + [COLOR["thumb"]] * 3

    # ------------------------------------------------------------------ 등록
    def register(self, m):
        """m: HandModel (O 등록 직후. 손등 마커와 검지·중지 마커가 모두 실제로 보이는 편 손). 성공하면 True"""
        if m.ref is None or not all(k in m.tmpl for k in HINGE) or m.axis is None:
            return False
        if not all(np.isfinite(m.pts[k]).all() for k in HINGE):
            return False
        B = np.asarray(m.ref, float)
        self.mcp, self.L0, self.drest = [], [], []
        for k in HINGE:
            C = m.pts[k][::-1] - B                         # 뿌리 → 손끝, 손등 마커 기준 (등록 순간의 좌표 = 로컬 좌표)
            v = np.diff(C, axis=0)
            L = np.linalg.norm(v, axis=1)
            self.mcp.append(C[0].copy())
            self.L0.append(np.asarray(m.tmpl[k]["seglen"], float)[::-1].copy())     # 뿌리쪽 마디부터
            self.drest.append(v / L[:, None])
        self.a = unit(np.asarray(m.axis, float))           # 굽힘 축 (부호 포함: 굽힘이 +)
        f0 = unit(self.drest[0][0] + self.drest[1][0])
        self.n = unit(np.cross(self.a, f0))                # 벌림 축 (손바닥 법선 쪽)
        self._Nx = skew(self.n)
        self.drest = [np.asarray(x, float) for x in self.drest]
        self.R, self.t = np.eye(3), B.copy()
        self.q = np.zeros(8)
        self.qd = np.zeros(8)
        self.open_deg = {k: [float(x) if np.isfinite(x) else 0.0 for x in m.angles_raw[k]] for k in ("thumb",) + HINGE}
        # 엄지: 점 3개 (뿌리 → 손끝), 마디 길이만 지킴
        self.th_ok = "thumb" in m.tmpl and np.isfinite(m.pts["thumb"]).all()
        if self.th_ok:
            self.T = m.pts["thumb"][::-1].copy()
            self.TL = np.asarray(m.tmpl["thumb"]["seglen"], float)[::-1].copy()
            self.th_palm = float(m.tmpl["thumb"]["palm_d"])
        else:
            self.T = np.full((3, 3), np.nan)
        self.miss = np.zeros(self.NM, int)                 # 마커별: 연속으로 관측이 없던 프레임 수
        self.nview = np.zeros(self.NM, int)
        self.rms, self.nobs, self.bad = 0.0, 0, 0
        self.ok, self.ready = True, True
        self.X = self.fk()[0]
        return True

    # ------------------------------------------------------------------ 뼈대 → 점
    def seg_len(self, f, q4):
        th = np.clip(q4[[0, 2, 3]], -0.6, 2.2)             # MCP, PIP, DIP 굽힘
        tn = np.tan(th / 2.0)
        L = self.L0[f] + STRETCH_H * np.array([tn[0] + tn[1], tn[1] + tn[2], tn[2]])
        dL = STRETCH_H * 0.5 / np.cos(th / 2.0) ** 2       # d tan(θ/2)/dθ × h
        return L, dL

    def fk(self, R=None, t=None, q=None, jac=False):
        """점 9개 (손등, 검지 4, 중지 4) 의 세계 좌표. jac=True 면 (9,3,14) 도: [회전 3, 이동 3, 관절 8]"""
        R = self.R if R is None else R
        t = self.t if t is None else t
        q = self.q if q is None else q
        X = np.zeros((9, 3))
        J = np.zeros((9, 3, 14)) if jac else None
        X[0] = t
        Aw = skew(R @ self.a) if jac else None             # aw × v = Aw @ v  (np.cross 는 작은 벡터에서 매우 느림)
        Nx = self._Nx
        for f in range(2):
            o = 4 * f
            th1, ab, th2, th3 = (float(x) for x in q[o:o + 4])
            L, dL = self.seg_len(f, q[o:o + 4])
            Rn = rod(self.n, ab)
            cum = (th1, th1 + th2, th1 + th2 + th3)
            base = 1 + 4 * f
            X[base] = t + R @ self.mcp[f]
            DR = self.drest[f] @ Rn.T                       # (3,3) 행마다 Rn @ drest_s
            d, g = [], []
            for s in range(3):
                RRa = R @ rod(self.a, cum[s])
                d.append(RRa @ DR[s])
                if jac:
                    g.append(RRa @ (Nx @ DR[s]))
                X[base + s + 1] = X[base + s] + L[s] * d[s]
            if jac:
                # 굽힘각: 그 관절보다 먼 점들이 축 둘레로 돈다
                for jn, col in ((0, 6 + o), (1, 6 + o + 2), (2, 6 + o + 3)):          # MCP, PIP, DIP 굽힘
                    V = X[base + jn + 1:base + 4] - X[base + jn]
                    J[base + jn + 1:base + 4, :, col] = V @ Aw.T
                # 늘어남: 마디 s 의 길이는 양 끝 관절각에 따라 변함 → 그 마디보다 먼 점들이 d[s] 방향으로 밀림
                for s, ends in ((0, (0, 1)), (1, (1, 2)), (2, (2,))):
                    for jn in ends:
                        J[base + s + 1:base + 4, :, 6 + o + (0, 2, 3)[jn]] += dL[jn] * d[s]
                acc = np.zeros(3)                           # 벌림
                for s in range(3):
                    acc = acc + L[s] * g[s]
                    J[base + s + 1, :, 6 + o + 1] = acc
        if jac:
            r = X - t                                       # 회전: δX = ω × r  →  −skew(r)
            J[:, 0, 1], J[:, 0, 2] = r[:, 2], -r[:, 1]
            J[:, 1, 0], J[:, 1, 2] = -r[:, 2], r[:, 0]
            J[:, 2, 0], J[:, 2, 1] = r[:, 1], -r[:, 0]
            J[:, 0, 3] = J[:, 1, 4] = J[:, 2, 5] = 1.0
        return X, J

    def predict(self, dt):
        """다음 프레임에서 마커가 있을 곳 (짝짓기용). 관절 속도로 조금 앞당김."""
        qp = np.clip(self.q + self.qd * min(dt, 0.05), LIM[[0, 1, 2, 3] * 2, 0], LIM[[0, 1, 2, 3] * 2, 1])
        X = self.fk(q=qp)[0]
        return np.vstack([X, self.T])

    # ------------------------------------------------------------------ 맞추기
    def solve(self, obs, dt, iters=ITERS):
        """obs: [(마커 번호, o, d)]. 관측에 맞게 R, t, q 와 엄지 점을 갱신."""
        hin = [(i, o, d) for (i, o, d) in obs if i < 9]
        thb = [(i - 9, o, d) for (i, o, d) in obs if i >= 9]
        seen = np.zeros(self.NM, int)
        for (i, _, _) in obs:
            seen[i] += 1
        self.nview = seen
        self.miss = np.where(seen > 0, 0, self.miss + 1)
        q_pred = np.clip(self.q + self.qd * min(dt, 0.05), LIM[[0, 1, 2, 3] * 2, 0], LIM[[0, 1, 2, 3] * 2, 1])
        q_old = self.q.copy()
        R, t, q = self.R.copy(), self.t.copy(), q_pred.copy()
        t_old = t.copy()
        nh = len(hin)
        self.nobs = nh
        if nh >= 3:
            idx = np.array([h[0] for h in hin])
            O = np.array([h[1] for h in hin])
            Dr = np.array([h[2] for h in hin])
            lam = 1e-3

            def cost_of(R_, t_, q_, want_jac):
                X, J = self.fk(R_, t_, q_, jac=want_jac)
                v = X[idx] - O
                r = v - Dr * np.sum(v * Dr, axis=1, keepdims=True)            # 광선에 수직인 성분
                rn = np.linalg.norm(r, axis=1)
                w = np.where(rn <= HUBER, 1.0, HUBER / np.maximum(rn, 1e-9))
                c = float(np.sum(np.where(rn <= HUBER, 0.5 * rn ** 2, HUBER * (rn - 0.5 * HUBER))))
                c += 0.5 * W_TIME_Q * float(np.sum((q_ - q_pred) ** 2)) + 0.5 * W_ABD * float(q_[1] ** 2 + q_[5] ** 2)
                return c, r, w, J, rn

            c0, r, w, J, rn = cost_of(R, t, q, True)
            for _ in range(iters):
                Ji = J[idx]                                                    # (n,3,14)
                Jp = Ji - Dr[:, :, None] * np.einsum("nk,nkj->nj", Dr, Ji)[:, None, :]
                H = np.einsum("n,nki,nkj->ij", w, Jp, Jp)
                g = np.einsum("n,nki,nk->i", w, Jp, r)
                for j in range(8):
                    H[6 + j, 6 + j] += W_TIME_Q
                    g[6 + j] += W_TIME_Q * (q[j] - q_pred[j])
                for j in (1, 5):
                    H[6 + j, 6 + j] += W_ABD
                    g[6 + j] += W_ABD * q[j]
                done = False
                for _try in range(4):
                    A = H + lam * np.diag(np.diag(H)) + 1e-6 * np.eye(14)
                    try:
                        dx = -np.linalg.solve(A, g)
                    except np.linalg.LinAlgError:
                        lam *= 10
                        continue
                    wv = dx[0:3]
                    ang = float(np.linalg.norm(wv))
                    R2 = (rod(wv / ang, ang) @ R) if ang > 1e-9 else R
                    t2 = t + dx[3:6]
                    q2 = np.clip(q + dx[6:], LIM[[0, 1, 2, 3] * 2, 0], LIM[[0, 1, 2, 3] * 2, 1])
                    c1, r1, w1, J1, rn1 = cost_of(R2, t2, q2, True)
                    if c1 < c0:
                        step = float(np.linalg.norm(dx))
                        R, t, q, c0, r, w, J, rn = R2, t2, q2, c1, r1, w1, J1, rn1
                        lam = max(lam * 0.3, 1e-6)
                        done = step < 1e-4
                        break
                    lam *= 10
                else:
                    break
                if done:
                    break
            self.rms = float(np.sqrt(np.mean(np.minimum(rn, 3 * HUBER) ** 2)))
            self.R, self.t, self.q = R, t, q
        else:
            self.rms = float("nan")
        if dt > 1e-4:
            self.qd += min(1.0, dt / 0.08) * ((self.q - q_old) / dt - self.qd)
            self.qd = np.clip(self.qd, -12.0, 12.0)
        self.X = self.fk()[0]
        # 상태: 손바닥 쪽 마커(손등·MCP 둘)와 손가락 마커가 어느 정도 보이고 오차가 작아야 '맞춤 성공'
        n_seen = int((seen[:9] > 0).sum())
        good = nh >= 4 and n_seen >= 4 and self.rms == self.rms and self.rms < 7.0
        self.bad = 0 if good else self.bad + 1
        self.ok = self.bad <= 6
        # ---- 엄지: 점 3개를 광선에 맞추되 마디 길이를 지킴. 관측이 없으면 손과 같이 움직임
        if self.th_ok:
            self.T = self.T + (self.t - t_old)
            if thb:
                P = self.T.copy()
                P0 = P.copy()
                for _ in range(5):
                    H = np.zeros((9, 9))
                    g = np.zeros(9)
                    for (i, o, d) in thb:
                        v = P[i] - o
                        r_ = v - d * float(np.dot(v, d))
                        rn_ = float(np.linalg.norm(r_))
                        w_ = 1.0 if rn_ <= HUBER else HUBER / rn_
                        Pd = np.eye(3) - np.outer(d, d)
                        H[3 * i:3 * i + 3, 3 * i:3 * i + 3] += w_ * Pd
                        g[3 * i:3 * i + 3] += w_ * r_
                    for s in range(2):                                         # 마디 길이
                        e = P[s + 1] - P[s]
                        L = float(np.linalg.norm(e))
                        if L < 1e-6:
                            continue
                        u = e / L
                        res = L - self.TL[s]
                        Jl = np.zeros(9)
                        Jl[3 * s:3 * s + 3], Jl[3 * s + 3:3 * s + 6] = -u, u
                        H += W_LEN * np.outer(Jl, Jl)
                        g += W_LEN * res * Jl
                    H += 0.15 * np.eye(9)                                      # 직전 위치에서 크게 벗어나지 않게
                    g += 0.15 * (P - P0).ravel()
                    try:
                        P = P - np.linalg.solve(H, g).reshape(3, 3)
                    except np.linalg.LinAlgError:
                        break
                self.T = P

    def reinit(self, m):
        """놓쳤을 때: HandModel 이 손바닥 세 점(손등, 검지 MCP, 중지 MCP)을 이번 프레임에 실제로 봤으면 그 자세에서 다시 시작"""
        if m.ref is None or m.ref_miss > 0:
            return False
        W = [np.asarray(m.ref, float)]
        for k in HINGE:
            if m.miss[k][-1] > 0 or m.src[k][-1] != "stereo":
                return False
            W.append(m.pts[k][-1])
        A = np.array([np.zeros(3), self.mcp[0], self.mcp[1]])
        W = np.array(W)
        if abs(np.linalg.norm(W[1] - W[2]) - np.linalg.norm(A[1] - A[2])) > 3.0:
            return False
        # 세 점만으로는 회전 하나가 약하게 정해진다 → 손가락 뿌리 마디 방향(PIP)도 같이 (굽힘은 축 둘레라 축 방향 성분은 유지됨)
        self.R, self.t = kabsch(A, W)
        self.t = W[0] - self.R @ A[0]
        self.qd[:] = 0.0
        for f, k in enumerate(HINGE):
            a = m.angles_raw[k]
            if all(np.isfinite(x) for x in a):
                self.q[4 * f + 0] = math.radians(a[0] - self.open_deg[k][0])
                self.q[4 * f + 2] = math.radians(a[1] - self.open_deg[k][1])
                self.q[4 * f + 3] = math.radians(a[2] - self.open_deg[k][2])
        self.q = np.clip(self.q, LIM[[0, 1, 2, 3] * 2, 0], LIM[[0, 1, 2, 3] * 2, 1])
        if self.th_ok and np.isfinite(m.pts["thumb"]).all():
            self.T = m.pts["thumb"][::-1].copy()
        self.bad, self.ok = 0, True
        self.X = self.fk()[0]
        return True

    # ------------------------------------------------------------------ 결과
    def rel_deg(self, k):
        """편 손 기준 굽힘각 [deg] (뿌리 관절부터). 엄지는 예전과 같은 정의(크기)에서 편 손 값을 뺀 것."""
        if k in HINGE:
            f = HINGE.index(k)
            return [float(math.degrees(self.q[4 * f + j])) for j in (0, 2, 3)]
        a = self.thumb_deg()
        return [a[j] - self.open_deg["thumb"][j] for j in range(2)]

    def thumb_deg(self):
        if not self.th_ok:
            return [float("nan")] * 2
        B, T = self.t, self.T
        out = []
        for u, v in ((T[0] - B, T[1] - T[0]), (T[1] - T[0], T[2] - T[1])):
            c = float(np.dot(u, v) / max(np.linalg.norm(u) * np.linalg.norm(v), 1e-9))
            out.append(math.degrees(math.acos(max(-1.0, min(1.0, c)))))
        return out

    def deg(self, k):
        """예전 정의의 '원래 각도' 와 같은 눈금 (rel + 편 손 값) — 기존 기록·O 기준과 그대로 호환"""
        if k == "thumb":
            return self.thumb_deg()
        return [r + o for r, o in zip(self.rel_deg(k), self.open_deg[k])]

    def points(self, k):
        """손끝 → 뿌리 (HandModel.pts 와 같은 순서)"""
        if k == "thumb":
            return self.T[::-1].copy()
        f = HINGE.index(k)
        return self.X[1 + 4 * f:5 + 4 * f][::-1].copy()

    def est(self, k):
        """관절별 '추정' 표시: 그 각도를 정하는 마커가 한동안 안 보였거나 맞춤이 실패한 상태"""
        if k == "thumb":
            ms = self.miss[9:12]
            e = [bool(ms[0] > MISS_EST or ms[1] > MISS_EST or self.miss[0] > MISS_EST), bool(ms[1] > MISS_EST or ms[2] > MISS_EST or ms[0] > MISS_EST)]
            return [x or not self.ok for x in e]
        f = HINGE.index(k)
        ms = self.miss[1 + 4 * f:5 + 4 * f]                 # MCP, PIP, DIP, TIP
        palm = int(self.miss[0] <= MISS_EST) + int(self.miss[1] <= MISS_EST) + int(self.miss[5] <= MISS_EST)
        e = [bool(ms[1] > MISS_EST or palm < 2), bool(ms[2] > MISS_EST or ms[1] > MISS_EST), bool(ms[3] > MISS_EST or ms[2] > MISS_EST)]
        return [x or not self.ok for x in e]


class MultiFit:
    def __init__(self, names, back_colors):
        self.hands = [HandFit(n, c) for n, c in zip(names, back_colors)]
        self.t_last = None
        self.lost = [0] * len(self.hands)

    def register(self, i, m):
        return self.hands[i].register(m)

    def step(self, obs, t, models=None):
        """obs: {카메라: {색: [dict(o, d, ...)]}}.  models: HandModel 목록 (놓쳤을 때 다시 시작하는 데만 씀)"""
        dt = 0.02 if self.t_last is None else float(np.clip(t - self.t_last, 0.004, 0.2))
        self.t_last = t
        act = [h for h in self.hands if h.ready]
        if not act:
            return
        for hi, h in enumerate(self.hands):
            if h.ready and not h.ok and models is not None and h.reinit(models[hi]):
                self.lost[hi] = 4                               # 다시 잡은 직후 몇 프레임은 넓게 찾음
        for rnd in range(2):
            pred = [(h.predict(dt) if rnd == 0 else np.vstack([h.X, h.T])) for h in act]
            assign = [[] for _ in act]
            for cam, cols in obs.items():
                for col, L in cols.items():
                    cand = [(a, i) for a, h in enumerate(act) for i in range(h.NM) if h.colors[i] == col and np.isfinite(pred[a][i]).all()]
                    if not cand or not L:
                        continue
                    P = np.array([pred[a][i] for a, i in cand])
                    O = np.array([o["o"] for o in L])
                    D = np.array([o["d"] for o in L])
                    v = P[None, :, :] - O[:, None, :]
                    dist = np.linalg.norm(v - D[:, None, :] * np.sum(v * D[:, None, :], axis=2, keepdims=True), axis=2)      # (검출, 마커)
                    gate = np.array([GATE_LOST if (self.lost[self.hands.index(act[a])] > 0 or not act[a].ok) else GATE for a, _ in cand])
                    order = np.argsort(dist, axis=None)
                    ub, uc = set(), set()
                    for flat in order:
                        b, c = divmod(int(flat), len(cand))
                        if dist[b, c] > gate[c]:
                            if dist[b, c] > GATE_LOST:
                                break
                            continue
                        if b in ub or c in uc:
                            continue
                        ub.add(b)
                        uc.add(c)
                        a, i = cand[c]
                        assign[a].append((i, O[b], D[b]))
            if rnd == 0:
                for h, ob in zip(act, assign):
                    hx = (h.R.copy(), h.t.copy(), h.q.copy(), h.qd.copy(), h.T.copy(), h.miss.copy(), h.bad)
                    h.solve(ob, dt, iters=3)                    # 첫 번째는 짝짓기를 고치기 위한 대략적인 맞춤
                    h._undo = hx
            else:
                for h, ob in zip(act, assign):                  # 맞춘 자세로 다시 짝지어 한 번 더 (처음 상태에서 다시 풂)
                    h.R, h.t, h.q, h.qd, h.T, h.miss, h.bad = h._undo
                    h.solve(ob, dt)
        self.lost = [max(0, x - 1) for x in self.lost]
