"""
pip_color.py — PIP 마커를 '다른 색'으로 구분하는 손 모델 (2026-12-16).

  마커:  엄지 = 핑크 2 (MCP, 손끝) + 주황 1 (IP)      검지 = 파랑 3 (MCP, DIP, 손끝) + 연두 1 (PIP)
         중지 = 노랑 3 (MCP, DIP, 손끝) + 청보라 1 (PIP)                       (색 이름은 pip_markers.PIP_COLOR)

  지금까지는 한 손가락의 마커가 모두 같은 색이라, 어느 점이 어느 관절인지는 '거리·직전 위치·검은 띠 점수'로 추정했고
  그래서 순서가 꼬이는 일이 있었다. PIP 마커만 색이 다르면 그 점은 색만으로 PIP 임을 안다.

  규칙 (이 파일이 지키는 것)
    (1) PIP 색으로 잡힌 점은 그 손가락의 PIP 칸(엄지는 IP 칸)에만 들어간다.
    (2) 손가락 색(핑크/파랑/노랑)으로 잡힌 점은 PIP 칸에 들어가지 못한다.
        → PIP 마커가 가려진 동안에는 PIP 칸이 다른 마커로 채워지지 않고 '잠깐 가려짐 → 안 보임' 으로 표시된다.
    (3) 나머지 칸(MCP, DIP, 손끝)의 순서는 예전과 같은 비용(마디 길이, 직전 위치, 관절 꺾임 한계, 손등 거리)으로 정하되
        PIP 가 고정되어 있으므로 경우의 수가 4! = 24 → 3! = 6 (엄지 3! = 6 → 2) 으로 줄어든다.

  common_hand_geom_v2.py (1129 폴더) 는 고치지 않는다.
    · HandModel 을 상속해 넘겨주는 점을 손보고(update), 칸 배정 함수 둘(_assign_tmpl, order_chain)만 규칙을 넣은 사본으로 바꾼다.
      _assign_tmpl / order_chain_pin 은 common_hand_geom_v2 (2026-12-05 판) 의 같은 이름 함수를 옮겨 와 규칙 (1)(2) 를 넣은 것.
    · order_chain 은 모듈 함수라서 G.order_chain 을 이 파일의 것으로 바꿔 끼운다. 이 손 모델이 update 하는 동안에만
      규칙이 적용되고 (_CTX), 그 밖에서는 원래 함수가 그대로 불린다.
  pip_on = False 이면 예전 모델(thumb_gate.GatedHandModel)과 똑같이 동작한다.
"""
import itertools

import numpy as np

from pip_markers import PIP_COLOR                 # (1129 폴더를 import 경로에 넣어 준다 → 아래 두 줄보다 먼저)
import common_hand_geom_v2 as G                   # noqa: E402
from thumb_gate import GatedHandModel             # noqa: E402

PIN_BAND = 1.0          # PIP 색 점에 붙여 넘기는 '띠 점수' (검지·중지). HandModel 의 '띠가 보인 점은 PIP 칸에만' 규칙을 그대로 쓴다
SAME = 1e-6             # 같은 점으로 보는 거리 [mm]
PIN_RAY_TOL = 1.5       # PIP 색 광선 위의 점으로 보는 거리 [mm]
DUP_TOL = 8.0           # PIP 색 점에서 이 거리 안의 손가락 색 점 = 같은 마커가 두 색으로 잡힌 것 → 버림 (마커끼리는 10 mm 이상 떨어져 있음)
THUMB_PALM_TOL = 15.0   # 엄지 뿌리 ~ 손등 마커 거리 허용 [mm] (HandModel._tmpl_cost 와 같은 값)

_CTX = None             # update 하는 동안: dict(model, tags={점의 바이트: (손가락, PIP 색인가)})
_orig_order_chain = G.order_chain


def _key(p):
    return np.asarray(p, float).tobytes()


def _dist(a, b):
    return float(G._norm(np.asarray(a, float) - np.asarray(b, float)))


def order_chain_pin(P, n, pins, prev=None, ref=None, w_prev=0.5, gate=35.0, pen=None, seglen=None, anat=None, root=None, kmax=None):
    """common_hand_geom_v2.order_chain 과 같은 비용으로 순서를 고르되, PIP 칸(n-2)에는 pins(PIP 색 점의 번호)만,
    다른 칸에는 나머지 점만 넣는다.  반환 idx (n,) 손끝→뿌리 칸마다 P 의 번호 또는 -1.
    root = (손등 마커 위치, 등록한 손등~뿌리 거리, 허용 mm) 를 주면 뿌리 칸 점이 그 거리에 있는지도 본다 (엄지의 MCP↔손끝 구분)."""
    P = np.asarray(P, float).reshape(-1, 3)
    k, jp = len(P), n - 2
    idx = np.full(n, -1)
    if k == 0:
        return idx
    okp = None if prev is None else np.isfinite(prev).all(1)
    has_prev = okp is not None and okp.sum() >= 2
    pen = [0.0] * k if pen is None else list(pen)
    pins = [int(i) for i in pins]
    norm = [i for i in range(k) if i not in pins]
    kmax = n + 1 if kmax is None else kmax
    if len(norm) > kmax:                                      # 후보가 너무 많으면 믿을 만하고 가까운 것부터
        if has_prev:
            near = np.min(G._norm(P[:, None, :] - prev[okp][None, :, :], axis=2), axis=1)
        elif ref is not None and G.finite(ref):
            near = G._norm(P - ref, axis=1) * 0.2
        else:
            near = np.zeros(k)
        norm = sorted(norm, key=lambda i: pen[i] + float(near[i]))[:kmax]
    D = G._norm(P[:, None, :] - P[None, :, :], axis=2).tolist()
    DP = okl = None
    if has_prev:
        DP = np.minimum(G._norm(P[:, None, :] - np.nan_to_num(prev)[None, :, :], axis=2), 40.0).tolist()
        okl = [bool(x) for x in okp]
    if pins and len(norm) >= n - 1:                           # 다 보임: PIP 칸은 PIP 색 점, 나머지 칸의 순서만 고른다
        sl = None if seglen is None else [float(x) for x in seglen]
        wl = 0.3 if sl is not None else 1.0
        Pl = list(P)
        tab = G._anat_tables(Pl, anat) if anat else None
        best_c, best_p = None, None
        for ip in pins:
            for sub in itertools.combinations(norm, n - 1):
                for pm in itertools.permutations(sub):
                    perm = pm[:jp] + (ip,) + pm[jp:]
                    c = G.anat_cost(Pl, perm, anat, tab) if anat else 0.0
                    for j in range(n - 1):
                        L = D[perm[j]][perm[j + 1]]
                        c += wl * L
                        if sl is not None:
                            c += 3.0 * max(0.0, sl[j] - L) + 1.0 * max(0.0, L - sl[j] * 1.35)
                    for j in range(n):
                        c += pen[perm[j]]
                        if has_prev and okl[j]:
                            c += w_prev * DP[perm[j]][j]
                    if root is not None:
                        c += G.ANAT_W_PALM * max(0.0, abs(_dist(P[perm[-1]], root[0]) - root[1]) - root[2])
                    if best_c is None or c < best_c:
                        best_c, best_p = c, list(perm)
        perm = best_p
        if n == 3 and not has_prev and sl is None and root is None and ref is not None and G.finite(ref):
            if _dist(P[perm[0]], ref) < _dist(P[perm[-1]], ref):
                perm = perm[::-1]                             # 엄지, 아무 정보도 없을 때: 손끝 = 손등 마커에서 먼 끝 (PIP 는 가운데 그대로)
        return np.array(perm)
    # 일부만 보임: 직전 위치가 있어야 번호를 안다 (원래 함수와 같음). PIP 색 점은 직전 위치와 상관없이 PIP 칸.
    if not has_prev:
        return idx
    if pins:
        idx[jp] = min(pins, key=lambda i: pen[i] + (DP[i][jp] if okl[jp] else 0.0))
    labels = [j for j in range(n) if okp[j] and j != jp]
    best = None
    for kk in range(min(len(norm), len(labels)), 0, -1):
        for pts in itertools.combinations(norm, kk):
            for lab in itertools.permutations(labels, kk):
                d = [DP[pts[i]][lab[i]] for i in range(kk)]
                if max(d) > gate:
                    continue
                c = sum(d) + sum(pen[i] for i in pts)
                if best is None or c < best[0]:
                    best = (c, pts, lab)
        if best is not None:
            break
    if best is not None:
        for i, j in zip(best[1], best[2]):
            idx[j] = i
    return idx


def _order_chain(P, n, prev=None, ref=None, w_prev=0.5, gate=35.0, pen=None, seglen=None, kmax=None, anat=None):
    """G.order_chain 자리에 끼우는 함수. PipHandModel 이 update 하는 중이고, 넘어온 점들이 PIP 색을 쓰는 한 손가락의 것이면
    order_chain_pin 으로, 아니면 원래 함수로."""
    ctx = _CTX
    if ctx is not None and len(P):
        tags = [ctx["tags"].get(_key(p)) for p in P]
        if all(t is not None for t in tags) and len({t[0] for t in tags}) == 1:
            k = tags[0][0]
            return order_chain_pin(P, n, [i for i, t in enumerate(tags) if t[1]], prev, ref, w_prev, gate, pen, seglen, anat,
                                   root=ctx["model"]._root_hint(k))
    return _orig_order_chain(P, n, prev, ref, w_prev, gate, pen, seglen, kmax, anat)


G.order_chain = _order_chain


class PipHandModel(GatedHandModel):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.pip_on = False                                   # vision_1213 이 켠다 (--pip-colors)
        self.pip_color = dict(PIP_COLOR)                      # 손가락 → PIP 마커 색
        self._pin = {}                                        # 이번 프레임: 손가락 → dict(jp, p=PIP 색 점 또는 None, ray=PIP 색 광선 또는 None)
        self.pin_stat = {f["key"]: dict(point=0, ray=0, none=0) for f in self.fingers}     # PIP 색을 본 방법별 프레임 수 (확인용)

    # ------------------------------------------------------------------ 넘겨줄 점 정리
    def update(self, fused, ref_pt=None, rays=None, t=None):
        """fused / rays 에는 손가락 색과 PIP 색이 따로 들어온다 ({색: [...]}).
        PIP 색 점 하나를 골라 그 손가락 색 목록에 합쳐서 HandModel 에 넘기고, 어느 점이 PIP 색이었는지는 _pin / _CTX 에 적어 둔다."""
        global _CTX
        if not self.pip_on:
            return super().update(fused, ref_pt, rays, t)
        self.band_on = True                                   # HandModel 의 '띠 = PIP 칸' 규칙을 PIP 색 점에 쓴다
        fused, rays = dict(fused), dict(rays or {})
        tags, self._pin = {}, {}
        ref_ok = self.ref is not None and self.ref_miss <= self.hold
        for f in self.fingers:
            k, col, n = f["key"], f["color"], f["n"]
            pc = self.pip_color.get(k)
            if not pc:
                continue
            jp = n - 2
            pin_pts = list(fused.pop(pc, None) or [])
            pin_rays = list(rays.pop(pc, None) or [])
            if ref_ok:                                        # 이 손가락이 닿을 수 없는 곳의 것은 다른 손의 마커
                lim = self._reach(k)
                pin_pts = [o for o in pin_pts if _dist(o["p"], self.ref) <= lim]
                pin_rays = [r_ for r_ in pin_rays if G.ray_dist(self.ref, r_["o"], r_["d"]) <= lim]
            fresh = [j for j in range(n) if G.finite(self.pts[k][j]) and self.miss[k][j] <= self.hold]
            tracking = len(fresh) >= 2                        # HandModel 은 추적 중이면 '약한 점'(옆 카메라 depth)을 안 쓴다
            anchor = self.pts[k][jp] if jp in fresh else (np.mean([self.pts[k][j] for j in fresh], axis=0) if fresh else None)
            sel = None
            if pin_pts:
                sel = min(pin_pts, key=lambda o: (bool(o.get("weak")), anchor is not None and _dist(o["p"], anchor) > 45.0,
                                                  o.get("src") != "stereo", 0.0 if anchor is None else _dist(o["p"], anchor)))
            use_pt = sel is not None and not (sel.get("weak") and tracking)
            pin_p = np.asarray(sel["p"], float).copy() if use_pt else None
            plain = []
            for o in fused.get(col, None) or []:
                p = np.asarray(o["p"], float)
                if pin_p is not None and _dist(p, pin_p) <= DUP_TOL:
                    continue                                  # PIP 마커가 손가락 색으로도 잡힌 것
                plain.append(dict(o, p=p, band=0.0))
                tags[_key(p)] = (k, False)
            if pin_p is not None:
                plain.append(dict(sel, p=pin_p, band=PIN_BAND if k in G.HINGE_FINGERS else 0.0))
                tags[_key(pin_p)] = (k, True)
            fused[col] = plain
            rays[col] = [dict(r_, band=0.0) for r_ in rays.get(col, None) or []]
            ray = None
            if pin_p is None and pin_rays:                    # 점으로는 못 쓰고 광선만 있음 → _chain_from_rays 에서 PIP 칸에만 씀
                ray = min(pin_rays, key=lambda r_: 0.0 if anchor is None else G.ray_dist(anchor, r_["o"], r_["d"]))
            self._pin[k] = dict(jp=jp, p=pin_p, ray=ray)
            self.pin_stat[k]["point" if pin_p is not None else ("ray" if ray is not None else "none")] += 1
        _CTX = dict(model=self, tags=tags)
        try:
            return super().update(fused, ref_pt, rays, t)
        finally:
            _CTX = None

    def _root_hint(self, k):
        """엄지: 등록(O)한 손등~MCP 거리 → order_chain_pin 이 MCP 와 손끝을 가릴 때 쓴다. 검지·중지는 HandModel 의 해부학 조건이 이미 본다."""
        if k in G.HINGE_FINGERS or k not in self.tmpl or self.ref is None or self.ref_miss > self.hold:
            return None
        return (self.ref.copy(), float(self.tmpl[k]["palm_d"]), THUMB_PALM_TOL)

    def _is_pin_evidence(self, pin, X):
        if pin["p"] is not None and _dist(X, pin["p"]) <= SAME:
            return True
        return pin["ray"] is not None and G.ray_dist(X, pin["ray"]["o"], pin["ray"]["d"]) <= PIN_RAY_TOL

    # ------------------------------------------------------------------ 규칙 (1)(2) 를 지키게 하는 곳들
    def _seg_bad(self, k, j, pts, short=6.0, long_frac=0.4):
        """HandModel 이 '이 칸에 이 점을 넣어도 되는가' 를 물을 때 색 규칙을 먼저 본다 (어기면 2 = 무조건 거부)."""
        pin = self._pin.get(k) if self.pip_on else None
        if pin is not None and pts[j] is not None and G.finite(pts[j]):
            X = np.asarray(pts[j], float)
            if j == pin["jp"]:
                if not self._is_pin_evidence(pin, X):
                    return 2                                  # PIP 칸에 손가락 색 점
            elif pin["p"] is not None and _dist(X, pin["p"]) <= SAME:
                return 2                                      # 다른 칸에 PIP 색 점
        return super()._seg_bad(k, j, pts, short, long_frac)

    def _chain_from_rays(self, k, free, idx, stretch=1.08, slots=None):
        """한 카메라만 본 마커(광선)로 칸을 채울 때: PIP 칸은 PIP 색 광선으로만, 손가락 색 광선은 PIP 칸을 건너뛴다."""
        pin = self._pin.get(k) if self.pip_on else None
        if pin is None:
            return super()._chain_from_rays(k, free, idx, stretch, slots)
        jp = pin["jp"]
        if slots is None:
            if idx[jp] == -1 and pin["ray"] is not None:
                super()._chain_from_rays(k, [pin["ray"]], idx, stretch, slots=(jp,))      # 이웃(뿌리 쪽) 점 + 마디 길이 + 광선
                if idx[jp] == -1:
                    self._pin_ray_project(k, jp, pin["ray"], idx)                       # 안 되면 직전 위치를 광선 위로
            slots = tuple(j for j in range(len(idx)) if j != jp)
        return super()._chain_from_rays(k, free, idx, stretch, slots)

    def _pin_ray_project(self, k, jp, ray, idx):
        """HandModel.update 의 '직전 위치에서 15 mm 이내를 지나는 광선 위로 옮기기' 를 PIP 칸·PIP 색 광선에 대해 한다."""
        old = self.pts[k][jp]
        if not G.finite(old) or self.miss[k][jp] > self.hold:
            return
        if G.ray_dist(old, ray["o"], ray["d"]) > 15.0:
            return
        X = ray["o"] + np.dot(old - ray["o"], ray["d"]) * ray["d"]
        trial = [X if i == jp else (self.pts[k][i] if idx[i] >= 0 else None) for i in range(len(idx))]
        if G.HandModel._seg_bad(self, k, jp, trial):
            return
        self.pts[k][jp] = self._filt(old, X)
        self.src[k][jp], self.miss[k][jp] = "ray", 0
        idx[jp] = -2

    def _check_direction(self, k, margin=20.0, frames=10):
        """검지·중지: 사슬을 통째로 뒤집으면 PIP 색 점이 DIP 칸으로 가므로 하지 않는다 (PIP 가 고정이라 뒤집힐 일이 없다)."""
        if self.pip_on and k in self._pin and k in G.HINGE_FINGERS:
            return
        return super()._check_direction(k, margin, frames)

    def _assign_tmpl(self, k, P, pen, prev, anat, miss_pen=35.0, w_prev=0.15, band=None):
        """HandModel._assign_tmpl (2026-12-05 판) 에 색 규칙을 넣은 사본: PIP 색 점(band >= BAND_THR)은 PIP 칸에만,
        나머지 점은 PIP 칸에 못 들어감. 그 밖의 비용·한계는 원본과 같다."""
        if not (self.pip_on and k in self._pin and band is not None):
            return super()._assign_tmpl(k, P, pen, prev, anat, miss_pen, w_prev, band)
        t = self.tmpl[k]
        n, m = len(t["seglen"]) + 1, len(P)
        jp = n - 2
        is_pin = [b >= G.BAND_THR for b in band]
        sl = [float(x) for x in t["seglen"]]
        hi = [self._seg_hi(k, q, sl[q]) for q in range(n - 1)]
        hinge = k in G.HINGE_FINGERS
        ref = self.ref if (self.ref is not None and self.ref_miss <= self.hold) else None
        tol = G.ANAT_PALM_TOL if hinge else 15.0
        D = G._norm(np.asarray(P)[:, None, :] - np.asarray(P)[None, :, :], axis=2).tolist() if m else []
        dref = [float(G._norm(p - ref)) for p in P] if ref is not None else None
        dprev = None
        if prev is not None:
            dprev = [[min(40.0, float(G._norm(P[i] - prev[j]))) if np.isfinite(prev[j]).all() else None for j in range(n)] for i in range(m)]
        Pl = list(P)
        tab = G._anat_tables(Pl, anat) if (anat and m) else None
        best = [n * miss_pen + 1e-6, [-1] * n]

        def rec(j, cur, used, cost, last):
            if cost >= best[0]:
                return
            if j < 0:
                if any(i >= 0 for i in cur):
                    c = cost + (G.anat_cost(Pl, cur, anat, tab) if tab is not None else 0.0)
                    if c < best[0]:
                        best[0], best[1] = c, list(cur)
                return
            for i in range(m):
                if i in used or is_pin[i] != (j == jp):       # 색 규칙 (1)(2)
                    continue
                c = cost + pen[i]
                if dprev is not None and dprev[i][j] is not None:
                    c += w_prev * dprev[i][j]
                if j == n - 1 and dref is not None:
                    e = abs(dref[i] - t["palm_d"])
                    if e > tol + 14.0:
                        continue
                    c += G.ANAT_W_PALM * max(0.0, e - tol)
                if last is not None:
                    L = D[i][cur[last]]
                    if last == j + 1:
                        s = sl[j]
                        soft, hard = hi[j]
                        if L < s - 10.0 or L > hard:
                            continue
                        c += 3.0 * max(0.0, s - L - 4.0) + 1.0 * max(0.0, L - soft) + 0.3 * max(0.0, L - s - 3.0)
                    else:
                        if L < 8.0 or L > sum(hi[q][0] for q in range(j, last)) + 2.0:
                            continue
                cur[j] = i
                used.add(i)
                rec(j - 1, cur, used, c, j)
                used.discard(i)
                cur[j] = -1
            rec(j - 1, cur, used, cost + miss_pen, last)

        rec(n - 1, [-1] * n, set(), 0.0, None)
        return np.array(best[1])
