"""
pip_color.py — PIP 마커를 '다른 색'으로 구분하는 손 모델 (2026-12-16).

  마커 (2026-12-16 병원 배치. 색·자리는 pip_markers.PIP_COLOR / PIN_ROLE):
         엄지 = 핑크 2 (IP, 손끝) + 연두 1 (MCP = 뿌리)      검지 = 파랑 3 (MCP, DIP, 손끝) + 보라 1 (PIP)
         중지 = 노랑 3 (MCP, DIP, 손끝) + 주황 1 (PIP)
    · 자리가 'pip' 인 손가락(검지·중지): 아래 규칙 (1)~(3).
    · 자리가 'root' 인 손가락(엄지): 연두 점에 띠 점수 1.0 을 붙여 넘긴다 → HandModel 이 원래 갖고 있던
      '엄지는 띠가 보인 점 = MCP' 규칙(2026-12-05)이 그대로 적용된다. 아래 규칙 (1)~(3) 은 쓰지 않는다.
    · 손등 마커에서 BACK_TOL 안에 잡힌 PIP 색 점은 버린다 (주황↔빨강, 연두↔초록이 일부 겹쳐서 손등 마커가 PIP 색으로도 잡힘).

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
import copy
import itertools
import time

import math

import numpy as np

from pip_markers import PIN_ROLE, PIP_COLOR       # (1129 폴더를 import 경로에 넣어 준다 → 아래 두 줄보다 먼저)
import common_hand_geom_v2 as G                   # noqa: E402
from thumb_gate import GatedHandModel             # noqa: E402

PIN_BAND = 1.0          # PIP 색 점에 붙여 넘기는 '띠 점수' (검지·중지). HandModel 의 '띠가 보인 점은 PIP 칸에만' 규칙을 그대로 쓴다
SAME = 1e-6             # 같은 점으로 보는 거리 [mm]
PIN_RAY_TOL = 1.5       # PIP 색 광선 위의 점으로 보는 거리 [mm]
DUP_TOL = 8.0           # PIP 색 점에서 이 거리 안의 손가락 색 점 = 같은 마커가 두 색으로 잡힌 것 → 버림 (마커끼리는 10 mm 이상 떨어져 있음)
BACK_TOL = 20.0         # 손등 마커에서 이 거리 [mm] 안의 PIP 색 점·광선 = 손등 마커가 PIP 색으로 잡힌 것 → 버림
# (12/16) 색 마커가 없는 손가락(검지)의 PIP 를 '옆 손가락의 PIP 색 점에서 가장 가까운 점' 으로 알아내기 (사용자 제안).
#   실제 장갑에서 잰 값 (12/16, 책상 위에 놓인 장갑): 검지 PIP ~ 중지 PIP 34 mm (H1), 52 mm (H2, 손가락이 벌어져 놓임),
#   둘째로 가까운 검지 마커(MCP) 52 / 62 mm.
#   손가락을 벌렸거나 두 손가락의 굽힘이 많이 다르면 이 관계가 깨지므로, 아래 조건을 다 만족할 때만 쓰고 아니면 검은 띠 점수 그대로:
#     · 그 손가락 마커가 다 보임 (PIP 가 가려졌는데 DIP 를 PIP 로 고르는 일을 막음)
#     · 가장 가까운 점이 NEAR_MAX 안이고, 둘째로 가까운 점보다 NEAR_MARGIN 이상 가까움
#     · 다른 점에서 검은 띠가 확실히 보이지 않음 (보이면 띠를 믿음)
NEIGHBOR = {"index": "middle", "middle": "index"}
NEAR_ON = True
NEAR_MAX = 45.0         # 가장 가까운 점이 옆 손가락 PIP 에서 이 거리 [mm] 안
NEAR_MARGIN = 9.0      # 둘째로 가까운 점보다 이만큼 [mm] 더 가까움
# (12/16) 가려진 마커 다루기 (사용자 요청: "안 보이면 이상한 곳에서 잡지 말고, 해부학적으로 예상").
#   (가) 색 마커(연두·주황) 후보 거르기: 추적 중이면 직전 위치에서 한 번에 갈 수 있는 거리 안, 그리고 이웃 마커와의 거리가
#        등록(O)한 마디 길이 범위 안인 것만 받는다. 맞는 후보가 없으면 그 칸은 '가려짐' 으로 둔다 (엉뚱한 점으로 튀지 않음).
#   (나) 가려진 마커의 추정 위치: 원래는 '가장 가까운 번호의 보이는 마커와 같이 평행이동' 만 해서, 손가락이 굽으면 마디 길이가
#        늘어나거나 줄어든 위치로 흘렀다. 이웃 마커(보이는 것, 또는 이미 바로잡은 것)와의 거리가 마디 길이 범위를 벗어나면
#        범위 끝으로 끌어다 놓는다.  보이는 마커의 위치는 건드리지 않는다.
ANAT_ON = True
JUMP_BASE, JUMP_PER, JUMP_MAX = 35.0, 8.0, 60.0     # 추정 위치에서 35 mm + 못 본 프레임마다 8 mm (최대 60 mm) 안의 후보만.
#   추정 위치는 같은 손가락의 보이는 마커를 따라 움직이므로, 그 손가락의 다른 마커가 보이는 동안에는 오래 가려졌어도 이 한계를 유지한다
#   (시험: 80 mm 떨어진 가짜 주황이 6 프레임 뒤에 받아들여졌던 것을 막음). 손가락 전체가 안 보이면 한계 없이 다시 찾는다.
LINK_SLACK = 10.0       # 이웃 마커 위치가 한 프레임 전 것이라서 두는 여유 [mm]
REJ_MAX = 60            # 후보가 있는데도 이 프레임 수(약 2 초)만큼 계속 버렸으면: 마디 길이는 맞는데 '멀리 뛰었다'는 이유로만 버린 후보는 받는다
EST_LO, EST_HI = 4.0, (1.15, 5.0)   # 가려진 마커의 추정 위치: 이웃과의 거리를 [등록 길이 - 4 mm, 등록 길이 x 1.15 + 5 mm] 안으로
IK_ON, ROT_ON = True, True          # 가려진 마커 추정: 가운데 관절은 마디 길이 + 굽는 방향으로 계산 / 손끝 쪽은 마지막 굽힘각 유지
IK_BLEND = 0.5          # 계산한 위치를 직전 추정에 섞는 비율 (측정 잡음으로 떨리지 않게)
TIP_COUPLE = 0.67       # 손끝이 가려졌을 때: DIP 는 PIP 가 굽은 만큼의 약 2/3 를 같이 굽는다고 본다 (검지·중지)
IK_LAT = 0.9            # 옆으로 벗어난 정도는 (꺾인 높이 x 이 값) 까지만 이어 간다
IK_DEAD = 2.0           # 두 이웃 사이 거리가 (두 마디 길이의 합 - 이 값 [mm]) 보다 길면 편 것으로 본다
REJ_HARD = 300          # 이 프레임 수(약 10 초)만큼 계속 버렸으면 (이웃 마커 쪽이 틀렸을 수 있음) 거르지 않고 받는다
LINK_ANY = (12.0, 70.0) # 등록(O) 전: 같은 손가락의 이웃 마커끼리 떨어질 수 있는 거리 [mm] (HandModel._chain_fill 의 12~65 에 여유)
LINK_SHORT = 10.0       # 마디 길이는 등록 길이보다 이만큼까지 짧게 보일 수 있음 (HandModel._assign_tmpl 과 같은 값)
# (12/16 13:50) 검지·중지: 이번 프레임에 본 이웃 마커 사이 거리가 등록(O)한 마디 길이와 크게 다르면 (CHAIN_HI 배 + CHAIN_ADD mm 보다 길거나
#   CHAIN_LO 배보다 짧음) 번호가 잘못 매겨진 것이다. 13:34 녹화: 가만히 있는 손에서 한 카메라만 본 점(depth 가 틀린 점)이 끼어들자
#   진짜 PIP 가 DIP 로, 그 점이 PIP 로 바뀌어 PIP 가 68 mm 튀었다 (DIP~PIP 69 mm, 등록 33 mm).
#   → 그 프레임은 손 모델을 되돌리고, 그 손가락은 두 카메라 이상이 본 점만으로 다시 계산한다.
CHAIN_ON = True
CHAIN_HI, CHAIN_ADD, CHAIN_LO = 1.3, 10.0, 0.45
_SNAP_SKIP = ("near_stat", "anat_stat", "pin_stat", "chain_stat", "tmpl", "fingers", "pip_color")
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
        self._tip_ref = {}                                        # 손가락 → 손끝까지 다 보였을 때의 (DIP 각, PIP 각)
        self._anat_prev = {}                                      # 손가락 → 직전 프레임의 마커 위치 (바로잡은 뒤)
        self.chain_stat = dict(snap=0, retry=0, still_bad=0, err=0, snap_ms=0.0)      # 마디 길이 검사 (확인용)
        self._pin_rej = {}                                        # 손가락 → 색 마커 후보를 연속으로 버린 프레임 수
        self.anat_stat = {f["key"]: dict(rejected=0, forced=0, fixed=0, ik=0, tip=0, rot=0) for f in self.fingers}       # 버린 색 마커 후보 수 / 바로잡은 추정 위치 수 (확인용)
        self.anat_stat["_chain"] = self.chain_stat                # 끝날 때 같이 찍히게
        self.near_stat = {f["key"]: dict(used=0, far=0, close2=0, band_else=0, d0=[], d1=[]) for f in self.fingers}   # 옆 손가락 PIP 로 정한 프레임 수 (확인용)

    # ------------------------------------------------------------------ 넘겨줄 점 정리
    # ------------------------------------------------------------------ (12/16) 가려진 마커
    def _link_lim(self, k):
        """마디마다 (짧은 쪽 한계, 긴 쪽 한계) [mm], 손끝→뿌리 순서. 등록(O) 전에는 None (치수를 모름)."""
        t = self.tmpl.get(k)
        if t is None:
            return None
        return [(float(s) - LINK_SHORT, self._seg_hi(k, q, float(s))[1]) for q, s in enumerate(t["seglen"])]

    def _pin_gate(self, k, j):
        """칸 j 를 추적 중이면 직전 위치에서 갈 수 있는 거리 [mm], 아니면 None (잃어버린 칸은 어디서든 다시 찾는다)."""
        if not G.finite(self.pts[k][j]):
            return None
        others = any(i != j and G.finite(self.pts[k][i]) and self.miss[k][i] <= 1 for i in range(len(self.pts[k])))
        if not (self.miss[k][j] <= self.hold or others):
            return None
        return min(JUMP_MAX, JUMP_BASE + JUMP_PER * float(self.miss[k][j]))

    def _pin_ok(self, k, j, p, ref_ok, use_gate=True):
        """색 마커 후보 p 를 칸 j 에 넣어도 되는가: 직전 위치에서 너무 멀지 않고, 이웃 마커(직전 프레임에 본 것)와의 거리가 마디 길이 범위 안."""
        gate = self._pin_gate(k, j) if use_gate else None
        far = gate is not None and _dist(p, self.pts[k][j]) > gate
        if far and self.miss[k][j] <= self.hold:               # 방금까지 보던 마커가 갑자기 멀리 → 다른 것
            return False
        strict = far or not use_gate                           # 오래 안 보이던 칸(추정 위치가 틀렸을 수 있음)의 먼 후보: 보이는 이웃 모두와 마디 길이가 맞아야 받는다
        n = len(self.pts[k])
        L = self._link_lim(k) or [LINK_ANY] * (n - 1)          # 등록 전에는 넓은 범위로만 본다
        chk = []
        for nb, q in ((j - 1, j - 1), (j + 1, j)):
            if 0 <= nb < n and G.finite(self.pts[k][nb]) and self.miss[k][nb] <= 1:
                dd = _dist(p, self.pts[k][nb])
                chk.append(L[q][0] - LINK_SLACK <= dd <= L[q][1] + LINK_SLACK)
        if chk and not (all(chk) if strict else any(chk)):    # 본 이웃이 있는데 어느 것과도 마디 길이가 안 맞음 (엄격할 때는 모든 이웃과 맞아야 함)
            return False
        if strict and not chk:                                # 엄격할 때: 견줄 이웃이 하나도 없으면 받지 않는다
            return False
        if j == n - 1 and ref_ok and k not in G.HINGE_FINGERS and k in self.tmpl:       # 엄지 뿌리: 손등 마커와의 거리도 등록한 값 근처
            if abs(_dist(p, self.ref) - float(self.tmpl[k]["palm_d"])) > THUMB_PALM_TOL + LINK_SLACK:
                return False
        return True

    def _ik_mid(self, A, B, la, lb, p0):
        """뿌리 쪽 이웃 A 와 손끝 쪽 이웃 B 사이에 있는 관절의 위치: A 에서 la, B 에서 lb 떨어진 점들(원) 가운데,
        옆으로 벗어난 정도는 직전 추정 위치 p0 와 같고 (마지막으로 본 위치를 이어 감), 손가락이 굽는 쪽에 있는 점
        (손가락은 한쪽으로만 굽는다. 굽힘 축 = 검지 MCP → 중지 MCP)."""
        A, B, p0 = np.asarray(A, float), np.asarray(B, float), np.asarray(p0, float)
        v = B - A
        d = float(G._norm(v))
        if d < 1e-6 or la <= 0 or lb <= 0:
            return None
        u = v / d
        w = np.cross(u, np.asarray(self.axis, float))         # 굽는 쪽 (관절이 솟는 방향)
        nw = float(G._norm(w))
        if nw < 0.3:                                          # 손가락이 굽힘 축과 거의 나란함 → 굽는 쪽을 못 정함
            return None
        w = w / nw
        de = min(d + IK_DEAD, la + lb)                        # 거의 편 손가락은 측정 잡음만으로 꺾여 보이지 않게
        a = (de * de + la * la - lb * lb) / (2.0 * de)
        h = math.sqrt(max(0.0, la * la - a * a))
        c = A + u * (a * d / de)
        lat = np.cross(w, u)                                  # 옆 방향 (굽는 평면에 수직)
        y = float(np.clip(np.dot(p0 - c, lat), -IK_LAT * h, IK_LAT * h))
        return c + lat * y + w * math.sqrt(max(0.0, h * h - y * y))

    @staticmethod
    def _rot_to(e0, e1, x):
        """방향 e0 를 e1 로 돌리는 가장 작은 회전을 벡터 x 에 적용."""
        v = np.cross(e0, e1)
        s, c = float(G._norm(v)), float(np.dot(e0, e1))
        if s < 1e-9:
            return np.asarray(x, float)
        kx = v / s
        return x * c + np.cross(kx, x) * s + kx * float(np.dot(kx, x)) * (1.0 - c)

    def _anat_fix(self):
        """(나) 직전 프레임에 안 보인 마커의 추정 위치를 해부학적으로 바로잡는다 (본 마커는 건드리지 않음. 등록(O) 후에만).
          1) 양옆 마커가 보이는 가운데 관절(PIP·DIP): 등록한 마디 길이 + 굽는 방향으로 위치를 계산 (검지·중지, 굽힘 방향이 정해진 뒤)
          2) 뿌리 쪽 두 마커를 아는 마커(손끝 등): 그 마디와 같이 돈다 (= 마지막으로 본 굽힘각을 유지)
          3) 그 밖: 이웃 마커와의 거리가 등록한 마디 길이 근처에 들도록 당긴다"""
        for f in self.fingers:
            k, n = f["key"], f["n"]
            L = self._link_lim(k)
            P, miss = self.pts[k], self.miss[k]
            prev = self._anat_prev.get(k)
            if L is None:
                self._anat_prev[k] = P.copy()
                continue
            seen = {j for j in range(n) if miss[j] == 0 and G.finite(P[j])}
            good = set(seen)                                    # 지금 믿는 칸 (본 것 → 바로잡은 것 순으로 늘어남)
            if not good:
                self._anat_prev[k] = P.copy()
                continue
            S = [float(L[q][0] + LINK_SHORT) for q in range(n - 1)]      # 등록한 마디 길이 (손끝→뿌리)

            def clamp(j, p):
                for _it in range(12):
                    for nb, q in ((j - 1, j - 1), (j + 1, j)):
                        if nb not in good:
                            continue
                        v = p - P[nb]
                        dd = float(G._norm(v))
                        if dd < 1e-6:
                            continue
                        lo, hi = max(4.0, S[q] - EST_LO), min(L[q][1] - 4.0, S[q] * EST_HI[0] + EST_HI[1])
                        if dd < lo or dd > hi:
                            p = P[nb] + v * (min(max(dd, lo), hi) / dd)
                return p

            def put(j, p, p0):
                if _dist(p, p0) > 0.5:
                    P[j] = p
                    self.anat_stat[k]["fixed"] += 1
                good.add(j)

            ik_ok = IK_ON and k in G.HINGE_FINGERS and self.sign_ready
            if ik_ok and n >= 4 and len(seen) == n:             # 다 보인 프레임: 손끝 추정의 기준 (DIP 각, PIP 각)
                a_d = G.signed_angle(P[1] - P[2], P[0] - P[1], self.axis)
                a_p = G.signed_angle(P[2] - P[3], P[1] - P[2], self.axis)
                if np.isfinite(a_d) and np.isfinite(a_p):
                    old_r = self._tip_ref.get(k)
                    self._tip_ref[k] = (a_d, a_p) if old_r is None else (0.5 * old_r[0] + 0.5 * a_d, 0.5 * old_r[1] + 0.5 * a_p)
            for j in range(n - 2, -1, -1):                      # 뿌리 쪽부터 손끝으로
                if j in good or not G.finite(P[j]):
                    continue
                p0 = np.asarray(P[j], float).copy()
                p = None
                if ik_ok and j >= 1 and (j - 1) in seen and (j + 1) in good:
                    p = self._ik_mid(P[j + 1], P[j - 1], S[j], S[j - 1], p0)
                    if p is not None:
                        p = p0 + IK_BLEND * (p - p0) if _dist(p, p0) < 15.0 else p
                        self.anat_stat[k]["ik"] += 1
                if p is None and ik_ok and j == 0 and n >= 4 and {1, 2, 3} <= good and k in self._tip_ref:
                    # 손끝: 마지막으로 다 보였을 때의 DIP 각 + (그 뒤 PIP 가 더 굽은 만큼) x TIP_COUPLE
                    ax = G.unit(np.asarray(self.axis, float))
                    a1 = G.signed_angle(P[2] - P[3], P[1] - P[2], ax)
                    e = P[1] - P[2]
                    e = e - ax * float(np.dot(e, ax))
                    ne = float(G._norm(e))
                    if np.isfinite(a1) and ne > 1e-6:
                        r0 = self._tip_ref[k]
                        th = math.radians(float(np.clip(r0[0] + TIP_COUPLE * (a1 - r0[1]), -10.0, 100.0)))
                        e = e / ne
                        p = P[1] + S[0] * (e * math.cos(th) + np.cross(ax, e) * math.sin(th))
                        p = p0 + IK_BLEND * (p - p0) if _dist(p, p0) < 15.0 else p
                        self.anat_stat[k]["tip"] += 1
                if (p is None and ROT_ON and j + 2 <= n - 1 and (j + 1) in good and (j + 2) in good and prev is not None
                        and G.finite(prev[j], prev[j + 1], prev[j + 2])):
                    e0, e1 = prev[j + 1] - prev[j + 2], P[j + 1] - P[j + 2]
                    n0, n1 = float(G._norm(e0)), float(G._norm(e1))
                    if n0 > 1e-6 and n1 > 1e-6:
                        p = P[j + 1] + self._rot_to(e0 / n0, e1 / n1, prev[j] - prev[j + 1])
                        self.anat_stat[k]["rot"] += 1
                if p is None:
                    continue                                    # 아래의 길이 맞추기로
                put(j, clamp(j, p), p0)
            todo = [j for j in range(n) if j not in good and G.finite(P[j])]
            for _ in range(n):
                step = [j for j in todo if (j - 1 in good) or (j + 1 in good)]
                if not step:
                    break
                for j in step:
                    p0 = np.asarray(P[j], float).copy()
                    put(j, clamp(j, p0.copy()), p0)
                todo = [j for j in todo if j not in good]
            self._anat_prev[k] = P.copy()

    def update(self, fused, ref_pt=None, rays=None, t=None):
        """fused / rays 에는 손가락 색과 PIP 색이 따로 들어온다 ({색: [...]}).
        PIP 색 점 하나를 골라 그 손가락 색 목록에 합쳐서 HandModel 에 넘기고, 어느 점이 PIP 색이었는지는 _pin / _CTX 에 적어 둔다."""
        global _CTX
        if not self.pip_on:
            return super().update(fused, ref_pt, rays, t)
        if ANAT_ON:
            self._anat_fix()
        self.band_on = True                                   # HandModel 의 '띠 = PIP 칸' 규칙을 PIP 색 점에 쓴다
        fused, rays = dict(fused), dict(rays or {})
        tags, self._pin = {}, {}
        ref_ok = self.ref is not None and self.ref_miss <= self.hold
        for f in self.fingers:
            k, col, n = f["key"], f["color"], f["n"]
            pc = self.pip_color.get(k)
            if not pc:
                continue
            root = PIN_ROLE.get(k, "pip") == "root"           # 색 마커가 뿌리(MCP) 자리에 붙은 손가락 (엄지)
            jp = n - 1 if root else n - 2
            pin_pts = list(fused.pop(pc, None) or [])
            pin_rays = list(rays.pop(pc, None) or [])
            if ref_ok:                                        # 이 손가락이 닿을 수 없는 곳의 것은 다른 손의 마커, 손등 마커 자리의 것은 손등 마커
                lim = self._reach(k)
                pin_pts = [o for o in pin_pts if BACK_TOL < _dist(o["p"], self.ref) <= lim]
                pin_rays = [r_ for r_ in pin_rays if BACK_TOL < G.ray_dist(self.ref, r_["o"], r_["d"]) <= lim]
            if ANAT_ON:                                       # (가) 직전 위치·마디 길이와 맞지 않는 후보는 버림
                kept = [o for o in pin_pts if self._pin_ok(k, jp, np.asarray(o["p"], float), ref_ok)]
                if pin_pts and not kept:
                    self._pin_rej[k] = self._pin_rej.get(k, 0) + 1
                    if self._pin_rej[k] > REJ_HARD:               # 색 마커는 계속 보이는데 이웃과 안 맞음 → 이웃 쪽 순서가 틀린 것일 수 있다
                        kept = pin_pts
                    elif self._pin_rej[k] > REJ_MAX:              # 마디 길이는 맞는 후보 → 진짜 마커가 빨리 움직여 놓친 것으로 보고 받는다
                        kept = [o for o in pin_pts if self._pin_ok(k, jp, np.asarray(o["p"], float), ref_ok, use_gate=False)]
                    if kept:
                        self.anat_stat[k]["forced"] += 1
                else:
                    self._pin_rej[k] = 0
                self.anat_stat[k]["rejected"] += len(pin_pts) - len(kept)
                pin_pts = kept
                gate = self._pin_gate(k, jp)
                if gate is not None:
                    pin_rays = [r_ for r_ in pin_rays if G.ray_dist(self.pts[k][jp], r_["o"], r_["d"]) <= gate]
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
                if not root:
                    tags[_key(p)] = (k, False)
            if pin_p is not None:
                plain.append(dict(sel, p=pin_p, band=PIN_BAND if (root or k in G.HINGE_FINGERS) else 0.0))
                if not root:
                    tags[_key(pin_p)] = (k, True)
            fused[col] = plain
            rays[col] = [dict(r_, band=0.0) for r_ in rays.get(col, None) or []]
            ray = None
            if pin_p is None and pin_rays:                    # 점으로는 못 쓰고 광선만 있음 → _chain_from_rays 에서 PIP 칸에만 씀
                ray = min(pin_rays, key=lambda r_: 0.0 if anchor is None else G.ray_dist(anchor, r_["o"], r_["d"]))
            if root:                                          # 엄지: HandModel 의 원래 규칙 '띠 점 = MCP, 띠 광선 = MCP 칸에만' 에 맡긴다
                if ray is not None:
                    rays[col] = rays[col] + [dict(ray, band=PIN_BAND)]
                self.pin_stat[k]["point" if pin_p is not None else ("ray" if ray is not None else "none")] += 1
                continue
            self._pin[k] = dict(jp=jp, p=pin_p, ray=ray)
            self.pin_stat[k]["point" if pin_p is not None else ("ray" if ray is not None else "none")] += 1
        if NEAR_ON:
            for f in self.fingers:                            # 색 마커가 없는 검지·중지: 옆 손가락의 PIP 색 점에서 가장 가까운 점 = PIP
                k, col = f["key"], f["color"]
                nb = self._pin.get(NEIGHBOR.get(k))
                if self.pip_color.get(k) or k not in G.HINGE_FINGERS or nb is None or nb["p"] is None:
                    continue
                obs = [dict(o, p=np.asarray(o["p"], float)) for o in fused.get(col, None) or []]
                cand = sorted((_dist(o["p"], nb["p"]), i) for i, o in enumerate(obs) if not o.get("weak"))
                if len(cand) != f["n"]:                       # 마커가 다 보일 때만
                    continue
                (d0, i0), (d1, _) = cand[0], cand[1]
                st = self.near_stat[k]
                if len(st["d0"]) < 2000:
                    st["d0"].append(round(d0, 1)); st["d1"].append(round(d1, 1))
                if d0 > NEAR_MAX:
                    st["far"] += 1
                elif d1 - d0 < NEAR_MARGIN:
                    st["close2"] += 1
                elif (float(obs[i0].get("band", 0.0)) < G.BAND_LO
                      and max(float(o.get("band", 0.0)) for i, o in enumerate(obs) if i != i0) >= G.BAND_THR):
                    st["band_else"] += 1                      # 이 점에는 띠가 전혀 안 보이고 다른 점에서 확실히 보임 → 띠를 믿는다
                else:
                    # 이 프레임에는 이 점을 'PIP 색 점' 과 똑같이 다룬다 (규칙 (1)(2), 등록(O) 전에도 순서에 반영).
                    # → 손을 펴고 O 를 누르는 순간에도 검지 순서가 맞게 잡혀서, 틀린 순서가 기준으로 등록되지 않는다.
                    st["used"] += 1
                    n = f["n"]
                    plain = []
                    for i, o in enumerate(obs):
                        if i != i0:
                            plain.append(dict(o, band=0.0))
                            tags[_key(o["p"])] = (k, False)
                    plain.append(dict(obs[i0], band=PIN_BAND))
                    tags[_key(obs[i0]["p"])] = (k, True)
                    fused[col] = plain
                    rays[col] = [dict(r_, band=0.0) for r_ in rays.get(col, None) or []]
                    self._pin[k] = dict(jp=n - 2, p=obs[i0]["p"].copy(), ray=None)
        _CTX = dict(model=self, tags=tags)
        try:
            snap = None
            if CHAIN_ON:
                try:
                    snap = self._chain_snap(fused, rays)
                except Exception:                              # 되돌릴 사본을 못 만들면 검사 없이 예전대로
                    snap = None
                    self.chain_stat["err"] += 1
            ret = super().update(fused, ref_pt, rays, t)
            if snap is not None:
                bad = self._chain_bad()
                if bad:
                    self.__dict__.update(snap)                # 이번 프레임 계산을 없던 것으로
                    for k in bad:
                        col = next(f["color"] for f in self.fingers if f["key"] == k)
                        gone = [o for o in fused.get(col, None) or [] if o.get("src") != "stereo"]
                        fused[col] = [o for o in fused.get(col, None) or [] if o.get("src") == "stereo"]
                        rays[col] = []
                        pin = self._pin.get(k)
                        if pin is not None:
                            if pin["p"] is not None and any(_dist(o["p"], pin["p"]) <= SAME for o in gone):
                                if self.pip_color.get(k):
                                    pin["p"] = None
                                else:
                                    self._pin.pop(k)
                            elif self.pip_color.get(k):
                                pin["ray"] = None
                    ret = super().update(fused, ref_pt, rays, t)
                    self.chain_stat["retry"] += 1
                    if self._chain_bad():
                        self.chain_stat["still_bad"] += 1
            return ret
        finally:
            _CTX = None

    def _chain_snap(self, fused, rays):
        """되돌릴 때 쓸 손 모델 상태의 사본. 검사할 일이 없는 프레임(등록 전, 또는 검지·중지에 한 카메라만 본 점·광선이 없음)은 None."""
        need = False
        for f in self.fingers:
            k, col = f["key"], f["color"]
            if k in G.HINGE_FINGERS and k in self.tmpl:
                if rays.get(col) or any(o.get("src") != "stereo" for o in fused.get(col, None) or []):
                    need = True
        if not need:
            return None
        t0 = time.perf_counter()
        snap = {a: copy.deepcopy(v) for a, v in self.__dict__.items() if a not in _SNAP_SKIP}
        st = self.chain_stat
        st["snap"] += 1
        st["snap_ms"] += ((time.perf_counter() - t0) * 1e3 - st["snap_ms"]) / min(st["snap"], 200)
        return snap

    def _chain_bad(self):
        """검지·중지 가운데, 이번 프레임에 본 이웃 마커 사이 거리가 등록한 마디 길이와 크게 다른 손가락."""
        out = []
        for f in self.fingers:
            k, n = f["key"], f["n"]
            t = self.tmpl.get(k)
            if k not in G.HINGE_FINGERS or t is None:
                continue
            P, ms = self.pts[k], self.miss[k]
            for j in range(n - 1):
                if ms[j] == 0 and ms[j + 1] == 0 and G.finite(P[j]) and G.finite(P[j + 1]):
                    L, s = _dist(P[j], P[j + 1]), float(t["seglen"][j])
                    if L > CHAIN_HI * s + CHAIN_ADD or L < CHAIN_LO * s:
                        out.append(k)
                        break
        return out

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
