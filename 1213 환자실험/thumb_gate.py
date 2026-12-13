"""
thumb_gate.py — 엄지 마커 순서(TIP-IP-MCP)가 '검은 띠 점수 한두 프레임' 때문에 뒤집히지 않게 하는 문턱.

  왜 필요한가 (녹화 rec_20261213_200259, 181 초):
    common_hand_geom_v2.HandModel 의 엄지 규칙은 "이번 프레임에 띠 점수가 0.12 이상인 점 = MCP" 를 그 프레임에 바로 적용한다.
    그런데 진짜 띠(MCP)의 점수가 0.06~0.13 으로 문턱 근처이고, 띠 없는 TIP 마커가 카메라 한 대에서 0.12~0.13 (가끔 0.2 이상) 을 받는다.
    → 순서가 맞게 잡혀 있는데도 MCP↔TIP 이 바뀜 (181 초에 순서 다시 매기기 106 회, MCP 가 한 프레임에 20 mm 넘게 튄 것 90 회).

  하는 일 (HandModel 은 그대로 두고, 넘겨주는 띠 점수만 걸러 준다):
    MCP 칸을 지금 추적 중이면, MCP 자리가 아닌 점·광선의 띠 점수는 0 으로 바꿔서 넘긴다 = 순서를 그대로 둔다.
    다만 "MCP 자리가 아닌 점의 띠 점수가 0.12 이상이고 MCP 자리 점보다 MARGIN 이상 높은" 상태가 T_SWAP 초 쌓이면
    (= 정말로 순서가 틀렸다는 증거가 계속됨) 그때 한 번 그대로 넘겨서 HandModel 이 순서를 바로잡게 한다.
    MCP 칸을 잃어버린 동안에는 아무것도 거르지 않는다 (다시 찾을 때는 띠가 필요).

  common_hand_geom_v2.py 는 고치지 않는다. vision_1213.py 가 HandModel 대신 이 클래스를 쓴다.
"""
import time

import numpy as np

import common_hand_geom_v2 as G

T_SWAP = 0.30        # 순서를 바꿔도 된다고 볼 때까지 증거가 쌓여야 하는 시간 [s]
MARGIN = 0.04        # MCP 자리 점보다 이만큼은 띠 점수가 높아야 증거로 침
NEAR = 15.0          # 직전 MCP 자리에서 이 거리 [mm] 안의 점 = MCP 자리 점
FRESH = 2            # MCP 를 이 프레임 수 안에 실제로 봤어야 '추적 중'


def _ray_dist(p, o, d):
    w = np.asarray(p, float) - np.asarray(o, float)
    return float(np.linalg.norm(w - np.dot(w, d) * np.asarray(d, float)))


class GatedHandModel(G.HandModel):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.gate_on = True
        self.gate_keys = [f["key"] for f in self.fingers if f["key"] not in G.HINGE_FINGERS]     # 엄지
        self.gate_color = {f["key"]: f["color"] for f in self.fingers}
        self.gate_t = {k: 0.0 for k in self.gate_keys}          # 쌓인 증거 [s]
        self.gate_last = None
        self.gate_blocked = {k: 0 for k in self.gate_keys}      # 띠 점수를 지운 프레임 수 (확인용)
        self.gate_passed = {k: 0 for k in self.gate_keys}       # 증거가 쌓여 순서 바꾸기를 허락한 횟수

    def update(self, fused, ref_pt=None, rays=None, t=None):
        now = time.monotonic() if t is None else float(t)
        dt = 0.0 if self.gate_last is None else min(max(now - self.gate_last, 0.0), 0.1)
        self.gate_last = now
        if self.gate_on and self.band_on and G.BAND_ENFORCE:
            for k in self.gate_keys:
                if k in self.tmpl:
                    fused, rays = self._gate(k, fused, rays, dt)
        return super().update(fused, ref_pt, rays, t)

    def _gate(self, k, fused, rays, dt):
        col = self.gate_color[k]
        P, miss = self.pts[k], self.miss[k]
        n = len(P)
        if not (np.isfinite(P[n - 1]).all() and miss[n - 1] <= FRESH):
            self.gate_t[k] = 0.0                                 # MCP 를 못 보고 있음 → 원래 규칙대로
            return fused, rays
        mcp = P[n - 1]
        others = [P[j] for j in range(n - 1) if np.isfinite(P[j]).all() and miss[j] <= self.hold]

        def at_mcp(dm, dist_other):
            return dm <= NEAR and all(dm <= d_ for d_ in dist_other)

        obs = list((fused or {}).get(col) or [])
        is_mcp = []
        for o in obs:
            p = np.asarray(o["p"], float)
            is_mcp.append(at_mcp(float(np.linalg.norm(p - mcp)), [float(np.linalg.norm(p - q)) for q in others]))
        b = [float(o.get("band", 0.0)) for o in obs]
        b_mcp = max([x for x, m_ in zip(b, is_mcp) if m_], default=0.0)
        b_other = max([x for x, m_ in zip(b, is_mcp) if not m_], default=0.0)
        if b_other >= G.BAND_THR and b_other >= b_mcp + MARGIN:
            self.gate_t[k] += dt
        else:
            self.gate_t[k] = max(0.0, self.gate_t[k] - 2.0 * dt)  # 깜빡이는 점수는 금방 식음
        if self.gate_t[k] >= T_SWAP:
            self.gate_t[k] = 0.0
            self.gate_passed[k] += 1
            return fused, rays
        hit = False
        new_obs = []
        for o, m_, x in zip(obs, is_mcp, b):
            if not m_ and x > 0.0:
                o = dict(o, band=0.0)
                hit = hit or x >= G.BAND_LO
            new_obs.append(o)
        new_rays = None
        if rays is not None:
            rl = []
            for r_ in list(rays.get(col) or []):
                x = float(r_.get("band", 0.0))
                if x > 0.0 and not at_mcp(_ray_dist(mcp, r_["o"], r_["d"]), [_ray_dist(q, r_["o"], r_["d"]) for q in others]):
                    r_ = dict(r_, band=0.0)
                    hit = hit or x >= G.BAND_LO
                rl.append(r_)
            new_rays = dict(rays)
            new_rays[col] = rl
        if hit:
            self.gate_blocked[k] += 1
        fused = dict(fused)
        fused[col] = new_obs
        return fused, (new_rays if new_rays is not None else rays)
