"""
common_hand_geom_v2.py — common_hand_geom.py 에 '손가락 마커 순서 꼬임' 대책을 넣은 시험판 (2026-12-02). 원본은 그대로 둔다.
  v2 에서 바뀐 것
    (2) order_chain 이 순서를 고를 때 해부학 조건을 같이 본다 (anat=):
          - 손등 마커를 사슬의 첫 점으로: 손등~MCP 거리가 학습값(palm)과 다르면 벌점.
            학습 전이면 'MCP = 그 손가락 마커 중 손등에 가장 가까운 점' 이어야 함
          - 관절 꺾임이 사람 손가락으로 불가능하면 벌점: MCP 120°, PIP/DIP/IP 125° 초과,
            검지·중지 PIP/DIP 가 굽힘 축 기준 −35° 보다 더 젖혀짐 (손등→PIP→MCP 처럼 되돌아가는 순서가 여기 걸림)
    (3) 꼬인 순서에서 빠져나오기: 직전 위치를 보고 고른 순서의 해부학 벌점이, 직전 위치 없이 고른 순서보다
        ANAT_SWITCH 넘게 큰 프레임이 ANAT_SWITCH_N 번 이어지면 그 순서로 바꾼다 (평활 없이 바로).
    상수는 아래 ANAT_* (실험실에서 맞출 것). 바뀐 횟수는 HandModel.reorder_count 로 셈.

common_hand_geom.py — 손가락 3D 계산 (카메라 없이 동작하는 순수 계산 부분).

  1) fuse        : 한 손·한 색에서 카메라 2대가 본 마커들을 합침
                   - 두 카메라가 같은 마커를 보면 → 두 광선의 삼각측량 (구 중심, 가장 정확)
                   - 한 카메라만 보면 → 그 카메라 depth (표면) + 마커 반지름만큼 안쪽 = 구 중심
  2) order_chain : 같은 색 마커들을 손끝 → 뿌리 순서로 정렬
                   - 처음: 마커를 잇는 길이가 가장 짧은 순서 + 손 중심(또는 손등 기준)에서 먼 끝 = 손끝
                   - 이후: 직전 프레임 위치와 가장 잘 맞는 순서 (번호가 바뀌지 않게)
  3) finger_angles: 관절 굽힘각 = 앞 마디 방향과 뒤 마디 방향 사이 각도 (0° = 쭉 폄)
                   뿌리 관절(MCP)은 손등 기준점이 있어야 계산됨 (손등 → MCP 방향 = 손바닥뼈 방향)
  4) HandModel   : 손 하나의 상태 (마커 번호 유지, 떨림 줄이기, 잠깐 가려져도 유지, 각도)

좌표 단위 mm. 각도는 좌표계와 무관.
"""

import itertools
import math
import time

import numpy as np

MARKER_R_MM = 5.0          # 마커 반지름 (지름 1cm 구)

# 손가락 정의: 색, 마커 개수, 관절 이름(뿌리 → 손끝 순서. 마커 j 번째(뿌리=0)에서의 각도 이름)
#   검지/중지 마커 4개 = MCP, PIP, DIP, 손끝 위  → 각도 MCP(손등 기준 필요), PIP, DIP
#   엄지 마커 3개     = MCP, IP, 손끝 위        → 각도 MCP(손등 기준 필요), IP
FINGERS = [
    dict(key="thumb", color="pink", n=3, joints=["MCP", "IP"]),
    dict(key="index", color="blue", n=4, joints=["MCP", "PIP", "DIP"]),
    dict(key="middle", color="yellow", n=4, joints=["MCP", "PIP", "DIP"]),
]

NAN3 = np.full(3, np.nan)
HINGE_FINGERS = ("index", "middle")
GATE_ESCAPE = 4                          # 같은 측정이 이만큼 연속으로 '튄 값' 취급되면 진짜로 보고 받아들임
RIGID_TOL = 8.0                          # 손바닥 위 점(손등 마커, 검지·중지 MCP)이 손 움직임과 따로 한 프레임에 움직일 수 있는 최대 거리(mm)
JOINT_RANGE = (-50.0, 130.0)             # PIP/DIP/IP 로 가능한 범위 (deg). 밖이면 잘못 잡힌 것으로 보고 안 냄
# (v2) 순서를 고를 때의 해부학 조건 (벌점은 '잇는 길이(mm)' 와 같은 눈금)
ANAT_PALM_TOL = 6.0                      # mm   손등~MCP 거리 허용 (실측 프레임 사이 ±1mm)
ANAT_W_PALM = 3.0                        # 벌점/mm
ANAT_ANG_MAX = (120.0, 125.0)            # deg  부호 없는 꺾임 최대 (MCP, 나머지 관절)
ANAT_NEG_MIN = -35.0                     # deg  검지·중지 PIP/DIP 의 부호 있는 각 최소 (더 젖혀지면 순서가 꼬인 것)
ANAT_W_ANG = 2.0                         # 벌점/deg
ANAT_SWITCH = 40.0                       # 지금 순서의 해부학 벌점 − '직전 위치 없이 고른 순서' 의 벌점이 이보다 크고
ANAT_SWITCH_N = 3                        # 이 프레임 연속이면 순서를 바꿈
BAND_THR = 0.12                          # (2026-12-05) 검은 띠 점수(step2 band_score)가 이 이상이면 '띠가 보인 마커' = PIP (집계·표시 기준)
BAND_LO, BAND_HI = 0.08, 0.20            # 벌점은 점수 BAND_LO 에서 0, BAND_HI 이상에서 전부 (정지 영상: 민무늬 0~0.05 드물게 0.13, 띠 0.15~0.38)
BAND_PEN = 60.0                          # 띠가 보인 점을 PIP 가 아닌 칸에 넣을 때의 벌점 (mm 눈금). 등록(O)한 검지·중지에만 적용
BAND_ENFORCE = True                      # False = 띠를 순서 정하는 데 쓰지 않고 세기만 함 (지금 순서가 얼마나 틀리는지 볼 때: step4 --band-check)
TMPL_ASSIGN = True                      # (2026-12-03) 등록(O)한 손가락은 등록 치수로 마커를 배정 (_assign_tmpl). False = 예전 order_chain
TMPL_THUMB = False                       # 엄지에도 적용할지. 엄지는 마커 3개·마디 길이가 비슷해 치수만으로는 구분이 약하다:
#                                          가짜 손에서 맞는 비율 98% → 90% 로 나빠지고, 실제 녹화 두 개에서는 차이가 없어서 끔 (예전 order_chain 사용)
SIGN_VOTES = 10                        # 굽힘 방향 확정에 필요한 증거 수 (검지/중지 PIP 를 0.5초쯤 굽히면 충분)      # 굽힘 축(검지 MCP→중지 MCP) 둘레 부호 있는 각을 쓰는 손가락 (엄지는 축이 달라 크기만)


# 3차원 벡터 전용 빠른 계산 (np.cross / np.linalg.norm / np.isfinite 는 작은 벡터에서 호출 비용이 수십 배)
_isfin = math.isfinite


def _cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


cross3 = _cross


def _norm(v, axis=None):
    if axis is None and getattr(v, "ndim", 0) == 1:
        return math.sqrt(float(np.dot(v, v)))
    return np.linalg.norm(v, axis=axis)


def unit(v):
    n = float(_norm(v))
    return v / n if n > 1e-9 else v


def finite(*ps):
    for p in ps:
        if p is None:
            return False
        if getattr(p, "shape", None) == (3,):
            if not (_isfin(p[0]) and _isfin(p[1]) and _isfin(p[2])):
                return False
        elif not np.isfinite(p).all():
            return False
    return True


def angle_deg(v1, v2):
    den = float(_norm(v1) * _norm(v2))
    if den < 1e-9:
        return float("nan")
    c = float(np.dot(v1, v2)) / den
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


# --------------------------------------------------------------------------- 1) 합치기
def triangulate(o1, d1, o2, d2):
    """두 광선 (원점 o, 단위 방향 d) 이 가장 가까워지는 두 점의 중점, 그 두 점 사이 거리(mm).
    거의 평행하거나 카메라 뒤쪽이면 (None, None)."""
    w = o1 - o2
    a, b, c = float(np.dot(d1, d1)), float(np.dot(d1, d2)), float(np.dot(d2, d2))
    d_, e = float(np.dot(d1, w)), float(np.dot(d2, w))
    den = a * c - b * b
    if den < 1e-6:
        return None, None
    s = (b * e - c * d_) / den
    t = (a * e - b * d_) / den
    if s <= 0 or t <= 0:
        return None, None
    p1, p2 = o1 + s * d1, o2 + t * d2
    return (p1 + p2) / 2, float(_norm(p1 - p2))


def triangulate_n(rays):
    """광선 여러 개 [(o, d)] 에 가장 가까운 점 (최소제곱). 2개면 triangulate 와 같은 점."""
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for o, d in rays:
        M = np.eye(3) - np.outer(d, d)
        A += M
        b += M @ o
    # 3x3 을 직접 풂 (크라메르). 스레드에서 LAPACK(np.linalg.solve) 을 부르지 않으려고.
    c0, c1, c2 = A[:, 0], A[:, 1], A[:, 2]
    det = float(np.dot(c0, _cross(c1, c2)))
    if abs(det) < 1e-12:
        return rays[0][0] + rays[0][1] * 0.0 + np.full(3, np.nan)
    return np.array([np.dot(b, _cross(c1, c2)), np.dot(c0, _cross(b, c2)), np.dot(c0, _cross(c1, b))]) / det


def ray_dist(p, o, d):
    """점 p 와 광선 (o, d) 사이 거리."""
    w = p - o
    return float(_norm(w - np.dot(w, d) * d))


# 카메라별 depth 보정: 구 중심 = depth 로 읽은 점 + 광선 방향 × SHIFT (mm).
# 실측(2026-11-26 녹화, 삼각측량과 비교): D455 depth 는 구 중심보다 약 7mm 뒤 → 표면(+5)이 아니라 -2.
# D435 depth 는 작은 구에서 뒤쪽 장갑/배경을 읽는 경우가 많아(10% 가 18cm 이상 틀림) 혼자서는 안 씀.
DEPTH_SHIFT = {"ref": -1.5}
# (실측 2026-11-27: D455 depth 는 구 중심보다 6.4mm 뒤 → 보정 후 중앙값 0.9mm / 99% 가 8mm 이내 → D455 혼자 본 점은 그대로 씀.
#  D435 depth 는 중앙값 22mm 뒤 + 27% 는 배경(최대 수십 cm) → 보정해도 녹화 재계산 결과가 나빠져서, D435 혼자 본 점은
#  처음 손가락을 잡을 때만 쓰고 그 뒤엔 광선(직전 위치 근처)으로만 씀.  D435IF 는 아직 측정 안 함)


_TRIU = {}


def fuse(obs, max_gap=5.0, zmax=900.0, depth_cams=("ref",), shift=None):
    """obs: [dict(cam=카메라 이름, p=depth 로 구한 3D 또는 None, o=광선 원점, d=광선 단위 방향, weak=동그랗지 않음)]
           (모두 같은 기준 좌표계, 한 손·한 색)
    반환: (points, rays)
      points = [dict(p=구 중심 3D, src="stereo" | <카메라 이름>)]
      rays   = [dict(o, d, cam)]  짝이 안 됐고 depth 도 못 믿는 관측 (HandModel 이 직전 위치 근처면 광선 위로 이어 씀)
    짝 짓기: 두 카메라 광선이 거의 만나는 것끼리 (간격 max_gap mm 이내, 실측 0.4mm 중앙값 / 95% 4mm).
             depth 는 거의 안 봄 (작은 구의 depth 가 부정확해서). 간격이 작은 것부터 1:1."""
    shift = DEPTH_SHIFT if shift is None else shift
    cands = []
    n_ = len(obs)
    n_cams = 0
    if n_ >= 2:
        # (2026-12-05) 모든 '다른 카메라끼리의 짝'을 한꺼번에 삼각측량 (triangulate 와 같은 식). 짝이 수십 개라 하나씩 하면 느림.
        O = np.array([o["o"] for o in obs], float)
        Dd = np.array([o["d"] for o in obs], float)
        cid = {}
        ci = np.array([cid.setdefault(o["cam"], len(cid)) for o in obs])
        n_cams = len(cid)
        if n_ not in _TRIU:
            _TRIU[n_] = np.triu_indices(n_, 1)
        ii, jj = _TRIU[n_]
        sel = ci[ii] != ci[jj]
        ii, jj = ii[sel], jj[sel]
        if len(ii):
            d1, d2 = Dd[ii], Dd[jj]
            w = O[ii] - O[jj]
            a = np.einsum("ij,ij->i", d1, d1)
            b = np.einsum("ij,ij->i", d1, d2)
            c = np.einsum("ij,ij->i", d2, d2)
            d_ = np.einsum("ij,ij->i", d1, w)
            e = np.einsum("ij,ij->i", d2, w)
            den = a * c - b * b
            okp = den >= 1e-6
            den = np.where(okp, den, 1.0)
            s = (b * e - c * d_) / den
            t = (a * e - b * d_) / den
            p1 = O[ii] + s[:, None] * d1
            p2 = O[jj] + t[:, None] * d2
            Xs = (p1 + p2) / 2
            df = p1 - p2
            gaps = np.sqrt(np.einsum("ij,ij->i", df, df))
            okp &= (s > 0) & (t > 0) & (gaps <= max_gap) & (np.einsum("ij,ij->i", Xs, Xs) <= zmax * zmax)
            for q in np.nonzero(okp)[0].tolist():
                i, j, X = int(ii[q]), int(jj[q]), Xs[q]
                dd = 0.0                               # 믿을 만한 depth 와 크게 다르면 약간 벌점 (동률 깨기용)
                for o in (obs[i], obs[j]):
                    if o.get("p") is not None and o["cam"] in depth_cams:
                        dd += min(float(_norm(o["p"] + o["d"] * shift.get(o["cam"], MARKER_R_MM) - X)), 60.0)
                cands.append((float(gaps[q]) + 0.05 * dd, i, j, X))
    cands.sort(key=lambda q: q[0])
    used, out = set(), []
    for _, i, j, X in cands:
        if i in used or j in used:
            continue
        used |= {i, j}
        group = [i, j]
        # 카메라가 3대 이상이면: 다른 카메라의 같은 색 관측 중 이 점을 지나는 광선(max_gap 이내)을 더해서 다시 계산
        cams_in = {obs[i]["cam"], obs[j]["cam"]}
        if n_cams > 2:
            wv = X - O                                         # 이 점과 모든 광선 사이 거리를 한꺼번에
            wv = wv - Dd * np.einsum("ij,ij->i", wv, Dd)[:, None]
            rd = np.sqrt(np.einsum("ij,ij->i", wv, wv))
            for q in np.argsort(rd, kind="stable").tolist():
                if rd[q] > max_gap:
                    break
                if q in used or obs[q]["cam"] in cams_in:
                    continue
                group.append(q)
                used.add(q)
                cams_in.add(obs[q]["cam"])
        if len(group) > 2:
            X = triangulate_n([(obs[q]["o"], obs[q]["d"]) for q in group])
        out.append(dict(p=X, src="stereo", nview=len(group), band=max(float(obs[q].get("band", 0.0)) for q in group)))
    rays = []
    for i, ob in enumerate(obs):
        if i in used:
            continue
        if ob.get("p") is not None and not ob.get("weak"):
            # depth 를 믿는 카메라(D455)면 보통 후보, 아니면 '약한' 후보 (다른 점으로 손가락이 안 채워질 때만 쓰임)
            out.append(dict(p=ob["p"] + ob["d"] * shift.get(ob["cam"], MARKER_R_MM), src=ob["cam"],
                            weak=ob["cam"] not in depth_cams, band=float(ob.get("band", 0.0))))
        rays.append(dict(o=ob["o"], d=ob["d"], cam=ob["cam"], band=float(ob.get("band", 0.0)),
                         p=None if ob.get("p") is None else ob["p"] + ob["d"] * shift.get(ob["cam"], MARKER_R_MM)))
    return out, rays


def dedupe(obs, tol=8.0):
    """거의 같은 자리(tol mm 이내) 점은 하나로 (짝이 안 된 두 카메라의 같은 마커). 마커끼리는 1cm 이상 떨어져 있음."""
    out = []
    for o in sorted(obs, key=lambda q: q["src"] != "stereo"):          # 삼각측량 점 우선
        if all(_norm(o["p"] - q["p"]) > tol for q in out):
            out.append(o)
    return out


# --------------------------------------------------------------------------- 2) 순서 정하기
def _chain_len(Q):
    return float(_norm(np.diff(Q, axis=0), axis=1).sum())


def _anat_tables(P, anat):
    """(v2) anat_cost 에 쓰는 미리 계산 (한 번의 order_chain 안에서 재사용). 작은 벡터는 numpy 가 느려서 파이썬 숫자로."""
    ref = anat.get("ref")
    if ref is not None and not finite(ref):
        ref = None
    T = [(float(p[0]), float(p[1]), float(p[2])) for p in P]
    r = None if ref is None else (float(ref[0]), float(ref[1]), float(ref[2]))
    ax = anat.get("axis")
    if ax is not None:
        n = math.sqrt(float(ax[0]) ** 2 + float(ax[1]) ** 2 + float(ax[2]) ** 2)
        ax = None if n < 1e-9 else (float(ax[0]) / n, float(ax[1]) / n, float(ax[2]) / n)
    dref = None if r is None else [math.sqrt((a[0] - r[0]) ** 2 + (a[1] - r[1]) ** 2 + (a[2] - r[2]) ** 2) for a in T]
    return dict(T=T, ref=r, ax=ax, dref=dref, memo={})


def _joint_pen(a, b, c, tab):
    """점 a→b→c (번호. -1 = 손등 마커) 에서 b 관절이 사람 손가락으로 가능한가 → 벌점"""
    key = (a, b, c)
    memo = tab["memo"]
    if key in memo:
        return memo[key]
    T = tab["T"]
    pa, pb, pc = (tab["ref"] if a == -1 else T[a]), T[b], T[c]
    u = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2])
    v = (pc[0] - pb[0], pc[1] - pb[1], pc[2] - pb[2])
    pen = 0.0
    nu = math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2])
    nv = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if nu > 1e-9 and nv > 1e-9:
        cs = (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / (nu * nv)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, cs))))
        lim = ANAT_ANG_MAX[0] if a == -1 else ANAT_ANG_MAX[1]
        if ang > lim:
            pen += ANAT_W_ANG * (ang - lim)
        ax = tab["ax"]
        if ax is not None and a != -1:                      # 검지·중지 PIP/DIP: 젖혀짐 한계 (signed_angle 과 같은 계산)
            du = u[0] * ax[0] + u[1] * ax[1] + u[2] * ax[2]
            dv = v[0] * ax[0] + v[1] * ax[1] + v[2] * ax[2]
            u2 = (u[0] - ax[0] * du, u[1] - ax[1] * du, u[2] - ax[2] * du)
            v2 = (v[0] - ax[0] * dv, v[1] - ax[1] * dv, v[2] - ax[2] * dv)
            cr = (u2[1] * v2[2] - u2[2] * v2[1], u2[2] * v2[0] - u2[0] * v2[2], u2[0] * v2[1] - u2[1] * v2[0])
            sgn = math.degrees(math.atan2(ax[0] * cr[0] + ax[1] * cr[1] + ax[2] * cr[2],
                                          u2[0] * v2[0] + u2[1] * v2[1] + u2[2] * v2[2]))
            if sgn < ANAT_NEG_MIN:
                pen += ANAT_W_ANG * (ANAT_NEG_MIN - sgn)
    memo[key] = pen
    return pen


def anat_cost(P, perm, anat, tab=None):
    """(v2) 손끝→뿌리 순서 perm (P 의 번호) 의 해부학 벌점. anat = dict(ref, palm_d, axis, hinge).
    0 이면 문제 없음. perm 에 -1(빈 칸)이 있으면 그 칸을 건너뛰고 이어진 점끼리만 봄."""
    if not anat:
        return 0.0
    tab = tab or _anat_tables(P, anat)
    chain = [i for i in reversed(perm) if i >= 0]          # 뿌리 → 손끝
    if not chain:
        return 0.0
    c = 0.0
    dref = tab["dref"]
    if dref is not None and perm[-1] >= 0:                  # 뿌리 칸(MCP)이 채워져 있을 때만 손등 조건
        r = perm[-1]
        pd = anat.get("palm_d")
        if pd:
            e = abs(dref[r] - pd) - ANAT_PALM_TOL
            if e > 0:
                c += ANAT_W_PALM * e
        elif anat.get("hinge"):                             # 학습 전: MCP = 이 손가락 마커 중 손등에 가장 가까운 점
            c += ANAT_W_PALM * max(0.0, dref[r] - min(dref[i] for i in chain))
        seq = [-1] + chain
    else:
        seq = chain
    for j in range(1, len(seq) - 1):
        c += _joint_pen(seq[j - 1], seq[j], seq[j + 1], tab)
    return c


def order_chain(P, n, prev=None, ref=None, w_prev=0.5, gate=35.0, pen=None, seglen=None, kmax=None, anat=None):
    """P: 이번 프레임 점들 (k,3).  반환 idx (n,) — 손끝→뿌리 순서로 각 칸에 들어갈 P 의 번호, 없으면 -1.
    prev: 직전 프레임 (n,3) 손끝→뿌리 (nan 칸 가능).  ref: 손 중심/손등 (처음 방향 정할 때: 먼 끝이 손끝).
    pen: 점마다 벌점(mm). 후보가 n 개보다 많을 때 덜 믿을 점(한 카메라만 본 점)을 덜 고르게.
    seglen: 이 손가락의 마디 길이 (n-1,) 손끝→뿌리 순서. 굽혀도 안 변하므로 '어느 마커가 어느 관절인지' 의 가장 강한 단서
            (주먹 쥐면 손끝이 MCP 근처로 와서 '가장 짧게 잇기' 만으로는 순서가 틀릴 수 있음).
    비용 = 잇는 길이 + 마디가 학습값보다 짧아진 만큼×3 (35% 넘게 길어진 만큼×1) + 직전 위치와 거리×w_prev(점당 최대 40mm) + 벌점
    kmax: 후보가 이보다 많으면 (믿을 만하고 직전/손 중심에 가까운 것부터) 이만큼만 봄. 기본 n+2 (경우의 수 폭발 방지)."""
    P = np.asarray(P, float).reshape(-1, 3)
    k = len(P)
    idx = np.full(n, -1)
    okp = None if prev is None else np.isfinite(prev).all(1)
    has_prev = okp is not None and okp.sum() >= 2
    if k == 0:
        return idx
    pen = [0.0] * k if pen is None else list(pen)
    # ---- 후보 줄이기
    kmax = n + 2 if kmax is None else kmax
    if k > kmax:
        if has_prev:
            near = np.min(_norm(P[:, None, :] - prev[okp][None, :, :], axis=2), axis=1)
        elif ref is not None and finite(ref):
            near = _norm(P - ref, axis=1) * 0.2
        else:
            near = np.zeros(k)
        keep = np.argsort(np.asarray(pen) + near, kind="stable")[:kmax]
        sub_idx = order_chain(P[keep], n, prev, ref, w_prev, gate, [pen[i] for i in keep], seglen, kmax, anat)
        return np.array([keep[i] if i >= 0 else -1 for i in sub_idx])
    # 거리 표 (파이썬 float 로 미리 계산 → 경우의 수 루프가 빠름)
    D = _norm(P[:, None, :] - P[None, :, :], axis=2).tolist()
    if has_prev:
        DP = np.minimum(_norm(P[:, None, :] - np.nan_to_num(prev)[None, :, :], axis=2), 40.0).tolist()
        okl = [bool(x) for x in okp]
    if k >= n:
        sl = None if seglen is None else [float(x) for x in seglen]
        wl = 0.3 if sl is not None else 1.0
        best_c, best_p = None, None
        Pl = list(P)
        tab = _anat_tables(Pl, anat) if anat else None
        for sub in itertools.combinations(range(k), n):
            for perm in itertools.permutations(sub):
                c = anat_cost(Pl, perm, anat, tab) if anat else 0.0
                for j in range(n - 1):
                    L = D[perm[j]][perm[j + 1]]
                    c += wl * L
                    if sl is not None:                    # 굽히면 마커 사이가 늘어남(장갑·피부) → 짧아지는 쪽만 크게 벌점
                        c += 3.0 * max(0.0, sl[j] - L) + 1.0 * max(0.0, L - sl[j] * 1.35)
                for j in range(n):
                    c += pen[perm[j]]
                    if has_prev and okl[j]:
                        c += w_prev * DP[perm[j]][j]
                if best_c is None or c < best_c:
                    best_c, best_p = c, list(perm)
        perm = best_p
        if not has_prev and seglen is None and ref is not None and finite(ref):
            if _norm(P[perm[0]] - ref) < _norm(P[perm[-1]] - ref):
                perm = perm[::-1]                                 # 손끝 = 손 중심에서 먼 끝
        return np.array(perm)
    # 일부만 보임: 직전 위치에 가까운 칸으로만 배정 (직전 정보 없으면 번호를 알 수 없음)
    if not has_prev:
        return idx
    labels = [j for j in range(n) if okp[j]]
    best = None
    for kk in range(min(k, len(labels)), 0, -1):                  # 최대한 많이 배정
        for pts in itertools.combinations(range(k), kk):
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


# --------------------------------------------------------------------------- 3) 각도
def signed_angle(u, v, axis):
    """u → v 회전각 (axis 둘레, 부호 있음, deg). 두 벡터를 axis 에 수직인 평면에 투영해서 잼 (옆으로 벌어지는 성분 제외)."""
    a = unit(np.asarray(axis, float))
    u2, v2 = u - a * np.dot(u, a), v - a * np.dot(v, a)
    if _norm(u2) < 1e-6 or _norm(v2) < 1e-6:
        return float("nan")
    return math.degrees(math.atan2(float(np.dot(a, _cross(u2, v2))), float(np.dot(u2, v2))))


def finger_angles(chain_tb, ref=None, axis=None):
    """chain_tb (n,3) 손끝→뿌리.  반환 [뿌리 마커 각도, ...] 길이 n-1 (뿌리부터). 못 구하면 nan.
    마커 j(뿌리=0) 에서의 굽힘 = (그 앞 점 → 마커 j) 방향과 (마커 j → 다음 마커) 방향 사이 각. 0° = 일직선.
    뿌리 마커의 '앞 점' = 손등 기준(ref). 없으면 nan.
    axis 가 있으면 그 축(손가락 관절의 굽힘 축, 예: 검지 MCP → 중지 MCP) 둘레의 부호 있는 각:
      굽힘 = +, 과신전 = -. 손등 마커가 관절보다 높이 있어도(장치 위) 굽힐수록 단조롭게 커짐."""
    C = np.asarray(chain_tb, float)[::-1]
    out = []
    for j in range(len(C) - 1):
        a = ref if j == 0 else C[j - 1]
        if not finite(a, C[j], C[j + 1]):
            out.append(float("nan"))
            continue
        if axis is not None:
            out.append(signed_angle(C[j] - a, C[j + 1] - C[j], axis))
        else:
            out.append(angle_deg(C[j] - a, C[j + 1] - C[j]))
    return out


def side_profile(chain_tb, ref, angles, scale=1.0):
    """손가락을 옆에서 본 그림용 2D 꺾은선 [(x, y)]: 뿌리에서 오른쪽(+x)으로 출발, 관절마다 굽힘각만큼 아래(+y)로 꺾음.
    실제 마디 길이(mm)·실제 각도 그대로 → '내 손가락이 지금 이만큼 굽었다' 를 평면에 펼쳐 보여줌.
    ref 가 있으면 손등 → MCP 마디부터 그림. 각도 nan 은 0 으로 그림."""
    C = list(np.asarray(chain_tb, float)[::-1])
    pts3 = ([ref] if ref is not None and finite(ref) else []) + C
    first = 0 if len(pts3) == len(C) + 1 else 1            # 꺾는 각도 목록에서 시작 위치
    if len(pts3) < 2 or not all(finite(p) for p in pts3):
        return None
    xy, heading = [(0.0, 0.0)], 0.0
    for s in range(len(pts3) - 1):
        if s > 0:
            a = angles[first + s - 1] if first + s - 1 < len(angles) else 0.0
            heading += math.radians(a if np.isfinite(a) else 0.0)
        L = float(_norm(pts3[s + 1] - pts3[s])) * scale
        x, y = xy[-1]
        xy.append((x + L * math.cos(heading), y + L * math.sin(heading)))
    return xy


# --------------------------------------------------------------------------- 4) 손 하나
class HandModel:
    """마커 번호 유지 + 떨림 줄이기 + 잠깐 가려짐 유지 + 관절 각도.
    smooth: 최소 반영 비율 (1=그대로, 작을수록 부드럽지만 늦음). 빨리 움직이면 자동으로 덜 거름."""

    def __init__(self, name, fingers=FINGERS, smooth=0.4, hold=8, seg=(8.0, 75.0), back_max=150.0, hold_angle=3):
        """seg: 이웃 마커 사이 거리 허용 범위 (mm). 벗어나면 손가락이 아님 (배경 오검출 등) → 그 프레임 버림.
        back_max: 손등 기준 ~ 뿌리 마커 최대 거리."""
        self.name, self.fingers, self.smooth, self.hold = name, fingers, smooth, hold
        self.max_rate, self.max_speed, self.tau = 400.0, 600.0, 0.05   # 출력: 각도 deg/s, 점 mm/s, 평활 시정수 s
        self.seg, self.back_max, self.hold_angle = seg, back_max, hold_angle
        # (2026-12-03) 편 손(O)에서 등록한 순서·치수. reset() (T 키)으로는 지워지지 않고 reg_clear() (X 키)로만 지움.
        self.tmpl, self.reg_buf, self.reg_fixed = {}, None, 0
        self.band_slot = {f["key"]: np.zeros(f["n"], int) for f in fingers}      # 검은 띠가 보인 점이 들어간 칸별 횟수 (손끝→뿌리)
        self.band_now = {f["key"]: None for f in fingers}
        self.band_on = False                               # 이 손(장갑)의 PIP 마커에 검은 띠가 있는가 (step4 --band 가 켬)
        self.seg_max = {}                                  # 손가락별: 띠로 순서가 확인된 프레임에서 본 마디 길이의 최댓값 (굽힐 때 늘어나는 양)
        self.reset()

    def _seg_hi(self, k, j, s):
        """마디 j (등록 길이 s) 가 굽혔을 때 늘어날 수 있는 길이: (벌점이 붙기 시작하는 길이, 그 넘으면 거부하는 길이).
        기본은 등록 길이의 1.4배+4 / 1.6배+8. 띠로 순서가 확인된 프레임에서 그보다 길게 본 적이 있으면 그만큼 넓힌다
        (2026-12-05 녹화: 중지 DIP~PIP 가 편 손 22 mm → 굽히면 34~48 mm 로, 기본 한계를 넘어 맞는 점이 거부됐다)."""
        soft, hard = 1.4 * s + 4.0, 1.6 * s + 8.0
        mx = self.seg_max.get(k)
        if mx is not None:
            soft, hard = max(soft, float(mx[j]) + 2.0), max(hard, float(mx[j]) + 8.0)
        return soft, hard

    def band_share(self, k):
        """검은 띠가 보인 프레임 중 제자리(검지·중지 = PIP, 엄지 = MCP)에 들어간 비율과 횟수. 아직 안 보였으면 (None, 0)"""
        tot = int(self.band_slot[k].sum())
        if tot == 0:
            return None, tot
        return float(self.band_slot[k][-2 if k in HINGE_FINGERS else -1]) / tot, tot

    # ------------------------------------------------------------------ (2026-12-03) 편 손에서 순서·치수 등록 → 잠금
    # 편 손은 순서가 가장 확실한 자세다: 손등 마커에서 먼 순서 = 손끝 → 뿌리, 그리고 그 순서가 '가장 짧게 잇는 순서'와 같다.
    # 두 단서가 일치하는 프레임만 모아 (a) 마디 길이 (b) 손등~MCP 거리 를 등록하고, 그 뒤로는
    #   · 이 치수를 다시 학습하지 않는다 (꼬인 상태에서 틀린 치수를 배우는 일이 없어짐)
    #   · 순서를 고를 때/꼬임에서 빠져나올 때 이 치수와 맞는지를 같이 본다
    #   · 손등 마커 거리만으로 손가락을 뒤집는 검사(_check_direction)는 끈다 (엄지를 접으면 오작동)
    def reg_start(self):
        self.reg_buf = {f["key"]: [] for f in self.fingers}
        self.reg_buf["_im"] = []

    def _canonical(self, P):
        """편 손에서의 순서 (손끝→뿌리) = 손등 마커에서 먼 순서. '가장 짧게 잇는 순서'와 다르면 None (자세가 애매함)."""
        d = [float(_norm(p - self.ref)) for p in P]
        order = sorted(range(len(P)), key=lambda i: -d[i])
        Q = np.array([P[i] for i in order])
        best = min(itertools.permutations(range(len(P))), key=lambda pm: _chain_len(np.array([P[i] for i in pm])))
        if list(best) != order and list(best)[::-1] != order:
            return None
        L = _norm(np.diff(Q, axis=0), axis=1)
        if L.min() < self.seg[0] or L.max() > self.seg[1]:
            return None
        return order

    def reg_sample(self):
        """O 를 누르고 가만히 있는 동안 매 프레임 호출 (update 뒤). 마커가 전부 실제로 보인 손가락만 표본으로."""
        if self.reg_buf is None or self.ref is None or self.ref_miss > 0:
            return
        roots = {}
        for f in self.fingers:
            k = f["key"]
            P = self.pts[k]
            if not np.isfinite(P).all() or self.miss[k].max() > 0 or any(s in ("hold", "est", "-") for s in self.src[k]):
                continue
            order = self._canonical(P)
            if order is None:
                continue
            Q = P[order]
            self.reg_buf[k].append(dict(seglen=_norm(np.diff(Q, axis=0), axis=1), palm_d=float(_norm(Q[-1] - self.ref)),
                                        same=order == list(range(len(P)))))
            roots[k] = Q[-1]
        if all(k in roots for k in HINGE_FINGERS):
            self.reg_buf["_im"].append(float(_norm(roots[HINGE_FINGERS[0]] - roots[HINGE_FINGERS[1]])))

    def reg_finish(self, min_n=8):
        """등록 끝. 반환 {손가락: True/False}. 등록된 손가락은 지금 들고 있는 순서도 편 손 순서로 맞춘다."""
        buf, self.reg_buf = self.reg_buf, None
        out = {}
        if buf is None:
            return out
        for f in self.fingers:
            k = f["key"]
            S = buf[k]
            out[k] = len(S) >= min_n
            if not out[k]:
                continue
            self.tmpl[k] = dict(seglen=np.median(np.array([s["seglen"] for s in S]), axis=0), palm_d=float(np.median([s["palm_d"] for s in S])), n=len(S))
            self.seglen[k], self.seg_n[k] = self.tmpl[k]["seglen"].copy(), 1000
            if sum(not s["same"] for s in S) > len(S) / 2 and self.ref is not None and np.isfinite(self.pts[k]).all():
                order = self._canonical(self.pts[k])              # 지금까지 들고 있던 순서가 틀려 있었음 → 바로잡음
                if order is not None and order != list(range(len(order))):
                    self.pts[k] = self.pts[k][order].copy()
                    self.vis[k] = self.vis[k][order].copy()
                    self.src[k] = [self.src[k][i] for i in order]
                    self.miss[k] = self.miss[k][order].copy()
                    self.reg_fixed += 1
            self.flip[k] = 0
            self.reorder[k] = 0
        if all(k in self.tmpl for k in HINGE_FINGERS) and len(buf["_im"]) >= min_n:
            self.palm = {k: self.tmpl[k]["palm_d"] for k in HINGE_FINGERS}
            self.palm["im"] = float(np.median(buf["_im"]))
            self.palm_n, self.tmpl["_palm"] = 1000, dict(self.palm)
        return out

    def reg_clear(self):
        self.tmpl, self.reg_buf = {}, None
        self.palm, self.palm_n, self.palm_buf = {}, 0, []     # 잠금 풀기: 손바닥 치수는 처음부터 다시 학습
        for f in self.fingers:
            self.seg_n[f["key"]] = min(self.seg_n[f["key"]], 10)

    def locked(self, k):
        return k in self.tmpl

    def _reach(self, k):
        """이 손가락 마커가 손등 마커에서 떨어질 수 있는 최대 거리 [mm] (등록 치수로. 등록 전이면 220)."""
        t = self.tmpl.get(k)
        if t is None:
            return 220.0
        return float(t["palm_d"]) + sum(self._seg_hi(k, q, float(s))[0] for q, s in enumerate(t["seglen"])) + 15.0

    def _assign_tmpl(self, k, P, pen, prev, anat, miss_pen=35.0, w_prev=0.15, band=None):
        """(2026-12-03) 등록한 손가락의 마커 배정. 반환 idx (n,) 손끝→뿌리 칸마다 P 의 번호 또는 -1.
        order_chain 은 후보가 n 개 이상이면 반드시 n 개를 다 써서, 틀린 점이 하나만 섞여도(한 카메라 depth 가 책상을 읽은 점 등)
        사슬 전체가 '말이 안 됨'으로 버려졌다 (녹화 rec_20261203_194301 37초: 삼각측량된 DIP·PIP·MCP 3개가 있는데도 전부 버림).
        여기서는 칸을 비워 둘 수 있다: 등록한 마디 길이·손등~MCP 거리에 맞는 점만 칸에 넣고, 안 맞는 점은 안 쓴다.
          비용 = 점 벌점 + 빈 칸 벌점 + 마디 길이 어긋남 + 손등 거리 어긋남 + 직전 위치와의 거리×w_prev(최대 40 mm) + 관절 꺾임 벌점"""
        t = self.tmpl[k]
        n, m = len(t["seglen"]) + 1, len(P)
        sl = [float(x) for x in t["seglen"]]
        hi = [self._seg_hi(k, q, sl[q]) for q in range(n - 1)]
        hinge = k in HINGE_FINGERS
        ref = self.ref if (self.ref is not None and self.ref_miss <= self.hold) else None
        tol = ANAT_PALM_TOL if hinge else 15.0
        D = _norm(np.asarray(P)[:, None, :] - np.asarray(P)[None, :, :], axis=2).tolist() if m else []
        dref = [float(_norm(p - ref)) for p in P] if ref is not None else None
        dprev = None
        if prev is not None:
            dprev = [[min(40.0, float(_norm(P[i] - prev[j]))) if np.isfinite(prev[j]).all() else None for j in range(n)] for i in range(m)]
        Pl = list(P)
        tab = _anat_tables(Pl, anat) if (anat and m) else None
        best = [n * miss_pen + 1e-6, [-1] * n]

        def rec(j, cur, used, cost, last):
            """j: 채울 칸 (뿌리 n-1 부터 손끝 0 으로). last: 가장 최근에 채운 칸 번호 (없으면 None)"""
            if cost >= best[0]:
                return
            if j < 0:
                if any(i >= 0 for i in cur):
                    c = cost + (anat_cost(Pl, cur, anat, tab) if tab is not None else 0.0)
                    if c < best[0]:
                        best[0], best[1] = c, list(cur)
                return
            for i in range(m):
                if i in used:
                    continue
                if band is not None and j != n - 2 and BAND_ENFORCE and self.band_on and band[i] >= BAND_THR:
                    continue                                   # 띠가 확실히 보인 점은 PIP 칸에만 (다른 칸에는 못 들어감)
                c = cost + pen[i]
                if band is not None and j != n - 2 and BAND_ENFORCE and self.band_on and band[i] > BAND_LO:
                    # 검은 띠가 보인 점은 PIP 칸(뿌리에서 둘째)에만. 점수가 애매하면(BAND_LO~BAND_THR+) 벌점도 작게
                    c += BAND_PEN * min(1.0, (band[i] - BAND_LO) / (BAND_HI - BAND_LO))
                if dprev is not None and dprev[i][j] is not None:
                    c += w_prev * dprev[i][j]
                if j == n - 1 and dref is not None:
                    e = abs(dref[i] - t["palm_d"])
                    if e > tol + 14.0:
                        continue
                    c += ANAT_W_PALM * max(0.0, e - tol)
                if last is not None:
                    L = D[i][cur[last]]
                    if last == j + 1:                         # 이웃 칸: 마디 길이 (굽히면 늘어남)
                        s = sl[j]
                        soft, hard = hi[j]
                        if L < s - 10.0 or L > hard:
                            continue
                        # 늘어난 만큼 약한 벌점(0.3/mm)을 항상 준다. 2026-12-05 녹화: 가만히 있는 손의 중지에서 DIP·PIP 가 뒤바뀐 배정
                        # (마디 50·24·73 mm, 등록 26·24·49)이 '한계 안'이라 벌점이 10 뿐이었고, 직전 위치 벌점(14)보다 싸서 200초 동안 안 돌아왔다.
                        c += 3.0 * max(0.0, s - L - 4.0) + 1.0 * max(0.0, L - soft) + 0.3 * max(0.0, L - s - 3.0)
                    else:                                     # 사이에 빈 칸: 그 사이 마디 길이의 합보다 멀 수 없음
                        if L < 8.0 or L > sum(hi[q][0] for q in range(j, last)) + 2.0:
                            continue
                cur[j] = i
                used.add(i)
                rec(j - 1, cur, used, c, j)
                used.discard(i)
                cur[j] = -1
            rec(j - 1, cur, used, cost + miss_pen, last)      # 이 칸을 비워 둠

        rec(n - 1, [-1] * n, set(), 0.0, None)
        return np.array(best[1])

    def _tmpl_cost(self, k, P, perm):
        """등록한 치수와 안 맞는 정도 (mm 눈금). perm = 손끝→뿌리 순서의 P 번호. 굽히면 마커 사이가 늘어나므로 늘어나는 쪽은 넉넉히."""
        t = self.tmpl.get(k)
        if t is None or any(i < 0 for i in perm):
            return 0.0
        c = 0.0
        for j in range(len(perm) - 1):
            L = float(_norm(P[perm[j]] - P[perm[j + 1]]))
            s = float(t["seglen"][j])
            c += 3.0 * max(0.0, s - L - 4.0) + 1.0 * max(0.0, L - 1.4 * s - 4.0)
        if self.ref is not None and self.ref_miss <= self.hold:
            tol = ANAT_PALM_TOL if k in HINGE_FINGERS else 15.0     # 엄지 뿌리는 움직이는 관절이라 넉넉히
            c += ANAT_W_PALM * max(0.0, abs(float(_norm(P[perm[-1]] - self.ref)) - t["palm_d"]) - tol)
        return c

    def reset(self):
        self.pts = {f["key"]: np.full((f["n"], 3), np.nan) for f in self.fingers}
        self.src = {f["key"]: ["-"] * f["n"] for f in self.fingers}
        self.miss = {f["key"]: np.zeros(f["n"], int) for f in self.fingers}
        self.angles = {f["key"]: [float("nan")] * (f["n"] - 1) for f in self.fingers}
        self.seglen = {f["key"]: None for f in self.fingers}      # 학습한 마디 길이 (손끝→뿌리)
        self.seg_n = {f["key"]: 0 for f in self.fingers}
        self.flip = {f["key"]: 0 for f in self.fingers}
        self.axis, self.axis_raw, self.axis_vote = None, None, 0.0   # 검지·중지 굽힘 축 (검지 MCP → 중지 MCP), 부호 투표
        self.sign_bad, self.sign_flipped = 0, 0
        self.palm, self.palm_n, self.palm_buf = {}, 0, []
        self.ref_rel = None                            # 손등 마커 - 중지 MCP (손바닥은 단단 → 천천히만 바뀜)
        self.hand_d = np.zeros(3)                      # 이번 프레임 손 이동량
        self.ref_rej = 0                               # 손등 마커 측정이 연속으로 거부된 횟수
        self.reorder = {f["key"]: 0 for f in self.fingers}                 # (v2) 해부학적으로 더 나은 순서가 연속으로 나온 프레임 수
        self.reorder_count = {f["key"]: 0 for f in self.fingers}           # (v2) 실제로 순서를 바꾼 횟수 (확인용)
        self.mcp_rej = {f["key"]: 0 for f in self.fingers}                 # 손바닥(단단한 부분) 거리: 손등 마커 ~ 각 손가락 MCP (mm)
        self.ref, self.ref_miss = None, 0
        self.center = None
        self.est = {f["key"]: [False] * (f["n"] - 1) for f in self.fingers}   # 관절별 '추정값' (마커가 한동안 안 보임)
        # 출력 평활 상태
        self.t_last, self._mode = None, None
        self.angles_raw = {f["key"]: [float("nan")] * (f["n"] - 1) for f in self.fingers}
        self.a_hist = {f["key"]: [[] for _ in range(f["n"] - 1)] for f in self.fingers}
        self.a_out = {f["key"]: [float("nan")] * (f["n"] - 1) for f in self.fingers}
        self.vis = {f["key"]: np.full((f["n"], 3), np.nan) for f in self.fingers}     # 화면용 (연속적으로 움직이는) 점
        self.vis_ref = None
        for k, t in self.tmpl.items():                                    # 등록한 치수는 reset 뒤에도 그대로 씀
            if k == "_palm":
                self.palm, self.palm_n = dict(t), 1000
            else:
                self.seglen[k], self.seg_n[k] = t["seglen"].copy(), 1000

    def _filt(self, old, new):
        if old is None or not finite(old):
            return new.copy()
        a = min(1.0, self.smooth + float(_norm(new - old)) / 40.0)
        return old + a * (new - old)

    def _ref_ok(self, r):
        """손등 기준 후보가 그럴듯한가: 손 중심에서 back_max 이내, 손가락 뿌리 마커들과 15mm~back_max"""
        if self.center is not None and _norm(r - self.center) > self.back_max:
            return False
        bases = [self.pts[f["key"]][-1] for f in self.fingers if finite(self.pts[f["key"]][-1])]
        if bases:
            d = min(float(_norm(r - b)) for b in bases)
            if not (15.0 <= d <= self.back_max):
                return False
        return True

    def _plausible(self, pts):
        """손끝→뿌리 순서 점들 (없으면 None): 이웃 마커 거리가 손가락 마디 길이로 말이 되나"""
        for a, b in zip(pts[:-1], pts[1:]):
            if a is not None and b is not None:
                L = float(_norm(a - b))
                if not (self.seg[0] <= L <= self.seg[1]):
                    return False
        return True

    @property
    def sign_ready(self):
        """검지·중지 굽힘 방향(부호)이 확정됐나 (처음에 검지/중지를 한 번 굽혔다 펴면 정해짐)"""
        return self.axis is not None and abs(self.axis_vote) >= SIGN_VOTES

    def _update_axis(self):
        """검지·중지 굽힘 축 = 검지 MCP → 중지 MCP 방향 (천천히 갱신).
        부호(손 좌우에 따라 반대)는 'PIP 를 확실히 굽혔을 때 + 가 나오게' 투표로 정함."""
        I, M = self.pts.get("index"), self.pts.get("middle")
        if I is None or M is None or not (finite(I[-1]) and finite(M[-1])):
            return
        stereo_both = self.src["index"][-1] == "stereo" and self.src["middle"][-1] == "stereo"
        v = M[-1] - I[-1]
        if self.tmpl.get("_palm"):
            # (2026-12-03) 편 손에서 MCP 간격을 등록한 뒤: 두 MCP 가 이번 프레임에 실제로 보였고 간격이 등록값 ±3 mm 면 (삼각측량이 아니어도) 씀.
            # 축이 많이 틀어져 있을수록 빨리 따라간다. 녹화 rec_20261203_192442: 예전 방식은 손목을 돌리면 축이 수 초~20초 동안
            # 25~85° (최대 140°) 뒤처져서 굽힘각이 손목 회전만으로 바뀌었다 (두 MCP 가 다 삼각측량인 프레임이 65% 뿐이라 그동안 축이 멈춤).
            seen = all(self.miss[k][-1] == 0 and self.src[k][-1] not in ("hold", "est") for k in ("index", "middle"))
            if seen and abs(float(_norm(v)) - self.palm["im"]) <= 3.0:
                v = unit(v)
                a = min(0.6, max(0.08, angle_deg(self.axis_raw, v) / 30.0)) if self.axis_raw is not None else 1.0
                self.axis_raw = v if (self.axis_raw is None or float(np.dot(self.axis_raw, v)) < -0.5) else unit((1 - a) * self.axis_raw + a * v)
        elif _norm(v) >= 8.0 and (stereo_both or self.axis_raw is None):
            # 관절 축은 손 전체가 돌 때만 천천히 바뀜 → 두 MCP 가 다 삼각측량일 때만, 강하게 평활 (MCP 간격 19mm 라 잡음에 민감)
            v = unit(v)
            self.axis_raw = v if self.axis_raw is None else unit(0.95 * self.axis_raw + 0.05 * v)
        if self.axis_raw is None:
            return
        for k in HINGE_FINGERS:
            C = self.pts[k][::-1]                               # MCP, PIP, DIP, TIP
            sl = self.seglen[k]
            # 방향(손끝/뿌리)이 확인된 손가락만 증거로 씀: 마디 길이 학습됨 + 뿌리 마디가 손끝 마디보다 긺
            trusted = sl is not None and self.seg_n[k] >= 10 and sl[-1] > sl[0] + 5.0 and self.miss[k][:3].max() == 0
            if not trusted or not finite(C[0], C[1], C[2]):
                continue
            pip_un = angle_deg(C[1] - C[0], C[2] - C[1])
            if abs(self.axis_vote) < SIGN_VOTES:                # 부호가 아직 안 정해짐 → 증거 모으기
                # PIP 를 확실히 굽혔을 때 PIP 각이 + 가 나와야 함 (PIP 는 거의 젖혀지지 않음 → 해부학적으로 확실)
                # (손등 마커 위치로 정하는 방법은 마커 위치·손 자세에 따라 틀려서 안 씀: 2026-11-27 녹화에서 반대로 나옴)
                if pip_un > 25:
                    sg = signed_angle(C[1] - C[0], C[2] - C[1], self.axis_raw)
                    self.axis_vote += 1 if sg > 0 else -1
            # (정해진 뒤 자동으로 뒤집는 기능은 마커가 잘못 잡힌 순간에 오작동해서 뺌. 부호는 처음 PIP 굽힘으로만 정함)
        self.axis = self.axis_raw * (1.0 if self.axis_vote >= 0 else -1.0)

    def _extend_chain(self, k, obs, idx):
        """빈 칸 j 옆(j±1)에 배정된 점이 있으면, 안 쓴 점 중 그 점에서 마디 길이(학습값, 없으면 12~65mm)만큼 떨어지고
        사슬을 되돌아가지 않는(반대쪽 이웃과 멀어지는) 점을 그 칸에 넣음. 바뀔 게 없을 때까지 반복."""
        n = len(idx)
        sl = self.seglen[k] if self.seg_n[k] >= 10 else None
        band_rule = self.band_on and BAND_ENFORCE and k in self.tmpl
        jb = n - 2 if k in HINGE_FINGERS else n - 1               # 띠 마커 칸 (검지·중지 = PIP, 엄지 = MCP)
        changed = True
        while changed:
            changed = False
            used = {int(i) for i in idx if i >= 0}
            free = [i for i in range(len(obs)) if i not in used and not obs[i].get("weak")]
            if not free:
                return
            for j in range(n):
                if idx[j] >= 0:
                    continue
                best = None
                for nb, si, far in ((j + 1, j, j + 2), (j - 1, j - 1, j - 2)):   # 이웃 칸, 마디 번호, 이웃의 반대쪽 칸
                    if not (0 <= nb < n) or idx[nb] < 0:
                        continue
                    A = obs[idx[nb]]["p"]
                    lo, hi = (sl[si] - 6.0, sl[si] * 1.4 + 4.0) if sl is not None else (12.0, 65.0)
                    for q in free:
                        if band_rule and j != jb and float(obs[q].get("band", 0.0)) >= BAND_THR:
                            continue                            # 띠가 보인 점은 띠 마커 칸에만
                        L = float(_norm(obs[q]["p"] - A))
                        if not (lo <= L <= hi):
                            continue
                        if j == n - 1 and self._palm_bad(k, obs[q]["p"]):
                            continue
                        if 0 <= far < n and idx[far] >= 0:      # 되돌아가지 않기: 반대쪽 이웃보다 A 에서 멀리 있어야
                            if _norm(obs[q]["p"] - obs[idx[far]]["p"]) <= L:
                                continue
                        err = abs(L - sl[si]) if sl is not None else 0.0
                        if best is None or err < best[0]:
                            best = (err, q)
                if best is not None:
                    idx[j] = best[1]
                    free.remove(best[1])
                    changed = True

    def _learn_palm(self):
        """손바닥 치수 학습: 손등 마커 ~ 검지 MCP, ~ 중지 MCP, 검지 MCP ~ 중지 MCP (실측: 프레임 사이 ±1mm 로 일정).
        잘못 배우면 진짜 MCP 를 계속 거부하게 되므로 (2026-11-27 녹화: 처음 0.4초에 틀리게 배워서 검지 MCP 65% 거부)
          - 손등 마커와 검지·중지 마커 4개가 전부 이번 프레임에 삼각측량으로 보이고
          - 두 손가락 모두 방향이 확인된 (마디 길이 학습됨 + 뿌리 마디가 가장 긺) 프레임만 모아서
          - 최근 90개의 중앙값을 씀 (초기 실수는 밀려나서 사라짐)"""
        if self.ref is None or self.ref_miss > 0 or self.tmpl.get("_palm"):     # 편 손에서 등록했으면 다시 배우지 않음
            return
        ks = [f["key"] for f in self.fingers if f["key"] in HINGE_FINGERS]
        if len(ks) != 2:
            return
        for k in ks:
            sl = self.seglen[k]
            if sl is None or self.seg_n[k] < 10 or not (sl[-1] > sl[0] + 5.0):
                return
            if not all(s_ == "stereo" for s_ in self.src[k]) or self.miss[k].max() > 0:
                return
        d = {k: float(_norm(self.pts[k][-1] - self.ref)) for k in ks}
        d["im"] = float(_norm(self.pts[ks[0]][-1] - self.pts[ks[1]][-1]))
        self.palm_buf.append(d)
        if len(self.palm_buf) > 90:
            self.palm_buf.pop(0)
        self.palm_n = len(self.palm_buf)
        self.palm = {k: float(np.median([b[k] for b in self.palm_buf])) for k in d}

    def _hand_motion(self, fused, ref_pt):
        """이번 프레임 손 이동량 (mm 벡터): 직전 중지 MCP 근처(25mm)의 삼각측량 노랑 점 → 없으면 손등 마커 → 없으면 0"""
        M = self.pts["middle"][-1] if "middle" in self.pts else None
        if M is not None and finite(M) and self.miss["middle"][-1] <= self.hold:
            cands = [np.asarray(o["p"], float) for o in fused.get("yellow", []) if o["src"] == "stereo"]
            if cands:
                d = min(cands, key=lambda q: float(_norm(q - M))) - M
                if _norm(d) <= 25.0:
                    return d
        if self.ref is not None and ref_pt is not None and finite(ref_pt):
            d = np.asarray(ref_pt, float) - self.ref
            if _norm(d) <= 25.0:
                return d
        return np.zeros(3)

    def _mcp_jump(self, k, X):
        """MCP 후보 X 가 '직전 MCP + 손 움직임' 에서 RIGID_TOL 넘게 떨어졌나 (직전 위치가 최근 것일 때만 검사)"""
        last = self.pts[k][-1]
        if X is None or not finite(last) or self.miss[k][-1] > self.hold:
            self.mcp_rej[k] = 0
            return False
        if float(_norm(X - (last + self.hand_d))) <= RIGID_TOL:
            self.mcp_rej[k] = 0
            return False
        self.mcp_rej[k] += 1                                   # 계속 다르면 (GATE_ESCAPE 번) 내 위치가 틀린 것 → 받아들임
        if self.mcp_rej[k] >= GATE_ESCAPE:
            self.mcp_rej[k] = 0
            return False
        return True

    def _stabilize_ref(self, ref_pt):
        """손등 마커 3D 는 프레임마다 몇 mm 씩 튐 (손목 밴드 위, 보는 방향마다 중심이 다름) → MCP 각도가 같이 튐.
        손등 마커와 중지 MCP(거의 항상 삼각측량) 는 같은 손바닥 위라 둘의 상대 위치는 손을 돌릴 때만 천천히 바뀜:
        상대 위치를 강하게 평활하고, 한 프레임에 8mm 넘게 튀면 무시."""
        M = self.pts["middle"][-1] if "middle" in self.pts else None
        if M is None or not finite(M) or self.src["middle"][-1] != "stereo":
            return
        if ref_pt is not None and finite(ref_pt):
            rel = np.asarray(ref_pt, float) - M
            if self.ref_rel is None:
                self.ref_rel = rel
            elif _norm(rel - self.ref_rel) <= 8.0:
                self.ref_rel = 0.85 * self.ref_rel + 0.15 * rel
        if self.ref_rel is not None and self.ref is not None:
            self.ref = M + self.ref_rel

    def _palm_ready(self, k):
        return self.ref is not None and self.palm_n >= 15 and k in HINGE_FINGERS and k in self.palm

    def _palm_ray(self, k, rays, tol=8.0, jump=15.0):
        """한 카메라만 본 MCP: 손바닥은 단단하므로 MCP 는 (손등 마커에서 palm[k] 떨어진 구) ∩ (그 카메라 광선) 위에 있음.
        두 교점 중 다른 손가락 MCP 와의 거리(palm['im'])가 맞는 것. depth 없이 한 카메라로 정확한 3D. 반환 (X, 광선 번호) 또는 None"""
        if not self._palm_ready(k) or "im" not in self.palm or not rays:
            return None
        other = [q for q in HINGE_FINGERS if q != k]
        O = self.pts[other[0]][-1] if other else None
        if O is None or not finite(O) or self.miss[other[0]][-1] > 2:
            return None
        best = None
        for qi, r_ in enumerate(rays):
            w = r_["o"] - self.ref
            b = float(np.dot(r_["d"], w))
            c = float(np.dot(w, w)) - self.palm[k] ** 2
            disc = b * b - c
            if disc < -(tol * self.palm[k]):                   # 광선이 구에서 많이 벗어남
                continue
            ts = [-b] if disc <= 0 else [-b - disc ** 0.5, -b + disc ** 0.5]
            for t in ts:
                if t <= 0:
                    continue
                X = r_["o"] + t * r_["d"]
                e = abs(float(_norm(X - O)) - self.palm["im"]) + abs(float(_norm(X - self.ref)) - self.palm[k])
                if e > tol:
                    continue
                last = self.pts[k][-1]
                if finite(last) and self.miss[k][-1] <= 3:      # 직전 위치와 이어지는 쪽 (두 교점 사이 왔다갔다 방지)
                    mv = float(_norm(X - last))
                    if mv > jump:
                        continue
                    e += 0.3 * mv
                if best is None or e < best[0]:
                    best = (e, X, qi)
        if best is None:
            return None
        return best[1], best[2]

    def _palm_bad(self, k, p, tol=10.0):
        """MCP 후보 p 가 손등 마커에서 학습한 거리(±tol mm)에 없으면 True (학습 전이거나 손등 마커 없으면 False)"""
        if p is None or not self._palm_ready(k):
            return False                                        # 엄지 뿌리(CMC)는 움직이는 관절이라 손바닥 거리 검사 안 함
        return abs(float(_norm(p - self.ref)) - self.palm[k]) > tol

    def _chain_from_rays(self, k, free, idx, stretch=1.08, slots=None):
        """한 카메라만 본 마커를 손가락 모양으로 복원 (depth 없이).
        이웃 관절(뿌리 쪽) 위치 A 를 알고 마디 길이 L 을 알면, 그 마커는 '그 카메라 광선' 위에서 A 로부터 L 떨어진 점.
        뿌리(MCP) 쪽에서 손끝 쪽으로 차례로 채움. 교점이 둘이면: 관절각이 사람 손으로 가능한 쪽 + 직전 자세와 이어지는 쪽.
        (굽히면 마커 사이가 조금 늘어나서 L 에 stretch 를 곱함.)  채운 점의 출처 = "1cam"."""
        sl = self.seglen[k]
        n = len(idx)
        if sl is None or self.seg_n[k] < 10 or not free:
            return
        for j in range(n - 2, -1, -1):                          # PIP → ... → 손끝
            if idx[j] != -1 or not free or (slots is not None and j not in slots):
                continue
            A = self.pts[k][j + 1]
            known = idx[j + 1] != -1 or (finite(A) and self.miss[k][j + 1] <= self.hold)
            if not known or not finite(A):
                continue
            r = float(sl[j]) * stretch
            cur = self.pts[k][j]
            B = self.pts[k][j + 2] if j + 2 < n else None       # A 의 뿌리 쪽 이웃 (관절각 확인용)
            best = None
            for qi, ry in enumerate(free):
                w = ry["o"] - A
                b = float(np.dot(ry["d"], w))
                c = float(np.dot(w, w)) - r * r
                dray = max(float(np.dot(w, w)) - b * b, 0.0) ** 0.5       # 광선과 A 사이 거리
                if dray > r * 1.15 or dray < 0.25 * r:          # 너무 멀거나, A 자신을 보는 광선(거의 0)
                    continue
                disc = b * b - c
                ts = [-b] if disc <= 0 else [-b - disc ** 0.5, -b + disc ** 0.5]
                for t in ts:
                    if t <= 0:
                        continue
                    X = ry["o"] + t * ry["d"]
                    score = 0.0
                    if B is not None and finite(B) and k in HINGE_FINGERS and self.sign_ready:
                        ang = signed_angle(A - B, X - A, self.axis)      # 관절 A 의 굽힘각
                        if not (-25.0 <= ang <= 125.0):
                            continue
                    if finite(cur):
                        score += 0.3 * float(_norm(X - cur))
                    score += dray * 0.1
                    if best is None or score < best[0]:
                        best = (score, X, qi)
            if best is None:
                continue
            free.pop(best[2])
            self.pts[k][j] = self._filt(self.pts[k][j], best[1]) if self.miss[k][j] <= self.hold else best[1]
            self.src[k][j], self.miss[k][j] = "1cam", 0
            idx[j] = -2

    def _seg_bad(self, k, j, pts, short=6.0, long_frac=0.4):
        """점 j 와 이웃 점 사이 거리가 학습한 마디 길이(편 손)보다 short(mm) 넘게 짧거나 long_frac 넘게 긴 이웃 수.
        실측: 굽히면 마커 사이가 15~30% 늘어남 (장갑이 관절 위에서 늘어남) → 늘어나는 쪽은 넉넉히 허용."""
        sl = self.seglen[k]
        if sl is None or self.seg_n[k] < 10 or pts[j] is None:
            return 0
        bad = 0
        for a, si in ((j - 1, j - 1), (j + 1, j)):            # (이웃 번호, 마디 번호): 마디 i = 점 i ~ 점 i+1
            if 0 <= a < len(pts) and pts[a] is not None and finite(pts[a]):
                L = float(_norm(pts[j] - pts[a]))
                if L < sl[si] - short or L > max(sl[si] * (1 + long_frac) + 4.0, self._seg_hi(k, si, float(sl[si]))[0] + 2.0):
                    bad += 1
        return bad

    def _learn_seg(self, k, obs, idx):
        """마커가 다 보이고 (삼각측량 점이 대부분) 직전과 잘 이어진 프레임에서 마디 길이를 천천히 학습"""
        if (idx < 0).any() or k in self.tmpl:                 # 편 손에서 등록한 손가락은 다시 배우지 않음
            return
        Q = np.array([obs[i]["p"] for i in idx])
        if sum(obs[i]["src"] == "stereo" for i in idx) < len(idx) - 1:
            return
        L = _norm(np.diff(Q, axis=0), axis=1)
        if self.seg_n[k] >= 10 and len(Q) >= 3 and                 max(angle_deg(Q[i + 1] - Q[i + 2], Q[i] - Q[i + 1]) for i in range(len(Q) - 2)) > 40:
            return                                            # (처음 10번 이후) 많이 굽힌 상태 (마디가 늘어나 있음) → 학습 안 함.
            #                                                   처음엔 굽힌 채로도 학습 (손을 다 못 펴는 환자도 시작 가능)
        if self.seglen[k] is None:
            self.seglen[k], self.seg_n[k] = L, 1
            return
        if np.abs(L - self.seglen[k]).max() > 12.0:      # 크게 다르면 학습 안 함 (잘못 묶인 프레임일 수 있음)
            if self.seg_n[k] < 10:                          # 아직 초기 → 처음부터 다시
                self.seglen[k], self.seg_n[k] = L, 1
            return
        a = max(0.05, 1.0 / (self.seg_n[k] + 1))
        self.seglen[k] = (1 - a) * self.seglen[k] + a * L
        self.seg_n[k] += 1

    def _check_direction(self, k, margin=20.0, frames=10):
        if k in self.tmpl:                                    # 등록한 손가락: 손등 거리만으로 뒤집지 않음 (꼬임은 update 의 치수 비교가 잡음)
            return
        sl = self.seglen[k]
        long_finger = sl is not None and len(sl) >= 3 and self.seg_n[k] >= 10
        if not long_finger:
            # 마디 길이를 아직 모를 때(또는 엄지)만 손등 마커로 방향 확인. 최근에 실제로 본 마커로만 (추정 위치로 판단하면 오작동:
            # 2026-11-27 녹화에서 추정 중이던 MCP 때문에 멀쩡한 검지가 뒤집힘)
            self._check_direction_ref(k, margin, frames)
        # 검지/중지: 뿌리 마디(MCP-PIP, 약 4.5~5.5cm)가 가장 긺 → 학습한 마디 길이가 '손끝 쪽이 더 길면' 뒤집힌 것 (해부학 규칙, 가장 확실)
        if long_finger and sl[0] > sl[-1] + 10.0:
            self.pts[k] = self.pts[k][::-1].copy()
            self.src[k] = self.src[k][::-1]
            self.miss[k] = self.miss[k][::-1].copy()
            self.seglen[k] = sl[::-1].copy()
            return
        # 엄지 (마커 3개, 마디 길이 차이가 작음): 처음 약 2초 동안만, 엄지 뿌리 = 검지·중지 뿌리에 더 가까운 끝.
        # (주먹 쥐면 엄지 끝이 검지 근처로 올 수 있어서, 처음 방향을 정할 때만 씀. 그 뒤는 연속성 + 마디 길이로 유지)
        if self.ref is None and k == "thumb" and self.seg_n[k] < 60:
            P = self.pts[k]
            B = [self.pts[q][-1] for q in ("index", "middle") if q in self.pts and finite(self.pts[q][-1])]
            if B and finite(P[0]) and finite(P[-1]):
                base = np.mean(B, axis=0)
                if _norm(P[0] - base) + 15.0 < _norm(P[-1] - base):
                    self.flip[k] += 1
                else:
                    self.flip[k] = 0
                if self.flip[k] >= 15:
                    self.pts[k] = P[::-1].copy()
                    self.src[k] = self.src[k][::-1]
                    self.miss[k] = self.miss[k][::-1].copy()
                    if self.seglen[k] is not None:
                        self.seglen[k] = self.seglen[k][::-1].copy()
                    self.flip[k] = 0

    def _check_direction_ref(self, k, margin=20.0, frames=10):
        """손등 기준이 있는데 '손끝' 이 '뿌리' 보다 손등에 확실히(margin mm) 가까운 상태가 계속되면 순서가 뒤집힌 것 → 바로잡음.
        (처음에 손등 기준 없이 방향을 추측한 경우 등)"""
        P = self.pts[k]
        if self.ref is None or not (finite(P[0]) and finite(P[-1])):
            return
        if self.miss[k][0] > 0 or self.miss[k][-1] > 0 or self.ref_miss > 0:     # 이번 프레임에 실제로 본 것만
            self.flip[k] = 0
            return
        if _norm(P[0] - self.ref) + margin < _norm(P[-1] - self.ref):
            self.flip[k] += 1
        else:
            self.flip[k] = 0
        if self.flip[k] >= frames:
            self.pts[k] = P[::-1].copy()
            self.src[k] = self.src[k][::-1]
            self.miss[k] = self.miss[k][::-1].copy()
            if self.seglen[k] is not None:
                self.seglen[k] = self.seglen[k][::-1].copy()
            self.flip[k] = 0

    def update(self, fused, ref_pt=None, rays=None, t=None):
        """fused: {색: [dict(p, src)]} (이 손).  ref_pt: 손등 기준 3D 또는 None.
        rays: {색: [dict(o, d)]} 한 카메라만 본 마커의 광선 (안 보인 칸을 직전 위치 근처 광선 위로 채움)."""
        rays = rays or {}
        t = time.time() if t is None else float(t)
        allp = [o["p"] for v in fused.values() for o in v]
        if allp:
            self.center = np.median(allp, axis=0)
        # 이번 프레임 손 전체 움직임 (손바닥 위 점들이 1/30초 동안 같이 움직이는 양): 가장 믿을 만한 중지 MCP 로 추정
        self.hand_d = self._hand_motion(fused, ref_pt)
        # 손등 기준: 손 근처 + '직전 위치 + 손 움직임' 에서 8mm 이내일 때만 받음 (빨강 마커 중심이 보는 방향마다 몇 mm 씩 튐)
        if ref_pt is not None and finite(ref_pt) and self._ref_ok(np.asarray(ref_pt, float)):
            r = np.asarray(ref_pt, float)
            if self.ref is None or self.ref_miss > self.hold:
                self.ref, self.ref_rej = r, 0
            else:
                pred = self.ref + self.hand_d
                if _norm(r - pred) <= RIGID_TOL:
                    self.ref, self.ref_rej = pred + 0.3 * (r - pred), 0
                else:
                    # 한두 프레임 튄 것은 무시. 하지만 계속(GATE_ESCAPE 프레임) 다르면 내가 틀린 것 → 측정값으로 다시 맞춤
                    self.ref_rej += 1
                    self.ref = pred
                    if self.ref_rej >= GATE_ESCAPE:
                        self.ref, self.ref_rej = r, 0
            self.ref_miss = 0
        elif self.ref is not None:
            self.ref_miss += 1                                # 안 보여도 지우지 않음 (아래에서 손과 같이 움직임)
        orient = self.ref if self.ref is not None else self.center
        deltas, seen_any = [], {}                             # 이번 프레임에 보인 마커들의 이동량 (손 전체 움직임 추정용)
        for f in self.fingers:
            k, n = f["key"], f["n"]
            obs = fused.get(f["color"], [])
            # 마커 배정에 쓰는 '직전 위치' = 최근에 실제로 본 마커만 (오래된 추정 위치는 화면에는 보이지만,
            # 배정 기준으로 쓰면 다시 보인 진짜 마커가 거기서 멀다고 거부되어 영영 못 돌아옴)
            prev = self.pts[k].copy()
            prev[self.miss[k] > self.hold] = np.nan
            if np.isfinite(prev).all(1).sum() < 2:
                prev = None
            if prev is not None:                                  # 추적 중이면 약한 후보(D435 depth)는 안 씀 → 광선으로만
                obs = [o for o in obs if not o.get("weak")]
            obs = dedupe(obs)
            # (2026-12-05) 손등 마커에서 이 손가락이 닿을 수 없는 곳의 점은 이 손 것이 아니다 (다른 손의 같은 색 마커가 넘어온 것).
            # 녹화 rec_20261205_191950: 두 손이 한 카메라에서 겹쳐 보일 때 H2 의 파랑 마커가 H1 검지로 들어와 300 mm 떨어진 곳에 뼈대가 그려졌다.
            if self.ref is not None and self.ref_miss <= self.hold and k in self.tmpl:
                lim_ = self._reach(k)
                obs = [o for o in obs if float(_norm(np.asarray(o["p"], float) - self.ref)) <= lim_]
                # 들고 있던 점이 그 밖으로 나가 있으면 버리고 다시 찾는다
                for j in range(n):
                    if finite(self.pts[k][j]) and float(_norm(self.pts[k][j] - self.ref)) > lim_ + 20.0:
                        self.pts[k][j] = np.nan
                        self.src[k][j], self.miss[k][j] = "-", self.hold + 1
                prev = self.pts[k].copy()
                prev[self.miss[k] > self.hold] = np.nan
                if np.isfinite(prev).all(1).sum() < 2:
                    prev = None
            # (2026-12-05) 띠 마커는 손가락마다 하나뿐이다 → 띠 점수가 가장 높은 점 하나만 '띠'로 본다.
            # 굽힌 손가락의 민무늬 마커가 그늘 때문에 띠처럼 보이는 일이 있는데(검지에서 띠 판정의 약 14%), 그런 점까지 PIP 로 몰지 않게.
            band_top = 0.0
            if self.band_on and obs:
                bsc = [float(o.get("band", 0.0)) for o in obs]
                ib = int(np.argmax(bsc))
                band_top = bsc[ib]
                obs = [o if (i == ib or bsc[i] < BAND_LO) else dict(o, band=0.0) for i, o in enumerate(obs)]
            pen = [0.0 if o["src"] == "stereo" else (30.0 if o.get("weak") else 10.0) for o in obs]
            sl = self.seglen[k] if self.seg_n[k] >= 10 else None
            # (v2) 해부학 조건: 손등 마커(최근에 본 것), 손등~MCP 학습 거리, 굽힘 축(검지·중지, 부호가 정해진 뒤)
            hinge = k in HINGE_FINGERS
            anat = dict(ref=self.ref if (self.ref is not None and self.ref_miss <= self.hold) else None,
                        palm_d=self.palm.get(k) if self._palm_ready(k) else None,
                        axis=self.axis if (hinge and self.sign_ready) else None, hinge=hinge)
            Pobs = [np.asarray(o["p"], float) for o in obs]
            use_tmpl = k in self.tmpl and TMPL_ASSIGN and (k in HINGE_FINGERS or TMPL_THUMB)
            if use_tmpl:
                if len(Pobs) > n + 3:                             # 후보가 너무 많으면 믿을 만한 것부터 n+3 개만
                    keep = sorted(range(len(Pobs)), key=lambda i: pen[i])[:n + 3]
                    obs, pen, Pobs = [obs[i] for i in keep], [pen[i] for i in keep], [Pobs[i] for i in keep]
                idx = self._assign_tmpl(k, Pobs, pen, prev, anat, band=[float(o.get("band", 0.0)) for o in obs])
            else:
                idx = order_chain(Pobs, n, prev, orient, pen=pen, seglen=sl, anat=anat)
            switched = False
            # (2026-12-05) 엄지: 검은 띠는 MCP(뿌리) 마커에 있다. 마커 3개가 다 잡혔고 띠가 하나만 보이는데 그 점이 뿌리 칸이 아니면,
            # 띠 = MCP, 나머지는 띠에서 가까운 쪽이 IP, 먼 쪽이 TIP 으로 바로 다시 배정
            if self.band_on and BAND_ENFORCE and k in self.tmpl and k not in HINGE_FINGERS and (idx >= 0).all():
                jb = [j for j in range(n) if float(obs[idx[j]].get("band", 0.0)) >= BAND_THR]
                if len(jb) == 1 and jb[0] != n - 1:
                    root = int(idx[jb[0]])
                    rest = sorted((int(i) for i in idx if int(i) != root), key=lambda i: -float(_norm(Pobs[i] - Pobs[root])))
                    idx = np.array(rest + [root])
                    switched = True
                    self.reorder_count[k] += 1
            if self.band_on and BAND_ENFORCE and k in self.tmpl and k not in HINGE_FINGERS:
                for j in range(n - 1):                            # 엄지: 띠가 보인 점이 MCP 가 아닌 칸에 남아 있으면 그 칸을 비움
                    if idx[j] >= 0 and float(obs[idx[j]].get("band", 0.0)) >= BAND_THR:
                        idx[j] = -1
            # (v2) 꼬인 순서에서 빠져나오기: 마커가 다 보이는데, 직전 위치에 끌려 고른 순서가 해부학적으로 훨씬 나쁘면
            if not use_tmpl and prev is not None and len(Pobs) >= n and (idx >= 0).all():
                alt = order_chain(Pobs, n, None, orient, pen=pen, seglen=sl, anat=anat)
                if (alt >= 0).all() and not np.array_equal(alt, idx):
                    tab = _anat_tables(Pobs, anat)
                    gap = anat_cost(Pobs, list(idx), anat, tab) - anat_cost(Pobs, list(alt), anat, tab)
                    gap += self._tmpl_cost(k, Pobs, list(idx)) - self._tmpl_cost(k, Pobs, list(alt))   # (등록했으면) 등록 치수와의 차이도 같이
                    self.reorder[k] = self.reorder[k] + 1 if gap > ANAT_SWITCH else 0
                    if self.reorder[k] >= ANAT_SWITCH_N:
                        idx, switched = alt, True
                        self.reorder[k] = 0
                        self.reorder_count[k] += 1
                else:
                    self.reorder[k] = 0
            if not self._plausible([obs[i]["p"] if i >= 0 else None for i in idx]):
                idx[:] = -1
            # 오래 잃어버린 칸 다시 잡기: 남은 점 중 이웃 칸 점에서 마디 길이만큼 떨어진 것 (일부만 보일 때 order_chain 은
            # 직전 위치가 있는 칸에만 배정하므로, 이게 없으면 한번 잃은 마커가 다 같이 보일 때까지 안 돌아옴)
            if (idx < 0).any() and (idx >= 0).any():
                self._extend_chain(k, obs, idx)
            # 학습한 마디 길이와 안 맞는 점은 버림 (손끝 마커가 가려져 엉뚱한 점이 들어오는 경우 → DIP 각이 튀는 주원인)
            cand = [np.asarray(obs[i]["p"], float) if i >= 0 else None for i in idx]
            if idx[n - 1] >= 0 and self._palm_bad(k, cand[n - 1]):   # 손바닥은 단단함: 손등 마커~MCP 거리가 학습값과 다르면 MCP 아님
                idx[n - 1] = -1
                cand[n - 1] = None
            # (v2) 저장된 MCP 자체가 손바닥 치수와 안 맞으면(= 지금까지 틀린 점을 MCP 로 들고 있었음) 새 MCP 를 바로 받음
            old_mcp_bad = (k in HINGE_FINGERS and finite(self.pts[k][n - 1]) and self._palm_ready(k)
                           and self._palm_bad(k, self.pts[k][n - 1]))
            if idx[n - 1] >= 0 and k in HINGE_FINGERS and not switched and not old_mcp_bad and self._mcp_jump(k, cand[n - 1]):
                idx[n - 1] = -1                                   # MCP(손바닥 위) 가 손 움직임과 따로 8mm 넘게 튐 → 이번 프레임은 잘못 잡힌 것
                cand[n - 1] = None
            for j in range(n):
                if idx[j] < 0:
                    continue
                bad = self._seg_bad(k, j, cand)
                if bad and (obs[idx[j]]["src"] != "stereo" or bad >= 2):
                    idx[j] = -1
                    cand[j] = None
            old = self.pts[k].copy()
            fresh = self.miss[k] <= self.hold                     # 직전 위치가 최근에 실제로 본 것인가 (오래된 추정은 기준으로 안 씀)
            for j in range(n):
                if idx[j] >= 0:
                    X = np.asarray(obs[idx[j]]["p"], float)
                    if switched or (j == n - 1 and old_mcp_bad):  # (v2) 순서를 바꾼 프레임 / 틀린 MCP: 옛 위치와 섞지 않음
                        self.pts[k][j] = X
                    elif j == n - 1 and k in HINGE_FINGERS and finite(old[j]) and self.miss[k][j] <= self.hold:
                        pred = old[j] + self.hand_d                # MCP 는 손바닥과 같이 움직임 → 예측과 측정을 섞어서 떨림 감소
                        self.pts[k][j] = pred + 0.4 * (X - pred)
                    else:
                        self.pts[k][j] = self._filt(self.pts[k][j], X)
                    self.src[k][j], self.miss[k][j] = obs[idx[j]]["src"], 0
            # (2026-12-05) 검은 띠(PIP 표시)가 보인 점이 어느 칸에 들어갔나 — 확인용 집계. PIP 칸(n-2)이 아니면 순서가 틀린 것
            self.band_now[k] = None
            for j in range(n):
                if self.band_on and idx[j] >= 0 and float(obs[idx[j]].get("band", 0.0)) >= BAND_THR:
                    self.band_slot[k][j] += 1
                    self.band_now[k] = j
            # 띠가 PIP 칸에 있고 마커 4개가 다 삼각측량된 프레임 = 순서가 확인된 프레임 → 이때 본 마디 길이로 '늘어나는 한계'를 넓힘
            if (self.band_on and k in self.tmpl and k in HINGE_FINGERS and self.band_now[k] == n - 2 and (idx >= 0).all()
                    and all(obs[i]["src"] == "stereo" for i in idx)):
                Lb = _norm(np.diff(np.array([obs[i]["p"] for i in idx]), axis=0), axis=1)
                s0 = np.asarray(self.tmpl[k]["seglen"], float)
                Lb = np.minimum(Lb, 2.4 * s0)                       # 터무니없는 값은 제한
                mx = self.seg_max.get(k)
                if mx is None:
                    mx = self.seg_max[k] = np.maximum(s0, 0.0)
                up = Lb > mx
                mx[up] += 0.2 * (Lb[up] - mx[up])                   # 한 프레임 튄 값에 끌려가지 않게 천천히 올림
            # 못 채운 칸: 직전 위치에서 15mm 이내를 지나는 광선이 있으면 그 광선 위 가장 가까운 점
            free = list(rays.get(f["color"], []))
            if self.ref is not None and self.ref_miss <= self.hold and k in self.tmpl:      # 이 손가락이 닿을 수 없는 곳을 지나는 광선은 안 씀
                lim_ = self._reach(k)
                free = [r_ for r_ in free if ray_dist(self.ref, r_["o"], r_["d"]) <= lim_]
            # (2026-12-05) 띠가 보인 광선은 띠 마커 칸(검지·중지 = PIP, 엄지 = MCP)에만 쓴다.
            # 지금까지는 '한 카메라로만 본 마커'를 칸에 채울 때 띠를 안 봐서, 띠 마커가 손끝(TIP) 칸에 들어가는 일이 있었다.
            jb = n - 2 if k in HINGE_FINGERS else n - 1
            band_rays = []
            if self.band_on and BAND_ENFORCE and k in self.tmpl and free:
                rb = [float(r_.get("band", 0.0)) for r_ in free]
                ir = int(np.argmax(rb))
                if band_top >= BAND_THR or rb[ir] < BAND_THR:   # 띠 마커는 이미 점으로 잡혔거나, 광선 중에는 띠가 없음
                    band_rays = []
                else:                                           # 광선 중 띠 점수가 가장 높은 것 하나만 띠 광선
                    band_rays = [free[ir]]
                    free = [r_ for i_, r_ in enumerate(free) if i_ != ir]
            # 1) MCP: 손바닥 치수 + 광선  2) 나머지: 마디 길이 + 광선 (뿌리에서 손끝으로)  3) 그래도 남으면 직전 위치를 광선에 투영
            if idx[n - 1] < 0 and free and self._palm_ready(k):
                pr = self._palm_ray(k, free)
                if pr is not None and not self._mcp_jump(k, pr[0]):
                    X, qi = pr
                    free.pop(qi)
                    self.pts[k][n - 1] = self._filt(self.pts[k][n - 1], X)
                    self.src[k][n - 1], self.miss[k][n - 1] = "palm", 0
                    idx[n - 1] = -2
            if band_rays and jb < n - 1:
                self._chain_from_rays(k, band_rays, idx, slots=(jb,))      # 띠 광선으로 PIP 칸 먼저
            self._chain_from_rays(k, free, idx)
            for j in range(n):
                fl = band_rays if (j == jb and band_rays) else free      # 띠 마커 칸은 띠 광선으로, 나머지 칸은 띠 없는 광선으로
                if idx[j] != -1 or not fl:
                    continue
                if j == n - 1 and self._palm_ready(k):           # MCP: 손바닥 치수 + 광선 (잃어버렸어도 다시 찾음)
                    pr = self._palm_ray(k, fl)
                    if pr is not None and self._mcp_jump(k, pr[0]):
                        pr = None
                    if pr is not None:
                        X, qi = pr
                        fl.pop(qi)
                        self.pts[k][j] = self._filt(self.pts[k][j], X)
                        self.src[k][j], self.miss[k][j] = "palm", 0
                        idx[j] = -2
                    continue                                    # 손바닥 치수가 있으면 MCP 는 이 방법으로만 (직전 위치 투영은 드리프트)
                if not finite(old[j]) or not fresh[j]:
                    continue
                dists = [ray_dist(old[j], r_["o"], r_["d"]) for r_ in fl]
                q = int(np.argmin(dists))
                if dists[q] <= 15.0:
                    w = old[j] - fl[q]["o"]
                    X = fl[q]["o"] + np.dot(w, fl[q]["d"]) * fl[q]["d"]
                    src = "ray"                                 # (광선 위 depth 를 쓰는 것도 시험했지만 실제 녹화에서 더 나빠서 안 씀)
                    trial = [X if i == j else (self.pts[k][i] if idx[i] >= 0 else None) for i in range(n)]
                    if self._seg_bad(k, j, trial) or (j == n - 1 and self._palm_bad(k, X)):
                        continue
                    fl.pop(q)
                    self.pts[k][j] = self._filt(self.pts[k][j], X)
                    self.src[k][j], self.miss[k][j] = src, 0
                    idx[j] = -2                                   # 채움 표시 (아래 '안 보임' 처리에서 제외)
            self._learn_seg(k, obs, idx)
            for j in range(n):
                if idx[j] >= 0 and finite(old[j]) and fresh[j]:
                    deltas.append(self.pts[k][j] - old[j])
            seen_any[k] = bool((idx != -1).any())
            # 안 보인 마커: 지우지 않고 계속 추정 (화면에서 손가락이 사라지지 않게).
            #   같은 손가락에 보이는 마커가 있으면 가장 가까운(번호) 마커와 같이 움직임, 손가락 전체가 안 보이면 아래에서 손과 같이 움직임
            for j in range(n):
                if idx[j] != -1:
                    continue
                seen_ = [i for i in range(n) if idx[i] >= 0 and finite(old[i]) and fresh[i]]
                if seen_ and finite(self.pts[k][j]):
                    i = min(seen_, key=lambda q: abs(q - j))
                    self.pts[k][j] = self.pts[k][j] + (self.pts[k][i] - old[i])
                self.miss[k][j] += 1
                if np.isfinite(self.pts[k][j]).all():
                    self.src[k][j] = "hold" if self.miss[k][j] <= self.hold else "est"
            self._check_direction(k)
        # 손가락 전체가 안 보인 손가락 / 안 보인 손등 마커 → 이번 프레임 손 전체 이동량(보인 마커들 이동의 중앙값)만큼 같이 이동
        if deltas:
            hd = np.median(np.array(deltas), axis=0)
            for f in self.fingers:
                if not seen_any.get(f["key"], True):
                    ok = np.isfinite(self.pts[f["key"]]).all(1)
                    self.pts[f["key"]][ok] += hd
            if self.ref is not None and self.ref_miss > 0:
                self.ref = self.ref + hd
        self._update_axis()
        self._learn_palm()
        for f in self.fingers:
            k, n = f["key"], f["n"]
            P = self.pts[k]
            # 관절마다 '추정값' 표시: 그 각도에 쓰인 마커 중 hold_angle 프레임 넘게 안 보인 것이 있으면 (각도는 그래도 계산)
            old_ = self.miss[k][::-1] > self.hold_angle          # 뿌리→손끝 순서
            self.est[k] = [bool(old_[max(0, j - 1):j + 2].any() or (j == 0 and self.ref_miss > self.hold_angle))
                           for j in range(n - 1)]
            if k in HINGE_FINGERS and self.sign_ready:
                self.angles[k] = finger_angles(P, self.ref, self.axis)
            else:                                              # 엄지, 또는 굽힘 방향이 아직 안 정해짐 → 크기만 (부호 없음)
                self.angles[k] = finger_angles(P, self.ref)
                if k in HINGE_FINGERS:
                    self.est[k] = [True] * (n - 1)
            # 사람 관절로 불가능한 값(마커가 엉뚱하게 잡힌 경우): 사라지지 않게 가능한 범위로 자르고 '추정'(~) 표시
            # (MCP 는 손등 마커 높이만큼 기준이 달라서 제외)
            for j, a in enumerate(self.angles[k]):
                if j > 0 and np.isfinite(a) and not (JOINT_RANGE[0] <= a <= JOINT_RANGE[1]):
                    self.angles[k][j] = float(np.clip(a, *JOINT_RANGE))
                    self.est[k][j] = True
        self._smooth_output(t)
        return self.angles

    def _smooth_output(self, t):
        """출력(관절 각도, 화면용 점)을 연속적으로: 손가락은 순간이동하지 않음.
          1) 최근 3개 값의 중앙값 → 한 프레임만 튄 값 제거
          2) 변화 속도 제한 (각도 max_rate deg/s, 점 max_speed mm/s) → 잘못 잡혔다 돌아올 때도 계단 대신 짧은 경사
          3) 가벼운 평활 (시정수 tau 초)
        원래 값은 self.angles_raw / self.pts 에 그대로 있음 (CSV 의 마커 좌표는 원래 값)."""
        dt = float(np.clip(t - self.t_last, 0.004, 0.2)) if self.t_last is not None else 0.033
        self.t_last = t
        alpha = 1.0 - math.exp(-dt / self.tau)
        mode = self.sign_ready
        if mode != self._mode:                                # 부호 있는 각으로 바뀌는 순간: 필터 초기화 (정의가 달라짐)
            self._mode = mode
            self.a_hist = {f["key"]: [[] for _ in range(f["n"] - 1)] for f in self.fingers}
            self.a_out = {f["key"]: [float("nan")] * (f["n"] - 1) for f in self.fingers}
        for f in self.fingers:
            k = f["key"]
            raw = list(self.angles[k])
            self.angles_raw[k] = raw
            out = []
            for j, a in enumerate(raw):
                h = self.a_hist[k][j]
                h.append(a)
                del h[:-3]
                vals = [v for v in h if np.isfinite(v)]
                y = self.a_out[k][j]
                if vals:
                    target = float(np.median(vals))
                    if not np.isfinite(y):
                        y = target
                    else:
                        y += float(np.clip((target - y) * alpha, -self.max_rate * dt, self.max_rate * dt))
                self.a_out[k][j] = y
                out.append(y)
            self.angles[k] = out
            # 화면용 점
            P, V = self.pts[k], self.vis[k]
            for j in range(len(P)):
                if not finite(P[j]):
                    continue
                if not finite(V[j]):
                    V[j] = P[j]
                    continue
                d = (P[j] - V[j]) * alpha
                n_ = float(_norm(d))
                lim = self.max_speed * dt
                V[j] = V[j] + (d if n_ <= lim else d * (lim / n_))
        if self.ref is not None:
            if self.vis_ref is None or not finite(self.vis_ref):
                self.vis_ref = self.ref.copy()
            else:
                d = (self.ref - self.vis_ref) * alpha
                n_ = float(_norm(d))
                lim = self.max_speed * dt
                self.vis_ref = self.vis_ref + (d if n_ <= lim else d * (lim / n_))

