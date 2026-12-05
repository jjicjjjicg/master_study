"""
step2_marker_check.py — 저장한 HSV 샘플(color_select/samples_<serial>.npz)로 범위를 만들어,
체크한 색만 카메라 화면(여러 대 동시)에 실시간으로 칠해서 보여준다.

  - 1~6 으로 색 켜기/끄기 (1 빨강 2 초록 3 보라 4 핑크 5 노랑 6 파랑)
  - 켠 색이 잡히는 픽셀을 그 색으로 칠함. 두 색 이상이 같은 픽셀을 잡으면 흰색(= 서로 헷갈림)
  - 색마다 잡힌 덩어리 수 / 픽셀 수 표시 → 마커 개수보다 많으면 오검출
  - 범위는 카메라마다 따로 (그 카메라에서 찍은 샘플로), 트래커와 같은 ranges_from 사용

샘플 정리 (C 키, 기본 ON)
  클릭 실수로 다른 색 마커 픽셀이 섞이면 범위가 엄청 넓어진다. 그래서 각 색 샘플에서
  가장 많이 모인 색상(hue)을 찾고 그로부터 ±HUE_KEEP_DEG 밖의 픽셀은 빼고 범위를 만든다.

원형 필터 (D 로 켜기/끄기, 기본 ON) - 동그란 덩어리만 센다 (거리에 따라 크기가 달라도 OK)
  1) 원형도: 4π·넓이/둘레² >= --circ(기본 0.65)   (원 = 1, 선/모서리/뭉개진 얼룩은 낮음)
     + 외접원 채움 >= 0.55, 가로세로 비 <= 1.6
  2) 픽셀 지름: --px-range(기본 6~80px) 밖이면 버림 (점 노이즈, 화면 가득한 큰 물체)
  3) 안정성: 연속 --stable(기본 4) 프레임 이상 같은 자리 근처에서 계속 잡혀야 인정 (깜빡이는 노이즈)
     한번 인정된 마커는 (트래킹)
       - 움직여서 번지거나(모션 블러) 살짝 찌그러져도 직전 위치 근처면 계속 인정 (원형도 기준 절반까지)
       - 몇 프레임 놓쳐도 --hold(기본 6) 프레임 동안은 예상 위치에 유지 (점선 원 + "hold")
  4) 개수 제한: 색마다 가장 안정적인(최근에 가장 꾸준히 잡힌) 마커를 정해진 개수만 센다.
     기본: 손 하나당 엄지 핑크 3, 검지 파랑 4, 중지 노랑 4 (--expect pink:3 blue:4 yellow:4)
     D455 는 양손을 다 보므로 2배 (--hands D455:2 → 핑크 6, 파랑 8, 노랑 8)
     나머지는 세지 않고 회색 "extra 0.xx"(안정도)로만 표시. 한번 고른 마커는 계속 유지하고,
     다른 덩어리가 훨씬 더 꾸준하면(안정도 +0.3 이상) 그때만 바꿈. 개수 0 = 제한 없음
  5) (선택) 거리: --max-depth mm 를 주면 depth 가 그보다 먼 것 버림. depth 를 못 읽은 건 버리지 않음.
  6) (선택) 실제 지름: --size mm 를 주면 depth 로 계산한 지름이 size*0.5~1.8 밖이면 버림
  버린 덩어리는 회색으로 칠하고, 이유를 작게 표시 (round 0.42 / small / big / new 2/4 / far / size 23mm)
  너무 작아서(지름 7px 미만) 원형도를 믿기 어려운 것은 원형도 대신 채움/비율만 봄

보기 (V 로 전환)
  dim  : 원본을 어둡게 흑백으로 + 잡힌 픽셀을 그 색으로 진하게 칠함 (기본, 제일 잘 보임)
  mask : 검은 바탕에 잡힌 픽셀만
  raw  : 원본 그대로 (동그라미 표시만)
  잡힌 덩어리마다 동그라미 + 번호. 개수가 정해진 개수와 같으면 초록 OK, 모자라면 주황 MISSING.

저장 (color_select/maskview/ 아래)
  S : 스냅샷 → 폴더 하나에 화면(screen.png) + 카메라별 원본(raw_*.png)/마스크(mask_*.png, 원본 해상도)
      + counts.csv.  모든 스냅샷의 개수는 maskview/counts_log.csv 에도 누적
  R : 녹화 시작/정지 → 화면 영상(screen.mp4) + 프레임마다 개수(counts.csv)

실행:
    conda activate rs_env
    python step2_marker_check.py --on pink yellow blue red      # 이 네 색만 켜고 시작
    python step2_marker_check.py --res 1280x720
    python step2_marker_check.py --expect pink:3 blue:4 yellow:4 --hands D455:2   # 기본값과 같음
    python step2_marker_check.py --expect 1 --hands             # 모든 색 1개씩, 모든 카메라 한 손
    python step2_marker_check.py --circ 0.7 --stable 4 --px-range 6 80
    python step2_marker_check.py --max-depth 800                  # 80cm 보다 먼 배경도 버리기
    python step2_marker_check.py --no-xyz                         # 3D 좌표 끄기 (depth 안 받음)

3D 좌표 (기본 ON)
  depth 영상 전체를 color 에 정렬하지 않고(느림), 마커 중심 픽셀 하나만 depth 에서 찾아 3D 로 바꿈 (점당 ~0.1ms).
  좌표는 각 카메라의 color 카메라 기준 mm (x 오른쪽, y 아래, z 앞). 마커 표면 기준 (구 중심은 반지름만큼 더 뒤).

작업 영역 (W 키) - 카메라마다 손이 움직이는 영역을 다각형으로 정해 두면 그 안에서만 마커를 찾음
  W 를 누르고 카메라 화면을 왼쪽 클릭 → 점이 찍히고 찍은 순서대로 이어짐 (3점 이상이면 닫힌 도형 = 작업 영역)
  오른쪽 클릭 또는 Z = 마지막 점 지우기,  X = 마우스가 올라가 있는 카메라의 영역 전부 지우기,  W 다시 = 끝
  workspace.json 에 바로 저장되고 step4 도 같은 영역을 씀. 카메라나 책상을 옮기면 다시 그리기.

키:
    1~6 색 켜기/끄기   A 전부 켜기/끄기   V 보기 전환(dim / mask / raw)   F 전체화면
    W 작업 영역 그리기 (왼쪽 클릭 = 점 추가, 오른쪽 클릭/Z = 마지막 점 취소, X = 이 카메라 영역 지우기)
    D 구 필터 ON/OFF   C 샘플 정리 ON/OFF   SPACE 화면 정지   S 스냅샷 저장   R 녹화 시작/정지   Q/ESC 종료
"""

import argparse
import csv
import json
import math
import shutil
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import numpy as np

from common_camera import FONT, HERE, MIN_AREA, RSCamera, blob_depth_mm, cv2, list_devices, make_mask, ranges_from
from step1_color_sample import DATA_DIR, DRAW, KO, MARKERS

MARKER_KEYS = [k for k, _ in MARKERS]
HUE_KEEP_DEG = 35.0
SIMILAR_DEG, SIMILAR_SAT = 20.0, 60   # 색상 중심 20° 이내 + 채도 중앙값 60 이내면 '비슷한 색' 경고
SHORT = dict(red="R", green="G", purple="Pu", pink="Pk", yellow="Y", blue="B")
VIEWS = ["dim", "mask", "raw"]
REC_FPS = 15
WS_PATH = HERE / "workspace.json"     # 카메라별 작업 영역 다각형 (원본 픽셀)
WS_COLOR = (255, 220, 0)


def load_workspace(size_wh, path=WS_PATH):
    """{serial: [[x, y], ...]} (지금 해상도 size_wh 의 픽셀). 파일이 없으면 빈 dict"""
    try:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    out = {}
    for ser, d in raw.items():
        w0, h0 = d.get("size", size_wh)
        fx, fy = size_wh[0] / float(w0), size_wh[1] / float(h0)
        out[ser] = [[float(x) * fx, float(y) * fy] for x, y in d.get("pts", [])]
    return out


def save_workspace(ws, size_wh, path=WS_PATH):
    data = {ser: dict(size=list(size_wh), pts=[[round(x, 1), round(y, 1)] for x, y in pts])
            for ser, pts in ws.items() if pts}
    Path(path).write_text(json.dumps(data, indent=1), encoding="utf-8")


def workspace_mask(pts, size_wh):
    """다각형 안 = 255 인 마스크 (원본 해상도). 점이 3개 미만이면 None (= 제한 없음)"""
    if not pts or len(pts) < 3:
        return None
    m = np.zeros((size_wh[1], size_wh[0]), np.uint8)
    cv2.fillPoly(m, [np.round(np.array(pts)).astype(np.int32)], 255)
    return m


def draw_workspace(img, pts, sc, edit=False):
    """작업 영역 표시: 바깥은 어둡게, 테두리는 하늘색. edit 이면 점과 번호도."""
    if not pts:
        return
    P = np.round(np.array(pts) * sc).astype(np.int32)
    lw = 2 if img.shape[1] > 500 else 1
    if len(P) >= 3:
        inside = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(inside, [P], 255)
        dark = (img * 0.4).astype(np.uint8)
        np.copyto(img, dark, where=(inside == 0)[:, :, None])
        cv2.polylines(img, [P], True, WS_COLOR, lw, cv2.LINE_AA)
        x, y = P[np.argmin(P[:, 1])]
        put(img, "workspace", (int(x) + 6, max(14, int(y) - 6)), 0.5, WS_COLOR, 1)
    elif len(P) == 2:
        cv2.line(img, tuple(int(v) for v in P[0]), tuple(int(v) for v in P[1]), WS_COLOR, lw, cv2.LINE_AA)
    if edit:
        for i, (x, y) in enumerate(P):
            cv2.circle(img, (int(x), int(y)), 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(img, (int(x), int(y)), 5, WS_COLOR, 2, cv2.LINE_AA)
            put(img, str(i + 1), (int(x) + 8, int(y) - 8), 0.5, (255, 255, 255), 1)


def put(img, text, org, scale=0.5, color=(255, 255, 255), thick=1):
    """검은 테두리 글자. 테두리를 굵기 대신 위치를 조금씩 옮겨 그림 (굵게 그리면 글자 간격이 달라져 번져 보임)."""
    x, y = org
    d = max(1, int(round(thick * 1.2)))
    for dx, dy in ((-d, -d), (d, d), (-d, d), (d, -d)):
        cv2.putText(img, text, (x + dx, y + dy), FONT, scale, (0, 0, 0), thick, cv2.LINE_AA)
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)


def dominant_hue(px, keep_deg=HUE_KEEP_DEG):
    """가장 많이 모인 hue(10° 막대, 원형 스무딩) 주변 ±keep_deg 픽셀만 남김."""
    h = px[:, 0].astype(float) * 2
    hist, _ = np.histogram(h, bins=36, range=(0, 360))
    sm = hist + 0.5 * np.roll(hist, 1) + 0.5 * np.roll(hist, -1)
    peak = (np.argmax(sm) + 0.5) * 10
    d = np.abs((h - peak + 180) % 360 - 180)
    return px[d <= keep_deg]


def load_ranges(data_dir, serial, clean):
    p = Path(data_dir) / f"samples_{serial}.npz"
    if not p.is_file():
        return None, {}
    z = np.load(p)
    rngs, info = {}, {}
    for k in MARKER_KEYS:
        if k not in z.files or len(z[k]) < 30:
            continue
        px = z[k]
        used = dominant_hue(px) if clean else px
        r = ranges_from(used) if len(used) >= 30 else None
        if r:
            rngs[k] = r
            a = np.radians(used[:, 0].astype(float) * 2)
            center = float(np.degrees(np.arctan2(np.sin(a).mean(), np.cos(a).mean())) % 360)
            info[k] = (len(px), len(used), center, float(np.median(used[:, 1])))
    return p, (rngs, info)


def similar_pairs(info, deg=SIMILAR_DEG, sat=SIMILAR_SAT):
    """같은 카메라에서 색상 중심이 deg 이내이고 채도도 비슷한 색 쌍 = 샘플 실수이거나 원래 구분이 안 되는 색."""
    keys = list(info)
    out = []
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            a, b = info[keys[i]], info[keys[j]]
            dh = abs((a[2] - b[2] + 180) % 360 - 180)
            if dh <= deg and abs(a[3] - b[3]) <= sat:
                out.append((keys[i], keys[j], dh))
    return out


def grid_layout(n, aw, ah, ar):
    """카메라 n대를 aw x ah 안에 가장 크게: (cols, rows, tile_w, tile_h)."""
    best = None
    for cols in range(1, n + 1):
        rows = math.ceil(n / cols)
        tw = min(aw / cols, ah / rows * ar)
        if best is None or tw > best[2]:
            best = (cols, rows, tw)
    cols, rows, tw = best
    tw = max(16, int(tw))
    return cols, rows, tw, max(9, int(tw / ar))


def shape_metrics(lab_crop, i):
    """덩어리 하나의 (원형도, 외접원 채움, 가로세로 비, 지름 px)."""
    sel = (lab_crop == i).astype(np.uint8)
    cs_, _ = cv2.findContours(sel, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs_:
        return 0.0, 0.0, 99.0, 0.0
    c = max(cs_, key=cv2.contourArea)
    area = float(sel.sum())
    per = cv2.arcLength(c, True)
    circ = 4 * math.pi * area / max(per * per, 1e-6)
    (_, _), rad = cv2.minEnclosingCircle(c)
    efill = area / max(math.pi * rad * rad, 1e-6)
    x, y, w, h = cv2.boundingRect(c)
    return circ, efill, max(w, h) / max(1, min(w, h)), 2 * rad


BAND_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


_ERODE3 = np.ones((3, 3), np.uint8)


def band_score(raw, sel, V):
    """마커 덩어리 안에서 '어두운 픽셀'이 차지하는 비율 (0~1). 검은 띠를 두른 마커(PIP 표시)를 가려내는 데 씀.
    raw: 틈을 메우기 전 색 마스크(덩어리의 bbox, 지금은 안 씀), sel: 이 덩어리(틈을 메운 것)에 속하는 픽셀, V: 같은 자리의 밝기.
    덩어리의 볼록 껍질을 한 픽셀 깎은 영역에서, 밝기가 그 영역의 밝은 쪽(90% 값)의 60% 에 못 미치는 픽셀의 비율.
    띠는 옆에서 보면 줄무늬(색이 끊김), 위에서 보면 동심원(색은 이어지지만 어두움)으로 보인다 → 색이 아니라 밝기로 잰다.
    2026-12-05 정지 영상: 민무늬 0~0.12, 띠 마커 0.19~0.49. 배경(검은 장갑)이 섞이지 않게 덩어리 자신의 영역만 본다."""
    pts = cv2.findNonZero(sel.view(np.uint8))
    if pts is None or len(pts) < 12:
        return 0.0
    hm = np.zeros(sel.shape, np.uint8)
    cv2.fillConvexPoly(hm, cv2.convexHull(pts), 1)
    er = cv2.erode(hm, _ERODE3)
    reg = er > 0 if cv2.countNonZero(er) >= 12 else hm > 0
    v = V[reg]
    kq = int(0.9 * (len(v) - 1))
    dark = reg & (V < 0.6 * float(np.partition(v, kq)[kq]))     # 밝은 쪽 90% 값 (np.percentile 은 작은 배열에서 느림)
    nd = int(dark.sum())
    if nd == 0:
        return 0.0
    frac = nd / float(reg.sum())
    # 그늘과 구분: 옆에서 본 민무늬 마커는 아래쪽 반이 그늘이라 어두운 픽셀이 한쪽에 몰린다 (정지 영상에서 0.2 넘게 나옴).
    # 띠는 가운데를 가로지르거나(줄무늬) 가운데를 둘러싸므로(동심원) 어두운 픽셀의 무게중심이 마커 중심 근처에 있다.
    ys, xs = np.nonzero(reg)
    yd, xd = np.nonzero(dark)
    off = math.hypot(float(xd.mean() - xs.mean()), float(yd.mean() - ys.mean())) / max(math.sqrt(len(xs) / math.pi), 1.0)
    return round(frac * max(0.0, min(1.0, 1.0 - (off - 0.2) / 0.3)), 3)


def shape_ok(met, circ_min, aspect_max=1.6, efill_min=0.55):
    circ, efill, aspect, diam = met
    if aspect > aspect_max or efill < efill_min:
        return False
    return diam < 7 or circ >= circ_min        # 아주 작으면 둘레가 계단이라 원형도가 부정확 → 채움/비율만


def match(tracks_, blobs, reach):
    """가까운 쌍부터 1:1 매칭. 반환 [(track, blob)]"""
    pairs = sorted((math.hypot(b["x"] - t["px"], b["y"] - t["py"]), ti, bi)
                   for ti, t in enumerate(tracks_) for bi, b in enumerate(blobs))
    used_t, used_b, out = set(), set(), []
    for d, ti, bi in pairs:
        if d > reach:
            break
        if ti in used_t or bi in used_b:
            continue
        used_t.add(ti)
        used_b.add(bi)
        out.append((tracks_[ti], blobs[bi]))
    return out


def analyze(cam, it, rngs, on, cfg, tracks):
    """새 프레임 하나 분석. 켠 색마다: 인정된 마커(트래킹) / 버린 덩어리 / 마스크.
    tracks[k] = 트랙 목록 (프레임 사이에 유지). 트랙: x,y 위치, vx,vy 속도, hits 연속 검출, miss 놓친 프레임, conf 인정됨."""
    res = {}
    fx = float(cam.intr.fx)
    reach = 40.0 * it["color"].shape[1] / 1280      # 한 프레임 사이 이동 허용 (px)
    pmin, pmax = cfg["px"]
    Hh, Ww = it["hsv"].shape[:2]
    ws = cfg.get("ws")                                        # 작업 영역 마스크: 밖의 픽셀은 처음부터 없는 것으로
    if ws is not None and ws.shape != (Hh, Ww):
        ws = None
    # 계산할 사각형 (bx, by, bx1, by1): 작업 영역과 손 영역(roi)을 둘러싼 부분만 → 화면 전체를 볼 때보다 훨씬 빠름
    bx, by, bx1, by1 = 0, 0, Ww, Hh
    crop_ok = cfg["filter"] and not (cfg["max_depth"] > 0 or cfg["size"] > 0)
    if crop_ok and ws is not None:
        bb = cfg.get("_ws_bbbx")
        if bb is None or bb[0] is not ws:
            x_, y_, w_, h_ = cv2.boundingRect(ws)
            bb = cfg["_ws_bbbx"] = (ws, x_, y_, x_ + w_, y_ + h_)
        bx, by, bx1, by1 = bb[1:]
    roi0 = cfg.get("roi")
    if crop_ok and roi0:
        pad = int(pmax)
        bx = max(bx, int(min(r_[1] for r_ in roi0)) - pad)
        by = max(by, int(min(r_[2] for r_ in roi0)) - pad)
        bx1 = min(bx1, int(max(r_[3] for r_ in roi0)) + pad + 1)
        by1 = min(by1, int(max(r_[4] for r_ in roi0)) + pad + 1)
    if bx1 - bx < 2 or by1 - by < 2:
        bx, by, bx1, by1 = 0, 0, 1, 1                          # 볼 곳이 없음 (빈 결과)
    full = (bx, by, bx1, by1) == (0, 0, Ww, Hh)
    hsv_c = it["hsv"] if full else it["hsv"][by:by1, bx:bx1]
    ws_c = ws if (ws is None or full) else ws[by:by1, bx:bx1]
    for k in MARKER_KEYS:
        if not on[k] or k not in rngs:
            continue
        mc = make_mask(hsv_c, rngs[k])
        if ws_c is not None:
            mc = cv2.bitwise_and(mc, ws_c)
        # 이 색이 실제로 있는 부분만 다시 잘라서 덩어리를 찾음 (덩어리 찾기는 넓이에 비례해서 느림: 전체 화면 3ms × 4색)
        ox, oy, sub = bx, by, mc
        if crop_ok:
            tx, ty, tw_, th_ = cv2.boundingRect(mc)
            if tw_ > 0 and th_ > 0:
                sub, ox, oy = mc[ty:ty + th_, tx:tx + tw_], bx + tx, by + ty
            else:
                sub = mc[:1, :1]
        sub_raw = sub
        if cfg.get("band"):
            # (2026-12-05) 검은 띠를 두른 마커(PIP 표시)는 색 마스크에서 두 조각으로 갈라진다 → 5 px 까지의 틈을 메워 한 덩어리로 찾고,
            # 띠가 있는지는 아래에서 메우기 전 마스크(sub_raw)로 잰다 (band_score).
            sub = cv2.morphologyEx(sub, cv2.MORPH_CLOSE, BAND_KERNEL)
        n, lab, cs, cents = cv2.connectedComponentsWithStats(sub)    # lab 은 잘라낸 사각형(ox, oy 시작) 좌표, cs/cents 는 전체 좌표로
        # (2026-12-05) 화면 크기 마스크 두 장(m, acc)을 색마다 매 프레임 새로 만들면 한 프레임에 2.6 ms 가 든다 (0.9 MB × 10장).
        # cfg["reuse"] 면 한 번 만든 것을 다시 쓰고, 직전에 칠한 부분만 지운다 (카메라 프로세스에서만 켬: 결과를 다음 프레임 전에 다 쓰는 곳).
        buf = None
        if cfg.get("reuse"):
            buf = cfg.setdefault("_mbuf", {}).get(k)
            if buf is None or buf["m"].shape != (Hh, Ww):
                buf = cfg["_mbuf"][k] = dict(m=np.zeros((Hh, Ww), np.uint8), acc=np.zeros((Hh, Ww), np.uint8), mb=None, ab=[])
        if full:
            m = mc
        elif buf is not None:
            m = buf["m"]
            if buf["mb"] is not None:
                y0_, y1_, x0_, x1_ = buf["mb"]
                m[y0_:y1_, x0_:x1_] = 0
            m[by:by1, bx:bx1] = mc
            buf["mb"] = (by, by1, bx, bx1)
        else:
            m = np.zeros((Hh, Ww), np.uint8)
            m[by:by1, bx:bx1] = mc
        if ox or oy:
            cs[:, 0] += ox
            cs[:, 1] += oy
            cents = cents + (ox, oy)
        areas = cs[:, cv2.CC_STAT_AREA]
        idx = np.nonzero(areas >= MIN_AREA)[0]
        idx = idx[idx > 0]
        keep, rejected, strict, loose = [], [], [], []
        extra = 0
        if cfg["filter"]:
            ext = np.maximum(cs[:, cv2.CC_STAT_WIDTH], cs[:, cv2.CC_STAT_HEIGHT])
            need_z = cfg["max_depth"] > 0 or cfg["size"] > 0
            if need_z and idx.size:
                onp = m.ravel() > 0
                flat, dep = lab.ravel()[onp], it["depth"].ravel()[onp]
                dsum = np.bincount(flat, weights=dep, minlength=n)
                dcnt = np.bincount(flat, weights=(dep > 0), minlength=n)
                zmean = dsum / np.maximum(dcnt, 1) * cam.depth_scale * 1000.0
            roi = cfg.get("roi")                              # [(손, x0, y0, x1, y1)]: 이 영역 밖 덩어리는 무시 (배경 가짜 점 차단)
            if idx.size:                                      # 점 노이즈 / 아주 큰 배경: 표시도 안 함 (한 번에 걸러냄)
                e_ = ext[idx]
                idx = idx[(e_ >= pmin) & (e_ <= pmax * 3)]
            if idx.size:
                # 길쭉하거나 듬성듬성한 덩어리 (나뭇결 등): 느슨한 기준(가로세로 비 2.6, 채움 0.35)도 못 넘는 것이 확실
                # → 윤곽 계산 없이 한 번에 버림 (회색으로만 칠해지고 이유 글자는 안 붙음)
                big_ = ext[idx].astype(float)
                small_ = np.minimum(cs[idx, cv2.CC_STAT_WIDTH], cs[idx, cv2.CC_STAT_HEIGHT])
                bad_ = ((big_ > 2.6 * small_) | (areas[idx] * (4 / math.pi) < 0.35 * (big_ - 1) ** 2)) & (big_ <= pmax)
                idx = idx[~bad_]
            for i in idx.tolist():
                b = dict(x=float(cents[i][0]), y=float(cents[i][1]), area=int(areas[i]), z=None, d=None,
                         lab=int(i))
                if roi and not any(x0 <= b["x"] <= x1 and y0 <= b["y"] <= y1 for _, x0, y0, x1, y1 in roi):
                    continue
                if need_z and cfg["max_depth"] > 0 and dcnt[i] >= 3 and zmean[i] > cfg["max_depth"]:
                    continue                                  # 먼 배경: 표시도 안 함
                if ext[i] > pmax:
                    b["why"] = "big"
                    rejected.append(b)
                    continue
                x, y, w, h = cs[i, :4].tolist()
                met = shape_metrics(lab[y - oy:y - oy + h, x - ox:x - ox + w], i)
                b["circ"] = met[0]
                if cfg["size"] > 0 and it["depth"] is not None and cam.align is not None:
                    z = blob_depth_mm(it["depth"], lab, i, cam.depth_scale, cs)
                    if z is not None:
                        b["d"] = max(w, h) * z / fx
                        if not (cfg["size"] * 0.5 <= b["d"] <= cfg["size"] * 1.8):
                            b["why"] = f"size {b['d']:.0f}mm"
                            rejected.append(b)
                            continue
                if shape_ok(met, cfg["circ"]):
                    strict.append(b)
                else:
                    b["why"] = f"round {min(met[0], 1):.2f}"
                    # 인정된 마커 근처면 쓸 수 있는 '느슨한' 후보 (모션 블러로 길쭉해진 것 등)
                    if shape_ok(met, cfg["circ"] * 0.5, aspect_max=2.6, efill_min=0.35):
                        b["loose"] = True                     # 동그랗지 않음 (번짐 또는 두 마커가 붙음)
                        loose.append(b)
                    else:
                        rejected.append(b)
            # ---- 트래킹
            tr = tracks.setdefault(k, [])
            for t in tr:                                      # 예상 위치 = 직전 위치 + 속도
                t["px"], t["py"] = t["x"] + t["vx"], t["y"] + t["vy"]
            pairs = match(tr, strict, reach)
            got_t = {id(t) for t, _ in pairs}
            got_b = {id(b) for _, b in pairs}
            conf_left = [t for t in tr if t["conf"] and id(t) not in got_t]
            pairs += match(conf_left, loose, reach)           # 인정된 마커만 느슨한 후보로 이어감
            got_t = {id(t) for t, _ in pairs}
            got_b |= {id(b) for _, b in pairs}
            for t, b in pairs:
                t["vx"] = 0.5 * t["vx"] + 0.5 * (b["x"] - t["x"])
                t["vy"] = 0.5 * t["vy"] + 0.5 * (b["y"] - t["y"])
                t["x"], t["y"], t["hits"], t["miss"], t["b"] = b["x"], b["y"], t["hits"] + 1, 0, b
                t["conf"] = t["conf"] or t["hits"] >= cfg["stable"]
                t["age"] += 1                               # 안정도 = 최근 프레임 중 잡힌 비율 (0~1)
                a_ = max(0.1, 1.0 / t["age"])               # 새 트랙은 지금까지의 평균, 오래되면 최근 ~10프레임
                t["stab"] = (1 - a_) * t["stab"] + a_
                b.pop("why", None)
            for t in tr:
                if id(t) not in got_t:
                    t["age"] += 1
                    t["stab"] *= 1 - max(0.1, 1.0 / t["age"])
                    t["miss"] += 1
                    t["x"], t["y"], t["b"] = t["px"], t["py"], None
                    t["vx"] *= 0.5
                    t["vy"] *= 0.5
            tr[:] = [t for t in tr if t["miss"] <= (cfg["hold"] if t["conf"] else 1)]
            for b in strict:
                if id(b) not in got_b:                        # 새로 나타난 후보 → 새 트랙
                    tr.append(dict(x=b["x"], y=b["y"], vx=0.0, vy=0.0, hits=1, miss=0, conf=cfg["stable"] <= 1, b=b,
                                   px=b["x"], py=b["y"], stab=1.0, age=1, sel=False))
            # ---- 색마다 가장 안정적인 마커 expect 개만 (나머지는 세지 않음)
            # 이미 고른 마커는 계속 유지 (번갈아 바뀌지 않게). 다른 것이 훨씬 더 안정적이면(+0.3) 그때 바꿈.
            conf = [t for t in tr if t["conf"]]
            # 유지 보너스는 0.5초(15프레임) 이상 따라간 마커만 (시작 직전에 우연히 먼저 잡힌 가짜가 버티지 않게)
            conf.sort(key=lambda t: (t["stab"] + (0.3 if t["sel"] and t["age"] >= 15 else 0.0), t["hits"]),
                      reverse=True)
            for j, t in enumerate(conf):
                t["sel"] = cfg["expect"].get(k, 1) <= 0 or j < cfg["expect"].get(k, 1)
            extra = 0
            for t in tr:
                b = t["b"]
                if t["conf"] and not t["sel"]:
                    extra += 1
                    if b is not None:
                        b["why"] = f"extra {t['stab']:.2f}"
                        rejected.append(b)
                    continue
                if t["conf"]:
                    if b is not None:
                        b["held"] = 0
                        keep.append(b)
                    else:                                     # 잠깐 놓침 → 예상 위치에 유지
                        keep.append(dict(x=t["x"], y=t["y"], area=0, z=None, d=None, lab=None, held=t["miss"]))
                elif b is not None:
                    b["why"] = f"new {t['hits']}/{cfg['stable']}"
                    rejected.append(b)
            rejected += [b for b in loose if id(b) not in got_b]
            keep.sort(key=lambda b: (b["held"] > 0, -b["area"]))
            if cfg.get("band") and k not in cfg.get("band_skip", ()):   # 채택된 마커마다 '검은 띠' 점수 (손등 마커 색은 안 잼)
                for t in tr:
                    b = t["b"]
                    if b is None or b.get("lab") is None or not t["conf"]:
                        continue
                    if "band" in t and (t["age"] % 3):          # 띠 점수는 트랙마다 세 프레임에 한 번만 다시 잼 (평활값은 매 프레임 전달)
                        b["band"] = round(t["band"], 3)
                        continue
                    x, y, w, h = cs[b["lab"], :4].tolist()
                    raw_ = band_score(sub_raw[y - oy:y - oy + h, x - ox:x - ox + w], lab[y - oy:y - oy + h, x - ox:x - ox + w] == b["lab"],
                                      it["hsv"][y:y + h, x:x + w, 2])
                    t["band"] = raw_ if "band" not in t else 0.5 * t["band"] + 0.5 * raw_
                    b["band"] = round(t["band"], 3)
            if buf is not None:                              # 채택된 덩어리만 (bbox 안에서만 칠함). 직전에 칠한 bbox 만 지우고 다시 씀
                acc = buf["acc"]
                for (y, h, x, w) in buf["ab"]:
                    acc[y:y + h, x:x + w] = 0
                buf["ab"] = []
            else:
                acc = np.zeros(m.shape, np.uint8)
            for b in keep:
                if b["lab"] is not None:
                    x, y, w, h = cs[b["lab"], :4]
                    acc[y:y + h, x:x + w][lab[y - oy:y - oy + h, x - ox:x - ox + w] == b["lab"]] = 255
                    if buf is not None:
                        buf["ab"].append((int(y), int(h), int(x), int(w)))
        else:
            keep = [dict(x=float(cents[i][0]), y=float(cents[i][1]), area=int(areas[i]), z=None, d=None,
                         lab=int(i), held=0) for i in idx]
            keep.sort(key=lambda b: -b["area"])
            acc = m
        # ---- 3D: 실제로 보인 마커만, 그 점 하나만 depth 에서 찾음
        if cfg["xyz"] and it.get("depth") is not None:
            vis_ = [b for b in keep if b["lab"] is not None]
            if hasattr(cam, "xyz_many"):                      # 보이는 마커 전부를 한 번에 (빠름)
                for b, p_ in zip(vis_, cam.xyz_many([(b["x"], b["y"]) for b in vis_], it["depth"])):
                    b["xyz"] = p_
            else:
                for b in vis_:
                    b["xyz"] = cam.xyz_at(b["x"], b["y"], it["depth"])
        res[k] = dict(mask=acc, all=m, blobs=keep, rejected=rejected, extra=extra, expect=cfg["expect"].get(k, 1),
                      pixels=int(sum(b["area"] for b in keep)))
    return res


def colorize(color, res, view, size=None):
    """size=(w,h) 를 주면 그 크기로 줄인 뒤 칠함 (화면용, 빠름). 작은 마커도 사라지지 않게 마스크는 INTER_AREA 후 >0."""
    def fit(m):
        return (cv2.resize(m, size, interpolation=cv2.INTER_AREA) if size else m) > 0

    base = cv2.resize(color, size, interpolation=cv2.INTER_AREA) if size else color
    if view == "raw":
        return base.copy()
    if view == "mask":
        out = np.zeros_like(base)
    else:                                   # dim: 흑백 + 어둡게 → 칠한 색이 확 튐
        g = cv2.convertScaleAbs(cv2.cvtColor(base, cv2.COLOR_BGR2GRAY), alpha=0.4)
        out = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    if res:
        cnt = np.zeros(base.shape[:2], np.uint8)
        acc = {k: fit(r["mask"]) for k, r in res.items()}
        for k, r in res.items():
            if r["mask"] is not r["all"]:
                out[fit(cv2.subtract(r["all"], r["mask"]))] = (75, 75, 75)   # 색은 맞지만 필터에서 버린 픽셀
        for k, a in acc.items():
            out[a] = DRAW[k]
            cnt += a
        out[cnt >= 2] = (255, 255, 255)     # 두 색 이상이 같은 픽셀 = 충돌
    return out


def fast_tile(color, res, view, size):
    """화면용 그림을 빠르게 (카메라 프로세스용, 3ms): 마스크 픽셀을 칠하는 대신 인정된 마커 자리에 그 색 점을 찍음.
    colorize 는 색마다 전체 해상도 마스크를 줄이느라 18ms 걸림 → 카메라 처리 속도를 깎음."""
    base = cv2.resize(color, size, interpolation=cv2.INTER_AREA)
    if view == "raw":
        return base
    g = cv2.convertScaleAbs(cv2.cvtColor(base, cv2.COLOR_BGR2GRAY), alpha=0.4)
    out = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    sc = size[0] / float(color.shape[1])
    for k, r in res.items():
        for b in r["blobs"]:
            if b.get("held"):
                continue
            rad = max(2, int(round(math.sqrt(max(b["area"], 4) / math.pi) * sc)))
            cv2.circle(out, (int(b["x"] * sc), int(b["y"] * sc)), rad, DRAW[k], -1, cv2.LINE_AA)
    return out


def status(nb, expect):
    if nb == expect:
        return "OK", (60, 220, 60)
    if nb > expect:
        return f"+{nb - expect} FALSE", (60, 60, 255)
    return "MISSING", (0, 170, 255)


def draw_overlay(img, cam, res, rngs, sc, tf, expect, frozen, warn, rec):
    """img(이미 sc 배로 줄인 화면) 위에 동그라미/글자. 글자 크기 tf 는 화면 픽셀 기준."""
    th = 2 if tf >= 0.7 else 1
    lh = int(cv2.getTextSize("Ag", FONT, tf, th)[0][1] * 1.9)
    H, W = img.shape[:2]
    # 덩어리마다 동그라미 + 이름번호 (두 색이 같은 덩어리를 잡으면 글자를 아래로 비켜서)
    placed = []
    for k, r in res.items():
        for b in r.get("rejected", []):                # 버린 후보: 작은 회색 원 + 이유
            x, y = int(b["x"] * sc), int(b["y"] * sc)
            cv2.circle(img, (x, y), max(4, int(lh * 0.35)), (150, 150, 150), 1, cv2.LINE_AA)
            put(img, b["why"], (x + int(lh * 0.45), y - int(lh * 0.3)), tf * 0.6, (160, 160, 160), 1)
        for i, b in enumerate(r["blobs"]):
            cx, cy, area = b["x"], b["y"], b["area"]
            x, y = int(cx * sc), int(cy * sc)
            rad = max(int(lh * 0.7), int(math.sqrt(area / math.pi) * sc) + int(lh * 0.3))
            if b.get("held"):                               # 잠깐 놓쳐서 예상 위치에 유지 중
                for a0_ in range(0, 360, 30):
                    cv2.ellipse(img, (x, y), (rad, rad), 0, a0_, a0_ + 15, DRAW[k], th, cv2.LINE_AA)
            else:
                cv2.circle(img, (x, y), rad, (0, 0, 0), th + 3, cv2.LINE_AA)
                cv2.circle(img, (x, y), rad, DRAW[k], th + 1, cv2.LINE_AA)
            tx, ty = x + rad + 3, y + lh // 3
            while any(abs(tx - px) < lh * 2 and abs(ty - py) < lh * 0.8 for px, py in placed):
                ty += int(lh * 0.85)
            placed.append((tx, ty))
            put(img, f"{SHORT[k]}{i + 1}" + (f" {b['d']:.0f}mm" if b["d"] else "") + (" hold" if b.get("held") else ""),
                (tx, ty), tf * 0.85, DRAW[k], th)
            if b.get("xyz") is not None:
                X, Y, Z = b["xyz"]
                put(img, f"({X:.0f}, {Y:.0f}, {Z:.0f})", (tx, ty + int(lh * 0.75)), tf * 0.6, (230, 230, 230), 1)
    # 위: 카메라 이름
    head = f"{cam.label}  {cam.fps_val:4.1f}fps" + ("  FROZEN" if frozen else "") + ("  REC" if rec else "")
    cv2.rectangle(img, (0, 0), (W, lh + 6), (0, 0, 0), -1)
    put(img, head, (6, lh - 2), tf, (255, 255, 255) if not rec else (80, 80, 255), th)
    if warn:
        put(img, "similar: " + ", ".join(f"{a}~{b}" for a, b, _ in warn), (6, 2 * lh + 2), tf * 0.85,
            (60, 60, 255), th)
    # 아래 왼쪽: 색 / 개수 / 상태 / 픽셀
    rows = [k for k in MARKER_KEYS if k in res] or [None]
    tf = tf * 0.85
    th = 2 if tf >= 0.75 else 1
    lh = int(cv2.getTextSize("Ag", FONT, tf, th)[0][1] * 1.8)
    cw = cv2.getTextSize("purple  9/9  +9 FALSE  999999px", FONT, tf, th)[0][0] + 16
    y0 = H - lh * (len(rows) + 1) - 8
    roi = img[max(0, y0):H, 0:min(W, cw)]
    roi[:] = (roi * 0.45).astype(np.uint8)
    y = y0 + lh
    put(img, "color   n / expect", (8, y), tf * 0.9, (170, 170, 170), th)
    for k in rows:
        y += lh
        if k is None:
            put(img, "1-6: turn colors on", (8, y), tf, (170, 170, 170), th)
            continue
        nb = len(res[k]["blobs"])
        ex = res[k].get("expect", expect)
        s, col = status(nb, ex)
        put(img, f"{k:7s}{nb:2d}/{ex}", (8, y), tf, DRAW[k], th)
        x2 = 8 + cv2.getTextSize(f"{k:7s}{nb:2d}/{ex}  ", FONT, tf, th)[0][0]
        put(img, s, (x2, y), tf, col, th)
        x3 = x2 + cv2.getTextSize("+9 FALSE  ", FONT, tf, th)[0][0]
        put(img, f"{res[k]['pixels']}px", (x3, y), tf * 0.8, (170, 170, 170), th)


def marker_cols(blobs, n=4):
    """CSV 용: 마커 1~n 번의 픽셀 위치 / hold 여부 / 3D(mm). 없으면 빈 칸 (열 개수 고정)."""
    out = {}
    for j in range(n):
        b = blobs[j] if j < len(blobs) else None
        xyz = b.get("xyz") if b else None
        vals = ("", "", "", "", "", "") if b is None else (
            f"{b['x']:.1f}", f"{b['y']:.1f}", int(bool(b.get("held"))),
            *((f"{q:.1f}" for q in xyz) if xyz is not None else ("", "", "")))
        for f, v in zip(("u", "v", "hold", "x_mm", "y_mm", "z_mm"), vals):
            out[f"m{j + 1}_{f}"] = v
    return out


def count_rows(cams, results, expect):
    out = []
    for c in cams:
        for k, r in results.get(c.serial, {}).items():
            nb = len(r["blobs"])
            ex = r.get("expect", expect)
            out.append(dict(camera=c.label, serial=c.serial, color=k, blobs=nb, expect=ex,
                            status=status(nb, ex)[0], pixels=r["pixels"],
                            rejected=len(r["rejected"]),
                            held=sum(1 for b in r["blobs"] if b.get("held")), extra=r.get("extra", 0),
                            **marker_cols(r["blobs"])))
    return out


def write_csv(path, rows, extra=None, append=False):
    if not rows:
        return
    rows = [dict(extra or {}, **r) for r in rows]
    new = not (append and path.is_file())
    with open(path, "a" if append else "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        if new:
            w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", nargs="*")
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--data-dir", default=str(DATA_DIR))
    ap.add_argument("--expect", nargs="*", default=["pink:3", "blue:4", "yellow:4"],
                    help="손 하나당 색별 마커 개수 '색:개수' (기본 pink:3 blue:4 yellow:4). 숫자 하나면 모든 색. 0=제한 없음")
    ap.add_argument("--hands", nargs="*", default=["D455:2"],
                    help="카메라별 보이는 손 개수 '모델 또는 serial:개수' (기본 D455:2, 나머지 1). 빈 값이면 전부 1")
    ap.add_argument("--circ", type=float, default=0.65, help="원형도 최소값 (원=1, 높일수록 엄격)")
    ap.add_argument("--circ-cam", nargs="*", default=["D455:0.45"],
                    help="카메라별 원형도 '모델 또는 serial:값' (기본 D455:0.45 — 위에서 작게 보이고 장갑에 일부 가려져 덜 동그람)")
    ap.add_argument("--px-range", type=float, nargs=2, default=[6, 80], metavar=("MIN", "MAX"),
                    help="허용 덩어리 지름(px)")
    ap.add_argument("--stable", type=int, default=4, help="연속 몇 프레임 잡혀야 인정")
    ap.add_argument("--hold", type=int, default=6, help="인정된 마커를 놓쳐도 이 프레임 수만큼 예상 위치에 유지")
    ap.add_argument("--no-xyz", dest="xyz", action="store_false", help="3D 좌표 끄기 (depth 안 받음)")
    ap.add_argument("--max-depth", type=float, default=0, help="(선택) 이보다 먼(mm) 덩어리 무시. 0=끔")
    ap.add_argument("--size", type=float, default=0, help="(선택) 실제 지름 mm 검사. 0=끔")
    ap.add_argument("--on", nargs="*", default=[], help="처음부터 켤 색 (예: --on pink yellow blue red). 키 1~6 으로도 켜고 끔")
    args = ap.parse_args()
    W, H = map(int, args.res.lower().split("x"))
    out_root = Path(args.data_dir) / "maskview"

    devs = list_devices()
    print("연결된 RealSense:", ", ".join(f"{n} ({s})" for n, s in devs) or "없음")
    cams = []
    for s in (args.serial or [sv for _, sv in devs]):
        try:
            # 크기(mm)/먼 배경 필터는 정렬된 depth 가 필요(느림). 3D 좌표만이면 점 단위 계산(raw, 빠름)
            need = True if (args.max_depth > 0 or args.size > 0) else ("raw" if args.xyz else False)
            cams.append(RSCamera(s, W, H, args.fps, depth=need))
            print("열림:", cams[-1].label)
        except Exception as e:
            print(f"열기 실패 {s}: {e}")
    if not cams:
        return

    per_hand = {}
    for e in args.expect:
        if ":" in e:
            kk, vv = e.split(":")
            per_hand[kk.strip().lower()] = int(vv)
        else:
            per_hand.update({kk: int(e) for kk in MARKER_KEYS})
    hands = {}
    for e in args.hands:
        kk, vv = e.split(":")
        hands[kk.strip().lower()] = int(vv)

    def expect_of(c):
        model = getattr(c, "model", "").replace("Intel ", "").replace("RealSense ", "").strip().lower()
        h = hands.get(c.serial.lower(), hands.get(model, 1))
        return {kk: per_hand.get(kk, 1) * h for kk in MARKER_KEYS}

    expects = {c.serial: expect_of(c) for c in cams}
    circs = {e.split(":")[0].lower(): float(e.split(":")[1]) for e in args.circ_cam}

    def circ_of(c):
        model = getattr(c, "model", "").replace("Intel ", "").replace("RealSense ", "").strip().lower()
        return circs.get(c.serial.lower(), circs.get(model, args.circ))
    for c in cams:
        e = expects[c.serial]
        print(f"  {c.label}: 개수 " + ", ".join(f"{kk} {e[kk]}" for kk in MARKER_KEYS if kk in per_hand))

    st = dict(filter=True, on={k: k in args.on for k in MARKER_KEYS}, clean=True, view="dim", frozen=False, full=False, msg=("", 0),
              ws_edit=False, ws_ver=0, hover=None)
    ws_pts = {c.serial: [] for c in cams}                 # 카메라별 작업 영역 다각형
    ws_pts.update({k: v for k, v in load_workspace((W, H)).items() if k in ws_pts})
    ws_mask = {s_: workspace_mask(v, (W, H)) for s_, v in ws_pts.items()}
    for c in cams:
        if ws_mask[c.serial] is not None:
            print(f"  {c.label}: 작업 영역 {len(ws_pts[c.serial])}점 (workspace.json) — 이 안에서만 마커를 찾음")
    lay = dict(gx=0, gy=0, cols=1, tw=1, th=1)

    def ws_changed(ser):
        ws_mask[ser] = workspace_mask(ws_pts[ser], (W, H))
        st["ws_ver"] += 1
        all_ws = load_workspace((W, H))                    # 지금 안 꽂힌 카메라의 영역은 그대로 둠
        all_ws.update(ws_pts)
        save_workspace(all_ws, (W, H))

    def cam_at(x, y):
        """창 좌표 → (카메라, 원본 픽셀 x, y). 카메라 화면 밖이면 None"""
        if x < lay["gx"] or y < lay["gy"]:
            return None
        ci, ri = (x - lay["gx"]) // lay["tw"], (y - lay["gy"]) // lay["th"]
        i = ri * lay["cols"] + ci
        if ci >= lay["cols"] or i >= len(cams):
            return None
        sc_ = lay["tw"] / W
        return cams[i], (x - lay["gx"] - ci * lay["tw"]) / sc_, (y - lay["gy"] - ri * lay["th"]) / sc_

    def on_mouse(ev, x, y, flags, _):
        hit = cam_at(x, y)
        st["hover"] = hit[0].serial if hit else None
        if not st["ws_edit"] or hit is None:
            return
        c, px, py = hit
        if ev == cv2.EVENT_LBUTTONDOWN:
            ws_pts[c.serial].append([float(np.clip(px, 0, W - 1)), float(np.clip(py, 0, H - 1))])
            ws_changed(c.serial)
        elif ev == cv2.EVENT_RBUTTONDOWN and ws_pts[c.serial]:
            ws_pts[c.serial].pop()
            ws_changed(c.serial)
    ranges, warns = {}, {}

    def reload():
        for c in cams:
            p, res = load_ranges(args.data_dir, c.serial, st["clean"])
            ranges[c.serial] = res[0] if res else {}
            warns[c.serial] = similar_pairs(res[1]) if res else []
            if p is None:
                print(f"  {c.label}: 샘플 파일 없음 (samples_{c.serial}.npz) → 이 카메라는 원본만")
                continue
            rngs, info = res
            print(f"  {c.label}  [샘플 정리 {'ON' if st['clean'] else 'OFF'}]")
            for k in MARKER_KEYS:
                if k in rngs:
                    r = rngs[k]
                    n0, n1, center, _ = info[k]
                    drop = f" (정리로 {n0 - n1}px 제외)" if n0 != n1 else ""
                    print(f"    {KO[k]:3s} H {r['h'][0]:6.1f}~{r['h'][1]:6.1f}  S {r['s'][0]:3d}~{r['s'][1]:3d}  "
                          f"V {r['v'][0]:3d}~{r['v'][1]:3d}  중심 {center:3.0f}°  샘플 {n1}px{drop}")
                else:
                    print(f"    {KO[k]:3s} (샘플 부족)")
            for a, b, dh in warns[c.serial]:
                print(f"    ⚠ {KO[a]} / {KO[b]}: 색상 중심이 {dh:.0f}° 차이뿐 — 이 카메라에서 구분 어려움 "
                      f"(또는 클릭 실수로 다른 색 샘플이 들어감 → 그 색 다시 찍기)")

    def say(m):
        print(m)
        st["msg"] = (m, time.time())

    reload()
    items, results, tracks, seen = {}, {}, {c.serial: {} for c in cams}, {}
    rec = None   # dict(dir, writer, size, t0, n, csv)
    win = "marker mask view"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_FREERATIO)
    cv2.resizeWindow(win, 1600, 900)
    cv2.setMouseCallback(win, on_mouse)
    print(__doc__.split("키:")[1])
    pool = ThreadPoolExecutor(max_workers=len(cams))     # 카메라별 분석/그리기 병렬 (OpenCV 는 GIL 을 놓음)

    try:
        while True:
            if not st["frozen"]:
                for c in cams:
                    it = c.get()
                    if it is not None:
                        items[c.serial] = it
            def analyze_cam(c):
                it = items.get(c.serial)
                if it is None:
                    return
                key = (it.get("seq"), st["filter"], st["clean"], tuple(st["on"].values()), st["ws_ver"])
                old = seen.get(c.serial)
                if old == key:                              # 새 프레임도 설정 변화도 없으면 다시 계산 안 함
                    return
                if old is not None and old[1:] != key[1:]:  # 설정이 바뀌면 트래킹 새로
                    tracks[c.serial].clear()
                cfg = dict(filter=st["filter"], circ=circ_of(c), px=args.px_range, size=args.size,
                           max_depth=args.max_depth, stable=args.stable, hold=args.hold, xyz=args.xyz,
                           expect=expects[c.serial], ws=ws_mask[c.serial])
                results[c.serial] = analyze(c, it, ranges.get(c.serial, {}), st["on"], cfg, tracks[c.serial])
                seen[c.serial] = key

            list(pool.map(analyze_cam, cams))

            # ---- 창 크기에 맞춰 배치 (글자는 화면 픽셀 기준이라 전체화면에서도 또렷)
            try:
                _, _, ww, wh = cv2.getWindowImageRect(win)
            except cv2.error:
                ww, wh = 1600, 900
            if ww < 200 or wh < 150:
                ww, wh = 1600, 900
            ui = float(np.clip(min(ww / 1600, wh / 900), 0.6, 1.8))
            bf, bth = 0.62 * ui, (2 if ui >= 1.1 else 1)
            blh = int(cv2.getTextSize("Ag", FONT, bf, bth)[0][1] * 2.0)
            bar_h = blh * 2 + 8
            cols, rows, tw, th_ = grid_layout(len(cams), ww, wh - bar_h, W / H)
            gx = (ww - cols * tw) // 2
            gy = bar_h + (wh - bar_h - rows * th_) // 2
            tf = float(np.clip(th_ / 480 * 0.75, 0.5, 1.0))
            sc = tw / W
            lay.update(gx=gx, gy=gy, cols=cols, tw=tw, th=th_)
            canvas = np.full((wh, ww, 3), 18, np.uint8)
            def render_cam(ic):
                i, c = ic
                x0, y0 = gx + (i % cols) * tw, gy + (i // cols) * th_
                it = items.get(c.serial)
                if it is None:
                    put(canvas, f"{c.label}: no frame", (x0 + 10, y0 + 30), tf)
                    return
                res = results.get(c.serial, {})
                tile = colorize(it["color"], res, st["view"], (tw, th_))
                draw_workspace(tile, ws_pts[c.serial], sc, st["ws_edit"])
                draw_overlay(tile, c, res, ranges.get(c.serial, {}), sc, tf, 1, st["frozen"],
                             warns.get(c.serial), rec is not None)
                cv2.rectangle(tile, (0, 0), (tw - 1, th_ - 1), (90, 90, 90), 1)
                canvas[y0:y0 + th_, x0:x0 + tw] = tile

            list(pool.map(render_cam, enumerate(cams)))

            # ---- 위 막대: 색 켜기 상태 + 키 도움말
            x = 10
            for i, k in enumerate(MARKER_KEYS):
                on = st["on"][k]
                s = blh // 2
                cv2.rectangle(canvas, (x, blh // 3), (x + s, blh // 3 + s), DRAW[k], -1 if on else 2)
                txt = f"{i + 1}:{k}"
                put(canvas, txt, (x + s + 6, blh - 4), bf, DRAW[k] if on else (120, 120, 120), bth)
                x += s + 6 + cv2.getTextSize(txt, FONT, bf, bth)[0][0] + int(22 * ui)
            sph = f">={args.circ:.2f}" if st["filter"] else "OFF"
            put(canvas, f"view {st['view']}  circle {sph}  clean {'ON' if st['clean'] else 'OFF'}"
                        + ("   * REC *" if rec else ""), (x + 10, blh - 4), bf,
                (80, 80, 255) if rec else (200, 200, 200), bth)
            m, t = st["msg"]
            help_txt = (m if m and time.time() - t < 4 else
                        "white = 2+ colors  gray = rejected | 1-6 toggle  A all  V view  D circle  F full  C clean  "
                        "W workspace  SPACE freeze  S snapshot  R record  Q quit")
            hl = bool(m and time.time() - t < 4)
            if st["ws_edit"]:
                help_txt, hl = ("* WORKSPACE EDIT *  left click = add point   right click / Z = undo   "
                                "X = clear this camera   W = done (saved automatically)"), True
            put(canvas, help_txt, (10, 2 * blh), bf * 0.85, (230, 230, 120) if hl else (170, 170, 170), bth)
            cv2.imshow(win, canvas)

            # ---- 녹화: 실제 시간에 맞춰 REC_FPS 로 기록 (느리면 프레임 복제)
            if rec:
                fr = canvas if canvas.shape[1::-1] == rec["size"] else cv2.resize(canvas, rec["size"])
                now = time.time()
                while rec["n"] < int((now - rec["t0"]) * REC_FPS) + 1:
                    rec["writer"].write(fr)
                    rec["n"] += 1
                write_csv(rec["csv"], count_rows(cams, results, 1),
                          dict(time_s=f"{now - rec['t0']:.3f}"), append=True)

            k = cv2.waitKey(1) & 0xFF
            ch = chr(k).lower() if k < 128 else ""
            if ch and ch in "123456":
                key = MARKER_KEYS[int(ch) - 1]
                st["on"][key] = not st["on"][key]
            elif ch == "a":
                new = not all(st["on"].values())
                for key in MARKER_KEYS:
                    st["on"][key] = new
            elif ch == "v":
                st["view"] = VIEWS[(VIEWS.index(st["view"]) + 1) % len(VIEWS)]
            elif ch == "w":
                st["ws_edit"] = not st["ws_edit"]
                if not st["ws_edit"]:
                    say("workspace saved: " + ", ".join(
                        f"{c.label.split()[0]} {len(ws_pts[c.serial])}pt" + ("" if ws_mask[c.serial] is not None else "(off)")
                        for c in cams))
            elif ch in ("z", "x") and st["ws_edit"]:
                ser = st["hover"]
                if ser is None:
                    say("move the mouse onto a camera view first")
                elif ws_pts[ser]:
                    if ch == "z":
                        ws_pts[ser].pop()
                    else:
                        ws_pts[ser].clear()
                    ws_changed(ser)
            elif ch == "d":
                st["filter"] = not st["filter"]
                say(f"circle filter {'ON' if st['filter'] else 'OFF'}")
            elif ch == "c":
                st["clean"] = not st["clean"]
                reload()
            elif ch == " ":
                st["frozen"] = not st["frozen"]
            elif ch == "f":
                st["full"] = not st["full"]
                cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if st["full"] else cv2.WINDOW_NORMAL)
            elif ch == "s":
                on = "+".join(key for key in MARKER_KEYS if st["on"][key]) or "none"
                stamp = datetime.now()
                d = out_root / f"snap_{stamp:%Y%m%d_%H%M%S}_{on}"
                d.mkdir(parents=True, exist_ok=True)
                cv2.imencode(".png", canvas)[1].tofile(str(d / "screen.png"))
                for c in cams:
                    it = items.get(c.serial)
                    if it is None:
                        continue
                    res = results.get(c.serial, {})
                    full = colorize(it["color"], res, "dim" if st["view"] == "raw" else st["view"])
                    draw_overlay(full, c, res, ranges.get(c.serial, {}), 1.0, 0.8, 1, False,
                                 warns.get(c.serial), False)
                    cv2.imencode(".png", it["color"])[1].tofile(str(d / f"raw_{c.serial}.png"))
                    cv2.imencode(".png", full)[1].tofile(str(d / f"mask_{c.serial}.png"))
                rows_ = count_rows(cams, results, 1)
                write_csv(d / "counts.csv", rows_)
                write_csv(out_root / "counts_log.csv", rows_,
                          dict(time=f"{stamp:%Y-%m-%d %H:%M:%S}", snapshot=d.name), append=True)
                for r in rows_:
                    print(f"    {r['camera']}  {r['color']:7s} {r['blobs']}개  {r['status']}")
                say(f"saved {d.name}")
            elif ch == "r":
                if rec is None:
                    d = out_root / f"rec_{datetime.now():%Y%m%d_%H%M%S}"
                    d.mkdir(parents=True, exist_ok=True)
                    size = (canvas.shape[1] // 2 * 2, canvas.shape[0] // 2 * 2)
                    tmpv = Path(tempfile.gettempdir()) / f"maskview_{d.name}.mp4"   # 한글 경로는 VideoWriter 가 못 씀
                    wr = cv2.VideoWriter(str(tmpv), cv2.VideoWriter_fourcc(*"mp4v"), REC_FPS, size)
                    if not wr.isOpened():
                        say("REC failed: cannot open video writer")
                    else:
                        rec = dict(dir=d, tmp=tmpv, writer=wr, size=size, t0=time.time(), n=0, csv=d / "counts.csv")
                        say(f"REC start -> {d.name}")
                else:
                    rec["writer"].release()
                    shutil.move(str(rec["tmp"]), str(rec["dir"] / "screen.mp4"))
                    say(f"REC saved {rec['dir'].name}  ({rec['n'] / REC_FPS:.1f}s)")
                    rec = None
            elif ch == "q" or k == 27:
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        pool.shutdown(wait=False)
        if rec:
            rec["writer"].release()
            shutil.move(str(rec["tmp"]), str(rec["dir"] / "screen.mp4"))
            print("녹화 저장:", rec["dir"])
        for c in cams:
            c.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
