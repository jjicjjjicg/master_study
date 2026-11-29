"""
step3_stereo_calib.py — 카메라 2대(한 쌍)의 상대 위치 보정 (체커보드). 기준 카메라 = D455.

배치:  손 1 = D435 + D455,  손 2 = D435IF + D455   →  쌍마다 한 번씩:
    python step3_stereo_calib.py --other D435
    python step3_stereo_calib.py --other D435IF
결과: calib/pair_<D455 serial>_<other serial>.json
      X_ref = R @ X_other + t   (mm, 각 카메라의 color 카메라 좌표 = xyz_at() 이 주는 좌표)
      → 두 쌍 모두 D455 좌표계로 모이므로 양손 좌표가 하나의 좌표계가 됨.

렌즈(내부) 파라미터는 RealSense 공장 보정값을 그대로 씀 (다시 구하지 않음).
체커보드: 안쪽 교차점 10x7, 칸 25mm (--cols --rows --square 로 변경).

찍는 법 (자동 촬영 기본 ON)
  - 체커보드를 두 카메라가 '동시에' 보이게 들고 잠깐 멈추면 자동으로 1장 찍힘 (초록 테두리 깜빡)
  - 위치/거리/기울기를 바꿔가며 20장 정도: 화면 가운데·구석, 가까이·멀리, 앞뒤좌우로 30~45도 기울이기
    (화면의 회색 점 = 지금까지 찍힌 교차점 위치 → 빈 곳을 채우듯)
  - 보드는 평평한 판에 붙여서. 손 떨림/번짐이 있으면 안 찍힘 (멈춰야 찍힘)
  - C: 계산 → 오차가 화면/콘솔에 나옴.  S: 저장
  - 계산 후 보드를 다시 보여주면 '지금 보드 일치 오차(mm)' 가 실시간으로 나옴 → 검증

기준 좌표계(선택, W 키): 체커보드를 책상에 평평하게 놓고 D455 가 보는 상태에서 W
  → calib/world_<D455 serial>.json : 원점 = 보드 첫 교차점(검은 칸 옆), x = 보드 가로, y = 보드 세로, z = 위(책상 위쪽)

키:
    SPACE 지금 1장 찍기   A 자동 촬영 ON/OFF   U 마지막 장 취소   R 전부 지우기
    C 계산   S 저장   W 책상 기준 좌표계 저장   F 전체화면   Q/ESC 종료
"""

import argparse
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import numpy as np
import pyrealsense2 as rs

from common_camera import FONT, HERE, RSCamera, cv2, list_devices

CALIB_DIR = HERE / "calib"
TARGET_VIEWS = 20
STILL_PX = 1.5          # 연속 두 프레임 사이 교차점 최대 이동(px, 1280 기준) 이하면 '멈춤'
DIVERSE_PX = 45         # 이미 찍은 장들과 교차점 평균 거리가 이보다 커야 새 장 (1280 기준)
SYNC_S = 0.02           # 두 카메라 프레임 도착 시각 차 허용 (s)
COOLDOWN_S = 0.8


def put(img, text, org, scale=0.5, color=(255, 255, 255), thick=1):
    x, y = org
    d = max(1, int(round(thick * 1.2)))
    for dx, dy in ((-d, -d), (d, d), (-d, d), (d, -d)):
        cv2.putText(img, text, (x + dx, y + dy), FONT, scale, (0, 0, 0), thick, cv2.LINE_AA)
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)


# --------------------------------------------------------------------------- 체커보드 검출
def find_board(gray, pattern, full=True):
    """full=False 면 줄인 영상에서만 찾음 (빠름). 교차점 (N,2) float32, 순서는 항상 '첫 칸이 검은색'인 쪽부터 (두 카메라가 같은 순서가 되게). 없으면 None."""
    h, w = gray.shape
    s = 640.0 / w if w > 640 else 1.0
    small = cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1 else gray
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, c = cv2.findChessboardCorners(small, pattern, flags=flags)
    if ok:
        c = c / s
    elif s < 1 and full:        # 보드가 멀어서 작게 보이면 줄인 영상에선 못 찾음 → 원본 해상도로 한 번 더
        ok, c = cv2.findChessboardCorners(gray, pattern, flags=flags)
        s = 1.0
    if not ok:
        return None
    c = c.astype(np.float32)
    win = max(3, int(round(2.5 / s)))
    cv2.cornerSubPix(gray, c, (win, win), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
    return canonical_order(gray, c.reshape(-1, 2), pattern)


def canonical_order(gray, c, pattern):
    """OpenCV 는 보드를 180도 돌려 본 순서로 줄 때가 있음 (카메라마다 다를 수 있음).
    교차점 10x7 이면 첫 칸과 마지막 칸의 색이 달라서, '첫 칸(교차점 [0..1]x[0..1] 사이)이 어두운' 순서로 통일."""
    cols, rows = pattern
    g = c.reshape(rows, cols, 2)

    def mean_at(p):
        x, y = int(round(p[0])), int(round(p[1]))
        patch = gray[max(0, y - 2):y + 3, max(0, x - 2):x + 3]
        return float(patch.mean()) if patch.size else 0.0

    first = mean_at(g[:2, :2].reshape(-1, 2).mean(0))
    second = mean_at(g[:2, 1:3].reshape(-1, 2).mean(0))      # 바로 옆 칸 (반대 색)
    return c[::-1].copy() if first > second else c


def board_points(pattern, square):
    cols, rows = pattern
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return objp


def normalize(intr, pts):
    """픽셀 -> 정규화 좌표 (x/z, y/z). RealSense 렌즈 모델(왜곡 포함)을 그대로 써서 xyz_at() 과 같은 기준."""
    return np.array([rs.rs2_deproject_pixel_to_point(intr, [float(u), float(v)], 1.0)[:2] for u, v in pts],
                    np.float32)


# --------------------------------------------------------------------------- 계산
K_I, D0 = np.eye(3), np.zeros(5)


def board_pose(objp, nrm):
    ok, rv, tv = cv2.solvePnP(objp, nrm.reshape(-1, 1, 2), K_I, D0, flags=cv2.SOLVEPNP_ITERATIVE)
    R, _ = cv2.Rodrigues(rv)
    return R, tv.reshape(3)


def view_errors(objp, view, R, T, fx_ref):
    """한 장의 (재투영 오차 px, 3D 일치 오차 mm). other 에서 본 보드를 ref 로 옮겨 ref 관측과 비교."""
    n_o, n_r = view
    Ro, to = board_pose(objp, n_o)
    Rr, tr = board_pose(objp, n_r)
    Xo = objp @ Ro.T + to                       # other 좌표의 교차점
    Xr = objp @ Rr.T + tr                       # ref 좌표의 교차점
    Xm = Xo @ R.T + T                           # other -> ref
    proj = Xm[:, :2] / Xm[:, 2:3]
    px = float(np.sqrt(((proj - n_r) ** 2).sum(1).mean())) * fx_ref
    mm = float(np.linalg.norm(Xm - Xr, axis=1).mean())
    return px, mm


def calibrate(objp, views, fx_ref):
    """반환 dict(R, T, rms_px, err_mm, used, per_view). 오차가 큰 장(다른 장 중앙값의 3배 초과)은 빼고 다시 계산."""
    def run(vs):
        obj = [objp] * len(vs)
        p1 = [v[0].reshape(-1, 1, 2) for v in vs]
        p2 = [v[1].reshape(-1, 1, 2) for v in vs]
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-10)
        out = cv2.stereoCalibrate(obj, p1, p2, K_I, D0, K_I, D0, (1000, 1000),
                                  flags=cv2.CALIB_FIX_INTRINSIC, criteria=crit)
        return out[5], out[6].reshape(3)

    idx = list(range(len(views)))
    R, T = run([views[i] for i in idx])
    errs = [view_errors(objp, v, R, T, fx_ref) for v in views]
    med = float(np.median([e[0] for e in errs]))
    keep = [i for i in idx if errs[i][0] <= max(3 * med, 0.5)]
    if len(keep) >= 5 and len(keep) < len(idx):
        R, T = run([views[i] for i in keep])
        errs = [view_errors(objp, v, R, T, fx_ref) for v in views]
    pk = [errs[i] for i in keep]
    return dict(R=R, T=T, rms_px=float(np.sqrt(np.mean([e[0] ** 2 for e in pk]))),
                err_mm=float(np.median([e[1] for e in pk])), used=keep, per_view=errs)


def axis_angle_deg(R):
    """두 카메라가 바라보는 방향 사이 각도."""
    return math.degrees(math.acos(float(np.clip(R[2, 2], -1, 1))))


# --------------------------------------------------------------------------- 메인
def pick(devs, key):
    key = key.lower()
    for name, s in devs:
        model = name.replace("Intel ", "").replace("RealSense ", "").strip().lower()
        if key in (s.lower(), model):
            return s
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--other", required=True, help="짝 카메라: 모델명(D435 / D435IF) 또는 serial")
    ap.add_argument("--ref", default="D455", help="기준 카메라: 모델명 또는 serial (기본 D455)")
    ap.add_argument("--cols", type=int, default=10, help="체커보드 안쪽 교차점 가로 개수")
    ap.add_argument("--rows", type=int, default=7, help="체커보드 안쪽 교차점 세로 개수")
    ap.add_argument("--square", type=float, default=25.0, help="칸 크기 mm")
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--fps", type=int, default=30)
    args = ap.parse_args()
    W, H = map(int, args.res.lower().split("x"))
    pattern = (args.cols, args.rows)
    objp = board_points(pattern, args.square)
    sc_px = W / 1280.0

    devs = list_devices()
    print("연결된 RealSense:", ", ".join(f"{n} ({s})" for n, s in devs) or "없음")
    s_ref, s_oth = pick(devs, args.ref), pick(devs, args.other)
    if not s_ref or not s_oth or s_ref == s_oth:
        print(f"카메라를 못 찾음: ref={args.ref} -> {s_ref}, other={args.other} -> {s_oth}")
        return
    cams = [RSCamera(s_oth, W, H, args.fps, depth=False), RSCamera(s_ref, W, H, args.fps, depth=False)]
    oth, ref = cams
    print(f"짝: {oth.label}  ->  기준 {ref.label}")
    CALIB_DIR.mkdir(exist_ok=True)
    out_path = CALIB_DIR / f"pair_{ref.serial}_{oth.serial}.json"

    st = dict(auto=True, full=False, msg=("", 0.0), flash=0.0, result=None, live_mm=None, saved=None)
    if out_path.exists():            # 저장된 보정값 → 켜자마자 NOW 검증 가능
        d = json.loads(out_path.read_text(encoding="utf-8"))
        st["saved"] = dict(R=np.array(d["R"], float), T=np.array(d["t_mm"], float).reshape(3), info=d)
        print(f"저장된 보정 불러옴: {out_path.name} ({d.get('date', '')}) → 보드를 보여주면 NOW 오차 표시")
    views, view_px = [], []          # views: (정규화 other, 정규화 ref) / view_px: (픽셀 other, 픽셀 ref) 화면 표시용
    last = {c.serial: dict(seq=None, corners=None, prev=None, t=0.0) for c in cams}
    last_cap = [0.0]
    pool = ThreadPoolExecutor(max_workers=2)
    win = "stereo calib"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_FREERATIO)
    cv2.resizeWindow(win, 1600, 560)
    print(__doc__.split("키:")[1])

    def say(m):
        print(m)
        st["msg"] = (m, time.time())

    def detect(c):
        it = c.get()
        L = last[c.serial]
        if it is None or it["seq"] == L["seq"]:
            return it
        gray = cv2.cvtColor(it["color"], cv2.COLOR_BGR2GRAY)
        L["n"] = L.get("n", 0) + 1
        full = L["corners"] is not None or L["n"] % 4 == 0      # 원본 해상도 재시도는 가끔만 (느림)
        L["prev"], L["corners"] = L["corners"], find_board(gray, pattern, full)
        L["seq"], L["t"] = it["seq"], it["t"]
        return it

    def capture(force=False):
        co, cr = last[oth.serial]["corners"], last[ref.serial]["corners"]
        if co is None or cr is None:
            if force:
                say("board not seen by both cameras")
            return False
        if abs(last[oth.serial]["t"] - last[ref.serial]["t"]) > SYNC_S:
            return False
        if not force:
            for c in cams:
                L = last[c.serial]
                if L["prev"] is None or np.abs(L["corners"] - L["prev"]).max() > STILL_PX * sc_px:
                    return False
            if time.time() - last_cap[0] < COOLDOWN_S:
                return False
            for po, pr in view_px:
                d = 0.5 * (np.linalg.norm(po - co, axis=1).mean() + np.linalg.norm(pr - cr, axis=1).mean())
                if d < DIVERSE_PX * sc_px:
                    return False
        views.append((normalize(oth.intr, co), normalize(ref.intr, cr)))
        view_px.append((co.copy(), cr.copy()))
        last_cap[0] = st["flash"] = time.time()
        st["result"] = None
        say(f"captured {len(views)}/{TARGET_VIEWS}")
        return True

    try:
        while True:
            items = list(pool.map(detect, cams))
            if st["auto"]:
                capture()
            # 계산 후: 지금 보드로 실시간 검증
            st["live_mm"] = None
            r = st["result"]
            chk = r if r is not None else st["saved"]
            co, cr = last[oth.serial]["corners"], last[ref.serial]["corners"]
            if chk is not None and co is not None and cr is not None:
                st["live_mm"] = view_errors(objp, (normalize(oth.intr, co), normalize(ref.intr, cr)),
                                            chk["R"], chk["T"], ref.intr.fx)[1]

            # ---- 화면
            try:
                _, _, ww, wh = cv2.getWindowImageRect(win)
            except cv2.error:
                ww, wh = 1600, 560
            if ww < 200 or wh < 150:
                ww, wh = 1600, 560
            ui = float(np.clip(min(ww / 1600, wh / 700), 0.6, 1.6))
            fs, th = 0.6 * ui, (2 if ui >= 1.1 else 1)
            lh = int(cv2.getTextSize("Ag", FONT, fs, th)[0][1] * 2.0)
            bar_h = lh * 3 + 10
            tw = min(ww // 2, int((wh - bar_h) * W / H))
            th_ = int(tw * H / W)
            canvas = np.full((wh, ww, 3), 18, np.uint8)
            gx, gy = (ww - 2 * tw) // 2, bar_h + (wh - bar_h - th_) // 2
            sc = tw / W
            for i, (c, it) in enumerate(zip(cams, items)):
                x0 = gx + i * tw
                if it is None:
                    put(canvas, f"{c.label}: no frame", (x0 + 10, gy + 30), fs)
                    continue
                tile = cv2.resize(it["color"], (tw, th_), interpolation=cv2.INTER_AREA)
                for vp in view_px:                                  # 찍힌 교차점 분포 (빈 곳 채우기용)
                    for u, v in vp[i][::3]:
                        cv2.circle(tile, (int(u * sc), int(v * sc)), 2, (150, 150, 150), -1)
                cor = last[c.serial]["corners"]
                if cor is not None:
                    cv2.drawChessboardCorners(tile, pattern, (cor * sc).reshape(-1, 1, 2), True)
                    cv2.circle(tile, tuple(int(q) for q in cor[0] * sc), int(lh * 0.5), (0, 255, 255), 2)
                if time.time() - st["flash"] < 0.4:
                    cv2.rectangle(tile, (0, 0), (tw - 1, th_ - 1), (0, 255, 0), 6)
                role = "OTHER" if i == 0 else "REF"
                put(tile, f"{role}: {c.label}  {c.fps_val:4.1f}fps  " + ("board OK" if cor is not None else "no board"),
                    (8, lh), fs, (80, 255, 80) if cor is not None else (180, 180, 180), th)
                cv2.rectangle(tile, (0, 0), (tw - 1, th_ - 1), (90, 90, 90), 1)
                canvas[gy:gy + th_, x0:x0 + tw] = tile

            n = len(views)
            put(canvas, f"views {n}/{TARGET_VIEWS}   auto {'ON' if st['auto'] else 'OFF'}"
                        f"   (yellow circle = first corner: must be the SAME board corner in both views)",
                (10, lh), fs, (80, 255, 80) if n >= TARGET_VIEWS else (230, 230, 230), th)
            if r is not None:
                txt = (f"RESULT  reproj {r['rms_px']:.2f}px   board match {r['err_mm']:.2f}mm   "
                       f"baseline {np.linalg.norm(r['T']):.0f}mm   angle {axis_angle_deg(r['R']):.0f}deg   "
                       f"views {len(r['used'])}/{n}")
                if st["live_mm"] is not None:
                    txt += f"   | NOW {st['live_mm']:.1f}mm"
                put(canvas, txt, (10, 2 * lh), fs, (80, 220, 255), th)
            elif st["saved"] is not None:
                d = st["saved"]["info"]
                txt = (f"SAVED  board match {d.get('board_err_mm', 0):.2f}mm   baseline {d.get('baseline_mm', 0):.0f}mm   "
                       f"angle {d.get('axis_angle_deg', 0):.0f}deg   | NOW " +
                       (f"{st['live_mm']:.1f}mm" if st["live_mm"] is not None else "-- (show board to BOTH cameras)"))
                put(canvas, txt, (10, 2 * lh), fs, (80, 220, 255), th)
            m, t = st["msg"]
            put(canvas, m if m and time.time() - t < 4 else
                "SPACE capture  A auto  U undo  R reset  C calibrate  S save  W world(board on desk)  F full  Q quit",
                (10, 3 * lh), fs * 0.85, (230, 230, 120) if m and time.time() - t < 4 else (170, 170, 170), th)
            cv2.imshow(win, canvas)

            k = cv2.waitKey(1) & 0xFF
            ch = chr(k).lower() if k < 128 else ""
            if ch == " ":
                capture(force=True)
            elif ch == "a":
                st["auto"] = not st["auto"]
                say(f"auto capture {'ON' if st['auto'] else 'OFF'}")
            elif ch == "u" and views:
                views.pop()
                view_px.pop()
                st["result"] = None
                say(f"undo -> {len(views)} views")
            elif ch == "r":
                views.clear()
                view_px.clear()
                st["result"] = None
                say("reset")
            elif ch == "c":
                if len(views) < 5:
                    say("need at least 5 views (20 recommended)")
                else:
                    st["result"] = r = calibrate(objp, views, ref.intr.fx)
                    print(f"\n=== 결과 ({len(r['used'])}/{len(views)} 장 사용)")
                    for j, (epx, emm) in enumerate(r["per_view"]):
                        print(f"  {j + 1:2d}: 재투영 {epx:5.2f}px  보드 일치 {emm:5.2f}mm" +
                              ("" if j in r["used"] else "   <- 제외(오차 큼)"))
                    ang = axis_angle_deg(r["R"])
                    print(f"  재투영 RMS {r['rms_px']:.2f}px, 보드 일치 중앙값 {r['err_mm']:.2f}mm, "
                          f"카메라 간 거리 {np.linalg.norm(r['T']):.0f}mm, 바라보는 방향 차이 {ang:.0f}°")
                    if r["rms_px"] > 1.0:
                        print("  ⚠ 재투영 오차가 1px 넘음 → 보드가 휘었거나 번진 장이 있음. U 로 빼거나 R 후 다시")
                    if ang < 20:
                        print("  ⚠ 두 카메라 방향이 20° 미만으로 비슷 → 삼각측량 깊이 오차가 커짐")
                    say(f"calibrated: reproj {r['rms_px']:.2f}px, board {r['err_mm']:.2f}mm  (S to save)")
            elif ch == "s":
                if r is None:
                    say("press C first")
                else:
                    data = dict(ref=ref.serial, ref_model=ref.model, other=oth.serial, other_model=oth.model,
                                meaning="X_ref = R @ X_other + t  (mm, 각 카메라 color 좌표, xyz_at() 과 같은 기준)",
                                R=r["R"].tolist(), t_mm=r["T"].tolist(), rms_px=round(r["rms_px"], 3),
                                board_err_mm=round(r["err_mm"], 3), n_views=len(r["used"]),
                                baseline_mm=round(float(np.linalg.norm(r["T"])), 1),
                                axis_angle_deg=round(axis_angle_deg(r["R"]), 1),
                                pattern=list(pattern), square_mm=args.square, res=[W, H],
                                date=f"{datetime.now():%Y-%m-%d %H:%M:%S}")
                    out_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
                    np.savez_compressed(CALIB_DIR / f"pair_{ref.serial}_{oth.serial}_views.npz",
                                        other=np.array([v[0] for v in views]), ref=np.array([v[1] for v in views]))
                    say(f"saved {out_path.name}")
            elif ch == "w":
                cr = last[ref.serial]["corners"]
                if cr is None:
                    say("REF camera must see the board (lay it flat on the desk)")
                else:
                    Rb, tb = board_pose(objp, normalize(ref.intr, cr))   # X_ref = Rb X_board + tb
                    flip = np.diag([1.0, -1.0, -1.0])                    # 보드 z(아래) -> 위
                    Rw = flip @ Rb.T
                    tw_ = -Rw @ tb
                    p = CALIB_DIR / f"world_{ref.serial}.json"
                    p.write_text(json.dumps(dict(
                        ref=ref.serial, ref_model=ref.model,
                        meaning="X_world = R @ X_ref + t (mm). 원점 = 보드 첫 교차점, x/y = 보드 가로/세로, z = 위",
                        R=Rw.tolist(), t_mm=tw_.tolist(), date=f"{datetime.now():%Y-%m-%d %H:%M:%S}"),
                        indent=2, ensure_ascii=False), encoding="utf-8")
                    say(f"saved {p.name}  (board {np.linalg.norm(tb):.0f}mm from REF)")
            elif ch == "f":
                st["full"] = not st["full"]
                cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if st["full"] else cv2.WINDOW_NORMAL)
            elif ch == "q" or k == 27:
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        pool.shutdown(wait=False)
        for c in cams:
            c.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
