"""
vision_1213.py — step4_finger_bend_3d_v2.py 를 복사해 고친 것 (2026-12-13, 1213 환자실험용). 원본은 그대로 둔다.
  1213 에서 바뀐 것  (코드 안의 "(1213)" 표시)
    (a) 마커 상태 표시: 손마다 어느 마커가 안 보이는지 화면에 빨간 글자로 (LOST: In-DIP ...), 손이 화면에 없으면 "not visible".
        같은 정보를 모터 프로그램으로 보내는 패킷에 "mk" 로 덧붙임 (0 = 보임, 1 = 잠깐 가려짐, 2 = 안 보임. 뿌리→손끝 순서).
    (b) 두 손 모드(--hands 2 --back-colors red green)에서 손등 마커가 안 보이는 손에는 손가락 마커를 주지 않음
        → 한 손만 보이면 한 손만 잡는다. 예전 방식(화면을 좌우로 나눠 두 손에 나눠 줌)은 --loose-hands.
    (c) 카메라·손 모델·색 샘플·보정값은 "1129 비전모터통합" 폴더의 것을 그대로 불러 쓴다 (이 파일만 새 폴더에 있음).
    (d) 점검용: --test-shot 파일.png --test-sec 초  → 그 시간 뒤 화면을 그림 파일로 남기고 끝냄.
  2026-12-16 에 바뀐 것  (코드 안의 "(1216)" 표시)
    (e) PIP 마커를 다른 색으로 구분 (--pip-colors, 기본 auto): (12/16 병원 배치) 엄지 MCP = 연두, 검지 PIP = 보라, 중지 PIP = 주황.
        세 색의 샘플이 모든 카메라에 있으면 자동으로 켜지고 (color_sample_1216.py 로 찍음), 없으면 예전 방식(검은 띠) 그대로.
        켜지면 손가락 색 마커는 엄지 핑크 2 · 검지 파랑 3 · 중지 노랑 3 개를 찾고, 검은 띠는 보지 않는다. 손 모델 = pip_color.PipHandModel.
    (f) 녹화 폴더를 모터 프로그램이 정해 줄 수 있음 (rec_start 의 "dir") → 참가자 기록 폴더 아래에 같이 저장.
        디스크 남은 공간이 적으면 카메라 원본(1분에 약 1 GB)은 저장하지 않고, 아주 적으면 녹화를 시작하지 않는다.

step4_finger_bend_3d_v2.py — step4_finger_bend_3d.py 의 시험판 (2026-12-02). 원본은 그대로 둔다.
  v2 에서 바뀐 것
    (1) --back-colors red green : 손마다 손등 마커 색을 다르게 → 손등 마커가 손 이름표가 됨.
        그 색의 마커는 무조건 그 손. 손가락 마커는 손등 마커에서 REACH_MM 밖이면 그 손으로 안 보냄.
        손을 놓쳤다 다시 잡을 때도 좌우 반반 나누기 대신 손등 마커 위치로 시작.
    (2)(3) 손가락 마커 순서: common_hand_geom_v2 (해부학 조건 + 꼬인 순서에서 빠져나오기)
    화면의 손별 3D 칸 제목에 순서를 바로잡은 횟수 (reorder In2 ...) 표시. bend.csv 에도 손가락별 누적 횟수 열 추가.

step4_finger_bend_3d.py — 양손 엄지·검지·중지 마커의 3D 좌표와 관절 굽힘각을 실시간으로 계산하고 보여줌.

필요한 것 (step1~3 에서 만든 것)
  color_select/samples_<serial>.npz : 색 샘플 (step1)  → 마커 검출 범위
  calib/pair_<D455>_<D435>.json, calib/pair_<D455>_<D435IF>.json : 카메라 쌍 보정 (step3)
  (선택) calib/world_<D455>.json : 책상 기준 좌표계 (step3 의 W 키) → 3D 화면/CSV 가 책상 기준(z 위)

손 구성 (calib 파일에서 자동): 손 1 = D435 + D455, 손 2 = D435IF + D455 (D455 는 양손을 다 봄)
  손 하나당 마커: 엄지 핑크 3 (MCP, IP, 손끝), 검지 파랑 4 (MCP, PIP, DIP, 손끝), 중지 노랑 4 (같음)

계산 순서 (매 프레임)
  1) 카메라마다 step2 와 같은 방법으로 동그란 마커만 추적 (가장 안정적인 것만 정해진 개수)
  2) 마커 중심 픽셀 하나만 depth 에서 찾아 3D (빠름) → 보정값으로 전부 D455 좌표로
     depth 는 848x480 (D455 는 1280x720 이면 52cm 보다 가까운 건 depth 가 안 나옴 → 손이 안 잡힘)
  3) D455 가 본 마커는 위치로 손 1 / 손 2 에 나눔
  4) 같은 마커를 두 카메라가 다 보면 삼각측량(가장 정확), 하나만 보면 그 depth (+ 마커 반지름 보정)
  5) 같은 색 마커를 손끝 → 뿌리 순서로 정렬 (직전 프레임과 이어지게)
  6) 관절 굽힘각 = 앞 마디와 뒤 마디 방향 사이 각 (0° = 쭉 폄)
     MCP 각도는 손등 기준점이 있어야 나옴 (--back-color, 손등에 감은 테이프 색). 없으면 PIP/DIP/IP 만.

화면
  위   : 카메라 화면 + 찾은 마커 + 손가락 뼈대(3D 결과를 다시 화면에 그린 것 → 맞게 잡혔는지 확인)
         하늘색 다각형 = 작업 영역 (step2 에서 W 키로 그림, workspace.json). 그 밖은 어둡게, 마커도 안 찾음
  아래 : 손마다
         왼쪽 '3D'   : 실제 마커 위치로 그린 손가락 (마우스 드래그로 돌려보기, 더블클릭 = 처음 방향)
         오른쪽 '옆모습': 손가락마다 실제 마디 길이와 굽힘각으로 옆에서 본 모양 + 관절 각도 + 굽힘 정도(%)
                       회색 점선 = 편 상태

기준 자세 (선택, 손마다 따로 저장 안 하고 한 번에 전부)
  O : 손을 쭉 편 상태로 2초 → 그때 각도를 0° 로 (마커가 관절 중심이 아니라 손등에 있어서 생기는 차이 제거)
  K : 주먹을 최대로 쥔 상태로 2초 → 굽힘 정도 % = (지금 - 편 상태) / (주먹 - 편 상태)
  X : 기준 자세 지우기.  results/bend_rom.json 에 저장되고 다음 실행 때 자동으로 읽음

저장 (results/)
  R : 녹화 시작/정지 → rec_<시간>/bend.csv (프레임마다 모든 마커 3D, 출처, 관절 각도) + screen.mp4

실행:
    conda activate rs_env
    python step4_finger_bend_3d.py
    python step4_finger_bend_3d.py --back-color green        # 손등 테이프 색 (step1 에서 샘플 찍은 색)
    python step4_finger_bend_3d.py --hand-names L R           # 손 이름 (손 1 = D435 쪽, 손 2 = D435IF 쪽)

키:
    O 편 손 기록   K 주먹 기록   X 기준 지우기   R 녹화   T 마커 번호 다시 정하기   V 카메라 보기(dim/raw)
    SPACE 정지   F 전체화면   Q/ESC 종료      마우스: 3D 화면 드래그 = 회전, 더블클릭 = 처음 방향
"""

import argparse
import csv
import json
import math
import shutil
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import sys
from pathlib import Path

OLD_DIR = Path(__file__).resolve().parent.parent / "1129 비전모터통합"      # (1213) 카메라·손 모델·보정값은 원래 폴더 것
sys.path.insert(0, str(OLD_DIR))

import numpy as np
import pyrealsense2 as rs

import pip_markers                               # (1216) 마커 색 목록에 주황·연두·청보라를 덧붙임 (카메라 자식 프로세스에도). step1/step2 보다 먼저
from common_camera import FONT, HERE, RSCamera, cv2, list_devices, make_mask
from common_camera_proc import ProcCamera
from common_hand_geom_v2 import FINGERS, HINGE_FINGERS, HandModel, cross3, finite, fuse, side_profile, triangulate, unit
from step1_color_sample import DATA_DIR, DRAW
from pip_color import PipHandModel              # (1216) thumb_gate.GatedHandModel(12-13, 엄지 순서 문턱) + PIP 색 규칙. pip_on = False 면 예전과 같음
from step2_marker_check import (MARKER_KEYS, analyze, colorize, draw_workspace, grid_layout, load_ranges, load_workspace,
                                put, shape_metrics, shape_ok, workspace_mask)
from step3_stereo_calib import CALIB_DIR, pick
from vision_link import CommandListener, VisionSender, _clean

RESULT_DIR = HERE / "results"
ROM_PATH = RESULT_DIR / "bend_rom.json"
REC_FPS = 15
FRAMES_MIN_GB = 20.0      # (1216) 디스크 남은 공간이 이보다 적으면 녹화할 때 카메라 원본(1분에 약 1 GB)은 저장하지 않음
REC_MIN_MB = 300.0        # (1216) 이보다 적으면 녹화를 시작하지 않음
RENDER_FPS = 8            # 화면 그리기 최대 횟수/초 (각도 계산·CSV 는 카메라 프레임마다). --render-fps 로 바꿈.
#                           2026-12-05 측정: 화면을 그리는 동안 각도 계산 스레드가 밀린다 (같은 파이썬 프로세스).
#                           15 → 각도 32회/초·지연 66 ms,  8 → 44회/초·40 ms,  5 → 57회/초·36 ms,  1 → 69회/초·31 ms
SPARE = 0                 # 2D 후보 여유 개수 (색마다). 0 = 마커 개수 그대로 (배경 가짜 점은 손 영역 제한으로 막음)
ROM_SEC = 2.0
ANGLE_DEF = "signed-knuckle-axis-v2"   # 각도 정의 버전 (바뀌면 옛 O/K 기준은 자동으로 안 씀)
def put1(img, text, org, scale=0.5, color=(255, 255, 255), thick=1):
    """테두리 없는 글자 (어두운 바탕의 3D·옆모습 칸용). put() 은 테두리 때문에 글자 하나에 putText 5번 → 화면 한 장에 350번 가까이 불려
    그리기가 느렸고, 그리는 동안 각도 계산 스레드가 밀렸다 (2026-12-05 측정: 그리기 한 번 68 ms)."""
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)


FINGER_SHORT = dict(thumb="Th", index="In", middle="Mi")


class VisionSender2(VisionSender):
    """(1213) 패킷에 마커 상태 "mk" 를 덧붙인다. 예전 수신 쪽은 모르는 키를 읽지 않으므로 그대로 동작한다."""

    def send(self, t, hands, rec="", rec_dir="", mk=None):
        self.seq += 1
        out = {}
        for hn, fs in hands.items():
            out[hn] = {fk: dict(deg=[_clean(a) for a in d["deg"]], rel=[_clean(a) for a in d["rel"]],
                                est=[int(bool(e)) for e in d["est"]], curl=_clean(d.get("curl")))
                       for fk, d in fs.items()}
        pkt = dict(t=round(t, 4), seq=self.seq, rec=rec, rec_dir=rec_dir, hands=out)
        if mk is not None:
            pkt["mk"] = mk
        try:
            self.sock.sendto(json.dumps(pkt).encode("utf-8"), self.addr)
        except OSError:
            pass

MARK_LAB = {f["color"]: [j[0] for j in f["joints"]] + ["T"] for f in FINGERS}      # 색 → 마커 이름 첫 글자 (뿌리→손끝)
BG = (24, 24, 24)


def point_names(f):
    """마커 이름 (손끝→뿌리 순서, HandModel.pts 와 같은 순서): 예) 검지 TIP, DIP, PIP, MCP"""
    return (f["joints"] + ["TIP"])[::-1]


# --------------------------------------------------------------------------- 보정값
def load_pairs(ref_serial):
    out = []
    for p in sorted(CALIB_DIR.glob(f"pair_{ref_serial}_*.json")):
        d = json.loads(p.read_text(encoding="utf-8"))
        out.append(dict(serial=d["other"], model=d.get("other_model", "").replace("RealSense ", "").strip(),
                        R=np.array(d["R"], float), t=np.array(d["t_mm"], float).reshape(3), file=p.name,
                        err=d.get("board_err_mm"), date=d.get("date", "")))
    out.sort(key=lambda x: x["model"])       # D435 → D435IF 순서 (손 1, 손 2)
    return out


def load_world(ref_serial):
    p = CALIB_DIR / f"world_{ref_serial}.json"
    if not p.is_file():
        return None
    d = json.loads(p.read_text(encoding="utf-8"))
    return np.array(d["R"], float), np.array(d["t_mm"], float).reshape(3)


# --------------------------------------------------------------------------- 손등 테이프
def detect_band(cam, it, rng, nmax, min_area):
    """손등 테이프: 그 색의 큰 덩어리 nmax 개. 3D = 덩어리 안 여러 점의 depth 중앙값 (표면)."""
    m = make_mask(it["hsv"], rng)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, cs, cents = cv2.connectedComponentsWithStats(m)
    H, W = m.shape
    idx = [i for i in range(1, n) if min_area <= cs[i, 4] <= 0.15 * W * H]
    idx.sort(key=lambda i: -cs[i, 4])
    out, acc = [], np.zeros_like(m)
    for i in idx[:nmax]:
        x, y, w, h = cs[i, :4]
        sel = lab[y:y + h, x:x + w] == i
        acc[y:y + h, x:x + w][sel] = 255
        ys, xs = np.nonzero(sel)
        pick_ = np.linspace(0, len(xs) - 1, min(25, len(xs))).astype(int)
        P = [cam.xyz_at(x + xs[j], y + ys[j], it["depth"]) for j in pick_] if it.get("depth") is not None else []
        P = [p for p in P if p is not None]
        out.append(dict(x=float(cents[i][0]), y=float(cents[i][1]), area=int(cs[i, 4]),
                        xyz=np.median(np.array(P), axis=0) if len(P) >= 3 else None))
    return out, acc


def detect_white(cam, it, rois, res, smax, vmin, dmin, dmax):
    """손등 흰 동그라미: 손 근처(rois)에서만 찾음 (벽 등 다른 흰 것 무시).
    흰색 = 밝고(V>=vmin) 채도 낮음(S<=smax). 색 마커 위의 반사광은 빼고, 동그란 것 중 가장 큰 것.
    rois: [(손 번호, x0, y0, x1, y1)] 원본 픽셀.  반환 ([dict(x, y, area, xyz, hand)], 표시용 마스크)"""
    hsv = it["hsv"]
    H, W = hsv.shape[:2]
    out, acc = [], np.zeros((H, W), np.uint8)
    k3 = np.ones((3, 3), np.uint8)
    for hi, x0, y0, x1, y1 in rois:
        x0, y0, x1, y1 = max(0, int(x0)), max(0, int(y0)), min(W, int(x1)), min(H, int(y1))
        if x1 - x0 < 10 or y1 - y0 < 10:
            continue
        sub = hsv[y0:y1, x0:x1]
        m = ((sub[..., 1] <= smax) & (sub[..., 2] >= vmin)).astype(np.uint8) * 255
        for r in res.values():                                # 색 마커와 그 주변(반사광) 제외
            m[cv2.dilate(r["all"][y0:y1, x0:x1], k3, iterations=3) > 0] = 0
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
        n, lab, cs, cents = cv2.connectedComponentsWithStats(m)
        best = None
        for i in range(1, n):
            bx, by, bw, bh = cs[i, :4]
            if max(bw, bh) < dmin or max(bw, bh) > dmax:   # 너무 작거나 (점) 너무 큼 (벽, 창문)
                continue
            if not shape_ok(shape_metrics(lab[by:by + bh, bx:bx + bw], i), 0.6):
                continue
            if best is None or cs[i, 4] > cs[best, 4]:
                best = i
        if best is None:
            continue
        bx, by, bw, bh = cs[best, :4]
        sel = lab[by:by + bh, bx:bx + bw] == best
        acc[y0 + by:y0 + by + bh, x0 + bx:x0 + bx + bw][sel] = 255
        ys, xs = np.nonzero(sel)
        pk = np.linspace(0, len(xs) - 1, min(15, len(xs))).astype(int)
        P = [cam.xyz_at(x0 + bx + xs[j], y0 + by + ys[j], it["depth"]) for j in pk] if it.get("depth") is not None else []
        P = [q for q in P if q is not None]
        out.append(dict(x=float(x0 + cents[best][0]), y=float(y0 + cents[best][1]), area=int(cs[best, 4]),
                        xyz=np.median(np.array(P), axis=0) if len(P) >= 3 else None, hand=hi))
    return out, acc


# --------------------------------------------------------------------------- 3D 화면
class View3D:
    """손 하나의 3D 보기 (드래그 회전). 표시 좌표계에서 up 벡터와 처음 바라보는 방향."""

    def __init__(self, up, fwd):
        self.up = unit(np.asarray(up, float))
        f = np.asarray(fwd, float)
        f = f - self.up * np.dot(f, self.up)
        self.f0 = unit(f) if np.linalg.norm(f) > 1e-6 else unit(cross3(self.up, [1.0, 0, 0]))
        self.reset()
        self.c = None

    def reset(self):
        self.yaw, self.pitch = 0.0, math.radians(25)

    def basis(self):
        r0 = cross3(self.f0, self.up)
        f = math.cos(self.yaw) * self.f0 + math.sin(self.yaw) * r0
        dv = unit(math.cos(self.pitch) * f - math.sin(self.pitch) * self.up)    # 바라보는 방향 (위에서 내려봄)
        rx = unit(cross3(dv, self.up))
        uy = cross3(rx, dv)
        return rx, uy


# --------------------------------------------------------------------------- 메인
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", default="213622301272", help="기준 카메라 (모델 또는 serial). (12/16) D455 가 두 대 연결될 수 있어서 기본값을 serial 로: 보정 파일(pair_213622301272_*)의 기준 카메라")
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--depth-res", default="848x480",
                    help="depth 해상도. D455 는 해상도가 클수록 가까운 거리를 못 잼 (1280x720 이면 약 52cm 이내 측정 불가). "
                         "손이 D455 에 더 가까우면 640x360")
    ap.add_argument("--data-dir", default=str(pip_markers.default_data_dir()),
                    help="색 샘플 폴더. 기본: 이 폴더의 color_select (새 PIP 색까지 찍은 것)가 있으면 그것, 없으면 1129 폴더의 것")
    ap.add_argument("--pip-colors", choices=["auto", "on", "off"], default="auto",
                    help="(1216) PIP 마커를 다른 색으로 구분: 엄지 MCP 연두 · 검지 PIP 보라 · 중지 PIP 주황. "
                         "auto = 세 색 샘플이 모든 카메라에 있으면 켬, off = 예전 방식(한 손가락 한 색 + 검은 띠)")
    ap.add_argument("--back-color", default="",
                    help="손등 기준 마커 색 (red/green/purple: step1 에서 샘플 찍은 색). 손가락 마커처럼 동그란 마커 1개로 "
                         "추적·삼각측량. 없으면 MCP 각도 없음.  white = 흰 동그라미 찾기 (흰 소매·책상에 잘 속음, 비추천)")
    ap.add_argument("--back-colors", nargs="*", default=None,
                    help="(v2) 손마다 다른 손등 마커 색, 손 순서대로. 예) --hands 2 --back-colors red green. "
                         "주면 --back-color 는 무시. 색마다 step1 샘플이 있어야 함")
    ap.add_argument("--reach", type=float, default=200.0,
                    help="(v2) 손등 마커에서 이보다 먼(mm) 손가락 마커는 그 손으로 안 보냄 (손끝까지 약 150~180mm)")
    ap.add_argument("--back-tape", action="store_true", help="--back-color 가 동그란 마커가 아니라 큰 테이프일 때")
    ap.add_argument("--white-s", type=int, default=60, help="white: 채도 최대값 (높이면 덜 하얀 것도)")
    ap.add_argument("--white-v", type=int, default=170, help="white: 밝기 최소값 (어두우면 낮추기)")
    ap.add_argument("--hand-names", nargs="*", default=None, help="손 이름 (손 1 = 첫 calib 쌍(D435) 쪽)")
    ap.add_argument("--pairs", nargs="*", default=None,
                    help="쓸 카메라만 (기준 D455 와 함께): 예) --pairs D435 → D455+D435 두 대. 기본 = 보정된 카메라 전부")
    ap.add_argument("--hands", type=int, default=1, help="보이는 손 개수. 모든 카메라가 모든 손을 같이 봄 (기본 1)")
    ap.add_argument("--loose-hands", action="store_true",
                    help="(1213) 두 손 모드에서 손등 마커가 안 보이는 손에도 손가락 마커를 나눠 줌 (예전 방식)")
    ap.add_argument("--test-shot", default="", help="(1213, 점검용) --test-sec 초 뒤 화면을 이 파일로 저장하고 끝냄")
    ap.add_argument("--test-sec", type=float, default=12.0, help="(1213, 점검용)")
    ap.add_argument("--max-dist", type=float, default=800.0,
                    help="D455 에서 이보다 먼(mm) 3D 점은 버림 (벽·창문 등 배경 오검출 제거)")
    ap.add_argument("--circ", type=float, default=0.65, help="원형도 최소값 (D435 등)")
    ap.add_argument("--circ-ref", type=float, default=0.45,
                    help="기준 카메라(D455) 원형도 최소값: 위에서 작게 보이고 장갑·장치에 일부 가려져 덜 동그람 (2026-11-27 녹화: 진짜 마커가 0.2~0.4 로 버려짐)")
    ap.add_argument("--px-range", type=float, nargs=2, default=[6, 80])
    ap.add_argument("--stable", type=int, default=4)
    ap.add_argument("--hold", type=int, default=6, help="2D 추적: 놓쳐도 유지할 프레임")
    ap.add_argument("--hold3d", type=int, default=8, help="3D: 마커가 안 보이면 이 프레임까지 hold, 그 뒤는 est(추정). 어느 쪽이든 화면에서 안 사라짐")
    ap.add_argument("--no-link", action="store_true",
                    help="모터 프로그램과 연결 안 함 (기본: 굽힘각을 UDP 로 보내고, 모터 쪽 '기록 시작/정지' 로 녹화도 같이 됨)")
    ap.add_argument("--no-frames", action="store_true",
                    help="녹화할 때 카메라 원본(컬러 영상 + depth)은 저장 안 함 (기본: 저장. 학습용 데이터. 1분에 약 1GB)")
    ap.add_argument("--depth-every", type=int, default=1, help="depth 는 N 프레임마다 하나만 저장 (기본 1 = 전부)")
    ap.add_argument("--threads", action="store_true",
                    help="카메라 분석을 별도 프로세스가 아니라 이 프로그램 안의 스레드로 (예전 방식, 느림. 문제 확인용)")
    ap.add_argument("--timing", action="store_true", help="단계별 처리 시간을 5초마다 results/timing.txt 에 적음 (카메라 분석 / 전달 / 기다림 / 3D 계산)")
    ap.add_argument("--render-fps", type=float, default=RENDER_FPS, help="화면 그리기 횟수/초 (기본 8). 낮출수록 각도 계산이 빨라지고 지연이 줄어듦 (제어 실험 때는 5 이하 권장)")
    ap.add_argument("--band", nargs="*", default=None, metavar="HAND",
                    help="(2026-12-05) PIP 마커에 두른 검은 띠를 찾아, 띠가 보인 마커는 PIP 칸에만 넣음 (O 등록 뒤, 검지·중지). "
                         "띠가 있는 손 이름을 적음: --band H1.  이름 없이 --band 만 쓰면 모든 손")
    ap.add_argument("--band-check", nargs="*", default=None, metavar="HAND",
                    help="검은 띠를 찾아 세기만 함 (순서에는 안 씀): 띠가 보인 마커가 PIP 칸에 들어간 비율로 지금 순서가 맞는지 확인")
    ap.add_argument("--fit", action="store_true",
                    help="뼈대 피팅(hand_fit.py, 2026-12-03 시험판): 등록한 손 뼈대를 모든 카메라 검출에 직접 맞춰 각도를 냄. 실제 카메라로는 아직 안 돌려 봄")
    ap.add_argument("--no-lock", action="store_true",
                    help="O(편 손)에서 마커 순서·치수를 등록해 잠그는 기능을 끔 (2026-12-03 추가 기능. 끄면 12-02 v2 와 같음)")
    ap.add_argument("--no-thumb-gate", action="store_true",
                    help="엄지 순서 문턱(thumb_gate.py) 끄기 = 12-13 이전처럼 띠 점수가 보이는 프레임에 바로 순서를 바꿈")
    ap.add_argument("--smooth", type=float, default=0.4, help="3D 떨림 줄이기 (1=끔, 작을수록 부드럽고 늦음)")
    args = ap.parse_args()
    W, H = map(int, args.res.lower().split("x"))
    DW, DH = map(int, args.depth_res.lower().split("x"))
    # OpenCV 내부 스레드 수 제한: 기본값(코어 수만큼)이면 카메라 3대가 동시에 돌 때 대기 스레드가 코어 4개를 헛돌림 (실측 6.5 → 3.5 코어)
    cv2.setNumThreads(2)
    finger_colors = [f["color"] for f in FINGERS]
    back_cols = None                                     # (v2) 손마다 손등 마커 색 (None = 예전처럼 한 색)
    if args.back_colors:
        if len(args.back_colors) != args.hands or len(set(args.back_colors)) != len(args.back_colors):
            print(f"--back-colors 는 손 수({args.hands})만큼, 서로 다른 색으로: {args.back_colors}")
            return
        bad = [c_ for c_ in args.back_colors if c_ in finger_colors or c_ == "white"]
        if bad:
            print(f"--back-colors {bad} 는 손가락 마커 색(또는 white) → 다른 색으로")
            return
        if args.back_tape:
            print("--back-colors 는 동그란 마커만 됨 (--back-tape 와 같이 못 씀)")
            return
        back_cols = list(args.back_colors)
        args.back_color = back_cols[0]                   # 예전 코드 경로(색 확인 등)용
    if args.back_color and args.back_color in finger_colors:
        print(f"--back-color {args.back_color} 는 손가락 마커 색과 같음 → 다른 색으로")
        return

    # ---- 카메라 / 보정
    devs = list_devices()
    print("연결된 RealSense:", ", ".join(f"{n} ({s})" for n, s in devs) or "없음")
    s_ref = pick(devs, args.ref)
    if not s_ref:
        print(f"기준 카메라 {args.ref} 없음")
        return
    pairs = load_pairs(s_ref)
    if args.pairs:
        want = [w.lower() for w in args.pairs]
        pairs = [p for p in pairs if p["model"].lower() in want or p["serial"] in want]
    if not pairs:
        print(f"calib/pair_{s_ref}_*.json 이 없음 → step3_stereo_calib.py 먼저")
        return
    connected = {s for _, s in devs}
    world = load_world(s_ref)
    # 모든 카메라(기준 + 보정된 카메라)가 모든 손을 같이 봄 → 한 카메라에서 가려져도 나머지로 삼각측량
    pose = {s_ref: (np.eye(3), np.zeros(3))}
    for p in pairs:
        if p["serial"] in connected:
            pose[p["serial"]] = (p["R"], p["t"])
            print(f"  카메라 {p['model']} ({p['serial']}) -> 기준  [{p['file']}, 보드 오차 {p['err']}mm, {p['date']}]")
        else:
            print(f"  ⚠ {p['model']} ({p['serial']}) 보정은 있는데 연결 안 됨")
    names = args.hand_names or [f"H{i + 1}" for i in range(args.hands)]
    hands = [dict(name=names[i] if i < len(names) else f"H{i + 1}", side=None) for i in range(args.hands)]
    serials = [s_ref] + [s for s in pose if s != s_ref]

    # ---- 색 범위 / 개수 (카메라마다)
    ranges = {}
    for s in serials:
        _, res = load_ranges(args.data_dir, s, True)
        ranges[s] = res[0] if res else {}
        miss = [k for k in finger_colors + (back_cols if back_cols else ([args.back_color] if args.back_color not in ("", "white") else []))
                if k not in ranges[s]]
        if miss:
            print(f"  ⚠ {s}: 샘플 없는 색 {miss} → step1 에서 이 카메라로 찍기")
    # (1216) PIP 색: 세 색의 샘플이 모든 카메라에 있어야 켠다 (한 카메라에만 있으면 그 마커는 삼각측량이 안 됨)
    pip_of = dict(pip_markers.PIP_COLOR)                  # 손가락 → PIP 마커 색
    pip_cols = [pip_of[f["key"]] for f in FINGERS if f["key"] in pip_of]
    pip_miss = {s: [k for k in pip_cols if k not in ranges[s]] for s in serials}
    pip_use = args.pip_colors == "on" or (args.pip_colors == "auto" and not any(pip_miss.values()))
    if pip_use and any(all(k in pip_miss[s] for s in serials) for k in pip_cols):
        print("PIP 색(주황·연두·청보라) 샘플이 없는 색이 있음 → color_sample_1216.py (run_color_sample.bat) 로 먼저 찍기:",
              {s: v for s, v in pip_miss.items() if v})
        return
    if pip_use:
        print("PIP 색 구분 켬: " + ", ".join(f"{pip_markers.PIP_NAME[f['key']]} = {pip_of[f['key']]}" for f in FINGERS if f["key"] in pip_of)
              + "   (손가락 색 마커: " + " · ".join(f"{FINGER_SHORT[f['key']]} {f['n'] - (1 if f['key'] in pip_of else 0)}" for f in FINGERS) + " 개, "
              + ("검은 띠는 색 마커가 없는 손가락에서만 봄)" if pip_markers.BAND_PLAIN and any(f["key"] not in pip_of for f in FINGERS) else "검은 띠는 안 봄)"))
        for txt in pip_markers.merge_unused(ranges, args.data_dir, serials, pip_cols):
            print("  색 합침 (카메라에 같은 색으로 찍힘):", txt)
        for txt in pip_markers.tighten(ranges, args.data_dir, serials):
            print("  범위 조임 (책상·살색과 구분):", txt)
        for s, v in pip_miss.items():
            if v:
                print(f"  ⚠ {s}: PIP 색 샘플 없음 {v} → 이 카메라는 그 마커를 못 봄")
    else:
        why = "--pip-colors off" if args.pip_colors == "off" else f"샘플이 없는 카메라가 있음 { {s: v for s, v in pip_miss.items() if v} }"
        print(f"PIP 색 구분 끔 ({why}) → 예전 방식: 한 손가락 한 색" + ("" if args.pip_colors == "off" else "  [새 마커를 붙였다면 run_color_sample.bat 로 세 색을 찍기]"))
        pip_cols = []
    back_marker = bool(args.back_color) and args.back_color in MARKER_KEYS and not args.back_tape
    all_backs = back_cols if back_cols else ([args.back_color] if back_marker else [])
    on = {k: k in finger_colors or k in pip_cols or (back_marker and k in all_backs) for k in MARKER_KEYS}
    per_hand = {f["color"]: f["n"] - (1 if (pip_use and f["key"] in pip_of) else 0) for f in FINGERS}
    per_hand.update({k: 1 for k in pip_cols})             # PIP 색 마커는 손 하나에 하나씩
    if back_marker:
        per_hand[args.back_color] = 1                     # 손 하나에 손등 마커 1개
    # 2D 에서 색마다 고르는 개수 = 손 마커 수 그대로. 배경의 꾸준한 가짜 점이 진짜 마커 자리를 뺏지 않게,
    # 손을 추적 중이면 손 주변 영역(roi) 안의 덩어리만 후보로 봄
    expect = {s: {k: (per_hand.get(k, 0) * len(hands) + SPARE if per_hand.get(k, 0) else 0)
                  for k in MARKER_KEYS} for s in serials}
    if back_cols:                                         # (v2) 손등 색은 손마다 하나씩 → 화면마다 그 색 1개
        for s in serials:
            for k in back_cols:
                expect[s][k] = 1 + SPARE
    back_owner = {c_: i for i, c_ in enumerate(back_cols)} if back_cols else {}     # 손등 색 → 손 번호
    strict_back = bool(back_cols) and len(back_cols) > 1 and not args.loose_hands  # (1213) 손등 마커가 보이는 손만 잡음
    band_plain = pip_use and pip_markers.BAND_PLAIN and any(f["key"] not in pip_of for f in FINGERS)    # (1216) 색 마커가 없는 손가락은 검은 띠로
    band_use = (args.band is not None or args.band_check is not None) and (not pip_use or band_plain)   # 검은 띠(PIP 표시) 찾기. PIP 색만 쓰면 안 봄
    band_hands = (args.band if args.band is not None else args.band_check) or [h["name"] for h in hands] if band_use else []
    cfg = {s: dict(filter=True, circ=args.circ_ref if s == s_ref else args.circ, px=args.px_range, size=0, max_depth=0, stable=args.stable,
                   hold=args.hold, xyz=True, expect=expect[s], band=band_use, band_skip=tuple(all_backs)) for s in serials}
    if args.band_check is not None and not pip_use:
        import common_hand_geom_v2 as _G
        _G.BAND_ENFORCE = False
        print("검은 띠(PIP 표시): 세기만 함 (--band-check). 순서 정하는 데는 안 씀")
    elif band_use:
        print("검은 띠(PIP 표시) 켬 (--band): 띠가 보인 마커는 PIP 칸에만 (O 로 등록한 "
              + ("·".join({"thumb": "엄지", "index": "검지", "middle": "중지"}[f["key"]] for f in FINGERS if f["key"] not in pip_of) + " — 나머지는 색 마커" if pip_use else "검지·중지") + ")")
    # 작업 영역 (step2 에서 W 키로 그린 다각형, workspace.json): 그 안에서만 마커를 찾음
    ws_pts = {s: v for s, v in load_workspace((W, H)).items() if s in serials}
    for s in serials:
        cfg[s]["ws"] = workspace_mask(ws_pts.get(s), (W, H))
        print(f"  작업 영역 {s}: " + (f"{len(ws_pts[s])}점 다각형 안에서만 마커 검출" if cfg[s]["ws"] is not None
                                  else "없음 (화면 전체) → step2_marker_check.py 에서 W 키로 그리기"))
    band_min = 150 * (W / 1280.0) ** 2
    tracks = {s: {} for s in serials}
    rois = {s: [] for s in serials}         # 카메라별 손 영역 (메인 스레드가 손 모델로 갱신)

    def process(c, it):
        """카메라 스레드 안에서 매 프레임: 마커 추적 + (손등 테이프). 화면 그리기와 동시에 돌아서 빠름."""
        res = analyze(c, it, ranges[c.serial], on, cfg[c.serial], tracks[c.serial])
        band, bmask = [], None
        if args.back_color == "white":
            band, bmask = detect_white(c, it, list(rois[c.serial]), res, args.white_s, args.white_v,
                                       max(4, args.px_range[0]), 2 * args.px_range[1])
        elif args.back_tape and args.back_color in ranges[c.serial]:
            band, bmask = detect_band(c, it, ranges[c.serial][args.back_color],
                                      len(hands), band_min)
        return dict(res=res, band=band, bmask=bmask)

    # 카메라마다 프로세스 하나 (수신 + 마커 분석). 흰 동그라미/테이프 모드는 예전처럼 스레드로.
    use_proc = not args.threads and args.back_color != "white" and not args.back_tape
    cams = []
    if use_proc:
        for s in serials:
            cams.append(ProcCamera(s, W, H, args.fps, (DW, DH),
                                   dict(ranges=ranges[s], on=on, cfg=cfg[s], ws_pts=ws_pts.get(s))))
        try:
            for c in cams:
                c.wait_open()
                print("열림:", c.label, "(별도 프로세스)")
        except RuntimeError as e:
            print("카메라 열기 실패:", e)
            for c in cams:
                c.stop()
            return
    else:
        for s in serials:
            cams.append(RSCamera(s, W, H, args.fps, processor=process, depth="raw", depth_wh=(DW, DH)))
            print("열림:", cams[-1].label)
    tag = {c.serial: ("ref" if c.serial == s_ref else c.model.replace("RealSense ", "")) for c in cams}
    print("좌표계:", "책상 기준 (world, z 위)" if world else "D455 카메라 기준 (x 오른쪽, y 아래, z 앞)")

    # ---- 표시 좌표계
    if world:
        Rw, tw_ = world
        to_disp = lambda X: Rw @ X + tw_
        up, fwd = np.array([0, 0, 1.0]), Rw @ np.array([0, 0, 1.0])
    else:
        to_disp = lambda X: X
        up, fwd = np.array([0, -1.0, 0]), np.array([0, 0, 1.0])
    models = [PipHandModel(h["name"], smooth=args.smooth, hold=args.hold3d) for h in hands]
    for m_ in models:
        m_.gate_on = not args.no_thumb_gate and not (pip_use and "thumb" in pip_of and pip_markers.PIN_ROLE.get("thumb") == "root")
        # ↑ 엄지 뿌리 마커를 색으로 알 때는 문턱(검은 띠 점수가 흔들려서 넣은 것)이 필요 없다: 연두 점 = MCP 를 바로 적용
        m_.pip_on = pip_use                                # (1216) PIP 색 규칙
    for h, m_ in zip(hands, models):
        m_.band_on = pip_use or h["name"] in band_hands     # 띠가 있는 장갑을 낀 손만 (PIP 색을 쓰면 그 색 점이 '띠' 역할)
    if band_use:
        print("  띠가 있는 손:", ", ".join(band_hands))
    fitter = None
    if args.fit and pip_use:
        print("--fit 는 PIP 색 구분과 같이 못 씀 → 끔")
    elif args.fit:
        if back_cols and len(back_cols) == len(hands):
            import hand_fit
            fitter = hand_fit.MultiFit([h["name"] for h in hands], back_cols)
            print("뼈대 피팅 켬 (--fit): O 로 등록한 뒤부터 적용")
        elif back_marker and len(hands) == 1:
            import hand_fit
            fitter = hand_fit.MultiFit([hands[0]["name"]], [args.back_color])
            print("뼈대 피팅 켬 (--fit): O 로 등록한 뒤부터 적용")
        else:
            print("--fit 는 손등 마커가 있어야 함 (한 손: --back-color red, 두 손: --back-colors red green) → 끔")
    views = [View3D(up, fwd) for _ in hands]
    last_center = [(None, 0.0) for _ in hands]

    # ---- 기준 자세
    rom = {}
    if ROM_PATH.is_file():
        try:
            rom = json.loads(ROM_PATH.read_text(encoding="utf-8"))
            if rom.get("_angle_def") != ANGLE_DEF:            # 각도 정의가 바뀐 뒤의 옛 기준 → 안 씀 (O/K 다시)
                old = ROM_PATH.with_name(f"bend_rom_old_{datetime.now():%Y%m%d_%H%M%S}.json")
                ROM_PATH.rename(old)
                print(f"⚠ 옛 각도 정의로 찍은 기준 자세라 안 씀 → {old.name} 로 옮김. O(편 손) / K(주먹) 다시 찍기")
                rom = {}
            else:
                print(f"기준 자세 불러옴: {ROM_PATH.name} ({', '.join(k for k in rom if not k.startswith('_'))})")
        except Exception as e:
            print("bend_rom.json 읽기 실패:", e)
    cap = None          # dict(kind, t0, buf)

    st = dict(view="dim", frozen=False, full=False, msg=("", 0.0), t_render=0.0, n_upd=0, t_upd=time.time(), upd_hz=0.0)
    data, seen = {}, {}
    rec = None
    win = "finger bend 3d"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_FREERATIO)
    cv2.resizeWindow(win, 1600, 900)
    print(__doc__.split("키:")[1])
    pool = ThreadPoolExecutor(max_workers=len(cams))
    rects3d = []
    drag = dict(i=None, x=0, y=0)

    def on_mouse(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            for i, (x0, y0, w, h) in enumerate(rects3d):
                if x0 <= x < x0 + w and y0 <= y < y0 + h:
                    drag.update(i=i, x=x, y=y)
        elif ev == cv2.EVENT_MOUSEMOVE and drag["i"] is not None and flags & cv2.EVENT_FLAG_LBUTTON:
            v = views[drag["i"]]
            v.yaw += (x - drag["x"]) * 0.01
            v.pitch = float(np.clip(v.pitch + (y - drag["y"]) * 0.01, -1.4, 1.4))
            drag.update(x=x, y=y)
        elif ev == cv2.EVENT_LBUTTONUP:
            drag["i"] = None
        elif ev == cv2.EVENT_LBUTTONDBLCLK:
            for i, (x0, y0, w, h) in enumerate(rects3d):
                if x0 <= x < x0 + w and y0 <= y < y0 + h:
                    views[i].reset()

    cv2.setMouseCallback(win, on_mouse)

    def say(m):
        print(m)
        st["msg"] = (m, time.time())

    sender = None if args.no_link else VisionSender2()
    cmdl = None if args.no_link else CommandListener()
    if cmdl is not None and not cmdl.ok:
        print("vision link: 명령 포트를 열 수 없음 (다른 step4 가 실행 중?) →", cmdl.error)
        cmdl = None

    def frame_time():
        """지금 각도를 만든 카메라 프레임들 중 가장 최근 것의 시각 (PC 시계, time.time())"""
        ts = [d_["it"]["t"] for d_ in list(data.values()) if d_ is not None]
        return max(ts) if ts else time.time()

    def marker_state(m):
        """(1213) 마커별 상태, 뿌리→손끝 순서 (예: 검지 MCP, PIP, DIP, TIP).  0 = 지금 보임, 1 = 잠깐 가려짐(직전 위치로 버팀), 2 = 안 보임.
        back = 손등 마커, seen = 이 손이 화면에 있는가, locked = 손가락별로 마커 순서가 등록(O)됐는가,
        sign = 검지·중지의 굽힘 방향을 알아냈는가 (0 이면 각도가 '추정'으로 나가서 모터 쪽이 쓰지 않는다 → 한두 번 굽혔다 펴면 1)."""
        out = {}
        for f in FINGERS:
            k = f["key"]
            L = []
            for j in range(f["n"] - 1, -1, -1):
                s_, ms = m.src[k][j], int(m.miss[k][j])
                if s_ in ("-", "est") or ms > args.hold3d or not finite(m.pts[k][j]):
                    L.append(2)
                else:
                    L.append(1 if (s_ == "hold" or ms > 0) else 0)
            out[k] = L
        out["back"] = 2 if (m.ref is None or m.ref_miss > args.hold3d) else (1 if m.ref_miss > 0 else 0)
        out["seen"] = int(out["back"] < 2 or any(v < 2 for f in FINGERS for v in out[f["key"]]))
        out["locked"] = [int(bool(m.locked(f["key"]))) for f in FINGERS]
        out["reorder"] = [int(m.reorder_count[f["key"]]) for f in FINGERS]      # 마커 순서를 다시 매긴 횟수 (엄지가 튈 때 원인 확인용)
        out["sign"] = int(bool(m.sign_ready))
        return out

    def lost_names(mk_):
        """(1213) 안 보이는 마커 (화면용 약자, 손가락별로 묶음): 예) ["BACK", "In:D,T", "Mi:all"]  (M = MCP, P = PIP, I = IP, D = DIP, T = 손끝)"""
        L = ["BACK"] if (mk_["back"] == 2 and (back_cols or back_marker)) else []
        for f in FINGERS:
            g_ = [n_[0] for n_, s_ in zip(f["joints"] + ["TIP"], mk_[f["key"]]) if s_ == 2]
            if g_:
                L.append(f"{FINGER_SHORT[f['key']]}:" + ("all" if len(g_) == f["n"] else ",".join(g_)))
        return L

    def lost_count(mk_):
        return int(mk_["back"] == 2 and bool(back_cols or back_marker)) + sum(s_ == 2 for f in FINGERS for s_ in mk_[f["key"]])

    def send_angles():
        out, mk = {}, {}
        for h, m in zip(hands, models):
            out[h["name"]] = {f["key"]: dict(deg=m.angles[f["key"]], rel=rel_angles(h["name"], f["key"], m.angles[f["key"]]),
                                            est=m.est[f["key"]], curl=curl_pct(h["name"], f["key"], m.angles[f["key"]]))
                              for f in FINGERS}
            mk[h["name"]] = marker_state(m)
        sender.send(frame_time(), out, rec=rec["dir"].name if rec else "", rec_dir=str(rec["dir"].resolve()) if rec else "", mk=mk)

    def work(c):
        """카메라 스레드가 분석해 둔 최신 결과 가져오기. 새 프레임이면 True"""
        it = c.get()
        if it is None or it["seq"] == seen.get(c.serial) or it.get("result") is None:
            if c.error and (it is None or c.error.startswith("processor")):
                say(f"{c.label}: {c.error}")
            return False
        seen[c.serial] = it["seq"]
        data[c.serial] = dict(it=it, **it["result"])
        return True

    def observations(c):
        """카메라 c 의 마커 관측 → 기준(D455) 좌표: {색: [dict(cam, p, o, d)]}, 손등 [3D]"""
        R, t = pose[c.serial]
        d_ = data.get(c.serial)
        out = {}
        if d_ is None:
            return out, []
        for k, r in d_["res"].items():
            L = []
            for b in r["blobs"]:
                if b.get("held") or b.get("lab") is None:      # 예상 위치(실제로 안 보임)는 3D 에 안 씀
                    continue
                dc = np.array(rs.rs2_deproject_pixel_to_point(c.intr, [b["x"], b["y"]], 1.0))
                xyz = b.get("xyz")
                p_ = (R @ xyz + t) if xyz is not None else None
                if p_ is not None and np.linalg.norm(p_) > args.max_dist:
                    p_ = None                                 # depth 가 배경을 읽음 → 광선만 씀 (삼각측량은 가능)
                L.append(dict(cam=tag[c.serial], p=p_, o=t.copy(), d=unit(R @ dc), weak=bool(b.get("loose")),
                              band=float(b.get("band", 0.0))))
            out[k] = L
        bands = [(R @ b["xyz"] + t, b.get("hand")) for b in d_["band"]
                 if b["xyz"] is not None and np.linalg.norm(R @ b["xyz"] + t) <= args.max_dist]
        return out, bands

    def hand_of(p, o=None, d=None, centers=None, clouds=None, anchors=None):
        """기준 카메라가 본 점이 어느 손인지.
        0) (v2) 손등 마커(anchors)가 보이는 손들 중, 이 점이 손등에서 --reach 안인 손이 하나뿐이면 그 손.
           어느 손에도 닿지 않으면 버림. 둘 다 닿으면 아래 방법으로 고르되 닿는 손 중에서만
        1) 각 손의 옆 카메라가 본 마커(+ 직전 손 모델) 중 가장 가까운 점이 6cm 이내인 손
        2) 손 중심(최근 값)에 가까운 쪽   3) 그 손 옆 카메라에 가까운 쪽"""
        allowed = None
        if strict_back and anchors is not None and not any(a is not None for a in anchors):
            return None                                       # (1213) 손등 마커가 하나도 안 보임 → 어느 손의 마커도 아님
        if anchors and any(a is not None for a in anchors):
            # 손등 마커를 모르는 손은 '닿을 수 있음' 으로 둠 (한 손 손등만 보여도: 그 손에서 먼 점은 다른 손)
            # (2026-12-03) 손등에서의 거리는 '광선'으로 잰다. 한 카메라의 depth 는 작은 마커를 지나쳐 책상·배경을 읽는 일이 잦아서
            # (녹화 rec_20261203_194301: 옆 카메라 관측의 8~15% 가 그 때문에 버려지거나 다른 손으로 갔다) depth 점으로 재면 안 됨.
            if o is not None and d is not None:
                da = [0.0 if a is None else float(np.linalg.norm((a - o) - np.dot(a - o, d) * d)) for a in anchors]
            else:
                da = [0.0 if a is None else float(np.linalg.norm(p - a)) for a in anchors]
            if p is not None and all(a is None or float(np.linalg.norm(p - a)) > args.reach for a in anchors):
                p = None                                      # depth 점이 어느 손에서도 멀다 = 틀린 depth → 아래 판단도 광선으로
            allowed = [x <= args.reach for x in da]
            if strict_back:                                   # (1213) 손등 마커를 모르는 손 = 화면에 없는 손 → 마커를 주지 않음
                allowed = [al and a is not None for al, a in zip(allowed, anchors)]
            if sum(allowed) == 0:
                return None
            if sum(allowed) == 1:
                return allowed.index(True)
        i = _hand_of_old(p, o, d, centers, clouds)
        if i is not None and allowed is not None and not allowed[i]:
            i = allowed.index(True)
        return i

    def _hand_of_old(p, o=None, d=None, centers=None, clouds=None):
        if clouds and any(len(cl) for cl in clouds):
            ds = []
            for cl in clouds:
                if not len(cl):
                    ds.append(np.inf)
                elif p is not None:
                    ds.append(float(np.min(np.linalg.norm(cl - p, axis=1))))
                else:
                    w = cl - o
                    ds.append(float(np.min(np.linalg.norm(w - np.outer(w @ d, d), axis=1))))
            i = int(np.argmin(ds))
            if ds[i] < 60:
                return i
        if centers and all(cc is not None for cc in centers):
            if p is not None:
                ds = [np.linalg.norm(p - cc) for cc in centers]
            else:
                ds = [np.linalg.norm((cc - o) - np.dot(cc - o, d) * d) for cc in centers]
            i = int(np.argmin(ds))
            if ds[i] < 250:
                return i
        if p is None or not centers or any(cc is None for cc in centers):
            return None
        return int(np.argmin([abs(float(p[0] - cc[0])) for cc in centers]))      # 좌우(x) 로 가까운 손

    def update_models():
        now = time.time()
        obs = {c.serial: observations(c) for c in cams}
        per = [{k: [] for k in finger_colors + pip_cols + ([args.back_color] if back_marker else [])} for _ in hands]
        backs = [[] for _ in hands]
        centers = [last_center[i][0] if (last_center[i][0] is not None and now - last_center[i][1] < 1.0) else None
                   for i in range(len(hands))]
        clouds = [np.array([p for k in m_.pts for p, ms in zip(m_.pts[k], m_.miss[k]) if finite(p) and ms <= args.hold3d])
                  .reshape(-1, 3) for m_ in models]
        anchors, back_now = None, [None] * len(hands)
        if back_cols:
            # (v2) 손등 마커 색 = 손 이름표. 그 색의 관측은 모두 그 손 것 → 이번 프레임 손등 위치 (없으면 직전 손등 위치)
            for i, bc in enumerate(back_cols):
                L = [o for c in cams for o in obs.get(c.serial, ({}, []))[0].get(bc, [])]
                pts_, _ = fuse(L)
                m_ = models[i]
                near = m_.ref if m_.ref is not None else m_.center
                cand = sorted(pts_, key=lambda o: (o["src"] != "stereo", 0 if near is None else float(np.linalg.norm(o["p"] - near))))
                back_now[i] = cand[0]["p"] if cand else None
            # (1213) 손등 마커만 잠깐 가려진 손: 손가락 마커를 4개 넘게 보고 있는 동안은 직전 손등 위치(손과 같이 움직임)를 계속 쓴다.
            #        손이 화면에서 나가면 손가락 마커도 사라지므로 조금 뒤 None 이 되고, 그 손에는 더 이상 마커를 주지 않는다.
            anchors = [back_now[i] if back_now[i] is not None else
                       (models[i].ref if (models[i].ref is not None and (models[i].ref_miss <= args.hold3d
                                                                         or (strict_back and len(clouds[i]) >= 4))) else None)
                       for i in range(len(hands))]
            if len(hands) > 1 and any(cc is None for cc in centers) and all(a is not None for a in anchors):
                centers = [np.asarray(a, float) for a in anchors]          # 손을 놓쳤을 때: 좌우 반반 대신 손등 위치에서 시작
                clouds = [np.zeros((0, 3)) for _ in hands]
        if len(hands) > 1 and any(cc is None for cc in centers):
            # 처음(또는 손을 놓침): 기준 카메라 depth 점들을 좌우(x)로 나눠서 손 중심 초기값
            xs = sorted(float(o["p"][0]) for L in obs.get(s_ref, ({}, []))[0].values() for o in L if o["p"] is not None)
            if len(xs) >= 2 * len(hands):
                qs = np.array_split(np.array(xs), len(hands))
                centers = [np.array([float(np.median(q_)), 0.0, 0.0]) for q_ in qs]
                clouds = [np.zeros((0, 3)) for _ in hands]
        for c in cams:
            cobs, cband = obs.get(c.serial, ({}, []))
            for k, L in cobs.items():
                if k in back_owner:                          # (v2) 손등 색은 위에서 처리함
                    continue
                for o in L:
                    i = 0 if len(hands) == 1 else hand_of(o["p"], o["o"], o["d"], centers, clouds, anchors)
                    if i is not None:
                        if (o["p"] is not None and anchors and anchors[i] is not None
                                and float(np.linalg.norm(o["p"] - anchors[i])) > args.reach):
                            o["p"] = None                     # (2026-12-03) 그 손에서 먼 depth 점 = 배경을 읽은 것 → 광선만 씀
                        per[i][k].append(o)
            for p, hh in cband:
                i = 0 if len(hands) == 1 else (hh if hh is not None else hand_of(p, centers=centers))
                if i is not None:
                    backs[i].append(p)
        for i, m in enumerate(models):
            fr = {k: fuse(L) for k, L in per[i].items()}
            fused = {k: v[0] for k, v in fr.items() if k in finger_colors or k in pip_cols}     # (1216) PIP 색은 색별로 따로 합친 뒤 모델에 넘김
            rays = {k: v[1] for k, v in fr.items() if k in finger_colors or k in pip_cols}
            if back_cols:
                back = back_now[i]
            elif back_marker:                                 # 손등 마커: 삼각측량 점 우선, 손 중심에 가까운 것
                cand = sorted(fr[args.back_color][0], key=lambda o: (o["src"] != "stereo",
                              0 if m.center is None else float(np.linalg.norm(o["p"] - m.center))))
                back = cand[0]["p"] if cand else None
            else:
                back = np.mean(backs[i], axis=0) if backs[i] else None
            nflip = m.sign_flipped
            m.update(fused, back, rays)
            if m.sign_flipped != nflip:
                say(f"{hands[i]['name']}: flexion sign corrected -> press O (open hand) again")
            if m.center is not None and any(fused.values()):
                last_center[i] = (m.center.copy(), now)
        if fitter is not None:
            # (2026-12-03, --fit) 뼈대 피팅: 등록(O)한 손은 뼈대를 모든 카메라의 검출에 직접 맞춘 결과로 각도·화면 뼈대를 바꿔 넣는다.
            # 맞춤이 실패한 동안(ok = False)에는 위에서 구한 예전 방식 값을 그대로 둔다. m.pts(예전 방식의 점)는 건드리지 않는다.
            fitter.step({c.serial: obs.get(c.serial, ({}, []))[0] for c in cams}, now, models)
            for m, hf in zip(models, fitter.hands):
                if not (hf.ready and hf.ok):
                    continue
                for f in FINGERS:
                    k = f["key"]
                    m.angles[k] = list(hf.deg(k))
                    m.est[k] = list(hf.est(k))
                    m.vis[k] = hf.points(k)
                m.vis_ref = hf.t.copy()

    # ---- 기준 자세 / 각도 표시
    def rel_angles(hname, fk, angs):
        """편 상태 기준 각도 (기록 없으면 원래 각도)"""
        o = rom.get(hname, {}).get(fk, {}).get("open")
        if not o:
            return list(angs)
        return [a - b if (np.isfinite(a) and b is not None) else a for a, b in zip(angs, o)]

    def curl_pct(hname, fk, angs):
        r = rom.get(hname, {}).get(fk, {})
        o, f = r.get("open"), r.get("fist")
        if not o or not f:
            return None
        num = den = 0.0
        for a, b, c in zip(angs, o, f):
            if np.isfinite(a) and b is not None and c is not None and abs(c - b) > 5:
                num += a - b
                den += c - b
        return None if den <= 0 else float(np.clip(num / den, 0, 1.2))

    # ---- CSV
    def csv_header():
        cols = ["time_s", "frame"]
        for h in hands:
            hn = h["name"]
            cols += [f"{hn}_back_{a}" for a in "xyz"]
            for f in FINGERS:
                for pn in point_names(f):
                    cols += [f"{hn}_{f['key']}_{pn}_{a}" for a in ("x", "y", "z", "src")]
                for jn in f["joints"]:
                    cols += [f"{hn}_{f['key']}_{jn}_deg", f"{hn}_{f['key']}_{jn}_rel"]
                cols += [f"{hn}_{f['key']}_total_deg", f"{hn}_{f['key']}_curl"]
                cols += [f"{hn}_{f['key']}_{jn}_est" for jn in f["joints"]]          # 1 = 마커가 안 보여서 추정한 값
                cols += [f"{hn}_{f['key']}_reorder"]                                 # (v2) 순서를 바로잡은 누적 횟수
                cols += [f"{hn}_{f['key']}_band"]                                    # 검은 띠가 보인 마커가 들어간 칸 이름 (없으면 빈칸)
        # PC 시계(time.time()): 이 줄을 쓴 시각 / 이 각도를 만든 카메라 프레임을 받은 시각 → 모터 기록(unix_time_s)과 맞추는 기준
        return cols + ["unix_time_s", "frame_unix_time_s"]

    def csv_row(t):
        row = [f"{t:.3f}", "world" if world else "D455"]
        fmt = lambda v: f"{v:.1f}" if v is not None and np.isfinite(v) else ""
        for h, m in zip(hands, models):
            b = to_disp(m.ref) if m.ref is not None else None
            row += [fmt(b[j]) if b is not None else "" for j in range(3)]
            for f in FINGERS:
                k = f["key"]
                for j in range(f["n"]):
                    P = m.pts[k][j]
                    D = to_disp(P) if finite(P) else None
                    row += [fmt(D[a]) if D is not None else "" for a in range(3)] + [m.src[k][j]]
                angs = m.angles[k]
                rel = rel_angles(h["name"], k, angs)
                for a, r_ in zip(angs, rel):
                    row += [fmt(a), fmt(r_)]
                fin = [a for a in rel if np.isfinite(a)]
                cp = curl_pct(h["name"], k, angs)
                row += [fmt(sum(fin)) if fin else "", f"{cp:.3f}" if cp is not None else ""]
                row += [int(bool(e)) for e in m.est[k]]
                row += [m.reorder_count[k]]
                row += ["" if m.band_now[k] is None else point_names(f)[m.band_now[k]]]
        return row +[f"{time.time():.4f}", f"{frame_time():.4f}"]

    def raw_row(t):
        """녹화용 원본 관측 (나중에 같은 데이터로 계산 방법을 바꿔 다시 돌려볼 수 있게): 카메라별 마커 픽셀/3D(카메라 좌표)"""
        out = dict(t=round(t, 3), ut=round(time.time(), 4), cams={})
        for c in cams:
            d_ = data.get(c.serial)
            if d_ is None:
                continue
            bl = []
            for k, r in d_["res"].items():
                for b in r["blobs"]:
                    xyz = b.get("xyz")
                    bl.append([k, round(b["x"], 2), round(b["y"], 2),
                               None if xyz is None else [round(float(q), 1) for q in xyz],
                               int(bool(b.get("held"))), int(bool(b.get("loose"))), float(b.get("band", 0.0))])
            bd =[[round(b["x"], 1), round(b["y"], 1), None if b["xyz"] is None else [round(float(q), 1) for q in b["xyz"]],
                   b.get("hand")] for b in d_["band"]]
            out["cams"][c.serial] = dict(ts=d_["it"]["ts_ms"], seq=d_["it"]["seq"], blobs=bl, back=bd)
        return out

    def palm_points(m):
        """손바닥 다각형 꼭짓점 (기준 좌표): 손등 마커, 엄지 뿌리, 검지 MCP, 중지 MCP (있는 것만)"""
        pts_ = [m.vis_ref] if m.vis_ref is not None else []
        for k in ("thumb", "index", "middle"):
            if k in m.vis and finite(m.vis[k][-1]):
                pts_.append(m.vis[k][-1])
        return pts_

    # ---- 그리기
    def project(c, X):
        R, t = pose[c.serial]
        Xc = R.T @ (X - t)
        if Xc[2] <= 1:
            return None
        u, v = rs.rs2_project_point_to_pixel(c.intr, [float(q) / 1000.0 for q in Xc])
        return u, v

    def chains_2d(c):
        """3D 손가락 뼈대를 카메라 c 픽셀로 (메인 스레드에서: numpy 행렬곱을 스레드에서 동시에 안 하려고)"""
        out = []
        for hi_, (h, m) in enumerate(zip(hands, models)):
            mk_ = (st.get("mk") or [None] * len(hands))[hi_]
            if mk_ is not None and not mk_["seen"]:             # (1213) 화면에 없는 손은 예전 위치의 뼈대를 그리지 않음
                continue
            fl = []
            palm = palm_points(m)
            if len(palm) >= 3:                                  # 손바닥 (손등 마커 → 엄지 뿌리 → 검지 MCP → 중지 MCP → 손등)
                pp = [project(c, p) for p in palm]
                fl.append(("palm", pp + [pp[0]]))
            for f in FINGERS:
                P = m.vis[f["key"]][::-1]                       # 뿌리(MCP) → 손끝 (화면용: 연속적으로 움직이는 점)
                fl.append((f["color"], [project(c, p) if finite(p) else None for p in P]))
            out.append((h["name"], fl))
        return out

    def draw_cam(c, tw, th_, tf, chains):
        d_ = data.get(c.serial)
        if d_ is None:
            img = np.full((th_, tw, 3), 30, np.uint8)
            put(img, f"{c.label}: no frame", (10, 30), tf)
            return img
        res = dict(d_["res"])
        if d_["bmask"] is not None:
            res["_band"] = dict(mask=d_["bmask"], all=d_["bmask"], blobs=[], rejected=[], extra=0)
        sc = tw / W
        if use_proc:                                    # 화면용 그림은 카메라 프로세스가 만들어 보냄 (작업 영역 표시 포함)
            c.set_view(st["view"], (tw, th_), args.render_fps)
            tile = d_["it"].get("tile")
            if tile is None:
                img = np.full((th_, tw, 3), 30, np.uint8)
            else:
                img = tile.copy() if tile.shape[:2] == (th_, tw) else cv2.resize(tile, (tw, th_))
        else:
            img = colorize_any(d_["it"]["color"], res, st["view"], (tw, th_))
            draw_workspace(img, ws_pts.get(c.serial), sc)
        lw = 2 if tw > 500 else 1
        for k, r in d_["res"].items():
            for b in r["blobs"]:
                x, y = int(b["x"] * sc), int(b["y"] * sc)
                rad = max(5, int(math.sqrt(max(b["area"], 20) / math.pi) * sc) + 4)
                cv2.circle(img, (x, y), rad, DRAW[k], lw, cv2.LINE_AA)
        for b in d_["band"]:
            put(img, "BACK", (int(b["x"] * sc) - 20, int(b["y"] * sc)), tf * 0.7, (255, 255, 255), 1)
        # 3D 결과를 이 카메라에 다시 그림: 손가락 뼈대
        for hname, fl in chains:
            lab_at = None
            for colk, uv in fl:
                for a, b in zip(uv[:-1], uv[1:]):
                    if a and b:
                        cv2.line(img, (int(a[0] * sc), int(a[1] * sc)), (int(b[0] * sc), int(b[1] * sc)),
                                 (255, 255, 255), lw + 2, cv2.LINE_AA)
                        cv2.line(img, (int(a[0] * sc), int(a[1] * sc)), (int(b[0] * sc), int(b[1] * sc)),
                                 DRAW.get(colk, (200, 200, 200)), lw, cv2.LINE_AA)
                for nm, a in zip(MARK_LAB.get(colk, ()), uv):                # 마커 이름 (M P D T / 엄지 M I T): 실제 영상과 맞는지 확인용
                    if a:
                        put(img, nm, (int(a[0] * sc) + 6, int(a[1] * sc) + 14), tf * 0.7, (255, 255, 255), 1)
                if uv and uv[-1]:
                    lab_at = lab_at or uv[-1]
            if lab_at:
                put(img, hname, (int(lab_at[0] * sc) + 8, int(lab_at[1] * sc) - 8), tf * 0.8, (255, 255, 255), lw)
        head = f"{tag[c.serial]} {c.model}  {c.fps_val:4.1f}fps"
        cv2.rectangle(img, (0, 0), (tw, int(28 * tf / 0.6)), (0, 0, 0), -1)
        put(img, head, (6, int(22 * tf / 0.6)), tf, (255, 255, 255), lw)
        cnt = "  ".join(f"{FINGER_SHORT[f['key']]} {len(d_['res'].get(f['color'], {}).get('blobs', []))}"
                        f"/{expect[c.serial][f['color']] - SPARE}" for f in FINGERS)
        put(img, cnt, (6, th_ - 8), tf * 0.85, (230, 230, 230), lw)
        cv2.rectangle(img, (0, 0), (tw - 1, th_ - 1), (90, 90, 90), 1)
        return img

    def colorize_any(color, res, view, size):
        r2 = {k: v for k, v in res.items() if k in DRAW}
        img = colorize(color, r2, view, size)
        if "_band" in res and view != "raw":
            m = cv2.resize(res["_band"]["mask"], size, interpolation=cv2.INTER_AREA) > 0
            img[m] = DRAW.get(args.back_color, (255, 255, 255))
        return img

    def draw_3d(img, rect, i, tf):
        x0, y0, w, h = rect
        img = img[y0:y0 + h, x0:x0 + w]          # 이 칸 안에만 그림 (밖으로 나가는 선은 잘림)
        x0 = y0 = 0
        img[:] = (34, 30, 28)
        m, v = models[i], views[i]
        P = {f["key"]: [to_disp(p) if finite(p) else None for p in m.vis[f["key"]][::-1]] for f in FINGERS}
        back = to_disp(m.vis_ref) if m.vis_ref is not None else None
        allp = [p for L in P.values() for p in L if p is not None] + ([back] if back is not None else [])
        if allp:
            c_now = np.mean(allp, axis=0)
            v.c = c_now if v.c is None else 0.9 * v.c + 0.1 * c_now
        ro = "  ".join(f"{FINGER_SHORT[k_]}{n_}" for k_, n_ in m.reorder_count.items() if n_)
        lk = " ".join(FINGER_SHORT[f_["key"]] for f_ in FINGERS if m.locked(f_["key"]))
        put1(img, f"{hands[i]['name']}  3D" + (f"   LOCK {lk}" if lk else "   (not locked: open hand + O)") + (f"   reorder {ro}" if ro else ""),
            (x0 + 8, y0 + int(24 * tf / 0.6)), tf, (120, 255, 120) if lk else (255, 255, 255), 2 if tf > 0.7 else 1)
        if m.band_on:                                       # 검은 띠가 보인 마커가 PIP 칸에 들어간 비율 (횟수)
            bs = "  ".join(f"{FINGER_SHORT[k_]} {100 * s_:.0f}% ({n_})" for k_ in ("thumb", "index", "middle") for s_, n_ in [m.band_share(k_)] if s_ is not None)
            put1(img, ("PIP color in PIP slot: " if pip_use else "band in place (Th=MCP, In/Mi=PIP): ") + (bs or "not seen yet"),
                 (x0 + 8, y0 + int(46 * tf / 0.6)), tf * 0.8, (200, 230, 255), 1)
        mk_ = (st.get("mk") or [None] * len(hands))[i]         # (1213) 마커 상태 줄
        if mk_ is not None:
            lost = lost_names(mk_)
            if not mk_["seen"]:
                put1(img, f"{hands[i]['name']}: hand not visible", (x0 + 8, y0 + int(70 * tf / 0.6)), tf, (150, 150, 150), 2 if tf > 0.7 else 1)
            elif lost:
                put1(img, "LOST  " + "  ".join(lost), (x0 + 8, y0 + int(70 * tf / 0.6)), tf * 0.9, (60, 60, 255), 2 if tf > 0.7 else 1)
            else:
                put1(img, "ALL MARKERS OK", (x0 + 8, y0 + int(70 * tf / 0.6)), tf * 0.9, (120, 255, 120), 2 if tf > 0.7 else 1)
        if v.c is None or (mk_ is not None and not mk_["seen"]):
            if v.c is None:
                put1(img, "no markers yet", (x0 + 8, y0 + h // 2), tf, (170, 170, 170))
            cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), (90, 90, 90), 1)
            return
        rx, uy = v.basis()
        s = min(w, h) / 230.0
        cx, cy = x0 + w / 2, y0 + h / 2

        def pr(p):
            q = p - v.c
            return int(cx + s * np.dot(q, rx)), int(cy - s * np.dot(q, uy))

        # 바닥 격자 (손 아래 4cm, 20mm 간격): 방향 감각용
        g0 = v.c - v.up * 40
        e1 = unit(cross3(v.up, rx)) if np.linalg.norm(cross3(v.up, rx)) > 1e-6 else unit(cross3(v.up, uy))
        e2 = unit(cross3(v.up, e1))
        ga = (np.arange(-5, 6) * 20.0)[:, None]                 # 격자 선 22개의 양 끝을 한 번에 계산
        l1, l2 = g0 + e1 * ga, g0 + e2 * ga
        ends = np.concatenate([l1 - e2 * 100, l2 - e1 * 100, l1 + e2 * 100, l2 + e1 * 100]) - v.c
        guv = np.stack([cx + s * (ends @ rx), cy - s * (ends @ uy)], axis=1).astype(np.int32)
        cv2.polylines(img, [guv[[j, j + 22]] for j in range(22)], False, (60, 60, 60), 1, cv2.LINE_AA)
        lw = max(2, int(4 * tf / 0.6))
        palm = [to_disp(q) for q in palm_points(m)]
        if len(palm) >= 3:                                      # 손바닥 면 (반투명) + 테두리
            poly = np.array([pr(q) for q in palm], np.int32)
            ov = img.copy()
            cv2.fillPoly(ov, [poly], (120, 110, 100), cv2.LINE_AA)
            cv2.addWeighted(ov, 0.45, img, 0.55, 0, img)
            cv2.polylines(img, [poly], True, (190, 190, 190), max(1, lw - 1), cv2.LINE_AA)
        if back is not None:
            cv2.circle(img, pr(back), lw + 3, DRAW.get(back_cols[i] if back_cols else args.back_color, (200, 200, 200)), -1, cv2.LINE_AA)
        for f in FINGERS:
            L = P[f["key"]]
            for a, b in zip(L[:-1], L[1:]):
                if a is not None and b is not None:
                    cv2.line(img, pr(a), pr(b), DRAW[f["color"]], lw, cv2.LINE_AA)
            rel = rel_angles(hands[i]["name"], f["key"], m.angles[f["key"]])
            for j, p in enumerate(L):
                if p is None:
                    continue
                held = m.src[f["key"]][f["n"] - 1 - j] in ("hold", "est")   # 안 보여서 추정 중인 마커 → 회색 테두리
                cv2.circle(img, pr(p), lw + 3, (255, 255, 255) if not held else (120, 120, 120), -1, cv2.LINE_AA)
                is_pip = pip_use and f["key"] in pip_of and j == (0 if pip_markers.PIN_ROLE.get(f["key"]) == "root" else 1)   # (1216) 색 마커 칸은 그 마커 색으로
                cv2.circle(img, pr(p), lw + 1, DRAW[pip_of[f["key"]]] if is_pip else DRAW[f["color"]], -1, cv2.LINE_AA)
                put1(img, (f["joints"] + ["TIP"])[j], (pr(p)[0] + 8, pr(p)[1] + 12), tf * 0.6, (170, 200, 170), 1)   # 마커 이름 (뿌리→손끝)
                if (not pip_use or f["key"] not in pip_of) and m.band_now[f["key"]] == f["n"] - 1 - j:   # 이번 프레임에 검은 띠가 보인 마커 → 검은 고리
                    cv2.circle(img, pr(p), lw + 6, (0, 0, 0), 2, cv2.LINE_AA)
                    cv2.circle(img, pr(p), lw + 8, (255, 255, 255), 1, cv2.LINE_AA)
                if j < len(rel) and np.isfinite(rel[j]):
                    est_ = m.est[f["key"]][j] if j < len(m.est[f["key"]]) else False
                    put1(img, f"{rel[j]:.0f}" + ("*" if est_ else ""), (pr(p)[0] + 8, pr(p)[1] - 6), tf * 0.75,
                        (150, 150, 150) if est_ else (255, 255, 255), 1)
        put1(img, "drag: rotate  dbl-click: reset", (x0 + 8, y0 + h - 8), tf * 0.65, (150, 150, 150), 1)
        cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), (90, 90, 90), 1)

    def draw_side(img, rect, i, tf):
        x0, y0, w, h = rect
        img = img[y0:y0 + h, x0:x0 + w]
        x0 = y0 = 0
        img[:] = (30, 30, 30)
        m, hn = models[i], hands[i]["name"]
        rh = h // len(FINGERS)
        th = 2 if tf > 0.7 else 1
        mk_ = (st.get("mk") or [None] * len(hands))[i]         # (1213)
        if mk_ is not None and not mk_["seen"]:
            put1(img, f"{hn}: hand not visible", (x0 + 8, y0 + int(30 * tf / 0.6)), tf, (150, 150, 150), th)
            put1(img, "(back marker + finger markers must be in view)", (x0 + 8, y0 + int(56 * tf / 0.6)), tf * 0.75, (120, 120, 120), 1)
            cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), (90, 90, 90), 1)
            return
        for fi, f in enumerate(FINGERS):
            ry = y0 + fi * rh
            k = f["key"]
            angs = m.angles[k]
            rel = rel_angles(hn, k, angs)
            fin = [a for a in rel if np.isfinite(a)]
            cp = curl_pct(hn, k, angs)
            if fin:
                title = f"{k}  total {sum(fin):.0f} deg"
            elif not np.isfinite(m.pts[k]).any():
                title = f"{k}  (not found yet)"
            else:
                title = f"{k}"
            if k in HINGE_FINGERS and not m.sign_ready:
                title += "   [bend & open once: direction]"
            put1(img, title, (x0 + 8, ry + int(22 * tf / 0.6)), tf * 0.9, DRAW[f["color"]], th)
            # 관절별 각도
            ests = m.est[k]
            txt = "   ".join((f"{jn} {a:.0f}{'*' if e else ''}" if np.isfinite(a) else f"{jn} -")
                             for jn, a, e in zip(f["joints"], rel, ests))      # * = 마커가 잠깐 안 보여서 추정한 값
            put1(img, txt, (x0 + 8, ry + int(44 * tf / 0.6)), tf * 0.75, (230, 230, 230), 1)
            if mk_ is not None:                                # (1213) 이 손가락에서 안 보이는 마커 (빨강) / 잠깐 가려진 마커 (회색)
                nm_ = f["joints"] + ["TIP"]
                gone = [n_ for n_, s_ in zip(nm_, mk_[k]) if s_ == 2]
                hid = [n_ for n_, s_ in zip(nm_, mk_[k]) if s_ == 1]
                tx = x0 + 8 + cv2.getTextSize(txt, FONT, tf * 0.75, 1)[0][0] + 16
                if gone:
                    put1(img, "LOST: " + " ".join(gone), (tx, ry + int(44 * tf / 0.6)), tf * 0.75, (60, 60, 255), th)
                elif hid:
                    put1(img, "hidden: " + " ".join(hid), (tx, ry + int(44 * tf / 0.6)), tf * 0.7, (150, 150, 150), 1)
                else:
                    put1(img, "markers OK", (tx, ry + int(44 * tf / 0.6)), tf * 0.7, (120, 255, 120), 1)
            # 굽힘 정도 막대
            bx0, bw = x0 + w - int(w * 0.16), int(w * 0.11)
            by0, bh = ry + int(rh * 0.25), int(rh * 0.65)
            cv2.rectangle(img, (bx0, by0), (bx0 + bw, by0 + bh), (80, 80, 80), 1)
            if cp is not None:
                fh = int(bh * min(cp, 1.0))
                cv2.rectangle(img, (bx0 + 1, by0 + bh - fh), (bx0 + bw - 1, by0 + bh - 1), DRAW[f["color"]], -1)
                put1(img, f"{cp * 100:.0f}%", (bx0 - 4, by0 - 4), tf * 0.75, (255, 255, 255), 1)
            else:
                put1(img, "O/K", (bx0 + 2, by0 + bh // 2), tf * 0.6, (130, 130, 130), 1)
            # 옆모습: 실제 마디 길이, (편 상태 기준) 각도
            prof = side_profile(m.vis[k], m.vis_ref, rel)
            if prof is None:
                continue
            total_len = sum(math.dist(a, b) for a, b in zip(prof[:-1], prof[1:]))
            sc_ = min((w * 0.62) / max(total_len, 60), (rh * 0.55) / max(total_len * 0.55, 30))
            ox, oy = x0 + int(w * 0.06), ry + int(rh * 0.5)
            pts = [(int(ox + a * sc_), int(oy + b * sc_)) for a, b in prof]
            # 편 상태 (회색 점선)
            ex = int(ox + total_len * sc_)
            for xx in range(ox, ex, 12):
                cv2.line(img, (xx, oy), (min(xx + 6, ex), oy), (110, 110, 110), 1, cv2.LINE_AA)
            # 손등 쪽 마디(손바닥뼈)는 회색
            has_back = m.ref is not None and finite(m.ref)
            for j, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
                col = (150, 150, 150) if (has_back and j == 0) else DRAW[f["color"]]
                cv2.line(img, a, b, col, max(3, int(6 * tf / 0.6)), cv2.LINE_AA)
            for j, p in enumerate(pts):
                cv2.circle(img, p, max(4, int(6 * tf / 0.6)), (255, 255, 255), -1, cv2.LINE_AA)
            # 관절 각도 글자 (그림의 관절 위치에)
            off = 1 if has_back else 0                       # pts[off] = MCP 마커
            for jj, (jn, a) in enumerate(zip(f["joints"], rel)):
                pi = off + jj
                if not np.isfinite(a) or pi >= len(pts) or (jj == 0 and not has_back):
                    continue
                e_ = m.est[k][jj] if jj < len(m.est[k]) else False
                put1(img, f"{a:.0f}" + ("*" if e_ else ""), (pts[pi][0] + 6, pts[pi][1] - 8), tf * 0.7,
                    (150, 150, 150) if e_ else (255, 255, 120), 1)
            cv2.line(img, (x0, ry + rh - 1), (x0 + w, ry + rh - 1), (60, 60, 60), 1)
        cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), (90, 90, 90), 1)

    io_lock = threading.Lock()
    tim = dict(rows=[], t0=time.time())

    def fusion_step():
        """카메라들이 분석해 둔 새 프레임을 모아 3D·각도 계산 (+ 기준 자세 기록, CSV 기록). 새 프레임이 있었으면 True"""
        nonlocal cap, rec
        if st["frozen"]:
            return False
        t_f0 = time.time()
        new = [work(c) for c in cams]
        if not any(new):
            return False
        update_models()
        if sender is not None:
            send_angles()
        if args.timing:                           # (2026-12-05) 어디서 시간이 걸리는지: 새 프레임마다 단계별 시간 [ms]
            t_f1 = time.time()
            for c, nw in zip(cams, new):
                it_ = data.get(c.serial, {}).get("it") if nw else None
                if it_ is not None and "t_recv" in it_:
                    tim["rows"].append((it_["t_done"] - it_["t"], it_["t_recv"] - it_["t_done"], t_f0 - it_["t_recv"], t_f1 - t_f0, t_f1 - it_["t"])
                                       + tuple(it_.get("dbg") or (0, 0, 0, 0)))
            if t_f1 - tim["t0"] >= 5.0 and tim["rows"]:
                A = np.array(tim["rows"]) * 1e3
                line = (f"{datetime.now():%H:%M:%S}  n {len(A)}  ({len(A) / (t_f1 - tim['t0']):.1f}/s)   median / p95 [ms]:  camera process {np.median(A[:, 0]):.1f} / {np.percentile(A[:, 0], 95):.1f}"
                        f"   pipe {np.median(A[:, 1]):.1f} / {np.percentile(A[:, 1], 95):.1f}   wait for fusion {np.median(A[:, 2]):.1f} / {np.percentile(A[:, 2], 95):.1f}"
                        f"   fusion {np.median(A[:, 3]):.1f} / {np.percentile(A[:, 3], 95):.1f}   total {np.median(A[:, 4]):.1f} / {np.percentile(A[:, 4], 95):.1f}"
                        f"   | camera process split: before analysis {np.median(A[:, 5]):.1f}  marker analysis {np.median(A[:, 6]):.1f} / {np.percentile(A[:, 6], 95):.1f}"
                        f"  tile+pack {np.median(A[:, 7]):.1f} / {np.percentile(A[:, 7], 95):.1f}  previous send {np.median(A[:, 8]):.1f} / {np.percentile(A[:, 8], 95):.1f}")
                rr = np.array(tim.get("render") or [(0.0, 0.0)]) * 1e3
                line += f"   | screen: {len(rr) / (t_f1 - tim['t0']):.1f} draws/s, draw {np.median(rr[:, 0]):.1f} ms + show {np.median(rr[:, 1]):.1f} ms"
                with open(RESULT_DIR / "timing.txt", "a", encoding="utf-8") as fp_:
                    fp_.write(line + "\n")
                tim["rows"], tim["t0"], tim["render"] = [], t_f1, []
        st["n_upd"] += 1
        if time.time() - st["t_upd"] >= 1.0:
            st["upd_hz"], st["n_upd"], st["t_upd"] = st["n_upd"] / (time.time() - st["t_upd"]), 0, time.time()
        if True:                                 # 다음 프레임에서 마커(와 흰 동그라미)를 찾을 손 영역
            for c in cams:
                L, whole = [], False
                for hi, (h, m) in enumerate(zip(hands, models)):
                    # 최근에 실제로 보인 마커만 (추정 중인 점으로 영역을 잡으면 손을 놓쳤을 때 엉뚱한 곳만 찾음)
                    P = [q for f in FINGERS for q, ms in zip(m.pts[f["key"]], m.miss[f["key"]])
                         if finite(q) and ms <= args.hold3d]
                    if m.ref is not None and m.ref_miss <= args.hold3d:
                        P.append(m.ref)
                    uv = [project(c, q) for q in P]
                    uv = np.array([q for q in uv if q is not None])
                    if len(uv) >= 6:
                        (x0, y0), (x1, y1) = uv.min(0), uv.max(0)
                        mx, my = 0.6 * (x1 - x0) + 120 * W / 1280, 0.6 * (y1 - y0) + 120 * W / 1280
                        if x1 - x0 < 0.6 * W and y1 - y0 < 0.6 * H:   # 손이 이상하게 크면 (잘못 잡힘) 안 씀
                            L.append((hi, x0 - mx, y0 - my, x1 + mx, y1 + my))
                            continue
                    whole = True                        # 이 카메라가 보는 손 중 추적 안 되는 손 → 전체 화면에서 찾기
                rois[c.serial] = L
                cfg[c.serial]["roi"] = None if (whole or not L) else list(L)
                if use_proc:
                    c.set_roi(cfg[c.serial]["roi"])
        # 기준 자세 기록 중
        if cap is not None:
            cap["buf"].append({h["name"]: {k: list(m.angles[k]) for k in m.angles} for h, m in zip(hands, models)})
            if cap["kind"] == "open" and not args.no_lock:           # (2026-12-03) 편 손에서 마커 순서·치수 등록
                for m in models:
                    m.reg_sample()
            if time.time() - cap["t0"] >= ROM_SEC:
                if cap["kind"] == "open" and not args.no_lock:
                    notlk = []
                    for h, m in zip(hands, models):
                        res = m.reg_finish()
                        notlk += [f"{h['name']} {FINGER_SHORT[k_]}" for k_, ok_ in res.items() if not ok_]
                    if fitter is not None:
                        print("skeleton fit registered:", [fitter.register(i_, m_) for i_, m_ in enumerate(models)])
                    print("marker order lock:", "all fingers locked" if not notlk else "NOT locked -> " + ", ".join(notlk)
                          + "  (open the hand flat, all markers + back marker visible, press O again)")
                    st["lock_msg"] = notlk
                bad_fingers = []
                for h in hands:
                    hn = h["name"]
                    for f in FINGERS:
                        A = np.array([b[hn][f["key"]] for b in cap["buf"]], float)
                        med = [float(np.nanmedian(A[:, j])) if np.isfinite(A[:, j]).sum() >= 5 else None
                               for j in range(A.shape[1])]
                        # 2026-11-29 08:03: 검지 DIP 가 한계값(-50°)으로 잡힌 순간 O 가 저장돼 굽힘 기준이 60° 틀어졌다 (모터 쪽 '비전 없음').
                        # 편 자세인데 어느 관절이 한계값이거나 35° 넘게 꺾여 있으면 마커가 잘못 잡힌 것 → 그 손가락은 저장하지 않는다.
                        lim = [v is not None and (v <= -49.5 or v >= 129.5) for v in med]
                        far = cap["kind"] == "open" and any(v is not None and abs(v) > 35.0 for v in med[1:])
                        if any(lim) or far:
                            bad_fingers.append(f"{hn} {f['key']}")
                            continue
                        rom.setdefault(hn, {}).setdefault(f["key"], {})[cap["kind"]] = med
                RESULT_DIR.mkdir(exist_ok=True)
                rom["_angle_def"] = ANGLE_DEF
                if ROM_PATH.is_file():                     # 덮어쓰기 전 값은 남겨 둔다
                    ROM_PATH.with_name("bend_rom_prev.json").write_bytes(ROM_PATH.read_bytes())
                ROM_PATH.write_text(json.dumps(rom, indent=2, ensure_ascii=False), encoding="utf-8")
                if bad_fingers:
                    say(f"{cap['kind']} NOT saved for {', '.join(bad_fingers)}: marker looks wrong, check the markers and press again")
                elif cap["kind"] == "open" and st.get("lock_msg"):
                    say(f"open saved, but marker order NOT locked for {', '.join(st['lock_msg'])}: show all markers and press O again")
                else:
                    say(f"{cap['kind']} saved ({len(cap['buf'])} frames) -> {ROM_PATH.name}"
                        + ("   marker order LOCKED" if cap["kind"] == "open" and not args.no_lock else ""))
                cap = None
        with io_lock:                                      # 녹화 시작/정지(메인 스레드)와 겹치지 않게
            if rec is not None:
                rec["csv"].writerow(csv_row(time.time() - rec["t0"]))
                rec["raw"].write(json.dumps(raw_row(time.time() - rec["t0"])) + "\n")
        return True

    def fusion_loop():
        """계산 전용 스레드: 화면 그리기·영상 저장이 느려도(전체화면+녹화 때 한 번에 0.1초) 각도 계산은 카메라 속도로 계속"""
        while st["run"]:
            try:
                if not fusion_step():
                    time.sleep(0.002)
            except Exception as e:
                import traceback
                traceback.print_exc()
                st["msg"] = (f"fusion error: {e}", time.time())
                time.sleep(0.05)

    def start_rec(name=None, out_dir=None, frames=None, screen=None):
        """녹화 시작 → results/<이름>/ : bend.csv(각도·3D), raw_obs.jsonl(카메라별 마커), screen.mp4(화면),
        카메라별 원본(cam_*.mp4, depth_*/, frames_*.jsonl, camera_*.json), meta.json
        (1216) out_dir 을 주면 results 대신 그 폴더 아래에 (모터 프로그램이 참가자 기록 폴더를 알려 줌).
               디스크 남은 공간: FRAMES_MIN_GB 미만이면 카메라 원본은 저장 안 함, REC_MIN_MB 미만이면 녹화하지 않음.
        (1216) frames / screen: 이번 녹화에 카메라 원본 / 화면 영상을 넣을지 (None = 넣음. R 키로 켠 녹화는 전부 저장).
               모터 프로그램이 자동으로 켜는 녹화는 보통 카메라 원본을 뺀다 — 12/13 20:03 녹화에서 원본 저장이 녹화 계산량의 97 % 였고
               (3대 × 초당 28장의 컬러 영상 + depth png = CPU 코어 1.2개, 디스크 13 MB/초), 그동안 모터 제어가 초당 100회 → 80회로 느려졌다."""
        nonlocal rec
        if rec is not None:
            return
        root = RESULT_DIR
        if out_dir:
            try:
                root = Path(out_dir)
                root.mkdir(parents=True, exist_ok=True)
            except OSError as e:
                print("녹화 폴더를 만들 수 없음:", out_dir, e, "→ results 에 저장")
                root = RESULT_DIR
        d = root / (name or f"rec_{datetime.now():%Y%m%d_%H%M%S}")
        if d.exists():
            d = root / f"{d.name}_{datetime.now():%H%M%S}"
        try:
            free_mb = shutil.disk_usage(str(root if root.exists() else HERE)).free / 1e6
        except OSError:
            free_mb = float("inf")
        if free_mb < REC_MIN_MB:
            say(f"REC NOT started: disk almost full ({free_mb:.0f} MB left)")
            return
        want_frames = bool(use_proc and not args.no_frames and (frames is None or frames))
        want_screen = screen is None or bool(screen)
        st["rec_frames"] = bool(want_frames and free_mb >= FRAMES_MIN_GB * 1000)
        if want_frames and not st["rec_frames"]:
            print(f"디스크 남은 공간 {free_mb / 1000:.1f} GB < {FRAMES_MIN_GB:.0f} GB → 이번 녹화는 카메라 원본(영상·depth)을 저장하지 않음 (각도·마커 좌표·화면 영상만)")
        d.mkdir(parents=True, exist_ok=True)
        size = st.get("canvas_size") or (1600, 900)
        tmpv = Path(tempfile.gettempdir()) / f"bend_{int(time.time() * 1000)}.mp4"     # 한글 경로는 VideoWriter 가 못 씀
        wr = cv2.VideoWriter(str(tmpv), cv2.VideoWriter_fourcc(*"mp4v"), REC_FPS, size) if want_screen else None
        fh = open(d / "bend.csv", "w", newline="", encoding="utf-8-sig")
        cw = csv.writer(fh)
        cw.writerow(csv_header())
        raw = open(d / "raw_obs.jsonl", "w", encoding="utf-8")
        meta = dict(name=d.name, start_unix_time_s=time.time(), start=f"{datetime.now():%Y-%m-%d %H:%M:%S}",
                    hands=[h["name"] for h in hands], ref_camera=s_ref, cameras=serials, coordinate="world" if world else "D455",
                    color_res=[W, H], depth_res=[DW, DH], angle_def=ANGLE_DEF, rom=rom, frames_saved=bool(st.get("rec_frames")), screen_saved=bool(want_screen),
                    pip_colors=({f["key"]: pip_of[f["key"]] for f in FINGERS if f["key"] in pip_of} if pip_use else {}),
                    finger_colors={f["key"]: f["color"] for f in FINGERS}, back_colors=back_cols or ([args.back_color] if args.back_color else []),
                    pose_to_ref={s_: dict(R=np.asarray(R_).tolist(), t_mm=np.asarray(t_).tolist()) for s_, (R_, t_) in pose.items()},
                    note="X_ref(mm) = R @ X_cam + t.  bend.csv 의 unix_time_s / frames_*.jsonl 의 t 는 같은 PC 시계")
        (d / "meta.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False), encoding="utf-8")
        if st.get("rec_frames"):
            for c in cams:
                c.set_rec(d, args.depth_every)
        with io_lock:
            rec = dict(dir=d, tmp=tmpv, writer=wr, size=size, t0=time.time(), n=0, fh=fh, csv=cw, raw=raw)
        say(f"REC start -> {root.name}/{d.name}" + ("  (no screen video)" if wr is None else ("" if wr.isOpened() else "  (screen video failed)"))
            + ("" if st.get("rec_frames") or not use_proc else ("  (no camera frames: disk)" if want_frames else "  (no camera frames)")))

    def stop_rec():
        nonlocal rec
        if rec is None:
            return
        with io_lock:
            old_rec, rec = rec, None
        if st.get("rec_frames"):
            for c in cams:
                c.set_rec(None)
        if old_rec["writer"] is not None:
            old_rec["writer"].release()
        old_rec["fh"].close()
        old_rec["raw"].close()
        if old_rec["writer"] is not None and old_rec["n"]:
            shutil.move(str(old_rec["tmp"]), str(old_rec["dir"] / "screen.mp4"))
        say(f"REC saved {old_rec['dir'].parent.name}/{old_rec['dir'].name} ({time.time() - old_rec['t0']:.1f}s)")

    st["run"] = True
    st["t_start"] = time.time()
    fusion_thread = threading.Thread(target=fusion_loop, daemon=True)
    fusion_thread.start()

    try:
        while True:
            # 화면은 1초에 최대 RENDER_FPS 번만 그림 (그리기·녹화가 느려도 각도 계산은 카메라 속도로 계속)
            do_render = time.time() - st["t_render"] >= 1.0 / args.render_fps
            if do_render and args.timing and tim.get("prof_n", 0) < 80:          # (시간 재기) 화면 그리기 80번을 함수별로
                if "prof" not in tim:
                    import cProfile
                    tim["prof"] = cProfile.Profile()
                tim["prof"].enable()
            if do_render:
                st["t_render"] = time.time()
                # ---- 배치
                try:
                    _, _, ww, wh = cv2.getWindowImageRect(win)
                except cv2.error:
                    ww, wh = 1600, 900
                if ww < 400 or wh < 300:
                    ww, wh = 1600, 900
                ui = float(np.clip(min(ww / 1600, wh / 900), 0.6, 1.8))
                bf, bth = 0.6 * ui, (2 if ui >= 1.1 else 1)
                blh = int(cv2.getTextSize("Ag", FONT, bf, bth)[0][1] * 2.0)
                bar_h = blh + 10
                canvas = st.get("canvas")                       # 화면 버퍼를 다시 씀 (매번 새로 만들지 않음)
                if canvas is None or canvas.shape[:2] != (wh, ww):
                    canvas = st["canvas"] = np.empty((wh, ww, 3), np.uint8)
                canvas[:] = BG
                cam_h = int((wh - bar_h) * 0.40)
                cols, rows, tw, th_ = grid_layout(len(cams), ww, cam_h, W / H)
                gx = (ww - cols * tw) // 2
                tf = float(np.clip(th_ / 480 * 0.75, 0.45, 0.9))
                st["mk"] = [marker_state(m_) for m_ in models]       # (1213) 이번 화면에 쓸 마커 상태
                ch2 = {c.serial: chains_2d(c) for c in cams}
                tiles = list(pool.map(lambda c: draw_cam(c, tw, th_, tf, ch2[c.serial]), cams))
                for i, tile in enumerate(tiles):
                    x0, y0 = gx + (i % cols) * tw, bar_h + (i // cols) * th_
                    canvas[y0:y0 + th_, x0:x0 + tw] = tile
                top = bar_h + rows * th_ + 6
                ph = wh - top - 4
                pw = (ww - 8) // len(hands)
                tf2 = float(np.clip(ph / 500 * 0.7, 0.45, 1.0))
                rects3d.clear()
                for i in range(len(hands)):
                    px0 = 4 + i * pw
                    w3 = int(pw * 0.5)
                    rects3d.append((px0, top, w3 - 4, ph))
                    draw_3d(canvas, rects3d[-1], i, tf2)
                    draw_side(canvas, (px0 + w3, top, pw - w3 - 4, ph), i, tf2)
                # ---- 위 막대
                m_, t_ = st["msg"]
                if cap is not None:
                    info = f"* recording {cap['kind'].upper()} pose: hold still {ROM_SEC - (time.time() - cap['t0']):.1f}s *"
                    col = (80, 255, 255)
                elif m_ and time.time() - t_ < 4:
                    info, col = m_, (230, 230, 120)
                else:
                    info = ("O open  K fist  X clear  R record  T re-order  V view  SPACE freeze  F full  Q quit   (* = estimated, marker hidden)"
                            + ("   [no back marker: MCP off]" if not args.back_color else ""))
                    col = (180, 180, 180)
                if rec:
                    info = f"* REC {time.time() - rec['t0']:.0f}s *   " + info
                    col = (80, 80, 255)
                hs_ = "  ".join(f"{h_['name']}:" + ("--" if not k_["seen"] else ("OK" if not lost_count(k_) else f"LOST {lost_count(k_)}"))
                                for h_, k_ in zip(hands, st["mk"]))      # (1213) 손별 요약
                put(canvas, f"[{st['upd_hz']:.0f} Hz] {hs_}   " + info, (10, blh), bf, col, bth)      # [ ] = 각도 계산 횟수/초
                t_draw = time.time()
                cv2.imshow(win, canvas)
                st["canvas_size"] = (canvas.shape[1] // 2 * 2, canvas.shape[0] // 2 * 2)
                if args.timing:
                    tim.setdefault("render", []).append((t_draw - st["t_render"], time.time() - t_draw))
                    if tim.get("prof_n", 0) < 80:
                        tim["prof"].disable()
                        tim["prof_n"] = tim.get("prof_n", 0) + 1
                        if tim["prof_n"] == 80:
                            import io
                            import pstats
                            s_ = io.StringIO()
                            pstats.Stats(tim["prof"], stream=s_).sort_stats("cumulative").print_stats(45)
                            (RESULT_DIR / "render_profile.txt").write_text(s_.getvalue(), encoding="utf-8")

                if rec and rec["writer"] is not None:
                    fr = canvas if canvas.shape[1::-1] == rec["size"] else cv2.resize(canvas, rec["size"])
                    now = time.time()
                    while rec["n"] < int((now - rec["t0"]) * REC_FPS) + 1:
                        rec["writer"].write(fr)
                        rec["n"] += 1

            if args.test_shot and time.time() - st["t_start"] >= args.test_sec and st.get("canvas") is not None:   # (1213, 점검용)
                ok_, buf_ = cv2.imencode(".png", st["canvas"])
                if ok_:
                    Path(args.test_shot).write_bytes(buf_.tobytes())      # 한글 경로는 cv2.imwrite 가 못 씀
                print("test shot saved:", args.test_shot, " mk =", json.dumps(st.get("mk")))
                for m_ in models:                         # (1216, 점검용) 옆 손가락 PIP 로 정한 횟수와 거리
                    print(f"  anat {m_.name}:", getattr(m_, "anat_stat", {}))
                    for k_, ns in getattr(m_, "near_stat", {}).items():
                        if ns["d0"]:
                            print(f"  near {m_.name} {k_}: used {ns['used']}  far {ns['far']}  close2 {ns['close2']}  band_else {ns['band_else']}"
                                  f"  d0 median {float(np.median(ns['d0'])):.1f} (min {min(ns['d0'])}, max {max(ns['d0'])})  d1 median {float(np.median(ns['d1'])):.1f} (min {min(ns['d1'])})"
                                  f"  band slots {dict(enumerate(m_.band_slot[k_]))}")
                break
            for msg in (cmdl.poll() if cmdl is not None else []):      # 모터 프로그램의 '기록 시작/정지'
                if msg["cmd"] == "rec_start":
                    stop_rec()
                    start_rec(msg.get("name"), msg.get("dir"), frames=msg.get("frames"), screen=msg.get("screen"))   # (1216) dir = 모터 프로그램이 정한 저장 폴더, frames/screen = 카메라 원본·화면 영상을 넣을지
                elif msg["cmd"] == "rec_stop":
                    stop_rec()
            k = cv2.waitKey(1) & 0xFF
            ch = chr(k).lower() if k < 128 else ""
            if ch in ("o", "k") and not all(m.sign_ready for m in models):
                say("wait: bend index & middle fingers once (finding flexion direction), then open hand + O")
            elif ch in ("o", "k"):
                if ch == "o" and not args.no_lock:
                    for m in models:
                        m.reg_start()
                cap = dict(kind="open" if ch == "o" else "fist", t0=time.time(), buf=[])
                say(f"{cap['kind']} pose: hold still for {ROM_SEC:.0f}s")
            elif ch == "x":
                for m in models:
                    m.reg_clear()
                rom.clear()
                if ROM_PATH.is_file():
                    ROM_PATH.unlink()
                say("reference poses cleared")
            elif ch == "t":
                for m in models:
                    m.reset()
                say("marker order reset")
            elif ch == "v":
                st["view"] = "raw" if st["view"] == "dim" else "dim"
            elif ch == " ":
                st["frozen"] = not st["frozen"]
            elif ch == "f":
                st["full"] = not st["full"]
                cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if st["full"] else cv2.WINDOW_NORMAL)
            elif ch == "r":
                stop_rec() if rec is not None else start_rec()
            elif ch == "q" or k == 27:
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        st["run"] = False
        fusion_thread.join(timeout=2)
        pool.shutdown(wait=False)
        stop_rec()
        for c in cams:
            print(f"  {c.label}: 마지막 처리 속도 {c.fps_val:.1f} fps")
            c.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
