"""
pip_markers.py — PIP 마커 전용 색 3가지 (2026-12-16 확정, 같은 날 병원에서 엄지·검지 색을 맞바꿈) 를 기존 비전 코드에 얹는다.

  (2026-12-16 오전, 병원에서 실제 카메라로 본 뒤 정한 배치.  최종 = LAYOUT "D": 아래에서 검지만 '파랑 4 + PIP 에 검은 줄무늬'.
   보라는 색은 구분되지만 장갑의 검은 부품에서도 잡혀서 검지 PIP 가 튀었다 → 12/14 에 쓰던 검은 줄무늬 파랑 마커로 되돌림.  아래는 LAYOUT "C")
  엄지 MCP = 연두   (lime)      ← 엄지의 나머지 마커(IP, 손끝)는 핑크.  연두는 엄지 '뿌리' 마커 자리 (예전에 검은 띠가 있던 자리)
  검지 PIP = 보라   (violet 칸) ← 검지의 나머지 마커(MCP, DIP, 손끝)는 파랑(하늘).  색상 중심 233°, 파랑과 겹침 1.4 %
  중지 PIP = 주황   (orange)    ← 중지의 나머지 마커(MCP, DIP, 손끝)는 노랑
  ※ 처음 만든 '청보라' 마커는 카메라에 파랑과 같은 색으로 찍혀서(청보라 범위가 파랑 픽셀의 97 % 를 잡음) 쓸 수 없었다.
     지금 violet 칸의 샘플은 예전에 뽑아 둔 '보라' 마커의 것이다. (청보라를 꼭 써야 하면 LAYOUT "B": 파랑으로 같이 잡음)
  손등 마커(빨강 = H1, 초록 = H2)는 그대로.

  "1129 비전모터통합" 폴더의 파일은 고치지 않는다. 이 모듈을 import 하면 그 폴더의 step1_color_sample / step2_marker_check 가
  들고 있는 '마커 색 목록'에 위 세 색을 (이 프로세스 안에서만) 덧붙인다. 카메라마다 따로 도는 자식 프로세스
  (common_camera_proc) 도 같은 목록을 쓰도록, 자식이 시작할 때 이 모듈을 먼저 import 하게 한다.

  색 샘플은 이 폴더의 color_select/ 에 둔다 (처음 한 번 1129 폴더의 샘플을 복사해 온다 → 기존 5색은 다시 안 찍어도 됨).
  새 세 색은 color_sample_1216.py (run_color_sample.bat) 로 찍는다.
"""
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD_DIR = HERE.parent / "1129 비전모터통합"
if str(OLD_DIR) not in sys.path:
    sys.path.insert(0, str(OLD_DIR))

import step1_color_sample as S1      # noqa: E402
import step2_marker_check as S2      # noqa: E402

NEW = [("orange", "주황"), ("lime", "연두"), ("violet", "청보라")]
NEW_KEYS = [k for k, _ in NEW]
NEW_DRAW = dict(orange=(0, 132, 255), lime=(0, 221, 64), violet=(255, 110, 130))       # 화면 표시용 (BGR). 청보라는 어두운 바탕에서 보이게 조금 밝게
HEX = dict(orange="#FF8400", lime="#40DD00", violet="#5033FF")
# 배치 (실제 붙인 마커와 같아야 함).  pip = 손가락 → 색이 다른 마커 하나 (여기 없는 손가락은 예전처럼 한 색).
#   merge = PIP 색으로 쓰지 않는 색의 샘플을 왼쪽 색에 합쳐 한 색으로 잡기
LAYOUTS = {
    "A": dict(pip={"thumb": "lime", "index": "orange", "middle": "violet"}, merge={}),          # 3번 색(보라)이 구분될 때: 검지 PIP 주황, 중지 PIP 보라
    "B": dict(pip={"thumb": "lime", "middle": "orange"}, merge={"blue": ["violet"]}),           # 청보라(파랑으로 찍힘)를 검지 PIP 에: 검지 파랑 4, 중지 PIP 주황
    "C": dict(pip={"thumb": "lime", "index": "violet", "middle": "orange"}, merge={}),          # (12/16 병원, 실제로 붙인 것 / 12/20 연보라로 다시) 검지 PIP 보라, 중지 PIP 주황
    "D": dict(pip={"thumb": "lime", "middle": "orange"}, merge={}, band=True),                  # (12/16 병원, 최종) 검지 = 파랑 4, PIP 는 검은 줄무늬 파랑 (12/14 방식)
    "E": dict(pip={"thumb": "lime", "middle": "orange"}, merge={}, band=False),                 # (12/16 병원, 최종) 검지 = 파랑 4 (민무늬여도 됨). 검지 PIP = 중지 PIP(주황)에서 가장 가까운 파랑
}
LAYOUT = "E"        # (12/20 16시) 12/16 최종 배치로 되돌림: 검지 = 파랑 4. 낮에 써 본 연보라("C")는 장갑 반짝임·배경이 보라로 잡혀 검지 PIP 가 튀었다 (두 카메라로 제대로 잡힌 시간 2 %)
BAND_PLAIN = bool(LAYOUTS[LAYOUT].get("band"))      # 색 마커가 없는 손가락(검지)의 PIP 를 검은 띠로 찾는다 (비전을 --band 로 켰을 때)
PIP_COLOR = dict(LAYOUTS[LAYOUT]["pip"])
PIN_ROLE = {"thumb": "root", "index": "pip", "middle": "pip"}     # 그 마커가 붙은 자리: root = 뿌리(MCP) 마커, pip = PIP 마커
PIP_NAME = {k: {"thumb": "엄지", "index": "검지", "middle": "중지"}[k] + (" MCP" if PIN_ROLE[k] == "root" else " PIP") for k in PIN_ROLE}
MERGE = dict(LAYOUTS[LAYOUT]["merge"])
# 범위 조이기: 색 → {채널: 샘플의 몇 % 값을 하한으로}.  (12/16 병원) 주황은 나무 책상·살색과 색상이 같고 채도·밝기만 다르다.
#   기본 범위(5 % 값 - 여유)로는 위에서 보는 카메라에서 책상이 주황으로 100 덩어리 넘게 잡히고 마커가 책상과 한 덩어리가 됨
#   → 채도 하한 = 샘플의 25 % 값, 밝기 하한 = 10 % 값 으로 올리면 마커만 남는다 (원본 사진 3장으로 확인: 100 → 3, 2 → 2, 9 → 2 덩어리)
TIGHTEN = {"orange": dict(s=25, v=10)}
# 카메라별 고정 한계: 색 → {카메라 serial: {h_min, h_max, s_min, s_max, v_min, v_max}}.  (12/20) 연보라(violet 칸)
#   파랑(검지 나머지 마커)은 채도가 높고 → 채도 상한,  검은 장갑은 어둡고 → 밝기 하한 으로 가른다.
#   D455 는 장갑의 반짝이는 부분이 밝은 파르스름한 색(hue 103~105)으로 찍혀서 → 색상 하한 105 (연보라는 105~112).
#   h 한계는 0/180 경계를 넘지 않는 색(보라)에만 쓸 것.
#   12/20 13:05 샘플로 잰 값 (자기검출 / 파랑을 잡는 비율 / 장갑을 잡는 비율):
#     D455   [213622301272] 색상 ≥ 105, 채도 ≤ 180   94.4 % / 0.00 % / 0.28 %   (안 걸면 96.7 % / 1.07 % / 2.53 %)
#     D435   [745412070763] 채도 ≤ 180, 밝기 ≥ 90    87.8 % / 0.28 % / 0.10 %
#     D435IF [332522075938] 밝기 ≥ 70               80.7 % / 0.00 % / 0.00 %   (안 걸면 89.0 % / 0.00 % / 1.11 %)
#   연보라를 다시 찍으면 이 값도 다시 볼 것
CLAMP = {"violet": {"213622301272": dict(h_min=105, s_max=180),
                    "745412070763": dict(s_max=180, v_min=90),
                    "332522075938": dict(v_min=70)}}
DATA_DIR = HERE / "color_select"          # 새 색까지 들어 있는 샘플 폴더
OLD_DATA_DIR = Path(S1.DATA_DIR)


def install():
    """마커 색 목록에 새 세 색을 덧붙인다 (여러 번 불러도 한 번만). 목록 객체를 그 자리에서 고치므로,
    이미 `from step2_marker_check import MARKER_KEYS` 로 가져간 쪽에도 그대로 보인다."""
    for k, ko in NEW:
        if k not in S1.MARKER_KEYS:
            S1.MARKERS.append((k, ko))
            S1.MARKER_KEYS.append(k)
            S1.CLASSES.insert(len(S1.MARKERS) - 1, (k, ko))            # 마커들 뒤, 살색/장갑/배경 앞
        if k not in S2.MARKER_KEYS:
            S2.MARKER_KEYS.append(k)
        S1.KO[k] = ko
        S1.DRAW[k] = NEW_DRAW[k]
        if hasattr(S2, "SHORT"):
            S2.SHORT.setdefault(k, dict(orange="O", lime="L", violet="V")[k])       # 화면에 붙는 짧은 이름 (없으면 마커 확인 화면이 죽음)
    try:
        import common_camera_proc as CP
    except Exception:                      # 카메라 모듈(pyrealsense2)이 없는 파이썬에서는 색 목록만 고친다
        return
    if getattr(CP._child, "_pip_wrapped", False):
        return
    global _orig_child
    _orig_child = CP._child
    CP._child = _child


_orig_child = None


def _child(*a):
    """카메라 자식 프로세스의 시작 함수. 이 함수가 이 모듈 안에 있으므로 자식은 pip_markers 를 먼저 import 한다
    (= 맨 아래 install() 이 실행되어 색 목록이 고쳐진 뒤에 step2 의 analyze 가 돈다)."""
    return _orig_child(*a)


_child._pip_wrapped = True


def install_sample_ui():
    """색 샘플 프로그램(step1) 용: 숫자 키가 1~9 뿐이라 쓰는 색 8개 + 검은 장갑만 남기고, 새 색을 앞 번호로 둔다.
      1 주황  2 연두  3 청보라  4 핑크  5 노랑  6 파랑  7 빨강  8 초록  9 장갑(검정, 드래그)"""
    install()
    order = ["orange", "lime", "violet", "pink", "yellow", "blue", "red", "green"]
    ko = dict(S1.KO)
    S1.MARKERS[:] = [(k, ko[k]) for k in order]
    S1.MARKER_KEYS[:] = order
    S2.MARKER_KEYS[:] = order
    S1.REGIONS[:] = [("glove", ko.get("glove", "장갑(검정)"))]
    S1.REGION_KEYS[:] = ["glove"]
    S1.CLASSES[:] = S1.MARKERS + S1.REGIONS


def ensure_samples(serials=None):
    """새 샘플 폴더가 비어 있으면 1129 폴더의 샘플(samples_<serial>.npz)을 복사해 온다. 이미 있는 파일은 건드리지 않는다.
    반환: 복사한 파일 이름들"""
    DATA_DIR.mkdir(exist_ok=True)
    done = []
    if any(DATA_DIR.glob("samples_*.npz")):               # (12/16) 이미 쓰는 폴더: 더 복사하지 않음 (새 카메라에 예전 실험실 샘플이 섞이지 않게)
        return done
    for p in sorted(OLD_DATA_DIR.glob("samples_*.npz")):
        if serials is not None and p.stem.split("_", 1)[1] not in serials:
            continue
        q = DATA_DIR / p.name
        if not q.exists():
            shutil.copy2(p, q)
            done.append(p.name)
    return done


def sampled(data_dir, serials):
    """카메라마다 새 세 색 중 샘플이 있는 것: {serial: [색]}  (샘플 30 픽셀 이상 = step2 의 load_ranges 와 같은 기준)"""
    import numpy as np
    out = {}
    for s in serials:
        p = Path(data_dir) / f"samples_{s}.npz"
        got = []
        if p.is_file():
            with np.load(p) as z:
                got = [k for k in NEW_KEYS if k in z.files and len(z[k]) >= 30]
        out[s] = got
    return out


def merge_unused(ranges, data_dir, serials, used):
    """PIP 색으로 쓰지 않는 색(MERGE 의 오른쪽)의 샘플을 왼쪽 색에 합쳐 범위를 다시 만든다. ranges = {serial: {색: 범위}} 를 그 자리에서 고침.
    반환: 합친 것 설명 글 목록"""
    import numpy as np
    from common_camera import ranges_from
    done = []
    for s in serials:
        p = Path(data_dir) / f"samples_{s}.npz"
        if not p.is_file():
            continue
        with np.load(p) as z:
            for dst, srcs in MERGE.items():
                add = [k for k in srcs if k not in used and k in z.files and len(z[k]) >= 30]
                if dst not in z.files or len(z[dst]) < 30 or not add:
                    continue
                px = np.concatenate([S2.dominant_hue(z[k]) for k in [dst] + add])
                r = ranges_from(S2.dominant_hue(px))
                if r:
                    ranges[s][dst] = r
                    done.append(f"{s}: {'+'.join(add)} → {dst}")
        for srcs in MERGE.values():
            for k in srcs:
                if k not in used:
                    ranges[s].pop(k, None)
    return done


def tighten(ranges, data_dir, serials):
    """TIGHTEN 에 적힌 색의 채도/밝기 하한을 샘플 분포로 올린다. ranges 를 그 자리에서 고침. 반환: 설명 글 목록"""
    import numpy as np
    done = []
    for s in serials:
        p = Path(data_dir) / f"samples_{s}.npz"
        if not p.is_file():
            continue
        with np.load(p) as z:
            for col, spec in TIGHTEN.items():
                if col not in ranges[s] or col not in z.files or len(z[col]) < 30:
                    continue
                px = S2.dominant_hue(z[col]).astype(float)
                r = dict(ranges[s][col])
                for ch, q in spec.items():
                    lo = int(max(r[ch][0], np.percentile(px[:, dict(s=1, v=2)[ch]], q)))
                    r[ch] = [lo, r[ch][1]]
                ranges[s][col] = r
                done.append(f"{s} {col}: 채도 {r['s'][0]} 이상, 밝기 {r['v'][0]} 이상")
    for col, per_cam in CLAMP.items():                   # 카메라별 고정 한계 (샘플 파일이 없어도 범위만 있으면 적용)
        for s in serials:
            lim = per_cam.get(str(s))
            if not lim or col not in ranges.get(s, {}) or not ranges[s][col]:
                continue
            r = dict(ranges[s][col])
            for ch in ("h", "s", "v"):
                lo, hi = r[ch]
                lo = max(lo, lim.get(ch + "_min", lo))
                hi = min(hi, lim.get(ch + "_max", hi))
                r[ch] = [lo, max(lo, hi)] if ch == "h" else [int(lo), int(max(lo, hi))]
            ranges[s][col] = r
            done.append(f"{s} {col}: 색상 {r['h'][0]}~{r['h'][1]}, 채도 {r['s'][0]}~{r['s'][1]}, 밝기 {r['v'][0]}~{r['v'][1]} (CLAMP)")
    return done


def default_data_dir():
    """비전이 읽을 샘플 폴더: 이 폴더의 color_select 에 샘플이 있으면 그것, 없으면 1129 폴더의 것."""
    return DATA_DIR if any(DATA_DIR.glob("samples_*.npz")) else OLD_DATA_DIR


def _probe(conn):
    """(점검용) 자식 프로세스에서 색 목록이 고쳐져 있는지 알려 준다."""
    conn.send(list(S2.MARKER_KEYS))
    conn.close()


install()
