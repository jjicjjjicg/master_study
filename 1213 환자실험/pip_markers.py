"""
pip_markers.py — PIP 마커 전용 색 3가지 (2026-12-16 확정) 를 기존 비전 코드에 얹는다.

  엄지 IP  = 주황   (orange, #FF8400)      ← 엄지의 나머지 마커(MCP, 손끝)는 핑크 그대로
  검지 PIP = 연두   (lime,   #40DD00)      ← 검지의 나머지 마커(MCP, DIP, 손끝)는 파랑(하늘) 그대로
  중지 PIP = 청보라 (violet, #5033FF)      ← 중지의 나머지 마커는 노랑 그대로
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
PIP_COLOR = {"thumb": "orange", "index": "lime", "middle": "violet"}                  # 손가락 → PIP(엄지는 IP) 마커 색
PIP_NAME = {"thumb": "엄지 IP", "index": "검지 PIP", "middle": "중지 PIP"}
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


def default_data_dir():
    """비전이 읽을 샘플 폴더: 이 폴더의 color_select 에 샘플이 있으면 그것, 없으면 1129 폴더의 것."""
    return DATA_DIR if any(DATA_DIR.glob("samples_*.npz")) else OLD_DATA_DIR


def _probe(conn):
    """(점검용) 자식 프로세스에서 색 목록이 고쳐져 있는지 알려 준다."""
    conn.send(list(S2.MARKER_KEYS))
    conn.close()


install()
