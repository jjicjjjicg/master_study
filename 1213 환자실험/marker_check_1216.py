"""
marker_check_1216.py — 새 PIP 색(주황·연두·청보라)까지 카메라 화면에 칠해서 보여 주는 마커 확인 프로그램 (2026-12-16).

  1129 폴더의 step2_marker_check.py 를 그대로 불러 쓰되, 색 목록에 새 세 색을 덧붙이고 이 폴더의 색 샘플을 읽는다.
  (그 파일은 고치지 않음. 작업 영역 W 키 등 나머지는 step2 와 같고, 작업 영역은 지금처럼 1129 폴더의 workspace.json 에 저장된다.)

  인자를 안 주면: 쓰는 색 8개를 모두 켜고, 손 하나당 개수를 새 배치로 본다
      핑크 2 · 파랑 4 (청보라 포함) · 노랑 3 · 주황 1 · 연두 1 · 빨강 1 · 초록 1
  숫자 키 1~6 은 예전 색(빨강 초록 보라 핑크 노랑 파랑)만 켜고 끈다. 새 색은 A (전부 켜기/끄기) 로.

  실행:  run_marker_check.bat
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pip_markers as PM                 # noqa: E402
import step2_marker_check as S2          # noqa: E402


def main():
    S2.DATA_DIR = PM.default_data_dir()                        # step2 의 --data-dir 기본값
    print("색 샘플 폴더:", S2.DATA_DIR)
    if len(sys.argv) == 1:
        n = dict(pink=3, blue=4, yellow=4)                            # 손가락 색 마커 수 = 마커 수 - (색이 다른 마커 1)
        for fk, col in (("thumb", "pink"), ("index", "blue"), ("middle", "yellow")):
            n[col] -= 1 if fk in PM.PIP_COLOR else 0
        pins = list(PM.PIP_COLOR.values())                            # 배치(pip_markers.LAYOUT)에 따라 켜는 색이 다름
        sys.argv += ["--on", "pink", "yellow", "blue", "red", "green"] + pins + ["--expect"] + [f"{k}:{v}" for k, v in n.items()] + [f"{k}:1" for k in pins + ["red", "green"]]
    S2.main()


if __name__ == "__main__":
    main()
