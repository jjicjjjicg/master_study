"""
color_sample_1216.py — 새 PIP 색(주황·연두·청보라)까지 색 샘플을 찍는 프로그램 (2026-12-16).

  1129 폴더의 step1_color_sample.py 를 그대로 불러 쓰되, 찍는 색 목록만 바꾼다 (그 파일은 고치지 않음).
  샘플은 이 폴더의 color_select/ 에 저장한다. 처음 실행할 때 1129 폴더의 샘플을 복사해 오므로
  기존 5색(핑크·노랑·파랑·빨강·초록)은 다시 찍지 않아도 되고, 새 세 색만 카메라마다 찍으면 된다.

  키 (화면 위쪽 줄에도 나옴)
      1 주황 (중지 PIP)   2 연두 (엄지 MCP)   3 보라 (지금 배치에서는 안 씀)
      4 핑크   5 노랑   6 파랑   7 빨강   8 초록          ← 마커를 클릭
      9 장갑(검정)                                          ← 드래그로 영역 지정 (청보라가 검은 장갑과 섞이는지 볼 때)
      오른쪽 클릭 확대 · SPACE 정지 · U 취소 · R 그 색 지우기 · M 그 색 범위 보기 · E 평가 · S 저장 · Q 종료

  순서: 새 마커를 붙인 장갑을 실험 자리에 놓고 → 색 번호를 누르고 → 카메라 화면 각각에서 그 마커를 2~3번 클릭
        → S (저장) → Q.  끝나면 새 색이 다른 색과 얼마나 겹치는지, 카메라마다 아직 안 찍은 색이 무엇인지 알려 준다.
        ※ 새로 단 카메라는 1·2·4·5·6·7·8 (주황·연두·핑크·노랑·파랑·빨강·초록) 을 모두 찍어야 한다.

  실행:  run_color_sample.bat            (카메라 사용)
         run_color_sample.bat --check    (카메라 없이, 저장된 샘플로 겹침만 다시 계산)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pip_markers as PM                 # noqa: E402

PM.install_sample_ui()
import step1_color_sample as S1          # noqa: E402

OK_FP, WARN_FP = 0.01, 0.05              # 다른 색을 잘못 잡는 비율: 1 % 미만 = 좋음, 5 % 미만 = 주의, 그 이상 = 나쁨
MIN_RECALL = 0.90                        # 자기 색을 잡는 비율


def verdict(data_dir):
    """저장된 샘플로: 새 세 색이 (a) 카메라마다 찍혔는지 (b) 다른 색과 얼마나 겹치는지.  반환 (글, 모두 좋음인가)"""
    smp = S1.load_samples(data_dir)
    if not smp:
        return f"저장된 샘플이 없습니다: {data_dir}", False
    ev = S1.evaluate(smp)
    ko = S1.KO
    L = ["", "새 PIP 색 확인 (카메라 중 가장 나쁜 값)"]
    all_ok = True
    for fk, c in PM.PIP_COLOR.items():
        head = f"  {ko[c]:4s} ({PM.PIP_NAME[fk]}, {PM.HEX[c]})"
        no_cam = [cam for cam, r in ev["per_cam"].items() if c not in r["rng"] and any(k in r["rng"] for k in PM.NEW_KEYS)]   # 새 색을 하나도 안 찍은 카메라 = 지금 안 쓰는 카메라
        if c not in ev["fp"]:
            L.append(f"{head}: 샘플 없음 → 이 색 번호를 누르고 카메라마다 마커를 클릭")
            all_ok = False
            continue
        worst, pair = 0.0, None
        for o in S1.MARKER_KEYS:
            if o == c:
                continue
            for a, b in ((c, o), (o, c)):                      # a 의 범위가 b 의 픽셀을 잡는 비율
                v = ev["fp"].get(a, {}).get(b)
                if v is not None and v > worst:
                    worst, pair = v, (a, b)
        glove = ev["fp"][c].get("glove")
        rc = ev["recall"][c]
        grade = "좋음" if (worst < OK_FP and rc >= MIN_RECALL and not no_cam) else ("주의" if worst < WARN_FP and not no_cam else "나쁨")
        all_ok = all_ok and grade == "좋음"
        txt = f"{head}: [{grade}]  색상 중심 {ev['hue'][c]:.0f}°, 자기 색 검출 {rc * 100:.0f} %, 가장 많이 겹치는 색 "
        txt += "없음 (0 %)" if pair is None else f"{ko[pair[0]]} 범위가 {ko[pair[1]]} 을 {worst * 100:.1f} % 잡음"
        if glove is not None:
            txt += f", 검은 장갑을 {glove * 100:.1f} % 잡음"
        if no_cam:
            txt += f"   ⚠ 샘플이 없는 카메라: {', '.join(no_cam)}"
        L.append(txt)
    L.append("  → 모두 [좋음]. 비전 프로그램이 자동으로 'PIP 색 구분' 으로 켜집니다."
             if all_ok else "  → 샘플만 있으면 비전은 'PIP 색 구분' 으로 켜집니다. [주의]·[나쁨] 은 그 색이 다른 색과 겹친다는 뜻: 다시 찍거나(번호 → R → 클릭 → S) 조명을 확인하세요.")
    need = ["pink", "yellow", "blue", "red", "green"] + [c for c in PM.PIP_COLOR.values()]
    lack = {cam: [ko[c] for c in need if c not in r["rng"]] for cam, r in ev["per_cam"].items()}
    L.append("")
    L.append("카메라마다 찍힌 색 (쓰는 색 %d 가지: %s)" % (len(need), " ".join(ko[c] for c in need)))
    for cam, v in lack.items():
        L.append(f"  {cam}: " + ("모두 있음" if not v else "아직 없음 → " + ", ".join(v)))
    if PM.MERGE:
        L.append("  (청보라는 카메라에 파랑과 같은 색으로 찍혀서 PIP 색으로 쓰지 않고, 파랑으로 같이 잡습니다. 검지 = 파랑 4 개)")
    return "\n".join(L), all_ok


def main():
    copied = PM.ensure_samples()
    if copied:
        print(f"1129 폴더의 색 샘플을 복사해 왔습니다 → {PM.DATA_DIR}  ({', '.join(copied)})")
    S1.DATA_DIR = PM.DATA_DIR                                  # step1 의 --data-dir 기본값
    if "--check" in sys.argv:
        print(verdict(PM.DATA_DIR)[0])
        return
    print(__doc__.split("  키 (화면 위쪽 줄에도 나옴)")[1].split("  실행:")[0])
    S1.main()
    if "--eval-only" not in sys.argv:
        print(verdict(PM.DATA_DIR)[0])


if __name__ == "__main__":
    main()
