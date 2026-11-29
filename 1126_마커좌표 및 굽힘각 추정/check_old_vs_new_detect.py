"""
check_old_vs_new_detect.py — 마커 검출(2D)이 코드 때문인지, 장면/마커 때문인지 확인용.

같은 카메라 프레임에
  OLD = 1124 vision test/마커 track/marker_mask_view.py 의 analyze (이번 작업 전, git 102c49d 근처 코드)
  NEW = 이 폴더 step2_marker_check.py 의 analyze (step4 가 쓰는 것)
를 똑같이 돌려서 색별로 몇 개를 잡는지 / 어디서 잡는지 비교하고, 화면을 저장한다.
  - 두 코드 결과가 같으면 → 코드 문제 아님 (장면/조명/마커 문제)
  - 다르면 → 코드 변경 때문

실행:  python check_old_vs_new_detect.py --serial 213622301272 --sec 10
저장:  results/check_detect_<시간>/  old_vs_new.png (마지막 프레임, 왼쪽 OLD / 오른쪽 NEW), mask_<색>.png, summary.txt
"""
import argparse
import importlib.util
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OLD_DIR = HERE.parent / "1124 vision test" / "마커 track"


def load_old():
    """옛 폴더의 marker_mask_view.py 를 (옛 marker_common, marker_color_select 와 함께) 따로 불러옴"""
    sys.path.insert(0, str(OLD_DIR))
    spec = importlib.util.spec_from_file_location("old_mask_view", OLD_DIR / "marker_mask_view.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    sys.path.pop(0)
    return mod


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", default="213622301272", help="기본 D455")
    ap.add_argument("--sec", type=float, default=10)
    ap.add_argument("--expect", nargs="*", default=["pink:3", "blue:4", "yellow:4", "red:1"])
    args = ap.parse_args()

    old = load_old()
    import step2_marker_check as new
    from common_camera import RSCamera, cv2, make_mask

    exp = {e.split(":")[0]: int(e.split(":")[1]) for e in args.expect}
    cam = RSCamera(args.serial, 1280, 720, 30, depth=False)
    print("열림:", cam.label)
    r_old = old.load_ranges(new.DATA_DIR, args.serial, True)[1][0]     # 같은 샘플(이 폴더) → 코드 차이만 비교
    r_new = new.load_ranges(new.DATA_DIR, args.serial, True)[1][0]
    same_rng = all(r_old.get(k) == r_new.get(k) for k in exp)
    on = {k: k in exp for k in new.MARKER_KEYS}
    cfg = dict(filter=True, circ=0.65, px=[6, 80], size=0, max_depth=0, stable=4, hold=6, xyz=False, expect=exp)
    tr_old, tr_new = {}, {}
    stats = {"old": {k: [] for k in exp}, "new": {k: [] for k in exp}}
    t_end = time.time() + args.sec
    seen, it, ro, rn = None, None, None, None
    while time.time() < t_end:
        it = cam.get()
        if it is None or it["seq"] == seen:
            time.sleep(0.005)
            continue
        seen = it["seq"]
        ro = old.analyze(cam, it, r_old, on, cfg, tr_old)
        rn = new.analyze(cam, it, r_new, on, cfg, tr_new)
        for k in exp:
            stats["old"][k].append([(b["x"], b["y"]) for b in ro.get(k, {}).get("blobs", [])])
            stats["new"][k].append([(b["x"], b["y"]) for b in rn.get(k, {}).get("blobs", [])])
    cam.stop()

    out = HERE / "results" / f"check_detect_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    lines = [f"camera {cam.label}, frames {len(stats['new'][next(iter(exp))])}, 색 범위 OLD==NEW: {same_rng}"]
    for k in exp:
        no = np.mean([len(v) for v in stats["old"][k]])
        nn = np.mean([len(v) for v in stats["new"][k]])
        last = stats["new"][k][-1] if stats["new"][k] else []
        lines.append(f"{k:7s} expect {exp[k]}  OLD 평균 {no:.2f}개  NEW 평균 {nn:.2f}개   마지막 프레임 위치(NEW): "
                     + ", ".join(f"({x:.0f},{y:.0f})" for x, y in last))
        cv2.imencode(".png", make_mask(it["hsv"], r_new[k]))[1].tofile(str(out / f"mask_{k}.png"))
    a = old.colorize(it["color"], ro, "dim")
    b = new.colorize(it["color"], rn, "dim")
    for img, res in ((a, ro), (b, rn)):
        for k, r in res.items():
            for bb in r["blobs"]:
                cv2.circle(img, (int(bb["x"]), int(bb["y"])), 14, (255, 255, 255), 2)
                cv2.putText(img, k, (int(bb["x"]) + 16, int(bb["y"])), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(a, "OLD (1124 marker_mask_view)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
    cv2.putText(b, "NEW (step2_marker_check)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
    cv2.imencode(".png", np.hstack([a, b]))[1].tofile(str(out / "old_vs_new.png"))
    cv2.imencode(".png", it["color"])[1].tofile(str(out / "raw.png"))
    (out / "summary.txt").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))
    print("저장:", out)


if __name__ == "__main__":
    main()
