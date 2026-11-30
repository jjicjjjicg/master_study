"""
sd_bend.py — 굽힘 정의를 바꿔서 같은 제어기·같은 실험을 돌리는 별도 입구.  기존 코드(bilateral_sd.py, sd_validate*.py)와 그 결과는 그대로 둔다.

굽힘 정의 = 관절각의 가중합
    theta = w_MCP·MCP + w_PIP·PIP + w_DIP·DIP        (가중치의 합은 관절 수와 같게 맞춘다. 모두 1 이면 지금까지 쓰던 '단순 합')
    q     = (theta − theta_0) / theta_full             (theta_0, theta_full 은 이 정의로 다시 한 길이 지도 보정에서 정해진다)
정의는 bend_defs.json 에 이름으로 들어 있다. 새 정의를 넣으려면 그 파일에 한 줄 추가하면 된다.

쓰는 법     python sd_bend.py <정의 이름> <명령> ...
    python sd_bend.py list                                   들어 있는 정의 보기
    python sd_bend.py tendon_w calib --glove G2 --finger I --hand H1      길이 지도 (정의마다 따로 만들어야 함)
    python sd_bend.py tendon_w run --partner clamp:0.3 --K 10 --B 0.5     가상 상대와
    python sd_bend.py tendon_w run --pair G1:H1 G2:H2 --K 5 --B 0.3       두 사람
    python sd_bend.py tendon_w exp e2 --K 3 6 10                          혼자 하는 검증 실험 (sd_validate.py 의 e1~e7)
    python sd_bend.py tendon_w pair p3                                    두 사람 검증 실험 (sd_validate_pair.py 의 p1~p6)
    (배치 파일: run_sd_bend.bat tendon_w exp e2)

저장 위치가 정의마다 갈린다 → 기존 결과와 섞이지 않는다
    길이 지도   sd_maps_<정의>/        기록   sd_logs_<정의>/        실험 결과   sd_results_<정의>/

주의
  · 굽힘 정의가 바뀌면 q 의 눈금이 바뀐다 → 길이 지도를 그 정의로 다시 만들어야 하고, K·불감대의 의미(굽힘 1.0 당 N)도 그 눈금 기준이 된다.
  · 'tendon_w' 의 가중치는 G2 검지의 스윕 기록 하나(2026-11-29)에서 구한 값이다. 다른 손가락·다른 사람에게 맞는지는 확인하지 않았다.
  · 2026-11-30 작성. 가상 모델(--sim)로 흐름만 확인. 가상 모델은 세 관절각을 똑같이 나눠 주므로 정의에 따른 차이는 실제 장갑에서만 나타난다.
"""
import json
import os
import sys
import time

import bilateral_sd as sd

HERE = os.path.dirname(os.path.abspath(__file__))
DEFS_PATH = os.path.join(HERE, "bend_defs.json")
KEY = {"index": "I", "middle": "M", "thumb": "T"}


def load_defs():
    with open(DEFS_PATH, "r", encoding="utf-8") as fp:
        return {k: v for k, v in json.load(fp).items() if not k.startswith("_")}


def norm_weights(w):
    w = [float(x) for x in w]
    s = sum(w)
    if s <= 0 or min(w) < 0:
        raise ValueError(f"가중치는 0 이상이고 합이 0 보다 커야 함: {w}")
    return [x * len(w) / s for x in w]


def install(name):
    """bilateral_sd 의 굽힘 계산과 저장 위치를 이 정의로 바꾼다 (이 프로세스 안에서만)."""
    defs = load_defs()
    if name not in defs:
        raise SystemExit(f"굽힘 정의 '{name}' 없음. 있는 것: {', '.join(defs)}   ({DEFS_PATH})")
    W = {f: norm_weights(defs[name][f]) for f in ("I", "M", "T")}

    def total_deg(self):
        """가장 최근 비전 값 (프레임 시각, 가중 관절각 합, 번호). 쓸 수 없으면 None.  (bilateral_sd.BendEstimator.total_deg 와 같은 판정)"""
        cur = self.rx.latest if self.rx is not None else None
        if cur is None:
            self.why = "비전 프로그램이 안 켜져 있음 (run_vision.bat)"
            return None
        msg = cur[0]
        t_v = msg.get("t", 0.0)
        if time.time() - t_v > sd.VIS_MAX_AGE:
            self.why = "비전 값이 멈춤 (비전 창 확인)"
            return None
        d = msg.get("hands", {}).get(self.hand, {}).get(self.fk)
        if not d:
            self.why = f"비전에 손 {self.hand} 가 없음 (--hand 확인)"
            return None
        w = W[KEY[self.fk]]
        rel = d["rel"]
        if len(rel) != len(w):
            self.why = f"관절 수({len(rel)})와 가중치 수({len(w)})가 다름"
            return None
        if any(v is None for v, wi in zip(rel, w) if wi > 0):
            self.why = "관절 각도가 아직 없음 → 비전 앞에서 검지·중지를 한두 번 굽혔다 펴고, 빨간 마커가 보이는지 확인"
            return None
        if any(e for e, wi in zip(d.get("est", [1] * len(w)), w) if wi > 0):      # 가중치 0 인 관절은 가려져도 상관없음
            self.why = "마커가 가려져 추정 중"
            return None
        self.why = ""
        return t_v, float(sum(wi * v for wi, v in zip(w, rel) if wi > 0)), msg.get("seq")

    sd.BendEstimator.total_deg = total_deg
    sd.MAP_DIR = os.path.join(HERE, f"sd_maps_{name}")
    sd.LOG_DIR = os.path.join(HERE, f"sd_logs_{name}")
    orig_build = sd.build_map

    def build_map(rows, args):
        out = orig_build(rows, args)
        if out is not None:
            out.update(bend_def=name, bend_weights=W[args.finger],
                       note=f"굽힘 정의 '{name}': theta = 가중 관절각 합 (가중치 {[round(x, 3) for x in W[args.finger]]}), q = (theta − q_zero_deg) / q_full_deg. "
                            "flex_deg/ext_deg = 그 굽힘에서 스풀이 가장 덜 감겨 있던 각도")
        return out
    sd.build_map = build_map
    print(f"[굽힘 정의 {name}]  가중치 I {[round(x, 2) for x in W['I']]}  M {[round(x, 2) for x in W['M']]}  T {[round(x, 2) for x in W['T']]}"
          f"   지도 {os.path.basename(sd.MAP_DIR)}/")
    return W


def main():
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"):
        print(__doc__)
        return
    if a[0] == "list":
        for k, v in load_defs().items():
            print(f"{k:12s} I {v['I']}  M {v['M']}  T {v['T']}   {v.get('note', '')}")
        return
    if len(a) < 2:
        raise SystemExit("쓰는 법: python sd_bend.py <정의 이름> <calib | run | exp | pair> ...")
    name, cmd, rest = a[0], a[1], a[2:]
    install(name)
    out = os.path.join(HERE, f"sd_results_{name}")
    if cmd in ("calib", "run"):
        sys.argv = ["bilateral_sd.py", cmd] + rest
        sd.main()
    elif cmd in ("exp", "pair"):
        mod = __import__("sd_validate" if cmd == "exp" else "sd_validate_pair")
        if "--out" not in rest and rest and rest[0] != "report":
            rest = rest + ["--out", out]
        sys.argv = [mod.__name__ + ".py"] + rest
        mod.main()
    else:
        raise SystemExit(f"모르는 명령 '{cmd}'. calib | run | exp | pair 중 하나")


if __name__ == "__main__":
    main()
