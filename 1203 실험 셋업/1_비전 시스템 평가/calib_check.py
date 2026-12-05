"""
calib_check.py — 카메라 세 대의 보정이 서로 맞는지 녹화로 확인.

세 카메라가 모두 본 마커마다: 두 대의 광선으로 삼각측량한 점이 나머지 한 대의 광선에서 얼마나 벗어나는가 [mm].
보정이 맞으면 1~2 mm (보드 오차 수준). 2026-12-03 녹화에서는 3~9 mm 였다 (보정 11/28).

쓰는 법: 보정을 다시 한 뒤, 비전을 켜고 두 장갑을 편 채 가만히 두고(책상 위도 됨) R 로 10초쯤 녹화 →
    python calib_check.py <녹화 이름> [--seconds 10]
녹화 이름을 안 주면 가장 최근 녹화.
"""
import argparse
import itertools
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np                       # noqa: E402
import vision_replay as VR               # noqa: E402

G = VR.G


def tri(rays):
    A, b = np.zeros((3, 3)), np.zeros(3)
    for o, d in rays:
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ o
    return np.linalg.solve(A, b)


def rdist(X, o, d):
    v = X - o
    return float(np.linalg.norm(v - d * np.dot(v, d)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec", nargs="?", default=None)
    ap.add_argument("--seconds", type=float, default=10.0, help="녹화 처음 몇 초를 볼지 (손이 가만히 있는 구간)")
    ap.add_argument("--calib", nargs="?", const="", default=None, metavar="DIR",
                    help="녹화에 저장된 카메라 위치 대신 보정 폴더의 값을 적용 (폴더를 안 적으면 지금의 calib/). 보정 전에 찍은 녹화로 새 보정을 볼 때")
    a = ap.parse_args()
    rec = a.rec
    if rec is None:
        c = [n for n in os.listdir(VR.REC_DIR) if os.path.isfile(os.path.join(VR.REC_DIR, n, "raw_obs.jsonl"))]
        rec = max(c, key=lambda n: os.path.getmtime(os.path.join(VR.REC_DIR, n)))
    rp = VR.Replay(rec)
    if a.calib is not None:
        print("보정 폴더의 값을 적용:", rp.use_calib(a.calib or None))
    names =[rp.tag[s] for s in rp.serials]
    res, t0 = {}, None
    for row in rp.rows():
        t0 = row["ut"] if t0 is None else t0
        if row["ut"] - t0 > a.seconds:
            break
        rp.step(row)
        for h, m in enumerate(rp.models):
            for f in G.FINGERS:
                k = f["key"]
                if not all(s_ == "stereo" for s_ in m.src[k]):
                    continue
                for P in m.pts[k]:
                    rays = {}
                    for s in rp.serials:
                        L = rp.obs_all.get(s, {}).get(f["color"], [])
                        if not L:
                            continue
                        dd = [rdist(P, o["o"], o["d"]) for o in L]
                        j = int(np.argmin(dd))
                        if dd[j] < 15:
                            rays[rp.tag[s]] = (L[j]["o"], L[j]["d"])
                    if len(rays) == 3:
                        for x, y in itertools.combinations(names, 2):
                            z = [n for n in names if n not in (x, y)][0]
                            res.setdefault((rp.hands[h], f"{x} + {y} -> {z}"), []).append(rdist(tri([rays[x], rays[y]]), *rays[z]))
    print(f"녹화 {os.path.basename(rp.rec)} 의 처음 {a.seconds:g} 초")
    if not res:
        print("세 카메라가 같이 본 마커가 없음 (손이 세 카메라에 다 보이는지, 마커가 삼각측량되는지 확인)")
        return
    for key in sorted(res):
        e = np.array(res[key])
        print(f"  {key[0]}  {key[1]:24s}: 중앙값 {np.median(e):5.1f} mm, 90% {np.percentile(e, 90):5.1f} mm  (표본 {len(e)})")
    allm = np.median(np.concatenate([np.array(v) for v in res.values()]))
    print(f"전체 중앙값 {allm:.1f} mm →", "보정이 서로 맞음" if allm < 2.0 else ("조금 어긋남" if allm < 3.5 else "어긋남: 보정을 다시 하거나 카메라가 움직였는지 확인"))


if __name__ == "__main__":
    main()
