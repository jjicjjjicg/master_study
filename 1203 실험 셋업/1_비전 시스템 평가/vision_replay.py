"""
vision_replay.py — 비전 녹화(raw_obs.jsonl: 카메라별 마커 관측)를 카메라 없이 다시 돌려 본다.
  step4_finger_bend_3d_v2.py 의 update_models (손 나누기 → 카메라 합치기 → HandModel.update) 를 그대로 옮긴 것.
  계산 방법(common_hand_geom_v2.py)을 바꾼 뒤 같은 녹화로 전후를 비교하거나, 특정 순간에 왜 그렇게 잡혔는지 볼 때 쓴다.

  numpy 만 있으면 어느 PC 에서든 돈다 (카메라·pyrealsense2 필요 없음). 녹화는 results/<이름> 또는 녹화_재생용/<이름> (pack_recording.py 로 만든 사본).
    python vision_replay.py <녹화 폴더 이름> [--reg 0.5 3] [--fit] [--out replay.csv]
  --reg a b : 그 구간(초)을 '편 손 O' 로 보고 마커 순서·치수를 등록 (없으면 등록 안 함)
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CTRL_DIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), "1129 비전모터통합")
sys.path.insert(0, CTRL_DIR)
import numpy as np                                  # noqa: E402
import common_hand_geom_v2 as G                     # noqa: E402


def deproject(ci, x, y):
    """픽셀 → 카메라 좌표의 방향 (z = 1). RealSense rs2_deproject_pixel_to_point 와 같은 계산 (pyrealsense2 없이도 돌게).
    color 카메라의 왜곡 모델 2 (inverse Brown-Conrady) 와 0 (없음) 만 지원."""
    X, Y = (x - ci["ppx"]) / ci["fx"], (y - ci["ppy"]) / ci["fy"]
    if ci["model"] == 2:
        c = ci["coeffs"]
        xo, yo = X, Y
        for _ in range(10):                               # librealsense 와 같은 반복 (10번)
            r2 = X * X + Y * Y
            ic = 1.0 / (1.0 + ((c[4] * r2 + c[1]) * r2 + c[0]) * r2)
            xq, yq = X / ic, Y / ic
            dx = 2 * c[2] * xq * yq + c[3] * (r2 + 2 * xq * xq)
            dy = 2 * c[3] * xq * yq + c[2] * (r2 + 2 * yq * yq)
            X, Y = (xo - dx) * ic, (yo - dy) * ic
    elif ci["model"] != 0:
        raise ValueError(f"왜곡 모델 {ci['model']} 은 지원 안 함")
    return np.array([X, Y, 1.0])

REC_DIR = os.path.join(CTRL_DIR, "results")
FINGER_COLORS = [f["color"] for f in G.FINGERS]


class Replay:
    def __init__(self, rec, back_cols=("red", "green"), reach=200.0, max_dist=800.0, hold3d=8, smooth=0.4):
        # 녹화 폴더: 전체 경로 / results/<이름> (실험실 PC, 원본) / 녹화_재생용/<이름> (git 에 올린 재생용 사본: raw_obs.jsonl.gz + 카메라 정보)
        cands = [rec, os.path.join(REC_DIR, rec), os.path.join(HERE, "녹화_재생용", rec)]
        self.rec = next((c for c in cands if os.path.isfile(os.path.join(c, "meta.json"))), cands[1])
        with open(os.path.join(self.rec, "meta.json"), "r", encoding="utf-8") as fp:
            self.meta = json.load(fp)
        self.hands = self.meta["hands"]
        self.s_ref = self.meta["ref_camera"]
        self.serials = self.meta["cameras"]
        self.pose, self.intr, self.tag = {}, {}, {}
        for s in self.serials:
            p = self.meta["pose_to_ref"][s]
            self.pose[s] = (np.array(p["R"], float), np.array(p["t_mm"], float).reshape(3))
            with open(os.path.join(self.rec, f"camera_{s}.json"), "r", encoding="utf-8") as fp:
                cj = json.load(fp)
            self.intr[s] = cj["color_intr"]
            self.tag[s] = "ref" if s == self.s_ref else cj["model"].replace("RealSense ", "")
        self.back_cols = list(back_cols)[:len(self.hands)]
        self.back_owner = {c: i for i, c in enumerate(self.back_cols)}
        self.reach, self.max_dist, self.hold3d = reach, max_dist, hold3d
        self.ray_reach = True                             # False = 12-03 수정 전 방식 (depth 점으로 손 나누기) — 전후 비교용
        self.exclude = set()                              # 계산에서 뺄 카메라 serial (그 카메라의 검출과 비교해 3D 정확도를 볼 때)
        self.fit = None                                   # hand_fit.MultiFit (use_fit() 으로 켬)
        self.models = [G.HandModel(h, smooth=smooth, hold=hold3d) for h in self.hands]
        self.last_center = [(None, 0.0) for _ in self.hands]
        self.per = None                                   # 마지막 프레임의 손별 관측 (살펴보기용)
        self.fused = None

    def use_calib(self, calib_dir=None):
        """녹화에 저장된 카메라 위치 대신 보정 폴더(calib/pair_<기준>_<옆>.json)의 값을 씀.
        보정을 다시 한 뒤, 그 전에 찍은 녹화로 새 보정이 맞는지 볼 때 (그 사이 카메라가 안 움직였다면)."""
        calib_dir = calib_dir or os.path.join(CTRL_DIR, "calib")
        out = {}
        for s in self.serials:
            if s == self.s_ref:
                continue
            p = os.path.join(calib_dir, f"pair_{self.s_ref}_{s}.json")
            with open(p, "r", encoding="utf-8") as fp:
                d = json.load(fp)
            self.pose[s] = (np.array(d["R"], float), np.array(d["t_mm"], float).reshape(3))
            out[self.tag[s]] = dict(date=d.get("date"), board_err_mm=d.get("board_err_mm"), n_views=d.get("n_views"))
        return out

    def use_fit(self):
        import hand_fit
        self.fit = hand_fit.MultiFit(self.hands, self.back_cols)
        return self.fit

    def register_fit(self):
        """HandModel 의 O 등록(reg_finish)이 끝난 직후에 부름"""
        return [self.fit.register(i, m) for i, m in enumerate(self.models)] if self.fit else []

    def rows(self):
        p = os.path.join(self.rec, "raw_obs.jsonl")
        if os.path.isfile(p):
            fp = open(p, "r", encoding="utf-8")
        else:
            import gzip
            fp = gzip.open(p + ".gz", "rt", encoding="utf-8")
        with fp:
            for line in fp:
                try:
                    yield json.loads(line)
                except ValueError:
                    continue

    def observations(self, s, c):
        R, t = self.pose[s]
        out = {}
        for b in c["blobs"]:
            k, x, y, xyz, held, loose = b[:6]
            band = float(b[6]) if len(b) > 6 else 0.0         # (12-05 이후 녹화) 검은 띠 점수
            if held:
                continue
            dc = deproject(self.intr[s], x, y)
            p_ = (R @ np.array(xyz, float) + t) if xyz is not None else None
            if p_ is not None and np.linalg.norm(p_) > self.max_dist:
                p_ = None
            out.setdefault(k, []).append(dict(cam=self.tag[s], p=p_, o=t.copy(), d=G.unit(R @ dc), weak=bool(loose), px=(x, y), band=band))
        return out

    def hand_of(self, p, o, d, centers, clouds, anchors):
        allowed = None
        if anchors and any(a is not None for a in anchors):
            if self.ray_reach:                                # (2026-12-03) step4 와 같은 수정: 손등에서의 거리는 광선으로
                da = [0.0 if a is None else float(np.linalg.norm((a - o) - np.dot(a - o, d) * d)) for a in anchors]
                if p is not None and all(a is None or float(np.linalg.norm(p - a)) > self.reach for a in anchors):
                    p = None
            elif p is not None:
                da = [0.0 if a is None else float(np.linalg.norm(p - a)) for a in anchors]
            else:
                da = [0.0 if a is None else float(np.linalg.norm((a - o) - np.dot(a - o, d) * d)) for a in anchors]
            allowed = [x <= self.reach for x in da]
            if sum(allowed) == 0:
                return None
            if sum(allowed) == 1:
                return allowed.index(True)
        i = self._hand_of_old(p, o, d, centers, clouds)
        if i is not None and allowed is not None and not allowed[i]:
            i = allowed.index(True)
        return i

    @staticmethod
    def _hand_of_old(p, o, d, centers, clouds):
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
        return int(np.argmin([abs(float(p[0] - cc[0])) for cc in centers]))

    def step(self, row):
        """녹화 한 줄 → 손 모델 갱신 (step4 의 update_models 와 같은 순서)."""
        now = row["ut"]
        models, hands = self.models, self.hands
        self.obs_all = {s: self.observations(s, c) for s, c in row["cams"].items()}
        obs = {s: v for s, v in self.obs_all.items() if s not in self.exclude}
        per =[{k: [] for k in FINGER_COLORS} for _ in hands]
        centers = [self.last_center[i][0] if (self.last_center[i][0] is not None and now - self.last_center[i][1] < 1.0) else None
                   for i in range(len(hands))]
        clouds = [np.array([p for k in m_.pts for p, ms in zip(m_.pts[k], m_.miss[k]) if G.finite(p) and ms <= self.hold3d]).reshape(-1, 3)
                  for m_ in models]
        back_now = [None] * len(hands)
        for i, bc in enumerate(self.back_cols):
            L = [o for s in self.serials for o in obs.get(s, {}).get(bc, [])]
            pts_, _ = G.fuse(L)
            m_ = models[i]
            near = m_.ref if m_.ref is not None else m_.center
            cand = sorted(pts_, key=lambda o: (o["src"] != "stereo", 0 if near is None else float(np.linalg.norm(o["p"] - near))))
            back_now[i] = cand[0]["p"] if cand else None
        anchors = [back_now[i] if back_now[i] is not None else
                   (models[i].ref if (models[i].ref is not None and models[i].ref_miss <= self.hold3d) else None) for i in range(len(hands))]
        if len(hands) > 1 and any(cc is None for cc in centers) and all(a is not None for a in anchors):
            centers = [np.asarray(a, float) for a in anchors]
            clouds = [np.zeros((0, 3)) for _ in hands]
        if len(hands) > 1 and any(cc is None for cc in centers):
            xs = sorted(float(o["p"][0]) for L in obs.get(self.s_ref, {}).values() for o in L if o["p"] is not None)
            if len(xs) >= 2 * len(hands):
                qs = np.array_split(np.array(xs), len(hands))
                centers = [np.array([float(np.median(q_)), 0.0, 0.0]) for q_ in qs]
                clouds = [np.zeros((0, 3)) for _ in hands]
        for s in self.serials:
            for k, L in obs.get(s, {}).items():
                if k in self.back_owner or k not in FINGER_COLORS:
                    continue
                for o in L:
                    i = 0 if len(hands) == 1 else self.hand_of(o["p"], o["o"], o["d"], centers, clouds, anchors)
                    o["hand"] = i                               # (살펴보기용) 어느 손으로 갔는지. None = 버려짐
                    if i is not None:
                        if (self.ray_reach and o["p"] is not None and anchors and anchors[i] is not None
                                and float(np.linalg.norm(o["p"] - anchors[i])) > self.reach):
                            o["p"] = None
                        per[i][k].append(o)
        self.obs, self.anchors = obs, anchors
        self.per, self.fused, self.back_now = per, [], back_now
        for i, m in enumerate(models):
            fr = {k: G.fuse(L) for k, L in per[i].items()}
            fused = {k: v[0] for k, v in fr.items()}
            rays = {k: v[1] for k, v in fr.items()}
            self.fused.append(fused)
            m.update(fused, back_now[i], rays, t=now)
            if m.center is not None and any(fused.values()):
                self.last_center[i] = (m.center.copy(), now)
        if self.fit is not None:
            self.fit.step(obs, now, models)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec")
    ap.add_argument("--reg", type=float, nargs=2, default=None, metavar=("T0", "T1"), help="이 구간(초)을 편 손으로 보고 등록")
    ap.add_argument("--out", default=None, help="프레임별 결과 csv (기본: 결과/replay_<녹화>.csv)")
    ap.add_argument("--fit", action="store_true", help="뼈대 피팅(hand_fit.py)도 같이 돌려 결과에 fit_* 열 추가 (--reg 필요)")
    a = ap.parse_args()
    rp = Replay(a.rec)
    if a.fit:
        rp.use_fit()
    out = a.out or os.path.join(HERE, "결과", f"replay_{os.path.basename(rp.rec)}.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    import csv
    t0, started, done = None, False, False
    with open(out, "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        head = ["t"]
        for h in rp.hands:
            for f in G.FINGERS:
                head += [f"{h}_{f['key']}_{j}_deg" for j in f["joints"]] + [f"{h}_{f['key']}_est", f"{h}_{f['key']}_nstereo", f"{h}_{f['key']}_reorder"]
        if a.fit:                                         # 뼈대 피팅: 편 손 기준 각도(rel), 추정 표시, 맞춤 상태
            for h in rp.hands:
                head += [f"fit_{h}_ok", f"fit_{h}_rms_mm"]
                for f in G.FINGERS:
                    head += [f"fit_{h}_{f['key']}_{j}_rel" for j in f["joints"]] + [f"fit_{h}_{f['key']}_est"]
        w.writerow(head)
        for row in rp.rows():
            t0 = row["ut"] if t0 is None else t0
            t = row["ut"] - t0
            rp.step(row)
            if a.reg and not started and t >= a.reg[0]:
                started = True
                for m in rp.models:
                    m.reg_start()
            if started and not done:
                for m in rp.models:
                    m.reg_sample()
                if t >= a.reg[1]:
                    done = True
                    for h, m in zip(rp.hands, rp.models):
                        print(h, "등록:", m.reg_finish())
                    if a.fit:
                        print("뼈대 피팅 등록:", rp.register_fit())
            r = [f"{t:.3f}"]
            for m in rp.models:
                for f in G.FINGERS:
                    k = f["key"]
                    r += [f"{x:.1f}" if np.isfinite(x) else "" for x in m.angles_raw[k]]
                    r += [int(any(m.est[k])), sum(s_ == "stereo" for s_ in m.src[k]), m.reorder_count[k]]
            if a.fit:
                for hf in rp.fit.hands:
                    if not hf.ready:
                        r += [""] * (2 + sum(len(f["joints"]) + 1 for f in G.FINGERS))
                        continue
                    r += [int(hf.ok), f"{hf.rms:.2f}" if hf.rms == hf.rms else ""]
                    for f in G.FINGERS:
                        r += [f"{x:.1f}" if np.isfinite(x) else "" for x in hf.rel_deg(f["key"])] + [int(any(hf.est(f["key"])))]
            w.writerow(r)
    print("저장:", out)


if __name__ == "__main__":
    main()
