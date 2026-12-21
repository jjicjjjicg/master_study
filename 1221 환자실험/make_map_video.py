"""기록 파일로 '지도 따라가기' 영상을 만든다 (12/21).  제어와 상관없는 그림 도구 — 장갑 · 카메라 없이 돈다.

  왼쪽  = 그때 찍힌 카메라 화면 (기록 폴더의 vision/<기록 이름>/screen.mp4 가 있으면)
  오른쪽 = 손가락마다 지도 두 칸 (굽힘 지도 · 폄 지도) 위에, 엔코더 값이 지나간 길과 지금 위치

사용:
  python make_map_video.py <기록.csv> [--fingers G2_I,G2_M] [--t0 10] [--t1 60] [--x enc|vis] [--out 폴더] [--no-cam] [--fps 15]

  --t0 --t1 : 쓸 구간 [초] (움직이기 시작한 때 = 0).  안 주면 처음부터 끝까지
  --x       : 가로축.  enc = 엔코더로 읽은 굽힘 (제어가 쓰는 값),  vis = 비전이 본 굽힘
  결과      : <out>/<기록 이름>_지도따라가기.mp4 과 마지막 장면 .png      (out 을 안 주면 이 폴더의 '영상')
              손이 찍힌 영상이므로 깃허브에는 올라가지 않는다 (*.mp4 는 저장소에서 빼 둠)
"""
import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cv2                                              # noqa: E402
import numpy as np                                      # noqa: E402
from PIL import Image, ImageDraw, ImageFont             # noqa: E402
import core20 as C                                      # noqa: E402
import glove20_app as A                                 # noqa: E402

NAN = float("nan")
NAME = {"T": "엄지", "I": "검지", "M": "중지"}
FS = 1.75                                               # 글자 크기 배율 (슬라이드에서 읽히게)
_fonts = {}


def font(size, bold=False):
    k = (int(size), bold)
    if k not in _fonts:
        try:
            _fonts[k] = ImageFont.truetype("malgunbd.ttf" if bold else "malgun.ttf", k[0])
        except OSError:
            _fonts[k] = ImageFont.load_default()
    return _fonts[k]


class Paper:
    """glove20_app.draw_maps 가 쓰는 캔버스 함수만 PIL 로 흉내 낸 것 → 프로그램 화면과 같은 그림을 파일로 그린다."""

    def __init__(self, im):
        self.im, self.d = im, ImageDraw.Draw(im)

    def create_rectangle(self, x0, y0, x1, y1, outline="", width=1, fill=None):
        self.d.rectangle([x0, y0, x1, y1], outline=outline or None, width=width, fill=fill or None)

    def create_oval(self, x0, y0, x1, y1, outline="", width=1, fill=None):
        self.d.ellipse([x0 - 3, y0 - 3, x1 + 3, y1 + 3], outline=outline or None, width=width + 1, fill=fill or None)

    def create_line(self, *c, fill="black", width=1, dash=None):
        self.d.line(list(c), fill=fill, width=width + 1, joint="curve")

    def create_text(self, x, y, text="", anchor="center", font=None, fill="black"):     # noqa: A002
        size = font[1] if isinstance(font, tuple) else 9
        bold = isinstance(font, tuple) and "bold" in font
        self.d.text((x, y), text, fill=fill, font=globals()["font"](size * FS, bold), anchor={"w": "lm", "e": "rm"}.get(anchor, "mm"))


class Unit:
    def __init__(self, key):
        self.key, self.h20 = key, []


def load(path):
    with open(path, encoding="utf-8-sig", newline="") as fp:
        r = csv.reader(fp)
        h = next(r)
        ix = {c: i for i, c in enumerate(h)}
        rows = [x for x in r if x[ix["phase"]] == "go"]
    return ix, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--fingers", default="")
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=1e9)
    ap.add_argument("--x", default="enc", choices=("enc", "vis"))
    ap.add_argument("--out", default=os.path.join(HERE, "영상"))
    ap.add_argument("--no-cam", action="store_true")
    ap.add_argument("--fps", type=float, default=15.0)
    a = ap.parse_args()
    with open(a.log[:-4] + ".params.json", encoding="utf-8") as fp:
        par = json.load(fp)
    keys = [k for k in (a.fingers.split(",") if a.fingers else par["active"]) if k in par["active"]]
    if not keys:
        sys.exit("손가락이 없습니다: " + ", ".join(par["active"]) + " 중에서 고르세요")
    ix, rows = load(a.log)
    f = lambda x, c: float(x[ix[c]]) if x[ix[c]] != "" else NAN     # noqa: E731
    t = np.array([f(x, "t") for x in rows])
    ux = np.array([f(x, "unix_time") for x in rows])
    t1 = min(a.t1, float(t[-1]))
    tx = 1 if a.x == "vis" else 0

    # 카메라 화면
    stem = os.path.basename(a.log)[:-4]
    vdir = os.path.join(os.path.dirname(a.log), "vision", stem)
    cap, v0, vfps = None, 0.0, 15.0
    if not a.no_cam and os.path.exists(os.path.join(vdir, "screen.mp4")):
        with open(os.path.join(vdir, "meta.json"), encoding="utf-8") as fp:
            v0 = float(json.load(fp)["start_unix_time_s"])
        cap = cv2.VideoCapture(os.path.join(vdir, "screen.mp4"))
        vfps = cap.get(cv2.CAP_PROP_FPS) or 15.0
    H = 1080
    cw = 0
    if cap:
        cw = int(round(H * cap.get(cv2.CAP_PROP_FRAME_WIDTH) / cap.get(cv2.CAP_PROP_FRAME_HEIGHT) / 2) * 2)
    W = 1920
    gw = W - cw                                            # 그래프 쪽 폭
    rh = (H - 100) // len(keys)
    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, f"{stem}_지도따라가기.mp4")
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (W, H))
    units = {k: Unit(k) for k in keys}
    trail = A.Trail()
    trail.MAX = 10 ** 9
    # 세로 범위가 영상 도중에 바뀌지 않게: 쓸 구간 전체의 엔코더 범위를 먼저 넣어 둔다 (보이지 않는 점 두 개)
    span = {}
    s = (t >= a.t0) & (t <= t1)
    for k in keys:
        F = np.array([f(x, f"{k}_flex_deg") for x in rows])[s]
        E = np.array([f(x, f"{k}_ext_deg") for x in rows])[s]
        span[k] = (float(min(F.min(), E.min())), float(max(F.max(), E.max())))
    i, nf, last_cam, step, fi = int(np.searchsorted(t, a.t0)), 0, None, 1.0 / a.fps, -1
    tt = a.t0
    im = None
    while tt <= t1:
        j = int(np.searchsorted(t, tt))
        j = min(j, len(rows) - 1)
        while i <= j:                                      # 화면용 기록 (초당 25 개) 을 흉내: 0.04 초마다 한 줄
            x = rows[i]
            for k in keys:
                u = units[k]
                if not u.h20 or t[i] - u.h20[-1][C.H_T] >= 0.04:
                    r = [NAN] * 15
                    r[C.H_T], r[C.H_Q], r[C.H_QV] = t[i], f(x, f"{k}_q"), f(x, f"{k}_q_vis")
                    r[C.H_VDEG] = f(x, f"{k}_vision_deg") if x[ix[f"{k}_vision_ok"]] == "1" else NAN
                    r[C.H_FD], r[C.H_ED], r[C.H_DIR] = f(x, f"{k}_flex_deg"), f(x, f"{k}_ext_deg"), x[ix[f"{k}_dir"]] or None
                    u.h20 = (u.h20 + [tuple(r)])[-60:]
            i += 1
        for k in keys:
            trail.feed(units[k])
        im = Image.new("RGB", (W, H), "white")
        pp = Paper(im)
        pp.create_text(cw + 24, 30, anchor="w", font=(A.FONT, 13, "bold"), text="지도 따라가기 — 굽힘에 따른 엔코더 값", fill="#111111")
        pp.create_text(W - 24, 30, anchor="e", font=("Consolas", 13, "bold"), fill="#555555", text=f"{tt - a.t0:5.1f} 초")
        pp.create_text(cw + 24, H - 22, anchor="w", font=(A.FONT, 10), fill="#555555",
                       text="연한 굵은 선 = 지도 (초록 FLEX 줄 · 빨강 EXT 줄)    진한 가는 선 = 지나간 길    가로 = " + ("비전이 본 굽힘" if tx else "엔코더로 읽은 굽힘") + ", 세로 = 엔코더")
        for n, k in enumerate(keys):
            y = 60 + n * rh
            x = rows[j]
            q, qv = f(x, f"{k}_q"), f(x, f"{k}_q_vis")
            vok = x[ix[f"{k}_vision_ok"]] == "1"
            d = x[ix[f"{k}_dir"]] or None
            lab = NAME.get(k[-1], k) + ("" if len({kk[:2] for kk in keys}) == 1 else f" ({k[:2]})")
            pp.create_text(cw + 24, y + 22, anchor="w", font=(A.FONT, 12, "bold"), text=lab, fill="#111111")
            pp.create_text(cw + 150, y + 22, anchor="w", font=("Consolas", 12, "bold"), fill=A.COL["now"], text=f"굽힘 {q * 90:.0f}°" if q == q else "굽힘 —")
            pp.create_text(cw + 330, y + 22, anchor="w", font=(A.FONT, 10, "bold"), fill=A.COL["target"], text=A.DIR_KO.get(d, "—"))
            live = ((qv if vok else NAN) if tx else q, f(x, f"{k}_flex_deg"), f(x, f"{k}_ext_deg"), d)
            lo, hi = span[k]
            pts = [("none", 0.0, lo, hi)]                  # 세로 범위 고정용 (어느 칸에도 그려지지 않는다)
            A.draw_maps(pp, cw + 60, y + 62, gw - 90, rh - 110, par["map_data"][k], pts=pts, live=live, small=True, trail=trail.get(k), tx=tx)
        if cap:
            want = int(round((ux[j] - v0) * vfps))
            if want != fi:
                if want != fi + 1:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, max(0, want))
                ok, fr = cap.read()
                if ok:
                    last_cam, fi = cv2.resize(fr, (cw, H), interpolation=cv2.INTER_AREA), want
        frame = cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR)
        if cap and last_cam is not None:
            frame[:, :cw] = last_cam
        vw.write(frame)
        nf += 1
        tt += step
        if nf % 150 == 0:
            print(f"  {tt - a.t0:.0f} / {t1 - a.t0:.0f} 초", flush=True)
    vw.release()
    if im is not None:
        cv2.imencode(".png", frame)[1].tofile(out[:-4] + "_마지막장면.png")       # (한글 경로에서도 저장되게)
    print("영상:", out, f"({nf} 장, {nf / a.fps:.0f} 초)")


if __name__ == "__main__":
    main()
