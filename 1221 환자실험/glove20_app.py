"""
glove20_app.py — 1221 프로그램의 화면 (1220 + '0점 맞추기' 를 한 손가락은 시작할 때 엔코더를 그대로 둠).  실행은 control_check.py (제어 점검용) / patient_exp.py (환자 실험용).  제어는 core20.py.

화면
  위        : 비상정지 (Space / Esc) · 정지 해제 · 비전 켜기 · 지금 하는 일 (안내 문구)
  오른쪽    : 비전 상태 (손마다 마커가 보이는지)
  탭 ① 비전            비전 값이 잘 들어오는지 (손가락별 각도, 쓸 수 있는 비율)
  탭 ② 모터            모터마다 엔코더 값 · 출력 전압, 눌러서 감기 / 풀기
  탭 ③ 캘리브레이션    사용자 이름 → 시작 → 굽혔다 펴는 동안 굽힘 지도 / 폄 지도가 그려짐 → 지도 저장 (손가락마다 파일 하나)
  탭 ④ 자유 움직임     지도 고르기 → P, I, D → 0점 맞추기 → 움직임 시작 → 지도 위에 지금 위치 → 정지
  탭 ⑤ 양방향          (제어 점검용: 가상용 / 양방향,  환자 실험용: 양방향만)  K, B → 0점 → 연결 없음 → 연결 시작
  탭 ⑥ 움직임 전달 실험 (제어 점검용만)  모터가 FLEX 엔코더를 정해진 만큼 감을 때의 굽힘각 → 반복성
  탭 ⑦ 힘 전달 실험     (제어 점검용만)  손끝을 로드셀에 댄 채 굽힘각 차이 또는 K 를 올릴 때의 손끝 접촉힘 → 반복성

두 프로그램의 차이: 지도를 저장하는 폴더 (maps_check / maps_exp), 탭 ⑤ 의 가상용, 탭 ⑥ ⑦ (제어 점검용에만 있음).
지도는 두 폴더를 모두 읽는다 → 제어 점검용에서 만든 지도를 환자 실험용에서 그대로 고를 수 있다.

상태: 2026-12-20 작성. 가상 손가락(--sim)에서만 돌려 봤다. 실제 장갑에서는 아직 돌려 보지 않았다.
"""
import argparse
import json
import math
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import core20 as C                                   # noqa: E402
import loadcell20 as LC                              # noqa: E402
from core20 import NAMES, NAN, Q_DEG, clamp          # noqa: E402
import glove_app as GA                               # noqa: E402   (1216 환자실험: 비전 켜기, 비전 상태 칸, 그리기 도우미를 그대로 쓴다)

FONT, COL = GA.FONT, GA.COL
DIR_KO = {"flex": "굽히는 중", "ext": "펴는 중", None: "—"}
REF_SHORT = {None: ("시작할 때 편 자세로 맞춤", COL["sub"]), "cal": ("시작할 때 편 자세로 맞춤 (지금: 캘리브레이션)", COL["ok"]),
             "vis": ("0점: 비전으로 맞춤 → 시작할 때 그대로 씀", COL["target"]), "open": ("시작할 때 편 자세로 맞춤", COL["ok"])}       # (12/21) 비전으로 맞춘 0점은 시작할 때 지우지 않는다


def deg_txt(q, unit="°"):
    return "—" if q != q else f"{q * Q_DEG:.0f}{unit}"


# ═══════════════════════════════════════════════════════ 그리기
def draw_maps(cv, x0, y0, w, h, m, pts=None, live=None, small=False, trail=None, tx=0):
    """지도 두 칸.  왼쪽 = 굽힘 지도 (굽히는 동안), 오른쪽 = 폄 지도 (펴는 동안).  가로 = 굽힘 [°], 세로 = 엔코더 (스풀 각도) [°].  초록 = FLEX 줄, 빨강 = EXT 줄.
    m    : 지도 (없으면 None)
    pts  : 측정 점 [(방향, 굽힘 q, FLEX°, EXT°)]
    live : 지금 위치 (굽힘 q, FLEX°, EXT°, 방향)  → 지금 방향의 칸에 굵은 테두리와 채운 점, 다른 칸에는 빈 점
    trail: (12/21) 지나간 길 [[방향, [(엔코더로 읽은 굽힘 q, 비전이 본 굽힘 q, FLEX°, EXT°), ...]], ...]  → 그 방향의 칸에 가는 진한 선.  tx = 가로축으로 쓸 것 (0 = 엔코더로 읽은 굽힘, 1 = 비전)"""
    vals = []
    if trail:
        for _d, ps in trail:
            for p in ps:
                vals.append(p[2])
                vals.append(p[3])
    if m:
        for k in ("flex_F", "flex_E", "ext_F", "ext_E"):
            vals += list(m[k])
    if pts:
        vals += [p[2] for p in pts] + [p[3] for p in pts]
    if live and live[0] == live[0]:
        vals += [live[1], live[2]]
    lo, hi = (min(vals), max(vals)) if vals else (-100.0, 100.0)
    if hi - lo < 100.0:
        lo, hi = lo - 50.0, hi + 50.0
    pad = 0.06 * (hi - lo)
    lo, hi = lo - pad, hi + pad
    gap = 16
    pw = (w - gap) / 2
    f8 = (FONT, 8)
    for j, (d, title, kf, ke) in enumerate((("flex", "굽힘 지도 (굽히는 동안)", "flex_F", "flex_E"), ("ext", "폄 지도 (펴는 동안)", "ext_F", "ext_E"))):
        xa = x0 + j * (pw + gap)
        act = bool(live) and live[3] == d
        cv.create_rectangle(xa, y0, xa + pw, y0 + h, outline=COL["target"] if act else "#bbbbbb", width=2 if act else 1, fill="white")
        cv.create_text(xa + 2, y0 - 9, text=title + ("  ◀ 지금" if act else ""), anchor="w", font=(FONT, 9, "bold" if act else "normal"),
                       fill=COL["target"] if act else COL["sub"])
        X = lambda q, xa=xa: xa + pw * (clamp(q, -0.32, 1.12) + 0.32) / 1.44         # noqa: E731   (12/21: 왼쪽 끝 −7° → −29°. 굽힘 0 아래로 더 펴진 것도 보이게)
        Y = lambda v: y0 + h - h * (clamp(v, lo, hi) - lo) / (hi - lo)               # noqa: E731
        if lo < 0.0 < hi:
            cv.create_line(xa, Y(0.0), xa + pw, Y(0.0), fill="#e0e0e0")
        for qq in (0.0, 0.5, 1.0):
            cv.create_line(X(qq), y0 + h, X(qq), y0 + h + 3, fill="#999999")
            cv.create_text(X(qq), y0 + h + 9, text=f"{qq * Q_DEG:.0f}°", font=f8, fill=COL["sub"])
        cv.create_text(xa + 3, y0 + 7, text=f"{hi:.0f}°", anchor="w", font=("Consolas", 8), fill=COL["sub"])
        cv.create_text(xa + 3, y0 + h - 7, text=f"{lo:.0f}°", anchor="w", font=("Consolas", 8), fill=COL["sub"])
        if not small:
            cv.create_text(xa + 50, y0 + 8, anchor="w", font=f8, fill=COL["flex"], text="FLEX 줄 (" + ("모터가 감음" if d == "flex" else "끌려 나감") + ")")
            cv.create_text(xa + 50, y0 + h - 8, anchor="w", font=f8, fill=COL["ext"], text="EXT 줄 (" + ("끌려 나감" if d == "flex" else "모터가 감음") + ")")
        if not m and not pts:
            cv.create_text(xa + pw / 2, y0 + h / 2, text="지도 없음", font=(FONT, 10), fill=COL["grey"])
        if pts:
            for p in pts:
                if p[0] == d:
                    x = X(p[1])
                    cv.create_rectangle(x - 1, Y(p[2]) - 1, x + 1, Y(p[2]) + 1, outline="", fill="#9ccc9c")
                    cv.create_rectangle(x - 1, Y(p[3]) - 1, x + 1, Y(p[3]) + 1, outline="", fill="#e6a5a5")
        if m:
            lw = 4 if trail is not None else 2            # 지나간 길을 그릴 때는 지도 선을 굵고 연하게, 그 위에 길을 가늘고 진하게
            cv.create_line(*[c for q, v in zip(C.QS, m[kf]) for c in (X(q), Y(v))], fill=TRAIL_COL[0] if trail is not None else COL["flex"], width=lw)
            cv.create_line(*[c for q, v in zip(C.QS, m[ke]) for c in (X(q), Y(v))], fill=TRAIL_COL[1] if trail is not None else COL["ext"], width=lw)
        if trail:
            for td, ps in trail:
                if td != d:
                    continue
                cf, ce = [], []
                for p in ps + [None]:                         # 가로축 값이 없는 곳 (비전이 안 보인 동안) 에서 선을 끊는다
                    if p is None or p[tx] != p[tx]:
                        if len(cf) >= 4:
                            cv.create_line(*cf, fill=TRAIL_COL[2], width=1)
                            cv.create_line(*ce, fill=TRAIL_COL[3], width=1)
                        cf, ce = [], []
                        continue
                    x = X(p[tx])
                    cf += [x, Y(p[2])]
                    ce += [x, Y(p[3])]
        if live and live[0] == live[0]:
            x = X(live[0])
            cv.create_line(x, y0 + 1, x, y0 + h - 1, fill="#bbbbbb", dash=(2, 3))
            for v, col in ((live[1], COL["flex"]), (live[2], COL["ext"])):
                cv.create_oval(x - 5, Y(v) - 5, x + 5, Y(v) + 5, outline="#111111", width=2, fill=col if act else "white")


TRAIL_COL = ("#a5d6a7", "#ef9a9a", "#1b5e20", "#b71c1c")      # 지나간 길을 그릴 때: 지도 선 FLEX · EXT (연하게), 지나간 길 FLEX · EXT (진하게)


class Trail:
    """(12/21) ④ 탭: 움직이는 동안 지나간 길.  손가락마다 [방향, [(엔코더로 읽은 굽힘, 비전이 본 굽힘, FLEX°, EXT°), ...]] 토막의 목록.
    core 의 화면용 기록 (u.h20, 초당 25 개) 에서 새로 들어온 것만 덧붙인다.  화면에 그리는 것일 뿐이고, 같은 값은 기록 파일 (자유움직임_….csv) 에 초당 약 77 개로 모두 남는다."""
    MAX = 6000                                             # 손가락마다 남겨 둘 점의 수 (넘으면 가장 오래된 토막부터 버린다)
    DQ, DE = 0.003, 3.0                                    # 굽힘 · 엔코더가 이만큼 바뀌어야 점을 더한다 (멈춰 있는 동안 점이 쌓이지 않게)

    def __init__(self):
        self.seg, self.t, self.n, self.turns = {}, {}, {}, {}

    def clear(self):
        self.seg, self.n, self.turns = {}, {}, {}             # self.t (어디까지 읽었는지) 는 둔다 → 지운 뒤에는 그다음 것부터 그린다

    def feed(self, u):
        k = u.key
        segs = self.seg.setdefault(k, [])
        t0 = self.t.get(k, -1.0)
        for r in list(u.h20):
            if r[C.H_T] <= t0:
                continue
            t0 = r[C.H_T]
            d, q = r[C.H_DIR], r[C.H_Q]
            if q != q or d not in ("flex", "ext"):             # 움직이는 중이 아님 → 토막을 끊는다
                if segs and segs[-1][1]:
                    segs.append([None, []])
                continue
            qv = r[C.H_QV] if r[C.H_VDEG] == r[C.H_VDEG] else NAN      # 비전이 안 보인 동안의 값은 쓰지 않는다
            p = (q, qv, r[C.H_FD], r[C.H_ED])
            if not segs or segs[-1][0] != d:
                if segs and not segs[-1][1]:
                    segs.pop()
                elif segs and segs[-1][0] in ("flex", "ext"):
                    self.turns[k] = self.turns.get(k, 0) + 1
                segs.append([d, [p]])
                self.n[k] = self.n.get(k, 0) + 1
                continue
            o = segs[-1][1][-1]
            if (abs(p[0] - o[0]) >= self.DQ or abs(p[2] - o[2]) >= self.DE or abs(p[3] - o[3]) >= self.DE
                    or (p[1] == p[1]) != (o[1] == o[1]) or (p[1] == p[1] and abs(p[1] - o[1]) >= self.DQ)):
                segs[-1][1].append(p)
                self.n[k] = self.n.get(k, 0) + 1
        self.t[k] = t0
        while self.n.get(k, 0) > self.MAX and len(segs) > 1:
            self.n[k] -= len(segs.pop(0)[1])

    def get(self, key):
        return self.seg.get(key, [])


def live_points(rows):
    """(캘리브레이션 도중의 그림용, 어림값) 기록 → ([(방향, 굽힘 q, FLEX°, EXT°)], 지금 위치 또는 None).
    방향 = 풀려 나가는 스풀, 굽힘 = 끌려 나가는 줄이 지금까지 움직인 범위를 0~1 로.  끝난 뒤의 지도는 core20.build_map20 이 다시 정확히 만든다."""
    v = C.V_DRAG_OFF
    if rows and len(rows[0]) > 7:                            # 모터 측정: 단계 이름 (굽히는 중 / 펴는 중). 힘을 내리는 동안은 그리지 않는다
        lab = [r[6] if r[6] in ("flex", "ext") else None for r in rows]
    elif C.SLOW:                                             # 보완판: 도는 동안 판정해 둔 방향
        lab = [r[6] if len(r) > 6 else None for r in rows]
    else:
        lab = [("flex" if (r[5] < -v and r[4] >= -v) else ("ext" if (r[4] < -v and r[5] >= -v) else None)) for r in rows]
    Ef = [r[2] for r, d in zip(rows, lab) if d == "flex"]
    Fe = [r[1] for r, d in zip(rows, lab) if d == "ext"]
    rf = (max(Ef), min(Ef)) if len(Ef) >= 5 and max(Ef) - min(Ef) > 20.0 else None
    re_ = (min(Fe), max(Fe)) if len(Fe) >= 5 and max(Fe) - min(Fe) > 20.0 else None
    out, last = [], None
    for r, d in zip(rows, lab):
        if d == "flex" and rf:
            last = ("flex", (rf[0] - r[2]) / (rf[0] - rf[1]), r[1], r[2])
            out.append(last)
        elif d == "ext" and re_:
            last = ("ext", (r[1] - re_[0]) / (re_[1] - re_[0]), r[1], r[2])
            out.append(last)
    live = (last[1], rows[-1][1], rows[-1][2], last[0]) if (last and rows) else None
    return out, live


# ═══════════════════════════════════════════════════════ 탭의 틀
class Tab:
    title = ""

    def __init__(self, app, nb):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk = tk, ttk
        self.app, self.core, self.cfg = app, app.core, app.cfg
        self.frame = ttk.Frame(nb, padding=6)
        nb.add(self.frame, text=f"  {self.title}  ")
        self.build()

    def build(self):
        pass

    def tick(self):
        pass

    def shown(self):
        pass

    def ok(self):
        if self.core.rig.estop:
            self.core.msg = "정지 상태입니다 → '정지 해제' 를 먼저"
            return False
        return True

    def grid(self, parent, spec, store, name, row0=0):
        """설정 값 입력 칸 (spec: [(키, 설명)]).  돌려주는 함수 = 칸의 값을 store 에 넣고 파일에 남기기."""
        tk, ttk = self.tk, self.ttk
        vars_ = {}
        for i, (k, desc) in enumerate(spec):
            ttk.Label(parent, text=desc, font=(FONT, 9)).grid(row=row0 + i, column=0, sticky="w", padx=4)
            var = tk.StringVar(value=f"{store[k]:g}")
            ttk.Entry(parent, textvariable=var, width=9).grid(row=row0 + i, column=1, padx=4, pady=1)
            vars_[k] = var

        def apply():
            bad = []
            with self.core.rig.lock:
                for k, var in vars_.items():
                    try:
                        store[k] = float(var.get())
                    except ValueError:
                        bad.append(k)
                        var.set(f"{store[k]:g}")
            self.app.save_params()
            self.core.msg = f"{name} 적용: " + ",  ".join(f"{k} = {store[k]:g}" for k in vars_) + ("   (숫자가 아닌 칸은 되돌림: " + ", ".join(bad) + ")" if bad else "")

        def reset(default):
            for k, var in vars_.items():
                var.set(f"{default[k]:g}")
            apply()
        apply.vars = vars_
        return apply, reset

    def canvas(self, parent, **kw):
        cv = self.tk.Canvas(parent, background="white", highlightthickness=0, **kw)
        cv.pack(side="left", fill="both", expand=True, padx=(8, 0))
        return cv

    def size(self, cv):
        return max(cv.winfo_width(), 300), max(cv.winfo_height(), 300)


class MapPicker:
    """손가락마다 따라갈 지도를 고르는 칸 (탭 ④, ⑤ 가 같이 쓴다. 고른 것은 core 에 있으므로 두 탭이 늘 같다)."""

    def __init__(self, tab, parent):
        tk, ttk = tab.tk, tab.ttk
        self.app, self.core = tab.app, tab.core
        box = self.box = ttk.LabelFrame(parent, text="캘리브레이션 지도 고르기 — 손가락마다 따로  (체크 = 이번에 움직일 손가락)", padding=4)
        self.cb, self.items, self.ref = {}, {}, {}
        for r, (key, u) in enumerate(self.core.units.items()):
            ttk.Checkbutton(box, text=u.label + (f" ({u.role})" if u.role else ""), variable=self.app.use[key]).grid(row=r, column=0, sticky="w")
            cb = ttk.Combobox(box, state="readonly", width=31, font=(FONT, 9))
            cb.grid(row=r, column=1, padx=3, pady=1)
            cb.bind("<<ComboboxSelected>>", lambda e, k=key: self.pick(k))
            self.cb[key] = cb
            lb = tk.Label(box, text="", font=(FONT, 8), width=15, anchor="w")
            lb.grid(row=r, column=2, sticky="w")
            self.ref[key] = lb
        row = ttk.Frame(box)
        row.grid(row=len(self.core.units), column=0, columnspan=3, sticky="w", pady=(3, 0))
        ttk.Button(row, text="가장 새 지도로 모두 고르기", command=self.newest).pack(side="left")
        ttk.Button(row, text="목록 새로 고침", command=self.refresh).pack(side="left", padx=4)
        ttk.Checkbutton(row, text="다른 장갑에서 만든 지도도 보이기", variable=self.app.other, command=self.refresh).pack(side="left")

    def refresh(self):
        for key, u in self.core.units.items():
            items = self.core.list_maps(u.glove, u.fid, other=self.app.other.get())
            vals, idx = ["(지도 없음)"] + [it["tag"] for it in items], 0
            if u.m:
                idx = next((i + 1 for i, it in enumerate(items) if os.path.normcase(it["path"]) == os.path.normcase(u.m_path)), -1)
                if idx < 0:                                   # 고른 지도가 목록에 없음 (다른 장갑의 것 등) → 맨 뒤에 붙여 보여 준다
                    items = items + [dict(path=u.m_path, tag="(고른 지도) " + u.m_tag)]
                    vals.append(items[-1]["tag"])
                    idx = len(vals) - 1
            self.items[key] = items
            self.cb[key]["values"] = vals
            self.cb[key].current(idx)

    def pick(self, key):
        i = self.cb[key].current()
        path = "" if i <= 0 else self.items[key][i - 1]["path"]
        if self.core.select_map(key, path):
            u = self.core.units[key]
            self.core.msg = f"{u.label}: " + (f"지도 '{u.m_tag}' 를 골랐습니다" if u.m else "지도 없음") + ("   (장갑을 다시 꼈으면 '0점 맞추기')" if u.m else "")
        self.refresh()

    def newest(self):
        """손가락마다 가장 새 지도를 고른다 (사용자 이름을 적어 두었으면 그 이름으로 만든 것 중에서)."""
        who = self.app.user_name()
        n = 0
        for key, u in self.core.units.items():
            items = self.core.list_maps(u.glove, u.fid, other=self.app.other.get())
            mine = [it for it in items if who and f"] {who}  " in it["tag"]]
            pickd = (mine or items)[:1]
            if pickd and self.core.select_map(key, pickd[0]["path"]):
                n += 1
        self.refresh()
        if self.core.mode == "idle":
            self.core.msg = f"가장 새 지도를 골랐습니다 ({n}/{len(self.core.units)} 손가락)" + (f" — 이름 '{who}' 로 만든 것이 있으면 그것부터" if who else "") + "  → 장갑을 다시 꼈으면 '0점 맞추기'"

    def keys(self):
        return [k for k in self.core.units if self.app.use[k].get()]

    def tick(self):
        for key, u in self.core.units.items():
            t, col = REF_SHORT[u.ref] if u.m else ("", COL["sub"])
            if self.ref[key].cget("text") != t:
                self.ref[key].config(text=t, fg=col)


# ═══════════════════════════════════════════════════════ ① 비전
class TabVision(Tab):
    title = "① 비전"

    def build(self):
        ttk = self.ttk
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        ttk.Button(left, text="비전 켜기", command=self.app.vision).pack(anchor="w")
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=300, text=(
            "비전이 손가락을 잘 보고 있는지 확인하는 곳입니다.\n\n"
            "1. '비전 켜기' (카메라가 열릴 때까지 10 초쯤)\n"
            "2. 손을 편 채 비전 창에서 O  (그 자세가 0°)\n"
            "3. 손가락을 굽혔다 펴 보며 오른쪽 그래프가 끊기지 않고\n   따라오는지 봅니다.\n\n"
            "· '쓸 수 있음' 이 초록이면 그 값은 0점 맞추기와 보정에 쓰입니다.\n"
            "· 마커가 가려지면 회색으로 바뀌고 그동안은 엔코더만으로 움직입니다\n   (움직임은 계속됩니다).\n"
            "· 최근 20 초 가운데 쓸 수 있었던 비율이 낮으면 카메라 각도나\n   조명을 바꿔 보세요.\n\n"
            "오른쪽 끝의 '비전 상태' 칸에서 마커 하나하나가 보이는지 볼 수 있습니다.")).pack(anchor="w", pady=10)
        self.cv = self.canvas(self.frame)

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        W, H = self.size(cv)
        us = list(core.units.values())
        rh = clamp((H - 20) / max(1, len(us)), 80, 190)
        snap_hz = getattr(core.rig.rx, "hz", 0.0)
        y = 8
        for u in us:
            ok = bool(u.vok)
            deg = u.f.est.raw_deg
            hist = list(u.h20)
            n_ok = sum(1 for r in hist if r[C.H_VDEG] == r[C.H_VDEG])
            cv.create_text(10, y + 10, anchor="w", font=(FONT, 11, "bold"), text=u.label + (f"  ({u.role})" if u.role else ""))
            cv.create_text(10, y + 34, anchor="w", font=(FONT, 10, "bold"), fill=COL["ok"] if ok else COL["grey"],
                           text="● 쓸 수 있음" if ok else "○ " + (core.vision_why(u) or "값 없음"))
            cv.create_text(10, y + 58, anchor="w", font=("Consolas", 16, "bold"), fill=COL["ink"] if ok else COL["grey"], text=("—" if deg != deg else f"{deg:5.0f}°"))
            sub = f"최근 20 초 중 {100.0 * n_ok / len(hist):.0f} %" if hist else ""
            if u.m and C.vis_known(u.m):
                qv = C.vis_q(u.m, u.vis.deg) if ok else NAN
                sub += "\n지도 기준 굽힘 " + deg_txt(qv)
            cv.create_text(10, y + 76, anchor="nw", font=(FONT, 9), fill=COL["sub"], text=sub)
            pts = [(r[C.H_T], r[C.H_VDEG]) for r in hist]
            vs = [v for _, v in pts if v == v]
            lo, hi = (min(vs + [0.0]) - 10.0, max(vs + [60.0]) + 10.0)
            GA.chart(cv, 190, y + 16, W - 210, rh - 34, [(pts, COL["target"], 2, None)], core.clock, 20.0, lo, hi,
                     title="비전이 본 관절 각도 합 [°]  (끊긴 곳 = 못 쓴 구간)", labels=(f"{lo:.0f}", f"{hi:.0f}"), zero=0.0)
            y += rh
        cv.create_text(W - 10, 6, anchor="ne", font=("Consolas", 9), fill=COL["sub"], text=f"비전 {snap_hz:.0f} Hz")


# ═══════════════════════════════════════════════════════ ② 모터
class TabMotor(Tab):
    title = "② 모터"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        top = ttk.Frame(self.frame)
        top.pack(fill="x")
        ttk.Label(top, text="감는 힘", font=(FONT, 10)).pack(side="left")
        self.T = tk.DoubleVar(value=1.5)
        self.Tt = tk.StringVar(value="1.5 N")
        tk.Scale(top, from_=0.5, to=5.0, resolution=0.1, orient="horizontal", variable=self.T, showvalue=False, length=200,
                 command=lambda v: self.Tt.set(f"{float(v):.1f} N")).pack(side="left", padx=4)
        ttk.Label(top, textvariable=self.Tt, font=("Consolas", 11, "bold"), width=6).pack(side="left")
        ttk.Button(top, text="자동 점검 (모터 하나씩 감았다 풀기)", command=self.auto).pack(side="left", padx=8)
        ttk.Button(top, text="엔코더 값 모두 0", command=core.enc_zero_all).pack(side="left")
        ttk.Button(top, text="정지", command=self.stop).pack(side="left", padx=8)
        tb = ttk.Frame(self.frame)
        tb.pack(fill="x", pady=(8, 4))
        heads = ("출력", "모터", "이름", "DAQ (출력 / 엔코더)", "엔코더 [°]", "속도 [°/s]", "힘 지령 [N]", "출력 [V]", "누르는 동안", "", "자동 점검")
        for c, t in enumerate(heads):
            ttk.Label(tb, text=t, font=(FONT, 9, "bold"), foreground=COL["sub"]).grid(row=0, column=c, padx=5, sticky="w")
        self.rows = []
        specs = core.rig.hw.MOTOR_SPECS
        r = 1
        for key, u in core.units.items():
            for i, (m, nm) in enumerate(((u.f.flex, "FLEX (굽힘 줄)"), (u.f.ext, "EXT (폄 줄)"))):
                sp = specs.get(m.key, {})
                led = tk.Canvas(tb, width=18, height=18, highlightthickness=0)
                led.grid(row=r, column=0, padx=5)
                dot = led.create_oval(3, 3, 15, 15, fill="#cfcfcf", outline="#888888")
                tk.Label(tb, text=f"{sp.get('id', '?')}", font=("Consolas", 12, "bold"), width=3).grid(row=r, column=1)
                tk.Label(tb, text=f"{u.label} {nm}", font=(FONT, 10), fg=COL["flex"] if i == 0 else COL["ext"], anchor="w", width=20).grid(row=r, column=2, sticky="w")
                tk.Label(tb, text=f"{sp.get('ao', '?')} / {sp.get('ci', '?')}", font=("Consolas", 9), fg=COL["sub"]).grid(row=r, column=3, sticky="w", padx=5)
                vs = [tk.StringVar() for _ in range(5)]
                for c, v in enumerate(vs[:4]):
                    tk.Label(tb, textvariable=v, font=("Consolas", 11), width=9, anchor="e").grid(row=r, column=4 + c, padx=3)
                for c, (txt, act, col) in enumerate((("감기", "wind", COL["flex"]), ("풀기", "pay", COL["grey"]))):
                    b = tk.Button(tb, text=txt, width=6, bg=col, fg="white", font=(FONT, 9, "bold"), activebackground=col, activeforeground="white")
                    b.grid(row=r, column=8 + c, padx=2, pady=1)
                    b.bind("<ButtonPress-1>", lambda e, k=key, j=i, a=act: self.press(k, j, a))
                    b.bind("<ButtonRelease-1>", lambda e, k=key, j=i: core.mtest(k, j, 0))
                res = tk.Label(tb, textvariable=vs[4], font=(FONT, 9), anchor="w", width=34)
                res.grid(row=r, column=10, sticky="w", padx=5)
                self.rows.append(dict(key=key, i=i, m=m, led=led, dot=dot, vs=vs, res=res))
                r += 1
            ttk.Separator(tb, orient="horizontal").grid(row=r, column=0, columnspan=11, sticky="ew", pady=2)
            r += 1
        n = len(self.rows)
        ttk.Label(self.frame, justify="left", font=(FONT, 9), foreground=COL["sub"], text=(
            f"시작 설정에서 고른 장갑 · 손가락의 모터 {n}개가 보입니다 (장갑 2개 · 손가락 3개를 모두 고르면 12개).\n"
            "· 감기 / 풀기: 버튼을 누르고 있는 동안만 그 모터가 움직입니다. 감기는 위의 힘까지 천천히 올라가고 (3 N/s), 풀기는 약하게 (0.5 N) 풉니다.\n"
            "· 엔코더 값이 변하면 엔코더가 살아 있는 것, 출력 [V] 가 0 이 아니면 DAQ 로 지령이 나가는 것입니다. 힘 지령은 나가는데 엔코더가 그대로면 모터 전원 · 드라이버 · 줄을 확인하세요.\n"
            "· 손가락은 보통 2~3 N 부터 움직이기 시작합니다. 장갑을 낀 채라면 감는 힘을 2 N 아래로 두면 늘어진 줄만 감깁니다.\n"
            "· '엔코더 값 모두 0' 을 누르면 지도와 맞춰 둔 0점도 지워집니다 (움직이기 전에 '0점 맞추기' 를 다시).")).pack(anchor="w", pady=6)
        self.seq, self.cur, self.auto_on = [], None, False

    def shown(self):
        self.core.mtest_session(True)

    def press(self, key, i, act):
        if self.ok():
            if self.core.mode == "idle":
                self.core.set_user(self.app.user_name())
            self.core.mtest(key, i, "pay" if act == "pay" else float(self.T.get()))

    def stop(self):
        self.auto_on, self.seq, self.cur = False, [], None
        self.core.stop("정지")

    # 자동 점검: 모터 하나씩 1 초 감고 0.8 초 푼다 → 엔코더가 변했는지, 출력 전압이 나왔는지
    def auto(self):
        if not self.ok() or self.auto_on:
            return
        if self.core.mode != "idle":
            self.core.msg = "먼저 '정지'"
            return
        for row in self.rows:
            row["vs"][4].set("")
        self.core.set_user(self.app.user_name())
        self.core.mtest_session(True)
        self.seq, self.auto_on = list(self.rows), True
        self._next()

    def _next(self):
        core = self.core
        if not self.auto_on or core.rig.estop or not self.seq:
            if self.auto_on and not self.seq:
                bad = sum(1 for r in self.rows if r["vs"][4].get().startswith("✗"))
                core.msg = "자동 점검 끝 — " + ("모든 모터의 엔코더와 출력이 확인됐습니다" if not bad else f"확인이 필요한 모터 {bad}개 (표의 ✗)")
            self.auto_on, self.cur = False, None
            return
        row = self.seq.pop(0)
        self.cur = dict(row=row, d0=row["m"].deg, lo=row["m"].deg, hi=row["m"].deg, v=0.0)
        core.mtest(row["key"], row["i"], float(self.T.get()))
        self.frame.after(1000, self._pay)

    def _pay(self):
        if not self.auto_on or self.cur is None:
            return
        row = self.cur["row"]
        self.core.mtest(row["key"], row["i"], "pay")
        self.frame.after(800, self._done)

    def _done(self):
        if not self.auto_on or self.cur is None:
            return
        c, row = self.cur, self.cur["row"]
        self.core.mtest(row["key"], row["i"], 0)
        move = c["hi"] - c["lo"]
        enc_ok, out_ok = move >= 3.0, (c["v"] >= 0.02 or self.core.sim)
        row["vs"][4].set(("✓" if (enc_ok and out_ok) else "✗") + f" 엔코더 {move:.0f}° 변함" + ("" if enc_ok else " (안 변함)")
                         + (f", 출력 최대 {c['v']:.2f} V" if c["v"] == c["v"] and not self.core.sim else "") + ("" if out_ok else " (출력 없음)"))
        row["res"].config(fg=COL["ok"] if (enc_ok and out_ok) else COL["bad"])
        self.cur = None
        self.frame.after(700, self._next)

    def tick(self):
        core = self.core
        for row in self.rows:
            m = row["m"]
            v = core.volt(m)
            vs = row["vs"]
            vs[0].set(f"{m.deg:8.1f}")
            vs[1].set(f"{m.vel:7.0f}")
            vs[2].set(f"{m.applied_N:+6.2f}")
            vs[3].set("—" if v != v else f"{v:+6.3f}")
            on = abs(m.applied_N) > 0.02
            row["led"].itemconfig(row["dot"], fill=(COL["flex"] if m.applied_N > 0 else COL["warn"]) if on else "#cfcfcf")
        c = self.cur
        if c:
            m = c["row"]["m"]
            c["lo"], c["hi"] = min(c["lo"], m.deg), max(c["hi"], m.deg)
            v = core.volt(m)
            if v == v:
                c["v"] = max(c["v"], abs(v))


# ═══════════════════════════════════════════════════════ ③ 캘리브레이션
class TabCal(Tab):
    title = "③ 캘리브레이션"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        fr = ttk.LabelFrame(left, text="1. 사용자 이름 (지도 · 기록 파일 이름에 붙습니다)", padding=4)
        fr.pack(anchor="w", fill="x")
        ttk.Entry(fr, textvariable=self.app.user, width=16, font=(FONT, 11)).pack(side="left")
        ttk.Label(fr, text="  환자는 이름 대신 P1 같은 코드로", font=(FONT, 9), foreground=COL["sub"]).pack(side="left")
        box = ttk.LabelFrame(left, text="2. 손가락 (지도는 손가락마다 따로 만들고 따로 저장합니다)", padding=4)
        box.pack(anchor="w", fill="x", pady=6)
        self.sel = {}
        for r, (glove, hand) in enumerate(self.cfg.gloves):
            role = next((u.role for u in core.units.values() if u.glove == glove), "")
            ttk.Label(box, text=glove + (f" ({role})" if role else ""), font=(FONT, 9, "bold")).grid(row=r, column=0, sticky="w", padx=(2, 8))
            for c, fid in enumerate(self.cfg.fingers):
                v = tk.BooleanVar(value=True)
                ttk.Checkbutton(box, text=NAMES[fid], variable=v).grid(row=r, column=1 + c, padx=2)
                self.sel[f"{glove}_{fid}"] = v
        fr = ttk.LabelFrame(left, text="측정 설정 (모터가 굽혔다 펴는 힘 · 속도)", padding=4)
        fr.pack(anchor="w", fill="x")
        self.apply, self.reset = self.grid(fr, C.CAL_SPEC, core.CALP, "측정 설정")
        row = ttk.Frame(fr)
        row.grid(row=len(C.CAL_SPEC), column=0, columnspan=2, sticky="e")
        ttk.Button(row, text="기본값", command=lambda: self.reset(C.CAL_DEFAULT)).pack(side="left", padx=2)
        ttk.Button(row, text="적용", command=self.apply).pack(side="left")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=8)
        tk.Button(row, text="3. 모터로 측정 시작", bg=COL["target"], fg="white", font=(FONT, 11, "bold"), width=19, height=2, command=self.start).grid(row=0, column=0, padx=2, pady=2)
        tk.Button(row, text="멈춤", font=(FONT, 11, "bold"), width=17, height=2, command=lambda: core.stop("캘리브레이션")).grid(row=0, column=1, padx=2, pady=2)
        tk.Button(row, text="4. 지도 저장 (체크한 손가락)", bg=COL["flex"], fg="white", font=(FONT, 11, "bold"), width=24, height=2, command=self.save).grid(row=1, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        ttk.Button(row, text="(예비) 손으로 굽혔다 펴는 측정 시작", command=lambda: self.start("hand")).grid(row=2, column=0, columnspan=2, sticky="w", padx=2, pady=(2, 0))
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=400, text=(
            "모터가 한 손가락씩 최대 힘까지 천천히 굽혔다 폅니다 (손가락 하나에 1 분쯤). 손은 힘을 빼고 가만히, 마커가 카메라에 보이게.\n"
            "순서: 줄을 팽팽하게 → 살살 펴기 → 굽히기 (최대 힘에서 잠깐 버팀) → 힘 내리고 쉼 → 펴기 (다 펴지면 바로 멈춤) → 힘 내림.\n"
            "· 스스로 못 펴는 손은 처음 '살살 펴기' 때 옆에서 펴서 잡아 주었다가, '기준을 잡는 중' 안내가 나오면 놓습니다.\n"
            "· 다 끝나면 저절로 멈추고 지도가 그려집니다 → 선이 매끄러우면 '지도 저장'. 아프거나 이상하면 바로 '멈춤' (또는 비상정지).\n"
            "· 잘 안 된 손가락은 체크를 풀고 저장한 뒤, 그 손가락만 체크해서 다시 하면 됩니다.\n"
            "· 당기지 않는 줄은 0 N 으로 두고, 펴는 동안 FLEX 는 모터가 풀어 줍니다 (12/16 과 같음). 쉬는 동안은 두 줄 다 0 N.\n"
            "· 굽힘(가로축): 굽힐 때는 EXT 엔코더, 펼 때는 비전이 보인 구간만 잽니다. 비전은 편 자세의 각도도 적어 둡니다 (0점 맞추기에 필요).\n"
            "· (예비) 손으로 측정: 사람이 굽혔다 펴고 모터는 감기는 줄만 약하게 감습니다. 서너 번 한 뒤 '멈춤' → '지도 저장'.\n"
            f"저장: {os.path.basename(core.map_dir)} 폴더에  이름_날짜_trial_N_장갑_손가락.json")).pack(anchor="w")
        self.txt = tk.Text(left, width=58, height=9, font=(FONT, 8), wrap="word", background="#f6f7f9", relief="flat")
        self.txt.pack(anchor="w", pady=6, fill="both", expand=True)
        self.shown_report = None
        self.cv = self.canvas(self.frame)
        self.pts, self.live, self.t_pts, self.t_draw = {}, {}, 0.0, 0.0
        self.saved = {}

    def keys(self):
        return [k for k, v in self.sel.items() if v.get()]

    def start(self, method="motor"):
        if not self.ok():
            return
        self.apply()
        keys = self.keys()
        if self.core.start_cal(keys, self.app.user_name(), method=method):
            for k in keys:
                self.pts.pop(k, None)
                self.live.pop(k, None)
                self.saved.pop(k, None)
            self.app.save_settings()

    def save(self):
        done = self.core.save_cal(self.keys())
        for fn in done:
            for k in self.core.units:
                if fn.endswith(f"_{k}.json"):
                    self.saved[k] = fn
        if done:
            self.app.refresh_maps()

    def tick(self):
        core, now = self.core, time.time()
        if core.report != self.shown_report:
            self.shown_report = core.report
            self.txt.config(state="normal")
            self.txt.delete("1.0", "end")
            self.txt.insert("1.0", core.report or "결과가 여기에 나옵니다.")
            self.txt.config(state="disabled")
        cal = core.mode == "cal"
        if cal and now - self.t_pts > 0.4:                    # 측정 점은 0.4 초마다 다시 계산 (기록을 500 개로 솎아서)
            self.t_pts = now
            sub = {}
            with core.rig.lock:
                cs = core.cs
                if cs and (cs["method"] == "motor" or cs["ph"] == "move"):
                    for u in cs["units"]:
                        rows = cs["rows"][u.key]
                        if rows:
                            sub[u.key] = rows[::max(1, len(rows) // 500)] + rows[-1:]
            for key, rows in sub.items():
                self.pts[key], self.live[key] = live_points(rows)
        if now - self.t_draw < (0.25 if cal else 0.6):
            return
        self.t_draw = now
        cv = self.cv
        cv.delete("all")
        W, H = self.size(cv)
        us = [u for u in core.units.values() if self.sel[u.key].get()] or list(core.units.values())
        rh = clamp((H - 28) / max(1, len(us)), 100, 320)
        with core.rig.lock:
            cs = core.cs
            st = {k: dict(v) for k, v in cs["st"].items()} if cs else {}
            prev = {k: v[0] for k, v in core.preview.items()}
        y = 6
        for u in us:
            m, note, col = None, "", COL["sub"]
            if u.key in prev:
                m, note, col = prev[u.key], "지도를 만들었습니다 — 아직 저장 전  → '지도 저장'", COL["target"]
            elif u.key in self.saved:
                m, note, col = u.m, "저장됨: " + self.saved[u.key], COL["ok"]
            elif cal and u.key in st:
                if cs and cs["method"] == "motor":
                    note = st[u.key].get("note", "")
                    col = COL["now"] if cs.get("u") is u else (COL["ok"] if st[u.key].get("done") and st[u.key].get("ok") else COL["sub"])
                else:
                    note = f"측정 중 — 굽혔다 편 횟수 {st[u.key]['n']}" if cs and cs["ph"] == "move" else "0점 잡는 중 — 손가락을 편 채 가만히"
                    col = COL["now"]
            elif u.m:
                note = "(지금 고른 지도: " + u.m_tag + ")"
                m = u.m if u.key not in self.pts else None
            live = self.live.get(u.key) if (cal and u.key in st) else None
            cv.create_text(8, y + 10, anchor="w", font=(FONT, 11, "bold"), text=u.label + (f"  ({u.role})" if u.role else ""))
            cv.create_text(150, y + 10, anchor="w", font=(FONT, 9, "bold" if col != COL["sub"] else "normal"), fill=col, text=note)
            cv.create_text(W - 8, y + 10, anchor="e", font=("Consolas", 9), fill=COL["sub"], text=f"FLEX {u.f.flex.deg:7.0f}°   EXT {u.f.ext.deg:7.0f}°")
            draw_maps(cv, 40, y + 36, W - 56, rh - 62, m, pts=self.pts.get(u.key), live=live, small=rh < 150)
            y += rh
        cv.create_text(8, H - 4, anchor="sw", font=(FONT, 8), fill=COL["sub"],
                       text="가로 = 굽힘 (0° = 편 자세, 90° = 이번에 가장 많이 굽힌 자세. 엔코더로 잡은 값),  세로 = 엔코더 (스풀 각도).  옅은 점 = 측정 값 (도중에는 어림),  굵은 선 = 만든 지도")


# ═══════════════════════════════════════════════════════ ④ 자유 움직임
class TabFree(Tab):
    title = "④ 자유 움직임"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        self.maps = MapPicker(self, left)
        self.maps.box.pack(anchor="w", fill="x")
        fr = ttk.LabelFrame(left, text="지도 따라가기 (두 줄을 지도 자리로 보내는 힘.  ⑤ ⑦ 탭에도 같이 적용)", padding=4)
        fr.pack(anchor="w", fill="x", pady=6)
        self.apply, self.reset = self.grid(fr, C.RUN_SPEC, core.P, "따라가기 값")
        row = ttk.Frame(fr)
        row.grid(row=len(C.RUN_SPEC), column=0, columnspan=2, sticky="e", pady=(2, 0))
        ttk.Button(row, text="기본값", command=lambda: self.reset(C.RUN_DEFAULT)).pack(side="left", padx=2)
        ttk.Button(row, text="적용", command=self.apply).pack(side="left")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=4)
        tk.Button(row, text="0점 맞추기", font=(FONT, 11, "bold"), width=12, height=2, command=self.zero).pack(side="left", padx=2)
        tk.Button(row, text="움직임 시작", bg=COL["target"], fg="white", font=(FONT, 11, "bold"), width=14, height=2, command=self.start).pack(side="left", padx=2)
        tk.Button(row, text="정지", bg="#555555", fg="white", font=(FONT, 11, "bold"), width=10, height=2, command=lambda: core.stop("정지")).pack(side="left", padx=2)
        row = ttk.Frame(left)
        row.pack(anchor="w")
        ttk.Button(row, text="0점 지우기 (12/20 처럼 시작할 때 편 자세로)", command=self.unzero).pack(side="left", padx=2)
        # (12/21) 지나간 길: 움직이는 동안 굽힘 → 엔코더 값이 지나간 자리를 지도 그림 위에 계속 그린다 (화면 표시만. 제어와 기록은 그대로)
        self.trail = Trail()
        self.trail_on = tk.BooleanVar(value=False)
        self.trail_x = tk.StringVar(value="enc")
        self.was_run = False
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=(6, 0))
        tk.Checkbutton(row, text="지나간 길 그리기 (굽힘 → 엔코더)", variable=self.trail_on, indicatoron=False, font=(FONT, 10, "bold"), padx=8, pady=4,
                       selectcolor="#ffe082").pack(side="left", padx=2)
        ttk.Button(row, text="길 지우기", command=self.trail.clear).pack(side="left", padx=2)
        row = ttk.Frame(left)
        row.pack(anchor="w")
        ttk.Label(row, text="가로축:", font=(FONT, 9)).pack(side="left", padx=(4, 2))
        ttk.Radiobutton(row, text="엔코더로 읽은 굽힘 (제어가 쓰는 값)", variable=self.trail_x, value="enc").pack(side="left")
        ttk.Radiobutton(row, text="비전이 본 굽힘", variable=self.trail_x, value="vis").pack(side="left", padx=6)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=440, text=(
            "순서: 지도 고르기 → (값 조정 · 적용) → 손가락을 쫙 편 채 '움직임 시작' → 정지      (0점 맞추기는 골라서 씁니다)\n"
            "· (12/21) '지나간 길 그리기' 를 켜면 굽혔다 폈다 하는 동안 엔코더 값이 지나간 자리가 지도 그림 위에 가는 진한 선으로 쌓입니다 (연한 굵은 선 = 지도). "
            "여러 번 반복한 선이 서로 겹치면 반복해도 같은 값이 나오는 것입니다. '움직임 시작' 을 새로 누르면 지워집니다. 값은 켜든 끄든 기록 파일 (자유움직임_….csv) 에 모두 남습니다.\n"
            "  가로축 '엔코더로 읽은 굽힘' 에서는 손가락에 끌려 나가는 쪽 줄이 늘 지도 선 위에 있습니다 (그 줄로 굽힘을 읽기 때문) → 볼 것은 감기는 쪽 줄입니다. "
            "'비전이 본 굽힘' 은 엔코더와 따로 잰 값이라 두 줄 모두 볼 수 있지만, 비전이 잘 보일 때만 믿을 수 있습니다.\n"
            "· (12/21) '0점 맞추기' 를 누르면 비전이 본 굽힘에 맞게 손가락마다 엔코더를 옮기고, 그 뒤의 시작은 그 엔코더를 그대로 씁니다 (시작할 때 편 자세로 다시 맞추지 않음). "
            "누르지 않았거나 '0점 지우기' 를 누르면 아래 12/20 방식 그대로입니다. 비전에 안 보였거나 지도에 비전 값이 없는 손가락은 12/20 방식으로 남습니다.\n"
            "· (12/20 밤) '움직임 시작' 을 누르면 항상, 줄을 팽팽하게 한 그 자세를 편 자세로 보고 엔코더를 지도에 맞춥니다 (3~4 초. 비전 안 씀). "
            "→ 반드시 손가락을 쫙 편 채 힘을 빼고 시작하세요. 굽은 채 시작하면 전체가 그만큼 어긋납니다 (알 수 있을 때는 ⚠ 로 알려 줍니다).\n"
            "· (12/20 밤 2) 두 장갑 모두 굽힘을 엔코더와 지도로 읽습니다. 스스로 굽히면 EXT 줄이, 펴면 FLEX 줄이 손가락에 끌려 나가고 그 엔코더가 곧 굽힘입니다 "
            "(끌려 나가는 줄에는 모터 힘을 걸지 않습니다). 짧아지는 쪽 줄은 약한 힘으로 거둡니다. 아래 '비전으로 읽고' 로 시작하는 설명은 힘 전달 실험에만 해당합니다.\n"
            "· 비전은 시작할 때 본 각도를 편 자세로 삼고, 0.5 초 넘게 이어서 보이며 엔코더 값과 맞을 때만 천천히 (2 초) 보정에 씁니다. 안 보여도 그대로 움직입니다.\n"
            "· 감는 힘은 '팽팽한 것으로 보는 힘' 까지만 나갑니다 (감는 힘 상한이 더 커도). 늘어진 줄의 스풀이 혼자 빨리 돌면 약하게만 다뤄 튀지 않게 합니다.\n"
            "· 움직이는 동안 (12/16 과 같은 방식): 굽힘은 비전으로 읽고, 두 줄 모두 그 굽힘에서 지도가 말하는 자리를 따라갑니다 — 감기는 줄은 감고, 길어지는 줄은 모터가 풀어 줍니다 (걸어 두는 힘 없음). "
            "굽힐 때는 굽힘 지도, 펼 때는 폄 지도를 따릅니다.\n"
            "· 굽힘 값은 비전 값을 고르게 해서 씁니다 (한두 프레임 튀는 값은 버리고, 한 번에 뛰지 못하게 빠르기를 제한). 그래서 0.1 초쯤 늦게 따라옵니다.\n"
            "· 비전이 잠깐(0.3 초 안) 안 보이면 목표를 그대로 두고 버팁니다. 더 오래 안 보이면 (또는 편 자세 · 다 굽힌 자세를 11° 넘게 벗어난 값이면) 12/16 처럼 두 줄의 힘을 0 으로 합니다.\n"
            "· 굽힘 지도 ↔ 폄 지도는 손가락이 4° 넘게 되돌아가야 바뀌기 시작합니다 (작은 흔들림으로 목표가 뛰지 않게). 풀어 주는 쪽은 빨리, 감는 쪽은 천천히 넘어갑니다.\n"
            f"· 감는 힘 상한이 {C.F_WARN:g} N 보다 크면 모터가 손가락을 스스로 움직일 수 있습니다 → 실제 손에서는 낮은 값부터 올려 보세요.\n"
            "· 멈춘 채 '팽팽한 것으로 보는 힘' 넘게 당기고 있으면 그 자세의 목표를 그 자리로 내려 힘을 뺍니다 (그 사람의 '움직이기 시작한 힘' 의 80 % 를 넘지 않게 자동으로 낮춥니다).\n"
            "· 그림에서 ◀ 지금 표시가 붙은 칸이 지금 따르는 지도입니다. 두 점이 선 위에 있으면 잘 따라가는 것입니다.\n"
            "· 값은 움직이는 중에 바꾸고 '적용' 해도 됩니다.")).pack(anchor="w", pady=4)
        self.cv = self.canvas(self.frame)

    def shown(self):
        self.maps.refresh()

    def zero(self):
        if self.ok():
            self.core.set_user(self.app.user_name())
            self.core.start_zero(self.maps.keys())

    def unzero(self):
        self.core.clear_zero(self.maps.keys())

    def start(self):
        if self.ok():
            self.apply()
            self.core.set_user(self.app.user_name())
            self.core.start_run(self.maps.keys())

    def tick(self):
        cv, core = self.cv, self.core
        self.maps.tick()
        cv.delete("all")
        W, H = self.size(cv)
        run = core.mode == "run"
        us = [u for u in core.units.values() if self.app.use[u.key].get()] or list(core.units.values())
        if run:
            us = list(core.active)
        if run and not self.was_run:                          # 새로 시작 → 지나간 길을 지운다 (0점이 달라질 수 있다)
            self.trail.clear()
        self.was_run = run
        tr_on = self.trail_on.get()
        for u in core.units.values():                         # 끈 동안에도 '어디까지 읽었는지' 는 따라간다 → 켠 뒤의 것만 그린다
            if tr_on:
                self.trail.feed(u)
            elif u.h20:
                self.trail.t[u.key] = u.h20[-1][C.H_T]
        tx = 1 if self.trail_x.get() == "vis" else 0
        rh = clamp((H - 10) / max(1, len(us)), 104, 300)
        cw = max(150, int(W * 0.26))                           # 오른쪽 시간 그래프의 폭
        y = 6
        for u in us:
            on = run and core.ph == "go" and u in core.active
            cv.create_text(8, y + 10, anchor="w", font=(FONT, 11, "bold"), text=u.label + (f"  ({u.role})" if u.role else ""))
            if on:
                w = u.wi                                           # 지금 감기는 쪽 줄
                s = u.st
                rm = f"{math.sqrt(s['s'] / s['n']):.0f}°" if s["n"] > 20 else "—"
                rd = {"vis": "비전", "hold": "비전 안 보임 (힘 0)", "enc": "엔코더와 지도"}.get(u.src, "—")
                cv.create_text(152, y + 10, anchor="w", font=("Consolas", 15, "bold"), fill=COL["now"], text=f"굽힘 {deg_txt(u.q)}")
                cv.create_text(262, y + 10, anchor="w", font=(FONT, 10, "bold"), fill=COL["target"], text=DIR_KO[u.dir])
                e = u.e[w]
                cv.create_text(W - 8, y + 10, anchor="e", font=(FONT, 9), fill=COL["sub"],
                               text=f"굽힘: {rd} · 감기는 줄이 목표까지 남은 각도 {'—' if e != e else f'{e:+.0f}°'} (평균 {rm})")
                live = (u.qv if (tx and u.vok) else (NAN if tx else u.q), u.f.flex.deg, u.f.ext.deg, u.dir)
            else:
                t, col = REF_SHORT[u.ref] if u.m else ("지도를 고르세요", COL["bad"])
                cv.create_text(152, y + 10, anchor="w", font=(FONT, 10), fill=col, text=t + ("   줄을 팽팽하게 하는 중" if (run and u in core.active) else ""))
                live = None
            tr = self.trail.get(u.key) if tr_on else None
            if tr_on:
                cv.create_text(40, y + rh - 8, anchor="w", font=(FONT, 8), fill=COL["sub"],
                               text=f"지나간 길: 방향을 바꾼 횟수 {self.trail.turns.get(u.key, 0)} · 가로축 = " + ("비전이 본 굽힘" if tx else "엔코더로 읽은 굽힘")
                                    + "   (연한 굵은 선 = 지도, 진한 가는 선 = 지나간 길)")
            draw_maps(cv, 40, y + 36, W - 56 - cw - 30, rh - 62, u.m, live=live, small=rh < 150, trail=tr, tx=tx)
            hist = list(u.h20)[::2]
            GA.chart(cv, W - cw - 8, y + 36, cw, rh - 62,
                     [([(r[C.H_T], r[C.H_QV] * Q_DEG) for r in hist], "#90caf9", 1, None), ([(r[C.H_T], r[C.H_Q] * Q_DEG) for r in hist], COL["now"], 2, None)],
                     core.clock, 20.0, -30.0, 100.0, title="굽힘 [°]  (하늘 = 비전)", labels=("-30", "100"), zero=0.0)
            y += rh


# ═══════════════════════════════════════════════════════ ⑤ 양방향
class TabLink(Tab):
    title = "⑤ 양방향"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core, check = self.core, self.app.kind == "check"
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        two = len(self.cfg.gloves) > 1
        self.kind = tk.StringVar(value="virtual" if (check and not two) else "pair")
        if check:
            fr = ttk.LabelFrame(left, text="1. 방식", padding=4)
            fr.pack(anchor="w", fill="x")
            ttk.Radiobutton(fr, text="가상용 (상대 = 화면에서 넣는 각도. 혼자 점검)", value="virtual", variable=self.kind, command=self.mode_changed).pack(anchor="w")
            ttk.Radiobutton(fr, text="양방향 (상대 = 다른 장갑을 낀 사람)", value="pair", variable=self.kind, command=self.mode_changed).pack(anchor="w")
        self.maps = MapPicker(self, left)
        self.maps.box.pack(anchor="w", fill="x", pady=(4, 0))
        fr = ttk.LabelFrame(left, text="연결 값   힘 = K × (상대 굽힘 − 내 굽힘) + B × (상대 속도 − 내 속도)     굽힘 1 = 90°", padding=4)
        fr.pack(anchor="w", fill="x", pady=4)
        spec = [("K1", "K — 내 장갑이 받는 힘 (양방향: 환자 장갑) [N]"), ("B1", "B — 내 장갑 (양방향: 환자 장갑) [N·s]"),
                ("K2", "K — 상대 장갑이 받는 힘 (양방향: 치료사 장갑) [N]"), ("B2", "B — 상대 장갑 (양방향: 치료사 장갑) [N·s]"),
                ("f_max", "연결 힘 상한 [N] (최대 15. 측정 때의 최대 힘도 넘지 않음)"), ("dz_gain", "보상 비율 (0~1): 그 자세에서 측정 때 든 힘의 이 비율"),
                ("q_under", "굽힘 0 보다 더 펴지게 허용 [°] (0~27. 두 장갑 같음. 0 = 12/20 처럼)")]
        self.apply0, self.reset = self.grid(fr, spec, core.L, "연결 값")
        self.dz = tk.BooleanVar(value=bool(core.L["dz_on"]))
        ttk.Checkbutton(fr, text="비선형성 보상 켜기 (두 장갑 같은 규칙: 자세마다 측정 때 든 힘의 일부를 더함. 손가락이 연결 힘을 거슬러 움직이는 동안은 뺌)", variable=self.dz).grid(row=len(spec), column=0, columnspan=2, sticky="w")
        row = ttk.Frame(fr)
        row.grid(row=len(spec) + 1, column=0, columnspan=2, sticky="e")
        ttk.Button(row, text="기본값", command=self.defaults).pack(side="left", padx=2)
        ttk.Button(row, text="적용", command=self.apply).pack(side="left")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=2)
        bt = dict(font=(FONT, 10, "bold"), height=2)
        tk.Button(row, text="0점 맞추기", width=10, command=self.zero, **bt).pack(side="left", padx=2)
        tk.Button(row, text="연결 없음\n(자유 움직임만)", width=13, command=self.free, **bt).pack(side="left", padx=2)
        self.b_virtual = self.b_pair = None
        if check:
            self.b_virtual = tk.Button(row, text="가상용 시작", width=10, bg=COL["target"], fg="white", command=lambda: self.link("virtual"), **bt)
            self.b_virtual.pack(side="left", padx=2)
        self.b_pair = tk.Button(row, text="양방향 시작", width=10, bg=COL["target"], fg="white", command=lambda: self.link("pair"), **bt)
        self.b_pair.pack(side="left", padx=2)
        tk.Button(row, text="정지", width=6, bg="#555555", fg="white", command=lambda: core.stop("정지"), **bt).pack(side="left", padx=2)
        row = ttk.Frame(left)
        row.pack(anchor="w")
        ttk.Button(row, text="0점 지우기 (12/20 처럼 시작할 때 편 자세로)", command=self.unzero).pack(side="left", padx=2)
        self.vbox = None
        if check:
            vb = self.vbox = ttk.LabelFrame(left, text="가상 상대의 각도  (움직이면 그쪽으로 끄는 힘이 전달됩니다)", padding=4)
            vb.pack(anchor="w", fill="x", pady=4)
            self.qp = tk.DoubleVar(value=0.0)
            self.qpt = tk.StringVar(value="0°")
            r1 = ttk.Frame(vb)
            r1.pack(fill="x")
            tk.Scale(r1, from_=0, to=90, resolution=1, orient="horizontal", variable=self.qp, showvalue=False, length=250, command=self.set_qp).pack(side="left")
            ttk.Label(r1, textvariable=self.qpt, font=("Consolas", 13, "bold"), width=5).pack(side="left", padx=4)
            for d in (0, 30, 60, 90):
                ttk.Button(r1, text=f"{d}°", width=4, command=lambda d=d: (self.qp.set(d), self.set_qp(d))).pack(side="left", padx=1)
            r2 = ttk.Frame(vb)
            r2.pack(fill="x", pady=(2, 0))
            ttk.Label(r2, text="상대가 움직이는 빠르기 [°/s]", font=(FONT, 9)).pack(side="left")
            self.vr = tk.StringVar(value=f"{core.L['v_rate'] * Q_DEG:g}")
            ttk.Entry(r2, textvariable=self.vr, width=6).pack(side="left", padx=4)
            ttk.Label(r2, text="(값을 바꾸면 '적용')", font=(FONT, 8), foreground=COL["sub"]).pack(side="left")
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=440, text=(
            "순서: " + ("방식 → " if check else "") + "지도 고르기 → 값 조정 · 적용 → 0점 맞추기(필요할 때) → 연결 없음 → 자유롭게 움직여 보고 → 연결 시작\n"
            "· (12/21) '0점 맞추기' 를 누르면 두 장갑의 손가락마다 비전이 본 굽힘에 맞게 엔코더를 옮기고, 그 뒤의 시작은 그 엔코더를 그대로 씁니다. "
            "누르지 않으면 (또는 '0점 지우기' 를 누르면) 12/20 처럼 시작할 때의 자세를 편 자세로 맞춥니다. 손가락마다 지금 어느 쪽인지는 오른쪽 이름 옆에 나옵니다.\n"
            "· 연결은 2 초에 걸쳐 올라가고, '연결 없음' 을 누르면 0.5 초에 내려갑니다 (움직임은 계속).\n"
            "· 전달되는 힘 = 모터가 두 줄에 실제로 건 힘. 당기는 쪽 줄에는 '양방향 힘 + 데드존 보상' 과 '지도 따라가기' 가운데 큰 쪽이 나갑니다.\n"
            "· (12/20 밤 2) 치료사 · 환자 장갑이 같은 규칙으로 움직입니다 (굽힘 읽기 · 줄 다루기 · 연결 힘. K, B 만 따로). 비전이 안 보여도 연결은 내려가지 않습니다. "
            "시작할 때 두 사람 모두 손가락을 쫙 편 채 힘을 빼세요.")).pack(anchor="w", pady=2)
        self.cv = self.canvas(self.frame)
        self.mode_changed()

    def shown(self):
        self.maps.refresh()

    def mode_changed(self):
        k = self.kind.get()
        if self.b_virtual is not None:
            self.b_virtual.config(state="normal" if k == "virtual" else "disabled", bg=COL["target"] if k == "virtual" else "#b0bec5")
            self.b_pair.config(state="normal" if k == "pair" else "disabled", bg=COL["target"] if k == "pair" else "#b0bec5")

    def apply(self):
        self.apply0()
        with self.core.rig.lock:
            self.core.L["dz_on"] = int(self.dz.get())
            if self.vbox is not None:
                try:
                    self.core.L["v_rate"] = clamp(float(self.vr.get()) / Q_DEG, 0.02, 3.0)
                except ValueError:
                    pass
                self.vr.set(f"{self.core.L['v_rate'] * Q_DEG:g}")
        self.app.save_params()
        self.core.msg += f",  데드존 보상 {'켬' if self.dz.get() else '끔'}"
        if self.dz.get():                                    # 어떤 값으로 보상하는지 (손가락마다: 굽힘 / 폄 [N], 어디서 온 값인지)
            us = [u for u in self.core.units.values() if u.m]
            self.core.msg += "  [" + ",  ".join(f"{u.label} {u.dz[0]:.1f} / {u.dz[1]:.1f} N ({u.dz_src})" for u in us) + "]"

    def defaults(self):
        self.dz.set(bool(C.LINK_DEFAULT["dz_on"]))
        if self.vbox is not None:
            self.vr.set(f"{C.LINK_DEFAULT['v_rate'] * Q_DEG:g}")
        self.reset(C.LINK_DEFAULT)
        self.apply()

    def set_qp(self, v):
        d = float(v)
        self.qpt.set(f"{d:.0f}°")
        with self.core.rig.lock:
            self.core.L["q_p"] = d / Q_DEG

    def zero(self):
        if self.ok():
            self.core.set_user(self.app.user_name())
            self.core.start_zero(self.maps.keys())

    def unzero(self):
        self.core.clear_zero(self.maps.keys())

    def free(self):
        """연결 없음: 멈춰 있으면 자유 움직임으로 시작, 연결 중이면 연결만 내린다."""
        if not self.ok():
            return
        if self.core.mode == "run":
            self.core.set_link(None)
        else:
            self.apply()
            self.core.set_user(self.app.user_name())
            self.core.start_run(self.maps.keys(), name="link_" + (self.kind.get() or "pair"))      # ⑤ 탭에서 시작한 기록은 '양방향' 이름으로

    def link(self, kind):
        """연결 시작: 자유 움직임 중이면 그대로 연결을 올리고, 멈춰 있으면 줄을 팽팽하게 한 뒤 연결한다."""
        if not self.ok():
            return
        self.apply()
        if self.core.mode == "run":
            self.core.set_link(kind)
        else:
            self.core.set_user(self.app.user_name())
            self.core.start_run(self.maps.keys(), link=kind)

    def tick(self):
        cv, core = self.cv, self.core
        self.maps.tick()
        cv.delete("all")
        W, H = self.size(cv)
        run = core.mode == "run"
        us = list(core.active) if run else ([u for u in core.units.values() if self.app.use[u.key].get()] or list(core.units.values()))
        lk = core.link_kind
        head = ("대기" if not run else ("줄을 팽팽하게 하는 중" if core.ph != "go" else
                                       ("연결 없음 — 자유 움직임만" if not lk else ("가상 상대와 연결" if lk == "virtual" else "양방향 연결") + f"   (연결 수준 {100 * core.level:.0f} %)")))
        cv.create_text(8, 12, anchor="w", font=(FONT, 11, "bold"), fill=COL["target"] if (run and lk) else COL["ink"], text="상태: " + head)
        cv.create_text(8, 30, anchor="w", font=(FONT, 8), fill=COL["sub"], text="F = FLEX 줄, E = EXT 줄.   + 굽히는 쪽, − 펴는 쪽.   보정 = 비선형성 보정 (지도 따라가기 = 슬랙, 데드존 = 마찰)")
        cv.create_text(8, 44, anchor="w", font=(FONT, 8), fill=COL["sub"], text="굽힘 그래프: 주황 = 나, 파랑 점선 = 상대.     힘 그래프: 파랑 = 양방향으로 인한 힘, 보라 = 데드존 보상")
        rh = clamp((H - 58) / max(1, len(us)), 100, 220)
        x1 = 318                                              # 숫자 칸의 폭
        cw = (W - x1 - 60) / 2
        fmax = max(1.0, core.L["f_max"])
        y = 54
        for u in us:
            on = run and core.ph == "go" and u in core.active
            cv.create_rectangle(4, y, W - 4, y + rh - 6, outline=COL["line"], fill="#fcfcfd")
            cv.create_text(12, y + 13, anchor="w", font=(FONT, 11, "bold"), text=u.label + (f"  ({u.role})" if u.role else ""))
            if not on:
                t, col = REF_SHORT[u.ref] if u.m else ("지도를 고르세요", COL["bad"])
                cv.create_text(168, y + 13, anchor="w", font=(FONT, 9), fill=col, text=t)
            else:
                cv.create_text(168, y + 13, anchor="w", font=(FONT, 9), fill=COL["sub"], text=DIR_KO[u.dir])
            qp = u.link[0] if (on and u.link) else NAN
            rows = [("현재 굽힘각", f"나 {deg_txt(u.q) if on else '—'}   상대 {deg_txt(qp)}", COL["now"]),
                    ("전달되는 힘 (모터 → 줄)", f"F {u.f.flex.applied_N:+.2f}  E {u.f.ext.applied_N:+.2f} N", COL["ink"]),
                    ("양방향으로 인한 힘", f"{u.F_k:+.2f} N" if on else "—", COL["target"]),
                    ("보정: 지도 따라가기", f"F {u.cmd[0]:+.2f}  E {u.cmd[1]:+.2f} N" if on else "—", COL["flex"]),
                    ("보정: 데드존", f"{u.F_dz:+.2f} N" if on else "—", "#8e24aa")]
            lh = clamp((rh - 36) / len(rows), 11, 18)
            for i, (a, b, col) in enumerate(rows):
                yy = y + 32 + i * lh
                cv.create_text(12, yy, anchor="w", font=(FONT, 8 if lh < 14 else 9), fill=COL["sub"], text=a)
                cv.create_text(x1 - 8, yy, anchor="e", font=("Consolas", 9 if lh < 14 else 10, "bold"), fill=col, text=b)
            hist = list(u.h20)[::2]
            GA.chart(cv, x1 + 28, y + 22, cw, rh - 40,
                     [([(r[C.H_T], r[C.H_QP] * Q_DEG) for r in hist], COL["target"], 2, (5, 3)), ([(r[C.H_T], r[C.H_Q] * Q_DEG) for r in hist], COL["now"], 2, None)],
                     core.clock, 20.0, -30.0, 100.0, title="굽힘 [°]", labels=("-30", "100"), zero=0.0)
            GA.chart(cv, x1 + 28 + cw + 32, y + 22, cw - 8, rh - 40,
                     [([(r[C.H_T], r[C.H_FDZ]) for r in hist], "#8e24aa", 2, None), ([(r[C.H_T], r[C.H_FK]) for r in hist], COL["target"], 2, None)],
                     core.clock, 20.0, -fmax, fmax, title="힘 [N]", labels=(f"{-fmax:.0f}", f"{fmax:.0f}"), zero=0.0)
            y += rh


# ═══════════════════════════════════════════════════════ 실험 탭이 같이 쓰는 것
REP_COL = ["#1565c0", "#ef6c00", "#2e7d32", "#8e24aa", "#c62828", "#00838f", "#6d4c41", "#546e7a"]


def nice_ticks(a, b, n=6):
    """a ~ b 사이의 보기 좋은 눈금 (1 · 2 · 5 의 배수) 과 그 간격"""
    span = max(b - a, 1e-9)
    raw = span / n
    mag = 10.0 ** math.floor(math.log10(raw))
    step = next(k * mag for k in (1, 2, 5, 10) if k * mag >= raw * 0.999)
    v, out = math.ceil(a / step - 1e-9) * step, []
    while v <= b + 1e-9 * span:
        out.append(0.0 if abs(v) < step * 1e-6 else v)
        v += step
    return out, step


def xy_axes(cv, x0, y0, w, h, xr, yr, title, xlabel, ylabel):
    """XY 그래프의 틀을 그리고 (X, Y) 좌표 변환 함수를 돌려준다.  제목 = 틀 위 둘째 줄, 세로축 이름 = 틀 바로 위 왼쪽, 가로축 이름 = 틀 아래 오른쪽."""
    xa, xb = xr
    ya, yb = yr
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, outline="#bbbbbb", fill="white")
    X = lambda v: x0 + w * (clamp(v, xa, xb) - xa) / (xb - xa)                  # noqa: E731
    Y = lambda v: y0 + h - h * (clamp(v, ya, yb) - ya) / (yb - ya)              # noqa: E731
    for (ticks, step), horiz in ((nice_ticks(xa, xb, 7), True), (nice_ticks(ya, yb, 5), False)):
        fmt = "{:.0f}" if step >= 1 else ("{:.1f}" if step >= 0.1 else "{:.2f}")
        for v in ticks:
            col = "#bdbdbd" if v == 0 else "#f0f0f0"
            if horiz:
                cv.create_line(X(v), y0, X(v), y0 + h, fill=col)
                cv.create_text(X(v), y0 + h + 10, text=fmt.format(v), font=("Consolas", 8), fill=COL["sub"])
            else:
                cv.create_line(x0, Y(v), x0 + w, Y(v), fill=col)
                cv.create_text(x0 - 5, Y(v), anchor="e", text=fmt.format(v), font=("Consolas", 8), fill=COL["sub"])
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, outline="#bbbbbb")
    cv.create_text(x0, y0 - 27, anchor="w", text=title, font=(FONT, 10, "bold"), fill=COL["ink"])
    cv.create_text(x0, y0 - 9, anchor="w", text=ylabel, font=(FONT, 9), fill=COL["sub"])
    cv.create_text(x0 + w, y0 + h + 25, anchor="e", text=xlabel, font=(FONT, 9), fill=COL["sub"])
    return X, Y


def rep_legend(cv, xr, y, reps):
    """반복마다의 색 (오른쪽 끝 xr 에 맞춰, 8 번까지)"""
    reps = [r for r in reps if r < len(REP_COL)]
    for i, r in enumerate(reps):
        x = xr - 46 * (len(reps) - i)
        cv.create_rectangle(x, y - 4, x + 12, y + 4, fill=REP_COL[r], outline="")
        cv.create_text(x + 16, y, anchor="w", text=f"{r + 1}번", font=(FONT, 8), fill=COL["sub"])


def polyline(cv, X, Y, pts, col, width=2, dash=None):
    """(x, y) 점들을 선으로. nan 에서는 끊는다."""
    seg = []
    for a, b in pts:
        if a != a or b != b:
            if len(seg) >= 4:
                cv.create_line(*seg, fill=col, width=width, dash=dash)
            seg = []
            continue
        seg += [X(a), Y(b)]
    if len(seg) >= 4:
        cv.create_line(*seg, fill=col, width=width, dash=dash)


class OneFinger:
    """손가락 하나와 그 손가락의 지도를 고르는 칸 (실험 탭용. 실험은 손가락 하나씩 한다)."""

    def __init__(self, tab, parent):
        tk, ttk = tab.tk, tab.ttk
        self.app, self.core = tab.app, tab.core
        self.keys = list(self.core.units)
        box = self.box = ttk.LabelFrame(parent, text="손가락 · 지도 (실험은 손가락 하나씩)", padding=4)
        self.cf = ttk.Combobox(box, state="readonly", width=14, font=(FONT, 10), values=[self.core.units[k].label for k in self.keys])
        self.cf.current(min(1, len(self.keys) - 1) if len(self.keys) > 1 else 0)
        self.cf.grid(row=0, column=0, padx=2)
        self.cf.bind("<<ComboboxSelected>>", lambda e: self.refresh())
        self.cm = ttk.Combobox(box, state="readonly", width=31, font=(FONT, 9))
        self.cm.grid(row=0, column=1, padx=3)
        self.cm.bind("<<ComboboxSelected>>", lambda e: self.pick())
        self.ref = tk.Label(box, text="", font=(FONT, 8), anchor="w")
        self.ref.grid(row=1, column=0, columnspan=2, sticky="w")
        self.items = []

    def key(self):
        return self.keys[max(0, self.cf.current())]

    def refresh(self):
        u = self.core.units[self.key()]
        items = self.core.list_maps(u.glove, u.fid, other=self.app.other.get())
        vals, idx = ["(지도 없음)"] + [it["tag"] for it in items], 0
        if u.m:
            idx = next((i + 1 for i, it in enumerate(items) if os.path.normcase(it["path"]) == os.path.normcase(u.m_path)), -1)
            if idx < 0:
                items = items + [dict(path=u.m_path, tag="(고른 지도) " + u.m_tag)]
                vals.append(items[-1]["tag"])
                idx = len(vals) - 1
        self.items = items
        self.cm["values"] = vals
        self.cm.current(idx)

    def pick(self):
        i = self.cm.current()
        self.core.select_map(self.key(), "" if i <= 0 else self.items[i - 1]["path"])
        self.refresh()

    def tick(self):
        u = self.core.units[self.key()]
        t, col = REF_SHORT[u.ref] if u.m else ("지도를 고르세요 (없으면 ③ 캘리브레이션부터)", COL["bad"])
        if u.m:
            t += f"     FLEX 지도 폭 {u.m['flex_F'][-1] - u.m['flex_F'][0]:.0f}°,  EXT {abs(u.m['flex_E'][-1] - u.m['flex_E'][0]):.0f}°"
        if self.ref.cget("text") != t:
            self.ref.config(text=t, fg=col)


class ExpTab(Tab):
    """실험 탭의 공통: 오른쪽 = 위 그림 + 아래 결과 글."""

    def right_side(self):
        from tkinter import font as tkfont
        tk, ttk = self.tk, self.ttk
        right = ttk.Frame(self.frame)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))
        mono = "굴림체" if "굴림체" in tkfont.families() else "Consolas"          # 칸을 맞추려면 폭이 같은 글꼴
        box = ttk.Frame(right)
        box.pack(side="bottom", fill="x", pady=(4, 0))
        sy = ttk.Scrollbar(box, orient="vertical")
        sx = ttk.Scrollbar(box, orient="horizontal")
        self.txt = tk.Text(box, height=12, font=(mono, 9), wrap="none", background="#f6f7f9", relief="flat", yscrollcommand=sy.set, xscrollcommand=sx.set)
        sy.config(command=self.txt.yview)
        sx.config(command=self.txt.xview)
        sy.pack(side="right", fill="y")
        sx.pack(side="bottom", fill="x")
        self.txt.pack(side="left", fill="x", expand=True)
        cv = tk.Canvas(right, background="white", highlightthickness=0)
        cv.pack(side="top", fill="both", expand=True)
        self.shown_report, self.my_report = None, ""
        return cv

    def show_report(self):
        rep_ = self.core.report or ""
        if rep_.startswith(self.title[2:].strip()):          # 이 탭의 실험 결과만 (다른 탭의 결과로 바뀌어도 마지막 것을 남긴다)
            self.my_report = rep_
        if self.my_report != self.shown_report:
            self.shown_report = self.my_report
            self.txt.config(state="normal")
            self.txt.delete("1.0", "end")
            self.txt.insert("1.0", self.my_report or "실험이 끝나면 결과가 여기에 나옵니다 (기록 폴더의 .result.txt 에도 남습니다).")
            self.txt.config(state="disabled")


# ═══════════════════════════════════════════════════════ ⑥ 움직임 전달 실험
class TabMotion(ExpTab):
    title = "⑥ 움직임 전달 실험"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        self.one = OneFinger(self, left)
        self.one.box.pack(anchor="w", fill="x")
        fr = ttk.LabelFrame(left, text="모터가 감는 양 (FLEX 엔코더)", padding=4)
        fr.pack(anchor="w", fill="x", pady=6)
        self.apply, self.reset = self.grid(fr, C.MX_SPEC, core.MXP, "움직임 전달 실험 값")
        row = ttk.Frame(fr)
        row.grid(row=len(C.MX_SPEC), column=0, columnspan=2, sticky="e", pady=(2, 0))
        ttk.Button(row, text="지도 폭에 맞춤", command=self.fit).pack(side="left", padx=2)
        ttk.Button(row, text="기본값", command=lambda: self.reset(C.MX_DEFAULT)).pack(side="left", padx=2)
        ttk.Button(row, text="적용", command=self.apply).pack(side="left")
        fr = ttk.Frame(left)
        fr.pack(anchor="w")
        ttk.Label(fr, text="그림의 굽힘각:", font=(FONT, 9)).pack(side="left")
        self.ysrc = tk.StringVar(value="vis")
        ttk.Radiobutton(fr, text="비전이 본 각도", value="vis", variable=self.ysrc).pack(side="left")
        ttk.Radiobutton(fr, text="지도로 읽은 값", value="map", variable=self.ysrc).pack(side="left")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=6)
        tk.Button(row, text="0점 맞추기", font=(FONT, 11, "bold"), width=12, height=2, command=self.zero).pack(side="left", padx=2)
        tk.Button(row, text="실험 시작", bg=COL["target"], fg="white", font=(FONT, 11, "bold"), width=14, height=2, command=self.start).pack(side="left", padx=2)
        tk.Button(row, text="정지", bg="#555555", fg="white", font=(FONT, 11, "bold"), width=10, height=2, command=lambda: core.stop("정지")).pack(side="left", padx=2)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=440, text=(
            "손은 힘을 빼고 둡니다. 모터가 움직입니다.\n"
            "· 줄을 팽팽하게 한 자리에서 FLEX 스풀을 '한 단계에 감는 양' 씩 감아 올리고 (단계마다 멈춤), 같은 단계로 되돌아옵니다. 이것을 반복 횟수만큼 합니다.\n"
            "· 그동안 굽힘각을 계속 기록하고, 멈춘 구간(뒷부분 절반)의 굽힘각을 단계마다 모아 반복 사이의 평균 ± 표준편차를 냅니다 → 같은 엔코더 값에서 굽힘각이 얼마나 같은지.\n"
            "· 감는 양 × 단계 수는 이 손가락의 FLEX 지도 폭보다 작아야 합니다. 힘 상한에 걸려 못 간 단계는 결과에 ※ 로 표시됩니다.\n"
            "· 손가락은 보통 2~3 N 부터 움직입니다. 처음에는 단계 수를 줄여서 해 보세요.")).pack(anchor="w")
        self.cv = self.right_side()

    def shown(self):
        self.one.refresh()

    def zero(self):
        if self.ok():
            self.core.set_user(self.app.user_name())
            self.core.start_zero([self.one.key()])

    def fit(self):
        """한 단계에 감는 양 = 이 손가락 FLEX 지도 폭의 90 % ÷ 단계 수 (5° 단위로 내림)"""
        u = self.core.units[self.one.key()]
        if not u.m:
            self.core.msg = "지도를 먼저 고르세요"
            return
        try:
            n = max(1, int(float(self.apply.vars["steps"].get())))
        except ValueError:
            n = max(1, int(self.core.MXP["steps"]))
        span = u.m["flex_F"][-1] - u.m["flex_F"][0]
        self.apply.vars["step_deg"].set(f"{max(5, int(0.9 * span / n / 5) * 5):g}")
        self.apply()

    def start(self):
        if self.ok():
            self.apply()
            self.core.set_user(self.app.user_name())
            if self.core.start_mx(self.one.key()):
                self.my_report = ""

    def tick(self):
        cv, core = self.cv, self.core
        self.one.tick()
        self.show_report()
        with core.rig.lock:
            mx = core.mx or core.mx_last
            pts = list(mx["pts"]) if mx else []
            holds = list(mx["holds"]) if mx else []
            p = dict(mx["p"]) if mx else dict(core.MXP)
            u = mx["u"] if mx else core.units[self.one.key()]
            live = bool(core.mx)
        cv.delete("all")
        W, H = self.size(cv)
        yi = 7 if self.ysrc.get() == "vis" else 8
        nvis = sum(1 for q in pts if q[7] == q[7])
        cv.create_text(8, 14, anchor="w", font=(FONT, 11, "bold"), text=u.label + ("   — 실험 중" if live else ("   — 마지막 실험" if mx else "")))
        vd = u.vis.deg if u.vok else NAN
        cv.create_text(W - 8, 14, anchor="e", font=("Consolas", 11, "bold"), fill=COL["now"],
                       text=f"FLEX {u.f.flex.deg:7.0f}°   EXT {u.f.ext.deg:7.0f}°   비전 {'—' if vd != vd else f'{vd:.0f}°'}")
        if pts and yi == 7 and nvis < 0.3 * len(pts):
            cv.create_text(8, 34, anchor="w", font=(FONT, 9, "bold"), fill=COL["bad"], text="비전 값이 거의 없습니다 → 마커가 보이는지 확인하거나 '지도로 읽은 값' 으로 보세요")
        tot = float(p["step_deg"]) * int(p["steps"])
        hk = "vis" if yi == 7 else "q"
        xs = [q[5] for q in pts] + [0.0, tot]
        ys = [q[yi] for q in pts if q[yi] == q[yi]] + [h[hk] for h in holds if h[hk] == h[hk]]
        xr = (min(xs) - 0.05 * tot, max(xs) + 0.05 * tot)
        yr = (min(ys) - 5.0, max(ys) + 5.0) if ys else (0.0, 90.0)
        if yr[1] - yr[0] < 30.0:
            yr = (yr[0] - 10.0, yr[1] + 10.0)
        y0 = 78
        h1 = max(150, int((H - y0 - 24) * 0.58))
        X, Y = xy_axes(cv, 50, y0, W - 70, h1, xr, yr, "굽힘각 대 FLEX 엔코더   (실선 = 굽힐 때,  점선 = 되돌아올 때,  ● ○ = 멈춘 구간의 평균)",
                       "FLEX 엔코더 [°]  (줄을 팽팽하게 한 자리 = 0)", "굽힘각 [°]  " + ("비전" if yi == 7 else "지도로 읽음"))
        for k in range(1, int(p["steps"]) + 1):
            cv.create_line(X(k * p["step_deg"]), y0, X(k * p["step_deg"]), y0 + h1, fill="#cfd8dc", dash=(2, 4))
        st = max(1, len(pts) // 1800)
        for r in sorted({q[1] for q in pts}):
            col = REP_COL[r % len(REP_COL)]
            for d, dash in (("up", None), ("down", (4, 3))):
                polyline(cv, X, Y, [(q[5], q[yi]) for q in pts[::st] if q[1] == r and q[2] == d], col, 2, dash)
        for hd in holds:
            v = hd[hk]
            if v == v:
                col = REP_COL[(hd["rep"] - 1) % len(REP_COL)]
                x, y = X(hd["flex"]), Y(v)
                cv.create_oval(x - 4, y - 4, x + 4, y + 4, outline=col, width=2, fill=col if hd["dir"] == "up" else "white")
        rep_legend(cv, W - 20, y0 - 9, sorted({q[1] for q in pts}))
        y2 = y0 + h1 + 56
        h2 = max(60, H - y2 - 14)
        cw = (W - 130) / 2
        tp = pts[-900:]
        fs = [q[5] for q in tp] + [q[6] for q in tp] + [0.0, tot]
        GA.chart(cv, 50, y2, cw, h2, [([(q[0], q[6]) for q in tp], COL["target"], 1, (4, 3)), ([(q[0], q[5]) for q in tp], COL["flex"], 2, None)],
                 core.clock if live else (tp[-1][0] if tp else core.clock), 30.0, min(fs) - 10, max(fs) + 10,
                 title="FLEX 엔코더 [°]  초록 = 실제, 파랑 점선 = 목표", labels=(f"{min(fs) - 10:.0f}", f"{max(fs) + 10:.0f}"), zero=0.0)
        GA.chart(cv, 50 + cw + 60, y2, cw, h2, [([(q[0], q[8]) for q in tp], "#90caf9", 1, None), ([(q[0], q[7]) for q in tp], COL["now"], 2, None)],
                 core.clock if live else (tp[-1][0] if tp else core.clock), 30.0, yr[0], yr[1],
                 title="굽힘각 [°]  주황 = 비전, 하늘 = 지도로 읽음", labels=(f"{yr[0]:.0f}", f"{yr[1]:.0f}"))


# ═══════════════════════════════════════════════════════ ⑦ 힘 전달 실험
FX_PH = dict(lead="손끝 올려놓기", wait="연결하는 중", base="기준 재는 중", up="올리는 중", hold="유지", down="내리는 중", rest="쉬는 중", done="끝")


class TabForce(ExpTab):
    title = "⑦ 힘 전달 실험"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        k0, kdate = LC.load_calib()
        lb = ttk.LabelFrame(left, text="손끝 로드셀 (아두이노)", padding=4)
        lb.pack(anchor="w", fill="x")
        r1 = ttk.Frame(lb)
        r1.pack(fill="x")
        ttk.Label(r1, text="포트").pack(side="left")
        self.port = ttk.Combobox(r1, width=8, values=LC.ports())
        self.port.set(self.app.saved.get("lc_port", "COM4"))
        self.port.pack(side="left", padx=3)
        ttk.Button(r1, text="↻", width=3, command=lambda: self.port.config(values=LC.ports())).pack(side="left")
        ttk.Label(r1, text="  N/mV").pack(side="left")
        self.kv = tk.StringVar(value=f"{k0:.5f}" if k0 else "0.19078")
        ttk.Entry(r1, textvariable=self.kv, width=9).pack(side="left", padx=3)
        ttk.Button(r1, text="연결", width=6, command=self.connect).pack(side="left", padx=2)
        ttk.Button(r1, text="끊기", width=6, command=self.disconnect).pack(side="left")
        ttk.Button(r1, text="영점", width=6, command=self.tare).pack(side="left", padx=2)
        self.lcs = tk.Label(lb, text="", font=(FONT, 9), anchor="w", justify="left")
        self.lcs.pack(fill="x")
        self.lc6 = tk.Label(lb, text="", font=("Consolas", 9), anchor="w", justify="left", fg=COL["sub"])      # 여러 채널 스케치일 때: 채널마다의 값
        self.lc6.pack(fill="x")
        ttk.Label(lb, font=(FONT, 8), foreground=COL["sub"], justify="left", wraplength=440,
                  text=f"연결하는 순간 아두이노가 다시 시작하며 영점을 잡습니다 → 약 5 초 동안 로드셀에 아무것도 올리지 마세요.  N/mV = {(kdate or '')[:10] or '12/08'} 에 추로 잰 값.").pack(anchor="w")
        self.build_solo(lb)
        self.one = OneFinger(self, left)
        self.one.box.pack(anchor="w", fill="x", pady=4)
        fr = ttk.LabelFrame(left, text="무엇을 올릴까", padding=4)
        fr.pack(anchor="w", fill="x")
        self.mode = tk.StringVar(value="dq")
        ttk.Radiobutton(fr, text="굽힘각 차이 올리기  (K 고정, 차이 0 → 끝 값 → 0)", value="dq", variable=self.mode).pack(anchor="w")
        ttk.Radiobutton(fr, text="K 올리기  (굽힘각 차이 고정, K 0 → 끝 값 → 0)", value="K", variable=self.mode).pack(anchor="w")
        fr = ttk.LabelFrame(left, text="실험 값   힘 = K × (굽힘각 차이 ÷ 90° − 0.02)", padding=4)
        fr.pack(anchor="w", fill="x", pady=4)
        self.apply, self.reset = self.grid(fr, C.FX_SPEC, core.FXP, "힘 전달 실험 값")
        self.exp_lbl = tk.Label(fr, text="", font=(FONT, 9), anchor="w", justify="left", wraplength=430)
        self.exp_lbl.grid(row=len(C.FX_SPEC), column=0, columnspan=2, sticky="w")
        row = ttk.Frame(fr)
        row.grid(row=len(C.FX_SPEC) + 1, column=0, columnspan=2, sticky="e")
        ttk.Button(row, text="기본값", command=lambda: self.reset(C.FX_DEFAULT)).pack(side="left", padx=2)
        ttk.Button(row, text="적용", command=self.apply).pack(side="left")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=4)
        tk.Button(row, text="0점 맞추기", font=(FONT, 11, "bold"), width=12, height=2, command=self.zero).pack(side="left", padx=2)
        tk.Button(row, text="실험 시작", bg=COL["target"], fg="white", font=(FONT, 11, "bold"), width=14, height=2, command=self.start).pack(side="left", padx=2)
        tk.Button(row, text="정지", bg="#555555", fg="white", font=(FONT, 11, "bold"), width=10, height=2, command=lambda: core.stop("정지")).pack(side="left", padx=2)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], wraplength=440, text=(
            "순서: 로드셀 연결 → 0점 맞추기(손가락을 편 채) → 실험 시작 → 자유 움직임 상태에서 손끝을 로드셀에 올려놓음 → 카운트가 끝나면 자동으로 진행 → 끝나면 자동 정지\n"
            "· 상대(가상)는 늘 '내 굽힘 + 굽힘각 차이' 에 있습니다 → 손가락이 조금 밀려도 차이는 정한 값 그대로입니다.\n"
            "· 손끝 힘은 반복마다 올리기 직전 1.5 초를 0 으로 보고 그립니다. 다른 굽힘각에서 보려면 손끝을 대는 자세를 바꿔 다시 하면 됩니다 (굽힘각은 기록에 남음).\n"
            "· B 와 연결 힘 상한은 ⑤ 탭의 값을 씁니다. 굽히는 쪽으로 누르는 실험만 합니다.")).pack(anchor="w")
        self.cv = self.right_side()
        self.t_conn = 0.0

    def shown(self):
        self.one.refresh()

    # ── 로드셀만 기록 (모터 제어와 상관없이 로드셀 값만 파일로: 맨손 · 장갑만 낀 조건처럼 실험을 돌리지 않는 측정용) ──
    def build_solo(self, lb):
        tk, ttk = self.tk, self.ttk
        r2 = ttk.Frame(lb)
        r2.pack(fill="x", pady=(4, 0))
        ttk.Label(r2, text="조건 이름").pack(side="left")
        self.cond = ttk.Combobox(r2, width=13, values=["맨손", "장갑", "장갑_보상"])
        self.cond.set("맨손")
        self.cond.pack(side="left", padx=3)
        self.solo_btn = tk.Button(r2, text="로드셀만 기록 시작", font=(FONT, 9, "bold"), width=18, command=self.solo)
        self.solo_btn.pack(side="left", padx=4)
        self.solo_lbl = tk.Label(lb, text="", font=(FONT, 9), anchor="w", justify="left", wraplength=440)
        self.solo_lbl.pack(fill="x")
        ttk.Label(lb, font=(FONT, 8), foreground=COL["sub"], justify="left", wraplength=440,
                  text="모터 제어와 상관없이 로드셀 값만 파일로 남깁니다 (맨손 · 장갑만 낀 조건용). 다른 탭에서 움직이는 동안에도 계속 기록합니다. "
                       "파일: 기록 폴더의 로드셀_<조건>_<이름>_trial_<번호>_<날짜>_<시각>.csv").pack(anchor="w")
        self.solo_meta, self.solo_last = None, ""

    def solo_path(self, cond):
        """로드셀_<조건>_<사용자>_trial_<n>.csv  (n = 그 폴더에 있는 같은 이름의 가장 큰 번호 + 1 → 덮어쓰지 않는다)"""
        core = self.core
        if core.mode == "idle":                               # 움직이는 중에는 기록 폴더를 바꾸지 않는다
            core.set_user(self.app.user_name())
        d = core.log_dir
        os.makedirs(d, exist_ok=True)
        stem = f"로드셀_{cond}_{core.session or 'noname'}_trial_"
        pat = re.compile("^" + re.escape(stem) + r"(\d+)(?:_\d{8}_\d{6})?\.csv$")
        n = 0
        for fn in os.listdir(d):
            m = pat.match(fn)
            if m:
                n = max(n, int(m.group(1)))
        return os.path.join(d, f"{stem}{n + 1}_" + time.strftime("%Y%m%d_%H%M%S") + ".csv")       # (12/21) 이름에 날짜와 시각

    def solo(self):
        core = self.core
        lc = core.lc
        if lc is not None and lc.solo_on():
            self.solo_stop()
            return
        if lc is None or lc.fake:
            core.msg = "로드셀이 연결되지 않았습니다 → 포트를 고르고 '연결' 을 먼저" if lc is None else "가상 로드셀은 '로드셀만 기록' 을 하지 않습니다"
            return
        if not lc.alive():
            core.msg = "로드셀 값이 안 들어옵니다 → 잠시 기다리거나 다시 '연결'"
            return
        cond = "".join(ch for ch in self.cond.get().strip() if ch.isalnum() or ch in "_-") or "조건없음"
        try:
            path = self.solo_path(cond)
        except OSError as e:
            core.msg = f"기록 폴더를 만들 수 없습니다: {e}"
            return
        if not lc.start_solo(path):
            core.msg = f"기록 파일을 열 수 없습니다: {lc.error}"
            return
        self.solo_meta = dict(kind="로드셀만 기록", condition=cond, user=core.session or "noname", started=time.strftime("%Y-%m-%d %H:%M:%S"),
                              started_unix=time.time(), port=lc.port, N_per_mV=lc.k, zero_mV=lc.zero, program_mode_at_start=core.mode,
                              channels=lc.nch, force_channel=lc.FCH + 1, zeros_mV=list(lc.zeros))
        self.solo_write_meta(path)
        core.msg = f"로드셀만 기록 시작 ({cond}) → {os.path.basename(path)}"

    def solo_write_meta(self, path, summary=None):
        meta = dict(self.solo_meta or {})
        if summary:
            meta.update(ended=time.strftime("%Y-%m-%d %H:%M:%S"), samples=summary["n"], seconds=round(summary["seconds"], 3),
                        mean_N=summary["mean_N"], min_N=summary["min_N"], max_N=summary["max_N"])
        try:
            with open(path[:-4] + ".info.json", "w", encoding="utf-8") as fp:
                json.dump(meta, fp, ensure_ascii=False, indent=1)
        except (OSError, ValueError, TypeError):
            pass

    def solo_stop(self):
        lc = self.core.lc
        s = lc.stop_solo() if lc is not None else None
        if not s:
            return
        self.solo_write_meta(s["path"], s)
        self.solo_last = (f"마지막 기록: {os.path.basename(s['path'])}   {s['seconds']:.1f} 초 · {s['n']} 개"
                          + (f"   힘 {s['min_N']:+.2f} ~ {s['max_N']:+.2f} N (평균 {s['mean_N']:+.2f})" if s["n"] else "   ※ 값이 하나도 안 들어왔습니다"))
        self.core.msg = "로드셀만 기록 끝 → " + os.path.basename(s["path"])

    def solo_tick(self):
        lc = self.core.lc
        on = lc is not None and lc.solo_on()
        if on:
            s = lc.solo_info() or {}
            txt, col = f"● 기록 중  {s.get('seconds', 0.0):.1f} 초 · {s.get('n', 0)} 개  →  {os.path.basename(s.get('path', ''))}", COL["bad"]
        else:
            txt, col = self.solo_last, COL["sub"]
        if self.solo_lbl.cget("text") != txt:
            self.solo_lbl.config(text=txt, fg=col)
        bt = "기록 정지" if on else "로드셀만 기록 시작"
        if self.solo_btn.cget("text") != bt:
            self.solo_btn.config(text=bt, bg=COL["bad"] if on else "SystemButtonFace", fg="white" if on else "black")

    # ── 로드셀 ──
    def connect(self):
        core = self.core
        if core.sim:
            core.msg = "가상 손가락 연습에서는 가상 로드셀(가짜 값)을 씁니다 — 연결할 필요 없음"
            return
        if core.mode != "idle":
            core.msg = "먼저 '정지'"
            return
        try:
            k = float(self.kv.get())
        except ValueError:
            core.msg = "N/mV 칸에 숫자를 넣으세요"
            return
        port = self.port.get().strip()
        self.disconnect()
        try:
            lc = LC.Loadcell(port, k)
            lc.start()
        except Exception as e:                               # noqa: BLE001
            core.msg = f"로드셀 포트 {port} 를 열 수 없습니다: {e}   (포트 번호 · 아두이노 연결 · 다른 프로그램이 포트를 쓰고 있지 않은지 확인)"
            return
        core.lc, self.t_conn = lc, time.time()
        self.app.saved["lc_port"] = port
        self.app.save_settings()
        core.msg = "로드셀 연결 중 — 아두이노가 영점을 잡는 약 5 초 동안 로드셀에 아무것도 올리지 마세요"

    def disconnect(self):
        self.solo_stop()                                      # '로드셀만 기록' 중이면 요약을 남기고 닫는다
        lc, self.core.lc = self.core.lc, None
        if lc:
            lc.stop()

    def tare(self):
        lc = self.core.lc
        if lc is None or not lc.tare():
            self.core.msg = "로드셀 값이 없습니다 → '연결' 부터"
        else:
            self.core.msg = "로드셀 영점을 다시 잡았습니다 (지금 값 = 0 N)"

    def zero(self):
        if self.ok():
            self.core.set_user(self.app.user_name())
            self.core.start_zero([self.one.key()])

    def start(self):
        core = self.core
        if not self.ok():
            return
        self.apply()
        key = self.one.key()
        if core.sim and core.mode == "idle":
            u = core.units[key]
            core.lc = LC.SimLoadcell(core.rig.rigs[(u.hand, u.fid)])
        core.set_user(self.app.user_name())
        if core.start_fx(key, self.mode.get()):
            self.my_report = ""

    def tick(self):
        cv, core = self.cv, self.core
        self.one.tick()
        self.show_report()
        self.solo_tick()
        lc = core.lc
        tipN, mv = core.tip()
        if lc is None:
            st, col = "연결 안 됨", COL["bad"]
        elif lc.fake:
            st, col = "가상 로드셀 (연습용 가짜 값 — 실제 힘이 아님)", COL["warn"]
        elif lc.alive():
            st, col = f"연결됨  {lc.port}  {lc.rate:.0f} 개/초      지금 {mv:.2f} mV" + (f"   ({lc.nch} 채널, 힘 = 1 번)" if lc.nch > 1 else ""), COL["ok"]
        elif time.time() - self.t_conn < 8.0:
            st, col = "값을 기다리는 중 (아두이노가 영점 잡는 중)", COL["warn"]
        else:
            st, col = "값이 안 들어옵니다 " + (f"({lc.error})" if lc.error else "→ 포트 번호 · 아두이노를 확인하고 다시 '연결'"), COL["bad"]
        if self.lcs.cget("text") != st:
            self.lcs.config(text=st, fg=col)
        cv6, z6 = lc.channels() if lc is not None else ([], [])
        t6 = ""
        if cv6:
            t6 = ("전압 [mV]     " + " ".join(f"{v:7.1f}" for v in cv6) + "\n영점 대비 [mV] " + " ".join(f"{v - z:+7.1f}" for v, z in zip(cv6, z6)))
        if self.lc6.cget("text") != t6:
            self.lc6.config(text=t6)
        P, L, mode = core.FXP, core.L, self.mode.get()
        try:
            peak = (P["K"] if mode == "dq" else P["K_max"]) * max(0.0, P["dq_deg"] / Q_DEG - 0.02)
        except (KeyError, TypeError):
            peak = NAN
        lim = min(C.F_LINK_MAX, L["f_max"])
        et = f"가장 클 때의 양방향 지령 ≈ {peak:.1f} N  ('적용' 한 값 기준,  연결 힘 상한 {lim:g} N)" + ("\n상한에 걸립니다 → 값을 줄이거나 ⑤ 탭에서 상한을 올리세요" if peak > lim else "")
        if self.exp_lbl.cget("text") != et:
            self.exp_lbl.config(text=et, fg=COL["bad"] if peak > lim else COL["sub"])
        with core.rig.lock:
            fx = core.fx or core.fx_last
            pts = list(fx["pts"]) if fx else []
            fp = dict(fx["p"]) if fx else dict(P)
            fmode = fx["mode"] if fx else mode
            fkey = fx["key"] if fx else self.one.key()
            live = bool(core.fx)
            ph, rep = (fx["ph"], fx["rep"]) if fx else ("", 0)
            fdq, fK = (fx.get("dq", 0.0), fx.get("K", 0.0)) if fx else (0.0, 0.0)
        u = core.units[fkey]
        cv.delete("all")
        W, H = self.size(cv)
        cv.create_text(8, 16, anchor="w", font=(FONT, 11, "bold"), text=u.label + ("   — 실험 중" if live else ("   — 마지막 실험" if fx else "")))
        cv.create_text(W - 8, 20, anchor="e", font=("Consolas", 20, "bold"), fill=COL["now"] if tipN == tipN else COL["grey"],
                       text="손끝 힘  " + ("—" if tipN != tipN else f"{tipN:+.2f} N"))
        if live:
            run = core.mode == "run" and core.ph == "go"
            cv.create_text(8, 40, anchor="w", font=(FONT, 9), fill=COL["sub"],
                           text=f"반복 {rep + 1}/{fp['reps']}   {FX_PH.get(ph, ph)}   굽힘 {deg_txt(u.q) if run else '—'}   굽힘각 차이 {fdq * Q_DEG:.1f}°   K {fK:.2f}   양방향 지령 {u.fv:+.2f} N")
        xm = fp["dq_deg"] if fmode == "dq" else fp["K_max"]
        xm = xm if xm > 0 else 1.0
        ys = [q[3] for q in pts if q[3] == q[3] and q[1] != "base"] + [q[4] for q in pts] + [0.0, 1.0]
        yr = (min(ys) - 0.2, max(ys) + 0.3)
        y0 = 88
        h1 = max(150, int((H - y0 - 24) * 0.58))
        X, Y = xy_axes(cv, 50, y0, W - 70, h1, (0.0, xm), yr,
                       "손끝 접촉힘 대 " + ("굽힘각 차이" if fmode == "dq" else "K") + "   (실선 = 올릴 때,  점선 = 유지 · 내릴 때,  회색 점선 = 양방향 지령)",
                       "굽힘각 차이 [°]" if fmode == "dq" else "K", "힘 [N]")
        st_ = max(1, len(pts) // 2500)
        polyline(cv, X, Y, [(q[2], q[4]) for q in pts[::st_] if q[0] == 0 and q[1] == "up"], "#9e9e9e", 2, (6, 3))
        for r in sorted({q[0] for q in pts}):
            col = REP_COL[r % len(REP_COL)]
            polyline(cv, X, Y, [(q[2], q[3]) for q in pts[::st_] if q[0] == r and q[1] == "up"], col, 2)
            polyline(cv, X, Y, [(q[2], q[3]) for q in pts[::st_] if q[0] == r and q[1] in ("hold", "down")], col, 1, (4, 3))
        rep_legend(cv, W - 20, y0 - 9, sorted({q[0] for q in pts}))
        y2 = y0 + h1 + 56
        h2 = max(60, H - y2 - 14)
        tp = pts[-900:]
        t_now = core.clock if live else (tp[-1][6] if tp else core.clock)
        top = max(yr[1], max([q[7] for q in tp] + [0.0]) + 0.3)
        GA.chart(cv, 50, y2, W - 70, h2, [([(q[6], q[4]) for q in tp], "#9e9e9e", 2, (6, 3)), ([(q[6], q[7]) for q in tp], COL["flex"], 1, None),
                                          ([(q[6], q[3]) for q in tp], COL["now"], 2, None)],
                 t_now, 30.0, yr[0], top,
                 title="시간에 따라 [N]   주황 = 손끝 힘,  회색 점선 = 양방향 지령,  초록 = FLEX 모터가 낸 힘", labels=(f"{yr[0]:.1f}", f"{top:.1f}"), zero=0.0)


TAB_CLASSES = [TabVision, TabMotor, TabCal, TabFree, TabLink]
TAB_CHECK_ONLY = [TabMotion, TabForce]            # 제어 점검용에만 있는 탭


# ═══════════════════════════════════════════════════════ 창
class App:
    def __init__(self, core, cfg, kind, saved):
        import tkinter as tk
        from tkinter import ttk
        self.core, self.cfg, self.kind, self.saved = core, cfg, kind, dict(saved)
        root = self.root = tk.Tk()
        who = " + ".join(f"{g}:{h}" for g, h in cfg.gloves)
        if core.rewire:
            who += f"   [{', '.join(core.rewire)} 중지 = 엄지 FLEX 모터 + 검지 EXT 모터]"
        self.title0 = (f"손 재활 장갑 — {C.KINDS[kind][0]}{' · 느린 손 보완판' if C.SLOW else ''} (1221) — {who}"
                       + ("   [가상 손가락 연습]" if cfg.sim else ("   [비전만 확인 — 모터를 쓰지 않음]" if cfg.no_motor else "")) + "      Space / Esc = 비상정지")
        self.title_now = ""
        root.title(self.title0)
        root.geometry("1460x900")
        for cls in ("TButton", "Button", "TCheckbutton", "Checkbutton", "TRadiobutton", "Radiobutton"):     # Space 는 비상정지에만 쓴다
            root.unbind_class(cls, "<Key-space>")
            root.unbind_class(cls, "<space>")
        self.user = tk.StringVar(value=saved.get("user", ""))
        self.other = tk.BooleanVar(value=False)
        self.use = {k: tk.BooleanVar(value=True) for k in core.units}
        top = ttk.Frame(root, padding=(8, 6))
        top.pack(fill="x")
        tk.Button(top, text="비상정지 (Space)", bg="#c62828", fg="white", font=(FONT, 11, "bold"), command=self.estop).pack(side="left")
        ttk.Button(top, text="정지 해제", command=self.clear).pack(side="left", padx=6)
        ttk.Button(top, text="비전 켜기", command=self.vision).pack(side="left")
        tk.Label(top, text="   " + C.KINDS[kind][0], font=(FONT, 12, "bold"), fg="#1565c0" if kind == "check" else "#c62828").pack(side="left")
        if C.SLOW:
            tk.Label(top, text=" 느린 손 보완판 ", font=(FONT, 11, "bold"), fg="white", bg="#6a1b9a").pack(side="left", padx=(8, 0))
        tk.Label(top, text="   사용자:", font=(FONT, 10)).pack(side="left")
        tk.Label(top, textvariable=self.user, font=(FONT, 10, "bold")).pack(side="left")
        self.info = tk.StringVar()
        tk.Label(top, textvariable=self.info, font=("Consolas", 10)).pack(side="right")
        self.status = tk.StringVar()
        self.status_lbl = tk.Label(root, textvariable=self.status, font=(FONT, 13, "bold"), anchor="w", bg="#eef3fb", padx=10, pady=6)
        self.status_lbl.pack(fill="x")
        root.bind("<space>", self.estop)
        root.bind("<Escape>", self.estop)
        body = ttk.Frame(root)
        body.pack(fill="both", expand=True)
        side = ttk.Frame(body, width=GA.VisionPanel.WIDTH)
        side.pack(side="right", fill="y", padx=(0, 6), pady=6)
        side.pack_propagate(False)
        self.vpanel = GA.VisionPanel(self, side)
        self.nb = ttk.Notebook(body)
        self.nb.pack(side="left", fill="both", expand=True, padx=6, pady=6)
        self.tabs = [cls(self, self.nb) for cls in TAB_CLASSES + (TAB_CHECK_ONLY if kind == "check" else [])]
        self.cur = 0
        self.nb.bind("<<NotebookTabChanged>>", self.on_tab)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.closed = False

    # ── 설정 파일 ──
    def user_name(self):
        return "".join(ch for ch in self.user.get().strip() if ch.isalnum() or ch in "_-")

    def save_settings(self):
        try:
            with open(settings_path(self.kind), "r", encoding="utf-8") as fp:
                data = json.load(fp)
        except (OSError, ValueError):
            data = {}
        data["user"] = self.user_name()
        if self.saved.get("lc_port"):
            data["lc_port"] = self.saved["lc_port"]
        try:
            with open(settings_path(self.kind), "w", encoding="utf-8") as fp:
                json.dump(data, fp, indent=1, ensure_ascii=False)
        except OSError:
            pass

    def save_params(self):
        save_params(self.core)

    def refresh_maps(self):
        for t in self.tabs:
            if hasattr(t, "maps"):
                t.maps.refresh()

    # ── 버튼 ──
    def estop(self, _=None):
        self.core.rig.stop("사용자")
        self.core.halt("비상정지")

    def clear(self):
        if not self.core.rig.estop:
            self.core.msg = "정지 상태가 아닙니다"
            return
        self.core.halt("대기 — 비상정지 뒤에는 '0점 맞추기' 를 다시 하세요")
        with self.core.rig.lock:
            self.core.rig.estop, self.core.rig.estop_msg = False, ""

    def vision(self):
        if self.core.sim:
            self.core.msg = "가상 손가락 연습에서는 비전 프로그램을 켜지 않습니다"
        elif GA.vision_alive(self.core.rig.rx, 0.3):
            self.core.msg = "비전 프로그램이 이미 켜져 있습니다"
        else:
            err = GA.launch_vision("new", [h for _, h in self.cfg.gloves])
            self.core.msg = err or "비전 프로그램을 켰습니다 (카메라가 열릴 때까지 10 초쯤). 비전 창에서 손을 편 채 O"

    def on_tab(self, _=None):
        i = self.nb.index(self.nb.select())
        if i != self.cur and self.core.busy():
            self.core.stop("탭을 바꿔서 정지")
        self.core.mtest_session(False)                        # 모터 탭을 떠나면 모터 기록을 닫는다 (모터 탭이면 바로 아래 shown 이 다시 켠다)
        self.cur = i
        self.tabs[i].shown()

    def tick(self):
        if self.closed:
            return
        core, rig = self.core, self.core.rig
        self.status.set(("■ 정지: " + rig.estop_msg + "   →  '정지 해제'") if rig.estop else core.msg)
        self.status_lbl.config(bg="#fdecea" if rig.estop else ("#eef3fb" if core.mode == "idle" else "#e8f5e9"), fg=COL["bad"] if rig.estop else COL["ink"])
        self.info.set(f"제어 {rig.hz:4.0f} Hz   비전 {getattr(rig.rx, 'hz', 0):3.0f} Hz")
        warn = ""
        if core.log_error:
            warn = f"⚠ {core.log_error}   "
        elif core.disk_free_mb is not None and core.disk_free_mb < C.c16.DISK_WARN_MB and not getattr(self.cfg, "no_log", False):
            warn = f"⚠ 디스크 남은 공간 {core.disk_free_mb / 1000:.1f} GB — 기록이 끊길 수 있음   "
        if warn + self.title0 != self.title_now:
            self.title_now = warn + self.title0
            self.root.title(self.title_now)
        try:
            self.tabs[self.cur].tick()
            self.vpanel.tick()
        except Exception:                                     # 그리기 오류로 창이 멈추지 않게 (제어는 다른 스레드)
            import traceback
            traceback.print_exc()
        self.root.after(80, self.tick)

    def on_close(self):
        self.closed = True
        self.save_settings()
        self.core.rig.stop("창 닫음")
        if self.core.lc:
            self.core.lc.stop()
        self.root.destroy()

    def shot(self, path):
        GA.App.shot(self, path)

    def run(self):
        self.tabs[0].shown()
        self.tick()
        self.root.mainloop()


# ═══════════════════════════════════════════════════════ 설정 파일
def settings_path(kind):
    return os.path.join(HERE, f"settings_{kind}.json")


def params_path(core):
    return os.path.join(HERE, "sim_out", "params.json") if core.sim else os.path.join(HERE, "params.json")


def load_params(core):
    """지난번에 '적용' 한 값 (두 프로그램이 같이 쓴다 → 제어 점검용에서 맞춘 값이 환자 실험용에도 그대로 들어온다)."""
    try:
        with open(params_path(core), "r", encoding="utf-8") as fp:
            data = json.load(fp)
    except (OSError, ValueError):
        return
    for name, store in (("run", core.P), ("cal", core.CALP), ("link", core.L), ("motion_exp", core.MXP), ("force_exp", core.FXP)):
        for k, v in (data.get(name) or {}).items():
            if k in store and k != "q_p" and isinstance(v, (int, float)):
                store[k] = v


def save_params(core):
    try:
        os.makedirs(os.path.dirname(params_path(core)), exist_ok=True)
        with open(params_path(core), "w", encoding="utf-8") as fp:
            json.dump(dict(run=core.P, cal=core.CALP, link={k: v for k, v in core.L.items() if k != "q_p"}, motion_exp=core.MXP, force_exp=core.FXP,
                           saved=time.strftime("%Y-%m-%d %H:%M:%S")), fp, indent=1)
    except OSError:
        pass


# ═══════════════════════════════════════════════════════ 시작 설정 창
def ask_config(saved, kind):
    """장갑 · 손가락 · 비전을 고르는 작은 창. 취소하면 None."""
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title(f"손 재활 장갑 — {C.KINDS[kind][0]} (1221) — 시작 설정")
    root.resizable(False, False)
    fr = ttk.Frame(root, padding=14)
    fr.pack()
    out = {}
    mode = tk.StringVar(value=saved.get("mode", "real"))
    use = {g: tk.BooleanVar(value=g in saved.get("gloves", {"G1": "H2", "G2": "H1"})) for g in ("G1", "G2")}
    hand = {g: tk.StringVar(value=saved.get("gloves", {}).get(g, "H2" if g == "G1" else "H1")) for g in ("G1", "G2")}
    patient = tk.StringVar(value=saved.get("patient", "G2"))
    fing = {f: tk.BooleanVar(value=f in saved.get("fingers", ["T", "I", "M"])) for f in ("T", "I", "M")}
    vision = tk.StringVar(value=saved.get("vision", "new") if saved.get("vision", "new") in ("new", "none") else "new")
    rew = {g: tk.BooleanVar(value=g in saved.get("rewire", [])) for g in ("G1", "G2")}
    vmodes = C.c16.VREC_MODES
    vrec = tk.StringVar(value=saved.get("vrec", C.c16.VREC_DEFAULT) if saved.get("vrec", C.c16.VREC_DEFAULT) in vmodes else C.c16.VREC_DEFAULT)
    err = tk.StringVar()
    r = 0
    ttk.Label(fr, text="1. 장갑 (모터)", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w")
    for g in ("G1", "G2"):
        r += 1
        ttk.Checkbutton(fr, text=f"장갑 {g}", variable=use[g]).grid(row=r, column=0, sticky="w", padx=(12, 8))
        ttk.Label(fr, text="손등 마커 색:").grid(row=r, column=1, sticky="e")
        ttk.Radiobutton(fr, text="빨강 (비전 H1)", value="H1", variable=hand[g]).grid(row=r, column=2, sticky="w")
        ttk.Radiobutton(fr, text="초록 (비전 H2)", value="H2", variable=hand[g]).grid(row=r, column=3, sticky="w")
    r += 1
    ttk.Label(fr, text="장갑을 2개 쓸 때 환자가 끼는 장갑:").grid(row=r, column=0, columnspan=2, sticky="w", padx=(12, 4), pady=(4, 0))
    ttk.Radiobutton(fr, text="G1", value="G1", variable=patient).grid(row=r, column=2, sticky="w")
    ttk.Radiobutton(fr, text="G2", value="G2", variable=patient).grid(row=r, column=3, sticky="w")
    r += 1
    ttk.Label(fr, text="중지 줄을 엄지 FLEX · 검지 EXT 모터에\n옮겨 단 장갑 (손가락은 중지만 쓸 수 있음):", justify="left").grid(row=r, column=0, columnspan=2, sticky="w", padx=(12, 4), pady=(4, 0))
    ttk.Checkbutton(fr, text="G1", variable=rew["G1"]).grid(row=r, column=2, sticky="w")
    ttk.Checkbutton(fr, text="G2", variable=rew["G2"]).grid(row=r, column=3, sticky="w")
    r += 1
    ttk.Label(fr, text="2. 손가락  (② 모터 탭에서 12개를 모두 보려면 장갑 2개 · 손가락 3개)", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    r += 1
    box = ttk.Frame(fr)
    box.grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    for f in ("T", "I", "M"):
        ttk.Checkbutton(box, text=NAMES[f], variable=fing[f]).pack(side="left", padx=4)
    r += 1
    ttk.Label(fr, text="3. 비전 프로그램", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    for val, text in (("new", "같이 켜기 (vision_1213: 고른 장갑의 손만 찾음)"), ("none", "켜지 않음 (이미 켜 두었거나 나중에 '비전 켜기')")):
        r += 1
        ttk.Radiobutton(fr, text=text, value=val, variable=vision).grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    r += 1
    ttk.Label(fr, text="4. 실행 방식", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    for val, text in (("real", "실제 장갑 (모터 + 비전)"), ("vision", "비전만 확인 (모터를 쓰지 않음)"), ("sim", "가상 손가락으로 연습 (모터 · 카메라를 쓰지 않음 — 화면 흐름 익히기)")):
        r += 1
        ttk.Radiobutton(fr, text=text, value=val, variable=mode).grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    r += 1
    ttk.Label(fr, text="5. 비전 자동 녹화 (기록을 시작할 때마다 같이)", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    for val, text in (("screen", "숫자 (마커 3D 좌표 · 관절 각도) + 비전 화면 영상"), ("data", "숫자만"), ("full", "카메라 원본까지 (모터 제어가 느려짐, 1 분에 약 1 GB)"), ("off", "녹화 안 함")):
        r += 1
        ttk.Radiobutton(fr, text=text, value=val, variable=vrec).grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    r += 1
    ttk.Label(fr, textvariable=err, foreground=COL["bad"]).grid(row=r, column=0, columnspan=4, sticky="w")

    def ok():
        gl = {g: hand[g].get() for g in ("G1", "G2") if use[g].get()}
        fs = [f for f in ("T", "I", "M") if fing[f].get()]
        if not gl or not fs:
            err.set("장갑과 손가락을 하나 이상 고르세요")
            return
        if len(set(gl.values())) != len(gl):
            err.set("두 장갑의 손등 마커 색이 서로 달라야 합니다")
            return
        rw = [g for g in ("G1", "G2") if rew[g].get() and g in gl]
        if rw and fs != ["M"]:
            err.set(f"장갑 {', '.join(rw)} 는 모터를 옮겨 달았으므로 손가락은 중지만 고르세요")
            return
        out.update(mode=mode.get(), gloves=gl, patient=patient.get(), fingers=fs, vision=vision.get(), rewire=rw, vrec=vrec.get())
        root.destroy()
    r += 1
    row = ttk.Frame(fr)
    row.grid(row=r, column=0, columnspan=4, sticky="e", pady=(10, 0))
    ttk.Button(row, text="시작", command=ok).pack(side="left", padx=4)
    ttk.Button(row, text="취소", command=root.destroy).pack(side="left")
    root.mainloop()
    return out or None


# ═══════════════════════════════════════════════════════ (점검용) 화면을 차례로 돌려 보며 그림으로 남기기
def ui_test(app, folder):
    core, root = app.core, app.root
    os.makedirs(folder, exist_ok=True)
    t = [0]

    def at(sec, fn):
        t[0] += int(sec * 1000)
        root.after(t[0], fn)

    def shot(name):
        return lambda: app.shot(os.path.join(folder, name + ".png"))
    two = len(app.cfg.gloves) > 1
    tv, tm, tc, tf, tl = app.tabs[:5]
    at(2.0, shot("1_vision"))
    at(0.2, lambda: app.nb.select(1))
    at(0.6, tm.auto)
    at(3.2, shot("2_motor_auto"))
    at(2.6 * len(tm.rows), shot("2_motor_done"))
    at(0.5, lambda: (app.nb.select(2), app.user.set("tester")))
    fast = dict(C.CAL_DEFAULT, rate=1.5, hold=1.0, rest=1.0, release=3.0)      # 점검은 빨리 (손가락 하나에 약 22 초)
    at(0.4, lambda: tc.reset(fast))
    at(0.6, tc.start)
    at(14.0, shot("3_cal_running"))
    at(24.0 * len(core.units) - 10.0, shot("3_cal_done"))                       # 다 끝나면 저절로 멈춘다
    at(0.3, tc.save)
    at(1.0, shot("3_cal_saved"))
    at(0.3, lambda: app.nb.select(3))
    at(1.0, shot("4_free_idle"))
    at(0.2, tf.start)
    at(9.0, shot("4_free_flex"))
    at(3.2, shot("4_free_ext"))
    at(0.5, lambda: core.stop("정지"))
    at(1.5, lambda: app.nb.select(4))
    if app.kind == "check":
        at(0.5, lambda: (tl.kind.set("virtual"), tl.mode_changed()))
        at(0.5, tl.free)
        at(5.0, lambda: [core.set_human(u.key, lambda t: None) for u in core.active])     # 가상 손: 힘을 뺀다
        at(3.5, shot("5_link_free"))
        at(0.2, lambda: tl.link("virtual"))
        at(2.5, lambda: (tl.qp.set(60), tl.set_qp(60)))
        at(4.0, shot("5_virtual_60"))
        at(0.2, lambda: (tl.qp.set(0), tl.set_qp(0)))
        at(4.0, shot("5_virtual_0"))
        at(0.2, lambda: core.stop("정지"))
        at(2.0, lambda: (tl.kind.set("pair"), tl.mode_changed()))
    if two:
        pat = [u.key for u in core.units.values() if u.role == "환자"]
        at(0.5, lambda: tl.link("pair"))
        at(4.0, lambda: [core.set_human(k, lambda t: None) for k in pat])                  # 환자 손은 힘을 뺀다 (치료사 손이 굽혔다 편다)
        at(14.0, shot("5_pair"))
    else:
        at(0.5, lambda: tl.link("pair"))
        at(1.0, shot("5_pair_one_glove"))
    at(0.3, app.estop)
    at(0.8, shot("6_estop"))
    at(0.3, app.clear)
    at(0.3, lambda: app.nb.select(3))
    at(0.3, tf.start)
    at(0.8, shot("6_after_estop_needs_zero"))
    at(0.5, app.on_close)


def ui_test_exp(app, folder):
    """(점검용, --sim) 실험 탭 ⑥ ⑦ 만: 지도 저장 → 움직임 전달 → 힘 전달 (두 방식).  단추를 누르는 것과 같은 길로 시작한다."""
    core, root = app.core, app.root
    os.makedirs(folder, exist_ok=True)
    t = [0]

    def at(sec, fn):
        t[0] += int(sec * 1000)
        root.after(t[0], fn)

    def shot(name):
        return lambda: app.shot(os.path.join(folder, name + ".png"))
    tc, tm, tf = app.tabs[2], app.tabs[5], app.tabs[6]
    fxp = dict(C.FX_DEFAULT, reps=2, t_up=4.0, t_down=4.0, t_lead=4.0, t_rest=2.0)
    at(1.0, lambda: (app.nb.select(2), app.user.set("tester")))
    at(0.4, lambda: tc.reset(dict(C.CAL_DEFAULT, rate=1.5, hold=1.0, rest=1.0, release=3.0)))
    at(0.6, tc.start)
    at(24.0 * len(core.units) + 4.0, tc.save)                                   # 모터 측정은 다 끝나면 저절로 멈춘다
    at(1.0, lambda: [core.set_human(k, lambda t: 0.0) for k in core.units])       # 가상 손: 편다
    at(4.0, lambda: app.nb.select(5))
    at(0.5, lambda: tm.reset(dict(C.MX_DEFAULT, step_deg=150.0, steps=4, reps=2, t_hold=1.5, t_rest=1.0)))
    at(0.3, shot("7_motion_idle"))
    at(0.2, tm.start)
    at(20.0, shot("7_motion_running"))
    at(85.0, shot("7_motion_done"))
    at(0.5, tm.fit)
    at(0.5, shot("7_motion_fit"))
    at(0.5, lambda: app.nb.select(6))
    at(0.5, shot("8_force_idle"))
    at(3.0, lambda: tf.reset(fxp))
    at(0.3, tf.start)
    at(3.0, shot("8_force_lead"))
    at(18.0, shot("8_force_dq_running"))
    at(24.0, shot("8_force_dq_done"))
    at(4.0, lambda: tf.mode.set("K"))
    at(0.3, tf.start)
    at(46.0, shot("8_force_K_done"))
    at(1.0, app.on_close)


def main(kind="check"):
    name = C.KINDS[kind][0]
    ap = argparse.ArgumentParser(description=f"손 재활 장갑 — {name} (1221)")
    ap.add_argument("--gloves", nargs="+", default=None, metavar="장갑:손", help="예) G2:H1   또는   G1:H2 G2:H1   (주면 시작 설정 창을 띄우지 않음)")
    ap.add_argument("--patient", default="G2", help="장갑 2개일 때 환자가 끼는 장갑 (기본 G2)")
    ap.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    ap.add_argument("--vision", default="new", choices=["new", "none"], help="같이 켤 비전 프로그램")
    ap.add_argument("--sim", action="store_true", help="모터 · 카메라 없이 가상 손가락으로")
    ap.add_argument("--no-motor", action="store_true", help="비전만 확인 (모터 장치를 열지 않음)")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--slow", action="store_true", help="느린 손 보완판: 방향을 스풀이 돈 빠르기 대신 돈 양으로 판정")
    ap.add_argument("--rewire", nargs="*", default=[], metavar="장갑", help="중지 줄을 엄지 FLEX · 검지 EXT 모터에 옮겨 단 장갑 (손가락은 M 만)")
    ap.add_argument("--vrec", default=C.c16.VREC_DEFAULT, choices=list(C.c16.VREC_MODES))
    ap.add_argument("--ui-test", default="", metavar="폴더", help=argparse.SUPPRESS)
    a = ap.parse_args()
    C.set_slow(a.slow)
    saved = {}
    try:
        with open(settings_path(kind), "r", encoding="utf-8") as fp:
            saved = json.load(fp)
    except (OSError, ValueError):
        pass
    if a.gloves:
        cfg = argparse.Namespace(sim=a.sim, no_motor=a.no_motor and not a.sim, gloves=[tuple(x.split(":")) for x in a.gloves], patient=a.patient, fingers=a.fingers,
                                 vision=a.vision, no_log=a.no_log or a.no_motor, session="", rewire=a.rewire, vrec=a.vrec)
    else:
        if a.sim:
            saved["mode"] = "sim"
        elif a.no_motor:
            saved["mode"] = "vision"
        got = ask_config(saved, kind)
        if got is None:
            return
        got["user"] = saved.get("user", "")
        if saved.get("lc_port"):
            got["lc_port"] = saved["lc_port"]
        saved = got
        try:
            with open(settings_path(kind), "w", encoding="utf-8") as fp:
                json.dump(got, fp, indent=1, ensure_ascii=False)
        except OSError:
            pass
        cfg = argparse.Namespace(sim=got["mode"] == "sim", no_motor=got["mode"] == "vision", gloves=sorted(got["gloves"].items()), patient=got["patient"],
                                 fingers=got["fingers"], vision=got["vision"], no_log=a.no_log or got["mode"] == "vision", session="", rewire=got.get("rewire", []),
                                 vrec=got.get("vrec", C.c16.VREC_DEFAULT))
    try:
        core = C.Core20(cfg, kind)
    except Exception as e:                                    # 모터 장치(DAQ)나 비전 수신 포트를 못 연 경우
        import traceback
        traceback.print_exc()
        import tkinter as tk
        from tkinter import messagebox
        r = tk.Tk()
        r.withdraw()
        messagebox.showerror("시작할 수 없습니다", f"{e}\n\n· 모터 전원과 DAQ 연결을 확인하세요.\n· 다른 모터 프로그램 (1216 glove_app, 또 하나의 1220 프로그램 등) 이 켜져 있으면 끄세요.")
        r.destroy()
        return
    load_params(core)
    if not cfg.sim and cfg.vision != "none" and not GA.vision_alive(core.rig.rx):
        err = GA.launch_vision("new", [h for _, h in cfg.gloves])
        if err:
            print(err)
    core.start()
    try:
        app = App(core, cfg, kind, saved)
        if a.ui_test:
            app.root.attributes("-topmost", True)
            (ui_test_exp if (os.environ.get("UI_TEST_EXP") and kind == "check") else ui_test)(app, a.ui_test)
        app.run()
    finally:
        core.close()


if __name__ == "__main__":
    main("check")
