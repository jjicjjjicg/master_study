"""
glove_app.py — 1213 통합 실행 프로그램 (2026-12-13).  비전 + 모터 제어를 창 하나에서 탭 순서대로.

실행:  run.bat            시작 설정 창 → 장갑·손가락·비전을 고르고 '시작' (비전 프로그램도 같이 켠다)
       run_sim.bat        모터·카메라 없이 가상 손가락으로 연습 (화면 흐름 확인용)
       run_vision.bat     비전 프로그램만 따로
       (시작 설정 창의 '비전만 확인' = --no-motor: 모터 장치를 열지 않고 마커 검출만 본다)
       쓰는 법은 README.md

화면
  위        : 안내 문구(지금 무엇을 하는 중인지) · 비상정지(Space/Esc) · 정지 해제 · 비전 켜기
  오른쪽    : 비전 상태 — 손마다 검출 여부, 마커별 보임/가려짐/안 보임, 손가락 굽힘
  탭 ①      : 동작 확인        FLEX / EXT 를 당겨 굽힘·폄이 되는지 (지도 없이)
  탭 ②      : 캘리브레이션     늘어짐(슬랙) 보상용 길이 지도 + 손가락이 움직이기 시작하는 장력(데드존)
  탭 ③      : 캘리브레이션 확인 자유 움직임에서 스풀이 지도를 얼마나 따라가는지 (오차, RMSE)
  탭 ④      : 양방향 제어      K, B 조절 · 목표 굽힘 / 현재 굽힘 / 전달되는 힘

탭을 더하려면 (예: 환자 실험)
  아래 Tab 을 물려받는 클래스를 하나 만들고 (build 에서 화면을 만들고, tick 에서 80 ms 마다 그림) 맨 아래 TABS 목록에 넣으면 된다.
  제어 동작이 더 필요하면 core.py 의 Core 에 mode 를 하나 더한다.

제어는 core.py, 비전 프로그램은 vision_1213.py (같은 폴더).
상태: 가상 손가락(--sim)과, 실제 카메라의 '비전만 확인'(--no-motor)에서만 돌려 봤다. 실제 모터에서는 아직 돌려 보지 않았다.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import core as C                    # noqa: E402
from core import NAMES, NAN, g2     # noqa: E402

VISION_PY = r"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe"
SETTINGS = os.path.join(HERE, "settings.json")
FONT = "맑은 고딕"
COL = dict(flex="#2e7d32", ext="#c62828", target="#1565c0", now="#ef6c00", ok="#2e7d32", warn="#f9a825", bad="#c62828",
           grey="#9e9e9e", ink="#222222", sub="#666666", line="#d0d0d0", panel="#f6f7f9")
HAND_COLOR = {"H1": "빨강", "H2": "초록"}                     # 손등 마커 색 (비전: --back-colors red green)
FINGER_KEY = {"T": "thumb", "I": "index", "M": "middle"}
FINGER_KO = {"thumb": "엄지", "index": "검지", "middle": "중지"}
MARKER_COLOR = {"thumb": "#e91e63", "index": "#1e88e5", "middle": "#fbc02d"}      # 실제 마커 색: 분홍 / 파랑 / 노랑
JOINT_KO = {"MCP": "MCP", "PIP": "PIP", "DIP": "DIP", "IP": "IP", "끝": "끝"}


# ═══════════════════════════════════════════════════════ 비전 프로그램
VISION_PROC = []                    # 이 프로그램이 켠 비전 프로그램 (창을 닫아도 비전은 계속 켜 둔다)


def vision_alive(rx, wait=1.2):
    t0 = time.time()
    while time.time() - t0 < wait:
        cur = getattr(rx, "latest", None)
        if cur is not None and time.time() - cur[1] < 1.0:
            return True
        time.sleep(0.1)
    return False


def launch_vision(kind, two_hands):
    """kind: "new" = 이 폴더의 vision_1213.py (마커 상태 표시, 늘 두 손 모드) | "old" = 1129 폴더의 step4_finger_bend_3d_v2.py"""
    if not os.path.isfile(VISION_PY):
        return "비전용 파이썬이 없음: " + VISION_PY
    if kind == "new":
        cmd = [VISION_PY, os.path.join(HERE, "vision_1213.py"), "--hands", "2", "--back-colors", "red", "green", "--band"]
    else:
        cmd = [VISION_PY, "step4_finger_bend_3d_v2.py"] + (["--hands", "2", "--back-colors", "red", "green"] if two_hands else ["--back-color", "red"]) + ["--band"]
    print("비전 실행:", " ".join(cmd[1:]))
    VISION_PROC.append(subprocess.Popen(cmd, cwd=C.OLD, creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0)))
    return ""


# ═══════════════════════════════════════════════════════ 그리기 도우미
def hbar(cv, x, y, w, frac, col, label, txt, h=8, mark=None, mark_col=None):
    """가로 막대. frac 0~1. mark = 막대 위에 세로선으로 표시할 값(0~1)."""
    cv.create_text(x - 6, y, text=label, anchor="e", font=(FONT, 9), fill=COL["ink"])
    cv.create_rectangle(x, y - h, x + w, y + h, outline="#cccccc", fill="#f3f5f7")
    if frac == frac:
        cv.create_rectangle(x, y - h, x + w * C.clamp(frac, 0.0, 1.0), y + h, outline="", fill=col)
    if mark is not None and mark == mark:
        mx = x + w * C.clamp(mark, 0.0, 1.0)
        cv.create_line(mx, y - h - 4, mx, y + h + 4, fill=mark_col or COL["target"], width=3)
    cv.create_text(x + w + 6, y, text=txt, anchor="w", font=("Consolas", 9), fill=COL["ink"])


def chart(cv, x, y, w, h, series, t_now, span, lo, hi, title="", labels=None, zero=None):
    """시간 그래프 하나 (세로축 하나). series: [(점 [(t, 값)], 색, 굵기, 점선)].  labels: (아래 글자, 위 글자)."""
    cv.create_rectangle(x, y, x + w, y + h, outline=COL["line"], fill="#fbfbfc")
    if zero is not None and lo < zero < hi:
        zy = y + h - h * (zero - lo) / (hi - lo)
        cv.create_line(x, zy, x + w, zy, fill="#bdbdbd")
    if title:
        cv.create_text(x + 4, y - 9, text=title, anchor="w", font=(FONT, 9), fill=COL["sub"])
    if labels:
        cv.create_text(x - 4, y + h, text=labels[0], anchor="se", font=("Consolas", 8), fill=COL["sub"])
        cv.create_text(x - 4, y, text=labels[1], anchor="ne", font=("Consolas", 8), fill=COL["sub"])
    for pts, col, wd, dash in series:
        seg = []
        for t, v in pts:
            if v != v or t_now - t > span:
                if len(seg) >= 4:
                    cv.create_line(*seg, fill=col, width=wd, dash=dash)
                seg = []
                continue
            seg += [x + w * (1.0 - (t_now - t) / span), y + h - h * (C.clamp(v, lo, hi) - lo) / (hi - lo)]
        if len(seg) >= 4:
            cv.create_line(*seg, fill=col, width=wd, dash=dash)


def finger_pic(cv, x, y, q, col, width=9, dash=None, scale=1.0):
    """옆에서 본 손가락 (마디 3개). q 0 = 쭉 폄, 1 = 다 굽힘."""
    if q != q:
        return
    q = C.clamp(q, -0.1, 1.15)
    px, py, ang = x, y, 0.0
    pts = [px, py]
    for L in (38 * scale, 28 * scale, 22 * scale):
        ang += q * 75.0
        px += L * math.cos(math.radians(ang))
        py += L * math.sin(math.radians(ang))
        pts += [px, py]
    cv.create_line(*pts, fill=col, width=width, capstyle="round", joinstyle="round", dash=dash)
    if dash is None:
        for i in range(0, len(pts) - 2, 2):
            cv.create_oval(pts[i] - 4, pts[i + 1] - 4, pts[i] + 4, pts[i + 1] + 4, fill="white", outline=col, width=2)


def draw_map(cv, u, x0, y0, w, h, live=None, rows=None):
    """길이 지도 (손가락마다 하나). 왼쪽 FLEX, 오른쪽 EXT. 가로 = 굽힘 q, 세로 = 스풀 각도. 굵은 선 = 지도."""
    m = u.map
    one = m.get("one") if m else None
    for j, (key, name, col) in enumerate((("F", "FLEX 스풀 [°]", COL["flex"]), ("E", "EXT 스풀 [°]", COL["ext"]))):
        xa, wa = x0 + j * (w / 2 + 10), w / 2 - 20
        cv.create_rectangle(xa, y0, xa + wa, y0 + h, outline="#bbbbbb")
        cv.create_text(xa + 4, y0 - 10, text=name + "   굵은 선 = 지도", anchor="w", font=(FONT, 9), fill=col)
        vals = list(one[key]) if one else []
        empty = getattr(u, "empty_text", "지도 없음")
        if rows:
            vals += [r[2 + j] for r in rows]
        if live:
            vals.append(live[1 + j])
        if not vals:
            cv.create_text(xa + wa / 2, y0 + h / 2, text=empty, font=(FONT, 11), fill=COL["grey"])
            continue
        lo, hi = min(vals), max(vals)
        hi = hi if hi - lo > 50 else lo + 50
        X = lambda q: xa + wa * max(-0.05, min(1.1, q)) / 1.15 + wa * 0.05 / 1.15      # noqa: E731
        Y = lambda v: y0 + h - h * (v - lo) / (hi - lo)                                # noqa: E731
        cv.create_text(xa + 3, y0 + 8, text=f"{hi:.0f}", anchor="w", font=("Consolas", 8))
        cv.create_text(xa + 3, y0 + h - 8, text=f"{lo:.0f}", anchor="w", font=("Consolas", 8))
        cv.create_text(X(0.0), y0 + h + 9, text="편 자세", font=(FONT, 8), fill=COL["sub"])
        cv.create_text(X(1.0), y0 + h + 9, text="다 굽힘", font=(FONT, 8), fill=COL["sub"])
        if rows:
            for r in rows:
                cv.create_rectangle(X(r[1]) - 1, Y(r[2 + j]) - 1, X(r[1]) + 1, Y(r[2 + j]) + 1, outline="", fill="#999999" if r[0] == "flex" else "#ddbbbb")
        if one:
            cv.create_line(*[c for q, v in zip(C.QS, one[key]) for c in (X(q), Y(v))], fill=col, width=3)
        if live and live[0] == live[0]:
            cv.create_oval(X(live[0]) - 5, Y(live[1 + j]) - 5, X(live[0]) + 5, Y(live[1 + j]) + 5, outline="#111111", width=2)


# ═══════════════════════════════════════════════════════ 탭의 틀
class Tab:
    """탭 하나. build() 에서 화면을 만들고, 이 탭이 보이는 동안 tick() 이 80 ms 마다 불린다."""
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

    # ── 여러 탭이 같이 쓰는 것 ──
    def picker(self, parent, on=True):
        """손가락 고르기 (장갑별 체크 상자). 돌려주는 함수 = 고른 손가락 이름 목록 (예: ["G2_I", "G2_M"])"""
        tk, ttk = self.tk, self.ttk
        box = ttk.LabelFrame(parent, text="손가락 고르기", padding=4)
        vars_ = {}
        for r, (glove, hand) in enumerate(self.cfg.gloves):
            role = next((u.role for u in self.core.units.values() if u.glove == glove), "")
            ttk.Label(box, text=f"{glove}" + (f" ({role})" if role else ""), font=(FONT, 9, "bold")).grid(row=r, column=0, sticky="w", padx=(2, 8))
            for c, fid in enumerate(self.cfg.fingers):
                v = tk.BooleanVar(value=on)
                ttk.Checkbutton(box, text=NAMES[fid], variable=v).grid(row=r, column=1 + c, padx=2)
                vars_[f"{glove}_{fid}"] = v
        return box, (lambda: [k for k, v in vars_.items() if v.get()])

    def param_grid(self, parent, spec, store):
        """설정 값 입력 칸. 돌려주는 함수 = 칸의 값을 store 에 넣기."""
        tk, ttk = self.tk, self.ttk
        vars_ = {}
        for i, (k, v, desc) in enumerate(spec):
            ttk.Label(parent, text=desc, font=(FONT, 9)).grid(row=i, column=0, sticky="w", padx=4, pady=0)
            var = tk.StringVar(value=f"{store.get(k, v):g}")
            ttk.Entry(parent, textvariable=var, width=7).grid(row=i, column=1, padx=4)
            vars_[k] = var

        def apply():
            with self.core.rig.lock:
                for k, var in vars_.items():
                    try:
                        store[k] = float(var.get())
                    except ValueError:
                        var.set(f"{store[k]:g}")
        return apply

    def slider(self, parent, text, key, lo, hi, step, fmt="{:.1f}", unit=""):
        """core.LP[key] 를 바로 바꾸는 슬라이더."""
        tk, ttk = self.tk, self.ttk
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=1)
        val = tk.StringVar()
        ttk.Label(row, text=text, font=(FONT, 10)).pack(side="left")
        ttk.Label(row, textvariable=val, font=("Consolas", 11, "bold"), width=9, anchor="e").pack(side="right")

        def on(v):
            x = round(float(v) / step) * step
            with self.core.rig.lock:
                self.core.LP[key] = x
            val.set(fmt.format(x) + unit)
        sc = tk.Scale(parent, from_=lo, to=hi, resolution=step, orient="horizontal", showvalue=False, command=on, length=260)
        sc.set(self.core.LP[key])
        sc.pack(fill="x")
        on(self.core.LP[key])
        return sc

    def ok_to_start(self):
        if self.core.rig.estop:
            self.core.msg = "정지 상태입니다 → '정지 해제' 를 먼저"
            return False
        return True


# ═══════════════════════════════════════════════════════ ① 동작 확인
class TabCheck(Tab):
    title = "① 동작 확인"

    def build(self):
        tk, ttk = self.tk, self.ttk
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        box, self.sel = self.picker(left)
        box.pack(anchor="w")
        fr = ttk.LabelFrame(left, text="당기는 힘", padding=4)
        fr.pack(anchor="w", fill="x", pady=6)
        self.T = tk.DoubleVar(value=4.0)
        self.Tt = tk.StringVar()
        tk.Scale(fr, from_=1.0, to=C.JOG_TMAX, resolution=0.5, orient="horizontal", variable=self.T, showvalue=False, length=240,
                 command=lambda v: self.Tt.set(f"{float(v):.1f} N")).pack(side="left")
        ttk.Label(fr, textvariable=self.Tt, font=("Consolas", 11, "bold")).pack(side="left", padx=6)
        self.Tt.set("4.0 N")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=4)
        for text, act, col in (("굽히기\n(누르는 동안)", "flex", COL["flex"]), ("펴기\n(누르는 동안)", "ext", COL["ext"])):
            b = tk.Button(row, text=text, width=13, height=3, bg=col, fg="white", font=(FONT, 11, "bold"), activebackground=col, activeforeground="white")
            b.pack(side="left", padx=3)
            b.bind("<ButtonPress-1>", lambda e, a=act: self.press(a))
            b.bind("<ButtonRelease-1>", lambda e: self.core.start_jog(self.sel(), "release", self.T.get()))
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=4)
        ttk.Button(row, text="자동 점검 (손가락 하나씩)", command=lambda: self.press("auto")).pack(side="left", padx=3)
        ttk.Button(row, text="정지", command=lambda: self.core.stop("정지")).pack(side="left", padx=3)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], text=(
            "지도 없이 모터와 텐던이 제대로 움직이는지 보는 곳입니다.\n\n"
            "· 굽히기 / 펴기: 버튼을 누르고 있는 동안 그 텐던을\n  위의 힘까지 천천히 당깁니다 (1.5 N/s). 떼면 힘을 뺍니다.\n"
            "· 자동 점검: 손가락 하나씩 폄 → 굽힘 → 폄을 하고\n  스풀이 돌았는지, 손가락이 움직였는지(비전) 표로 보여 줍니다.\n"
            "  (손가락 하나에 약 20 초. 손은 힘을 뺍니다)\n\n"
            "손가락은 보통 2~3 N 부터 움직이기 시작합니다.")).pack(anchor="w", pady=8)
        self.cv = tk.Canvas(self.frame, background="white", width=600, height=640, highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True, padx=6)

    def press(self, act):
        if self.ok_to_start():
            self.core.start_jog(self.sel(), act, self.T.get())

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        y = 20
        for u in core.units.values():
            cv.create_text(10, y, anchor="w", font=(FONT, 11, "bold"), text=u.label + (f"  ({u.role})" if u.role else ""))
            deg = u.f.est.raw_deg
            hbar(cv, 150, y + 22, 280, deg / 200.0, COL["target"], "손가락 굽힘 (비전)", (f"{deg:.0f}°" if deg == deg else "—") + ("" if u.f.est.ok else f"  [{core.vision_why(u)}]"))
            for k, (m, nm, col) in enumerate(((u.f.flex, "FLEX (굽힘 텐던)", COL["flex"]), (u.f.ext, "EXT (폄 텐던)", COL["ext"]))):
                hbar(cv, 150, y + 44 + 22 * k, 280, abs(m.applied_N) / C.JOG_TMAX, col if m.applied_N >= 0 else COL["grey"], nm, f"{m.applied_N:+.1f} N   스풀 {m.deg:6.0f}°")
            y += 96
        y += 6
        cv.create_text(10, y, anchor="w", font=(FONT, 11, "bold"), text="자동 점검 결과")
        y += 22
        if not core.jog_res:
            cv.create_text(10, y, anchor="w", font=(FONT, 9), fill=COL["sub"], text="아직 없음 → '자동 점검'")
        else:
            heads = ("손가락", "FLEX 모터", "손가락 굽힘", "EXT 모터", "손가락 폄", "판정")
            xs = (10, 110, 210, 320, 420, 520)
            for x, t in zip(xs, heads):
                cv.create_text(x, y, anchor="w", font=(FONT, 9, "bold"), text=t, fill=COL["sub"])
            for key, r in core.jog_res.items():
                y += 22
                u = core.units[key]
                cells = [(u.label, COL["ink"]),
                         (("✓" if r["flex_ok"] else "✗") + f" 스풀 {r['flex_spool']:+.0f}°", COL["ok"] if r["flex_ok"] else COL["bad"]),
                         ((("✓" if r["bend_ok"] else "✗") + f" {r['bend']:+.0f}°") if r["vis"] else "비전 없음", COL["ok"] if r["bend_ok"] else COL["bad"]),
                         (("✓" if r["ext_ok"] else "✗") + f" 스풀 {r['ext_spool']:+.0f}°", COL["ok"] if r["ext_ok"] else COL["bad"]),
                         ((("✓" if r["back_ok"] else "✗") + f" {-r['back']:+.0f}°") if r["vis"] else "비전 없음", COL["ok"] if r["back_ok"] else COL["bad"]),
                         ("정상" if r["ok"] else "확인 필요", COL["ok"] if r["ok"] else COL["bad"])]
                for x, (t, col) in zip(xs, cells):
                    cv.create_text(x, y, anchor="w", font=(FONT, 10), text=t, fill=col)
            cv.create_text(10, y + 26, anchor="w", font=(FONT, 9), fill=COL["sub"],
                           text="기준: 스풀이 100° 넘게 감김, 손가락이 20° 넘게 굽음, 굽은 양의 60 % 넘게 다시 펴짐")


# ═══════════════════════════════════════════════════════ ② 캘리브레이션
class TabCalib(Tab):
    title = "② 캘리브레이션"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        box, self.sel = self.picker(left)
        box.pack(anchor="w")
        pf = ttk.LabelFrame(left, text="설정", padding=2)
        pf.pack(anchor="w", pady=4)
        self.apply_cal = self.param_grid(pf, g2.CAL_PARAMS, core.CP)
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=2)
        ttk.Button(row, text="① 캘리브레이션 (지도 + 데드존)", command=self.do_cal).pack(side="left", padx=2)
        ttk.Button(row, text="정지", command=lambda: core.stop("정지")).pack(side="left", padx=2)
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=2)
        ttk.Button(row, text="② 지도 다듬기 (선택)", command=self.do_learn).pack(side="left", padx=2)
        ttk.Button(row, text="③ 데드존만 다시 재기", command=self.do_dz).pack(side="left", padx=2)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], text=(
            "지도는 손가락마다 하나입니다 (FLEX 곡선 1 개, EXT 곡선 1 개).\n"
            "① 손은 힘을 뺍니다. 모터가 손가락을 천천히 굽혔다 폅니다 (손가락 하나에 약 1 분).\n"
            "   → 지도(늘어짐 보상) + 움직이기 시작하는 장력(데드존)\n"
            "   지도는 세게 당기지 않은 쪽 텐던의 기록으로 만듭니다.\n"
            "② (선택) 약한 힘으로 거두는 동안 직접 천천히 서너 번 굽혔다 펴고 '정지'\n"
            "   → 같은 지도를 그 기록으로 고칩니다 (스스로 못 움직이면 옆에서 손가락을 잡고).\n"
            "③ 지도는 두고 데드존만 다시 잽니다 (손가락 하나에 약 40 초)")).pack(anchor="w", pady=4)
        self.res = tk.Text(left, width=66, height=12, font=("Consolas", 9))
        self.res.pack(anchor="w", pady=2)
        right = ttk.Frame(self.frame)
        right.pack(side="left", fill="both", expand=True, padx=6)
        top = ttk.Frame(right)
        top.pack(fill="x")
        ttk.Label(top, text="지도 보기:", font=(FONT, 10)).pack(side="left")
        self.show = tk.StringVar(value=next(iter(core.units)))
        for k, u in core.units.items():
            ttk.Radiobutton(top, text=u.label, value=k, variable=self.show).pack(side="left", padx=3)
        self.cv = tk.Canvas(right, background="white", width=560, height=400, highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        dz = ttk.LabelFrame(right, text="움직이기 시작하는 장력 (데드존) [N]  —  ④ 양방향 제어의 '데드존 보상' 이 쓰는 값", padding=4)
        dz.pack(fill="x", pady=4)
        self.dz_vars, self.dz_last, self.dz_src = {}, {}, {}
        for r, (k, u) in enumerate(core.units.items()):
            ttk.Label(dz, text=u.label, font=(FONT, 9, "bold")).grid(row=r, column=0, sticky="w", padx=4)
            vs = []
            for c, nm in enumerate(("FLEX", "EXT")):
                ttk.Label(dz, text=nm, font=(FONT, 9)).grid(row=r, column=1 + 2 * c, padx=(8, 2))
                v = tk.StringVar(value=f"{u.dz[c]:.1f}")
                ttk.Entry(dz, textvariable=v, width=5).grid(row=r, column=2 + 2 * c)
                vs.append(v)
            self.dz_vars[k], self.dz_last[k] = vs, list(u.dz)
            self.dz_src[k] = tk.StringVar(value=u.dz_src)
            ttk.Label(dz, textvariable=self.dz_src[k], font=(FONT, 9), foreground=COL["sub"]).grid(row=r, column=5, sticky="w", padx=8)
        ttk.Button(dz, text="직접 고친 값 저장", command=self.save_dz).grid(row=0, column=6, rowspan=2, padx=8)
        self.last_text = None

    def do_cal(self):
        self.apply_cal()
        if self.ok_to_start():
            self.core.start_calib(self.sel())

    def do_learn(self):
        if not self.ok_to_start():
            return
        keys = self.sel()
        if self.core.sim:                                     # 가상 손가락: 스스로 굽혔다 폄
            for k in keys:
                self.core.set_human(k, lambda t: 0.0 if t < 4 else 0.5 - 0.5 * math.cos(2 * math.pi * 0.08 * (t - 4)))
        self.core.start_free(keys, learn=True)

    def do_dz(self):
        self.apply_cal()
        if self.ok_to_start():
            self.core.start_dz(self.sel(), t_max=self.core.CP["t_flex"], rate=self.core.CP["rate"])

    def save_dz(self):
        for k, vs in self.dz_vars.items():
            try:
                a, b = float(vs[0].get()), float(vs[1].get())
            except ValueError:
                continue
            if [a, b] != [round(x, 1) for x in self.core.units[k].dz]:
                self.core.set_dz(k, a, b)

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        u = core.units[self.show.get()]
        c = core.cal if (core.cal and core.cal["u"] is u and core.mode == "calib") else None
        deg = u.f.est.raw_deg
        hbar(cv, 130, 16, 280, deg / 200.0, COL["target"], "손가락 굽힘 (비전)", (f"{deg:.0f}°" if deg == deg else "—") + ("" if u.f.est.ok else f"  [{u.f.est.why}]"))
        hbar(cv, 130, 38, 280, abs(u.f.flex.applied_N) / 6.0, COL["flex"] if u.f.flex.applied_N >= 0 else COL["grey"], "FLEX", f"{u.f.flex.applied_N:+.2f} N   스풀 {u.f.flex.deg:.0f}°")
        hbar(cv, 130, 60, 280, abs(u.f.ext.applied_N) / 6.0, COL["ext"] if u.f.ext.applied_N >= 0 else COL["grey"], "EXT", f"{u.f.ext.applied_N:+.2f} N   스풀 {u.f.ext.deg:.0f}°")
        rows = live = None
        if c and c["rows"]:
            vo = c["v_open"]
            full = max(20.0, (c["v_hold"] or 0) - vo) if c["holds"] else 150.0
            rows = [(p, (v - vo) / full, f_, e_) for p, v, f_, e_ in c["rows"][::max(1, len(c["rows"]) // 400)]]
            live = ((deg - vo) / full, u.f.flex.deg, u.f.ext.deg)
        H = max(160, int(cv.winfo_height()) - 170)
        W = max(420, int(cv.winfo_width()) - 30)
        if c:
            class _Empty:                                     # 재는 동안에는 예전 지도를 가리고 기록 점만 보여 준다
                map = None
                empty_text = "재는 중 — 굽히기 시작하면 점이 쌓입니다"
            draw_map(cv, _Empty, 16, 108, W, H, live, rows)
        else:
            draw_map(cv, u, 16, 108, W, H)
        m = u.map
        if c:
            txt = "재는 중.  가로 = 굽힘 (0 편 자세 ~ 1 끝까지).  회색 점 = 굽히는 동안의 기록, 연한 점 = 펴는 동안의 기록"
        elif not m:
            txt = "지도 없음 → '① 캘리브레이션'"
        else:
            txt = (f"지도: {m.get('date', '')}   굽힘 범위 {m['q_full_deg']:.0f}°   " + (f"[{u.map_from}]   " if u.map_from else "")
                   + (f"다듬음: {m['one'].get('date', '')}" if m["one"]["src"] == "refined" else "캘리브레이션으로 만든 지도 (다듬지 않음)"))
        cv.create_text(16, 108 + H + 28, anchor="w", font=(FONT, 9), fill=COL["sub"], text=txt)
        text = core.report
        if text != self.last_text:
            self.last_text = text
            self.res.delete("1.0", "end")
            self.res.insert("end", text or "")
            self.res.see("end")
        for k, vs in self.dz_vars.items():                    # 재서 바뀐 값은 칸에도 반영
            uu = core.units[k]
            if list(uu.dz) != self.dz_last[k]:
                self.dz_last[k] = list(uu.dz)
                vs[0].set(f"{uu.dz[0]:.1f}")
                vs[1].set(f"{uu.dz[1]:.1f}")
            if self.dz_src[k].get() != uu.dz_src:
                self.dz_src[k].set(uu.dz_src)


# ═══════════════════════════════════════════════════════ ③ 캘리브레이션 확인
VERIFY_PARAMS = [p for p in g2.RUN_PARAMS if p[0] in ("t_take", "kp", "ki", "kd", "margin", "lead", "u_pay", "po_ext", "pre_n", "rest_s", "tau_vis")]


class TabVerify(Tab):
    title = "③ 캘리브레이션 확인"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        box, self.sel = self.picker(left)
        box.pack(anchor="w")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=6)
        ttk.Button(row, text="0점 잡고 시작", command=self.do_start).pack(side="left", padx=2)
        ttk.Button(row, text="정지", command=lambda: core.stop("정지")).pack(side="left", padx=2)
        ttk.Button(row, text="통계 지우기", command=core.reset_stats).pack(side="left", padx=2)
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], text=(
            "연결 힘 없이 손가락을 직접 굽혔다 펴 봅니다.\n"
            "텐던이 늘어지지 않게 스풀이 지도를 따라 감기는지 확인합니다.\n\n"
            "· 오차 = 지도가 말하는 스풀 각도 − 실제 스풀 각도\n"
            "   + 는 덜 감김(늘어짐이 남음), − 는 더 감김\n"
            "· RMSE = 움직이는 동안의 오차를 제곱 평균한 값 (작을수록 좋음)\n"
            "· 손가락이 무겁게 느껴지면 반대쪽 텐던이 못 풀리는 것\n"
            "   → 지도를 다시 만들거나 아래 설정을 조절")).pack(anchor="w", pady=4)
        pf = ttk.LabelFrame(left, text="자유 움직임 설정 (바꾼 뒤 '적용')", padding=2)
        pf.pack(anchor="w", pady=4)
        self.apply_run = self.param_grid(pf, [(k, v, d.split(" (")[0][:34]) for k, v, d in VERIFY_PARAMS], core.RP)
        ttk.Button(left, text="적용", command=self.apply_run).pack(anchor="w", padx=4)
        self.cv = tk.Canvas(self.frame, background="white", width=600, height=640, highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True, padx=6)

    def do_start(self):
        self.apply_run()
        if not self.ok_to_start():
            return
        keys = self.sel()
        if self.core.sim:
            for k in keys:
                self.core.set_human(k, lambda t: 0.0 if t < 4 else 0.45 - 0.4 * math.cos(2 * math.pi * 0.25 * (t - 4)))
        self.core.start_free(keys)

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        W = max(520, int(cv.winfo_width()) - 20)
        Hc = max(300, int(cv.winfo_height()) - 10)
        with core.rig.lock:
            hist = {k: list(u.hist) for k, u in core.units.items()}
            now = core.clock
        running = core.mode in ("zero", "pre", "free") and not core.link
        units = list(core.active) if running else [core.units[k] for k in self.sel()]
        if not units:
            cv.create_text(20, 30, anchor="w", font=(FONT, 10), text="손가락을 고르고 '0점 잡고 시작'", fill=COL["sub"])
            return
        bh = max(108, min(230, Hc // len(units)))               # 손가락 한 줄의 높이 (6개까지 한 화면)
        y = 6
        for u in units:
            on = running and core.mode == "free" and u in core.active
            m = u.map
            state = "지도 없음 → ② 캘리브레이션" if not m else (({"flex": "굽히는 중", "ext": "펴는 중", "idle": "멈춤"}[u.dir]) if on else "—")
            cv.create_text(10, y + 10, anchor="w", font=(FONT, 11, "bold"), text=u.label, fill=COL["ink"])
            cv.create_text(92, y + 10, anchor="w", font=(FONT, 10, "bold"), text=state, fill={"flex": COL["flex"], "ext": COL["ext"]}.get(u.dir, COL["sub"]) if on else COL["grey"])
            if not m:
                y += bh
                continue
            qq = u.q if on else u.qv_now()
            bx = 206
            cv.create_text(bx - 4, y + 10, anchor="e", font=(FONT, 9), text="굽힘")
            cv.create_rectangle(bx, y + 4, bx + 100, y + 16, outline="#cccccc", fill="#f3f5f7")
            if qq == qq:
                cv.create_rectangle(bx, y + 4, bx + 100 * C.clamp(qq, 0.0, 1.0), y + 16, outline="", fill="#6a1b9a")
            cv.create_text(bx + 106, y + 10, anchor="w", font=("Consolas", 9), text=f"{100 * qq:3.0f} %" if qq == qq else "비전 없음")
            cv.create_text(bx + 170, y + 10, anchor="w", font=(FONT, 8), fill=COL["sub"],
                           text=f"지도 {m.get('date', '')[5:16]}" + (f" [{u.map_from}]" if u.map_from else "") + (" · 다듬음" if m["one"]["src"] == "refined" else "")
                           + f" · 데드존 {u.dz[0]:.1f} / {u.dz[1]:.1f} N")
            s_ = u.stat
            h = hist[u.key]
            cw = (W - 110) // 2
            for j, (nm, col, i_deg, i_map, kk) in enumerate((("FLEX", COL["flex"], C.H_FDEG, C.H_FMAP, "F"), ("EXT", COL["ext"], C.H_EDEG, C.H_EMAP, "E"))):
                mtr = u.f.flex if j == 0 else u.f.ext
                cx = 52 + j * (cw + 56)
                vals = [p[i_deg] for p in h] + [p[i_map] for p in h if p[i_map] == p[i_map]]
                lo, hi = (min(vals), max(vals)) if vals else (0.0, 1.0)
                hi = hi if hi - lo > 100 else lo + 100
                pad = 0.08 * (hi - lo)
                chart(cv, cx, y + 40, cw, bh - 72, [([(p[C.H_T], p[i_map]) for p in h], "#9e9e9e", 4, None), ([(p[C.H_T], p[i_deg]) for p in h], col, 2, None)],
                      now, 15.0, lo - pad, hi + pad, title=f"{nm} 스풀 [°]  회색 = 지도, 색 = 실제     지령 {mtr.applied_N:+.2f} N", labels=(f"{lo:.0f}", f"{hi:.0f}"))
                if s_["n"]:
                    rm, mean = math.sqrt(s_["s" + kk] / s_["n"]), s_["b" + kk] / s_["n"]
                    txt = (f"지금 오차 {u.map_now[j] - mtr.deg:+5.0f}°   " if on else "") + f"RMSE {rm:4.0f}°   평균 {mean:+5.0f}°" + ("" if on else f"   (표본 {s_['n']})")
                else:
                    txt = "오차: 시작해서 손가락을 움직이면 표시"
                cv.create_text(cx, y + bh - 18, anchor="w", font=("Consolas", 9), text=txt, fill=COL["ink"])
            y += bh


# ═══════════════════════════════════════════════════════ ④ 양방향 제어
class TabBilateral(Tab):
    title = "④ 양방향 제어"

    def build(self):
        tk, ttk = self.tk, self.ttk
        core = self.core
        two = len(self.cfg.gloves) > 1
        left = ttk.Frame(self.frame)
        left.pack(side="left", fill="y")
        self.kind = tk.StringVar(value="pair" if two else "virtual")
        fr = ttk.LabelFrame(left, text="누구와 연결할까", padding=4)
        fr.pack(anchor="w", fill="x")
        rb = ttk.Radiobutton(fr, text="두 장갑  (치료사 ↔ 환자)", value="pair", variable=self.kind)
        rb.pack(anchor="w")
        if not two:
            rb.state(["disabled"])
        ttk.Radiobutton(fr, text="가상 상대  (화면에서 정한 목표 굽힘)", value="virtual", variable=self.kind).pack(anchor="w")
        box, self.sel = self.picker(left)
        box.pack(anchor="w", pady=4)
        fr = ttk.LabelFrame(left, text="연결 세기", padding=4)
        fr.pack(anchor="w", fill="x")
        self.slider(fr, "K  스프링 (굽힘 차이 → 힘)", "K", 0.0, C.K_MAX, 0.5, "{:.1f}", " N")
        self.slider(fr, "B  댐퍼 (속도 차이 → 힘)", "B", 0.0, C.B_MAX, 0.05, "{:.2f}", " N·s")
        self.slider(fr, "힘 상한", "f_max", 1.0, g2.VSD_FMAX, 0.5, "{:.1f}", " N")
        self.two_way = tk.BooleanVar(value=bool(core.LP["two_way"]))
        self.dz_on = tk.BooleanVar(value=bool(core.LP["dz_on"]))
        self.link_on = tk.BooleanVar(value=bool(core.LP["on"]))
        self.auto = tk.BooleanVar(value=bool(core.LP["auto"]))
        for text, var, key in (("치료사에게도 힘 전달 (양방향)", self.two_way, "two_way"), ("데드존 보상", self.dz_on, "dz_on")):
            ttk.Checkbutton(fr, text=text, variable=var, command=lambda v=var, k=key: self.set_lp(k, int(v.get()))).pack(anchor="w")
        self.slider(fr, "   보상 비율 (0~1)", "dz_gain", 0.0, 1.0, 0.05, "{:.2f}")
        fr = ttk.LabelFrame(left, text="가상 상대의 목표 굽힘", padding=4)
        fr.pack(anchor="w", fill="x", pady=4)
        self.slider(fr, "목표 (0 편 자세 ~ 1 다 굽힘)", "q_p", 0.0, 1.0, 0.05, "{:.2f}")
        ttk.Checkbutton(fr, text="자동 왕복 (0.15 ↔ 0.75, 6 초에 한 번)", variable=self.auto, command=lambda: self.set_lp("auto", int(self.auto.get()))).pack(anchor="w")
        row = ttk.Frame(left)
        row.pack(anchor="w", pady=6)
        tk.Button(row, text="0점 잡고 시작", font=(FONT, 11, "bold"), bg="#1565c0", fg="white", width=14, command=self.do_start).pack(side="left", padx=2)
        ttk.Button(row, text="정지", command=lambda: core.stop("정지")).pack(side="left", padx=4)
        ttk.Checkbutton(left, text="연결 켜짐 (끄면 힘 없이 따라만 감)", variable=self.link_on, command=lambda: self.set_lp("on", int(self.link_on.get()))).pack(anchor="w")
        ttk.Label(left, justify="left", font=(FONT, 9), foreground=COL["sub"], text=(
            "힘 = K × (목표 굽힘 − 현재 굽힘) + B × (속도 차이)\n"
            "굽힘은 0 (편 자세) ~ 1 (다 굽힘). 차이 0.02 안쪽은 힘 0.\n"
            "시작하면 2 초에 걸쳐 천천히 연결됩니다.\n"
            "데드존 보상은 실제 장갑에서 아직 확인하지 않았습니다.\n→ 먼저 본인 손으로, 낮은 K 에서 켜 보세요.")).pack(anchor="w", pady=4)
        self.cv = tk.Canvas(self.frame, background="white", width=640, height=640, highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True, padx=6)

    def set_lp(self, key, v):
        with self.core.rig.lock:
            self.core.LP[key] = v

    def do_start(self):
        if not self.ok_to_start():
            return
        core, keys, kind = self.core, self.sel(), self.kind.get()
        if core.sim:                                          # 가상 손가락: 치료사는 스스로 움직이고, 환자(또는 가상 상대를 따라갈 손)는 힘을 뺀다
            for k in keys:
                u = core.units[k]
                mover = kind == "pair" and u.role == "치료사"
                core.set_human(k, (lambda t: 0.0 if t < 6 else 0.4 - 0.3 * math.cos(2 * math.pi * 0.2 * (t - 6))) if mover else (lambda t: None))
        core.start_free(keys, link=kind)

    def rows(self):
        """그릴 줄: (제목, 목표 쪽 이름, 현재 쪽 이름, 목표 기록, 현재 기록, 현재 쪽 손가락)"""
        core = self.core
        if core.link == "pair" and core.mode in ("zero", "pre", "free"):
            return [(NAMES[b.fid], f"치료사 ({a.glove})", f"환자 ({b.glove})", a, b) for a, b in core.pairs]
        us = core.active if (core.link == "virtual" and core.mode in ("zero", "pre", "free")) else []
        if us:
            return [(u.label, "가상 상대", u.glove + (f" ({u.role})" if u.role else ""), None, u) for u in us]
        # 시작 전: 고른 것 미리 보기
        keys = self.sel()
        if self.kind.get() == "pair":
            out = []
            for k in keys:
                b = core.units[k]
                if b.role == "환자":
                    a = next((core.units[x] for x in keys if core.units[x].fid == b.fid and core.units[x].role == "치료사"), None)
                    if a:
                        out.append((NAMES[b.fid], f"치료사 ({a.glove})", f"환자 ({b.glove})", a, b))
            return out
        return [(core.units[k].label, "가상 상대", core.units[k].glove, None, core.units[k]) for k in keys]

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        W = max(560, int(cv.winfo_width()) - 16)
        rows = self.rows()[:3]
        with core.rig.lock:
            hist = {k: list(u.hist) for k, u in core.units.items()}
            now = core.clock
            L = dict(core.LP)
        run = core.mode == "free" and core.link
        fmax = min(g2.VSD_FMAX, L["f_max"])
        cv.create_text(10, 12, anchor="w", font=(FONT, 10), fill=COL["sub"],
                       text=f"K {L['K']:.1f} N   B {L['B']:.2f} N·s   힘 상한 {fmax:.1f} N   데드존 보상 {'켬 ×%.2f' % L['dz_gain'] if L['dz_on'] else '끔'}"
                            + (f"      연결 세기 {100 * core.level:.0f} %" if run else ""))
        if not rows:
            cv.create_text(20, 50, anchor="w", font=(FONT, 10), fill=COL["sub"],
                           text="손가락을 고르세요." + ("  두 장갑 연결은 치료사·환자 양쪽에서 같은 손가락을 골라야 합니다." if self.kind.get() == "pair" else ""))
            return
        bh = max(170, min(250, (int(cv.winfo_height()) - 30) // len(rows)))
        y = 28
        for title, n_tgt, n_now, a, b in rows:
            on = run and b in core.active
            q_now = b.q if on else b.qv_now()
            if a is not None:
                q_tgt = a.q if (core.mode == "free" and a in core.active) else a.qv_now()
            else:
                q_tgt = core.qp if on else (L["q_p"] if not L["auto"] else NAN)
            F = b.fv if on else 0.0
            cv.create_rectangle(4, y, W + 8, y + bh - 8, outline=COL["line"], fill="white")
            cv.create_text(14, y + 14, anchor="w", font=(FONT, 12, "bold"), text=title)
            # 손가락 그림: 파란 점선 = 목표, 주황 = 현재
            fx, fy = 30, y + 46
            cv.create_rectangle(fx - 14, fy - 11, fx + 2, fy + 11, fill="#eeeeee", outline="#bdbdbd")
            finger_pic(cv, fx, fy, q_tgt, COL["target"], width=4, dash=(5, 3), scale=0.8)
            finger_pic(cv, fx, fy, q_now, COL["now"], width=8, scale=0.8)
            # 막대: 목표 / 현재
            bx, bw = 280, max(180, W - 280 - 100)
            hbar(cv, bx, y + 30, bw, q_tgt, COL["target"], f"목표 굽힘 · {n_tgt}", f"{100 * q_tgt:3.0f} %" if q_tgt == q_tgt else "—", h=10)
            hbar(cv, bx, y + 58, bw, q_now, COL["now"], f"현재 굽힘 · {n_now}", f"{100 * q_now:3.0f} %" if q_now == q_now else "비전 없음", h=10, mark=q_tgt)
            # 힘: 가운데가 0, 오른쪽 = 굽히는 힘, 왼쪽 = 펴는 힘
            gy, gc = y + 88, bx + bw / 2
            cv.create_text(bx - 6, gy, text="전달되는 힘", anchor="e", font=(FONT, 9))
            cv.create_rectangle(bx, gy - 10, bx + bw, gy + 10, outline="#cccccc", fill="#f3f5f7")
            fw = (bw / 2) * C.clamp(F / max(fmax, 1e-6), -1.0, 1.0)
            if abs(fw) > 0.5:
                cv.create_rectangle(gc, gy - 10, gc + fw, gy + 10, outline="", fill=COL["flex"] if F > 0 else COL["ext"])
            cv.create_line(gc, gy - 14, gc, gy + 14, fill="#555555", width=2)
            cv.create_text(bx + 3, gy + 20, anchor="w", font=(FONT, 8), fill=COL["ext"], text=f"← 펴는 힘 {fmax:.0f} N")
            cv.create_text(bx + bw - 3, gy + 20, anchor="e", font=(FONT, 8), fill=COL["flex"], text=f"굽히는 힘 {fmax:.0f} N →")
            cv.create_text(bx + bw + 6, gy, anchor="w", font=("Consolas", 12, "bold"), fill=(COL["flex"] if F > 0.05 else (COL["ext"] if F < -0.05 else COL["sub"])),
                           text=f"{F:+.1f} N")
            if on and b.F_dz:
                cv.create_text(bx + bw + 6, gy + 18, anchor="w", font=(FONT, 8), fill=COL["sub"], text=f"(보상 {abs(b.F_dz):.1f})")
            if a is not None and core.mode == "free" and a in core.active:
                cv.create_text(gc, gy + 20, font=(FONT, 8), fill=COL["sub"], text=f"치료사 쪽 {a.fv:+.1f} N")
            # 시간 그래프: 굽힘(목표·현재) / 힘
            ch = bh - 150
            if ch >= 34:
                hb = hist[b.key]
                tgt = [(p[C.H_T], p[C.H_Q]) for p in hist[a.key]] if a is not None else [(p[C.H_T], p[C.H_TGT]) for p in hb]
                cw = (W - 60) * 0.62
                chart(cv, 40, y + 132, cw, ch, [(tgt, COL["target"], 2, (5, 3)), ([(p[C.H_T], p[C.H_Q]) for p in hb], COL["now"], 2, None)],
                      now, 12.0, -0.1, 1.1, title="굽힘 (최근 12 초)   파란 점선 = 목표, 주황 = 현재", labels=("0", "1"), zero=0.0)
                chart(cv, 40 + cw + 44, y + 132, W - 60 - cw - 44, ch, [([(p[C.H_T], p[C.H_F]) for p in hb], COL["ink"], 2, None)],
                      now, 12.0, -fmax, fmax, title="힘 [N]   + 굽힘 / − 폄", labels=(f"-{fmax:.0f}", f"+{fmax:.0f}"), zero=0.0)
            y += bh


# ═══════════════════════════════════════════════════════ 비전 상태 (오른쪽, 늘 보임)
class VisionPanel:
    WIDTH = 300

    def __init__(self, app, parent):
        import tkinter as tk
        self.app, self.core, self.cfg = app, app.core, app.cfg
        self.cv = tk.Canvas(parent, background=COL["panel"], width=self.WIDTH, highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        self.glove_of = {h: g for g, h in self.cfg.gloves}

    def tick(self):
        cv, core = self.cv, self.core
        cv.delete("all")
        snap = core.vision_snapshot()
        W = self.WIDTH
        alive = snap["age"] is not None and snap["age"] < 1.0
        cv.create_text(12, 16, anchor="w", font=(FONT, 12, "bold"), text="비전 상태")
        cv.create_text(W - 10, 16, anchor="e", font=("Consolas", 9), fill=COL["ok"] if alive else COL["bad"],
                       text=(f"{snap['hz']:.0f} Hz" if alive else "꺼짐"))
        if not alive:
            cv.create_text(12, 44, anchor="w", font=(FONT, 10), fill=COL["bad"], text="비전 값이 안 들어옵니다.\n위의 '비전 켜기' 를 누르세요." if not core.sim else "가상 비전 준비 중")
            return
        y = 40
        for hn in ("H1", "H2"):
            H = snap["hands"].get(hn)
            glove = self.glove_of.get(hn)
            role = next((u.role for u in core.units.values() if u.hand == hn), "")
            cv.create_rectangle(6, y, W - 6, y + 200, fill="white", outline=COL["line"])
            cv.create_text(14, y + 14, anchor="w", font=(FONT, 11, "bold"), text=f"{hn} · 손등 {HAND_COLOR[hn]}")
            cv.create_text(14, y + 32, anchor="w", font=(FONT, 9), fill=COL["sub"], text=(f"장갑 {glove}" + (f" ({role})" if role else "")) if glove else "(모터 연결 없음)")
            if H is None:
                cv.create_text(W - 14, y + 14, anchor="e", font=(FONT, 10, "bold"), fill=COL["grey"], text="비전에 없음")
                cv.create_text(14, y + 70, anchor="w", font=(FONT, 9), fill=COL["sub"], text="비전이 한 손 모드로 켜져 있습니다.")
                y += 208
                continue
            seen = H["seen"] or core.sim
            cv.create_text(W - 14, y + 14, anchor="e", font=(FONT, 10, "bold"), fill=COL["ok"] if seen else COL["grey"], text="검출됨" if seen else "안 보임")
            if not seen:
                cv.create_text(14, y + 80, anchor="w", font=(FONT, 9), fill=COL["sub"],
                               text="이 손은 화면에 없습니다.\n(손등 마커와 손가락 마커가\n 카메라에 보여야 합니다)")
                y += 208
                continue
            if H["back"] is not None:
                self.dot(14 + 190, y + 32, H["back"], "#555555")
                cv.create_text(14 + 178, y + 32, anchor="e", font=(FONT, 9), fill=COL["sub"], text="손등 마커")
            lost, hid = ([] if H["back"] != 2 else ["손등"]), []
            yy = y + 60
            for fid, fk in FINGER_KEY.items():
                F = H["fingers"].get(fk)
                if F is None:
                    continue
                cv.create_rectangle(14, yy - 6, 20, yy + 6, fill=MARKER_COLOR[fk], outline="")
                cv.create_text(26, yy, anchor="w", font=(FONT, 10), text=FINGER_KO[fk])
                for i, (nm, s) in enumerate(zip(F["names"], F["st"])):
                    cx = 76 + i * 26
                    self.dot(cx, yy, s, MARKER_COLOR[fk])
                    cv.create_text(cx, yy + 15, font=(FONT, 7), fill=COL["sub"], text=JOINT_KO.get(nm, nm))
                    if s == 2:
                        lost.append(f"{FINGER_KO[fk]} {nm}")
                    elif s == 1:
                        hid.append(f"{FINGER_KO[fk]} {nm}")
                u = core.units.get(f"{glove}_{fid}") if glove else None
                deg = F["deg"]
                est = bool(F.get("est")) and deg is not None      # 추정값: 마커가 가려졌거나 굽힘 방향을 아직 모름 → 모터 쪽은 이 값을 쓰지 않는다
                txt = "—" if deg is None else f"{'~' if est else ''}{deg:3.0f}°"
                frac = NAN if deg is None else deg / 200.0
                if u is not None and u.map and deg is not None:
                    frac = (deg - u.map["q_zero_deg"]) / u.map["q_full_deg"]
                    txt += f" {100 * frac:3.0f}%"
                cv.create_rectangle(180, yy - 5, 180 + 40, yy + 5, outline="#cccccc", fill="#f3f5f7")
                if frac == frac:
                    cv.create_rectangle(180, yy - 5, 180 + 40 * C.clamp(frac, 0.0, 1.0), yy + 5, outline="", fill="#bdbdbd" if est else MARKER_COLOR[fk])
                cv.create_text(W - 10, yy, anchor="e", font=("Consolas", 8), text=txt, fill=COL["grey"] if est else COL["ink"])
                yy += 36
            what = "마커" if snap["has_mk"] or core.sim else "관절(추정 중)"
            if lost:
                cv.create_text(14, y + 178, anchor="w", font=(FONT, 9, "bold"), fill=COL["bad"], width=W - 28, text=f"안 보이는 {what}: " + ", ".join(lost))
            elif H.get("sign") == 0:
                cv.create_text(14, y + 178, anchor="w", font=(FONT, 9, "bold"), fill="#b28704", width=W - 28,
                               text="검지·중지를 한두 번 굽혔다 펴 주세요\n(굽힘 방향을 아직 몰라 값이 ~추정으로 나옴)")
            elif hid:
                cv.create_text(14, y + 178, anchor="w", font=(FONT, 9), fill="#b28704", width=W - 28, text="잠깐 가려짐: " + ", ".join(hid))
            else:
                cv.create_text(14, y + 178, anchor="w", font=(FONT, 9, "bold"), fill=COL["ok"], text="모든 마커가 보입니다" if what == "마커" else "모든 관절 각도가 나옵니다")
            y += 208
        cv.create_text(12, y + 12, anchor="nw", font=(FONT, 8), fill=COL["sub"], width=W - 24,
                       text="● 보임   ◐ 잠깐 가려짐   ✕ 안 보임\n굽힘 = 관절 각도 합 (지도가 있으면 % 도 같이)\n"
                            "값 앞의 ~ (회색) = 추정값. 모터 제어에는 쓰이지 않습니다.\n"
                            "비전 창에서 손을 편 채 O 를 누르면 그 자세가 0° 가 됩니다."
                            + ("" if (snap["has_mk"] or core.sim) else "\n※ 기존 비전 프로그램: 마커가 아니라 관절 단위로만 표시됩니다."))

    def dot(self, x, y, s, col):
        cv = self.cv
        if s == 0:
            cv.create_oval(x - 7, y - 7, x + 7, y + 7, fill=col, outline="#333333")
        elif s == 1:
            cv.create_oval(x - 7, y - 7, x + 7, y + 7, fill="white", outline=col, width=2)
            cv.create_arc(x - 7, y - 7, x + 7, y + 7, start=90, extent=180, fill=col, outline="")
        else:
            cv.create_oval(x - 7, y - 7, x + 7, y + 7, fill="#fdecea", outline=COL["bad"], width=2)
            cv.create_line(x - 4, y - 4, x + 4, y + 4, fill=COL["bad"], width=2)
            cv.create_line(x - 4, y + 4, x + 4, y - 4, fill=COL["bad"], width=2)


TABS = [TabCheck, TabCalib, TabVerify, TabBilateral]          # ← 탭을 더하려면 클래스를 만들어 여기에 넣는다 (예: 환자 실험 탭)


# ═══════════════════════════════════════════════════════ 창
class App:
    def __init__(self, core, cfg):
        import tkinter as tk
        from tkinter import ttk
        self.core, self.cfg = core, cfg
        root = self.root = tk.Tk()
        who = " + ".join(f"{g}:{h}" for g, h in cfg.gloves)
        root.title(f"손 재활 장갑 통합 프로그램 (1213) — {who}" + ("   [가상 손가락 연습]" if cfg.sim else ("   [비전만 확인 — 모터를 쓰지 않음]" if cfg.no_motor else "")) + "      Space / Esc = 비상정지")
        root.geometry("1400x860")
        for cls in ("TButton", "Button", "TCheckbutton", "Checkbutton", "TRadiobutton", "Radiobutton"):     # Space 는 비상정지에만 쓴다
            root.unbind_class(cls, "<Key-space>")
            root.unbind_class(cls, "<space>")
        top = ttk.Frame(root, padding=(8, 6))
        top.pack(fill="x")
        tk.Button(top, text="비상정지 (Space)", bg="#c62828", fg="white", font=(FONT, 11, "bold"), command=self.estop).pack(side="left")
        ttk.Button(top, text="정지 해제", command=self.clear).pack(side="left", padx=6)
        ttk.Button(top, text="비전 켜기", command=self.vision).pack(side="left")
        self.info = tk.StringVar()
        tk.Label(top, textvariable=self.info, font=("Consolas", 10)).pack(side="right")
        self.status = tk.StringVar()
        self.status_lbl = tk.Label(root, textvariable=self.status, font=(FONT, 14, "bold"), anchor="w", bg="#eef3fb", padx=10, pady=6)
        self.status_lbl.pack(fill="x")
        root.bind("<space>", self.estop)
        root.bind("<Escape>", self.estop)
        body = ttk.Frame(root)
        body.pack(fill="both", expand=True)
        side = ttk.Frame(body, width=VisionPanel.WIDTH)
        side.pack(side="right", fill="y", padx=(0, 6), pady=6)
        side.pack_propagate(False)
        self.vpanel = VisionPanel(self, side)
        self.nb = ttk.Notebook(body)
        self.nb.pack(side="left", fill="both", expand=True, padx=6, pady=6)
        self.tabs = [cls(self, self.nb) for cls in TABS]
        self.cur = 0
        self.nb.bind("<<NotebookTabChanged>>", self.on_tab)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.closed = False

    def estop(self, _=None):
        self.core.rig.stop("사용자")
        self.core.halt("비상정지")

    def clear(self):
        self.core.halt("대기")
        with self.core.rig.lock:
            self.core.rig.estop, self.core.rig.estop_msg = False, ""

    def vision(self):
        if self.core.sim:
            self.core.msg = "가상 손가락 연습에서는 비전 프로그램을 켜지 않습니다"
        elif vision_alive(self.core.rig.rx, 0.3):
            self.core.msg = "비전 프로그램이 이미 켜져 있습니다"
        else:
            err = launch_vision("old" if self.cfg.vision == "old" else "new", len(self.cfg.gloves) > 1)
            self.core.msg = err or "비전 프로그램을 켰습니다 (카메라가 열릴 때까지 10 초쯤). 비전 창에서 손을 편 채 O"

    def on_tab(self, _=None):
        i = self.nb.index(self.nb.select())
        if i != self.cur and self.core.busy():
            self.core.stop("탭을 바꿔서 정지")
        self.cur = i

    def tick(self):
        if self.closed:
            return
        core, rig = self.core, self.core.rig
        self.status.set(("■ 정지: " + rig.estop_msg + "   →  '정지 해제'") if rig.estop else core.msg)
        self.status_lbl.config(bg="#fdecea" if rig.estop else ("#eef3fb" if core.mode == "idle" else "#e8f5e9"), fg=COL["bad"] if rig.estop else COL["ink"])
        self.info.set(f"제어 {rig.hz:4.0f} Hz   비전 {getattr(rig.rx, 'hz', 0):3.0f} Hz")
        try:
            self.tabs[self.cur].tick()
            self.vpanel.tick()
        except Exception:                                     # 그리기 오류로 창이 멈추지 않게 (제어는 다른 스레드)
            import traceback
            traceback.print_exc()
        self.root.after(80, self.tick)

    def on_close(self):
        self.closed = True
        self.core.rig.stop("창 닫음")
        self.root.destroy()

    def shot(self, path):
        """(점검용) 창을 그림 파일로."""
        from PIL import Image, ImageGrab
        r = self.root
        r.update()
        try:                                                  # 창 내용을 직접 받아 온다 (화면 보호기·절전으로 화면이 검을 때도 찍힌다)
            import ctypes
            from ctypes import wintypes
            u32, g32 = ctypes.windll.user32, ctypes.windll.gdi32
            for fn, res, args in ((u32.GetParent, wintypes.HWND, [wintypes.HWND]), (u32.GetWindowDC, wintypes.HDC, [wintypes.HWND]),
                                  (u32.ReleaseDC, ctypes.c_int, [wintypes.HWND, wintypes.HDC]), (u32.PrintWindow, wintypes.BOOL, [wintypes.HWND, wintypes.HDC, wintypes.UINT]),
                                  (g32.CreateCompatibleDC, wintypes.HDC, [wintypes.HDC]), (g32.CreateCompatibleBitmap, wintypes.HBITMAP, [wintypes.HDC, ctypes.c_int, ctypes.c_int]),
                                  (g32.SelectObject, wintypes.HGDIOBJ, [wintypes.HDC, wintypes.HGDIOBJ]), (g32.DeleteObject, wintypes.BOOL, [wintypes.HGDIOBJ]),
                                  (g32.DeleteDC, wintypes.BOOL, [wintypes.HDC]),
                                  (g32.GetBitmapBits, wintypes.LONG, [wintypes.HBITMAP, wintypes.LONG, ctypes.c_void_p])):
                fn.restype, fn.argtypes = res, args
            hwnd = u32.GetParent(r.winfo_id()) or r.winfo_id()
            rc = wintypes.RECT()
            u32.GetWindowRect(hwnd, ctypes.byref(rc))
            w, h = rc.right - rc.left, rc.bottom - rc.top
            hdc = u32.GetWindowDC(hwnd)
            mdc = g32.CreateCompatibleDC(hdc)
            bmp = g32.CreateCompatibleBitmap(hdc, w, h)
            g32.SelectObject(mdc, bmp)
            ok = u32.PrintWindow(hwnd, mdc, 2)
            buf = ctypes.create_string_buffer(w * h * 4)
            g32.GetBitmapBits(bmp, w * h * 4, buf)
            g32.DeleteObject(bmp)
            g32.DeleteDC(mdc)
            u32.ReleaseDC(hwnd, hdc)
            if not ok:
                raise OSError("PrintWindow")
            Image.frombuffer("RGB", (w, h), buf, "raw", "BGRX", 0, 1).save(path)
        except Exception:
            x, y = r.winfo_rootx(), r.winfo_rooty()
            ImageGrab.grab(bbox=(x, y, x + r.winfo_width(), y + r.winfo_height())).save(path)

    def run(self):
        self.tick()
        self.root.mainloop()


# ═══════════════════════════════════════════════════════ 시작 설정 창
def ask_config(saved):
    """장갑·손가락·비전을 고르는 작은 창. 취소하면 None."""
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title("손 재활 장갑 통합 프로그램 (1213) — 시작 설정")
    root.resizable(False, False)
    fr = ttk.Frame(root, padding=14)
    fr.pack()
    out = {}
    mode = tk.StringVar(value=saved.get("mode", "real"))
    use = {g: tk.BooleanVar(value=g in saved.get("gloves", {"G2": "H1"})) for g in ("G1", "G2")}
    hand = {g: tk.StringVar(value=saved.get("gloves", {}).get(g, "H2" if g == "G1" else "H1")) for g in ("G1", "G2")}
    patient = tk.StringVar(value=saved.get("patient", "G2"))
    fing = {f: tk.BooleanVar(value=f in saved.get("fingers", ["T", "I", "M"])) for f in ("T", "I", "M")}
    vision = tk.StringVar(value=saved.get("vision", "new"))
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
    ttk.Label(fr, text="2. 손가락", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    r += 1
    box = ttk.Frame(fr)
    box.grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    for f in ("T", "I", "M"):
        ttk.Checkbutton(box, text=NAMES[f], variable=fing[f]).pack(side="left", padx=4)
    r += 1
    ttk.Label(fr, text="3. 비전 프로그램", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    for val, text in (("new", "새 비전 (vision_1213: 마커별 상태 표시, 두 손까지 자동)"), ("old", "기존 비전 (step4_finger_bend_3d_v2 그대로)"), ("none", "켜지 않음 (이미 켜 두었거나 나중에 '비전 켜기')")):
        r += 1
        ttk.Radiobutton(fr, text=text, value=val, variable=vision).grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
    r += 1
    ttk.Label(fr, text="4. 실행 방식", font=(FONT, 11, "bold")).grid(row=r, column=0, columnspan=4, sticky="w", pady=(12, 0))
    for val, text in (("real", "실제 장갑 (모터 + 비전)"), ("vision", "비전만 확인 (모터를 쓰지 않음 — 마커가 잘 잡히는지만 볼 때)"),
                      ("sim", "가상 손가락으로 연습 (모터·카메라를 쓰지 않음 — 화면 흐름 익히기)")):
        r += 1
        ttk.Radiobutton(fr, text=text, value=val, variable=mode).grid(row=r, column=0, columnspan=4, sticky="w", padx=12)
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
        out.update(mode=mode.get(), gloves=gl, patient=patient.get(), fingers=fs, vision=vision.get())
        root.destroy()
    r += 1
    row = ttk.Frame(fr)
    row.grid(row=r, column=0, columnspan=4, sticky="e", pady=(10, 0))
    ttk.Button(row, text="시작", command=ok).pack(side="left", padx=4)
    ttk.Button(row, text="취소", command=root.destroy).pack(side="left")
    root.mainloop()
    return out or None


def ui_test(app, folder):
    """(점검용, --sim) 탭을 차례로 돌려 보며 화면을 그림 파일로 남긴다."""
    core, root = app.core, app.root
    os.makedirs(folder, exist_ok=True)
    keys = list(core.units)
    t = [0]

    def at(sec, fn):
        t[0] += int(sec * 1000)
        root.after(t[0], fn)

    def shot(name):
        return lambda: app.shot(os.path.join(folder, name + ".png"))
    root.attributes("-topmost", True)
    if not core.sim:                                          # 실제 비전: 카메라가 열릴 때까지 기다렸다가 한 장만 찍고, 여기서 켠 비전은 끈다
        def dump():
            with open(os.path.join(folder, "vision_live.json"), "w", encoding="utf-8") as fp:
                cur = getattr(core.rig.rx, "latest", None)
                json.dump(dict(snapshot=core.vision_snapshot(), est={k: [u.f.est.raw_deg, u.f.est.ok, u.f.est.why, u.f.est.qf, u.f.est.q_full] for k, u in core.units.items()},
                               packet=cur[0] if cur else None), fp, indent=1, ensure_ascii=False, default=str)
        at(28.0, shot("vision_live"))
        at(0.1, dump)
        at(0.5, lambda: [p.terminate() for p in VISION_PROC])
        at(0.5, app.on_close)
        return
    at(1.5, shot("1_check_idle"))
    at(0.2, lambda: core.start_jog(keys[:1], "auto", 4.0))
    at(8.0, shot("1_check_running"))
    at(16.0, shot("1_check_done"))
    at(0.5, lambda: (app.nb.select(1), core.CP.update(rate=2.0, rest=0.7, hold=0.7)))
    at(0.8, lambda: core.start_calib(keys[:1]))
    at(9.0, shot("2_calib_running"))
    at(14.0, shot("2_calib_done"))
    at(0.5, lambda: app.nb.select(2))
    at(0.8, lambda: app.tabs[2].do_start())
    at(18.0, shot("3_verify_running"))
    at(0.5, lambda: app.nb.select(3))
    at(1.5, shot("4_bilateral_idle"))
    at(0.2, lambda: (core.LP.update(K=10.0), app.tabs[3].do_start()))
    at(20.0, shot("4_bilateral_running"))
    at(0.3, lambda: app.estop())
    at(0.8, shot("5_estop"))
    at(0.5, app.on_close)


def main():
    ap = argparse.ArgumentParser(description="손 재활 장갑 통합 프로그램 (1213)")
    ap.add_argument("--gloves", nargs="+", default=None, metavar="장갑:손", help="예) G2:H1   또는   G1:H2 G2:H1   (주면 시작 설정 창을 띄우지 않음)")
    ap.add_argument("--patient", default="G2", help="장갑 2개일 때 환자가 끼는 장갑 (기본 G2)")
    ap.add_argument("--fingers", nargs="+", default=["T", "I", "M"], choices=["T", "I", "M"])
    ap.add_argument("--vision", default="new", choices=["new", "old", "none"], help="같이 켤 비전 프로그램")
    ap.add_argument("--sim", action="store_true", help="모터·카메라 없이 가상 손가락으로")
    ap.add_argument("--no-motor", action="store_true", help="비전만 확인 (모터 장치를 열지 않음)")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="(--sim) 화면 없이 한 바퀴 돌리고 숫자만 출력")
    ap.add_argument("--ui-test", default="", metavar="폴더", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.gloves:
        cfg = argparse.Namespace(sim=a.sim, no_motor=a.no_motor and not a.sim, gloves=[tuple(x.split(":")) for x in a.gloves], patient=a.patient, fingers=a.fingers,
                                 vision=a.vision, no_log=a.no_log or a.no_motor)
    else:
        saved = {}
        try:
            with open(SETTINGS, "r", encoding="utf-8") as fp:
                saved = json.load(fp)
        except (OSError, ValueError):
            pass
        if a.sim:
            saved["mode"] = "sim"
        elif a.no_motor:
            saved["mode"] = "vision"
        got = ask_config(saved)
        if got is None:
            return
        with open(SETTINGS, "w", encoding="utf-8") as fp:
            json.dump(got, fp, indent=1, ensure_ascii=False)
        cfg = argparse.Namespace(sim=got["mode"] == "sim", no_motor=got["mode"] == "vision", gloves=sorted(got["gloves"].items()), patient=got["patient"],
                                 fingers=got["fingers"], vision=got["vision"], no_log=a.no_log or got["mode"] == "vision")
    try:
        core = C.Core(cfg)
    except Exception as e:                                    # 모터 장치(DAQ)나 비전 수신 포트를 못 연 경우
        import traceback
        traceback.print_exc()
        if not a.selftest:
            import tkinter as tk
            from tkinter import messagebox
            r = tk.Tk()
            r.withdraw()
            messagebox.showerror("시작할 수 없습니다", f"{e}\n\n· 모터 전원과 DAQ 연결을 확인하세요.\n· 다른 모터 프로그램(glove_v2, bilateral_sd 등)이 켜져 있으면 끄세요.")
            r.destroy()
        return
    if not cfg.sim and cfg.vision != "none" and not a.selftest and not vision_alive(core.rig.rx):
        err = launch_vision(cfg.vision, len(cfg.gloves) > 1)
        if err:
            print(err)
    core.start()
    try:
        if a.selftest:
            C.selftest(core)
        else:
            app = App(core, cfg)
            if a.ui_test:
                ui_test(app, a.ui_test)
            app.run()
    finally:
        core.close()


if __name__ == "__main__":
    main()
