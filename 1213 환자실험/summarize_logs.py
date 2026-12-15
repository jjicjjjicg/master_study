"""
summarize_logs.py — 기록 폴더(logs/<참가자 코드>)의 CSV 를 읽어 요약 표 두 개를 만든다 (2026-12-14).

    python summarize_logs.py logs/P1 logs/P2

만드는 것 (폴더마다 analysis/ 안에):
  recordings.csv : 기록 파일 하나에 한 줄 (종류, 길이, 손가락, 가장 큰 힘, 비전 유효 비율, 캘리브레이션 결과 …)
  segments.csv   : 기록 안의 구간 하나에 한 줄
                   · 동작 확인(check)  : 손가락 × 버튼을 누른 구간 (flex / ext / release)
                   · 캘리브레이션(calib): 단계 (takeup, pre_ext, flex, flex_release, ext, ext_release)
                   · 그 밖(free, bilateral …): 손가락마다 기록 전체를 한 구간으로

숫자의 뜻
  힘 [N]      = 모터에 준 지령 (텐던 장력 센서가 없다)
  스풀 [°]    = 모터 엔코더 각도.  감긴 길이 [mm] = 각도 변화 × 0.0663 (스풀 반지름 3.8 mm)
  비전 [°]    = 비전이 잰 손가락 굽힘 각도 (관절 각의 합).  비전 유효 = 그 순간 값을 믿을 수 있다고 표시된 표본의 비율
원자료는 고치지 않는다 (읽기만).
"""
import csv
import glob
import re
import io
import json
import math
import os
import sys

MM_PER_DEG = 2 * math.pi * 3.8 / 360.0
NAN = float("nan")
NEW_NAME = re.compile(r"^(.+?)_((?:check|calib|deadzone|learn|free|exp|bilateral)(?:_.+?)?)_trial_(\d+)_(\d{8})_(\d{6})$")   # 12/16 부터의 기록 이름


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return NAN


def r1(x, n=1):
    return "" if x != x else round(x, n)


def seg_row(fname, kind, unit, seg, rows, ix, c):
    """한 구간의 요약.  c = 열 이름 표 (flex_cmd, ext_cmd, flex_deg, ext_deg, vis, ok)."""
    t0, t1 = fl(rows[0][0]), fl(rows[-1][0])
    ok = [r for r in rows if r[ix[c["ok"]]] == "1"]
    v = [fl(r[ix[c["vis"]]]) for r in ok] if c.get("vis") else []
    v = [x for x in v if x == x]
    f0, f1 = fl(rows[0][ix[c["flex_deg"]]]), fl(rows[-1][ix[c["flex_deg"]]])
    e0, e1 = fl(rows[0][ix[c["ext_deg"]]]), fl(rows[-1][ix[c["ext_deg"]]])
    return dict(file=fname, kind=kind, unit=unit, segment=seg, t_start_s=r1(t0, 2), t_end_s=r1(t1, 2), duration_s=r1(t1 - t0, 2),
                max_flex_cmd_N=r1(max(fl(r[ix[c["flex_cmd"]]]) for r in rows), 2), max_ext_cmd_N=r1(max(fl(r[ix[c["ext_cmd"]]]) for r in rows), 2),
                flex_spool_start_deg=r1(f0), flex_spool_end_deg=r1(f1), flex_wound_mm=r1((f1 - f0) * MM_PER_DEG),
                ext_spool_start_deg=r1(e0), ext_spool_end_deg=r1(e1), ext_wound_mm=r1((e1 - e0) * MM_PER_DEG),
                vision_valid_pct=r1(100.0 * len(ok) / len(rows)), vision_valid_n=len(ok),
                vision_deg_start=r1(v[0]) if v else "", vision_deg_end=r1(v[-1]) if v else "",
                vision_deg_min=r1(min(v)) if v else "", vision_deg_max=r1(max(v)) if v else "")


def split(rows, key):
    out = []
    for r in rows:
        k = key(r)
        if not out or out[-1][0] != k:
            out.append([k, []])
        out[-1][1].append(r)
    return out


def one_file(path):
    fname = os.path.basename(path)
    with io.open(path, encoding="utf-8-sig", newline="") as fp:
        rows = list(csv.reader(fp))
    h, R = rows[0], rows[1:]
    ix = {c: i for i, c in enumerate(h)}
    stem = fname[:-4]
    m = NEW_NAME.match(stem)                                  # 12/16 부터: <참가자>_<실험>_trial_<n>_<날짜>_<시각>
    if m:
        who, kind, trial, stamp = m.group(1), m.group(2), int(m.group(3)), m.group(4) + "_" + m.group(5)
    else:                                                     # 그 전: <날짜>_<시각>_<실험>
        who, kind, trial, stamp = "", stem.split("_", 2)[2], "", stem[:15]
    P = {}
    try:
        with io.open(path[:-4] + ".params.json", encoding="utf-8") as fp:
            P = json.load(fp)
    except (OSError, ValueError):
        pass
    result = ""
    try:
        with io.open(path[:-4] + ".result.txt", encoding="utf-8") as fp:
            lines = [ln.strip() for ln in fp.read().splitlines() if ln.strip()]
        result = " / ".join(ln for ln in lines if ln.startswith(("실패", "저장", "지도")))
    except OSError:
        pass
    rec = dict(file=fname, date=f"{stamp[:4]}-{stamp[4:6]}-{stamp[6:8]}", start_time=f"{stamp[9:11]}:{stamp[11:13]}:{stamp[13:15]}", kind=kind.split("_")[0],
               trial=trial, rows=len(R), duration_s="", units="", session=P.get("session", "") or who, motor_rewire=" ".join(P.get("rewire", []) or []),
               max_flex_cmd_N="", max_ext_cmd_N="", vision_valid_pct="", vision_deg_min="", vision_deg_max="", max_spool_speed_dps="", calib_result=result)
    segs = []
    if not R:
        return rec, segs
    rec["duration_s"] = r1(fl(R[-1][0]) - fl(R[0][0]), 1)
    base = dict(flex_cmd="flex_cmd", ext_cmd="ext_cmd", flex_deg="flex_deg", ext_deg="ext_deg", vis="vision_deg", ok="vision_ok")
    if "unit" in ix and "act" in ix:                          # 동작 확인
        units = sorted(set(r[ix["unit"]] for r in R))
        for u in units:
            for act, sr in split([r for r in R if r[ix["unit"]] == u], lambda r: r[ix["act"]]):
                segs.append(seg_row(fname, "check", u, act, sr, ix, base))
        whole = [seg_row(fname, "check", u, "all", [r for r in R if r[ix["unit"]] == u], ix, base) for u in units]
    elif "phase" in ix and "cycle" in ix:                     # 캘리브레이션
        units = ["_".join(kind.split("_")[1:3])]
        for (ph, cyc), sr in split(R, lambda r: (r[ix["phase"]], r[ix["cycle"]])):
            if len(sr) >= 5:
                segs.append(seg_row(fname, "calib", units[0], f"{ph}#{cyc}", sr, ix, base))
        whole = [seg_row(fname, "calib", units[0], "all", R, ix, base)]
        if "flex_vel" in ix:
            rec["max_spool_speed_dps"] = r1(max(max(abs(fl(r[ix["flex_vel"]])), abs(fl(r[ix["ext_vel"]]))) for r in R), 0)
    else:                                                     # 따라가기 / 연결 / 실험: 손가락마다 열이 따로 있다
        units = sorted({c[:-len("_vision_ok")] for c in h if c.endswith("_vision_ok")})
        whole = []
        for u in units:
            c = dict(flex_cmd=u + "_flex_cmd", ext_cmd=u + "_ext_cmd", flex_deg=u + "_flex_deg", ext_deg=u + "_ext_deg", vis=None, ok=u + "_vision_ok")
            s = seg_row(fname, rec["kind"], u, "all", R, ix, c)
            segs.append(s)
            whole.append(s)
        vel = [c for c in h if c.endswith(("_flex_vel", "_ext_vel"))]
        if vel:
            rec["max_spool_speed_dps"] = r1(max(abs(fl(r[ix[c]])) for r in R for c in vel), 0)
    rec["units"] = " ".join(units)
    num = lambda k, f: (lambda v: r1(f(v)) if v else "")([s[k] for s in whole if s[k] != ""])
    rec.update(max_flex_cmd_N=num("max_flex_cmd_N", max), max_ext_cmd_N=num("max_ext_cmd_N", max),
               vision_valid_pct=r1(100.0 * sum(s["vision_valid_n"] for s in whole) / max(1, len(R) if len(whole) == 1 or "unit" in ix else len(R) * len(whole))),
               vision_deg_min=num("vision_deg_min", min), vision_deg_max=num("vision_deg_max", max))
    return rec, segs


def write(path, rows):
    if not rows:
        return
    with io.open(path, "w", encoding="utf-8-sig", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main(folders):
    for d in folders:
        recs, segs = [], []
        for p in sorted(glob.glob(os.path.join(d, "*.csv"))):
            r, s = one_file(p)
            recs.append(r)
            segs += s
        out = os.path.join(d, "analysis")
        os.makedirs(out, exist_ok=True)
        write(os.path.join(out, "recordings.csv"), recs)
        write(os.path.join(out, "segments.csv"), segs)
        print(f"{d}: 기록 {len(recs)}개, 구간 {len(segs)}개 → {out}")


if __name__ == "__main__":
    main(sys.argv[1:] or ["logs/P1", "logs/P2"])
