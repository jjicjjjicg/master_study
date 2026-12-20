"""
loadcell20.py — 손끝 접촉힘 로드셀 읽기 (힘 전달 실험 탭이 쓴다).

로드셀은 '1203 실험 셋업/로드셀 설정/realtime_data_arduino' 의 아두이노가 보내는 값을 그대로 읽는다:
  한 줄에 하나, 영점 대비 전압 변화 [mV], 115200 bps.   mV → N 환산값은 '1203 실험 셋업/4_손 접촉힘 평가/loadcell_calib.json' (12/08 에 추로 잰 값) 을 읽기만 한다.
  ※ 포트를 열면 아두이노가 다시 시작하면서 영점을 잡는다 → 여는 순간에는 로드셀에 아무것도 올리지 말 것 (약 5 초).

상태: 2026-12-20 작성. 실제 로드셀에 연결해서는 아직 돌려 보지 않았다 (읽는 방식은 12/08 에 쓴 contact_force.py 와 같다).
"""
import collections
import csv
import json
import os
import random
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(os.path.dirname(HERE), "1203 실험 셋업", "4_손 접촉힘 평가", "loadcell_calib.json")
NAN = float("nan")


def load_calib():
    """(N/mV, 잰 날짜). 파일이 없으면 (None, "")."""
    try:
        with open(CALIB, "r", encoding="utf-8") as fp:
            c = json.load(fp)
        return float(c["N_per_mV"]), str(c.get("date", ""))
    except (OSError, ValueError, KeyError):
        return None, ""


def ports():
    try:
        import serial.tools.list_ports as lp
        return [p.device for p in lp.comports()]
    except Exception:                                        # noqa: BLE001
        return []


class Loadcell(threading.Thread):
    """아두이노가 보내는 mV 를 읽어 최신 값을 들고 있는다.  force() = (mV − 영점) × N/mV"""
    fake = False

    def __init__(self, port, n_per_mv, baud=115200):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.port, self.k = port, float(n_per_mv)
        self.zero = 0.0                                      # '영점' 을 눌렀을 때의 mV
        self.latest, self.t_last, self.n, self.rate = NAN, 0.0, 0, 0.0
        self.buf = collections.deque(maxlen=600)             # 최근 값 (시각, mV)
        self.lock = threading.Lock()
        self.running, self.error = True, ""
        self.rec_fp = self.rec_w = None

    def run(self):
        t0, n0 = time.time(), 0
        while self.running:
            try:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
            except Exception as e:                           # noqa: BLE001  (선이 빠짐 등)
                self.error = str(e)
                break
            if not line:
                continue
            try:
                v = float(line)
            except ValueError:
                continue
            t = time.time()
            with self.lock:
                self.latest, self.t_last = v, t
                self.n += 1
                self.buf.append((t, v))
                if self.rec_w:
                    try:
                        self.rec_w.writerow([f"{t:.4f}", v, f"{(v - self.zero) * self.k:.4f}"])
                    except (OSError, ValueError):
                        self.rec_fp = self.rec_w = None
            if t - t0 >= 1.0:
                self.rate, t0, n0 = (self.n - n0) / (t - t0), t, self.n
        self.running = False
        try:
            self.ser.close()
        except Exception:                                    # noqa: BLE001
            pass

    def alive(self):
        return self.running and time.time() - self.t_last < 0.5

    def mv(self):
        return self.latest if time.time() - self.t_last < 0.5 else NAN

    def force(self):
        v = self.mv()
        return (v - self.zero) * self.k if v == v else NAN

    def tare(self, seconds=0.5):
        """지금 값을 0 N 으로 (최근 seconds 초의 가운데 값 — 깨진 줄 하나에 흔들리지 않게)."""
        with self.lock:
            x = sorted(v for (t, v) in self.buf if t >= time.time() - seconds)
            if x:
                self.zero = x[len(x) // 2]
        return bool(x)

    def start_rec(self, path):
        """받는 값을 모두 파일로 (제어 기록과 같은 PC 시각)."""
        self.stop_rec()
        try:
            fp = open(path, "w", newline="", encoding="utf-8-sig")
            w = csv.writer(fp)
            w.writerow(["unix_time_s", "delta_mV", "force_N"])
            with self.lock:
                self.rec_fp, self.rec_w = fp, w
        except OSError:
            pass

    def stop_rec(self):
        with self.lock:
            fp, self.rec_fp, self.rec_w = self.rec_fp, None, None
        if fp:
            try:
                fp.close()
            except OSError:
                pass

    def stop(self):
        self.stop_rec()
        self.running = False


class SimLoadcell:
    """(가상 손가락 연습용) 진짜 로드셀이 아니다. 가상 손가락에 걸린 힘에서 손끝 힘을 어림해 돌려준다 → 화면 흐름을 보는 데만 쓴다."""
    fake = True

    def __init__(self, rig):
        self.rig, self.k, self.zero, self.port, self.rate, self.error = rig, 1.0, 0.0, "가상", 80.0, ""

    def alive(self):
        return True

    def raw(self):
        r = self.rig                                          # 가상 손이 버티는 자리 (= 로드셀 면) 를 넘어 밀린 만큼의 힘. 가상 손의 버티는 세기와 같은 식
        tgt = r.human(r.t) if r.human is not None else None
        push = 0.0 if tgt is None else max(0.0, min(8.0, 40.0 * (r.q - tgt)))
        return push + random.gauss(0.0, 0.03)

    def mv(self):
        return self.raw()

    def force(self):
        return self.raw() - self.zero

    def tare(self, seconds=0.5):
        self.zero = sum(self.raw() for _ in range(20)) / 20.0
        return True

    def start_rec(self, path):
        pass

    def stop_rec(self):
        pass

    def stop(self):
        pass
