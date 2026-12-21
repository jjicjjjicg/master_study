"""
loadcell20.py — 손끝 접촉힘 로드셀 읽기 (힘 전달 실험 탭이 쓴다).

로드셀은 '1203 실험 셋업/로드셀 설정/realtime_data_arduino' 의 아두이노가 보내는 값을 그대로 읽는다:
  한 줄에 하나, 영점 대비 전압 변화 [mV], 115200 bps.   mV → N 환산값은 '1203 실험 셋업/4_손 접촉힘 평가/loadcell_calib.json' (12/08 에 추로 잰 값) 을 읽기만 한다.
  ※ 포트를 열면 아두이노가 다시 시작하면서 영점을 잡는다 → 여는 순간에는 로드셀에 아무것도 올리지 말 것 (약 5 초).

상태: 2026-12-20 작성. 실제 로드셀에 연결해서는 아직 돌려 보지 않았다 (읽는 방식은 12/08 에 쓴 contact_force.py 와 같다).
12/21: '로드셀만 기록' (start_solo / stop_solo) 추가 — 모터 제어와 상관없이 로드셀 값만 파일로. 가짜 포트로만 확인했다.
12/21: 한 줄에 값 여러 개 (6 채널 스케치 loadcell_6ch_arduino: 채널마다의 전압 mV) 도 받는다. 값이 하나인 예전 스케치는 그대로 된다. 가짜 포트로만 확인했다.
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
    """아두이노가 보내는 값을 읽어 최신 값을 들고 있는다.
    한 줄에 값 하나 (예전 스케치: 영점 대비 mV)  또는  한 줄에 값 여러 개 (6 채널 스케치: 채널마다의 전압 mV 그대로, 쉼표로 구분).
    force() = (힘 채널의 mV − 영점) × N/mV.   힘 채널 = 첫 번째 값 (A0, 예전과 같은 선)."""
    fake = False
    FCH = 0                                                  # 손끝 힘으로 쓰는 채널 (0 = 첫 번째 값 = A0)

    def __init__(self, port, n_per_mv, baud=115200):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.port, self.k = port, float(n_per_mv)
        self.zero = 0.0                                      # 힘 채널의 영점 [mV] ('영점' 을 눌렀을 때, 여러 채널이면 연결 직후에도 한 번)
        self.zeros = []                                      # 채널마다의 영점 [mV] (여러 채널일 때)
        self.nch, self.vals = 0, []                          # 한 줄에 오는 값의 수, 최신 값 전부
        self.latest, self.t_last, self.n, self.rate = NAN, 0.0, 0, 0.0
        self.buf = collections.deque(maxlen=600)             # 최근 값 (시각, 값 전부)
        self.lock = threading.Lock()
        self.running, self.error = True, ""
        self.rec_fp = self.rec_w = None
        self.solo_fp = self.solo_w = None                    # '로드셀만 기록' (제어 기록 · 힘 전달 실험의 기록과 따로 돈다)
        self.solo_path, self.solo_t0, self.solo_st = "", 0.0, None      # solo_st = [개수, 합, 가장 작은 힘, 가장 큰 힘, 마지막 시각]
        self._first, self._odd, self._t_mode, self._auto = True, 0, 0.0, False

    @staticmethod
    def parse(line):
        """한 줄 → 숫자 목록 (쉼표 · 빈칸 · 탭 · ; 로 구분). 숫자가 아닌 것이 섞였으면 None."""
        parts = [p for p in line.replace(",", " ").replace(";", " ").split() if p]
        if not parts or len(parts) > 16:
            return None
        try:
            x = [float(p) for p in parts]
        except ValueError:
            return None
        return x if all(v == v and abs(v) < 1e7 for v in x) else None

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
            if self._first:                                  # 연 직후의 첫 줄은 중간부터 읽혔을 수 있다 → 버린다
                self._first = False
                continue
            x = self.parse(line)
            if x is None:
                continue
            t = time.time()
            with self.lock:
                if len(x) != self.nch:                       # 값의 수가 달라짐: 깨진 줄이면 버리고, 5 줄 이어지면 스케치가 바뀐 것으로 본다
                    self._odd = self._odd + 1 if self.nch else 5
                    if self._odd < 5:
                        continue
                    self.nch, self.zeros, self._t_mode, self._auto = len(x), [0.0] * len(x), t, False
                    self.zero = 0.0
                    self.buf.clear()
                self._odd = 0
                v = x[self.FCH] if self.FCH < len(x) else x[0]
                self.vals, self.latest, self.t_last = x, v, t
                self.n += 1
                self.buf.append((t, x))
                if self.nch > 1 and not self._auto and t - self._t_mode >= 1.0:      # 여러 채널 (전압 그대로) 은 연결 1 초 뒤의 값을 영점으로
                    self._auto = True
                    self._tare(t, 0.7)
                f = (v - self.zero) * self.k if (self.nch <= 1 or self._auto) else NAN
                raw = list(x) if self.nch > 1 else []
                dv = (v - self.zero) if self.nch > 1 else v                          # 값이 하나일 때는 아두이노가 보낸 값 그대로 (예전과 같음)
                if self.rec_w:
                    try:
                        self.rec_w.writerow([f"{t:.4f}", dv if self.nch <= 1 else f"{dv:.3f}", f"{f:.4f}"] + raw)
                    except (OSError, ValueError):
                        self.rec_fp = self.rec_w = None
                if self.solo_w:
                    try:
                        self.solo_w.writerow([f"{t - self.solo_t0:.4f}", f"{t:.4f}", dv if self.nch <= 1 else f"{dv:.3f}", f"{f:.4f}"] + raw)
                        st = self.solo_st
                        st[0] += 1
                        st[1] += f
                        st[2], st[3], st[4] = min(st[2], f), max(st[3], f), t
                    except (OSError, ValueError):
                        self.solo_w = None                    # 파일은 stop_solo 가 닫는다
            if t - t0 >= 1.0:
                self.rate, t0, n0 = (self.n - n0) / (t - t0), t, self.n
                with self.lock:                               # 1 초마다 디스크로 (프로그램이 갑자기 꺼져도 거의 다 남게)
                    for fp in (self.rec_fp, self.solo_fp):
                        if fp:
                            try:
                                fp.flush()
                            except (OSError, ValueError):
                                pass
        self.running = False
        try:
            self.ser.close()
        except Exception:                                    # noqa: BLE001
            pass

    def alive(self):
        return self.running and time.time() - self.t_last < 0.5

    def mv(self):
        """힘 채널의 값 [mV] (값이 하나면 아두이노가 보낸 영점 대비 값, 여러 채널이면 전압 그대로)."""
        return self.latest if time.time() - self.t_last < 0.5 else NAN

    def force(self):
        v = self.mv()
        if self.nch > 1 and not self._auto:                  # 여러 채널: 영점을 잡기 전 (연결 뒤 1 초) 에는 힘을 내놓지 않는다
            return NAN
        return (v - self.zero) * self.k if v == v else NAN

    def channels(self):
        """(최신 값 전부 [mV], 채널마다의 영점 [mV]).  값이 끊겼거나 한 줄에 값이 하나뿐이면 ([], [])."""
        with self.lock:
            if self.nch <= 1 or time.time() - self.t_last >= 0.5:
                return [], []
            return list(self.vals), list(self.zeros)

    def _tare(self, now, seconds):
        """(lock 을 잡은 채로) 최근 seconds 초의 가운데 값을 채널마다의 영점으로."""
        rows = [x for (t, x) in self.buf if t >= now - seconds and len(x) == self.nch]
        if not rows:
            return False
        z = []
        for c in range(self.nch):
            col = sorted(r[c] for r in rows)
            z.append(col[len(col) // 2])
        self.zeros = z
        self.zero = z[self.FCH] if self.FCH < len(z) else z[0]
        return True

    def tare(self, seconds=0.5):
        """지금 값을 0 N 으로 (최근 seconds 초의 가운데 값 — 깨진 줄 하나에 흔들리지 않게). 여러 채널이면 모든 채널의 영점을 같이 잡는다."""
        with self.lock:
            self._auto = True
            return self._tare(time.time(), seconds)

    def _cols(self):
        return [f"ch{c + 1}_mV" for c in range(self.nch)] if self.nch > 1 else []

    def start_rec(self, path):
        """받는 값을 모두 파일로 (제어 기록과 같은 PC 시각).  여러 채널이면 뒤에 채널마다의 전압 (ch1_mV …) 이 붙는다."""
        self.stop_rec()
        try:
            fp = open(path, "w", newline="", encoding="utf-8-sig")
            w = csv.writer(fp)
            w.writerow(["unix_time_s", "delta_mV", "force_N"] + self._cols())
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

    def start_solo(self, path):
        """'로드셀만 기록' 시작: 받는 값을 모두 path 에 (t_s = 시작부터 지난 시간, unix_time_s = PC 시각, delta_mV, force_N, 여러 채널이면 ch1_mV …).  열 수 없으면 False."""
        self.stop_solo()
        try:
            fp = open(path, "w", newline="", encoding="utf-8-sig")
            w = csv.writer(fp)
            w.writerow(["t_s", "unix_time_s", "delta_mV", "force_N"] + self._cols())
        except OSError as e:
            self.error = str(e)
            return False
        with self.lock:
            self.solo_path, self.solo_t0 = path, time.time()
            self.solo_st = [0, 0.0, float("inf"), float("-inf"), self.solo_t0]
            self.solo_fp, self.solo_w = fp, w
        return True

    def solo_on(self):
        return self.solo_fp is not None

    def solo_info(self):
        """지금까지 (또는 방금 끝난) '로드셀만 기록' 의 요약.  기록한 적이 없으면 None."""
        with self.lock:
            st, path, t0 = (list(self.solo_st) if self.solo_st else None), self.solo_path, self.solo_t0
        if st is None:
            return None
        n = st[0]
        return dict(path=path, n=n, seconds=max(0.0, st[4] - t0), mean_N=(st[1] / n if n else NAN),
                    min_N=(st[2] if n else NAN), max_N=(st[3] if n else NAN))

    def stop_solo(self):
        """'로드셀만 기록' 끝.  요약을 돌려준다 (기록 중이 아니었으면 None)."""
        with self.lock:
            fp, self.solo_fp, self.solo_w = self.solo_fp, None, None
        if fp is None:
            return None
        try:
            fp.close()
        except OSError:
            pass
        return self.solo_info()

    def stop(self):
        self.stop_rec()
        self.stop_solo()
        self.running = False


class SimLoadcell:
    """(가상 손가락 연습용) 진짜 로드셀이 아니다. 가상 손가락에 걸린 힘에서 손끝 힘을 어림해 돌려준다 → 화면 흐름을 보는 데만 쓴다."""
    fake = True

    def __init__(self, rig):
        self.rig, self.k, self.zero, self.port, self.rate, self.error = rig, 1.0, 0.0, "가상", 80.0, ""
        self.nch, self.zeros = 1, []

    def channels(self):
        return [], []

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

    def start_solo(self, path):                               # 가상 로드셀은 값을 스스로 보내지 않으므로 '로드셀만 기록' 을 하지 않는다
        self.error = "가상 로드셀은 '로드셀만 기록' 을 하지 않습니다"
        return False

    def solo_on(self):
        return False

    def solo_info(self):
        return None

    def stop_solo(self):
        return None

    def stop(self):
        pass
