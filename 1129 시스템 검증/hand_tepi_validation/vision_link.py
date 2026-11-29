"""
vision_link.py — 비전 프로그램(step4, 아나콘다 glove_live 환경)과 모터 프로그램(motor_glove_cal.py, Python 3.10 + nidaqmx)을
같은 PC 안에서 UDP 로 잇는 작은 모듈. 표준 라이브러리만 써서 두 환경 어디서나 import 됨.

  비전 → 모터  (VISION_PORT): 각도 계산 한 번마다 패킷 하나 (JSON)
      {"t": 그 각도를 만든 카메라 프레임의 시각(time.time(), 초), "seq": 번호, "rec": 녹화 이름 또는 "", "rec_dir": 녹화 폴더,
       "hands": {"H1": {"thumb": {"deg": [MCP, IP], "rel": [...], "est": [0/1, ...], "curl": 0~1 또는 null}, ...}, "H2": ...}}
      deg = 원래 각도, rel = 편 손(O 키) 기준 각도, est = 1 이면 마커가 안 보여서 추정한 값
  모터 → 비전  (CMD_PORT): {"cmd": "rec_start", "name": "run_20261129_153000"} / {"cmd": "rec_stop"}
      모터 화면의 '기록 시작/정지' 가 비전 녹화도 같이 시작/정지시킴 → 같은 이름의 폴더/파일로 저장

두 프로그램은 같은 PC 의 시계(time.time())를 쓰므로, 기록 파일의 unix 시각으로 나중에 정확히 맞출 수 있음.
"""

import json
import math
import socket
import threading
import time

HOST = "127.0.0.1"
VISION_PORT = 50571
CMD_PORT = 50572
HANDS = ("H1", "H2")
JOINTS = {"thumb": ("MCP", "IP"), "index": ("MCP", "PIP", "DIP"), "middle": ("MCP", "PIP", "DIP")}


def _clean(v):
    """JSON 에 넣을 수 있게: nan/inf → None, 소수 2자리"""
    if v is None:
        return None
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return round(v, 2) if math.isfinite(v) else None


# --------------------------------------------------------------------------- 비전 쪽
class VisionSender:
    def __init__(self, host=HOST, port=VISION_PORT):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, t, hands, rec="", rec_dir=""):
        """hands: {손 이름: {손가락: dict(deg=[...], rel=[...], est=[...], curl=값)}}"""
        self.seq += 1
        out = {}
        for hn, fs in hands.items():
            out[hn] = {fk: dict(deg=[_clean(a) for a in d["deg"]], rel=[_clean(a) for a in d["rel"]],
                                est=[int(bool(e)) for e in d["est"]], curl=_clean(d.get("curl")))
                       for fk, d in fs.items()}
        try:
            self.sock.sendto(json.dumps(dict(t=round(t, 4), seq=self.seq, rec=rec, rec_dir=rec_dir, hands=out)).encode("utf-8"), self.addr)
        except OSError:
            pass                                    # 받는 쪽이 없어도 그냥 넘어감


class CommandListener:
    """모터 프로그램이 보낸 명령을 받음. poll() 이 그동안 온 명령 목록을 돌려줌 (기다리지 않음)."""

    def __init__(self, host=HOST, port=CMD_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ok = True
        try:
            self.sock.bind((host, port))
            self.sock.setblocking(False)
        except OSError as e:
            self.ok = False
            self.error = str(e)

    def poll(self):
        out = []
        while self.ok:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                if isinstance(msg, dict) and "cmd" in msg:
                    out.append(msg)
            except ValueError:
                pass
        return out


# --------------------------------------------------------------------------- 모터 쪽
def send_command(cmd, host=HOST, port=CMD_PORT, **kw):
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.sendto(json.dumps(dict(cmd=cmd, **kw)).encode("utf-8"), (host, port))
        s.close()
        return True
    except OSError:
        return False


def vision_columns():
    """모터 기록 CSV 에 붙는 비전 열 이름 (vision_row 와 같은 순서)"""
    cols = ["vis_unix_time_s", "vis_age_s", "vis_seq", "vis_hz"]
    for h in HANDS:
        for fk, js in JOINTS.items():
            for j in js:
                cols += [f"vis_{h}_{fk}_{j}_deg", f"vis_{h}_{fk}_{j}_rel", f"vis_{h}_{fk}_{j}_est"]
            cols.append(f"vis_{h}_{fk}_curl")
    return cols


N_VISION_COLS = len(vision_columns())


class VisionReceiver(threading.Thread):
    """비전 패킷을 받아 가장 최근 것을 들고 있음. 제어 루프(125Hz)는 row() 로 읽기만 함 (기다리지 않음)."""

    def __init__(self, host=HOST, port=VISION_PORT):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ok = True
        self.error = ""
        try:
            self.sock.bind((host, port))
            self.sock.settimeout(0.5)
        except OSError as e:
            self.ok = False
            self.error = str(e)
        self.latest = None            # (패킷 dict, 받은 시각)
        self.hz = 0.0
        self.running = True

    def run(self):
        n, t0 = 0, time.time()
        while self.running and self.ok:
            try:
                data, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                if time.time() - t0 >= 1.0:
                    self.hz, n, t0 = 0.0, 0, time.time()
                continue
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except ValueError:
                continue
            self.latest = (msg, time.time())
            n += 1
            if time.time() - t0 >= 1.0:
                self.hz, n, t0 = n / (time.time() - t0), 0, time.time()

    def age(self, now=None):
        """가장 최근 비전 값이 몇 초 전 것인지 (카메라 프레임 시각 기준). 없으면 None"""
        cur = self.latest
        if cur is None:
            return None
        return (time.time() if now is None else now) - cur[0].get("t", cur[1])

    def row(self, now):
        """모터 기록 한 줄에 붙일 값 (vision_columns 순서). 비전이 없으면 빈 칸."""
        cur = self.latest
        if cur is None:
            return [""] * N_VISION_COLS
        msg = cur[0]
        t = msg.get("t", cur[1])
        row = [t, now - t, msg.get("seq", ""), self.hz]
        hands = msg.get("hands", {})
        for h in HANDS:
            hd = hands.get(h, {})
            for fk, js in JOINTS.items():
                d = hd.get(fk)
                for i in range(len(js)):
                    if d is None:
                        row += ["", "", ""]
                    else:
                        a, r, e = d["deg"][i], d["rel"][i], d["est"][i]
                        row += ["" if a is None else a, "" if r is None else r, e]
                c = None if d is None else d.get("curl")
                row.append("" if c is None else c)
        return row

    def stop(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass
