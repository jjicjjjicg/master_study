"""
common_camera_proc.py — 카메라 한 대의 '수신 + 마커 분석'을 별도 프로세스에서 돌리는 ProcCamera.

왜: 한 프로세스 안에서 카메라 3대 분석 + 3D/각도 계산 + 화면 그리기를 스레드로 같이 돌리면, 파이썬은 한 번에
한 스레드만 실행(GIL)하고 OpenCV 함수 하나하나가 실행권을 놓았다 다시 잡기 때문에 초당 수만 번 실행권을 주고받는다.
실측(2026-11-29, 두 손): 계산 스레드가 혼자일 때의 1/15 속도, D455 분석 10fps, 각도 계산 3회/초.
카메라마다 프로세스를 따로 두면 서로 실행권을 다투지 않는다.

자식 프로세스 (카메라마다 하나)
  RSCamera 로 프레임을 받고 → step2 의 analyze 로 마커를 찾고 → 결과(마커 목록)와 화면용 그림(정해진 크기)을 부모로 보냄.
부모 (step4)
  ProcCamera.get() 으로 가장 최근 결과를 읽음. set_roi() 로 '손 주변만 보기' 영역을, set_view() 로 화면 그림 크기를 알려 줌.
"""

import json
import multiprocessing as mp
import os
import queue
import shutil
import tempfile
import threading
import time

import pyrealsense2 as rs


def _intr_to_dict(i):
    return dict(width=i.width, height=i.height, ppx=i.ppx, ppy=i.ppy, fx=i.fx, fy=i.fy,
                model=int(i.model), coeffs=list(i.coeffs))


def _intr_from_dict(d):
    i = rs.intrinsics()
    i.width, i.height, i.ppx, i.ppy, i.fx, i.fy = d["width"], d["height"], d["ppx"], d["ppy"], d["fx"], d["fy"]
    i.model, i.coeffs = rs.distortion(d["model"]), d["coeffs"]
    return i


class _FrameWriter:
    """녹화 중 이 카메라의 원본을 파일로 (자식 프로세스 안의 별도 스레드. 분석 속도에 영향 없게 큐로 넘김).
      <dir>/cam_<serial>.mp4            컬러 영상 (카메라 해상도 그대로)
      <dir>/depth_<serial>/000123.png   depth 원본 (16bit, 단위 = depth_scale m, 컬러에 정렬 안 된 depth 카메라 화면)
      <dir>/frames_<serial>.jsonl       프레임마다 한 줄: i(영상 프레임 번호), t(PC 시각, time.time()), ts_ms(카메라 시각),
                                        depth(1=이 프레임의 depth png 있음), blobs[[색, x, y, xyz(mm, 이 카메라 컬러 좌표)|null, held, loose]]
      <dir>/camera_<serial>.json        컬러/depth 내부 파라미터, depth_scale, 컬러↔depth 변환"""

    def __init__(self, out_dir, cam, fps, depth_every=1):
        import cv2
        self.cv2 = cv2
        self.dir, self.serial, self.depth_every = out_dir, cam.serial, max(1, int(depth_every))
        os.makedirs(os.path.join(out_dir, f"depth_{cam.serial}"), exist_ok=True)
        info = dict(serial=cam.serial, model=cam.model, depth_scale=cam.depth_scale, color_intr=_intr_to_dict(cam.intr),
                    depth_intr=_intr_to_dict(cam.dintr), R_color_to_depth=cam._R_cd.tolist(), t_color_to_depth_m=cam._t_cd.tolist(),
                    R_depth_to_color=cam._R_dc.tolist(), t_depth_to_color_m=cam._t_dc.tolist(),
                    note="X_depth = R_color_to_depth @ X_color + t (m). depth png 값 * depth_scale = m")
        with open(os.path.join(out_dir, f"camera_{cam.serial}.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, indent=1)
        self.tmp = os.path.join(tempfile.gettempdir(), f"rec_{cam.serial}_{int(time.time() * 1000)}.mp4")   # 한글 경로는 VideoWriter 가 못 씀
        self.vw = cv2.VideoWriter(self.tmp, cv2.VideoWriter_fourcc(*"mp4v"), float(fps), (cam.W, cam.H))
        self.idx = open(os.path.join(out_dir, f"frames_{cam.serial}.jsonl"), "w", encoding="utf-8")
        self.q = queue.Queue(maxsize=120)
        self.n, self.dropped = 0, 0
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def put(self, it, res):
        blobs = []
        for k, r in res.items():
            for b in r["blobs"]:
                xyz = b.get("xyz")
                blobs.append([k, round(b["x"], 2), round(b["y"], 2), None if xyz is None else [round(float(v), 1) for v in xyz],
                              int(bool(b.get("held"))), int(bool(b.get("loose"))), float(b.get("band", 0.0))])     # 7번째 = 검은 띠 점수
        try:
            self.q.put_nowait((it["color"], it["depth"], it["t"], it["ts_ms"], blobs))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        cv2 = self.cv2
        while True:
            item = self.q.get()
            if item is None:
                break
            color, depth, t, ts_ms, blobs = item
            self.vw.write(color)
            has_d = 0
            if depth is not None and self.n % self.depth_every == 0:
                ok, buf = cv2.imencode(".png", depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                if ok:
                    buf.tofile(os.path.join(self.dir, f"depth_{self.serial}", f"{self.n:06d}.png"))
                    has_d = 1
            self.idx.write(json.dumps(dict(i=self.n, t=round(t, 4), ts_ms=ts_ms, depth=has_d, blobs=blobs)) + chr(10))
            self.n += 1

    def close(self):
        self.q.put(None)
        self.th.join(timeout=20)
        self.vw.release()
        self.idx.close()
        try:
            shutil.move(self.tmp, os.path.join(self.dir, f"cam_{self.serial}.mp4"))
        except OSError:
            pass
        return self.n, self.dropped


def _child(serial, W, H, fps, depth_wh, job, conn):
    """자식 프로세스. job = dict(ranges, on, cfg, ws_pts)"""
    import cv2
    cv2.setNumThreads(2)
    from common_camera import RSCamera
    from step2_marker_check import analyze, draw_workspace, fast_tile

    cfg = dict(job["cfg"])
    cfg["reuse"] = True                    # 화면 크기 마스크를 다시 씀 (analyze 참고)
    tracks = {}
    view = dict(mode="dim", size=None, fps=15.0)
    st = dict(t_tile=0.0, seq=0, stop=False, writer=None)

    def proc(c, it):
        try:
            while conn.poll():
                msg = conn.recv()
                if msg[0] == "stop":
                    st["stop"] = True
                    return None
                if msg[0] == "roi":
                    cfg["roi"] = msg[1]
                elif msg[0] == "view":
                    view.update(msg[1])
                elif msg[0] == "rec":                  # 원본 프레임 저장 시작(dict(dir, depth_every)) / 정지(None)
                    if st["writer"] is not None:
                        n_, d_ = st["writer"].close()
                        st["writer"] = None
                        conn.send(("rec_done", dict(frames=n_, dropped=d_)))
                    if msg[1]:
                        st["writer"] = _FrameWriter(msg[1]["dir"], c, fps, msg[1].get("depth_every", 1))
            t_a0 = time.time()
            res = analyze(c, it, job["ranges"], job["on"], cfg, tracks)
            t_a1 = time.time()
            light = {k: dict(blobs=r["blobs"], extra=r["extra"]) for k, r in res.items()}
            if st["writer"] is not None:
                st["writer"].put(it, res)
            tile = None
            now = time.time()
            if view["size"] and now - st["t_tile"] >= 1.0 / view["fps"] - 0.004:
                st["t_tile"] = now
                tile = fast_tile(it["color"], res, view["mode"], tuple(view["size"]))
                draw_workspace(tile, job.get("ws_pts"), view["size"][0] / float(W))
            st["seq"] += 1
            t_a2 = time.time()
            conn.send(("frame", dict(seq=st["seq"], ts_ms=it["ts_ms"], t=it["t"], fps=c.fps_val, t_done=t_a2,
                                     dbg=(t_a0 - it["t"], t_a1 - t_a0, t_a2 - t_a1, st.get("send_ms", 0.0))), light, tile))
            st["send_ms"] = time.time() - t_a2
        except (EOFError, BrokenPipeError, OSError):
            st["stop"] = True                      # 부모가 끝남
        except Exception as e:
            import traceback
            traceback.print_exc()
            try:
                conn.send(("error", f"processor: {e}"))
            except Exception:
                st["stop"] = True
        return None

    try:
        cam = RSCamera(serial, W, H, fps, processor=proc, depth="raw", depth_wh=depth_wh)
    except Exception as e:
        conn.send(("error", f"open failed: {e}"))
        return
    conn.send(("open", dict(model=cam.model, intr=_intr_to_dict(cam.intr), depth_scale=cam.depth_scale)))
    while not st["stop"]:
        time.sleep(0.1)
        if cam.error and not str(cam.error).startswith("processor"):
            try:
                conn.send(("error", str(cam.error)))
            except Exception:
                break
    cam.stop()
    if st["writer"] is not None:
        st["writer"].close()


class ProcCamera:
    """step4 에서 RSCamera 대신 쓰는 것. get() 이 주는 dict: seq, ts_ms, t, result=dict(res, band, bmask), tile"""

    def __init__(self, serial, W, H, fps, depth_wh, job):
        self.serial, self.W, self.H = serial, W, H
        ctx = mp.get_context("spawn")
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_child, args=(serial, W, H, fps, depth_wh, job, child), daemon=True)
        self.proc.start()
        child.close()
        self.model, self.intr, self.depth_scale = "?", None, 0.001
        self.latest, self.fps_val, self.error = None, 0.0, None
        self._tile = None
        self._roi, self._view = "unset", None
        self.rec_info = None           # 마지막 원본 녹화: dict(frames, dropped)
        self._wlock = threading.Lock()
        self.running = True
        self.thread = None

    @property
    def label(self):
        return f"{self.model} [{self.serial}]"

    def wait_open(self, timeout=40.0):
        """카메라가 열릴 때까지 기다림. 실패하면 RuntimeError"""
        if not self.conn.poll(timeout):
            self.stop()
            raise RuntimeError(f"{self.serial}: camera process did not start in {timeout:.0f}s")
        kind, info = self.conn.recv()[:2]
        if kind != "open":
            self.stop()
            raise RuntimeError(f"{self.serial}: {info}")
        self.model, self.depth_scale = info["model"], info["depth_scale"]
        self.intr = _intr_from_dict(info["intr"])
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        return self

    def _reader(self):
        while self.running:
            try:
                msg = self.conn.recv()
            except (EOFError, OSError):
                if self.running:
                    self.error = "camera process ended"
                return
            if msg[0] == "frame":
                _, meta, res, tile = msg
                if tile is not None:
                    self._tile = tile
                self.fps_val = meta["fps"]
                self.latest = dict(seq=meta["seq"], ts_ms=meta["ts_ms"], t=meta["t"], tile=self._tile,
                                   t_done=meta.get("t_done", meta["t"]), t_recv=time.time(),      # (시간 재기용) 분석 끝난 시각, 받은 시각
                                   dbg=meta.get("dbg"),
                                   result=dict(res=res, band=[], bmask=None))
                self.error = None
            elif msg[0] == "error":
                self.error = msg[1]
            elif msg[0] == "rec_done":
                self.rec_info = msg[1]

    def get(self):
        return self.latest

    def _send(self, msg):
        try:
            with self._wlock:
                self.conn.send(msg)
        except (OSError, ValueError):
            pass

    def set_roi(self, roi):
        """손 영역 [(손, x0, y0, x1, y1)] 또는 None (화면 전체). 바뀌었을 때만 보냄"""
        key = None if not roi else tuple((r[0],) + tuple(int(v) for v in r[1:]) for r in roi)
        if key != self._roi:
            self._roi = key
            self._send(("roi", None if key is None else [tuple(r) for r in key]))

    def set_view(self, mode, size, fps):
        key = (mode, tuple(size), fps)
        if key != self._view:
            self._view = key
            self._send(("view", dict(mode=mode, size=tuple(size), fps=fps)))

    def set_rec(self, out_dir, depth_every=1):
        """원본 프레임(컬러 영상 + depth png + 프레임 목록) 저장 시작. out_dir=None 이면 정지"""
        self._send(("rec", None if out_dir is None else dict(dir=str(out_dir), depth_every=depth_every)))

    def stop(self):
        self.running = False
        self._send(("stop",))
        self.proc.join(timeout=10)
        if self.proc.is_alive():
            self.proc.terminate()
        try:
            self.conn.close()
        except Exception:
            pass
