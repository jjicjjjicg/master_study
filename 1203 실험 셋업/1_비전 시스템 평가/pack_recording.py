"""
pack_recording.py — 비전 녹화에서 '다시 돌려 보기'에 필요한 작은 파일만 압축해 녹화_재생용/ 에 복사 (git 에 올릴 수 있는 크기).
  복사하는 것: meta.json, camera_*.json, raw_obs.jsonl(.gz), bend.csv(.gz)      영상·depth 는 안 넣음.
  실험실 PC 에서:  python pack_recording.py rec_20261203_194301 [다른 녹화 ...]
  그 뒤 어느 PC 에서든:  python vision_replay.py rec_20261203_194301 --reg 0.5 3
"""
import gzip
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(os.path.dirname(HERE)), "1129 비전모터통합", "results")
DST = os.path.join(HERE, "녹화_재생용")

for rec in sys.argv[1:]:
    s, d = os.path.join(SRC, rec), os.path.join(DST, rec)
    if not os.path.isfile(os.path.join(s, "raw_obs.jsonl")):
        print(rec, ": raw_obs.jsonl 없음 →", s)
        continue
    os.makedirs(d, exist_ok=True)
    for n in os.listdir(s):
        if n == "meta.json" or (n.startswith("camera_") and n.endswith(".json")):
            shutil.copy2(os.path.join(s, n), d)
    for n in ("raw_obs.jsonl", "bend.csv"):
        with open(os.path.join(s, n), "rb") as fi, gzip.open(os.path.join(d, n + ".gz"), "wb", compresslevel=9) as fo:
            shutil.copyfileobj(fi, fo)
    print(rec, {n: f"{os.path.getsize(os.path.join(d, n)) / 1e6:.2f} MB" for n in sorted(os.listdir(d))})
