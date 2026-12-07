"""
bilateral_sd.py — 양방향 가상 스프링-댐퍼 (새로 쓴 단순한 제어기)

왜 새로 썼나 (2026-11-29 측정, G2 검지)
  1) 엔코더(스풀 각도)로는 손가락 굽힘을 알 수 없다: 텐던·장갑이 장력 1 N 당 30~80° 늘어나고, 굽힐 때/펼 때 지도가 최대 47% 다르다.
     → 굽힘은 '비전(마커 관절각)'으로만 잰다. 엔코더는 텐던 길이를 맞추는 데만 쓴다.
  2) 지령 0 N 인 모터 쪽 텐던은 손가락이 끌어도 잘 안 풀린다 (케이블 마찰). 반대로 풀기 지령만 주면 스풀이 혼자 풀려 버린다.
     → 힘을 안 주는 텐던은 '손가락 굽힘에 맞는 길이'를 스풀 위치 제어로 따라가게 한다 (follower). 힘은 작게 제한(±1 N 안쪽).
  3) 두 텐던을 각각 스프링으로 당기면 서로 싸운다. → 스프링 힘은 하나로 계산해서 한쪽 텐던에만 싣는다.

제어 (손가락 하나, 매 틱)
  q   = 내 손가락 굽힘 0~1 (비전 관절각 합 ÷ 보정 때 잰 최대값. 중앙값 5개 + 저역 필터 + 프레임 지연만큼 앞당김)
  q_p = 상대 굽힘 (가상 상대 또는 다른 장갑의 q)
  F   = K·(q_p − q) + B·(q̇_p − q̇)          [N]   (|차이| < DEADBAND 는 0, |F| ≤ F_MAX, 변화율 제한)
  F > 0 → FLEX 텐던 장력 = F,  F < 0 → EXT 텐던 장력 = |F|
  힘이 없는 텐던: 스풀 각도를 '길이 지도 θ(q)' 에 맞춤 (PD, 감는 힘 ≤ T_FOLLOW, 푸는 힘 ≤ T_PAYOUT)
  K 단위는 N / 굽힘 1.0 (전체 범위). 예) K = 10 → 굽힘 차이 10% 에 1 N.

안전
  스프링 힘 상한 F_MAX(기본 4 N), follower 힘 상한 1 N, 스풀 과속(4000°/s)·보정 범위 밖(스팬의 150%) → 비상정지(출력 0).
  비전이 0.3 s 넘게 끊기거나 추정값이면 스프링 힘을 0.2 s 에 걸쳐 0 으로 내리고 follower 는 멈춘다(그 자리 유지, 힘 0).
  창에서 Space/Esc = 비상정지.

쓰는 순서 (비전 프로그램 run_vision.bat 을 먼저 켜고, 손을 편 채 O)
  1) 길이 지도 만들기 (손가락마다 한 번, 장갑을 다시 끼면 다시)
       python bilateral_sd.py calib --glove G2 --finger I --hand H1
     손가락을 편 채 힘을 뺀다 → 모터가 천천히 굽혔다 펴기를 3번 (약 1분 반). sd_maps/G2_I.json 에 저장.
  2) 가상 상대와 (혼자)
       python bilateral_sd.py run --glove G2 --finger I --hand H1 --partner clamp:0.3 --K 10 --B 0.5
       --partner  clamp:0.3            굽힘 0.3 에 고정된 벽
                  spring:5:0.0         강성 5 N/굽힘, 쉬는 자세 0.0 인 손가락 (내가 밀면 밀림)
                  sine:0.4:0.25:0.3    가운데 0.4, 진폭 0.25, 0.3 Hz 로 움직이는 상대 (내 손가락이 끌려감)
                  free                 저항 없는 손가락 (따라오기만 함)
  3) 실제 두 사람
       python bilateral_sd.py run --pair G1:H1 G2:H2 --finger I --K 10 --B 0.5
     (두 장갑 모두 1) 을 먼저 해야 함. --K1/--B1 = G1 이 받는 힘의 게인, --K2/--B2 = G2 가 받는 힘의 게인)
  하드웨어 없이 흐름만:  python bilateral_sd.py run --sim --partner clamp:0.3

기록: sd_logs/<시각>_<모드>.csv (매 틱: 시각, q, q_p, F, 텐던별 지령/적용 장력, 스풀 각도, follower 목표, 비전 상태)

상태: 2026-11-29 작성. 가상 손가락 모델(--sim)로만 확인했고 실제 모터로는 아직 돌리지 않음. 게인 기본값은 보수적으로 잡음.
하드웨어 입출력(AO 전류 지령, 엔코더, 채널 배선, 장력 램프·전류 상한)은 motor_glove_cal.py 의 것을 그대로 쓴다.
"""

import argparse
import collections
import csv
import importlib.util
import json
import math
import os
import statistics
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, "sd_maps")
LOG_DIR = os.path.join(HERE, "sd_logs")
VIS_FINGER = {"I": "index", "M": "middle", "T": "thumb"}

# ── 제어 상수 (바꿀 일이 있으면 여기만) ──
PERIOD = 0.008          # s    목표 제어 주기 (125 Hz. PC 가 바쁘면 더 느려짐 → 기록의 dt 를 볼 것)
F_MAX = 4.0             # N    스프링-댐퍼 힘 상한 (--f-max)
F_RATE = 40.0           # N/s  스프링-댐퍼 힘 변화율 상한
DEADBAND = 0.02         # 굽힘 차이가 이 안이면 힘 0
F_BLEND = 0.5           # N    힘이 이보다 작으면 그 텐던도 follower 와 섞어서 씀 (힘 0 ↔ 당기기 전환이 매끄럽게)
# follower 는 '속도 제어'다: 오차에 비례한 속도(최대 V_MAX)로 가도록 힘을 낸다. 늘어진 텐던의 스풀은 거의 저항이 없어서
# 오차에 바로 힘을 주면 지나쳐서 왔다갔다한다 (2026-11-29 05:55 기록: EXT 스풀이 ±200° 로 흔들리며 3700°/s 까지 돎).
KV_POS = 4.0            # 1/s    오차 100° → 400°/s 로 따라감
V_MAX = 700.0           # deg/s  follower 가 스스로 내는 속도 상한 (손가락 속도에 맞춘 분은 따로 더함)
KV = 0.001              # N per deg/s  속도 오차 → 힘
V_SMOOTH = 0.05         # s      속도 명령을 이 시정수로 부드럽게 (2026-11-29 06:06: 움직일 때 지령이 초당 5~12번 뒤집혀 떨림)
FF_GAIN = 0.7           # 손가락 속도(비전)를 속도 명령에 더하는 비율
# 풀어 주는 방향(pay)은 더 빠르게: 늦으면 손가락을 막고, 너무 풀려도 늘어질 뿐 해가 없다.
# 2026-11-29 E3: 속도 상한 1050°/s 때문에 EXT 가 못 따라옴 (1 Hz 로 굽힐 때 EXT 는 1900°/s 가 필요 → 97% 의 시간 동안 60° 넘게 덜 풀림).
KV_POS_PAY = 7.0        # 1/s
V_PAY_LIMIT = 2600.0    # deg/s  풀어 주는 속도 상한 (과속 정지 4000 보다 충분히 아래)
# follower 의 목표 길이는 방향에 따라 다르다 (같은 굽힘에서도 굽힐 때/펼 때 스풀 각도가 수백 도 다름):
#   텐던이 '풀려야 하는' 방향이면  → 가장 덜 감긴 길이(lo) 보다 SLACK_DEG 더 풀어 둠 (손가락을 막지 않게)
#   텐던이 '감겨야 하는' 방향이면  → 가장 많이 감긴 길이(hi) 를 향해 감다가, 팽팽해지면(스풀이 멈추면) 약한 힘(T_TAUT)으로 유지
#   → 힘을 안 주는 텐던도 늘어지지 않아서, 스프링이 그 텐던을 당기기 시작할 때 '턱' 걸리지 않고 바로 힘이 전달된다.
GIVE_WAY_N = 0.3        # N      스프링 힘이 이보다 크면 반대쪽 텐던은 무조건 풀어 주는 쪽으로
# 감는 방향(take)은 '길이 목표'를 쓰지 않고 약한 일정한 힘으로 감는다: 늘어져 있으면 감기고, 팽팽해지면 저절로 멈춘다.
# 2026-11-29 E3 기록: EXT 텐던은 1 N 에 스풀 200° 넘게 늘어나서(보정 때 4 N 으로 당긴 길이와 수백 도 차이), 길이 목표를 향해 감게 했더니
# 팽팽한데도 계속 1.5 N 으로 당기고 있었다 (스풀이 천천히 늘어나며 돌아서 '멈춤'으로 판정되지 않음).
T_TAKE = 0.9            # N      감는 방향의 힘. 스풀이 돌기 시작하는 힘(0.6~0.8 N)보다 조금만 큼 → 팽팽해진 뒤 텐던에 남는 힘은 작다
V_TAKE = 500.0          # deg/s  감는 속도가 이보다 빠르면 힘을 줄임 (늘어진 텐던을 너무 빨리 감지 않게)
# 스프링 힘을 받는 텐던이 늘어져 있으면 스풀이 헛돌아 과속한다 (E6, K 20: 3.9 N 이 실린 EXT 스풀이 0.03 s 만에 4171°/s → 정지).
# 감기는 속도가 V_AGON 을 넘으면 그 힘을 줄였다가, 팽팽해져 속도가 줄면 다시 싣는다.
# 2026-11-29 07:24 E6 (K 20, 1 Hz) 에서 또 과속(4278°/s): 줄이라는 지령은 나갔지만 (1) 실제 출력이 60 N/s 로만 내려가 3틱 늦었고
# (2) 걸러진 속도(1954)가 실제 속도(3826)보다 한참 늦었다. 그래서: 출력은 즉시 내리고(RAMP_DOWN), 걸러지지 않은 속도도 같이 보고,
# 힘을 넘겨받는 텐던은 F_HANDOVER 부터 시작해서 스풀이 헛돌지 않는 동안에만 F_RATE 로 올린다.
V_AGON = 1800.0         # deg/s  이 속도부터 스프링 힘을 줄이기 시작 (정상 동작에서도 2000°/s 가까이 돈다)
V_AGON_W = 1200.0       # deg/s  V_AGON + 이 값에서 힘 0
F_HANDOVER = 1.2        # N      힘을 넘겨받는 순간의 상한
DIR_V = 60.0            # deg/s  방향 판정: 지도상 스풀 속도가 이보다 커야 방향을 바꿈 (그 사이는 직전 방향 유지)
FRIC_FF = 0.6           # N    follower: 스풀이 돌기 시작하는 데 드는 힘 (실측 0.6~0.9 N) 을 미리 더해 줌
FOL_DB = 30.0           # deg  follower: 오차가 이 안이면 손가락 속도만 따라감 (떨지 않게)
# 굽힘 값의 범위. 보정(모터가 당긴 범위)보다 사람이 스스로 더 굽힐 수 있으므로 조금 넘는 건 정상 → 그 범위로 잘라서 씀.
# 훨씬 넘으면(VIS_Q_HARD) 마커가 잘못 잡힌 것으로 보고 비전을 믿지 않음.
# 2026-11-29 E1: 1.08 을 넘자마자 비전을 버리게 했더니, 크게 굽힐 때마다 힘이 3.7 N → 0 → 2.3 N 으로 끊겼다 붙어 '불안정'으로 판정됨.
VIS_Q_MIN, VIS_Q_MAX = -0.10, 1.15
VIS_Q_HARD = (-0.35, 1.5)
CONSIST_DEG = 350.0     # deg  텐던이 팽팽한데 지도와 이만큼 어긋나면 비전 굽힘이 틀린 것으로 보고 스프링 힘을 내림
T_FOLLOW = 1.6          # N    follower 가 감을 때 최대 지령 (마찰을 빼면 텐던에는 1 N 이하)
T_PAYOUT = 1.2          # N    follower 가 풀 때 최대 지령
T_TAUT = 0.3            # N    감으려는데 스풀이 안 돌면(= 이미 팽팽함) 이 힘으로 낮춤 → 손가락을 계속 당기지 않음
STALL_S = 0.15          # s    위 판정 시간
TAUT_RELEASE = 40.0     # deg  팽팽하다고 본 뒤 오차가 이만큼 더 커지면 다시 감기 시작
SLACK_DEG = 15.0        # deg  follower 목표를 지도보다 이만큼 덜 감긴 쪽으로 (손가락을 당기지 않게)
LEAD_S = 0.04           # s    follower 목표를 손가락 속도만큼 앞당김 (비전 지연 보상)
VIS_MAX_AGE = 0.15      # s    이보다 오래된 비전 값은 안 씀
VIS_LOST_S = 0.3        # s    이만큼 비전이 없으면 스프링 힘을 내림
VIS_LATENCY = 0.03      # s    카메라 노출·전송 지연 추정
VIS_MEDIAN = 5          # 개   굽힘 값의 중앙값 필터 길이 (--vis-median). 5 → 2표본 지연(47회/초면 43 ms), 3 → 1표본(21 ms).
#                              튄 값이 연달아 2개 오면 3으로는 못 거른다 → 비전이 깨끗할 때(띠·재보정 뒤)만 3 으로
VIS_FC = 6.0            # Hz   굽힘 저역 필터 차단 주파수
VIS_SLEW = 5.0          # /s   굽힘 변화율 상한 (튄 값 제한. 손가락 최고 속도보다 큼)
OVERSPEED = 4000.0      # deg/s
ZERO_Q_MAX = 0.15       # 스풀 0점은 굽힘이 이보다 작을 때만 잡는다 (남은 굽힘은 지도로 보정)
T_CAL = 0.8             # N    길이 지도 만들 때 양쪽 텐던에 거는 장력 (늘어짐만 감고 손가락은 거의 안 당김)

# ---------------------------------------------------------------------------------------------------------------
# (2026-12-02 추가, 옵션) 폄이 '뚝뚝' 끊기는 문제 대책. 기본은 모두 꺼짐 → 지금까지와 똑같이 동작한다.
# 근거 (11/30 P1 기록 log.csv):
#   · 굽혀 둔 동안 FLEX 는 '감기' 상태로 T_TAKE 0.9 N 을 계속 낸다 (팽팽하면 T_TAUT 로 낮춘다는 주석과 달리 T_TAUT 를 안 씀).
#     펴기 시작하면 비전이 알아챌 때까지 이 0.9 N 을 이겨야 하고, 알아채면 한 틱에 0.9 → 0 N (G1 39번, G2 56번 모두).
#   · 스프링이 EXT 를 당기는데 손가락이 멈춰 있으면 FLEX 풀기 지령이 정확히 0 (G2 95%, G1 56% 시간) →
#     손가락은 텐던이 풀리길, 텐던은 손가락이 움직이길 기다리다가 한 번에 풀림 (G1 K15: 0.3 s 멈춤 → 0.08 s 에 q 0.83→0.46).
# 옵션
#   --taut-hold        감기 상태에서 스풀이 STALL_S 넘게 멈춰 있으면(팽팽) T_TAKE → T_TAUT 로 천천히(TAUT_RATE) 낮춤
#   --soft-switch S    감기 → 풀기로 바뀔 때 감던 힘을 S 초에 걸쳐 0 으로 (한 틱에 떨어뜨리지 않음)
#   --pay-assist N     스프링이 반대쪽 텐던을 당기는 동안(give way), 멈춰 있어도 풀기 지령을 최소 −N 으로 (스풀 마찰만큼 미리 비켜 줌).
#                      스풀이 돌기 시작하는 힘(0.6~0.9 N)보다 작게 → 혼자서는 거의 안 풀리고 손가락이 당기면 바로 풀림
#   --fol-db-flex D    FLEX 풀기 불감대 [deg] (기본 FOL_DB 30°). FLEX 는 덜 늘어나서 30° 지연이 0.4~1 N 저항이 됨
#   --enc-switch V     감기 상태인데 스풀이 V deg/s 넘게 끌려 나가면(손가락이 당김) 비전을 기다리지 않고 바로 풀기로 (ENC_LOCK_S 유지)
#   --ext-passive      (2026-12-06) EXT 는 풀 때 지령 0 N: 손가락이 끌어내게 둔다. EXT 스풀은 마찰이 작아 0 N 으로도 끌려 나오는데 (보정에서 확인),
#                      풀기 지령(−0.5 ~ −1.2 N)을 주면 2000°/s 로 헛돌아 목표를 300~400° 지나쳤다 → 3~4 Hz 로 풀렸다 감겼다 (진동),
#                      중지는 −459° 까지 풀려 '보정 범위 벗어남' 정지. FLEX 는 마찰이 커서 풀기 지령이 필요하므로 그대로 둔다.
#   --pay-lead R       (2026-12-06) 스프링이 EXT 를 2 N 넘게 당기는데 손가락이 멈춰 있으면, 멈춰 있는 동안 FLEX 풀기 목표를 R °/s 로 더 내린다 (최대 PAY_LEAD_MAX).
#                      엄지: EXT 8 N 으로도 q 0.45~0.5 에서 안 펴짐. FLEX 는 이미 지도 목표보다 80~130° 풀려 있어 풀기 지령이 0 이었다.
#                      FLEX 스풀은 마찰 때문에 0 N 이어도 텐던이 팽팽한 채 남는다 (보정 때 엄지는 300~500° 더 풀려야 펴졌다) → 보정의 --pay-grow 와 같은 생각.
#   --ctrl-v2          위 옵션들을 권장값으로 한 번에 켬 (--taut-hold --soft-switch 0.1 --pay-assist 0.5 --fol-db-flex 10 --enc-switch 80)
# 지도(길이 지도)의 계단 모양은 여기서 다루지 않음.
CTRL = dict(taut_hold=False, soft_switch=0.0, pay_assist=0.0, fol_db_flex=None, enc_switch=0.0, ext_passive=False, pay_lead=0.0)
CTRL_V2 = dict(taut_hold=True, soft_switch=0.1, pay_assist=0.5, fol_db_flex=10.0, enc_switch=80.0, ext_passive=True, pay_lead=300.0)
PAY_LEAD_MAX = 500.0    # deg  --pay-lead: 더 내리는 양의 최대
PAY_LEAD_QD = 0.08      # 1/s  --pay-lead: 굽힘 속도가 이보다 작으면 '멈춰 있음'
TAUT_RATE = 3.0         # N/s  --taut-hold: 팽팽할 때 감는 힘을 낮추는 속도
ENC_LOCK_S = 0.15       # s    --enc-switch: 엔코더로 풀기로 바꾼 뒤 이 시간은 비전 방향으로 되돌리지 않음


def add_ctrl_opts(p):
    """폄 끊김 대책 옵션을 argparse 에 추가 (bilateral_sd, sd_validate, sd_validate_pair, sd_task 공통)."""
    g = p.add_argument_group("제어 옵션 (2026-12-02, 기본 꺼짐)")
    g.add_argument("--ctrl-v2", action="store_true", help="아래 다섯 옵션을 권장값으로 모두 켬")
    g.add_argument("--taut-hold", action="store_true", help="팽팽한 감기 텐던의 힘을 T_TAKE 0.9 → T_TAUT 0.3 N")
    g.add_argument("--soft-switch", type=float, default=None, metavar="S", help="감기→풀기 전환 때 감던 힘을 S 초에 걸쳐 0 으로")
    g.add_argument("--pay-assist", type=float, default=None, metavar="N", help="give way 중 풀기 지령 최소 −N [N]")
    g.add_argument("--fol-db-flex", type=float, default=None, metavar="DEG", help="FLEX 풀기 불감대 [deg] (기본 30)")
    g.add_argument("--enc-switch", type=float, default=None, metavar="V", help="스풀이 V deg/s 넘게 끌려 나가면 바로 풀기로")
    g.add_argument("--pay-lead", type=float, default=None, metavar="R", help="폄이 막혀 있을 때 FLEX 풀기 목표를 더 내리는 속도 [deg/s] (0 = 끔)")
    g.add_argument("--ext-passive", action="store_true", help="EXT 는 풀 때 지령 0 N (손가락이 끌어내게 둠)")
    g.add_argument("--ext-active", action="store_true", help="--ctrl-v2 에 들어 있는 --ext-passive 를 끔")
    g.add_argument("--vis-median", type=int, default=None, metavar="N", choices=(1, 3, 5),
                   help="비전 굽힘 값의 중앙값 필터 길이 (기본 5). 3 이면 지연이 약 20 ms 줄지만 연달아 튄 값에 약함")


def apply_ctrl_opts(args):
    """args 의 옵션을 CTRL 에 반영 (옵션이 없는 parser 에서 온 args 면 그대로 기본값)."""
    CTRL.update(taut_hold=False, soft_switch=0.0, pay_assist=0.0, fol_db_flex=None, enc_switch=0.0, ext_passive=False, pay_lead=0.0)
    global VIS_MEDIAN
    if getattr(args, "vis_median", None):
        VIS_MEDIAN = int(args.vis_median)
        print(f"[비전] 중앙값 필터 길이 {VIS_MEDIAN}")
    if getattr(args, "ctrl_v2", False):
        CTRL.update(CTRL_V2)
    if getattr(args, "taut_hold", False):
        CTRL["taut_hold"] = True
    if getattr(args, "ext_passive", False):
        CTRL["ext_passive"] = True
    if getattr(args, "ext_active", False):
        CTRL["ext_passive"] = False
    for k in ("soft_switch", "pay_assist", "fol_db_flex", "enc_switch", "pay_lead"):
        v = getattr(args, k, None)
        if v is not None:
            CTRL[k] = v
    if CTRL != dict(taut_hold=False, soft_switch=0.0, pay_assist=0.0, fol_db_flex=None, enc_switch=0.0, ext_passive=False, pay_lead=0.0):
        print("[제어 옵션]", ", ".join(f"{k}={v}" for k, v in CTRL.items()))
    return dict(CTRL)


def load_hw():
    """기존 제어 코드의 하드웨어 계층 (채널 배선, AO 전류 지령, 엔코더 읽기, 램프·전류 상한)."""
    spec = importlib.util.spec_from_file_location("tepi_hw", os.path.join(HERE, "motor_glove_cal.py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules["tepi_hw"] = mod
    spec.loader.exec_module(mod)
    return mod


# ═══════════════════════════════════════════════════════ 비전 → 굽힘
class BendEstimator:
    """비전 패킷의 관절각 합 [deg] → 굽힘 q (0~1), 속도 qd.  중앙값 5 + 변화율 제한 + 저역 필터, 지연만큼 앞당김."""

    def __init__(self, rx, hand, finger, q_full_deg):
        self.rx, self.hand, self.fk = rx, hand, VIS_FINGER[finger]
        self.q_full = max(1.0, q_full_deg)
        self.buf, self.seq = [], None
        self.qf, self.qd = None, 0.0        # 필터 상태 (프레임 시각 기준)
        self.t_frame = 0.0
        self.q, self.ok, self.t_ok = 0.0, False, 0.0
        self.raw_deg = float("nan")
        self.why = "비전 값 없음"          # 쓸 수 없는 이유 (화면에 보임)

    def total_deg(self):
        """가장 최근 비전 값 (프레임 시각, 관절각 합, 번호). 쓸 수 없으면 None."""
        cur = self.rx.latest if self.rx is not None else None
        if cur is None:
            self.why = "비전 프로그램이 안 켜져 있음 (run_vision.bat)"
            return None
        msg = cur[0]
        t_v = msg.get("t", 0.0)
        if time.time() - t_v > VIS_MAX_AGE:
            self.why = "비전 값이 멈춤 (비전 창 확인)"
            return None
        d = msg.get("hands", {}).get(self.hand, {}).get(self.fk)
        if not d:
            self.why = f"비전에 손 {self.hand} 가 없음 (--hand 확인)"
            return None
        if any(v is None for v in d["rel"]):
            self.why = "관절 각도가 아직 없음 → 비전 앞에서 검지·중지를 한두 번 굽혔다 펴고, 빨간 마커가 보이는지 확인"
            return None
        if any(d.get("est", [1])):
            self.why = "마커가 가려져 추정 중"
            return None
        self.why = ""
        return t_v, float(sum(d["rel"])), msg.get("seq")

    def update(self, now):
        s = self.total_deg()
        if s is not None:
            t_v, deg, seq = s
            if seq != self.seq:
                self.seq = seq
                self.raw_deg = deg
                self.buf.append(deg / self.q_full)
                del self.buf[:-VIS_MEDIAN]
                x = statistics.median(self.buf)
                if self.qf is None:
                    self.qf, self.qd = x, 0.0
                else:
                    dt = min(0.1, max(1e-3, t_v - self.t_frame))
                    x = max(self.qf - VIS_SLEW * dt, min(self.qf + VIS_SLEW * dt, x))
                    a = dt / (dt + 1.0 / (2 * math.pi * VIS_FC))
                    new = self.qf + a * (x - self.qf)
                    self.qd += min(1.0, dt / 0.06) * ((new - self.qf) / dt - self.qd)
                    self.qf = new
                self.t_frame = t_v
            self.t_ok = now
        self.ok = self.qf is not None and (now - self.t_ok) <= VIS_LOST_S
        if self.ok and not (VIS_Q_HARD[0] <= self.qf <= VIS_Q_HARD[1]) and self.q_full > 10:
            self.ok = False                                 # 보정 때 본 범위를 크게 벗어난 값 = 비전이 틀렸을 가능성이 큼
            self.why = f"굽힘 값이 범위를 벗어남 ({self.qf:.2f}) — 마커가 잘못 잡혔는지 비전 화면 확인"
        if self.qf is not None:
            lead = min(0.08, max(0.0, time.time() - self.t_frame + VIS_LATENCY)) if self.ok else 0.0
            self.q = self.qf + self.qd * lead
            if self.q_full > 10:                              # (보정 중에는 q_full = 1 로 각도를 그대로 받으므로 자르지 않음)
                self.q = max(VIS_Q_MIN, min(VIS_Q_MAX, self.q))
        if not self.ok:
            self.qd *= 0.9
        return self.q


# ═══════════════════════════════════════════════════════ 텐던 / 손가락
def interp(xs, ys, x):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            a = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + a * (ys[i] - ys[i - 1])
    return ys[-1]


class Finger:
    """장갑 하나의 손가락 하나: FLEX/EXT 모터 + 길이 지도 + 굽힘 추정."""

    def __init__(self, hw, bank, glove, fid, est, lmap):
        self.key = f"{glove}_{fid}"
        self.flex = hw.MotorChannel(f"{self.key}_FLEX", bank)
        self.ext = hw.MotorChannel(f"{self.key}_EXT", bank)
        self.est, self.map = est, lmap
        self.F = 0.0                    # 스프링-댐퍼 힘 (+ 굽힘 쪽)
        self.tgt = [0.0, 0.0]           # follower 목표 각도 (flex, ext)
        self.stall = {id(self.flex): 0.0, id(self.ext): 0.0}      # 감으려는데 안 도는 시간
        self.taut = {id(self.flex): None, id(self.ext): None}    # 팽팽하다고 본 순간의 오차 (None = 아님)
        self.mode = {id(self.flex): "pay", id(self.ext): "pay"}  # pay = 풀려야 하는 방향, take = 감겨야 하는 방향
        self.vdes = {id(self.flex): 0.0, id(self.ext): 0.0}
        self.leadx = 0.0                                      # --pay-lead: FLEX 풀기 목표를 지도보다 더 내린 양 [deg]
        self.u_take = {id(self.flex): T_TAKE, id(self.ext): T_TAKE}  # (옵션) 감기 힘 (--taut-hold 에서 천천히 낮춤)
        self.sw_t = {id(self.flex): 9.0, id(self.ext): 9.0}          # (옵션) 풀기로 바뀐 뒤 지난 시간
        self.u_last = {id(self.flex): 0.0, id(self.ext): 0.0}        # (옵션) 풀기로 바뀌기 직전의 감기 지령
        self.enc_lock = {id(self.flex): 0.0, id(self.ext): 0.0}      # (옵션) --enc-switch 유지 시간
        self.fa_lim = {id(self.flex): F_HANDOVER, id(self.ext): F_HANDOVER}
        self.pdeg = {id(self.flex): None, id(self.ext): None}
        self.cmd = [0.0, 0.0]
        self.zero = [0.0, 0.0]
        self.mismatch = False
        self.zeroed = False

    def set_zero(self, q=0.0):
        """스풀 0점. q = 지금 손가락 굽힘(비전). 완전히 편 자세가 아니면 지도에서 그만큼 옮겨서 맞춘다.
        2026-11-29 08:13 E4: 굽힘 0.1~0.2 에서 0점이 잡혀 EXT 각도가 지도보다 300~450° 높게 읽혔고, 4 N 에서 '범위 밖(633°)' 정지."""
        self.flex.zero()
        self.ext.zero()
        q = max(0.0, min(ZERO_Q_MAX, q))
        for m, th in ((self.flex, self.map["flex_deg"]), (self.ext, self.map["ext_deg"])):
            d0 = interp(self.map["q"], th, q) - interp(self.map["q"], th, 0.0)
            m.offset -= d0 * m.enc_sign
            m.deg = m._prev = d0
        self.pdeg = {id(self.flex): None, id(self.ext): None}
        self.zeroed = True

    def read(self, dt, now):
        self.flex.read(dt)
        self.ext.read(dt)
        self.est.update(now)

    def follower(self, m, lo, hi, dlo_dq, q, qd, dt, give_way=False):
        """스풀 각도를 손가락 굽힘에 맞는 길이로 따라가게 하는 힘 [N]. +는 감기, −는 풀기.  lo/hi = 그 굽힘에서의 길이 범위."""
        k = id(m)
        v_map = dlo_dq * qd                                   # 손가락이 움직일 때 이 텐던이 가야 하는 속도
        was = self.mode[k]
        self.enc_lock[k] = max(0.0, self.enc_lock[k] - dt)
        if give_way or v_map < -DIR_V:                        # 스프링이 반대쪽 텐던을 당기는 중이면 이쪽은 항상 비켜 줌
            self.mode[k] = "pay"
        elif v_map > DIR_V and self.enc_lock[k] <= 0.0:
            self.mode[k] = "take"
        # (옵션 --enc-switch) 감기 중인데 스풀이 끌려 나감 = 손가락이 반대로 움직이기 시작 → 비전보다 먼저 풀기로
        if CTRL["enc_switch"] and self.mode[k] == "take" and m.vel < -CTRL["enc_switch"]:
            self.mode[k] = "pay"
            self.enc_lock[k] = ENC_LOCK_S
        pay = self.mode[k] == "pay"
        if not pay:
            # 감는 방향: 약한 일정한 힘. 스풀이 거의 안 돌면 팽팽한 것 (기록·확인용 표시)
            tgt = hi
            self.vdes[k] = 0.0
            if abs(m.vel) < 60.0:
                self.stall[k] = min(1.0, self.stall[k] + dt)
            else:
                self.stall[k] = 0.0
            self.taut[k] = (hi - m.deg) if self.stall[k] >= 0.3 else None
            u = T_TAKE * max(0.0, min(1.0, 1.0 - (m.vel - V_TAKE) / V_TAKE))
            if CTRL["taut_hold"]:                             # (옵션) 팽팽하면 T_TAUT 까지 천천히 낮춤, 다시 돌면 바로 T_TAKE
                if self.stall[k] >= STALL_S:
                    self.u_take[k] = max(T_TAUT, self.u_take[k] - TAUT_RATE * dt)
                else:
                    self.u_take[k] = T_TAKE
                u = min(u, self.u_take[k])
            self.u_last[k], self.sw_t[k] = u, 9.0
            return u, tgt
        if was == "take":                                     # 방금 풀기로 바뀜
            self.sw_t[k] = 0.0
        self.sw_t[k] += dt
        u, tgt = self._pay(m, lo, dlo_dq, qd, dt, give_way)
        if CTRL["soft_switch"] > 0 and self.sw_t[k] < CTRL["soft_switch"]:     # (옵션) 감던 힘을 천천히 놓음
            u = max(u, self.u_last[k] * (1.0 - self.sw_t[k] / CTRL["soft_switch"]))
        return u, tgt

    def _pay(self, m, lo, dlo_dq, qd, dt, give_way):
        """풀어 주는 방향의 지령 (follower 의 뒷부분)."""
        k = id(m)
        v_map = dlo_dq * qd
        db = CTRL["fol_db_flex"] if (CTRL["fol_db_flex"] is not None and m is self.flex) else FOL_DB
        # 풀어 주는 방향: 가장 덜 감긴 길이보다 SLACK_DEG 더 풀린 곳을 속도 제어로 따라감
        self.stall[k], self.taut[k] = 0.0, None
        tgt = lo - SLACK_DEG
        if CTRL["pay_lead"] > 0 and m is self.flex:
            if give_way and abs(self.F) >= 2.0 and abs(qd) < PAY_LEAD_QD:      # 폄 쪽으로 당기는데 손가락이 멈춰 있음
                self.leadx = min(PAY_LEAD_MAX, self.leadx + CTRL["pay_lead"] * dt)
            elif not give_way:                                                   # 폄이 끝나면 천천히 되돌림 (늘어진 분은 감기 단계가 감는다)
                self.leadx = max(0.0, self.leadx - 2.0 * CTRL["pay_lead"] * dt)
            tgt -= self.leadx
        if CTRL["ext_passive"] and m is self.ext:             # EXT 는 풀 때 힘을 주지 않는다 (손가락이 끌어냄)
            self.vdes[k] = 0.0
            return 0.0, tgt
        err = tgt - m.deg                                     # + → 더 감아야 함 (장력 지령 +가 각도 +)
        v_ff = v_map
        if abs(err) <= db:                                    # db = FOL_DB (옵션 --fol-db-flex 면 FLEX 만 그 값)
            v_raw = v_ff
        else:
            v_raw = v_ff + max(-V_PAY_LIMIT, min(V_MAX, KV_POS_PAY * (err - math.copysign(db, err))))
        # 2026-11-29 07:40 E1(release): 이미 목표보다 350° 더 풀려 있는데도 손가락 속도 항(v_ff)이 커서 계속 풀었다 →
        # 굽혔다 펼 때마다 FLEX 가 230° 씩 더 풀려 나가 범위 밖(-503°)으로 정지. 목표보다 더 풀려 있으면 더 풀지 않는다.
        # (여기서 되감지는 않는다: 되감는 힘이 스프링 힘과 맞서 두 텐던이 같이 당기게 된다. 늘어진 분은 힘을 넘겨받을 때 감긴다)
        if err > FOL_DB:
            v_raw = 0.0
        else:
            v_raw = max(-V_PAY_LIMIT, min(0.0, v_raw))
        self.vdes[k] += min(1.0, dt / V_SMOOTH) * (v_raw - self.vdes[k])
        v_des = self.vdes[k]
        # (옵션 --pay-assist) 스프링이 반대쪽을 당기는 중이고 아직 너무 풀려 있지 않으면, 멈춰 있어도 마찰만큼 미리 비켜 줌
        assist = -CTRL["pay_assist"] if (CTRL["pay_assist"] > 0 and give_way and err <= FOL_DB) else 0.0
        if abs(v_des) < 30.0 and abs(m.vel) < 40.0:
            return assist, tgt
        u = KV * (v_des - m.vel) + FRIC_FF * math.tanh(v_des / 150.0)
        return max(-T_PAYOUT, min(assist, u)), tgt

    def control(self, F_des, dt, vision_ok):
        """F_des: 원하는 스프링-댐퍼 힘 (+ 굽힘). 모터 목표 장력을 정한다."""
        q, qd = self.est.q, self.est.qd
        self.mismatch = False
        # FLEX 텐던이 팽팽해서 더 못 감는데 지도는 훨씬 더 감겨야 한다고 함 → 손가락이 비전이 말하는 만큼 굽지 않았다.
        # (EXT 는 너무 잘 늘어나서 길이로 판단할 수 없으므로 FLEX 만 본다)
        if self.taut[id(self.flex)] is not None and (interp(self.map["q"], self.map["flex_deg"], q) - self.flex.deg) > CONSIST_DEG:
            self.mismatch = True
        if self.mismatch:
            self.est.why = "비전 굽힘이 텐던 길이와 안 맞음 (비전이 실제보다 더 굽었다고 봄) → 힘 0"
            vision_ok_for_force = False
        else:
            vision_ok_for_force = vision_ok
        if not vision_ok_for_force:
            F_des = 0.0
        lim = F_RATE * dt
        self.F = max(self.F - lim, min(self.F + lim, F_des))
        qs, tf, te = self.map["q"], self.map["flex_deg"], self.map["ext_deg"]
        tfh = self.map.get("flex_hi_deg") or [v + self.map.get("hyst_flex_deg", 150.0) for v in tf]     # 옛 지도: lo + 폭
        teh = self.map.get("ext_hi_deg") or [v + self.map.get("hyst_ext_deg", 150.0) for v in te]
        h = 0.02
        thf, the = interp(qs, tf, q), interp(qs, te, q)
        dff = (interp(qs, tf, q + h) - interp(qs, tf, q - h)) / (2 * h)
        dfe = (interp(qs, te, q + h) - interp(qs, te, q - h)) / (2 * h)
        if vision_ok:
            # 2026-11-29 06:19 기록: 스프링이 한쪽을 당기는 동안 반대쪽 follower 가 '감기'로 0.6~1.4 N 을 내며 맞섰다 → 그때는 비켜 주게
            uf, self.tgt[0] = self.follower(self.flex, thf, interp(qs, tfh, q), dff, q, qd, dt, give_way=self.F < -GIVE_WAY_N)
            ue, self.tgt[1] = self.follower(self.ext, the, interp(qs, teh, q), dfe, q, qd, dt, give_way=self.F > GIVE_WAY_N)
        else:
            uf = ue = 0.0                                   # 비전 없음: follower 정지 (힘 0, 스풀은 그 자리)
        s = min(1.0, abs(self.F) / F_BLEND)
        ag, an = (self.flex, self.ext) if self.F >= 0.0 else (self.ext, self.flex)   # ag = 스프링 힘을 싣는 텐던
        vraw = {}
        for m in (self.flex, self.ext):
            vraw[id(m)] = (m.deg - self.pdeg[id(m)]) / dt if (self.pdeg[id(m)] is not None and dt > 0) else 0.0
            self.pdeg[id(m)] = m.deg
        v = max(ag.vel, vraw[id(ag)])                        # 감기는 속도 (걸러진 값과 방금 값 중 큰 쪽)
        k = id(ag)
        self.fa_lim[id(an)] = F_HANDOVER
        if v < V_AGON:
            self.fa_lim[k] = min(F_MAX, self.fa_lim[k] + F_RATE * dt)
        else:
            self.fa_lim[k] = max(F_HANDOVER, self.fa_lim[k] - 4.0 * F_RATE * dt)
        Fa = min(abs(self.F), self.fa_lim[k]) * max(0.0, min(1.0, 1.0 - (v - V_AGON) / V_AGON_W))
        if self.F >= 0.0:
            cf, ce = Fa + (1.0 - s) * max(0.0, uf), ue
        else:
            cf, ce = uf, Fa + (1.0 - s) * max(0.0, ue)
        self.cmd = [cf, ce]
        self.flex.target_N, self.ext.target_N = cf, ce

    def emit(self, dt):
        self.flex.emit(dt)
        self.ext.emit(dt)

    def kill(self):
        self.F = 0.0
        self.flex.kill()
        self.ext.kill()


# ═══════════════════════════════════════════════════════ 가상 상대
class VirtualPartner:
    """소프트웨어 안의 상대 손가락.  clamp / spring / free / sine"""

    def __init__(self, spec):
        p = spec.split(":")
        self.kind = p[0]
        v = [float(x) for x in p[1:]]
        self.q, self.qd, self.t = 0.0, 0.0, 0.0
        self.k, self.rest, self.b, self.minv, self.fric = 0.0, 0.0, 1.0, 4.0, 0.2
        if self.kind == "clamp":
            self.q = v[0] if v else 0.3
        elif self.kind == "spring":
            self.k = v[0] if v else 5.0
            self.rest = v[1] if len(v) > 1 else 0.0
            self.q = self.rest
            if len(v) > 2:                                    # spring:k:rest:b[:minv]  (b = 상대 손가락의 감쇠, minv = 1/질량)
                self.b = v[2]
            if len(v) > 3:
                self.minv = v[3]
        elif self.kind == "sine":
            self.mid, self.amp, self.freq = (v + [0.4, 0.25, 0.3][len(v):])[:3]
            self.q = self.mid
        elif self.kind != "free":
            raise ValueError(f"--partner {spec}: clamp / spring / free / sine 중 하나")

    def step(self, F_on_partner, dt):
        """F_on_partner: 결합이 상대에게 주는 힘 (+ 굽힘) [N]"""
        self.t += dt
        if self.kind == "clamp":
            goal = getattr(self, "goal", None)                  # (E7) 고정된 상대를 정해진 속도로 goal 까지 옮김. 없으면 그 자리
            if goal is None or abs(goal - self.q) < 1e-6:
                self.qd = 0.0
            else:
                stp = max(-self.rate * dt, min(self.rate * dt, goal - self.q))
                self.q += stp
                self.qd = stp / max(dt, 1e-4)
        elif self.kind == "sine":
            env = min(1.0, self.t / 2.0)
            w = 2 * math.pi * self.freq
            new = self.mid + env * self.amp * math.sin(w * self.t)
            self.qd = (new - self.q) / max(dt, 1e-4)
            self.q = new
        else:
            F = F_on_partner - self.k * (self.q - self.rest) - self.b * self.qd
            if abs(self.qd) < 1e-3 and abs(F) < self.fric:
                self.qd = 0.0
            else:
                F -= math.copysign(self.fric, self.qd if self.qd else F)
                self.qd += self.minv * F * dt
                self.q = max(0.0, min(1.0, self.q + self.qd * dt))
        return self.q, self.qd


# ═══════════════════════════════════════════════════════ 하드웨어 없는 시험용 모델
class SimRig:
    """--sim: 손가락 + 늘어나는 텐던 + 마찰 있는 스풀. 숫자는 2026-11-29 측정값 근처 (탄성 40°/N, 스풀 마찰 0.6 N)."""
    SF, SE, STRETCH, FRIC = 1200.0, -1600.0, 40.0, 0.6

    def __init__(self, finger, human):
        self.f, self.human = finger, human          # human(t) → 사람이 가려는 굽힘 (None = 힘 뺌)
        self.q, self.qd, self.t = 0.0, 0.0, 0.0
        self.th = [0.0, 0.0]

    def tension(self, i):
        """텐던 i 가 손가락에 주는 힘: 스풀이 손가락 길이보다 더 감긴 만큼 / 탄성"""
        need = (self.SF if i == 0 else self.SE) * self.q
        return max(0.0, (self.th[i] - need) / self.STRETCH)

    def step(self, dt):
        self.t += dt
        n = 8
        h = dt / n
        for _ in range(n):
            T = [self.tension(0), self.tension(1)]
            for i, m in enumerate((self.f.flex, self.f.ext)):
                net = m.applied_N - T[i]                      # 스풀: 지령 − 텐던 장력 − 마찰
                v = 0.0 if abs(net) < self.FRIC else (net - math.copysign(self.FRIC, net)) * 2500.0
                self.th[i] += v * h
            F = self.tension(0) - self.tension(1)
            if self.human is not None:
                tgt = self.human(self.t)
                if tgt is not None:
                    F += max(-6.0, min(6.0, 25.0 * (tgt - self.q) - 2.0 * self.qd))
            F -= 1.0 * self.qd
            if abs(self.qd) < 1e-3 and abs(F) < 0.3:
                self.qd = 0.0
            else:
                F -= math.copysign(0.3, self.qd if self.qd else F)
                self.qd += 5.0 * F * h
            self.q = max(0.0, min(1.0, self.q + self.qd * h))
            if self.q in (0.0, 1.0):
                self.qd = 0.0
        for i, m in enumerate((self.f.flex, self.f.ext)):
            m.deg_raw = self.th[i] * getattr(m, "enc_sign", 1)      # 엔코더 방향이 반대로 배선된 모터도 같은 결과가 나오게


class SimVision:
    """--sim: 진짜 굽힘을 50 ms 늦게, 잡음을 섞어 주는 가짜 비전 (VisionReceiver 와 같은 모양)."""

    def __init__(self, rigs, q_full):
        self.rigs, self.q_full, self.latest, self.seq, self.hz = rigs, q_full, None, 0, 30.0
        self.hist = []

    def tick(self):
        import random
        now = time.time()
        self.hist.append((now, {h: r.q for h, r in self.rigs.items()}))
        del self.hist[:-40]
        if self.seq and now - self.latest[1] < 1 / 30:
            return
        old = [qs for (t, qs) in self.hist if t <= now - 0.05]
        if not old:
            return
        self.seq += 1
        hands = {}
        for h, q in old[-1].items():
            tot = (q + random.gauss(0, 0.008)) * self.q_full
            if random.random() < 0.02:
                tot += random.choice((-1, 1)) * 60.0
            if isinstance(h, tuple):                        # 손가락이 여럿일 때: (손, 손가락) 마다 따로
                nj = 2 if h[1] == "T" else 3
                hands.setdefault(h[0], {})[VIS_FINGER[h[1]]] = dict(deg=[tot / nj] * nj, rel=[tot / nj] * nj, est=[0] * nj, curl=None)
            else:
                hands[h] = {fk: dict(deg=[tot / 3] * 3, rel=[tot / 3] * 3, est=[0, 0, 0], curl=None) for fk in VIS_FINGER.values()}
        self.latest = (dict(t=now - 0.02, seq=self.seq, hands=hands), now)


# ═══════════════════════════════════════════════════════ 실행 틀
class Rig:
    """모터·비전을 열고, 제어 루프를 돌리고, 기록한다."""

    def __init__(self, args, units, fingers=None):
        """units: [(glove, hand)] — 실제로 쓰는 장갑과 그 비전 손 이름.
        fingers: 한 번에 다룰 손가락들 (예: ["T", "I", "M"]). 없으면 args.finger 하나 (지금까지의 동작).
        손가락이 여럿이면 rig.fingers 의 이름은 '장갑_손가락' (예: G1_I) 이 된다."""
        self.args, self.sim = args, bool(args.sim)
        apply_ctrl_opts(args)                           # (2026-12-02) 폄 끊김 대책 옵션 (기본 꺼짐)
        self.finger_ids = list(fingers) if fingers else [args.finger]
        self.multi = len(self.finger_ids) > 1
        self.hw = load_hw()
        if self.sim:
            self.hw.DAQ_AVAILABLE = False               # --sim 은 하드웨어를 건드리지 않는다
        # 장력을 내리는 속도를 올리는 속도와 같게 (원래 12 N/s). 한쪽 텐던만 당기는 방식에서는 힘의 방향이 바뀔 때
        # 먼저 당기던 쪽이 빨리 풀려야 두 텐던이 겹쳐 당기지 않는다.
        self.hw.RAMP_DOWN = 400.0                       # 내리는 건 사실상 즉시 (힘 변화율은 F_RATE 가 이미 제한함)
        keys = [f"{g}_{fid}_{t}" for g, _ in units for fid in self.finger_ids for t in ("FLEX", "EXT")]
        self.bank = self.hw.AOBank(self.hw.MOTOR_SPECS, keys)      # 쓰는 모터만 연다 (채널이 적을수록 루프가 빠름)
        self.rx = None
        if not self.sim:
            from vision_link import VisionReceiver
            self.rx = VisionReceiver()
            if not self.rx.ok:
                raise RuntimeError(f"비전 수신 포트를 열 수 없음 ({self.rx.error}) — 모터 UI/다른 실험을 끄세요")
            self.rx.start()
        self.units = units
        self.fingers = {}
        self.estop, self.estop_msg = False, ""
        self.running = True
        self.lock = threading.RLock()
        self.log = None
        self.hz = 0.0
        self.t0 = time.perf_counter()
        self.rigs = {}

    def add_finger(self, glove, hand, lmap, human=None, finger=None):
        fid = finger or self.args.finger
        est = BendEstimator(self.rx, hand, fid, lmap["q_full_deg"])
        f = Finger(self.hw, self.bank, glove, fid, est, lmap)
        self.fingers[f"{glove}_{fid}" if self.multi else glove] = f
        if self.sim:
            self.rigs[(hand, fid) if self.multi else hand] = SimRig(f, human)
            if self.rx is None:
                self.rx = SimVision(self.rigs, 170.0)
            for fg in self.fingers.values():
                fg.est.rx = self.rx
        return f

    def stop(self, msg):
        with self.lock:
            if not self.estop:
                print(f"\n!! 정지: {msg}")
            self.estop, self.estop_msg = True, msg
            for f in self.fingers.values():
                f.kill()
            self.bank.zero()

    def safety(self):
        for g, f in self.fingers.items():
            for m, th, name in ((f.flex, f.map["flex_deg"], "FLEX"), (f.ext, f.map["ext_deg"], "EXT")):
                if abs(m.vel) > OVERSPEED:
                    return f"{g} {name} 스풀 과속 {abs(m.vel):.0f} deg/s"
                span = max(200.0, abs(th[-1] - th[0]))
                # 풀리는 쪽(−)은 스풀이 헛돌아 텐던이 풀려 나가는 것을 막는 한계라 좁게(스팬의 50%) 둔다.
                # 감기는 쪽(+)은 힘 상한과 과속 검사가 이미 막고 있고, EXT 는 2 N 에서 수백 도 늘어나므로 넓게(스팬의 100%) 둔다
                # (2026-11-29 08:40 E3: 2 N 이 걸린 EXT 가 627° 까지 감겨 한계 621° 를 넘어 정지. 손가락은 정상이었음).
                # (2026-12-06) 감기는 쪽 한계는 '당길 때 가장 많이 감긴 길이'(hi 지도)에서 잰다. 반대쪽 0 N 으로 만든 지도는 lo 의 폭이 작아서
                # (중지 EXT −46 → −321°, 폭 275°) lo 만 보면 한계가 229° 였고, 팽팽하게 감긴 EXT 가 233° 에서 정지시켰다 (hi 는 445° 까지 있음).
                top = max(max(th), max(f.map.get("flex_hi_deg" if name == "FLEX" else "ext_hi_deg") or th))
                if f.zeroed and not (min(th) - 0.5 * span <= m.deg <= top + 1.0 * span):     # 0점을 잡은 뒤에만 의미 있음
                    return f"{g} {name} 스풀이 보정 범위를 벗어남 ({m.deg:.0f} deg)"
        return None

    def loop(self, step, log_row=None, header=None, name="run", path=None):
        """step(dt, now) 를 주기적으로 부른다. step 은 모터 목표 장력까지 정한다. 반환 False 면 끝."""
        if log_row is not None:
            if path is None:
                os.makedirs(LOG_DIR, exist_ok=True)
                path = os.path.join(LOG_DIR, time.strftime(f"%Y%m%d_%H%M%S_{name}.csv"))
            fp = open(path, "w", newline="", encoding="utf-8-sig")
            w = csv.writer(fp)
            w.writerow(header)
            print("기록:", path)
        t_last = time.perf_counter()
        n_tick = 0
        try:
            while self.running:
                now = time.perf_counter()
                dt = max(0.0005, min(now - t_last, 0.05))
                t_last = now
                n_tick += 1
                self.hz += 0.05 * (1.0 / dt - self.hz)
                with self.lock:
                    if self.sim:
                        for r in self.rigs.values():
                            r.step(dt)
                        self.rx.tick()
                    for f in self.fingers.values():
                        f.read(dt, now)
                    if n_tick <= 3 and not self.sim:
                        # 첫 틱은 dt 가 거의 0 이라, 직전 실행 뒤 스풀이 조금만 움직여 있어도 속도가 수만 °/s 로 계산된다
                        # (2026-11-29 08:11, 08:13 에 시작하자마자 '과속 41484°/s' 정지). 처음 몇 틱의 속도는 버린다.
                        for f in self.fingers.values():
                            for m in (f.flex, f.ext):
                                m.vel, m._prev = 0.0, m.deg
                    msg = None if self.estop else self.safety()
                    if msg:
                        self.stop(msg)
                    if self.estop:
                        for f in self.fingers.values():
                            f.kill()
                        keep = True
                    else:
                        keep = step(dt, now)
                        for f in self.fingers.values():
                            f.emit(dt)
                    self.bank.flush()
                    if log_row is not None:
                        w.writerow([f"{v:.4f}" if isinstance(v, float) else v for v in log_row(dt, now)])
                if keep is False:
                    self.running = False            # 할 일이 끝남 → 상태 창도 저절로 닫힌다 (보정이 끝났는데 창이 '푸는 중'으로 남아 있던 문제)
                    break
                el = time.perf_counter() - now
                if el < PERIOD:
                    time.sleep(PERIOD - el)
        finally:
            for f in self.fingers.values():
                f.kill()
            try:
                self.bank.zero()
            finally:
                if log_row is not None:
                    fp.close()

    def close(self):
        self.running = False
        for f in self.fingers.values():
            f.flex.close()
            f.ext.close()
        self.bank.close()
        if self.rx is not None and hasattr(self.rx, "stop"):
            self.rx.stop()


def gui(rig, bars, title):
    """작은 상태 창. bars() → [(이름, 값 0~1, 색)], Space/Esc = 정지. 창을 닫으면 끝."""
    import tkinter as tk
    root = tk.Tk()
    root.title(title + "   (Space/Esc = 정지)")
    W, H = 820, 60 + 46 * max(5, len(bars()[0]))
    cv = tk.Canvas(root, width=W, height=H, background="white")
    cv.pack(fill="both", expand=True)
    root.bind("<space>", lambda e: rig.stop("사용자"))
    root.bind("<Escape>", lambda e: rig.stop("사용자"))
    root.bind("<Key>", lambda e: getattr(rig, "on_key", lambda k: None)(e.keysym))     # 실험용 키 입력 (Space/Esc 는 위의 정지가 먼저)
    L, R = 150, W - 70

    def draw():
        cv.delete("all")
        out = bars()
        rows, info = out[0], out[1]
        ref = out[2] if len(out) > 2 else None
        cv.create_text(W / 2, 20, text=info, font=("맑은 고딕", 11, "bold"), fill="#c62828" if rig.estop else "#222")
        if ref is not None:                                 # 따라갈 목표 (검은 선. 기본은 첫 막대, out[3] 이 있으면 그 줄)
            xr = L + (R - L) * max(0.0, min(1.0, ref))
            yr = 60 + 46 * (out[3] if len(out) > 3 else 0)
            cv.create_line(xr, yr - 20, xr, yr + 20, width=5, fill="#111")
        for i, (name, val, col, txt) in enumerate(rows):
            y = 60 + i * 46
            cv.create_text(75, y, text=name, font=("맑은 고딕", 10))
            cv.create_rectangle(L, y - 11, R, y + 11, outline="#ccc", fill="#f3f5f7")
            v = max(0.0, min(1.0, val))
            cv.create_rectangle(L, y - 11, L + (R - L) * v, y + 11, outline="", fill=col)
            cv.create_text(R + 34, y, text=txt, font=("Consolas", 9))
        if not rig.running:
            root.destroy()
            return
        root.after(50, draw)

    def on_close():
        rig.running = False
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", on_close)
    draw()
    root.mainloop()


def run_with_gui(rig, target, bars, title, use_gui):
    th = threading.Thread(target=target, daemon=True)
    th.start()
    if use_gui:
        try:
            gui(rig, bars, title)
        except Exception as e:          # noqa: BLE001
            print(f"(창을 띄울 수 없음: {e})")
    try:
        while th.is_alive():
            th.join(timeout=0.2)
            if not use_gui and rig.estop:
                break
    except KeyboardInterrupt:
        rig.stop("Ctrl+C")
    rig.running = False
    th.join(timeout=2.0)


# ═══════════════════════════════════════════════════════ 길이 지도
def map_path(glove, finger):
    return os.path.join(MAP_DIR, f"{glove}_{finger}.json")


def load_map(glove, finger, sim=False):
    if sim:
        qs = [i / 20 for i in range(21)]
        return dict(q=qs, flex_deg=[SimRig.SF * q for q in qs], ext_deg=[SimRig.SE * q for q in qs], q_full_deg=170.0,
                    hyst_flex_deg=200.0, hyst_ext_deg=300.0)
    p = map_path(glove, finger)
    if not os.path.isfile(p):
        raise FileNotFoundError(f"{p} 없음 → 먼저: python bilateral_sd.py calib --glove {glove} --finger {finger}")
    with open(p, "r", encoding="utf-8") as fp:
        return json.load(fp)


def old_span(glove, finger):
    """기존 텐던 지도(tendon_maps/<장갑>.json)에서 (FLEX 스팬, EXT 스팬) [deg]. 없으면 None. 풀기 한도 계산에만 씀."""
    try:
        with open(os.path.join(HERE, "tendon_maps", f"{glove}.json"), "r", encoding="utf-8") as fp:
            last = json.load(fp)["fingers"][finger]["raw_flexion"][-1]
        return abs(float(last[1])), abs(float(last[2]))
    except Exception:                                    # noqa: BLE001
        return None


PAY_MARGIN = 40.0       # deg  풀기 여유
CAL_PAY_EXT, CAL_PAY_FLEX = 0.0, 0.35       # N  보정 중 반대쪽 풀기 지령. --pay-ext / --pay-flex 로 바꿀 수 있음
# (2026-12-06 밤) 반대쪽 0 N 으로 해 보니: 굽힘은 됨 (EXT 는 손가락이 끌어내 180° 풀림, 굽힘 155°). 폄은 안 됨 — EXT 5.5 N 으로도 FLEX 스풀이
# 80° 밖에 안 끌려 나와 163° → 117° 에서 멈춤. 그래서 EXT 는 0 N 그대로, FLEX 만 아주 약하게(0.15 N) 풀어 준다. 풀리는 양은 비전 굽힘에 묶여 있다.
# 2026-11-30: '튀면서 과하게 풀리던' G1 검지 EXT 는 엔코더 선이 빠져 풀린 양이 0 으로 읽힌 것이었다 (풀기 한도에 닿지 않음).
# 그때 넣은 풀기 속도 제한(500°/s)은 풀기를 150~300°/s 로 묶어 EXT 지도를 좁게 만들었다
# (G2 검지 EXT: 제한 전 -95 → -1082°, 제한 후 248 → -170°. 이 지도로 P1 이 'EXT 보정 범위 벗어남'으로 정지).
# 그래서 기본은 제한 없음. 필요할 때만 --pay-vmax 로 켠다.
CAL_PAY_VMAX = None     # deg/s  (None = 제한 없음) 풀리는 속도가 이 값에 가까워질수록 풀기 지령을 0 으로


def cmd_calib(args):
    """길이 지도 만들기: 모터가 손가락을 천천히 굽혔다 편다 (손은 힘을 뺀다). 그동안 (비전 굽힘, 두 스풀 각도)를 기록.
       굽힘 : FLEX 를 천천히 올림, EXT 는 FLEX 가 감긴 만큼만 풀어 줌
       풀기 : FLEX 를 천천히 0 으로
       폄   : EXT 를 천천히 올림, FLEX 는 굽힐 때 감은 만큼만 풀어 줌
       풀기 : EXT 를 천천히 0 으로          (E0 마찰 시험에서 잘 되던 순서와 같음)
    지도 = 굽힘 구간마다 '가장 덜 감겨 있던' 스풀 각도. 힘이 없는 텐던이 그 길이를 따라가면 손가락을 막지 않는다.
    (2026-11-29: 양쪽을 0.8 N 으로 잡고 사람이 굽히는 방식은 실패 — 손가락이 EXT 를 끌어내지 못해 EXT 가 굽힘과 반대로 기록됨)"""
    rig = Rig(args, [(args.glove, args.hand)])
    flat = dict(q=[0.0, 1.0], flex_deg=[0.0, 1.0], ext_deg=[0.0, -1.0], q_full_deg=1.0)   # 임시 (deg 그대로 받기 위해 q_full=1)
    f = rig.add_finger(args.glove, args.hand, flat, (lambda t: None) if args.sim else None)
    span = (SimRig.SF, abs(SimRig.SE)) if args.sim else old_span(args.glove, args.finger)
    sf, se = span if span else (1000.0, 1400.0)
    ratio = se / max(sf, 1.0)
    travel = sf * args.travel
    st = dict(phase="takeup", t=0.0, T=0.0, rep=0, rows=[], f0=0.0, e0=0.0, sign=1.0, ebase=0.0,
              f_zero=0.0, v_open=0.0, v_max=0.0, open_t=0.0, cap_t=0.0, residual=[], not_open=0, reps_out=[],
              vbuf=collections.deque(maxlen=7), v=0.0, rest_t=0.0, moved=False, lead_x=0.0, e_zero=0.0, vhist=collections.deque(), v_ext0=0.0, f_ext0=0.0, hold=[], holds=[],
              msg="손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)", log=[])
    global CAL_PAY_EXT, CAL_PAY_FLEX, CAL_PAY_VMAX
    if getattr(args, "pay_vmax", None):
        CAL_PAY_VMAX = args.pay_vmax
    if getattr(args, "pay_ext", None) is not None:
        CAL_PAY_EXT = args.pay_ext
    if getattr(args, "pay_flex", None) is not None:
        CAL_PAY_FLEX = args.pay_flex

    def go(phase, msg=None):
        st.update(phase=phase, t=0.0)
        if msg:
            st["msg"] = msg

    def step(dt, now):
        st["t"] += dt
        ph = st["phase"]
        fN = eN = 0.0
        if f.est.ok and (not st["vbuf"] or f.est.raw_deg != st["vbuf"][-1]):   # 비전 값: 최근 '새 표본' 7개의 중앙값 (제어 주기가 비전보다 3~4배 빨라 같은 값이 반복되므로 새 값만 넣는다)
            st["vbuf"].append(f.est.raw_deg)
            st["v"] = statistics.median(st["vbuf"])
        if ph == "takeup":
            fN = eN = min(T_CAL, T_CAL * st["t"] / 1.5)
            if st["t"] > 2.5 and max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0:
                first = st["rep"] == 0
                if first:
                    f.set_zero()
                if first and getattr(args, "ext_first", False):
                    st.update(T=0.0, cap_t=0.0, rest_t=0.0, pre="pull")
                    go("pre_ext", "먼저 펴는 중 (기준 자세 만들기) — 힘 빼고 가만히")
                else:
                    go("relax")
        elif ph == "pre_ext":
            # (2026-12-07, 사용자 제안 --ext-first) 굽히기 전에 EXT 로 끝까지 편 자세를 먼저 만든다: EXT 를 최대 장력까지 올려 --hold 초 버티고,
            # 천천히 0 N 으로 푼 뒤 --rest 초 쉰다. 그 자세의 스풀 위치·비전 각도가 '편 자세' 기준이 된다 (relax 에서 기록). FLEX 는 내내 0 N.
            if st["pre"] == "pull":
                st["T"] = min(args.t_cap_ext, st["T"] + args.rate * dt)
                st["cap_t"] = st["cap_t"] + dt if st["T"] >= args.t_cap_ext else 0.0
                if st["cap_t"] >= args.hold:
                    st["pre"] = "release"
            else:
                st["T"] = max(0.0, st["T"] - args.release * dt)
                st["rest_t"] = st["rest_t"] + dt if st["T"] <= 0.0 else 0.0
                if st["T"] <= 0.0:
                    st["msg"] = f"두 텐던 0 N — {max(0.0, args.rest - st['rest_t']):.0f}초 뒤 굽힘"
                if st["rest_t"] >= args.rest:
                    st.update(T=0.0, cap_t=0.0, rest_t=0.0)
                    go("relax")
            eN = st["T"]
        elif ph == "relax":
            if st["t"] > 0.8:
                if not f.est.ok:
                    st["msg"] = "비전 기다리는 중: " + f.est.why
                    st["t"] = 0.8
                else:
                    st["rep"] += 1
                    if st["rep"] == 1:                        # 첫 회의 편 자세가 기준: FLEX 스풀 위치와 비전 각도
                        st.update(f_zero=f.flex.deg, e_zero=f.ext.deg, v_open=st["v"])   # 편 자세 각도: 최근 새 표본 7개의 중앙값 (한 번 튄 값을 기준으로 삼지 않게)
                    st.update(f0=f.flex.deg, e0=f.ext.deg, T=0.0, v_max=f.est.raw_deg, open_t=0.0, cap_t=0.0, moved=False)
                    go("flex", f"{st['rep']}/{args.reps}: 굽히는 중 — 힘 빼고 가만히")
        elif ph == "flex":
            st["T"] = min(args.t_cap, st["T"] + args.rate * dt)
            wound, unw = abs(f.flex.deg - st["f0"]), abs(f.ext.deg - st["e0"])
            fN = st["T"]
            # 당기는 힘이 커질수록 반대쪽을 조금 더 세게 풀어 준다 (0.2 N 만으로는 스풀 마찰을 못 이겨, 2026-12-06 엄지는 EXT 가
            # 전혀 안 풀려서(−2 → −4°) 모터가 4 N 으로 당겨도 10~30° 밖에 못 굽혔다). 풀리는 양은 아래 조건으로 계속 제한된다.
            # (2026-12-06 저녁) 풀리는 양을 '비전으로 본 굽힘'에 묶는다. FLEX 가 감긴 양에만 묶었더니 (장갑이 늘어나며 FLEX 는 손가락이 움직이기
            # 전에 수백 도 감긴다) EXT 가 손가락보다 먼저 끝까지 풀려 버렸다: 중지는 굽힘 15% 에서 EXT 가 이미 −1460°. 텐던이 늘어진 채
            # 기록되니 '가장 덜 감긴 길이' 지도가 평평해졌다. 팽팽한 EXT 는 굽힘 1° 에 3~7° 움직였으므로 (12/06 기록) 기본 7°/° + 여유 150°.
            lim_e = min(ratio * wound + PAY_MARGIN, args.pay_lead + args.pay_ratio * max(0.0, st["v"] - st["v_open"]))
            if not st["moved"] and st["v"] - st["v_open"] >= args.pay_until:
                st["moved"] = True
            eN = -CAL_PAY_EXT if (CAL_PAY_EXT > 0 and not st["moved"] and unw < lim_e) else 0.0
            # (2026-12-06 밤, 사용자 지시) 기본은 반대쪽 텐던 0 N: 굽히는 동안 EXT 는 지령 없이 손가락이 끌고 가게 둔다. --pay-assist 를 줄 때만 풀기 지령.
            if f.est.ok:
                st["v_max"] = max(st["v_max"], f.est.raw_deg)
                if st["T"] >= args.t_cap:
                    st["hold"].append(f.est.raw_deg)          # 최대 장력에서 버티는 동안의 굽힘 → 이 손가락의 '끝까지 굽힌 각도'
            # (2026-12-06) 굽힘도 '스풀이 얼마나 감겼나'로 끝내지 않는다 (엄지는 텐던만 430° 감기고 손가락은 10° 굽은 채 2.4 N 에서 끝났다).
            # 최대 장력까지 올린 뒤 --hold 초 동안 버틴다 → 실제로 얼마나 굽었는지는 비전 값(v_max)으로 기록.
            # 스풀이 터무니없이 많이 감기면(텐던이 헛도는 경우) 안전하게 끝냄.
            st["cap_t"] = st["cap_t"] + dt if st["T"] >= args.t_cap else 0.0
            if st["cap_t"] >= args.hold or wound >= max(2.0 * travel, 1500.0):
                st["sign"] = 1.0 if f.flex.deg >= st["f0"] else -1.0
                st["T_flex_end"] = st["T"]
                st["v_hold"] = statistics.median(st["hold"]) if len(st["hold"]) >= 10 else st["v_max"]
                if len(st["hold"]) >= 10:
                    st["holds"].append(st["v_hold"])
                st["hold"] = []
                go("flex_release", f"{st['rep']}/{args.reps}: 천천히 푸는 중")
        elif ph == "flex_release":
            st["T"] = max(0.0, st["T"] - args.release * dt)
            fN = st["T"]
            if f.est.ok:
                st["v_max"] = max(st["v_max"], f.est.raw_deg)
            st["rest_t"] = st["rest_t"] + dt if st["T"] <= 0.0 else 0.0   # 두 텐던 모두 0 N 인 채로 --rest 초 쉰다
            if st["T"] <= 0.0:
                st["msg"] = f"{st['rep']}/{args.reps}: 두 텐던 0 N — {max(0.0, args.rest - st['rest_t']):.0f}초 뒤 폄"
            if st["rest_t"] >= args.rest:
                st["vhist"].clear()
                st.update(T=0.0, ebase=f.ext.deg, open_t=0.0, cap_t=0.0, moved=False, lead_x=0.0, v_ext0=st["v"], f_ext0=st["sign"] * (f.flex.deg - st["f_zero"]))
                go("ext", f"{st['rep']}/{args.reps}: 펴는 중 — 힘 빼고 가만히")
        elif ph == "ext":
            # (2026-12-06 고침) 예전에는 'FLEX 스풀이 이번 회 시작 위치 근처로 돌아오면' 끝냈다. FLEX 가 덜 풀린 채 다음 회가 시작되면
            # 그 조건이 처음부터 참이라 1.5 초(0.6 N) 만에 끝났고 (중지 2회차), FLEX 는 회마다 더 감겨 갔다 (엄지 0 → 423 → 936 → 1095°).
            #   · FLEX 는 '첫 회의 편 자세 위치'까지 풀어 준다 (이번 회 시작 위치가 아니라). EXT 가 세게 당길수록 조금 더 세게.
            #   · 끝내는 조건은 비전: 편 자세 근처(이번 회 굽힘 범위의 12% 안)로 0.5 초 돌아왔을 때. 못 돌아오면 최대 장력에서 2 초 더 버틴 뒤.
            st["T"] = min(args.t_cap_ext, st["T"] + args.rate * dt)
            eN = st["T"]
            above = st["sign"] * (f.flex.deg - st["f_zero"])
            # FLEX 도 손가락이 펴진 만큼만 풀어 준다: 폄 시작 때의 (굽힘, FLEX 위치)와 편 자세(0, 0)를 잇는 직선보다 --pay-lead 만큼만 앞서게.
            # (전에는 편 자세 위치까지 한 번에 풀려서, 손가락은 아직 굽어 있는데 FLEX 가 0 까지 풀렸다 → FLEX 지도가 평평)
            left_frac = min(1.0, max(0.0, (st["v"] - st["v_open"]) / max(15.0, st["v_ext0"] - st["v_open"])))
            floor_f = max(-PAY_MARGIN, st["f_ext0"] * left_frac - args.pay_lead - st["lead_x"])
            # (사용자 지시) 계속 풀어 주지 않는다: 처음에만 약하게 풀어 주고, 손가락이 펴지기 시작한 것이 비전으로 확인되면 (--pay-until ° 만큼) 그 뒤로는 0 N.
            # (2026-12-06 밤, 사용자 지시 2) '안 펴질 때만, 펴질 때까지만' 풀어 준다: 최근 0.4 초 동안 손가락이 --pay-until ° 넘게 펴졌으면 움직이는 중 → 0 N.
            # 멈춰 있고(아직 덜 펴졌고) EXT 가 1 N 넘게 당기고 있을 때만 FLEX 를 약하게 푼다. 다시 움직이기 시작하면 바로 0 N.
            st["vhist"].append((st["t"], st["v"]))
            while len(st["vhist"]) > 2 and st["t"] - st["vhist"][0][0] > 0.4:
                st["vhist"].popleft()
            st["moved"] = (st["vhist"][0][1] - st["v"]) >= args.pay_until
            still_bent = (st["v"] - st["v_open"]) > 0.12 * max(20.0, st.get("v_hold", st["v_max"]) - st["v_open"])
            # (2026-12-06 밤 3) 기록을 보니 FLEX 0 N / 0.15 N 으로는 FLEX 스풀이 5~20°/s 로만 기어 나와 손가락이 6°/s 로 펴지다 시간이 끝났다
            # (0.3 N 이상이면 1100°/s 로 헛돈다 = 그 사이에 마찰 문턱). 그래서: 마찰을 이길 만큼(0.35 N) 풀되, FLEX 가 '지금 손가락 굽힘에 맞는 위치'보다
            # --pay-lead (기본 100° ≈ 텐던 7 mm) 넘게 앞서면 즉시 0 N. 손가락이 펴져야만 한도가 따라 내려가므로 한 번에 다 풀리지 않는다.
            # (2026-12-06 밤 4, 엄지) FLEX 를 0 N 으로 놓아도 스풀은 마찰 때문에 그 자리에 남아 텐던이 팽팽한 채다 (엄지: 굽힘 60° 에 스풀 1100°,
            # 그중 300~500° 는 손가락이 움직이지 않고도 풀려야 하는 '늘어난 몫'). 여유 100° 로는 그 몫을 못 풀어 EXT 5 N 까지 손가락이 안 움직였다
            # (그 뒤 reopen 에서 FLEX 가 150° 더 풀리자 EXT 0.8 N 으로 바로 펴졌다). → EXT 가 2 N 넘게 당기는데도 손가락이 멈춰 있으면
            # 멈춰 있는 동안만 여유를 조금씩(--pay-grow °/s) 늘린다. 움직이기 시작하면 늘리지 않는다.
            if still_bent and not st["moved"] and st["T"] >= 2.0:
                st["lead_x"] = min(args.pay_grow_max, st["lead_x"] + args.pay_grow * dt)
            fN = -CAL_PAY_FLEX if (CAL_PAY_FLEX > 0 and still_bent and st["T"] >= 0.5 and above > floor_f) else 0.0
            rom = max(20.0, st.get("v_hold", st["v_max"]) - st["v_open"])
            opened = f.est.ok and (f.est.raw_deg - st["v_open"]) <= 0.12 * rom
            st["open_t"] = st["open_t"] + dt if opened else 0.0
            st["cap_t"] = st["cap_t"] + dt if st["T"] >= args.t_cap_ext else 0.0
            # 최대 장력에서 --hold 초가 지나도 손가락이 아직 펴지고 있으면 끝내지 않는다 (최대 15 초)
            if (st["open_t"] >= 0.5 and st["t"] > 1.5) or (st["cap_t"] >= args.hold and not st["moved"]) or st["cap_t"] >= 15.0:
                st["T_ext_end"] = st["T"]
                go("ext_release", f"{st['rep']}/{args.reps}: 천천히 푸는 중")
        elif ph == "ext_release":
            st["T"] = max(0.0, st["T"] - args.release * dt)
            eN = st["T"]
            st["rest_t"] = st["rest_t"] + dt if st["T"] <= 0.0 else 0.0
            if st["T"] <= 0.0 and not args.no_home:
                # (2026-12-06 밤 5) 0 N 으로 놓아도 두 스풀은 마찰 때문에 그 자리에 남는다: 엄지는 편 자세인데 FLEX +260~490°, EXT +400~530° 로
                # 서로 맞당긴 채 다음 회를 시작했다 (회마다 시작 위치가 달라 '가장 덜 감긴 길이' 지도가 평평해짐).
                # 쉬는 동안 두 스풀을 첫 회의 편 자세 위치로 되돌린다 (그 위치에 닿으면 바로 0 N).
                if st["sign"] * (f.flex.deg - st["f_zero"]) > PAY_MARGIN:
                    fN = -max(CAL_PAY_FLEX, 0.35)
                if f.ext.deg - st["e_zero"] > PAY_MARGIN:
                    eN = -0.35
            if st["T"] <= 0.0:
                st["msg"] = f"{st['rep']}/{args.reps}: 두 텐던 0 N — {max(0.0, args.rest - st['rest_t']):.0f}초 쉼"
            if st["rest_t"] >= args.rest:
                rom = max(20.0, st.get("v_hold", st["v_max"]) - st["v_open"])
                left = (st["v"] - st["v_open"]) if f.est.ok else 0.0          # 최근 7개 중앙값 (한 번 튄 값으로 판단하지 않게)
                st["residual"].append(round(left / rom, 2))
                # 이번 회 결과 (비전 기준): 얼마나 굽었고, 얼마나 펴졌나
                st["reps_out"].append(dict(rep=st["rep"], open_deg=st["v_open"], flexed_deg=st.get("v_hold", st["v_max"]), flex_amount=st.get("v_hold", st["v_max"]) - st["v_open"],
                                           after_ext_deg=st["v"] if f.est.ok else float("nan"), left_deg=left, left_pct=100.0 * left / rom,
                                           T_flex=st.get("T_flex_end", 0.0), T_ext=st.get("T_ext_end", 0.0)))
                if st["rep"] >= args.reps:
                    return False
                if f.est.ok and left > 0.25 * rom:            # 덜 펴진 채로 다음 회를 시작하지 않는다
                    st["open_t"] = 0.0
                    go("reopen", f"손가락이 덜 펴졌습니다 ({left:.0f}° 남음) — 다른 손으로 살짝 펴 주세요")
                else:
                    go("relax", "다음 회 준비")
        elif ph == "reopen":
            # 덜 펴졌을 때: 두 텐던 모두 약하게만 잡고(FLEX 는 편 자세 위치까지 풀어 줌) 손가락이 펴질 때까지 기다린다 (최대 12 초)
            eN = T_CAL
            above = st["sign"] * (f.flex.deg - st["f_zero"])
            fN = -CAL_PAY_FLEX if (CAL_PAY_FLEX > 0 and above > -PAY_MARGIN) else 0.0
            rom = max(20.0, st.get("v_hold", st["v_max"]) - st["v_open"])
            opened = f.est.ok and (f.est.raw_deg - st["v_open"]) <= 0.15 * rom
            st["open_t"] = st["open_t"] + dt if opened else 0.0
            if st["open_t"] >= 0.7 or st["t"] > 12.0:
                if st["open_t"] < 0.7:
                    st["not_open"] += 1
                go("relax", "다음 회 준비")
        if CAL_PAY_VMAX:                                      # (옵션) 풀기 지령을 속도에 따라 줄임
            if fN < 0.0:
                fN *= max(0.0, 1.0 - abs(f.flex.vel) / CAL_PAY_VMAX)
            if eN < 0.0:
                eN *= max(0.0, 1.0 - abs(f.ext.vel) / CAL_PAY_VMAX)
        f.flex.target_N, f.ext.target_N = fN, eN
        if ph in ("flex", "flex_release", "ext", "ext_release") and f.est.ok:
            st["rows"].append((f.est.raw_deg, f.flex.deg, f.ext.deg, ph))
        st["log"].append((round(now - rig.t0, 4), ph, st["rep"], round(st["T"], 3), round(fN, 3), round(eN, 3), round(f.flex.deg, 1), round(f.ext.deg, 1),
                          round(f.flex.vel, 1), round(f.ext.vel, 1), round(f.est.raw_deg, 2) if f.est.raw_deg == f.est.raw_deg else "", int(f.est.ok)))
        return True

    def bars():
        deg = f.est.raw_deg if f.est.raw_deg == f.est.raw_deg else 0.0
        bent = max(0.0, st["v_max"] - st["v_open"]) if st["rep"] else 0.0          # 이번 회에 굽힌 양 (비전)
        left = (deg - st["v_open"]) if st["rep"] else 0.0                           # 지금 편 자세에서 남아 있는 굽힘
        return ([("비전 굽힘 [deg]", deg / 200.0, "#1565c0", f"{deg:.0f}"),
                 ("이번 회 굽힌 양", bent / 200.0, "#6a1b9a", f"+{bent:.0f}°"),
                 ("남은 굽힘", max(0.0, left) / 200.0, "#ef6c00", f"{left:.0f}°"),
                 ("FLEX 스풀", abs(f.flex.deg) / 1500.0, "#2e7d32", f"{f.flex.deg:.0f}"),
                 ("EXT 스풀", abs(f.ext.deg) / 1500.0, "#c62828", f"{f.ext.deg:.0f}"),
                 ("당기는 장력", st["T"] / max(args.t_cap, 1e-6), "#999", f"{st['T']:.1f}N")],
                ("정지: " + rig.estop_msg) if rig.estop else st["msg"] + ("" if f.est.ok else f"   [{f.est.why}]"))

    rig.safety = lambda: (f"{args.glove} 스풀 과속" if max(abs(f.flex.vel), abs(f.ext.vel)) > OVERSPEED else None)
    try:
        run_with_gui(rig, lambda: rig.loop(step), bars, f"길이 지도 만들기 {args.glove}-{args.finger}", not args.no_gui)
    finally:
        rig.close()
    if st["log"] and not args.sim:                            # 보정의 매 틱 기록 (성공·실패와 관계없이 남긴다)
        os.makedirs(LOG_DIR, exist_ok=True)
        lp = os.path.join(LOG_DIR, time.strftime(f"%Y%m%d_%H%M%S_calib_{args.glove}_{args.finger}.csv"))
        with open(lp, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.writer(fp)
            w.writerow(["t", "phase", "rep", "T_pull_N", "flex_cmd_N", "ext_cmd_N", "flex_deg", "ext_deg", "flex_vel", "ext_vel", "vision_deg", "vision_ok"])
            w.writerows(st["log"])
        print("보정 기록:", lp, f"(풀기 한도: EXT 는 FLEX 가 감긴 양 × {ratio:.2f} + {PAY_MARGIN:.0f}°, 풀기 지령 EXT {CAL_PAY_EXT:g} N / FLEX {CAL_PAY_FLEX:g} N)")
    if st["reps_out"]:
        print("\n  비전으로 본 회차별 결과 (각도 = 관절각 합. 최대 굽힘 = 최대 장력에서 버티는 동안의 중앙값, 잠깐 튄 값은 빠짐)")
        print("   회 | 편 자세 | 최대 굽힘 | 굽힌 양 (FLEX 최대) | 폄 뒤 | 남은 굽힘        (EXT 최대)")
        for r_ in st["reps_out"]:
            print(f"   {r_['rep']:2d} | {r_['open_deg']:6.0f}° | {r_['flexed_deg']:7.0f}° | {r_['flex_amount']:5.0f}°  ({r_['T_flex']:.1f} N)     | {r_['after_ext_deg']:4.0f}° |"
                  f" {r_['left_deg']:4.0f}° = {r_['left_pct']:4.0f}%   ({r_['T_ext']:.1f} N)")
    if st["residual"]:
        print("" if max(st["residual"]) <= 0.25 else "  ※ 남은 굽힘이 25% 넘는 회가 있음: EXT 로 다 펴지지 않았다 (FLEX 텐던이 덜 풀렸거나 EXT 힘이 부족 → --t-cap-ext, --hold 를 키워 볼 것)")
    if st["not_open"]:
        print(f"  ※ 손가락이 펴지지 않은 채 다음 회로 넘어간 횟수 {st['not_open']} — 그 회의 기록은 믿기 어렵다. 다시 보정할 것.")
    rows = st["rows"]
    if rig.estop or len(rows) < 300:
        print(f"보정 실패: 기록 {len(rows)}개" + (f", 정지: {rig.estop_msg}" if rig.estop else f" ({f.est.why or '비전 확인'})"))
        return
    out = build_map(rows, args, statistics.median(st["holds"]) if st["holds"] else None)
    if out is None:
        return
    if not args.sim:
        os.makedirs(MAP_DIR, exist_ok=True)
        with open(map_path(args.glove, args.finger), "w", encoding="utf-8") as fp:
            json.dump(out, fp, indent=1, ensure_ascii=False)
        print("길이 지도 저장:", map_path(args.glove, args.finger))
    print(f"  굽힘 범위 {out['q_zero_deg']:.0f}~{out['q_zero_deg'] + out['q_full_deg']:.0f}° (q 0~1),  "
          f"FLEX {out['flex_deg'][0]:.0f} → {out['flex_deg'][-1]:.0f}°,  EXT {out['ext_deg'][0]:.0f} → {out['ext_deg'][-1]:.0f}°,  표본 {len(rows)}")
    print("  굽힘/폄 사이 차이(같은 굽힘에서 스풀 각도 폭, 중앙값): FLEX %.0f°, EXT %.0f°" % (out["hyst_flex_deg"], out["hyst_ext_deg"]))
    fs_, es_ = out["flex_deg"][-1] - out["flex_deg"][0], out["ext_deg"][0] - out["ext_deg"][-1]
    if es_ < 0.9 * fs_ and CAL_PAY_EXT > 0:            # 풀기 지령으로 EXT 를 풀 때만 의미가 있는 경고
        print(f"  ※ 주의: EXT 가 풀린 폭({es_:.0f}°)이 FLEX 가 감긴 폭({fs_:.0f}°)보다 작다. 이 지도로는 굽힐 때 EXT 가 손가락을 막거나 "
              "'보정 범위 벗어남' 정지가 날 수 있다. EXT 텐던이 스풀에 엉키지 않았는지 보고 다시 보정.")
    ends = [r[1] for r in st["log"] if r[1] == "ext_release"]
    last_open = [r[10] for r in st["log"] if r[1] == "ext_release" and r[10] != ""]
    if last_open and min(last_open[-50:]) - out["q_zero_deg"] > 0.25 * out["q_full_deg"]:
        print(f"  ※ 주의: 마지막 회에 EXT 로 당겨도 손가락이 다 펴지지 않았다 (굽힘 {min(last_open[-50:]):.0f}°). 장갑 착용, FLEX 텐던 걸림을 확인.")


def build_map(rows, args, full_deg=None):
    """rows: (비전 각도 합, FLEX deg, EXT deg, 단계). 굽힘 구간별로 '가장 덜 감긴 쪽'(낮은 10%) 각도를 지도로.
    full_deg: 최대 장력에서 버티는 동안의 굽힘(회차 중앙값). 주어지면 이것을 q = 1 로 쓴다.
      (2026-12-06: 주먹을 다 쥐면 비전이 몇 초씩 큰 값으로 튄다 — 중지 150° → 240~314°, 엄지 78° → 150°. 양 끝 3% 만 버려서는
       그 값이 q = 1 이 되어, 실제로 끝까지 굽혀도 q 가 0.5 밖에 안 됐다.)"""
    degs = sorted(r[0] for r in rows)
    lo, hi = degs[int(0.03 * len(degs))], degs[int(0.97 * len(degs))]      # 양 끝 3% 는 버림 (비전이 튄 값)
    if full_deg is not None and full_deg - lo >= 40 and full_deg < hi:
        hi = full_deg
        rows = [r for r in rows if r[0] <= lo + 1.12 * (hi - lo)]           # 그보다 훨씬 큰 값은 튄 것 → 지도에서 뺌
    if hi - lo < 40:
        print(f"보정 실패: 굽힘 범위가 너무 작음 ({lo:.0f}~{hi:.0f} deg). 비전 각도가 제대로 나오는지, 손가락이 실제로 굽었는지 확인.")
        return None
    qs = [i / 20 for i in range(21)]
    fl, ex, hf, he, flh, exh = [], [], [], [], [], []
    for q in qs:
        sel = [r for r in rows if abs((r[0] - lo) / (hi - lo) - q) <= 0.04]
        if len(sel) >= 8:
            a, b = sorted(r[1] for r in sel), sorted(r[2] for r in sel)
            fl.append(a[int(0.1 * len(a))])
            ex.append(b[int(0.1 * len(b))])
            flh.append(a[int(0.9 * len(a))])
            exh.append(b[int(0.9 * len(b))])
            hf.append(a[int(0.9 * len(a))] - a[int(0.1 * len(a))])
            he.append(b[int(0.9 * len(b))] - b[int(0.1 * len(b))])
        else:
            fl.append(None)
            ex.append(None)
            flh.append(None)
            exh.append(None)
    for arr in (flh, exh):                          # 위쪽(가장 많이 감긴) 길이: 빈 구간만 채움
        known = [(i, v) for i, v in enumerate(arr) if v is not None]
        for i in range(len(arr)):
            if arr[i] is None and len(known) >= 2:
                arr[i] = interp([k for k, _ in known], [v for _, v in known], i)
    for arr, up in ((fl, True), (ex, False)):      # 빈 구간은 이웃으로 채우고, 한 방향으로만 변하게 (FLEX 는 굽힐수록 감김, EXT 는 풀림)
        known = [(i, v) for i, v in enumerate(arr) if v is not None]
        if len(known) < 6:
            print("보정 실패: 굽힘 구간이 거의 비어 있음 (비전이 자주 끊겼거나 손가락이 거의 안 움직임)")
            return None
        for i in range(len(arr)):
            if arr[i] is None:
                arr[i] = interp([k for k, _ in known], [v for _, v in known], i)
        if up:
            for i in range(len(arr) - 2, -1, -1):
                arr[i] = min(arr[i], arr[i + 1])
        else:
            for i in range(1, len(arr)):
                arr[i] = min(arr[i], arr[i - 1])
    if fl[-1] - fl[0] < 100 or ex[0] - ex[-1] < 20:    # (EXT 는 0 N 으로 끌려 나오므로 조금만 움직인다: 엄지 55°, 검지·중지 300°)
        print(f"보정 실패: 스풀 움직임이 이상함 (FLEX {fl[0]:.0f} → {fl[-1]:.0f}°: 굽힐수록 커져야 함,  EXT {ex[0]:.0f} → {ex[-1]:.0f}°: 굽힐수록 작아져야 함).\n"
              "  EXT 가 안 풀렸다면 굽히는 동안 EXT 텐던이 걸렸거나 풀기 지령이 약한 것.")
        return None
    return dict(glove=args.glove, finger=args.finger, hand=args.hand, date=time.strftime("%Y-%m-%d %H:%M:%S"),
                q=qs, flex_deg=[round(v, 1) for v in fl], ext_deg=[round(v, 1) for v in ex],
                flex_hi_deg=[round(max(v, w), 1) for v, w in zip(flh, fl)] if all(v is not None for v in flh) else None,
                ext_hi_deg=[round(max(v, w), 1) for v, w in zip(exh, ex)] if all(v is not None for v in exh) else None,
                q_zero_deg=round(lo, 1), q_full_deg=round(hi - lo, 1), samples=len(rows),
                hyst_flex_deg=round(statistics.median(hf), 1) if hf else 0.0, hyst_ext_deg=round(statistics.median(he), 1) if he else 0.0,
                method="motor sweep, lower 10% envelope",
                note="q = (비전 관절각 합 − q_zero_deg) / q_full_deg.  flex_deg/ext_deg = 그 굽힘에서 스풀이 가장 덜 감겨 있던 각도 "
                     "(힘이 없는 텐던이 따라가는 길이)")


# ═══════════════════════════════════════════════════════ 실행
class SpringRun:
    """스프링-댐퍼 실행 한 번 (장갑 1개 + 가상 상대, 또는 장갑 2개). cmd_run 과 검증 실험(sd_validate.py)이 같이 쓴다.
    실험 스레드는 set_gains / set_partner / spring(on) / label / target 을 바꾸고 wait() 로 기다린다."""

    def __init__(self, args, log_path=None, name="run"):
        self.args = args
        self.pair = getattr(args, "pair", None) is not None
        units = [tuple(x.split(":")) for x in args.pair] if self.pair else [(args.glove, args.hand)]
        self.rig = Rig(args, units)
        global F_MAX
        F_MAX = args.f_max
        humans = [None, None]
        if args.sim:                                   # 가상 사람: 처음 6 s 는 편 채로, 그 뒤 0.25 Hz 로 0.1~0.7
            humans = [(lambda t: 0.0 if t < 6 else 0.4 + 0.3 * math.sin(2 * math.pi * 0.25 * (t - 6) - math.pi / 2)), (lambda t: None)]
        for i, (g, h) in enumerate(units):
            f = self.rig.add_finger(g, h, load_map(g, args.finger, args.sim), humans[i])
            z, orig = f.map.get("q_zero_deg", 0.0), f.est.total_deg      # 굽힘 0점: 지도 만들 때의 편 자세 각도를 뺀다

            def shifted(orig=orig, z=z):
                v = orig()
                return None if v is None else (v[0], v[1] - z, v[2])
            f.est.total_deg = shifted
        self.names = list(self.rig.fingers)
        self.K = {g: args.K for g in self.names}
        self.B = {g: args.B for g in self.names}
        if self.pair:
            for g, k, b in zip(self.names, (args.K1, args.K2), (args.B1, args.B2)):
                self.K[g] = args.K if k is None else k
                self.B[g] = args.B if b is None else b
        self.partner = None if self.pair else VirtualPartner(args.partner)
        self.partner_gain = None            # None = 상대도 같은 힘(반대 방향)을 받음. 숫자 = 상대가 받는 힘의 K (단방향 시험용)
        self.spring_on = True
        self.level = 0.0                    # 스프링 세기 0~1 (2 s 에 걸쳐 켜고 0.5 s 에 걸쳐 끔)
        self.phase, self.t = "takeup", 0.0
        self.labels = dict(trial="", cond="", event="")
        self.msg = ""                       # 실험 안내 (창 맨 위)
        self.target = None                  # callable(t) → 사람이 따라갈 목표 굽힘 (창에 표시, 기록의 ref)
        self.target_t0 = 0.0
        self.target_row = 0                 # 목표선을 그릴 막대 (두 사람일 때: 따라갈 사람의 줄)
        self.ref = float("nan")
        self.flag = 0
        self.monitors = []                  # fn(self, dt)  (run 단계에서만)
        self.duration = getattr(args, "duration", 0.0)
        self.log_path, self.name = log_path, name
        self.thread = None

    # ── 실험 스레드가 쓰는 것 ──
    def set_gains(self, K=None, B=None):
        with self.rig.lock:
            for g in self.names:
                if K is not None:
                    self.K[g] = K
                if B is not None:
                    self.B[g] = B

    def set_partner(self, spec, keep_q=False):
        with self.rig.lock:
            old = self.partner
            self.partner = VirtualPartner(spec)
            if keep_q and old is not None and self.partner.kind in ("spring", "free"):
                self.partner.q = old.q

    def spring(self, on):
        self.spring_on = bool(on)

    def label(self, **kw):
        self.labels.update(kw)

    def event(self, name):
        self.labels["event"] = name

    def set_target(self, func):
        with self.rig.lock:
            self.target, self.target_t0 = func, self.rig_time()

    def rig_time(self):
        return time.perf_counter() - self.rig.t0

    def wait(self, seconds):
        """seconds 만큼 기다림. 정지(비상정지/창 닫힘)면 False."""
        t_end = time.perf_counter() + seconds
        while time.perf_counter() < t_end:
            if self.rig.estop or not self.rig.running:
                return False
            time.sleep(0.02)
        return True

    def wait_ready(self, timeout=60.0):
        """0점과 '힘 없이 따라가기'가 끝나 스프링을 켤 수 있을 때까지."""
        t0 = time.perf_counter()
        while self.phase != "run":
            if self.rig.estop or not self.rig.running or time.perf_counter() - t0 > timeout:
                return False
            time.sleep(0.05)
        return True

    # ── 제어 루프 ──
    def step(self, dt, now):
        self.t += dt
        fs = [self.rig.fingers[g] for g in self.names]
        self.ref = self.target(self.rig_time() - self.target_t0) if self.target is not None else float("nan")
        if self.phase == "takeup":                 # 시작: 늘어짐을 감고 스풀 0점 (손가락을 편 자세)
            T = min(T_CAL, T_CAL * self.t / 1.5)
            for f in fs:
                f.flex.target_N = f.ext.target_N = T
            still = self.t > 2.5 and all(max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0 for f in fs)
            self.zero_wait = ""
            if still and not all(f.est.ok and f.est.q <= ZERO_Q_MAX for f in fs):
                bad = [f for f in fs if not (f.est.ok and f.est.q <= ZERO_Q_MAX)][0]
                self.zero_wait = ("비전 대기 중" if not bad.est.ok else f"손가락을 더 펴세요 (굽힘 {bad.est.q:.2f}, {ZERO_Q_MAX:.2f} 아래여야 0점을 잡음)")
            elif still:
                for f in fs:
                    f.set_zero(f.est.q)
                self.phase, self.t = "settle", 0.0
            return True
        if self.phase == "settle":                 # follower 만. 비전이 1.5 s 연속으로 좋아야 다음으로
            for f in fs:
                f.control(0.0, dt, f.est.ok)
            if not all(f.est.ok for f in fs):
                self.t = 0.0
            if self.t > 1.5:
                self.phase, self.t = "run", 0.0
            return True
        self.level = min(1.0, self.level + dt / 2.0) if self.spring_on else max(0.0, self.level - dt / 0.5)
        vis = all(f.est.ok for f in fs)
        self.couple(fs, dt, vis)
        for m in list(self.monitors):
            m(self, dt)
        if self.duration and self.t >= self.duration:
            return False
        return True

    def couple(self, fs, dt, vis):
        """스프링-댐퍼 힘을 계산해 각 손가락의 제어에 넘긴다 (장갑 2개 또는 장갑 1개 + 가상 상대)."""
        if self.pair:
            f1, f2 = fs
            for f, o, g in ((f1, f2, self.names[0]), (f2, f1, self.names[1])):
                d = o.est.q - f.est.q
                d -= max(-DEADBAND, min(DEADBAND, d))
                F = self.level * (self.K[g] * d + self.B[g] * (o.est.qd - f.est.qd))
                f.control(max(-F_MAX, min(F_MAX, F)), dt, vis)
        else:
            f, g, pt = fs[0], self.names[0], self.partner
            d = pt.q - f.est.q
            d -= max(-DEADBAND, min(DEADBAND, d))
            F = self.level * (self.K[g] * d + self.B[g] * (pt.qd - f.est.qd))
            f.control(max(-F_MAX, min(F_MAX, F)), dt, vis)
            if self.partner_gain is None:
                Fp = -f.F                                        # 상대는 반대 방향의 같은 힘을 받는다
            else:
                Fp = self.level * max(-F_MAX, min(F_MAX, self.partner_gain * (f.est.q - pt.q)))
            pt.step(Fp if vis and not f.mismatch else 0.0, dt)

    def header(self):
        h = ["t", "unix_time_s", "dt", "phase", "estop", "trial", "cond", "event", "ref", "flag", "level", "partner_kind", "partner_q", "partner_qd"]
        for g in self.names:
            h += [f"{g}_{v}" for v in ("q", "qd", "vision_ok", "vision_deg", "F", "K", "B", "flex_cmd_N", "ext_cmd_N", "flex_N", "ext_N",
                                       "flex_deg", "ext_deg", "flex_tgt_deg", "ext_tgt_deg", "flex_vel", "ext_vel",
                                       "flex_taut", "ext_taut", "mismatch", "flex_mode", "ext_mode")]
        if self.args.sim:
            h += [f"{g}_true_q" for g in self.names] + [f"{g}_true_{t}_N" for g in self.names for t in ("flex", "ext")]
        return h

    def log_row(self, dt, now):
        pt, lab = self.partner, self.labels
        ev = lab["event"]
        lab["event"] = ""
        row = [now - self.rig.t0, time.time(), dt, self.phase, int(self.rig.estop), lab["trial"], lab["cond"], ev, self.ref, self.flag,
               self.level, pt.kind if pt else "real", pt.q if pt else float("nan"), pt.qd if pt else float("nan")]
        for g in self.names:
            f = self.rig.fingers[g]
            row += [f.est.q, f.est.qd, int(f.est.ok), f.est.raw_deg, f.F, self.K[g], self.B[g], f.cmd[0], f.cmd[1], f.flex.applied_N, f.ext.applied_N,
                    f.flex.deg, f.ext.deg, f.tgt[0], f.tgt[1], f.flex.vel, f.ext.vel,
                    int(f.taut[id(f.flex)] is not None), int(f.taut[id(f.ext)] is not None), int(f.mismatch),
                    f.mode[id(f.flex)], f.mode[id(f.ext)]]
        if self.args.sim:
            hands = [h for _, h in self.rig.units]
            row += [self.rig.rigs[h].q for h in hands] + [self.rig.rigs[h].tension(i) for h in hands for i in (0, 1)]
        return row

    def bars(self):
        rig, rows = self.rig, []
        for g in self.names:
            f = rig.fingers[g]
            rows.append((f"{g} 굽힘", f.est.q, "#1565c0", f"{f.est.q:.2f}" + ("" if f.est.ok else " !")))
        if self.partner:
            rows.append((f"상대({self.partner.kind})", self.partner.q, "#c62828", f"{self.partner.q:.2f}"))
        for g in (self.names if self.pair else self.names[:1]):
            f = rig.fingers[g]
            rows.append((f"{g} 힘" if self.pair else "스프링 힘", abs(f.F) / max(F_MAX, 1e-6), "#2e7d32" if f.F >= 0 else "#ef6c00",
                         f"{f.F:+.1f}N {'굽힘쪽' if f.F > 0 else ('폄쪽' if f.F < 0 else '')}"))
        g0 = self.names[0]
        if rig.estop:
            info = "정지: " + rig.estop_msg
        elif self.phase == "takeup":
            info = getattr(self, "zero_wait", "") or "손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)"
        elif self.phase == "settle":
            info = "힘 없이 따라가는 중 — 손가락을 조금 움직여 보세요"
        else:
            info = self.msg or f"스프링-댐퍼 {'켜짐' if self.spring_on else '꺼짐'}  K {self.K[g0]:g} N  B {self.B[g0]:g} N·s   {rig.hz:.0f} Hz"
        bad = [rig.fingers[g].est.why for g in self.names if not rig.fingers[g].est.ok]
        if bad:
            info += f"   [비전 없음 → 힘 0: {bad[0]}]"
        return rows, info, (self.ref if self.ref == self.ref else None), self.target_row

    def start(self):
        self.thread = threading.Thread(target=lambda: self.rig.loop(self.step, self.log_row, self.header(), self.name, self.log_path), daemon=True)
        self.thread.start()

    def close(self):
        self.rig.running = False
        if self.thread is not None:
            self.thread.join(timeout=3.0)
        self.rig.close()


def cmd_run(args):
    run = SpringRun(args, name="pair" if args.pair else f"virtual_{args.partner.split(':')[0]}")
    try:
        run_with_gui(run.rig, lambda: run.rig.loop(run.step, run.log_row, run.header(), run.name), run.bars,
                     "양방향 스프링-댐퍼", not args.no_gui)
    finally:
        run.rig.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("--glove", default="G2", choices=("G1", "G2"))
        p.add_argument("--finger", default="I", choices=("I", "M", "T"))
        p.add_argument("--hand", default="H1", help="이 장갑을 낀 손의 비전 이름 (한 손이면 H1)")
        p.add_argument("--sim", action="store_true", help="하드웨어 없이 가상 손가락으로")
        p.add_argument("--no-gui", action="store_true")
    c = sub.add_parser("calib", help="길이 지도 만들기")
    common(c)
    c.add_argument("--reps", type=int, default=3, help="굽혔다 펴는 횟수")
    c.add_argument("--rate", type=float, default=0.4, help="장력을 올리는 속도 [N/s]")
    c.add_argument("--t-cap", type=float, default=5.5, help="굽힘(FLEX) 최대 장력 [N] (2026-12-06: 4.5 → 5.5)")
    c.add_argument("--t-cap-ext", type=float, default=5.5, help="폄(EXT) 최대 장력 [N] (2026-12-06: 4.0 → 5.5)")
    c.add_argument("--pay-ratio", type=float, default=7.0, help="굽힐 때 EXT 를 풀어 주는 한도 [스풀 °/굽힘 °] (비전으로 본 굽힘에 비례)")
    c.add_argument("--pay-lead", type=float, default=100.0, help="풀어 주는 쪽이 손가락보다 앞서도 되는 양 [스풀 °]")
    c.add_argument("--rest", type=float, default=5.0, help="당기던 텐던을 0 N 으로 푼 뒤, 반대쪽을 당기기 전에 쉬는 시간 [s]")
    c.add_argument("--release", type=float, default=1.5, help="당기던 텐던을 0 N 으로 푸는 속도 [N/s]")
    c.add_argument("--pay-until", type=float, default=2.0, help="펴는 동안: 최근 0.4 초에 손가락이 이만큼 [°] 넘게 펴졌으면 '움직이는 중'으로 보고 FLEX 풀기를 끈다 (멈추면 다시 약하게 풂)")
    c.add_argument("--pay-grow", type=float, default=150.0, help="펴는 동안 손가락이 멈춰 있으면 FLEX 풀기 여유를 늘리는 속도 [스풀 °/s]")
    c.add_argument("--pay-grow-max", type=float, default=700.0, help="그렇게 늘리는 여유의 최대 [스풀 °]")
    c.add_argument("--ext-first", action="store_true", help="굽히기 전에 EXT 로 먼저 끝까지 펴고(최대 장력 --hold 초) 0 N 으로 푼 뒤 --rest 초 쉬고 시작. 그 자세가 '편 자세' 기준")
    c.add_argument("--no-home", action="store_true", help="폄 뒤 쉬는 동안 두 스풀을 첫 회의 편 자세 위치로 되돌리지 않음")
    c.add_argument("--hold", type=float, default=3.0, help="최대 장력에서 버티는 시간 [s]. 굽힘은 항상, 폄은 비전으로 다 펴진 것이 확인되면 그 전에 끝남")
    c.add_argument("--pay-vmax", type=float, default=None, help="보정 중 풀기 속도 제한 [deg/s] (기본 없음)")
    c.add_argument("--pay-ext", type=float, default=None, help="굽히는 동안 EXT 풀기 지령 [N] (기본 0 = 풀기 지령 없음)")
    c.add_argument("--pay-flex", type=float, default=None, help="펴는 동안 FLEX 풀기 지령 [N] (기본 0.35). 안 펴지면 조금씩 올리고, 텐던이 늘어지면 줄인다")
    c.add_argument("--travel", type=float, default=0.8, help="FLEX 스풀이 기존 텐던 지도 스팬의 이 비율만큼 감기면 굽힘 끝")
    c.set_defaults(fn=cmd_calib)
    r = sub.add_parser("run", help="스프링-댐퍼 실행")
    common(r)
    add_ctrl_opts(r)
    r.add_argument("--partner", default="clamp:0.3", help="가상 상대: clamp:<굽힘> | spring:<강성>:<쉬는 자세> | sine:<가운데>:<진폭>:<Hz> | free")
    r.add_argument("--pair", nargs=2, default=None, metavar="GLOVE:HAND", help="실제 두 사람: 예) --pair G1:H1 G2:H2")
    r.add_argument("--K", type=float, default=8.0, help="스프링 [N / 굽힘 1.0]")
    r.add_argument("--B", type=float, default=0.4, help="댐퍼 [N·s / 굽힘 1.0]")
    r.add_argument("--K1", type=float, default=None, help="(--pair) 첫 장갑이 받는 힘의 K (없으면 --K)")
    r.add_argument("--B1", type=float, default=None)
    r.add_argument("--K2", type=float, default=None, help="(--pair) 둘째 장갑이 받는 힘의 K")
    r.add_argument("--B2", type=float, default=None)
    r.add_argument("--f-max", type=float, default=F_MAX, help="스프링-댐퍼 힘 상한 [N]")
    r.add_argument("--duration", type=float, default=0.0, help="이 시간(초) 뒤 자동 종료. 0 = 창을 닫을 때까지")
    r.set_defaults(fn=cmd_run)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
