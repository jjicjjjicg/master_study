"""
core.py — 1213 통합 프로그램의 제어 부분 (화면 없음).  화면은 glove_app.py.

하는 일 (mode)
  jog      ① 동작 확인: 지도 없이 FLEX / EXT 를 정해진 힘까지 천천히 당겨 본다 (손으로 누르는 동안 / 자동 점검)
  calib    ② 캘리브레이션: 길이 지도(늘어짐 보상용, 손가락마다 하나) + 그 기록에서 '손가락이 움직이기 시작하는 장력'(데드존)을 같이 뽑는다
  dz       ② 데드존만 다시 재기 (1203 의 f2_ramp 와 같은 방법: 0.5 N/s 로 올리며 굽힘이 범위의 5 % 넘게 변하는 장력)
  zero→pre→free
           ③ 확인: 자유 움직임 (연결 없음). 스풀이 지도를 얼마나 따라가는지 (오차 = 지도 각도 − 실제 각도, RMSE)
           ④ 양방향: 같은 자유 움직임 위에 스프링-댐퍼 힘을 더한다
                두 장갑 :  F_환자 = K (q_치료사 − q_환자) + B (q̇_치료사 − q̇_환자),   F_치료사 = −(같은 식)
                가상 상대:  F = K (q_목표 − q) + B (q̇_목표 − q̇)
                데드존 보상(켰을 때): 당기는 텐던에  비율 × tanh(|F| / 0.4) × w × T_dz  를 더한다 (w: 손가락이 F 반대로 움직이는 중이면 0)
  release  정지할 때 걸려 있던 힘을 3 N/s 로 내린다 (한 번에 0 으로 놓으면 늘어났던 텐던이 스풀을 되감아 과속 정지가 났었다: 12/08 11:26)

지도는 하나 (2026-12-13 사용자 지시: 굽힘용/폄용/자유 지도로 나누지 않는다)  → 아래 one_map()
  텐던마다 곡선 하나: F[q] = FLEX 스풀 각도, E[q] = EXT 스풀 각도 (q = 굽힘 0~1). 굽힐 때도 펼 때도 같은 곡선을 위치제어로 따라간다 (힘은 데드존보다 작게).
  캘리브레이션에서는 '세게 당기지 않은 쪽 텐던'의 기록으로 만든다 (FLEX = 펴는 동안, EXT = 굽히는 동안).
    세게 당긴 쪽의 기록은 텐던·장갑이 늘어난 몫이 들어 있어 약한 힘으로는 그 위치까지 감을 수 없다 → 지도에 쓰지 않는다.
  '지도 다듬기'(직접 굽혔다 펴는 동안 약한 힘으로 거둠)를 하면 같은 지도를 그 기록으로 바꾼다. EXT 는 굽힐 때/펼 때 기록의 가운데.

그대로 불러 쓰는 것 (고치지 않음)
  1207 비전모터통합v2/glove_v2.py : 손가락 하나의 자유 움직임 제어(Unit), 지도 만들기(build_map, learn_free), 설정 기본값
  1129 비전모터통합/bilateral_sd.py, motor_glove_cal.py, vision_link.py : 모터·엔코더 입출력, 비전 수신, 가상 손가락

상태: 2026-12-13 작성. 가상 손가락(--sim)과, 실제 카메라의 '비전만 확인'(--no-motor)에서만 돌려 봤다. 실제 모터에서는 아직 돌려 보지 않았다.
"""
import argparse
import collections
import csv
import json
import math
import os
import re
import shutil
import statistics
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OLD = os.path.join(ROOT, "1129 비전모터통합")
V2 = os.path.join(ROOT, "1207 비전모터통합v2")
for _p in (OLD, V2):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import bilateral_sd as sd          # noqa: E402
import glove_v2 as g2              # noqa: E402
from vision_link import JOINTS, send_command     # noqa: E402

NAMES = g2.NAMES                   # {"T": "엄지", "I": "검지", "M": "중지"}
QS = g2.QS
NAN = float("nan")
MAP_FALLBACK = os.path.join(V2, "maps")          # 이 폴더에 지도가 없으면 12/07 지도를 읽기만 한다 (저장은 늘 이 폴더에)

# 손가락이 움직이기 시작하는 장력 [N] (FLEX, EXT) 의 기본값. 2026-12-08 장갑 G2 에서 잰 값 (검지 3회 평균, 중지 1회, 엄지는 2.7~5.0 으로 흩어짐).
# 사람·착용 상태마다 다르므로 ② 캘리브레이션에서 다시 재서 maps/deadzone.json 에 저장한 값을 쓴다.
DZ_DEFAULT = {"T": (3.3, 2.3), "I": (2.2, 1.5), "M": (3.0, 1.6)}
DZ_DQ = 0.05                       # 굽힘이 범위의 5 % 넘게 변하고 다시 돌아오지 않는 첫 장력 (f2_ramp 의 기준과 같음. 검지 136.6° 범위에서 6.8°)
DZ_LIMIT = (0.3, 7.0)              # 이 밖의 값은 잘못 잰 것으로 보고 쓰지 않는다
F_ENG, QD_LEAD = 0.4, 0.15         # 데드존 보상: |F| 가 0.4 N 이면 76 % 가 들어감 / 손가락이 F 반대로 이보다 빨리 움직이면 보상 0  (bilateral_vsd 와 같은 값)

DISK_WARN_MB = 2000.0              # MB   기록 폴더가 있는 디스크의 남은 공간이 이보다 적으면 화면에 경고 (12/16)
VISION_REC = True                  #      기록을 시작할 때마다 비전 프로그램도 같은 이름으로 녹화 (각도·마커 좌표. 12/16)
# 비전 자동 녹화에 무엇을 넣을까 (시작 설정 창 '5. 비전 자동 녹화', --vrec).  숫자 = bend.csv(마커 3D·관절 각도) + raw_obs.jsonl(카메라별 마커 픽셀)
#   12/13 20:03 녹화를 보면 카메라 원본(3대의 컬러 영상 + depth)이 녹화 계산량의 97 % 이고, 그동안 모터 제어가 초당 100회 → 80회로 느려졌다.
#   화면 영상은 3 % 뿐이라 기본으로 남긴다. 카메라 원본이 필요하면 "full" (디스크도 1분에 약 1 GB).
VREC_MODES = {"off": "녹화 안 함", "data": "숫자만", "screen": "숫자 + 비전 화면 영상", "full": "숫자 + 화면 영상 + 카메라 원본"}
VREC_DEFAULT = "screen"
# 환자 실험 블록이 끝날 때마다 받는 기록 (탭 ⑤. <기록>.notes.json 과 <참가자>_trial_notes.csv 에 남는다)
NOTE_SURVEY = (("th_felt", "치료사: 환자의 움직임이 느껴졌다"), ("th_timing", "치료사: 언제 도와야 할지 알 수 있었다"), ("th_effort", "치료사: 힘든 정도"),
               ("pt_comfort", "환자: 편안함"), ("pt_pain", "환자: 통증"), ("pt_self", "환자: 스스로 움직였다고 느낀 정도"))
# 환자 실험의 과제 (탭 ⑤ 의 버튼. 버튼을 누르면 그 과제 1회가 기록 하나로 남고, '과제 끝' 을 누르면 기록이 끝난다). 과제를 더하려면 여기에 한 줄.
EXP_TASKS = (("grasp", "손 쥐었다 펴기"), ("move", "물건 옮기기"))
NOTE_COLS = (["saved_at", "file", "participant", "tag", "task", "condition", "K", "B", "f_max", "duration_s", "reps", "reps_done", "success", "n_success", "n_fail", "n_unmarked",
              "pain_complaint", "fatigue_complaint", "interrupted"] + [k for k, _ in NOTE_SURVEY] + ["memo"])
JOG_TMAX = 15.0                    # N    ① 동작 확인에서 당기는 힘의 한계 (12/14 낮: 6 → 10, 12/16: 10 → 15. 굽은 손은 4~5.5 N 으로 덜 펴져서). 모터가 낼 수 있는 최대는 16.9 N
# (12/14 낮) 모터를 옮겨 단 장갑: 중지의 굽힘 텐던은 엄지 FLEX 모터에, 폄 텐던은 검지 EXT 모터에 달려 있다.
#   배선 표(1129 폴더 motor_glove_cal.MOTOR_SPECS)는 고치지 않고, 프로그램을 켤 때 그 장갑의 '중지' 자리에 두 모터의 배선을 끼워 넣는다.
#   이때 그 두 모터를 같이 쓰게 되는 엄지·검지는 고를 수 없다 (손가락은 중지만).
REWIRE = {"M": ("T", "I")}         # 손가락: (FLEX 를 빌려 온 손가락, EXT 를 빌려 온 손가락)
REWIRE_TAG = "M=T_FLEX+I_EXT"      # 지도·데드존 파일에 적어 두는 표시 (연결이 다른 때 만든 지도는 읽지 않는다)
JOG_UP, JOG_DOWN = 1.5, 3.0        # N/s  올리는 / 내리는 빠르기
PAY_N, PAY_SPEED = 0.9, 600.0      # FLEX 스풀을 편 자세 자리까지 풀어 주는 힘 [N], 푸는 속도 상한 [°/s]  (f2_ramp 와 같은 값)
REL_RATE = 3.0                     # N/s  정지할 때 힘을 내리는 빠르기 (f2_ramp 에서 과속 없이 쓴 값)
T_CAL = g2.T_CAL                   # 0.8 N  늘어짐만 감는 힘
# 안전 정지 기준 — 12/13 23:40 사용자 요청으로 크게 완화 (그전: 과속 4000°/s (glove_v2 값), 돈 양 4000°).  되돌리려면 두 값을 4000 으로
OVERSPEED = 12000.0                # °/s  스풀이 이보다 빨리 돌면 정지
SPOOL_LIMIT = 12000.0              # °    스풀이 이보다 많이 돌면 정지

# 양방향 연결 설정 (화면의 슬라이더가 바꾼다)
LINK_DEFAULT = dict(K=5.0, B=0.3, f_max=5.0, dz_on=0, dz_gain=0.7, two_way=1, on=1,
                    q_p=0.5, auto=0, auto_lo=0.15, auto_hi=0.75, auto_period=6.0, v_react=1, v_k=5.0, per=0, kb={})
# 손가락별·방향별 K, B (12/14 추가): per = 1 이면 kb[손가락] = [K1, B1, K2, B2] 를 쓴다 (없는 손가락은 위의 K, B).
#   K1, B1 = 환자(가상 상대 모드에서는 장갑을 낀 나)가 받는 힘,  K2, B2 = 치료사(가상 상대)가 받는 힘.  두 쪽이 다르면 주고받는 힘의 크기가 달라진다.
# 움직이는 가상 상대 (12/14 추가, v_react = 1): 가상 상대도 '손가락' 이다 — 내가 받는 스프링-댐퍼 힘의 반작용(같은 크기, 반대 방향)을 받아 움직인다 (양방향을 켰을 때).
#   가상 손가락:  V_MASS × 가속도 = (반작용) + (자기 목표로 가려는 힘) − V_DAMP × 속도
#   자기 목표로 가려는 힘 = v_k × (목표 굽힘 − 가상 손가락 굽힘), 최대 V_FMAX.  v_k = 0 이면 힘을 뺀 손 (나를 따라오기만 함), 크면 고집 센 상대 (예전의 고정된 가상 상대에 가까움)
#   목표 굽힘 = 화면의 '목표' 또는 자동 왕복.  양방향을 끄면(단방향) 반작용을 받지 않는다 → 자기 목표대로만 움직인다.
V_MASS, V_DAMP, V_FMAX = 0.05, 0.8, 4.0        # N·s²/굽힘 1, N·s/굽힘 1, N
K_MAX, B_MAX = 30.0, 3.0

# 기록 (화면 그래프용, 초당 25 개): 아래 순서의 튜플
H_T, H_Q, H_TGT, H_F, H_QV, H_FDEG, H_EDEG, H_FMAP, H_EMAP, H_FN, H_EN = range(11)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def ramp(x, target, up, down):
    return min(target, x + up) if target > x else max(target, x - down)


def onset(rows, sgn):
    """rows: [(장력 T, 굽힘 q)] (장력을 올리는 동안).  굽힘이 처음 자세에서 DZ_DQ 넘게 변한 뒤 다시 돌아오지 않는 첫 장력 [N]. 못 구하면 None.
    1203 의 contact_force.ramp_report 와 같은 계산: 굽힘은 25 표본 중앙값, 처음 자세 = 장력 0.2~1.0 N 사이의 중앙값.
    (1213 추가) 손가락이 끝내 2 × DZ_DQ (범위의 10 %) 도 움직이지 않았으면 재지 못한 것으로 본다
    → 이미 다 펴진 손가락을 EXT 로 당겼을 때 비전 잡음이 5 % 선을 스치는 것을 데드존으로 잘못 읽지 않게."""
    if len(rows) < 50:
        return None
    T = [r[0] for r in rows]
    q = [r[1] for r in rows]
    q = [statistics.median(q[max(0, i - 12):i + 13]) for i in range(len(q))]
    n_up = T.index(max(T)) + 1
    T, q = T[:n_up], q[:n_up]
    base = [b for a, b in zip(T, q) if 0.2 <= a <= 1.0]
    if len(base) < 10:
        return None
    q0 = statistics.median(base)
    if max(sgn * (x - q0) for x in q) < 2 * DZ_DQ:
        return None                                          # 거의 안 움직임 (이미 끝까지 가 있는 손가락 등)
    below = [i for i in range(len(q)) if sgn * (q[i] - q0) <= DZ_DQ]
    j = below[-1] + 1 if below else 0
    if j >= len(T):
        return None                                          # 끝까지 5 % 를 넘지 못함
    return T[j] if DZ_LIMIT[0] <= T[j] <= DZ_LIMIT[1] else None


# 캘리브레이션 설정 = glove_v2 의 것 + 처음에 펴 주는 힘.
# (2026-12-13 18:26 기록) 처음에 EXT 를 5.5 N 까지 올려 3 초 버텼더니 이미 편 손가락이 뒤로 더 젖혀졌다 (검지 +12° → −24°, 5 N 넘게 4.3 초) → 아팠다.
# 2 N 이면 이미 다 펴진다 (검지 −4°, 중지 −6°). 그 뒤의 '펴기' 단계는 손가락이 펴지면 바로 멈추므로 그대로 둔다.
CAL_PARAMS = list(g2.CAL_PARAMS) + [("t_pre", 2.0, "처음에 살살 펴 주는 힘 [N]")]
V_FOLLOW = 600.0                   # °/s  지도 다듬기: 스풀이 이보다 빨리 돌면 '늘어진 줄을 헛감는 중' 으로 보고 그 표본은 버린다
#   (2026-12-13 18:30 기록) 팽팽한 채 손가락을 따라 감길 때 150~470°/s (손가락을 1.5~2 초에 다 굽힘), 풀려 있던 줄을 헛감을 때 1000~1700°/s.
KI_TAKE = 0.1                      # N/(°·s)  늘어짐 거두기의 적분 이득 (glove_v2 의 기본은 0). 남은 각도 10° 가 1 초 이어지면 힘 +1 N
U_PAY = 0.3                        # N        펴는 중 FLEX 스풀을 풀어 주려고 미는 힘의 상한 (glove_v2 의 기본은 0.9)
#   (2026-12-13 19:11, 19:14 기록) 펴기가 끝난 순간 FLEX 스풀은 지도보다 검지 117~121°, 중지 86~99° (중앙값, 약 6~8 mm) 덜 감겨 있었다
#   → 다음에 굽힐 때 그만큼을 먼저 감아야 해서 0.25~0.5 초 늦는다 (그동안 1000~2300°/s 로 헛돈다 = 덜덜거림).
#   까닭: EXT 는 굽히는 동안 손가락이 끌어내는 만큼만 풀린다 (모터가 미는 힘 0.2 N 이하) — 그래서 늘 팽팽하다.
#         FLEX 는 펴는 동안 모터가 0.9 N 으로 밀어서 푼다 → 짐이 없는 스풀이 −1000~−1800°/s 로 손가락보다 앞서 풀린다 (목표보다 50~110° 더).
#   0.3 N = 스풀이 풀리기 시작하는 마찰(glove_v2.FRIC_FLEX 0.25 N)을 겨우 넘는 힘 → 손가락이 끄는 만큼만 따라 풀리게.
#   (kp 를 올리면 푸는 쪽도 같은 kp 를 써서 더 심해진다: 19:14 기록은 kp 약 0.1 로 역산되고, 목표보다 더 풀린 양이 4~20° → 35~50° 로 늘었다)
#   (2026-12-13 18:31 기록, 지도 따라가기) FLEX 스풀이 지도에 못 미친 채 멈춰 있었다: 검지 72°, 중지 69° (중앙값, 약 4.6 mm), 그때 힘 1.06 / 0.95 N.
#   까닭: 힘 = 0.015 N × (지도까지 남은 각도) 뿐이라 지도에 가까워질수록 힘이 빠진다. 그런데 지도는 1.2~1.45 N 으로 당기고 있을 때의 자리다
#   → 그 힘을 내려면 70~90° 가 남아 있어야 한다 = 영원히 못 닿는다. 적분 = 남은 각도가 있는 동안 힘을 조금씩 더 올림 (상한 t_take 는 그대로).


# 멈춰 있을 때 힘 빼기 (2026-12-13 바꿈). 예전(glove_v2): 멈춘 지 0.75 초가 되면 닿았든 못 닿았든 힘 0.
#   → 18:31 기록: 지도에 67~90° 못 미친 채 힘이 빠져 그 자리에 서 있었다 (가만히 있어도 늘어짐이 남음).
# 지금: 두 텐던이 모두 지도에 닿으면(REACH 안) 바로 푼다. 못 닿았으면 닿을 때까지 감는다.
#   · 한쪽만 먼저 닿았으면 다른 쪽이 닿을 때까지 그 힘을 유지한다 (한쪽만 당기고 있으면 손가락이 그쪽으로 끌린다)
#   · 상한 힘으로 당기는데도 스풀이 STALL_S 초 동안 안 돌면 '더는 못 감는 자리' 로 보고 푼다 (지도가 틀렸을 때 끝없이 당기지 않게)
#   · 푼 뒤 손가락이 천천히 움직여 다시 REACH_AGAIN 넘게 벌어지면 다시 감는다.
#     기준은 '힘을 다 빼고 SETTLE_S 초 지난 뒤의 남은 각도' (힘을 빼면 장갑이 되튀며 스풀이 조금 풀린다 → 그 몫까지 다시 감으려 들면 감았다 풀었다를 되풀이한다)
#   · 힘을 뺄 때 스풀이 되풀리는 것이 '손가락이 움직였다' 로 잘못 읽혀도, 굽힘이 REST_DQ 넘게 달라지지 않았으면 다시 감지 않는다 (1 초 당겼다 놓기를 되풀이하지 않게)
REACH, REACH_AGAIN, STALL_S, SETTLE_S, REST_DQ = 5.0, 25.0, 1.0, 0.4, 0.05      # °, °, s, s, 굽힘

# 팽팽해지면 힘 낮추기 (2026-12-13 밤 추가).
#   (20:07 기록, ki 0.1) 늘어짐은 줄었지만 손가락이 뻣뻣했다. 모터가 거의 늘 상한(1.5 N)에 붙어 있었기 때문:
#     검지: 굽히는 동안 FLEX 가 1 N 이상인 시간 68 %, 펴는 동안 EXT 84 %, 가만히 있을 때도 EXT 59 % (두 힘이 다 0 인 시간은 25 % 뿐. 19 시대 기록은 72~82 %)
#   까닭: 지도는 '지도 다듬기' 때 모터가 1.5 N 으로 당겨 장갑이 늘어난 자리다 (끝 구간은 그보다 더: 검지 주먹 끝 507° ← 1.5 N 으로 닿는 곳은 345~373°).
#     → 그 자리에 가려면 늘 1.5 N 이 필요하고, 못 닿는 구간에서는 닿을 때까지 계속 1.5 N 으로 당긴다 (가만히 있어도 1~1.7 초).
#     방향을 바꾸는 순간에는 그 1.5 N 을 손가락이 이기고 움직여야 한다 = 뻣뻣함.
#   늘어짐(줄이 헐렁함)은 '스풀이 힘을 받는데 안 돈다' 가 되면 이미 없다. 그 뒤로 더 당기는 것은 장갑을 늘이거나 손가락을 미는 일.
#   → 텐던마다: 상한 가까이 당기는데 스풀이 TAUT_V 보다 느린 채 TAUT_S 초 = 팽팽함 → 힘 상한을 t_hold 로 천천히(HOLD_DOWN) 내린다.
#     스풀이 다시 CHASE_V 보다 빨리 감기면(= 손가락이 움직여 줄이 헐거워졌다) 상한을 t_take 로 되돌린다.
#     멈춰 있을 때는 '팽팽함' 도 '닿음' 으로 쳐서 바로 힘을 뺀다 (예전에는 15°/s 아래로 1 초를 기다렸는데, 1.5 N 에서는 15~50°/s 로 계속 기어서 더 오래 걸렸다).
#   t_hold 를 t_take 이상으로 두면 꺼진다 (= 20:07 과 같은 동작).
T_HOLD = 0.6                       # N    팽팽해진 텐던의 힘 상한. 스풀 마찰(0.25 N)은 넘고, 손가락이 움직이기 시작하는 장력(1.5 N 이상)보다는 한참 아래
TAUT_V, CHASE_V, TAUT_S, CHASE_S = 40.0, 120.0, 0.15, 0.05      # °/s, °/s, s, s   (팽팽한 채 손가락을 따라 감길 때 150~470°/s, 헛감을 때 1000°/s 이상)
HOLD_DOWN, HOLD_UP = 3.0, 12.0     # N/s  상한을 내리는 / 되돌리는 빠르기 (내릴 때 천천히: 한 번에 빼면 장갑이 되튀어 줄이 헐거워진다)

# 위치만 따라가기 (2026-12-13 밤 추가, follow = 1). 목표: 장갑을 안 낀 것처럼 — 텐던이 손가락에 힘을 주지 않고 그림자처럼 따라다닌다.
#   (20:45 기록, t_hold 0.6) 멈춰 있을 때는 나아졌지만 (두 힘 0 인 시간: 검지 25 → 50 %) 움직이는 동안은 그대로였다:
#     굽히는 동안 FLEX 1 N 이상 65 %, 펴는 동안 EXT 72 %. 방향을 바꾸거나 멈출 때마다 그 힘을 손가락이 받는다.
#     굽히기 시작할 때는 EXT 엔코더로 읽은 굽힘이 비전보다 0.3~0.6 앞서 나가 (풀려나는 EXT 스풀을 손가락이 굽은 것으로 읽음) FLEX 가 1.5 N 으로 1400~1700°/s 로 감겼다.
#   예전 방식의 뼈대 = '움직이는 쪽 텐던을 힘(최대 t_take)으로 당겨 지도 자리에 맞춘다' + 방향 판정. 지도는 1.5 N 으로 당긴 자리 → 늘 힘이 걸린다.
#   새 방식 = 두 텐던 모두, 비전이 본 굽힘에서 지도가 말하는 자리보다 slack 만큼 덜 감긴 곳을 '위치'로 따라간다 (감기도 풀기도 같은 규칙, 방향 판정을 쓰지 않음).
#     · 힘은 f_follow + 마찰 몫 까지만. 지도가 틀려 텐던이 팽팽해져도 손가락에는 f_follow 만큼만 걸린다 (데드존 0.7~3.8 N 보다 작음)
#     · 규칙은 glove_v2 가 펴는 중 FLEX 를 풀어 주던 것과 같다: 힘 = kp × 남은 각도 − kd × 스풀 속도 + 마찰 몫
#     · 굽힘은 비전만 쓴다 (텐던이 헐거우면 엔코더는 손가락을 모른다). 비전이 없으면 힘 0.
#     · 지도는 약한 힘(T_LEARN)으로 다시 만들어야 한다: '겨우 팽팽한 자리' 가 기준이어야 그 앞에서 멈췄을 때 힘이 0 에 가깝다.
#   연결 힘(양방향)은 그대로 그 위에 더해진다. 연결 힘이 당기는 텐던은 따라가기가 풀어 주지 않는다.
EXP_LEAD = 3.0                     # s   환자 실험: 연결이 다 켜진 뒤 첫 동작 안내까지의 준비 시간
FOLLOW = 1                         # 1 = 위치만 따라가기, 0 = 예전 방식 (힘으로 지도에 맞춤)
F_FOLLOW = 0.8                     # N   따라가기: 감는 힘 상한 (모터 지령). '지도 다듬기' 도 이 힘으로 거둔다 → 지도 = 이 힘으로 감기는 자리. 값을 바꾸면 지도 다듬기를 다시
REFINED = 0                        # 따라갈 지도: 0 = 캘리브레이션 지도 그대로 (굽힐 때 / 펼 때 선), 1 = '지도 다듬기' 로 만든 지도
BR_DQ = 0.08                       #     굽힐 때 지도 ↔ 펼 때 지도: 손가락이 굽힘을 이만큼 움직이는 동안 넘어간다 (멈추면 그 자리에 머문다)
F_PAY_ADD = 0.3                    # N   푸는 쪽은 이만큼 더 쓴다 (풀기는 손가락에 힘을 주지 않는다. 늦으면 손가락이 모터를 끌고 가야 해서 뻣뻣하다)
SLACK = 30.0                       # °   지도보다 덜 감아 두는 여유 (약 2 mm). 굽힐 때·펼 때 스풀 자리 차이(히스테리시스)와 비전 지연을 이 안에서 받는다
T_LEARN = 0.6                      # N   (22:40 까지) follow = 1 일 때 '지도 다듬기' 에서 거두던 힘. 지금은 f_follow 를 쓴다
FOLLOW_LEAD = 0.04                 # s   비전 지연만큼 앞을 본다 (굽힘 + 굽힘 속도 × 이 시간)
FOLLOW_DB = 6.0                    # °   목표에서 이 안쪽이면 힘 0 (비전 잡음 ±0.01 ≈ ±5° 에 지령이 +/− 로 뒤집히며 떨지 않게. 가상 손가락: 32 초에 424 번 뒤집힘)
# 21:52 실제 기록 (힘 상한 0.4 N, 마찰 몫 포함) 에서 본 것과 고친 것:
#   ① 줄이 늘어져 있었다 — 프로그램이 스스로 풀어 둔 것. '팽팽하면 목표를 내린다' 의 내린 양(off)이 손가락 하나에 숫자 하나였고 거의 되돌아오지 않아(3°/s),
#      굽힌 자세에서 쌓인 130~200° 가 편 자세에도 그대로 적용됐다 (검지 FLEX: 편 손에서 지도 38° 인데 목표 −160°, 줄 약 13 mm 가 남음).
#      → 내린 양을 자세(굽힘 0~1, 0.05 칸)마다 따로 둔다 (offq). 감는 쪽 텐던은 그 자세를 지나갈 때마다 조금씩 되돌린다 (OFF_FORGET) → 늘어짐이 생기면 다시 거둔다.
#   ② 약한 힘에서는 '팽팽한 자리' 가 지도(0.6 N)보다 100~350° 아래였고 처음 몇 번 움직이는 동안 더 내려갔다 (EXT 편 손: 지도 152°, 실제 −100°). 자세마다 다르다.
#      내린 양이 200° 에서 막혀 EXT 가 가만히 있는 시간의 56 % 를 상한 힘으로 당겼다. → 상한을 OFF_MAX 400° 로. 그래도 안 닿으면 마찰 몫만 남긴다.
#   ③ 굽히는 동안 EXT 가 풀려나간 시간의 60~68 % 는 모터가 푼 게 아니라 손가락이 끌고 간 것 (지령 ≥ 0 인데 스풀이 풀리는 쪽으로 돎). 거기에 속도 감쇠(kd)가 끌려가는 스풀을 붙잡았다.
#      → 끌려가는 중이면 (DRAG_V) 감지 않고 목표를 바로 그 자리로 내린다. 감쇠는 스풀 속도가 아니라 '목표 속도와의 차이' 에 건다.
#   ④ 중지 FLEX 모터는 ±0.4 N 으로 거의 돌지 않았다 (푸는 쪽 −0.4 N 을 2 초 줘도 23° 를 못 풂: 모터 마찰이 공통 값 0.25 N 보다 크다).
#      → 푸는 쪽으로 상한까지 미는데 안 돌면 (텐던이 막을 수 없는 방향) 그 모터의 마찰 몫을 올린다 (fadd, 최대 FADD_MAX). 감는 쪽 상한에도 같이 더한다.
# 22:40 굽힐 때 / 펼 때 지도를 따로 쓴다 (그전까지는 둘의 가운데 선 하나만 따라갔다 — 21:51 지도 다듬기 기록에서 두 선의 차이: 검지 FLEX −36~+51°, EXT 최대 −68°, 중지 FLEX 최대 +140°).
#   텐던마다 선이 둘: '감기는 쪽' (FLEX 는 굽힐 때, EXT 는 펼 때 — 모터가 f_follow 로 감아 닿은 자리) 과 '끌려 나가는 쪽' (FLEX 는 펼 때, EXT 는 굽힐 때 — 지령 0 으로 손가락에 끌려 나온 자리).
#   손가락이 굽히는 쪽으로 가면 FLEX 는 감기는 선, EXT 는 끌려 나가는 선을 목표로 한다 (펴는 쪽이면 반대). 두 경우 모두 그 선보다 slack 만큼 덜 감긴 곳.
#   힘 상한 = 지도를 만든 힘 → 목표가 늘 닿을 수 있는 자리다 (0.4 N 일 때는 0.6 N 으로 만든 지도에 못 닿아 늘 상한으로 밀고 있었다).
# 23:10 지도 다듬기를 흐름에서 뺐다 (refined = 0 이 기본): 캘리브레이션(모터가 5.5 N 으로 굽혔다 편 기록)의 네 선을 그대로 따라간다.
#   FLEX: 굽힐 때 flex_F / 펼 때 ext_F,  EXT: 펼 때 ext_E / 굽힐 때 flex_E.  힘 = kp × 남은 각도 (가까울수록 작다), 상한 f_follow.
#   이 선은 5.5 N 으로 당긴 자리라 작은 힘으로는 다 닿지 못한다 (검지 다 굽힘: 캘리브레이션 FLEX 914°, 0.6 N 으로는 268°) → 닿지 못하는 동안은 상한 힘으로 당기고,
#   스풀이 멈추면(팽팽) 그 자세의 목표를 그 자리로 내려 힘을 뺀다 (offq, 상한 900°).
FOLLOW_TAUT_S = 0.2                # s   감는 쪽으로 상한 가까이 미는데 스풀이 이 시간 안 돌면 '여기가 팽팽한 자리'
OFF_MAX, OFF_W, OFF_FORGET, OFF_BACK = 900.0, 0.1, 150.0, 10.0   # °, 굽힘 폭, °/굽힘 1, °   내린 양의 상한 · 한 번에 고치는 자세 폭 · 지나갈 때 되돌리는 양 · 팽팽하면 더 풀어 두는 양
# 23:25 기록 (kp 0.1, 힘 상한 4 → 코드에서 2 N 으로 잘림): 과속은 모두 '푸는 쪽' 이었다 (−3400~−3900°/s). 감는 쪽 +2 N ↔ 푸는 쪽 −2.3 N 을 오가며 진동했고,
#   모터가 스스로 풀려 나가는 것을 '손가락이 끌고 간다' 로 잘못 봐서 내린 양이 900° 까지 불어났다 (FLEX 스풀이 −880° 까지 풀림 = 줄 58 mm).
#   → 푸는 힘은 PAY_MAX 까지만 (푸는 데는 마찰만 이기면 된다) / 스풀이 빠를수록 힘을 줄인다 (V_WIND, V_PAY 에서 0) /
#     '끌려간다' 는 비전이 본 손가락도 그 방향으로 움직일 때만 / 목표는 그 텐던이 가장 풀린 자세의 지도 값보다 FLOOR_M 넘게 내려가지 않는다
PAY_MAX, V_WIND, V_PAY, FLOOR_M = 1.2, 2500.0, 2500.0, 250.0      # N, °/s, °/s, °
LINK_YIELD = 1.0                   # N   연결 힘이 이만큼이면 반대쪽 텐던의 따라가기는 더 이상 감지 않는다
DRAG_V, DRAG_HELP = 60.0, 0.5      # °/s, 배율   지령이 0 이상인데 스풀이 이보다 빨리 풀리면 손가락이 끌고 가는 중 · 그동안 덜어 주는 모터 마찰의 비율
FADD_S, FADD_RATE, FADD_MAX = 0.15, 0.5, 0.35      # s, N/s, N   푸는 쪽이 막힌 시간 · 마찰 몫을 올리는 속도 · 그 상한


def map_ext(ys, q):
    """지도 값. 굽힘이 0~1 을 벗어나면 끝 쪽 기울기로 이어 붙인다 (편 손은 −0.1~−0.3, 꽉 쥔 주먹은 1.1~1.3 이 나온다. 끝 값에 묶어 두면 그 구간에서 목표가 안 움직인다)."""
    if q < 0.0:
        return ys[0] + (ys[4] - ys[0]) / (QS[4] - QS[0]) * max(q, -0.3)
    if q > 1.0:
        return ys[-1] + (ys[-1] - ys[-5]) / (QS[-1] - QS[-5]) * (min(q, 1.3) - 1.0)
    return g2.interp(ys, q)


def _mono(arr, up):
    """FLEX 는 굽힐수록 감기고(up), EXT 는 굽힐수록 풀린다 → 그 방향으로만 변하게 다듬는다."""
    a = list(arr)
    if up:
        for i in range(len(a) - 2, -1, -1):
            a[i] = min(a[i], a[i + 1])
    else:
        for i in range(1, len(a)):
            a[i] = min(a[i], a[i - 1])
    return [round(v, 1) for v in a]


def one_map(m, learned=None):
    """지도를 하나로: m["one"] = dict(F, E, src, date) 를 만들고 (없을 때), glove_v2 의 제어가 이 곡선만 따라가게 한다. m 을 고쳐서 돌려준다.
      src "calib"   : 캘리브레이션에서 세게 당기지 않은 쪽의 기록  (F = 펴는 동안의 FLEX, E = 굽히는 동안의 EXT)
      src "refined" : '지도 다듬기' 기록 (learned = g2.learn_free 결과).  F = 굽히는 동안 약한 힘으로 거둔 FLEX,
                      E = 굽힐 때(끌려 나감)와 펼 때(거둠) EXT 기록의 가운데.  gap_E = 그 둘의 차이(중앙값, 참고용)
      (12/07 형식의 지도에 자유 지도가 들어 있으면 그것을 다듬은 지도로 읽는다)
    glove_v2.Unit 은 m["free"] 가 있으면 그 곡선을 위치제어로 따라간다 → 같은 곡선을 굽힐 때용·펼 때용 자리에 모두 넣는다.
    m["ext_F"], m["flex_E"] (캘리브레이션 기록)는 0점을 맞출 때의 기준으로만 남긴다 (12/07 과 같은 0점 → 다듬은 지도와 스풀 각도의 기준이 이어진다)."""
    if m is None:
        return None
    src = learned or (m.get("free") if "one" not in m else None)
    if src and "E" in src:                                   # learn_one 의 결과 (이미 곡선 하나)
        m["one"] = dict(src, F=_mono(src["F"], True), E=_mono(src["E"], False), src="refined")
    elif src:                                                # 12/07 형식의 자유 지도
        gap = statistics.median(a - b for a, b in zip(src["E_ext"], src["E_flex"]))
        m["one"] = dict(F=_mono(src["F"], True), E=_mono([(a + b) / 2 for a, b in zip(src["E_flex"], src["E_ext"])], False),
                        src="refined", date=src.get("date", ""), gap_E=round(gap, 1), t_take=src.get("t_take"))
    elif "one" not in m:
        m["one"] = dict(F=list(m["ext_F"]), E=list(m["flex_E"]), src="calib", date=m.get("date", ""))
    o = m["one"]
    m["free"] = dict(F=o["F"], E_flex=o["E"], E_ext=o["E"], date=o.get("date", ""), t_take=o.get("t_take"))
    return m


def _regrid(ys, scale):
    """곡선을 새 굽힘 눈금(굽힘 범위가 scale 배로 넓어짐)으로 옮긴다. 옛 범위를 넘는 곳은 끝 쪽 기울기로 이어 붙인다."""
    slope = (ys[-1] - ys[-5]) / (QS[-1] - QS[-5])
    return [round(g2.interp(ys, q * scale) if q * scale <= 1.0 else ys[-1] + slope * (q * scale - 1.0), 1) for q in QS]


def learn_one(rows, t_take, v_follow=V_FOLLOW):
    """'지도 다듬기' 기록 → 지도 하나.  (dict(F, E, gap_E, scale, ...), "") 또는 (None, 이유)
    rows: (방향, 그 방향이 된 뒤 시간, 비전 굽힘 q(자르지 않은 값), FLEX°, EXT°, FLEX 지령, EXT 지령, FLEX 속도, EXT 속도)
      F  : FLEX 를 약한 힘으로 감는 동안의 FLEX 각도. 굽힘 구간마다 많이 감긴 쪽(75 % 지점). 헛감는 중(스풀이 v_follow 보다 빠름)인 표본은 버림
      E  : EXT 를 같은 조건으로 감을 때의 각도와, 굽히는 동안 0 N 으로 끌려 나온 EXT 각도(중앙값)의 가운데
    glove_v2.learn_free 와 다른 점 = scale: 스스로 굽힌 범위가 캘리브레이션(모터가 굽힌 범위)보다 넓으면 그만큼 굽힘 범위를 넓힌다.
      (2026-12-13 18:30 기록) 검지: 모터가 5.5 N 으로 굽힌 범위 85°, 스스로 쥔 주먹은 그 1.3 배 넘음. 지도는 q = 1 에서 끝나므로 (FLEX 367°)
      주먹을 쥐면 목표가 더 올라가지 않았다 — 약한 힘으로도 480~505° 까지 감기는 자리인데."""
    if len(rows) < 300:
        return None, f"기록이 너무 짧음 ({len(rows)}개)"
    qs = sorted(r[2] for r in rows)
    q_hi = qs[int(0.97 * (len(qs) - 1))]
    scale = min(1.5, q_hi) if q_hi > 1.05 else 1.0
    sel = dict(F=[(r[2] / scale, r[3]) for r in rows if r[5] >= 0.5 * t_take and abs(r[7]) <= v_follow and r[1] > 0.15],
               E_reel=[(r[2] / scale, r[4]) for r in rows if r[6] >= 0.5 * t_take and abs(r[8]) <= v_follow and r[1] > 0.15],
               E_drag=[(r[2] / scale, r[4]) for r in rows if r[0] == "flex" and r[1] > 0.10],
               F_drag=[(r[2] / scale, r[3]) for r in rows if r[0] == "ext" and r[1] > 0.10])
    name = dict(F="FLEX(굽힐 때)", E_reel="EXT(펼 때)", E_drag="EXT(굽힐 때)", F_drag="FLEX(펼 때)")
    out, n = {}, {}
    for k, pts in sel.items():
        arr = []
        for q in QS:
            v = sorted(y for x, y in pts if abs(x - q) <= 0.04)
            arr.append(v[int((0.5 if k in ("E_drag", "F_drag") else 0.75) * (len(v) - 1))] if len(v) >= 8 else None)
        known = [(QS[i], v) for i, v in enumerate(arr) if v is not None]
        n[k] = len(known)
        if len(known) < 8:
            if k in ("E_reel", "F_drag"):                     # 펼 때 기록이 모자라면 굽힐 때 기록만으로
                continue
            return None, f"기록이 모자람 ({name[k]}: 21 구간 중 {len(known)}). 편 자세부터 주먹까지 천천히 서너 번 굽혔다 펴 주세요"
        mx, my = sum(x for x, _ in known) / len(known), sum(y for _, y in known) / len(known)
        slope = sum((x - mx) * (y - my) for x, y in known) / max(1e-9, sum((x - mx) ** 2 for x, _ in known))
        full = []
        for i, q in enumerate(QS):                            # 못 가 본 구간은 가 본 구간의 기울기로 이어 붙임
            if arr[i] is not None:
                full.append(arr[i])
            elif q < known[0][0]:
                full.append(known[0][1] + slope * (q - known[0][0]))
            elif q > known[-1][0]:
                full.append(known[-1][1] + slope * (q - known[-1][0]))
            else:
                full.append(sd.interp([x for x, _ in known], [y for _, y in known], q))
        out[k] = _mono(full, k in ("F", "F_drag"))
    if "E_reel" in out:
        gap = statistics.median(a - b for a, b in zip(out["E_reel"], out["E_drag"]))
        E = [(a + b) / 2 for a, b in zip(out["E_reel"], out["E_drag"])]
    else:
        gap, E = None, out["E_drag"]
    gap_f = statistics.median(a - b for a, b in zip(out["F_drag"], out["F"])) if "F_drag" in out else None
    return dict(F=out["F"], E=_mono(E, False), gap_E=None if gap is None else round(gap, 1), scale=round(scale, 3), n=n,
                F_drag=out.get("F_drag", out["F"]), E_reel=out.get("E_reel", out["E_drag"]), E_drag=out["E_drag"],      # 방향별 선 (따라가기가 쓴다)
                gap_F=None if gap_f is None else round(gap_f, 1), branches="F_drag" in out and "E_reel" in out,
                date=time.strftime("%Y-%m-%d %H:%M:%S"), t_take=t_take, v_follow=v_follow, samples=len(rows)), ""


class Unit(g2.Unit):
    """손가락 하나 (glove_v2 의 Unit 에 장갑·손·역할·데드존·연결 힘을 더한 것)."""

    def __init__(self, f, fid, key, glove, hand):
        self.glove, self.hand = glove, hand
        self.role = ""                                        # "치료사" | "환자" | ""
        self.dz = list(DZ_DEFAULT[fid])                       # [FLEX, EXT] 움직이기 시작하는 장력 [N]
        self.dz_src = "기본값 (12/08 G2)"
        self.hist = collections.deque(maxlen=450)             # 18 초 (25 개/초)
        self.stat = dict(n=0, sF=0.0, sE=0.0, bF=0.0, bE=0.0)
        self.map_from = ""
        super().__init__(f, fid, key)

    @property
    def label(self):
        return f"{self.glove} {NAMES[self.fid]}"

    def reset(self):
        super().reset()
        self.link = None                                      # (상대 굽힘, 상대 굽힘 속도) 또는 None
        self.F_k = 0.0                                        # 스프링-댐퍼 힘 [N] (+ 굽힘 쪽)
        self.F_dz = 0.0                                       # 그 위에 더한 데드존 보상 [N]
        self.map_now = [NAN, NAN]                             # 지금 굽힘에서 지도가 말하는 스풀 각도 (FLEX, EXT)
        self.rest_k = None                                    # 멈춰 있을 때: None = 지도까지 감는 중, 숫자 = 힘을 빼는 배율 (1 → 0)
        self.rest_e = None                                    # 힘을 다 빼고 가라앉은 뒤의 남은 각도 (다시 감을지 보는 기준). None = 아직 가라앉는 중
        self.rest_t = 0.0                                     # 힘이 0 이 된 뒤 지난 시간
        self.rest_q = None                                    # 힘을 뺀 자세의 굽힘 (그 자세 그대로면 다시 감지 않는다)
        self.stall_t = [0.0, 0.0]                             # 상한 힘으로 당기는데 스풀이 안 돈 시간
        self.taut = [False, False]                            # 텐던이 팽팽하다고 본 상태 (FLEX, EXT) → 힘 상한 t_hold
        self.taut_t = [0.0, 0.0]                              # 팽팽함 / 다시 감김 조건이 이어진 시간
        self.lim = [None, None]                               # 지금의 늘어짐 거두기 힘 상한 [N] (None = t_take)
        self.took = [False, False]                            # 이번 주기에 이 텐던이 '거두기' 였는가
        self.following = False                                # 이번 주기에 '위치만 따라가기' 였는가
        self.offq = [[0.0] * len(QS), [0.0] * len(QS)]        # 따라가기: 자세(굽힘 칸)마다 목표를 내려 둔 양 [°] (FLEX, EXT). 시작할 때마다 0 에서 다시 배운다
        self.off = [0.0, 0.0]                                 # 지금 자세에서의 그 값 (기록용)
        self.off_t = [0.0, 0.0]                               # 감는 쪽이 막힌 시간
        self.fadd = [0.0, 0.0]                                # 이 모터에 더 얹은 마찰 몫 [N]
        self.fadd_t = [0.0, 0.0]                              # 푸는 쪽이 막힌 시간
        self.drag = [False, False]                            # 손가락이 이 텐던을 끌고 가는 중
        self.src_refined = False                              # 다듬은 지도를 따라가는 중인가 (그림용)
        self.line = [NAN, NAN]                                # 지금 따라가는 지도 선의 값 (여유·내린 양을 빼기 전)
        self.act = [0.0, 0.0]                                 # 지난 주기에 모터에 실제로 나간 힘 (따라가기 + 연결 힘을 섞은 뒤). 팽팽함·막힘 판단은 이것으로 한다
        self.kb = None                                        # 이 손가락이 받는 연결 힘의 (K, B). None = 화면의 공통 값
        self.vq, self.vqd = NAN, 0.0                          # 이 손가락과 연결된 가상 상대 손가락의 굽힘, 굽힘 속도
        self.bw = 0.0                                         # 따라가기: 1 = 굽힐 때 지도, 0 = 펼 때 지도 (그 사이는 섞음). 편 손에서 시작하므로 0

    def qv_now(self):
        """비전만으로 본 굽힘 (0 = 편 자세, 1 = 끝까지). 지도가 없거나 비전이 없으면 nan."""
        m = self.map
        if not m or not self.vok:
            return NAN
        return (self.vis.deg - m["q_zero_deg"]) / m["q_full_deg"]

    def _take(self, P, name, m, target, dt):
        """늘어짐 거두기 (glove_v2 의 것을 바꿈): 지도 위치를 따라감. 감는 방향만, 힘은 t_take 까지.
        ki = 0 이면 glove_v2 와 똑같다 (지도에 닿으면 힘 0 → 지도에 못 미쳐 멈춤).
        ki > 0 이면 남은 각도가 있는 동안 힘을 더 올려 지도에 닿게 하고, 닿은 뒤에는 그 힘을 유지한다 (지도를 넘어 감기면 다시 줄인다).
        glove_v2 는 지도에 닿는 순간 적분을 0 으로 지워서, ki 를 주면 힘이 0 ↔ 1 N 으로 오르내린다 → 여기서는 지우지 않는다."""
        lim = self._limit(P, 0 if name == "flex" else 1, m, dt)
        if P["ki"] <= 0.0:
            return min(lim, super()._take(P, name, m, target, dt))
        e = target - m.deg
        if P["kp"] * e < lim:                                 # 남은 각도만으로 이미 상한이면 더 쌓지 않는다
            self.I[name] = clamp(self.I[name] + P["ki"] * e * dt, 0.0, lim)
        else:
            self.I[name] = min(self.I[name], lim)
        return clamp(P["kp"] * e + self.I[name] - P["kd"] * max(0.0, m.vel), 0.0, lim)

    def _limit(self, P, i, m, dt):
        """이 텐던의 늘어짐 거두기 힘 상한 [N]. 팽팽해지면 t_hold, 다시 감기기 시작하면 t_take (위의 T_HOLD 설명)."""
        cap = P["t_take"]
        hold = P.get("t_hold", cap)
        self.took[i] = True
        if not 0.0 <= hold < cap:                             # 꺼짐
            self.taut[i], self.taut_t[i], self.lim[i] = False, 0.0, None
            return cap
        lim = cap if self.lim[i] is None else min(self.lim[i], cap)
        if not self.taut[i]:
            self.taut_t[i] = self.taut_t[i] + dt if (self.out[i] >= 0.9 * lim and abs(m.vel) < TAUT_V) else 0.0
            if self.taut_t[i] >= TAUT_S:
                self.taut[i], self.taut_t[i] = True, 0.0
        else:
            self.taut_t[i] = self.taut_t[i] + dt if m.vel > CHASE_V else 0.0
            if self.taut_t[i] >= CHASE_S:
                self.taut[i], self.taut_t[i] = False, 0.0
        goal = hold if self.taut[i] else cap
        lim = max(goal, lim - HOLD_DOWN * dt) if lim > goal else min(goal, lim + HOLD_UP * dt)
        self.lim[i] = lim
        return lim

    def _control(self, P, dt, vis_ok):
        """follow = 1 이면 위치만 따라가기 (위의 FOLLOW 설명). 아니면(또는 지도 다듬기 중이면) glove_v2 그대로."""
        one = self.map.get("one") if self.map else None
        cal = self.map if (self.map and all(k in self.map for k in ("flex_F", "ext_F", "flex_E", "ext_E"))) else None
        ref = bool(one and (P.get("refined", 0) >= 0.5 or not cal))          # 다듬은 지도를 쓸 것인가 (아니면 캘리브레이션 지도 그대로)
        self.following = bool(P.get("follow", 0) >= 0.5 and not self.learn and (one or cal))
        if not self.following:
            return super()._control(P, dt, vis_ok)
        m, f = self.map, self.f
        qv = (self.vis.deg - m["q_zero_deg"]) / m["q_full_deg"] if vis_ok else NAN
        if not -0.3 <= qv <= 1.3:                             # 비전이 없거나 지도 범위를 크게 벗어남 (마커가 잘못 잡힘)
            vis_ok, qv = False, NAN
        self.qv = qv
        self.prev_e = f.ext.deg
        qdv = self.vis.dps / m["q_full_deg"] if vis_ok else 0.0
        if vis_ok:
            self.q = clamp(qv, -0.1, 1.15)
        self.qd += min(1.0, dt / 0.03) * (qdv - self.qd)
        self.w = 0.0
        self.direction(P, dt, vis_ok)                          # 방향은 화면·통계에만 쓴다
        self.dir_t += dt
        self.anc = self.anc_e = None
        if not vis_ok:                                        # 따라갈 기준이 없다 → 힘 0 (스풀은 그 자리)
            self.tgt, self.cmd = [NAN, NAN], [0.0, 0.0]
            f.flex.target_N = f.ext.target_N = 0.0
            return
        qa = qv + qdv * FOLLOW_LEAD
        cap = clamp(P.get("f_follow", F_FOLLOW), 0.0, 5.0)
        slack = max(0.0, P.get("slack", SLACK))
        if abs(self.qd) > P["qd_th"]:                         # 굽히는 쪽으로 가면 굽힐 때 지도로, 펴는 쪽이면 펼 때 지도로 (움직인 만큼만 넘어간다)
            self.bw = clamp(self.bw + self.qd * dt / BR_DQ, 0.0, 1.0)
        bw = self.bw
        cmd = []
        # (모터, 마찰 몫, 감기는 쪽 선, 끌려 나가는 쪽 선, 감기는 쪽 선의 비중).  방향별 선이 없는 지도(다듬기 전·예전 지도)는 선 하나를 양쪽에 쓴다
        lines = ((one["F"], one.get("F_drag", one["F"]), one.get("E_reel", one["E"]), one.get("E_drag", one["E"])) if ref else
                 (cal["flex_F"], cal["ext_F"], cal["ext_E"], cal["flex_E"]))
        for i, (mt, fr0, reel, pull, wr) in enumerate(((f.flex, g2.FRIC_FLEX, lines[0], lines[1], bw), (f.ext, g2.FRIC_EXT, lines[2], lines[3], 1.0 - bw))):
            fr = fr0 + self.fadd[i]
            lim = cap + self.fadd[i]                          # 감는 쪽 상한 = 지도를 만든 힘 (+ 뻑뻑한 모터 몫)
            lim_pay = min(lim + F_PAY_ADD, PAY_MAX) + self.fadd[i]
            line = lambda q: wr * map_ext(reel, q) + (1.0 - wr) * map_ext(pull, q)       # noqa: E731
            self.line[i] = line(clamp(qv, -0.1, 1.15))
            base = line(qa) - slack
            tv = (line(qa + 0.02) - line(qa - 0.02)) / 0.04 * self.qd                    # 목표가 움직이는 속도 [°/s]
            winding = (qdv > P["qd_th"]) if i == 0 else (qdv < -P["qd_th"])              # 이 텐던이 감기는 쪽으로 손가락이 움직이는 중
            if winding:                                       # 지나가는 자세의 내린 양을 조금 되돌린다 (늘어짐이 남지 않게)
                self._off_add(i, qa, -OFF_FORGET * abs(qdv) * dt)
            e = base - self._off(i, qa) - mt.deg
            away = (self.qd < -P["qd_th"]) if i == 0 else (self.qd > P["qd_th"])      # 비전: 손가락이 이 텐던을 끌어내는 쪽으로 움직이는 중
            drag = away and mt.vel < -DRAG_V and ((e > 0.0) if self.drag[i] else (e > FOLLOW_DB and self.act[i] > -0.05))   # 감으려는데 풀려나간다 = 손가락이 끌고 가는 중
            self.drag[i] = drag
            if drag:                                          # 팽팽한 자리가 목표보다 아래 → 목표를 따라 내린다 (맞서 감지 않는다)
                self._off_add(i, qa, e * min(1.0, dt / 0.05))
                self.off_t[i] = 0.0
            elif e > 0.0 and self.act[i] >= 0.8 * lim and abs(mt.vel) < TAUT_V:
                self.off_t[i] += dt
                if self.off_t[i] >= FOLLOW_TAUT_S:            # 팽팽한데 목표가 더 위 → 이 자세의 목표를 지금 자리보다 조금 아래로
                    self._off_add(i, qa, e + OFF_BACK)
                    self.off_t[i] = 0.0
            else:
                self.off_t[i] = 0.0
            self.off[i] = self._off(i, qa)
            full = self.off[i] >= OFF_MAX - 1.0               # 더 내릴 수 없다 (지도가 크게 틀림) → 팽팽해도 마찰 몫만 남긴다
            floor = min(reel[0], pull[0]) - FLOOR_M if i == 0 else min(reel[-1], pull[-1]) - FLOOR_M      # FLEX 는 편 손, EXT 는 다 굽힌 손이 가장 풀린 자리
            self.tgt[i] = max(base - self.off[i], floor)
            e = self.tgt[i] - mt.deg
            if e < -15.0 and self.act[i] <= -0.9 * lim_pay and abs(mt.vel) < TAUT_V:     # 푸는 쪽이 막힘: 텐던은 푸는 걸 막지 못한다 → 모터 마찰이 더 크다
                self.fadd_t[i] += dt
                if self.fadd_t[i] >= FADD_S:
                    self.fadd[i] = min(FADD_MAX, self.fadd[i] + FADD_RATE * dt)
                    k = 1.0 - min(1.0, dt / 0.3)              # 그동안 '팽팽하다' 로 잘못 배운 양은 지운다
                    self.offq[i] = [v * k for v in self.offq[i]]
            else:
                self.fadd_t[i] = 0.0
            e = 0.0 if abs(e) <= FOLLOW_DB else e - math.copysign(FOLLOW_DB, e)
            c = clamp(P["kp"] * e + P["kd"] * (tv - mt.vel) + fr * math.tanh(e / g2.DB), -lim_pay, fr if full else lim)
            if c > 0.0 and mt.vel > 0.0:                      # 빈 스풀이 헛돌며 치솟지 않게: 빠를수록 힘을 줄인다
                c *= max(0.0, 1.0 - mt.vel / V_WIND)
            elif c < 0.0 and mt.vel < 0.0:
                c *= max(0.0, 1.0 + mt.vel / V_PAY)
            cmd.append(min(c, -DRAG_HELP * fr0) if drag else c)   # 끌려가는 동안: 감지 않고, 모터 마찰의 일부를 덜어 준다 (다 덜면 혼자 풀려 버릴 수 있다)
        self.cmd = cmd
        f.flex.target_N, f.ext.target_N = cmd

    def _off(self, i, q):
        """이 자세에서 목표를 내려 둔 양 [°]."""
        return g2.interp(self.offq[i], clamp(q, 0.0, 1.0))

    def _off_add(self, i, q, d):
        """자세 q 둘레(± OFF_W)의 내린 양을 d 만큼 고친다 (가까운 칸일수록 많이)."""
        q, a = clamp(q, 0.0, 1.0), self.offq[i]
        for k, qk in enumerate(QS):
            w = 1.0 - abs(qk - q) / OFF_W
            if w > 0.0:
                a[k] = clamp(a[k] + w * d, 0.0, OFF_MAX)

    def map_angles(self):
        """지금 굽힘 q 에서 지도가 말하는 (FLEX, EXT) 스풀 각도."""
        if self.following and self.line[0] == self.line[0] and self.line[1] == self.line[1]:
            return self.line[0], self.line[1]                 # 따라가기: 지금 방향의 선
        o = self.map["one"]
        return g2.interp(o["F"], self.q), g2.interp(o["E"], self.q)

    def control(self, P, L, dt, vis_ok, level=0.0):
        """자유 움직임(늘어짐 거두기)은 glove_v2 그대로. 그 위에 연결 힘(스프링-댐퍼 + 데드존 보상)을 당기는 쪽 텐던 하나에 더한다."""
        self.took = [False, False]
        self._control(P, dt, vis_ok)
        for i in (0, 1):
            if not self.took[i]:                              # 이번 주기에 풀어 주는 쪽이었다 → 다음에 거둘 때는 처음부터 (상한 t_take)
                self.taut[i], self.taut_t[i], self.lim[i] = False, 0.0, None
        for i in (0, 1):                                      # 지령 변화율 제한 (glove_v2 와 같음)
            c, o = self.cmd[i], self.out[i]
            c = min(c, o + g2.SLEW_UP * dt) if abs(c) > abs(o) else (max(c, o - g2.SLEW_DOWN * dt) if c < o else min(c, o + g2.SLEW_DOWN * dt))
            self.out[i] = self.cmd[i] = c
        F = Fk = add = 0.0
        if self.link is not None and level > 0.0 and not self.learn:
            q_o, qd_o = self.link
            dq = q_o - self.q
            dq = 0.0 if abs(dq) <= g2.VSD_DB else dq - math.copysign(g2.VSD_DB, dq)      # 굽힘 차이 0.02 안쪽은 힘 0
            lim = min(g2.VSD_FMAX, L["f_max"])
            K, B = self.kb or (L["K"], L["B"])
            Fk = clamp(level * (K * dq + B * (qd_o - self.qd)), -lim, lim)
            if L["dz_on"] and Fk != 0.0:
                w = clamp(1.0 + math.copysign(1.0, Fk) * self.qd / QD_LEAD, 0.0, 1.0)
                add = clamp(L["dz_gain"], 0.0, 1.0) * math.tanh(abs(Fk) / F_ENG) * w * self.dz[0 if Fk > 0 else 1]
                add = min(add, lim - abs(Fk))
            F = math.copysign(abs(Fk) + add, Fk)
        self.F_k, self.F_dz = Fk, math.copysign(add, Fk) if add else 0.0
        self.fv += clamp(F - self.fv, -g2.VSD_SLEW * dt, g2.VSD_SLEW * dt)
        if self.following and abs(self.fv) > 0.05:
            # 연결 힘과 따라가기 힘이 겹치지 않게 (23:39 기록: 가만히 있을 때 따라가기만으로 검지 FLEX 지령 중앙값 0.9 N — 연결 힘 K 5 는 굽힘 차이 0.2 에 1 N 이다)
            #   당기는 쪽 텐던: 따라가기의 '풀기' 는 빼지 않고, '감기' 는 연결 힘이 이미 당기는 만큼 덜어 낸다 → 그 텐던의 힘 = 둘 중 큰 쪽
            #   반대쪽 텐던  : 연결 힘에 맞서 감지 않는다 (연결 힘 LINK_YIELD 에서 감는 힘 0. 풀어 주는 것은 그대로)
            i, a = (0 if self.fv > 0 else 1), abs(self.fv)
            self.cmd[i] = max(0.0, self.cmd[i] - a)
            if self.cmd[1 - i] > 0.0:
                self.cmd[1 - i] *= clamp(1.0 - a / LINK_YIELD, 0.0, 1.0)
        # 12/14 01:20 기록: 팽팽함(off)·막힘(fadd) 판단이 '섞기 전' 따라가기 지령을 봐서, 연결 힘이 당기는 텐던을 '푸는데 안 풀린다'(fadd 오른 주기 전부),
        #   연결 힘에 양보해 힘을 뺀 반대쪽 텐던을 '상한까지 당겨도 안 감긴다'(중지 FLEX off 619°)로 잘못 배웠다 → 실제로 나간 힘으로 판단한다
        self.act = [self.total(0), self.total(1)]
        self.apply()
        for i in (0, 1):
            self.quiet[i] = self.quiet[i] + dt if self.total(i) < 0.1 else 0.0


class Core:
    """제어 스레드.  mode: idle | jog | calib | dz | zero | pre | free | release"""

    def __init__(self, cfg):
        """cfg: sim(bool), no_motor(bool), gloves [(장갑, 비전 손)], fingers ["T","I","M"], patient(환자 장갑 이름 또는 ""), no_log(bool)"""
        self.cfg = cfg
        self.sim = bool(cfg.sim)
        base = os.path.join(HERE, "sim_out") if self.sim else HERE          # 가상 실행은 실제 지도·기록을 건드리지 않는다
        self.map_dir, self.log_dir = os.path.join(base, "maps"), os.path.join(base, "logs")
        # 참가자 이름 또는 코드 (12/14 추가, 12/16 부터 한글 이름도): 주면 기록이 logs/<이름>/ 에 모이고 파일 이름 앞에 붙는다 (log_stem).
        #   지도·데드존을 저장할 때마다 logs/<이름>/maps/ 에 사본이 남는다.
        #   환자 장갑의 지도는 '이 참가자 코드로 만든 것' 만 읽는다 → 앞 사람의 지도가 남아 있어도 쓰지 않는다 (캘리브레이션을 새로 해야 함)
        self.session = "".join(ch for ch in str(getattr(cfg, "session", "") or "") if ch.isalnum() or ch in "_-")
        if self.session:
            self.log_dir = os.path.join(self.log_dir, self.session)
        self.skipped = []                                     # 다른 참가자의 것이라 읽지 않은 지도
        self.log_n = 0
        self.vis_rec = ""                                     # 비전 프로그램에 녹화를 시켜 둔 기록 이름 (없으면 "")
        self.disk_free_mb, self.log_error = None, ""          # 디스크 남은 공간 [MB] / 기록 쓰기 실패 내용
        self.disk_check()
        if len({h for _, h in cfg.gloves}) != len(cfg.gloves) or len({g for g, _ in cfg.gloves}) != len(cfg.gloves):
            raise ValueError("장갑마다 서로 다른 비전 손(H1/H2)을 골라야 합니다")
        if self.sim and not hasattr(sd.SimRig, "FRICS"):
            import bilateral_vsd
            bilateral_vsd.install_sim(sd)
        a = argparse.Namespace(sim=self.sim, finger=cfg.fingers[0])
        self.no_motor = bool(getattr(cfg, "no_motor", False)) and not self.sim
        self.rewire = sorted({g for g in (getattr(cfg, "rewire", None) or [])} & {g for g, _ in cfg.gloves})      # 모터를 옮겨 단 장갑
        if self.rewire and set(cfg.fingers) - set(REWIRE):
            raise ValueError(f"장갑 {', '.join(self.rewire)} 는 중지 텐던을 엄지 FLEX · 검지 EXT 모터에 옮겨 단 상태입니다 → 손가락은 중지만 고르세요")
        load_hw = sd.load_hw

        def _hw():
            hw = load_hw()
            if self.no_motor:                                 # 비전만 확인: 모터 장치(DAQ)를 열지 않는다. 비전 수신은 실제 그대로.
                hw.DAQ_AVAILABLE = False
            for g in self.rewire:                             # 그 장갑의 중지 자리에 엄지 FLEX / 검지 EXT 모터의 배선(채널·극성)을 끼워 넣는다
                for fid, (ff, fe) in REWIRE.items():
                    hw.MOTOR_SPECS[f"{g}_{fid}_FLEX"] = dict(hw.MOTOR_SPECS[f"{g}_{ff}_FLEX"])
                    hw.MOTOR_SPECS[f"{g}_{fid}_EXT"] = dict(hw.MOTOR_SPECS[f"{g}_{fe}_EXT"])
                    print(f"모터 연결 바꿈: {g} 중지 FLEX = 모터 {hw.MOTOR_SPECS[f'{g}_{fid}_FLEX']['id']} (엄지 FLEX 자리),  EXT = 모터 {hw.MOTOR_SPECS[f'{g}_{fid}_EXT']['id']} (검지 EXT 자리)")
            return hw
        if self.no_motor or self.rewire:
            sd.load_hw = _hw
        try:
            self.rig = sd.Rig(a, list(cfg.gloves), fingers=list(cfg.fingers))
        finally:
            sd.load_hw = load_hw
        self.rig.multi = True                                 # 이름을 늘 '장갑_손가락' 으로 (손가락이 하나여도)
        self.units = {}
        flat = dict(q=[0.0, 1.0], flex_deg=[0.0, 1.0], ext_deg=[0.0, -1.0], q_full_deg=1.0)
        dz_all = self.load_dz()
        for glove, hand in cfg.gloves:
            for fid in cfg.fingers:
                f = self.rig.add_finger(glove, hand, flat, (lambda t: None) if self.sim else None, fid)
                u = Unit(f, fid, f"{glove}_{fid}", glove, hand)
                if len(cfg.gloves) > 1:
                    u.role = "환자" if glove == cfg.patient else "치료사"
                u.map, u.map_from = self.load_map(glove, fid)
                d = dz_all.get(u.key)
                if self.session and not self.sim and glove == cfg.patient and u.map and u.map.get("session", "") != self.session:
                    self.skipped.append(f"{u.key} ({u.map.get('session') or '코드 없음'}, {u.map.get('date', '')[5:16]})")
                    u.map, u.map_from, d = None, "", None
                # 모터 연결이 지금과 다를 때 만든 지도·데드존은 쓰지 않는다 (스풀이 다른 모터다)
                if not self.sim and u.map and u.map.get("wire", "") != self.wire(glove, fid):
                    self.skipped.append(f"{u.key} (모터 연결이 다를 때 만든 지도, {u.map.get('date', '')[5:16]})")
                    u.map, u.map_from = None, ""
                if not self.sim and d and d.get("wire", "") != self.wire(glove, fid):
                    d = None
                if d:
                    u.dz, u.dz_src = [float(d["flex"]), float(d["ext"])], d.get("src", "")
                self.units[u.key] = u
        self.rig.safety = self.safety
        self.mode, self.msg, self.t = "idle", "대기", 0.0
        if self.skipped:
            self.msg = f"예전 지도 {len(self.skipped)}개는 쓰지 않습니다 (다른 참가자의 것이거나 모터 연결이 다를 때 만든 것) → ② 캘리브레이션부터 하세요"
            print("읽지 않은 지도:", ", ".join(self.skipped))
        self.clock = 0.0
        self.CP = {k: v for k, v, _ in CAL_PARAMS}
        self.v_follow = 2000.0 if self.sim else V_FOLLOW      # (가상 손가락은 스풀이 실제 장갑의 약 3 배 돈다: 지도 폭 1200~1600°)
        self.RP = {k: v for k, v, _ in g2.RUN_PARAMS}
        self.RP.update(ki=KI_TAKE, u_pay=U_PAY, t_hold=T_HOLD, follow=FOLLOW, f_follow=F_FOLLOW, slack=SLACK, refined=REFINED)
        self.RP["use_free"] = 1                               # 늘 '하나의 지도'(m["free"] 자리에 넣어 둔 것)를 따라간다
        self.LP = dict(LINK_DEFAULT)
        self.active, self.learn, self.learn_rows = [], False, {}
        self.link, self.pairs, self.level, self.vis_bad = None, [], 0.0, 0.0
        self.note_pending = None                              # 방금 끝난 환자 실험 블록 (화면이 이것을 보고 기록 창을 띄운다): dict(path, tag, reps, reps_done, ...)
        self.vrec = getattr(cfg, "vrec", VREC_DEFAULT) if getattr(cfg, "vrec", VREC_DEFAULT) in VREC_MODES else VREC_DEFAULT
        self.exp, self.exp_t = None, 0.0                      # 환자 실험 (탭 ⑤): dict(tag, cue [쥐기, 유지, 펴기, 쉬기 초], reps) / 연결이 다 켜진 뒤 지난 시간
        self.qp, self.qpd = NAN, 0.0
        self.cal, self.cal_queue, self.cal_result = None, [], ""
        self.report = ""                                      # 마지막 캘리브레이션 / 데드존 / 지도 다듬기 결과 (화면의 결과 칸)
        self.jog, self.jog_res = None, {}
        self.dzs, self.dz_result = None, ""
        self.rel, self.rel_msg = [], ""
        self.log_fp = self.log_w = None
        self.log_path = ""
        self._hist_t = 0.0
        self.th = threading.Thread(target=lambda: self.rig.loop(self.step), daemon=True)

    # ── 파일 ──
    def map_path(self, glove, fid):
        return os.path.join(self.map_dir, f"{glove}_{fid}.json")

    def wire(self, glove, fid):
        """이 손가락의 모터 연결 표시: 옮겨 단 장갑의 중지면 REWIRE_TAG, 원래 배선이면 ""."""
        return REWIRE_TAG if (glove in self.rewire and fid in REWIRE) else ""

    def load_map(self, glove, fid):
        """(지도, 어디서 읽었나).  이 폴더 → 없으면 1207 폴더(읽기만).  가상 실행은 가상 지도."""
        cands = [(self.map_path(glove, fid), "")]
        if not self.sim:
            cands.append((os.path.join(MAP_FALLBACK, f"{glove}_{fid}.json"), "1207 폴더의 지도"))
        for p, tag in cands:
            if os.path.isfile(p):
                try:
                    with open(p, "r", encoding="utf-8") as fp:
                        return one_map(json.load(fp)), tag
                except (OSError, ValueError) as e:
                    print("지도 읽기 실패:", p, e)
        return (one_map(g2.sim_map()), "가상 지도") if self.sim else (None, "")

    def save_map(self, u):
        os.makedirs(self.map_dir, exist_ok=True)
        u.map["session"] = self.session
        u.map["wire"] = self.wire(u.glove, u.fid)
        with open(self.map_path(u.glove, u.fid), "w", encoding="utf-8") as fp:
            json.dump(u.map, fp, indent=1, ensure_ascii=False)
        u.map_from = ""
        self.keep_copy(self.map_path(u.glove, u.fid), f"{u.glove}_{u.fid}")

    def keep_copy(self, src, tag):
        """지도·데드존을 저장할 때마다 기록 폴더의 maps/ 에 시각을 붙인 사본을 남긴다 (다음 캘리브레이션이 덮어써도 남도록)."""
        if getattr(self.cfg, "no_log", False):
            return
        try:
            d = os.path.join(self.log_dir, "maps")
            os.makedirs(d, exist_ok=True)
            shutil.copy2(src, os.path.join(d, time.strftime("%Y%m%d_%H%M%S") + f"_{tag}.json"))
        except OSError as e:
            print("지도 사본 저장 실패:", e)

    def dz_path(self):
        return os.path.join(self.map_dir, "deadzone.json")

    def load_dz(self):
        try:
            with open(self.dz_path(), "r", encoding="utf-8") as fp:
                return json.load(fp)
        except (OSError, ValueError):
            return {}

    def save_dz(self, u, src):
        u.dz_src = src
        d = self.load_dz()
        d[u.key] = dict(flex=round(u.dz[0], 2), ext=round(u.dz[1], 2), src=src, date=time.strftime("%Y-%m-%d %H:%M:%S"), wire=self.wire(u.glove, u.fid))
        os.makedirs(self.map_dir, exist_ok=True)
        with open(self.dz_path(), "w", encoding="utf-8") as fp:
            json.dump(d, fp, indent=1, ensure_ascii=False)
        self.keep_copy(self.dz_path(), "deadzone")

    def set_dz(self, key, flex, ext):
        """화면에서 직접 고친 값."""
        with self.rig.lock:
            u = self.units[key]
            u.dz = [clamp(float(flex), 0.0, DZ_LIMIT[1]), clamp(float(ext), 0.0, DZ_LIMIT[1])]
            self.save_dz(u, "직접 입력")

    def log_stem(self, name):
        """기록 파일 이름 (확장자 없이, 12/16):  <참가자>_<실험>_trial_<n>_<날짜_시각>
        예) 홍길동_calib_G1_M_trial_2_20261216_143012.  n = 이 참가자 폴더에 있는 같은 실험 기록의 가장 큰 번호 + 1
        (프로그램을 껐다 켜도 이어서 센다). 참가자 칸을 비우면 noname."""
        who = self.session or "noname"
        pat = re.compile("^" + re.escape(f"{who}_{name}_trial_") + r"(\d+)_\d{8}_\d{6}\.csv$")
        n = 0
        try:
            for fn in os.listdir(self.log_dir):
                m = pat.match(fn)
                if m:
                    n = max(n, int(m.group(1)))
        except OSError:
            pass
        return f"{who}_{name}_trial_{n + 1}_" + time.strftime("%Y%m%d_%H%M%S")

    def disk_check(self):
        """기록 폴더가 있는 디스크의 남은 공간 [MB] 을 재 둔다 (화면이 DISK_WARN_MB 아래면 경고를 띄움)."""
        d = self.log_dir
        while d and not os.path.isdir(d):
            d = os.path.dirname(d)
        try:
            self.disk_free_mb = shutil.disk_usage(d or HERE).free / 1e6
        except OSError:
            self.disk_free_mb = None
        if self.disk_free_mb is not None and self.disk_free_mb < DISK_WARN_MB:
            print(f"⚠ 디스크 남은 공간 {self.disk_free_mb:.0f} MB — 기록이 중간에 끊길 수 있습니다. 공간을 비워 주세요.")
        return self.disk_free_mb

    def vision_rec(self, stem):
        """비전 프로그램에 녹화 시작(stem = 기록 이름) / 정지(None) 를 알린다 (12/16).
        새 비전(vision_1213)은 <기록 폴더>/vision/<기록 이름>/ 에 bend.csv(프레임마다 마커 3D·관절 각도), raw_obs.jsonl, screen.mp4 를 남긴다
        (디스크에 여유가 있으면 카메라 원본도). 기존 비전은 1129 폴더의 results/<기록 이름>/ 에 남긴다.
        비전이 꺼져 있으면 아무 일도 일어나지 않는다. 가상 실행에서는 보내지 않는다."""
        if self.sim or not VISION_REC or self.vrec == "off":
            return
        if stem:
            if send_command("rec_start", name=stem, dir=os.path.join(self.log_dir, "vision"),
                            screen=int(self.vrec in ("screen", "full")), frames=int(self.vrec == "full")):
                self.vis_rec = stem
        elif self.vis_rec:
            send_command("rec_stop")
            self.vis_rec = ""

    def open_log(self, name, header):
        self.close_log()
        if getattr(self.cfg, "no_log", False):
            return
        self.log_error = ""
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            self.disk_check()
            stem = self.log_stem(name)
            self.log_path = os.path.join(self.log_dir, stem + ".csv")
            self.log_fp = open(self.log_path, "w", newline="", encoding="utf-8-sig")
            self.log_w = csv.writer(self.log_fp)
            self.log_w.writerow(header)
        except OSError as e:                                  # 디스크가 가득 찼을 때 등: 기록 없이 동작은 계속
            self.log_fail(e)
            return
        self.log_n = 0
        self.save_params()
        self.vision_rec(stem)

    def log_fail(self, e):
        """기록 파일을 쓰지 못함 → 기록만 닫고 제어는 계속한다. 화면 맨 위(창 제목)에 알린다."""
        self.log_error = f"기록 저장 실패: {e}"
        print("⚠", self.log_error)
        try:
            if self.log_fp:
                self.log_fp.close()
        except OSError:
            pass
        self.log_fp = self.log_w = None
        self.vision_rec(None)

    def save_params(self):
        """기록 옆에 그때의 설정 값을 남긴다 (<기록>.params.json). 시작할 때와 끝날 때 쓴다 → 끝날 때의 값이 남는다."""
        if not self.log_fp:
            return
        try:
            with open(self.log_path[:-4] + ".params.json", "w", encoding="utf-8") as fp:
                json.dump(dict(session=self.session, rewire=self.rewire, RP=self.RP, CP=self.CP, LP={k: v for k, v in self.LP.items() if isinstance(v, (int, float, str, bool, dict))}), fp, indent=1, ensure_ascii=False)
        except OSError:
            pass

    def exp_done(self):
        """환자 실험에서 끝까지 마친 반복 수 (동작 안내 기준)."""
        e = self.exp
        if not e:
            return 0
        if e.get("free"):                                     # 과제 1회 기록: 연결이 다 켜진 뒤 조금이라도 진행됐으면 1
            return int(self.exp_t > 0.0)
        per = sum(e["cue"])
        return int(clamp((self.exp_t - EXP_LEAD) // per, 0, int(e["reps"]))) if per > 0 else 0

    def save_trial_note(self, pending, note):
        """블록이 끝난 뒤 화면에서 받은 기록(과제 성공 여부, 통증·피로 호소, 설문 점수, 메모)을 남긴다.
        <기록>.notes.json (그 블록 하나) + <기록 폴더>/<참가자>_trial_notes.csv (블록마다 한 줄씩 쌓임).  돌려주는 값: 오류 글 ("" = 저장됨)"""
        suc = list(note.get("success", []))                  # 반복마다 1 = 성공, 0 = 실패, None = 표시 안 함
        row = dict(saved_at=time.strftime("%Y-%m-%d %H:%M:%S"), file=os.path.basename(pending["path"]), participant=self.session or "noname",
                   tag=pending["tag"], task=pending.get("task", ""), condition=pending["condition"], K=pending["K"], B=pending["B"], f_max=pending["f_max"],
                   duration_s=round(float(pending.get("duration_s", 0.0)), 1), reps=pending["reps"], reps_done=pending["reps_done"],
                   success=" ".join("-" if v is None else str(int(v)) for v in suc),
                   n_success=sum(1 for v in suc if v == 1), n_fail=sum(1 for v in suc if v == 0), n_unmarked=sum(1 for v in suc if v is None),
                   pain_complaint=int(bool(note.get("pain"))), fatigue_complaint=int(bool(note.get("fatigue"))), interrupted=int(bool(note.get("interrupted"))),
                   memo=str(note.get("memo", "")).replace("\r", " ").replace("\n", " ").strip())
        for k, _ in NOTE_SURVEY:
            v = note.get(k)
            row[k] = "" if v is None else v
        try:
            with open(pending["path"][:-4] + ".notes.json", "w", encoding="utf-8") as fp:
                json.dump(dict(row, success=suc, survey_labels=dict(NOTE_SURVEY), survey_scale="0~10, 빈칸 = 묻지 않음"), fp, indent=1, ensure_ascii=False)
            table = os.path.join(os.path.dirname(pending["path"]), f"{self.session or 'noname'}_trial_notes.csv")
            new = not os.path.isfile(table)
            with open(table, "a", newline="", encoding="utf-8-sig") as fp:
                w = csv.writer(fp)
                if new:
                    w.writerow(NOTE_COLS)
                w.writerow([row[c] for c in NOTE_COLS])
        except OSError as e:
            self.log_error = f"블록 기록 저장 실패: {e}"
            print("⚠", self.log_error)
            return self.log_error
        return ""

    def close_log(self):
        if self.log_fp and self.exp and self.mode in ("zero", "pre", "free"):      # 환자 실험 블록이 끝남 → 화면이 기록 창을 띄우게 알린다
            L = self.LP
            self.note_pending = dict(path=self.log_path, tag=self.exp["tag"], condition="bi" if int(L["two_way"]) else "uni", K=L["K"], B=L["B"], f_max=L["f_max"],
                                     reps=int(self.exp["reps"]), reps_done=self.exp_done(), task=self.exp.get("task", ""), label=self.exp.get("label", ""),
                                     free=bool(self.exp.get("free")), duration_s=self.exp_t)      # duration_s = 연결이 다 켜진 뒤 '과제 끝' 까지
            self.exp = None
        if self.log_fp:
            self.save_params()
            try:
                self.log_fp.close()
            except OSError as e:
                self.log_error = f"기록 저장 실패: {e}"
                print("⚠", self.log_error)
        self.log_fp = self.log_w = None
        self.vision_rec(None)

    def write(self, row):
        if self.log_w:
            try:
                self.log_w.writerow([f"{v:.4f}" if isinstance(v, float) else v for v in row])
                self.log_n += 1
                if self.log_n % 200 == 0:                     # 약 2 초마다 디스크로 (프로그램이 갑자기 꺼져도 그 전까지는 남도록)
                    self.log_fp.flush()
            except (OSError, ValueError) as e:                # 디스크가 가득 참 등 → 제어 스레드가 멈추지 않게
                self.log_fail(e)

    # ── 공통 ──
    def start(self):
        self.th.start()

    def safety(self):
        for u in self.units.values():
            for i, (m, n) in enumerate(((u.f.flex, "FLEX"), (u.f.ext, "EXT"))):
                if abs(m.vel) > OVERSPEED:
                    return f"{u.label} {n} 스풀 과속 {abs(m.vel):.0f}°/s"
                # 스풀이 돈 양: 0점을 잡는 단계(캘리·자유 움직임)는 0점에서부터, 0점을 안 잡는 단계(동작 확인·데드존)는 시작한 자리에서부터
                if self.mode in ("calib", "pre", "free"):
                    travel = abs(m.deg)
                elif self.mode == "jog" and self.jog and u.key in self.jog["ref"]:
                    travel = abs(m.deg - self.jog["ref"][u.key][i])
                elif self.mode == "dz" and self.dzs and self.dzs["ref"] and u is self.dzs["units"][self.dzs["i"]]:
                    travel = abs(m.deg - self.dzs["ref"][i])
                else:
                    travel = 0.0
                if travel > SPOOL_LIMIT:
                    return f"{u.label} {n} 스풀이 너무 많이 돎 ({travel:.0f}°)"
        return None

    def set_human(self, key, fn):
        """(가상 손가락) 사람이 가려는 굽힘 fn(t). None 을 돌려주면 힘을 뺀 손."""
        if self.sim:
            u = self.units[key]
            r = self.rig.rigs[(u.hand, u.fid)]
            t0, q0 = r.t, r.q

            def human(t):
                # 가상 손이 지금 자세에서 새 움직임으로 순간이동하지 않게 처음 3 초는 이어 붙인다
                # (순간이동하면 줄이 한 번에 딸려 나가 '스풀 과속' 안전 정지가 걸린다 — 실제 손은 그렇게 못 움직인다)
                v = fn(t - t0)
                return v if v is None else q0 + (v - q0) * min(1.0, (t - t0) / 3.0)
            r.human = human

    def busy(self):
        return self.mode != "idle"

    def stop(self, msg="정지"):
        """걸려 있던 힘을 천천히 내린 뒤 대기로. (비상정지는 rig.stop → 즉시 0)"""
        with self.rig.lock:
            was = self.mode
            if was in ("idle", "release"):
                return
            if was == "free" and self.learn:
                msg = self.finish_learn()
            self.learn = False
            self.cal_queue = []
            self.close_log()
            self.level = 0.0
            for u in self.units.values():
                u.link = None
                u.fv = u.F_k = u.F_dz = 0.0
            self.rel = [[m, m.applied_N] for u in self.units.values() for m in (u.f.flex, u.f.ext) if abs(m.applied_N) > 0.02]
            self.rel_msg = msg
            self.mode, self.msg = ("release", msg + " (힘 내리는 중)") if self.rel else ("idle", msg)

    def halt(self, msg="대기"):
        """바로 대기로 (힘을 내리는 단계 없이). 비상정지와 '정지 해제' 가 쓴다 → 정지를 풀었을 때 하던 동작이 저절로 이어지지 않는다."""
        with self.rig.lock:
            self.learn = False
            self.cal_queue, self.rel = [], []
            self.close_log()
            self.level = 0.0
            for u in self.units.values():
                u.learn = False
                u.link = None
                u.fv = u.F_k = u.F_dz = 0.0
            self.mode, self.msg = "idle", msg

    def close(self):
        with self.rig.lock:
            self.close_log()
            self.mode = "idle"
        self.rig.running = False
        if self.th.is_alive():
            self.th.join(timeout=2.0)
        self.rig.close()

    # ── 비전 요약 (화면용) ──
    def vision_snapshot(self):
        """{"hz", "age", "has_mk", "hands": {"H1": {"seen", "back", "fingers": {"index": {"deg", "st": [...], "names": [...]}}}}}
        st: 0 = 보임, 1 = 잠깐 가려짐, 2 = 안 보임.  새 비전(vision_1213)이면 마커별, 기존 비전이면 관절별(est).
        손가락의 est = 각도가 추정값인가 (모터 쪽은 추정값을 쓰지 않는다), 손의 sign = 굽힘 방향을 알아냈는가 (새 비전만, 모르면 None)."""
        rx = self.rig.rx
        cur = getattr(rx, "latest", None)
        out = dict(hz=getattr(rx, "hz", 0.0), age=None, has_mk=False, hands={})
        if cur is None:
            return out
        msg = cur[0]
        out["age"] = time.time() - msg.get("t", cur[1])
        mk = msg.get("mk")
        out["has_mk"] = mk is not None
        for hn, fs in msg.get("hands", {}).items():
            hm = (mk or {}).get(hn)
            H = dict(seen=True, back=None, sign=None, locked=None, reorder=None, fingers={})
            for fk, js in JOINTS.items():
                d = fs.get(fk)
                if d is None:
                    continue
                rel = [v for v in d.get("rel", []) if v is not None]
                tot = sum(rel) if len(rel) == len(js) else None
                if hm is not None:
                    names, stt = list(js) + ["끝"], list(hm.get(fk, []))
                else:
                    names = list(js)
                    stt = [2 if v is None else (1 if e else 0) for v, e in zip(d.get("rel", []), d.get("est", []))]
                if stt and all(v >= 2 for v in stt):
                    tot = None                                  # 마커가 하나도 안 보이면 남아 있던 옛 각도는 보여 주지 않는다
                H["fingers"][fk] = dict(deg=tot, st=stt, names=names, est=bool(any(d.get("est", []))))
            if hm is not None:
                H["seen"], H["back"], H["sign"] = bool(hm.get("seen", 1)), hm.get("back"), hm.get("sign")
                if hm.get("locked") is not None:              # 손가락별: 마커 순서를 등록(O)했는가 / 순서를 다시 매긴 횟수 (vision_1213 의 FINGERS 순서 = 엄지, 검지, 중지)
                    H["locked"] = dict(zip(("thumb", "index", "middle"), hm["locked"]))
                    H["reorder"] = dict(zip(("thumb", "index", "middle"), hm.get("reorder", [0, 0, 0])))
            else:
                H["seen"] = any(s < 2 for f in H["fingers"].values() for s in f["st"]) if H["fingers"] else False
            out["hands"][hn] = H
        return out

    @staticmethod
    def vision_why(u):
        """이 손가락의 비전 값을 못 쓰는 이유 (화면용, 짧게). 쓸 수 있으면 ""."""
        e = u.f.est
        if e.ok:
            return ""
        w = getattr(e, "why", "") or ""
        for key, txt in (("안 켜져", "비전 꺼짐"), ("멈춤", "비전 멈춤"), ("가 없음", "비전에 이 손이 없음"), ("아직 없음", "손·마커가 안 보임"),
                         ("추정", "마커 가려짐 또는 굽힘 방향 학습 전"), ("범위", "값이 범위 밖")):
            if key in w:
                return txt
        return "비전 없음"

    # ═══════════════════════════════════════════════════ ① 동작 확인
    def start_jog(self, keys, act, T):
        """act: "flex" 굽히기 | "ext" 펴기 | "release" 힘 빼기 | "auto" 자동 점검"""
        with self.rig.lock:
            if self.rig.estop:
                return
            us = [self.units[k] for k in keys if k in self.units]
            if self.mode == "jog" and self.jog["act"] != "auto" and act != "auto":
                self.jog.update(act=act, T=clamp(T, 0.5, JOG_TMAX), t=0.0)          # 누르는 동안: 같은 손가락들에 계속
                self.msg = {"flex": "굽히는 중 (FLEX 당김)", "ext": "펴는 중 (EXT 당김)", "release": "힘 빼는 중"}[act]
                return
            if self.mode != "idle":
                self.msg = "먼저 '정지' 또는 '힘 빼기'"
                return
            if not us or act == "release":
                self.msg = "손가락을 고르세요" if not us else "대기"
                return
            self.jog = dict(units=us, act=act, T=clamp(T, 0.5, JOG_TMAX), t=0.0, i=0, ph="takeup", pt=0.0, Tc=0.0, hold=0.0, r={},
                            cur={u.key: [0.0, 0.0] for u in us}, ref={u.key: (u.f.flex.deg, u.f.ext.deg) for u in us},
                            boost={u.key: dict(boost=0.0) for u in us})
            if act == "auto":
                for u in us:
                    self.jog_res.pop(u.key, None)
            self.open_log("check", ["t", "unit", "act", "phase", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "vision_deg", "vision_ok"])
            self.mode, self.t = "jog", 0.0
            self.msg = "자동 점검 시작 — 힘 빼고 가만히" if act == "auto" else {"flex": "굽히는 중 (FLEX 당김)", "ext": "펴는 중 (EXT 당김)"}[act]

    def pay_flex(self, u, ref_deg, dt, st):
        """FLEX 스풀을 ref_deg 자리까지 풀어 주는 지령 (≤ 0).  FLEX 스풀은 0 N 으로 놓아도 그 자리에 남는다 → 안 풀면 EXT 가 FLEX 모터를 끌고 가야 한다.
        (f2_ramp 와 같은 규칙: 멈춰 있으면 힘을 조금씩 더하고(+0.6 N 까지), 풀리는 속도가 PAY_SPEED 에 가까워지면 줄인다)"""
        e = u.f.flex.deg - (ref_deg + 5.0)
        if e <= 0:
            st["boost"] = 0.0
            return 0.0
        v = max(0.0, -u.f.flex.vel)
        st["boost"] = min(0.6, st["boost"] + 0.6 * dt) if (v < 200.0 and e > 20.0) else max(0.0, st["boost"] - 2.0 * dt)
        return -(PAY_N * min(1.0, e / 60.0) + st["boost"]) * max(0.0, 1.0 - v / PAY_SPEED)

    def step_jog(self, dt):
        j = self.jog
        j["t"] += dt
        if j["act"] == "auto":
            return self.step_jog_auto(dt)
        busy = False
        for u in j["units"]:
            Tf, Te = j["cur"][u.key]
            rf = j["ref"][u.key][0]
            tf = j["T"] if j["act"] == "flex" else 0.0
            te = j["T"] if j["act"] == "ext" else 0.0
            if Te > 0.2:
                tf = min(tf, Tf)                               # 반대쪽을 먼저 내린 뒤에 올린다 (두 텐던이 같이 당기지 않게)
            if Tf > 0.2:
                te = min(te, Te)
            Tf, Te = ramp(Tf, tf, JOG_UP * dt, JOG_DOWN * dt), ramp(Te, te, JOG_UP * dt, JOG_DOWN * dt)
            j["cur"][u.key] = [Tf, Te]
            fN = Tf
            if Tf <= 0.0 and ((j["act"] == "ext" and Te >= 0.5) or j["act"] == "release"):
                fN = self.pay_flex(u, rf, dt, j["boost"][u.key])
            u.f.flex.target_N, u.f.ext.target_N = fN, Te
            busy = busy or Tf > 0 or Te > 0 or (fN < 0 and u.f.flex.deg > rf + 40.0)
            self.write([self.t, u.key, j["act"], "", fN, Te, u.f.flex.deg, u.f.ext.deg, u.vis.deg, int(u.vok)])
        if j["act"] == "release" and (not busy or j["t"] > 10.0):
            self.close_log()
            self.mode, self.msg = "idle", "힘을 뺐습니다"

    def step_jog_auto(self, dt):
        """손가락 하나씩: 늘어짐 감기 → EXT 로 폄 → FLEX 로 굽힘 → EXT 로 다시 폄.  스풀이 돌았는지, 손가락(비전)이 움직였는지 적는다."""
        j = self.jog
        u = j["units"][j["i"]]
        f, T, ph, r = u.f, j["T"], j["ph"], j["r"]
        j["pt"] += dt
        fN = eN = 0.0
        vd = u.vis.deg if u.vok else NAN

        def go(p):
            j.update(ph=p, pt=0.0, hold=0.0)

        if ph == "takeup":
            fN = eN = min(T_CAL, T_CAL * j["pt"] / 1.5)
            self.msg = f"{u.label}: 늘어짐 감는 중 — 힘 빼고 가만히"
            if j["pt"] > 2.5 and max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0:
                r.clear()
                r.update(f0=f.flex.deg, e0=f.ext.deg)
                j["Tc"] = 0.0
                go("ext1")
        elif ph in ("ext1", "flex", "ext2"):
            j["Tc"] = min(T, j["Tc"] + JOG_UP * dt)
            if ph == "flex":
                fN = j["Tc"]
                self.msg = f"{u.label}: 굽히는 중 (FLEX {j['Tc']:.1f} N)"
            else:
                eN = j["Tc"]
                if ph == "ext2" and eN >= 0.5:
                    fN = self.pay_flex(u, r["f0"], dt, j["boost"][u.key])
                self.msg = f"{u.label}: 펴는 중 (EXT {j['Tc']:.1f} N)"
            if j["Tc"] >= T:
                j["hold"] += dt
            if j["hold"] >= 1.5:
                n = {"ext1": "1", "flex": "2", "ext2": "3"}[ph]
                r.update({"f" + n: f.flex.deg, "e" + n: f.ext.deg, "v" + n: vd})
                go(ph + "_rel")
        elif ph in ("ext1_rel", "flex_rel", "ext2_rel"):
            j["Tc"] = max(0.0, j["Tc"] - JOG_DOWN * dt)
            if ph == "flex_rel":
                fN = j["Tc"]
            else:
                eN = j["Tc"]
            self.msg = f"{u.label}: 힘 내리는 중"
            if j["Tc"] <= 0.0 and j["pt"] > 0.8:
                if ph == "ext1_rel":
                    go("flex")
                elif ph == "flex_rel":
                    go("ext2")
                else:
                    self.jog_res[u.key] = self.jog_result(r)
                    j["i"] += 1
                    if j["i"] >= len(j["units"]):
                        self.close_log()
                        ok = all(self.jog_res[x.key]["ok"] for x in j["units"])
                        self.mode, self.msg = "idle", "자동 점검 끝: " + ("모두 정상" if ok else "확인할 항목이 있습니다 (표를 보세요)")
                        return
                    go("takeup")
        f.flex.target_N, f.ext.target_N = fN, eN
        self.write([self.t, u.key, "auto", ph, fN, eN, f.flex.deg, f.ext.deg, vd, int(u.vok)])

    @staticmethod
    def jog_result(r):
        """자동 점검 한 손가락의 결과.  FLEX 로 당겼을 때 FLEX 스풀이 감겼나 / 손가락이 굽었나(비전) / EXT 로 당겼을 때 EXT 스풀이 감겼나 / 손가락이 펴졌나."""
        d_f = r["f2"] - r["f1"]                                # 굽히는 동안 FLEX 스풀이 감긴 양
        d_e = r["e3"] - r["e2"]                                # 다시 펴는 동안 EXT 스풀이 감긴 양
        vis = all(r[k] == r[k] for k in ("v1", "v2", "v3"))
        bend = r["v2"] - r["v1"] if vis else NAN
        back = r["v2"] - r["v3"] if vis else NAN
        out = dict(flex_spool=d_f, ext_spool=d_e, bend=bend, back=back, vis=vis,
                   flex_ok=d_f > 100.0, ext_ok=d_e > 100.0, bend_ok=vis and bend >= 20.0, back_ok=vis and bend >= 20.0 and back >= 0.6 * bend)
        out["ok"] = out["flex_ok"] and out["ext_ok"] and out["bend_ok"] and out["back_ok"]
        return out

    # ═══════════════════════════════════════════════════ ② 캘리브레이션 (지도 + 데드존)
    def start_calib(self, keys):
        """고른 손가락을 차례로."""
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return
            q = [k for k in keys if k in self.units]
            if not q:
                self.msg = "손가락을 고르세요"
                return
            self.cal_queue = q[1:]
            self.cal_result = self.report = ""
            self._begin_calib(q[0])

    def _begin_calib(self, key):
        u = self.units[key]
        self.cal = dict(u=u, ph="takeup", t=0.0, T=0.0, cyc=0, rows=[], vbuf=collections.deque(maxlen=7), v=NAN, hold=[], holds=[],
                        v_open=0.0, f_zero=0.0, e_zero=0.0, cap_t=0.0, rest_t=0.0, pre="pull", lead_x=0.0, vhist=collections.deque(),
                        v_ext0=0.0, f_ext0=0.0, v_hold=0.0, open_t=0.0, table=[], result="", ramp=dict(flex=[], ext=[]))
        self.set_human(key, lambda t: None)
        self.open_log(f"calib_{u.key}", ["t", "phase", "cycle", "T", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "flex_vel", "ext_vel", "vision_deg", "vision_ok"])
        self.mode, self.t, self.msg = "calib", 0.0, f"{u.label}: 손가락을 편 채 힘을 빼세요 (늘어짐 감는 중)"

    def step_calib(self, dt):
        """glove_v2.Core.step_calib 와 같은 순서 (2026-12-07 에 장갑에서 쓴 것). 더한 것: 장력을 올리는 동안의 (장력, 비전 각도)를 따로 모은다 → 데드존."""
        c, P = self.cal, self.CP
        u = c["u"]
        f, est = u.f, u.f.est
        c["t"] += dt
        if est.ok and (not c["vbuf"] or est.raw_deg != c["vbuf"][-1]):
            c["vbuf"].append(est.raw_deg)
            c["v"] = statistics.median(c["vbuf"])
        ph, fN, eN = c["ph"], 0.0, 0.0
        n_all = int(P["warmup"]) + int(P["reps"])
        tag = f"{u.label} {c['cyc']}/{n_all}" + (" (연습)" if 0 < c["cyc"] <= int(P["warmup"]) else "")

        def go(p, msg=None):
            c.update(ph=p, t=0.0)
            if msg:
                self.msg = msg

        if ph == "takeup":
            fN = eN = min(T_CAL, T_CAL * c["t"] / 1.5)
            if c["t"] > 2.5 and max(abs(f.flex.vel), abs(f.ext.vel)) < 20.0:
                f.flex.zero()
                f.ext.zero()
                c.update(T=0.0, cap_t=0.0, rest_t=0.0, pre="pull")
                go("pre_ext", f"{u.label}: 먼저 펴는 중 (편 자세 기준 만들기) — 힘 빼고 가만히")
        elif ph == "pre_ext":
            t_pre = clamp(P.get("t_pre", 2.0), 0.5, max(0.5, P["t_ext"]))        # 살살: 기본 2 N 까지만, 거기서 1 초만 (예전: 5.5 N 에서 3 초)
            if c["pre"] == "pull":
                c["T"] = min(t_pre, c["T"] + P["rate"] * dt)
                c["cap_t"] = c["cap_t"] + dt if c["T"] >= t_pre else 0.0
                self.msg = f"{u.label}: 먼저 살살 펴는 중 (EXT {c['T']:.1f} N) — 힘 빼고 가만히.  스스로 못 펴는 손은 옆에서 펴서 잡아 주세요"
                if c["cap_t"] >= min(1.0, P["hold"]):
                    c["pre"] = "release"
            else:
                c["T"] = max(0.0, c["T"] - P["release"] * dt)
                c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
                if c["T"] <= 0:
                    self.msg = f"{u.label}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤의 자세가 '편 자세(굽힘 0)' 가 됩니다. 그 뒤 굽힘 (잡아 주던 손은 그때 놓기)"
                if c["rest_t"] >= P["rest"]:
                    if not est.ok:
                        self.msg = "비전 기다리는 중: " + est.why
                    else:
                        c.update(f_zero=f.flex.deg, e_zero=f.ext.deg, v_open=c["v"])
                        go("next")
            eN = c["T"]
        elif ph == "next":
            if c["cyc"] >= n_all:
                self.finish_calib()
                return
            c["cyc"] += 1
            c.update(T=0.0, cap_t=0.0, rest_t=0.0, hold=[])
            go("flex")
        elif ph == "flex":
            self.msg = f"{tag}: 굽히는 중 (FLEX {c['T']:.1f} N) — 힘 빼고 가만히"
            c["T"] = min(P["t_flex"], c["T"] + P["rate"] * dt)
            fN = c["T"]
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_flex"] else 0.0
            if est.ok and c["cap_t"] > 0:
                c["hold"].append(est.raw_deg)
            if est.ok and c["cap_t"] <= 0 and c["cyc"] > int(P["warmup"]):
                c["ramp"]["flex"].append((c["T"], est.raw_deg))
            if c["cap_t"] >= P["hold"] or f.flex.deg - c["f_zero"] > 3000:
                c["v_hold"] = statistics.median(c["hold"]) if len(c["hold"]) >= 10 else c["v"]
                c["holds"].append(c["v_hold"])
                go("flex_release", f"{tag}: 천천히 푸는 중")
        elif ph == "flex_release":
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            fN = c["T"]
            c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
            if c["T"] <= 0:
                self.msg = f"{tag}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤 폄"
            if c["rest_t"] >= P["rest"]:
                c["vhist"].clear()
                c.update(T=0.0, cap_t=0.0, rest_t=0.0, open_t=0.0, lead_x=0.0, v_ext0=c["v"], f_ext0=f.flex.deg - c["f_zero"])
                go("ext")
        elif ph == "ext":
            self.msg = f"{tag}: 펴는 중 (EXT {c['T']:.1f} N) — 힘 빼고 가만히"
            c["T"] = min(P["t_ext"], c["T"] + P["rate"] * dt)
            eN = c["T"]
            rom = max(20.0, c["v_hold"] - c["v_open"])
            above = f.flex.deg - c["f_zero"]
            left = min(1.0, max(0.0, (c["v"] - c["v_open"]) / max(15.0, c["v_ext0"] - c["v_open"])))
            floor_f = max(-40.0, c["f_ext0"] * left - P["pay_lead"] - c["lead_x"])
            c["vhist"].append((c["t"], c["v"]))
            while len(c["vhist"]) > 2 and c["t"] - c["vhist"][0][0] > 0.4:
                c["vhist"].popleft()
            moving = (c["vhist"][0][1] - c["v"]) >= 2.0
            still_bent = (c["v"] - c["v_open"]) > 0.12 * rom
            if still_bent and not moving and c["T"] >= 2.0:
                c["lead_x"] = min(700.0, c["lead_x"] + 150.0 * dt)
            if P["pay_flex"] > 0 and still_bent and c["T"] >= 0.5 and above > floor_f:
                fN = -P["pay_flex"]
            if est.ok and c["T"] < P["t_ext"] and c["cyc"] > int(P["warmup"]):
                c["ramp"]["ext"].append((c["T"], est.raw_deg))
            opened = est.ok and (est.raw_deg - c["v_open"]) <= 0.12 * rom
            c["open_t"] = c["open_t"] + dt if opened else 0.0
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_ext"] else 0.0
            if (c["open_t"] >= 0.5 and c["t"] > 1.5) or (c["cap_t"] >= P["hold"] and not moving) or c["cap_t"] >= 15.0:
                go("ext_release", f"{tag}: 천천히 푸는 중")
        elif ph == "ext_release":
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            eN = c["T"]
            c["rest_t"] = c["rest_t"] + dt if c["T"] <= 0 else 0.0
            if c["T"] <= 0:
                self.msg = f"{tag}: 두 텐던 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 쉼"
                if f.flex.deg - c["f_zero"] > 40.0:
                    fN = -max(P["pay_flex"], 0.35)
                if f.ext.deg - c["e_zero"] > 40.0:
                    eN = -0.35
            if c["rest_t"] >= P["rest"]:
                rom = max(20.0, c["v_hold"] - c["v_open"])
                c["table"].append((c["cyc"], c["v_open"], c["v_hold"], c["v"], 100.0 * (c["v"] - c["v_open"]) / rom))
                go("next")
        f.flex.target_N, f.ext.target_N = fN, eN
        slack_wind = ph == "ext" and (c["T"] < 1.0 or abs(f.ext.vel) > 300.0)
        if ph in ("flex", "flex_release", "ext") and est.ok and c["cyc"] > int(P["warmup"]) and not slack_wind:
            c["rows"].append(({"flex": "flex", "flex_release": "rel", "ext": "ext"}[ph], est.raw_deg, f.flex.deg, f.ext.deg))
        self.write([self.t, ph, c["cyc"], c["T"], fN, eN, f.flex.deg, f.ext.deg, f.flex.vel, f.ext.vel, est.raw_deg if est.raw_deg == est.raw_deg else "", int(est.ok)])

    def finish_calib(self):
        c = self.cal
        u = c["u"]
        res_path = (self.log_path[:-4] + ".result.txt") if self.log_fp else None
        self.close_log()
        lines = [f"■ {u.label}", "회 | 편 자세 | 최대 굽힘 | 폄 뒤 | 남은 굽힘"] + [f"{a:2d} | {b:6.0f}° | {d:7.0f}° | {e:4.0f}° | {g:4.0f}%" for a, b, d, e, g in c["table"]]
        rec = c["holds"][int(self.CP["warmup"]):]
        m, why = (None, f"기록 {len(c['rows'])}개 (비전 확인)") if (len(c["rows"]) < 200 or not rec) else g2.build_map(c["rows"], c["v_open"], statistics.median(rec))
        if m is None:
            lines.append("실패: " + why)
            self.msg = f"{u.label} 캘리브레이션 실패: {why}"
        else:
            m.update(glove=u.glove, finger=u.fid, hand=u.hand, params=dict(self.CP), sim=self.sim)
            was_refined = ((u.map or {}).get("one") or {}).get("src") == "refined"
            u.map = one_map(m)
            self.save_map(u)
            o = m["one"]
            gap_f = statistics.median(a - b for a, b in zip(m["flex_F"], m["ext_F"]))
            gap_e = statistics.median(b - a for a, b in zip(m["flex_E"], m["ext_E"]))
            lines += [f"굽힘 범위 {m['q_zero_deg']:.0f} ~ {m['q_zero_deg'] + m['q_full_deg']:.0f}°",
                      f"지도 (편 자세 → 다 굽힘):  FLEX {o['F'][0]:.0f} → {o['F'][-1]:.0f}°,   EXT {o['E'][0]:.0f} → {o['E'][-1]:.0f}°",
                      f"참고: 세게 당기는 동안에는 FLEX {gap_f:+.0f}°, EXT {gap_e:+.0f}° 더 감겼음 (늘어난 몫 → 지도에 안 씀)"]
            if was_refined:
                lines.append("※ 전에 다듬은 지도는 새 캘리브레이션 지도로 바뀌었습니다 → 필요하면 '② 지도 다듬기' 를 다시")
            # 데드존: 장력을 올리는 동안 굽힘이 범위의 5 % 넘게 변한 첫 장력
            full = m["q_full_deg"]
            got = []
            for i, (side, sgn) in enumerate((("flex", 1.0), ("ext", -1.0))):
                v = onset([(T, (deg - c["v_open"]) / full) for T, deg in c["ramp"][side]], sgn)
                if v is not None:
                    u.dz[i] = v
                    got.append(f"{side.upper()} {v:.1f} N")
                else:
                    got.append(f"{side.upper()} 못 잼 → {u.dz[i]:.1f} N 그대로" + (" (FLEX 를 풀자 손가락이 이미 거의 펴짐)" if side == "ext" else ""))
            self.save_dz(u, "캘리브레이션 " + time.strftime("%m-%d %H:%M"))
            lines.append("움직이기 시작하는 장력(데드존): " + ",  ".join(got))
            lines.append("저장: " + self.map_path(u.glove, u.fid))
            self.msg = f"{u.label} 캘리브레이션 끝"
        c["result"] = "\n".join(lines)
        if res_path:                                          # 12/14 오전: 실패 이유가 화면에만 뜨고 남지 않았다 → 기록 옆에 글로 남긴다
            try:
                with open(res_path, "w", encoding="utf-8") as fp:
                    fp.write(time.strftime("%Y-%m-%d %H:%M:%S") + (f"  참가자 {self.session}" if self.session else "") + "\n" + c["result"] + "\n")
            except OSError:
                pass
        self.cal_result = (self.cal_result + "\n\n" if self.cal_result else "") + c["result"]
        self.report = self.cal_result
        if self.cal_queue and m is not None:
            self._begin_calib(self.cal_queue.pop(0))
        else:
            self.cal_queue = []
            self.mode = "idle"

    # ── 데드존만 다시 재기 ──
    def start_dz(self, keys, t_max=5.5, rate=0.5):
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return
            us = [self.units[k] for k in keys if k in self.units and self.units[k].map]
            if not us:
                self.msg = "지도가 있는 손가락을 고르세요 (지도가 없으면 먼저 ① 캘리브레이션)"
                return
            self.dzs = dict(units=us, i=0, ph="rest0", pt=0.0, T=0.0, t_max=clamp(t_max, 2.0, 7.0), rate=clamp(rate, 0.2, 1.0),
                            rows=dict(flex=[], ext=[]), ref=None, boost=dict(boost=0.0), top=0.0, base=[])
            self.dz_result = self.report = ""
            for u in us:
                self.set_human(u.key, lambda t: None)
            self.open_log("deadzone", ["t", "unit", "phase", "T", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "q_vis", "vision_ok"])
            self.mode, self.t, self.msg = "dz", 0.0, "데드존 재기 — 손을 편 채 힘을 빼고 가만히"

    def step_dz(self, dt):
        s = self.dzs
        u = s["units"][s["i"]]
        f, ph = u.f, s["ph"]
        s["pt"] += dt
        fN = eN = 0.0
        qv = u.qv_now()

        def go(p):
            s.update(ph=p, pt=0.0, top=0.0)

        if ph in ("rest0", "rest1"):
            self.msg = f"{u.label}: 힘 빼고 가만히 — {max(0.0, 2.0 - s['pt']):.0f}초 뒤 {'굽히는' if ph == 'rest0' else '펴는'} 쪽"
            if s["pt"] >= 2.0:
                if ph == "rest0":
                    s["ref"] = (f.flex.deg, f.ext.deg)
                    s["rows"] = dict(flex=[], ext=[])
                s.update(T=0.0, base=[])
                go("flex" if ph == "rest0" else "ext")
        elif ph in ("flex", "ext"):
            sgn = 1.0 if ph == "flex" else -1.0
            s["T"] = min(s["t_max"], s["T"] + s["rate"] * dt)
            if ph == "flex":
                fN = s["T"]
            else:
                eN = s["T"]
            self.msg = f"{u.label}: {'굽히는' if ph == 'flex' else '펴는'} 쪽 장력 올리는 중 ({s['T']:.1f} N) — 힘 빼고 가만히"
            if qv == qv:
                s["rows"][ph].append((s["T"], qv))
                if 0.2 <= s["T"] <= 1.0:
                    s["base"].append(qv)
            moved = sgn * (qv - statistics.median(s["base"])) if (len(s["base"]) >= 10 and qv == qv) else 0.0
            s["top"] = s["top"] + dt if (moved >= 0.15 or s["T"] >= s["t_max"]) else 0.0       # 충분히 움직였으면(15 %) 더 올리지 않는다
            if s["top"] >= (0.3 if moved >= 0.15 else 1.0):
                go("down_" + ph)
        elif ph in ("down_flex", "down_ext"):
            s["T"] = max(0.0, s["T"] - JOG_DOWN * dt)
            if ph == "down_flex":
                fN = s["T"]
            else:
                eN = s["T"]
            self.msg = f"{u.label}: 장력 내리는 중"
            if s["T"] <= 0.0 and s["pt"] > 0.5:
                if ph == "down_flex":
                    s["boost"]["boost"] = 0.0
                    go("pay")
                else:
                    self._finish_dz_unit(u)
                    return
        elif ph == "pay":
            fN = self.pay_flex(u, s["ref"][0], dt, s["boost"])
            self.msg = f"{u.label}: FLEX 텐던 푸는 중"
            if s["pt"] >= 8.0 or f.flex.deg <= s["ref"][0] + 30.0:
                go("rest1")
        f.flex.target_N, f.ext.target_N = fN, eN
        self.write([self.t, u.key, ph, s["T"], fN, eN, f.flex.deg, f.ext.deg, qv, int(u.vok)])

    def _finish_dz_unit(self, u):
        s = self.dzs
        got = []
        for i, (side, sgn) in enumerate((("flex", 1.0), ("ext", -1.0))):
            v = onset(s["rows"][side], sgn)
            if v is not None:
                got.append(f"{side.upper()} {u.dz[i]:.1f} → {v:.1f} N")
                u.dz[i] = v
            else:
                got.append(f"{side.upper()} 못 잼 ({len(s['rows'][side])}개 기록, 손가락이 10 % 넘게 움직이지 않음) → {u.dz[i]:.1f} N 그대로")
        self.save_dz(u, "다시 잼 " + time.strftime("%m-%d %H:%M"))
        self.dz_result = (self.dz_result + "\n" if self.dz_result else "") + f"■ {u.label}: " + ",  ".join(got)
        self.report = "데드존 다시 잰 결과 (굽힘이 범위의 5 % 넘게 변하기 시작한 장력)\n" + self.dz_result
        s["i"] += 1
        if s["i"] >= len(s["units"]):
            self.close_log()
            self.mode, self.msg = "idle", "데드존 재기 끝"
        else:
            s.update(ph="rest0", pt=0.0, T=0.0)

    # ═══════════════════════════════════════════════════ ③ 자유 움직임 / ④ 양방향
    def cue_state(self):
        """환자 실험의 동작 안내: (번호, 이름, 그 단계의 남은 시간, 몇 번째, 모두 몇 번).  번호: 0 준비·쉬기, 1 쥐기, 2 유지, 3 펴기, 9 끝.  실험이 아니면 None.
        과제 1회 기록(free)에서는 안내가 없다: 연결이 다 켜지기 전 (0, "준비", 0, 0, 1), 켜진 뒤 (5, 과제 이름, 지난 시간, 1, 1)."""
        e = self.exp
        if not e or self.mode not in ("zero", "pre", "free"):
            return None
        if e.get("free"):
            return (5, e.get("label") or "과제", self.exp_t, 1, 1) if self.exp_t > 0.0 else (0, "준비", 0.0, 0, 1)
        lead, cue, reps = EXP_LEAD, e["cue"], int(e["reps"])
        t = self.exp_t - lead
        if self.mode != "free" or t < 0:
            return 0, "준비", (lead - self.exp_t) if self.mode == "free" else lead, 0, reps
        per = sum(cue)
        k = int(t // per)
        if k >= reps:
            return 9, "끝", 0.0, reps, reps
        x = t - k * per
        for code, (name, d) in enumerate(zip(("쥐기", "유지", "펴기", "쉬기"), cue), start=1):
            if x < d:
                return (0 if code == 4 else code), name, d - x, k + 1, reps
            x -= d
        return 0, "쉬기", 0.0, k + 1, reps

    def start_free(self, keys, learn=False, link=None, exp=None):
        """link: None = 연결 없음 (③ 확인, 지도 다듬기) | "virtual" = 가상 상대 | "pair" = 두 장갑 (치료사 ↔ 환자)
        exp: 환자 실험이면 dict(tag, cue, reps) — 기록 파일 이름에 tag 가 붙고, 동작 안내(cue)가 기록에 같이 남는다."""
        with self.rig.lock:
            if self.rig.estop or self.mode != "idle":
                if self.mode != "idle":
                    self.msg = "먼저 '정지'"
                return False
            self.active = [self.units[k] for k in keys if k in self.units and self.units[k].map]
            self.pairs = []
            if link == "pair":
                pat = [u for u in self.active if u.role == "환자"]
                self.pairs = [(self.units[f"{g}_{p.fid}"], p) for p in pat for g, _ in self.cfg.gloves
                              if g != p.glove and f"{g}_{p.fid}" in self.units and self.units[f"{g}_{p.fid}"] in self.active]
                if not self.pairs:
                    self.msg = "두 장갑에 같은 손가락의 지도가 모두 있어야 합니다 → ② 캘리브레이션"
                    return False
                self.active = [u for pr in self.pairs for u in pr]
            if not self.active:
                self.msg = "지도가 없습니다 → 먼저 ② 캘리브레이션"
                return False
            self.learn, self.learn_rows, self.link = learn, {u.key: [] for u in self.active}, link
            self.exp, self.exp_t = (dict(exp) if (exp and link == "pair") else None), 0.0
            self.level, self.vis_bad, self.qp, self.qpd = 0.0, 0.0, NAN, 0.0
            for u in self.active:
                u.reset()
                u.learn = learn
                u.hist.clear()
            self.reset_stats()
            hdr = ["t", "dt", "link", "level", "K", "B", "f_max", "dz_on", "dz_gain", "q_virtual", "two_way", "cue", "rep"]
            cols = ("dir", "q", "q_vis", "q_target", "w_enc", "vision_ok", "F_total", "F_spring", "F_deadzone", "flex_cmd", "ext_cmd", "flex_N", "ext_N",
                    "flex_deg", "ext_deg", "flex_tgt", "ext_tgt", "flex_map", "ext_map", "flex_vel", "ext_vel", "flex_off", "ext_off", "flex_fadd", "ext_fadd", "K_used", "B_used")
            for u in self.active:
                hdr += [f"{u.key}_{c}" for c in cols]
            if self.sim:
                hdr += [f"{u.key}_{c}" for u in self.active for c in ("true_q", "true_flex_N", "true_ext_N")]
            self.open_log("learn" if learn else ("free" if link is None else ("exp_" + self.exp["tag"] if self.exp else "bilateral_" + link)), hdr)
            self.mode, self.t, self.msg = "zero", 0.0, "손가락을 편 채 힘을 빼세요 (늘어짐 감고 0점 잡는 중)" + self.map_note()
            return True

    def map_note(self):
        """위치만 따라가기인데 지도가 방향별 선이 없거나 다른 힘으로 만든 것이면 알려 준다."""
        if self.learn or self.RP.get("follow", 0) < 0.5 or self.RP.get("refined", 0) < 0.5:
            return ""
        ff, old, diff = self.learn_force(), [], []
        for u in self.active:
            o = (u.map or {}).get("one") or {}
            if not o.get("branches"):
                old.append(u.label)
            elif abs((o.get("t_take") or 0.0) - ff) > 0.05:
                diff.append(f"{u.label} {o.get('t_take'):.1f} N")
        return (("   ※ 굽힐 때·펼 때 지도가 따로 없음: " + ", ".join(old) + " → '지도 다듬기' 를 다시") if old else "") + \
               ((f"   ※ 지도를 만든 힘이 지금 힘 상한({ff:.1f} N)과 다름: " + ", ".join(diff) + " → '지도 다듬기' 를 다시") if diff else "")

    def reset_stats(self):
        with self.rig.lock:
            for u in self.units.values():
                u.stat = dict(n=0, sF=0.0, sE=0.0, bF=0.0, bE=0.0)

    def align(self):
        """0점: 지금 굽힘(비전)에 맞는 지도 위치로 엔코더를 맞춘다. (glove_v2 와 같음)"""
        for u in self.active:
            q0 = clamp((u.vis.deg - u.map["q_zero_deg"]) / u.map["q_full_deg"], 0.0, 0.3) if u.vok else 0.0
            for m, ys in ((u.f.flex, u.map["ext_F"]), (u.f.ext, u.map["flex_E"])):
                m.zero()
                d0 = g2.interp(ys, q0)
                m.offset -= d0 * m.enc_sign
                m.deg = m._prev = d0
            u.reset()

    def gains(self, fid, side):
        """손가락 fid 가 받는 연결 힘의 (K, B).  side 1 = 환자(나), 2 = 치료사(가상 상대)."""
        L = self.LP
        v = L.get("kb", {}).get(fid) if L.get("per", 0) else None
        if not v:
            return L["K"], L["B"]
        return (v[0], v[1]) if side == 1 else (v[2], v[3])

    def learn_force(self):
        """'지도 다듬기' 에서 텐던을 거두는 힘 [N]. 위치만 따라가기(follow = 1)면 따라가기 힘 상한과 같은 힘 — 지도가 '그 힘으로 감기는 자리' 가 되게."""
        return clamp(self.RP.get("f_follow", F_FOLLOW), 0.3, g2.T_TAKE_MAX) if self.RP.get("follow", 0) >= 0.5 else min(g2.T_TAKE_MAX, self.RP["t_take"])

    def finish_learn(self):
        out = []
        for u in self.active:
            u.learn = False
            fm, why = learn_one(self.learn_rows.get(u.key, []), self.learn_force(), self.v_follow)
            if fm is None:
                out.append(f"{u.label} 실패 (지도는 그대로): {why}")
                continue
            m, note = u.map, ""
            if fm["scale"] > 1.0:                             # 스스로 굽힌 범위가 더 넓다 → 굽힘 범위와 기준 곡선을 그 눈금으로 옮긴다
                old = m["q_full_deg"]
                m["q_full_deg"] = round(old * fm["scale"], 1)
                for k in ("flex_F", "flex_E", "ext_F", "ext_E"):
                    m[k] = _regrid(m[k], fm["scale"])
                note = f"  굽힘 범위 {old:.0f}° → {m['q_full_deg']:.0f}° 로 넓힘 (스스로 굽힌 만큼)."
            o = one_map(m, learned=fm)["one"]
            self.save_map(u)
            out.append(f"{u.label} 지도를 다듬어 저장: FLEX {o['F'][0]:.0f}→{o['F'][-1]:.0f}°, EXT {o['E'][0]:.0f}→{o['E'][-1]:.0f}°.{note}"
                       f"  쓴 구간 수 (21 중): FLEX {fm['n']['F']}, EXT 굽힐 때 {fm['n']['E_drag']} / 펼 때 {fm['n']['E_reel']}"
                       + (f", FLEX 펼 때 {fm['n'].get('F_drag', 0)}" if "F_drag" in fm["n"] else "")
                       + (f".  펼 때 − 굽힐 때 차이: FLEX {o['gap_F']:+.0f}°, EXT {o['gap_E']:+.0f}° → 따라가기는 두 선을 따로 씀 (거둔 힘 {fm['t_take']:.1f} N)"
                          if o.get("branches") else ".  ※ 한쪽 방향 기록이 모자라 선 하나만 씀 → 편 자세부터 주먹까지 천천히 서너 번 다시"))
        self.report = "지도 다듬기 결과\n" + "\n".join("■ " + x for x in out)
        return " | ".join(out)

    def step_free(self, dt):
        P, L = self.RP, self.LP
        if self.learn:
            P = dict(P, t_take=self.learn_force())
        if self.link:
            bad = any(not u.vok for u in self.active)
            self.vis_bad = self.vis_bad + dt if bad else 0.0
            want = 1.0 if (L["on"] and self.vis_bad < 0.5) else 0.0     # 비전이 0.5 초 넘게 끊기면 연결 힘을 내린다
            self.level = min(want, self.level + dt / 2.0) if want > self.level else max(want, self.level - dt / 0.5)
            if self.link == "pair":
                for a, b in self.pairs:                                 # a = 치료사, b = 환자
                    a.link = (b.q, b.qd) if L["two_way"] else None
                    b.link = (a.q, a.qd)
                    a.kb, b.kb = self.gains(a.fid, 2), self.gains(b.fid, 1)
            else:
                if L["auto"]:
                    mid, amp = 0.5 * (L["auto_lo"] + L["auto_hi"]), 0.5 * (L["auto_hi"] - L["auto_lo"])
                    w = 2 * math.pi / max(2.0, L["auto_period"])
                    qp = mid - amp * math.cos(w * self.t)
                    self.qpd = amp * w * math.sin(w * self.t)
                else:
                    qp = clamp(L["q_p"], 0.0, 1.0)
                    self.qpd = 0.0
                self.qp = qp
                for u in self.active:
                    u.kb = self.gains(u.fid, 1)
                    if L.get("v_react", 0) < 0.5:             # 예전: 고정된(또는 정해진 대로 움직이는) 가상 상대
                        u.link = (qp, self.qpd)
                        continue
                    K2, B2 = self.gains(u.fid, 2)             # 가상 상대가 받는 힘의 K, B
                    flim = min(g2.VSD_FMAX, L["f_max"])
                    if u.vq != u.vq:                          # 처음: 내 손가락과 같은 자세에서 시작
                        u.vq, u.vqd = clamp(u.q, 0.0, 1.0), 0.0
                    n = max(1, int(math.ceil(dt / 0.005)))
                    h = dt / n
                    for _ in range(n):
                        dq = u.q - u.vq                       # 가상 상대가 받는 힘: 내가 받는 힘과 같은 식 (굽힘 차이 0.02 안쪽은 0), 방향은 반대
                        dq = 0.0 if abs(dq) <= g2.VSD_DB else dq - math.copysign(g2.VSD_DB, dq)
                        fr = clamp(self.level * (K2 * dq + B2 * (u.qd - u.vqd)), -flim, flim) if L["two_way"] else 0.0
                        own = clamp(L.get("v_k", 0.0) * (qp - u.vq), -V_FMAX, V_FMAX)
                        u.vqd = (u.vqd + (fr + own) / V_MASS * h) / (1.0 + V_DAMP / V_MASS * h)
                        u.vq += u.vqd * h
                        if not -0.1 <= u.vq <= 1.15:          # 가상 손가락의 굽힘 범위 끝
                            u.vq, u.vqd = clamp(u.vq, -0.1, 1.15), 0.0
                    u.link = (u.vq, u.vqd)
            if self.vis_bad >= 0.5:
                self.msg = "비전이 끊겨 연결 힘을 내렸습니다 (마커 확인)"
            elif self.msg.startswith("비전이 끊겨"):
                self.msg = "양방향 연결 중"
        cue = None
        if self.exp:
            if self.level >= 1.0:                             # 동작 안내는 연결이 다 켜진 뒤부터 센다
                self.exp_t += dt
            cue = self.cue_state()
            if cue and cue[0] == 9 and not self.msg.startswith("블록 끝"):
                self.msg = "블록 끝 — '정지' 를 누르세요"
            elif cue and cue[0] == 5 and self.msg.startswith(("양방향 연결 중", "손가락을 편 채", "연결하는 중", "0점")):
                self.msg = f"연결됨 — {cue[1]} 시작하세요.  끝나면 '과제 끝'"
        row = [self.t, dt, self.link or "", self.level, L["K"], L["B"], L["f_max"], int(L["dz_on"]), L["dz_gain"], self.qp,
               int(L["two_way"]) if self.link == "pair" else "", cue[0] if cue else "", cue[3] if cue else ""]
        for u in self.active:
            u.control(P, L, dt, u.vok, self.level if self.link else 0.0)
            # 손가락이 멈춰 있으면: 두 텐던이 지도에 닿는 대로 늘어짐 거두는 힘을 뺀다 (위의 REACH 설명). 연결 힘은 그대로 둔다. rest_s < 0 이면 계속 당김.
            if u.following:
                u.rest_k, u.rest_q, u.stall_t = None, None, [0.0, 0.0]
            elif u.dir == "idle" and not self.learn and P["rest_s"] >= 0:
                cap, mt = min(g2.T_TAKE_MAX, P["t_take"]), (u.f.flex, u.f.ext)
                e = [u.tgt[i] - mt[i].deg for i in (0, 1)]
                if u.rest_k is None and u.rest_q is not None:   # 힘을 뺀 그 자세 그대로 (방향 판정만 잠깐 튀었음) → 뺀 채로 둔다
                    u.rest_k, u.rest_e, u.rest_t = 0.0, None, 0.0
                if u.rest_k is None:
                    for i in (0, 1):
                        u.stall_t[i] = u.stall_t[i] + dt if (u.cmd[i] >= 0.9 * cap and abs(mt[i].vel) < 15.0) else 0.0
                    if all((not e[i] > REACH) or u.taut[i] or u.stall_t[i] >= STALL_S for i in (0, 1)):
                        u.rest_k, u.rest_e, u.rest_t, u.rest_q = 1.0, None, 0.0, u.q
                else:
                    u.rest_k = max(0.0, u.rest_k - dt / 0.3)
                    u.rest_t = u.rest_t + dt if u.rest_k <= 0.0 else 0.0
                    if u.rest_e is None:
                        if u.rest_t >= SETTLE_S:
                            u.rest_e = [x if x > 0 else 0.0 for x in e]
                    elif any(e[i] > u.rest_e[i] + REACH_AGAIN for i in (0, 1)):
                        u.rest_k, u.stall_t, u.rest_q = None, [0.0, 0.0], None
                if u.rest_k is not None:
                    k = u.rest_k
                    u.cmd = [u.cmd[0] * k, u.cmd[1] * k]
                    u.I = {n: v * k for n, v in u.I.items()}    # 쌓아 둔 적분 힘도 같이 뺀다 (안 빼면 다시 움직이는 순간 그 힘이 한 번에 걸린다: 19:14 기록 45.85 초)
                    u.out = list(u.cmd)
                    u.apply()
            else:
                u.rest_k, u.stall_t = None, [0.0, 0.0]
                if u.rest_q is not None and (self.learn or P["rest_s"] < 0 or abs(u.q - u.rest_q) >= REST_DQ):
                    u.rest_q = None                             # 손가락이 실제로 움직였다 → 다음에 멈추면 처음부터 다시 감는다
            if self.learn and u.vok:
                # 비전 굽힘은 자르지 않은 값으로 (스스로 굽히면 캘리브레이션 범위의 1.3 배까지 간다 → 그 구간도 지도에 넣기 위해)
                qr = (u.vis.deg - u.map["q_zero_deg"]) / u.map["q_full_deg"]
                if -0.1 <= qr <= 1.6:
                    self.learn_rows[u.key].append((u.dir, u.dir_t, qr, u.f.flex.deg, u.f.ext.deg, u.cmd[0], u.cmd[1], u.f.flex.vel, u.f.ext.vel))
            mF, mE = u.map_angles()
            u.map_now = [mF, mE]
            if u.dir != "idle" and not self.learn:              # 늘어짐 추종 오차 = 지도 각도 − 실제 스풀 각도 (움직이는 동안만 센다)
                s = u.stat
                eF, eE = mF - u.f.flex.deg, mE - u.f.ext.deg
                s["n"] += 1
                s["sF"] += eF * eF
                s["sE"] += eE * eE
                s["bF"] += eF
                s["bE"] += eE
            row += [u.dir, u.q, u.qv, u.link[0] if u.link else NAN, u.w, int(u.vok), u.fv, u.F_k, u.F_dz, u.cmd[0], u.cmd[1], u.f.flex.applied_N, u.f.ext.applied_N,
                    u.f.flex.deg, u.f.ext.deg, u.tgt[0], u.tgt[1], mF, mE, u.f.flex.vel, u.f.ext.vel, u.off[0], u.off[1], u.fadd[0], u.fadd[1], (u.kb or (L["K"], L["B"]))[0], (u.kb or (L["K"], L["B"]))[1]]
        if self.sim:
            for u in self.active:
                r = self.rig.rigs[(u.hand, u.fid)]
                row += [r.q, r.tension(0), r.tension(1)]
        self.write(row)

    # ═══════════════════════════════════════════════════ 제어 루프
    def step(self, dt, now):
        self.t += dt
        self.clock += dt
        for u in self.units.values():
            u.vok = u.vis.update()
            u.f.flex.target_N = u.f.ext.target_N = 0.0
        mode = self.mode
        if mode == "jog":
            self.step_jog(dt)
        elif mode == "calib":
            self.step_calib(dt)
        elif mode == "dz":
            self.step_dz(dt)
        elif mode == "zero":
            T = min(T_CAL, T_CAL * self.t / 1.5)
            for u in self.active:
                u.f.flex.target_N = u.f.ext.target_N = T
            if self.t > 2.5 and all(max(abs(u.f.flex.vel), abs(u.f.ext.vel)) < 20.0 for u in self.active):
                bad = [u for u in self.active if not u.vok]
                if bad:
                    self.msg = f"비전 기다리는 중 — {bad[0].label}: {bad[0].f.est.why}"
                else:
                    self.align()
                    self.mode, self.t = "pre", 0.0
        elif mode == "pre":
            # 0점을 잡은 뒤 FLEX → EXT 를 한 번씩 pre_n [N] 으로 당겼다 놓아 장갑 안의 늘어짐을 미리 없앤다 (glove_v2 와 같음, 최대 2 N)
            T = min(g2.T_TAKE_MAX, self.RP["pre_n"])
            one = 2 * g2.PRE_RAMP + g2.PRE_HOLD
            if T <= 0 or self.learn or self.t >= 2 * one:
                if T > 0 and not self.learn:
                    self.align()
                self.mode, self.t = "free", 0.0
                if self.learn:
                    self.msg = "지도 다듬기: 편 자세 → 주먹 끝까지 (한 번에 4~5 초, 끝에서 1 초 멈춤) 서너 번 → '정지'"
                elif self.link:
                    self.msg = "양방향 연결 중"
                else:
                    self.msg = "자유 움직임: 편하게 굽혔다 펴 보세요"
            else:
                side, tt = (0, self.t) if self.t < one else (1, self.t - one)
                a = min(1.0, tt / g2.PRE_RAMP, max(0.0, (one - tt) / g2.PRE_RAMP))
                self.msg = f"시작 전 당기기: {'FLEX' if side == 0 else 'EXT'} {T:.1f} N — 힘 빼고 가만히"
                for u in self.active:
                    m = u.f.flex if side == 0 else u.f.ext
                    m.target_N = T * a * max(0.0, 1.0 - max(0.0, m.vel) / g2.V_TAKE0)
        elif mode == "free":
            self.step_free(dt)
        elif mode == "release":
            left = False
            for it in self.rel:
                it[1] -= math.copysign(min(abs(it[1]), REL_RATE * dt), it[1])
                it[0].target_N = it[1]
                left = left or abs(it[1]) > 1e-6
            if not left:
                self.mode, self.msg, self.rel = "idle", self.rel_msg, []
        # 화면 그래프용 기록 (초당 25 개)
        if self.clock - self._hist_t >= 0.04:
            self._hist_t = self.clock
            run = self.mode == "free"
            for u in self.units.values():
                u.src_refined = self.RP.get("refined", 0) >= 0.5
                on = run and u in self.active
                qv = u.qv_now()
                u.hist.append((self.clock, u.q if on else qv, u.link[0] if (on and u.link) else NAN, u.fv if on else 0.0, qv,
                               u.f.flex.deg, u.f.ext.deg, u.map_now[0] if on else NAN, u.map_now[1] if on else NAN,
                               u.f.flex.applied_N, u.f.ext.applied_N))
        return True


# ═══════════════════════════════════════════════════════ 화면 없이 한 바퀴 (--sim --selftest)
def selftest(core):
    """가상 손가락으로: 자동 점검 → 캘리브레이션(+데드존) → 지도 다듬기 → 자유 움직임 → 데드존 다시 재기 → 가상 상대 → (장갑 2개면) 두 장갑 연결. 숫자만 출력."""
    keys = list(core.units)
    sine = lambda hz, lo=0.05, hi=0.85: (lambda t: 0.0 if t < 4 else 0.5 * (lo + hi) - 0.5 * (hi - lo) * math.cos(2 * math.pi * hz * (t - 4)))   # noqa: E731

    def wait(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout and not core.rig.estop:
            if cond():
                return True
            time.sleep(0.1)
        return False

    def idle():
        return core.mode == "idle"

    def tail(n=6.0):
        """기록의 마지막 n 초: 손가락별 (굽힘, 목표, 힘) 목록"""
        with core.rig.lock:
            return {u.key: [h for h in u.hist if h[H_T] >= core.clock - n] for u in core.units.values()}

    print("\n[1] 자동 점검")
    core.start_jog(keys, "auto", 4.0)
    wait(idle, 40 * len(keys))
    print(" ", core.msg)
    for k, r in core.jog_res.items():
        print(f"   {k}: FLEX 스풀 {r['flex_spool']:+.0f}°  굽힘 {r['bend']:+.0f}°  EXT 스풀 {r['ext_spool']:+.0f}°  폄 {r['back']:+.0f}°  → {'정상' if r['ok'] else '확인 필요'}")

    print("\n[2] 캘리브레이션 (지도 + 데드존)")
    core.CP.update(rest=1.0, rate=1.0, hold=1.0)
    core.start_calib(keys)
    wait(idle, 60 * len(keys))
    print(" ", core.msg)
    print(core.cal_result)

    print("\n[3] 지도 다듬기 (가상 손가락이 0.08 Hz 로 천천히 굽혔다 폄, 45 초)")
    for k in keys:
        core.set_human(k, sine(0.08, 0.0, 1.0))
    core.start_free(keys, learn=True)
    time.sleep(45)
    core.stop()
    wait(idle, 5)
    print(" ", core.msg)

    for u in core.units.values():
        print(f"   {u.key}: 지도 = {u.map['one']['src']},  FLEX {u.map['one']['F'][0]:.0f}→{u.map['one']['F'][-1]:.0f}°,  EXT {u.map['one']['E'][0]:.0f}→{u.map['one']['E'][-1]:.0f}°")

    print("\n[4] 자유 움직임 — 늘어짐 추종 (0.25 Hz, 24 초)")
    for k in keys:
        core.set_human(k, sine(0.25))
    core.start_free(keys)
    time.sleep(24)
    for u in core.units.values():
        s = u.stat
        if s["n"]:
            print(f"   {u.key}: RMSE FLEX {math.sqrt(s['sF'] / s['n']):.0f}°  EXT {math.sqrt(s['sE'] / s['n']):.0f}°   평균 FLEX {s['bF'] / s['n']:+.0f}°  EXT {s['bE'] / s['n']:+.0f}°   (표본 {s['n']})")
    core.stop()
    wait(idle, 5)

    print("\n[5] 데드존만 다시 재기")
    core.start_dz(keys[:1])
    wait(idle, 90)
    print(" ", core.msg)
    print(core.dz_result)

    print("\n[6] 가상 상대 (목표 0.6 에 고정, K 10, B 0.3) — 힘을 뺀 가상 손가락이 따라가는지")
    for k in keys:
        core.set_human(k, lambda t: None)
    core.LP.update(K=10.0, B=0.3, q_p=0.6, auto=0, dz_on=0, v_react=0)
    core.start_free(keys, link="virtual")
    time.sleep(16)
    for k, hs in tail(3.0).items():
        if hs:
            print(f"   {k}: 보상 끔  굽힘 {statistics.mean(h[H_Q] for h in hs):.2f} (목표 0.60)  힘 {statistics.mean(h[H_F] for h in hs):+.2f} N")
    core.LP.update(dz_on=1)
    time.sleep(8)
    for k, hs in tail(3.0).items():
        if hs:
            print(f"   {k}: 보상 켬  굽힘 {statistics.mean(h[H_Q] for h in hs):.2f} (목표 0.60)  힘 {statistics.mean(h[H_F] for h in hs):+.2f} N")
    core.LP.update(dz_on=0)
    core.stop()
    wait(idle, 5)

    if len(core.cfg.gloves) > 1:
        print("\n[7] 두 장갑 (치료사 가상 손가락이 0.2 Hz 로 움직임, 환자는 힘을 뺌, K 10, B 0.3, 30 초)")
        for u in core.units.values():
            core.set_human(u.key, sine(0.2, 0.1, 0.7) if u.role == "치료사" else (lambda t: None))
        core.LP.update(K=10.0, B=0.3, two_way=1)
        ok = core.start_free(keys, link="pair")
        print("   시작:", ok, core.msg)
        time.sleep(30)
        hs = tail(15.0)
        for a, b in core.pairs:
            n = min(len(hs[a.key]), len(hs[b.key]))
            if n:
                qa = [h[H_Q] for h in hs[a.key][-n:]]
                qb = [h[H_Q] for h in hs[b.key][-n:]]
                err = math.sqrt(sum((x - y) ** 2 for x, y in zip(qa, qb)) / n)
                print(f"   {a.key} → {b.key}: 치료사 {min(qa):.2f}~{max(qa):.2f}, 환자 {min(qb):.2f}~{max(qb):.2f},  굽힘 차이 RMSE {err:.3f},  환자 쪽 힘 최대 {max(abs(h[H_F]) for h in hs[b.key]):.1f} N")
        core.stop()
        wait(idle, 5)
    if core.rig.estop:
        print("정지:", core.rig.estop_msg)
    print("\n기록 폴더:", core.log_dir)
