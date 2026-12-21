"""
core20.py — 1221 프로그램의 제어 부분 (화면 없음).  1220 의 것에 하나만 더했다: '0점 맞추기' 로 비전에 맞춘 손가락은 시작할 때 엔코더를 그대로 둔다 (아래 start_run).  화면은 glove20_app.py, 실행은 control_check.py (제어 점검용) / patient_exp.py (환자 실험용).

제어 방식 (2026-12-20 사용자 결정.  1216 의 측정 순서와 '지도 따라가기' 식을 그대로 쓰고, 비전의 쓰임만 바꾼 것)
  지도 = 손가락마다, 굽힐 때 / 펼 때 따로.   가로 = 굽힘 q (0 = 편 자세, 1 = 측정에서 가장 많이 굽힌 자세. 화면에는 0~90° 로 보인다)
      flex_F[q], flex_E[q] : 굽히는 동안의 FLEX / EXT 스풀 각도  (FLEX 는 모터가 감는 줄, EXT 는 손가락이 끌고 나가는 줄)
      ext_F[q],  ext_E[q]  : 펴는 동안의 FLEX / EXT 스풀 각도    (EXT 는 모터가 감는 줄, FLEX 는 손가락이 끌고 나가는 줄)
  슬랙 측정 (mode "cal")   : 모터가 손가락을 최대 힘까지 굽혔다 편다 (1216 의 step_calib 순서: 팽팽하게 → 살살 펴기 → 굽힘 → 힘 내림 → 폄 → 힘 내림).
      최대 힘 · 올리는 속도 등은 화면에서 정한다.  손가락은 하나씩 차례로.
      힘을 거는 순서는 1216 그대로: 당기지 않는 줄은 0 N, 펴는 동안 FLEX 는 모터가 풀어 준다 (힘을 걸어 두면 그 줄이 안 풀려 손가락이 못 움직인다. 12/20 실제 장갑에서 확인).
      1216 과 다른 점: 굽히는 동안의 굽힘 q 를 비전이 아니라 EXT 엔코더로 정한다 (0 N 으로 둔 EXT 가 손가락에 끌려 나간 양을 0~1 로 바꾼 값). 펴는 동안은 비전이 보인 구간만 쓴다.
      비전은 편 자세의 각도와, 보이는 동안의 (각도 ↔ q) 직선만 저장한다.  손가락이 움직이기 시작한 힘(데드존)도 같이 잰다.
      예비: '사람이 손으로 굽혔다 펴는 측정' (method "hand").
  0점 (mode "zero")        : 장갑을 다시 꼈을 때. 두 줄을 기준 힘으로 당긴 뒤 비전이 본 굽힘에 해당하는 지도 값으로 엔코더를 맞춘다.
      비전에 보여야만 맞춘다. 안 보이면 어느 손가락이 안 보이는지 알리고 기다린다 (편 자세로 치고 넘어가지 않는다).
  자유 움직임 (mode "run") : (12/20 저녁) 1216 의 '지도 따라가기' 방식.  굽힘은 비전으로 읽고, 두 줄 모두 그 굽힘에서 지도가 말하는 자리 − 여유 를 따라간다
      (덜 감겼으면 감고, 더 감겼으면 모터가 풀어 준다).  힘 = P × 남은 각도 + D × 속도 차 + 마찰 몫, 감는 쪽 상한 f_cap, 푸는 쪽 상한 u_pay.  걸어 두는 힘은 없다
      (실제 장갑에서 힘이 걸린 줄은 풀리지 않아 손가락이 못 움직였다 → 길어지는 줄은 모터가 지도 따라 풀어 준다).
      멈춘 채 f_taut 넘게 당기고 있으면 그 자세의 목표를 그 자리로 내린다 (1216 과 같은 규칙, 문턱만 다름).
      1216 과 다른 점 = 비전이 안 보일 때: 1216 은 두 줄의 힘을 0 으로 하고 멈췄다.  여기서는 마지막 굽힘을 그대로 두고 지도 따라가기를 계속하며,
      손가락이 끌고 나가는 줄이 있으면 그 줄이 풀려 나간 만큼만 굽힘을 따라 움직인다.  비전이 다시 보이면 값이 뛰지 않게 vis_fade 초에 걸쳐 비전 값으로 옮겨 간다.
  양방향                   : 자유 움직임 위에 연결 힘 F = K (상대 굽힘 − 내 굽힘) + B (상대 속도 − 내 속도) 을 당기는 쪽 줄에 더한다 (1216 과 같은 섞기).
      그 줄에는 따라가기 힘과 연결 힘 중 큰 쪽이 나가고, 반대쪽 줄은 연결 힘에 맞서 감지 않는다 (풀어 주는 것은 그대로).
      데드존 보상은 단추로 켜고 끈다 (기본 꺼짐. 값은 측정 때 잰 그 사람의 값).

그대로 불러 쓰는 것 (고치지 않음)
  1216 환자실험/core.py  : 모터·비전 열기, 기록 파일, 정지/힘 내리기, 비전 요약 (Core 를 물려받는다), 지도 따라가기의 상수와 '목표 내리기' 함수
  1129 비전모터통합      : 모터·엔코더 입출력, 비전 수신

상태: 2026-12-20 작성. 가상 손가락(--sim)에서만 돌려 봤다. 실제 장갑에서는 아직 돌려 보지 않았다.
"""
import collections
import json
import math
import os
import re
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
P16 = os.path.join(ROOT, "1216 환자실험")
if P16 not in sys.path:
    sys.path.insert(0, P16)
import core as c16                                   # noqa: E402
from core import NAMES, NAN, clamp, g2, map_ext, map_inv, sd      # noqa: E402

QS = c16.QS
Q_DEG = 90.0                       # 화면에 보이는 굽힘각: 굽힘 1 = 90°
KINDS = {"check": ("제어 점검용", "maps_check", "logs_check"), "exp": ("환자 실험용", "maps_exp", "logs_exp")}
MAP_VERSION = 20
T_WIND_MAX = 5.0                   # N  감는 힘 상한(f_cap)으로 넣을 수 있는 가장 큰 값 (12/20 사용자 결정: 상한은 사용자가 정한다. 12/14 · 12/16 실행에서 쓴 값은 3.3~3.5 N)
F_WARN = g2.T_TAKE_MAX             # 2.0 N  손가락은 2.2 N(검지)~3.3 N(엄지) 부터 움직이기 시작한다 → 상한이 이보다 크면 모터가 손가락을 스스로 움직일 수 있다 (화면에 알림)
T_HAND_MAX = g2.T_TAKE_MAX         # 2.0 N  '손으로 굽혔다 펴는 측정' 에서 감기는 줄을 당기는 힘의 한계
CAL_T_MAX = 15.0                   # N  모터 측정에서 당기는 힘으로 넣을 수 있는 가장 큰 값 (1216 의 기본은 5.5, 엄지 6.5)
                                   #    (12/21 사용자 결정: 8 → 15. 환자 손가락을 다 펴려면 8 N 으로는 모자란다. 상한은 사용자가 정한다. 모터가 낼 수 있는 최대는 16.9 N)
F_LINK_MAX = 15.0                  # N  연결 힘 상한(f_max)으로 넣을 수 있는 가장 큰 값 (12/21 사용자 결정: 8 (g2.VSD_FMAX) → 15)
Q_UNDER_MAX = 0.30                 # 굽힘  편 자세 (굽힘 0) 보다 더 펴진 쪽으로 읽고 따라갈 수 있는 가장 큰 폭 (0.30 = 27°. 지도를 끝 쪽 기울기로 이어 붙이는 폭과 같다)
Q_UNDER_OLD = 0.05                 # 굽힘  12/20 까지의 값 (4.5°)
SPAN_MIN = c16.ENC_SPAN            # (80°, 40°)  스풀이 이보다 적게 돈 줄은 굽힘을 읽는 데 쓰지 않는다 (FLEX, EXT)
Q_FULL_NOM = 170.0                 # °  비전 직선을 못 구한 지도에서 '편 자세 근처' 의 비전 각도를 굽힘으로 바꿀 때 쓰는 어림값
V_REEL = 600.0                     # °/s 감기는 스풀이 이보다 빨리 돌면 '늘어진 줄을 헛감는 중' → 그 표본은 지도에 쓰지 않는다 (1213 기록: 팽팽할 때 150~470, 헛감을 때 1000 이상)
DRAG_S, DIR_HOLD, QUIET_S = 0.03, 0.15, 0.2     # s  끌려 나감이 이만큼 이어지면 방향으로 본다 / 방향을 바꾼 뒤 다시 바꾸기까지 / 모터 힘이 줄어든 뒤 이 시간은 스풀의 풀림을 믿지 않는다 (장갑 되튐)
BR_DQ = 0.08                       # 방향이 바뀔 때 두 지도 사이를 굽힘이 이만큼 움직이는 동안 넘어간다 (값이 한 번에 뛰지 않게)
SENSE_F = 0.3                      # N  연결 힘이 이보다 크면 '연결 힘이 당기는 줄' 로 본다 (굽힘을 읽는 줄을 고를 때 씀. control_a 참고)
SLEW_UP, SLEW_DOWN = 12.0, 40.0    # N/s 지령이 커지는 / 작아지는 속도 상한
VIS_GATE, VIS_STEP, BIAS_MAX = 0.35, 0.2, 0.6   # 비전 보정: 엔코더 굽힘과 이만큼 넘게 다르면 안 따른다 / 한 번에 따르는 양 / 보정값의 한계
REF_KO = {None: "없음 → '0점 맞추기'", "cal": "캘리브레이션 그대로", "vis": "비전으로 맞춤 (시작할 때 엔코더를 그대로 둠)", "open": "편 자세로 맞춤"}

# 슬랙 측정 (모터가 굽혔다 편다 = 1216 의 캘리브레이션 순서).  t_wind 는 예비용 '손으로 굽혔다 펴는 측정' 에서만 쓴다.
#   모터 측정에서 당기지 않는 줄은 0 N 이다 (힘을 걸어 두면 그 줄이 안 풀려 손가락이 못 움직인다).  t_hold · t_wind 는 예비용 손 측정에서만 쓴다
CAL_DEFAULT = dict(t_flex=5.5, t_ext=5.5, rate=0.5, t_pre=2.0, hold=3.0, release=1.5, rest=3.0, t_ref=1.5, pay_flex=0.35, pay_lead=100.0, t_hold=0.4, t_wind=1.5)
CAL_SPEC = [("t_flex", "굽힐 때 최대 힘 [N] (최대 15)"), ("t_ext", "펼 때 최대 힘 [N] (최대 15)"), ("rate", "힘을 올리는 속도 [N/s]"),
            ("t_pre", "처음에 살살 펴 주는 힘 [N]"), ("hold", "최대 힘에서 버티는 시간 [s]"), ("release", "힘을 내리는 속도 [N/s]"), ("rest", "힘을 내린 뒤 쉬는 시간 [s]"),
            ("t_ref", "기준을 잡을 때 두 줄을 당기는 힘 [N]"), ("pay_flex", "펴는 동안 FLEX 를 풀어 주는 힘 [N] (0 = 안 풂)"), ("pay_lead", "FLEX 가 손가락보다 앞서 풀려도 되는 양 [°]"),
            ("t_hold", "(예비: 손으로 측정) 끌려 나가는 줄 힘 [N]"), ("t_wind", "(예비: 손으로 측정) 감기는 줄 힘 [N] (최대 2)")]
# 지도 따라가기.  기본값 = 12/14 00:32 실행에서 사용자가 쓴 값 (힘 상한 3.5, P 0.013, D 0.000267, 여유 30°).  ki 는 ⑥ 움직임 전달 실험의 위치 제어에만 쓴다
RUN_DEFAULT = dict(kp=0.013, ki=0.1, kd=0.000267, f_cap=3.5, f_taut=1.5, u_pay=1.2, margin=30.0, vis_fade=0.4, v_th=12.0, qd_th=0.10)
RUN_SPEC = [("kp", "P  [N/°]"), ("kd", "D  [N/(°/s)]"),
            ("f_cap", "감는 힘 상한 [N] (최대 5)"), ("f_taut", "멈춘 채 이 힘 넘게 당기면 팽팽한 것으로 봄 [N]"), ("u_pay", "풀어 주는 힘 상한 [N]"),
            ("margin", "지도보다 덜 감아 두는 여유 [°]"), ("vis_fade", "비전이 다시 보일 때 그 값으로 옮겨 가는 시간 [s]")]
VQ_OUT = 0.12                      # 비전 굽힘이 0~1 을 이만큼 넘게 벗어나면 잘못 잡힌 값으로 보고 쓰지 않는다 (0.12 = 11°)
VHOLD = 0.06                       # s  비전 값이 새로 오기 전까지 굽힘 속도로 이어 가는 가장 긴 시간
VJUMP, VFADE_MIN, QD_MAX = 0.15, 0.2, 4.0   # 비전 굽힘이 한 주기에 이만큼 넘게 뛰면 (마커를 잘못 잡음 · 다시 보임) 바로 따르지 않고 이어 붙인다 / 이어 붙인 양을 줄이는 가장 느린 빠르기 [굽힘/s] / 굽힘 속도의 한계 [굽힘/s]
# (12/20 16시) 실제 장갑: 목표 자리가 한 번에 수백 도씩 뛰어 모터가 그것을 쫓아 스풀이 왕복했다 (손가락은 거의 가만히 있는데 초당 3 번쯤, 200~500°)
#   까닭 ① 마커를 잘못 잡은 프레임 (검지 PIP → 마커 배치를 12/16 의 파랑 4 로 되돌림)  ② 굽힘이 7° 만 되돌아가도 따라가는 지도가 통째로 바뀜 (두 지도는 실제 장갑에서 190~750° 떨어져 있다)
#        ③ 편 자세 근처에서 비전 1° 가 굽힘 3.5° (엄지 꺾은선)  ④ 비전이 깜빡일 때마다 힘이 꺼졌다 켜짐
VQ_WIN = 0.08                      # s  이 시간 안에 온 비전 값들의 가운데 값을 쓴다 (한두 프레임 튀는 값 버리기)
VQ_TAU = 0.06                      # s  굽힘 값을 고르게 하는 시간
VQ_RATE = 1.5                      # 1/s  굽힘이 변할 수 있는 가장 큰 빠르기 (1.5 = 135°/s)
VLOST_S = 0.3                      # s  비전이 이 시간 안에 다시 보이면 힘을 끄지 않고 목표를 그대로 둔다 (깜빡임마다 힘이 꺼졌다 켜지지 않게)
BW_PLAY = 0.04                     # 굽힘이 이만큼(3.6°) 넘게 되돌아가야 지도가 넘어가기 시작한다 (작은 흔들림으로는 안 바뀐다)
BW_UP, BW_DOWN = 0.20, 0.08        # 줄이 '감기는 지도' 로 넘어가는 데 드는 굽힘 (천천히) / '풀리는 지도' 로 넘어가는 데 드는 굽힘 (1216 의 BR_DQ 그대로 = 빨리 풀어 준다)
# ── (12/20 밤) 환자 실험 뒤에 넣은 것 ──
FREE_V, FREE_KP, FREE_F = 600.0, 0.002, 0.3      # 스풀이 목표보다 이만큼(°/s) 넘게 빨리 돌면 '줄이 늘어져 스풀이 혼자 도는 중' → 그동안은 P 를 이 값 [N/°] 으로, P 힘은 이 값 [N] 까지만
#   (환자 실험 기록: 빈 스풀을 P 0.01 로 밀면 목표를 지나쳐 ±300° 를 1 초에 2~3 번 왔다 갔다 했다. 스풀이 빨리 풀리는 것을 '손가락이 끌고 나간다' 로 잘못 봐서 잡지도 않았다)
FREE_CALM = (300.0, 0.15)          # °/s, s  스풀이 이보다 느린 채 이 시간이 지나면 '혼자 도는 중' 을 푼다
FREE_KD = 0.0003                   # N/(°/s)  혼자 도는 스풀에 거는 감쇠 (화면의 kd 가 이보다 크면 이 값으로. 숫자 모의: 가벼운 스풀은 감쇠가 너무 커도 떤다 — 스풀 가속도 2~6 만 °/s²/N · 지연 1~2 주기에서 모두 가라앉은 값)
D_MAX = 1.5                        # N  스풀 속도에 거는 감쇠 힘의 상한 (이 몫은 변화율 제한 없이 바로 건다 → 빨리 도는 스풀을 바로 잡는다)
DRV_LEAD = 0.08                    # 끌려가는 손: 연결 힘이 1 N 넘게 당기는 동안 반대쪽 줄을 그 줄이 도는 폭의 이 비율만큼 더 풀어 둔다 (측정 때도 반대쪽 줄을 앞서 풀어 줬다. 덜 풀면 그 줄이 손가락을 막는다)
RO_TAU = 0.6                       # s   굽힘을 읽는 줄이 바뀔 때 (굽히다 펴기 시작 등) 두 줄이 가리키는 값의 차이를 이 시간에 걸쳐 옮겨 간다 (굽힘 값이 한 번에 뛰지 않게)
BRAKE_V = 300.0                    # °/s 힘을 안 건 줄이 이보다 빨리 끌려 나가면 살짝 잡는다 (손가락이 멈춘 뒤 가벼운 스풀이 혼자 더 풀려 굽힘을 더 읽지 않게)
TAUT_S = 0.2                       # s   늘어진 줄을 거두는 힘을 주는데 스풀이 이 시간 동안 안 돌면 = 이미 팽팽하다 → 지금 자리를 그 줄의 자리로 받아들이고 힘을 뺀다
TAUT_BACK = 60.0                   # °   그때 힘이 빠지며 줄이 되돌아갈 몫으로 더 잡아 두는 양의 상한
TZ_BACK = 30.0                     # °/s 받아들인 양은 손가락이 그 줄이 짧아지는 쪽으로 스스로 움직이는 동안 이 빠르기로 되돌린다
KEEP_T = 1.5                       # s   손가락이 스스로 움직이는 동안 늘어진 줄을 '팽팽한 것으로 보는 힘' 까지 써서 거두는 가장 긴 시간 (그 힘이 손가락을 끌고 가는 일이 없게)
KEEP_V = 100.0                     # °/s 그것도 스풀이 이보다 빨리 감기는 동안만 (늘어진 줄이 감기는 중이라는 뜻.  팽팽한 줄은 이렇게 빨리 안 감긴다)
KEEP_KI = 1.5                      # N/s 늘어진 줄을 거두는 힘을 이 빠르기로 올려 본다 (오차에 비례한 힘만으로는 장갑 안 길의 마찰을 못 이겨 50~60° 가 늘어진 채 남는다 → 방향을 바꿀 때 그만큼 굽힘을 늦게 읽는다)
KEEP_DOWN = 4.0                    # N/s 줄을 다 거둔 뒤 그 힘을 빼는 빠르기 (한 번에 0 으로 떨어뜨리면 움직이는 동안 켜졌다 꺼졌다 한다)
TZ_MAX = 120.0                     # °   팽팽하다고 받아들여 목표를 낮출 수 있는 가장 큰 양
KST_MAX = 40.0                     # °/N 줄이 힘에 늘어나는 정도로 쓰는 값의 상한.  측정 기록에서 힘을 뺄 때 되돌아간 양은 1 N 에 12~33° 였는데 지도에 적힌 값은 4~150 으로 들쭉날쭉하다 (150 은 줄 전체 길이보다 긴 값)
COMP_T = (0.15, 0.4)               # s   손가락이 연결 힘을 거슬러 움직이면 (당기는 줄이 끌려 나감) 보상을 이 시간에 걸쳐 빼고 / 멎으면 이 시간에 걸쳐 되돌린다
HOLD_F, HOLD_V, HOLD_S = 1.2, 30.0, 0.2      # N, °/s, s  모터가 이 힘 넘게 당기는데 스풀이 이보다 느린 채 이 시간이 지나면 = 그 줄은 팽팽하게 손가락을 잡고 있다 → 그 줄로도 굽힘을 읽는다
PAY_ON = 1.0                       # N   연결 힘이 이보다 클 때만 반대쪽 줄을 모터가 앞서 풀어 준다.  그 아래에서는 0 N 으로 두어 손가락이 끌고 나가게 한다 (그래야 스스로 움직인 것이 읽힌다)
KEEP_MIN = 0.7                     # N   늘어진 줄을 거두는 힘의 가장 작은 상한 (장갑 안 길의 마찰 0.5~0.6 N 은 넘어야 감긴다)
DRV_KD = 0.0005                    # N/(°/s)  끌려가는 손: 당기는 스풀이 감기는 빠르기에 비례해 힘을 덜어 낸다 (감쇠)
DRV_PAY = 0.5                      # N  끌려가는 손: 반대쪽 줄을 풀어 주는 힘의 상한 (측정 때는 0.35 N)
DRV_LX = (2.0, 0.5, 0.10, 0.20)    # N, s, 폭/s, 폭  이 힘 넘게 당기는데 이 시간 넘게 안 움직이면 반대쪽 줄을 이 빠르기로 더 풀어 준다 (그 줄이 도는 폭의 이 비율까지. 측정 때와 같은 방법)
DRV_DB = 0.03                      # 굽힘  끌려가는 손: 굽힘 차이가 이 안쪽이면 힘 0 (0.03 = 2.7°. 엔코더로 읽는 굽힘의 정확도보다 작은 차이로 당기지 않는다. 스스로 움직이는 손은 0.02 그대로)
DRV_W = (0.25, 0.12)               # s  끌려가는 손: 당기는 줄이 '감기는 지도' 로 / 반대쪽 줄이 '풀리는 지도' 로 넘어가는 데 걸리는 시간
DRV_ENG = 0.6                      # N  자세별 보상이 거의 다 들어가는 스프링 힘 (이보다 작으면 비례해서 줄인다 → 굽힘 차이가 0 을 지날 때 힘이 한 번에 뒤집히지 않는다. 옛 값 0.4)
SOFT_ENG = 1.0                     # N  양방향에서 스스로 움직이는 손 (치료사) 쪽의 같은 값
DRV_UP, DRV_DOWN = 5.0, 12.0       # N/s 끌려가는 손의 연결 힘이 커지는 / 작아지는 빠르기의 상한 (옛 값은 둘 다 40)
SOFT_SLEW = 10.0                   # N/s 양방향에서 스스로 움직이는 손 (치료사) 쪽 연결 힘이 변하는 빠르기의 상한 (옛 값 40)
DRV_QV = (0.5, 1.2)                # 1/s 끌려가는 손가락이 이보다 빨리 움직이면 연결 힘을 줄이기 시작 / 0  (0.5 = 45°/s)
DRV_END = (60.0, 200.0)            # °   당기는 스풀이 지도의 끝보다 이만큼 더 감기면 연결 힘을 줄이기 시작 / 0  (측정한 범위 밖으로 손가락을 끌고 가지 않는다)
DRV_STALL = (3.0, 0.3, 0.5, 8.0)   # s, 비율, 1/s, °  0.5 N 넘게 당기는데 스풀이 이 각도만큼도 더 안 감긴 채 이 시간이 지나면 '쉬기': 힘을 이 비율까지 이 빠르기로 내린다 (스풀은 힘을 빼도 그 자리에 있다 → 안 움직이는 손가락을 계속 세게 당길 까닭이 없다)
REF_TAU, REF_RATE = 0.12, 1.0      # s, 1/s  양방향: 치료사 굽힘을 환자 쪽 목표로 넘길 때 고르게 하는 시간 / 가장 빠른 빠르기 (1.0 = 90°/s)
PV_TAU, PV_GATE, PV_SEEN = 2.0, 0.12, 0.5      # s, 굽힘, s  끌려가는 손의 비전 보정: 이 시간 넘게 끊기지 않고 보였고 · 엔코더가 허락하는 범위 안이고 · 지금 값과 이만큼 안에서 맞을 때만, 이 시간에 걸쳐 천천히
VSH_MAX = 40.0                     # °   시작할 때 비전 기준을 이보다 많이 옮겨야 하면 (마커를 잘못 잡은 것) 옮기지 않는다
ZERO_WAIT = 30.0                   # s  0점 맞추기: 비전에 안 보이는 손가락을 이만큼 기다린다. 그래도 안 보이면 그 손가락은 0점을 맞추지 않는다 (12/20: 편 자세로 치고 넘어가지 않는다)
CAL_VIS_WAIT = 15.0                # s  모터 측정: 편 자세에서 마커가 안 보이면 이만큼 기다린 뒤 비전 값 없이 진행한다 (그 지도는 나중에 0점을 맞출 수 없다고 알린다)
QOFF_FAST, QOFF_RATE = 0.08, 0.4   # 읽는 줄을 바꾼 뒤 이어 붙인 양이 이보다 크면 (방향이 바뀌는 동안 놓친 움직임) 이 빠르기 [굽힘/s] 로 줄인다. 그보다 작으면 손가락이 움직이는 만큼만
KST_MAX = 150.0                    # °/N  지도에 적는 '힘 1 N 에 줄이 늘어나는 양' 의 상한 (이보다 크게 나오면 측정이 이상한 것)
KST_USE = 1.0                      # 연결 힘이 걸린 줄로 굽힘을 읽을 때, 늘어난 양을 이 비율만큼 뺀다 (0 = 안 뺌)
KST_TAU = 0.15                     # s  늘어난 양을 뺄 때 쓰는 힘은 이 시간만큼 천천히 따라가게 한다: 힘이 변하고 스풀이 실제로 돌기까지 시간이 걸리는데,
                                   #    그보다 먼저 빼면 읽은 굽힘이 상대에게서 멀어지는 쪽으로 튀어 연결 힘이 더 커진다 (12/20 가상 시험에서 두 장갑이 서로 흔들었음). 늦게 빼면 힘이 잠깐 줄 뿐
FCC_SLEW = 2.0                     # N/s  '반대쪽 줄이 감기는 만큼 연결 힘에 보태는 양' 이 변하는 속도 상한 (이 힘이 굽힘을 읽는 줄에 걸릴 수 있어서, 급하게 변하면 읽은 굽힘이 흔들린다)
SENSE_OFF = 0.5                    # 연결 힘이 SENSE_F 의 이 비율 아래로 내려가야 '당기는 줄 없음' 으로 되돌린다 (문턱에서 읽는 줄이 오락가락하지 않게)
LINK_DEFAULT = dict(K1=5.0, B1=0.3, K2=5.0, B2=0.3, f_max=5.0, dz_on=0, dz_gain=0.7, q_p=0.0, v_rate=0.5, q_under=15.0)
# q_under [°] (12/21 사용자 요청): 굽힘 0 (측정 때의 편 자세) 보다 이만큼 더 펴진 쪽까지 읽고, 상대가 그만큼 더 펴면 따라 편다.  두 장갑 같은 규칙.
#   환자는 측정 때 손가락이 조금 굽은 채일 수 있다 → 치료사가 더 펴는 쪽으로 움직이면 환자 손가락도 측정 때의 편 자세보다 더 펴지게.  4.5 이하 = 12/20 과 같음
MT_UP, MT_DOWN, MT_PAY, MT_PAY_V = 3.0, 6.0, 0.5, 600.0      # 모터 확인: 올리는 / 내리는 빠르기 [N/s], 푸는 힘 [N], 푸는 속도 상한 [°/s]
CAL_MAX_S = 180.0
# 방향을 아는 문턱. 12/16 실제 기록: 가만히 있을 때 엔코더 속도는 99 % 가 5°/s 아래, 엄지 EXT 스풀은 다 굽혀도 140~160° 만 돈다 (4 초에 굽히면 약 40°/s)
V_DRAG = 12.0                      # °/s 스풀이 이보다 빨리 풀려 나가면 '손가락이 끌고 있다' (도는 중의 값은 RUN 의 v_th)
# ── 느린 손 보완판 (실행할 때 --slow).  원래 판은 '스풀이 풀려 나가는 빠르기' 로 방향을 안다 → 아주 천천히 움직이는 손은 양 끝이 빠진다.
#    보완판은 '스풀이 풀려 나간 양' 으로 안다: 가장 많이 감겼던 자리에서 D_OUT 넘게 풀렸고, 그 뒤로도 T_PROG 초 안에 0.5° 씩 더 풀리고 있으면 '끌려 나가는 중'.
SLOW = False
D_OUT, D_IN, T_PROG = 5.0, 3.0, 0.8       # ° / ° / s
D_ZZ = 8.0                                # °  캘리브레이션 기록을 나눌 때: 스풀이 이보다 적게 되돌아간 것은 방향이 바뀐 것으로 보지 않는다
CAL_MAX_SLOW = 300.0                      # s  보완판의 캘리브레이션 제한 시간 (원래 판은 CAL_MAX_S)
QD_RMSE = (0.05, 0.02)                    # 따라가기 오차를 세는 굽힘 빠르기의 아래 한계 (원래 판, 보완판).  0.05 = 4.5°/s
# 기록 파일 이름에 쓰는 탭 이름 (안쪽 이름의 앞머리 → 탭 이름)
LOG_NAMES = (("cal_", "캘리브레이션"), ("zero", "0점맞추기"), ("motor", "모터"), ("free", "자유움직임"), ("link_virtual", "양방향_가상"), ("link_pair", "양방향"),
             ("motion_", "움직임전달"), ("force_dq_", "힘전달_굽힘각차이"), ("force_K_", "힘전달_K"))


def set_slow(on):
    global SLOW
    SLOW = bool(on)


V_DRAG_OFF = 8.0                   # °/s 캘리브레이션 기록을 나중에 나눌 때 (앞뒤 0.1 초의 평균 속도라 잡음이 더 작다)
# ── 실험 (제어 점검용의 탭 ⑥ ⑦)
MX_DEFAULT = dict(step_deg=100.0, steps=4, rate=100.0, t_hold=2.0, t_rest=2.0, reps=5, f_lim=4.0, t_idle=0.0)
MX_SPEC = [("step_deg", "한 단계에 감는 양 (FLEX 엔코더) [°]"), ("steps", "단계 수"), ("rate", "감는 빠르기 [°/s]"), ("t_hold", "단계마다 멈추는 시간 [s]"),
           ("t_rest", "반복 사이 쉬는 시간 [s]"), ("reps", "반복 횟수"), ("f_lim", "모터 힘 상한 [N] (최대 8)"), ("t_idle", "당기지 않는 줄에 거는 힘 [N] (기본 0)")]
FX_DEFAULT = dict(K=8.0, dq_deg=45.0, K_max=10.0, t_up=6.0, t_hold=2.0, t_down=6.0, t_rest=3.0, reps=5, t_lead=6.0)
FX_SPEC = [("K", "K  (굽힘각 차이 올리기에서 고정하는 값)"), ("dq_deg", "굽힘각 차이 [°]  (올리기: 끝 값 / K 올리기: 고정 값)"), ("K_max", "K 끝 값  (K 올리기)"),
           ("t_up", "올리는 시간 [s]"), ("t_hold", "유지 [s]"), ("t_down", "내리는 시간 [s]"), ("t_rest", "쉬는 시간 [s]"), ("reps", "반복 횟수"),
           ("t_lead", "시작 전 손끝을 올려놓는 시간 [s]")]
FX_ON = 0.2                        # N  손끝 힘이 시작 전보다 이만큼 커지면 '힘이 전달되기 시작' 으로 본다
MX_PAY = 0.5                       # N  움직임 전달 실험에서 스풀을 풀어 주는 힘의 상한
SIM_SPAN = {"T": (244.0, -162.0), "I": (804.0, -546.0), "M": (647.0, -358.0)}      # 가상 손가락의 스풀이 도는 폭 (FLEX, EXT): 12/16 G1 기록에서 본 값
# 화면 그래프용 기록 (u.h20, 초당 25 개): 아래 순서의 튜플
H_T, H_VDEG, H_Q, H_QP, H_FV, H_FK, H_FDZ, H_CF, H_CE, H_AF, H_AE, H_FD, H_ED, H_QV, H_DIR = range(15)      # H_DIR (12/21): 그때 따르던 지도 ("flex" | "ext") — ④ 탭의 '지나간 길' 그림용


# ═══════════════════════════════════════════════════════ 가상 손가락 (장갑 안의 마찰을 넣은 것)
def install_sim3():
    """줄이 장갑 안을 지나는 길의 마찰을 넣은 가상 손가락.  스풀 ─(줄)─ [길 마찰] ─(줄)─ 손가락
    스풀을 약하게 당기면 스풀 쪽 줄만 팽팽해지고, 길 마찰을 넘지 못하면 손가락 쪽 늘어짐은 남는다 (12/19 사용자 지적).
    길 마찰은 실제 기록 두 가지에 맞춰 0.5~0.6 N 으로 잡았다: 0.6 N 으로는 늘어진 줄이 거의 안 감겼고, 1.5 N 으로는 150~470°/s 로 손가락을 따라 감겼다 (12/13).
    그러면 모터가 손가락을 움직이기 시작하는 힘은 약 2.2 N (스풀 0.25 + 길 0.5 + 손가락 1.4) 으로, 12/08 에 잰 검지 값과 비슷하다.
    숫자는 어림값이다. 제어 흐름을 보는 데만 쓰고 절대값은 믿지 않는다."""
    if getattr(sd.SimRig, "IS3", False):
        return sd.SimRig

    class SimRig3(sd.SimRig):
        IS3, FRICS, FPATH, STR_S, STR_F = True, (0.25, 0.06), (0.5, 0.6), 25.0, 15.0
        QMIN, NEG_K = 0.0, 12.0                               # (12/21 시험용) 굽힘의 아래 끝 / 0 아래에서 되돌리는 힘 [N/굽힘].  QMIN 을 음수로 주면 편 자세보다 더 펴질 수 있는 손가락

        def __init__(self, finger, human):
            super().__init__(finger, human)
            self.x = [0.0, 0.0]                                   # 줄이 길 마찰 지점을 지난 양 (스풀 각도 단위)

        def need(self, i):
            return (self.SF if i == 0 else self.SE) * self.q

        def t_spool(self, i):
            return max(0.0, (self.th[i] - self.x[i]) / self.STR_S)

        def tension(self, i):                                     # 손가락에 걸리는 힘
            return max(0.0, (self.x[i] - self.need(i)) / self.STR_F)

        def slide(self, i):
            """줄이 길 마찰을 넘으면 그만큼 미끄러진다 (두 쪽 장력의 차이가 길 마찰과 같아지는 자리까지, 바로)."""
            th, nd, fp, a, b = self.th[i], self.need(i), self.FPATH[i], 1.0 / self.STR_S, 1.0 / self.STR_F
            net = self.t_spool(i) - self.tension(i)
            if net > fp:                                          # 스풀 쪽으로 끌려 감
                x = (th * a + nd * b - fp) / (a + b)
                self.x[i] = x if x >= nd else th - fp * self.STR_S
            elif net < -fp:                                       # 손가락 쪽으로 끌려 나감
                x = (th * a + nd * b + fp) / (a + b)
                self.x[i] = x if x <= th else nd + fp * self.STR_F

        def step(self, dt):
            self.t += dt
            n = max(8, int(math.ceil(dt / 0.0008)))
            h = dt / n
            for _ in range(n):
                for i, m in enumerate((self.f.flex, self.f.ext)):
                    net, fr = m.applied_N - self.t_spool(i), self.FRICS[i]
                    self.th[i] += (0.0 if abs(net) < fr else (net - math.copysign(fr, net)) * 2500.0) * h
                    self.slide(i)
                F = self.tension(0) - self.tension(1)
                if self.human is not None:
                    tgt = self.human(self.t)
                    if tgt is not None:
                        F += max(-8.0, min(8.0, 40.0 * (tgt - self.q) - 2.0 * self.qd))
                F -= 0.6 + 1.5 * self.q                           # 펴지려는 힘
                if self.q < 0.0:
                    F += 0.6 + (self.NEG_K - 1.5) * -self.q       # 0 아래: 저절로 펴지지 않고, 더 펴려면 힘이 든다
                F -= 1.0 * self.qd
                if abs(self.qd) < 1e-3 and abs(F) < 0.8:
                    self.qd = 0.0
                else:
                    F -= math.copysign(0.8, self.qd if self.qd else F)
                    self.qd += 5.0 * F * h
                self.q = max(self.QMIN, min(1.0, self.q + self.qd * h))
                if self.q in (self.QMIN, 1.0):
                    self.qd = 0.0
            for i, m in enumerate((self.f.flex, self.f.ext)):
                m.deg_raw = self.th[i] * getattr(m, "enc_sign", 1)

    sd.SimRig = SimRig3
    return SimRig3


# ═══════════════════════════════════════════════════════ 지도
def line_of(m, i, kind):
    """줄 i (0 = FLEX, 1 = EXT) 의 지도 선.  kind: "wind" = 모터가 감는 중 (FLEX 는 굽힐 때, EXT 는 펼 때) | "drag" = 손가락이 끌고 나가는 중"""
    if i == 0:
        return m["flex_F"] if kind == "wind" else m["ext_F"]
    return m["ext_E"] if kind == "wind" else m["flex_E"]


def ref_of(m):
    """0점의 기준: (두 줄을 당기는 힘, 그때 편 자세에서의 FLEX 엔코더, EXT 엔코더).
    모터로 측정한 지도는 측정 때 적어 둔 값(m["ref"]).  손으로 측정한 지도는 두 줄을 t_wind 로 감은 자리 = '감기는 줄' 의 선의 편 자세 값."""
    r = (m or {}).get("ref")
    if r:
        return float(r["t"]), float(r["F0"]), float(r["E0"])
    return float(m.get("t_wind", 1.5)), float(m["flex_F"][0]), float(m["ext_E"][0])


def ref_shift(m):
    """두 줄을 기준 힘으로 당겼을 때 스풀이 '끌려 나가는 줄의 선' 보다 더 감겨 있는 양 [FLEX, EXT] (편 자세에서 잰 값을 모든 자세에 쓴다)."""
    _, F0, E0 = ref_of(m)
    return [F0 - m["ext_F"][0], E0 - m["flex_E"][0]]


def vis_q(m, deg):
    """비전 각도 → 굽힘. 직선을 아는 지도면 어디서나, 편 자세 각도만 아는 지도면 편 자세 근처(±15°)에서만. 모르면 nan."""
    v = (m or {}).get("vis") or {}
    if deg != deg:
        return NAN
    tab = v.get("tab")
    if tab and v.get("full_deg"):                             # (12/20 저녁) 꺾은선 표: 실제 손은 비전 각도와 굽힘이 직선이 아니다 (처음엔 비전에 안 잡히는 마디부터 굽는다)
        if deg <= tab[0][0]:
            return tab[0][1] + (deg - tab[0][0]) / v["full_deg"]
        if deg >= tab[-1][0]:
            return tab[-1][1] + (deg - tab[-1][0]) / v["full_deg"]
        for (d0, q0), (d1, q1) in zip(tab, tab[1:]):
            if deg <= d1:
                return q0 + (q1 - q0) * (deg - d0) / max(1e-6, d1 - d0)
    if v.get("full_deg"):
        return (deg - v["zero_deg"]) / v["full_deg"]
    if v.get("open_deg") is not None and abs(deg - v["open_deg"]) <= 15.0:
        return (deg - v["open_deg"]) / Q_FULL_NOM
    return NAN


def tq_force(m, i, deg):
    """줄 i (0 = FLEX, 1 = EXT) 를 스풀 각도 deg 에서 더 감는 데 측정 때 든 힘 [N].  지도에 없으면 None.
    (모터 측정: 힘을 천천히 올리며 스풀이 어디까지 감겼는지 적어 둔 것 = '이 자리까지 오는 데 든 힘'.  12/20 환자 P1: 굽힘은 0.8 → 6.5 N, 폄은 1.0 → 5.5 N 으로 자세마다 크게 다르다)"""
    t = ((m or {}).get("tq") or {}).get("F" if i == 0 else "E")
    if not t or len(t.get("deg") or ()) < 3:
        return None
    ds, fs = t["deg"], t["N"]
    if deg <= ds[0]:
        return float(fs[0])
    if deg >= ds[-1]:
        return float(fs[-1])
    for k in range(len(ds) - 1):
        if deg <= ds[k + 1]:
            return fs[k] + (fs[k + 1] - fs[k]) * (deg - ds[k]) / max(1e-6, ds[k + 1] - ds[k])
    return float(fs[-1])


def cal_force(m, i):
    """측정 때 줄 i 를 당긴 가장 큰 힘 [N].  양방향에서 환자 쪽 연결 힘은 이 값을 넘지 않는다 (측정에서 해 본 것보다 세게 당기지 않는다).  모르면 아주 큰 값."""
    c = (m or {}).get("cal") or {}
    v = c.get("t_flex" if i == 0 else "t_ext")
    if i == 1:
        tx = ((m or {}).get("anchors") or {}).get("T_x")      # 다 펴져서 그보다 낮은 힘에서 멈췄으면 그 힘
        if tx and (v is None or tx < v):
            v = max(1.0, float(tx))
    return float(v) if v else 99.0


def tq_curve(pts, n=24):
    """(스풀 각도, 그때 당기던 힘) 표본 → {"deg": [...], "N": [...]} (각도가 커지는 순서, 힘은 줄어들지 않게 다듬음) 또는 None."""
    pts = sorted((float(d), float(f)) for d, f in pts if d == d and f == f)
    if len(pts) < 40 or pts[-1][0] - pts[0][0] < 30.0:
        return None
    lo, hi = pts[0][0], pts[-1][0]
    w = (hi - lo) / n
    out, j = [], 0
    for k in range(n):
        b = lo + (k + 1) * w
        v = []
        while j < len(pts) and (pts[j][0] < b or k == n - 1):
            v.append(pts[j][1])
            j += 1
        if len(v) >= 3:
            out.append([lo + (k + 0.5) * w, statistics.median(v)])
    if len(out) < 5:
        return None
    for k in range(1, len(out)):
        out[k][1] = max(out[k][1], out[k - 1][1])
    return dict(deg=[round(x, 1) for x, _ in out], N=[round(y, 2) for _, y in out])


def vis_table(vp):
    """(굽힘 q, 비전 각도) 표본 → [(비전 각도, 굽힘)] 꺾은선 (둘 다 커지는 순서) 또는 None.
    굽힘 칸마다 비전 각도의 가운데 값을 잡고, 굽힘이 커지는데 각도가 안 커지는 칸은 앞 칸과 합친다 (그 구간은 비전으로 굽힘을 구별할 수 없다 → 가운데로)."""
    b = [[] for _ in QS]
    for x, v in vp:
        j = int(round(x * 20))
        if 0 <= j < len(QS):
            b[j].append(v)
    out = []
    for j, v in enumerate(b):
        if len(v) < 3:
            continue
        out.append([QS[j] * len(v), statistics.median(v) * len(v), len(v)])      # [Σ굽힘, Σ각도, 개수]
        while len(out) >= 2 and out[-2][1] / out[-2][2] >= out[-1][1] / out[-1][2] - 1.0:
            a = out.pop()
            out[-1] = [out[-1][k] + a[k] for k in range(3)]
    tab = [[round(x[1] / x[2], 1), round(x[0] / x[2], 3)] for x in out]
    if len(tab) < 3 or tab[-1][1] - tab[0][1] < 0.4 or tab[-1][0] - tab[0][0] < 20.0:
        return None
    return tab


def vis_known(m):
    """이 지도가 비전 각도를 굽힘으로 바꿀 줄 아는가 (직선을 알거나, 적어도 편 자세의 각도를 안다)."""
    v = (m or {}).get("vis") or {}
    return bool(v.get("full_deg")) or v.get("open_deg") is not None


def _fill(arr, up):
    """빈 칸(None)을 이웃 값으로 메우고, 굽힐수록 FLEX 는 감기고(up) EXT 는 풀리게 다듬는다.  값이 8 칸보다 적으면 None."""
    known = [(QS[i], v) for i, v in enumerate(arr) if v is not None]
    if len(known) < 8:
        return None
    n = len(known)
    mx, my = sum(x for x, _ in known) / n, sum(y for _, y in known) / n
    slope = sum((x - mx) * (y - my) for x, y in known) / max(1e-9, sum((x - mx) ** 2 for x, _ in known))
    lo, hi = known[0], known[-1]
    out = []
    for i, q in enumerate(QS):
        if arr[i] is not None:
            out.append(arr[i])
        elif q < lo[0]:
            out.append(lo[1] + slope * (q - lo[0]))
        elif q > hi[0]:
            out.append(hi[1] + slope * (q - hi[0]))
        else:
            out.append(sd.interp([x for x, _ in known], [y for _, y in known], q))
    if up:
        for i in range(len(out) - 2, -1, -1):
            out[i] = min(out[i], out[i + 1])
    else:
        for i in range(1, len(out)):
            out[i] = min(out[i], out[i - 1])
    return [round(v, 1) for v in out]


def down_legs(x, D):
    """(느린 손 보완판) x 의 표본마다 '내려가는 구간 안인가'.  꺾인 자리(가장 높았던 표본)부터 가장 낮은 표본까지를 소급해서 표시하고, D 보다 작게 되돌아간 것은 무시한다.
    빠르기를 보지 않으므로 아주 천천히 내려가거나 중간에 멈췄다 가도 한 구간이다."""
    n = len(x)
    out = [False] * n
    if not n:
        return out
    state, start = 0, 0
    hi = lo = x[0]
    i_hi = i_lo = 0
    for k, v in enumerate(x):
        if state == 0:
            if v > hi:
                hi, i_hi = v, k
            if v < lo:
                lo, i_lo = v, k
            if v <= hi - D:
                state, start, lo, i_lo = -1, i_hi, v, k
            elif v >= lo + D:
                state, hi, i_hi = 1, v, k
        elif state == 1:
            if v > hi:
                hi, i_hi = v, k
            elif v <= hi - D:
                state, start, lo, i_lo = -1, i_hi, v, k
        else:
            if v < lo:
                lo, i_lo = v, k
            elif v >= lo + D:
                for j in range(start, i_lo + 1):
                    out[j] = True
                state, hi, i_hi = 1, v, k
    if state == -1:
        for j in range(start, n):
            out[j] = True
    return out


def cal_q(rows):
    """캘리브레이션 기록 → (굽힘 q 목록, 방향 목록, 쓸 수 있는 줄 [FLEX, EXT], 스풀이 돈 폭 [FLEX, EXT]).  rows: (t, F°, E°, 비전 각도 | nan, F 속도, E 속도)
    방향 = 풀려 나가는 스풀로 안다 (앞뒤 0.1 초): EXT 가 풀려 나가면 굽히는 중("flex"), FLEX 가 풀려 나가면 펴는 중("ext"), 아니면 None.
    굽힘 q = '끌려 나가는 줄' 이 돈 양을 0~1 로 바꾼 값 (그 줄은 손가락이 당기고 있어 늘 팽팽하다 → 손가락을 그대로 따라간다).
        굽히는 중: EXT 가 굽히기 시작한 자리 = 0, 다 굽힌 자리 = 1.     펴는 중: FLEX 가 다 편 자리 = 0, 펴기 시작한 자리 = 1.
    멈춰 있는 표본의 q 는 바로 앞 값을 잇는다 (그림용. 지도에는 쓰지 않는다).  기록이 모자라면 (None, ..)"""
    n = len(rows)
    if n < 50:
        return None, [], [False, False], [0.0, 0.0]
    if SLOW:                                                  # 보완판: 풀려 나가는 스풀을 '빠르기' 가 아니라 '내려가는 구간' 으로 찾는다 (꺾인 자리부터)
        dnF, dnE = down_legs([r[1] for r in rows], D_ZZ), down_legs([r[2] for r in rows], D_ZZ)
    ds, a, b = [], 0, 0
    for k in range(n):
        t = rows[k][0]
        while rows[a][0] < t - 0.1:
            a += 1
        while b < n - 1 and rows[b][0] < t + 0.1:
            b += 1
        span = rows[b][0] - rows[a][0]
        vF, vE = ((rows[b][1] - rows[a][1]) / span, (rows[b][2] - rows[a][2]) / span) if span > 0.05 else (0.0, 0.0)
        if SLOW:
            ds.append("flex" if (dnE[k] and not dnF[k]) else ("ext" if (dnF[k] and not dnE[k]) else None))
        else:
            ds.append("flex" if (vE < -V_DRAG_OFF and vF >= -V_DRAG_OFF) else ("ext" if (vF < -V_DRAG_OFF and vE >= -V_DRAG_OFF) else None))
    pct = lambda v, x: v[int(x * (len(v) - 1))]              # noqa: E731
    Ef, Fe = sorted(r[2] for r, d in zip(rows, ds) if d == "flex"), sorted(r[1] for r, d in zip(rows, ds) if d == "ext")
    Fs, Es = sorted(r[1] for r in rows), sorted(r[2] for r in rows)
    span = [pct(Fs, 0.98) - pct(Fs, 0.02), pct(Es, 0.98) - pct(Es, 0.02)]
    if len(Ef) < 50 or len(Fe) < 50:
        return None, ds, [False, False], span
    E0, E1, F0, F1 = pct(Ef, 0.98), pct(Ef, 0.02), pct(Fe, 0.02), pct(Fe, 0.98)      # 끌려 나가는 동안의 편 자리 / 굽힌 자리
    ok = [F1 - F0 >= SPAN_MIN[0], E0 - E1 >= SPAN_MIN[1]]
    if not any(ok):
        return None, ds, ok, span
    qs, last = [], 0.0
    for r, d in zip(rows, ds):
        if d is not None:
            use_e = ok[1] if d == "flex" else not ok[0]       # 굽히는 중에는 EXT 로, 펴는 중에는 FLEX 로 (그 줄을 못 쓰면 다른 줄로)
            last = (E0 - r[2]) / (E0 - E1) if use_e else (r[1] - F0) / (F1 - F0)
        qs.append(last)
    return qs, ds, ok, span


def build_map20(rows, P, open0=None):
    """캘리브레이션 기록 → (지도 dict, 설명 글) 또는 (None, 이유).  rows: (t, F°, E°, 비전 각도 | nan, F 속도, E 속도).  open0 = 0점을 잡을 때 본 비전 각도"""
    if len(rows) < 300:
        return None, f"기록이 너무 짧음 ({len(rows)}개) → 손가락을 편 자세에서 주먹까지 서너 번 굽혔다 펴 주세요"
    qs, ds, ok, span = cal_q(rows)
    if qs is None:
        return None, f"스풀이 거의 안 돌았거나 굽혔다 편 기록이 모자람 (FLEX {span[0]:.0f}°, EXT {span[1]:.0f}°) → 줄이 걸려 있는지, 손가락을 끝까지 굽혔다 폈는지 확인"
    out = {}
    spec = (("flex_F", "flex", 1, 4, True, True), ("flex_E", "flex", 2, 5, False, False), ("ext_F", "ext", 1, 4, False, True), ("ext_E", "ext", 2, 5, True, False))
    bins = {name: [[] for _ in QS] for name, *_ in spec}     # 굽힘 칸(0.05 간격, ± 0.035)마다 스풀 각도를 모은다
    for r, x, dd in zip(rows, qs, ds):
        if dd is None:
            continue
        j0 = int(round(x * 20))
        js = [j for j in (j0 - 1, j0, j0 + 1) if 0 <= j < len(QS) and abs(x - QS[j]) <= 0.035]
        for name, d, col, vcol, wind, up in spec:
            if dd == d and not (wind and r[vcol] > V_REEL):  # 감기는 스풀이 너무 빨리 도는 표본 = 늘어진 줄을 헛감는 중 → 버린다
                for j in js:
                    bins[name][j].append(r[col])
    for name, d, col, vcol, wind, up in spec:
        arr = [statistics.median(v) if len(v) >= 5 else None for v in bins[name]]
        out[name] = _fill(arr, up)
        if out[name] is None:
            return None, (f"{'굽히는' if d == 'flex' else '펴는'} 동안의 기록이 모자람 ({'FLEX' if col == 1 else 'EXT'}: 21 칸 중 {sum(v is not None for v in arr)}칸)"
                          " → 편 자세에서 주먹까지 천천히 (한 번에 4~5 초) 서너 번")
    gap = [statistics.median(a - b for a, b in zip(out["flex_F"], out["ext_F"])), statistics.median(a - b for a, b in zip(out["ext_E"], out["flex_E"]))]
    # 비전: 편 자세의 각도, 그리고 보이는 동안의 (각도 ↔ 굽힘) 직선.  굽힌 동안 마커가 안 보였으면 직선은 없다 → 그 지도는 편 자세 근처에서만 비전을 쓴다
    vp = [(x, r[3]) for r, x, dd in zip(rows, qs, ds) if r[3] == r[3] and dd is not None]
    near = [v for x, v in vp if x <= 0.05]
    vis = dict(open_deg=round(statistics.median(near), 1) if len(near) >= 10 else (round(open0, 1) if open0 is not None else None),
               zero_deg=None, full_deg=None, r2=None, n=len(vp))
    if len(vp) >= 40 and max(x for x, _ in vp) - min(x for x, _ in vp) >= 0.4:
        n = len(vp)
        mx, my = sum(x for x, _ in vp) / n, sum(y for _, y in vp) / n
        sxx = sum((x - mx) ** 2 for x, _ in vp)
        syy = sum((y - my) ** 2 for _, y in vp)
        sxy = sum((x - mx) * (y - my) for x, y in vp)
        if sxx > 1e-9 and syy > 1e-9:
            sl, r2 = sxy / sxx, sxy * sxy / (sxx * syy)
            if sl >= 30.0 and r2 >= 0.85:
                vis.update(zero_deg=round(my - sl * mx, 1), full_deg=round(sl, 1), r2=round(r2, 3))
    m = dict(version=MAP_VERSION, method="hand", slow=bool(SLOW), q=QS, ok=ok, span=[round(span[0], 1), round(span[1], 1)], gap=[round(gap[0], 1), round(gap[1], 1)],
             t_wind=P["t_wind"], t_hold=P["t_hold"], vis=vis, samples=len(rows), date=time.strftime("%Y-%m-%d %H:%M:%S"), **out)
    txt = (f"스풀이 돈 폭 FLEX {span[0]:.0f}° · EXT {span[1]:.0f}°,  굽힐 때와 펼 때 선의 차이(가운데 값) FLEX {gap[0]:+.0f}° · EXT {gap[1]:+.0f}°")
    for i, nm in enumerate(("FLEX", "EXT")):
        if not ok[i]:
            txt += f"\n   ※ {nm} 스풀이 거의 안 돌았습니다 ({span[i]:.0f}°) → 이 줄은 굽힘을 읽는 데 쓰지 않습니다 (줄이 걸려 있는지 확인)"
    if vis["full_deg"]:
        txt += (f"\n   비전: 굽힘 0 = {vis['zero_deg']:.0f}°, 굽힘 1 까지 {vis['full_deg']:.0f}° (표본 {vis['n']}개, 직선 R² {vis['r2']:.2f}"
                + (f", 꺾은선 {len(vis['tab'])}점" if vis.get("tab") else "") + ") → 0점 맞추기와 움직이는 동안의 굽힘 읽기에 씀")
    elif vis["open_deg"] is not None:
        txt += f"\n   비전: 굽힌 동안은 마커가 거의 안 보임 (표본 {vis['n']}개) → 편 자세의 각도 {vis['open_deg']:.0f}° 만 저장 (0점 맞추기에만 씀)"
    else:
        txt += "\n   비전: 마커가 안 보여 저장한 값이 없음 → 이 지도로는 나중에 0점을 맞출 수 없습니다 (마커가 보이게 하고 다시 측정)"
    return m, txt


def build_motor_map(rows, a, P, open0=None):
    """모터 측정 (모터가 최대 힘까지 올려 굽혔다 편 기록) → (지도 dict, 설명 글) 또는 (None, 이유).
    rows : (t, F°, E°, 비전 각도 | nan, F 속도, E 속도, 단계 "flex" | "rel" | "ext", 그때 당기는 힘 [N])
    a    : 측정 도중에 적어 둔 값.  F0, E0 = 기준 (편 자세, 두 줄 t_ref) / f_zero, e_zero = 편 자세, 두 줄 0 N / E_full, F_hold = 최대 힘으로 굽혀 버티는 동안
           E_s, F_s = 굽힌 뒤 힘을 내리고 쉰 뒤 (펴기 시작 전) / E_x, T_x = 펴기가 끝난 순간의 EXT 와 그때 힘 / v_x = 그때 비전 각도 (보였으면) / E_e, F_e = 다 끝난 뒤
    힘을 거는 순서는 1216 과 같다 (12/20 실제 장갑: 당기지 않는 줄에 힘이 조금만 걸려 있어도 그 줄이 안 풀려 손가락이 못 움직였다 → 당기지 않는 줄은 0 N, 펴는 동안 FLEX 는 모터가 풀어 준다).
    굽힘 q : 굽히는 동안은 EXT 엔코더 (0 N 으로 둔 EXT 가 손가락에 끌려 나간 양. 편 자세 = 0, 최대 힘으로 굽힌 자리 = 1).
             펴는 동안은 FLEX 를 모터가 풀어 주므로 엔코더로는 굽힘을 알 수 없다 → 비전이 보인 구간만 (굽히는 동안 맞춰 둔 '비전 각도 ↔ 굽힘' 직선으로) 쓴다.
    지도 선: flex_F = 굽히는 동안 모터가 당긴 FLEX 의 자리,  flex_E = 그동안 끌려 나간 EXT (직선),
             ext_E  = 펴는 동안 모터가 당긴 EXT 의 자리 (비전이 보인 칸만 잰 값, 나머지는 flex_E + 두 선의 차이),
             ext_F  = 줄이 팽팽하되 세게 당기지 않을 때의 FLEX 자리.  재지 못한다 (펴는 동안 FLEX 는 풀려 있다) → flex_F 에서 '힘에 늘어난 몫' 을 뺀 값."""
    e0, f0 = a["e_zero"], a["f_zero"]
    spanE, spanF = e0 - a["E_full"], a["F_hold"] - f0
    if spanE < SPAN_MIN[1]:
        return None, (f"굽히는 동안 EXT 스풀이 거의 안 풀려 나옴 ({spanE:.0f}°) → 손가락이 안 굽었거나 EXT 줄이 걸려 있지 않습니다. "
                      "'굽힐 때 최대 힘' 을 올리거나 줄을 확인하세요")
    qE = lambda E: (e0 - E) / spanE                           # noqa: E731

    def binned(pts):
        b = [[] for _ in QS]
        for x, v in pts:
            j0 = int(round(x * 20))
            for j in (j0 - 1, j0, j0 + 1):
                if 0 <= j < len(QS) and abs(x - QS[j]) <= 0.035:
                    b[j].append(v)
        return [statistics.median(v) if len(v) >= 5 else None for v in b]
    # 굽힘 지도: 손가락이 움직이기 시작한 뒤 (굽힘 2 % 부터) 의 FLEX.  너무 빨리 감기는 표본(늘어진 줄을 헛감는 중)은 뺀다
    fl = [r for r in rows if r[6] == "flex" and r[4] <= V_REEL and qE(r[2]) >= 0.02]
    arr = binned([(qE(r[2]), r[1]) for r in fl])
    flex_F = _fill(arr, True)
    if flex_F is None:
        return None, (f"굽히는 동안의 기록이 모자람 (21 칸 중 {sum(v is not None for v in arr)}칸) → 손가락이 한 번에 튀듯이 굽었거나 거의 안 굽음. '힘을 올리는 속도' 를 낮춰 다시")
    flex_E = [round(e0 - spanE * q, 1) for q in QS]
    fF = binned([(qE(r[2]), r[7]) for r in fl])                # 칸마다 그때 당기던 힘
    kn = [(j, v) for j, v in enumerate(fF) if v is not None]
    fFf = [min(kn, key=lambda x: abs(x[0] - j))[1] for j in range(len(QS))] if kn else [P["t_flex"]] * len(QS)
    # 비전: 편 자세의 각도 (기준을 잡을 때 본 값), 굽히는 동안 보인 구간의 (각도 ↔ 굽힘) 직선
    vp = [(qE(r[2]), r[3]) for r in rows if r[6] == "flex" and r[3] == r[3]]
    near = [v for x, v in vp if x <= 0.05]
    vis = dict(open_deg=round(open0, 1) if open0 is not None else (round(statistics.median(near), 1) if len(near) >= 10 else None), zero_deg=None, full_deg=None, r2=None, n=len(vp))
    if len(vp) >= 40 and max(x for x, _ in vp) - min(x for x, _ in vp) >= 0.4:
        n = len(vp)
        mx, my = sum(x for x, _ in vp) / n, sum(y for _, y in vp) / n
        sxx, syy = sum((x - mx) ** 2 for x, _ in vp), sum((y - my) ** 2 for _, y in vp)
        sxy = sum((x - mx) * (y - my) for x, y in vp)
        if sxx > 1e-9 and syy > 1e-9:
            sl, r2 = sxy / sxx, sxy * sxy / (sxx * syy)
            tab = vis_table(vp)
            if sl >= 30.0 and r2 >= 0.85:
                vis.update(zero_deg=round(my - sl * mx, 1), full_deg=round(sl, 1), r2=round(r2, 3))
            elif tab:                                         # 직선으로는 안 맞지만 꺾은선은 있다 → 양 끝을 이은 기울기를 대표값으로
                fd = (tab[-1][0] - tab[0][0]) / (tab[-1][1] - tab[0][1])
                if fd >= 30.0:
                    vis.update(zero_deg=round(tab[0][0] - fd * tab[0][1], 1), full_deg=round(fd, 1), r2=round(r2, 3))
            if tab and vis["full_deg"]:
                vis["tab"] = tab
    vq = (lambda d: vis_q(dict(vis=vis), d)) if vis["full_deg"] else None      # noqa: E731
    # FLEX 의 '세게 당기지 않을 때' 선 (어림): 편 자세에서는 기준 자리 F0 (두 줄 t_ref).  굽힘 지도는 그보다 큰 힘으로 당긴 자리라 줄이 늘어난 만큼 더 감겨 있다
    #   → 힘 1 N 에 늘어나는 양 kF = (굽힘 지도의 첫 칸 − F0) / (그때 힘 − t_ref) 로 잡고, 칸마다 그때 힘에 맞춰 뺀다
    d0, df = flex_F[0] - a["F0"], fFf[0] - P["t_ref"]
    kF = clamp(d0 / df, 0.0, KST_MAX) if (df >= 0.5 and d0 > 0.0) else 0.0
    # 최대 힘에서 0 N 으로 내릴 때 FLEX 가 저절로 되돌아간 양도 '늘어났던 몫' 이다 (스풀 마찰 때문에 일부만 돌아오므로 실제보다 작게 나온다) → 둘 중 큰 쪽
    if a.get("F_s") is not None and P["t_flex"] >= 1.0:
        kF = max(kF, clamp((a["F_hold"] - a["F_s"]) / P["t_flex"], 0.0, KST_MAX))
    ext_F = [flex_F[j] - d0 - kF * (fFf[j] - fFf[0]) for j in range(len(QS))]
    for i in range(1, len(ext_F)):
        ext_F[i] = max(ext_F[i], ext_F[i - 1])
    ext_F = [round(v, 1) for v in ext_F]
    okF = ext_F[-1] - ext_F[0] >= SPAN_MIN[0]
    # 폄 지도: 비전이 보인 구간의 EXT (힘 1 N 넘게 당기는 중, 헛감는 표본은 뺌).  못 잰 칸은 '굽힘 지도의 EXT + 두 선의 차이' 로 채운다 (1216 과 같은 방법)
    ex = [(vq(r[3]), r[2], r[7]) for r in rows if r[6] == "ext" and r[3] == r[3] and r[7] >= 1.0 and abs(r[5]) <= 300.0] if vq else []
    arr = binned([(x, e) for x, e, _ in ex])
    fE = binned([(x, t) for x, _, t in ex])
    known = [(j, v) for j, v in enumerate(arr) if v is not None]
    v_x = a.get("v_x")
    q_x = clamp(vq(v_x), -0.1, 0.6) if (vq and v_x is not None) else 0.0          # 펴기가 끝났을 때의 굽힘 (비전이 안 보였으면 다 펴진 것으로 본다)
    end_off = max(0.0, a.get("E_x", a["E_e"]) - (e0 - spanE * q_x))
    off = statistics.median(v - flex_E[j] for j, v in known) if len(known) >= 3 else end_off
    # 못 잰 칸: 잰 칸 + 펴기가 끝난 자리 (q_x, E_x) + 펴기 시작한 자리 (힘을 내리고 쉰 뒤의 EXT) 를 잇는 꺾은선으로 채운다.  그 바깥은 굽힘 지도의 기울기로 잇는다
    #   (12/20 실제 기록: 중지는 2 칸만 재졌고, 나머지를 '굽힘 지도 + 일정한 차이' 로 채웠더니 마지막 칸에서 390° 가 한 번에 뛰었다.
    #    EXT 는 펴기 시작할 때는 안 늘어나 있고, 힘이 커질수록 늘어나 더 감긴다 → 차이가 일정하지 않다)
    pts = [(QS[j], v) for j, v in known]
    for qp, vp_ in ((max(0.0, q_x), a.get("E_x")), (clamp(qE(a["E_s"]), 0.6, 1.0) if a.get("E_s") is not None else None, a.get("E_s"))):
        if qp is not None and vp_ is not None and all(abs(qp - x) > 0.075 for x, _ in pts):
            pts.append((qp, vp_))
    pts.sort()
    fE_at = lambda x: e0 - spanE * x                          # noqa: E731
    ext_E = []
    for j, v in enumerate(arr):
        x = QS[j]
        if v is not None or not pts:
            ext_E.append(v if v is not None else flex_E[j] + off)
        elif x <= pts[0][0]:
            ext_E.append(pts[0][1] + fE_at(x) - fE_at(pts[0][0]))
        elif x >= pts[-1][0]:
            ext_E.append(pts[-1][1] + fE_at(x) - fE_at(pts[-1][0]))
        else:
            (x0, y0), (x1, y1) = next((p0, p1) for p0, p1 in zip(pts, pts[1:]) if p0[0] <= x <= p1[0])
            ext_E.append(y0 + (y1 - y0) * (x - x0) / max(1e-6, x1 - x0))
    for i in range(1, len(ext_E)):
        ext_E[i] = min(ext_E[i], ext_E[i - 1])
    ext_E = [round(v, 1) for v in ext_E]
    gap = [statistics.median(x - y for x, y in zip(flex_F, ext_F)), statistics.median(x - y for x, y in zip(ext_E, flex_E))]
    # 힘 1 N 에 줄이 늘어나는 양 [°/N] (FLEX, EXT).  양방향에서 연결 힘이 걸린 줄로 굽힘을 읽을 때, 힘 때문에 더 감긴 만큼을 빼는 데 쓴다
    kE = [(arr[j] - flex_E[j]) / fE[j] for j in range(len(QS)) if arr[j] is not None and fE[j] is not None and fE[j] >= 0.5]
    if len(kE) >= 3:
        kEv = statistics.median(kE)
    else:
        kEv = end_off / a["T_x"] if a.get("T_x", 0.0) >= 1.0 else 0.0
    kst = [round(kF, 1), round(clamp(kEv, 0.0, KST_MAX), 1)]
    # 움직이기 시작하는 힘 (데드존): 힘을 올리는 동안 굽힘이 5 % 넘게 변하고 돌아오지 않는 첫 힘 (1216 과 같은 계산. 굽힐 때는 엔코더, 펼 때는 비전으로 본 굽힘)
    dz = [c16.onset([(r[7], qE(r[2])) for r in rows if r[6] == "flex"], 1.0),
          c16.onset([(r[7], vq(r[3])) for r in rows if r[6] == "ext" and r[3] == r[3]], -1.0) if vq else None]
    # 줄을 그 자리까지 감는 데 든 힘 (스풀 각도 → 힘).  양방향에서 '자세별 보상' 에 쓴다 (데드존 값 하나로는 굽힌 자세에서 필요한 힘을 못 맞춘다)
    tq = dict(F=tq_curve([(r[1], r[7]) for r in rows if r[6] == "flex" and r[4] <= V_REEL]),
              E=tq_curve([(r[2], r[7]) for r in rows if r[6] == "ext" and abs(r[5]) <= 300.0]))
    m = dict(version=MAP_VERSION, method="motor", slow=bool(SLOW), q=QS, ok=[bool(okF), True], tq=tq, span=[round(spanF, 1), round(spanE, 1)], gap=[round(gap[0], 1), round(gap[1], 1)],
             t_wind=P["t_ref"], t_hold=0.0, ref=dict(t=P["t_ref"], F0=round(a["F0"], 1), E0=round(a["E0"], 1)), dz=dz, kst=kst, ext_est=True,
             cal={k: P[k] for k in ("t_flex", "t_ext", "rate", "t_pre", "hold", "release", "rest", "t_ref", "pay_flex", "pay_lead")},
             anchors={k: round(v, 1) for k, v in a.items() if v is not None},
             ext_measured=len(known), vis=vis, samples=len(rows), date=time.strftime("%Y-%m-%d %H:%M:%S"),
             flex_F=flex_F, flex_E=flex_E, ext_F=ext_F, ext_E=ext_E)
    txt = (f"최대 힘 굽힘 {P['t_flex']:g} N · 폄 {P['t_ext']:g} N.  스풀이 돈 폭 FLEX {spanF:.0f}° · EXT {spanE:.0f}°,  "
           f"굽힐 때와 펼 때 선의 차이(가운데 값) FLEX {gap[0]:+.0f}° · EXT {gap[1]:+.0f}°")
    txt += "\n   움직이기 시작한 힘(데드존): " + ",  ".join(f"{nm} {'못 잼' if v is None else f'{v:.1f} N'}" for nm, v in zip(("굽힘", "폄"), dz))
    txt += f"\n   힘 1 N 에 줄이 늘어나는 양: FLEX {kst[0]:.0f}°/N · EXT {kst[1]:.0f}°/N"
    txt += "\n   FLEX 의 '세게 당기지 않을 때' 선은 잰 값이 아니라 굽힘 지도에서 힘에 늘어난 몫을 뺀 값입니다 (펴는 동안 FLEX 는 모터가 풀어 주므로 잴 수 없음)"
    if not okF:
        txt += "\n   ※ FLEX 스풀이 돈 폭이 너무 작습니다 → 굽힘은 EXT 줄로만 읽습니다"
    if len(known) >= 8:
        txt += f"\n   폄 지도 (EXT): 비전이 보인 {len(known)}칸 (21 칸 중) 을 쟀습니다"
    elif known:
        txt += f"\n   ※ 폄 지도 (EXT): 비전이 보인 칸이 적습니다 (21 칸 중 {len(known)}칸) → 나머지는 굽힘 지도에서 옮겨 채웠습니다"
    else:
        txt += f"\n   ※ 폄 지도 (EXT): 펴는 동안 비전이 안 보여 재지 못함 → 굽힘 지도를 {off:+.0f}° 옮겨 썼습니다 (펴기가 끝났을 때 EXT 가 편 자세보다 더 감긴 양)"
    if vis["full_deg"]:
        txt += (f"\n   비전: 굽힘 0 = {vis['zero_deg']:.0f}°, 굽힘 1 까지 {vis['full_deg']:.0f}° (표본 {vis['n']}개, 직선 R² {vis['r2']:.2f}"
                + (f", 꺾은선 {len(vis['tab'])}점" if vis.get("tab") else "") + ") → 0점 맞추기와 움직이는 동안의 굽힘 읽기에 씀")
    elif vis["open_deg"] is not None:
        txt += f"\n   비전: 굽힌 동안은 마커가 거의 안 보임 (표본 {vis['n']}개) → 편 자세의 각도 {vis['open_deg']:.0f}° 만 저장 (0점 맞추기는 편 자세에서만 됩니다)"
    else:
        txt += "\n   ※ 비전: 마커가 안 보여 저장한 값이 없음 → 이 지도로는 나중에 0점을 맞출 수 없습니다 (마커가 보이게 하고 다시 측정)"
    return m, txt


# ═══════════════════════════════════════════════════════ 손가락 하나
class Unit20(c16.Unit):
    """손가락 하나: 고른 지도 + 굽힘 읽기 + 지도 따라가기 + 연결 힘."""

    def __init__(self, f, fid, key, glove, hand):
        super().__init__(f, fid, key, glove, hand)
        self.m, self.m_path, self.m_tag = None, "", ""        # 고른 지도, 파일, 화면에 보일 이름
        self.bias = [0.0, 0.0]                                # 비전으로 배운 보정값 (줄마다, 굽힘 단위). 0점을 다시 맞추면 0
        self.h20 = collections.deque(maxlen=500)              # 화면 그래프용 (20 초)
        self.zero_n = 0                                       # 엔코더 기준을 옮긴 횟수 (방금 만든 지도가 지금 엔코더 기준과 같은지 보는 데 쓴다)
        self.run_reset(0.0)

    def run_reset(self, q0):
        self.dir, self.cand, self.cand_t, self.dir_t = "flex", None, 0.0, 9.0
        self.dir_lock = None                                  # (힘 전달 실험) 방향을 이 값으로 고정. 보통은 None = 스풀을 보고 판정
        self.zst, self.zref, self.ztp, self.zt = ["in", "in"], [None, None], [-9.0, -9.0], 0.0     # (보완판) 스풀마다: 감기는 중/풀려 나가는 중, 기준 자리, 마지막으로 더 풀린 때
        self.q, self.qd, self.q_ok = q0, 0.0, False
        self.sk, self.qa_prev, self.qoff, self.gap0 = None, None, 0.0, 0.0      # 굽힘을 읽는 줄 (0 = FLEX, 1 = EXT) / 지난 주기 값 / 줄을 바꿀 때 이어 붙인 양
        self.sett = None                                      # 읽는 줄을 막 바꿨을 때: None = 그 줄의 힘이 내려가기를 기다리는 중, 숫자 = 남은 가라앉는 시간, 0 = 끝
        self.settling = False
        self.bw = 0.0                                         # 1 = 굽힐 때 지도, 0 = 펼 때 지도 (손가락이 BR_DQ 만큼 움직이는 동안 넘어간다). 편 손에서 시작하므로 0
        self.offq = [[0.0] * len(QS), [0.0] * len(QS)]        # 자세(굽힘 칸)마다 목표를 내려 둔 양 [°] (FLEX, EXT): 상한 힘으로도 못 닿는 자리에서 계속 당기지 않게 (1216 과 같은 규칙)
        self.off, self.off_t, self.dg = [0.0, 0.0], [0.0, 0.0], [False, False]
        self.Ipid = [0.0, 0.0]
        self.ft = 0.0                                         # 지금 '팽팽하다' 고 보는 힘
        self.cmd, self.tot = [0.0, 0.0], [0.0, 0.0]           # 따라가기 지령 / 모터로 나간 힘 (따라가기와 연결 힘을 섞은 뒤)
        self.tgt, self.e = [NAN, NAN], [NAN, NAN]             # 지금 굽힘에서 지도가 말하는 스풀 각도 / 따라가는 줄의 오차
        self.quiet, self.ap_prev, self.drag_t = [9.0, 9.0], [0.0, 0.0], [0.0, 0.0]
        self.qv, self.vdiff = NAN, NAN
        self.fv = self.F_k = self.F_dz = self.F_raw = 0.0
        self.link, self.link_ok, self.lv, self.bad_t, self.kb = None, True, 0.0, 0.0, None
        self.pull = None                                      # 연결 힘이 당기는 줄 (SENSE_F 넘을 때)
        self.vq, self.vqd = NAN, 0.0                          # 가상 상대의 굽힘
        self.st = dict(n=0, s=0.0, mx=0.0)                    # 따라가기 오차 통계 (움직이는 동안)
        self.pid = False                                      # 이번 주기에 감기는 줄이 PID 로 지도를 따라갔는가
        self.th, self.F_cc = 0.0, 0.0                         # 걸어 두는 힘 / 반대쪽 줄이 감기는 만큼 연결 힘에 보탠 양
        self.strd = 0.0                                       # 굽힘을 읽는 줄이 연결 힘 때문에 늘어났다고 보고 뺀 양 [°]
        self.cc_p = None                                      # F_cc 를 보태고 있는 줄
        self.fs, self.lead = 0.0, False                       # 읽는 줄에 걸린 연결 힘 (천천히 따라간 값) / 연결 힘을 거슬러 앞서 움직이는 중
        self.still = [9.0, 9.0]                               # 줄마다: 모터 힘이 변하지 않은 지 [s]
        self.frate, self.win_t = [0.0, 0.0], [0.0, 0.0]       # 줄마다: 모터 힘이 변하는 빠르기 [N/s] / 감기고 있는 시간 [s]
        self.dage, self.pl_prev = [9.0, 9.0], None            # 줄마다: 마지막으로 끌려 나간 뒤 지난 시간 [s] / 지난 주기에 연결 힘이 당기던 줄
        self.src, self.qv_last, self.voff = None, NAN, 0.0    # 굽힘을 어디서 읽는가 ("vis" 비전 | "enc" 끌려 나가는 줄 | "hold" 그대로) / 지난 주기의 비전 굽힘 / 비전 값에 이어 붙인 양
        self.vage = 0.0                                       # 비전 값이 새로 온 뒤 지난 시간
        self.w, self.bq = [0.0, 1.0], 0.0                     # 줄마다 '감기는 지도' 의 비중 (FLEX, EXT). 편 손에서 시작하므로 EXT 가 감기는 쪽 / 지도가 넘어가기 전의 놀음
        self.qbuf, self.qt, self.lost_t = [], q0, 9.0         # 최근 비전 굽힘 (시각, 값) / 고르기 전의 굽힘 / 비전이 안 보인 시간
        self.sk_t, self.dprev = 0.0, None                     # (비전 없을 때) 읽던 줄이 멈춘 지 [s] / 지난 주기의 스풀 각도
        self.fadd, self.fadd_t = [0.0, 0.0], [0.0, 0.0]       # 줄마다: 모터에 더 얹은 마찰 몫 [N] / 푸는 쪽이 막힌 시간 (1216 과 같음)
        self.wi = 1                                           # 지금 감기는 쪽 줄 (0 = FLEX, 1 = EXT)
        self.vsh = 0.0                                        # 이번 실행에서 비전 각도에 더하는 값 [°] (시작할 때의 편 자세에 맞춘 양. None = 시작할 때 안 보여서 모름)
        self.vbuf = []                                        # 시작 전 (줄을 팽팽하게 하는 동안) 본 비전 각도
        self.drv = False                                      # 연결 힘에 끌려가는 손 (양방향의 환자 장갑 · 가상 상대): 굽힘을 엔코더와 지도로 읽는다
        self.soft = True                                      # 연결 힘을 천천히 바꾼다 (힘 전달 실험만 옛 값 그대로)
        self.free, self.calm = [False, False], [0.0, 0.0]     # 줄마다: 스풀이 혼자 도는 중 / 느려진 지 [s]
        self.Pc = [0.0, 0.0]                                  # 줄마다: 따라가기 힘 가운데 P 몫 (감는 쪽으로 커질 때만 천천히)
        self.qL, self.qU = NAN, NAN                           # (끌려가는 손) 엔코더가 허락하는 굽힘의 범위: FLEX 가 감긴 만큼은 굽어 있다 / EXT 가 감긴 만큼은 펴져 있다
        self.tE, self.tE_deg = 0.0, None                      # (끌려가는 손) EXT 줄에 걸려 있다고 보는 힘 [N] (그만큼 줄이 늘어나 있다) / 지난 주기의 EXT 엔코더
        self.qr, self.qrd = q0, 0.0                           # (치료사) 환자 쪽으로 넘기는 목표 굽힘 · 그 속도
        self.stall_t, self.rest, self.relief = 0.0, None, 1.0     # 당기는데 안 움직인 시간 / 쉬는 중이면 (그때의 목표, 당기던 줄) / 쉬느라 줄인 힘의 비율
        self.seen_t = 0.0                                     # 비전이 끊기지 않고 보인 시간
        self.tn, self.t_deg = [0.0, 0.0], [None, None]        # 줄마다: 걸려 있다고 보는 힘 [N] (그만큼 줄이 늘어나 있다) / 지난 주기의 엔코더
        self.rk, self.roff = None, 0.0                        # 지금 굽힘을 읽는 줄 (손가락에 끌려 나가는 줄) / 읽는 줄이 바뀔 때 이어 붙인 양
        self.qun = getattr(self, "qun", Q_UNDER_OLD)          # (12/21) 굽힘 0 아래로 읽고 따라가는 폭 (step_run 이 화면 값으로 넣는다)
        self.dr_t, self.dr_age = [0.0, 0.0], [9.0, 9.0]       # 줄마다: 끌려 나가고 있는 시간 / 마지막으로 끌려 나간 뒤 지난 시간
        self.ki = [0.0, 0.0]                                  # 줄마다: 늘어진 줄을 거두려고 천천히 올린 힘 [N]
        self.hd_t = [0.0, 0.0]                                # 줄마다: 세게 당겨진 채 멈춰 있는 시간
        self.cs = 1.0                                         # 자세별 보상을 얼마나 넣는가 (0~1).  손가락이 연결 힘을 거슬러 움직이는 동안 0 으로
        self.kc = [0.0, 0.0]                                  # 줄마다: 지난 주기에 거두는 힘 [N] (스풀이 천천히 돌 때만 — 팽팽한 줄을 늘이고 있었다는 뜻)
        self.st_t, self.ku_t, self.tz = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]     # 줄마다: 거두는 힘에도 안 도는 시간 / 센 힘으로 거둔 시간 / 팽팽하다고 받아들여 목표를 낮춘 양 [°]
        self.pl, self.lx, self.stall_deg = None, 0.0, None    # (끌려가는 손) 마지막으로 연결 힘이 당긴 줄 / 반대쪽 줄을 더 풀어 준 양 [°] / 안 움직이는지 볼 때의 기준 스풀 각도
        self.T_comp = 0.0                                     # 지금 자리에서 그 줄을 더 감는 데 측정 때 든 힘 [N] (자세별 보상의 바탕. 기록용)

    @property
    def deg(self):
        return self.q * Q_DEG

    def detect(self, v_th, dt, qd=None, qd_th=0.1):
        """방향 판정. 모터가 풀고 있지 않은데(지령 ≥ 0) 풀려 나가는 스풀 = 손가락이 그 줄을 끌고 있다.  EXT 가 끌려 나가면 굽히는 중, FLEX 면 펴는 중.
        모터 힘이 막 줄어든 줄은 장갑이 되튀며 풀리므로 QUIET_S 동안은 보지 않는다.  둘 다 조용하면 읽은 굽힘의 속도로 본다."""
        mt = (self.f.flex, self.f.ext)
        kst = (self.m or {}).get("kst") or (0.0, 0.0)
        self.zt += dt
        for i in (0, 1):
            ap = mt[i].applied_N
            self.quiet[i] = 0.0 if (ap < self.ap_prev[i] - 0.02 or self.tot[i] < 0.0) else self.quiet[i] + dt     # 힘이 줄었거나 모터가 풀어 주는 중
            self.still[i] = 0.0 if abs(ap - self.ap_prev[i]) > 0.02 else self.still[i] + dt
            self.frate[i] += min(1.0, dt / 0.1) * ((ap - self.ap_prev[i]) / max(dt, 1e-4) - self.frate[i])
            self.ap_prev[i] = ap
            # 힘이 천천히 줄어드는 줄은 늘어났던 것이 돌아오며 풀린다 (손가락이 끄는 게 아니다) → 그 몫을 뺀 속도로 본다.  힘이 느는 쪽은 건드리지 않는다 (없는 끌림을 만들지 않게)
            vc = mt[i].vel - kst[i] * min(0.0, self.frate[i])
            if SLOW:
                drag = self.moved_out(i, mt[i].deg) and self.tot[i] >= 0.0 and (kst[i] <= 0.0 or vc < -v_th or self.frate[i] > -0.2)
            else:
                drag = vc < -v_th and self.tot[i] >= 0.0 and self.quiet[i] >= QUIET_S
            self.drag_t[i] = self.drag_t[i] + dt if drag else 0.0
            self.dage[i] = 0.0 if self.drag_t[i] >= DRAG_S else self.dage[i] + dt
            vw = mt[i].vel - kst[i] * max(0.0, self.frate[i])                    # 감기는지 볼 때는 거꾸로: 힘이 늘며 줄이 늘어나 감기는 몫을 뺀다
            self.win_t[i] = self.win_t[i] + dt if (vw > v_th and self.tot[i] > 0.0) else 0.0
        dF, dE = self.drag_t[0] >= DRAG_S, self.drag_t[1] >= DRAG_S
        cue = "flex" if (dE and not dF) else ("ext" if (dF and not dE) else None)
        if cue is None and qd is not None and abs(qd) > qd_th and (self.sk is None or self.still[self.sk] >= QUIET_S):     # 읽는 줄의 힘이 변하는 중이면 줄이 늘어나는 것일 수 있다
            cue = "flex" if qd > 0 else "ext"
        self.dir_t += dt
        if cue is None or cue == self.dir:
            self.cand = None
        elif cue != self.cand:
            self.cand, self.cand_t = cue, 0.0
        else:
            self.cand_t += dt
            if self.cand_t >= 0.03 and (self.dir is None or self.dir_t >= DIR_HOLD):
                self.dir, self.cand, self.dir_t = cue, None, 0.0
                self.Ipid = [0.0, 0.0]
        return cue

    def moved_out(self, i, deg):
        """(느린 손 보완판) 스풀 i 가 지금 풀려 나가는 중인가.  가장 많이 감겼던 자리에서 D_OUT 넘게 풀렸고, 그 뒤로도 T_PROG 초 안에 0.5° 씩 더 풀리고 있으면 True.
        빠르기를 보지 않으므로 아주 천천히 움직여도 안다.  모터 힘이 막 줄었거나 (장갑 되튐) 한동안 더 안 풀리면 그 자리에서 다시 센다."""
        if self.zref[i] is None or self.quiet[i] < QUIET_S:
            self.zst[i], self.zref[i] = "in", deg
            return False
        if self.zst[i] == "in":
            if deg > self.zref[i]:
                self.zref[i] = deg
            elif deg < self.zref[i] - D_OUT:
                self.zst[i], self.zref[i], self.ztp[i] = "out", deg, self.zt
        elif deg < self.zref[i] - 0.5:
            self.zref[i], self.ztp[i] = deg, self.zt
        elif deg > self.zref[i] + D_IN or self.zt - self.ztp[i] > T_PROG:
            self.zst[i], self.zref[i] = "in", deg
        return self.zst[i] == "out"

    def _bend(self, P, dt, vis_ok):
        """굽힘 q · 굽힘 속도 qd · 줄마다 따라갈 지도의 비중 w 를 정한다.  돌려주는 값 = 지금 지도를 따라갈 수 있는가 (False 면 힘 0).
        ① 못 쓰는 프레임을 버린다: 지도 범위를 VQ_OUT 넘게 벗어난 값.  (관절별 각도로 가려내는 것은 넣지 않았다: 12/20 기록에서 편 자세 기준이 실행마다 달라
           멀쩡한 프레임의 관절 값도 −25° 아래로 나왔다)
        ② 다시 보이거나 값이 한 번에 VJUMP 넘게 뛰면 지금 굽힘에 이어 붙이고 vis_fade 초에 걸쳐 옮겨 간다
        ③ 최근 VQ_WIN 초의 가운데 값 → VQ_TAU 로 고르게 → 빠르기는 VQ_RATE 까지만.  굽힘 속도는 이렇게 고른 굽힘의 변화로 구한다
        ④ 비전이 VLOST_S 안에 다시 보이면 그동안은 목표를 그대로 두고 따라가기를 계속한다. 더 오래 안 보이면 1216 과 같이 힘 0
        ⑤ 지도 넘어가기: 굽힘이 BW_PLAY 넘게 한쪽으로 가야 넘어가기 시작한다.  그쪽으로 감기는 줄은 BW_UP 에 걸쳐 감기는 지도로,
           풀리는 줄은 BW_DOWN 에 걸쳐 풀리는 지도로 (빨리 풀어 주고 천천히 감는다 → 작은 흔들림에서는 두 줄 다 '풀리는 지도' 쪽에 머문다)"""
        if self.drv:
            return self._bend_drv(P, dt, vis_ok)
        m = self.m
        deg = self.vis.deg if vis_ok else NAN
        if deg == deg and self.vsh is None:                   # 시작할 때 안 보였다 → 처음 보인 지금은 옮기지 않고 그대로 쓴다 (스스로 움직이는 손은 그동안 어디로 갔는지 모른다)
            self.vsh = 0.0
        qv = vis_q(m, deg + self.vsh) if (deg == deg and self.vsh is not None) else NAN     # 시작할 때의 편 자세 = 지도의 편 자세가 되게 옮긴 값 (비전의 기준은 실행마다 달라진다)
        q_open = vis_q(m, (m.get("vis") or {}).get("open_deg", NAN))       # 편 자세에서 비전이 읽은 값 (지도의 굽힘 0 보다 더 펴진 값일 수 있다. 12/20 중지: −0.16)
        q_lo = min(0.0, q_open) if q_open == q_open else 0.0
        if not q_lo - VQ_OUT <= qv <= 1.0 + VQ_OUT:           # 비전이 없거나 지도 범위를 벗어남
            qv = NAN
        self.qv = qv
        seen = qv == qv
        self.lost_t = 0.0 if seen else self.lost_t + dt
        self.vage += dt
        if seen:
            if self.src != "vis" or self.qv_last != self.qv_last or abs(qv - self.qv_last) > VJUMP:
                self.voff = self.q - qv                       # 다시 보이기 시작했거나 값이 한 번에 뛰었다 → 지금 굽힘에 이어 붙인다
                self.qbuf = []
            fade = max(0.02, P.get("vis_fade", 0.4))
            self.voff -= math.copysign(min(abs(self.voff), max(abs(self.voff) * dt / fade, VFADE_MIN * dt)), self.voff)
            if self.vis.new or not self.qbuf:
                self.qbuf.append((self.vage, qv))
            self.qbuf = [(t_, v_) for t_, v_ in self.qbuf if self.vage - t_ <= VQ_WIN] or self.qbuf[-1:]
            vals = sorted(v_ for _, v_ in self.qbuf)
            self.qt = vals[len(vals) // 2] + self.voff
            self.src, self.qv_last = "vis", qv
        elif self.src != "vis" or self.lost_t >= VLOST_S:     # 오래 안 보임 (또는 처음부터 안 보임) → 굽힘은 마지막 값 그대로, 힘 0 (1216 과 같음)
            self.src, self.qv_last = "hold", NAN
        vis = self.src == "vis"
        q0 = self.q
        if vis:
            self.q = clamp(q0 + clamp((self.qt - q0) * min(1.0, dt / VQ_TAU), -VQ_RATE * dt, VQ_RATE * dt), -0.05, 1.05)
        dq = self.q - q0
        self.qd += min(1.0, dt / 0.05) * (clamp(dq / max(dt, 1e-4), -QD_MAX, QD_MAX) - self.qd)
        self.bq += dq
        ex = self.bq - clamp(self.bq, -BW_PLAY, BW_PLAY)
        if ex:
            self.bq -= ex
            a, b = (0, 1) if ex > 0.0 else (1, 0)             # a = 그쪽으로 감기는 줄, b = 풀리는 줄
            self.w[a] = min(1.0, self.w[a] + abs(ex) / BW_UP)
            self.w[b] = max(0.0, self.w[b] - abs(ex) / BW_DOWN)
        self.bw = self.w[0]
        if self.w[0] != self.w[1]:
            self.wi = 0 if self.w[0] > self.w[1] else 1        # 지금 감기는 쪽 줄 (화면 · 통계용)
        self.sk, self.sk_t = None, 0.0
        self.settling = bool(seen and abs(self.voff) > 0.02)  # 비전 값으로 옮겨 가는 중 (기록용)
        self.vdiff = (qv - self.q) if seen else NAN
        self.q_ok = bool(vis)
        return vis

    def _bend_drv(self, P, dt, vis_ok):
        """굽힘을 엔코더와 지도로 읽는다 — 두 장갑 모두 같은 규칙 (12/20 밤 사용자 결정: 치료사도 엔코더와 지도, 비전은 보일 때만 천천히 보정).
        ① 줄이 허락하는 범위:  FLEX 가 감긴 만큼은 굽어 있다 (굽힘 ≥ qL),  EXT 가 감긴 만큼은 펴져 있다 (굽힘 ≤ qU).
           굽힘 값은 이 범위 안에서는 그대로 두고, 범위가 밀고 들어올 때만 따라 움직인다 → 모터가 당겨서 움직인 것 (연결 힘) 은 이것으로 읽힌다.
             qL = 굽힘 지도의 FLEX 선 (세게 당긴 자리) 이 가리키는 굽힘.  FLEX 에 걸린 힘이 작을 때는 '세게 당기지 않을 때의 FLEX 선' 이 가리키는 값도 (둘 중 큰 쪽)
             qU = 폄 지도의 EXT 선 (세게 당긴 자리) 과 '끌려 나가는 EXT 선에서 줄이 힘에 늘어난 몫을 뺀 값' 이 가리키는 굽힘 가운데 작은 쪽
        ② 스스로 움직인 것:  손가락이 굽으면 EXT 줄이, 펴면 FLEX 줄이 손가락에 끌려 나간다 (그 줄에는 모터 힘을 걸지 않는다 → _follow_drv).
           모터가 풀어 주지 않는데 풀려 나가는 줄 = 팽팽한 채 손가락을 따라가는 줄 → 그 줄의 '끌려 나가는 선' 이 가리키는 값이 곧 굽힘이다
           (모터 측정에서 굽힘을 정한 방법과 같다: 그때도 0 N 으로 끌려 나가는 EXT 로 굽힘을 정했다).
           읽는 줄이 바뀔 때 (굽히다 펴기 시작) 두 줄이 가리키는 값이 조금 다르면 그 차이를 RO_TAU 에 걸쳐 옮겨 간다.
        ③ 비전: PV_SEEN 넘게 끊기지 않고 보였고 · ① 의 범위 안이고 · 지금 값과 PV_GATE 안에서 맞을 때만 PV_TAU 에 걸쳐 조금씩 끌어당긴다.
           안 보이면 안 쓴다 (시작할 때 안 보였으면 그 실행에서는 안 쓴다).  비전이 안 보여도 힘은 그대로 나간다."""
        m = self.m
        mt = (self.f.flex, self.f.ext)
        ok = m["ok"]
        ks = m.get("kst") or (0.0, 0.0)
        rd = [NAN, NAN]                                       # 줄마다: 그 줄이 팽팽하다면 지금 굽힘 ('끌려 나가는 선' 으로 읽은 값)
        for i in (0, 1):
            k, d = min(float(ks[i] or 0.0), KST_MAX), mt[i].deg
            if k <= 1.0:                                      # 늘어나는 양을 모르는 줄: 모터가 거는 힘만
                self.tn[i] = max(0.0, self.tot[i])
            else:
                if self.t_deg[i] is not None and d < self.t_deg[i]:       # 스풀이 되돌아간 만큼 줄의 힘이 빠졌다
                    self.tn[i] = max(0.0, self.tn[i] - (self.t_deg[i] - d) / k)
                self.tn[i] = clamp(max(self.tn[i], self.tot[i]), 0.0, F_LINK_MAX)       # 모터가 거는 힘보다 작을 수는 없다 (힘을 빼도 스풀이 그 자리에 있으면 줄의 힘은 남아 있다)
            self.t_deg[i] = d
            if ok[i]:
                rd[i] = map_inv(line_of(m, i, "drag"), d - k * self.tn[i], self.q)
            # 모터가 풀어 주지 않는데 풀려 나가는 줄 = 손가락에 끌려 나가는 줄.  (힘을 뺀 뒤 줄이 되돌아가며 풀리는 것도 여기 걸리지만, 그 몫은 위의 '줄에 걸린 힘' 에서 빠지므로 읽은 굽힘은 그대로다)
            dg = mt[i].vel < -P["v_th"] and self.tot[i] >= -0.05
            self.dr_t[i] = self.dr_t[i] + dt if dg else 0.0
            self.dr_age[i] = 0.0 if self.dr_t[i] >= DRAG_S else self.dr_age[i] + dt
            self.hd_t[i] = self.hd_t[i] + dt if (self.tot[i] >= HOLD_F and abs(mt[i].vel) < HOLD_V) else 0.0
        self.tE = self.tn[1]
        qL, qU = -0.3, 1.3
        if ok[0]:
            qL = map_inv(line_of(m, 0, "wind"), mt[0].deg, self.q)
            if self.tn[0] < 0.6:
                qL = max(qL, rd[0])
        if ok[1]:
            qU = min(map_inv(line_of(m, 1, "wind"), mt[1].deg, self.q), rd[1])
        self.qL, self.qU = qL, qU
        if qL > qU:                                           # 두 줄이 서로 안 맞는다 (시작 자세가 편 자세가 아니었거나, 두 줄이 함께 세게 감겨 있다) → 가운데
            qL = qU = 0.5 * (qL + qU)
        if self.qun > Q_UNDER_OLD and qU < -Q_UNDER_OLD:
            # (12/21) 굽힘 0 아래는 FLEX 줄이 손가락에 끌려 나간 양으로만 읽는다 — 두 장갑 같은 규칙.  EXT 줄은 0 아래로 밀어 내리지 않는다 (예전의 −4.5° 까지만):
            #   EXT 스풀은 도는 폭이 작아 (환자 장갑: 굽힘 90° 에 135~390°) 줄이 1 N 에 늘어나는 몫 (14~34°) 만으로도 10~23° 가 더 펴진 것처럼 읽힌다
            qU = -Q_UNDER_OLD
            qL = min(qL, qU)
        q0 = self.q
        qn = q0
        dF, dE = self.dr_t[0] >= DRAG_S and ok[0], self.dr_t[1] >= DRAG_S and ok[1]
        new = 1 if (dE and not dF) else (0 if (dF and not dE) else None)
        if new is None and not (dF or dE):                    # 끌려 나가는 줄이 없을 때: 세게 당겨진 채 멈춰 있는 줄 (팽팽하게 손가락을 잡고 있다).  둘 다면 힘이 작은 쪽 (늘어난 몫이 작아 더 정확하다)
            hd = [i for i in (0, 1) if ok[i] and self.hd_t[i] >= HOLD_S]
            if hd:
                new = min(hd, key=lambda i: self.tn[i])
        if new is not None:                                   # 팽팽한 줄 → 그 줄로 읽는다
            if new != self.rk:
                self.rk, self.roff = new, q0 - rd[new]
            self.roff -= self.roff * min(1.0, dt / RO_TAU)
            qn = rd[new] + self.roff
        qn = clamp(qn, qL, qU)
        deg = self.vis.deg if vis_ok else NAN
        qv = vis_q(m, deg + self.vsh) if (deg == deg and self.vsh is not None) else NAN
        self.qv = qv
        self.lost_t = 0.0 if qv == qv else self.lost_t + dt
        self.seen_t = self.seen_t + dt if qv == qv else 0.0
        if self.seen_t >= PV_SEEN and qL <= qv <= qU and abs(qv - qn) <= PV_GATE:
            qn += (qv - qn) * min(1.0, dt / PV_TAU)
        self.q = clamp(q0 + clamp(qn - q0, -VQ_RATE * dt, VQ_RATE * dt), -self.qun, 1.05)      # (12/21) 아래 끝: −0.05 → 화면의 q_under
        dq = self.q - q0
        self.qd += min(1.0, dt / 0.05) * (clamp(dq / max(dt, 1e-4), -QD_MAX, QD_MAX) - self.qd)
        p = self.pull if self.pull is not None else ((1 - self.rk) if self.rk is not None else None)     # 지금 감기는 쪽 줄 (화면 · 기록용): 연결 힘이 당기는 줄, 없으면 끌려 나가는 줄의 반대쪽
        if p is not None:
            self.w[p] = min(1.0, self.w[p] + dt / DRV_W[0])
            self.w[1 - p] = max(0.0, self.w[1 - p] - dt / DRV_W[1])
        self.bw = self.w[0]
        if self.w[0] != self.w[1]:
            self.wi = 0 if self.w[0] > self.w[1] else 1
        self.src, self.qv_last, self.voff = "enc", NAN, 0.0
        self.sk, self.sk_t = self.rk, 0.0
        self.settling = False
        self.vdiff = (qv - self.q) if qv == qv else NAN
        self.q_ok = True
        return True

    def control_a(self, P, dt, vis_ok):
        """1단계: 굽힘을 정하고 두 줄의 따라가기 지령을 만든다.  (12/20 저녁: 1216 의 '지도 따라가기' 방식으로 되돌림)
        굽힘       : 비전 값을 고르게 해서 쓴다 (_bend 참고: 튀는 값 버리기 · 빠르기 제한 · 잠깐 안 보이는 동안은 그대로).  오래 안 보이면 1216 과 같이 두 줄의 힘 0.
        두 줄 모두 : 지금 굽힘에서 지도가 말하는 자리 (굽힐 때 지도 ↔ 펼 때 지도. 줄마다 따로 넘어간다: 풀리는 쪽으로는 빨리, 감기는 쪽으로는 천천히) 보다 margin 덜 감긴 곳으로 보낸다.
                     덜 감겼으면 감고 (f_cap 까지), 더 감겼으면 모터가 풀어 준다 (u_pay 까지) → 길어지는 줄은 손가락이 끌어내는 것이 아니라 모터가 지도 따라 풀어 준다.
                     힘 = P × 남은 각도 + D × (목표가 움직이는 속도 − 스풀 속도) + 스풀 마찰 몫.  걸어 두는 힘은 없다 (실제 장갑: 힘이 걸린 줄은 풀리지 않아 손가락이 못 움직였다)
                     멈춘 채 f_taut 넘게 당기고 있으면 (= 줄은 팽팽하고, 그 힘으로는 지도 자리까지 못 감는다) 그 자세의 목표를 그 자리로 내려 힘을 뺀다
                     (1216 과 같은 규칙. 문턱만 '상한의 80 %' 에서 f_taut 로: 그 사람의 '움직이기 시작한 힘' 의 80 % 를 넘지 않게).
                     풀어 주는데 스풀이 안 풀리면 (모터 마찰이 더 큼) 그 모터의 마찰 몫을 조금씩 올린다 (1216 과 같음)."""
        m, f = self.m, self.f
        mt = (f.flex, f.ext)
        ok = m["ok"]
        self.detect(P["v_th"], dt, self.qd if self.q_ok else None, P["qd_th"])      # 방향 (화면 · 기록용) + 줄이 끌려 나가는지
        if self.dir_lock:
            self.dir, self.cand = self.dir_lock, None
        cap = clamp(P["f_cap"], 0.2, T_WIND_MAX)
        margin = max(0.0, P["margin"])
        qth = P["qd_th"]
        self.th = 0.0
        vis = self._bend(P, dt, vis_ok)                       # 굽힘 · 굽힘 속도 · 줄마다 따라갈 지도의 비중
        if self.drv:
            return self._follow_drv(P, dt)

        def line(i, x):
            # 이 줄의 '감기는 선' 의 비중 wr.  '내린 양' 은 감기는 선에만 적용한다:
            # 감기는 선은 최대 힘으로 당긴 자리라 작은 힘으로는 못 닿아 내려야 하지만, 풀리는 쪽 선은 그대로 따라가야 한다
            # (12/20 실제 기록: 내린 양 400~880° 가 풀리는 쪽에도 그대로 적용돼 EXT 가 지도보다 500° 넘게 더 풀렸다)
            wr = self.w[i]
            x = clamp(x, 0.0, 1.0)
            return wr * (map_ext(line_of(m, i, "wind"), x) - self._off(i, x)) + (1.0 - wr) * map_ext(line_of(m, i, "drag"), x)
        self.dprev = [mt[0].deg, mt[1].deg]
        qq = self.q
        qa = clamp(qq + (self.qd * c16.FOLLOW_LEAD if vis else 0.0), 0.0, 1.0)       # 비전 지연만큼 앞을 본다 (1216 과 같음)
        self.tgt = [line(0, qq), line(1, qq)]
        if not vis:                                           # 따라갈 기준이 없다 → 힘 0 (1216 과 같음)
            self.pid, self.e, self.dg, self.off_t = False, [NAN, NAN], [False, False], [0.0, 0.0]
            self.Pc = [0.0, 0.0]
            for i in (0, 1):
                o = self.cmd[i]
                self.cmd[i] = max(0.0, o - SLEW_DOWN * dt) if o > 0.0 else min(0.0, o + SLEW_DOWN * dt)
            return
        self.pid = True
        cmd = []
        for i in (0, 1):
            fr0 = g2.FRIC_FLEX if i == 0 else g2.FRIC_EXT
            fr = fr0 + self.fadd[i]
            lim = cap + self.fadd[i]
            lim_pay = max(0.0, P["u_pay"]) + self.fadd[i]
            # '팽팽하다' 고 보는 힘: 화면의 f_taut.  이 지도에 그 사람의 '손가락이 움직이기 시작한 힘' 이 있으면 그 80 % 를 넘지 않는다
            ft = min(0.8 * cap, max(0.3, P.get("f_taut", 1.5)))
            dzv = (m.get("dz") or [None, None])[i]
            if dzv:
                ft = min(ft, max(0.3, 0.8 * float(dzv)))
            if i == self.wi:
                self.ft = ft
            # (12/20 밤) 감는 힘은 화면의 f_taut (줄을 팽팽하게 할 때 쓰는 힘) 까지만.  늘어진 줄은 이 힘으로 감기고 (장갑 안 길의 마찰 0.5~0.6 N 을 넘는다),
            #   팽팽한 줄을 그보다 세게 당기면 손가락을 끌 뿐이다
            #   (환자 실험 기록: 치료사 검지 FLEX 가 굽히는 내내 3.3 N (f_cap) 으로 당겼다 — 목표인 '감기는 선' 은 6.5 N 으로 당긴 자리라 작은 힘으로는 못 닿는다)
            lim = min(lim, max(0.3, P.get("f_taut", 1.5)) + self.fadd[i])
            wr = self.w[i]
            base = line(i, qa) - margin                       # 감기는 선의 '내린 양' 은 line 안에서 이미 뺐다
            tv = (line(i, qa + 0.02) - line(i, qa - 0.02)) / 0.04 * self.qd          # 목표가 움직이는 속도 [°/s]
            winding = (self.qd > qth) if i == 0 else (self.qd < -qth)                # 이 줄이 감기는 쪽으로 손가락이 움직이는 중
            if winding:                                       # 지나가는 자세의 내린 양을 조금 되돌린다 (늘어짐이 남지 않게)
                self._off_add(i, qa, -c16.OFF_FORGET * abs(self.qd) * dt)
            e = base - mt[i].deg
            away = (self.qd < -qth) if i == 0 else (self.qd > qth)                   # 손가락이 이 줄을 끌어내는 쪽으로 움직이는 중
            free = self._free(i, mt[i].vel, tv, away, dt)     # 줄이 늘어져 스풀이 혼자 도는 중인가
            drag = (not free) and away and mt[i].vel < -c16.DRAG_V and ((e > 0.0) if self.dg[i] else (e > c16.FOLLOW_DB and self.tot[i] > -0.05))
            self.dg[i] = drag
            learn = wr >= 0.5                                 # 이 줄이 감기는 쪽일 때만 '내린 양' 을 배운다 (내린 양은 감기는 선에만 쓰인다)
            if drag:                                          # 감으려는데 손가락이 끌고 나간다 → 맞서 감지 않는다 (감기는 쪽이면 목표도 따라 내린다)
                if learn:
                    self._off_add(i, qa, e / wr * min(1.0, dt / 0.05))
                self.off_t[i] = 0.0
            elif learn and e > 0.0 and self.tot[i] >= 0.95 * ft and abs(mt[i].vel) < c16.TAUT_V:
                self.off_t[i] += dt
                if self.off_t[i] >= c16.FOLLOW_TAUT_S:        # 꽤 당기는데 (ft) 안 감긴다 = 줄은 이미 팽팽하다 → 목표를 지금 자리보다 조금 아래로 내려 힘을 뺀다
                    self._off_add(i, qa, (e + c16.OFF_BACK) / wr)
                    self.off_t[i] = 0.0
            else:
                self.off_t[i] = 0.0
            self.off[i] = self._off(i, qa)
            full = self.off[i] >= c16.OFF_MAX - 1.0           # 더 내릴 수 없다 (지도가 크게 틀림) → 마찰 몫만 남긴다
            lw, ld = line_of(m, i, "wind"), line_of(m, i, "drag")
            floor = (min(lw[0], ld[0]) if i == 0 else min(lw[-1], ld[-1])) - c16.FLOOR_M      # FLEX 는 편 손, EXT 는 다 굽힌 손이 가장 풀린 자리
            e = max(line(i, qa) - margin, floor) - mt[i].deg
            if e < -15.0 and self.tot[i] <= -0.9 * lim_pay and abs(mt[i].vel) < c16.TAUT_V:      # 푸는데 안 풀린다: 줄은 푸는 것을 막지 못한다 → 모터 마찰이 더 크다
                self.fadd_t[i] += dt
                if self.fadd_t[i] >= c16.FADD_S:
                    self.fadd[i] = min(c16.FADD_MAX, self.fadd[i] + c16.FADD_RATE * dt)
                    k = 1.0 - min(1.0, dt / 0.3)              # 그동안 '팽팽하다' 로 잘못 배운 양은 지운다
                    self.offq[i] = [v * k for v in self.offq[i]]
            else:
                self.fadd_t[i] = 0.0
            self.e[i] = e
            if i == self.wi and abs(self.qd) > QD_RMSE[1 if SLOW else 0]:
                st = self.st
                st["n"] += 1
                st["s"] += e * e
                st["mx"] = max(st["mx"], abs(e))
            db = c16.FOLLOW_DB
            ed = 0.0 if abs(e) <= db else e - math.copysign(db, e)
            c = self._law(i, P, dt, ed, tv, mt[i].vel, -lim_pay, fr if full else lim, fr, free)
            if drag:                                          # 끌려가는 동안: 감지 않고, 모터 마찰의 일부를 덜어 준다 (다 덜면 혼자 풀려 버릴 수 있다)
                c = min(c, -c16.DRAG_HELP * fr0)
            cmd.append(c)
        self.cmd = cmd                                        # 변화율 제한은 _law 안에서: 위치 오차 몫이 감는 쪽으로 커질 때만.  속도 몫 (감쇠) 과 푸는 지령은 바로

    def _free(self, i, v, tv, away, dt):
        """줄 i 의 스풀이 '줄이 늘어진 채 혼자 도는 중' 인지 본다 (self.free[i]).  목표보다 FREE_V 넘게 빨리 돌면 그렇다고 보고, FREE_CALM 만큼 느려진 채 있으면 푼다.
        손가락이 그 줄을 끌어내는 쪽으로 움직이는 중이고 스풀이 풀리는 빠르기가 그것으로 설명되면 (목표 속도의 2.5 배 + FREE_V 안쪽) 혼자 도는 것이 아니다 (비전이 늦어 목표 속도가 작게 나올 뿐)."""
        plaus = away and v > 2.5 * min(tv, 0.0) - FREE_V
        if v - max(tv, 0.0) > FREE_V or (v - min(tv, 0.0) < -FREE_V and not plaus):      # 스풀이 목표보다 빨리 '돌고' 있을 때만 (목표가 빨리 움직이는데 스풀이 서 있는 것은 헛도는 게 아니다)
            self.free[i], self.calm[i] = True, 0.0
        elif self.free[i]:
            self.calm[i] = self.calm[i] + dt if (abs(v) < FREE_CALM[0] or abs(v - tv) < FREE_CALM[0]) else 0.0
            if self.calm[i] >= FREE_CALM[1]:
                self.free[i] = False
        return self.free[i]

    def _law(self, i, P, dt, ed, tv, v, lo, hi, fr, free):
        """따라가기 힘 = 위치 오차 몫 + 속도 몫 (감쇠).
        (12/20 환자 실험 기록 · 숫자 모의) 옛 규칙은 늘어진 줄의 스풀을 P 0.01 N/° 로 밀고, 풀리는 쪽으로는 약하게만 잡고, 감는 쪽으로 바꿀 때는 12 N/s 로만 올릴 수 있었다
          → 가벼운 스풀 (1 N 에 4~6 만 °/s²) 이 목표를 지나쳐 ±300° 를 1 초에 2~3 번 왔다 갔다 했다 (치료사 장갑의 '모터가 튄다').
        · 혼자 도는 스풀 (free): 위치 오차 몫을 FREE_KP, ±FREE_F 까지만 → 천천히 목표로 간다
        · 속도 몫은 변화율 제한 없이 바로 (±D_MAX) → 빨리 도는 스풀을 그 주기에 잡는다
        · 위치 오차 몫은 감는 쪽으로 커질 때만 SLEW_UP 으로 천천히 (팽팽한 줄을 갑자기 당기지 않게).  푸는 쪽 · 줄어드는 쪽은 바로"""
        if free:
            pp = clamp(FREE_KP * ed, max(lo, -FREE_F), min(hi, FREE_F))
        else:
            pp = clamp(P["kp"] * ed + fr * math.tanh(ed / g2.DB), lo, hi)
        o = self.Pc[i]
        self.Pc[i] = min(pp, o + SLEW_UP * dt) if (pp > o and pp > 0.0) else pp
        kd = min(P["kd"], FREE_KD) if free else P["kd"]
        return clamp(self.Pc[i] + clamp(kd * (tv - v), -D_MAX, D_MAX), lo - D_MAX, hi)

    def drv_on(self, on=True):
        """연결 힘에 끌려가는 손으로 바꾼다 / 되돌린다 (양방향의 환자 장갑 · 가상 상대)."""
        if bool(on) == self.drv:
            return
        self.drv = bool(on)
        self.pl, self.lx, self.stall_deg = None, 0.0, None
        self.tE, self.tE_deg = 0.0, None
        self.tn, self.t_deg, self.rk, self.roff = [0.0, 0.0], [None, None], None, 0.0
        self.dr_t, self.dr_age = [0.0, 0.0], [9.0, 9.0]
        self.st_t, self.ku_t, self.tz, self.ki, self.kc = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.hd_t, self.cs = [0.0, 0.0], 1.0
        self.free, self.calm, self.Pc = [False, False], [0.0, 0.0], [0.0, 0.0]
        self.stall_t, self.rest, self.relief = 0.0, None, 1.0
        self.dg, self.off_t = [False, False], [0.0, 0.0]

    def _follow_drv(self, P, dt):
        """줄을 다루는 규칙 — 두 장갑 모두 같다.  모터 측정 (캘리브레이션) 때와 같은 상태를 만든다: 당기는 줄 하나, 나머지는 손가락이 끌고 나갈 수 있게.
          · 연결 힘이 당기는 줄: 따라가기 힘 0.  이 줄에는 연결 힘만 나간다.
          · 그 밖의 줄: 목표 = '끌려 나가는 지도' 의 지금 굽힘 자리 − 여유.
              목표보다 덜 감겨 있으면 (늘어짐)  → 감아서 거둔다.  힘은 '팽팽한 것으로 보는 힘' 까지, 측정 때 그 줄로 손가락을 지금 굽힘까지 움직이는 데 든 힘의 80 % 는 넘지 않게 (줄만 거두고 손가락은 안 끈다).
                                                   손가락이 스스로 이 줄이 짧아지는 쪽으로 움직이는 동안 (반대쪽 줄이 끌려 나가는 중) 은 KEEP_T 까지 '팽팽한 것으로 보는 힘' 을 다 쓴다.
                                                   연결 힘이 반대쪽을 당기는 동안에는 줄인다 (연결 힘 1 N 에서 0).  손가락이 이 줄을 끌고 나가는 중이면 바로 0.
                                                   힘을 주는데 스풀이 TAUT_S 동안 안 돌면 이미 팽팽한 것 → 지금 자리를 받아들이고 (목표를 그만큼 낮추고) 힘을 뺀다.
                                                   (지도가 조금 틀려도 팽팽한 줄에 힘이 서 있지 않게 — 힘이 서 있는 줄은 손가락이 끌고 나가기 힘들다)
              목표에 있거나 더 감겨 있으면       → 0 N.  손가락이 움직이면 이 줄을 끌고 나가고, 그 엔코더로 굽힘을 읽는다 (_bend_drv ②).  힘이 걸린 줄은 끌려 나가지 않아 손가락을 막는다.
                                                   BRAKE_V 보다 빨리 풀리면 살짝 잡는다.
              연결 힘이 반대쪽 줄을 PAY_ON 넘게 당기는 동안 → 목표를 더 푼 자리로 (앞서 풀기 DRV_LEAD · 더 풀어 준 양) 하고, 거기까지는 모터가 풀어 준다 (측정 때 FLEX 를 앞서 풀어 준 것과 같다)."""
        m, mt = self.m, (self.f.flex, self.f.ext)
        margin = max(0.0, P["margin"])
        pay = min(max(0.0, P["u_pay"]), DRV_PAY)
        cap = clamp(P["f_cap"], 0.2, T_WIND_MAX)
        qth = P["qd_th"]
        q = clamp(self.q, -self.qun if self.qun > Q_UNDER_OLD else 0.0, 1.0)      # (12/21) 0 아래에서는 지도를 끝 쪽 기울기로 이어 붙인 자리
        pu = self.pull
        a = abs(self.fv)
        self.pid = True
        for i in (0, 1):
            lw, ld = line_of(m, i, "wind"), line_of(m, i, "drag")
            self.tgt[i] = self.w[i] * map_ext(lw, q) + (1.0 - self.w[i]) * map_ext(ld, q)       # 화면 · 기록용
            self.off[i] = self.tz[i]
            o = self.cmd[i]
            if i == pu or not m["ok"][i]:
                self.e[i], self.Pc[i] = NAN, 0.0
                self.tz[i], self.st_t[i], self.ku_t[i], self.ki[i], self.kc[i] = 0.0, 0.0, 0.0, 0.0, 0.0
                self.cmd[i] = max(0.0, o - SLEW_DOWN * dt) if o > 0.0 else min(0.0, o + SLEW_DOWN * dt)
                continue
            other = pu == 1 - i                               # 연결 힘이 반대쪽 줄을 당기는 중
            self_mv = self.dr_age[1 - i] < 0.3                # 손가락이 스스로 이 줄이 짧아지는 쪽으로 움직이는 중 (반대쪽 줄이 끌려 나가는 중 — 연결 힘이 걸린 줄이라도) → 이 줄은 늘어지고 있다
            span = abs(lw[-1] - lw[0])
            strong = other and a >= PAY_ON and not self_mv    # 연결 힘이 반대쪽 줄을 세게 당겨 손가락을 움직이는 중 → 이 줄은 모터가 앞서 풀어 준다
            base = map_ext(ld, q) - margin - self.tz[i] - ((DRV_LEAD * span * clamp(a - PAY_ON, 0.0, 1.0) + self.lx) if strong else 0.0)
            tv = (map_ext(ld, q + 0.02) - map_ext(ld, q - 0.02)) / 0.04 * self.qd
            v = mt[i].vel
            e = base - mt[i].deg
            self.e[i] = e
            ed = 0.0 if abs(e) <= c16.FOLLOW_DB else e - math.copysign(c16.FOLLOW_DB, e)
            away = (self.qd < -qth) if i == 0 else (self.qd > qth)
            free = self._free(i, v, tv, away or other, dt)
            fr = g2.FRIC_FLEX if i == 0 else g2.FRIC_EXT
            dragging = self.dr_t[i] > 0.0                     # 손가락이 이 줄을 끌고 나가는 중
            if not self_mv:
                self.ku_t[i] = 0.0
            elif self.tz[i] > 0.0:
                self.tz[i] = max(0.0, self.tz[i] - TZ_BACK * dt)
            kk = min(float((m.get("kst") or (0.0, 0.0))[i] or 0.0), KST_MAX)
            if not (ed > 0.0 and not dragging) and self.kc[i] > 0.0 and tv <= P["v_th"]:
                # 거두는 힘을 빼기 시작한다 (목표가 더 감는 쪽으로 움직이는 중이 아닐 때).  팽팽한 줄을 늘여서 목표에 닿은 것이었다면 힘이 빠지며 줄이 되돌아가 다시 '늘어짐' 으로 보인다
                #  → 되돌아갈 몫만큼 목표를 미리 낮춘다 (다시 당기지 않게)
                back = min(kk * self.kc[i], TAUT_BACK, TZ_MAX - self.tz[i])
                self.tz[i] += back
                base -= back
                e = base - mt[i].deg
                self.e[i] = e
                ed = 0.0 if abs(e) <= c16.FOLLOW_DB else e - math.copysign(c16.FOLLOW_DB, e)
            self.kc[i] = 0.0
            if ed > 0.0 and not dragging:                     # 늘어진 줄을 거둔다
                ft1 = min(cap, max(0.3, P.get("f_taut", 1.5)))
                ft = ft1
                tqv = tq_force(m, i, map_ext(lw, q))          # 측정 때 이 줄로 손가락을 지금 굽힘까지 움직이는 데 든 힘 (그보다 작은 힘으로는 손가락이 안 움직였다)
                if tqv is None:
                    tqv = (m.get("dz") or [None, None])[i]
                if tqv:
                    ft = min(ft, max(KEEP_MIN, 0.8 * float(tqv)))
                if i == self.wi:
                    self.ft = ft
                if self_mv and v > KEEP_V and self.ku_t[i] < KEEP_T:
                    self.ku_t[i] += dt
                    ft = ft1
                if not self_mv:                               # 연결 힘이 반대쪽 줄을 당겨 손가락을 움직이는 중에는 이 줄로 맞당기지 않는다 (연결 힘 1 N 에서 0)
                    ft *= clamp(1.0 - a / c16.LINK_YIELD, 0.0, 1.0)
                self.ki[i] = min(ft, self.ki[i] + KEEP_KI * dt)
                c = self._law(i, P, dt, ed, tv, v, 0.0, ft, fr, free)
                if not free:
                    c = min(ft, c + self.ki[i])
                self.st_t[i] = self.st_t[i] + dt if (c > fr + 0.15 and c >= ft - 0.05 and abs(v) < P["v_th"]) else 0.0
                if self.st_t[i] >= TAUT_S:                    # 낼 수 있는 힘을 다 냈는데 안 돈다 = 이미 팽팽하다 → 지금 자리를 받아들인다
                    self.tz[i] = min(TZ_MAX, self.tz[i] + e + min(kk * c, TAUT_BACK))
                    self.st_t[i], self.Pc[i], self.ki[i] = 0.0, 0.0, 0.0
                    c = max(0.0, o - KEEP_DOWN * dt)
                elif c > fr + 0.15:
                    self.kc[i] = c
            elif ed < 0.0 and strong:                         # 연결 힘이 반대쪽을 세게 당기는 중: 목표까지 풀어 준다
                self.Pc[i], self.ki[i], self.st_t[i] = 0.0, 0.0, 0.0
                tvp = min(0.0, tv)
                if free:                                      # 혼자 도는 스풀: 약하게 목표로, 빠르면 잡는다 (늘어진 줄이라 힘을 걸어도 손가락을 막지 않는다)
                    c = clamp(clamp(FREE_KP * ed, -FREE_F, 0.0) + clamp(min(P["kd"], FREE_KD) * (tvp - v), -D_MAX, D_MAX), -pay, FREE_F)
                else:
                    c = clamp(P["kp"] * ed + fr * math.tanh(ed / g2.DB) + min(0.0, P["kd"] * (tvp - v)), -pay, 0.0)
            else:                                             # 힘을 걸지 않는다 → 손가락이 끌고 나갈 수 있다
                self.Pc[i], self.st_t[i] = 0.0, 0.0
                if dragging or o <= 0.0:
                    c = min(D_MAX, FREE_KD * (-v - BRAKE_V)) if v < -BRAKE_V else 0.0
                else:                                         # 줄을 다 거뒀다: 힘을 천천히 뺀다
                    c = max(0.0, o - KEEP_DOWN * dt)
                self.ki[i] = min(self.ki[i], c)
            self.cmd[i] = c

    def control_b(self, L, dt, level):
        """2단계: 연결 힘 (스프링-댐퍼 + 데드존 보상) 을 계산해 따라가기 지령과 섞어 모터로 보낸다.  self.link = 상대의 (굽힘, 굽힘 속도)"""
        if self.drv:
            return self._link_drv(L, dt, level)
        F = Fk = add = 0.0
        eng, slew = (SOFT_ENG, SOFT_SLEW) if self.soft else (c16.F_ENG, g2.VSD_SLEW)      # 힘 전달 실험만 옛 값 (0.4 N, 40 N/s)
        if self.link is not None and level > 0.0:
            lim = min(F_LINK_MAX, L["f_max"])
            K, B = self.kb or (L["K1"], L["B1"])
            if self.link_ok:
                dq = self.link[0] - self.q
                dq = 0.0 if abs(dq) <= g2.VSD_DB else dq - math.copysign(g2.VSD_DB, dq)        # 굽힘 차이 0.02 (약 2°) 안쪽은 힘 0
                self.F_raw = K * dq + B * (self.link[1] - self.qd)
            Fk = clamp(level * self.F_raw, -lim, lim)
            if L["dz_on"] and Fk != 0.0:                      # 데드존 보상: 손가락이 움직이기 시작하는 장력의 일부를 미리 더한다 (손가락이 힘 반대로 가는 중이면 0)
                wgt = clamp(1.0 + math.copysign(1.0, Fk) * self.qd / c16.QD_LEAD, 0.0, 1.0)
                add = clamp(L["dz_gain"], 0.0, 1.0) * math.tanh(abs(Fk) / eng) * wgt * self.dz[0 if Fk > 0 else 1]
                add = min(add, lim - abs(Fk))
            F = math.copysign(abs(Fk) + add, Fk)
        else:
            self.F_raw = 0.0
        self.F_k, self.F_dz = Fk, math.copysign(add, Fk) if add else 0.0
        self.fv += clamp(F - self.fv, -slew * dt, slew * dt)
        if self.soft and abs(self.fv) > FREE_F and self.free[0 if self.fv > 0 else 1]:
            self.fv = math.copysign(FREE_F, self.fv)          # 연결 힘이 당기는 줄이 늘어져 스풀이 헛도는 중 → 멎을 때까지 힘을 낮춰 두고, 멎은 뒤 다시 천천히 올린다 (늘어진 줄을 센 힘으로 채면 손가락이 툭 당겨진다)
        a, p = abs(self.fv), (0 if self.fv > 0 else 1)
        tot = list(self.cmd)
        self.F_cc = 0.0
        if a > 0.05:
            # 1216 과 같은 섞기.  당기는 줄: 따라가기와 연결 힘 가운데 큰 쪽 (따라가기의 '풀기' 는 빼지 않는다).
            #                    반대쪽 줄: 연결 힘에 맞서 감지 않는다 (연결 힘 LINK_YIELD 에서 감는 힘 0. 풀어 주는 것은 그대로)
            v = (self.f.flex if p == 0 else self.f.ext).vel   # 연결 힘이 당기는 스풀이 너무 빨리 감기면 (줄이 빠졌거나 늘어져 있음) 힘을 줄인다
            k = max(0.0, 1.0 - (v - c16.LINK_V[0]) / (c16.LINK_V[1] - c16.LINK_V[0])) if v > c16.LINK_V[0] else 1.0
            tot[p] = max(0.0, tot[p] - a) + a * k
            if tot[1 - p] > 0.0:
                tot[1 - p] *= clamp(1.0 - a / c16.LINK_YIELD, 0.0, 1.0)
        if abs(self.fv) >= SENSE_F:                           # 연결 힘이 당기는 줄 (화면 · 기록용). 문턱에서 오락가락하지 않게 내려갈 때는 더 낮은 값에서
            self.pull = p
        elif abs(self.fv) < SENSE_OFF * SENSE_F:
            self.pull = None
        elif self.pull is not None:
            self.pull = p
        self.tot = tot
        self.f.flex.target_N, self.f.ext.target_N = tot

    def _link_drv(self, L, dt, level):
        """연결 힘 — 두 장갑 모두 같은 규칙 (K, B 만 장갑마다 따로: 환자 K1 · B1, 치료사 K2 · B2).
        힘 = 스프링-댐퍼 (K·굽힘 차이 + B·속도 차이) + 자세별 보상.
          자세별 보상 = dz_gain × (지금 스풀 자리에서 그 줄을 더 감는 데 측정 때 든 힘) × tanh(스프링 힘 / DRV_ENG)
            (12/20 환자 P1: 굽히는 데 편 자세 0.8 N → 다 굽힌 자세 6.5 N, 펴는 데 1.0 → 5.5 N.  옛 보상은 자세와 상관없이 0.9 N 하나라
             굽힌 자세에서는 스프링이 3~5 N 을 혼자 내야 했다 = 굽힘 차이 20~40° 가 남거나 힘이 상한에 붙었다 → '비선형성 보정이 안 된다')
          지도에 그 표가 없으면 (옛 지도) 옛 값 (움직이기 시작한 힘 하나) 을 쓴다.
          손가락이 연결 힘을 거슬러 스스로 움직이는 동안 (당기는 줄이 끌려 나가는 동안) 에는 보상을 뺀다 — 스프링-댐퍼 힘만 남는다.
        지키는 것:
          · 힘의 상한 = min(화면의 f_max, 측정 때 당긴 가장 큰 힘)          — 측정에서 해 본 것보다 세게 당기지 않는다
          · 커질 때 DRV_UP, 작아질 때 DRV_DOWN [N/s]                        — 힘이 한 번에 뛰지 않는다 (옛 값 40 N/s)
          · 손가락이 당기는 쪽으로 DRV_QV 보다 빨리 움직이면 힘을 줄인다
          · 당기는 스풀이 지도의 끝보다 DRV_END 넘게 감기면 힘을 줄여 0 으로  — 측정한 범위 밖으로 끌고 가지 않는다
          · 당기는 스풀이 헛돌면 (늘어진 줄을 거두는 중 · 줄이 빠짐 · 손가락이 갑자기 딸려 옴) 힘을 FREE_F 로 낮추고, 멎은 뒤 다시 천천히 올린다
          · DRV_STALL: 0.5 N 넘게 당기는데 3 초 동안 안 움직이면 힘을 30 % 로 낮춰 쉰다. 상대가 그쪽으로 더 움직이면 다시 당긴다
        당기는 줄에는 이 힘만, 반대쪽 줄에는 _follow_drv 의 '풀어 주기' 만 나간다."""
        m, mt = self.m, (self.f.flex, self.f.ext)
        F = Fk = add = 0.0
        self.T_comp = 0.0
        if self.link is not None and level > 0.0:
            K, B = self.kb or (L["K1"], L["B1"])
            under = self.qun if self.qun > Q_UNDER_OLD else 0.0
            ref = clamp(self.link[0], -under, 1.0)            # 지도의 범위 (+ 화면에서 허용한 '더 펴진 쪽') 안에서만 따라간다
            dq = ref - self.q
            dq = 0.0 if abs(dq) <= DRV_DB else dq - math.copysign(DRV_DB, dq)
            self.F_raw = K * dq + B * (self.link[1] - self.qd)
            p = 0 if self.F_raw > 0.0 else 1
            lim = min(F_LINK_MAX, L["f_max"], cal_force(m, p))
            Fk = clamp(level * self.F_raw, -lim, lim)
            if L["dz_on"] and Fk != 0.0:
                T = tq_force(m, p, mt[p].deg)
                self.T_comp = self.dz[p] if T is None else T
                add = clamp(L["dz_gain"], 0.0, 1.0) * math.tanh(abs(Fk) / DRV_ENG) * self.T_comp
                # 보상은 '가만히 있는 손가락을 그쪽으로 움직이는 데 드는 힘' 이다.  손가락이 스스로 반대쪽으로 움직이는 중이면 (당기는 줄이 끌려 나감) 그 힘은 저항으로만 느껴진다 → 뺀다
                against = self.dr_age[p] < 0.2
                self.cs = clamp(self.cs + (-dt / COMP_T[0] if against else dt / COMP_T[1]), 0.0, 1.0)
                add = max(0.0, min(add * self.cs, lim - abs(Fk)))
            F = abs(Fk) + add
            sp = self.qd if p == 0 else -self.qd              # 당기는 쪽으로 움직이는 빠르기
            F *= clamp(1.0 - (sp - DRV_QV[0]) / (DRV_QV[1] - DRV_QV[0]), 0.0, 1.0)
            lw = line_of(m, p, "wind")
            end = max(map_ext(lw, -under), lw[-1]) if under else max(lw[0], lw[-1])      # (12/21) 펴는 쪽 끝은 허용한 만큼 더 편 자리
            F *= clamp(1.0 - (mt[p].deg - end - DRV_END[0]) / (DRV_END[1] - DRV_END[0]), 0.0, 1.0)
            # 쉬기: 꽤 당기는데 스풀이 더 안 감긴다 → 힘을 낮춘다 (스풀은 그 자리에 있다)
            d, a0 = mt[p].deg, abs(self.fv)
            if self.pl != p or self.stall_deg is None or a0 < 0.5 or d - self.stall_deg >= DRV_STALL[3]:
                self.stall_deg, self.stall_t = d, 0.0
            else:
                self.stall_t += dt
            if self.rest is None:
                if self.stall_t >= DRV_STALL[0]:
                    self.rest = (ref, p)
                elif self.stall_t >= DRV_LX[1] and a0 >= DRV_LX[0]:      # 반대쪽 줄이 붙잡고 있을 수 있다 → 더 풀어 준다
                    la = line_of(m, 1 - p, "wind")
                    sa = abs(la[-1] - la[0])
                    self.lx = min(DRV_LX[3] * sa, self.lx + DRV_LX[2] * sa * dt)
            elif self.rest[1] != p or (ref - self.rest[0]) * (1.0 if p == 0 else -1.0) > 0.04 or abs(Fk) < 0.2:
                self.rest, self.stall_t, self.stall_deg = None, 0.0, d
            tg = DRV_STALL[1] if self.rest else 1.0
            self.relief += clamp(tg - self.relief, -DRV_STALL[2] * dt, 1.5 * dt)
            F = math.copysign(F * self.relief, Fk)
        else:
            self.F_raw = 0.0
            self.rest, self.stall_t, self.relief = None, 0.0, 1.0
        self.F_k, self.F_dz = Fk, math.copysign(add, Fk) if add else 0.0
        tg = F if F * self.fv >= 0.0 else 0.0                 # 방향이 바뀌면 먼저 0 으로 내린 뒤 반대쪽으로 올린다
        r = DRV_DOWN if abs(tg) < abs(self.fv) else DRV_UP
        self.fv += clamp(tg - self.fv, -r * dt, r * dt)
        a, p = abs(self.fv), (0 if self.fv > 0 else 1)
        tot = list(self.cmd)
        self.F_cc = 0.0
        if a > 0.0:
            v = mt[p].vel
            lw = line_of(m, p, "wind")
            if v > max(FREE_V, 1.5 * abs(lw[-1] - lw[0])) or (v > FREE_V and a < 0.8):       # 헛돈다: 작은 힘에 빨리 감김 (늘어진 줄) / 힘이 커도 너무 빨리 감김 (빠짐 · 갑자기 딸려 옴)
                self.free[p], self.calm[p] = True, 0.0
            elif self.free[p]:
                self.calm[p] = self.calm[p] + dt if abs(v) < FREE_CALM[0] else 0.0
                if self.calm[p] >= FREE_CALM[1]:
                    self.free[p] = False
            kd = DRV_KD
            if self.free[p]:
                self.fv = math.copysign(min(a, FREE_F), self.fv)       # 멎은 뒤에는 여기서부터 다시 천천히 올라간다
                a = abs(self.fv)
                tot[p] = clamp(a - FREE_KD * v, -FREE_F, FREE_F)
            else:
                tot[p] = max(tot[p], a - kd * max(0.0, v))
        if a >= SENSE_F:                                      # 연결 힘이 당기는 줄. 문턱에서 오락가락하지 않게 내려갈 때는 더 낮은 값에서
            self.pull = p
        elif a < SENSE_OFF * SENSE_F:
            self.pull = None
        elif self.pull is not None:
            self.pull = p
        if self.pull is not None and self.pull != self.pl:    # 당기는 줄이 바뀌었다 → 이제 이 줄이 당기는 줄, 저쪽이 풀어 주는 줄
            self.pl, self.lx, self.stall_deg, self.stall_t = self.pull, 0.0, None, 0.0
        self.tot = tot
        self.f.flex.target_N, self.f.ext.target_N = tot

# ═══════════════════════════════════════════════════════ 제어 스레드
class Core20(c16.Core):
    """mode: idle | mtest (모터 확인) | cal (캘리브레이션) | zero (0점 맞추기) | run (자유 움직임 · 양방향) | release"""

    def __init__(self, cfg, kind="check"):
        self.kind = kind
        if cfg.sim:
            install_sim3()
        old = c16.Unit
        c16.Unit = Unit20
        try:
            super().__init__(cfg)
        finally:
            c16.Unit = old
        base = os.path.join(HERE, "sim_out") if self.sim else HERE
        if self.sim:                                          # 가상 손가락마다 실제와 비슷한 스풀 폭을 준다 (엄지는 조금만 돈다)
            for (_, fid), r in self.rig.rigs.items():
                r.SF, r.SE = SIM_SPAN.get(fid, (r.SF, r.SE))
        self.map_dirs = {k: os.path.join(base, v[1]) for k, v in KINDS.items()}
        self.map_dir = self.map_dirs[kind]                    # 저장하는 곳 (읽기는 두 폴더 모두)
        self.log_root = os.path.join(base, KINDS[kind][2])
        self.log_dir, self.session, self.skipped = self.log_root, "", []
        self.disk_check()
        for u in self.units.values():
            u.map, u.map_from, u.ref = None, "", None         # 1216 형식의 지도는 쓰지 않는다
            u.dz, u.dz_src = list(c16.DZ_DEFAULT[u.fid]), "기본값"
        self.msg = "대기"
        self.P, self.CALP, self.L = dict(RUN_DEFAULT), dict(CAL_DEFAULT), dict(LINK_DEFAULT)
        self.cs, self.preview = None, {}                      # 캘리브레이션 상태 / 끝난 뒤 저장을 기다리는 지도 {손가락: (지도, 설명)}
        self.zs = None                                        # 0점 맞추기 상태
        self.ph, self.link_kind, self.link_want = "", None, False
        self.mt, self.report = {}, ""
        self.mt_keep = False                                  # 모터 탭에 있는 동안: 모터를 여러 번 눌러도 기록 하나에 이어 쓴다
        self.qp = NAN
        self.lc = None                                        # 손끝 로드셀 (화면이 연결해서 넣어 준다. 없으면 None)
        self.MXP, self.FXP = dict(MX_DEFAULT), dict(FX_DEFAULT)
        self.mx = self.mx_last = None                         # 움직임 전달 실험의 상태 / 마지막 실험 (화면에 계속 보이게)
        self.fx = self.fx_last = None                         # 힘 전달 실험의 상태 / 마지막 실험
        self._tip = (NAN, NAN)

    # ── 파일 ──
    def set_user(self, name):
        """사용자 이름 (지도·기록 파일 이름에 붙는다). 글자·숫자·_·- 만 남긴다."""
        self.session = "".join(ch for ch in str(name or "").strip() if ch.isalnum() or ch in "_-")
        self.log_dir = os.path.join(self.log_root, self.session) if self.session else self.log_root
        return self.session

    def list_maps(self, glove, fid, other=False):
        """고를 수 있는 지도 (새것부터).  제어 점검용 폴더와 환자 실험용 폴더를 모두 본다.  other = 다른 장갑에서 만든 지도도."""
        out = []
        for kind, d in self.map_dirs.items():
            try:
                names = os.listdir(d)
            except OSError:
                continue
            for fn in names:
                if not fn.endswith(".json"):
                    continue
                try:
                    with open(os.path.join(d, fn), "r", encoding="utf-8") as fp:
                        m = json.load(fp)
                except (OSError, ValueError):
                    continue
                if m.get("version") != MAP_VERSION or m.get("finger") != fid or (m.get("glove") != glove and not other):
                    continue
                if m.get("wire", "") != self.wire(glove, fid):   # 모터 연결이 다를 때 만든 지도
                    continue
                tag = f"[{'점검' if kind == 'check' else '실험'}] {m.get('user') or 'noname'}  {m.get('date', '')[5:16]}  trial {m.get('trial', '?')}"
                tag += "  모터 측정" if m.get("method") == "motor" else "  손으로 측정"
                if m.get("slow"):
                    tag += "  느림판"
                if m.get("glove") != glove:
                    tag += f"  ({m.get('glove')} 에서 만든 것)"
                out.append(dict(path=os.path.join(d, fn), tag=tag, date=m.get("date", ""), kind=kind))
        out.sort(key=lambda x: x["date"], reverse=True)
        return out

    def select_map(self, key, path):
        """손가락 key 가 따라갈 지도를 고른다 (path = "" 이면 지도 없음)."""
        with self.rig.lock:
            u = self.units[key]
            if self.mode != "idle":
                self.msg = "먼저 '정지'"
                return False
            if not path:
                u.m, u.m_path, u.m_tag = None, "", ""
                return True
            try:
                with open(path, "r", encoding="utf-8") as fp:
                    m = json.load(fp)
            except (OSError, ValueError) as e:
                self.msg = f"지도를 읽지 못함: {e}"
                return False
            if m.get("version") != MAP_VERSION or not all(k in m for k in ("flex_F", "flex_E", "ext_F", "ext_E", "ok")):
                self.msg = "이 프로그램의 지도가 아닙니다"
                return False
            if u.m_path and os.path.normcase(os.path.abspath(path)) != os.path.normcase(os.path.abspath(u.m_path)) and u.ref is not None:
                u.ref = None                                  # 다른 지도로 바꿈 → 엔코더 기준이 그 지도와 맞는지 알 수 없다 → 0점을 다시
                self.msg = f"{u.label}: 지도를 바꿨습니다 → 움직이기 전에 '0점 맞추기'"
            u.m, u.m_path = m, path
            u.m_tag = f"{m.get('user') or 'noname'} {m.get('date', '')[5:16]} trial {m.get('trial', '?')}"
            self._use_dz(u)
            return True

    def _use_dz(self, u):
        """고른 지도에 '움직이기 시작한 힘' 이 들어 있으면 (모터 측정) 그 값을 데드존 보상에 쓴다. 못 잰 쪽은 기본값 (12/08 건강인)."""
        dz = (u.m or {}).get("dz") or [None, None]
        base = c16.DZ_DEFAULT[u.fid]
        u.dz = [float(dz[i]) if dz[i] is not None else base[i] for i in (0, 1)]
        got = [n for n, v in zip(("굽힘", "폄"), dz) if v is not None]
        u.dz_src = ("이 지도에서 잰 값 (" + "·".join(got) + ")" + ("" if len(got) == 2 else ", 나머지는 기본값")) if got else "기본값 (12/08 건강인)"

    def log_stem(self, name):
        """기록 파일 이름 (확장자 없이):  <탭 이름>_<사용자>_trial_<n>_<날짜>_<시각>     예) 자유움직임_P1_trial_3_20261221_160512
        (12/21 사용자 요청: 이름에 날짜와 시작 시각을 넣는다.  번호는 예전 이름 (날짜 없는 것) 까지 함께 세어 이어 간다)
        n = 그 사용자 폴더에 있는 같은 탭 기록의 가장 큰 번호 + 1 (프로그램을 껐다 켜도, 날짜가 바뀌어도 이어서 센다 → 덮어쓰지 않는다). 이름 칸이 비면 noname."""
        tab = next((v for k, v in LOG_NAMES if name.startswith(k)), name)
        who = self.session or "noname"
        pat = re.compile("^" + re.escape(f"{tab}_{who}_trial_") + r"(\d+)(?:_\d{8}_\d{6})?\.csv$")
        n = 0
        try:
            for fn in os.listdir(self.log_dir):
                m = pat.match(fn)
                if m:
                    n = max(n, int(m.group(1)))
        except OSError:
            pass
        now = time.localtime()
        self.log_info = dict(tab=tab, trial=n + 1, inner_name=name, started=time.strftime("%Y-%m-%d %H:%M:%S", now))
        return f"{tab}_{who}_trial_{n + 1}_" + time.strftime("%Y%m%d_%H%M%S", now)

    def open_log(self, name, header):
        """모든 기록의 뒤쪽에 '시스템 값 전체' (sys_…) 를 붙인다: 모든 손가락의 엔코더 · 모터 지령 · 실제 출력 · 전압 · 비전 등."""
        super().open_log(name, list(header) + self._sys_hdr())

    def write(self, row):
        if self.log_w:
            super().write(list(row) + self._sys_row())

    def _sys_hdr(self):
        h = ["sys_unix_time", "sys_dt", "sys_mode", "sys_phase", "sys_estop", "sys_vision_hz", "sys_vision_age", "sys_tip_N", "sys_loadcell_mV"]
        for u in self.units.values():
            for n in ("flex", "ext"):
                h += [f"sys_{u.key}_{n}_{c}" for c in ("enc_deg", "enc_raw_deg", "vel_dps", "cmd_N", "out_N", "volt")]
            h += [f"sys_{u.key}_{c}" for c in ("vision_deg", "vision_raw_deg", "vision_ok", "vision_new", "vision_dps", "vision_joints_deg", "dir", "bend_deg", "zero_ref")]
        return h

    def _sys_row(self):
        """지금 이 순간 시스템이 알고 있는 값 전부 (고르지 않은 손가락도).  여기서 문제가 생겨도 제어는 멈추지 않는다 (그 줄은 빈칸)."""
        n_cols = 9 + 21 * len(self.units)
        try:
            rx = self.rig.rx
            cur = getattr(rx, "latest", None)
            msg = cur[0] if cur else {}
            age = (time.time() - msg.get("t", cur[1])) if cur else NAN
            lc = self.lc
            tipN, mv = (self._tip if self.mode == "run" and self.ph == "go" else self.tip()) if lc is not None else (NAN, NAN)
            ph = (self.ph if self.mode == "run" else self.cs["ph"] if (self.mode == "cal" and self.cs) else self.mx["ph"] if (self.mode == "mx" and self.mx) else "")
            row = [time.time(), getattr(self, "_dt", NAN), self.mode, ph, int(bool(self.rig.estop)), float(getattr(rx, "hz", NAN) or 0.0), age, tipN, mv]
            hands = msg.get("hands", {}) if isinstance(msg, dict) else {}
            for u in self.units.values():
                for m in (u.f.flex, u.f.ext):
                    row += [m.deg, m.deg_raw, m.vel, m.target_N, m.applied_N, self.volt(m)]
                est = u.f.est
                rel = (hands.get(u.hand, {}).get(sd.VIS_FINGER.get(u.fid, ""), {}) or {}).get("rel") or []
                row += [u.vis.deg, getattr(est, "raw_deg", NAN), int(u.vok), int(u.vis.new), u.vis.dps,
                        "|".join("" if v is None else f"{v:.1f}" for v in rel), u.dir or "", u.q * Q_DEG, u.ref or ""]
            return row
        except Exception as e:                               # noqa: BLE001
            if not getattr(self, "_sys_err", ""):
                self._sys_err = str(e)
                print("⚠ 시스템 값 기록 오류:", e)
            return [""] * n_cols

    def save_params(self):
        if not self.log_fp:
            return
        try:
            cfg = self.cfg
            with open(self.log_path[:-4] + ".params.json", "w", encoding="utf-8") as fp:
                json.dump(dict(log=getattr(self, "log_info", None), slow_version=bool(SLOW), sim=bool(self.sim),
                               config=dict(gloves=[list(g) for g in getattr(cfg, "gloves", [])], patient=getattr(cfg, "patient", None), fingers=list(getattr(cfg, "fingers", [])),
                                           vision=getattr(cfg, "vision", None), vrec=getattr(cfg, "vrec", None)),
                               active=[u.key for u in (self.active or [])] if self.mode in ("run", "mx") else None,
                               motors={m.key: self.rig.hw.MOTOR_SPECS.get(m.key) for u in self.units.values() for m in (u.f.flex, u.f.ext)},
                               constants=dict(V_DRAG=V_DRAG, V_DRAG_OFF=V_DRAG_OFF, D_OUT=D_OUT, D_IN=D_IN, T_PROG=T_PROG, DRAG_S=DRAG_S, DIR_HOLD=DIR_HOLD, QUIET_S=QUIET_S,
                                              T_WIND_MAX=T_WIND_MAX, F_WARN=F_WARN, CAL_T_MAX=CAL_T_MAX, BR_DQ=BR_DQ, SENSE_F=SENSE_F, SENSE_OFF=SENSE_OFF, KST_USE=KST_USE, KST_TAU=KST_TAU, KST_MAX=KST_MAX, FCC_SLEW=FCC_SLEW,
                                              ZERO_WAIT=ZERO_WAIT, CAL_VIS_WAIT=CAL_VIS_WAIT, SLEW_UP=SLEW_UP, SLEW_DOWN=SLEW_DOWN,
                                              follow=dict(deadband=c16.FOLLOW_DB, stall_s=c16.FOLLOW_TAUT_S, stall_v=c16.TAUT_V, lower_back=c16.OFF_BACK,
                                                          lower_forget=c16.OFF_FORGET, lower_max=c16.OFF_MAX, drag_v=c16.DRAG_V, v_wind=c16.V_WIND, v_pay=c16.V_PAY,
                                                          fric=(g2.FRIC_FLEX, g2.FRIC_EXT)),
                                              link_deadband=g2.VSD_DB, link_force_max=F_LINK_MAX, q_under_max=Q_UNDER_MAX, link_slew=g2.VSD_SLEW),
                               loadcell=(dict(port=getattr(self.lc, "port", None), N_per_mV=getattr(self.lc, "k", None), zero_mV=getattr(self.lc, "zero", None),
                                              fake=getattr(self.lc, "fake", None)) if self.lc is not None else None),
                               log_error=getattr(self, "_sys_err", ""),
                               map_data={u.key: u.m for u in self.units.values() if u.m},
                               program=KINDS[self.kind][0], user=self.session, rewire=self.rewire, run=self.P, cal=self.CALP, link=self.L,
                               motion_exp=(dict(finger=self.mx["u"].key, **self.mx["p"]) if self.mx else None),
                               force_exp=(dict(finger=self.fx["key"], mode=self.fx["mode"], loadcell_N_per_mV=getattr(self.lc, "k", None),
                                               loadcell_fake=getattr(self.lc, "fake", None), **self.fx["p"]) if self.fx else None),
                               maps={u.key: os.path.basename(u.m_path) for u in self.units.values() if u.m},
                               deadzone={u.key: u.dz for u in self.units.values()}, ref={u.key: u.ref for u in self.units.values()}), fp, indent=1, ensure_ascii=False,
                          default=str)
        except OSError:
            pass

    # ── 공통 ──
    def safety(self):
        for u in self.units.values():
            for m, n in ((u.f.flex, "FLEX"), (u.f.ext, "EXT")):
                if abs(m.vel) > c16.OVERSPEED:
                    return f"{u.label} {n} 스풀 과속 {abs(m.vel):.0f}°/s"
                moving = (self.mode == "run" or (self.mode == "cal" and self.cs and self.cs["ph"] != "takeup")
                          or (self.mode == "mx" and self.mx and self.mx["ph"] != "tight"))
                if moving and abs(m.deg) > c16.SPOOL_LIMIT:
                    return f"{u.label} {n} 스풀이 너무 많이 돎 ({m.deg:.0f}°)"
        return None

    def stop(self, msg="정지"):
        with self.rig.lock:
            if self.mode == "cal":
                msg = self.finish_cal()
            elif self.mode == "run":
                msg = self.finish_run(msg)
            elif self.mode == "mx":
                msg = self.finish_mx(msg)
            self.link_kind, self.link_want, self.mt, self.zs = None, False, {}, None
            super().stop(msg)

    def halt(self, msg="대기"):
        with self.rig.lock:
            self.cs, self.zs, self.mt = None, None, {}
            self.link_kind, self.link_want = None, False
            for u in self.units.values():
                u.dir_lock = None
            if self.fx:                                       # 실험 도중의 비상정지: 요약은 만들지 않고 그때까지의 점만 화면에 남긴다
                self.fx_last, self.fx = self.fx, None
                if self.lc:
                    self.lc.stop_rec()
            if self.mx:
                self.mx_last, self.mx = self.mx, None
            super().halt(msg)                                 # (영점도 버린다: 비상정지 뒤에는 줄이 빠졌을 수 있다)

    def _ready(self, keys, need_map=True, need_ref=False):
        """시작해도 되는가. (손가락 목록, 안 되는 이유)"""
        if self.rig.estop:
            return [], "정지 상태입니다 → '정지 해제' 를 먼저"
        if self.mode == "release":
            return [], "방금 멈춘 동작의 힘을 내리는 중입니다 — 2~3 초 뒤에 다시 누르세요"
        if self.mode != "idle":
            return [], "먼저 '정지'"
        us = [self.units[k] for k in keys if k in self.units]
        if not us:
            return [], "손가락을 고르세요"
        no = [u.label for u in us if need_map and not u.m]
        if no:
            return [], "지도를 고르지 않은 손가락: " + ", ".join(no) + "  → 캘리브레이션 지도를 고르세요 (없으면 ③ 캘리브레이션부터)"
        no = [u.label for u in us if need_ref and u.ref is None]
        if no:
            return [], "0점이 없는 손가락: " + ", ".join(no) + "  → 손가락을 편 채, 마커가 카메라에 보이게 하고 '0점 맞추기' 를 먼저 누르세요"
        return us, ""

    @staticmethod
    def _set_deg(m, d0):
        """엔코더 값이 지금 d0 가 되게 기준을 옮긴다."""
        m.zero()
        m.offset -= d0 * m.enc_sign
        m.deg = m._prev = d0

    # ═══════════════════════════════════════════════════ ② 모터 확인
    def mtest(self, key, i, act):
        """모터 하나를 당겨 본다. act: 힘 [N] (누르는 동안) | "pay" 풀기 | 0 떼기"""
        with self.rig.lock:
            if self.rig.estop or self.mode not in ("idle", "mtest"):
                if self.mode not in ("idle", "mtest"):
                    self.msg = "먼저 '정지'"
                return
            if key not in self.units:
                return
            if self.mode == "idle":
                if not act:
                    return
                self.mt = {}
                if not (self.mt_keep and self.log_fp and (getattr(self, "log_info", None) or {}).get("tab") == "모터"):
                    self.open_log("motor", ["t", "motor", "want", "cmd_N", "deg", "vel", "volt"])
                self.mode, self.t = "mtest", 0.0
            self.mt.setdefault((key, i), dict(cur=0.0, want=0.0))["want"] = act
            u = self.units[key]
            self.msg = f"모터 확인: {u.label} {'FLEX' if i == 0 else 'EXT'} " + ("풀기" if act == "pay" else (f"{act:.1f} N 감기" if act else "힘 빼는 중"))

    def mtest_session(self, on):
        """모터 탭에 들어옴(True) / 나감(False).  나갈 때 이어 쓰던 모터 기록을 닫는다."""
        with self.rig.lock:
            self.mt_keep = bool(on)
            if not on and self.mode == "idle" and self.log_fp and (getattr(self, "log_info", None) or {}).get("tab") == "모터":
                self.close_log()

    def enc_zero_all(self):
        """모든 엔코더 값을 0 으로 (모터 확인용). 지도와 맞춰 둔 0점도 같이 지워진다."""
        with self.rig.lock:
            if self.mode != "idle":
                self.msg = "먼저 '정지'"
                return
            for u in self.units.values():
                u.f.flex.zero()
                u.f.ext.zero()
                u.ref = None
                u.zero_n += 1
            self.msg = "엔코더 값을 모두 0 으로 했습니다 (지도와 맞춰 둔 0점도 지워짐 → 움직이기 전에 '0점 맞추기')"

    def volt(self, m):
        """이 모터로 나가고 있는 출력 전압 [V]."""
        try:
            dev, i = self.rig.bank.slot[m.key]
            return self.rig.bank.vals[dev][i]
        except (KeyError, IndexError, AttributeError):
            return NAN

    def step_mtest(self, dt):
        busy = False
        for (key, i), s in self.mt.items():
            u = self.units[key]
            m = u.f.flex if i == 0 else u.f.ext
            if s["want"] == "pay":
                tgt = -MT_PAY * max(0.0, 1.0 - max(0.0, -m.vel) / MT_PAY_V)
            else:
                tgt = clamp(float(s["want"] or 0.0), 0.0, 5.0)
            s["cur"] = c16.ramp(s["cur"], tgt, MT_UP * dt, MT_DOWN * dt)
            m.target_N = s["cur"]
            busy = busy or bool(s["want"]) or abs(s["cur"]) > 1e-3 or abs(m.applied_N) > 0.02
            self.write([self.t, m.key, s["want"], s["cur"], m.deg, m.vel, self.volt(m)])
        if not busy:
            if not self.mt_keep:
                self.close_log()
            self.mode, self.msg, self.mt = "idle", "모터 확인 끝", {}

    # ═══════════════════════════════════════════════════ ③ 캘리브레이션
    def start_cal(self, keys, name="", method="motor"):
        """슬랙 측정 (지도 만들기).  지도는 손가락마다 따로 만든다.
        method "motor" (기본, 12/20 사용자 결정 = 1216 의 순서): 손은 힘을 뺀다. 모터가 한 손가락씩 최대 힘까지 올려 굽혔다 편다 → 끝나면 저절로 멈춤 → '지도 저장'
        method "hand"  (예비): 사람이 굽혔다 편다 (스스로 못 움직이면 옆에서). 모터는 감기는 줄만 약하게 감는다. 고른 손가락을 한꺼번에 → '끝' → '지도 저장'"""
        with self.rig.lock:
            us, why = self._ready(keys, need_map=False)
            if not us:
                self.msg = why
                return False
            self.set_user(name)
            C = self.CALP
            for u in us:
                self.preview.pop(u.key, None)
                u.run_reset(0.0)
                u.dir = None
                self.set_human(u.key, lambda t: None)
            self.report = ""
            if method == "hand":
                P = dict(t_wind=clamp(C["t_wind"], 0.3, T_HAND_MAX), t_hold=clamp(C["t_hold"], 0.0, 1.0))
                self.cs = dict(method="hand", units=us, ph="takeup", t=0.0, P=P, rows={u.key: [] for u in us}, open={u.key: [] for u in us},
                               st={u.key: dict(hi=0.0, closed=False, n=0) for u in us}, name=self.session)
                hdr = ["t", "phase"]
            else:
                P = dict(t_flex=clamp(C["t_flex"], 1.0, CAL_T_MAX), t_ext=clamp(C["t_ext"], 1.0, CAL_T_MAX), rate=clamp(C["rate"], 0.05, 5.0),
                         t_pre=clamp(C["t_pre"], 0.0, CAL_T_MAX), hold=clamp(C["hold"], 0.5, 10.0), release=clamp(C["release"], 0.2, 10.0), rest=clamp(C["rest"], 1.0, 20.0),
                         t_ref=clamp(C["t_ref"], 0.5, 3.0), pay_flex=clamp(C["pay_flex"], 0.0, 1.0), pay_lead=clamp(C["pay_lead"], 0.0, 400.0))
                self.cs = dict(method="motor", units=us, queue=list(us), ph="takeup", t=0.0, P=P, rows={u.key: [] for u in us}, open={u.key: [] for u in us},
                               st={u.key: dict(n=0, note="차례를 기다리는 중", done=False) for u in us}, name=self.session, u=None, T=0.0, out=[], frame={})
                self._cal_next()
                hdr = ["t", "phase", "finger", "T_ramp"]
            for u in us:
                hdr += [f"{u.key}_{c}" for c in ("dir", "flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "flex_vel", "ext_vel", "vision_deg", "vision_ok")]
            self.open_log("cal_" + "_".join(u.key for u in us), hdr)
            self.mode, self.t = "cal", 0.0
            if method == "hand":
                self.msg = "손가락을 편 채 힘을 빼세요 (두 줄을 팽팽하게 하고 0점 잡는 중).  스스로 못 펴는 손은 옆에서 펴서 잡아 주세요"
            return True

    def step_cal(self, dt):
        c = self.cs
        c["t"] += dt
        if c["method"] == "motor":
            self._step_cal_motor(dt)
            if self.cs is not c or self.mode != "cal":       # 끝났거나 멈춤
                return
            u = c["u"]
            row = [self.t, c["ph"] + ("/" + c["sub"] if c["ph"] == "pre" else ""), u.key if u else "", c["T"]]
        else:
            if self._step_cal_hand(dt):
                return
            row = [self.t, c["ph"]]
        for u in c["units"]:
            row += [u.dir or "", u.f.flex.target_N, u.f.ext.target_N, u.f.flex.deg, u.f.ext.deg, u.f.flex.vel, u.f.ext.vel, u.vis.deg, int(u.vok)]
        self.write(row)

    # ── 모터 측정: 힘을 거는 순서는 1216 의 캘리브레이션 (step_calib) 그대로 ──
    #    당기지 않는 줄은 0 N.  펴는 동안 FLEX 는 모터가 풀어 준다 (pay_flex).  쉴 때는 두 줄 0 N.
    #    (12/20 실제 장갑: 당기지 않는 줄에 0.4 N, 0.1 N 만 걸어 둬도 FLEX 가 안 풀려서 EXT 를 5.5~6.5 N 으로 당겨도 손가락이 펴지지 않았다)
    #    1216 에 없는 것 하나: 편 자세에서 두 줄을 t_ref 로 당긴 자리를 적어 두는 단계 ('0점 맞추기' 의 기준)
    def _cal_next(self):
        """다음 손가락으로. 더 없으면 False."""
        c = self.cs
        if not c["queue"]:
            c["u"] = None
            return False
        u = c["queue"].pop(0)
        c.update(u=u, ph="takeup", sub="", t=0.0, T=0.0, cap_t=0.0, rest_t=0.0, open_t=0.0, vwait=0.0, hold=[], a={}, v_open=None, v_hold=None, v_max=None,
                 lo=[0.0, 0.0], lead_x=0.0, vhist=collections.deque())
        c["st"][u.key]["note"] = "편 채 가만히 — 줄을 팽팽하게 하는 중"
        self.msg = f"{u.label}: 손가락을 편 채 힘을 빼세요 (줄을 팽팽하게 하는 중)"
        return True

    def _step_cal_motor(self, dt):
        c, P = self.cs, self.cs["P"]
        u = c["u"]
        F, E = u.f.flex, u.f.ext
        mt = (F, E)
        a, ph, st = c["a"], c["ph"], c["st"][u.key]
        tr = P["t_ref"]
        tag = u.label

        def note(txt):
            st["note"] = txt
            self.msg = f"{tag}: {txt}"

        def go(p, txt=None, **kw):
            c.update(ph=p, t=0.0, **kw)
            if txt:
                note(txt)
        still = max(abs(F.vel), abs(E.vel)) < 20.0
        vnow = u.vis.deg if u.vok else NAN                    # 지금 비전 각도 (안 보이면 nan)
        fN = eN = 0.0                                         # (FLEX, EXT) 에 걸 힘.  음수 = 모터가 풀어 줌
        if ph == "takeup":
            fN = eN = min(tr, tr * c["t"] / 1.5)
            if (c["t"] > 2.5 and still) or c["t"] > 8.0:
                F.zero()
                E.zero()
                u.zero_n += 1
                u.ref, u.bias = None, [0.0, 0.0]              # 엔코더 기준을 옮겼다 → 이 측정으로 만든 지도를 저장할 때 다시 "cal" 이 된다
                c["frame"][u.key] = u.zero_n
                go("pre", "먼저 살살 펴는 중 — 힘 빼고 가만히.  스스로 못 펴는 손은 옆에서 펴서 잡아 주세요", sub="pull", T=tr, cap_t=0.0)
        elif ph == "pre":
            if c["sub"] == "pull":                            # EXT 를 t_pre 까지, FLEX 는 0 N (1216: 5.5 N 으로 버티면 이미 편 손가락이 뒤로 젖혀져 아팠다 → 기본 2 N, 1 초만)
                top = max(tr, P["t_pre"])
                c["T"] = min(top, c["T"] + P["rate"] * dt)
                c["cap_t"] = c["cap_t"] + dt if c["T"] >= top else 0.0
                eN = c["T"]
                if c["cap_t"] >= 1.0:
                    c["sub"] = "release"
            elif c["sub"] == "release":
                c["T"] = max(tr, c["T"] - P["release"] * dt)
                fN, eN = tr, c["T"]
                if c["T"] <= tr:
                    c.update(sub="ref", t=0.0, vwait=0.0)
                    note("편 자세의 기준을 잡는 중 — 힘 빼고 가만히 (잡아 주던 손은 놓기)")
            elif c["sub"] == "ref":                           # 두 줄을 t_ref 로: 이 자리가 나중에 '0점 맞추기' 의 기준이 된다.  편 자세의 비전 각도도 여기서
                fN = eN = tr
                if u.vok and u.vis.new:
                    c["open"][u.key].append(u.vis.deg)
                    del c["open"][u.key][:-15]
                if c["t"] >= 1.5 and still:
                    seen = len(c["open"][u.key]) >= 5
                    if not seen and c["vwait"] < CAL_VIS_WAIT:
                        c["vwait"] += dt
                        note(f"마커가 안 보입니다 ({self.vision_why(u) or '마커를 못 찾음'}) — 손을 카메라에 보이게 해 주세요.  {CAL_VIS_WAIT - c['vwait']:.0f}초 뒤에는 비전 없이 진행")
                    else:
                        a.update(F0=F.deg, E0=E.deg)
                        c["v_open"] = statistics.median(c["open"][u.key]) if seen else None
                        c.update(sub="rest", t=0.0, T=tr, rest_t=0.0)
            else:                                             # rest: 두 줄을 0 N 으로 내리고 쉰다.  그 뒤의 자세가 굽힘 0
                c["T"] = max(0.0, c["T"] - P["release"] * dt)
                fN = eN = c["T"]
                if c["T"] <= 0.0:
                    c["rest_t"] += dt
                    note(f"두 줄 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤의 자세가 '편 자세(굽힘 0)' 가 됩니다. 그 뒤 굽힘")
                    if c["rest_t"] >= P["rest"]:
                        a.update(f_zero=F.deg, e_zero=E.deg)
                        go("flex", T=0.0, cap_t=0.0, hold=[])
        elif ph == "flex":                                    # FLEX 를 t_flex 까지, EXT 는 0 N (손가락에 끌려 나간다)
            c["T"] = min(P["t_flex"], c["T"] + P["rate"] * dt)
            fN = c["T"]
            note(f"굽히는 중 (FLEX {c['T']:.1f} N) — 힘 빼고 가만히")
            if vnow == vnow:
                c["v_max"] = vnow if c["v_max"] is None else max(c["v_max"], vnow)
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_flex"] else 0.0
            if c["cap_t"] > 0.0:
                c["hold"].append((F.deg, E.deg, u.vis.deg if (u.vok and u.vis.new) else NAN))
            if c["cap_t"] >= P["hold"] or F.deg - a["f_zero"] > 3000.0:
                h = c["hold"][len(c["hold"]) // 2:] or [(F.deg, E.deg, NAN)]      # 버티는 시간의 뒤쪽 절반
                a.update(F_hold=statistics.median(x[0] for x in h), E_full=statistics.median(x[1] for x in h))
                vs = [x[2] for x in h if x[2] == x[2]]
                c["v_hold"] = statistics.median(vs) if len(vs) >= 5 else None
                go("rel", "천천히 푸는 중", rest_t=0.0)
        elif ph == "rel":                                     # FLEX 를 0 N 으로 내리고, 두 줄 0 N 으로 쉰다
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            fN = c["T"]
            if c["T"] <= 0.0:
                c["rest_t"] += dt
                note(f"두 줄 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 뒤 폄")
                if c["rest_t"] >= P["rest"]:
                    a.update(F_s=F.deg, E_s=E.deg)
                    c["vhist"].clear()
                    go("ext", T=0.0, cap_t=0.0, open_t=0.0, lead_x=0.0)
        elif ph == "ext":                                     # EXT 를 t_ext 까지.  FLEX 는 0 N, 손가락이 아직 굽어 있는 동안은 모터가 풀어 준다 (1216 의 pay_flex · pay_lead)
            c["T"] = min(P["t_ext"], c["T"] + P["rate"] * dt)
            eN = c["T"]
            note(f"펴는 중 (EXT {c['T']:.1f} N) — 힘 빼고 가만히")
            f_ext0 = a["F_s"] - a["f_zero"]                    # 펴기 시작할 때 FLEX 가 편 자리보다 더 감겨 있는 양
            above = F.deg - a["f_zero"]
            spanE = max(1.0, a["e_zero"] - a["E_full"])
            # 남은 굽힘의 비율 (1 = 펴기 시작할 때, 0 = 다 폄).  엔코더: EXT 가 편 자리로 되감긴 만큼 (줄이 늘어나는 몫이 섞여 실제보다 더 펴진 것으로 읽힌다 → FLEX 를 넉넉히 풀게 된다)
            left = clamp(((a["e_zero"] - E.deg) / spanE) / max(0.05, (a["e_zero"] - a["E_s"]) / spanE), 0.0, 1.0)
            rom = None
            if c["v_open"] is not None:
                top = c["v_hold"] if c["v_hold"] is not None else c["v_max"]
                rom = max(20.0, top - c["v_open"]) if top is not None else 60.0
            if vnow == vnow and rom is not None:              # 비전이 보이면 1216 처럼 비전으로
                left = min(left, clamp((vnow - c["v_open"]) / rom, 0.0, 1.0))
                c["vhist"].append((c["t"], vnow))
                while len(c["vhist"]) > 2 and c["t"] - c["vhist"][0][0] > 0.4:
                    c["vhist"].popleft()
                moving = (c["vhist"][0][1] - vnow) >= 2.0
                still_bent = (vnow - c["v_open"]) > 0.12 * rom
                opened = not still_bent
            else:                                             # 안 보이면: 다 펴졌는지 알 수 없다 → 굽어 있다고 보고 FLEX 를 풀고, 최대 힘에서 버틴 뒤 끝낸다
                c["vhist"].clear()
                moving, still_bent, opened = E.vel > 10.0, True, False
            floor_f = max(-40.0, f_ext0 * left - P["pay_lead"] - c["lead_x"])      # FLEX 를 여기까지 풀어도 된다 (편 자리 기준)
            if still_bent and not moving and c["T"] >= 2.0:   # 꽤 당기는데 안 펴진다 = FLEX 가 붙잡고 있을 수 있다 → 더 풀어 준다
                c["lead_x"] = min(700.0, c["lead_x"] + 150.0 * dt)
            if P["pay_flex"] > 0.0 and still_bent and c["T"] >= 0.5 and above > floor_f:
                fN = -P["pay_flex"]
            c["open_t"] = c["open_t"] + dt if opened else 0.0
            c["cap_t"] = c["cap_t"] + dt if c["T"] >= P["t_ext"] else 0.0
            # 다 펴졌으면 (비전) 바로 멈춘다 — 더 당기면 손가락이 뒤로 젖혀진다.  비전이 없으면 최대 힘에서 hold 만큼 버틴 뒤
            if (c["open_t"] >= 0.5 and c["t"] > 1.5) or (c["cap_t"] >= P["hold"] and not moving) or c["cap_t"] >= 15.0:
                a.update(E_x=E.deg, T_x=c["T"], v_x=(vnow if vnow == vnow else None))
                go("ext_rel", "천천히 푸는 중", rest_t=0.0)
        elif ph == "ext_rel":                                 # EXT 를 0 N 으로.  0 N 이 된 뒤 스풀이 편 자리보다 많이 감겨 있으면 풀어 둔다 (1216 과 같음)
            c["T"] = max(0.0, c["T"] - P["release"] * dt)
            eN = c["T"]
            if c["T"] <= 0.0:
                c["rest_t"] += dt
                note(f"두 줄 0 N — {max(0.0, P['rest'] - c['rest_t']):.0f}초 쉼")
                if F.deg - a["f_zero"] > 40.0:
                    fN = -max(P["pay_flex"], 0.35)
                if E.deg - a["e_zero"] > 40.0:
                    eN = -0.35
                if c["rest_t"] >= P["rest"]:
                    a.update(F_e=F.deg, E_e=E.deg)
                    self._cal_done_one()
                    return
        for i, x in enumerate((fN, eN)):                      # 올릴 때만 변화율 제한 (한 번에 치솟지 않게).  내리거나 푸는 쪽은 바로
            o = c["lo"][i]
            c["lo"][i] = min(x, o + SLEW_UP * dt) if x > o else x
            mt[i].target_N = c["lo"][i]
        u.tot = list(c["lo"])
        if ph in ("flex", "rel", "ext") and c["ph"] == ph:
            c["rows"][u.key].append((c["t"], F.deg, E.deg, u.vis.deg if (u.vok and u.vis.new) else NAN, F.vel, E.vel, ph, c["T"]))
        if c["t"] > CAL_MAX_S:
            st["note"] = "시간이 너무 오래 걸려 멈춤"
            self.stop("캘리브레이션")

    def _cal_done_one(self):
        """손가락 하나의 측정이 끝남 → 지도를 만들어 두고 (저장 전) 다음 손가락으로. 다 했으면 멈춘다."""
        c = self.cs
        u = c["u"]
        st = c["st"][u.key]
        m, txt = build_motor_map(c["rows"][u.key], c["a"], c["P"], c["v_open"])
        st.update(done=True, n=1, txt=txt)
        if m is None:
            st["note"] = "실패 — 결과 칸을 보세요"
        else:
            m.update(user=c["name"], glove=u.glove, finger=u.fid, hand=u.hand, wire=self.wire(u.glove, u.fid), sim=self.sim, reps=1, made_by=KINDS[self.kind][0],
                     _frame=c["frame"].get(u.key))
            self.preview[u.key] = (m, txt)
            st["note"] = "측정 끝"
        st["ok"] = m is not None
        u.f.flex.target_N = u.f.ext.target_N = 0.0
        if not self._cal_next():
            self.stop("캘리브레이션")

    # ── (예비) 손으로 굽혔다 펴는 측정 ──
    def _step_cal_hand(self, dt):
        """돌려주는 값: 이번 주기에 측정이 끝났으면 True."""
        c = self.cs
        us, P = c["units"], c["P"]
        if c["ph"] == "takeup":
            T = min(P["t_wind"], P["t_wind"] * c["t"] / 1.5)
            for u in us:
                for m in (u.f.flex, u.f.ext):
                    m.target_N = T * max(0.0, 1.0 - max(0.0, m.vel) / g2.V_TAKE0)
                if u.vok and u.vis.new:                       # 편 자세의 비전 각도: 마커가 다 보일 때만 (가장 최근 15 개)
                    c["open"][u.key].append(u.vis.deg)
                    del c["open"][u.key][:-15]
            still = all(max(abs(u.f.flex.vel), abs(u.f.ext.vel)) < 20.0 for u in us)
            if (c["t"] > 2.5 and still) or c["t"] > 8.0:
                c["frame"] = {}
                for u in us:
                    u.f.flex.zero()
                    u.f.ext.zero()
                    u.zero_n += 1
                    c["frame"][u.key] = u.zero_n
                    u.ref = None
                    u.bias = [0.0, 0.0]
                    u.tot = [T, T]
                    if self.sim:                              # 가상 손가락: 스스로 굽혔다 편다
                        self.set_human(u.key, lambda t: 0.5 - 0.5 * math.cos(2 * math.pi * 0.12 * t))
                c.update(ph="move", t=0.0)
        else:
            for u in us:
                u.detect(V_DRAG, dt)
                mt = (u.f.flex, u.f.ext)
                cmd = [P["t_wind"], P["t_wind"]]              # 처음 움직이기 전에는 두 줄 다 팽팽하게
                if u.dir is not None:
                    cmd[1 if u.dir == "flex" else 0] = P["t_hold"]      # 끌려 나가는 줄
                for i in (0, 1):
                    x = cmd[i] * max(0.0, 1.0 - max(0.0, mt[i].vel) / g2.V_TAKE0)
                    o = u.tot[i]
                    u.tot[i] = min(x, o + SLEW_UP * dt) if x > o else max(x, o - SLEW_DOWN * dt)
                    mt[i].target_N = u.tot[i]
                c["rows"][u.key].append((c["t"], mt[0].deg, mt[1].deg, u.vis.deg if (u.vok and u.vis.new) else NAN, mt[0].vel, mt[1].vel, u.dir))
                s = c["st"][u.key]                            # 굽혔다 편 횟수: 스풀이 가장 많이 돈 양의 70 % 를 넘었다가 30 % 아래로 돌아오면 1 번
                x = max(mt[0].deg, -mt[1].deg)
                s["hi"] = max(s["hi"], x)
                if not s["closed"] and s["hi"] > 60.0 and x > 0.7 * s["hi"]:
                    s["closed"] = True
                elif s["closed"] and x < 0.3 * s["hi"]:
                    s["closed"], s["n"] = False, s["n"] + 1
            n = min(s["n"] for s in c["st"].values())
            if SLOW:
                self.msg = f"편 자세 → 주먹 → 편 자세를 환자분 속도대로 천천히 (느려도 됩니다)   지금까지 {n} 번.   두세 번 한 뒤 '끝' 또는 '지도 저장'"
            else:
                self.msg = f"편 자세 → 주먹 → 편 자세를 천천히 (한 번에 4~5 초)   지금까지 {n} 번.   서너 번 한 뒤 '끝' 또는 '지도 저장'"
            if c["t"] >= (CAL_MAX_SLOW if SLOW else CAL_MAX_S):
                self.stop("캘리브레이션")
                return True
        return False

    def finish_cal(self):
        """기록 → 지도 (아직 저장하지 않는다. 화면에서 보고 '지도 저장').  돌려주는 값: 상태 줄에 띄울 글."""
        c, out, n_ok = self.cs, [], 0
        if c and c["method"] == "motor":                      # 지도는 손가락이 끝날 때마다 이미 만들어 두었다
            for u in c["units"]:
                st = c["st"][u.key]
                if st.get("done") and st.get("ok"):
                    n_ok += 1
                    out.append(f"■ {u.label}: {st['txt']}")
                elif st.get("done"):
                    out.append(f"■ {u.label} 실패: {st['txt']}")
                else:
                    out.append(f"■ {u.label}: 측정하지 않음 (도중에 멈춤)")
        else:
            for u in (c["units"] if c else []):
                op = c["open"].get(u.key, [])
                m, txt = (build_map20(c["rows"][u.key], c["P"], statistics.median(op) if len(op) >= 5 else None) if c["ph"] == "move"
                          else (None, "0점을 잡기 전에 끝남"))
                if m is None:
                    out.append(f"■ {u.label} 실패: {txt}")
                    continue
                m.update(user=c["name"], glove=u.glove, finger=u.fid, hand=u.hand, wire=self.wire(u.glove, u.fid), sim=self.sim, reps=c["st"][u.key]["n"],
                         made_by=KINDS[self.kind][0], _frame=(c.get("frame") or {}).get(u.key))
                self.preview[u.key] = (m, txt)
                n_ok += 1
                out.append(f"■ {u.label} (굽혔다 편 횟수 {c['st'][u.key]['n']}): {txt}")
        self.report = "슬랙 측정 결과 (아직 저장 전 → '지도 저장')\n" + "\n".join(out)
        n_all = len(c["units"]) if c else 0
        self.cs = None
        return f"측정 끝 — {n_ok}/{n_all} 손가락의 지도를 만들었습니다 → 그림을 보고 '지도 저장'" + ("" if n_ok == n_all else "  (안 된 손가락은 결과 칸을 보세요)")

    def save_cal(self, keys=None):
        """만들어 둔 지도를 저장한다: <사용자>_<날짜>_trial_<N>_<장갑>_<손가락>.json  (N = 같은 사용자·날짜·손가락의 가장 큰 번호 + 1). 저장한 지도는 바로 고른 것으로 한다."""
        with self.rig.lock:
            if self.mode == "cal":
                self.stop("캘리브레이션")
            done = []
            for key, (m, _) in list(self.preview.items()):
                if keys is not None and key not in keys:
                    continue
                u = self.units[key]
                who, day = m.get("user") or "noname", m["date"][:10].replace("-", "")
                pat = re.compile("^" + re.escape(f"{who}_{day}_trial_") + r"(\d+)_" + re.escape(f"{u.glove}_{u.fid}") + r"\.json$")
                n = 0
                os.makedirs(self.map_dir, exist_ok=True)
                for fn in os.listdir(self.map_dir):
                    mm = pat.match(fn)
                    if mm:
                        n = max(n, int(mm.group(1)))
                m["trial"] = n + 1
                frame = m.pop("_frame", None)                 # 이 지도를 만들 때의 엔코더 기준 (파일에는 적지 않는다)
                path = os.path.join(self.map_dir, f"{who}_{day}_trial_{n + 1}_{u.glove}_{u.fid}.json")
                try:
                    with open(path, "w", encoding="utf-8") as fp:
                        json.dump(m, fp, indent=1, ensure_ascii=False)
                except OSError as e:
                    self.msg = f"지도 저장 실패: {e}"
                    return []
                del self.preview[key]
                u.m, u.m_path = m, path
                u.m_tag = f"{who} {m['date'][5:16]} trial {n + 1}"
                # 측정한 뒤로 엔코더 기준을 옮기지 않았으면 (장갑도 그대로) 엔코더가 이 지도 그대로다 → 0점을 다시 맞추지 않아도 된다
                u.ref, u.bias = ("cal" if (frame is not None and frame == u.zero_n) else None), [0.0, 0.0]
                self._use_dz(u)
                done.append(os.path.basename(path))
            if done:
                self.msg = "지도 저장: " + ", ".join(done) + f"   ({os.path.basename(self.map_dir)} 폴더)"
                self.report += "\n저장: " + ", ".join(done)
            elif self.mode == "idle":
                self.msg = "저장할 지도가 없습니다 → '캘리브레이션 시작' 부터"
            return done

    # ═══════════════════════════════════════════════════ 0점 맞추기
    def start_zero(self, keys):
        """장갑을 다시 꼈을 때: 두 줄을 기준 힘으로 팽팽하게 한 뒤, 비전이 본 굽힘에 해당하는 지도 값으로 엔코더를 맞춘다.
        (12/20 사용자 결정) 비전에 보여야만 맞춘다. 안 보이면 '안 보인다' 고 알리고 기다린다 (ZERO_WAIT 초). 편 자세로 치고 넘어가지 않는다."""
        with self.rig.lock:
            us, why = self._ready(keys)
            if not us:
                self.msg = why
                return False
            no = [u.label for u in us if not vis_known(u.m)]
            us = [u for u in us if vis_known(u.m)]             # (12/21) 비전 값이 없는 지도의 손가락은 빼고 나머지만 맞춘다 (뺀 손가락은 12/20 처럼 시작할 때 편 자세로)
            if not us:
                self.msg = ("이 지도에는 비전 값이 없어 0점을 맞출 수 없습니다: " + ", ".join(no)
                            + "  → 마커가 보이게 하고 ③ 슬랙 측정을 다시 하세요 (0점 없이 시작하면 시작할 때의 자세를 편 자세로 맞춥니다)")
                return False
            self.zs = dict(units=us, skip=no, t=0.0, vis={u.key: [] for u in us}, rng={u.key: [u.f.flex.deg, u.f.flex.deg, u.f.ext.deg, u.f.ext.deg] for u in us})
            self.open_log("zero", ["t"] + [f"{u.key}_{c}" for u in us for c in ("flex_cmd", "ext_cmd", "flex_deg", "ext_deg", "vision_deg", "vision_ok")])
            self.mode, self.t = "zero", 0.0
            self.msg = "0점 맞추는 중 — 손가락을 편 채 힘을 빼고 가만히, 마커가 카메라에 보이게 (3~6 초)"
            return True

    def step_zero(self, dt):
        z = self.zs
        z["t"] += dt
        us = z["units"]
        row = [self.t]
        for u in us:
            tw = clamp(ref_of(u.m)[0], 0.3, 3.0)
            T = min(tw, tw * z["t"] / 1.5)
            for m in (u.f.flex, u.f.ext):
                m.target_N = T * max(0.0, 1.0 - max(0.0, m.vel) / g2.V_TAKE0)
            if u.vok and u.vis.new:
                z["vis"][u.key].append(u.vis.deg)
                del z["vis"][u.key][:-8]
            elif not u.vok:
                del z["vis"][u.key][:]                        # 끊기면 처음부터 다시 모은다 (예전에 본 값으로 맞추지 않는다)
            r = z["rng"][u.key]
            r[0], r[1], r[2], r[3] = min(r[0], u.f.flex.deg), max(r[1], u.f.flex.deg), min(r[2], u.f.ext.deg), max(r[3], u.f.ext.deg)
            row += [u.f.flex.target_N, u.f.ext.target_N, u.f.flex.deg, u.f.ext.deg, u.vis.deg, int(u.vok)]
        self.write(row)
        if z["t"] <= 2.5:
            return
        still = all(max(abs(u.f.flex.vel), abs(u.f.ext.vel)) < 20.0 for u in us)
        # 손가락마다: 비전 값이 모였고, 그 값이 이 지도로 굽힘으로 바뀌는가 (편 자세 각도만 아는 지도는 편 자세 근처에서만 바뀐다)
        qv, why = {}, {}
        for u in us:
            vs = z["vis"][u.key]
            if len(vs) < 5:
                why[u.key] = f"{u.label} 안 보임 ({self.vision_why(u) or '마커를 못 찾음'})"
                continue
            x = vis_q(u.m, statistics.median(vs))
            if x != x:
                why[u.key] = f"{u.label} 는 편 자세에서만 맞출 수 있습니다 (이 지도는 편 자세의 각도만 압니다) → 손가락을 펴 주세요"
            else:
                qv[u.key] = x
        if why and z["t"] < ZERO_WAIT:
            self.msg = "0점 맞추기 — 비전에 안 보여 기다리는 중: " + ",  ".join(why.values()) + f"   (남은 {ZERO_WAIT - z['t']:.0f}초.  손을 카메라에 보이게 해 주세요)"
            return
        if not still and z["t"] < ZERO_WAIT + 3.0:
            return
        moved = max(max(r[1] - r[0], r[3] - r[2]) for r in z["rng"].values())
        if moved < 0.5 and not self.no_motor and not self.sim:
            self.halt("엔코더 값이 하나도 안 변했습니다 → 모터 전원 · DAQ 연결을 확인하고 다시 '0점 맞추기'")
            return
        out = []
        for u in us:
            if u.key not in qv:                               # 끝내 안 보임 → 이 손가락은 맞추지 않는다 (예전 0점도 믿지 않는다: 장갑을 다시 꼈을 수 있다)
                u.ref = None
                out.append(f"✗ {why[u.key]} → 0점을 맞추지 못함")
                continue
            has_fit = bool((u.m.get("vis") or {}).get("full_deg"))
            q0 = clamp(qv[u.key], -0.05, 1.0 if has_fit else 0.3)
            # 지금은 두 줄 다 기준 힘으로 감긴 상태 → 측정 때 같은 상태에서 적어 둔 엔코더 값(편 자세)에, 지금 굽힘만큼 '끌려 나가는 선' 을 따라 옮긴 값
            _, F0, E0 = ref_of(u.m)
            self._set_deg(u.f.flex, F0 + map_ext(u.m["ext_F"], q0) - u.m["ext_F"][0])
            self._set_deg(u.f.ext, E0 + map_ext(u.m["flex_E"], q0) - u.m["flex_E"][0])
            u.zero_n += 1
            u.ref, u.bias = "vis", [0.0, 0.0]
            out.append(f"{u.label} 비전으로 (굽힘 {q0 * Q_DEG:.0f}°)")
        self.zs = None
        bad = sum(1 for u in us if u.key not in qv)
        msg = ("0점 맞춤: " if not bad else f"0점 맞추기 — {bad}개 손가락은 비전에 안 보여 못 맞춤: ") + ",  ".join(out)
        if z.get("skip"):
            msg += "   |  지도에 비전 값이 없어 건너뜀: " + ", ".join(z["skip"]) + " (시작할 때 편 자세로 맞춤)"
        if any(u.ref == "vis" for u in us):                   # (12/21) 맞춘 손가락은 다음 시작부터 엔코더를 그대로 쓴다
            msg += "   →  이제 시작하면 이 엔코더를 그대로 씁니다.  손을 쫙 폈는데 굽힘이 15° 넘게 나왔다면 비전이 어긋난 것 → '0점 지우기'"
        self.stop(msg)

    def clear_zero(self, keys=None):
        """(12/21) '0점 맞추기' 로 맞춘 것을 지운다 → 다음 시작부터 12/20 처럼 시작할 때의 자세를 편 자세로 보고 엔코더를 맞춘다."""
        with self.rig.lock:
            if self.mode != "idle":
                self.msg = "먼저 '정지'"
                return False
            ks = None if keys is None else set(keys)
            us = [u for k, u in self.units.items() if (ks is None or k in ks) and u.ref == "vis"]
            for u in us:
                u.ref = None
            self.msg = ("0점을 지웠습니다 (" + ", ".join(u.label for u in us) + ") → 다음 시작부터는 손가락을 쫙 편 채 시작하세요 (그 자세를 편 자세로 맞춥니다)"
                        if us else "비전으로 맞춘 0점이 없습니다 (지금도 시작할 때의 자세를 편 자세로 맞춥니다)")
            return bool(us)

    # ═══════════════════════════════════════════════════ ④ 자유 움직임 · ⑤ 양방향
    def start_run(self, keys, link=None, name=None, keep_ref=False):
        """자유 움직임 시작 (연결 없음).  link = "virtual" | "pair" 를 주면 줄을 팽팽하게 한 뒤 바로 연결한다.  name = 기록 파일에 붙일 이름
        (12/20 17:15 사용자 결정) 항상 '쫙 편 자세에서 시작한다' 고 본다:
          시작할 때 두 줄을 기준 힘으로 팽팽하게 한 자세를 편 자세 (굽힘 0) 로 보고, 엔코더를 지도의 편 자세 값에 맞춘다.  0점 맞추기 · 비전은 필요 없다.
          비전은 그때 본 각도가 지도의 편 자세 각도가 되도록 이번 실행 동안만 옮겨 쓴다 (안 보였으면: 환자 손은 이번 실행에서 비전을 안 쓰고, 스스로 움직이는 손은 보이는 대로 쓴다).
        (12/21 사용자 결정) '0점 맞추기' 를 눌러 비전에 맞춘 손가락 (u.ref == "vis") 은 엔코더를 그대로 두고 시작한다 (굽힘은 그 엔코더로 읽은 값에서 시작).
          0점 맞추기를 하지 않은 손가락은 위와 같다 (12/20 그대로).  맞춘 것은 '0점 지우기' · 지도 바꾸기 · 엔코더 0 · 비상정지로 지워진다.
        keep_ref = True (힘 전달 실험): 0점이 있으면 엔코더를 그대로 두고 시작한다 (예전과 같음)."""
        with self.rig.lock:
            us, why = self._ready(keys)
            if not us:
                self.msg = why
                return False
            if link == "pair":
                err = self._pair(us)
                if err:
                    self.msg = err
                    return False
            self.active, self.ph = us, "tight"
            self.keep_ref = bool(keep_ref)
            self.link_kind, self.link_want = link, bool(link)
            self.qp = NAN
            self.pst = {}                                     # 양방향: 짝마다 두 손가락의 굽힘 차이 통계 (연결이 다 올라온 동안)
            for u in us:
                b = list(u.bias)
                u.run_reset(0.0)
                u.bias = b
                u.h20.clear()
                self.set_human(u.key, lambda t: None)
            hdr = ["t", "dt", "phase", "link", "q_virtual", "unix_time", "tip_N", "loadcell_mV", "exp_phase", "exp_rep", "exp_dq_deg", "exp_K"]
            cols = ("dir", "read", "q", "qd", "q_vis", "q_partner", "level", "F_total", "F_spring", "F_deadzone", "follow_flex", "follow_ext", "flex_N", "ext_N",
                    "flex_deg", "ext_deg", "map_flex", "map_ext", "flex_vel", "ext_vel", "err", "bias_flex", "bias_ext", "K", "B", "vision_deg", "vision_ok",
                    "lowered_flex", "lowered_ext", "flex_map_weight", "settling", "vis_offset", "fric_add_flex", "fric_add_ext", "err_flex", "err_ext", "ext_map_weight",
                    "vis_shift", "q_lo", "q_hi", "pose_force", "relief", "free_flex", "free_ext", "lead_extra", "driven")
            for u in us:
                hdr += [f"{u.key}_{c}" for c in cols]
            if self.sim:
                hdr += [f"{u.key}_{c}" for u in us for c in ("true_q", "true_flex_N", "true_ext_N")]
            self.open_log(name or {None: "free", "virtual": "link_virtual", "pair": "link_pair"}[link], hdr)
            self.mode, self.t = "run", 0.0
            self.msg = "줄을 팽팽하게 하는 중 — 손가락을 쫙 편 채 힘을 빼고 가만히 (3~4 초. 지금 자세를 편 자세로 맞춥니다)"
            if keep_ref and all(u.ref is not None for u in us):
                self.msg = "줄을 팽팽하게 하는 중 — 손가락을 가만히 (1~3 초)"
            elif not keep_ref and all(u.ref == "vis" for u in us):
                self.msg = "줄을 팽팽하게 하는 중 — 손가락을 가만히 (1~3 초.  0점 맞춘 엔코더를 그대로 씁니다)"
            elif not keep_ref and any(u.ref == "vis" for u in us):
                self.msg += "   [0점 맞춘 손가락은 엔코더 그대로: " + ", ".join(u.label for u in us if u.ref == "vis") + "]"
            return True

    def _pair(self, us):
        """두 장갑의 같은 손가락끼리 짝을 짓는다 (치료사, 환자). 안 되면 이유."""
        ps = []
        if len(self.cfg.gloves) < 2:
            return "양방향은 장갑 2개가 필요합니다 (시작 설정에서 G1, G2 를 모두 고르세요)"
        for fid in self.cfg.fingers:
            g = [u for u in us if u.fid == fid]
            if len(g) == 2:
                ps.append(tuple(sorted(g, key=lambda u: u.role == "환자")))
            elif len(g) == 1:
                return f"{NAMES[fid]}: 두 장갑의 같은 손가락을 모두 골라야 합니다"
        if not ps:
            return "양방향은 장갑 2개가 필요합니다 (시작 설정에서 G1, G2 를 모두 고르세요)"
        self.pairs = ps
        return ""

    def set_link(self, kind):
        """도는 중에 연결을 켜고 끈다. kind: "virtual" | "pair" | None (연결 없음 = 자유 움직임만)"""
        with self.rig.lock:
            if self.mode != "run":
                return False
            if kind == "pair":
                err = self._pair(self.active)
                if err:
                    self.msg = err
                    return False
            if kind:
                if kind != self.link_kind:
                    for u in self.active:
                        u.lv, u.bad_t, u.vq = 0.0, 0.0, NAN
                        u.qr, u.qrd = clamp(u.q, 0.0, 1.0), 0.0
                self.link_kind, self.link_want = kind, True
                self._set_drv()
                self.msg = "연결하는 중 (2 초에 걸쳐 힘이 올라갑니다)"
            else:
                self.link_want = False
                self.msg = "연결 없음 — 자유 움직임만"
            return True

    def _set_drv(self):
        """힘 전달 실험을 뺀 모든 실행에서, 모든 손가락이 같은 규칙 (엔코더와 지도로 읽기 · _follow_drv · _link_drv) 을 쓴다.  힘 전달 실험만 예전 방식 (비전으로 읽기)."""
        fx = bool(self.fx) or bool(getattr(self, "keep_ref", False))
        for u in self.active:
            u.drv_on(not fx)
            u.soft = not fx

    def finish_run(self, msg):
        if self.fx:
            return self.finish_fx(msg)
        out = []
        for fid, ps in (getattr(self, "pst", None) or {}).items():
            if ps["n"] > 20:
                out.append(f"{NAMES[fid]}: 양방향 추종오차 RMSE {math.sqrt(ps['s'] / ps['n']):.1f}° (가장 클 때 {ps['mx']:.1f}°, 연결된 {ps['t']:.0f}초 동안. "
                           f"두 손가락의 굽힘 차이 — 두 손 모두 엔코더와 지도로 읽은 굽힘)")
        fo = []
        for u in self.active:
            s = u.st
            if s["n"] > 20:
                fo.append(f"{u.label}: 평균 {math.sqrt(s['s'] / s['n']):.0f}° (가장 클 때 {s['mx']:.0f}°)")
        if fo:
            out.append("감기는 줄이 목표 자리까지 남긴 각도 (움직이는 동안. 목표 = 지도 − 여유 − 내린 양.  힘이 '남은 각도 × P' 라서 0 이 되지 않는 것이 정상이며, 제어 오차가 아니다)")
            out += fo
        if out:
            self.report = "\n".join(out)
        return msg

    def step_run(self, dt):
        P, L = self.P, self.L
        us = self.active
        if self.ph == "tight":
            still = True
            for u in us:
                tw = clamp(ref_of(u.m)[0], 0.3, 3.0)          # 0점을 잡을 때와 같은 힘 (측정 때 '기준' 단계의 힘)
                T = min(tw, tw * self.t / 0.8)
                for m in (u.f.flex, u.f.ext):
                    m.target_N = T * max(0.0, 1.0 - max(0.0, m.vel) / g2.V_TAKE0)
                    still = still and abs(m.vel) < 20.0
                u.tot = [T, T]
                if u.vok and u.vis.new and u.vis.deg == u.vis.deg:      # 그동안 본 비전 각도 (편 자세의 각도로 쓴다)
                    u.vbuf.append((self.t, u.vis.deg))
            keep = self.keep_ref                              # 힘 전달 실험: 0점이 있는 손가락은 엔코더를 그대로 둔다
            # (12/21) '0점 맞추기' 로 비전에 맞춘 손가락 (ref "vis") 은 힘 전달 실험처럼 엔코더를 그대로 둔다.  나머지는 12/20 그대로
            need = any(u.ref is None or not (keep or u.ref == "vis") for u in us)       # 엔코더를 맞출 때는 조금 더 기다린다 (0점 맞추기와 같은 시간)
            if (self.t > (2.5 if need else 1.2) and still) or self.t > (4.5 if need else 3.0):
                unseen, bent, kept = [], [], []
                for u in us:
                    held = keep or u.ref == "vis"             # 엔코더를 그대로 둘 손가락
                    if u.ref is not None and not held:        # 지난 실행의 엔코더 기준이 남아 있다 → 그 기준으로 지금 자세가 편 자세인지 본다 (알려 주기만 한다)
                        qe, sh = 0.0, ref_shift(u.m)
                        for _ in (0, 1):
                            v = [map_inv(line_of(u.m, i, "drag"), mt.deg - sh[i], qe) for i, mt in enumerate((u.f.flex, u.f.ext)) if u.m["ok"][i]]
                            qe = sum(v) / len(v) if v else 0.0
                        if qe > 0.3:
                            bent.append(f"{u.label} 약 {qe * Q_DEG:.0f}°")
                    if u.ref is None or not held:             # 지금(두 줄 다 기준 힘으로 감긴 상태)을 편 자세로 보고, 측정 때 같은 상태에서 적어 둔 엔코더 값으로 맞춘다
                        _, F0, E0 = ref_of(u.m)
                        self._set_deg(u.f.flex, F0)
                        self._set_deg(u.f.ext, E0)
                        u.zero_n += 1
                        u.ref, u.bias = "open", [0.0, 0.0]
                for u in us:
                    if keep:                                  # 예전과 같음: 엔코더로 읽은 굽힘, 비전이 보이면 비전 값
                        q0, sh, vsh = 0.0, ref_shift(u.m), 0.0
                        for _ in (0, 1):                      # 두 줄 다 기준 힘으로 감긴 상태 → '끌려 나가는 선' 에 기준 힘만큼의 늘어남을 뺀 값으로 읽은 굽힘의 평균
                            v = [map_inv(line_of(u.m, i, "drag"), mt.deg - sh[i], q0) for i, mt in enumerate((u.f.flex, u.f.ext)) if u.m["ok"][i]]
                            q0 = sum(v) / len(v) if v else 0.0
                        qv0 = vis_q(u.m, u.vis.deg) if u.vok else NAN
                        if -0.3 <= qv0 <= 1.3:
                            q0 = qv0
                    elif u.ref == "vis":                      # (12/21) 0점 맞추기로 비전에 맞춘 엔코더 그대로: 굽힘은 그 엔코더로 읽은 값에서 시작한다
                        q0, sh, vsh = 0.0, ref_shift(u.m), 0.0       # 비전은 옮기지 않는다 (0점을 맞출 때 쓴 그 기준 그대로)
                        for _ in (0, 1):
                            v = [map_inv(line_of(u.m, i, "drag"), mt.deg - sh[i], q0) for i, mt in enumerate((u.f.flex, u.f.ext)) if u.m["ok"][i]]
                            q0 = sum(v) / len(v) if v else 0.0
                        kept.append(f"{u.label} {q0 * Q_DEG:.0f}°")
                    else:                                     # 편 자세에서 시작.  비전은 방금 본 각도가 지도의 편 자세 각도가 되게 옮긴다
                        q0, vsh = 0.0, None
                        seen = [d for t_, d in u.vbuf if t_ >= self.t - 1.0]
                        od = (u.m.get("vis") or {}).get("open_deg")
                        if len(seen) >= 5:
                            vsh = (od - statistics.median(seen)) if od is not None else 0.0
                            if abs(vsh) > VSH_MAX:            # 너무 많이 옮겨야 한다 = 마커를 잘못 잡았거나 손이 펴져 있지 않다 → 옮기지 않고 그대로 쓴다
                                vsh = 0.0
                        else:
                            unseen.append(u.label)
                    b, tot = list(u.bias), list(u.tot)
                    u.run_reset(clamp(q0, -0.1, 1.15))
                    u.bias, u.cmd, u.tot, u.vsh = b, list(tot), tot, vsh
                    if self.sim:                              # 가상 손가락: 스스로 굽혔다 편다
                        self.set_human(u.key, lambda t: 0.5 - 0.5 * math.cos(2 * math.pi * 0.15 * t))
                self._set_drv()
                self.ph, self.t = "go", 0.0
                self.msg = "자유 움직임: 편하게 굽혔다 펴 보세요" if not self.link_want else "연결하는 중 (2 초에 걸쳐 힘이 올라갑니다)"
                if unseen:
                    self.msg += "   (시작할 때 비전이 안 보인 손가락: " + ", ".join(unseen) + ")"
                if kept:
                    self.msg += "   (0점 맞춘 엔코더 그대로 시작: " + ", ".join(kept) + ")"
                if bent:
                    self.msg = ("⚠ 시작할 때 손가락이 굽어 있었던 것 같습니다 (" + ", ".join(bent) + ") — 편 자세로 맞췄으므로, 정말 굽어 있었다면 '정지' 하고 손을 쫙 편 뒤 다시 시작하세요.   " + self.msg)
            self._log_run(dt)
            return
        self._tip = self.tip()
        fx = self.fx
        if fx and fx["ph"] == "done":
            self.stop("힘 전달 실험")
            return
        if fx and fx["ph"] == "lead":                        # 실험 전: 자유 움직임 상태로 손끝을 로드셀에 올려놓을 시간
            if fx["t"] == 0.0 and self.sim:
                for u in us:
                    self.set_human(u.key, lambda t: 0.4)      # 가상 손가락: 굽힘 0.4 에서 버틴다 (로드셀에 닿은 손끝 흉내)
            fx["t"] += dt
            left = fx["p"]["t_lead"] - fx["t"]
            if left > 0.0:
                self.msg = f"손끝을 로드셀에 올려놓으세요 — {math.ceil(left)}초 뒤 시작  (지금은 자유 움직임. 올려놓은 뒤에는 힘을 빼고 가만히)"
            else:
                for u in us:
                    u.lv, u.bad_t, u.vq = 0.0, 0.0, NAN
                    # 굽히는 쪽으로 누르는 실험: 손끝이 로드셀에 막혀 손가락이 거의 안 움직이므로 방향을 '굽히는 중' 으로 고정한다
                    # (화면 · 기록의 방향 표시만 고정된다. 제어는 두 줄 모두 지도를 따라가고 FLEX 에 연결 힘이 더해진다).  고정하지 않으면 힘을 내릴 때 줄이 되돌아오는 것을 '펴는 중' 으로 보아 반복마다 상태가 달라진다
                    u.dir, u.cand, u.dir_t, u.dir_lock = "flex", None, 0.0, "flex"
                self.link_kind, self.link_want = "virtual", True
                fx.update(ph="wait", t=0.0)
                self.msg = "힘 전달 실험 준비 — 손가락 힘은 빼고 가만히"
        for u in us:
            u.qun = clamp(float(L.get("q_under", 0.0)) / Q_DEG, Q_UNDER_OLD, Q_UNDER_MAX)      # (12/21) 굽힘 0 아래로 허용하는 폭: 두 장갑 같은 값
            u.control_a(P, dt, u.vok)
            u.link_ok = u.q_ok
        kind = self.link_kind
        if kind:
            # 연결 수준은 손가락마다 따로.  스스로 움직이는 손 (비전으로 읽는 손) 은 굽힘을 0.5 초 넘게 못 읽으면 그 손가락의 연결 힘만 내린다.
            # 끌려가는 손 (환자) 은 엔코더로 읽으므로 내려가지 않는다: 치료사의 비전이 끊기면 마지막 목표를 그대로 두고 자세를 유지한다
            #   (환자 실험 기록: 비전이 끊길 때마다 짝의 연결이 통째로 내려갔다 올라와 — 한 번 실행에 1~5 번 — 힘이 끊겼다 다시 걸렸다)
            for u in us:
                u.bad_t = u.bad_t + dt if (not u.q_ok and not u.drv) else 0.0
                want = 1.0 if (self.link_want and u.bad_t < 0.5) else 0.0
                u.lv = min(want, u.lv + dt / 2.0) if want > u.lv else max(want, u.lv - dt / 0.5)
            if kind == "pair":
                for a, b in self.pairs:                       # a = 치료사, b = 환자.  두 쪽 모두 같은 식: 상대의 굽힘을 REF_TAU 로 고르고 REF_RATE 보다 빨리 움직이지 않게 한 값을 목표로
                    for u in (a, b):
                        stp = clamp((clamp(u.q, -(u.qun if u.qun > Q_UNDER_OLD else 0.0), 1.0) - u.qr) * min(1.0, dt / REF_TAU), -REF_RATE * dt, REF_RATE * dt) if u.q_ok else 0.0      # (12/21) 0 아래도 상대에게 전한다
                        u.qr += stp
                        u.qrd += min(1.0, dt / 0.1) * (stp / max(dt, 1e-4) - u.qrd)
                    a.link, b.link = (b.qr, b.qrd), (a.qr, a.qrd)
                    a.link_ok = b.link_ok = bool(a.q_ok and b.q_ok)
                    a.kb, b.kb = (L["K2"], L["B2"]), (L["K1"], L["B1"])
                    if b.lv >= 0.999 and a.q_ok and b.q_ok:   # 추종오차: 연결이 다 올라온 동안 두 손가락의 굽힘 차이
                        d = (a.q - b.q) * Q_DEG
                        ps = self.pst.setdefault(a.fid, dict(n=0, s=0.0, mx=0.0, t=0.0))
                        ps["n"] += 1
                        ps["s"] += d * d
                        ps["mx"] = max(ps["mx"], abs(d))
                        ps["t"] += dt
            else:                                             # 가상 상대: 화면에서 넣은 각도로 정해진 빠르기로 움직인다
                tgt = clamp(L["q_p"], 0.0, 1.0)
                for u in us:
                    if fx and u.key == fx["key"]:             # 힘 전달 실험: 상대 = 내 굽힘 + 정해진 차이 (손가락이 조금 밀려도 차이는 그대로)
                        dq, K, rate = self._fx_step(u, dt)
                        u.vq, u.vqd = u.q + dq, u.qd + rate
                        u.link, u.kb = (u.vq, u.vqd), (K, L["B1"])
                        continue
                    if u.vq != u.vq:
                        u.vq = clamp(u.q, 0.0, 1.0) if self.qp != self.qp else self.qp
                    stp = clamp(tgt - u.vq, -L["v_rate"] * dt, L["v_rate"] * dt)
                    u.vq, u.vqd = u.vq + stp, stp / max(dt, 1e-4)
                    u.link, u.kb = (u.vq, u.vqd), (L["K1"], L["B1"])
                self.qp = us[0].vq
            self.level = max(u.lv for u in us)
            if not self.link_want and self.level <= 0.0:
                self.link_kind = None
                for u in us:
                    u.link = None
            elif self.link_want and self.level >= 1.0 and self.msg.startswith("연결하는 중") and not fx:
                self.msg = "양방향 연결 중" if kind == "pair" else "가상 상대와 연결 중 — '상대 각도' 를 움직여 보세요"
            lost = [u.label for u in us if u.bad_t >= 0.5]
            rest = [u.label for u in us if u.drv and u.rest]
            if lost:
                self.msg = "굽힘을 못 읽는 손가락: " + ", ".join(lost)
            elif rest:
                self.msg = "3 초 넘게 당겨도 더 안 움직여 힘을 줄인 손가락: " + ", ".join(rest) + "  (상대가 그쪽으로 더 움직이면 다시 당깁니다)"
            elif self.msg.startswith("굽힘을 못 읽는") or self.msg.startswith("3 초 넘게 당겨도"):
                self.msg = "양방향 연결 중" if kind == "pair" else "가상 상대와 연결 중"
        else:
            self.level = 0.0
        for u in us:
            u.control_b(L, dt, u.lv if self.link_kind else 0.0)
        self._log_run(dt)

    def _log_run(self, dt):
        if not self.log_w:
            return
        L = self.L
        fx = self.fx
        row = [self.t, dt, self.ph, self.link_kind or "", self.qp, time.time(), self._tip[0], self._tip[1],
               fx["ph"] if fx else "", fx["rep"] + 1 if fx else "", fx["dq"] * Q_DEG if fx else NAN, fx["K"] if fx else NAN]
        for u in self.active:
            kb = u.kb or (L["K1"], L["B1"])
            w = u.wi                                          # 지금 감기는 쪽 줄
            rdn = {"vis": "VIS", "hold": "HOLD", "enc": "ENC"}.get(u.src, "")
            row += [u.dir or "", rdn, u.q, u.qd, u.qv, u.link[0] if u.link else NAN, u.lv,
                    u.fv, u.F_k, u.F_dz, u.cmd[0], u.cmd[1], u.f.flex.applied_N, u.f.ext.applied_N, u.f.flex.deg, u.f.ext.deg, u.tgt[0], u.tgt[1],
                    u.f.flex.vel, u.f.ext.vel, u.e[w], u.bias[0], u.bias[1], kb[0], kb[1], u.vis.deg, int(u.vok),
                    u.off[0], u.off[1], u.bw, int(u.settling), u.voff, u.fadd[0], u.fadd[1], u.e[0], u.e[1], u.w[1],
                    NAN if u.vsh is None else u.vsh, u.qL, u.qU, u.T_comp, u.relief, int(u.free[0]), int(u.free[1]), u.lx, int(u.drv)]
        if self.sim:
            for u in self.active:
                r = self.rig.rigs[(u.hand, u.fid)]
                row += [r.q, r.tension(0), r.tension(1)]
        self.write(row)

    # ═══════════════════════════════════════════════════ ⑦ 힘 전달 실험 (자유 움직임 + 가상 상대, 손끝은 로드셀에)
    def tip(self):
        """(손끝 힘 [N], 로드셀 값 [mV]).  로드셀이 없거나 값이 끊겼으면 nan."""
        lc = self.lc
        if lc is None:
            return NAN, NAN
        try:
            return lc.force(), lc.mv()
        except Exception:                                    # noqa: BLE001
            return NAN, NAN

    def start_fx(self, key, mode, par=None):
        """힘 전달 실험.  mode "dq" = K 고정, 굽힘각 차이를 0 → dq_deg 로 올렸다 내림  |  "K" = 굽힘각 차이 dq_deg 고정, K 를 0 → K_max 로 올렸다 내림.
        줄을 팽팽하게 → 자유 움직임 (t_lead 초: 손끝을 로드셀에 올려놓는 시간) → 연결 → [기준 1.5 초 → 올림 → 유지 → 내림 → 쉼] × reps → 자동으로 정지"""
        with self.rig.lock:
            if self.lc is None:
                self.msg = "로드셀이 연결되지 않았습니다 → 포트를 고르고 '연결' 을 먼저"
                return False
            p = dict(self.FXP)
            p.update(par or {})
            p.update(reps=int(clamp(p["reps"], 1, 30)), t_up=max(0.5, p["t_up"]), t_down=max(0.5, p["t_down"]), t_hold=max(0.5, p["t_hold"]), t_rest=max(1.0, p["t_rest"]),
                     t_lead=max(0.0, p["t_lead"]), dq_deg=clamp(p["dq_deg"], 0.0, Q_DEG), K=clamp(p["K"], 0.0, 60.0), K_max=clamp(p["K_max"], 0.0, 60.0))
            if not self.start_run([key], name=("force_dq_" if mode == "dq" else "force_K_") + key, keep_ref=True):
                return False
            self.fx = dict(key=key, mode=mode, p=p, ph="lead", t=0.0, rep=0, b=0.0, bs=[], bases=[], pts=[], acc=0.0, x=0.0, dq=0.0, K=0.0)
            self.fx_last = None
            self.save_params()
            if self.log_fp and self.log_path:
                self.lc.start_rec(self.log_path[:-4] + ".loadcell.csv")
            return True

    def _fx_step(self, u, dt):
        """실험의 한 주기 → (굽힘 차이, K, 굽힘 차이가 변하는 빠르기)"""
        fx = self.fx
        p, mode = fx["p"], fx["mode"]
        fx["t"] += dt
        t, ph, x, nxt = fx["t"], fx["ph"], 0.0, None
        tipN = self._tip[0]
        n = f"[{fx['rep'] + 1}/{p['reps']}] "
        if ph == "wait":
            if u.lv >= 1.0 and t >= 1.0:
                nxt = "base"
        elif ph == "base":                                    # 올리기 전 1.5 초의 손끝 힘 = 이번 반복의 기준 (0)
            if tipN == tipN:
                fx["bs"].append(tipN)
            if t >= 1.5:
                fx["b"] = statistics.median(fx["bs"]) if fx["bs"] else 0.0
                fx["bases"].append(fx["b"])
                fx["bs"] = []
                nxt = "up"
                self.msg = n + ("굽힘각 차이" if mode == "dq" else "K") + " 올리는 중 — 손가락 힘은 빼고 가만히"
        elif ph == "up":
            x = min(1.0, t / p["t_up"])
            if t >= p["t_up"]:
                nxt = "hold"
                self.msg = n + "유지"
        elif ph == "hold":
            x = 1.0
            if t >= p["t_hold"]:
                nxt = "down"
                self.msg = n + "내리는 중"
        elif ph == "down":
            x = max(0.0, 1.0 - t / p["t_down"])
            if t >= p["t_down"]:
                nxt = "rest"
                self.msg = n + "쉬는 중 — 손끝은 로드셀에 그대로"
        elif ph == "rest":
            if t >= p["t_rest"]:
                fx["rep"] += 1
                nxt = "done" if fx["rep"] >= p["reps"] else "base"
                if nxt == "done":
                    fx["rep"] = p["reps"] - 1
        dqm = p["dq_deg"] / Q_DEG
        dq, K = (x * dqm, p["K"]) if mode == "dq" else ((dqm if ph in ("up", "hold", "down") else 0.0), x * p["K_max"])
        rate = 0.0
        if mode == "dq":
            rate = dqm / p["t_up"] if ph == "up" else (-dqm / p["t_down"] if ph == "down" else 0.0)
        fx["x"], fx["dq"], fx["K"] = (dq * Q_DEG if mode == "dq" else K), dq, K
        fx["acc"] += dt
        if fx["acc"] >= 0.04 and ph in ("base", "up", "hold", "down", "rest"):       # 화면 · 요약용 (초당 25 개)
            fx["acc"] = 0.0
            fx["pts"].append((fx["rep"], ph, fx["x"], tipN - fx["b"], u.fv, u.q, self.clock, u.f.flex.applied_N))
        if nxt:
            fx.update(ph=nxt, t=0.0)
        return dq, K, rate

    def finish_fx(self, msg):
        """반복마다: 유지 구간의 손끝 힘, 힘이 전달되기 시작한 값, 기울기 → 반복 사이의 평균 ± 표준편차.  결과는 기록 옆의 .result.txt 에도 남긴다."""
        fx, self.fx = self.fx, None
        self.fx_last = fx
        self.units[fx["key"]].dir_lock = None
        if self.lc:
            self.lc.stop_rec()
        p, mode = fx["p"], fx["mode"]
        xu = "°" if mode == "dq" else ""
        xn = "굽힘각 차이" if mode == "dq" else "K"
        rows = []
        for r in range(p["reps"]):
            up = [(q[2], q[3]) for q in fx["pts"] if q[0] == r and q[1] == "up" and q[3] == q[3]]
            hold = [q for q in fx["pts"] if q[0] == r and q[1] == "hold" and q[3] == q[3]]
            rest = [q[3] for q in fx["pts"] if q[0] == r and q[1] == "rest" and q[3] == q[3]]
            if len(hold) < 5 or len(up) < 5:
                continue
            on = NAN
            for i in range(len(up) - 2):
                if all(up[j][1] > FX_ON for j in (i, i + 1, i + 2)):
                    on = up[i][0]
                    break
            ab = [(a, b) for a, b in up if b > FX_ON]
            sl = NAN
            if len(ab) >= 5:
                mx_, my_ = sum(a for a, _ in ab) / len(ab), sum(b for _, b in ab) / len(ab)
                sxx = sum((a - mx_) ** 2 for a, _ in ab)
                if sxx > 1e-9:
                    sl = sum((a - mx_) * (b - my_) for a, b in ab) / sxx
            rows.append(dict(rep=r + 1, base=fx["bases"][r] if r < len(fx["bases"]) else NAN, peak=sum(q[3] for q in hold) / len(hold),
                             cmd=sum(q[4] for q in hold) / len(hold), motor=sum(q[7] for q in hold) / len(hold), q=sum(q[5] for q in hold) / len(hold) * Q_DEG,
                             on=on, slope=sl, resid=(sum(rest[-25:]) / len(rest[-25:])) if rest else NAN))

        def ms(key):
            v = [r[key] for r in rows if r[key] == r[key]]
            if not v:
                return "—"
            return f"{sum(v) / len(v):.2f} ± {statistics.pstdev(v):.2f}" + (f"  ({len(v)}/{len(rows)} 번)" if len(v) < len(rows) else "")
        head = (f"힘 전달 실험 — {self.units[fx['key']].label},  " + (f"K = {p['K']:g} 고정, 굽힘각 차이 0 → {p['dq_deg']:g}°" if mode == "dq"
                                                              else f"굽힘각 차이 {p['dq_deg']:g}° 고정, K 0 → {p['K_max']:g}")
                + f",  올림 {p['t_up']:g} s · 유지 {p['t_hold']:g} s · 내림 {p['t_down']:g} s" + ("   ※ 가상 로드셀 (가짜 값)" if getattr(self.lc, "fake", False) else ""))
        out = [head, f"끝난 반복 {len(rows)}/{p['reps']}   (손끝 힘은 반복마다 올리기 직전 1.5 초를 0 으로 본 값)"]
        if rows:
            out.append("반복  굽힘각   손끝 힘(유지)  양방향 지령  FLEX 모터   힘이 전달되기 시작한 " + xn + "   기울기 [N/" + (xu or "K") + "]   내린 뒤 남은 힘")
            for r in rows:
                out.append(f"{r['rep']:3d}  {r['q']:5.0f}°  {r['peak']:8.2f} N  {r['cmd']:8.2f} N  {r['motor']:7.2f} N   "
                           + (f"{r['on']:10.1f}{xu}" if r["on"] == r["on"] else "         —") + "               "
                           + (f"{r['slope']:8.3f}" if r["slope"] == r["slope"] else "       —") + f"          {r['resid']:6.2f} N")
            out.append(f"평균 ± 표준편차:  손끝 힘(유지) {ms('peak')} N,   전달 시작 {ms('on')}{xu},   기울기 {ms('slope')} N/{xu or 'K'},   내린 뒤 남은 힘 {ms('resid')} N")
            out.append(f"(전달 시작 = 손끝 힘이 {FX_ON:g} N 을 넘은 첫 값.  기울기 = 그 뒤 올리는 구간의 직선 기울기)")
        else:
            out.append("끝까지 간 반복이 없습니다.")
        self.report = "\n".join(out)
        fx["rows"] = rows
        if self.log_path and self.log_fp:
            try:
                with open(self.log_path[:-4] + ".result.txt", "w", encoding="utf-8") as fp:
                    fp.write(self.report + "\n")
            except OSError:
                pass
        return f"{msg} 끝 — {len(rows)}/{p['reps']} 번" + (f",  손끝 힘(유지) {ms('peak')} N" if rows else "")

    # ═══════════════════════════════════════════════════ ⑥ 움직임 전달 실험 (모터가 엔코더를 정해진 만큼 → 굽힘각)
    def start_mx(self, key, par=None):
        """손은 힘을 뺀다. 줄을 팽팽하게 한 자리에서 FLEX 스풀을 step_deg 씩 steps 번 감아 올렸다가 같은 단계로 되돌린다 (되돌릴 때는 EXT 가 당긴다).
        단계마다 t_hold 초 멈추고 그 뒷부분의 굽힘각 (비전, 지도로 읽은 값) 을 적는다.  reps 번 반복 → 같은 엔코더 값에서 굽힘각이 얼마나 같은지"""
        with self.rig.lock:
            us, why = self._ready([key], need_ref=True)
            if not us:
                self.msg = why
                return False
            u = us[0]
            p = dict(self.MXP)
            p.update(par or {})
            p.update(steps=int(clamp(p["steps"], 1, 12)), reps=int(clamp(p["reps"], 1, 30)), rate=clamp(p["rate"], 10.0, 600.0), f_lim=clamp(p["f_lim"], 0.5, 8.0),
                     t_hold=max(0.5, p["t_hold"]), t_rest=max(0.5, p["t_rest"]))
            span = u.m["flex_F"][-1] - u.m["flex_F"][0]
            if p["step_deg"] < 5.0 or p["step_deg"] * p["steps"] > span:
                self.msg = (f"감는 양을 확인하세요: {p['step_deg']:g}° × {p['steps']} 단계 = {p['step_deg'] * p['steps']:.0f}°,  이 손가락의 FLEX 지도 폭은 {span:.0f}° "
                            f"→ 그 안에서 (한 단계 5° 이상)")
                return False
            n = p["steps"]
            seq = [("hold", 0, "up")] + [it for k in range(1, n + 1) for it in (("move", k, "up"), ("hold", k, "up"))]
            seq += [it for k in range(n - 1, -1, -1) for it in (("move", k, "down"), ("hold", k, "down"))] + [("rest", 0, "down")]
            self.mx = dict(u=u, p=p, ph="tight", t=0.0, rep=0, i=0, seq=seq, F0=0.0, E0=0.0, tF=0.0, tE=0.0, I=[0.0, 0.0], cmd=[0.0, 0.0], Eup={}, acc=[], q=0.0,
                           pts=collections.deque(maxlen=9000), ptt=0.0, holds=[], sat=False, t_arr=None,
                           ratio=abs((u.m["flex_E"][-1] - u.m["flex_E"][0]) / span) if span > 1.0 else 1.0)
            self.mx_last = None
            self.active = [u]
            self.set_human(u.key, lambda t: None)
            self.report = ""
            self.open_log("motion_" + key, ["t", "unix_time", "phase", "rep", "level", "dir", "target_flex", "target_ext", "flex_deg", "ext_deg", "flex_cmd", "ext_cmd",
                                            "flex_N", "ext_N", "flex_vel", "ext_vel", "q", "vision_deg", "vision_ok"])
            self.mode, self.t = "mx", 0.0
            self.msg = "줄을 팽팽하게 하는 중 — 손가락 힘을 빼고 가만히"
            return True

    def step_mx(self, dt):
        x = self.mx
        u, p, P = x["u"], x["p"], self.P
        F, E = u.f.flex, u.f.ext
        x["t"] += dt
        th = clamp(p.get("t_idle", 0.0), 0.0, 1.0)            # 당기지 않는 줄에 거는 힘 (기본 0 N: 실제 장갑에서 힘이 걸린 줄은 풀리지 않았다)
        kind, k, dirn = ("tight", 0, "up") if x["ph"] == "tight" else x["seq"][x["i"]]
        want = [0.0, 0.0]
        if x["ph"] == "tight":
            tw = clamp(ref_of(u.m)[0], 0.3, 3.0)
            want = [min(tw, tw * x["t"] / 0.8)] * 2
            if (x["t"] > 1.2 and abs(F.vel) < 20.0 and abs(E.vel) < 20.0) or x["t"] > 3.0:
                x.update(F0=F.deg, E0=E.deg, tF=F.deg, tE=E.deg, ph="go", t=0.0, i=0, rep=0, Eup={0: E.deg}, I=[0.0, 0.0])
        else:
            flex = dirn == "up" and k > 0                     # FLEX 가 끄는 구간 (굽히는 쪽). 아니면 EXT 가 끄는 구간 (펴는 쪽 · 편 자세에서 기다림)
            goalF = x["F0"] + k * p["step_deg"]
            goalE = x["Eup"].get(k, x["E0"])
            x["tF"] += clamp(goalF - x["tF"], -p["rate"] * dt, p["rate"] * dt)
            x["tE"] = E.deg if flex else x["tE"] + clamp(goalE - x["tE"], -p["rate"] * x["ratio"] * dt, p["rate"] * x["ratio"] * dt)
            j, m, tgt = (0, F, x["tF"]) if flex else (1, E, x["tE"])
            e = tgt - m.deg
            v = P["kp"] * e + x["I"][j] - P["kd"] * m.vel   # 끄는 줄: 목표 엔코더로 (PID, 힘 상한 f_lim)
            lo = -MX_PAY if flex else 0.0
            if lo < v < p["f_lim"] or (v >= p["f_lim"] and e < 0) or (v <= lo and e > 0):
                x["I"][j] = clamp(x["I"][j] + P["ki"] * e * dt, -p["f_lim"], p["f_lim"])
            want[j] = clamp(P["kp"] * e + x["I"][j] - P["kd"] * m.vel, lo, p["f_lim"])
            x["I"][1 - j] = 0.0
            # 끌려가는 줄: 걸어 두는 힘만.  펴는 구간의 FLEX 는 목표보다 덜 풀렸으면 풀어 준다
            want[1 - j] = th if flex else clamp(th + P["kp"] * (x["tF"] - F.deg), -MX_PAY, th)
            if want[j] >= p["f_lim"] - 0.05:
                x["sat"] = True
            # 굽힘 읽기: 끌려 나가는 줄로 (굽히는 구간은 EXT 를 굽힘 지도에, 펴는 구간은 FLEX 를 폄 지도에)
            if flex and u.m["ok"][1]:
                x["q"] = map_inv(u.m["flex_E"], E.deg, x["q"])
            elif not flex and u.m["ok"][0]:
                x["q"] = map_inv(u.m["ext_F"], F.deg, x["q"])
            n = f"[{x['rep'] + 1}/{p['reps']}] "
            if kind == "move":
                done = abs(goalF - x["tF"]) < 0.5 and (flex or abs(goalE - x["tE"]) < 0.5)
                if done and x["t_arr"] is None:
                    x["t_arr"] = x["t"]
                self.msg = n + ("굽히는 쪽" if dirn == "up" else "되돌아오는 쪽") + f" {k}/{p['steps']} 단계로 이동 — 손가락 힘은 빼고 가만히"
                if done and (abs(e) < 8.0 or x["t"] - x["t_arr"] > 2.5):      # 도착 (힘 상한에 걸려 못 가면 2.5 초 뒤 그대로 다음으로)
                    x.update(i=x["i"] + 1, t=0.0, t_arr=None, acc=[], sat=False)
            elif kind == "hold":
                self.msg = n + ("굽히는 쪽" if dirn == "up" else "되돌아오는 쪽") + f" {k}/{p['steps']} 단계 유지"
                if x["t"] >= 0.5 * p["t_hold"]:              # 뒷부분 절반을 모은다
                    x["acc"].append((F.deg - x["F0"], E.deg - x["E0"], u.vis.deg if u.vok else NAN, x["q"], F.applied_N, E.applied_N))
                if x["t"] >= p["t_hold"]:
                    a = x["acc"]
                    if a:
                        vs = [r[2] for r in a if r[2] == r[2]]
                        mean = lambda c: sum(r[c] for r in a) / len(a)       # noqa: E731
                        x["holds"].append(dict(rep=x["rep"] + 1, level=k, dir=dirn, flex=mean(0), ext=mean(1), vis=(sum(vs) / len(vs)) if len(vs) >= 3 else NAN,
                                               q=mean(3) * Q_DEG, flex_N=mean(4), ext_N=mean(5),
                                               sat=(abs(x["F0"] + mean(0) - goalF) if flex else abs(x["E0"] + mean(1) - goalE)) > 10.0))   # 목표 엔코더에 10° 넘게 못 미침
                        if dirn == "up":
                            x["Eup"][k] = x["E0"] + mean(1)
                    x.update(i=x["i"] + 1, t=0.0, acc=[], sat=False)
            else:                                             # rest
                self.msg = n + "쉬는 중"
                if x["t"] >= p["t_rest"]:
                    x["rep"] += 1
                    x.update(i=0, t=0.0)
                    if x["rep"] >= p["reps"]:
                        x["rep"] = p["reps"] - 1
                        self.stop("움직임 전달 실험")
                        return
        for i, m in enumerate((F, E)):
            c = want[i]
            if c > 0.0 and m.vel > 0.0:
                c *= max(0.0, 1.0 - m.vel / g2.V_TAKE0)
            o = x["cmd"][i]
            x["cmd"][i] = min(c, o + SLEW_UP * dt) if c > o else max(c, o - SLEW_DOWN * dt)
            m.target_N = x["cmd"][i]
        u.tot = list(x["cmd"])
        vis = u.vis.deg if u.vok else NAN
        self.write([self.t, time.time(), kind, x["rep"] + 1, k, dirn, x["tF"], x["tE"], F.deg, E.deg, x["cmd"][0], x["cmd"][1], F.applied_N, E.applied_N, F.vel, E.vel,
                    x["q"], u.vis.deg, int(u.vok)])
        if x["ph"] != "tight" and self.clock - x["ptt"] >= 0.04:
            x["ptt"] = self.clock
            x["pts"].append((self.clock, x["rep"], dirn, k, kind, F.deg - x["F0"], x["tF"] - x["F0"], vis, x["q"] * Q_DEG))

    def finish_mx(self, msg):
        """단계마다 (굽히는 쪽 / 펴는 쪽 따로) 반복 사이의 굽힘각 평균 ± 표준편차.  결과는 기록 옆의 .result.txt, 단계별 값은 .holds.csv"""
        x, self.mx = self.mx, None
        self.mx_last = x
        u, p, H = x["u"], x["p"], x["holds"]
        out = [f"움직임 전달 실험 — {u.label},  FLEX 엔코더 {p['step_deg']:g}° × {p['steps']} 단계,  {p['rate']:g}°/s,  유지 {p['t_hold']:g} s,  힘 상한 {p['f_lim']:g} N",
               f"끝난 반복 {max((h['rep'] for h in H if h['dir'] == 'down' and h['level'] == 0), default=0)}/{p['reps']}",
               "(엔코더 값 = 줄을 팽팽하게 한 자리에서부터.  ※ = 힘 상한에 걸려 목표 엔코더에 10° 넘게 못 미침)",
               "(되돌아올 때는 EXT 가 굽힐 때의 자리로 당기고 FLEX 는 풀어 주므로 FLEX 값이 굽힐 때와 다르다)",
               "방향          단계   FLEX 엔코더  EXT 엔코더    굽힘각 (비전) 평균 ± 표준편차 [범위]      굽힘 (지도로 읽음) 평균 ± 표준편차   반복 수"]
        sds, sdq = [], []

        def stat(v):
            v = [a for a in v if a == a]
            return (sum(v) / len(v), statistics.pstdev(v), min(v), max(v), len(v)) if v else None
        for dirn, nm in (("up", "굽힐 때      "), ("down", "되돌아올 때  ")):
            for k in (range(0, p["steps"] + 1) if dirn == "up" else range(p["steps"] - 1, -1, -1)):
                g = [h for h in H if h["dir"] == dirn and h["level"] == k]
                if not g:
                    continue
                sv, sq = stat([h["vis"] for h in g]), stat([h["q"] for h in g])
                if sv and sv[4] >= 2:
                    sds.append(sv[1])
                if sq and sq[4] >= 2:
                    sdq.append(sq[1])
                out.append(f"{nm}  {k:3d} {'※' if any(h['sat'] for h in g) else '  '} {sum(h['flex'] for h in g) / len(g):8.0f}°  {sum(h['ext'] for h in g) / len(g):8.0f}°     "
                           + (f"{sv[0]:6.1f} ± {sv[1]:4.1f}°  [{sv[2]:.0f} ~ {sv[3]:.0f}]  ({sv[4]}번)" if sv else "비전 값 없음                 ").ljust(40)
                           + (f"{sq[0]:6.1f} ± {sq[1]:4.1f}°" if sq else "—").ljust(24) + f"{len(g)}")
        if sds:
            out.append(f"반복성 (같은 엔코더 값에서 비전 굽힘각의 표준편차):  평균 {sum(sds) / len(sds):.1f}°,  가장 클 때 {max(sds):.1f}°")
        if sdq:
            out.append(f"반복성 (지도로 읽은 굽힘의 표준편차):  평균 {sum(sdq) / len(sdq):.1f}°,  가장 클 때 {max(sdq):.1f}°")
        self.report = "\n".join(out)
        if self.log_path and self.log_fp:
            try:
                with open(self.log_path[:-4] + ".result.txt", "w", encoding="utf-8") as fp:
                    fp.write(self.report + "\n")
                with open(self.log_path[:-4] + ".holds.csv", "w", encoding="utf-8-sig", newline="") as fp:
                    fp.write("rep,level,dir,flex_deg,ext_deg,vision_deg,q_deg,flex_N,ext_N,force_limit_hit\n")
                    for h in H:
                        fp.write(f"{h['rep']},{h['level']},{h['dir']},{h['flex']:.1f},{h['ext']:.1f},{h['vis']:.2f},{h['q']:.2f},{h['flex_N']:.3f},{h['ext_N']:.3f},{int(h['sat'])}\n")
            except OSError:
                pass
        return f"{msg} 끝" + (f" — 같은 엔코더 값에서 굽힘각 표준편차 평균 {sum(sds) / len(sds):.1f}° (비전)" if sds else "")

    # ═══════════════════════════════════════════════════ 제어 루프
    def step(self, dt, now):
        self._dt = dt
        self.t += dt
        self.clock += dt
        for u in self.units.values():
            u.vok = u.vis.update()
            u.f.flex.target_N = u.f.ext.target_N = 0.0
        mode = self.mode
        if mode == "mtest":
            self.step_mtest(dt)
        elif mode == "cal":
            self.step_cal(dt)
        elif mode == "zero":
            self.step_zero(dt)
        elif mode == "run":
            self.step_run(dt)
        elif mode == "mx":
            self.step_mx(dt)
        elif mode == "release":
            left = False
            for it in self.rel:
                it[1] -= math.copysign(min(abs(it[1]), c16.REL_RATE * dt), it[1])
                it[0].target_N = it[1]
                left = left or abs(it[1]) > 1e-6
            if not left:
                self.mode, self.msg, self.rel = "idle", self.rel_msg, []
        if self.clock - self._hist_t >= 0.04:                 # 화면 그래프용 (초당 25 개)
            self._hist_t = self.clock
            run = self.mode == "run" and self.ph == "go"
            for u in self.units.values():
                on = run and u in self.active
                u.h20.append((self.clock, u.vis.deg if u.vok else NAN, u.q if on else NAN, u.link[0] if (on and u.link) else NAN,
                              u.fv if on else 0.0, u.F_k if on else 0.0, u.F_dz if on else 0.0, u.cmd[0] if on else 0.0, u.cmd[1] if on else 0.0,
                              u.f.flex.applied_N, u.f.ext.applied_N, u.f.flex.deg, u.f.ext.deg, u.qv if on else NAN, u.dir if on else None))
        return True
