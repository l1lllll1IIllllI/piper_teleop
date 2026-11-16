"""다리 꽂기 평가 — 합성 조작자 × 깔때기 필터 × 치수·서보 가정 (exp007, 2026-11-14, 사용자 결정 '치수 없이 진행').
val seed (810000–) 만 씀 — 탐색용이며 test seed 는 쓰지 않는다. 실물 치수·서보 값이 없어 '가정의 범위' 로 돌린다 (GEOMS, --wrist, --grasp).

    python eval_insert_funnel.py --set main --n 30 --workers 20 --out results/exp007/insert_funnel_val_main_v1.json
    python eval_insert_funnel.py --set geom --n 30 --workers 20 --out results/exp007/insert_funnel_val_geom_v1.json

초기조건: 상판 흔들림·잡는 높이 흔들림·다리 방향 = gen_statgen_demos.env_params(seed) (조이기 평가와 같음),
          꽂기 시작점 = 구멍 축에서 옆으로 10–40 mm (방향 무작위) · 입구 위 30–50 mm (공개 G1 꽂기 접근의 거친 범위, g1_insert_approach_v1.json).
조작자 (casil.teleop_sim.insert_task.VisualOperator, 사람 데이터 아님): careful = 옆으로 맞춘 만큼만 내려감, trust = 곧게 내려감 (깔때기에 맡김).
조준 오차 e: 조작자가 구멍이라고 믿는 점의 옆 오차 (방향은 seed 별 무작위). 축 오차 eps: 깔때기 중심의 오차 (방향 무작위).
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

VAL0 = 810000
GRIP = dict(gripper_force=25.0, gripper_kp=1250.0)                 # 규약 v3 와 같은 그리퍼 값
# 치수 가정 (전부 ⚠️ — 실측 아님). stud16 = 지금까지의 시뮬 임시값. plug40 = 공개 영상 프레임에서 거칠게 잰 나사부 지름 ≈ 40 mm (± 8 mm)
GEOMS = {
    "stud16": dict(),
    "plug40": dict(stud_r=0.020, leg_r=0.0225),
    "plug40_loose": dict(stud_r=0.020, leg_r=0.0225, clearance=0.001, hole_chamfer=0.003),
    "plug40_tight": dict(stud_r=0.020, leg_r=0.0225, clearance=0.00025, hole_chamfer=0.0005),
    # 설명서 기반 (manual_dims_v1.json, 2026-11-14): 나사부 지름 52 mm (범위 48–56) · 잡는 높이의 다리 지름 38 mm · 구멍 중심 모서리에서 32 mm (범위 27–35) ·
    # 상판 1.0 kg · 다리 0.14 kg (포장 무게 1.62 kg 이 위쪽 한계, 나눈 비는 가정). 틈·모따기는 설명서에 없어 세 수준 (받는 폭 2 / 4 / 0.75 mm).
    # 상판 두께는 25 mm 그대로 (설명서의 보스 높이 42 mm 는 넣지 않음 — 왼손 누르는 높이 등 장면 상수가 두께에 묶여 있음)
    "manual52": dict(stud_r=0.026, leg_r=0.019, hole_inset=0.032, top_mass=1.0, leg_mass=0.14),
    "manual52_loose": dict(stud_r=0.026, leg_r=0.019, hole_inset=0.032, top_mass=1.0, leg_mass=0.14, clearance=0.001, hole_chamfer=0.003),
    "manual52_tight": dict(stud_r=0.026, leg_r=0.019, hole_inset=0.032, top_mass=1.0, leg_mass=0.14, clearance=0.00025, hole_chamfer=0.0005),
}
# cart_slide: v1 결과 (insert_funnel_val_main_v1.json) 는 이 선택지가 생기기 전 = False 와 같은 동작. v2 부터 True (funnel_filter.py __call__ 설명)
FUNNEL = dict(rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0, wrist_w=4.0, step_frac=0.2, e_deg=12.0, gamma=0.2, cart_slide=True)
# 손목 카메라 기본값 (가정): 잡음 0.5 mm · 치우침 0 · 2 프레임 (66 ms) 늦음 · 입구 위 5 mm 아래는 가림 · 수평 두 축 (카메라 2 대).
# 추정기: 실제 관절각 기준 (ref='meas'), 시정수 0.3 s, 깔때기 되돌림 0.02 /주기 — val 앞 12 seed 탐색에서 고름 (명령 관절각 기준 'cmd' 는 서보 지연이
# 보정에 섞여 손 안 미끄러짐이 커지고 성공이 줄었음: 이상적 카메라에서 6–7 / 12 대 10–12 / 12)
CAM = dict(sigma_mm=0.5, bias_mm=0.0, delay=2, occl_mm=5.0, axes="both", ref="meas", tau=0.3)
CAM_RECOVER = 0.02
# 엔코더 기준 서보 보정 기본값: joint6 (시뮬 서보에 적분이 없는 관절) 만 · 비례 4 + 적분 5 /s · 한도 4°.
# 고른 근거: 빈 손 계단·경사 응답 (적분만 쓰면 0.4° 지나치며 출렁임, 비례 4 + 적분 5 는 뒤처짐 0 · 지나침 0.05°) 과 val 앞 12 seed 꽂기
# (joint6 만 보정한 설정은 전부 12/12 — 이 12 seed 로는 설정끼리 우열이 안 갈림). 시뮬 서보에 이미 적분이 있는 joint4·5 에 적분 보정을 넣으면 0/12.
COMP = dict(joints=(5,), kp=4.0, ki=5.0, lim_deg=4.0)
COMP_WRIST_P = dict(joints=(3, 4, 5), kp=4.0, ki=0.0, lim_deg=4.0)      # 손목 세 관절에 비례 항만 (탐색: 명령–실제 다리 끝 차이가 가장 작았음)
# 가상 카메라 손 추적 기본값 (가정): 손–카메라 0.75 m · 손바닥 영역 평균 깊이 (원본 기본 'region') · 깊이 잡음 픽셀별 1.75 mm + 프레임 공통 1 mm (1 m 기준, 거리 제곱)
VCAM = dict(dist=0.75, palm_method="region", cam=dict(depth_noise_at_1m=0.00175, depth_common_at_1m=0.001))
METHODS = {   # 이름: (필터 켬?, 조작자 approach)
    "none_careful": (False, 4.0),
    "funnel_careful": (True, 4.0),
    "funnel_trust": (True, 0.0),
    "none_trust": (False, 0.0),
}


def conditions(which):
    C = []
    if which == "main":
        for wrist in (None, 0.03):
            for g in (0.155, 0.075):
                for m in ("none_careful", "funnel_careful", "funnel_trust"):
                    for e in (0, 1, 2, 3, 4, 6, 8, 12):
                        C.append(dict(geom="stud16", wrist=wrist, grasp=g, method=m, e_mm=e, eps_mm=0))
    elif which == "geom":
        for geom in ("plug40", "plug40_loose", "plug40_tight"):
            for wrist in (None, 0.03):
                for m in ("none_careful", "funnel_trust"):
                    for e in (0, 2, 4, 8):
                        C.append(dict(geom=geom, wrist=wrist, grasp=0.155, method=m, e_mm=e, eps_mm=0))
    elif which == "eps":
        for wrist in (None, 0.03):
            for g in (0.155, 0.075):
                for eps in (1, 2, 3):
                    C.append(dict(geom="stud16", wrist=wrist, grasp=g, method="funnel_trust", e_mm=4, eps_mm=eps))
    elif which == "rb":       # 관 반경 r_b 민감도 (기본 1.0 mm 는 main·geom 에 있음): 입구가 받아 주는 폭 0.75 mm (plug40_tight) · 2 mm (stud16)
        for geom in ("plug40_tight", "stud16"):
            for wrist in (None, 0.03):
                for rb in (0.3, 0.5):
                    for e in (0, 4, 8):
                        C.append(dict(geom=geom, wrist=wrist, grasp=0.155, method="funnel_trust", e_mm=e, eps_mm=0, rb_mm=rb))
    elif which == "cam":      # 손목 카메라 흉내 (insert_task.WristCamera) 로 깔때기 중심 보정 — 2026-11-14. 기본: 조준 오차 4 mm · 처음 아는 구멍 위치 오차 3 mm
        def cam(e=4, eps=3, **kw):
            return dict(e_mm=e, eps_mm=eps, cam=dict(CAM, **kw), fun=dict(recover=CAM_RECOVER))
        for wrist in (None, 0.03):
            V = [dict(e_mm=4, eps_mm=0), dict(e_mm=4, eps_mm=3)]                                          # 카메라 없음: 구멍 위치를 정확히 앎 / 3 mm 틀림
            V += [cam(bias_mm=b) for b in (0.0, 0.5, 1.0, 2.0)]                                           # 치우침 (눈금·보정 오차)
            V += [cam(sigma_mm=s) for s in (0.0, 1.0, 2.0)]                                               # 프레임 잡음
            V += [cam(axes="tangential"), cam(axes="tangential", bias_mm=1.0)]                            # 오른 손목 1 대 (한 축만)
            V += [cam(occl_mm=-100.0), cam(occl_mm=15.0)]                                                 # 가림 없음 / 입구 위 15 mm 부터 가림
            V += [cam(sigma_mm=0.0, delay=0, occl_mm=-100.0)]                                             # 이상적인 카메라
            V += [cam(e=0), cam(e=8), cam(eps=6)]                                                         # 조준 오차·처음 구멍 오차를 바꿈
            for v in V:
                C.append(dict(geom="stud16", wrist=wrist, grasp=0.155, method="funnel_trust", **v))
    elif which == "comp":     # 엔코더 기준 서보 보정 (casil.teleop_sim.servo_comp) — 2026-11-14. 기본 = COMP
        def add(wrist, method="funnel_trust", e=4, eps=0, geom="stud16", grasp=0.155, comp=None, **kw):
            C.append(dict(geom=geom, wrist=wrist, grasp=grasp, method=method, e_mm=e, eps_mm=eps, **({} if comp is None else {"comp": comp}), **kw))
        cam = dict(fun=dict(recover=CAM_RECOVER))
        for wrist in (None, 0.03):
            for comp in (None, COMP):
                for e in (0, 2, 4, 6, 8, 12):                                                       # 깔때기 + 곧게 내려감: 조준 오차별
                    add(wrist, e=e, comp=comp)
                for e in (0, 2, 4):                                                                 # 필터 없이 맞추고 내려감
                    add(wrist, method="none_careful", e=e, comp=comp)
                add(wrist, grasp=0.075, comp=comp)                                                  # 낮게 잡음
                add(wrist, eps=3, comp=comp)                                                        # 구멍 위치 3 mm 틀림 · 카메라 없음
                add(wrist, eps=3, comp=comp, cam=dict(CAM), **cam)                                  # + 손목 카메라 2 대
                add(wrist, eps=3, comp=comp, cam=dict(CAM, bias_mm=1.0), **cam)                     #   치우침 1 mm
                add(wrist, eps=3, comp=comp, cam=dict(CAM, axes="tangential"), **cam)               #   오른 손목 1 대
            for e in (0, 2, 4, 6, 8, 12):                                                           # 손목 세 관절에 비례 항만
                add(wrist, e=e, comp=COMP_WRIST_P)
            for kw in (dict(kp=0.0, ki=10.0), dict(ki=0.0), dict(kp=8.0, ki=10.0), dict(delay=2), dict(delay=5), dict(noise_deg=0.05), dict(lim_deg=2.0)):
                add(wrist, comp=dict(COMP, **kw))                                                   # 보정 값의 민감도 (e 4): 적분만 / 비례만 / 센 값 / 읽기 지연·잡음 / 한도
        for geom in ("plug40", "plug40_tight"):                                                     # 나사부 40 mm 가정 (틈+모따기 2 mm / 0.75 mm)
            for wrist in (None, 0.03):
                for comp in (None, COMP):
                    for e in (0, 4):
                        add(wrist, e=e, geom=geom, comp=comp)
    elif which == "manual":   # 설명서 기반 치수 (GEOMS manual52*) — 2026-11-14 사용자 결정 '매뉴얼만 보고'. 틈·모따기 세 수준 × 손목 보정 × 조준 오차
        for geom in ("manual52", "manual52_loose", "manual52_tight"):
            for wrist in (None, 0.03):
                for comp in (None, COMP, COMP_WRIST_P):
                    for e in (0, 4, 8):
                        C.append(dict(geom=geom, wrist=wrist, grasp=0.155, method="funnel_trust", e_mm=e, eps_mm=0, **({} if comp is None else {"comp": comp})))
    elif which == "vcam":     # 가상 카메라 손 추적 (casil.teleop_sim.virtual_realsense) 으로 teleop 입력을 만든 꽂기 — 2026-11-14 사용자 결정 'MuJoCo 안에 가상 카메라'
        def add(wrist, e=4, comp=None, vcam=None):
            C.append(dict(geom="stud16", wrist=wrist, grasp=0.155, method="funnel_trust", e_mm=e, eps_mm=0, **({} if comp is None else {"comp": comp}),
                          **({} if vcam is None else {"vcam": vcam})))
        for wrist in (None, 0.03):
            for comp in (None, COMP):
                add(wrist, comp=comp)                                         # 기준: 손 변위를 그대로 넘김 (추적 오차 없음)
                add(wrist, comp=comp, vcam=dict(VCAM))                        # 가상 카메라 기본 (거리 0.75 m · 깊이 잡음)
            add(wrist, comp=COMP, vcam=dict(VCAM, cam=dict()))                # 깊이 잡음 없음
            add(wrist, comp=COMP, vcam=dict(VCAM, dist=1.0))                  # 거리 1.0 m (손 모형 인식이 자주 끊기는 조건)
            add(wrist, comp=COMP, vcam=dict(VCAM, pose_wrist=None))           # Pose 가 사람을 못 찾음 → 원본이 좌우 판정 라벨로 손을 짝지음 (v1 은 전부 이 경로였음)
            for e in (0, 8):
                add(wrist, e=e, comp=COMP, vcam=dict(VCAM))
    elif which in ("budget", "budget_cal"):
        # 오차 예산 평가 (2026-11-15, 사용자 결정 '축소 깔때기와 예측 경계 그림부터'). 받는 폭 w = 틈 + 모따기 가 다른 설명서 치수 세 가지
        # (manual52_tight 0.75 · manual52 2.0 · manual52_loose 4.0 mm) × 서보 오차를 바꾸는 손목 보정 세 가지 × 일부러 넣은 구멍 위치 오차 δ (= eps_mm).
        # budget_cal: 예측에 쓸 '추종 오차' 분포를 따로 잴 보정용 — 평가 seed 와 겹치지 않게 --seed0 810030 --split calib 로 돌리고 δ = 0, 받는 폭 4 mm 만.
        geoms = ("manual52_loose",) if which == "budget_cal" else ("manual52_tight", "manual52", "manual52_loose")
        for geom in geoms:
            for comp in (None, COMP, COMP_WRIST_P):
                for d in ((0,) if which == "budget_cal" else (0, 1, 2, 3, 4)):
                    C.append(dict(geom=geom, wrist=None, grasp=0.155, method="funnel_trust", e_mm=4, eps_mm=d, **({} if comp is None else {"comp": comp})))
    elif which in ("budget_cert", "budget_cert2"):
        # 설계식 (축소 깔때기, funnel_filter eps_mm): 원래 깔때기 관 반경 r_b = 받는 폭 w, ε = 추종 오차 상한 + 알고 있는 구멍 오차 상한 δ → 명령 관 반경 w − ε.
        # budget_cert (v1): ε 상한 = 보정 seed (insert_budget_calib_v1.json) 에서 다리 끝이 입구 면에 닿는 '한 순간' 의 3 차원 |실제 − 명령| 상위 5 % (mm, 올림):
        #   보정 없음 3.2 · joint6 1.9 · 손목 세 관절 1.2 → 입구 위 4 mm 구간에서 실제 끝점이 F 밖으로 나간 에피소드 16/270 (명제의 가정 ‖실제 − 명령‖ ≤ ε 가 구간 전체에서 안 맞음).
        # budget_cert2 (v2): ε 상한 = insert_budget_calib_v2.json 의 '입구 위 0–4 mm 구간 최대' 3 차원 차이 상위 5 % (올림): 보정 없음 6.1 · joint6 4.1 · 손목 세 관절 1.5.
        # w − ε < 0.1 mm 인 조합은 '보장 불가' 로 돌리지 않음 (설계식이 거르는 조합).
        EPS_HAT = ((None, 3.2), (COMP, 1.9), (COMP_WRIST_P, 1.2)) if which == "budget_cert" else ((None, 6.1), (COMP, 4.1), (COMP_WRIST_P, 1.5))
        for geom, w in (("manual52_tight", 0.75), ("manual52", 2.0), ("manual52_loose", 4.0)):
            for comp, eh in EPS_HAT:
                for d in (0, 1, 2, 3, 4):
                    if w - (eh + d) < 0.1 - 1e-9:
                        continue
                    C.append(dict(geom=geom, wrist=None, grasp=0.155, method="funnel_trust", e_mm=4, eps_mm=d, rb_mm=w, fun=dict(eps_mm=eh + d),
                                  **({} if comp is None else {"comp": comp})))
    elif which == "rt":
        # 실시간 100 Hz 통합 확인 (2026-11-15): 같은 seed·조건을 시뮬 시간 / 벽시계 실시간 (rt_hooks — 원본 _loop 계산 + 필터·보정 자리) 으로.
        # manual52 (받는 폭 2 mm) · 조준 오차 4 mm · 구멍 오차 0. QP 풀이: hildreth (기존) / exact (실시간용). 필터 끔 = 원본 teleop + 서보 보정만.
        # 실시간 에피소드는 다른 작업자와 CPU 를 나눠 쓰므로 --workers 6 으로 돌릴 것 (시간 지표가 부하에 따라 달라짐)
        for comp in (None, COMP_WRIST_P):
            cc = {} if comp is None else {"comp": comp}
            C.append(dict(geom="manual52", wrist=None, grasp=0.155, method="funnel_trust", e_mm=4, eps_mm=0, fun=dict(qp="hildreth"), rt=False, **cc))
            for rt in (False, True):
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, method="funnel_trust", e_mm=4, eps_mm=0, fun=dict(qp="exact"), rt=rt, **cc))
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, method="none_trust", e_mm=4, eps_mm=0, rt=rt, **cc))
    elif which == "bloom":
        # Bloom 외 (ToH 2026) 형 기준선 비교 (2026-11-15): 같은 seed · manual52 (받는 폭 2 mm) · 구멍 오차 0 · 조준 오차 2 / 4 / 6 mm · 손목 보정 없음 / 손목 세 관절.
        # 기준선 = 연속시간 선형 CBF 조건 한 번 풀기 (실제 FK 확인·사영·걸음 제한·추종 오차 상자 없음), 목적 ‖J(dq − dq_nom)‖². 감쇠율 γ_c (1/s): 1 (논문 선택값) · 10 · 20 (= 우리 주기당 0.2).
        # 고정구: 'funnel' (우리와 같은 장벽) · 'plane' (논문 기본형 — 구멍만 뚫린 유한 평면 벽, 안내 없음).
        for comp in (None, COMP_WRIST_P):
            cc = {} if comp is None else {"comp": comp}
            for e in (2, 4, 6):
                base = dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, **cc)
                C.append(dict(base, method="none_trust"))
                C.append(dict(base, method="none_careful"))
                C.append(dict(base, method="funnel_trust", fun=dict(qp="exact")))
                for g in (1.0, 10.0, 20.0):
                    C.append(dict(base, method="funnel_trust", fun=dict(kind="bloom", mode="funnel", gamma_c=g)))
                C.append(dict(base, method="funnel_trust", fun=dict(kind="bloom", mode="plane", gamma_c=20.0)))
    elif which == "bloom2":
        # 위 비교의 보충 (2026-11-15): 우리 필터의 감쇠율을 기준선과 같게 (주기당 γ = γ_c·dt: 0.01 = 1/s, 0.1 = 10/s) — 차이가 '방법' 인지 '접근 속도' 인지 가름
        for comp in (None, COMP_WRIST_P):
            cc = {} if comp is None else {"comp": comp}
            for e in (2, 4, 6):
                for g in (0.01, 0.1):
                    C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(qp="exact", gamma=g), **cc))
    elif which == "ablate":
        # 보정 없음 · 조준 6 mm 에서 Bloom 형 기준선 (21–23 / 30) 보다 우리 (12 / 30) 가 지는 원인 가리기 (2026-11-16): 기준선과 다른 부분을 하나씩 끄거나 바꿈.
        # base = 지금 설정 (qp exact). no_slide = 작업공간 사영 끔, no_step = 걸음 제한 끔, ww1 / ww16 = 손목 가중 1 / 16 (기본 4),
        # no_err = 추종 오차 상자 사실상 끔 (e_deg 360). 같은 seed, 손목 보정 없음, manual52.
        V = {"base": {}, "no_slide": dict(cart_slide=False), "no_step": dict(step_frac=None), "ww1": dict(wrist_w=1.0), "ww16": dict(wrist_w=16.0), "no_err": dict(e_deg=360.0)}
        for e in (2, 4, 6):
            for k, v in V.items():
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(qp="exact", **v), variant=k))
    elif which == "ablate2":
        # 원인 가리기 2 차 (2026-11-16): 1 차에서 하나씩 끈 부품으로는 설명이 안 돼 남은 두 차이 — 목적함수 (관절 가중 → 작업공간 ‖J·‖²) 와 실제 FK 확인 단계 — 를 바꾸고,
        # 우리 → 기준선으로 차이를 모두 없앤 판 (bloom_like) 이 기준선 (bloom20, γ_c 20/s = 주기당 0.2) 과 같아지는지로 사다리를 닫는다. 같은 seed, 손목 보정 없음, manual52.
        OFF = dict(cart_slide=False, step_frac=None, e_deg=360.0)
        V = {"base": dict(qp="exact"), "obj_task": dict(qp="exact", objective="task"), "no_verify": dict(qp="exact", verify=False),
             "task_nover": dict(qp="exact", objective="task", verify=False), "bloom_like": dict(qp="exact", objective="task", verify=False, **OFF),
             "bloom20": dict(kind="bloom", mode="funnel", gamma_c=20.0)}
        for e in (2, 4, 6):
            for k, v in V.items():
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(v), variant=k))
    elif which in ("ablate3", "ablate3b", "ablate3c"):
        # 원인 가리기 3 차 (2026-11-16): 2 차에서 목적함수·FK 확인은 원인이 아니고, 사영·걸음 제한·오차 상자를 함께 끄면 기준선과 같아짐 → 그 셋을 둘씩 / 셋 다 끔
        # (목적 관절 가중·FK 확인은 우리 그대로). 같은 seed, 손목 보정 없음, manual52.
        S, P, E = dict(cart_slide=False), dict(step_frac=None), dict(e_deg=360.0)
        V = {"slide_step": {**S, **P}, "slide_err": {**S, **E}, "step_err": {**P, **E}, "all3": {**S, **P, **E}}
        if which == "ablate3b":
            # 3 차 보충: 셋 다 끈 상태에서 {목적 관절/작업공간} × {FK 확인 있음/없음} 2 × 2 의 빈 두 칸 (all3 = 관절·확인, 2 차 bloom_like = 작업공간·확인 없음)
            V = {"all3_nover": {**S, **P, **E, "verify": False}, "all3_task": {**S, **P, **E, "objective": "task"}}
        if which == "ablate3c":
            # 3 차 보충 2: 작업공간 목적 + 사영 끔 + 걸음 제한 유지 (all3_task 에서 걸음 제한만 되살림 — 오차 상자는 1–3 차에서 한 번도 작동 안 함)
            V = {"task_noslide": {**S, "objective": "task"}}
        for e in (2, 4, 6):
            for k, v in V.items():
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(qp="exact", **v), variant=k))
    elif which == "combine":
        # 두 장점 합치기 (2026-11-16): 사영은 작은 조준 오차에서 이득 (작업공간 목적 + 사영 26 · 24 · 14), 큰 조준 오차에서 손해 (사영 끔 20 · 23 · 24) →
        # 사영을 약하게 (slide_frac β) 또는 입구에서 높은 곳에서만 (slide_above_mm) 거는 판. 같은 seed (val), 손목 보정 없음, manual52. 골라낸 것은 별도 seed 로 다시 확인.
        T = dict(qp="exact", objective="task")
        V = {"t_b25": dict(T, slide_frac=0.25), "t_b50": dict(T, slide_frac=0.5), "t_above5": dict(T, slide_above_mm=5.0),
             "t_above10": dict(T, slide_above_mm=10.0), "t_above20": dict(T, slide_above_mm=20.0), "j_above10": dict(qp="exact", slide_above_mm=10.0),
             "j_above20": dict(qp="exact", slide_above_mm=20.0)}
        for e in (2, 4, 6):
            for k, v in V.items():
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(v), variant=k))
    elif which == "combine_check":
        # 위 combine (val) 에서 고른 세 후보를 다른 seed (--seed0 810060, ε 보정용 810030–059 와도 안 겹침) 에서 다시 확인 (2026-11-16, 고르기 전에 정함):
        # 후보 t_b25 · t_b50 · t_above20 vs 지금 설정 (base) · Bloom 형 (bloom20), 손목 보정 없음 / 손목 세 관절, 조준 2 · 4 · 6 mm.
        # 주 지표 = 조건별 성공 수와 base 대비 짝 비교 (McNemar), 명령 이탈.
        T = dict(qp="exact", objective="task")
        V = {"base": dict(qp="exact"), "t_b25": dict(T, slide_frac=0.25), "t_b50": dict(T, slide_frac=0.5), "t_above20": dict(T, slide_above_mm=20.0),
             "bloom20": dict(kind="bloom", mode="funnel", gamma_c=20.0)}
        for comp in (None, COMP_WRIST_P):
            cc = {} if comp is None else {"comp": comp}
            for e in (2, 4, 6):
                for k, v in V.items():
                    C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(v), variant=k, **cc))
    elif which == "combine_check2":
        # combine_check (seed 810060–089) 에서 방향은 같았으나 (합 72 → 78 · 77 · 81) 유의하지 않아 seed 를 늘림 (2026-11-16, 돌리기 전에 정함):
        # --seed0 810090 --n 60. 주 비교 = t_above20 vs base (조준 2 · 4 · 6 합친 짝 McNemar), 부 = t_b25 vs base, bloom20 vs base. 손목 보정 없음만 (보정 있으면 모두 30/30).
        T = dict(qp="exact", objective="task")
        V = {"base": dict(qp="exact"), "t_b25": dict(T, slide_frac=0.25), "t_above20": dict(T, slide_above_mm=20.0), "bloom20": dict(kind="bloom", mode="funnel", gamma_c=20.0)}
        for e in (2, 4, 6):
            for k, v in V.items():
                C.append(dict(geom="manual52", wrist=None, grasp=0.155, e_mm=e, eps_mm=0, method="funnel_trust", fun=dict(v), variant=k))
    elif which == "smoke":
        for m in METHODS:
            for e in (0, 6):
                C.append(dict(geom="stud16", wrist=0.03, grasp=0.075, method=m, e_mm=e, eps_mm=0))
    else:
        raise ValueError(which)
    return C


# 왼손 누르는 점 (오른쪽 구멍에서 +y, m). 기본 0.30 은 반대쪽 구멍 중심에서 29 mm 라 구멍 반폭 22 mm (plug40) 에서는 손가락이 구멍에 낌
# → geom v2 (insert_funnel_val_geom_v2.json) 는 무효 (상판이 시작부터 6–15 mm 들림). plug40 계열은 0.24 (반대쪽 구멍에서 89 mm) 로 옮김 (geom v3)
LEFT_DY = {"plug40": 0.24, "plug40_loose": 0.24, "plug40_tight": 0.24, "manual52": 0.24, "manual52_loose": 0.24, "manual52_tight": 0.24}


def insert_env(seed, grasp, geom="stud16"):
    from casil.teleop_sim.replay import G_SIM
    from gen_statgen_demos import env_params
    p = env_params(seed)
    rng = np.random.default_rng(seed + 5_000_000)
    ang, rad = rng.uniform(-np.pi, np.pi), rng.uniform(0.010, 0.040)
    h0 = rng.uniform(0.030, 0.050)
    aim_dir, eps_dir = rng.uniform(-np.pi, np.pi), rng.uniform(-np.pi, np.pi)
    env = dict(top_jitter=p["top_jitter"], g_sim=grasp + (p["g_sim"] - G_SIM), leg_yaw=p["leg_yaw"],
               start_xy=(rad * np.cos(ang), rad * np.sin(ang)), h0=h0)
    if geom in LEFT_DY:
        env["left_dy"] = LEFT_DY[geom]
    return env, aim_dir, eps_dir


_SIMS = {}
_VH = {}


def _tracker(cfg):
    """작업자당 추적기 1 개를 끝까지 쓰고 설정만 바꾼다 (configure). v2 까지는 설정이 바뀌면 새로 만들었는데, 한 프로세스에서 렌더러를 여러 번 만들면
    깊이 영상이 깨져 일부 조건이 통째로 '손바닥 깊이 없음' 으로 실패했다 (insert_funnel_val_vcam_v2.json — 무효)."""
    if cfg is None:
        return None
    if "vh" not in _VH:
        from casil.teleop_sim.virtual_realsense import VirtualHandInput
        _VH["vh"] = VirtualHandInput()
    _VH["vh"].configure(dist=cfg["dist"], palm_method=cfg["palm_method"], cam_kw=cfg["cam"], pose_wrist=cfg.get("pose_wrist", "truth"))
    return _VH["vh"]
STALL_SEC = 240.0


def _init_worker():
    import faulthandler
    faulthandler.enable()


def _sim(geom, wrist):
    key = (geom, wrist)
    if key not in _SIMS:
        # 작업자당 장면 1 개만 둔다. 2026-11-14 geom 묶음 첫 실행에서 장면 6 개를 쌓아 두니 작업자 22 개의 커밋 메모리가 ~90 GB 까지 갔고,
        # 6 번째 장면을 만들 무렵 작업자 2 개가 0xc00000fd (stack overflow) 로 죽어 풀이 멈췄다 (조건이 장면 순으로 묶여 있어 다시 만드는 일은 드묾)
        import gc
        _SIMS.clear(); gc.collect()
        from casil.envs.bimanual_utter import UtterSpec
        from casil.teleop_sim.scene import DualPiperSim, SimSpec, data_thread_spec
        _SIMS[key] = DualPiperSim(SimSpec(wrist_frictionloss=wrist, utter=UtterSpec(thread=data_thread_spec(), **GEOMS[geom]), **GRIP))
    return _SIMS[key]


def run_one(task):
    ci, c, seed = task
    from casil.teleop_sim.insert_task import rollout_insert
    env, aim_dir, eps_dir = insert_env(seed, c["grasp"], c["geom"])
    active, approach = METHODS[c["method"]]
    e, eps = c["e_mm"] / 1000.0, c["eps_mm"] / 1000.0
    t0 = time.time()
    try:
        r, _ = rollout_insert(_sim(c["geom"], c["wrist"]), seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                              op_kw=dict(approach=approach),
                              funnel=dict(active=active, **dict(FUNNEL, **({"rb_mm": c["rb_mm"]} if "rb_mm" in c else {}), **c.get("fun", {}))),
                              axis_err=(eps * np.cos(eps_dir), eps * np.sin(eps_dir)), camera=c.get("cam"), servo_comp=c.get("comp"), tracker=_tracker(c.get("vcam")),
                              realtime=dict(chunk=2) if c.get("rt") else None)
    except Exception as ex:            # 한 에피소드의 예외가 전체를 멈추지 않게 — 실패로 세고 사유를 남김
        r = dict(ok=False, success=False, seed=int(seed), reason=f"exception: {type(ex).__name__}: {ex}")
    r["wall"] = time.time() - t0
    return ci, r


def summarize(c, eps_list):
    E = sorted(eps_list, key=lambda r: r["seed"])
    S = [r for r in E if r.get("ok")]
    med = lambda k: float(np.median([r[k] for r in S if r.get(k) is not None])) if any(r.get(k) is not None for r in S) else None
    out = dict(c, n=len(E), started=len(S), success=int(sum(r["success"] for r in E)), engaged=int(sum(bool(r.get("engaged")) for r in S)),
               lost=int(sum(str(r.get("reason", "")).startswith("worker_lost") for r in E)),
               damaged=int(sum(bool(r.get("damaged")) for r in S)), released=int(sum(not r.get("teleop_engaged", True) for r in S)),
               t_engage_med=med("t_engage"), tip_lat_at_mouth_med=med("tip_lat_mm_at_mouth"), f_contact_max_med=med("f_contact_max"),
               slip_med=med("slip_mm"), tilt_max_med=med("tilt_deg_max"), top_moved_max=float(max([r["top_moved_mm"] for r in S], default=0.0)),
               tip_cmd_err_med=med("tip_cmd_err_mm_med"), tip_cmd_err_max_med=med("tip_cmd_err_mm_max"), margin_true_low_med=med("tip_margin_true_mm_min_low"),
               fail_reasons=sorted({r.get("reason") for r in E if not r.get("ok")}))
    Q = [r["q_err_deg_med"] for r in S if "q_err_deg_med" in r]
    if Q:      # 닿기 전 명령–실제 관절각 차이 (관절별): 에피소드 중앙값의 중앙값 / 에피소드 최대의 최대
        out["q_err_deg_med"] = [float(v) for v in np.median(Q, 0)]
        out["q_err_deg_max"] = [float(v) for v in np.max([r["q_err_deg_max"] for r in S if "q_err_deg_max" in r], 0)]
    P = [r["servo_comp"] for r in S if "servo_comp" in r]
    T = [r["tracker"] for r in S if "tracker" in r]
    if T:      # 가상 카메라 추적: 유효 프레임 비율, 가장 길게 끊긴 프레임 수, 추적된 변위의 오차
        out["tracker"] = dict(valid_frac_med=float(np.median([t["valid"] / max(t["frames"], 1) for t in T])), valid_frac_min=float(min(t["valid"] / max(t["frames"], 1) for t in T)),
                              lost_run_max_med=float(np.median([t["lost_run_max"] for t in T])), lost_run_max=int(max(t["lost_run_max"] for t in T)),
                              disp_err_mm_rms_med=[float(v) for v in np.median([t["disp_err_mm_rms"] for t in T], 0)],
                              disp_err_mm_max_med=float(np.median([t["disp_err_mm_max"] for t in T])),
                              hand_labels={k: int(sum(t.get("hand_labels", {}).get(k, 0) for t in T)) for k in sorted({k for t in T for k in t.get("hand_labels", {})})})
    if P:
        out["servo_comp"] = dict(saturated=int(sum(p["saturated"] for p in P)), ticks=int(sum(p["ticks"] for p in P)),
                                 b_deg_max=[float(v) for v in np.max([p["b_deg_max"] for p in P], 0)])
    F = [r["funnel"] for r in S if "funnel" in r]
    if F:
        out["funnel"] = dict(exit_funnel=int(sum(f["exit_funnel"] for f in F)), exit_depth=int(sum(f["exit_depth"] for f in F)),
                             hold=int(sum(f["hold"] for f in F)), shrunk=int(sum(f["shrunk"] for f in F)), qp_fail=int(sum(f["qp_fail"] for f in F)),
                             ticks=int(sum(f["ticks"] for f in F)), modified=int(sum(f["modified"] for f in F)), slid=int(sum(f.get("slid", 0) for f in F)),
                             corrected=int(sum(f["corrected"] for f in F)), recovered=int(sum(f.get("recovered", 0) for f in F)),
                             margin_cmd_mm_min=float(min(f["margin_cmd_mm_min"] for f in F)),
                             margin_cmd_mm_min_med=float(np.median([f["margin_cmd_mm_min"] for f in F])))
    RT = [r["realtime"] for r in S if "realtime" in r]
    if RT:     # 실시간: 오른팔 (필터가 도는 팔) 주기 간격·계산 시간 — 에피소드별 값의 최대 (최악)
        Ar = [x["arms"]["R"] for x in RT]
        mx = lambda f: float(max(f(a) for a in Ar))
        out["realtime"] = dict(gap_ms_p99_max=mx(lambda a: a["gap_ms_p99"]), gap_ms_max=mx(lambda a: a["gap_ms_max"]),
                               gap_over_15ms=int(sum(a["gap_over_15ms"] for a in Ar)), rate_hz_min=float(min(a["rate_hz"] for a in Ar)),
                               ms_total_p99_max=mx(lambda a: a["ms_total"]["p99"]), ms_total_max=mx(lambda a: a["ms_total"]["max"]),
                               ms_filter_p99_max=mx(lambda a: a["ms_filter"]["p99"]), ms_filter_max=mx(lambda a: a["ms_filter"]["max"]),
                               over_budget=int(sum(a["n_over_budget"] for a in Ar)), filter_err=int(sum(a["n_filter_err"] for a in Ar)),
                               comp_err=int(sum(a["n_comp_err"] for a in Ar)), ticks=int(sum(a["ticks"] for a in Ar)),
                               physics_lag_ms_p99_max=float(max(x["physics"]["lag_ms_p99"] for x in RT)),
                               frame_late_ms_max=float(max(x["frame_late_ms_max"] for x in RT)))
    Cm = [r["camera"] for r in S if "camera" in r]
    if Cm:
        out["camera"] = dict(n_meas_med=float(np.median([m["n_meas"] for m in Cm])), n_occl_med=float(np.median([m["n_occl"] for m in Cm])),
                             delta_mm_end_med=float(np.median([np.hypot(*m["delta_xy_mm_end"]) for m in Cm])))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", required=True, choices=["main", "geom", "eps", "rb", "cam", "comp", "manual", "vcam", "budget", "budget_cal", "budget_cert", "budget_cert2", "rt", "bloom", "bloom2", "ablate", "ablate2", "ablate3", "ablate3b", "ablate3c", "combine", "combine_check", "combine_check2", "smoke"])
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--seed0", type=int, default=VAL0, help="첫 seed (기본 val 810000). 보정용 분포는 810030 부터 — val·test 와 겹치지 않게")
    ap.add_argument("--split", default="val", help="결과 파일에 적을 seed 구분 이름 (val | calib)")
    ap.add_argument("--workers", type=int, default=20)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    if os.path.exists(a.out):
        raise SystemExit(f"이미 있음: {a.out}")
    C = conditions(a.set)
    assert not (820000 <= a.seed0 < 830000), "test seed 는 구성을 고정한 뒤에만"
    seeds = [a.seed0 + i for i in range(a.n)]
    # 같은 (치수, 손목) 장면을 한 작업자가 이어서 쓰도록 조건 순으로 묶음
    tasks = [(ci, c, s) for ci, c in enumerate(C) for s in seeds]
    res = {ci: [] for ci in range(len(C))}
    t0 = time.time()
    # 작업자가 (네이티브 충돌로) 죽으면 mp.Pool 은 그 작업의 결과를 영영 돌려주지 않는다 → 작업 하나씩 맡기고, STALL_SEC 동안 아무 결과도 안 오면
    # 남은 작업을 'worker_lost' 실패로 세고 끝낸다 (에피소드 하나는 10–20 s). 죽을 때의 파이썬 스택은 faulthandler 가 stderr (로그) 에 남긴다
    lost = []
    with mp.Pool(a.workers, initializer=_init_worker) as pool:
        pend = {i: pool.apply_async(run_one, (t,)) for i, t in enumerate(tasks)}
        done, last = 0, time.time()
        while pend:
            got = [i for i, h in pend.items() if h.ready()]
            for i in got:
                ci, r = pend.pop(i).get()
                res[ci].append(r); done += 1
                if done % 200 == 0:
                    print(f"{done}/{len(tasks)}  {time.time() - t0:.0f} s", flush=True)
            if got:
                last = time.time()
            elif time.time() - last > STALL_SEC:
                for i in sorted(pend):
                    ci, c, seed = tasks[i]
                    res[ci].append(dict(ok=False, success=False, seed=int(seed), reason="worker_lost: 작업자 프로세스가 결과 없이 죽음"))
                    lost.append(dict(c, seed=int(seed)))
                    print("LOST", c, seed, flush=True)
                break
            else:
                time.sleep(0.5)
    out = dict(set=a.set, split=a.split, lost_episodes=lost, left_dy=LEFT_DY, seeds=[seeds[0], seeds[-1]], n=a.n, grip=GRIP, funnel=FUNNEL, vcam_default=VCAM, comp_default=dict(COMP, joints=list(COMP["joints"])), comp_wrist_p=dict(COMP_WRIST_P, joints=list(COMP_WRIST_P["joints"])), geoms=GEOMS, methods={k: dict(filter=v[0], approach=v[1]) for k, v in METHODS.items()},
               success_criteria="끝(12 s)에서 나사 맞물림 · 손상 없음 · 다리 기울기 < 10° · 상판 이동 < 10 mm (시작 IK 실패도 실패로 셈)",
               note="합성 조작자 (사람 데이터 아님) · 치수·서보 값은 가정 · 구멍 축·다리 끝 위치는 시뮬 참값에서 잰 것",
               wall_sec=time.time() - t0, conditions=[summarize(c, res[ci]) for ci, c in enumerate(C)],
               episodes=[dict(c, episodes=sorted(res[ci], key=lambda r: r["seed"])) for ci, c in enumerate(C)])
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(out, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for s in out["conditions"]:
        f = s.get("funnel", {})
        print(f"{s['geom']:13s} wrist {str(s['wrist']):5s} g {1000 * s['grasp']:.0f} {s['method']:15s} e {s['e_mm']:2d} eps {s['eps_mm']} : {s['success']:2d}/{s['n']} (시작 {s['started']})"
              f" 입구 옆오차 {s['tip_lat_at_mouth_med']} 접촉력 {s['f_contact_max_med']} 미끄러짐 {s['slip_med']} | 명령 이탈 {f.get('exit_funnel')} 여유 최소 {f.get('margin_cmd_mm_min')}")
    print("saved", a.out, f"{time.time() - t0:.0f} s")
