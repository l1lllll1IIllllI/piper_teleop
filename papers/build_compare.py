"""
선행 연구 비교 페이지 (compare.html) 를 만든다

    python3 -I build_compare.py

재료
    notes/compare_{A,B,C}.json   원문에서 뽑은 항목별 사실과 줄 번호 (하위 agent 가 txt/ 를 읽고 쓴 것)
    META (아래)                  표에 보이는 칸: 네 주장의 판정과 한 줄 설명, 우리 방향과 다른 점 (내가 위 사실을 읽고 적은 것)
    compare_template.html        페이지 틀

판정 기준
    c1 접촉 구간을 돕나            부품끼리 또는 물체와 닿은 뒤의 동작을 로봇 쪽이 만들어 주면 y, 기하 구속 · 미리 짠 동작이거나 작업 전체를 대신하는 일반 정책 (접촉 전용이 아님) 이면 p
    c2 단계에 맞춰 자동으로 고르나   어떤 보조 · 기술을 쓸지를 모델 (VLM, 분류기, 계획기) 이 정하면 y, 사람이 켜면 n, 고르긴 하지만 보조가 아니거나 조건부면 p
    c3 끝을 자동으로 확인하나       단계가 끝났는지를 모델 · 규칙이 판단해 다음으로 넘기면 y, 성공 확인 없이 동작이 끝나면 넘기는 것은 p, 사람이 정하면 n
    c4 카메라 맨손 입력인가         밖에 둔 카메라로 맨손을 보면 y, headset 의 손 추적은 p, 그 밖의 장치는 n
"""

import json
import os

ROOT = os.path.dirname(os.path.abspath(__file__))
GROUPS = [dict(id="select", name="교시 중에 기술 · 보조를 고르는 연구"), dict(id="contact", name="교시 명령을 보정하는 연구 (copilot)"),
          dict(id="vlm", name="VLM · VLA 로 교시를 돕는 연구"), dict(id="auto", name="자율 정책에서 단계 · 정밀 구간을 나누는 연구")]


def M(name, group, venue, published, c1, c2, c3, c4, robot, prec, diff):
    cell = lambda c: dict(v=c[0], s=c[1])
    return dict(name=name, group=group, venue=venue, published=published, c1=cell(c1), c2=cell(c2), c3=cell(c3), c4=cell(c4), robot=robot, prec=prec, diff=diff)


META = {
    # ---- 교시 중에 기술 · 보조를 고르는 연구
    "2608.13362": M("NestDex", "select", "preprint, 2026-08", False,
                    ("y", "손의 잡기 · 누르기 기술"), ("y", "VLM. 사람이 레버를 끝까지 되돌릴 때만"), ("n", "사람 (레버)"), ("n", "조종 팔"),
                    "7 축 팔 + 다섯 손가락 손, 한 팔 · 양팔", "수치 없음 (집게로 옮기기, 서류 철하기)",
                    "고르는 대상이 손의 잡기 · 누르기 기술이다. 끝은 사람이 정하고, 고르는 것의 효과는 정성 평가뿐이다"),
    "2611.16419": M("I See What You Want (VIM)", "select", "preprint, 2026-11", False,
                    ("n", "VLA 가 남은 작업을 넘겨받음"), ("p", "VLM 이 의도를 읽고 사람이 승인"), ("n", "사람이 다시 잡을 때까지"), ("n", "장갑"),
                    "Franka 한 팔, 평행 gripper", "수치 없음 (놓기, 쓸어 담기)",
                    "의도를 읽는 데까지는 같다. 접촉 보조가 아니라 작업 전체를 VLA 에 넘긴다"),
    "2506.14727": M("Casper", "select", "CoRL 2025", True,
                    ("p", "미리 짠 기술 (집기, 따르기, 문 밀기)"), ("y", "GPT-4o 가 고르고 사람이 확인"), ("n", "성공 확인 없음"), ("n", "SpaceMouse"),
                    "TIAGo 양팔 이동 로봇", "수치 없음 (생활 작업)",
                    "고른 뒤 미리 짠 기술을 실행한다. 정밀 접촉이 없다"),
    "2603.08122": M("IMCopilot", "select", "IROS 2026", True,
                    ("y", "손 안에서 쥐기 · 돌리기 (RL)"), ("p", "교시 때는 발 페달, 자율 실행 때는 VLA 가 켬"), ("n", "사람"), ("n", "exoskeleton + 장갑"),
                    "7 축 팔 두 대 + 22 자유도 손", "수치 없음 (사과 깎기)",
                    "기술 하나를 사람이 켠다. 끼우기 과제에는 이 보조를 쓰지 않았다"),
    "2512.02011": M("DexScrew", "select", "ICRA 2026", True,
                    ("y", "손가락으로 너트 · 드라이버 돌리기 (RL)"), ("n", "기술 하나, 사람이 버튼으로"), ("n", "사람"), ("n", "VR controller"),
                    "UR5e + 다섯 손가락 손 (촉각), 한 팔", "수치 없음 (이미 물린 너트를 돌리기만)",
                    "돌리기 기술 하나를 사람이 켠다. 나사를 물리는 단계는 빼고 시작한다"),
    "2512.04960": M("Hybrid Imitation Learning", "select", "preprint, 2025-12", False,
                    ("p", "축 잠금, 미리 짠 풀기 동작"), ("p", "교시 때는 사람 (음성 · 메뉴), 정책이 켜는 법을 배움"), ("p", "동작이 끝나면 넘김, 성공 확인 없음"), ("n", "VR controller"),
                    "ViperX 한 팔", "6.75 mm (시뮬레이션의 끼우기)",
                    "사람이 켜는 미리 짠 동작이다. 정책이 그 시점을 배우는 것이 기여다"),
    "2501.08558": M("LAMS", "select", "HRI 2025", True,
                    ("n", "로봇이 대신 움직이지 않음"), ("p", "LLM 이 joystick 의 조작 축을 바꿈"), ("n", "사람이 멈추면"), ("n", "joystick"),
                    "Kinova Gen3 한 팔", "수치 없음 (물 따르기, 책 꽂기)",
                    "LLM 이 바꾸는 것은 조작 축이다. 접촉을 돕는 동작이 없다"),
    "2603.10459": M("SUBTA", "select", "ICRA 2026", True,
                    ("p", "면에 붙여 유지, 놓을 면에 맞추기"), ("y", "학습된 의도 추정 + 상태 기계"), ("y", "규칙 (블록 자세로 만든 scene graph)"), ("n", "VR headset, 손 자세"),
                    "양팔 (기종 미상)", "틈 수치 없음, 놓기 오차 1.6 cm",
                    "나무 블록 놓기 (cm 급) 이다. 추적한 블록 자세와 미리 정한 목표 구조에 기댄다"),
    "2401.03079": M("Open-World Shared Control", "select", "ICRA 2024", True,
                    ("p", "축 잠금, 면에 맞추기"), ("n", "사람이 메뉴에서 (예측기가 후보 제안)"), ("n", "사람"), ("n", "VR controller"),
                    "Franka 양팔 avatar (실험은 한 팔)", "수치 없음 (병뚜껑 풀기, 플러그 꽂기)",
                    "기하 구속을 사람이 메뉴로 고른다. 예측 메뉴의 효과는 유의하지 않았다"),
    "2310.16014": M("HITL-TAMP", "select", "CoRL 2023", True,
                    ("n", "접촉 구간은 사람이 함"), ("p", "계획기가 사람 구간과 자동 구간을 나눔"), ("y", "계획기가 조건 충족을 감시"), ("n", "스마트폰"),
                    "한 팔", "수치 없음 (끼우기, 걸기)",
                    "분담이 반대다. 접촉 구간을 사람이 하고 나머지를 자동화한다"),
    "2212.04708": M("PATO", "select", "RSS 2023", True,
                    ("n", "하위 작업 전체를 정책이 대신함"), ("p", "학습된 정책, 불확실하면 사람에게"), ("n", "없음"), ("n", "gamepad"),
                    "Kinova Jaco 한 팔", "수치 없음 (집어 옮기기)",
                    "익숙한 하위 작업을 정책이 통째로 한다. 접촉 보조가 아니다"),
    "2403.19770": M("Hierarchical intention estimation", "select", "ICRA 2024", True,
                    ("n", "단계 분류기만"), ("p", "분류기가 과제 · 동작을 분류, 보조와는 연결 안 함"), ("n", "없음"), ("n", "VR (머리 · 손 · 시선)"),
                    "시뮬레이션의 손 두 개", "수치 없음 (장난감 조립)",
                    "조립 teleoperation 의 단계 분류만 평가했다. 실제 로봇과 보조가 없다"),
    # ---- 교시 명령을 보정하는 연구 (copilot)
    "2603.17016": M("Residual Copilot", "contact", "CoRL 2026 Spotlight", True,
                    ("y", "끼우기 · 기어 · 너트의 접촉 보정 (RL)"), ("n", "과제마다 하나, 늘 켜짐"), ("n", "사람"), ("n", "조종 팔 (GELLO)"),
                    "xArm 7 한 팔, 평행 gripper", "틈 1 mm 미만 (NIST 판의 부품)",
                    "과제마다 따로 학습한 보조 하나가 늘 켜져 있다. 단계를 구분하지 않고, 부품 시뮬레이션과 손목 힘 센서가 필요하다"),
    "2503.12287": M("SharedAssembly", "contact", "preprint, 2025-03", False,
                    ("y", "축 맞춤 + 힘이 걸리면 흔들기"), ("p", "힘 문턱이 흔들기 기술 하나를 켜고 끔"), ("n", "없음"), ("n", "조종 팔 (힘 되돌림)"),
                    "Franka 한 팔", "0.02 mm",
                    "손으로 설계한 기술 하나다. 조립 축을 미리 알아야 하고 정책 학습은 하지 않았다"),
    "2603.14068": M("Stiffness Copilot", "contact", "IROS 2026", True,
                    ("y", "영상을 보고 방향별 stiffness 를 정함"), ("n", "정책 하나, 늘 켜짐"), ("n", "없음"), ("n", "motion capture 로 손 자세"),
                    "Franka 한 팔", "0.3 mm (기어 모양 pin)",
                    "고르는 것이 아니라 stiffness 를 연속으로 바꾼다. 위치 명령은 그대로 사람 몫이다"),
    "2610.17161": M("FOMO-Dex", "contact", "preprint, 2026-10", False,
                    ("y", "정해 둔 방향으로만 힘 되먹임 보정"), ("n", "과제마다 사람이 설정"), ("n", "없음"), ("n", "장갑 + tracker"),
                    "7 축 팔 + 22 자유도 손", "수치 없음 (볼트 · 너트 돌리기)",
                    "보정할 방향과 힘 목표를 과제마다 사람이 정한다"),
    "2602.01092": M("Failure-Aware Bimanual", "contact", "preprint, 2026-02", False,
                    ("p", "실패할 것 같으면 조종 팔에 힘으로 안내"), ("n", "하나, 늘 켜짐"), ("n", "사람 (발 페달)"), ("n", "조종 팔"),
                    "xArm 7 양팔", "수치 없음 (생활 작업)",
                    "실패 기록에서 배운 안내를 조종 팔의 힘으로 준다. 정밀 조립이 아니다"),
    "2407.00299": M("Human-Agent Joint Learning", "contact", "ICRA 2025", True,
                    ("p", "사람 동작을 diffusion 으로 다듬음"), ("n", "과제마다 하나, 늘 켜짐"), ("n", "사람이 다음 단계를 알림"), ("y", "카메라로 손 자세 추정"),
                    "Flexiv 한 팔, gripper", "수치 없음 (집어 옮기기, 서랍)",
                    "카메라 손 입력에 보조를 붙인 점은 같다. 정밀 접촉 과제가 없다"),
    "2610.25006": M("MR semi-autonomous (Duan)", "contact", "IROS 2026", True,
                    ("p", "잡기는 자동, 끼우기는 궤적 재생 + 사람의 미세 조정"), ("n", "정해진 순서"), ("p", "순서와 timer"), ("p", "Vision Pro 손 추적 (맨손, headset)"),
                    "UR5e 양팔, 평행 gripper", "1 mm (양팔 끼우기)",
                    "맨손 입력으로 1 mm 끼우기 데이터를 모았지만 기록한 궤적의 재생에 기댄다. 단계 인식이 없다"),
    # ---- VLM · VLA 로 교시를 돕는 연구
    "2509.10416": M("TASC", "vlm", "IROS 2026", True,
                    ("n", "닿기 전의 회전 맞추기까지"), ("p", "VLM 이 구속을 만들고 의도 추정이 대상을 고름"), ("n", "없음"), ("n", "joystick"),
                    "Franka 한 팔", "수치 없음 (컵에 꽂기, 놓기)",
                    "VLM 이 주는 것은 축 맞추기 구속이다. 닿은 뒤는 돕지 않는다"),
    "2606.23147": M("Assistron", "vlm", "preprint, 2026-06", False,
                    ("p", "접촉 근처에서 사람 명령으로 VLA 동작을 조정"), ("p", "분류기가 접촉 순간을 알아보고 사람을 부름"), ("n", "사람"), ("n", "음성 + joystick"),
                    "한 팔, gripper", "수치 없음 (서랍, 컵에 꽂기)",
                    "접촉 순간을 자동으로 알아보는 점은 가깝다. 다만 그때 로봇이 돕는 것이 아니라 사람에게 넘긴다"),
    "2606.15568": M("SAPS", "vlm", "preprint, 2026-06", False,
                    ("p", "VLA 동작과 사람 명령을 섞음"), ("n", "VLA 하나, 늘 켜짐"), ("n", "없음"), ("n", "gamepad"),
                    "Franka 한 팔", "수치 없음 (집어 옮기기, 서랍)",
                    "미리 학습된 VLA 가 할 수 있는 작업까지만 돕는다"),
    "2607.17323": M("From Perception to Assistance", "vlm", "preprint, 2026-07", False,
                    ("n", "잡기까지 (충돌 회피, 잡을 곳으로 끌기)"), ("n", "사람이 손짓으로 방식을 고름"), ("n", "사람"), ("y", "RGB-D 카메라 한 대, 맨손"),
                    "Spot 의 6 축 팔", "입력 오차 59 mm (밸브 돌리기)",
                    "입력 방식이 우리와 같다. 보조는 잡기에서 끝난다"),
    "2604.09462": M("Adaptor", "vlm", "ICRA 2026", True,
                    ("p", "사람의 거친 궤적을 받아 VLA 가 실행"), ("n", "정책 하나"), ("n", "없음"), ("n", "VR controller"),
                    "PiPER 양팔 등", "수치 없음 (펜 뚜껑, 옷 개기)",
                    "같은 PiPER 양팔이다. 실시간 보조가 아니라 짧은 시범 뒤 VLA 가 실행한다"),
    "2606.10180": M("Flow Control", "vlm", "CoRL 2026", True,
                    ("n", "VLA 가 거친 방향 입력을 동작으로 바꿈"), ("n", "사람이 키를 누를 때"), ("n", "없음"), ("n", "keyboard"),
                    "Franka 한 팔", "수치 없음 (블록 넣기, 컵 쌓기)",
                    "거친 방향 입력을 VLA 가 다듬는다. 단계도 접촉 기술도 없다"),
    "2609.25369": M("Capability-Aware Arbitration", "vlm", "preprint, 2026-09", False,
                    ("n", "VLA 가 집어 옮기기 전체를 수행"), ("p", "VLM 이 지시문 다섯 개 가운데 의도를 고름"), ("n", "없음"), ("n", "Joy-Con"),
                    "SO-101 한 팔", "수치 없음 (집어 옮기기, 쌓기)",
                    "VLM 이 고르는 것은 과제 지시문이다. 접촉 보조가 없다"),
    # ---- 자율 정책에서 단계 · 정밀 구간을 나누는 연구
    "2409.16451": M("ARCH", "auto", "CoRL 2025", True,
                    ("y", "끼우기 기술 (RL, 힘 센서)"), ("y", "시연 10 개로 학습한 상위 정책"), ("p", "상위 정책이 다음 기술을 고르며 암묵적으로"), ("n", "사람 없음"),
                    "UR10e 한 팔, 힘 센서", "수치 없음 (부품 9 개 끼우기)",
                    "사람이 없는 자율 실행이다. 부품 시뮬레이션과 힘 센서가 필요하고 나사는 다루지 않는다"),
    "2604.23073": M("RL Token", "auto", "preprint, 2026-04", False,
                    ("y", "정밀 구간을 RL 정책이 수행"), ("n", "사람이 넘길 시점을 정함"), ("n", "사람이 성공 · 실패를 알림"), ("n", "사람 없음"),
                    "양팔 (기종 미상)", "mm 미만 (나사머리와 드라이버 끝 맞추기)",
                    "자율 정책이다. 정밀 구간으로 넘기는 시점을 사람이 정하고, 자동으로 넘기는 것은 평가하지 않았다"),
    "2610.14854": M("DEFT-VLA", "auto", "preprint, 2026-10", False,
                    ("y", "접촉 단계 전용 힘 전문가"), ("y", "학습된 단계 추정기 (영상 + 상태 + 힘)"), ("y", "같은 추정기가 접촉 단계의 끝을 판단"), ("n", "사람 없음"),
                    "Mercury B2 양팔", "수치 없음 (pipette tip 끼우기, 닦기)",
                    "자율 정책이고 접촉 · 비접촉 두 가지만 나눈다. 추정기의 정확도는 보고하지 않았고 손목 힘 센서를 쓴다"),
    "2607.01212": M("FurnitureVLA", "auto", "preprint, 2026-07", False,
                    ("p", "VLA 하나가 맞추기 · 붙이기까지 (나사는 자석으로 대체)"), ("n", "하위 작업 순서가 정해져 있음"), ("y", "VLA 의 진행도 출력 (학습)"), ("n", "사람 없음"),
                    "Kinova Gen3 양팔", "1 ~ 2 cm (자석이 붙는 범위)",
                    "가구 조립이지만 나사를 자석으로 바꿨다. 범용 VLM 에 끝 판정을 맡기면 성공률이 0.80 에서 0.06 으로 떨어진다고 보고했다"),
    "2607.16506": M("Foresight Residual RL", "auto", "IROS 2026", True,
                    ("y", "단계마다 residual 정책 (RL)"), ("n", "정해진 순서"), ("p", "시뮬레이터가 주는 성공 조건"), ("n", "사람 없음"),
                    "Kuka IIWA 한 팔 (시뮬레이션)", "틈 2 mm 미만 (렌치를 너트에)",
                    "시뮬레이션뿐이다. 단계 순서와 성공 조건이 주어져 있다"),
    "2608.16889": M("BATON", "auto", "preprint, 2026-08", False,
                    ("p", "VLA 가 접촉 구간만 실행 (손잡이 잡기, 집기)"), ("y", "LLM agent 가 하위 작업을 나누고 실행 조건을 확인"), ("y", "멈춤 조건 + LLM 검증"), ("n", "사람 없음"),
                    "PiPER-X 한 팔", "수치 없음 (주방 작업)",
                    "LLM 이 단계 전환과 확인을 맡는 점이 가깝다. 사람이 없는 자율이고 정밀 접촉이 없다"),
    "2603.15169": M("ForceVLA2", "auto", "CVPR 2026", True,
                    ("y", "힘과 위치를 함께 내는 VLA"), ("n", "하위 작업 목록이 정해져 있음"), ("y", "모델이 내는 전환 지표 (학습)"), ("n", "사람 없음"),
                    "Flexiv 한 팔, 힘 센서", "수치 없음 (기어 조립, 닦기)",
                    "자율 정책이다. 하위 작업 순서가 주어지고 손목 힘 센서를 쓴다"),
    "2502.10090": M("Manual2Skill", "auto", "RSS 2025", True,
                    ("n", "끼우기는 사람이 함"), ("p", "GPT-4o 가 설명서에서 조립 순서를 미리 계획"), ("n", "없음"), ("n", "사람 없음"),
                    "xArm6 양팔", "수치 없음 (실제 IKEA 가구, 체결 제외)",
                    "VLM 이 설명서를 읽고 순서를 짠다. 끼우기와 체결은 사람이 한다"),
    "2410.21845": M("HIL-SERL", "auto", "Science Robotics 2025", True,
                    ("y", "과제마다 실제 로봇에서 학습한 RL 정책"), ("n", "정해진 순서로 이어 붙임"), ("y", "학습된 성공 분류기 (영상)"), ("n", "사람 없음"),
                    "한 팔 · 양팔", "수치 없음 (RAM · USB 끼우기, IKEA 판)",
                    "CAD 없이 실제 로봇에서 접촉 기술을 익히는 방법이다. 단계마다 따로 학습하고 순서는 사람이 짠다"),
    "2407.16677": M("ResiP", "auto", "ICRA 2025", True,
                    ("y", "diffusion 정책에 residual 보정 (RL)"), ("n", "하나, 늘 켜짐"), ("n", "없음"), ("n", "사람 없음"),
                    "Franka 한 팔", "0.2 mm (시뮬레이션의 끼우기)",
                    "가구 다리를 실제로 돌려 끼운다. 부품 시뮬레이션에서 학습한다"),
}

RUNS = [
    dict(name="Residual Copilot", what="접촉 보조의 기준. 끼우기 · 기어 · 너트 세 과제에서 그대로 돌린다. 이미 한 비교: 축만 맞추는 우리 기하 보조는 64 회 중 13 · 1 · 3 회, 이 논문의 보조는 61 · 63 · 47 회 성공.",
         how="코드와 학습된 보조가 공개돼 있고 설치해 두었다"),
    dict(name="TASC", what="VLM 이 준 구속으로 닿기 전까지만 맞춰 주는 방식의 대표. 접촉 과제에서 얼마나 돕는지 잰다.", how="코드 공개 (robosuite). 아직 돌리지 않았다"),
    dict(name="Assistron", what="접촉 순간을 알아보고 사람에게 넘기는 방식. 같은 순간에 접촉 보조를 고르는 방식과 비교한다.", how="코드 공개. VLA (pi0.5) 가 필요해 무겁다"),
    dict(name="HIL-SERL", what="부품 모델 없이 실제 로봇에서 접촉 기술을 얻는 방법의 기준.", how="코드 공개. 실제 로봇이 있어야 한다"),
    dict(name="사람이 켜는 방식 (NestDex, IMCopilot, DexScrew, RL Token)", what="같은 접촉 보조를 두고, 사람이 버튼 · 페달로 켤 때와 모델이 단계를 보고 고를 때를 나란히 잰다.", how="코드가 없어 방식만 우리 환경에 옮긴다"),
    dict(name="범용 VLM 에 끝 판정을 맡기는 방식 (FurnitureVLA 의 비교군)", what="학습시킨 단계 인식과 범용 VLM 의 끝 판정을 같은 과제에서 비교한다.", how="FurnitureVLA 는 코드가 없다. 판정 방식만 옮긴다"),
]
TRUST = ("36 편의 항목은 원문에서 뽑은 글자 파일을 읽고 채웠고, 칸마다 근거가 있는 줄 번호를 적었습니다 (행을 펼치면 보입니다). 펼친 내용은 원문을 영어로 요약한 뒤 한국어로 옮긴 것이라, 숫자를 인용하실 때는 줄 번호로 원문을 확인해 주세요. "
         "함 · 일부 · 안 함 판정과 '우리 방향과 다른 점' 은 그 사실을 보고 제가 적은 것이고, 판정은 표 위의 기준에 맞춰 한 번 다시 점검했습니다. 힘 · 촉각 센서와 부품 모델 칸은 그 방법이 그것 없이는 돌아가지 않는지를 적은 것입니다. 이 가운데 NestDex 의 선택 방식, Residual Copilot 의 정책 학습 결과, SharedAssembly 의 틈, "
         "Assistron 의 감지 정확도, SUBTA 의 의도 추정 정확도, Stiffness Copilot 의 틈, MR semi-autonomous 의 정책 성공률, FurnitureVLA 의 끝 판정 비교는 해당 줄을 직접 열어 대조했습니다. "
         "학회 이름은 논문 페이지와 arXiv 에서 확인한 것이고, preprint 로 적은 것은 발표 학회를 확인하지 못한 것입니다. 2026 년 10 ~ 12 월 논문은 빠진 것이 있을 수 있습니다.")


# 판정을 기준에 맞춰 다시 본 뒤 바꾼 칸 (2026-12-07). 기준: 작업 전체를 대신하는 일반 정책은 c1 = p, 세기만 바꾸거나 기술 하나를 켜고 끄는 것 · 후보만 제안하는 것은 c2 = p,
# 성공 확인 없이 동작이 끝나면 넘기는 것은 c3 = p
OVERRIDE = {
    "2611.16419": dict(c1=("p", "VLA 가 남은 작업 전체를 넘겨받음 (접촉 전용 아님)")),
    "2212.04708": dict(c1=("p", "정책이 하위 작업 전체를 대신함 (접촉 전용 아님)")),
    "2606.10180": dict(c1=("p", "VLA 가 작업 전체에서 동작을 다듬음 (접촉 전용 아님)")),
    "2609.25369": dict(c1=("p", "VLA 가 집어 옮기기 전체를 수행 (접촉 전용 아님)")),
    "2606.15568": dict(c1=("p", "VLA 동작과 사람 명령을 섞음 (접촉 전용 아님)")),
    "2604.09462": dict(c1=("p", "거친 궤적을 받아 VLA 가 실행 (접촉 전용 아님)")),
    "2401.03079": dict(c2=("p", "예측기가 후보 넷을 제안하고 사람이 고름")),
    "2603.14068": dict(c2=("p", "정책 하나가 영상을 보고 stiffness 를 계속 바꿈")),
    "2610.17161": dict(c2=("p", "과제마다 사람이 설정, 힘 문턱이 보정을 켜고 끔")),
    "2602.01092": dict(c2=("p", "학습된 성공 점수가 보조의 세기를 정함")),
    "2506.14727": dict(c3=("p", "기술이 끝나면 넘김, 성공 확인 없음")),
    "2509.10416": dict(c3=("p", "잡은 뒤 보조가 바뀜 (판단 방법은 적혀 있지 않음)")),
}
BIMANUAL = {"양팔": ["2603.08122", "2603.10459", "2403.19770", "2602.01092", "2610.25006", "2604.09462", "2604.23073", "2607.01212", "2502.10090"],
            "일부 과제": ["2608.13362", "2610.14854", "2410.21845", "2407.16677"]}
POLICY_YES = ["2608.13362", "2603.08122", "2512.02011", "2512.04960", "2310.16014", "2212.04708", "2603.17016", "2610.17161", "2407.00299", "2610.25006", "2606.10180"]
NEED = {True: "필요", False: "불필요", None: "미상"}
TERMS = {"촉각 안내": "힘으로 안내 (haptic guidance)", "고유 수용 감각": "proprioception", "고유수용감각": "proprioception", "고유 수용성 감각": "proprioception"}


def field(x):
    if not isinstance(x, dict) or x.get("value") in (None, "", "None"):
        return None
    return dict(t=str(x["value"]), l=[int(n) for n in (x.get("lines") or []) if str(n).isdigit()][:4])


def main():
    idx = {m["arxiv_id"]: m for m in json.load(open(os.path.join(ROOT, "index.json"), encoding="utf-8")) if m.get("arxiv_id")}
    data, missing, korean = [], [], 0
    for g in "ABC":
        p = os.path.join(ROOT, "notes", f"compare_{g}.json")
        ko = os.path.join(ROOT, "notes", f"compare_{g}_ko.json")
        if not os.path.exists(p):
            print(f"[build] {p} 없음")
            continue
        src = json.load(open(p, encoding="utf-8"))
        tr = json.load(open(ko, encoding="utf-8")) if os.path.exists(ko) else None
        for n, x in enumerate(src):
            aid = str(x.get("arxiv_id"))
            if aid not in META:
                missing.append((aid, x.get("short_name")))
                continue
            y = tr[n] if tr and n < len(tr) and str(tr[n].get("arxiv_id")) == aid else x      # 한국어로 옮긴 것이 있으면 그것을 보여 준다 (줄 번호 · 판정용 값은 원본)
            korean += y is not x
            m = dict(META[aid])
            for k, c in OVERRIDE.get(aid, {}).items():
                m[k] = dict(v=c[0], s=c[1])
            m["id"] = "p" + aid.replace(".", "")
            m["arxiv"] = aid
            m["title"] = idx.get(aid, {}).get("title", x.get("short_name"))
            code = idx.get(aid, {}).get("code_url") or (x.get("code") or {}).get("value")
            m["code"] = code.split(" ; ")[0] if code and code.startswith("http") else None
            m["force"] = NEED[x["sensing"].get("needs_force_or_tactile")]
            m["model"] = NEED[x["skill_source"].get("needs_object_model")]
            m["bi"] = next((k for k, ids in BIMANUAL.items() if aid in ids), "한 팔")
            m["dp"] = "자율 정책" if m["group"] == "auto" else ("함" if aid in POLICY_YES else "안 함")
            m["f"] = {k: field(y.get(k)) for k in ("human_input", "robot", "assist_content", "precision", "selection", "completion_check", "horizon", "skill_source",
                                                   "sensing", "downstream_policy", "headline_numbers", "selection_evaluated", "limitations")}
            for k in m["f"]:                                                                  # 용어를 맞춘다
                if m["f"][k]:
                    for a, b in TERMS.items():
                        m["f"][k]["t"] = m["f"][k]["t"].replace(a, b)
            for k in m["f"]:                                                                  # 줄 번호는 원본 것을 쓴다
                if m["f"][k] and isinstance(x.get(k), dict):
                    m["f"][k]["l"] = [int(v) for v in (x[k].get("lines") or []) if str(v).isdigit()][:4]
            data.append(m)
    order = {g["id"]: i for i, g in enumerate(GROUPS)}
    keys = list(META)
    data.sort(key=lambda m: (order[m["group"]], keys.index(m["arxiv"])))
    html = open(os.path.join(ROOT, "compare_template.html"), encoding="utf-8").read()
    js = lambda o: json.dumps(o, ensure_ascii=False).replace("</", "<\\/")
    html = html.replace("/*DATA*/[]", js(data)).replace("/*GROUPS*/[]", js(GROUPS)).replace("/*RUNS*/[]", js(RUNS)).replace('/*TRUST*/""', js(TRUST))
    out = os.path.join(ROOT, "compare.html")
    open(out, "w", encoding="utf-8").write(html)
    print(f"[build] {out}: 논문 {len(data)} 편 (한국어 상세 {korean} 편), {os.path.getsize(out) // 1000} KB" + (f", META 에 없는 것 {missing}" if missing else ""))
    for c in ("c1", "c2", "c3", "c4"):
        print(f"  {c}: 함 {sum(1 for m in data if m[c]['v'] == 'y')}, 일부 {sum(1 for m in data if m[c]['v'] == 'p')}")
    print("  네 가지 모두:", [m["name"] for m in data if all(m[c]["v"] == "y" for c in ("c1", "c2", "c3", "c4"))])
    con = [m for m in data if m["c1"]["v"] == "y"]
    print(f"  접촉 구간을 돕는 {len(con)} 편: 힘 · 촉각 불필요 {[m['name'] for m in con if m['force'] == '불필요']}, 부품 모델 불필요 {[m['name'] for m in con if m['model'] == '불필요']}")


if __name__ == "__main__":
    main()
