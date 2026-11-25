# 04. AgileX PiPER 공식 사실 정리 (URDF / DH / piper_sdk / CAN / 이슈)

- 조사 기준일: 2026-11-25
- 출처 원칙: GitHub `agilexrobotics` 계정의 공식 repo 원본 파일 (raw 로 직접 읽음), PyPI metadata, GitHub issue (작성자와 maintainer 답변을 구분해 표기). 공식 user manual 은 원본 PDF 를 받지 못해 mirror 와 공식 계정 게시 이미지로 간접 확인했고 그 사실을 해당 항목에 표시했다.
- 표기: "원문값" = 소스에 적힌 그대로. "(변환)" = 단위 환산. "(우리 계산)" = 본 조사에서 계산한 값. "(추론)" = 근거 수치의 해석. "미확인 (unverified)" = 공식 원문을 직접 읽지 못함.
- 구성
  - 요약: 구현자가 먼저 알아야 할 사실, 소스 간 불일치, 미확인 목록
  - Part K: kinematic model (URDF variant, joint 표, flange/TCP, DH, 구조, 사양, MoveIt/IK 구현)
  - Part S: 소프트웨어 인터페이스 (piper_sdk, pyAgxArm, 제어 모드와 단위, feedback, FK, master/slave, CAN, firmware, issue)
- `03_retargeting.md` 가 참조하는 절 번호 (K.n, S.n) 는 이 문서의 절 번호다.

## 요약 1. 먼저 알아야 할 사실

| 주제 | 사실 | 상세 |
|---|---|---|
| URDF 선택 | firmware `< S-V1.6-3` 은 `piper_description_old.urdf`, `>= S-V1.6-3` 은 `piper_description.urdf` (piper_ros README). 두 파일의 차이는 joint2 pitch (-0.10095 → -0.1359 rad) 와 joint3 yaw (-1.759 → -1.7939 rad) 두 값, 각각 약 2 deg | K.1.2 |
| 최신 모델 repo | `agx_arm_urdf` (main, 2026-10-15): `piper/urdf/piper_description.urdf` (arm 만), `piper_with_gripper_description.xacro`. `flattened` branch 에 전개된 단일 `.urdf` | K.1, K.2.2 |
| Joint limit (agx_arm_urdf) | ±150, 0..180, -170..0, ±100, ±70, ±170 deg, velocity 5 rad/s. piper_ros 는 joint6 ±120 deg (2.0944 rad), joint6 velocity 3 | K.2 |
| Modified DH (신형) | d = [123, 0, 0, 250.75, 0, 91] mm, a = [0, 0, 285.03, -21.98, 0, 0] mm, alpha = [0, -π/2, 0, π/2, -π/2, π/2], theta offset = [0, -172.22, -102.78, 0, 0, 0] deg. 구형은 -174.22 / -100.78 deg. piper_sdk `piper_fk.py`, pyAgxArm `ROBOT_MDH_PRESET`, manual 표 이미지가 일치 | K.4, S.5.2 |
| `dh_is_offset` | SDK 생성자 default 0x01 (신형). 0x00 은 구형 DH | S.2.2, S.5.2 |
| 구조 | joint1 ⊥ joint2 교차, joint2 ∥ joint3 (0.28503 m), elbow offset 21.98 mm, 축 4-5-6 은 DH 상 한 점 교차 (URDF 상 0.088 mm 어긋남). wrist-center 분리형 closed-form IK 가 원리적으로 가능 (추론) | K.5 |
| Flange / TCP | flange = `link6`. 표준 PiPER URDF 에 TCP link 없음. 공식 소스의 TCP offset 은 0.13 / 0.1358 / 0.1425 / 0.145 m 로 통일되어 있지 않음 | K.3 |
| 사양 (Quick Start Manual V1.0, 2024.09, mirror 경유) | 6 DoF, payload 1.5 kg, 자중 4.2 kg, repeatability ±0.1 mm, working radius 626.75 mm, DC 24 V, CAN. gripper 0–70 mm, rated 40 N, max 50 N | K.6 |
| PyPI | `piper_sdk` stable 0.6.2 (2026-07-31), pre-release 0.7.0a1 (2026-10-14), Python >= 3.6, python-can >= 3.3.4, MIT | S.1 |
| Interface class | `C_PiperInterface` (legacy), `C_PiperInterface_V2` (firmware V1.5-2 이상), `C_PiperInterface_V3` (firmware 1.8-8 이상, 0.7.0a1 에만 있음) | S.2 |
| 단위 | `JointCtrl`: 0.001 deg. `EndPoseCtrl`: 0.001 mm, 0.001 deg (Euler 는 extrinsic xyz, R = Rz·Ry·Rx). `GripperCtrl`: 0.001 mm, 0.001 N·m | S.3 |
| 주기 | 문서에 최대 명령 주기 명시 없음. README 예제와 demo 는 0.005 s loop. issue #130 에서 OWNER 계정이 200 Hz feedback 은 controller 의 고유 한계이며 200 Hz 제어를 권장한다고 답변 | S.4.3 |
| FK / IK | SDK 에 FK 내장 (`EnableFkCal`, `GetFK`), IK solver 와 TCP API 는 없음. `EndPoseCtrl` 뒤의 controller IK 는 analytical, 현재 위치에 가장 가까운 해 선택, 다중해 근처에서 joint jump 가능 (maintainer 답변, #100, #96, #111). SDK soft joint limit 은 `EndPoseCtrl` 에 적용되지 않음 | S.5, S.9 |
| Master / slave | `MasterSlaveConfig(0xFA,0,0,0)` master, `0xFC` slave. master 는 제어 frame 만 송신하고 feedback 이 없으며 enable 불가. master → slave 전환에 전원 재투입 필요 | S.6 |
| CAN | driver `gs_usb`, bitrate 1000000 (변경 불가), can-utils / ethtool / iproute2 필요. 양팔은 USB port bus-info 로 구분해 이름 변경 (`can_muti_activate.sh` 의 `USB_PORTS`). 두 팔을 독립 제어하려면 USB-CAN 모듈 2개 필요 (#77) | S.7 |

## 요약 2. 소스 간 불일치 (코드 작성 시 주의)

- joint6 limit: piper_ros ±120 deg, agx_arm_urdf ±170 deg, SDK soft limit ±120 deg, pyAgxArm `constants.py` DEG preset ±180 deg (RAD preset 은 ±2.094396).
- manual 판에 따라 J4 ±106 / ±102 deg, J6 ±100 / ±120 deg. **2026-11-25 확인: AgileX 공식 제품 페이지가 연결하는 PIPER Product User Manual (EN)은 J4 ±102, J6 ±120 deg다.** flange에서 follower Gripper 끝까지는 140 mm(치수도). 상세는 LITERATURE_REVIEW_KR 6절.
- manual 의 joint range (J1 ±154, J2 0~195, J3 -175~0, J4 ±106, J5 ±75, J6 ±100 deg) 는 URDF limit 보다 대체로 넓고, URDF velocity 5 rad/s 는 manual 최대 속도 (180–225 deg/s) 보다 크다.
- piper_ros 의 일부 파일에 joint1 upper 가 `2.168` 로 적혀 있다 (다른 파일은 2.618).
- `INTERFACE_V2.MD` 는 `dh_is_offset` default 를 0 으로 적었으나 코드와 README 는 0x01.
- 문서는 2 deg offset 이 "j1-j2" 에 있다고 적었으나 FK 코드의 값은 joint2, joint3 에서 바뀐다.
- `GetFK` 단위: `INTERFACE_V2.MD` 는 0.001 mm / 0.001 deg, 코드 docstring 은 mm / deg.
- README 는 `can_muti_activate.sh` 의 `EXPECTED_CAN_COUNT` 를 언급하지만 그 변수는 `can_config.sh` 에만 있다. 배포된 `can_muti_activate.sh` 는 두 기본 port 를 모두 `can_arm2` 에 사상하고 있어 수정 없이는 중복 이름 검사에 걸린다 (script 논리를 읽은 결과이며 실행하지는 않음).
- questVR_ws 와 PikaAnyArm 에 동봉된 URDF 는 구형 (offset 없는) 수치다. `dual_piper`, agilex_arm_mujoco_sim MJCF, `piper_description_v100*.urdf` 는 구형 "v100" frame 계열이다. 신형 DH 와 섞어 쓰면 안 된다.
- gripper: agx_arm_urdf stroke 0.1 m 대 manual 70 mm. SDK `max_range_config` 는 0 / 70 / 100 mm.

## 요약 3. Teleoperation 과 관련된 주요 issue

| issue | 내용 | maintainer 답변 |
|---|---|---|
| piper_sdk #130 | feedback 이 200 Hz 로 고정, 200 Hz 초과 명령의 이득 없음 | OWNER: controller 의 고유 한계, 200 Hz 제어 권장 |
| piper_sdk #100, #96, #111 | `EndPoseCtrl` 의 IK 동작, soft limit 미적용, 팔이 비틀림 | controller IK 는 analytical, 가장 가까운 해 선택, 이전 해를 cache 하지 않음 |
| piper_sdk #120 | S-V1.8-6 에서 외부 torque 하에 보고된 joint 위치가 실제 자세와 어긋남 | 답변 없음 |
| piper_sdk #127 | 같은 Cartesian 궤적이 두 대에서 2–3 cm 어긋남 | 답변 없음 |
| piper_sdk #67 | MIT mode 에서 twitch | collaborator: firmware 1.7-6 이후 수정 |
| piper_sdk #83, pyAgxArm #17 | MIT → position mode 전환 bug | firmware 1.8-5 / 1.8-6 부근에서 수정 (두 답변의 경계가 다름) |
| piper_sdk #109 | bus-off 복구 없음 | `isOk()` 확인 권고뿐 |
| piper_sdk #77 | 양팔 독립 제어 | USB-CAN 모듈 2개 필요 |

전체 목록 (49건) 은 S.9.

## 요약 4. 확인하지 못한 항목

- PiPER User Manual 원본 PDF (판, 날짜, 쪽 번호). `AgileX-Robotics-all-products-user-manuals` repo 에는 SCOUT 2.0 PDF 만 있었다. DH 표와 joint range 표는 AgileX 공식 계정의 게시 이미지로만 확인했다.
- Quick Start Manual 수치의 원본 대조. PDF 직접 다운로드는 403 이었고 ManualsLib mirror 를 요약 도구로 읽었다. 요약 1 의 payload, repeatability, working radius, gripper force 가 여기에 해당한다.
- 공식 product page (429 / 403 으로 읽지 못함).
- arm 내부 controller rate, 지원 mounting 방향, 명령 대 feedback latency 수치.
- grasp center / finger tip 의 공식 치수와 "0.13 m" 의 물리적 의미.
- `agx_arm_urdf` 의 `piper` 가 요구하는 최소 firmware.
- 신형 frame 기준의 공식 bimanual URDF (찾지 못함).
- piper_sdk 의 공식 deprecation 여부, pyAgxArm 의 PyPI 이름과 version (시도한 이름은 모두 404).
- "MIT mode 는 firmware 1.7-3 필요" 라는 문장은 repo 에서 찾지 못했다. repo 는 MOVE M 을 "V1.5-2 이후" 에 묶는다.
- MOVE CPV 를 도입한 firmware (문서에 V1.6.5 와 V1.8-1 이 모두 나옴).
- adapter 가 candleLight 라는 공식 문장 (공식 표기는 `gs_usb` 뿐이고 candleLight, VID:PID 는 사용자 보고).
- serial 번호 기반 udev rule (문서 없음), 재부팅/재연결 후 CAN 활성화를 다시 해야 한다는 명시적 문장.
- `GetArmHighSpdInfoMsgs().pos` 의 단위 (같은 문서가 rad 와 0.001 rad 를 모두 적음).
- #120, #127, #34, #85 의 공식 원인 답변, firmware 공개 다운로드 위치 (maintainer 는 email 로 보낸다고 답변).
- USD 파일 내부 수치, piper_ros `foxy` / `humble_beta1` branch URDF, 일부 repo 의 HEAD commit 날짜 (API rate limit).
- 각 Part 끝의 미확인 목록 (K.9, S.10) 에 더 자세한 항목이 있다.

---

## Part K. AgileX PiPER 공식 kinematic model / URDF / DH / 하드웨어 사양 조사 노트

- 조사일: 2026-11-25. 대상: GitHub org `agilexrobotics` 의 공식 repo 원본 파일(raw.githubusercontent.com 으로 직접 읽음) + 공식 문서의 mirror.
- 표기 규칙
  - "원문값" = 소스 파일에 적힌 그대로의 숫자. "(변환)" = 본 노트에서 rad -> deg 등으로 환산한 값.
  - "(우리 계산)" = URDF origin 등으로부터 본 노트 작성 중 직접 계산한 값. 공식 수치가 아님.
  - "(추론)" = 근거 수치로부터의 해석. 공식 문장이 아님.
  - "미확인 (unverified)" = 공식 원문을 직접 읽지 못한 항목.
- 읽은 시점의 branch HEAD (GitHub API `commits?per_page=1` 로 확인)

| repo | branch | HEAD commit | commit date (UTC) |
|---|---|---|---|
| piper_ros | noetic | ac41fcb | 2026-03-04 |
| piper_ros | humble | 017ffef | 2025-12-16 |
| agx_arm_urdf | main | 680fa92 | 2026-10-15 |
| agx_arm_urdf | flattened | f1d16e7 | 2026-10-15 |
| piper_sdk | master | b847e53 | 2026-10-14 |
| pyAgxArm | default branch | d90e234 | 2026-10-15 |
| agx_arm_ros | ros2 | 747d072 | 2026-11-19 |
| QuestArmTeleop | default branch | 145b803 | 2026-08-18 |
| questVR_ws | default branch | 393a32b | 2026-03-11 |
| PikaAnyArm, agilex_arm_mujoco_sim, agx_arm_sim, piper_isaac_sim, dual_piper, Agilex-College | default branch | 미확인 (GitHub API rate limit 소진) | 미확인 |

---

### K.1 공식 URDF / xacro / MJCF / USD 위치와 variant

#### K.1.1 한눈에 보는 목록

| repo (branch) | 경로 | 내용 | 비고 |
|---|---|---|---|
| piper_ros (noetic, humble, foxy, humble_beta1) | `src/piper_description/urdf/piper_description.urdf` | PiPER + 2-finger gripper (joint1..6 + joint7/joint8) | "신형" DH (j2/j3 2 deg offset). firmware >= S-V1.6-3 용 (README) |
| piper_ros (noetic, humble) | `src/piper_description/urdf/piper_description_old.urdf` | 위와 동일 구조, joint2/joint3 origin rpy 만 다름 | firmware < S-V1.6-3 용 (README) |
| piper_ros (noetic, humble) | `src/piper_description/urdf/piper_no_gripper_description.urdf`, `piper_no_gripper_description_old.urdf` | gripper 없는 6축 arm | new/old 구분 동일 |
| piper_ros (noetic, humble) | `src/piper_description/urdf/piper_description.xacro`, `piper_no_gripper_description.xacro`, `piper_description_gazebo.xacro`, `piper_no_gripper_description_gazebo.xacro` | xacro / Gazebo 용 | MoveIt config 가 include 하는 것은 `.xacro` |
| piper_ros (humble 만) | `src/piper_description/urdf/piper_description_with_teach.urdf` | teaching pendant gripper(`teach_base`) 장착 모델 | finger joint origin z = 0.0795 |
| piper_ros (noetic 만) | `piper_description_v100.urdf`, `piper_description_v100_camera.urdf`, `piper_description_with_camera*.xacro`, `piper_description_left.xacro`, `piper_description_right.xacro` | 구형 "v100" frame convention 모델 (robot name `piper_camera`), namespace prefix 버전 | joint origin 체계가 완전히 다름 (K.2.5) |
| piper_ros (noetic, humble) | `src/piper_description/mujoco_model/piper_description.xml`, `piper_no_gripper_description.xml` | MJCF | body pos 는 신형 URDF 와 동일 |
| agx_arm_urdf (main) | `piper/urdf/piper_description.urdf` | 6축 arm only (link6 까지) | 2026-10 기준 최신. agx_arm_ros 의 submodule |
| agx_arm_urdf (main) | `piper/urdf/piper_with_gripper_description.xacro` | arm + `flange_link` + `gripper_base` + AGX gripper | `gripper` joint (총 개구폭) + mimic finger |
| agx_arm_urdf (main) | `piper/urdf/piper_with_left_revo2_description.xacro`, `piper_with_right_revo2_description.xacro` | arm + Revo2 dexterous hand | 범위 외 |
| agx_arm_urdf (main) | `piper_x/`, `piper_h/`, `piper_l/` 각각 `*_description.urdf`, `*_with_gripper_description.xacro`, `*_with_{left,right}_revo2_description.xacro` | PiPER-X / PiPER-H / PiPER-L variant | K.2.4 |
| agx_arm_urdf (main) | `agx_gripper/urdf/agx_gripper_description.urdf` | gripper 단독 | 주석: "Standalone gripper; mount the gripper_base root link to the robot flange." |
| agx_arm_urdf (flattened) | `piper/urdf/piper_with_gripper_description.urdf` (xacro 전개된 단일 URDF, mesh 는 `package://agx_arm_description/...`) | pinocchio 등에서 바로 로드 가능 | QuestArmTeleop 이 이 branch 를 사용 |
| agx_arm_urdf (relative) | `piper/urdf/piper_with_gripper_description.urdf` (mesh 경로가 `meshes/...` 상대경로) | ROS 없이 사용 | joint 수치는 main 과 동일 |
| agx_arm_sim | `agx_arm_description/urdf/piper_girpper_D435.urdf` (원문 철자 그대로), `piper_{h,l,x}_gripper_d435.urdf`, `agx_arm_description.urdf.xacro`, `teach_pendant.urdf.xacro`, `agx_arm_description/urdf/USD/piper_girpper_D435/*.usd`, `mujoco/agilex_arm/agilex_piper/piper.xml` | D435 장착 URDF, USD, MJCF, MoveIt2 config (`Moveit2/piper_gripper_moveit_config` 등) | |
| agilex_arm_mujoco_sim | `mujoco_control/agilex_piper_arm_description/urdf/agilex_piper_arm_macro.xacro`, `agilex_piper_gripper_macro.xacro`, `agilex_piper_arm_wi_gripper.urdf.xacro`, `flange_marco.xacro`; `mujoco_control/agilex_piper_mujoco/models/agilex_piper/piper.xml`, `piper_body.xml`, `scene.xml`; `agilex_arm_mujoco/agilex_arm/agilex_piper/piper.xml` | xacro macro (`tool0`, `tcp` link 정의 있음) + MJCF | MJCF 는 구형 v100 frame 기반 (K.2.5) |
| piper_isaac_sim | `USD/piper_v1.usd`, `USD/piper_v2.usd`, `USD/piper_h_v1.usd`, `USD/piper_l_v1.usd`, `USD/piper_x_v1.usd`; `piper_description/urdf/*.urdf` (piper_ros 사본), `piper_{h,l,x}_description/urdf/*.urdf` | Isaac Sim 용 USD | USD binary 내부 수치는 미확인 |
| dual_piper | `dual_piper/urdf/dual_piper.xacro`, `dual_piper.urdf`, `piper_fl.urdf`, `piper_fr.urdf` | 2-arm (fl/fr prefix) + slider/camera stand | 구형 v100 frame 기반 (K.2.6) |
| Agilex-College | `isaac_sim/agx_arm_IsaacLab/.../agx_description/agx_arm_urdf/piper/urdf/{piper_description.urdf,piper_gripper.urdf,piper_with_gripper_description.xacro}`, `.../piper/usd/piper.usd` | IsaacLab 용 사본 | 내부 수치 미확인 |
| questVR_ws, PikaAnyArm | `src/Piper_ros/src/piper_description/urdf/piper_description.urdf`, `piper/piper_ros/piper_description/urdf/piper_description.urdf` | piper_ros 사본 | **old (offset 없는) URDF 와 joint 수치가 같음** (K.7.3) |

출처
- https://github.com/agilexrobotics/piper_ros/tree/noetic/src/piper_description/urdf , https://github.com/agilexrobotics/piper_ros/tree/humble/src/piper_description/urdf
- https://github.com/agilexrobotics/agx_arm_urdf (README_EN.md 의 "Supported Models" 표; branch `main` / `flattened` / `relative`)
- https://github.com/agilexrobotics/agx_arm_sim , https://github.com/agilexrobotics/agilex_arm_mujoco_sim , https://github.com/agilexrobotics/piper_isaac_sim , https://github.com/agilexrobotics/dual_piper , https://github.com/agilexrobotics/Agilex-College

#### K.1.2 "old" vs "new" URDF 와 firmware (공식 README 원문)

piper_ros `README(EN).md` (noetic branch 25-36행, humble branch `README(EN).MD` 15-26행) "0 Note the URDF version" 절:

> "DH parameters before S-V1.6-3 firmware version are obtained by taking the contact limit of each joint as the initial coordinate"
> "DH parameters after S-V1.6-3 firmware version offset the coordinate system of j2 and j3 by 2 degrees"
> "The default URDF is now the latter"

| firmware version (원문) | urdf (원문) |
|---|---|
| current version < S-V1.6-3 | `piper_description_old.urdf` |
| current version >= S-V1.6-3 | `piper_description.urdf` |

- 출처: https://github.com/agilexrobotics/piper_ros/blob/noetic/README(EN).md , https://github.com/agilexrobotics/piper_ros/blob/humble/README(EN).MD
- 실제 파일 diff (K.2.3): old 와 new 는 joint2, joint3 의 origin rpy 두 값만 다르다.
- piper_sdk 의 대응 flag: `dh_is_offset` (0x00 = old, 0x01 = new, default 0x01). piper_sdk `README.MD` 377-378행: "dh_is_offset([0,1] -> default 0x01): Whether the dh parameter used is the new version of dh or the old version of dh. The old version is before S-V1.6-3, and the new version is after S-V1.6-3 firmware". (https://github.com/agilexrobotics/piper_sdk/blob/master/README.MD)
- agx_arm_urdf README 에는 old/new 구분 서술이 없다. `piper/urdf/piper_description.urdf` 의 joint2/joint3 rpy 는 신형(offset 적용) 값과 일치한다 (K.2.2). agx_arm_urdf 가 어느 firmware 이상을 요구하는지에 대한 문장은 README 에서 찾지 못함 -> 미확인.

---

### K.2 Joint 표 (URDF 원문)

모든 revolute joint 의 axis 는 child frame 의 `0 0 1` (z). rad 값은 원문값, deg 는 (변환).

#### K.2.1 piper_ros `piper_description.urdf` (with gripper, 신형) -- noetic branch

출처: https://github.com/agilexrobotics/piper_ros/blob/noetic/src/piper_description/urdf/piper_description.urdf (robot name `piper`)

| joint | type | parent -> child | origin xyz (m) | origin rpy (rad) | axis | lower / upper (원문) | lower / upper (변환, deg) | velocity | effort |
|---|---|---|---|---|---|---|---|---|---|
| base_to_dummy | fixed | dummy_link -> base_link | 0 0 0 | 0 0 0 | - | - | - | - | - |
| joint1 | revolute | base_link -> link1 | 0 0 0.123 | 0 0 0 | 0 0 1 | -2.618 / 2.618 rad | -150.0 / 150.0 | 5 | 100 |
| joint2 | revolute | link1 -> link2 | 0 0 0 | 1.5708 -0.1359 -3.1416 | 0 0 1 | 0 / 3.14 rad | 0 / 179.909 | 5 | 100 |
| joint3 | revolute | link2 -> link3 | 0.28503 0 0 | 0 0 -1.7939 | 0 0 1 | -2.967 / 0 rad | -169.997 / 0 | 5 | 100 |
| joint4 | revolute | link3 -> link4 | -0.021984 -0.25075 0 | 1.5708 0 0 | 0 0 1 | -1.745 / 1.745 rad | -99.981 / 99.981 | 5 | 100 |
| joint5 | revolute | link4 -> link5 | 0 0 0 | -1.5708 0 0 | 0 0 1 | -1.22 / 1.22 rad | -69.901 / 69.901 | 5 | 100 |
| joint6 | revolute | link5 -> link6 | 8.8259E-05 -0.091 0 | 1.5708 0 0 | 0 0 1 | -2.0944 / 2.0944 rad | -120.0 / 120.0 | 3 | 100 |
| joint6_to_gripper_base | fixed | link6 -> gripper_base | 0 0 0 | 0 0 0 | - | - | - | - | - |
| joint7 | prismatic | gripper_base -> link7 | 0 0 0.1358 | 1.5708 0 0 | 0 0 1 | 0 / 0.035 m | - | 1 | 10 |
| joint8 | prismatic | gripper_base -> link8 | 0 0 0.1358 | 1.5708 0 -3.1416 | 0 0 -1 | -0.035 / 0 m | - | 1 | 10 |

- velocity 단위는 URDF 규약상 rad/s (revolute), m/s (prismatic). 5 rad/s = 286.479 deg/s, 3 rad/s = 171.887 deg/s (변환).
- joint7/joint8 에 `<mimic>` tag 는 없다 (piper_ros URDF 에서는 두 finger 가 독립 prismatic joint).
- TCP / ee link 는 정의되어 있지 않다. 마지막 link 는 `link6` -> `gripper_base` -> `link7`, `link8`.

branch / 파일 간 차이 (joint block 실제 diff 결과)

| 파일 | noetic `piper_description.urdf` 대비 차이 |
|---|---|
| humble `piper_description.urdf` | `dummy_link` / `base_to_dummy` 없음. 나머지 9개 joint 는 수치 동일 |
| noetic `piper_description.xacro` | joint1 parent 가 `arm_base` (원문). `base_to_dummy` 없음 |
| humble `piper_description.xacro`, `piper_description_gazebo.xacro` | `fixed_base_joint` (world -> base_link) 추가. 나머지 동일 |
| noetic `piper_description_gazebo.xacro` | `fixed_base_joint` 추가, joint1 upper = `2.168` (원문값; 다른 파일은 2.618) |
| piper_isaac_sim `piper_description/urdf/piper_description.urdf` | joint1 upper = `2.168` (원문값), `base_to_dummy` 없음 |
| humble `piper_description_with_teach.urdf` | `joint6_to_teach_base` (link6 -> teach_base, xyz 0 0 0), joint7/joint8 parent = `teach_base`, origin xyz `0 0 0.0795` (limit 0..0.035 / -0.035..0 동일) |

주의: `2.168` rad (= 124.217 deg, 변환) 은 `2.618` 의 자리 바뀜으로 보이지만 (추론), 공식 문서에 설명은 없다. joint1 limit 을 코드에 넣을 때 파일별로 확인 필요.

#### K.2.2 agx_arm_urdf `piper_description.urdf` + `piper_with_gripper_description.xacro` (main branch, 최신)

출처
- https://github.com/agilexrobotics/agx_arm_urdf/blob/main/piper/urdf/piper_description.urdf (robot name `piper`)
- https://github.com/agilexrobotics/agx_arm_urdf/blob/main/piper/urdf/piper_with_gripper_description.xacro
- 전개된 단일 파일: https://github.com/agilexrobotics/agx_arm_urdf/blob/flattened/piper/urdf/piper_with_gripper_description.urdf (12 joints, 수치 동일함을 diff 로 확인)

| joint | type | parent -> child | origin xyz (m) | origin rpy (rad) | axis | lower / upper (원문) | (변환, deg) | velocity | effort | mimic |
|---|---|---|---|---|---|---|---|---|---|---|
| world_to_base_link | fixed | world -> base_link | 0 0 0 | 0 0 0 | - | - | - | - | - | - |
| joint1 | revolute | base_link -> link1 | 0 0 0.123 | 0 0 0 | 0 0 1 | -2.6179938 / 2.6179938 | -150.0 / 150.0 | 5 | 100 | - |
| joint2 | revolute | link1 -> link2 | 0 0 0 | 1.5707963 -0.1357866 -3.1415926 | 0 0 1 | 0 / 3.1415926 | 0 / 180.0 | 5 | 100 | - |
| joint3 | revolute | link2 -> link3 | 0.28503 0 0 | 0 0 -1.7938494 | 0 0 1 | -2.9670597 / 0 | -170.0 / 0 | 5 | 100 | - |
| joint4 | revolute | link3 -> link4 | -0.02198 -0.25075 0 | 1.5707963 0 0 | 0 0 1 | -1.7453292 / 1.7453292 | -100.0 / 100.0 | 5 | 100 | - |
| joint5 | revolute | link4 -> link5 | 0 0 0 | -1.5707963 0 0 | 0 0 1 | -1.2217304 / 1.2217304 | -70.0 / 70.0 | 5 | 100 | - |
| joint6 | revolute | link5 -> link6 | 8.8259E-05 -0.091 0 | 1.5707963 0 0 | 0 0 1 | -2.9670597 / 2.9670597 | -170.0 / 170.0 | 5 | 100 | - |
| flange_joint | fixed | link6 -> flange_link | 0 0 0 | 0 0 0 | - | - | - | - | - | - |
| gripper_base_joint | fixed | flange_link -> gripper_base | 0 0 0.0045 | 0 0 0 | - | - | - | - | - | - |
| gripper | prismatic | gripper_base -> gripper_link | 0 0 0 | 0 0 0 | 0 0 1 | 0 / 0.1 m | - | 3 | 10 | - |
| gripper_joint1 | prismatic | gripper_base -> gripper_link1 | 0 0 0.138 | 1.5707963 0 0 | 0 0 1 | 0 / 0.05 m | - | 3 | 10 | joint=`gripper`, multiplier 0.5, offset 0.0 |
| gripper_joint2 | prismatic | gripper_base -> gripper_link2 | 0 0 0.138 | 1.5707963 0 -3.1415926 | 0 0 -1 | -0.05 / 0 m | - | 3 | 10 | joint=`gripper`, multiplier -0.5, offset 0.0 |

- `gripper` joint 는 "총 개구폭" 을 나타내는 가상 prismatic joint 이고 실제 finger 는 mimic 으로 따라간다. agx_arm_ros `README_EN.md` 692행: "Only the `gripper` joint (total opening width, range [0, 0.1] m) is exposed externally. `gripper_joint1`/`gripper_joint2` are internal mimic joints in the URDF". (https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/README_EN.md)
- link mass (원문 `<mass value>`): base_link 1.02, link1 0.71, link2 1.16, link3 0.5, link4 0.38, link5 0.383, link6 0.01655408133, flange_link 0.04, gripper_base 0.45, gripper_link1 0.025, gripper_link2 0.025 (kg). arm 부분 합 (base_link..link6) = 4.170 kg (우리 계산; 1.02+0.71+1.16+0.5+0.38+0.383+0.0166). manual 의 Weight 4.2KG 과 비슷한 수준이나 동일 값은 아님.

piper_ros (K.2.1) 대비 agx_arm_urdf 의 차이 요약

| 항목 | piper_ros `piper_description.urdf` | agx_arm_urdf `piper` |
|---|---|---|
| 수치 자릿수 | rpy 4자리 (1.5708, -0.1359, -1.7939) | 7자리 (1.5707963, -0.1357866, -1.7938494) |
| joint4 origin x | -0.021984 | -0.02198 |
| joint2 upper | 3.14 | 3.1415926 |
| joint6 limit | +-2.0944 (120 deg) | +-2.9670597 (170 deg) |
| joint6 velocity | 3 | 5 |
| link6 -> gripper_base | 0 0 0 | flange_link 경유, z +0.0045 |
| finger joint origin z (gripper_base 기준) | 0.1358 | 0.138 |
| finger stroke (각 finger) | 0.035 m | 0.05 m |
| finger joint 이름 | joint7 / joint8 (mimic 없음) | gripper_joint1 / gripper_joint2 (mimic) + `gripper` |
| root | dummy_link (noetic) | world |

- agx_arm_urdf 의 -0.1357866 rad = -7.78 deg, -1.7938494 rad = -102.78 deg (변환). 이는 piper_sdk DH 의 theta offset -172.22 deg, -102.78 deg 와 정확히 대응한다 (-172.22 = -180 + 7.78; 우리 계산). K.4 참조.

#### K.2.3 no-gripper URDF 와 old URDF (piper_ros)

출처: https://github.com/agilexrobotics/piper_ros/blob/noetic/src/piper_description/urdf/piper_no_gripper_description.urdf , `piper_no_gripper_description_old.urdf`, `piper_description_old.urdf` (humble branch 동일 경로)

`piper_no_gripper_description.urdf` (noetic): joint1..joint6 의 origin / axis / effort 는 K.2.1 과 동일하며, `gripper_base`, joint7, joint8 가 없다. 다른 점만 표로 정리.

| 파일 | joint1 limit (원문) | joint6 velocity | joint2 rpy | joint3 rpy | root |
|---|---|---|---|---|---|
| noetic `piper_no_gripper_description.urdf` | -2.618 / **2.168** | 3 | 1.5708 -0.1359 -3.1416 | 0 0 -1.7939 | dummy_link |
| noetic `piper_no_gripper_description.xacro`, `_gazebo.xacro` | -2.618 / 2.618 | 3 | 동일 | 동일 | world (`fixed_base_joint`) |
| humble `piper_no_gripper_description.urdf` | -2.618 / 2.618 | **5** | 동일 | 동일 | base_link |
| noetic `piper_no_gripper_description_old.urdf` | -2.618 / 2.168 | 3 | 1.5708 **-0.10095** -3.1416 | 0 0 **-1.759** | base_link |
| noetic `piper_description_old.urdf` (with gripper) | -2.618 / 2.168 | 3 | 1.5708 -0.10095 -3.1416 | 0 0 -1.759 | base_link |
| humble `piper_description_old.urdf` | -2.618 / 2.618 | 3 | 1.5708 -0.10095 -3.1416 | 0 0 -1.759 | base_link |

old vs new 차이 (원문값과 변환)

| joint | old rpy 성분 | new rpy 성분 | 차이 (우리 계산) |
|---|---|---|---|
| joint2 pitch | -0.10095 rad (-5.784 deg) | -0.1359 rad (-7.7865 deg) | -2.0025 deg |
| joint3 yaw | -1.759 rad (-100.7833 deg) | -1.7939 rad (-102.7829 deg) | -1.9996 deg |

즉 README 의 "offset the coordinate system of j2 and j3 by 2 degrees" 가 URDF 에서는 joint2 origin pitch 와 joint3 origin yaw 의 약 2 deg 변화로 구현되어 있다. link 길이(origin xyz)는 old/new 동일.

#### K.2.4 PiPER-X / PiPER-H / PiPER-L (agx_arm_urdf main)

출처: https://github.com/agilexrobotics/agx_arm_urdf/blob/main/piper_x/urdf/piper_x_description.urdf , `piper_h/urdf/piper_h_description.urdf`, `piper_l/urdf/piper_l_description.urdf`. 모두 axis `0 0 1`, effort 100, velocity 5.

| joint | piper (기준) origin xyz / rpy | piper_h | piper_l | piper_x |
|---|---|---|---|---|
| joint1 | 0 0 0.123 / 0 0 0 | 동일 | 동일 | 0 0 0.123 / 0 0 3.1415926 |
| joint2 | 0 0 0 / 1.5707963 -0.1357866 -3.1415926 | 동일 | 동일 | 0 0 0 / -1.5707963 -3.005806 -3.1415926 |
| joint3 | 0.28503 0 0 / 0 0 -1.7938494 | 동일 | 0.33823 0 0 / 0 0 -1.7938494 | 0.28503 0 0 / 0 0 2.8380798 |
| joint4 | -0.02198 -0.25075 0 / 1.5707963 0 0 | -0.02198 -0.25575 0 / 동일 | -0.02301 -0.32075 0 / 동일 | 0.27364 0 0 / 0 0 0.0806342 |
| joint5 | 0 0 0 / -1.5707963 0 0 | 동일 | 동일 | 0.07466 0 0 / -1.5707963 1.5707963 0 |
| joint6 | 8.8259E-05 -0.091 0 / 1.5707963 0 0 | 0 -0.0963 0 / 동일 | 0 -0.091 0 / 동일 | 0 -0.035 0 / 1.5707963 0 0 |

| joint limit (rad, 원문) | piper | piper_h | piper_l | piper_x |
|---|---|---|---|---|
| joint1 | +-2.6179938 | 동일 | 동일 | 동일 |
| joint2 | 0 / 3.1415926 | 동일 | 동일 | 동일 |
| joint3 | -2.9670597 / 0 | 동일 | 동일 | 동일 |
| joint4 | +-1.7453292 (100 deg) | +-2.3561944 (135 deg) | +-2.2165681 (127 deg) | +-1.553343 (89 deg) |
| joint5 | +-1.2217304 (70 deg) | +-1.5620696 (89.5 deg) | +-1.5620696 (89.5 deg) | +-1.553343 (89 deg) |
| joint6 | +-2.9670597 (170 deg) | 동일 | 동일 | 동일 |

- `piper_x_with_gripper_description.xacro` 는 `gripper_base_joint` rpy 가 `0 0 1.5707963` (piper/h/l 은 `0 0 0`). 나머지 gripper joint 수치는 동일.
- PiPER-X 는 joint4 축이 joint3 과 평행 (joint4 origin rpy 가 yaw 만 존재) 한 다른 kinematic 구조다 (추론; pyAgxArm MDH 의 alpha4 = 0 과 일치, K.4.3). 본 연구의 대상이 표준 PiPER 라면 혼용 금지.

#### K.2.5 구형 "v100" frame 모델 (참고: 값이 다르므로 혼용 금지)

출처: https://github.com/agilexrobotics/piper_ros/blob/noetic/src/piper_description/urdf/piper_description_v100.urdf (robot name `piper_camera`), `piper_description_with_camera.xacro`, `piper_description_left.xacro` (namespace prefix `${namespace}/`), agilex_arm_mujoco_sim 의 `piper.xml` / `piper_body.xml`, dual_piper 의 `piper_fl.urdf` / `piper_fr.urdf`.

| joint | parent -> child | origin xyz | origin rpy | limit | velocity |
|---|---|---|---|---|---|
| joint1 | arm_base -> link1 | 0 0 0.123 | 0 0 -1.5708 | -2.618 / 2.618 | 3 |
| joint2 | link1 -> link2 | 0 0 0 | 1.5708 -0.034907 -1.5708 | 0 / 3.14 | 3 |
| joint3 | link2 -> link3 | 0.28358 0.028726 0 | 0 0 0.06604341 | -2.697 / 0 | 3 |
| joint4 | link3 -> link4 | -0.24221 0.068514 0 | -1.5708 0 1.3826 | -1.832 / 1.832 | 3 |
| joint5 | link4 -> link5 | 0 0 0 | 1.5708 0 0 | -1.22 / 1.22 | 3 |
| joint6 | link5 -> link6 | 0 0.091 0.0014165 | -1.5708 -1.5708 0 | -3.14 / 3.14 | 3 |
| joint7 | link6 -> link7 (prismatic) | 0 0 0.13503 | 1.5708 0 1.5708 | 0 / 0.05 (axis 0 0 -1) | 1 |
| joint8 | link6 -> link8 (prismatic) | 0 0 0.13503 | -1.5708 0 1.5708 | -0.05 / 0 (axis 0 0 1) | 1 |

- `piper_description_v100_camera.urdf` 는 추가로 `hand_camera_joint` (link6 -> hand_cam, xyz `0.0 0.075 0.03`, rpy `0 -0.3 1.57`).
- v100 은 gripper_base link 가 없고 finger 가 link6 에 직접 붙는다. link6 frame 의 방향도 신형과 다르다 (joint6 rpy `-1.5708 -1.5708 0`).
- sqrt(0.28358^2 + 0.028726^2) = 0.28503 (우리 계산) 이므로 link 길이는 같고 frame 부착 방식만 다른 것으로 보인다 (추론).
- piper_ros MJCF (`mujoco_model/piper_description.xml`) 의 actuator `ctrlrange` 는 joint3 `-2.697 0`, joint4 `-1.832 1.832`, joint6 `-3.14158 3.14158`, joint7 `0 0.0475` 로 v100 계열 수치가 남아 있고, 같은 파일의 joint `range` 는 신형 URDF 값(joint3 `-2.967 0`, joint4 `-1.745 1.745`, joint6 `-2.0944 2.0944`, joint7 `0 0.035`, joint1 `-2.618 2.168`)이다. 한 파일 안에서 불일치.

#### K.2.6 dual-arm 모델 (dual_piper)

출처: https://github.com/agilexrobotics/dual_piper/blob/HEAD/dual_piper/urdf/dual_piper.xacro , `piper_fl.urdf`, `piper_fr.urdf`, `dual_piper.urdf`

| joint | type | parent -> child | origin xyz | origin rpy |
|---|---|---|---|---|
| base_to_piper_fl | fixed | base_link -> fl_base_link | 0.0075 -0.285 0.01 | 0.0 0.0 0.0 |
| base_to_piper_fr | fixed | base_link -> fr_base_link | 0.0075 0.285 0.0 | 0.0 0.0 0.0 |
| slider_joint | fixed | base_link -> slider_link | -0.086 0 0.609 | 0 0 0 |
| camera_joint | fixed | slider_link -> camera_link | 0.045412 0 -0.014554 | 0 0.87267 0 |

- 각 arm (`fl_`/`fr_` prefix) 은 K.2.5 의 v100 frame 계열이며 일부 값이 또 다르다: joint2 rpy `1.5708 0 -1.5708`, joint3 rpy `0 0 0.10095`, finger limit `0 / 0.04`, `-0.04 / 0`.
- README 는 ROS noetic 에서 `roslaunch dual_piper display_xacro.launch` 로 표시하는 방법만 설명한다. 이 모델은 특정 dual-arm stand (arm 간 y 간격 0.57 m; 우리 계산 0.285 x 2) 의 표시용이며 신형 DH 와 맞지 않으므로 IK 용 모델로 쓰기에는 부적합 (추론).
- 신형 frame 기준의 공식 bimanual URDF (agx_arm_urdf 계열) 는 찾지 못함 -> 미확인 (agx_arm_urdf main tree, agx_arm_ros ros2 tree 확인).

---

### K.3 Flange vs TCP

#### K.3.1 URDF 에 정의된 frame

| 모델 | flange 에 해당하는 frame | gripper mount | finger joint origin | TCP / ee link |
|---|---|---|---|---|
| piper_ros `piper_description.urdf` | `link6` (joint6 origin = link5 기준 `8.8259E-05 -0.091 0`, rpy `1.5708 0 0`; z 축이 joint6 회전축) | `joint6_to_gripper_base`: link6 -> gripper_base, xyz `0 0 0`, rpy `0 0 0` | joint7 / joint8: gripper_base 기준 xyz `0 0 0.1358` | **없음** |
| piper_ros `piper_description_with_teach.urdf` (humble) | `link6` | link6 -> teach_base, `0 0 0` | `0 0 0.0795` | 없음 |
| agx_arm_urdf `piper_with_gripper_description.xacro` | `link6` (+ 동일 위치의 `flange_link`, mass 0.04) | `gripper_base_joint`: flange_link -> gripper_base, xyz `0 0 0.0045` | gripper_joint1 / gripper_joint2: gripper_base 기준 `0 0 0.138` | URDF 자체에는 **없음**. agx_arm_ros 가 `tcp_link` 를 추가 (K.3.2) |
| agilex_arm_mujoco_sim `agilex_piper_arm_macro.xacro` + `agilex_piper_gripper_macro.xacro` | `tool0` (link6 -> tool0, xyz `0 0 0`, rpy `0 0 0`; 주석 "Tool0 Link - Standard tool mounting point") | tool0 -> gripper_base | joint7 / joint8: `0 0 0.1358` | **`tcp` link 있음**: `tcp_joint` gripper_base -> tcp, xyz `0 0 ${tcp_offset}`, `tcp_offset` property = `0.1358` |

- agx_arm_ros 문서가 flange 를 `link6` 으로 명시: TCP_OFFSET_EN.md "you to see all coordinate frames (including the flange `link6`/`link7`)" (link7 은 7축 Nero 용), agx_arm.srdf.xacro: `flange_link` property = `'link7' if arm_type == 'nero' else 'link6'`.
- finger 의 운동 방향 (우리 계산; URDF origin rpy 와 axis 로부터): joint7 은 origin rpy (1.5708, 0, 0) + axis (0 0 1) 이므로 gripper_base (= link6) frame 의 -y 방향으로, joint8 은 값이 음수 범위이므로 +y 방향으로 이동한다. 즉 link6 frame 에서 **approach 축 = +z, 개폐 축 = y**.
- link6 에서 finger joint origin 까지의 z 거리 (우리 계산): piper_ros 0.1358 m; agx_arm_urdf 0.0045 + 0.138 = 0.1425 m. 후자는 agx_arm_ros 문서의 예시 `tcp_offset` 0.1425 와 일치.

#### K.3.2 공식 코드/문서에 등장하는 TCP offset 값 (읽은 것만)

| 값 (원문) | 기준 frame | 출처 파일 | 원문 맥락 |
|---|---|---|---|
| `[0.0, 0.0, 0.1425, 0.0, 0.0, 0.0]` ([x,y,z m, rx,ry,rz rad]) | flange (`link6`) -> `tcp_link` | agx_arm_ros `docs/tcp_offset/TCP_OFFSET_EN.md` | "Display tcp_link at the gripper tip, 0.1425m in front of link6" (arm_type:=piper effector_type:=agx_gripper) |
| default `[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]` | flange -> TCP | agx_arm_ros `README_EN.md` 205, 264, 311행 | "`tcp_offset`: Tool Center Point (TCP) offset relative to the flange center"; "When non-zero, a `tcp_link` TF frame is published automatically" |
| `tool_offset = (0, 0, 0.145)` (m) | "J6 좌표계" | piper_sdk `piper_sdk/demo/V2/piper_read_tcp_pose.py` (`demo/V3/` 에도 동명 파일 존재; V3 내용은 미확인) | 주석 "Z轴偏移145mm"; docstring "TCP coordinates in J6 coordinate system"; SDK 의 end pose (X,Y,Z 0.001 mm, RX,RY,RZ 0.001 deg, "XYZ rotation order", R = Rz*Ry*Rx) 에 회전 적용 후 더함 |
| `tool_translation_xyz: [0.0, 0.0, 0.13]` (m), `tool_pre_rot_rpy: [0.0, 0.0, 0.0]` | joint6 -> TCP ("joint6 -> TCP 的平移偏置") | QuestArmTeleop `src/oculus_reader/config/arm_ik_pose_node.piper.yaml` | pinocchio frame `ee` 를 joint6 아래에 추가. URDF = `agx_arm_urdf/piper/urdf/piper_with_gripper_description.urdf` |
| `create_transformation_matrix(0, 0, 0, 0, -1.57, 0)` 다음 `create_transformation_matrix(0.13, 0.0, 0.0, 0, 0, 0)` 을 곱함 (주석 "第六轴到末端夹爪坐标的变换矩阵") | joint6 -> `ee` | questVR_ws `src/oculus_reader/scripts/teleop_single_piper.py` 96-98행 | Ry(-1.57) 후 x 로 0.13 이므로 link6 의 +z 방향 0.13 m 지점에, x 축이 approach 방향이 되도록 회전된 frame (우리 계산/해석) |
| `gripper_xyzrpy` default `[0.19, 0.0, 0.0, 0.0, 0.0, 0.0]` (앞에 `create_transformation_matrix(0, 0, 0, 0, -1.57, 0)` 적용) | joint6 -> `ee` | PikaAnyArm `piper/pika_remote_piper/scripts/piper_IK.py`, `piper_FK.py`, `forward_inverse_kinematics.py` | Pika gripper 장착 기준 값으로 보임 (추론). 표준 PiPER gripper 값이 아님 |
| `tcp_offset` = `0.1358` | gripper_base -> `tcp` | agilex_arm_mujoco_sim `mujoco_control/agilex_piper_arm_description/urdf/agilex_piper_gripper_macro.xacro` 11행 | "Tool Center Point (TCP) joint" |
| d6 = `0.211` (FK DH 의 6번째 row) | - | Agilex-College `piper/piper_kinematics/include/piper_forward_kinematics.hpp` | 같은 org 의 다른 소스는 d6 = 0.091. 차이 0.12 m 는 tool 길이를 포함시킨 것으로 보임 (추론; 파일에 설명 없음) |
| `np.array([0.0, 0.0, 0.0])`, `quaternion_from_euler(0, 0, 0)` | joint6 -> `ee` | piper_ros noetic `src/piper/scripts/piper_pinocchio/piper_pinocchio.py` 54-63행 | 즉 ee = link6 (flange) 그대로 |

정리
- 공식 소스 안에서도 gripper TCP 의 z offset 은 0.13 / 0.1358 / 0.1425 / 0.145 m 로 통일되어 있지 않다. 각각 "어디를 TCP 로 보는가" (finger joint origin, finger 끝, grasp center) 의 정의가 다르고 그 정의를 명시한 문서는 TCP_OFFSET_EN.md 의 "at the gripper tip" 한 문장뿐이다.
- "0.13 m" 는 실제로 QuestArmTeleop yaml 과 questVR_ws script 에서 확인했다. 그 물리적 의미(grasp center 인지)는 소스에 적혀 있지 않다 -> 미확인.
- finger pad 중심(grasp center)의 공식 치수는 찾지 못함 -> 미확인. 실측 또는 mesh 로 확인 필요.

#### K.3.3 agx_arm_ros 의 `tcp_link` 구현

출처: https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/src/agx_arm_moveit/config/agx_arm.urdf.xacro 28-34행

```xml
<!-- TCP link: fixed offset from flange for MoveIt planning target -->
<link name="tcp_link" />
<joint name="tcp_joint" type="fixed">
  <parent link="${flange_link}" />
  <child link="tcp_link" />
  <origin xyz="$(arg tcp_offset_xyz)" rpy="$(arg tcp_offset_rpy)" />
</joint>
```

- default `tcp_offset_xyz` = `0 0 0`, `tcp_offset_rpy` = `0 0 0`.
- `display.launch.py` 는 tcp_offset 이 non-zero 일 때 flange frame -> `tcp_link` static TF 를 publish 한다 (`src/agx_arm_description/launch/display.launch.py` 165-178행).
- agx_arm_ctrl 은 `/feedback/tcp_pose` (`geometry_msgs/PoseStamped`) 를 `pub_rate` (default 200 Hz) 로 publish 한다 (README_EN.md 262, 589, 631행).

---

### K.4 Link 길이 / DH parameter

#### K.4.1 piper_sdk FK source (공식 SDK)

출처: https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/kinematics/piper_fk.py , class `C_PiperForwardKinematics(dh_is_offset: Literal[0x00, 0x01] = 0x01)`

- 단위: a, d 는 mm; alpha, theta 는 rad. 주석: "_a: link lengths, _alpha: link twists, _theta: joint angles, _d: link offsets".
- 각 link 변환은 `__LinkTransformtion(alpha, a, theta, d)` 로 계산하며 행렬 원소는
  `[cos t, -sin t, 0, a; sin t cos al, cos t cos al, -sin al, -sin al * d; sin t sin al, cos t sin al, cos al, cos al * d; 0 0 0 1]`.
  파일에 convention 이름은 적혀 있지 않으나, 이 형태는 pyAgxArm 이 "Modified Denavit-Hartenberg" 로 명명한 행렬(K.4.3)과 동일하다 = Craig 의 modified DH (추론: 행렬 형태 비교).
- 관절각 적용: `c_theta = cur_j[i] + self._theta[i]`.

`dh_is_offset == 0x00` (old, firmware < S-V1.6-3)

| i | a (mm) | alpha (rad) | theta offset (원문 식) | d (mm) |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | 123 |
| 2 | 0 | -PI/2 | -PI * 174.22 / 180 | 0 |
| 3 | 285.03 | 0 | -100.78 / 180 * PI | 0 |
| 4 | -21.98 | PI/2 | 0 | 250.75 |
| 5 | 0 | -PI/2 | 0 | 0 |
| 6 | 0 | PI/2 | 0 | 91 |

`init_pos = [55.0, 0.0, 205.0, 0.0, 85.0, 0.0]` ("unit xyz-mm, rpy-degree")

`dh_is_offset == 0x01` (new, default; 주석 "if j2, j3 offset 2 deg")

| i | a (mm) | alpha (rad) | theta offset (원문 식) | d (mm) |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | 123 |
| 2 | 0 | -PI/2 | -PI * 172.22 / 180 | 0 |
| 3 | 285.03 | 0 | -102.78 / 180 * PI | 0 |
| 4 | -21.98 | PI/2 | 0 | 250.75 |
| 5 | 0 | -PI/2 | 0 | 0 |
| 6 | 0 | PI/2 | 0 | 91 |

`init_pos = [56.128, 0.0, 213.266, 0.0, 85.0, 0.0]`

- 두 표의 차이는 theta offset 두 값뿐: joint2 -174.22 -> -172.22 deg, joint3 -100.78 -> -102.78 deg.
- `CalFK(cur_j)` 는 joint 각(rad)을 받아 link1..link6 각각의 `[x, y, z (mm), r, p, y (deg)]` 를 반환한다. 마지막 원소가 link6 (flange) pose.
- piper_sdk 에는 IK 구현이 없다 (`piper_sdk/kinematics/` 에 `piper_fk.py` 만 존재; master tree 확인).

#### K.4.2 User manual 의 DH 표 (간접 확인)

- 공식 user manual PDF 원본은 입수하지 못했다 (K.6 참조). 대신 AgileX 공식 계정 (`Agilex_Robotics`) 이 2026-02-12 에 Open Robotics Discourse 에 올린 글 "Piper Arm Kinematics Implementation" 이 "The modified DH parameter table and joint limits of the PIPER arm can be found in the AgileX PIPER user manual" 이라며 manual 의 표 이미지를 싣고 있고, 그 이미지를 직접 열어 읽었다.
  - 출처 (official-web, 공식 계정 게시물): https://discourse.openrobotics.org/t/piper-arm-kinematics-implementation/52479 (이미지 `upload://gpywLqeVaLTq1r6lp0vzynjCevE.png`)

이미지 제목 "Modified DH" (원문 그대로 전사)

| Link | d | a | alpha | theta (offset) |
|---|---|---|---|---|
| 1 | 123 | 0 | 0 | 0 |
| 2 | 0.0 | 0.0 | -pi/2 | -172.22/180*pi |
| 3 | 0.0 | 285.03 | 0 | -102.78/180*pi |
| 4 | 250.75 | -21.98 | pi/2 | 0 |
| 5 | 0 | 0 | -pi/2 | 0 |
| 6 | 91 | 0.0 | pi/2 | 0 |

- 단위 표기는 이미지에 없으나 piper_sdk 와 수치가 같으므로 mm (추론).
- 이 표는 piper_sdk `dh_is_offset=0x01` 표와 완전히 일치한다.
- manual 의 판(version)/쪽 번호는 미확인.

#### K.4.3 pyAgxArm (신규 공식 SDK) 의 MDH preset

출처: https://github.com/agilexrobotics/pyAgxArm/blob/HEAD/pyAgxArm/api/constants.py (`ROBOT_MDH_PRESET`), https://github.com/agilexrobotics/pyAgxArm/blob/HEAD/pyAgxArm/utiles/mdh_kinematics.py

- convention 명시 (mdh_kinematics.py docstring): "Modified Denavit-Hartenberg forward kinematics. Convention for each link i (parameters d, a, alpha, theta_offset): ^{i-1}T_i = R_x(alpha) * T_x(a) * R_z(theta) * T_z(d) with theta = q_i + theta_offset and joint variable q_i in radians."
- constants.py 주석: "每个元素为 (d, a, alpha, theta_offset)，单位: m / rad".

`"piper"` (원문값)

| i | d (m) | a (m) | alpha (rad) | theta_offset (rad) | theta_offset (변환, deg) |
|---|---|---|---|---|---|
| 1 | 0.123 | 0.0 | 0.0 | 0.0 | 0 |
| 2 | 0.0 | 0.0 | -1.5707963267948966 | -3.0058060377846343 | -172.22 |
| 3 | 0.0 | 0.28502999999999995 | 0.0 | -1.793849405199772 | -102.78 |
| 4 | 0.25075 | -0.02198 | 1.5707963267948966 | 0.0 | 0 |
| 5 | 0.0 | 0.0 | -1.5707963267948966 | 0.0 | 0 |
| 6 | 0.091 | 0.0 | 1.5707963267948966 | 0.0 | 0 |

variant (원문값; alpha 는 +-1.5707963267948966 을 +-pi/2 로 줄여 표기)

| i | piper_h (d, a, alpha, theta_offset) | piper_l | piper_x |
|---|---|---|---|
| 1 | (0.123, 0.0, 0.0, 0.0) | (0.123, 0.0, 0.0, 0.0) | (0.123, 0.0, 0.0, 3.141592653589793) |
| 2 | (0.0, 0.0, -pi/2, -3.0058060377846343) | (0.0, 0.0, -pi/2, -3.0058060377846343) | (0.0, 0.0, +pi/2, 0.13578661580515886) |
| 3 | (0.0, 0.28502999999999995, 0.0, -1.793849405199772) | (0.0, 0.33823000000000003, 0.0, -1.793849405199772) | (0.0, 0.28502999999999995, 0.0, 2.8380798966679794) |
| 4 | (0.25575, -0.02198, +pi/2, 0.0) | (0.32075, -0.023010000000000003, +pi/2, 0.0) | (0.0, 0.27364, 0.0, 0.08063421144213803) |
| 5 | (0.0, 0.0, -pi/2, 0.0) | (0.0, 0.0, -pi/2, 0.0) | (0.0, 0.07465999999999999, -pi/2, 1.5707963267948966) |
| 6 | (0.0963, 0.0, +pi/2, 0.0) | (0.091, 0.0, +pi/2, 0.0) | (0.03526, 0.0, +pi/2, 0.0) |

- pyAgxArm 에는 old (offset 없는) DH preset 이 없다. `piper` preset = piper_sdk `dh_is_offset=0x01` 과 동일 값.
- piper_x 의 d6: MDH preset `0.03526` vs URDF joint6 origin `0 -0.035 0` -> 0.26 mm 불일치 (원문값 비교).
- pyAgxArm 의 joint limit preset (같은 파일, `ROBOT_JOINT_LIMIT_PRESET_RAD` / `_DEG`): piper = joint1 [-2.617994, 2.617994] ([-150.0, 150.0] deg), joint2 [0.0, 3.141593] ([0.0, 180.0]), joint3 [-2.967060, 0.0] ([-170.0, 0.0]), joint4 [-1.745330, 1.745330] ([-100.0, 100.0]), joint5 [-1.221730, 1.221730] ([-70.0, 70.0]), joint6 [-2.967060, 2.967060] ([-170.0, 170.0]). rad, deg 모두 원문값. agx_arm_urdf 의 limit 과 일치.

#### K.4.4 Agilex-College `piper_kinematics` (공식 org 의 tutorial 코드)

출처: https://github.com/agilexrobotics/Agilex-College/tree/HEAD/piper/piper_kinematics (`include/piper_forward_kinematics.hpp`). README 는 원 저장소로 개인 계정 `vanstrong12138/Piper_kinematics` 도 함께 링크한다 (tutorial 성격).

`enum DHType { STANDARD, MODIFIED }`, 배열 순서 `[alpha, a, d, theta_offset]`, 단위 m / rad (원문값)

| Joint | STANDARD ("标准DH参数") | MODIFIED ("改进DH参数") |
|---|---|---|
| 1 | {-M_PI/2, 0, 0.123, 0} | {0, 0, 0.123, 0} |
| 2 | {0, 0.28503, 0, -172.22/180*M_PI} | {-M_PI/2, 0, 0, -172.22/180*M_PI} |
| 3 | {M_PI/2, -0.021984, 0, -102.78/180*M_PI} | {0, 0.28503, 0, -102.78/180*M_PI} |
| 4 | {-M_PI/2, 0, 0.25075, 0} | {M_PI/2, -0.021984, 0.25075, 0} |
| 5 | {M_PI/2, 0, 0, 0} | {-M_PI/2, 0, 0, 0} |
| 6 | {0, 0, **0.211**, 0} | {M_PI/2, 0, **0.211**, 0} |

- 같은 내용의 Discourse 게시물(K.4.2 의 글) 코드 블록에서는 6번째 row 의 d 가 `0.091` 이다 (modified: `{M_PI/2, 0, 0.091, 0}`, standard: `{0, 0, 0.091, 0}`). repo 의 `0.211` 은 0.091 + 0.12 (우리 계산) 로, tool 길이를 포함한 값으로 보인다 (추론).
- 이 헤더의 standard DH 는 "modified -> standard 변환 규칙"으로 만든 것이라고 글에 적혀 있다. 공식 SDK / manual 이 제공하는 것은 modified DH 뿐이다.

#### K.4.5 URDF 와 DH 의 정합성 (우리 계산)

아래는 모두 **URDF origin 에서 계산한 값 (우리 계산)** 이며 공식 수치가 아니다. (순수 Python 으로 URDF chain FK 와 MDH FK 를 구현해 비교.)

| 비교 | 결과 |
|---|---|
| q = 0 에서 link6 위치, agx_arm_urdf `piper` | x = 56.135 mm, y = 0.0, z = 213.178 mm, rpy = (0, 85.0, 0) deg |
| q = 0, piper_ros 신형 URDF | (56.142, 0.0, 213.193) mm, rpy = (-0.002, 85.004, -0.003) deg |
| q = 0, piper_ros old URDF | (54.963, 0.0, 203.318) mm, pitch 85.001 deg |
| q = 0, piper_sdk MDH `dh_is_offset=1` / pyAgxArm `piper` | (56.128, 0.0, 213.266) mm, rpy = (0, 85.0, 0) deg -> SDK 의 `init_pos = [56.128, 0.0, 213.266, 0.0, 85.0, 0.0]` 과 일치 |
| q = 0, piper_sdk MDH `dh_is_offset=0` | (54.953, 0.0, 203.387) mm, pitch 85.0 deg (SDK `init_pos` 는 [55.0, 0.0, 205.0, 0.0, 85.0, 0.0] 으로 반올림된 값) |
| 무작위 q 200개 (각 joint +-1 rad), agx_arm_urdf vs pyAgxArm MDH | 최대 위치 차 0.088 mm, 회전행렬 차 0 (소수 6자리) |
| piper_ros 신형 URDF vs SDK MDH(offset=1) | 최대 위치 차 0.112 mm |
| piper_ros old URDF vs SDK MDH(offset=0) | 최대 위치 차 0.096 mm |

해석 (추론)
- URDF 의 link6 frame 과 MDH 의 frame 6 은 0.1 mm 수준에서 같은 frame 이다 (회전 포함). 따라서 SDK 가 보고하는 end pose 와 URDF `link6` pose 는 직접 비교할 수 있다.
- 남는 약 0.09 mm 차이는 URDF joint6 origin 의 x = `8.8259E-05` m (MDH 에는 a6 = 0) 에서 온다.
- URDF origin 으로부터의 link 치수 (우리 계산): base -> joint1/2 축 교점 높이 0.123 m; joint2 -> joint3 거리 0.28503 m; joint3 -> joint4 origin 거리 sqrt(0.021984^2 + 0.25075^2) = 0.251712 m (elbow offset 각 atan2(0.021984, 0.25075) = 5.01 deg); joint5 -> link6 origin 0.091 m.
- 285.03 + 250.75 + 91 = 626.78 mm (우리 계산) 으로 manual 의 "Working Radius 626.75mm" 와 0.03 mm 차이다. 즉 manual 의 reach 는 flange(link6 origin) 기준, gripper 미포함 값으로 보인다 (추론).

---

### K.5 Kinematic 구조 (URDF 근거 + 추론)

근거: K.2.1 / K.2.2 의 origin, axis (모든 joint axis = child frame z).

| 축 쌍 | URDF 근거 | 결론 (추론) |
|---|---|---|
| joint1 - joint2 | joint2 origin xyz `0 0 0` (link1 기준), rpy roll 1.5708 | 두 축이 한 점(base 위 z = 0.123 m)에서 **직교 교차** |
| joint2 - joint3 | joint3 origin xyz `0.28503 0 0`, rpy `0 0 -1.7939` (yaw 만) | **평행**, 축간 거리 0.28503 m (MDH alpha3 = 0, a3 = 285.03 과 일치) |
| joint3 - joint4 | joint4 origin xyz `-0.021984 -0.25075 0`, rpy `1.5708 0 0` | **직교하지만 교차하지 않음**: joint4 축은 link3 frame 의 -y 방향이고 joint3 축에서 x 로 0.021984 m 떨어져 있음 (elbow offset; MDH a4 = -21.98) |
| joint4 - joint5 | joint5 origin xyz `0 0 0`, rpy `-1.5708 0 0` | 한 점에서 **직교 교차** |
| joint5 - joint6 | joint6 origin xyz `8.8259E-05 -0.091 0`, rpy `1.5708 0 0` | 직교. joint6 축(link5 frame 의 -y 방향 직선, x = 8.8259e-05)은 joint4/5 교점에서 **0.088 mm** 벗어남 |

Spherical wrist 여부 (추론)
- 공식 modified DH (piper_sdk, pyAgxArm, manual 이미지) 에서는 a5 = a6 = 0, d5 = 0 이므로 축 4, 5, 6 이 한 점(wrist center)에서 만나는 **이상적인 spherical wrist** 이다. wrist center 는 flange(link6 origin)에서 link6 의 -z 방향으로 d6 = 0.091 m.
- URDF (piper_ros 와 agx_arm_urdf `piper`) 에서는 joint6 origin x = 8.8259E-05 m 때문에 0.088 mm 의 어긋남이 있다. agx_arm_urdf 의 `piper_h`, `piper_l` 은 이 값이 0 이라 정확히 교차한다.
- 따라서 Pieper 조건(연속 3축이 한 점에서 교차)을 DH 모델 기준으로 만족하고, wrist center 분리 방식의 closed-form IK 가 원리적으로 적용 가능하다. joint2 와 joint3 이 평행이고 elbow offset(a4 = -21.98 mm)이 있으므로 위치부는 "평면 2-link + offset" 형태가 된다.
- 실제로 Agilex-College `piper_kinematics/include/piper_analytical_ik.hpp` 가 `calculateWristCenter` (p_target - d6 * z_6) -> `solveArmJoints` -> `solveWristJoints` 순서의 analytical IK 를 구현하고 있다 (같은 repo 에 damped least squares Jacobian IK `piper_jacobian_ik.hpp`, yaik 기반 `piper_ik_node_use_yaik.cpp` 도 있음). 이 구현의 정확도/검증 결과는 확인하지 않음 -> 미확인.
- 주의: joint5 가동 범위가 +-70 deg (agx) 또는 manual 기준 +-75 deg 로 좁고, joint2 는 0..180 deg, joint3 은 -170..0 deg 의 단방향 범위이므로 closed-form 해 8개 중 limit 안에 들어오는 가지는 일부뿐이다 (추론).
- zero 자세(q = 0)에서 flange 는 base 기준 (56.1, 0, 213.2) mm, pitch 85 deg (K.4.5, 우리 계산) -- 팔을 접은 자세이며 "곧게 편" 자세가 아니다.

---

### K.6 공식 사양 (manual / product page)

#### K.6.1 입수 상황

| 문서 | 상태 |
|---|---|
| PiPER User Manual (DH 표와 joint range 표가 실린 판) | **원본 PDF 미확인 (unverified)**. AgileX GitHub `AgileX-Robotics-all-products-user-manuals` repo 에는 SCOUT 2.0 manual PDF 만 있고 PiPER manual 은 없음 (tree 확인). 표 일부는 AgileX 공식 계정 Discourse 글의 이미지로 간접 확인 (K.4.2, K.6.3) |
| "PiPER Robotic Arm Quick Start User Manual", V 1.0, 2024.09 (AgileX Robotics, 12쪽) | 원본 PDF 직접 다운로드 실패 (cdn.robotshop.com, manuals.plus 가 403). ManualsLib mirror 의 page 11, 12 를 WebFetch 요약 모델을 통해 읽음 -> 수치는 mirror 경유이며 요약 모델이 "label 과 value 를 순서로 짝지었다" 고 밝혔으므로 **원본 대조 필요** |
| 공식 product page https://global.agilex.ai/products/piper | HTTP 429 / 403 으로 **읽지 못함 -> 미확인** |

#### K.6.2 Quick Start User Manual V1.0 (2024.09) p.11 "Technical specifications" (ManualsLib mirror 경유)

출처: https://www.manualslib.com/manual/3642177/Agilex-Piper.html?page=11 (AgileX 문서의 third-party mirror)

| Item | Specification (mirror 에서 읽은 값) |
|---|---|
| Degrees of Freedom | 6 |
| Effective Load | 1.5KG |
| Weight | 4.2KG |
| Repeatability | +-0.1mm (mirror 표기 "±.0.1mm") |
| Working Radius | 626.75mm |
| Standard Power Supply Voltage | DC24V (Min: 24V, Max: 26V) |
| Power Consumption | Max Power <= 120W, Comprehensive Power <= 40W |
| Material | Aluminum Alloy Frame, Plastic Shell |
| Controller | Integrated |
| Communication Method | CAN |
| Control Method | Teach by Dragging / Offline Trajectory / API / Host Computer |
| External Interfaces | Power Interface x1, CAN Interface x1 |
| Base Installation Size | 70mm x 70mm x M5 x 4 |
| Working Environment | Temperature: -20 to 50 C, Humidity: 25%-85%, Non-condensing |
| Noise | <60dB |
| Joint Motion Range | J1: +-154 deg; J2: 0~195 deg; J3: -175~0 deg; J4: -106~106 deg; J5: -75~75 deg; J6: +-100 deg |
| Joint Max Speed | J1: 180 deg/s; J2: 195 deg/s; J3: 180 deg/s; J4: 225 deg/s; J5: 225 deg/s; J6: 225 deg/s |

- 같은 쪽의 주석: "The above data are test results of the AgileX robotics arm in a controlled testing environment. Results may vary under different environments and usage methods."
- 보조 확인 (third-party distributor, Weston Robot 문서 https://westonrobot.github.io/docs-legacy/_sources/robot_user_guide/agilex/piper.rst.txt): Degree of Freedom 6, Payload 1.5 kg, Weight 4.2kg, Repeatability +-0.1mm, Reach 626mm, Input Voltage DC 24V, Controller Integrated, Communication CAN, Base Installation Dimensions 70mm x 70mm (M5 x 4). 위 표와 정합.
- Controller rate: manual 에서 제어 주기 수치는 확인하지 못함 -> 미확인. (ROS driver 측 수치: agx_arm_ros `pub_rate` default 200 Hz, CAN baud rate 1000000 bps -- README_EN.md 262, 1137행. 이는 driver 의 publish rate 이지 arm 내부 controller rate 가 아님.)
- Mounting: manual p.8 "Base installation" 절이 있다는 것만 확인. 설치 방향(천장/벽면 등) 지원 여부 문장은 읽지 못함 -> 미확인. (pyAgxArm firmware_reference.md 에 Piper 전용 API 로 `set_installation_pos` 가 언급됨.)

#### K.6.3 Gripper / teaching pendant (Quick Start Manual p.12, mirror 경유)

출처: https://www.manualslib.com/manual/3642177/Agilex-Piper.html?page=12

| 항목 | Two-finger gripper (optional) | Teaching device (optional) |
|---|---|---|
| Weight | 500 g | 550 g |
| Accuracy | +-0.5 mm | +-0.5 mm |
| Opening distance | 0-70 mm | 0-70 mm |
| Rated clamping force | 40 N | 40 N (force control, force feedback) |
| Max clamping force | 50 N | 50 N (force control, force feedback) |
| Power supply voltage | DC 24 V | DC 24 V |
| Power consumption | Max <= 50 W; comprehensive <= 30 W | 동일 |
| Contact surface material | Rubber | Rubber |
| Communication | CAN | CAN |
| Installation | Flange mount | Flange mount |

- URDF 와의 대응: piper_ros URDF 는 finger 당 stroke 0.035 m (joint7 0..0.035, joint8 -0.035..0) -> 합 0.070 m (우리 계산) 으로 manual 의 0-70 mm 와 일치. agx_arm_urdf 는 `gripper` 0..0.1 m (finger 당 0.05 m) 로 manual 의 70 mm 보다 넓다. agx_arm_ros README 도 "range [0, 0.1] m" 이라고 적고 있어, 신형 AGX gripper 의 사양이 다른 것인지 URDF 여유값인지는 미확인.
- agx_arm_ros README_EN.md 949행의 gripper 제어 범위: "Target width (m), range: [0.0, 0.1]", "Target force (N), range: [0.5, 3.0], default: 1.0". manual 의 clamping force 40 N / 50 N 과 수치 체계가 다르다 (원문 그대로 기록; 관계는 미확인).

#### K.6.4 Joint range / speed: manual vs URDF 불일치

| joint | Quick Start V1.0 p.11 (mirror) | "user manual" 이미지 (AgileX Discourse 글, 중국어 표 "关节运动范围") | piper_ros URDF (변환, deg) | agx_arm_urdf / pyAgxArm (deg) | piper_ros MoveIt max_velocity |
|---|---|---|---|---|---|
| J1 | +-154 | +-154 | +-150.0 (일부 파일 upper 124.2) | +-150.0 | 5 rad/s |
| J2 | 0 ~ 195 | 0 ~ 195 | 0 ~ 179.9 | 0 ~ 180.0 | 5 |
| J3 | -175 ~ 0 | -175 ~ 0 | -170.0 ~ 0 | -170.0 ~ 0 | 5 |
| J4 | -106 ~ 106 | -102 ~ 102 | +-99.98 | +-100.0 | 5 |
| J5 | -75 ~ 75 | -75 ~ 75 | +-69.9 | +-70.0 | 5 |
| J6 | +-100 | +-120 | +-120.0 | +-170.0 | 3 (with gripper) / 5 |

- manual 판에 따라 J4 (106 vs 102), J6 (100 vs 120) 값이 다르다. 두 값 모두 간접 확인이므로 최종 인용 전에 원본 manual 대조 필요.
- URDF limit 은 manual 의 기계적 범위보다 대체로 4~15 deg 좁게(software limit 성격) 잡혀 있고 (추론), J6 만 agx_arm_urdf 에서 +-170 deg 로 manual 값보다 넓다.
- 속도: manual 의 J1 180, J2 195, J3 180, J4-J6 225 deg/s 에 비해 URDF velocity 5 rad/s = 286.5 deg/s (변환) 는 manual 최대속도보다 크다. IK/retargeting 의 속도 제한에는 manual 값을 쓰는 편이 안전하다 (추론).
- AgileX Discourse 글의 코드 (`limits`) 는 manual 이미지 값을 그대로 사용: J1 +-154, J2 0..195, J3 -175..0, J4 +-102, J5 +-75, J6 +-120 (deg).

---

### K.7 MoveIt config 와 공식 IK / teleop 구현

#### K.7.1 piper_ros MoveIt config

출처: https://github.com/agilexrobotics/piper_ros/tree/noetic/src/piper_moveit (`piper_with_gripper_moveit/config/`, `piper_no_gripper_moveit/config/`), humble branch 동일 경로. noetic 은 `moveit-1.1.11` 소스를 repo 에 포함.

| 항목 | noetic with_gripper | noetic no_gripper | humble with_gripper | humble no_gripper |
|---|---|---|---|---|
| SRDF 파일 | `piper_description.srdf` | `piper_description.srdf` | `piper.srdf` | `piper.srdf` |
| group `arm` | chain base_link -> **link6** | chain base_link -> link6 | chain base_link -> link6 | chain base_link -> link6 |
| group `gripper` | chain gripper_base -> link7 | - | chain gripper_base -> link7 | - |
| group `piper` | chain base_link -> link7 | - | - | - |
| `<end_effector>` tag | 없음 | 없음 | 없음 | 없음 |
| virtual_joint | `virtual_joint` fixed, world -> base_link | 없음 | 없음 | 없음 |
| group_state | arm `zero` (all 0); gripper `close` joint7 = 0, `open` joint7 = 0.035; piper `zero` (joint4 = -0.009, joint5 = -0.003) | `zero`; `ready` (joint3 = -1.5) | `zero`; `open` 0.035; `close` 0 | `zero` |
| kinematics.yaml | arm / gripper / piper 모두 `kdl_kinematics_plugin/KDLKinematicsPlugin`, search_resolution 0.005, timeout 0.005 | arm: KDL, 0.005, 0.005 | arm, gripper: KDL, 0.005, 0.005 | arm: KDL |
| joint_limits.yaml max_velocity | joint1-5: 5, joint6: 3, joint7: 1 | joint1-6: 5 | joint1-5: 5.0, joint6: 3.0, joint7: 1.0 | joint1-6: 5.0 |
| has_acceleration_limits / max_acceleration | false / 0 (전 joint) | false / 0 | false / 0 | false / 0 |
| default scaling factor | velocity 0.1, acceleration 0.1 | 동일 | 동일 | 동일 |
| cartesian limits | `cartesian_limits.yaml`: max_trans_vel 1, max_trans_acc 2.25, max_trans_dec -5, max_rot_vel 1.57 | (동일 파일 존재) | `pilz_cartesian_limits.yaml`: 1.0, 2.25, -5.0, 1.57 | (동일 파일 존재) |
| URDF include (humble `piper.urdf.xacro`) | - | - | `$(find piper_description)/urdf/piper_description.xacro` | `.../piper_no_gripper_description.xacro` |

- 즉 piper_ros MoveIt 의 planning tip link 는 `link6` (flange) 이고 TCP 개념이 없다.

#### K.7.2 agx_arm_ros / agx_arm_sim MoveIt2 config

| 항목 | agx_arm_ros `src/agx_arm_moveit/config/` (ros2 branch) | agx_arm_sim `Moveit2/piper_gripper_moveit_config/config/` |
|---|---|---|
| group `arm` | chain base_link -> **tcp_link** (`agx_arm.srdf.xacro`) | joint1..joint6 + chain base_link -> link6 (`piper.srdf`) |
| gripper group | group `gripper`: links gripper_base, gripper_link1, gripper_link2 + joint `gripper`; `passive_joint` gripper_joint1, gripper_joint2 | group `gripper`: joints gripper_joint1, gripper_joint2 |
| end_effector | `gripper_eef`: parent_link `tcp_link`, group `gripper`, parent_group `arm` | 없음 |
| group_state | `gripper_open` gripper = 0.1, `gripper_half` 0.05, `gripper_close` 0.0 | `open` gripper_joint1 = 0.05, gripper_joint2 = -0.05; `close` 0 / 0; arm `zero` |
| kinematics.yaml | arm: `kdl_kinematics_plugin/KDLKinematicsPlugin`, 0.005, 0.005 | arm: KDL, 0.005, 0.005 |
| joint_limits.yaml | joint1..joint7: max_velocity 5.0, has_acceleration_limits true, max_acceleration 5.0; `gripper`: max_velocity 1.0, max_acceleration 1.0; scaling 0.1 / 0.1 | joint1..6: max_velocity 5.0; gripper_joint1/2: 3.0; has_acceleration_limits false (max_acceleration 1.0 기재); scaling 0.1 / 0.1 |

출처: https://github.com/agilexrobotics/agx_arm_ros/tree/ros2/src/agx_arm_moveit/config , https://github.com/agilexrobotics/agx_arm_sim/tree/HEAD/Moveit2/piper_gripper_moveit_config/config

#### K.7.3 공식 repo 의 IK / teleoperation 구현 목록

| repo / 파일 | IK 방식 / library | 사용 URDF | end-effector frame | 비고 |
|---|---|---|---|---|
| piper_ros (noetic) `src/piper/scripts/piper_pinocchio/piper_pinocchio.py` (+ `piper_control.py`, `README.MD`) | pinocchio + casadi (`pinocchio.casadi`), IPOPT; cost = 20 * (sumsqr(1.0 * pos_error) + sumsqr(0.1 * ori_error)) + 0.01 * sumsqr(q); self-collision check | `piper_description/urdf/piper_description.urdf`, joint7/joint8 lock (`buildReducedRobot`) | frame `ee` = joint6, translation `[0.0, 0.0, 0.0]`, 회전 identity -> **flange** | README: pinocchio 3.6.0 (conda `tv` env, python 3.9), meshcat, casadi. topic `/pin_pos_cmd` (`piper_msgs/PosCmd`) |
| QuestArmTeleop `src/oculus_reader/scripts/arm_ik_pose_node.py`, `config/arm_ik_pose_node.piper.yaml`, `arm_ik_pose_node.piper_x.yaml` | pinocchio + casadi + IPOPT (ROS 2 node); error = `log6(oMf[ee]^-1 * T_target)`; weight w_pos 2.0, w_ori 2.0, w_reg 0.01, w_smooth 0.1; ipopt_max_iter 50, ipopt_tol 1.0e-4 | `agx_arm_description` / `agx_arm_urdf/piper/urdf/piper_with_gripper_description.urdf` (agx_arm_urdf `flattened` branch; README 43행), locked_joints `gripper_base_joint`, `gripper_joint1`, `gripper_joint2` | `ee_parent_joint: "joint6"`, `tool_pre_rot_rpy: [0.0, 0.0, 0.0]`, `tool_translation_xyz: [0.0, 0.0, 0.13]` | Meta Quest controller pose -> `/delta_pose` -> IK -> `/control/joint_states`. README: pinocchio 3.2.0. `enable_collision_check: false` (default) |
| questVR_ws `src/oculus_reader/scripts/teleop_single_piper.py`, `teleop_double_piper.py` | pinocchio + casadi + IPOPT (ROS 1); weight_position 1.0, weight_orientation 0.1 | 동봉 `src/Piper_ros/src/piper_description/urdf/piper_description.urdf` -- joint2 rpy `1.5708 -0.10095 -3.1416`, joint3 rpy `0 0 -1.759` 로 **old (offset 없는) URDF 와 동일** | `ee` = joint6 * [Ry(-1.57)] * [x 0.13] | README: pinocchio 3.2.0, casadi 3.6.7. `teleop_double_piper.py` 가 **양팔 teleop 예제** |
| PikaAnyArm `piper/pika_remote_piper/scripts/forward_inverse_kinematics.py` (class `Arm_FK`, `Arm_IK`), `piper_IK.py`, `piper_FK.py`, `teleop_piper_publish.py` | pinocchio + casadi | 동봉 `piper/piper_ros/piper_description/urdf/piper_description.urdf` (**old URDF 와 동일 수치**), `-lift.urdf` 옵션 | `ee` = joint6 * [Ry(-1.57)] * `gripper_xyzrpy` (default `[0.19, 0, 0, 0, 0, 0]`) | Pika (handheld gripper) teleop |
| Agilex-College `piper/piper_kinematics/` (`piper_forward_kinematics.hpp`, `piper_jacobian_ik.hpp`, `piper_analytical_ik.hpp`, `src/piper_ik_node.cpp`, `src/piper_ik_node_use_yaik.cpp`) | Eigen 기반: DH FK, damped least squares Jacobian IK (max_iterations 100, position_tolerance 1e-5, orientation_tolerance 1e-3, lambda 0.1), analytical IK (wrist center 분리), yaik 생성 코드 | DH table (K.4.4) | DH frame 6 (repo 의 d6 = 0.211) | tutorial. README 가 개인 repo `vanstrong12138/Piper_kinematics` 도 링크 |
| agilex_arm_mujoco_sim `mujoco_control/cartesian_controllers/` (`cartesian_controller_base/src/IKSolver.cpp` 등) | cartesian_controllers (forward-dynamics 기반 Cartesian controller) 패키지 포함 | `agilex_piper_arm_wi_gripper.urdf.xacro` (`tool0`, `tcp` link) | end-effector link 설정값은 읽지 않음 -> 미확인 | |
| pyAgxArm firmware S-V1.8-8 이상 | arm firmware 내장 IK 결과 조회 `get_ik_joint_angles` ("IK feedback CAN 0x2AA / 0x2AB / 0x2AC; after move_p only") | - | firmware 의 end pose (flange; tcp_offset 설정 시 TCP) | `docs/piper/firmware_reference.md`. solver 종류는 비공개 -> 미확인 |
| agx_arm_kinematics | README 한 줄 (`# agx_arm_ik`) 뿐, 코드 없음 | - | - | tree 확인: 파일 1개 |
| robotic_arm_kinematics | **Nero 7-DoF** arm-angle 해석 IK (`nero_ik/ik_solver.py`) 만 존재. PiPER parameter 없음 | - | - | README 는 Nero 전용 |
| handeye_calibration_ros | `readme.md`, `readme_cn.md` 만 받아 확인했으며 IK / pinocchio / TCP 관련 서술 없음 | - | - | calibration 이 어떤 frame 을 쓰는지는 미확인 |
| Agilex_Pipers | README 한 줄 (`# Agilex_pipers`) 뿐 | - | - | |

teleop 참고 구현으로서의 주의점
- questVR_ws, PikaAnyArm 은 offset 없는 old URDF 를 동봉하고 있으므로, firmware >= S-V1.6-3 인 arm 에 그대로 쓰면 joint2/joint3 에 약 2 deg 의 모델 오차가 생긴다 (추론; URDF diff 근거는 K.2.3). 최신 QuestArmTeleop 은 agx_arm_urdf (신형) 를 사용한다.
- pinocchio 기반 공식 구현은 모두 "gripper joint 를 lock 한 reduced model + joint6 아래에 `ee` operational frame 추가 + casadi/IPOPT 최적화" 라는 같은 패턴이다.

---

### K.8 IK / retargeting 구현자를 위한 요약 (근거는 위 절)

1. firmware >= S-V1.6-3 이면 신형 모델을 쓴다: piper_ros `piper_description.urdf` 또는 agx_arm_urdf `piper/urdf/piper_description.urdf` (+ `piper_with_gripper_description.xacro`, 단일 파일이 필요하면 `flattened` branch 의 `.urdf`). SDK 측은 `dh_is_offset=0x01`. (K.1.2)
2. 신형 URDF `link6` = modified DH frame 6 = flange. q = 0 에서 (56.128, 0, 213.266) mm, pitch 85 deg (SDK `init_pos`), URDF 와 약 0.1 mm 이내 일치 (우리 계산). (K.4.5)
3. Modified DH (m, rad): d = [0.123, 0, 0, 0.25075, 0, 0.091], a = [0, 0, 0.28503, -0.02198, 0, 0], alpha = [0, -pi/2, 0, pi/2, -pi/2, pi/2], theta offset = [0, -172.22 deg, -102.78 deg, 0, 0, 0]. (K.4.1 - K.4.3)
4. joint2 // joint3, 축 4-5-6 은 DH 상 한 점 교차 (URDF 상 0.088 mm 오차) -> wrist-center 분리형 closed-form IK 가능, elbow offset 21.98 mm 존재. (K.5)
5. TCP 는 URDF 에 없다. link6 +z 방향으로 0.13 (Quest teleop), 0.1358 (piper_ros finger joint origin, mujoco_sim `tcp`), 0.1425 (agx_arm_ros 문서 "gripper tip"), 0.145 (piper_sdk demo) m 가 공식 소스에 혼재. 개폐 축은 link6 y. grasp center 는 실측 필요. (K.3)
6. joint limit 은 소스마다 다르다. 보수적으로는 agx_arm_urdf / pyAgxArm 값 (+-150, 0..180, -170..0, +-100, +-70, +-170 deg) 과 piper_ros 의 joint6 +-120 deg 중 좁은 쪽을 쓰고, 실제 firmware limit 은 arm 에서 읽어 확인. (K.2, K.6.4)

---

### K.9 미확인 (unverified) 항목 목록

| 항목 | 찾아본 곳 | 상태 |
|---|---|---|
| PiPER User Manual 원본 PDF (판, 날짜, DH 표 / spec 표의 쪽 번호) | `AgileX-Robotics-all-products-user-manuals` repo tree (SCOUT 2.0 PDF 만 존재), piper_ros / piper_sdk / agx_arm_ros README 의 링크, web 검색 | 미확인. DH 표와 joint range 표는 AgileX 공식 계정 Discourse 글의 이미지로만 확인 |
| Quick Start User Manual V1.0 (2024.09) 의 spec 수치 원본 대조 | cdn.robotshop.com PDF (403), manuals.plus (403), ManualsLib page 11 / 12 (WebFetch 요약 경유) | mirror + 요약 모델 경유. label-value 짝이 요약 모델의 추정이므로 원본 대조 필요 |
| 공식 product page (global.agilex.ai/products/piper) 의 사양 | WebFetch (HTTP 429 반복), curl (403) | 미확인 |
| manual 판별 J4 (+-106 vs +-102), J6 (+-100 vs +-120) 중 현행 값 | 위 두 간접 소스 | 미확인 |
| arm 내부 controller rate, 지원 mounting 방향 | Quick Start manual 요약, agx_arm_ros README | 미확인 (driver publish rate 200 Hz, CAN 1 Mbps 만 확인) |
| gripper grasp center / finger tip 의 공식 치수, "0.13 m" 의 물리적 의미 | agx_arm_ros TCP_OFFSET_EN.md, QuestArmTeleop yaml, piper_sdk demo | 미확인 |
| AGX gripper stroke 0.1 m (agx_arm_urdf) vs manual 70 mm 의 관계, gripper force [0.5, 3.0] N vs manual 40 / 50 N 의 관계 | agx_arm_urdf, agx_arm_ros README, Quick Start p.12 | 미확인 |
| agx_arm_urdf `piper` 가 요구하는 최소 firmware, old-DH 대응 여부 | agx_arm_urdf README_EN.md, pyAgxArm constants.py | 서술 없음 -> 미확인 |
| USD 파일 (piper_isaac_sim `USD/piper_v1.usd`, `piper_v2.usd`; agx_arm_sim USD; Agilex-College `piper.usd`) 내부 joint 수치, v1 / v2 차이 | tree 목록과 README 만 확인 (binary 미분석) | 미확인 |
| piper_ros `foxy`, `humble_beta1` branch 의 URDF 수치 | branch 존재만 확인 | 미확인 |
| agx_arm_urdf 의 `piper_x`, `piper_h`, `piper_l` 용 `*_with_gripper_description.xacro` 외 revo2 xacro 수치 | 범위 외로 읽지 않음 | 미확인 |
| 신형 frame 기준 공식 bimanual (dual-arm) URDF | dual_piper (v100 frame), agx_arm_urdf / agx_arm_ros tree | 찾지 못함 |
| Agilex-College analytical IK 의 정확도, `d6 = 0.211` 의 의도 | `piper_analytical_ik.hpp`, `piper_forward_kinematics.hpp` | 코드에 설명 없음 -> 미확인 |
| handeye_calibration_ros 가 사용하는 end-effector frame | readme.md 만 확인 | 미확인 |
| PikaAnyArm, agilex_arm_mujoco_sim, agx_arm_sim, piper_isaac_sim, dual_piper, Agilex-College 의 HEAD commit 날짜 | GitHub API rate limit 소진 | 미확인 |

---

## Part S. PiPER 소프트웨어 인터페이스: piper_sdk / pyAgxArm / CAN 설정 / GitHub 이슈

> 조사 기준일: 2026-11-25. piper_sdk `master` 브랜치 HEAD = 커밋 `b847e5393a7ce6ff8508d713eca7bdd3a42421b4` (2026-10-14), pyAgxArm `master` (마지막 push 2026-10-15).
> 아래 모든 사실은 해당 저장소의 원본 파일(raw)을 직접 읽어 확인한 것이며, 각 항목 뒤에 출처 파일 경로를 적었다. 확인하지 못한 항목은 "미확인 (unverified)"로 표시했다.
>
> 출처 URL 규칙 (이 문서에서 `SDK:` / `AGX:` 접두어로 표기):
> - `SDK:<path>` = `https://github.com/agilexrobotics/piper_sdk/blob/master/<path>`
> - `AGX:<path>` = `https://github.com/agilexrobotics/pyAgxArm/blob/master/<path>`
> - 이슈 = `https://github.com/agilexrobotics/<repo>/issues/<번호>`
>
> 주의: 문서(MD)와 소스 코드가 서로 다른 값을 적은 곳이 여러 군데 있다. 그런 곳은 "문서 불일치"로 명시하고 양쪽 값을 모두 적었다. 코드로 작성할 때는 소스 코드 쪽이 실제 동작이다.

---

### S.1 패키지, 버전, 요구 환경, piper_sdk와 pyAgxArm의 관계

#### S.1.1 piper_sdk

| 항목 | 값 | 출처 |
|---|---|---|
| 저장소 | https://github.com/agilexrobotics/piper_sdk (기본 브랜치 `master`, License MIT, 생성 2024-09-02, 마지막 push 2026-10-14, archived=False) | GitHub API `repos/agilexrobotics/piper_sdk` |
| PyPI 이름 | `piper_sdk` (PyPI 정규화 이름 `piper-sdk`) | https://pypi.org/project/piper-sdk/ |
| 최신 stable | `0.6.2` (업로드 2026-07-31T09:27:35) | https://pypi.org/pypi/piper_sdk/json |
| 최신 pre-release | `0.7.0a1` (업로드 2026-10-14T02:40:24). `pip3 install piper_sdk`만 실행하면 stable(0.6.2)이 설치되고 V3 인터페이스가 없다 | PyPI JSON, `SDK:piper_sdk/demo/V3/README.MD` ("pip3 install piper_sdk alone resolves to the latest stable release, which has no V3 support") |
| pre-release 설치 | `pip3 install --upgrade "piper_sdk==0.7.0a1"` | `SDK:README.MD` §1.2.1 |
| Python | `python_requires='>=3.6'` | `SDK:setup.py`, PyPI JSON |
| 의존성 (0.7.0a1) | `python-can>=3.3.4`, `typing_extensions>=3.7.4,<4.2.0` (Python<3.7), `typing_extensions>=3.7.4` (Python>=3.7) | `SDK:setup.py` |
| 의존성 (0.6.2) | `python-can>=3.3.4` 만 | PyPI JSON (0.6.2) |
| OS classifier | 0.7.0a1: `Operating System :: POSIX :: Linux`, `platforms=['Linux']`. 0.6.2 PyPI 메타데이터: `Operating System :: OS Independent` | `SDK:setup.py`, PyPI JSON |
| 테스트 표기 OS/Python | Ubuntu 18.04 / 20.04 / 22.04 "Pass", Python 3.6 / 3.8 / 3.10 "Pass" (README 배지) | `SDK:README.MD` 상단 |
| tox 매트릭스 | Python 3.6 ~ 3.12 | `SDK:CHANGELOG.MD` (0.7.0a1 Miscellaneous) |
| CLI | `piper-can` (entry point `piper_sdk.cli.can:main`), Linux 전용 | `SDK:setup.py`, `SDK:piper_sdk/cli/can.py` |
| 공개 export | `C_PiperInterface`, `C_PiperInterface_V2`, `C_PiperInterface_V3`, `C_PiperForwardKinematics`, `C_STD_CAN`, `C_FPSCounter`, `LogManager`, `LogLevel`, `PiperSDKVersion`, `quat_convert_euler`, `euler_convert_quat`, `ArmMsgFeedbackStatusEnum(_V2/_V3)` 등 | `SDK:piper_sdk/__init__.py` |

PyPI 릴리스 이력(업로드 일자, PyPI JSON에서 읽은 그대로): 0.0.12 (2025-02-05), 0.1.12 ~ 0.1.16 (2025-02), 0.2.17 ~ 0.2.19 (2025-02 ~ 03), 0.3.0 (2025-06-25), 0.3.2, 0.3.3, 0.4.0 (2025-07-22), 0.4.1, 0.4.2 (2025-09-10), 0.4.3, 0.5.0 (2025-10-16), 0.6.0 / 0.6.1 (2025-10-30), 0.6.2 (2026-07-31), 0.7.0a1 (2026-10-14).

릴리스별로 텔레오퍼레이션과 관련 있는 변경 (`SDK:CHANGELOG.MD`):

- 0.6.2: "Separates the send and receive CAN buses to reduce delays or send failures caused by resource contention". Linux는 수신/송신 bus를 분리하고, Windows와 macOS는 공유한다 (`SDK:piper_sdk/hardware_port/can_encapsulation_v0_4_0.py` line 97 `self._share_bus_between_rx_tx = platform.system() in ("Windows", "Darwin")`).
- 0.6.1: `SendCanMessage`에 `dlc`, `is_extended_id` 추가. CPV 모드 선택 `ModeCtrl(0x01, 0x05)`.
- 0.6.0: serial port CAN(slcan) 지원 추가 ("MAC support").
- 0.5.0: 이상 데이터 필터(기본 켜짐) 추가. `GetRespInstruction`, `ClearRespSetInstruction` 추가. `SetInstructionResponse` deprecated.
- 0.4.1: `GetCanName` 추가. 이슈 #79에서 collaborator가 0.4.1은 "yank"로 표시되었고 0.4.2에서 read 스레드 종료 버그를 고쳤다고 답했다.
- 0.4.0: "Delete V1 version code". `ReqMasterArmMoveToHome` (0x191, 펌웨어 1.7-4 이상) 추가.
- 0.3.0: `start_sdk_joint_limit`, `start_sdk_gripper_limit`, `EnableFkCal`/`DisableFkCal`, `ModeCtrl`, `EmergencyStop`, `utils`(tf: "external rotation sxyz") 추가.
- 0.7.0a1 (pre-release): V3 인터페이스 스택 (펌웨어 V1.8-8 이상), `piper-can` CLI, `GetArmIKJointMsgs`, V3 gripper width/angle 모드. Breaking change: `MotorMaxSpdSet`의 기본 인자 삭제.

#### S.1.2 버전 정책

출처: `SDK:assets/versioning_policy.MD` (중국어 문서, 0.7.0a1에서 추가).

- SemVer 2.0.0을 기준으로 한다. `0.y.z`는 개발 단계이며 "공공 API를 안정적인 것으로 간주해서는 안 된다"고 적혀 있다.
- 0.y.z 단계의 프로젝트 규약: 호환되는 버그 수정은 `0.y.(z+1)`, 새 프로토콜/API/CLI/기능 또는 비호환 변경은 `0.(y+1).0` (비호환 변경은 CHANGELOG에 Breaking Changes 표기 필수), 공개 API가 확정되면 `1.0.0`.
- "프로토콜 버전 번호, 펌웨어 버전 번호, SDK 패키지 버전 번호는 서로 다른 세 가지 개념"이며 V3 프로토콜이라고 SDK가 3.0.0이 되는 것은 아니라고 명시한다.
- 공개 호환 경계에 포함되는 것: 패키지 export, `C_PiperInterface`/`_V2`/`_V3`의 공개 메서드, 호출 시그니처(기본값 포함), 단일 인스턴스(singleton) 동작과 스레드 동작, enum 값, CLI, 최소 Python 버전과 지원 플랫폼, 지원 펌웨어.
- Python 3.6 지원은 이후 버전에서 제거 예정 항목으로 올라 있다 (`SDK:assets/next_update_todo.MD` 3번, 상태 `[~]`).

#### S.1.3 pyAgxArm (신규 SDK)

| 항목 | 값 | 출처 |
|---|---|---|
| 저장소 | https://github.com/agilexrobotics/pyAgxArm (description: "Python AGX Arm Driver, for piper and nero product.", 생성 2026-01-16, License LGPL-3.0) | GitHub API, `AGX:setup.py` (`license='LGPL-3.0-only'`) |
| 정의 | "`pyAgxArm` is a Python SDK for AgileX robotic arms and end effectors. It supports CAN communication, status reading, motion control, and end-effector control for Piper, Nero, AgxGripper, and Revo2." | `AGX:README.md` |
| 버전 | `__version__ = "1.0.0"` ("First stable release") | `AGX:pyAgxArm/version.py`, `AGX:CHANGELOG.md` |
| 설치 방법 | `pip3 install "git+https://github.com/agilexrobotics/pyAgxArm.git"` 또는 clone 후 `pip3 install .` (README는 GitHub 설치만 안내) | `AGX:README.md` |
| PyPI 등록 여부 | 미확인 (unverified). 2026-11-25에 `https://pypi.org/pypi/pyAgxArm/json`, `pyagxarm`, `py-agx-arm`, `agx-arm`을 조회했으나 모두 HTTP 404였다. README에도 PyPI 설치 명령은 없다 | PyPI 조회 결과 |
| Python | `requires-python = ">=3.6"`, README: "`3.6` and above (compatible up to `3.14`)" | `AGX:pyproject.toml`, `AGX:README.md` |
| OS | Ubuntu 18.04 / 20.04 / 22.04 / 24.04, Windows 10 / 11, macOS (Darwin) | `AGX:README.md` |
| CAN 백엔드 | Linux `interface="socketcan"`, `channel="can0"` / Windows `interface="agx_cando"`, `channel="0"` (별도 플러그인 `python-can-agx-cando` 필요) / macOS `interface="slcan"`, `channel="/dev/ttyACM0"` | `AGX:README.md`, `AGX:docs/piper/piper_api.md` |
| ROS 드라이버 | https://github.com/agilexrobotics/agx_arm_ros | `AGX:README.md` |

piper_sdk와의 관계에 대해 출처가 말하는 것은 다음이 전부다.

- `SDK:README.MD` 첫 줄: "The new robotic arm SDK has been released. We welcome everyone to use it and ask questions." 뒤에 pyAgxArm 링크가 있다.
- piper_sdk가 deprecated 되었다는 문장은 README, CHANGELOG, DESCRIPTION 어디에도 없다. 오히려 pyAgxArm 공개 이후에도 piper_sdk 0.6.2 (2026-07-31), 0.7.0a1 (2026-10-14)이 릴리스되었다. 따라서 "piper_sdk의 deprecated 여부"는 미확인 (unverified, 공식 선언을 찾지 못함)이다.
- `SDK:piper_sdk/piper_param/constants.py`에는 pyAgxArm과 같은 형태의 `ROBOT_MDH_PRESET`, `ROBOT_JOINT_LIMIT_PRESET_*` 표가 들어 있지만, piper_sdk 내 다른 코드에서 import되지 않는다 (저장소 전체 grep 결과 참조하는 곳은 `piper_param_manager.py`의 주석 한 곳뿐).

pyAgxArm의 Piper 펌웨어별 드라이버 선택 (`AGX:docs/piper/firmware_reference.md`):

| 펌웨어 | `firmeware_version` (원문 철자 그대로) | 상수 |
|---|---|---|
| S-V1.8-9 이상 | `"v189"` | `PiperFW.V189` |
| S-V1.8-8 | `"v188"` | `PiperFW.V188` |
| S-V1.8-3 ~ S-V1.8-7 | `"v183"` | `PiperFW.V183` |
| S-V1.8-2 이하 | `"default"` (생략 가능) | `PiperFW.DEFAULT` |

pyAgxArm 최소 예시 (`AGX:docs/piper/piper_api.md`):

```python
from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, PiperFW
cfg = create_agx_arm_config(robot=ArmModel.PIPER, firmeware_version=PiperFW.DEFAULT, channel="can0")
robot = AgxArmFactory.create_arm(cfg)
robot.connect()
```

---

### S.2 인터페이스 클래스

#### S.2.1 클래스와 요구 펌웨어

| 클래스 | 파일 | 요구 펌웨어 (출처 문구) |
|---|---|---|
| `C_PiperInterface` | `SDK:piper_sdk/interface/piper_interface.py` (line 27) | README: "examples that use `C_PiperInterface` are for the legacy/default interface". 메서드 구성은 V2와 동일하다 (V2와의 차이는 private 메서드 이름 `__X` 대 `_X` 정도). 0.4.0에서 "Delete V1 version code" |
| `C_PiperInterface_V2` | `SDK:piper_sdk/interface/piper_interface_v2.py` (line 29) | "Based on version V1.5-2 frimware and later" (`SDK:assets/V2/INTERFACE_V2.MD`) |
| `C_PiperInterface_V3` | `SDK:piper_sdk/interface/piper_interface_v3.py` (line 29), `C_PiperInterface_V2` 상속 | "For firmware version `1.8-8` and later, use `C_PiperInterface_V3` instead" (`SDK:README.MD`). 0.7.0a1 이상에만 포함 |
| (0.0.x 패키지) | - | "0.0.x supports SDKs for robot arm firmware versions before V1.5-2" (`SDK:README.MD` §1.3) |

V3에서 override되는 것 (`SDK:assets/V3/CHANGELOG-V3.MD` §4): `GetCurrentInterfaceVersion()`, `MotionCtrl_2(...)` (MOVE M = `0x06`), `_JointMitCtrl`/`JointMitCtrl` (`t_ref` 12 bit, 범위 `[-16.0, 16.0]`). 추가되는 것: `GripperCtrl_V3`, `GetArmGripperMsgs_V3`, `GetArmGripperCtrl_V3`, `GetArmIKJointMsgs`, `Get/SetSDKGripperAngleLimitParam`. 나머지 V2 메서드는 상속으로 그대로 쓴다.

#### S.2.2 생성자

시그니처 (V2 `__init__`, `SDK:piper_sdk/interface/piper_interface_v2.py` line 385 ~ 395. V1, V3도 같은 인자와 기본값):

```python
C_PiperInterface_V2(can_name: str = "can0",
                    judge_flag = True,
                    can_auto_init = True,
                    dh_is_offset: int = 0x01,
                    start_sdk_joint_limit: bool = False,
                    start_sdk_gripper_limit: bool = False,
                    logger_level: LogLevel = LogLevel.WARNING,
                    log_to_file: bool = False,
                    log_file_path = None)
```

| 인자 | 기본값 | 의미 (출처 문구 요약) |
|---|---|---|
| `can_name` | `"can0"` | CAN 포트 이름. str이 아니면 `IndexError` |
| `judge_flag` | `True` | 인스턴스 생성 시 CAN 모듈을 검사할지 여부. 공식 모듈이 아니거나 PCIe-to-CAN, serial CAN 모듈이면 `False`로 둔다 (`SDK:README.MD`, `SDK:assets/Q&A.MD` §4) |
| `can_auto_init` | `True` | 생성 시 CAN bus를 자동 초기화. 내부적으로 `C_STD_CAN(can_name, "socketcan", 1000000, judge_flag, True, self.ParseCANFrame)`을 만든다. `False`이면 `CreateCanBus(...)`를 먼저 호출한 뒤 `ConnectPort`를 호출해야 한다 |
| `dh_is_offset` | `0x01` | FK에 쓰는 DH 표 선택. `0`은 이전 DH, `1`은 새 DH. "The old version is before S-V1.6-3, and the new version is after S-V1.6-3 firmware" (`SDK:README.MD` §3) |
| `start_sdk_joint_limit` | `False` | SDK 측 소프트웨어 관절 제한. 켜면 피드백과 제어 값이 모두 제한 범위로 clamp된다 |
| `start_sdk_gripper_limit` | `False` | SDK 측 그리퍼 범위 제한 (피드백과 제어 모두) |
| `logger_level` | `LogLevel.WARNING` | `DEBUG`, `INFO`, `WARNING`, `ERROR`, `CRITICAL`, `SILENT(=100)` |
| `log_to_file` | `False` | 로그 파일 기록 |
| `log_file_path` | `None` | `None`이면 SDK 경로 아래 log 폴더 |

문서 불일치: `SDK:assets/V2/INTERFACE_V2.MD`는 `dh_is_offset` "default=0"이라고 적었지만, 소스 코드(V1/V2/V3 모두), `SDK:README.MD`, `SDK:assets/V3/INTERFACE_V3.MD`는 기본값 `0x01`이다.

단일 인스턴스 동작 (`piper_interface_v2.py` `__new__`, line 357 ~ 379): key가 `(cls, can_name)`이므로 같은 클래스에서 같은 `can_name`으로 다시 생성하면 같은 객체가 반환되고 `__init__`은 한 번만 실행된다. 양팔은 서로 다른 `can_name`으로 인스턴스 두 개를 만든다 (`SDK:piper_sdk/demo/V2/piper_test_multi_interface_instance.py`: `C_PiperInterface_V2("can_0")`, `C_PiperInterface_V2("can_1")`, 주석 "注意需要多个can模块" = CAN 모듈이 여러 개 필요).

스레드 안전 관련: 0.7.0a1에서 송신 메시지 객체 `tx_msg`를 스레드별(thread-local)로 분리했다 ("Isolates transmit message objects per sending thread", `SDK:CHANGELOG.MD`, 코드 주석 `piper_interface_v2.py` line 447 ~ 466). V3의 반복 생성 시 상태 초기화 버그 수정 내용은 `SDK:assets/internal_fix_notes.MD` (2026-08-10)에 있다.

#### S.2.3 연결 관련 메서드

| 메서드 | 시그니처와 기본값 | 설명 | 출처 |
|---|---|---|---|
| `CreateCanBus` | `(can_name: str, bustype="socketcan", expected_bitrate: int = 1000000, judge_flag: bool = False)` | CAN bus 수동 생성. serial CAN 모듈이면 `bustype='slcan'` | `piper_interface_v2.py` line 602 |
| `ConnectPort` | `(can_init: bool = False, piper_init: bool = True, start_thread: bool = True)` | CAN 수신 스레드(`ReadCan`)와 모니터 스레드(`CanMonitor`, 0.05 s 주기)를 daemon으로 시작. `piper_init=True`이면 `PiperInit()` 실행. `DisconnectPort()` 뒤에 다시 쓸 때는 `can_init=True` | line 632 ~ 734 |
| `DisconnectPort` | `(thread_timeout=0.1)` | 포트 연결 해제 | line 736 |
| `PiperInit` | `()` | 관절 모터 최대 각속도 조회, 최대 가속도 제한 조회, 펌웨어 조회 명령을 보낸다 | `SDK:assets/V2/INTERFACE_V2.MD` |
| `get_connect_status` | `()` | `ConnectPort` 호출 여부 (bool) | line 594 |
| `isOk` | `()` | CAN 수신 스레드가 정상인지. 최근 5개 fps 샘플이 모두 0이면 `False` | line 1710, `_CanMonitor` line 1724 |
| `GetCanFps` | `()` | 해당 CAN 포트의 전체 프레임 수신율 | line 931 |
| `GetCanName`, `GetCanBus` | `()` | CAN 포트 이름, `C_STD_CAN` 객체 | line 889, 898 |
| `GetCurrentInterfaceVersion` / `GetCurrentSDKVersion` / `GetCurrentProtocolVersion` | `()` | `InterfaceVersion.INTERFACE_V2` 등 | line 907 ~ 929 |

README 주석: "the first frame of all messages is the default value" (연결 직후 모든 Get 함수의 첫 값은 기본값 0이다). `SDK:README.MD` §3.

송신 실패 시 로그: `SendCanMessage(SEND_MESSAGE_FAILED (100017))`. README Notes는 이 경우 "the CAN module might not be successfully connected. Check the connection and power cycle the robot arm before retrying"이라고 안내한다. 송신 함수는 실패해도 예외를 던지지 않고 error 로그만 남긴다 (`piper_interface_v2.py`의 각 송신 메서드 끝부분).

---

### S.3 제어 모드와 메서드 시그니처, 단위

별도 표기가 없으면 출처는 `SDK:piper_sdk/interface/piper_interface_v2.py` (괄호 안은 line 번호)와 `SDK:assets/V2/INTERFACE_V2.MD`이다.

#### S.3.1 모드 / 비상정지 / enable

| 메서드 | 시그니처 (기본값) | CAN ID | 값의 의미 |
|---|---|---|---|
| `MotionCtrl_1` (2465) | `(emergency_stop: Literal[0x00,0x01,0x02]=0, track_ctrl: Literal[0x00..0x08]=0, grag_teach_ctrl: Literal[0x00..0x07]=0)` | `0x150` | `emergency_stop`: `0x00` Invalid, `0x01` Emergency stop, `0x02` Resume. `track_ctrl`: `0x00` Disable, `0x01` Pause current plan, `0x02` Continue current trajectory, `0x03` Clear current trajectory, `0x04` Clear all trajectories, `0x05` Get current planned trajectory, `0x06` Terminate execution, `0x07` Trajectory transmission, `0x08` End of trajectory transmission. `grag_teach_ctrl` (인자 이름 철자 원문 그대로): `0x00` Disable, `0x01` Start teaching record, `0x02` End teaching record, `0x03` Execute taught trajectory, `0x04` Pause, `0x05` Continue, `0x06` Terminate, `0x07` Move to trajectory start point |
| `EmergencyStop` (2538) | `(emergency_stop: Literal[0x00,0x01,0x02]=0)` | `0x150` | 내부적으로 `MotionCtrl_1(emergency_stop, 0x00, 0x00)` |
| `ResetPiper` (2563) | `()` | `0x150` | 내부적으로 `MotionCtrl_1(0x02, 0x00, 0x00)`. "The robot will immediately lose power and fall down, clearing all errors and internal flags." |
| `MotionCtrl_2` (2582) | `(ctrl_mode: Literal[0x00,0x01,0x03,0x04,0x07]=0x01, move_mode: Literal[0x00,0x01,0x02,0x03,0x04,0x05]=0x01, move_spd_rate_ctrl: int=50, is_mit_mode: Literal[0x00,0xAD,0xFF]=0x00, residence_time: int=0, installation_pos: Literal[0x00,0x01,0x02,0x03]=0x00)` | `0x151` | 아래 표 참조 |
| `ModeCtrl` (2663) | `(ctrl_mode: Literal[0x00,0x01]=0x01, move_mode=0x01, move_spd_rate_ctrl: int=50, is_mit_mode=0x00)` | `0x151` | 내부적으로 `MotionCtrl_2(ctrl_mode, move_mode, move_spd_rate_ctrl, is_mit_mode)` |
| `EnableArm` (3137) | `(motor_num: Literal[1..7,0xFF]=7, enable_flag: Literal[0x01,0x02]=0x02)` | `0x471` | `motor_num` 1 ~ 6은 개별 모터, 7은 전체. `0x02` enable |
| `DisableArm` (3101) | `(motor_num=7, enable_flag=0x01)` | `0x471` | `0x01` disable |
| `EnablePiper` (3173) | `() -> bool` | `0x471` | `GetArmEnableStatus()`를 읽은 뒤 `EnableArm(7)`을 보내고 `all(enable_list)`를 반환. 데모에서는 `while not piper.EnablePiper(): time.sleep(0.01)` 패턴으로 쓴다 |
| `DisablePiper` (3181) | `() -> bool` | `0x471` | `DisableArm(7)`을 보내고 `any(enable_list)`를 반환 |

`MotionCtrl_2` 필드 값:

| 필드 | V2 값 | V3 값 (`SDK:assets/V3/INTERFACE_V3.MD`, `CHANGELOG-V3.MD`) |
|---|---|---|
| `ctrl_mode` | `0x00` Standby, `0x01` CAN command control, `0x03` Ethernet control, `0x04` Wi-Fi control, `0x07` Offline trajectory | 동일 |
| `move_mode` | `0x00` MOVE P, `0x01` MOVE J, `0x02` MOVE L, `0x03` MOVE C, `0x04` MOVE M (MIT) "Based on version V1.5-2 and later", `0x05` MOVE CPV "Based on version V1.8-1 and later" | `0x00` P, `0x01` J, `0x02` L, `0x03` C, `0x05` CPV, `0x06` MOVE M ("based on firmware V1.8-8 and later"). `0x04`는 "Reserved/unsupported by V3 message validation" |
| `move_spd_rate_ctrl` | 이동 속도 백분율 0 ~ 100 | 0 ~ 100 |
| `is_mit_mode` | `0x00` Position-velocity mode, `0xAD` MIT mode, `0xFF` Invalid | 동일 |
| `residence_time` | 오프라인 궤적 점 체류 시간, uint8 0 ~ 254 s, 255는 궤적 종료 | 0 ~ 255, 255는 종료 |
| `installation_pos` | `0x00` Invalid, `0x01` Horizontal upright, `0x02` Side mount left, `0x03` Side mount right ("Based on version V1.5-2 and later", 배선이 뒤쪽을 향하도록 주의) | 추가로 `0x04` Horizontal inverted (v1.8-8) |

모드 사용 예 (공식 문서와 데모에서 확인된 조합):

| 목적 | 호출 | 출처 |
|---|---|---|
| CAN 제어 + MOVE J, 속도 100% | `MotionCtrl_2(0x01, 0x01, 100, 0x00)` 후 `JointCtrl(...)` | `SDK:piper_sdk/demo/V2/piper_ctrl_joint.py` |
| CAN 제어 + MOVE P, 속도 100% | `MotionCtrl_2(0x01, 0x00, 100, 0x00)` 후 `EndPoseCtrl(...)` | `SDK:piper_sdk/demo/V2/piper_ctrl_end_pose.py` |
| "high follow mode" (슬레이브 팔의 추종 모드) | `MotionCtrl_2(0x01, 0x01, 100, 0xAD)`. "The speed ratio is invalid in high follow mode" | `SDK:assets/double_piper.MD` §2.2 |
| MIT 모드 설정 데모 | `MotionCtrl_2(1, 1, 0, 0xAD)`를 1 s마다 반복. 주석: "这个模式下，机械臂相应最快" (이 모드에서 팔의 응답이 가장 빠르다) | `SDK:piper_sdk/demo/V2/piper_set_mit.py` |
| 단일 관절 MIT (V2) | `MotionCtrl_2(0x01, 0x04, 0, 0xAD)` 후 `JointMitCtrl(6, -0.5, 0, 10, 0.8, 0)` | `SDK:piper_sdk/demo/V2/V2_piper_ctrl_joint_mit.py` |
| 단일 관절 MIT (V3) | `MotionCtrl_2(0x01, 0x06, 0, 0xAD)` 후 `JointMitCtrl(...)` | `SDK:piper_sdk/demo/V3/V3_piper_ctrl_joint_mit.py` |
| 마스터-슬레이브 모드에서 위치-속도 모드로 전환 | `MotionCtrl_1(0x02, 0, 0)` (reset) 후 `MotionCtrl_2(0x01, 0x01, 50)`, `EnableArm()` | `SDK:assets/double_piper.MD` §2.2 |

stop/reset 순서: `SDK:piper_sdk/demo/V2/README.MD`는 `piper_ctrl_stop.py`에 대해 "Stop the robotic arm and allow it to descend slowly. After use, reset and re-enable twice before resuming normal control."이라고 적고, `piper_ctrl_reset.py`에 대해 "This must be executed once after setting it to teaching mode."라고 적는다. `piper_ctrl_reset.py` 주석은 "需要在mit或者示教模式切换为位置速度控制模式时执行" (MIT 또는 teaching 모드에서 위치-속도 제어 모드로 전환할 때 실행해야 함)이다.

#### S.3.2 관절 / 말단 자세 / MoveC

| 메서드 | 시그니처 | CAN ID | 단위와 설명 |
|---|---|---|---|
| `JointCtrl` (2798) | `(joint_1: int, joint_2: int, joint_3: int, joint_4: int, joint_5: int, joint_6: int)` | `0x155`, `0x156`, `0x157` (J1&J2, J3&J4, J5&J6) | 각 값의 단위는 0.001 deg. "Before sending, switch the robotic arm mode to joint control mode". `start_sdk_joint_limit=True`이면 각 값이 SDK 제한 범위로 clamp된 뒤 전송된다 |
| `EndPoseCtrl` (2721) | `(X: int, Y: int, Z: int, RX: int, RY: int, RZ: int)` | `0x152` (X&Y), `0x153` (Z&RX), `0x154` (RY&RZ) | X, Y, Z 단위 0.001 mm. RX, RY, RZ 단위 0.001 deg. "The ends are expressed as Euler angles". int가 아닌 값이 하나라도 있으면 error 로그를 남기고 전송하지 않는다 (`_ValidateEndPoseValue`) |
| `MoveCAxisUpdateCtrl` (2948) | `(instruction_num: Literal[0x00,0x01,0x02,0x03]=0x00)` | `0x158` | `0x00` Invalid, `0x01` Start point, `0x02` Midpoint, `0x03` Endpoint. MoveC 모드에서 `EndPoseCtrl`로 점을 준 뒤 순서대로 0x01, 0x02, 0x03을 호출한다 |

`JointCtrl` docstring의 관절 제한 표 (rad / deg, 원문 그대로):

| joint | limit(rad) | limit(angle) |
|---|---|---|
| joint1 | [-2.6179, 2.6179] | [-150.0, 150.0] |
| joint2 | [0, 3.14] | [0, 180.0] |
| joint3 | [-2.967, 0] | [-170, 0] |
| joint4 | [-1.745, 1.745] | [-100.0, 100.0] |
| joint5 | [-1.22, 1.22] | [-70.0, 70.0] |
| joint6 | [-2.09439, 2.09439] | [-120.0, 120.0] |

단위 변환 예 (`SDK:piper_sdk/demo/V2/piper_ctrl_joint.py`): `factor = 57295.7795 #1000*180/3.1415926`, `joint_n = round(position[n]*factor)` (rad 값을 0.001 deg 정수로 바꿈).

Euler 각 규약에 대해 출처가 말하는 것:

- `EndPoseCtrl` docstring에는 축 순서가 적혀 있지 않다 ("Euler angles"라고만 되어 있음).
- `SDK:piper_sdk/demo/V2/piper_read_tcp_pose.py`의 `apply_tool_offset` 주석: "RX,RY,RZ: Rotation in 0.001 degrees (XYZ rotation order)", 코드 주석 "Compute rotation matrix (XYZ order: R = Rz * Ry * Rx)".
- `SDK:piper_sdk/utils/tf.py`: `axes = 'sxyz'` (static XYZ), CHANGELOG 0.3.0: "quaternion Euler angle calculation (external rotation sxyz)".
- 이슈 #106에서 contributor(kehuanjack)의 답변: "遵循外旋xyz的旋转顺序，计算公式为：R = Rz * Ry * Rx" (외부 회전 xyz 순서, R = Rz * Ry * Rx). 같은 답변에서 "컨트롤러 내부는 quaternion으로 회전을 표현하며, 보이는 불연속은 quaternion을 Euler(RPY)로 변환할 때 생기는 현상"이라고 설명했다.
- pyAgxArm: `get_flange_pose`의 자세 규약이 `R = R_z * R_y * R_x` (`AGX:CHANGELOG.md`), `fk()` 설명에 "ZYX RPY convention used by the SDK" (`AGX:docs/piper/piper_api.md`).

데모에 적힌 말단 자세 참고값 (`SDK:piper_sdk/demo/V2/piper_ctrl_end_pose.py` 주석, 단위 [mm, mm, mm, deg, deg, deg]): piper(piper_h) zero end pose `[56.127, 0.0, 213.266, 0.0, 85.0, 0.0]`, initial `[56.127, 0.0, 215.0, 0.0, 85.0, 0.0]`, test `[56.127, 0.0, 258.0, 0.0, 85.0, 0.0]`.

EndPoseCtrl 뒤의 IK에 대한 문서: SDK 문서에는 설명이 없다. 이슈에서의 답변은 S.9의 #100, #96, #111 참조 (해석해(analytical), 현재 위치에 가장 가까운 해 선택 등).

#### S.3.3 MIT 제어

| 메서드 | 시그니처 | CAN ID |
|---|---|---|
| `JointMitCtrl` (V2 line 3714, V3 line 843) | `(motor_num: int, pos_ref: float, vel_ref: float, kp: float, kd: float, t_ref: float)` | `0x15A` ~ `0x15F` (관절 1 ~ 6에 하나씩) |

| 인자 | 범위 (V2) | 범위 (V3) | 비고 |
|---|---|---|---|
| `motor_num` | [1, 6] | 1 ~ 6 | 범위를 벗어나면 `ValueError` |
| `pos_ref` | [-12.5, 12.5], 단위 rad | 동일 | 16 bit로 인코딩 |
| `vel_ref` | [-45.0, 45.0] | 동일 (V3 로그 문자열은 rad/s로 표기) | 12 bit |
| `kp` | [0.0, 500.0], 참고값 10 | 동일 | 12 bit |
| `kd` | [-5.0, 5.0], 참고값 0.8 | 동일 | 12 bit |
| `t_ref` | [-8.0, 8.0] | [-16.0, 16.0] | V2: 8 bit + byte 7 하위 nibble에 CRC. V3: 12 bit, CRC 없음 |

- 범위 상수(`p_min`, `p_max` 등)는 "protocol constants and should not be changed by callers" (V3 `_JointMitCtrl` docstring, V2 중국어 docstring도 "参数为固定,不要更改").
- V3 `_JointMitCtrl`은 NaN/Inf를 거부(`Validator.validate_numeric`)하고 범위를 벗어난 값은 warning 로그와 함께 clamp한다 (line 765 ~ 810). V2 `_JointMitCtrl`에는 이런 검증 코드가 없다 (line 3649 ~ 3712).
- MIT 수식: `SDK:assets/Q&A.MD` §3.1은 "the position loop and velocity loop are connected in parallel. The output values of the position and velocity loops are added to the feedforward torque `t_ff` to obtain the reference torque `T_ref`"라고 설명하고 수식은 이미지(`assets/pictures/mit_formula.png`)로 제공한다 (이미지 내용은 이 조사에서 읽지 않았다). 기호 정의: `T_ref` [N·m], `kp` 위치 게인, `kd` 속도 게인, `p_des` [rad], `θ_m` 현재 위치 [rad], `v_des` [rad/s], `dθ_m` 현재 속도 [rad/s]. 텍스트로 적힌 식은 pyAgxArm 문서에 있다: `T_ref = kp·(p_des − p) + kd·(v_des − v) + T_ff` (`AGX:docs/piper/piper_api.md` `move_mit()`).
- 토크 스케일 주의 (`SDK:assets/Q&A.MD` §3.1 원문): "When you send a target torque, the actual torque the motor executes is 4 times the input value. For example, if you send 1N, the motor executes 4N."
- 피드백 토크 (`SDK:assets/Q&A.MD` §3.2): `GetArmHighSpdInfoMsgs().motor_x.effort`를 1000으로 나누면 N·m. 단 펌웨어 `1.8-2` 이하에서는 "J1-3 = effort * 4, J4-6 = effort"로 처리해야 한다고 적혀 있다.
- 경고 문구: "**The MIT protocol for controlling individual joints is an advanced feature; misuse of this protocol can damage the robot arm!**" (`SDK:README.MD` Notes). pyAgxArm: "MIT single-joint control is an advanced feature; improper use may damage the robot." (`AGX:README.md`).
- pyAgxArm의 펌웨어별 `t_ff` 처리 (`AGX:docs/piper/firmware_reference.md`): DEFAULT(≤ S-V1.8-2)는 관절별 입력 한계 ±(8×b×c), SDK가 b×c로 나눈 뒤 인코딩, 8 bit + CRC. V183은 ±(8×c), 8 bit + CRC. V188/V189는 ±(16×c), 12 bit, CRC 없음. 예시 값: base `piper`의 DEFAULT에서 관절 1 ~ 3 ±32.0 N·m (b=4, c=1), 관절 4 ~ 6 ≈ ±6.506 N·m (c≈0.813252).
- pyAgxArm `move_js()` (JS / follower 모드, "MIT pass-through mode") 경고: "no smoothing, no trajectory planning", "may cause impact, oscillation, instability", "joint control force is lower compared to position-velocity mode, and stiffness will also be lower" (`AGX:docs/piper/piper_api.md`).

#### S.3.4 그리퍼

| 메서드 | 시그니처 (기본값) | CAN ID | 단위와 값 |
|---|---|---|---|
| `GripperCtrl` (2985) | `(gripper_angle: int = 0, gripper_effort: int = 0, gripper_code: Literal[0x00,0x01,0x02,0x03] = 0, set_zero: Literal[0x00,0xAE] = 0)` | `0x159` | `gripper_angle`: 그리퍼 stroke, 단위 0.001 mm. `gripper_effort`: 단위 0.001 N·m, 범위 0 ~ 5000 (0 ~ 5 N·m에 해당), 범위를 벗어나면 `ValueError`. `gripper_code`: `0x00` Disable, `0x01` Enable, `0x02` Disable and clear error, `0x03` Enable and clear error. `set_zero`: `0x00` Invalid, `0xAE` 현재 위치를 영점으로 설정 |
| `GripperCtrl_V3` (V3 line 667) | `(gripper_val: int = 0, gripper_effort: int = 0, gripper_code: Literal[0x00..0x07] = 0, set_zero = 0)` | `0x159` | `gripper_val`: width 모드 0.001 mm, angle 모드 0.001 deg. `gripper_code` `0x00` ~ `0x03`은 width 모드(위와 같은 의미), `0x04` ~ `0x07`은 angle 모드(Disable / Enable / Disable+clear / Enable+clear) |
| `GripperTeachingPendantParamConfig` (3746) | `(teaching_range_per: int = 100, max_range_config: int = 70, teaching_friction: int = 1)` | `0x47D` | "Based on version V1.5-2 and later". `teaching_range_per`: teach pendant stroke 계수 [100 ~ 200] (마스터 팔 설정 시에만 적용, 슬레이브로 보내는 제어 stroke를 확대). `max_range_config`: 그리퍼/teach pendant 최대 제어 stroke 제한 [0, 70, 100] (0 Invalid, "Small jaw: 70mm", "Large jaw: 100mm"). `teaching_friction`: 범위 [1, 10] (피드백 설명 기준) |

stroke 범위에 대해 출처가 말하는 값:

- `max_range_config`는 0 / 70 / 100 (mm) 중 하나 (`SDK:assets/V2/INTERFACE_V2.MD` `GetGripperTeachingPendantParamFeedback`).
- SDK 소프트웨어 그리퍼 범위의 기본값은 `"gripper_range": [0.0, 0.07]` (단위 m, `SDK:piper_sdk/piper_param/piper_param_manager.py` line 37). `start_sdk_gripper_limit=True`일 때만 적용된다.
- 데모 주석: "gripper: 70 mm for the small gripper" (`piper_ctrl_joint.py`), "一般情况下 ... max_range_config 是70" (`V2_piper_set_gripper_param.py`).
- 데모의 그리퍼 명령 예: `range = 0.05 * 1000 * 1000 # 0.05m = 50mm`, `piper.GripperCtrl(abs(range), 1000, 0x01, 0)` (`piper_ctrl_gripper.py`). 데모는 시작 시 `GripperCtrl(0,1000,0x02, 0)` 뒤에 `GripperCtrl(0,1000,0x01, 0)`을 보낸다.

처음 사용할 때 그리퍼가 움직이지 않고 피드백이 0인 경우 (`SDK:assets/Q&A.MD` §1): 새 버전에서는 그리퍼 stroke 범위가 설정되어 있어야 한다. 절차는 (1) `piper_ctrl_disable.py`로 팔을 disable (모든 모터의 전원이 즉시 끊김), (2) `V2_piper_set_gripper_param.py` 실행 (`GripperTeachingPendantParamConfig(100, 70, 1)` 후 `ArmParamEnquiryAndConfig(4)`), (3) `piper_read_gripper_status.py`로 피드백 확인, (4) 닫았을 때 stroke 값이 크면 `piper_set_gripper_zero.py`로 영점 설정.

#### S.3.5 설정 / 조회 명령

| 메서드 | 시그니처 (기본값) | CAN ID | 단위와 설명 |
|---|---|---|---|
| `JointConfig` (3358) | `(joint_num: Literal[1..7] = 7, set_zero: Literal[0x00,0xAE] = 0, acc_param_is_effective: Literal[0x00,0xAE] = 0, max_joint_acc: int = 500, clear_err: Literal[0x00,0xAE] = 0)` | `0x475` | `joint_num` 1 ~ 6 개별, 7 전체. `set_zero=0xAE`: 현재 위치를 영점으로. `max_joint_acc`: 단위 0.01 rad/s^2, 범위 [0, 500] 즉 [0, 5.0 rad/s^2], 무효값 0x7FFF (V1.5-2 이후). `clear_err=0xAE`: 관절 에러 코드 지움 |
| `JointMaxAccConfig` (3406) | `(motor_num: Literal[1..6] = 6, max_joint_acc: int = 500)` | `0x475` (코드 docstring) | 내부적으로 `JointConfig(motor_num, 0, 0xAE, max_joint_acc, 0)`. 문서 불일치: `INTERFACE_V2.MD`는 CAN ID를 `0x477`, 기본 `joint_num=1`로 적었다 |
| `MotorMaxSpdSet` (3327) | `(motor_num: Literal[1..6], max_joint_spd: int)` (0.7.0a1부터 기본값 없음) | `0x474` | "Based on V1.5-2 and later". 단위는 펌웨어에 따라 다르다: V1.5-8 미만은 0.001 rad/s, V1.5-8 이상은 0.01 rad/s. 0 ~ 3.0 rad/s에 대한 raw 범위는 V1.5-8 미만 [0, 3000], V1.5-8 이상 [0, 300]. 0x7FFF는 무효값 |
| `MotorAngleLimitMaxSpdSet` (3270) | `(motor_num = 1, max_angle_limit: int = 0x7FFF, min_angle_limit: int = 0x7FFF, max_joint_spd: int = 0x7FFF)` | `0x474` | 각도 제한 단위 0.1 deg. 이슈 #96의 collaborator 답변에 따르면 이 값은 하위 컨트롤러의 flash에 기록된다 |
| `CrashProtectionConfig` (3569) | `(joint_1_protection_level: int, ..., joint_6_protection_level: int)` | `0x47A` | 관절별 0 ~ 8. 0은 충돌 감지 없음, 1 ~ 8은 감지 임계값이 점차 커짐 |
| `EndSpdAndAccParamSet` (3526) | `(max_linear_vel: int = 1000, max_angular_vel: int = 1000, max_linear_acc: int = 1000, max_angular_acc: int = 1000)` | `0x479` (`can_id.py` `ARM_END_VEL_ACC_PARAM_CONFIG`) | 단위 0.001 m/s, 0.001 rad/s, 0.001 m/s^2, 0.001 rad/s^2. 문서 불일치: `INTERFACE_V2.MD`는 `0x478`로 적었다 |
| `ArmParamEnquiryAndConfig` (3443) | `(param_enquiry: Literal[0x00..0x04] = 0x00, param_setting: Literal[0x00,0x01,0x02] = 0x00, data_feedback_0x48x: Literal[0x00,0x01,0x02] = 0x00, end_load_param_setting_effective: Literal[0x00,0xAE] = 0x00, set_end_load: Literal[0x00,0x01,0x02,0x03] = 0x03)` | `0x477` | `param_enquiry`: `0x01` 말단 속도/가속도 조회(응답 0x478), `0x02` 충돌 보호 등급 조회(응답 0x47B), `0x03` 현재 궤적 인덱스 조회, `0x04` 그리퍼/teach pendant 파라미터 조회(응답 0x47E, V1.5-2 이후). `param_setting`: `0x01` 말단 속도/가속도 초기값, `0x02` 모든 관절 제한/최대 속도/가속도 기본값. `data_feedback_0x48x`: `0x01` 주기 피드백 끔, `0x02` 주기 피드백 켬 (0x481 ~ 0x486). `set_end_load`: `0x00` No load, `0x01` Half load, `0x02` Full load, `0x03` Invalid (유효화하려면 `end_load_param_setting_effective=0xAE`) |
| `SearchMotorMaxAngleSpdAccLimit` (3189) | `(motor_num = 1, search_content: Literal[0x01,0x02] = 0x01)` | `0x472` | `0x01` 각도/속도 제한 조회, `0x02` 가속도 제한 조회 |
| `SearchAllMotorMaxAngleSpd`, `SearchAllMotorMaxAccLimit` | `()` | `0x472` | 6개 모터 전체 조회. `ConnectPort`의 `PiperInit`에서 이미 호출된다 |
| `SearchPiperFirmwareVersion` (3628) | `()` | `0x4AF` | 데이터 `[0x01, 0, 0, 0, 0, 0, 0, 0]` 전송 후 내부 버퍼를 비움 |
| `GetPiperFirmwareVersion` (1661) | `()` | - | 수신 버퍼에서 `b'S-V'`를 찾아 8 byte 문자열을 반환 (예: `S-V1.8-6` 형태). 실패 시 `-0x4AF` 반환 |
| `MasterSlaveConfig` (3042) | `(linkage_config: int, feedback_offset: int, ctrl_offset: int, linkage_offset: int)` | `0x470` | S.6 참조 |
| `ReqMasterArmMoveToHome` (3780) | `(mode: Literal[0, 1, 2])` | `0x191` | "Based on version V1.7-4 and later". 0: 마스터-슬레이브 모드 복원, 1: 마스터 팔 영점 복귀, 2: 마스터와 슬레이브가 함께 영점 복귀 |
| `SetSDKJointLimitParam` (3849) | `(joint_name: Literal["j1".."j6"], min_val: float, max_val: float)` | 없음 (SDK 내부) | 단위 rad. `GetSDKJointLimitParam(joint_name)`은 `(min, max)` 반환 |
| `SetSDKGripperRangeParam` (3855) | `(min_val: float, max_val: float)` | 없음 | 단위 m (기본 `[0.0, 0.07]`). `GetSDKGripperRangeParam()` |
| `SetSDKGripperAngleLimitParam` (V3 line 898) | `(min_val: float, max_val: float)` | 없음 | 단위 deg (기본 `[-180.0, 180.0]`) |
| `EnableFilterAbnormalData` / `DisableFilterAbnormalData` / `isFilterAbnormalData` | `()` | 없음 | 기본 켜짐 (`_abnormal_data_filter = True`). 임계값: 그리퍼 stroke 150 mm*1000, 관절각 300 deg*1000, 말단 xyz 1 m*1000*1000, rpy 361 deg*1000. 임계값을 넘는 프레임은 버리고 이전 값을 유지 |

문서 불일치: `ArmParamEnquiryAndConfig`의 `data_feedback_0x48x`에 대해 코드 docstring과 `INTERFACE_V2.MD`는 `0x01` = 끔, `0x02` = 켬이라고 적었지만, `SDK:CHANGELOG.MD` (line 698 부근 프로토콜 표)는 "Enable periodic feedback: 0x01; Disable periodic feedback: 0x02"라고 반대로 적었다.

관절 영점 설정 절차 (`SDK:piper_sdk/demo/V2/piper_set_joint_zero.py`): `DisableArm(motor_num)`으로 해당 모터를 disable, 손으로 영점 위치에 맞춤, `JointConfig(motor_num, 0xAE)`, `EnableArm(motor_num)`. 스크립트는 "设置零点前会对指定的电机失能，请保护好机械臂" (영점 설정 전에 지정 모터가 disable되므로 팔을 보호할 것)이라고 출력한다. CPV 모드에서의 영점 학습 캘리브레이션 데모는 `piper_set_joint_zero_cpv.py`.

SDK 소프트웨어 관절 제한 기본값 (rad, `SDK:piper_sdk/piper_param/piper_param_manager.py` line 29 ~ 36):

```python
"joint_limit": {
    "j1": [-2.6179, 2.6179],
    "j2": [0, 3.14],
    "j3": [-2.967, 0],
    "j4": [-1.745, 1.745],
    "j5": [-1.22, 1.22],
    "j6": [-2.09439, 2.09439],
},
"gripper_range": [0.0, 0.07],
"gripper_angle_limit": [-180.0, 180.0],
```

같은 파일의 docstring: "SDK joint limits are disabled by default unless start_sdk_joint_limit=True. joint6 keeps the conservative legacy flange limit of +/-120 degrees for compatibility with older hardware/firmware. Newer robot presets may allow +/-180 degrees; see ROBOT_JOINT_LIMIT_PRESET_DEG in constants.py."

`SDK:piper_sdk/piper_param/constants.py`의 `"piper"` preset (참고용, SDK 제어 경로에서 사용되지 않음):

| joint | `ROBOT_JOINT_LIMIT_PRESET_RAD["piper"]` | `ROBOT_JOINT_LIMIT_PRESET_DEG["piper"]` |
|---|---|---|
| joint1 | [-2.617994, 2.617994] | [-150.0, 150.0] |
| joint2 | [0.0, 3.141593] | [0.0, 180.0] |
| joint3 | [-2.967060, 0.0] | [-170.0, 0.0] |
| joint4 | [-1.745330, 1.745330] | [-100.0, 100.0] |
| joint5 | [-1.221730, 1.221730] | [-70.0, 70.0] |
| joint6 | [-2.094396, 2.094396] | [-180.0, 180.0] |

문서 불일치: 같은 파일 안에서 joint6의 RAD preset은 ±2.094396 (120 deg에 해당)이고 DEG preset은 ±180.0이다.

SDK 제한이 적용되는 범위 (이슈 #96, collaborator RosenYin 답변): `SetSDKJointLimitParam`은 "关节控制模式下" (관절 제어 모드)에서의 SDK 내부 소프트 제한이며, `EndPoseCtrl`은 하위 프로토콜이 지원하는 말단 제어라서 SDK 소프트 제한의 영향을 받지 않는다. 하위 컨트롤러에 관절 제한을 기록하려면 `piper_set_motor_angle_limit.py`의 방법을 쓰라고 답했다.

---

### S.4 피드백

#### S.4.1 Getter 요약

모든 getter는 `time_stamp`(float, `time.time_ns()/1e9` 기반)와, 주기 메시지의 경우 `Hz`(SDK가 계산한 수신 fps) 필드를 가진 래퍼 객체를 반환한다. 출처: `SDK:assets/V2/INTERFACE_V2.MD`, `piper_interface_v2.py`.

| 메서드 | CAN ID | 반환 필드와 단위 |
|---|---|---|
| `GetArmStatus()` | `0x2A1` | `.arm_status`: `ctrl_mode`, `arm_status`, `mode_feed`, `teach_status`, `motion_status`, `trajectory_num`, `err_code`, `err_status` (아래 표) |
| `GetArmEndPoseMsgs()` | `0x2A2` (X,Y), `0x2A3` (Z,RX), `0x2A4` (RY,RZ) | `.end_pose.X_axis`, `Y_axis`, `Z_axis` (0.001 mm), `RX_axis`, `RY_axis`, `RZ_axis` (0.001 deg). "Euler angle representation" |
| `GetArmJointMsgs()` | `0x2A5` (J1,J2), `0x2A6` (J3,J4), `0x2A7` (J5,J6) | `.joint_state.joint_1` ~ `joint_6` (0.001 deg) |
| `GetArmGripperMsgs()` | `0x2A8` | `.gripper_state.grippers_angle` (0.001 mm, int32), `grippers_effort` (0.001 N·m), `status_code` / `foc_status` bit: `voltage_too_low`, `motor_overheating`, `driver_overcurrent`, `driver_overheating`, `sensor_status`, `driver_error_status`, `driver_enable_status`, `homing_status` |
| `GetArmGripperMsgs_V3()` (V3) | `0x2A8` | `grippers_val` (width 모드 0.001 mm / angle 모드 0.001 deg), `grippers_effort` (0.001 N·m), `mode` (`0x00` width, `0x01` angle), `foc_status` |
| `GetArmHighSpdInfoMsgs()` / `GetMotorStates()` | `0x251` ~ `0x256` (node ID 0x1 ~ 0x6) | `.motor_1` ~ `motor_6`: `can_id`, `motor_speed` (0.001 rad/s, int16), `current` (0.001 A, uint16), `pos` (int32, docstring은 "rad"), `effort` ("Torque converted using a fixed coefficient", 0.001 N·m; 계수 `_COEFFICIENT_1_3 = 1.18125`, `_COEFFICIENT_4_6 = 0.95844`) |
| `GetArmLowSpdInfoMsgs()` / `GetDriverStates()` | `0x261` ~ `0x266` | `.motor_x`: `vol` (0.1 V), `foc_temp` (1 ℃), `motor_temp` (1 ℃), `foc_status` bit (`voltage_too_low`, `motor_overheating`, `driver_overcurrent`, `driver_overheating`, `collision_status`, `driver_error_status`, `driver_enable_status`, `stall_status`), `bus_current` (0.001 A) |
| `GetArmEnableStatus()` | (저속 피드백에서 계산) | 길이 6의 bool list, `True`이면 해당 모터 enable |
| `GetArmJointCtrl()` | `0x155`, `0x156`, `0x157` | `.joint_ctrl.joint_1` ~ `joint_6` (0.001 deg). bus에서 관측된 관절 제어 프레임 (마스터 팔이 보내는 명령) |
| `GetArmGripperCtrl()` | `0x159` | `.gripper_ctrl.grippers_angle` (0.001 mm), `grippers_effort` (0.001 N·m, 0 ~ 5000), `status_code`, `set_zero` |
| `GetArmModeCtrl()` / `GetArmCtrlCode151()` | `0x151` | `ctrl_mode`, `move_mode`, `move_spd_rate_ctrl`, `mit_mode`, `residence_time`, `installation_pos`. 내부 주석: "Updates the mode control command 0x151 sent by the main arm" |
| `GetArmIKJointMsgs()` (V3) | `0x2AA`, `0x2AB`, `0x2AC` | `.ik_joint_states.ik_joint_1` ~ `ik_joint_6` (0.001 deg). S.5.4 참조 |
| `GetCurrentMotorAngleLimitMaxVel()` | `0x473` (응답형) | `motor_num`, `max_angle_limit` / `min_angle_limit` (0.1 deg), `max_joint_spd` (펌웨어에 따라 0.001 또는 0.01 rad/s) |
| `GetAllMotorAngleLimitMaxSpd()`, `GetAllMotorMaxAccLimit()` | `0x473`, `0x47C` (응답형) | 6개 모터 전체. `max_joint_acc` 단위 0.001 rad/s^2 (docstring 표기) |
| `GetCurrentEndVelAndAccParam()` | `0x478` (응답형) | `end_max_linear_vel` (0.001 m/s), `end_max_angular_vel` (0.001 rad/s), `end_max_linear_acc` (0.001 m/s^2), `end_max_angular_acc` (0.001 rad/s^2) |
| `GetCrashProtectionLevelFeedback()` | `0x47B` (응답형) | 관절별 보호 등급 0 ~ 8 |
| `GetGripperTeachingPendantParamFeedback()` | `0x47E` (응답형) | `teaching_range_per` [100 ~ 200], `max_range_config` (0, 70, 100), `teaching_friction` [1, 10] |
| `GetRespInstruction()` | `0x476` | `instruction_index` (설정 명령 ID의 마지막 byte, 예: 0x471이면 0x71), `zero_config_success_flag` (0x01 성공, 0x00 실패/미설정) |
| `GetFK(mode)` | 없음 (SDK 계산) | S.5 참조 |

문서 불일치: `GetArmHighSpdInfoMsgs`의 `pos`는 docstring에서 "Motor Position (rad)"인데, 같은 문서(`INTERFACE_V2.MD`)의 요약 줄은 "Position(in 0.001 rad)"이라고 적었다. 어느 쪽이 맞는지는 미확인 (unverified, 문서 두 곳이 서로 다름).

`GetArmStatus().arm_status` 필드 값 (`SDK:assets/V2/INTERFACE_V2.MD`, `SDK:piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_status.py`):

| 필드 | 값 |
|---|---|
| `ctrl_mode` | `0x00` Standby mode, `0x01` CAN command control mode, `0x02` Teaching mode |
| `arm_status` | `0x00` normal, `0x01` Emergency Stop, `0x02` No solution, `0x03` singularity, `0x04` Target angle exceeds limit, `0x05` Abnormal joint communication, `0x06` Joint brake is not open, `0x07` The robotic arm collided, `0x08` Overspeed during drag teaching, `0x09` Abnormal joint condition, `0x0A` Other abnormalities, `0x0B` Teaching records, `0x0C` Teaching execution, `0x0D` Teaching pause, `0x0E` Main control NTC overtemperature, `0x0F` Release resistor NTC overtemperature |
| `mode_feed` | `0x00` MOVE P, `0x01` MOVE J, `0x02` MOVE L, `0x03` MOVE C, `0x04` MOVE M (V2, "Based on V1.5-2 version"), `0x05` MOVE_CPV ("Based on V1.6.5"). V3에서는 MOVE M이 `0x06` ("supported since V1.8-8"), `0xFF` UNKNOWN |
| `teach_status` | Teaching status (int) |
| `motion_status` | `0x00` Arrive at the designated point, `0x01` Did not reach the designated point |
| `trajectory_num` | 현재 실행 중인 궤적 점 번호 |
| `err_status` (2 byte) | 첫 byte bit[0] ~ bit[5]: 1 ~ 6번 관절 각도 한계 초과 (`joint_1_angle_limit` ~ `joint_6_angle_limit`, True = 초과), bit[6], bit[7] Reserved. 둘째 byte bit[0] ~ bit[5]: 1 ~ 6번 관절 통신 이상 (`communication_status_joint_1` ~ `_6`, True = 이상), bit[6], bit[7] Reserved |

마스터-슬레이브 설정 시 피드백/제어 CAN ID는 `MasterSlaveConfig`의 offset 인자로 옮길 수 있다 (`can_id.py` 주석: 피드백 0x2B1 ~ 0x2B8 또는 0x2C1 ~ 0x2C8, 제어 0x160 ~ 0x169 또는 0x170 ~ 0x179). S.6 참조.

#### S.4.2 CAN ID 표

출처: `SDK:piper_sdk/piper_msgs/msg_v2/can_id.py` (class `CanIDPiper`), V3 추가분은 `SDK:piper_sdk/piper_msgs/msg_v3/can_id.py`.

| CAN ID | 이름 (소스의 enum) | 방향과 내용 |
|---|---|---|
| `0x2A1` | `ARM_STATUS_FEEDBACK` | 팔 상태 피드백 |
| `0x2A2` ~ `0x2A4` | `ARM_END_POSE_FEEDBACK_1/2/3` | 말단 자세 피드백 |
| `0x2A5` ~ `0x2A7` | `ARM_JOINT_FEEDBACK_12/34/56` | 관절 피드백 |
| `0x2A8` | `ARM_GRIPPER_FEEDBACK` | 그리퍼 피드백 |
| `0x2AA` ~ `0x2AC` | `ARM_IK_JOINT_FEEDBACK_12/34/56` (V3만, "基于V1.8-8版本后") | IK 관절 피드백 |
| `0x150` | `ARM_MOTION_CTRL_1` | 비상정지 / 궤적 / 드래그 teaching |
| `0x151` | `ARM_MOTION_CTRL_2` | 제어 모드 / MOVE 모드 / 속도 백분율 / MIT |
| `0x152` ~ `0x154` | `ARM_MOTION_CTRL_CARTESIAN_1/2/3` | 직교 좌표 명령 X&Y, Z&RX, RY&RZ |
| `0x155` ~ `0x157` | `ARM_JOINT_CTRL_12/34/56` | 관절 명령 |
| `0x158` | `ARM_CIRCULAR_PATTERN_COORD_NUM_UPDATE_CTRL` | MoveC 좌표 번호 갱신 |
| `0x159` | `ARM_GRIPPER_CTRL` | 그리퍼 명령 |
| `0x15A` ~ `0x15F` | `ARM_JOINT_MIT_CTRL_1` ~ `_6` | 관절별 MIT 명령 |
| `0x470` | `ARM_MASTER_SLAVE_MODE_CONFIG` | 마스터/슬레이브 설정 |
| `0x471` | `ARM_MOTOR_ENABLE_DISABLE_CONFIG` | 모터 enable/disable |
| `0x472` | `ARM_SEARCH_MOTOR_MAX_SPD_ACC_LIMIT` | 각도/최대 속도/가속도 제한 조회 |
| `0x473` | `ARM_FEEDBACK_CURRENT_MOTOR_ANGLE_LIMIT_MAX_SPD` | 조회 응답 |
| `0x474` | `ARM_MOTOR_ANGLE_LIMIT_MAX_SPD_SET` | 각도 제한/최대 속도 설정 |
| `0x475` | `ARM_JOINT_CONFIG` | 관절 설정 (영점, 가속도, 에러 지움) |
| `0x476` | `ARM_INSTRUCTION_RESPONSE_CONFIG` / `ARM_FEEDBACK_RESP_SET_INSTRUCTION` | 설정 명령 응답 |
| `0x477` | `ARM_PARAM_ENQUIRY_AND_CONFIG` | 파라미터 조회와 설정 |
| `0x478` | `ARM_FEEDBACK_CURRENT_END_VEL_ACC_PARAM` | 말단 속도/가속도 파라미터 피드백 |
| `0x479` | `ARM_END_VEL_ACC_PARAM_CONFIG` | 말단 속도/가속도 파라미터 설정 |
| `0x47A` / `0x47B` | `ARM_CRASH_PROTECTION_RATING_CONFIG` / `_FEEDBACK` | 충돌 보호 등급 설정 / 피드백 |
| `0x47C` | `ARM_FEEDBACK_CURRENT_MOTOR_MAX_ACC_LIMIT` | 최대 가속도 제한 피드백 |
| `0x47D` / `0x47E` | `ARM_GRIPPER_TEACHING_PENDANT_PARAM_CONFIG` / `_FEEDBACK` | 그리퍼/teach pendant 파라미터 |
| `0x481` ~ `0x486` | `ARM_FEEDBACK_JOINT_VEL_ACC_1` ~ `_6` | 관절별 말단 속도/가속도 주기 피드백 (켜야 나옴) |
| `0x121` | `ARM_LIGHT_CTRL` | 조명 제어 |
| `0x251` ~ `0x256` | `ARM_INFO_HIGH_SPD_FEEDBACK_1` ~ `_6` | 드라이버 고속 피드백 (속도, 전류, 위치) |
| `0x261` ~ `0x266` | `ARM_INFO_LOW_SPD_FEEDBACK_1` ~ `_6` | 드라이버 저속 피드백 (전압, 온도, 상태, 버스 전류) |
| `0x422` | `ARM_CAN_UPDATE_SILENT_MODE_CONFIG` | 펌웨어 업데이트 silent 모드 |
| `0x4AF` | `ARM_FIRMWARE_READ` | 펌웨어 버전 읽기 |
| `0x191` | (enum 없음, `ReqMasterArmMoveToHome`에서 직접 사용) | 마스터 팔 영점 복귀 요청 |
| `0x181` ~ `0x186` | (piper_sdk `can_id.py`에는 없음) | pyAgxArm 문서의 CPV 명령 ID (`AGX:docs/piper/firmware_reference.md`) |

#### S.4.3 피드백 주기와 명령 송신 주기

출처에 적힌 것만 정리한다.

| 내용 | 출처 |
|---|---|
| README의 읽기 예제: `print(piper.GetArmJointMsgs())` 후 `time.sleep(0.005)# 200hz` | `SDK:README.MD` §3 |
| 데모의 명령 루프 주기: 관절 데모와 그리퍼 데모는 `time.sleep(0.005)`, 말단 자세 데모는 `time.sleep(0.01)`. 매 루프마다 `MotionCtrl_2`, `JointCtrl`(또는 `EndPoseCtrl`), `GripperCtrl`을 다시 보낸다 | `SDK:piper_sdk/demo/V2/piper_ctrl_joint.py`, `piper_ctrl_gripper.py`, `piper_ctrl_end_pose.py` |
| 메시지별 수신 fps를 읽는 방법: 각 getter 반환 객체의 `.Hz` (예: `piper.GetArmJointMsgs().Hz`), 전체는 `piper.GetCanFps()` | `SDK:piper_sdk/demo/V2/piper_read_all_fps.py` |
| "The normal frame rate is around 3040 (connecting a single arm)." (`GetCanFps()` 값, 팔 1대 연결 시) | `SDK:assets/Q&A.MD` §4, `SDK:piper_sdk/demo/V2/piper_set_can.py` 주석 |
| SDK 내부 fps 계산 주기 `set_cal_fps_time_interval(0.1)`, `CanMonitor` 스레드 20 Hz (0.05 s 대기) | `piper_interface_v2.py` line 476, 716; `SDK:CHANGELOG.MD` 0.3.0 |
| 이슈 #130 (2026-10-27, OWNER 계정 agilexrobotics 답변): "The PiPER's 200 Hz feedback rate is an inherent limitation of the arm's main controller and cannot be changed. This limitation applies to both MIT mode and position control mode. Subsequent firmware versions have not changed the feedback rate. We recommend using a 200 Hz control rate for your external controller." | https://github.com/agilexrobotics/piper_sdk/issues/130 |
| 이슈 #80 (contributor kehuanjack 답변): "可以尝试一下200Hz，循环中建议加点sleep，可以避免阻塞sdk的线程" (200 Hz를 시도해 볼 것, 루프 안에 sleep을 넣어 SDK 스레드가 막히지 않게 할 것) | https://github.com/agilexrobotics/piper_sdk/issues/80 |
| 이슈 #67 (collaborator RosenYin): 펌웨어 수정 후 "200hz 发送单一点位持续5min" (200 Hz로 단일 점을 5분간 송신) 테스트에서 떨림이 없었다고 답변 | https://github.com/agilexrobotics/piper_sdk/issues/67 |
| piper_ros 이슈 #19 (contributor HoranTian): ROS 노드의 `/end_pose`, `/joint_states_single` 발행은 200 Hz로 유지되는 것이 테스트 결과라고 답변 | https://github.com/agilexrobotics/piper_ros/issues/19 |

SDK 문서(README, INTERFACE_V2/V3, Q&A, CHANGELOG)에는 "최대 명령 송신 주기"나 "피드백 주기"를 수치로 명시한 문장이 없다. 위 200 Hz 수치의 공식 근거는 README 예제의 주석과 이슈 답변이다. 명령 대 피드백 지연(latency)의 공식 수치는 미확인 (unverified. 이슈 #130의 질문자가 "~32 ms"를 언급했지만 maintainer 답변은 이 수치에 대해 말하지 않았다).

---

### S.5 SDK 내장 FK, DH 표, IK 피드백, TCP

#### S.5.1 FK API

- 클래스: `C_PiperForwardKinematics` (`SDK:piper_sdk/kinematics/piper_fk.py`), `piper_sdk` 최상위에서 export된다.
- 인터페이스에서의 사용: 생성자에서 `self._piper_fk = C_PiperForwardKinematics(self._dh_is_offset)` (`piper_interface_v2.py` line 439).
- `EnableFkCal()` / `DisableFkCal()` / `isCalFk()`: SDK 내부 수신 스레드에서 FK를 계산할지 여부. 기본은 꺼짐 (`_start_sdk_fk_cal = False`). 켜면 CAN 프레임을 파싱할 때마다 `_UpdatePiperFeedbackFK()`와 `_UpdatePiperCtrlFK()`가 실행된다 (`ParseCANFrame`, line 871 ~ 873).
- CPU 비용 경고: "After enabling fk calculation, the reading thread will occupy a high CPU, please enable it as needed" (`SDK:CHANGELOG.MD` 0.3.0). 데모 주석: "由于计算在单一线程中十分耗费资源，打开后会导致cpu占用率上升接近一倍" (단일 스레드에서 계산 비용이 커서 켜면 CPU 점유율이 거의 두 배로 오른다) (`SDK:piper_sdk/demo/V2/piper_read_fk.py`).
- `GetFK(mode: Literal["feedback", "control"] = "feedback")` (line 1056): `"feedback"`은 `GetArmJointMsgs`의 피드백 관절각으로, `"control"`은 `GetArmJointCtrl`의 관절 제어 메시지(마스터 팔 모드에서 보내는 0x155 ~ 0x157)로 계산한 결과를 돌려준다 (`SDK:CHANGELOG.MD` 0.1.14). 그 외 문자열은 `ValueError`.
- "Normal data will be obtained only after the `EnableFkCal` function is called, otherwise all data will be 0" (`INTERFACE_V2.MD`).
- 반환값: 6x6 list. 각 행은 관절 1 ~ 6(link1 ~ link6)의 base_link 기준 자세 `[X, Y, Z, RX, RY, RZ]`이고 `[-1]`이 joint 6의 자세다.
- 단위 문서 불일치: `INTERFACE_V2.MD`는 "XYZ units are in 0.001mm, RX, RY, RZ units are in 0.001degrees"라고 적었다. 그러나 `GetFK` docstring은 "The units for XYZ are in millimeters (mm), and for RX, RY, RZ are in degrees"이고, `CalFK` docstring도 "'xyz': unit mm; 'rpy': unit degree"이며, 코드상 DH의 길이가 mm 값(예: 285.03)이고 스케일 변환이 없다. 코드 기준으로는 mm와 deg이다.
- 입력: `CalFK(cur_j)`의 `cur_j`는 rad 단위의 관절각 6개. 인터페이스 내부에서는 `joint_n / (1000 * RADIAN)` (RADIAN = 180/π)으로 0.001 deg를 rad로 바꿔 넣는다 (line 2426 ~ 2431).
- FK 클래스를 CAN 없이 직접 쓰는 것도 가능하다: `C_PiperForwardKinematics(dh_is_offset).CalFK([j1..j6 in rad])`.

#### S.5.2 DH 표 (소스에 적힌 그대로)

`SDK:piper_sdk/kinematics/piper_fk.py` line 15 ~ 26. 주석: "_a: link lengths, _alpha: link twists, _theta: joint angles, _d: link offsets". 길이 단위 mm, 각도 rad (`__LinkTransformtion` docstring).

`dh_is_offset == 0x00` (이전 DH, README 기준 "before S-V1.6-3"):

```python
self._a     = [0, 0, 285.03, -21.98, 0, 0]
self._alpha = [0, -self.PI / 2, 0, self.PI / 2, -self.PI / 2, self.PI / 2]
self._theta = [0, -self.PI * 174.22 / 180, -100.78 / 180 * self.PI, 0, 0, 0]
self._d     = [123, 0, 0, 250.75, 0, 91]
self.init_pos = [55.0, 0.0, 205.0, 0.0, 85.0, 0.0]  # unit xyz-mm, rpy-degree
```

`dh_is_offset == 0x01` (기본값, 새 DH, "after S-V1.6-3 firmware"; 코드 주석 "if j2, j3 offset 2°"):

```python
self._a     = [0, 0, 285.03, -21.98, 0, 0]
self._alpha = [0, -self.PI / 2, 0, self.PI / 2, -self.PI / 2, self.PI / 2]
self._theta = [0, -self.PI * 172.22 / 180, -102.78 / 180 * self.PI, 0, 0, 0]
self._d     = [123, 0, 0, 250.75, 0, 91]
self.init_pos = [56.128, 0.0, 213.266, 0.0, 85.0, 0.0]  # unit xyz-mm, rpy-degree
```

두 표의 차이: `_a`, `_alpha`, `_d`는 동일하다. `_theta`(관절각에 더하는 offset)의 index 1(joint 2)이 −174.22 deg에서 −172.22 deg로, index 2(joint 3)가 −100.78 deg에서 −102.78 deg로 바뀐다 (각각 2 deg 차이, 부호 반대). `init_pos`도 `[55.0, 0.0, 205.0, ...]`에서 `[56.128, 0.0, 213.266, ...]`로 바뀐다.

문서 불일치: 클래스 docstring과 `INTERFACE_V2.MD`/`INTERFACE_V3.MD`는 "Does the j1-j2 offset by 2° in the DH parameters?"라고 적었지만, FK 코드의 주석은 "if j2, j3 offset 2°"이고 실제로 바뀌는 값도 joint 2와 joint 3의 theta offset이다.

DH 규약: 소스에는 "Denavit-Hartenberg parameters"라고만 적혀 있고 standard/modified를 이름으로 밝히지 않는다. 다만 변환 행렬의 형태가 코드에 그대로 있다 (`__LinkTransformtion(alpha, a, theta, d)`, line 97 ~ 116):

```
T = [ cθ,      -sθ,      0,    a     ]
    [ sθ·cα,   cθ·cα,   -sα,  -sα·d  ]
    [ sθ·sα,   cθ·sα,    cα,   cα·d  ]
    [ 0,       0,        0,    1     ]
```

`CalFK`는 `c_theta = cur_j[i] + self._theta[i]`로 offset을 더하고 `T01·T12·...·T56`을 순서대로 곱한다. 같은 수치를 담은 `SDK:piper_sdk/piper_param/constants.py`의 표는 이름이 `ROBOT_MDH_PRESET`이고 주석이 "预定义机械臂 MDH 参数 ... 每个元素为 (d, a, alpha, theta_offset)，单位: m / rad"이며, pyAgxArm CHANGELOG는 이것을 "Modified Denavit–Hartenberg parameters"라고 부른다. 즉 공식 출처가 명시적으로 "modified DH"라고 부르는 것은 constants.py와 pyAgxArm 쪽이다.

`constants.py`의 `ROBOT_MDH_PRESET["piper"]` (각 원소 `(d, a, alpha, theta_offset)`, m / rad, 원문 그대로):

```python
"piper": (
    (0.123, 0.0, 0.0, 0.0),
    (0.0, 0.0, -1.5707963267948966, -3.0058060377846343),
    (0.0, 0.28502999999999995, 0.0, -1.793849405199772),
    (0.25075, -0.02198, 1.5707963267948966, 0.0),
    (0.0, 0.0, -1.5707963267948966, 0.0),
    (0.091, 0.0, 1.5707963267948966, 0.0),
),
```

참고로 −172.22 deg = −3.00580603778 rad, −102.78 deg = −1.79384940520 rad이므로 이 preset은 `dh_is_offset == 0x01` 표와 같은 값이다 (단위만 m). 같은 파일에 `piper_h`, `piper_l`, `piper_x`, `nero`의 preset도 있다 (예: `piper_h`는 d4 = 0.25575, d6 = 0.0963; `piper_l`은 a3 = 0.33823, d4 = 0.32075, a4 = −0.02301).

Euler 각 추출 (`__MatrixToeula`, line 27 ~ 54): 일반 경우 `pitch = atan2(-T[8], sqrt(T[0]^2 + T[4]^2))`, `yaw = atan2(T[4]/cos(pitch), T[0]/cos(pitch))`, `roll = atan2(T[9]/cos(pitch), T[10]/cos(pitch))`. 반환 순서는 `[x, y, z, roll, pitch, yaw]`. `T[8]`이 ±1 근처(임계 0.0001)이면 pitch를 ±90 deg로, yaw를 0으로 둔다.

URDF와 FK의 일치 여부에 대한 공식 설명은 SDK 저장소에서 찾지 못했다: 미확인 (unverified. README, Q&A, CHANGELOG, INTERFACE 문서를 확인함).

#### S.5.3 pyAgxArm의 FK

- `robot.fk(joint_angles: list[float]) -> list[float]`: 입력 rad 6개, 출력 flange 자세 `[x, y, z, roll, pitch, yaw]` (m, rad, base frame). "offline computation (no CAN I/O)" (`AGX:docs/piper/piper_api.md`).
- `get_mdh(robot)`, `fk_from_mdh(mdh, joint_radians)` (`AGX:CHANGELOG.md` 1.0.0, 구현은 `AGX:pyAgxArm/utiles/mdh_kinematics.py`).

#### S.5.4 IK 관련

- piper_sdk에는 IK solver 함수가 없다 (kinematics 디렉터리에는 `piper_fk.py`만 있다). `EndPoseCtrl` (MOVE P/L/C)의 IK는 팔의 컨트롤러가 수행한다.
- V3 `GetArmIKJointMsgs()` (`piper_interface_v3.py` line 378): 컨트롤러가 계산한 IK 관절각 피드백 (CAN `0x2AA` ~ `0x2AC`, 0.001 deg). "IK joint feedback is not published immediately after the arm is powered on. Set the arm to MOVE P mode and send a corresponding end-pose control command first; after that trigger, the arm will keep publishing IK joint feedback frames." 펌웨어 V1.8-8 이후.
- 데모: `SDK:piper_sdk/demo/V3/V3_piper_read_ik_joint.py` (읽기만), `V3_piper_movep_and_read_ik_joint.py` (`MotionCtrl_2(0x01, 0x00, 100, 0x00)`, `EndPoseCtrl(...)`로 트리거한 뒤 0.005 s 주기로 읽기).
- pyAgxArm: `get_ik_joint_angles()` (rad, `PiperFW.V188` 이상, "Only available after calling move_p()"). "It reflects the joint solution the controller selected for the target pose, which may differ from the measured joint angles" (`AGX:docs/piper/piper_api.md`).
- 외부 IK 참고처로 collaborator가 안내한 것: piper_ros `noetic` 브랜치의 `src/piper/scripts/piper_pinocchio` (이슈 #96, #125 답변).

#### S.5.5 TCP offset

- piper_sdk에는 `SetTcpOffset` 같은 API가 없다. 데모 `SDK:piper_sdk/demo/V2/piper_read_tcp_pose.py`가 사용자 코드 수준에서 `apply_tool_offset(pose, tool_offset)`을 구현한다: 입력 `pose = (X, Y, Z, RX, RY, RZ)` (0.001 mm, 0.001 deg), `tool_offset = (tool_x, tool_y, tool_z)` (m, J6 좌표계에서의 TCP 좌표), `R = Rz * Ry * Rx`로 회전시켜 TCP의 XYZ (0.001 mm)만 반환한다. 데모 값: `tool_offset = (0, 0, 0.145)  # Z轴偏移145mm`.
- pyAgxArm에는 TCP API가 있다: `set_tcp_offset(pose: list[float])` (`[x, y, z, roll, pitch, yaw]`, m / rad, flange 좌표계, "only saved in the SDK/Driver instance and is not sent to the controller"), `get_tcp_pose()`, `get_flange2tcp_pose()`, `get_tcp2flange_pose()` (`AGX:docs/piper/piper_api.md` "TCP Related").

---

### S.6 마스터/슬레이브 (leader-follower) 모드

#### S.6.1 설정 방법

`MasterSlaveConfig(linkage_config, feedback_offset, ctrl_offset, linkage_offset)` (CAN `0x470`, `piper_interface_v2.py` line 3042):

| 인자 | 값 |
|---|---|
| `linkage_config` | `0x00` Invalid, `0xFA` "Set as teaching input arm" (마스터), `0xFC` "Set as motion output arm" (슬레이브) |
| `feedback_offset` | `0x00` offset 없음 / 기본 복원, `0x10` 피드백 base ID를 2Ax에서 2Bx로, `0x20` 2Ax에서 2Cx로 |
| `ctrl_offset` | `0x00` offset 없음 / 기본 복원, `0x10` 제어 base ID를 15x에서 16x로, `0x20` 15x에서 17x로 |
| `linkage_offset` | `0x00` offset 없음 / 기본 복원, `0x10` 연동 모드 제어 대상 주소 base ID를 15x에서 16x로, `0x20` 15x에서 17x로 |

예시 (`SDK:assets/double_piper.MD`, `SDK:README.MD`):

```python
# 마스터로 설정
C_PiperInterface(can_name='can0', judge_flag=True).MasterSlaveConfig(0xFA, 0, 0, 0)
# 슬레이브로 설정
C_PiperInterface(can_name='can0', judge_flag=True).MasterSlaveConfig(0xFC, 0, 0, 0)
```

데모: `SDK:piper_sdk/demo/V2/piper_set_master.py`, `piper_set_slave.py` (둘 다 `ConnectPort()` 후 `MasterSlaveConfig` 호출). 상위 PC 소프트웨어(host computer)로도 설정할 수 있다 (`double_piper.MD`, 그림 `host_computer_set_ms.png`).

#### S.6.2 출처가 말하는 동작과 주의점

| 내용 | 출처 |
|---|---|
| 배선: "Connect the two robotic arms to a CAN module, and connect the CANs of the master and slave arms." (그림 `assets/pictures/wire_connection.PNG`, 이 조사에서 이미지 내용은 읽지 않았다) | `SDK:assets/double_piper.MD` §1 |
| 전원 순서: "Power on the slave arm first, then the master arm, wait a few seconds, and then you can perform remote control." 실패하면 CAN 선 연결을 확인하고 전원을 껐다 켠다 | 같은 문서 §1 |
| 원리: "The master arm sends control instructions with canid 0x155, 0x156, 0x157, 0x159, and 0x151, sets the slave arm to joint control mode and high follow mode, and the slave arm receives the mode control instructions and target joint angles sent by the master arm and moves." | 같은 문서 §2 |
| 마스터 팔: "only sends control frame messages, canid 0x155, 0x156, 0x157, 0x159, 0x151." 슬레이브 팔: "all feedback messages except control messages." | 같은 문서 §2.1 |
| 마스터가 보낸 명령 읽기: `GetArmJointCtrl()` (관절, 0.001 deg), `GetArmGripperCtrl()` (그리퍼, µm). 슬레이브 피드백 읽기: `GetArmJointMsgs()`, `GetArmGripperMsgs()` | 같은 문서 §2.1 |
| "reading joint feedback requires the robot to be in slave mode. If it is in master mode, the robot will not respond." 슬레이브로 바꾸는 코드: `piper.MasterSlaveConfig(0xFC, 0, 0, 0)` | `SDK:README.MD` §3 |
| 전원 재투입: "If the robotic arm is in master arm mode, after sending the command to set it to slave arm mode, the arm needs to be restarted for the change to take effect." 마스터로 설정하는 쪽의 주석은 "直接设置即可" (바로 설정하면 됨) | `SDK:piper_sdk/demo/V2/README.MD` 끝의 Note, `piper_set_slave.py` / `piper_set_master.py` 주석 |
| "主臂模式下无法使能机械臂" (마스터 팔 모드에서는 팔을 enable할 수 없다) | `SDK:piper_sdk/demo/V2/piper_ctrl_enable.py` 주석 |
| 슬레이브를 SDK로 직접 제어할 때: 마스터-슬레이브 제어 모드에서 위치-속도 제어 모드로 바꾸려면 먼저 reset (`MotionCtrl_1(0x02,0,0)`)이 필요하다. high follow mode를 유지한 채 제어하려면 `MotionCtrl_2`의 `is_mit_mode`를 `0xAD`로 준다 | `SDK:assets/double_piper.MD` §2.2 |
| "**When controlling the slave arm, the master arm and the slave arm need to be disconnected. You can unplug the master arm's aviation plug and then run the slave arm control program. Otherwise, even if the program is executed, the slave arm will be out of control because the master arm is always sending slave arm control commands**" | 같은 문서 §2.2 끝 |
| `FK 'control'` 모드는 마스터 팔 모드에서 보내는 관절 제어 메시지를 사용한다 | `SDK:CHANGELOG.MD` 0.1.14 |
| `ReqMasterArmMoveToHome(mode)` (0x191, 펌웨어 V1.7-4 이후) | S.3.5 |

이슈에서 확인된 추가 사실 (maintainer 답변, 상세는 S.9):

- 팔 2대를 독립적으로 제어하려면 USB-CAN 모듈 2개가 필요하다 (#77, RosenYin: "要独立控制两条臂，必须链接两个模块").
- 관절 피드백이 0으로만 나오면 팔이 마스터 모드일 가능성이 높으니 `piper_set_slave.py`로 슬레이브로 설정하라. 모드 전환 시 팔의 전원이 빠지므로 영점 위치에 놓고 설정하라 (#76, RosenYin).
- 마스터와 슬레이브가 같은 CAN 모듈을 공유할 때 펌웨어 버전 요청을 보내면 양쪽이 같은 CAN ID로 응답해 이상 동작이나 버전 읽기 실패가 생길 수 있다 (agx_arm_ros PR #7 설명).
- 마스터 모드(0xFA)에서는 말단 자세/관절 피드백이 오지 않는다는 사용자 보고 (#41, maintainer 답변 없음).

pyAgxArm의 대응 API (`AGX:docs/piper/piper_api.md` "Leader-Follower Arm"): `set_leader_mode()` ("leader zero-force drag mode"), `set_follower_mode()`, `move_leader_to_home()`, `move_leader_follower_to_home()`, `restore_leader_drag_mode()`, `get_leader_joint_angles()` (rad).

---

### S.7 CAN 설정

#### S.7.1 어댑터, 드라이버, bitrate, 필요 패키지

| 항목 | 출처가 말하는 내용 | 출처 |
|---|---|---|
| 지원 어댑터 | "The CAN module here only supports the robot arm's built-in CAN module, and does not support other CAN modules." | `SDK:README.MD` §2 |
| 커널 드라이버 | 공식 스크립트가 `sudo modprobe gs_usb`를 실행한다 (`can_muti_activate.sh`, `can_config.sh`; `can_activate.sh`에서는 주석 처리됨). `can_config.sh` 주석: "确保 gs_usb 驱动已正确安装" (gs_usb 드라이버가 설치되어 있어야 함). Jetson Orin Nano (Jetpack 6.0 이상)에서는 커널에 `gs_usb` 모듈을 넣어 다시 컴파일해야 한다 (`CONFIG_CAN_GS_USB=m`) | `SDK:piper_sdk/can_muti_activate.sh`, `can_config.sh`, `SDK:assets/Q&A.MD` §2 |
| "candleLight"라는 이름 | SDK 문서와 스크립트에는 나오지 않는다. 사용자 보고에서만 확인됨: `lsusb`에 "ID 1d50:606f OpenMoko, Inc. Geschwister Schneider CAN adapter" (piper_ros #8), "bytewerk candleLight USB to CAN adapter, USB VID:PID 1d50:606f" (pyAgxArm #72). 공식 문서 차원에서는 미확인 (unverified) | 이슈 본문 |
| bitrate | `1000000`. "`1000000` is the baud rate, which cannot be changed." 인터페이스 내부도 `C_STD_CAN(can_name, "socketcan", 1000000, ...)` | `SDK:README.MD` §2.2.1, `piper_interface_v2.py` line 430 |
| 필요 패키지 | `sudo apt update && sudo apt install can-utils ethtool`. `ip: command not found`이면 `sudo apt-get install iproute2` | `SDK:README.MD` §2, `SDK:assets/can_config.MD` |
| 다른 CAN 장치 사용 시 | `judge_flag=False` (예: `C_PiperInterface_V2("can0", False)`). PCIe-to-CAN이나 serial CAN 모듈이면 반드시 `False` | `SDK:README.MD` Notes, `SDK:assets/Q&A.MD` §4 |
| CAN FD | piper_sdk 문서에 언급 없음: 미확인 (unverified) | - |

#### S.7.2 공식 스크립트와 CLI

모든 스크립트는 `SDK:piper_sdk/` 아래에 있고 pip 패키지에 함께 설치된다 (`package_data`: `*.sh`).

| 스크립트 / 명령 | 용도와 사용법 | 출처 |
|---|---|---|
| `piper-can find` | 내부적으로 `find_all_can_port.sh` 실행. 감지된 CAN 인터페이스와 USB 주소를 출력: `Interface can0 is connected to USB port 3-1.4:1.0` | `SDK:piper_sdk/cli/can.py`, `find_all_can_port.sh` |
| `piper-can activate [can_name] [bitrate] [--usb-port X]` | 내부적으로 `can_activate.sh` 실행. 기본 `can_name=can0`, `bitrate=1000000`. 예: `piper-can activate can0 1000000`, `piper-can activate can_piper 1000000 --usb-port "3-1.4:1.0"`. Linux 전용 (`platform.system() != "Linux"`이면 에러) | `SDK:piper_sdk/cli/can.py` |
| `can_activate.sh [CAN_NAME] [BITRATE] [USB_ADDRESS]` | 단일 모듈 활성화. `$1` 기본 `can0`, `$2` 기본 `1000000`, `$3`은 선택(USB 하드웨어 주소). CAN 인터페이스가 1개가 아닌데 USB 주소를 주지 않으면 각 인터페이스의 USB 주소를 출력하고 종료. 동작: `ip link set <if> down`, `ip link set <if> type can bitrate <BITRATE>`, `ip link set <if> up`, 이름이 다르면 `ip link set <if> name <CAN_NAME>`. `dpkg -l`로 `ethtool`, `can-utils` 설치 여부를 검사 | `SDK:piper_sdk/can_activate.sh` |
| `can_muti_activate.sh [--ignore]` | 여러 모듈 동시 활성화. 스크립트 상단의 연관 배열 `USB_PORTS["<bus-info>"]="<can_name>:<bitrate>"`를 편집해서 쓴다. 대상 이름이 중복이면 에러로 종료. 감지된 모듈 수가 `USB_PORTS` 항목 수와 다르면 계속할지 묻는다 (`--ignore`로 검사를 건너뜀). `sudo modprobe gs_usb` 실행 후 각 인터페이스의 `bus-info`를 `ethtool -i`로 읽어 매핑대로 bitrate 설정, 이름 변경, up | `SDK:piper_sdk/can_muti_activate.sh` |
| `can_config.sh` | 구버전 통합 스크립트. 변수 `EXPECTED_CAN_COUNT` (저장소 기본값 1). 1이면 `can_activate.sh`와 같은 인자 (`$1` 이름, `$2` bitrate, `$3` USB 주소), 1이 아니면 스크립트 안의 `USB_PORTS` 매핑(저장소 값: `USB_PORTS["1-2:1.0"]="can_left:1000000"`, `USB_PORTS["1-4:1.0"]="can_right:1000000"`)을 사용. 감지 수가 `EXPECTED_CAN_COUNT`와 다르면 에러 종료 | `SDK:piper_sdk/can_config.sh`, `SDK:assets/can_config.MD` |
| `can_find_and_config.sh <CAN_NAME> <BITRATE> <USB_ADDRESS> <TIMEOUT>` | 지정한 USB 주소에 CAN 장치가 나타날 때까지 5 s마다 확인하고(기본 timeout 120 s), 나타나면 `can_activate.sh`를 호출. USB 주소가 필수 | `SDK:piper_sdk/can_find_and_config.sh` |
| `find_all_can_port.sh` | 모든 CAN 인터페이스의 `bus-info` 출력 | `SDK:piper_sdk/find_all_can_port.sh` |

문서 불일치 두 가지:

- `SDK:README.MD` §2.3.1은 "In the `can_muti_activate.sh` file, the `EXPECTED_CAN_COUNT` parameter should be set ..."이라고 적었지만, 현재 `can_muti_activate.sh`에는 `EXPECTED_CAN_COUNT` 변수가 없다 (`USB_PORTS` 항목 수를 기대 개수로 쓴다). `EXPECTED_CAN_COUNT`는 `can_config.sh`에만 있다.
- 저장소에 들어 있는 `can_muti_activate.sh`의 기본 `USB_PORTS`는 `USB_PORTS["3-1.1:1.0"]="can_arm2:1000000"`과 `USB_PORTS["3-1.2:1.0"]="can_arm2:1000000"`으로 대상 이름이 둘 다 `can_arm2`다. 스크립트의 중복 이름 검사에 걸리므로 편집 없이 실행하면 에러로 종료된다 (스크립트 로직 기준).

#### S.7.3 양팔(CAN 모듈 2개) 구분 절차

출처: `SDK:README.MD` §2.3, `SDK:assets/can_config.MD`.

1. CAN 모듈을 하나만 꽂고 `piper-can find` (또는 `sudo ethtool -i can0 | grep bus`)로 `bus-info` 값을 기록한다. 예: `3-1.4:1.0`.
2. 두 번째 모듈을 "이전과 다른 USB 포트"에 꽂고 같은 방법으로 기록한다. 예: `3-1.1:1.0`. "If not previously activated, the first module will default to can0, and the second will be can1. If previously activated, the names will be the ones used before."
3. `can_muti_activate.sh`의 매핑을 수정한다:

```shell
USB_PORTS["3-1.4:1.0"]="can_left:1000000"
USB_PORTS["3-1.1:1.0"]="can_right:1000000"
```

4. `bash can_muti_activate.sh` 실행 후 `ifconfig`로 `can_left`, `can_right`가 보이는지 확인한다.
5. 코드에서는 `C_PiperInterface_V2("can_left")`, `C_PiperInterface_V2("can_right")`처럼 인스턴스를 따로 만든다.

구분 기준은 USB 포트의 하드웨어 주소(bus-info)다. `can_config.sh`의 주석은 "其实可以用一个can模块去插不同的usb，因为区分模块是根据usb地址来区分的" (모듈 구분은 USB 주소로 하므로 같은 모듈을 다른 USB에 꽂아가며 설정해도 된다)라고 적는다. 따라서 모듈을 다른 USB 포트에 꽂으면 매핑이 달라진다.

| 질문 | 출처가 말하는 내용 |
|---|---|
| udev rule (serial 번호 기반 고정 이름) | piper_sdk 문서와 스크립트에 udev rule 안내가 없다 (저장소 전체에서 "udev" 검색 결과 없음). 미확인 (unverified) |
| 팔 자체의 serial 번호로 구분 | 이슈 #56에서 collaborator는 "机械臂标识(其实是can模块的命名)" (팔 식별은 사실상 CAN 모듈의 이름)이며 활성화 스크립트로 USB 포트별 이름을 바꾸는 방식이라고 답했다. 팔 serial 번호를 읽는 API는 답변에 없다 |
| 재부팅 / 재연결 후 재실행 필요 여부 | 문서에 명시적인 문장이 없다: 미확인 (unverified). 다만 스크립트는 `ip link set`만 실행하고 영구 설정 파일을 만들지 않는다 (스크립트 내용 기준). `can_find_and_config.sh`는 장치가 나타날 때까지 기다렸다가 활성화하는 용도로 제공된다. 이슈 #79의 사용자는 통신이 끊길 때마다 "重新插拔激活CANsocket" (다시 꽂고 활성화)해야 했다고 보고했다 |
| USB 허브 | 공식 문서에 언급 없음. piper_ros #8의 사용자는 USB 허브 문제였고 PC에 직접 꽂자 인식되었다고 보고했다 (사용자 보고) |

#### S.7.4 Linux 외 플랫폼

| 플랫폼 | 출처가 말하는 내용 | 출처 |
|---|---|---|
| piper_sdk, Linux 외 | `piper-can find`/`activate`와 `.sh` 스크립트는 Linux 전용. 0.6.0 이상에서 serial port CAN (`bustype="slcan"`)을 지원하며 Q&A 제목은 "How to use the Piper SDK on a Mac"이다. 예: `C_PiperInterface_V2(can_auto_init=False)`, `CreateCanBus(can_name="/dev/ttyACM0", bustype="slcan", expected_bitrate=1000000, judge_flag=False)`, `ConnectPort(piper_init=False)`. 사전에 `sudo chmod 777 /dev/ttyACM0` | `SDK:assets/Q&A.MD` §4, `SDK:piper_sdk/demo/V2/piper_set_can.py` |
| piper_sdk, Windows | 0.6.2에서 "Windows and macOS share the receive/transmit bus"라는 코드 분기가 있으나, Windows 사용 절차를 안내하는 공식 문서는 piper_sdk 저장소에 없다: 미확인 (unverified). 0.7.0a1 `setup.py`는 `platforms=['Linux']` |
| pyAgxArm, Windows | `interface="agx_cando"`, `channel="0"`. 플러그인 `python-can-agx-cando` 필요: `pip3 install "git+https://github.com/agilexrobotics/python-can-agx-cando.git"`. 이 저장소 README: "Local `python-can` plugin backed by `cando.dll`", "provide a Windows `python-can` backend", "Non-Windows source installs are blocked during packaging" | `AGX:README.md`, https://github.com/agilexrobotics/python-can-agx-cando (README.md) |
| pyAgxArm, macOS | `interface="slcan"`, `channel="/dev/ttyACM0"`, 사전에 `sudo chmod 777 /dev/ttyACM0` | `AGX:README.md`, `AGX:docs/can_user.md` |
| pyAgxArm, WSL2 | `AGX:docs/wsl2_usb_can_guide.md` 제공. pyAgxArm #19: WSL에서는 USB 연결(`usbipd attach`) 후 팔 전원을 켜는 순서를 지켜야 한다는 사용자 보고와 문서화 |

pyAgxArm의 Linux CAN 스크립트는 `pyAgxArm/scripts/ubuntu` 아래에 같은 이름(`find_all_can_port.sh`, `can_activate.sh`, `can_muti_activate.sh`)으로 있고 절차도 같다. 수동 활성화 예: `sudo ip link set can0 up type can bitrate 1000000` (`AGX:docs/can_user.md`).

---

### S.8 펌웨어 버전 의존성

#### S.8.1 펌웨어 버전 읽는 법

```python
piper = C_PiperInterface("can0")
piper.ConnectPort()
time.sleep(0.025)  # It takes time to read the firmware feedback frame, otherwise -0x4AF will be fed back
print(piper.GetPiperFirmwareVersion())
```

출처: `SDK:README.MD` §3 (데모 `piper_read_firmware.py`는 0.03 s 대기). `ConnectPort()`의 `PiperInit()`이 조회 명령(0x4AF)을 이미 보낸다. 다시 조회하려면 `SearchPiperFirmwareVersion()` 호출 후 0.025 s쯤 뒤에 읽는다 (데모의 주석 처리된 코드). 반환 문자열은 `S-V`로 시작하는 8자 (예: 이슈에서 보고된 `S-V1.8-6`). pyAgxArm: `get_firmware()` (형식 "S-VX.X-X"; 이슈 #62에서 보고된 반환 예: `'hardware_version': 'H-V1.2-1'`, `'software_version': 'S-V1.8-9'`).

#### S.8.2 기능과 펌웨어 버전의 대응 (출처 문구 그대로)

| 펌웨어 조건 | 내용 | 출처 |
|---|---|---|
| V1.5-2 미만 | "0.0.x supports SDKs for robot arm firmware versions before V1.5-2" | `SDK:README.MD` §1.3 |
| V1.5-2 이상 | V2 인터페이스 ("Based on version V1.5-2 frimware and later"), MOVE M (`0x04`), `installation_pos`, `MotorMaxSpdSet`, `GripperTeachingPendantParamConfig`, 0x47E 조회, 무효값 0x7FFF 추가 | `SDK:assets/V2/INTERFACE_V2.MD`, `piper_interface_v2.py` docstring |
| V1.5-8 경계 | `max_joint_spd` 단위: V1.5-8 미만 0.001 rad/s, V1.5-8 이상 0.01 rad/s | `SDK:CHANGELOG.MD` 0.7.0a1, `INTERFACE_V2.MD` |
| S-V1.6-3 경계 | `dh_is_offset`: "The old version is before S-V1.6-3, and the new version is after S-V1.6-3 firmware" (0 = old, 1 = new) | `SDK:README.MD` §3 |
| V1.6.5 | `mode_feed` `0x05` MOVE_CPV "Based on V1.6.5" | `INTERFACE_V2.MD` `GetArmStatus` |
| V1.7-4 이상 | `ReqMasterArmMoveToHome` (0x191) | `SDK:CHANGELOG.MD` 0.4.0 |
| V1.8-1 이상 | `move_mode` `0x05` MOVE CPV "Based on version V1.8-1 and later" (바로 위 V1.6.5 표기와 서로 다름: 문서 불일치) | `piper_interface_v2.py` line 2639 |
| 1.8-2 이하 | 피드백 토크 처리: J1-3 = effort * 4, J4-6 = effort | `SDK:assets/Q&A.MD` §3.2 |
| S-V1.8-3 ~ S-V1.8-7 | pyAgxArm `PiperFW.V183`: MIT `t_ff` 스케일 처리 변경 (마스터 컨트롤러가 계수 b를 적용) | `AGX:docs/piper/firmware_reference.md` |
| S-V1.8-5 미만 | pyAgxArm `move_js` 경고: "On older firmware versions (below `S-V1.8-5`), if the robotic arm is currently in follower mode and you want to switch to position-velocity control mode, you need to first execute `robot.reset()`..." | `AGX:docs/piper/piper_api.md` |
| V1.8-8 이상 | V3 인터페이스: MOVE M = `0x06`, MIT `t_ref` 12 bit / [-16.0, 16.0] / CRC 없음, IK 관절 피드백 0x2AA ~ 0x2AC, `installation_pos=0x04`, gripper width/angle 모드 | `SDK:README.MD`, `SDK:assets/V3/CHANGELOG-V3.MD`, `piper_interface_v3.py` |
| S-V1.8-9 이상 | pyAgxArm `PiperFW.V189`: `piper_x`의 `move_mit` 관절 4/5 부호 수정 (PiPER 기본 모델에는 V188과 같음) | `AGX:docs/piper/firmware_reference.md` |

"MIT 모드는 펌웨어 1.7-3 이상" 같은 문장은 piper_sdk 저장소(README, CHANGELOG, INTERFACE 문서, 소스 주석)에서 찾지 못했다: 미확인 (unverified). 저장소에서 MIT(MOVE M)에 붙어 있는 버전 표기는 "V1.5-2 and later"이다. 이슈 답변에서 언급된 펌웨어 버전(1.7-6 이상에서 MIT 떨림 수정, 1.8-6 이상에서 MIT 모드와 위치-속도 모드 전환 버그 수정 등)은 S.9 참조.

펌웨어 파일의 공개 다운로드 위치는 SDK 문서에 없다: 미확인 (unverified). 이슈 답변에서는 maintainer가 이메일로 보내준다고 안내한다 (#67, pyAgxArm #17).

---

### S.9 텔레오퍼레이션 관련 GitHub 이슈

표기: 답변자 역할은 GitHub가 표시하는 author association이다 (`OWNER` = agilexrobotics 계정, `COLLABORATOR` = RosenYin, kehuanjack(pyAgxArm / agx_arm_ros), `CONTRIBUTOR` = kehuanjack(piper_sdk), HoranTian). 그 외 계정의 댓글은 "사용자 보고"로 적었다. 이슈 내용은 개별 보고이며 일반화된 사실이 아니다. 상태는 2026-11-25 조회 기준.

#### S.9.1 명령 주기, 지연, 떨림

| 이슈 | 상태 / 날짜 | 요약 (원문에 충실하게) | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #130](https://github.com/agilexrobotics/piper_sdk/issues/130) "feedback fixed at 200 Hz and no response gain from >200 Hz position commands — is 1 kHz control possible?" | open / 2026-10-26 | 펌웨어 S-V1.8-2. C++ SocketCAN으로 0x155 ~ 0x157을 1 kHz로 보낼 수 있지만 피드백은 200 Hz로 오고, 200 Hz보다 빠르게 보내도 응답이 나아지지 않았다고 보고. 약 32 ms의 명령 대 피드백 지연이 예상된 것인지 질문 | OWNER (2026-10-27): 200 Hz 피드백은 메인 컨트롤러의 고유한 한계이며 바꿀 수 없다. MIT 모드와 위치 제어 모드 모두에 해당한다. 이후 펌웨어에서도 바뀌지 않았다. 외부 컨트롤러는 200 Hz 제어 주기를 권장한다. (지연 수치에 대한 답은 없음) |
| [piper_sdk #80](https://github.com/agilexrobotics/piper_sdk/issues/80) "频繁发送命令会有响应延迟/卡顿？" | closed / 2025-09-23 | 다른 6D 자세 장치를 실시간으로 팔 제어에 매핑할 때 뚜렷한 끊김/지연이 있다. 최대 제어 주파수를 질문 (SDK 0.4.1) | CONTRIBUTOR kehuanjack: 200 Hz를 시도해 보고, 루프 안에 sleep을 넣어 SDK 스레드가 막히지 않게 하라 |
| [piper_sdk #10](https://github.com/agilexrobotics/piper_sdk/issues/10) "How to tune gains of JointCtrl for remote teleoperation?" | closed / 2025-01-02 | GELLO 유사 컨트롤러로 `JointCtrl`을 고주파로 보내는데 공식 마스터-슬레이브 영상보다 훨씬 느리다고 보고. `MotorAngleLimitMaxSpdSet`을 크게 해도 도움이 안 되고 `EndSpdAndAccParamSet`은 효과가 없어 보였다 | COLLABORATOR RosenYin: 마스터-슬레이브 모드에서 `MotionCtrl_2(0,0,0,0xAD)`가 슬레이브 팔을 설정하는 명령이며 응답이 빨라진다. PID를 직접 설정하려면 모터 드라이버 하위 제어 공개를 기다리라 (이후 0.1.12에서 MIT 제어 추가, "위험하다고 간주되어" README에 명시적으로 표기하지 않았다고 답변). 작성자 후속 보고: `MotionCtrl_2(0x01, 0x01, 0, 0xAD)` + `JointCtrl`은 매우 반응이 좋았고, `MotionCtrl_2(0, 0, 0, 0xAD)`로는 팔이 움직이지 않았다 |
| [piper_sdk #108](https://github.com/agilexrobotics/piper_sdk/issues/108) "joint move mode and MIT mode" | open / 2026-02-12 | `piper_set_mit.py`처럼 MOVE J + 0xAD로 두면 `JointCtrl`로 제어할 수 있는지 질문. 코드를 다시 시작하면 토크가 완전히 빠져 전원 재투입이 필요했다고 보고 | COLLABORATOR RosenYin (2026-05-22): 이 설정은 팔을 slave mode로 두는 것이며 모터의 MIT 모드를 쓴다. kp, kd 등은 마스터 컨트롤러 안의 고정값이고, 컨트롤러가 운동학에 기반해 필요한 feedforward 토크를 계산한다. 이 모드는 응답이 빠른 대신 정밀도와 토크를 희생한다. 더 큰 토크와 높은 정밀도가 필요하면 position-speed 모드를 쓰라 |
| [piper_sdk #67](https://github.com/agilexrobotics/piper_sdk/issues/67) "CAN Bus thread-safety" | open / 2025-08-06 | MIT 모드에서 일정한 명령을 0.005 s 주기로 보내도 팔이 주기적으로 튄다고 보고. `can.interface.Bus`를 `can.ThreadSafeBus`로 바꾸면 사라졌다고 주장 (관련 PR #68 open) | COLLABORATOR RosenYin: 하위 MCU가 인터럽트에서 직접 모터로 투과 전달하던 구조에서 에러 프레임이 들어가면 의도치 않은 동작이 생길 수 있었고, 펌웨어에서 처리를 task로 옮겼다. 200 Hz 단일 점 5분 테스트에서 떨림이 없었고 두 Bus 구현의 결과가 같았다. 수정된 펌웨어는 "1.7-6 固件版本及以上". 이후 다른 사용자(2026-08-20)는 S-V1.7-3에서 같은 증상이며 ThreadSafeBus로 바꿔도 개선이 없었다고 보고 |
| [piper_sdk #34](https://github.com/agilexrobotics/piper_sdk/issues/34) "Noticeable lag in read function from actual motion" | open / 2025-04-04 | SDK 0.2.19, RT kernel에서 실제 관절 움직임과 SDK로 읽은 joint state 사이에 지연이 보인다고 보고 (실시간 텔레오퍼레이션에 영향) | 답변 없음 |
| [piper_sdk #85](https://github.com/agilexrobotics/piper_sdk/issues/85) "夹爪时延" | open / 2025-10-27 | `GetArmGripperMsgs()`로 읽는 그리퍼 정보가 Orin 보드에서 뚜렷하게 지연된다(30 Hz)고 보고. x86에서는 가끔 발생 | 답변 없음 |
| [piper_sdk #131](https://github.com/agilexrobotics/piper_sdk/issues/131) "机械臂位置控制到位后抖动..." | open / 2026-11-04 | 로봇 개에 장착한 PiPER (S-V1.9-1, SDK 0.3.3). 위치 제어로 자세에 도달한 뒤 개가 움직이면 팔이 떨리지만, teaching 버튼을 눌렀다 끄면 훨씬 안정적이라고 보고 | OWNER: 유성 감속기의 backlash 때문에 관절이 작은 범위에서 움직일 수 있다. teaching 버튼을 다시 눌러 꺼도 실제로는 teaching 모드를 벗어나지 않아 관절에 damping이 생긴다. SDK로는 teaching 모드에 들어갈 수 없다 (버튼으로만 가능). MIT 모드에서 파라미터를 바꿔 damping을 늘릴 수 있다 |
| [piper_ros #52](https://github.com/agilexrobotics/piper_ros/issues/52) "机械臂运动过程中的抖动问题" | open / 2026-06-08 | humble 드라이버에서 현재 자세와 목표 사이를 보간한 궤적 점을 `/joint_states`로 발행하면 움직이는 동안 뚜렷한 떨림이 있다고 보고 | 답변 없음 |
| [agx_arm_ros #2](https://github.com/agilexrobotics/agx_arm_ros/issues/2) "是否有延迟更低的夹抓控制？" | closed / 2026-03-30 | 연속 관절 제어는 `move_js`가 `move_j`보다 실시간성이 좋은데 그리퍼에도 지연이 낮은 방식이 있는지 질문 | COLLABORATOR kehuanjack: `fast_mode` 파라미터를 추가했다. true로 두면 `/control/joint_states` topic만으로 `move_js`의 실시간 효과를 얻고 그리퍼도 같은 topic으로 제어한다 |

#### S.9.2 EndPoseCtrl / IK / 자세 표현

| 이슈 | 상태 / 날짜 | 요약 | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #100](https://github.com/agilexrobotics/piper_sdk/issues/100) "Request: Expose/Document IK behavior behind EndPoseCtrl (PiPER)" | open / 2026-01-09 | `EndPoseCtrl` 뒤의 IK 종류, 해 선택, 제한 처리 방식을 문서화해 달라는 요청 | CONTRIBUTOR kehuanjack (2026-02-05): "It uses an analytical method, selecting the solution closest to the current position as the optimal one. Self-collision detection is not implemented, but joint constraints are included." |
| [piper_sdk #96](https://github.com/agilexrobotics/piper_sdk/issues/96) "Joint limits set via SetSDKJointLimitParam are not enforced during teleoperation in EndPoseCtrl mode" | open / 2025-11-17 | `start_sdk_joint_limit=True`인데 `EndPoseCtrl` 텔레오퍼레이션에서 제한을 넘는다고 보고. 추가로 장치를 조금만 움직여도 팔이 빠르게 회전하는 경우가 있다고 질문 | COLLABORATOR RosenYin: SDK 소프트 제한은 관절 제어 모드용이며 `EndPoseCtrl`에는 적용되지 않는다. 하위 컨트롤러 제한은 `piper_set_motor_angle_limit.py` 방식으로 flash에 기록한다. IK는 해석해라서 일부 점에서 다중 해가 있고, 인접 목표점 중 하나의 해가 다르면 각도가 급변한다. moveP 모드는 즉시 해를 내며 이전 해를 캐시하지 않는다 (하위 코드에 고정). 더 나은 방법으로 piper_ros noetic 브랜치의 pinocchio 기반 해석을 고려하라 |
| [piper_sdk #111](https://github.com/agilexrobotics/piper_sdk/issues/111) "末端位姿训练，机械臂乱扭" | open / 2026-02-27 | 말단 자세 제어로 추론 실행 시 팔이 가끔 비틀린다고 보고 | CONTRIBUTOR kehuanjack: joint5 모터 중심점(손목점)의 base 좌표계 위치에 좌우된다. 그 점의 x가 0(base 원점)에 가까울수록 joint1 각도가 커지고, y가 0 부근에서 부호가 바뀌면 joint1이 크게 튄다 (예: x = 0에서 y가 −1 mm에서 +1 mm로 바뀌면 joint1이 +90 deg에서 −90 deg로 점프). 컨트롤러 IK는 closed-form 해다 |
| [piper_sdk #106](https://github.com/agilexrobotics/piper_sdk/issues/106) "使用lerobot录制末端位姿数据时发生突变" | open / 2026-02-02 | 특정 자세에서 조금만 움직여도 yaw 부호가 뒤집힌다고 보고 | CONTRIBUTOR kehuanjack: 회전 표현 자체의 특이점/불연속 때문이다. 컨트롤러 내부는 quaternion을 쓰고 Euler(RPY)로 변환할 때 생기는 현상이다. 회전 순서는 외부 회전 xyz, R = Rz * Ry * Rx |
| [piper_sdk #8](https://github.com/agilexrobotics/piper_sdk/issues/8) "End pose angle feedback jumps" | closed / 2024-12-13 | `GetArmEndPoseMsgs()`의 각도가 점프한다고 보고 | COLLABORATOR RosenYin: 펌웨어에 quaternion 인터페이스가 없고 Euler 각만 피드백하며 SDK는 그대로 전달한다. 이후 0.1.14에서 SDK FK를 추가했다고 답변 |
| [piper_sdk #3](https://github.com/agilexrobotics/piper_sdk/issues/3) "End Effector coordinates?" | closed / 2024-11-13 | 말단 좌표 읽기/쓰기 방법 질문 | COLLABORATOR RosenYin: `GetArmEndPoseMsgs`로 읽고 `EndPoseCtrl`로 목표를 준다. 상태/관절각/말단 자세 등의 메시지는 기본으로 수신된다 (응답형이 아니면). 수신되지 않으면 배선과 표시등을 확인하고 전원을 다시 넣어라. MoveC에 대해 "Euler 각 gimbal lock 문제로 주어진 최종 목표 자세와 피드백 값이 다르게 보이지만 자세는 같다"고 언급 |
| [piper_sdk #125](https://github.com/agilexrobotics/piper_sdk/issues/125) "...有没有什么逆解程序参考一下..." | open / 2026-08-13 | 모델 출력이 말단 자세일 때 참고할 IK 프로그램 질문 | COLLABORATOR RosenYin: piper_ros noetic의 `src/piper/scripts/piper_pinocchio`를 참고하라. IK에는 팔의 DH 파라미터와 각 관절 제한이 필요하다 |
| [piper_ros #39](https://github.com/agilexrobotics/piper_ros/issues/39) "用end_pose和PosCmd直接控制机械臂的问题" | open / 2025-11-30 | `/end_pose`에서 얻은 값을 `pos_cmd`로 그대로 보내면 그리퍼만 움직이고 `arm_status`가 4(목표 각도 한계 초과)가 된다고 보고. 다른 사용자는 pose 명령에 응답할 때와 안 할 때가 있다고 보고 | Maintainer 답변 없음 (사용자 간 답변만 있음) |
| [piper_sdk #94](https://github.com/agilexrobotics/piper_sdk/issues/94) "PiPER is stuck at a starting pose ... Arm status 4 ?" | closed / 2025-11-12 | 팔 한 대가 텔레오퍼레이션에 반응하지 않고 `Arm Status: 4` | COLLABORATOR RosenYin: 4는 "Target angle exceeds limit". 작성자는 `piper_init_default.py` 실행으로 해결. RosenYin: 하위 컨트롤러에 기록된 관절 제한 값이 바뀌었을 가능성이 있으며 이 스크립트는 최대 속도/가속도/관절 제한을 출고 기본값으로 되돌린다 |
| [pyAgxArm #62](https://github.com/agilexrobotics/pyAgxArm/issues/62) "[Bug] Motion Status Does Not Wait for Motion to Finish" | closed / 2026-07-20 | 명령 직후 `motion_status == 0`이 바로 참이 된다고 보고 (S-V1.8-9) | COLLABORATOR kehuanjack: SDK의 상태 갱신에 작은 전송/동기 지연이 있어 직후에는 오래된 캐시 값(0)을 읽을 수 있다. polling 전에 0.5 s 지연을 넣으라. 작성자 후속 보고: 명령 실행이 실패해도 0이 반환되는 경우가 있다 |
| [pyAgxArm #15](https://github.com/agilexrobotics/pyAgxArm/issues/15) "[Feature Request] Add API to retrieve Joint Command values" | closed / 2026-03-06 | `move_p()`의 내부 IK가 만든 관절 목표를 읽을 API 요청 (imitation learning 데이터용) | COLLABORATOR kehuanjack (2026-05-29): 관련 인터페이스가 지원되었다고 답변 (커밋 링크 제시) |

#### S.9.3 영점, 캘리브레이션, 피드백과 실제 자세의 불일치

| 이슈 | 상태 / 날짜 | 요약 | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #120](https://github.com/agilexrobotics/piper_sdk/issues/120) "Joint reported position silently diverges from physical position under external torque ... S-V1.8-6" (#119를 대체) | open / 2026-07-03 | 양팔 rig (S-V1.8-6, SDK 0.6.1, gs_usb, MOVE J, `JointCtrl` 약 100 Hz). 관절의 유지 토크를 넘는 외부 토크가 걸리면 보고되는 관절 위치(0x2A5 ~ 0x2A7)가 실제 물리 위치와 어긋나는데 fault가 전혀 발생하지 않는다고 보고. J5에서 약 20 deg ~ 약 85 deg offset 관찰. 0x150 (0x02) reset으로만 다시 맞고 0x471 re-enable로는 안 맞는다고 보고. 다른 사용자들(2026-07, 2026-11)도 같은 현상 또는 유사 현상을 보고 | Maintainer 답변 없음 (조회 시점) |
| [piper_sdk #127](https://github.com/agilexrobotics/piper_sdk/issues/127) "Same Cartesian trajectory lands 2–3 cm apart on two PiPER units" | open / 2026-09-03 | PiPER 2대 (S-V1.8-6, SDK 0.6.1). 팔 A의 말단 자세 피드백으로 기록한 궤적을 `EndPoseCtrl`로 재생하면 A는 맞지만 B는 약 2 ~ 3 cm 이동된 경로를 그린다고 보고. B의 보고 관절각과 말단 자세는 명령과 일치, 에러 없음 | 답변 없음 |
| [piper_sdk #39](https://github.com/agilexrobotics/piper_sdk/issues/39) "The start position is different every time" | open / 2025-05-16 | reset(전원 차단 또는 명령) 후의 영점 위치가 이전과 물리적으로 최대 1 cm 다르다고 보고 (펌웨어 1.6.5, 그리퍼 없음). 보고 값은 같다 | Maintainer 답변 없음 |
| [piper_sdk #35](https://github.com/agilexrobotics/piper_sdk/issues/35) "Inconsistent Joint States on Piper Arm at Startup" | open / 2025-04-04 | 시작 시 joint2가 영점 근처에서 비정상적으로 큰 값을 보고하고 잘못된 영점 자세로 이동하려 한다고 보고. 다른 사용자들: 전원을 껐다 켠 뒤 기록 재생 위치가 이동된다고 보고 | COLLABORATOR RosenYin: 그리퍼 조력 등급이 255로 설정된 것이 원인일 가능성이 크니 상위 PC 소프트웨어에서 1로 설정하라. OWNER (2026-03-11): 재전원 후 캘리브레이션 문제는 펌웨어 버전을 확인해 support@agilex.ai로 보내 달라 |
| [piper_sdk #70](https://github.com/agilexrobotics/piper_sdk/issues/70) "The joint state may return wrong values." | open / 2025-08-13 | `piper_read_joint_state.py`에서 가끔 한 관절이 범위를 크게 벗어난 값을 반환. 다른 사용자: joint2가 한계 [0.0, 3.14] 밖에 있는 상태로 시작하면 약 3.43 대신 −2.776 같은 wrap된 값을 보고 | COLLABORATOR RosenYin: 우발적이라면 CAN 에러 프레임으로 인한 값일 수 있다. 이상 데이터는 읽기 스레드 또는 호출 측에서 걸러야 한다 (이후 0.5.0에서 필터 추가) |
| [piper_sdk #97](https://github.com/agilexrobotics/piper_sdk/issues/97) "Joints Zero Position Setting" | open / 2025-11-25 | 영점 설정 후 자세가 앱/URDF와 맞지 않는다고 보고 (S-V1.6-5) | Maintainer의 GitHub 답변 없음. 사용자 전언: 회사에 문의하니 joint 2, 3은 정렬용 영점 표시가 없고 중력으로 자연히 내려온 위치를 영점으로 하며, 모든 관절을 한 번에 설정하기를 권장했다고 함 (간접 전언) |
| [piper_sdk #114](https://github.com/agilexrobotics/piper_sdk/issues/114) "MOVE J -> MIT -> MOVE J transition can fail and rebase joint zero/reference on S-V1.8-2" | closed / 2026-04-23 | MOVE J로 영점 이동, MIT로 모터 1 제어, 다시 MOVE J로 복귀하는 순서에서 복귀가 실패하고 joint 1의 피드백 기준이 현재 물리 위치로 바뀐다고 보고 | Maintainer 댓글 없음 (closed) |
| [piper_ros #23](https://github.com/agilexrobotics/piper_ros/issues/23) "Joint Limit Discrepancy in URDF Files" | open / 2025-05-30 | URDF의 joint1 upper가 `2.168`인데 실제로는 `2.618`로 보인다는 보고 | COLLABORATOR RosenYin: "感谢勘误！是导出时限位设置错误" (export 때 제한 설정 오류) |

#### S.9.4 모드 전환, enable, stop/reset

| 이슈 | 상태 / 날짜 | 요약 | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #83](https://github.com/agilexrobotics/piper_sdk/issues/83) (위치-속도 모드와 MIT 모드 간 전환 후 제어 불가) | open / 2025-10-16 | 두 모드 사이를 전환하면 제어가 안 된다고 보고 | CONTRIBUTOR kehuanjack (2026-02-05): 펌웨어 1.8-5 이하에는 MIT 모드에서 위치-속도 모드로 자연스럽게 전환되지 않는 버그가 있고 1.8-6 이상에서 해결되었다 |
| [pyAgxArm #17](https://github.com/agilexrobotics/pyAgxArm/issues/17) "move_p(), move_l(), move_c(), and move_gripper() don't work" | closed / 2026-03-12 | `move_mit()`은 동작하지만 `move_p/l/c`는 움직이지 않고 즉시 도달로 표시된다고 보고 | COLLABORATOR kehuanjack: 알려진 펌웨어 제한. Piper 1.8-5 미만은 MIT 모드(`move_mit/js`)에서 위치/속도 모드(`move_p/l/c/j`)로 전원 재투입이나 e-stop reset 없이 바로 전환할 수 없다. 1.8-5 이상으로 올리면 된다 (위 #83의 "1.8-6 이상"과 경계 표기가 다름) |
| [pyAgxArm #63](https://github.com/agilexrobotics/pyAgxArm/issues/63) "[Bug] Robot is unresponsive after switching back from teaching mode" | closed / 2026-07-27 | teaching 모드에서 돌아온 직후 한동안 명령에 반응하지 않는다고 보고 | COLLABORATOR kehuanjack: `set_motion_mode(MOTION_MODE.J)`, 0.005 s 대기, `move_j` 순서를 시도하라. follower와 leader 역할을 바꿀 때 제어 모드를 다시 설정해야 한다는 지적에 "Yes, that's right." |
| [piper_sdk #20](https://github.com/agilexrobotics/piper_sdk/issues/20) "Arm freezing occasionally (under high speed / acceleration?)" | closed / 2025-02-17 | MIT 모드에서 J2 부하가 큰 상황(완전히 뻗은 채 급가감속)에서 팔이 멈춘다고 보고 | COLLABORATOR RosenYin / OWNER: `MotionCtrl_1(0x01, 0, 0)`은 비상정지이며 damping을 가진 채 천천히 내려온다. 비상정지에 들어가면 어떤 명령도 무효이고, `MotionCtrl_1(0x02, 0, 0)`으로 reset한 뒤 MIT 또는 위치-속도 모드를 다시 설정해야 한다. (멈춤의 원인과 방지 파라미터에 대한 답은 없음) |
| [piper_sdk #66](https://github.com/agilexrobotics/piper_sdk/issues/66) "After running the stop script, the arm will be uncontrollable anymore" | open / 2025-08-06 | stop 스크립트 실행 후 제어 불가 | COLLABORATOR RosenYin: 0x150 byte 0 = 0x01은 stop(damping 낙하). 복구하려면 0x150 byte 0 = 0x02 reset (즉시 전원이 빠짐) 후 enable 명령을 최소 두 번 실행한다. 작성자는 이후에도 방향이 맞지 않는다고 보고 |
| [piper_sdk #72](https://github.com/agilexrobotics/piper_sdk/issues/72) "Unable to enable arm" | open / 2025-08-18 | `EnableArm send failed: SendCanMessage(SEND_MESSAGE_FAILED (100017))` | CONTRIBUTOR kehuanjack: (1) 입력한 CAN 이름이 활성화한 이름과 다름, (2) CAN 모듈의 USB 연결이 느슨함, (3) 그래도 안 되면 팔 전원을 재투입 |
| [piper_sdk #1](https://github.com/agilexrobotics/piper_sdk/issues/1) "使用python的api调用，频繁掉线失能问题" | closed / 2024-11-04 | 데모를 여러 번 실행하면 연결이 안 되고 전원을 뽑아야 한다고 보고 | CONTRIBUTOR HoranTian: 데모를 반복 호출하면 interface 인스턴스가 중복 생성된다. 인스턴스는 하나만 만들어야 한다 |
| [piper_sdk #101](https://github.com/agilexrobotics/piper_sdk/issues/101) "Piper Joint States Returns 0" | open / 2026-01-19 | 관절 값이 항상 0, `ctrl_mode`가 STANDBY | CONTRIBUTOR kehuanjack: 재시작해 보았는지 질문. 다른 사용자: 여러 팔 중 한 대만 0x2Ax 메시지를 전혀 내보내지 않는다고 보고 (해결책 없음) |
| [piper_sdk #76](https://github.com/agilexrobotics/piper_sdk/issues/76) "issue of feedback port" | open / 2025-09-14 | README의 simple start가 모두 0을 보여 준다고 보고 | COLLABORATOR RosenYin: 팔이 마스터 모드일 가능성이 높다. `piper_set_slave.py`로 슬레이브로 설정하라. 모드 전환 시 팔 전원이 빠지므로 영점 위치에 놓고 하라 |

#### S.9.5 CAN 통신과 양팔 구성

| 이슈 | 상태 / 날짜 | 요약 | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #77](https://github.com/agilexrobotics/piper_sdk/issues/77) (USB-CAN 모듈 1개로 팔 2대 제어) | closed / 2025-09-15 | 모듈 하나로 팔 두 대를 독립 제어할 수 있는지 질문 | COLLABORATOR RosenYin: 독립적으로 제어하려면 모듈 두 개를 연결해야 한다. 독립 모듈이면서 마스터-슬레이브나 force feedback이 필요하면 상위 PC 소프트웨어로 중력 보상과 슬레이브 제어를 구현해야 한다 |
| [piper_sdk #109](https://github.com/agilexrobotics/piper_sdk/issues/109) "No CAN bus recovery / failure state feedback — silent failure" | open / 2026-02-23 | 배터리 전원 불안정으로 SocketCAN이 bus-off / error-passive가 되면 SDK는 로그만 남기고 복구하지 않으며, 물리적으로 다시 연결해야 한다고 보고 | COLLABORATOR RosenYin (2026-05-22): SDK의 `isOk` 함수로 판단할 수 있다. `False`이면 bus에 데이터가 없다는 뜻이다. (자동 복구 기능에 대한 답은 없음) |
| [piper_sdk #79](https://github.com/agilexrobotics/piper_sdk/issues/79) "偶发性的CAN通信失败？" | closed / 2025-09-18 | 동작 중 가끔 CAN 통신이 끊기고 `candump`도 멈추며 에러 100017, 다시 꽂고 활성화해야 복구 (SDK 0.4.1) | COLLABORATOR RosenYin: 0.4.1에서 가끔 데이터가 어긋나 enum 값을 찾지 못하는 에러로 CAN 읽기 스레드가 종료되었다. 0.4.2에서 수정했고 0.4.1은 yank로 표시했다 |
| [piper_sdk #56](https://github.com/agilexrobotics/piper_sdk/issues/56) "Way to identify arms via code." | open / 2025-07-08 | 여러 팔을 코드에서 식별할 ID가 있는지 질문 | COLLABORATOR RosenYin: 팔 식별은 사실상 CAN 모듈의 이름이다. 활성화 스크립트로 USB 포트별 CAN 모듈 이름을 바꾸고, 프로그램은 지정한 CAN 모듈의 데이터만 읽는다. 0.4.1에 `GetCanName` 추가. 작성자는 팔의 serial 번호를 원한다고 답함 |
| [piper_sdk #27](https://github.com/agilexrobotics/piper_sdk/issues/27) "Two arms on a Jetson Orin Nano" | closed / 2025-03-01 | Jetson Orin Nano에서 USB-CAN이 한 번에 하나만 감지 | COLLABORATOR RosenYin: 커널에 `gs_usb` 모듈이 없기 때문이며 커널을 다시 컴파일해야 한다 (`CONFIG_CAN_GS_USB=m`). 작성자가 해결 확인 |
| [piper_sdk #69](https://github.com/agilexrobotics/piper_sdk/issues/69) (순정이 아닌 USB-CAN 사용) | closed / 2025-08-07 | Raspberry Pi 5에서 CAN 모듈이 검색되지 않음, 순정이 필수인지 질문 | CONTRIBUTOR kehuanjack: 가급적 순정 모듈을 쓰고, 자체 모듈이면 먼저 CAN 도구로 송수신이 정상인지 시험하라 |
| [agx_arm_ros PR #7](https://github.com/agilexrobotics/agx_arm_ros/pull/7) "fix: 避免主从臂共用 CAN 模块时出现通信异常" | closed(merged 여부 미확인) / 2026-07-31 | COLLABORATOR kehuanjack의 PR 설명: leader와 follower가 같은 CAN 모듈을 공유할 때 펌웨어 버전을 요청하면 양쪽이 같은 CAN ID로 데이터를 보내 이상 동작이 생길 수 있고, 응답 payload가 섞여 버전 읽기가 실패할 수 있다. `fw_version` 파라미터로 수동 지정해 자동 조회를 건너뛰게 함 | (PR 자체가 maintainer 작성) |
| [pyAgxArm #72](https://github.com/agilexrobotics/pyAgxArm/issues/72) "PiPER-L / gs_usb: Unexpected unused echo id during MOVE J; supported recovery without power cycle?" | open / 2026-10-21 | Jetson (kernel 5.15.148-tegra, gs_usb), candleLight 어댑터, USB 허브 경유 환경에서 MOVE J 중 USB-CAN TX echo fault를 관찰했다고 보고. 작성자 스스로 "관찰된 전송 오류이며 SDK나 펌웨어 결함으로 확인된 것은 아니다"라고 명시 | 답변 없음 |
| [pyAgxArm #55](https://github.com/agilexrobotics/pyAgxArm/issues/55) "PiPER S-V1.8-2: recurring Leader/0x3A* feedback and corrupted firmware motion limits after standalone use" | closed / 2026-06-19 | 원래 master/slave 쌍이던 팔을 단독으로 쓸 때 피드백이 0x2A* 대신 0x3A*로 나오는 상태로 돌아가거나, 펌웨어의 관절 각도/속도/가속도 제한 값이 손상된 값으로 읽히는 일이 반복된다고 보고 | 댓글 없음 (closed) |

#### S.9.6 그리퍼, MIT 토크 스케일

| 이슈 | 상태 / 날짜 | 요약 | Maintainer 답변 |
|---|---|---|---|
| [piper_sdk #128](https://github.com/agilexrobotics/piper_sdk/issues/128) "夹爪全闭设置为零点，全开的时候读数为负数" | open / 2026-10-08 | 완전히 닫은 상태를 영점으로 설정했는데 완전히 열면 음수로 읽힌다고 보고 | OWNER: 최신 상위 PC 소프트웨어로 CPV reset을 수행한 뒤 그리퍼를 닫고 영점을 다시 설정해 보라. CPV reset 후에는 팔의 영점도 다시 설정해야 한다 |
| [piper_sdk #126](https://github.com/agilexrobotics/piper_sdk/issues/126) (40 mm 블록을 잡았을 때 그리퍼 피드백이 50 mm) | open / 2026-08-31 | 실기에서 40 mm 블록을 잡으면 피드백이 50 mm. 영점 보정 후에도 45 mm 입력 시 실제 벌어짐이 38 mm라고 보고 | Maintainer 답변 없음 (사용자 간 댓글만) |
| [piper_sdk #26](https://github.com/agilexrobotics/piper_sdk/issues/26) "C_PiperInterface.GripperCtrl() doesn't work ..." | closed / 2025-02-27 | 그리퍼 각도/effort가 변하지 않음 | 작성자가 Q&A (그리퍼 stroke 범위 설정) 항목으로 해결했다고 보고 |
| [piper_ros #14](https://github.com/agilexrobotics/piper_ros/issues/14) "The gripper cannot open entirely" | closed / 2025-03-05 | MoveIt2 사용 시 그리퍼가 절반만 열림 | CONTRIBUTOR HoranTian: launch 파라미터 `gripper_val_multiple`로 그리퍼 배율을 제어하도록 수정했다. MoveIt으로 실기를 제어할 때 그리퍼 값을 2배로 설정해야 하기 때문이라고 설명 |
| [piper_sdk #38](https://github.com/agilexrobotics/piper_sdk/issues/38) "Units for t_ref in MIT mode" | open / 2025-05-07 | `t_ref`가 실제 토크가 아니라 전류처럼 보이며 약 0.2배 스케일이 필요하다고 보고 | OWNER (2025-07-07): "In MIT mode, t_ref corresponds to torque, and the unit is N.M, not current." COLLABORATOR RosenYin (2025-10-30): MIT 관련 내용을 Q&A에 올렸다 |
| [piper_sdk #91](https://github.com/agilexrobotics/piper_sdk/issues/91) "Question about MIT control" | open / 2025-10-31 | `t_ref`만으로 토크 제어가 가능한지 질문 | Maintainer 답변 없음. 사용자 보고: 다른 인자를 0으로 두고 `t_ref`만 보내면 토크 제어가 되지만 스케일 계수가 필요하다 (J1 ~ J3: 0.25, J4 ~ J6: 1.25, 펌웨어 V1.8-2에서의 사용자 실험) |
| [pyAgxArm #52](https://github.com/agilexrobotics/pyAgxArm/issues/52) "Question about possible internal Kp/Kd scaling in MIT mode for the first three joints of Piper arm" | open / 2026-06-03 | MIT 모드에서 Kp = 10, Kd = 0.8로 두면 처음 세 관절이 예상보다 훨씬 뻣뻣하게 동작해 sim-to-real gap이 크다고 보고. 다른 사용자들도 유사 보고 | Maintainer 답변 없음 (조회 시점) |

---

### S.10 이 조사에서 확인하지 못한 항목 (미확인 목록)

| 항목 | 확인한 곳 |
|---|---|
| piper_sdk의 공식 deprecated 선언 여부 | README, DESCRIPTION, CHANGELOG에 그런 문장 없음. "new SDK has been released" 문구만 있음 |
| pyAgxArm의 PyPI 등록 이름과 버전 | PyPI에서 `pyAgxArm`, `pyagxarm`, `py-agx-arm`, `agx-arm` 모두 404. README는 GitHub 설치만 안내 |
| 공식 문서 차원의 "최대 명령 송신 주기"와 "명령 대 피드백 지연" 수치 | SDK 문서에 없음. 200 Hz는 README 예제 주석과 이슈 #130, #80 답변이 근거 |
| "MIT 모드는 펌웨어 1.7-3 이상"이라는 조건 | piper_sdk 저장소 전체 검색에서 찾지 못함 (저장소 표기는 MOVE M "V1.5-2 and later") |
| MOVE CPV가 도입된 펌웨어 버전 | 문서가 "V1.6.5"와 "V1.8-1 and later" 두 가지로 적음 |
| USB-CAN 어댑터가 candleLight 계열이라는 공식 명시 | 공식 문서에는 `gs_usb` 드라이버만 나옴. candleLight 및 VID:PID 1d50:606f는 사용자 보고 |
| serial 번호 기반 udev rule | piper_sdk, pyAgxArm CAN 문서에 없음 |
| 재부팅/재연결 후 CAN 활성화 스크립트를 다시 실행해야 한다는 명시적 문장 | 문서에 없음 (스크립트는 `ip link` 명령만 실행) |
| piper_sdk의 Windows 사용 절차 | piper_sdk 문서에 없음 (pyAgxArm 쪽에만 `agx_cando` 안내) |
| `GetArmHighSpdInfoMsgs().pos`의 정확한 단위 (rad 대 0.001 rad) | 같은 문서 안에서 두 표기가 다름 |
| `GetFK` 반환 단위에 대한 문서 간 불일치의 공식 정정 | INTERFACE_V2.MD (0.001 mm / 0.001 deg) 대 코드 docstring (mm / deg). 코드상으로는 mm / deg |
| SDK FK와 URDF의 일치 여부에 대한 공식 설명 | SDK 저장소에서 찾지 못함 |
| MIT 수식 이미지(`mit_formula.png`)와 배선도(`wire_connection.PNG`)의 내용 | 이미지 파일은 읽지 않음. 수식은 Q&A 본문 설명과 pyAgxArm 문서의 텍스트 식으로 대체 |
| 이슈 #120, #127, #34, #85 등에 대한 AgileX의 공식 원인 설명 | 조회 시점에 maintainer 답변 없음 |
| agx_arm_ros PR #7의 merge 여부 | 이슈 목록 API의 state(closed)만 확인 |
| 펌웨어 파일의 공개 다운로드 위치 | 문서에 없음. 이슈 답변에서는 이메일 전달 방식으로 안내 |
