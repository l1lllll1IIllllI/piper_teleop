# 02. Human Pose / 3D Hand Pose Estimation 조사 노트

- 작성일: 2026-11-25
- 대상 시스템: RGB-D 카메라 1대 → AgileX PiPER 6-DoF 양팔 + parallel gripper, markerless bimanual teleoperation (정밀 조립)
- 필요한 perception 출력: (1) 어깨/팔꿈치/손목의 metric 3D 위치, (2) 양손 wrist/palm 6D orientation, (3) thumb–index 거리
- 대상 머신: Ubuntu 22.04, Python 3.10, RTX 5090 (32 GB), driver 595
- BibTeX: `02_pose_hand_estimation.bib` (본문의 `[key]`가 BibTeX key)

## 0. 읽는 법과 조사 방법

**조사 방법.** 모든 수치는 2026-11-25에 실제로 연 페이지(arXiv abstract/HTML, GitHub README, 공식 문서, PyPI, 라이선스 파일)에서 가져왔다. 페이지에 없는 값은 `N/A`로 적었다. 페이지 내용은 자동 요약 도구를 거쳐 읽었으므로, 논문 표의 숫자를 최종 보고서에 인용하기 전에 원문 PDF로 한 번 더 대조하는 것을 권한다. 확인하지 못한 항목은 10절에 모았다.

**수치 비교 원칙.** 서로 다른 dataset/protocol의 숫자는 비교할 수 없다. 이 문서의 모든 숫자에는 dataset과 metric을 함께 적었다. 속도 수치도 측정 하드웨어가 다르면 비교할 수 없다 (Pixel 6, GTX 1660 Ti, V100, RTX 3090, RTX 4090, RTX 5090이 섞여 있다).

**비전 비전공자를 위한 용어 정리**

| 용어 | 뜻 |
|---|---|
| backbone | 이미지를 feature로 바꾸는 신경망 본체. CNN(CSPNeXt, ResNet 등) 또는 ViT(Vision Transformer). 클수록 정확하고 느리다. |
| top-down | 먼저 사람(또는 손)을 detector로 찾고, 그 crop마다 keypoint 모델을 돌리는 2단계 방식. 사람 수에 비례해 느려지지만 1인 teleop에는 유리하다. |
| one-stage (bottom-up 포함) | 전체 이미지에서 한 번에 모든 사람의 keypoint를 뽑는 방식 (RTMO, Multi-HMR). |
| heatmap | keypoint마다 "여기 있을 확률" 2D 지도를 출력하고 최댓값 위치를 좌표로 쓰는 방식 (ViTPose). 해상도가 heatmap 크기에 묶인다. |
| SimCC | x좌표와 y좌표를 각각 1D 분류 문제(어느 bin인가)로 푸는 방식 (RTMPose 계열). heatmap보다 가볍고 sub-pixel 해상도를 얻기 쉽다. |
| MANO | 손의 parametric mesh 모델. pose θ(관절 15개 회전 + global orientation = 손목 회전)와 shape β(10차원)를 넣으면 778개 vertex mesh와 21개 관절이 나온다. **global orientation이 곧 우리가 원하는 wrist 3D 회전이다.** |
| SMPL / SMPL-X | 몸 전체 parametric mesh 모델. SMPL은 몸만, SMPL-X는 몸 + 손(MANO) + 얼굴. |
| MHR | Meta의 Momentum Human Rig. SAM 3D Body가 쓰는 SMPL 대체 body model. |
| weak-perspective camera | 물체까지의 깊이를 스케일 s 하나로 근사하는 카메라 모델. 출력 translation은 "가정한 focal length 기준"이라 **metric 깊이가 아니다**. depth 센서로 보정해야 한다. |
| root-relative | 좌표 원점이 손목(또는 골반)인 3D. 모양은 맞지만 카메라 기준 절대 위치는 없다. |
| MPJPE / PA-MPJPE | 관절 위치 평균 오차(mm). PA(Procrustes-Aligned)는 예측을 정답에 **회전·이동·스케일 정렬한 뒤** 잰 오차다. 따라서 PA-MPJPE는 손 "모양"의 정확도만 말하고, wrist orientation이나 절대 위치 정확도는 전혀 말해주지 않는다. |
| AP (COCO / COCO-WholeBody) | 2D keypoint 검출 정확도 (0–100, 높을수록 좋음). 3D 정확도가 아니다. |
| PCK@x | 정답에서 x 이내(정규화 거리)에 들어온 keypoint 비율. |

**핵심 경고.** 손 benchmark의 주 metric인 PA-MPJPE(5–8 mm 수준)는 정렬 후 오차이므로, 우리에게 가장 중요한 "wrist orientation 오차(deg)"와 "카메라 좌표계 절대 위치 오차(mm)"는 어떤 논문에서도 직접 보고되지 않는다. 이 두 값은 자체 benchmark로 측정해야 한다 (9.3절).

---

## 1. 요약 비교표

### 1.1 Body / whole-body 2D keypoint 모델

| 모델 | 분류 | 출력 | 정확도 (dataset, metric) | 속도 (하드웨어) | 3D 여부 | License | Py3.10 + 5090 설치 |
|---|---|---|---|---|---|---|---|
| MediaPipe Pose (BlazePose) | CVPR 2020 workshop | 33 landmark + world landmark | N/A (문서 페이지에 없음) | N/A (문서 페이지에 없음; 논문은 Pixel 2에서 30 FPS 초과) | hip 중점 원점 root-relative, meter 단위 추정값 | Apache-2.0 | 쉬움 (`pip install mediapipe`, 1.2.3은 Python 3.9–3.14) |
| MediaPipe Hands | CVPR 2020 workshop | 손당 21 landmark + world landmark + handedness | N/A | 17.12 ms CPU / 12.27 ms GPU (Pixel 6, 전체 pipeline) | 손 기하 중심 원점 root-relative, meter 단위 추정값 | Apache-2.0 | 쉬움 |
| RTMPose-m (body) | arXiv-only | 17 kpt 2D | 75.8 AP (COCO val) | 11.06 ms (i7-11700, ONNXRuntime) / 2.29 ms (GTX 1660 Ti, TensorRT FP16), pose 모델만 | 2D | Apache-2.0 (mmpose) | rtmlib 쓰면 쉬움, mmpose는 중간 |
| RTMW-l 384×288 | arXiv-only | 133 kpt 2D (body 17, feet 6, face 68, hands 42) | 70.1 AP (COCO-WholeBody, README) / 70.2 (arXiv abstract) | N/A | 2D | Apache-2.0 코드, weight는 학습 dataset 조건 확인 필요 | rtmlib 쓰면 쉬움 |
| RTMW3D-L | arXiv-only | 133 kpt 3D | 0.678 AP (COCO-WholeBody), MPJPE 0.056 (H3WB, 단위 미표기) | N/A | 3D (좌표 정의 미기재) | Apache-2.0 코드 | rtmlib에 포함 |
| DWPose-l 384×288 | ICCV 2023 workshop | 133 kpt 2D | 66.5 Whole AP, 62.1 Hand AP (COCO-WholeBody) | N/A | 2D | Apache-2.0 | onnx branch는 쉬움 |
| RTMO-l | arXiv (README 기준) | 17 kpt 2D, multi-person | 74.8 AP (COCO val, body7 학습) | 19.1 ms (V100, ONNXRuntime) | 2D | Apache-2.0 | rtmlib 쓰면 쉬움 |
| ViTPose-H / ViTPose++-H | NeurIPS 2022 / TPAMI 2023 | 17 kpt (또는 133) 2D | 79.1 AP (COCO val) / 61.2 AP (COCO-WholeBody) | N/A | 2D | Apache-2.0 | 원본 repo는 어려움 (torch 1.9, mmcv 1.3.9), HF transformers port는 쉬움 |
| Sapiens-2B | ECCV 2024 | 308 kpt 2D | 61.1 AP (Humans-5K, 114 kpt) | N/A | 2D | CC BY-NC 4.0 | 무거움 (1024 입력) |
| Sapiens2 | ICLR 2026 | 308 kpt 2D | N/A | N/A | 2D | Sapiens2 License | **불가에 가까움 (Python ≥ 3.12 요구)** |
| CIGPose-x (+UBody) | arXiv-only | 133 kpt 2D | 67.5 Whole AP, 62.6 Hand AP (COCO-WholeBody) | N/A | 2D | Apache-2.0 | 어려움 (torch 2.0.1+cu118 고정) |

### 1.2 Body mesh (SMPL / SMPL-X / MHR) regressor

| 모델 | 분류 | Body model | 손 포함 | 정확도 (dataset, metric) | 속도 (하드웨어) | License | Py3.10 + 5090 설치 |
|---|---|---|---|---|---|---|---|
| OSX | CVPR 2023 | SMPL-X | 예 | N/A (README에 수치 없음) | N/A | MIT 코드 + SMPL-X NC | 어려움 (torch 1.11+cu113 권장) |
| SMPLer-X-H32 | NeurIPS 2023 | SMPL-X | 예 | MPE 63.0 (AGORA·EgoBody·UBody·3DPW·EHF 5개 평균) | 17.47 FPS (Tesla V100, batch 1) | S-Lab License 1.0 (NC) | **불가에 가까움 (Python 3.8, torch 1.12, mmcv-full 1.7.1)** |
| SMPLest-X-H | TPAMI (2025 accept) | SMPL-X | 예 | N/A (README에 없음) | N/A | LICENSE 종류 미확인 | 미확인 |
| Multi-HMR 672_S / 896_L | ECCV 2024 | SMPL-X | 예 | PVE-EHF 49.3 / 42.2 | 29 ms / 126 ms (V100-32GB) | 미확인 (LICENSE 파일 404) | 중간 (Python 3.9 + CUDA 12.1 테스트) |
| TokenHMR | CVPR 2024 | SMPL | 아니오 | 3DPW MPJPE 70.9, EMDB MPJPE 89.5 (ITW, paper) | N/A | NC research only | 어려움 (torch 2.1.0+cu118 고정, detectron2) |
| WHAM | CVPR 2024 | SMPL | 아니오 | N/A (README에 수치 없음) | N/A | MIT 코드 + SMPL NC | 어려움 (ViTPose, DPVO 의존) |
| GVHMR | SIGGRAPH Asia 2024 | README에 미기재 | N/A | N/A | N/A | 미확인 | 미확인 |
| NLF | NeurIPS 2024 | SMPL 계열 fitting | N/A | N/A (project page에 수치 없음) | N/A | MIT 코드, weight NC research | 중간 (py3.10 env 파일 존재) |
| SAM 3D Body | arXiv-only (2026-02) | MHR | 예 (hand decoder) | 3DPW MPJPE 54.8, FreiHAND PA-MPJPE 5.5 | Fast 논문 측정: 0.6–1.0 FPS (RTX 6000 Ada, per-frame) | SAM License | 중간 (가이드는 Python 3.11, detectron2 특정 commit) |
| Fast SAM 3D Body | arXiv-only (2026-03) | MHR → SMPL | 예 | 3DPW MPJPE 59.5 (oracle), FreiHAND PA-MPJPE 5.67 | 6.3–8.3 FPS (RTX 6000 Ada, per-frame), **teleop 65 ms (RTX 5090)** | MIT 코드 + SAM License weight | 중간 (TensorRT 선택) |
| InstantHMR | arXiv-only (2026-11) | MHR | abstract에 없음 | 3DPW PA-MPJPE 40.0, EMDB 48.8, RICH 41.7 | 0.98 ms (RTX 4070), 5.5 ms (Galaxy S23 NPU), 1인당 | 미확인 | 미확인 |

### 1.3 Hand mesh (MANO 등) 모델

| 모델 | 분류 | 정확도 (FreiHAND PA-MPJPE / PA-MPVPE, mm) | 정확도 (HO3D-v2 PA-MPJPE, mm) | 속도 (하드웨어) | wrist orientation | License | Py3.10 + 5090 설치 |
|---|---|---|---|---|---|---|---|
| HaMeR | CVPR 2024 | 6.0 / 5.7 | 7.7 | N/A | MANO θ ∈ R^48 | MIT 코드, weight license 미기재, MANO NC | 중간–어려움 (`mmcv==1.3.9`, detectron2 git) |
| WiLoR | CVPR 2025 | 5.5 / 5.1 | 7.5 | detector 138 FPS (RTX 4090), reconstruction N/A | MANO global orientation (6D) 명시 | **CC BY-NC-ND 4.0** weight, MANO NC, Ultralytics 별도 | 중간 (`ultralytics==8.1.34`), WiLoR-mini는 `torch<=2.5` 상한 |
| Hamba | NeurIPS 2024 | 5.8 / 5.5 (TTA 없음) | 7.5 | N/A | MANO | 코드 공개 미확인 | 미확인 |
| HandOS | CVPR 2025 | 5.0 / 5.3 | N/A (HO3D-v3: 8.4, 추가 data 6.8) | detector 0.5 s + decoder 0.1 s/hand (RTX 3090) | keypoint/vertex 출력, MANO θ는 별도 IK 필요 | 코드 공개 미확인 | 미확인 |
| SimpleHand | CVPR 2024 | 5.7 / 6.0 (CVPR abstract) | N/A | 70 FPS (FastViT-MA36), 33 FPS (HRNet), RTX 2080 Ti, batch 1 | README에 출력 형식 미기재 | MIT | 중간 (Python 3.10 권장) |
| Fast-HaMeR | arXiv-only (2026-03) | HaMeR 대비 0.4 mm 차이 (abstract) | N/A | HaMeR 대비 1.5배 (하드웨어 미기재) | MANO (HaMeR 구조) | 미확인 | 미확인 |
| GeoHand | arXiv-only (2026-05) | 5.1 / 5.4 (검색 결과 요약, 원문 표 미확인) | N/A | N/A | N/A | 코드 링크 없음 | 불가 |
| AnyHandNet-D (RGB-D) | arXiv-only (2026-03) | N/A | 8.1 (= 0.81 cm, HO-3D v2, RGB-D 입력) | N/A | MANO (WiLoR 기반) | 논문 CC BY-NC-ND, 코드 링크 미확인 | 미확인 |
| EgoHand | arXiv-only (2026-10) | N/A | N/A | 9.01 ms (하드웨어 미기재) | SOMA-Hand 표현 | OpenMDW (상업 사용 허용이라고 abstract에 기재) | 미확인 |

위 세 표에서 같은 열 안의 숫자라도 학습 데이터와 test-time 설정(flip test, TTA, detector)이 다를 수 있다.

---

## 2. MediaPipe (현재 baseline)

### 2.1 MediaPipe Hands (BlazePalm + hand landmark) `[zhang2020mediapipehands]`

- **서지.** "MediaPipe Hands: On-device Real-time Hand Tracking", Zhang, Bazarevsky, Vakunov, Tkachenka, Sung, Chang, Grundmann. CVPR 2020 Workshop on Computer Vision for AR/VR. **Workshop 논문 (5쪽)**.
- **링크.** 논문 https://arxiv.org/abs/2006.10214 · 문서 https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker · 코드 https://github.com/google-ai-edge/mediapipe
- **문제.** 단일 RGB에서 손 skeleton 21점을 모바일 실시간으로 추정.
- **핵심 아이디어.** 2단계 top-down. (1) palm detector(BlazePalm)가 손바닥 box를 찾고, (2) crop에서 landmark 모델이 21점 좌표를 직접 회귀한다. video 모드에서는 이전 프레임 landmark로 다음 crop을 만들고, hand presence score가 임계값 아래로 떨어질 때만 palm detector를 다시 돌린다.
- **입출력.** 입력 192×192 (detector), 224×224 (landmark), float16. 출력:
  - `landmarks`: x, y는 이미지 크기로 정규화, "z는 wrist를 원점으로 한 landmark depth" (단위 미기재).
  - `worldLandmarks`: "real-world meters, 원점은 손의 geometric center"인 21개 3D 점.
  - `handedness`: Left/Right + score. 좌우 반전 이미지를 넣으면 label이 뒤집힌다.
- **학습 데이터 / 정확도.** 문서 페이지에 없음 (N/A). model card PDF는 열지 못했다.
- **속도.** HandLandmarker(full) 17.12 ms (CPU), 12.27 ms (GPU), **Pixel 6**, 전체 pipeline.
- **Metric 3D 여부.** world landmark는 meter 단위지만 **손 중심 기준 root-relative 추정값**이다. 카메라 좌표계의 절대 위치는 주지 않으므로 depth lifting이 반드시 필요하다. 손 크기를 평균 손으로 가정한 추정이므로 thumb–index 거리의 절대값은 calibration이 필요하다.
- **Wrist orientation.** 직접 출력하지 않는다. world landmark의 wrist, index MCP, pinky MCP 세 점으로 palm frame을 만들어 계산해야 한다 (AnyTeleop도 RGB 경로에서 local keypoint로 orientation을 해석적으로 계산한다 `[qin2023anyteleop]`).
- **Occlusion / 양손.** 문서 페이지에 정량 자료 없음. 설정 옵션은 `numHands`, `minHandDetectionConfidence`, `minHandPresenceConfidence`, `minTrackingConfidence` (기본 0.5).
- **License.** Apache-2.0 (PyPI 표기).
- **설치.** `pip install mediapipe`. PyPI 최신은 1.2.3 (2026-11-11), Python 3.9–3.14 지원. Python 3.10에서 문제없다. PyTorch에 의존하지 않으므로 RTX 5090 문제와 무관하다.
- **GPU.** Linux Python에서 GPU delegate는 문서상 지원이지만, 검색에서 나온 GitHub issue들은 오류 또는 CPU fallback을 보고한다 (2024년 issue, 최근 상태 미확인). **RTX 5090을 사실상 활용하지 못할 가능성을 전제로 계획해야 한다.**
- **알려진 실패.** 문서에 명시된 것은 mirror 입력 시 handedness 반전뿐이다.

### 2.2 MediaPipe Pose (BlazePose) `[bazarevsky2020blazepose]`

- **서지.** "BlazePose: On-device Real-time Body Pose tracking", Bazarevsky, Grishchenko, Raveendran, Zhu, Zhang, Grundmann. CVPR 2020 Workshop on CV for AR/VR. **Workshop 논문 (4쪽)**.
- **링크.** https://arxiv.org/abs/2006.10204 · https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker
- **핵심 아이디어.** 1인용 경량 CNN. heatmap과 좌표 직접 회귀를 결합한다. 33 keypoint.
- **입출력.** detector 224×224×3, landmarker 256×256×3. lite / full / heavy 세 가지 bundle. 출력: 정규화 landmark (z는 "hip 중점 기준 depth"), world landmark ("real-world meters, 원점은 hip 중점"), visibility/presence 확률, 선택적 segmentation mask.
- **정확도.** 문서 페이지에 없음 (N/A).
- **속도.** 문서 페이지에 latency 없음 (N/A). 논문 abstract는 Pixel 2에서 30 FPS 초과.
- **Metric 3D.** world landmark는 hip 원점 root-relative 추정값. 책상 앞 operator처럼 hip이 가려지면 원점 자체가 불안정해질 수 있다 (자체 확인 필요).
- **License / 설치.** Hands와 동일.

### 2.3 Holistic Landmarker / Tasks API 현황

- 공식 문서의 Holistic Landmarker 페이지는 현재 Web, Android, iOS, **Python**, Flutter용 setup과 예제(IMAGE / VIDEO / LIVE_STREAM)를 싣고 있고, "coming soon" 표기가 없다.
- 출력: face 478 landmark, pose 33 landmark (image + world), 좌/우 hand 각 21 landmark (image + world), 선택적 blendshape와 pose segmentation mask.
- 릴리스 노트 v1.2.3 (11월 11일)에는 HolisticLandmarker를 iOS용 Tasks C API로 옮겼다는 항목이 있다.
- legacy `mp.solutions.*` API가 최신 버전에 남아 있는지는 확인하지 못했다. 현재 baseline 코드가 legacy API를 쓴다면 버전 고정 여부를 먼저 점검해야 한다.

---

## 3. 2D body / whole-body keypoint 모델

### 3.1 RTMPose `[jiang2023rtmpose]`

- **서지.** "RTMPose: Real-Time Multi-Person Pose Estimation based on MMPose", Jiang, Lu, Zhang, Ma, Han, Lyu, Li, Chen (Shanghai AI Lab). arXiv:2303.07399. 연 페이지에 venue 표기 없음 → **arXiv-only (technical report)**.
- **링크.** https://arxiv.org/abs/2303.07399 · https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose · 경량 추론 https://github.com/Tau-J/rtmlib
- **핵심 아이디어.** top-down. backbone은 detection용으로 설계된 CNN인 CSPNeXt. head는 SimCC: keypoint의 x, y 좌표를 각각 bin 분류로 예측한다 (Gaussian soft label). heatmap upsampling이 없어 빠르다. detector는 RTMDet (속도 pipeline은 RTMDet-nano 320×320).
- **입출력.** 256×192 또는 384×288 person crop → 17 (body), 26, 133 (whole-body), 21 (hand) keypoint의 2D 좌표 + score.
- **학습 데이터.** AIC + COCO, 또는 Body8 (AI Challenger, COCO, CrowdPose, MPII, sub-JHMDB, Halpe, PoseTrack18).
- **정확도 (README 표).**
  - Body, COCO val AP: t 68.5, s 72.2, m 75.8, l 76.5 (256×192, AIC+COCO).
  - Whole-body, COCO-WholeBody Whole AP: m 58.2, l 61.1 (256×192), l 64.8 (384×288), x 65.3 (384×288).
  - Hand, RTMPose-m hand5: PCK@0.2 81.5 (COCO-WholeBody-Hand), PCK@0.2 96.4 및 AUC 83.9 (Hand5). EPE는 미보고.
- **속도 (README 표, pose 모델만).**
  - RTMPose-m: 11.06 ms (Intel i7-11700, ONNXRuntime), 2.29 ms (GTX 1660 Ti, TensorRT FP16).
  - RTMPose-l whole-body 384×288: 44.58 ms (ONNXRuntime CPU), 7.68 ms (TensorRT FP16).
  - RTX 5090에서의 수치는 없다.
- **Metric 3D.** 2D만 출력. depth lifting 필수.
- **Wrist orientation.** 직접 출력 없음. 133 keypoint 모델의 손 21점을 depth로 올린 뒤 계산해야 한다.
- **Occlusion.** 2D 모델은 가려진 keypoint도 "추측한 위치"를 낮은 score로 출력한다. 그 픽셀의 depth는 가린 물체의 depth이므로 score gating이 필요하다 (6절).
- **License.** mmpose 코드는 Apache-2.0. rtmlib README는 COCO-WholeBody 같은 비상업 dataset으로 학습된 weight는 dataset license를 따로 검토하라고 안내한다.
- **설치.** mmpose main README는 "PyTorch 1.8+"만 적고 mmcv 범위는 설치 문서로 넘긴다. README에 보이는 최신 release는 v1.3.0 (2024-01-04)이고 이후 release는 확인되지 않았다. mmcv prebuilt wheel이 RTX 5090용 PyTorch(CUDA 12.8 build)에 맞춰 존재하는지는 확인하지 못했다. **권장 경로는 rtmlib** (7.2절): mmcv/mmpose/torch 없이 numpy, opencv, onnxruntime만으로 RTMPose / RTMW / DWPose / RTMO / RTMW3D ONNX 모델을 돌린다.
- **알려진 실패.** top-down이므로 person detector가 놓치면 전체 실패. 작은 손(전신이 화면에 들어온 원거리)에서 손가락 keypoint 해상도가 낮다.

### 3.2 RTMW / RTMW3D `[jiang2024rtmw]`

- **서지.** "RTMW: Real-Time Multi-Person 2D and 3D Whole-body Pose Estimation", Jiang, Xie, Li. arXiv:2407.08634 (2024-07-11, v1). **arXiv-only.**
- **링크.** https://arxiv.org/abs/2407.08634 · https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose · RTMW3D https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose3d
- **핵심 아이디어.** RTMPose 구조에 FPN과 Hierarchical Encoding Module을 더해 손·얼굴 같은 작은 부위의 해상도를 보완하고, 2단계 distillation(DWPose 방식)으로 학습한다. 14개 dataset 혼합(Cocktail14)으로 학습해 손 keypoint 데이터 부족을 메운다. RTMW3D는 z축까지 좌표 분류로 예측하는 monocular 3D whole-body 버전이다.
- **학습 데이터.** Cocktail14: AI Challenger, CrowdPose, MPII, sub-JHMDB, Halpe, PoseTrack18, COCO-WholeBody, UBody, Human-Art, WFLW, 300W, COFW, LaPa, InterHand.
- **정확도.**
  - COCO-WholeBody Whole AP (README): m 58.2, l 66.0, x 67.2 (256×192); l 70.1, x 70.2 (384×288). arXiv abstract는 "RTMW-l 70.2 mAP"라고 적어 README 표와 0.1 차이가 있다.
  - RTMW3D (README): L 0.678 AP (COCO-WholeBody), MPJPE 0.056 (H3WB); X 0.680 AP, MPJPE 0.057. MPJPE 단위는 README에 없다.
- **속도.** README와 abstract에 FPS/latency 수치 없음 (N/A).
- **Metric 3D.** RTMW는 2D. RTMW3D의 출력 좌표 정의(root-relative인지 등)는 README에 없다. 학습 데이터(H3WB) 특성상 metric 절대 좌표라고 가정하면 안 된다.
- **Wrist orientation.** 직접 출력 없음. 손 21점 기반 계산.
- **License / 설치.** RTMPose와 동일. rtmlib에서 RTMW, RTMW3D 모두 지원한다고 README에 명시.
- **메모.** DWPose와 같은 README 표, 같은 benchmark(COCO-WholeBody)에서 DWPose-l 384×288 66.5 AP, RTMW-l 384×288 70.1 AP다. 학습 데이터가 다르므로 "방법의 우열"이 아니라 "공개 weight의 우열"로 읽어야 한다.

### 3.3 RTMO `[lu2023rtmo]`

- **서지.** "RTMO: Towards High-Performance One-Stage Real-Time Multi-Person Pose Estimation", arXiv:2312.07526. README에는 venue 표기가 없다 (CVPR 2024 게재 여부는 연 페이지에서 확인하지 못함).
- **링크.** https://github.com/open-mmlab/mmpose/tree/main/projects/rtmo
- **핵심 아이디어.** YOLO 구조 안에서 keypoint를 dual 1-D heatmap(SimCC와 같은 발상)으로 표현하는 one-stage 모델. person detector가 필요 없다.
- **정확도.** COCO val2017 AP: s 67.7, m 70.9, l 72.4 (COCO 학습); l 74.8 (body7 학습). CrowdPose test AP: l 73.2 (CrowdPose 학습), 83.8 (body7 학습).
- **속도.** s 8.9 ms, m 12.4 ms, l 19.1 ms. **V100 1장, ONNXRuntime.** README는 4명 초과일 때 RTMPose보다 빠르다고 적는다.
- **우리 용도.** body 17점만 나오고 손 keypoint가 없다. 1인 teleop에서는 장점(다인 속도)이 필요 없다.
- **License / 설치.** Apache-2.0, rtmlib 지원. ONNX export는 PyTorch 1.12+와 MMDeploy v1.3.1+ 필요 (배포된 ONNX를 쓰면 불필요).

### 3.4 DWPose `[yang2023dwpose]`

- **서지.** "Effective Whole-body Pose Estimation with Two-stages Distillation". **ICCV 2023 CV4Metaverse Workshop** (README 기재, 2023-08-17 accept). **Workshop 논문.**
- **링크.** https://github.com/IDEA-Research/DWPose · https://arxiv.org/abs/2307.15880
- **핵심 아이디어.** 큰 teacher(RTMPose-x)의 출력을 작은 student에 2단계로 distill한다. 구조는 RTMPose와 같고 학습 방법만 다르다. UBody dataset을 추가해 손 정확도를 올렸다.
- **정확도 (COCO-WholeBody v1.0 val, detector AP 56.4).** Whole AP / Hand AP: t 48.5 / 35.7, s 53.8 / 42.7, m 60.6 / 52.7, l 63.1 / 56.6 (256×192), l 66.5 / 62.1 (384×288). FLOPs 0.5 / 0.9 / 2.2 / 4.5 / 10.1 G.
- **속도.** README에 수치 없음 (N/A).
- **License / 설치.** Apache-2.0. `onnx` branch는 mmcv 없이 동작, `opencv_onnx` branch는 onnxruntime도 없이 cv2로 동작. rtmlib에서도 지원.
- **우리 용도.** RTMW가 같은 계열의 후속이므로 별도 후보로 둘 이유가 약하다.

### 3.5 ViTPose / ViTPose++ `[xu2022vitpose; xu2023vitposepp]`

- **서지.** ViTPose: NeurIPS 2022. ViTPose++: TPAMI 2023. **둘 다 peer-reviewed.**
- **링크.** https://github.com/ViTAE-Transformer/ViTPose · HF port https://huggingface.co/docs/transformers/model_doc/vitpose
- **핵심 아이디어.** 계층 구조가 없는 plain ViT backbone + 가벼운 decoder로 heatmap을 출력하는 top-down 모델. ViTPose++는 backbone에 dataset별 expert(MoE)를 넣어 여러 dataset을 함께 학습한다. HaMeR, WiLoR, Hamba, WHAM이 모두 ViTPose weight를 초기화 또는 keypoint 검출에 쓴다.
- **정확도.**
  - COCO val AP (256×192, classic decoder): S 73.8, B 75.8, L 78.3, H 79.1. Multi-task 학습 시 B 77.1, L 78.7, H 79.5.
  - COCO-WholeBody AP (ViTPose++): S 54.4, B 57.4, L 60.6, H 61.2. Hand AP는 README에 없다.
  - InterHand2.6M AUC (ViTPose++ transfer): S 86.5, B 87.0, L 87.5, H 87.6 (weight는 "Coming Soon").
- **속도.** README에 수치 없음 (그림만 있음, N/A).
- **License.** Apache-2.0.
- **설치.** 원본 repo는 **PyTorch 1.9.0, mmcv v1.3.9, timm 0.4.9 고정** → RTX 5090에서 사용 불가에 가깝다. HF transformers의 `VitPoseForPoseEstimation`은 mmcv가 필요 없고, ViTPose++는 `dataset_index=5`가 COCO-WholeBody expert다.
- **우리 용도.** RTMW-l(384)이 같은 benchmark에서 더 높은 AP(70.1 대 61.2)를 가볍게 낸다. 단독 후보로는 제외하되, HaMeR의 내부 의존성으로는 다시 만난다.

### 3.6 Sapiens / Sapiens2 `[khirodkar2024sapiens; sapiens2]`

- **서지.** Sapiens: "Sapiens: Foundation for Human Vision Models", ECCV 2024 (README: Best Paper Candidate), arXiv:2408.12569. Sapiens2: arXiv:2604.21681, README는 ICLR 2026로 기재.
- **링크.** https://github.com/facebookresearch/sapiens · https://github.com/facebookresearch/sapiens2
- **핵심 아이디어.** 사람 이미지 3억 장(Humans-300M, 비공개)으로 MAE pretraining한 1024 해상도 ViT를 pose / segmentation / depth / normal에 fine-tune한 foundation model.
- **정확도.** Humans-5K (114 keypoint, flip test) AP: 0.3B 53.4, 0.6B 56.2, 1B 59.4, 2B 61.1. 같은 표에서 DWPose-l 53.1, ViTPose+-H 48.3. Sapiens2의 pose 수치는 README에 없다.
- **속도.** 미보고 (N/A). Sapiens-2B는 1024 입력에서 8,709 GFLOPs.
- **License.** Sapiens는 CC BY-NC 4.0. Sapiens2는 별도 "Sapiens2 License" (조건 미확인).
- **설치.** Sapiens2는 **Python ≥ 3.12, PyTorch ≥ 2.7** 요구 → Python 3.10 환경과 충돌.
- **우리 용도.** 실시간 teleop에는 과도하게 무겁고 NC license다. 제외.

### 3.7 CIGPose (2026) `[li2026cigpose]`

- arXiv:2603.09418, **arXiv-only**. COCO-WholeBody Whole AP / Hand AP: CIGPose-x 67.0 / 60.2 (추가 data 없음), 67.5 / 62.6 (+UBody). 같은 표의 DWPose-l 66.5 / 62.1, RTMPose-x 65.3 / 59.0. RTMW와의 비교는 논문에 없다.
- 속도 미보고 (GFLOPs만: x 384×288 18.7). Apache-2.0. 설치는 Python 3.8, torch 2.0.1+cu118, MMCV ≥ 2.0.1 → RTX 5090과 충돌. ONNX 미제공. 제외.

---

## 4. SMPL-X / body mesh regressor

**왜 보는가.** body mesh 모델은 어깨·팔꿈치·손목의 3D 관절 "회전"까지 한 번에 주므로, 원리적으로는 팔 전체의 일관된 kinematic chain을 얻을 수 있다. 반면 대부분 offline·저속이고, translation은 monocular 추정이라 metric 정확도가 낮다.

### 4.1 OSX `[lin2023osx]`

- "One-Stage 3D Whole-Body Mesh Recovery with Component Aware Transformer", Lin, Zeng, Wang, Zhang, Li. **CVPR 2023.** https://github.com/IDEA-Research/OSX
- 첫 one-stage SMPL-X whole-body 모델이라고 주장. UBody (상반신 위주 dataset)를 함께 공개.
- README에 정확도·추론 속도 수치 없음 (N/A). 학습은 A100 1장에서 약 20시간.
- License: MIT (코드). SMPL-X 모델은 별도 NC license.
- 설치: PyTorch 1.11.0+cu113 권장 → RTX 5090과 충돌.

### 4.2 SMPLer-X / SMPLest-X `[cai2023smplerx; yin2025smplestx]`

- SMPLer-X: "SMPLer-X: Scaling Up Expressive Human Pose and Shape Estimation", **NeurIPS 2023**. https://github.com/caizhongang/SMPLer-X
- SMPLest-X: arXiv:2501.09782, **TPAMI** (2025-10-21 accept; 인용 정보는 vol. 48 no. 2, 2026). https://github.com/SMPLCap/SMPLest-X
- **핵심 아이디어.** ViT backbone으로 crop에서 SMPL-X parameter를 회귀하는 구조는 단순하게 두고, 학습 dataset을 수십 개로 늘려 generalization을 얻는다.
- **정확도 / 속도 (SMPLer-X README).** MPE(AGORA, EgoBody, UBody, 3DPW, EHF 5개 benchmark의 주 metric 평균) / FPS (Tesla V100, batch 1): S32 82.6 / 36.17, B32 74.3 / 33.09, L32 66.2 / 24.44, H32 63.0 / 17.47. SMPLest-X README에는 수치가 없다.
- **Metric 3D.** crop 기반 weak-perspective 계열 (정확한 카메라 모델은 README에 없음).
- **License.** SMPLer-X는 S-Lab License 1.0 (비상업). SMPL-X 모델 NC.
- **설치.** SMPLer-X는 **Python 3.8, PyTorch 1.12.0 + cudatoolkit 11.3, mmcv-full 1.7.1** → RTX 5090에서 사실상 불가. SMPLest-X는 `scripts/install.sh`만 안내하고 버전은 README에 없다. weight 8.2 GB.

### 4.3 Multi-HMR `[baradel2024multihmr]`

- "Multi-HMR: Multi-Person Whole-Body Human Mesh Recovery in a Single Shot", Baradel 외 (NAVER LABS Europe). **ECCV 2024.** https://github.com/naver/multi-hmr
- **핵심 아이디어.** DINOv2 ViT backbone이 전체 이미지를 한 번 보고 모든 사람의 SMPL-X parameter와 "카메라 좌표계 3D 위치"를 출력하는 single-shot 모델. camera intrinsics가 있으면 token마다 ray direction을 넣어 활용한다.
- **정확도 / 속도 (README model zoo, V100-32GB).**
  - multiHMR_672_S: 29 ms, PVE-EHF 49.3, PVE-3DPW 102.4
  - multiHMR_672_B: 43 ms, PVE-EHF 43.6
  - multiHMR_672_L: 74 ms, PVE-EHF 37.0
  - multiHMR_896_L: 126 ms, PVE-EHF 42.2, PVE-3DPW 89.9
- **Metric 3D.** 카메라 좌표계 3D 위치를 예측한다 (intrinsics 사용 가능). 단, monocular 추정이므로 정밀 조립에 쓸 정확도라고 볼 근거는 없다.
- **License.** README는 LICENSE.txt와 NOTICE.txt를 가리키지만 파일을 열지 못했다 (404). 2026-02-17에 Anny body model checkpoint가 별도 license로 추가되었다.
- **설치.** Python 3.9 + CUDA 12.1이 테스트 환경. torch 버전 pin은 확인하지 못했다.

### 4.4 TokenHMR, WHAM, GVHMR (body-only, 주로 video)

- **TokenHMR** `[dwivedi2024tokenhmr]`. CVPR 2024. pose를 discrete token으로 예측. 3DPW PVE / MPJPE / PA-MPJPE 84.3 / 70.9 / 44.8, EMDB 108.5 / 89.5 / 55.6 (ITW, paper). SMPL body 중심 (tokenizer는 body-only pose로 학습). NC license. **torch 2.1.0+cu118 고정**, Python 3.10 이하, detectron2 필요.
- **WHAM** `[shin2024wham]`. CVPR 2024. video에서 world 좌표계 SMPL motion 복원. ViTPose (2D), DPVO / DROID-SLAM (camera motion) 의존. README에 실시간·FPS 언급 없음. MIT 코드.
- **GVHMR** `[shen2024gvhmr]`. SIGGRAPH Asia 2024 (repo 설명에 TPAMI 2026 병기). gravity-view 좌표계로 world-grounded motion 복원. README에 속도·license 내용 없음.
- **공통.** 손 pose가 없고, video 단위 처리 위주다. 고정 카메라 1대 앞의 operator에게는 world-grounding 기능이 필요 없다. 제외.

### 4.5 NLF `[sarandi2024nlf]`

- "Neural Localizer Fields for Continuous 3D Human Pose and Shape Estimation", Sárándi, Pons-Moll. **NeurIPS 2024.** https://github.com/isarandi/nlf
- **핵심 아이디어.** 몸 volume 위 임의의 점을 query하면 그 점의 3D 위치를 heatmap 기반으로 찾아주는 "localizer의 연속 field"를 학습한다. skeleton 정의가 다른 dataset들을 한꺼번에 학습할 수 있고, 결과에 SMPL 계열 모델을 fitting해 parameter를 얻는다.
- project page에 정확도 수치, 속도, 손 지원, metric 출력 여부가 없다 (N/A).
- License: 코드 MIT, weight는 "noncommercial research use". PyTorch / TensorFlow 모델 배포, Python 3.10 환경 파일 존재.

### 4.6 SAM 3D Body / Fast SAM 3D Body (2025–2026) `[yang2026sam3dbody; yang2026fastsam3dbody]`

- **SAM 3D Body.** "SAM 3D Body: Robust Full-Body Human Mesh Recovery", Yang 외 14인 (Meta). arXiv:2602.15989 (2026-02-17), **arXiv-only**. checkpoint·demo는 2025-11-19 공개. https://github.com/facebookresearch/sam-3d-body
  - body + feet + hands를 MHR parameter로 복원. 2D keypoint / mask prompt 지원. hand decoder로 손을 refine.
  - README 정확도: 3DPW MPJPE 54.8, EMDB MPJPE 61.7 (DINOv3-H+) / 62.9 (ViT-H), RICH PVE 60.3 / 61.7, COCO PCK@0.05 86.5 / 86.8, FreiHAND PA-MPJPE 5.5.
  - 속도: README에 없음. Fast 논문 측정으로 per-frame 0.6–1.0 FPS (RTX 6000 Ada).
  - License: SAM License. 사용·복제·배포·수정을 허용하고, 군사·ITAR 등 용도를 금지한다. 상업 사용에 대한 문구는 license 요약에 없었다 (원문 확인 필요). checkpoint는 Hugging Face에서 access 신청 필요.
  - 설치: 가이드는 Python 3.11, torch 버전 pin 없음, detectron2 특정 commit(`a1ce2f9`), `networkx==3.2.1`.
- **Fast SAM 3D Body.** Yang, He, Jing, Yang, Liu, Zou, Wang (USC, UCSD, NVIDIA, Meta). arXiv:2603.15603, **arXiv-only**. https://github.com/yangtiming/Fast-SAM-3D-Body
  - **핵심 아이디어.** 재학습 없이 추론 pipeline만 재구성한다. YOLO11-Pose의 2D wrist keypoint로 hand crop을 정해 body·hand crop을 한 번에 batch 처리, backbone을 TensorRT FP16 engine으로 compile, decoder 반복 단계 가지치기, MHR→SMPL 변환을 작은 MLP(약 2.5M parameter)로 대체.
  - **속도 (RTX 6000 Ada, PyTorch 2.5.1, batch 1).** per-frame FPS 3DB → Fast: 3DPW 0.8 → 6.6, EMDB 1.0 → 8.3, RICH 0.8 → 8.2, COCO 0.8 → 6.3. hand decoder (FreiHAND) 9.8 → 45.5 FPS. end-to-end speedup은 본문 10.25배, project page 10.9배로 표기가 다르다.
  - **정확도 변화.** 3DPW (oracle) PA / MPJPE / PVE: 33.8 / 54.8 / 63.6 → 30.4 / 59.5 / 68.9. FreiHAND PA-MPJPE 5.50 → 5.67 mm. 일부 설정에서 MPJPE가 나빠진다.
  - **Teleop 사례.** 단일 RGB로 Unitree G1 humanoid를 **RTX 5090에서 약 65 ms end-to-end**로 제어. 40개 demonstration으로 학습한 policy가 whole-body task에서 80% 성공. 큰 몸 회전에서 single-view jitter가 있어 2-camera 확장을 부록에 제시.
  - **주의.** SMPL 변환 MLP는 hand joint를 0으로 둔다. 즉 공개된 teleop 경로는 body 중심이고, wrist orientation·손가락 출력이 teleop에 쓰였는지는 논문에서 확인되지 않는다. MHR hand decoder 출력을 직접 꺼내 써야 한다.
  - License: MIT (코드). 환경 버전은 README에 없고 `setup_env.sh` 제공. RealSense 녹화/publish script 포함.
- **InstantHMR** `[adjel2026instanthmr]`. arXiv:2611.09195 (2026-11), arXiv-only. MHR 기반 모바일용 single-image regressor. 1인당 0.98 ms (RTX 4070), 5.5 ms (Galaxy S23 NPU). PA-MPJPE 40.0 (3DPW), 48.8 (EMDB), 41.7 (RICH). abstract에 손 언급 없음. 너무 최근이라 재현 사례가 없다.

---

## 5. 3D hand reconstruction (MANO 기반 등)

### 5.1 HaMeR `[pavlakos2024hamer]`

- **서지.** "Reconstructing Hands in 3D with Transformers", Pavlakos, Shan, Radosavovic, Kanazawa, Fouhey, Malik. **CVPR 2024** (README BibTeX). **Peer-reviewed.**
- **링크.** https://arxiv.org/abs/2312.05251 · https://github.com/geopavlakos/hamer
- **문제.** 단일 RGB hand crop에서 MANO mesh 복원.
- **핵심 아이디어.** 구조는 단순하게(큰 ViT-H backbone + transformer decoder), 학습 data를 크게(2.7M 예시) 가져간다. decoder는 token 하나가 ViT feature 전체에 cross-attention해서 MANO θ, β, 카메라 translation을 회귀한다.
- **입출력.** 입력: hand crop (demo는 person detector → ViTPose whole-body keypoint → hand box 순서로 crop을 만든다; repo에 `vitpose_model.py`와 third-party ViTPose 포함). 출력: MANO pose θ ∈ R^48, shape β ∈ R^10, camera translation t ∈ R^3. 투영은 고정 intrinsics K로 x = Π_K(X + t).
- **학습 데이터.** FreiHAND, HO3D, MTC, RHD, InterHand2.6M, H2O3D, DexYCB, COCO-WholeBody, Halpe, MPII NZSL. 총 2.7M. in-the-wild는 약 5%.
- **정확도.**
  - FreiHAND: PA-MPJPE 6.0 mm, PA-MPVPE 5.7 mm, F@5 0.785, F@15 0.990.
  - HO3D-v2: PA-MPJPE 7.7 mm, PA-MPVPE 7.9 mm, AUC_J 0.846, F@5 0.635, F@15 0.980.
  - HInt PCK@0.05 (all joints): New Days 48.0, VISOR 43.0, Ego4D 38.9. Occluded joint만 보면 27.2 / 25.9 / 23.0.
- **속도.** 논문·README에 runtime 수치 없음 (N/A). ViT-H(약 630M parameter)라 무겁다. WiLoR 논문의 HO3D temporal 표에서 HaMeR jitter 20.43, WiLoR 5.92.
- **Metric 3D.** 아니다. translation은 가정한 focal length 기준이라 절대 깊이가 틀린다. Phantom 논문은 HaMeR가 "monocular 입력에 의존하므로 absolute 3D pose 추정에 어려움을 겪는다"고 적고 depth ICP로 보정한다 `[lepert2025phantom]`.
- **Wrist orientation.** θ ∈ R^48은 MANO 정의상 16개 회전(손가락 15 + global orientation) × 3이다. 카메라 좌표계 기준 wrist 회전을 직접 얻는다 (코드의 key 이름은 직접 확인 필요).
- **Occlusion / 양손.** 손마다 독립 crop 처리. 논문은 motion blur와 hand-hand / hand-object interaction을 어려운 경우로 든다. Phantom은 "keypoint가 가려지면 비현실적 손가락 구성을 예측한다"고 보고한다.
- **License.** 코드 MIT. weight license는 README에 없음. MANO는 등록 후 다운로드, 비상업 scientific research 전용.
- **설치.** README는 Python 3.10 권장, torch는 cu117 예시지만 버전 pin 없음. `setup.py`에 **`mmcv==1.3.9`**, `smplx==0.1.28`, detectron2 (git), chumpy (git). 구식 mmcv와 detectron2 source build가 최신 PyTorch에서 실패할 위험이 있다. docker compose 제공.
- **알려진 실패.** single-frame이라 temporal jitter, 가림 시 손가락 오류, 절대 깊이 오류.

### 5.2 WiLoR `[potamias2025wilor]`

- **서지.** "WiLoR: End-to-end 3D Hand Localization and Reconstruction in-the-wild", Potamias, Zhang, Deng, Zafeiriou (Imperial College London, SJTU). **venue 검증: arXiv comment 필드에 "CVPR 2025", GitHub README에도 "CVPR 2025"로 표기. CVF open access 페이지는 403으로 열지 못했다.** arXiv:2409.12259 (v1 2024-09-18, v2 2025-03-26).
- **링크.** https://arxiv.org/abs/2409.12259 · https://github.com/rolpotamias/WiLoR · 경량 wrapper https://github.com/warmshao/WiLoR-mini
- **핵심 아이디어.** (1) YOLO 계열의 빠른 fully-convolutional hand detector(좌/우 구분 포함)와 (2) ViT 기반 reconstruction 모델의 2단계. reconstruction은 먼저 coarse MANO를 회귀하고, 그 mesh를 multi-scale feature map에 투영해 vertex별 feature를 뽑아 pose/shape residual을 다시 회귀하는 refinement module을 둔다. 2M장 이상의 in-the-wild hand dataset(WHIM)을 함께 구축했다.
- **입출력.** 출력: MANO pose 96차원 (손가락 15개 회전 + **global orientation**, 6D rotation 표현), shape 10차원, camera translation (scale 포함). **weak-perspective** 투영. 카메라 좌표계 출력.
- **학습 데이터.** 약 4.2M 이미지: FreiHAND, MTC, InterHand2.6M, HO3D, H2O3D, DexYCB, ARCTIC, HOT3D, RHD, Re:InterHand, BEDLAM, COCO-WholeBody, Halpe, MPII NZSL (+ WHIM).
- **정확도.**
  - FreiHAND: PA-MPJPE 5.5 mm, PA-MPVPE 5.1 mm, F@5 0.825, F@15 0.993.
  - HO3D-v2: PA-MPJPE 7.5 mm, PA-MPVPE 7.7 mm, AUC_J 0.851.
  - HO3D temporal (temporal module 없이): Jitter 5.92 (HaMeR 20.43), RTE 0.07 (HaMeR 2.92).
- **속도.** detector 138 FPS (M), 175 FPS (S), **RTX 4090**. reconstruction 모델의 runtime은 논문에서 확인되지 않음 (N/A). `--fast` 옵션(half precision + depth pruning)은 최대 1.6배 빠르고 ΔMPJPE 약 0.05 mm.
- **Metric 3D.** 아니다 (weak-perspective). depth로 scale/translation 정렬 필요.
- **Wrist orientation.** global orientation을 명시적으로 출력한다. 후보 중 가장 직접적이다.
- **Occlusion / 양손.** 손마다 독립 복원. 논문이 밝힌 한계: 극단적 finger pose, 혼잡한 장면의 작은 손, "bottom-up 방식이라 hand-hand contact를 3D에서 잘 포착하지 못할 수 있음", world space가 아닌 camera space 출력.
- **License.** weight는 **CC BY-NC-ND 4.0** (비상업, 변형물 공유 금지). Ultralytics와 MANO는 각자 license. 학술 연구 내부 사용에는 문제없지만, fine-tune한 weight를 공개 배포하는 것은 ND 조항에 걸린다.
- **설치.** README: Python 3.10, "PyTorch 2.0.0 + CUDA 11.7에서 테스트". `requirements.txt`의 pin은 `smplx==0.1.28`, `ultralytics==8.1.34`뿐이고 torch는 pin 없음 → 최신 PyTorch로 시도 가능. **WiLoR-mini는 `torch>=2.0,<=2.5` 상한**이 있어 RTX 5090용 build(7.1절)와 충돌한다. source install 후 상한을 직접 풀어야 한다.
- **알려진 실패.** 위 한계 + GeoHand 논문의 지적("심한 self-occlusion과 물체에 의한 finger truncation에서 손가락 misalignment 또는 뒤틀린 mesh") `[lin2026geohand]`.

### 5.3 Hamba `[dong2024hamba]`

- "Hamba: Single-view 3D Hand Reconstruction with Graph-guided Bi-Scanning Mamba", Dong, Chharia, Gou, Vicente Carrasco, De la Torre (CMU). **NeurIPS 2024.** arXiv:2407.09646. project https://humansensinglab.github.io/Hamba/
- **핵심 아이디어.** attention 대신 state-space model(Mamba)을 쓰되, 손 관절 graph 순서를 따라 양방향으로 scan한다. 소수의 joint token만 써서 attention 기반 대비 token을 88.5% 줄였다. backbone은 HaMeR checkpoint로 초기화한 ViT-H.
- **정확도.** FreiHAND: PA-MPJPE 5.8, PA-MPVPE 5.5, F@5 0.798 (TTA 없음); TTA 시 5.7 / 5.3. HO3D-v2: 7.5 / 7.7, AUC_J 0.850. HO3D-v3: 6.9 / 6.8, AUC_J 0.861.
- **속도.** 미보고 (N/A).
- **한계 (논문).** temporal 정보 미사용. 실패 사례로 **잘못된 palm orientation**, motion blur에서 손가락 누락, 잘못된 hand detection.
- **코드.** 논문은 공개 예정이라고만 적고 GitHub URL을 확인하지 못했다.

### 5.4 HandOS `[chen2025handos]`

- "HandOS: 3D Hand Reconstruction in One Stage", Chen, Song, Jiang, Hu, Yu, Zhang. **CVPR 2025** (pp. 17304–17314). arXiv:2412.01537. https://idea-research.github.io/HandOSweb
- **핵심 아이디어.** detection, 좌우 구분, 2D pose, 3D mesh를 frozen detector(Grounding DINO 1.5) 위의 한 모델로 통합. MANO parameter가 아니라 keypoint/vertex를 직접 출력한다.
- **정확도.** FreiHAND PA-MPJPE 5.0, PA-MPVPE 5.3, F@5 0.812. HO3D-v3 8.4 / 8.4 (추가 data 시 6.8 / 6.7). DexYCB 5.2 / 5.0. HInt-Ego4D PCK@0.05 64.6.
- **속도.** RTX 3090, PyTorch: detector 0.5 s, decoder 0.1 s (1 hand) – 0.7 s (10 hands). **실시간이 아니다.**
- **한계 (논문).** MANO θ를 얻으려면 별도 IK 필요, single-image라 video에서 떨릴 수 있음, 좌우 오류.
- **코드.** 공개 여부 미확인.

### 5.5 효율·실시간 지향 모델

- **SimpleHand** `[zhou2024simplehand]`. "A Simple Baseline for Efficient Hand Mesh Reconstruction", CVPR 2024. FreiHAND PA-MPJPE 5.7, PA-MPVPE 6.0 (CVPR abstract; 초기 arXiv 버전은 5.8 / 6.1). DexYCB PA-MPJPE 5.5. **70 FPS (FastViT-MA36), 33 FPS (HRNet), RTX 2080 Ti, batch 1.** MIT, Python 3.10 권장, checkpoint 공개. FreiHAND 위주 학습이라 in-the-wild generalization은 HaMeR/WiLoR보다 약할 가능성이 있다 (자체 확인 필요).
- **H2ONet** `[xu2023h2onet]`. "H2ONet: Hand-Occlusion-and-Orientation-Aware Network for Real-Time 3D Hand Mesh Reconstruction", CVPR 2023. 제목만 확인 (CVF 페이지 403). occlusion과 orientation을 명시적으로 다루는 실시간 모델이므로 원문 확인을 권한다.
- **Fast-HaMeR** `[jillani2026fasthamer]`. arXiv:2603.16444, arXiv-only. HaMeR의 ViT-H를 MobileNet / MobileViT / ConvNeXt / ResNet으로 바꾸고 knowledge distillation. 원본의 약 35% 크기 backbone으로 1.5배 빠르고 정확도 차이 0.4 mm. https://github.com/hunainahmedj/Fast-HaMeR
- **EgoHand** `[chen2026egohand]`. arXiv:2610.30293 (NVIDIA), arXiv-only. egocentric video용, SOMA-Hand 표현, 약 14M 이미지 학습, latency 약 9.01 ms (하드웨어 미기재). HOT3D / ARCTIC / H2O zero-shot 평가. OpenMDW license로 상업 사용 허용이라고 abstract에 기재. 우리는 exocentric(3인칭) 카메라라 domain이 다르지만, license가 유일하게 자유로운 최신 모델이므로 추적할 가치가 있다.

### 5.6 양손 interaction / video 모델

- **InterWild** `[moon2023interwild]`. "Bringing Inputs to Shared Domains for 3D Interacting Hands Recovery in the Wild", CVPR 2023. https://github.com/facebookresearch/interwild. 양손 상대 translation을 따로 추정. CC-BY-NC 4.0.
- **4DHands** (arXiv:2405.20330; 같은 ID가 OmniHands라는 제목으로도 나온다). 양손 4D 복원. license·repo 미확인.
- **HaWoR** `[zhang2025hawor]`. arXiv:2501.02973 (WiLoR 저자진). egocentric video에서 world-space hand motion 복원 (SLAM + motion infiller). arXiv 페이지에 venue 없음. offline video 지향.
- 우리 작업(정밀 조립)에서는 두 손이 서로 가까워지고 물체에 가려진다. 위 모델들은 양손 interaction을 명시적으로 다루지만 실시간성과 설치 용이성이 확인되지 않았다.

### 5.7 RGB-D 입력 hand pose / hand-object occlusion (2023–2026)

RGB-D를 **신경망 입력으로** 쓰는 최근 연구는 conference보다 journal·arXiv 쪽에 많고, 바로 쓸 수 있는 공개 weight가 드물다.

| 연구 | 분류 | 내용 | 수치 (dataset, metric) | 코드 |
|---|---|---|---|---|
| PDFNet `[ren2024pdfnet]` | IEEE TCSVT 2024 | RGB-D 한 쌍에서 양손 mesh. depth를 point cloud로 바꿔 PointNet++로, RGB는 ResNet50으로 처리 후 pyramid fusion, GCN decoder. | abstract에 없음 | https://github.com/zijinxuxu/PDFNet |
| AnyHand / AnyHandNet-D `[si2026anyhand]` | arXiv-only (2026-03) | 합성 RGB-D dataset (single-hand 2.5M + hand-object 4.1M, abstract 기준). WiLoR에 RGB-depth 양방향 cross-attention을 얹은 RGB-D 모델. | HO-3D v2, RGB-D: PA-MPJPE 0.81 cm, STA-MPJPE 1.09 cm (real + AnyHand). 같은 표의 Keypoint-Fusion 0.94 / 1.87 cm, IPNet PA-MPJPE 0.87 cm. | project page만 확인 |
| HandFusion | IEEE 2026 (검색 결과만) | RGB-D cross-modal fusion mesh 복원, HO3Dv2 / v3 / DexYCB 평가. | 미확인 | 미확인 |
| GeoHand `[lin2026geohand]` | arXiv-only (2026-05) | sensor depth는 "noisy and incomplete"하다고 보고, frozen monocular geometry 모델(MoGe2)의 prior를 adapter로 주입. | FreiHAND PA-MPJPE 5.1 (검색 요약) | 없음 |
| HOMAE, OccRobNet 등 | arXiv 2025 | RGB-only occlusion-aware hand-object pose. | 미확인 | 미확인 |

- AnyHand 논문에는 RGB-only co-training 효과도 있다: FreiHAND PA-MPJPE가 HaMeR 6.0 → 5.545 mm, WiLoR 5.5 → 5.394 mm; HO-3D v2에서 HaMeR 7.7 → 7.47, WiLoR 7.5 → 7.355 mm.
- 같은 논문에서 GT depth 대신 MoGe-2 추정 depth를 넣어도 HO-3D v2 PA-MPJPE 0.79 cm였다. 즉 "depth 입력"의 이득은 PA 정렬 후 모양 정확도에서는 약 1 mm 미만 수준이다. depth의 진짜 가치는 절대 위치·scale 쪽에 있다 (6절).
- **결론.** 지금 당장 쓸 수 있는 구성은 "RGB 모델 + depth 후처리"다. RGB-D 입력 network는 benchmark 대상이 아니라 추적 대상으로 둔다.

---

## 6. RGB-D fusion 실무: 2D keypoint / weak-perspective mesh를 metric 3D로 올리기

### 6.1 선행 시스템이 실제로 한 일 (인용)

| 시스템 | 방법 | 출처 |
|---|---|---|
| AnyTeleop (RSS 2023 추정) | MediaPipe로 2D keypoint와 wrist frame 기준 3D keypoint 21개를 얻는다. RGB-D에서는 **검출된 keypoint 픽셀의 depth를 읽고 intrinsics로 camera frame 3D keypoint를 만든 뒤 PnP로 wrist pose를 푼다.** RGB-depth 정렬은 camera driver에 맡긴다. RGB-only에서는 orientation을 local keypoint에서 해석적으로 계산하고, 위치는 FrankMocap 방식의 weak-perspective scale로 근사한다 (오차가 depth보다 크다고 명시). 검출 latency: RGB 26 ± 5 ms, RGB-D 27 ± 5 ms (RTX 3090 + i9-10980XE desktop). 검출은 최대 25 Hz로 설계. | `[qin2023anyteleop]` |
| Single RGB-D Camera Teleoperation | MediaPipe 2D keypoint → bounding box crop → **FrankMocap hand regressor로 wrist orientation**, **wrist 3D 위치는 depth map에서 deprojection**. ROS node 10 Hz. gripper는 오른손 thumb–index 거리로 trigger. depth sampling·smoothing 방법은 기술하지 않음. RGB-only variant(depth ≈ Cf/s)에서는 depth noise로 물체를 쓰러뜨렸고 fingertip이 가까워지면 depth 추정이 실패했다고 보고. 3 mm clearance peg-in-hole 수행. | `[vuong2021singlergbd]` |
| Phantom (CoRL 2025) | HaMeR로 21 keypoint + 778-vertex mesh (camera frame) → **SAM2로 hand mask → mask 내 depth로 partial point cloud → HaMeR mesh를 ICP로 rigid 정렬 → 같은 변환을 keypoint에 적용.** thumb / index 끝 두 관절을 1-DoF로 제약. gripper 위치 = thumb tip과 index tip의 중점, orientation = thumb·index keypoint에 fit한 평면의 normal + thumb keypoint의 주축, opening = thumb–index tip 거리 (trajectory 내 하위 20 percentile을 fully closed로 처리). | `[lepert2025phantom]` |
| Dexterous Manipulation Policies from RGB Human Videos | HaMeR의 2D keypoint 위치에서 **metric depth(MoGe-2)를 평균**해 손 depth를 보정. | arXiv:2602.09013 (검색 결과 요약) |
| DexMan | HaMeR mesh의 수평 extent와 unproject한 point cloud의 extent 비로 scale factor를 구해 전 프레임에 적용. | arXiv:2510.08475 (검색 결과 요약) |
| Reconstruction-Augmented Visuomotor Pre-Training | hand mask 내 depth를 back-project하고 MANO mesh에 fit. **video 전체에 공유되는 scale 1개 + 프레임별 rigid transform**을 함께 푼다. | arXiv:2610.29716 (검색 결과 요약) |
| Seeing Through Occlusion (AKC) | 단일 RGB-D markerless capture에서 상지 self-occlusion 시 depth가 망가지는 문제를, **wrist 위치와 미리 정한 팔 길이로 가려진 관절 depth를 결정론적으로 재구성**(Pythagorean 관계)해 보정. Vicon과 비교 검증. abstract에 수치 없음. | `[kwok2026akc]` |
| Fast SAM 3D Body teleop | depth 없이 단일 RGB의 mesh를 SMPL kinematics로 바꿔 humanoid tracking policy에 입력. 큰 회전에서 jitter → 2-camera 확장. | `[yang2026fastsam3dbody]` |

### 6.2 권장 구현 (아래는 출처가 있는 원리 + 본 조사자의 설계 제안이다)

선행 논문들은 depth sampling의 세부(window 크기, outlier 제거)를 거의 적지 않는다. 아래 절차 중 "제안"이라고 표시한 부분은 문헌 수치가 아니라 설계 제안이며, 파라미터는 자체 실험으로 정해야 한다.

**(a) 팔 관절(어깨·팔꿈치·손목)의 2D → 3D lifting**

1. RGB-depth 정렬은 camera driver의 aligned depth를 쓴다 (AnyTeleop과 동일).
2. keypoint 한 픽셀의 depth를 그대로 쓰지 않는다 (제안). keypoint 주변 window에서 유효(0이 아닌) depth만 모아 median 또는 하위 percentile을 쓴다. 2D keypoint는 관절 "중심"을 가리키지만 depth는 "피부 표면"이므로, 팔 두께의 절반 정도를 ray 방향으로 더하는 보정이 필요하다 (제안).
3. background rejection (제안). 팔꿈치·손목은 실루엣 가장자리에 가깝다. window 안에 배경 depth가 섞이므로, (i) 이전 프레임 추정 depth ± 허용폭 밖 값 제거, (ii) window depth를 2-cluster로 나눠 앞쪽 cluster 선택, (iii) MediaPipe pose segmentation mask나 SAM2 mask(Phantom 방식)로 사람 영역만 남기기 중 하나를 쓴다.
4. score gating. 2D 모델의 keypoint score 또는 MediaPipe visibility가 낮으면 depth를 읽지 않고 이전 값 유지 또는 kinematic 보정으로 넘긴다.
5. bone-length constraint. 가려진 팔꿈치 depth는 AKC처럼 "wrist 위치 + 고정 팔 길이"로 복원한다 `[kwok2026akc]`. operator별 상완·전완 길이를 초기 T-pose에서 calibration한다 (제안).
6. 시간 필터. One-Euro 또는 저차 Kalman을 3D 위치에 건다 (제안). AnyTeleop은 검출 단계 filter 대신 retargeting 최적화의 temporal penalty β‖q_t − q_{t−1}‖²로 평활화한다.

**(b) 손: weak-perspective MANO mesh를 metric으로 정렬**

1. HaMeR / WiLoR 출력은 mesh 모양과 global orientation은 쓸 만하지만 절대 깊이가 틀린다 `[lepert2025phantom]`.
2. 가벼운 방법: 2D keypoint 위치의 depth 평균으로 손 전체 깊이를 정한다 (arXiv:2602.09013 방식). mesh는 그 깊이로 평행이동만 한다.
3. 정밀한 방법: hand mask 내 depth point cloud에 mesh를 ICP rigid 정렬한다 (Phantom). mask는 SAM2 대신 "투영된 MANO mesh 실루엣 + depth 범위 threshold"로 대체하면 실시간 비용을 줄일 수 있다 (제안).
4. scale. MANO shape β가 operator 손 크기와 다르면 thumb–index 거리가 편향된다. session 시작 시 손을 편 자세 여러 프레임으로 **scale 1개를 고정 추정**하고 이후 프레임에서는 rigid 정렬만 한다 (arXiv:2610.29716의 "video당 scale 1개 + 프레임별 rigid"와 같은 구조).
5. orientation은 depth로 덮어쓰지 않는 편이 안전하다 (제안). 손 영역 depth는 point 수가 적고 물체가 섞여 ICP 회전 성분이 불안정하다. ICP는 translation 위주로, 회전은 MANO global orientation을 초기값으로 작은 보정만 허용한다.
6. 물체를 쥔 경우 hand mask depth에 물체가 섞인다. mesh에서 가까운 point만 inlier로 쓰는 trimmed ICP가 필요하다 (제안).

**(c) thumb–index 거리**

- depth로 fingertip을 직접 lifting하면 fingertip이 실루엣 경계라 flying pixel 영향을 크게 받는다. Vuong et al.은 fingertip이 가까워질 때 depth 추정 실패를 보고했다 `[vuong2021singlergbd]`.
- MANO mesh(또는 MediaPipe world landmark)의 **local 좌표에서 두 tip 사이 거리**를 재면 depth noise와 무관하다. 절대 scale만 (b)-4로 맞춘다.
- gripper 명령으로 쓸 때는 Phantom처럼 하위 percentile을 fully closed로 mapping하는 calibration이 유효하다 `[lepert2025phantom]`.

**(d) sensor depth 자체의 한계**

- GeoHand 논문은 raw sensor depth가 "noisy and incomplete"하다는 이유로 monocular geometry prior를 택했다 `[lin2026geohand]`. 손처럼 얇고 빠른 물체에서 active stereo depth는 hole과 경계 오류가 많다. depth를 "항상 있는 값"이 아니라 "있을 때만 쓰는 측정"으로 다루는 fusion 구조(예: Kalman update를 유효 depth가 있을 때만 수행)가 필요하다 (제안).

---

## 7. 설치 환경 점검 (Python 3.10 + RTX 5090)

### 7.1 PyTorch

- PyTorch 2.7.0 release note에 "NVIDIA Blackwell Architecture Support", "Added support for CUDA 12.8 in CI/CD"가 있다. RTX 50 계열이라는 표현은 release note에 없지만, forum 보고는 CUDA 12.8 build가 아닌 wheel에서 `sm_120` 미지원 경고가 난다고 일치한다. 확인 방법: `torch.cuda.get_arch_list()`에 `sm_120`이 있는지 본다.
- PyPI 기준: torch 2.7.1은 `requires_python >= 3.9`, torch 2.10.0과 2.12.0은 `>= 3.10`이고 cp310 wheel이 있다. **최신 torch 2.15.0 (2026-10-28)은 Python ≥ 3.11을 요구한다.** 즉 Python 3.10을 유지하면 torch는 2.7 이상, cp310 wheel이 남아 있는 버전까지만 쓸 수 있다 (2.12.0까지 확인, 2.13–2.14는 미확인).
- 결과적으로 **torch를 2.5 이하로 묶는 repo는 RTX 5090에서 GPU를 못 쓸 가능성이 높다.**

### 7.2 repo별 충돌 요약

| repo | pin / 요구사항 (출처: README, setup.py, requirements.txt) | 판단 |
|---|---|---|
| MediaPipe | PyTorch 무관, Python 3.9–3.14 | 문제없음. 단 Linux Python GPU delegate는 불확실. |
| rtmlib | numpy, opencv, onnxruntime만 | 가장 쉬움. 단 **onnxruntime-gpu 최신 1.32.0은 Python ≥ 3.11** → Python 3.10용 구버전 중 CUDA 12 / RTX 5090에서 동작하는 버전을 찾아야 한다 (미확인). |
| mmpose (RTMPose, RTMW, RTMO) | "PyTorch 1.8+", mmcv 범위는 README에 없음, 마지막 확인 release v1.3.0 (2024-01) | mmcv wheel이 최신 torch에 없으면 source build 필요. rtmlib로 우회 권장. |
| ViTPose 원본 | torch 1.9.0, mmcv 1.3.9, timm 0.4.9 | 불가. HF transformers port 사용. |
| HaMeR | `mmcv==1.3.9`, `smplx==0.1.28`, detectron2 (git), torch pin 없음 | 위험. docker 또는 ViTPose 의존성을 다른 keypoint 모델로 교체. |
| WiLoR | `ultralytics==8.1.34`, `smplx==0.1.28`, torch pin 없음 (테스트는 2.0.0 + cu117) | 시도 가능. 구버전 ultralytics가 새 torch에서 깨지는지 확인 필요. |
| WiLoR-mini | `torch>=2.0,<=2.5` | 상한 충돌. 상한을 풀고 source install. |
| SMPLer-X | Python 3.8, torch 1.12.0, mmcv-full 1.7.1 | 불가. |
| OSX | torch 1.11.0+cu113 권장 | 불가에 가까움. |
| TokenHMR | torch 2.1.0+cu118 고정, detectron2 | 불가에 가까움. |
| Multi-HMR | Python 3.9 + CUDA 12.1 테스트 | 중간 (torch pin 미확인). |
| SAM 3D Body | Python 3.11 가이드, detectron2 commit 고정 | 별도 env 권장. |
| Sapiens2 | Python ≥ 3.12, torch ≥ 2.7 | Python 3.10과 충돌. |
| CIGPose | Python 3.8, torch 2.0.1+cu118 | 불가에 가까움. |

**권고.** perception 모델마다 conda env를 분리하고 process 간 통신(ROS 2 topic 또는 shared memory)으로 묶는다. Python 3.10 고정이 ROS 2 Humble 때문이라면, perception process만 Python 3.11+ env로 돌리는 구성이 torch / onnxruntime 최신 버전 문제를 한 번에 푼다.

### 7.3 License 요약

| 대상 | License | 영향 |
|---|---|---|
| MANO | 비상업 scientific research 전용, 재배포 금지, 상업 목적 network 학습 금지 | HaMeR / WiLoR / SimpleHand 등 MANO 의존 모델 전부에 적용. 학술 연구는 가능. |
| SMPL-X | 비상업 scientific research 전용, 상업은 Meshcapade 경유 | SMPL-X regressor 전부. |
| WiLoR weight | CC BY-NC-ND 4.0 | 비상업, 변형물 공유 금지. |
| HaMeR | 코드 MIT, weight license 미기재 | weight 조건 불명확. |
| SMPLer-X | S-Lab License 1.0 (비상업) | |
| Sapiens | CC BY-NC 4.0 | |
| NLF weight | noncommercial research | |
| InterWild | CC-BY-NC 4.0 | |
| mmpose / rtmlib / DWPose / ViTPose 코드 | Apache-2.0 | weight는 COCO-WholeBody(CC BY-NC 4.0 annotation) 등 비상업 dataset으로 학습되어 별도 검토 필요 (rtmlib README 안내). |
| MediaPipe | Apache-2.0 | 제약이 가장 적다. |
| SAM 3D Body | SAM License | 군사·ITAR 용도 금지, 재배포 시 license 동봉. |
| Fast SAM 3D Body 코드 | MIT | weight는 SAM License. |
| EgoHand | OpenMDW (abstract 기재) | 상업 사용 허용이라고 저자 기재. |

---

## 8. Dataset

각 dataset이 실제로 제공하는 입력과 label이다. "depth" 열이 우리에게 특히 중요하다.

| Dataset | Venue | RGB | Depth | 3D joint | MANO / body model | 규모 | 기타 | License / 사용 조건 |
|---|---|---|---|---|---|---|---|---|
| FreiHAND `[zimmermann2019freihand]` | ICCV 2019 | 예 (224×224) | 아니오 | 예 (21 joint) | 예 (shape annotation) | train 32,560 unique × 4 = 130,240, eval 3,960 | hand mask, intrinsics K, hand scale. green screen 촬영 | "research purposes only", 상업 사용 금지 |
| InterHand2.6M `[moon2020interhand]` | ECCV 2020 | 예 | 페이지에 depth 언급 없음 | 예 (world 좌표) | 예 (NeuralAnnot MANO fit) | 5 fps 버전 2,590,347 frame (single 1,410,699 + interacting 1,179,648); 30 fps 버전 12,469,899 | multi-view 카메라 parameter, bbox, hand type | CC-BY-NC 4.0 |
| HO-3D v2 / v3 `[hampali2020honnotate]` | CVPR 2020 | 예 | **예** | 예 | 페이지에 명시 없음 (3D hand-object pose annotation) | 논문 abstract: 77,558 frame, 68 sequence, 10명, 10 object. v3: 103,462 annotated image | object pose, v3는 multi-camera extrinsics. GT annotation은 2024-11 공개 | 학술·비상업 전용, 재배포·수정 금지 |
| DexYCB `[chao2021dexycb]` | CVPR 2021 | 예 (640×480) | **예** (RealSense D415, 30 fps) | 예 (21 joint) | 예 (MANO θ 51차원, β 10차원) | 582K RGB-D frame, 1,000 sequence, 10명, 20 YCB object, 8 view | object 6D pose. GT는 수동 2D keypoint + depth 최적화 | CC BY-NC 4.0 |
| Human3.6M `[ionescu2014h36m]` | TPAMI 2014 | 예 (4 camera, 50 Hz) | **예** (time-of-flight) | 예 (mocap) | 아니오 (actor body scan 제공) | 3.6M pose, 11 actor | 공식 사이트 내용은 검색 결과로만 확인 | 학술 전용, 재배포 불가, 학술 주소로 신청 |
| AMASS `[mahmood2019amass]` | ICCV 2019 | **아니오** (이미지 없음) | 아니오 | mesh에서 유도 | 예 (SMPL parameter) | 40시간 초과, 300명 초과, 11,000 motion 초과, 15개 mocap dataset 통합 | motion prior 학습용 | 비상업 scientific research 전용, 재배포 금지 |
| H2O | ICCV 2021 (venue는 페이지에서 미확인) | 예 | **예** (multi-view RGB-D, 5 camera) | 예 (양손) | 페이지에 MANO 언급 없음 | 페이지에 frame 수 없음 | object 6D pose, interaction label, egocentric 포함 | 페이지에 license 없음 |
| ARCTIC | CVPR 2023 (venue는 페이지에서 미확인) | 예 | 실측 depth 제공 여부 페이지에서 미확인 | 예 | 예 (MANO + SMPL-X) | 2.1M frame | 양손 + articulated object, contact | dataset license 페이지에서 미확인 (login 필요) |
| HOT3D | 페이지에 venue 없음 | 예 (Aria RGB 1408×1408) + mono | 아니오 (SLAM point cloud만) | 예 | 예 (UmeTrack + MANO) | 833분, 1.5M frame (3.7M+ image), 19명, 33 object | egocentric (Aria, Quest 3), object 6DoF | HOT3D license agreement |
| AssemblyHands | 페이지에 venue 없음 | 예 (ego + exo) | 페이지에 언급 없음 | 예 | 페이지에 MANO 언급 없음 | 3.0M annotated image (egocentric 490K) | Assembly101 기반, 조립 작업 | CC BY-NC 4.0 |
| COCO-WholeBody | ECCV 2020 | 예 (COCO 이미지) | 아니오 | 아니오 (2D만) | 아니오 | 약 200K image, 250K instance | 133 keypoint (body 17, feet 6, face 68, hands 42) | annotation CC BY-NC 4.0, 연구·비상업 전용 |
| H3WB | ICCV 2023 | 예 (Human3.6M 이미지) | 아니오 | 예 (133 keypoint 3D) | 아니오 | 약 100K image (train 80K) | RTMW3D 평가에 사용 | 코드 MIT, 이미지는 Human3.6M license |
| UBody | CVPR 2023 (OSX) | 예 | 아니오 | — | SMPL-X 기반 annotation | README에 규모 없음 | 상반신 위주 영상, 2D whole-body keypoint | 신청 form, license 미기재 |
| AnyHand `[si2026anyhand]` | arXiv 2026 | 예 (합성) | **예** (합성) | 예 | 예 (pose + shape) | single-hand 2.5M + hand-object 4.1M (abstract) | mask, bbox, intrinsics / extrinsics | 논문은 CC BY-NC-ND 4.0, dataset 조건 미확인 |
| HO-Cap, HOGraspNet, OakInk2, TACO, GigaHands, EgoDex | 2024–2025 | — | HO-Cap / HOGraspNet은 RGB-D 촬영 | — | — | HO-Cap 699K frame / 64 object, HOGraspNet 1.5M / 30 object / 99명, OakInk2 993K / 75 object, TACO 363K / 196 object, GigaHands 3.7M / 417 object, EgoDex 90M | SHOW3D 논문(arXiv:2603.28760)의 비교표를 검색 결과로만 확인 | 미확인 |

**우리 용도의 시사점.**

- 실측 RGB-D + MANO label이 있는 주력 dataset은 DexYCB와 HO-3D다. 둘 다 hand-object grasp이고 3인칭 tabletop 시점이라 우리 setup과 가장 가깝다. 자체 평가용 reference로 쓰기 좋다 (비상업 조건).
- 양손 조립 작업은 H2O (RGB-D), AssemblyHands, ARCTIC이 가깝지만 egocentric 비중이 높다.
- wrist orientation 오차를 직접 평가한 표준 benchmark는 찾지 못했다. MANO GT가 있는 dataset(DexYCB, HO-3D, FreiHAND)에서 global orientation GT를 꺼내 직접 geodesic 오차를 계산하면 된다.

---

## 9. 권고: MediaPipe baseline과 비교할 후보 pipeline (최대 3개)

### 9.1 평가 관점

1. **wrist orientation 정확도.** 6-DoF 팔의 end-effector 자세로 직접 들어간다. 정밀 조립에서 가장 민감하다.
2. **latency.** camera → pose 출력까지. 선행 teleop의 검출 단계는 26–35 ms (AnyTeleop, RTX 3090 / 2070), Fast SAM 3D Body teleop은 65 ms (RTX 5090)다.
3. **stability.** frame 간 jitter. single-frame 모델은 temporal filter가 전제다.
4. **reproducibility.** 코드·weight 공개, 설치 가능성, 유지보수 상태.
5. **license.** 학술 연구라면 NC도 가능하지만, 후속 공개·기술이전 계획이 있으면 제약이 된다.

### 9.2 후보

**Pipeline A — whole-body 2D + depth (가벼운 대안): RTMW (rtmlib, ONNX) → depth lifting**

- 구성: RTMDet / YOLOX person detector + RTMW-l (133 keypoint) → 어깨·팔꿈치·손목과 손 21점 × 2를 6.2(a) 절차로 lifting → wrist / index MCP / pinky MCP 3D 점으로 palm frame 계산.
- 근거:
  - 공개 weight 기준 COCO-WholeBody 70.1 AP (384×288)로 조사한 실시간 계열 중 가장 높다. 같은 표에서 DWPose-l 66.5, RTMPose-l 64.8.
  - 모델 하나로 팔과 손을 모두 얻어 body-hand 연결(어느 손이 어느 팔인지)이 자동으로 일관된다. MediaPipe Pose + Hands를 따로 돌릴 때 생기는 좌우 손 association 문제가 없다.
  - rtmlib는 torch / mmcv 없이 동작해 RTX 5090 설치 위험이 가장 낮다. 코드 Apache-2.0.
  - 계열 모델의 pose 단계가 GTX 1660 Ti에서 수 ms (RTMPose-l whole-body 7.68 ms, TensorRT FP16)로 보고되어 latency 여유가 크다. RTMW 자체의 수치는 없으므로 직접 측정해야 한다.
- 약점: wrist orientation을 depth로 올린 3개 점에서 계산하므로 depth noise에 직접 노출된다. 손이 작게 찍히면 손 keypoint 정밀도가 떨어진다. 가려진 keypoint의 depth가 틀린다.
- baseline 대비 가설: body-hand 일관성과 GPU 활용에서 MediaPipe보다 낫고, orientation은 비슷하거나 약간 나을 것이다.

**Pipeline B — body 2D + 전용 hand reconstructor (정확도 주력): RTMW 또는 RTMPose (팔) + WiLoR (손) → depth 정렬**

- 구성: A의 body keypoint로 팔 3D를 얻고, 손은 WiLoR가 MANO global orientation + mesh를 출력 → 6.2(b)의 depth 정렬(translation 위주)로 metric화 → thumb–index 거리는 MANO local 좌표에서 계산. WiLoR의 YOLO hand detector 대신 A의 wrist keypoint로 hand crop을 만들면 detector 하나를 줄일 수 있다 (Fast SAM 3D Body가 쓴 방식과 같은 발상).
- 근거:
  - **wrist orientation을 network가 직접 회귀한다.** 3점 평면 fit보다 depth noise에 덜 민감하다. Vuong et al.과 Phantom이 같은 구조(학습 기반 orientation + depth 기반 position)를 택했다.
  - WiLoR는 FreiHAND PA-MPJPE 5.5 mm, HO3D-v2 7.5 mm로 HaMeR(6.0, 7.7)보다 낮고, 같은 논문의 HO3D temporal 표에서 jitter가 5.92 대 20.43으로 훨씬 안정적이다.
  - MANO mesh가 있으면 가려진 손가락도 kinematic prior로 채워지고, depth ICP 정렬 대상이 생긴다.
- 약점: weight가 CC BY-NC-ND 4.0, MANO가 비상업. reconstruction 모델의 runtime이 논문에 없다 (ViT-L 계열, 직접 측정 필요). `ultralytics==8.1.34` pin과 WiLoR-mini의 `torch<=2.5` 상한을 풀어야 한다. 양손 contact를 명시적으로 다루지 않는다.
- 대체 구성: license 때문에 WiLoR가 곤란하면 HaMeR (코드 MIT, weight license 미기재)로 바꾼다. 단 ViT-H라 더 무겁고 jitter가 크며 `mmcv==1.3.9` 의존성이 있다. 속도가 부족하면 SimpleHand (70 FPS, RTX 2080 Ti, MIT)나 Fast-HaMeR를 손 모델 자리에 넣어 본다.
- baseline 대비 가설: wrist orientation 정확도와 안정성에서 가장 큰 개선이 기대된다. 이 pipeline이 주 후보다.

**Pipeline C — 단일 통합 모델 (탐색적): Fast SAM 3D Body (+ depth로 translation 보정)**

- 구성: YOLO11-Pose + SAM 3D Body (TensorRT FP16)로 body + hand를 MHR parameter로 한 번에 복원 → 팔 관절 회전과 hand decoder 출력을 사용 → depth로 root translation / scale 보정.
- 근거:
  - **우리와 같은 RTX 5090에서 단일 RGB teleop 65 ms end-to-end가 보고된 유일한 사례**다 (Unitree G1).
  - 팔 전체가 하나의 kinematic model로 묶여 어깨–팔꿈치–손목의 bone length와 관절 회전이 일관된다. hand decoder의 FreiHAND PA-MPJPE는 5.67 mm (Fast).
  - 코드 MIT, weight는 SAM License로 MANO / SMPL-X의 NC 조건을 피한다 (상업 조건은 원문 확인 필요).
- 약점: 65 ms는 A / B보다 느릴 가능성이 높다. 공개된 teleop 경로는 hand joint를 0으로 두므로 wrist orientation·손가락 출력을 직접 꺼내야 하고 그 품질이 검증되지 않았다. arXiv-only이고 2026년 3월 공개라 재현 보고가 적다. checkpoint access 신청 필요, 가이드 환경은 Python 3.11.
- 위치: A / B가 팔꿈치 occlusion이나 body-hand 일관성에서 한계를 보일 때의 대안으로 benchmark한다.

### 9.3 Benchmark 설계 제안

- **Ground truth.** PiPER 팔 끝에 강체 손 모형 또는 operator 손등에 ArUco / AprilTag cube를 붙여 wrist 6D pose reference를 얻는다 (marker는 평가 때만 사용). 가능하면 mocap.
- **측정 항목.** (i) wrist orientation geodesic 오차 (deg): 정지 / 저속 / 고속, 손바닥이 카메라를 향할 때와 옆을 향할 때를 분리. (ii) wrist 위치 오차 (mm). (iii) thumb–index 거리 오차 (mm): caliper block을 쥐고 측정. (iv) 정지 자세 jitter (위치 mm RMS, 회전 deg RMS). (v) end-to-end latency (ms): camera timestamp 기준, p50 / p95. (vi) tracking 손실률: 물체를 쥔 상태, 두 손이 겹친 상태.
- **공정성.** 네 pipeline 모두 같은 depth lifting·filter 코드를 쓰고, filter를 끈 raw 결과와 켠 결과를 모두 기록한다.
- **공개 dataset 사전 점검.** DexYCB / HO-3D에서 MANO global orientation GT 대비 오차를 offline으로 먼저 계산하면 hardware 없이 B와 C의 손 모델을 걸러낼 수 있다.

### 9.4 제외 대상과 이유

| 제외 | 이유 |
|---|---|
| SMPLer-X, OSX | Python 3.8 / torch 1.11–1.12 / mmcv-full 1.7.1 고정으로 RTX 5090에서 설치 불가에 가깝다. SMPLer-X는 V100에서 17–36 FPS, S-Lab NC license. |
| SMPLest-X | README에 속도·정확도·환경 정보가 없고 weight 8.2 GB의 ViT-H. 실시간 근거 없음. |
| Multi-HMR | 다인용 single-shot이라 1인 teleop에 이점이 없다. V100에서 29–126 ms. license 미확인. |
| TokenHMR, WHAM, GVHMR | 손 pose가 없는 body-only 모델, video·world-grounding 지향. torch pin 충돌 (TokenHMR). |
| NLF | 속도·손 지원 정보가 없고 weight가 NC. |
| Sapiens, Sapiens2 | 1024 입력의 0.3B–5B 모델로 실시간 부적합. CC BY-NC (Sapiens), Python ≥ 3.12 (Sapiens2). |
| ViTPose / ViTPose++ 단독 | 같은 benchmark에서 RTMW-l(384)이 더 높은 whole-body AP를 더 가벼운 구조로 낸다. 원본 repo는 설치 불가. |
| DWPose | RTMW가 같은 계열 후속이고 같은 표에서 AP가 더 높다. |
| RTMO | body 17점만 출력, 다인 장면용 장점은 불필요. |
| CIGPose | 속도 미보고, torch 2.0.1+cu118 고정, ONNX 없음, arXiv-only. |
| HandOS | RTX 3090에서 detector 0.5 s로 실시간 아님. 코드 공개 미확인. MANO θ를 직접 내지 않는다. |
| Hamba | runtime 미보고, 코드 공개 미확인, 논문이 palm orientation 오류를 실패 사례로 든다. |
| GeoHand, AnyHandNet-D, HandFusion, PDFNet | 코드 / weight 미확인 또는 재현 사례 부족. 추적 대상. |
| InterWild, 4DHands, HaWoR | 양손·world-space 복원이지만 실시간성 미확인, offline 지향. B가 양손 근접에서 실패할 때 재검토. |
| EgoHand | egocentric domain. 단 9 ms latency와 자유로운 license 때문에 3인칭 시점 성능을 따로 확인할 가치가 있다. |
| InstantHMR | 2026-11 공개, 손 출력 미확인, 재현 사례 없음. |
| RGB-only wrist 위치 추정 (FrankMocap식 scale) | Vuong et al.과 AnyTeleop 모두 depth보다 오차가 크다고 보고. RGB-D가 있으므로 불필요. |

---

## 10. 확인하지 못한 항목

1. **WiLoR CVPR 2025 게재.** arXiv comment와 GitHub README에서는 확인했으나 CVF open access 페이지가 403이라 proceedings 페이지 번호는 확인하지 못했다.
2. **RTMO의 venue.** README에는 arXiv만 표기. CVPR 2024 게재 여부 미확인.
3. **MediaPipe 정확도.** Hand / Pose model card의 정확도 수치를 열지 못했다. Pose Landmarker latency도 문서 페이지에 없었다.
4. **MediaPipe legacy `mp.solutions` API의 존속 여부**와 Linux Python GPU delegate의 2025–2026 상태.
5. **WiLoR / HaMeR reconstruction runtime.** 논문·README에 없음. RTX 5090 실측 필요.
6. **RTMW / RTMW3D 속도와 RTMW3D 출력 좌표 정의, H3WB MPJPE 단위.**
7. **HaMeR 코드의 global orientation 출력 key 이름과 weight license.**
8. **Multi-HMR license** (LICENSE 파일 404), **SMPLest-X license**, **GVHMR license / 속도**, **SAM License의 상업 사용 조항**.
9. **mmcv prebuilt wheel의 최신 torch / CUDA 12.8 지원 여부**, **Python 3.10에서 RTX 5090과 동작하는 onnxruntime-gpu 버전**, **cp310 wheel이 있는 마지막 torch 버전** (2.12.0까지만 확인).
10. **Hamba, HandOS, AnyHand, GeoHand의 코드 / weight 공개 여부.**
11. **H2ONet (CVPR 2023), HandFusion (IEEE 2026)**: 제목과 검색 요약만 확인.
12. **GeoHand의 FreiHAND 수치, DexMan / arXiv:2602.09013 / arXiv:2610.29716의 depth 정렬 방식**: 검색 결과 요약만 확인, 원문 미열람.
13. **Human3.6M 세부 사항**: 공식 사이트가 열리지 않아 검색 결과 요약으로만 확인.
14. **H2O, ARCTIC, HOT3D, AssemblyHands의 venue**, ARCTIC의 실측 depth 제공 여부와 dataset license, HO-Cap / HOGraspNet / OakInk2 / TACO / GigaHands / EgoDex의 label 구성과 license.
15. **AnyTeleop의 venue**: arXiv 페이지에는 venue가 없고 그림 파일명과 검색 결과(roboticsproceedings.org rss19)로 RSS 2023으로 추정.
16. **Fast SAM 3D Body의 speedup 수치** (10.25배 대 10.9배)와 detector 표기(YOLO11n 대 YOLO11m)는 논문 내부에서 불일치.
17. 모든 논문 표 수치는 자동 요약을 거쳐 읽었으므로 원문 PDF와의 대조가 남아 있다.
