# 사람 영상 → 로봇 궤적: 후보 방법 사실 검증 (2026-10-28 확인)

대상 환경: Windows 11, RTX 3090 24GB, Python 3.12, conda 없음, git 없음, WSL2 사용 불가 → 양팔 AgileX Piper(6-DoF) 2대, MuJoCo
원칙: 1차 출처(README, LICENSE, 설치 문서)만 사용했다. 확인하지 못한 항목은 "미확인", 문서에 언급이 없는 항목은 "명시 없음"으로 적었다. EgoInfinity는 이미 검증되어 제외했다.

## 1. 요약 표

| 방법 | 공식 코드 | 입력 → 출력 | 사전학습 가중치 | Windows | GPU | 양손 | 라이선스 |
|---|---|---|---|---|---|---|---|
| HaMeR | github.com/geopavlakos/hamer | 이미지 폴더(RGB) → 3D MANO 손 메시 | gdown(Google Drive) 또는 UT 서버 tar.gz. MANO_RIGHT.pkl은 **MANO 사이트 회원가입 필요** | 명시 없음. detectron2·ViTPose 의존, `bash fetch_demo_data.sh`, Docker 대안 | 최소 사양 명시 없음(CUDA 11.7 휠 기준) | 지원(ViTPose 손 키포인트로 좌/우 박스 생성, 왼손은 좌우 반전 처리) | 코드 MIT. MANO는 별도 라이선스 |
| WiLoR | github.com/rolpotamias/WiLoR | 이미지 폴더(RGB) → 3D MANO 손(+ YOLO 손 검출) | HF Space에서 `wget`으로 받음(detector.pt, wilor_final.ckpt, 게이트 없음). MANO는 **회원가입 필요** | 명시 없음. conda 기준 설치, PyTorch 2.0.0 + CUDA 11.7에서 테스트 | 명시 없음. `--fast`(FP16) 옵션 있음 | 지원(YOLO 클래스 = is_right, 왼손 반전) | **CC BY-NC-ND 4.0**(license.txt). Ultralytics·MANO는 별도 라이선스 |
| MediaPipe Hand Landmarker | developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker | 이미지/비디오/스트림(RGB) → 손당 21개 2D 랜드마크 + world 랜드마크 + 좌/우 판별. MANO 출력 없음 | `.task` 파일 직접 다운로드(게이트 없음) | **PyPI에 win_amd64 휠 있음**(mediapipe 1.2.0, py3-none 태그, Python 3.9–3.14 분류자) | CPU로 동작. Windows GPU delegate는 미확인 | `num_hands` 설정(기본값 1, 2로 지정) | Apache 2.0(PyPI). 모델 카드 라이선스는 미확인 |
| FoundationPose | github.com/NVlabs/FoundationPose | RGB-D + CAD 모델(model-based) 또는 참조 이미지(model-free) → 물체 6D pose 추정 및 추적 | Google Drive 폴더(refiner, scorer) | **공식 미지원**(README는 커뮤니티 이슈 링크만 제공). Docker와 bash 빌드 스크립트, PyTorch3D·nvdiffrast 소스 컴파일(nvcc) 필요 | 최소 사양 명시 없음(4090 계열은 별도 이미지 안내) | 해당 없음(물체용) | **NVIDIA Source Code License, 비상업(연구·평가) 한정** |
| SAM2 | github.com/facebookresearch/sam2 | 이미지/비디오 + 점·박스 프롬프트 → 마스크(비디오 전파) | 직접 링크 4종(tiny/small/base+/large). `download_ckpts.sh`도 제공 | **Windows는 "WSL + Ubuntu 강력 권장"**. CUDA 확장 빌드가 실패해도 사용 가능(후처리 일부만 제한) | "GPU machine" 전제. 벤치마크는 A100 | 해당 없음(다중 객체 가능) | 코드·체크포인트 Apache 2.0(cc_torch는 별도 라이선스) |
| MoGe-2 | github.com/microsoft/MoGe | 단일 RGB → metric point map, depth, intrinsics, mask, normal | HF `Ruicheng/moge-2-vitl(-normal)`, vitb, vits. 게이트 표시 없음 | 명시 없음(macOS 미지원은 MoGe-3 관련 언급). `pip install git+...` 설치 | 기본 cuda. 3090에서 약 60ms 언급(MoGe 일반 수치) | 해당 없음 | 코드 MIT(DINOv2 부분 Apache 2.0). HF 모델 카드 MIT |
| EgoMimic | github.com/SimarKareer/EgoMimic | Project Aria 안경 데이터 + 로봇 데이터(HDF5) → 정책(사람/로봇 포즈 예측, 로봇 관절 행동) | 사전학습 정책 없음. 샘플 데이터셋만 HF(gatech/EgoMimic)에 공개 | 명시 없음(conda, 쉘 명령, projectaria-tools 사용) | 명시 없음 | 로봇은 "low-cost bimanual manipulator" | MIT |
| DemoBot (모호) | **공개 코드 확인 못함**. 프로젝트 페이지 demobot-seed.github.io, arXiv 2601.01651 | 단일 RGB-D 사람 영상(키프레임 수동 분할) → 손·물체 포즈 → 로봇 궤적 + residual RL | 미확인 | 미확인 | 미확인 | 양손 조립(시뮬레이션 IsaacLab, 실기 실험은 단일 팔) | 페이지만 CC BY-SA 4.0. 코드 라이선스 미확인 |
| DexMachina | github.com/MandiZhao/dexmachina | ARCTIC 데모(손+물체) → 양손 dexterous hand RL 정책(Genesis 시뮬레이터) | 정책 가중치 언급 없음. 손·ARCTIC 에셋 공개 | 명시 없음(conda, Genesis와 rl_games 포크) | 명시 없음 | 양손 | MIT |
| Vi-RoIL (모호) | **공개 코드 확인 못함**. ACM DOI 10.1145/3788731.3788736(EILM '25) | 단안 사람 영상 + 손목 ArUco 큐브 → 물체 좌표계 손목 궤적 + 키프레임 손 포즈 → BC 정책(시뮬레이션) | 미확인 | 미확인 | 미확인 | 양손(제목 기준) | 미확인 |

## 2. 방법별 메모 (출처 URL 포함)

**HaMeR**: https://github.com/geopavlakos/hamer (README, demo.py, fetch_demo_data.sh)
- 데모 파이프라인: detectron2 사람 검출 → ViTPose 손 키포인트 → 손 박스 → HaMeR. Python 3.10, cu117 기준. `pip install -v -e third-party/ViTPose`.
- Windows에서는 detectron2 빌드가 가장 큰 장애물이다. 공식 Windows 지원 언급은 없다. 렌더러 백엔드(EGL/OSMesa)는 demo.py에서 확인되지 않아 미확인.
- Piper 활용: MANO 손목 6D 포즈와 손가락 간격만 추출해 Piper 그리퍼 개폐로 축약하고, 카메라→로봇 좌표 변환을 추가하면 된다.

**WiLoR**: https://github.com/rolpotamias/WiLoR , https://raw.githubusercontent.com/rolpotamias/WiLoR/main/license.txt
- YOLO 기반 손 검출기가 내장되어 detectron2가 필요 없다. 데모용 간이 패키지 `WiLoR-mini`(warmshao)는 README에서 "demo use only"로 안내한다.
- 라이선스 CC BY-NC-ND 4.0: 비상업 한정이며 수정본 배포는 금지된다(내부 연구 사용은 가능).
- Piper 활용: HaMeR와 같다(MANO → 손목 포즈 + 그립 폭). 렌더러 백엔드는 미확인.

**MediaPipe Hand Landmarker**: https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker , https://pypi.org/project/mediapipe/
- VIDEO 모드는 이전 프레임의 박스를 이용해 추적하고, 추적에 실패할 때만 손바닥 검출을 다시 실행한다. world 랜드마크의 단위는 페이지에 명시되어 있지 않다.
- MANO가 아니며 메트릭 깊이가 없다. 3D 위치를 얻으려면 MoGe-2 깊이와 결합해야 한다.
- Piper 활용: 2D 랜드마크 + MoGe-2 depth로 손목 3D를 복원하고, 엄지-검지 거리로 그리퍼 값을 정하면 된다.

**FoundationPose**: https://github.com/NVlabs/FoundationPose , https://raw.githubusercontent.com/NVlabs/FoundationPose/main/LICENSE
- RGB-D 입력이 전제다(README는 이를 명시하지 않지만 데모 데이터와 코드가 depth를 사용). RGB 영상만 있으면 MoGe-2 depth로 대체해야 하며, 이 경우 정확도는 미확인.
- 라이선스 3.3절은 비상업 사용만 허용한다. diffusion 증강 가중치는 공개되지 않았다.
- Piper 활용: IKEA 부품 CAD(메시)를 준비해 물체 궤적을 얻고, 물체 중심(object-centric) 목표로 사용한다. Windows 네이티브 구동은 어렵다.

**SAM2**: https://github.com/facebookresearch/sam2
- Python 3.10 이상, torch 2.5.1 이상. Windows에서는 WSL을 강력히 권장한다. CUDA 확장 빌드에 실패해도 경고만 나고 동작하므로 Windows pip 설치는 시도해 볼 만하다(공식 보장은 없음).
- Piper 활용: 손·부품 마스크로 FoundationPose나 깊이 기반 물체 추적의 입력을 만든다.

**MoGe-2**: https://github.com/microsoft/MoGe , https://huggingface.co/Ruicheng/moge-2-vitl-normal
- 순수 PyTorch이고 pip 설치다. 커스텀 CUDA op 언급이 없어 Windows 네이티브 가능성이 높다. 다만 공식 명시는 없으므로 실측이 필요하다.
- Piper 활용: metric depth와 intrinsics로 손·물체의 3D 위치를 메트릭 단위로 복원한다.

**EgoMimic**: https://github.com/SimarKareer/EgoMimic , https://egomimic.github.io/
- 일반 RGB 영상이 아니라 Aria 안경과 그 툴체인(projectaria-tools) 데이터가 전제다. 정책 학습 프레임워크(robomimic 기반)라 영상→궤적 변환기로 쓰기는 어렵다.
- Piper 활용: 데이터 형식(HDF5)과 human/robot co-training 구조만 참고할 수 있다.

**DemoBot**: https://demobot-seed.github.io/ , https://arxiv.org/abs/2601.01651
- 이름이 모호하다. 여기서는 ByteDance Seed / Xu et al.의 "단일 RGB-D 영상 → 양팔 다지 로봇" 논문을 찾았다. 같은 이름의 다른 연구가 있을 수 있다.
- 사용한 손·물체 추정기 이름은 페이지에 없다. 코드 링크도 없다.
- Piper 활용: "데모 궤적 + residual RL(a = a_demo + Δa)" 구조를 MuJoCo에서 직접 구현해 참고할 수 있다.

**DexMachina**: https://github.com/MandiZhao/dexmachina , https://arxiv.org/abs/2505.24853
- Genesis 포크 기반 RL이며 다지 손(dexterous hand) 대상이다. 새 데모 처리 방법은 README에 TODO로 남아 있다.
- Piper 활용: 대상이 평행 그리퍼와 MuJoCo라서 직접 쓰기 어렵다. 가상 물체 제어기 curriculum 아이디어만 참고할 수 있다.

**Vi-RoIL**: https://dl.acm.org/doi/10.1145/3788731.3788736 (WebFetch 403. 검색 결과 요약으로만 확인)
- 이름이 모호하다. 웹 검색에서는 같은 이름의 다른 작업이 나오지 않았다. 찾은 것은 ACM EILM '25 논문 한 편이다. 저자, 사용한 손 추정기, 코드는 미확인이다.
- 손목 ArUco 큐브를 전제로 하므로 마커가 없는 기존 IKEA 영상에는 적용할 수 없다.

## 3. 권고

**(a) Windows 네이티브 베이스라인: MediaPipe Hand Landmarker + MoGe-2**
- PyPI에 win_amd64 휠이 있어 pip 하나로 설치된다(conda·git·WSL 불필요). Apache 2.0이며 모델은 게이트 없이 직접 받는다. `num_hands=2`로 양손과 좌우 판별을 지원한다.
- 메트릭 3D는 MoGe-2(pip, MIT, HF 비게이트, 커스텀 CUDA op 언급 없음)의 depth로 보완한다. Piper는 6-DoF + 평행 그리퍼라 손가락 관절 정밀도보다 손목 포즈와 그립 개폐가 중요하므로, 이 조합으로 1차 파이프라인을 만들 수 있다.

**(b) 정확도 우선 주력: WiLoR (대안 HaMeR)**
- WiLoR는 YOLO 검출기를 내장해 detectron2가 필요 없다. 가중치는 HF에서 게이트 없이 받는다. 양손을 지원하며 MANO 3D를 출력한다. 따라서 HaMeR(detectron2 + ViTPose 빌드 필요)보다 Windows에서 설치 장벽이 낮다고 판단된다(공식 Windows 지원은 두 저장소 모두 명시 없음).
- 제약 1: MANO 모델은 회원가입 후 수동으로 다운로드해야 한다.
- 제약 2: WiLoR 라이선스는 CC BY-NC-ND 4.0이다. 상업적 활용이나 수정본 배포가 필요하면 HaMeR(MIT 코드)를 선택한다.
- 물체 6D 추적(FoundationPose)은 Windows 네이티브가 공식 미지원이고 비상업 라이선스이므로, WSL/가상화를 켤 수 있을 때로 미룬다. 그 전까지는 SAM2 마스크와 MoGe-2 깊이로 대체한다.
