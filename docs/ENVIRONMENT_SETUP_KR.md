# 환경 설정 (ENVIRONMENT_SETUP_KR)

- 작성일: 2026-11-26. 아래 명령은 이 PC (Ubuntu 22.04, RTX 5090, driver 595.99.02, Python 3.10) 에서 실제로 실행한 것이다.
- 시스템 Python 과 드라이버는 건드리지 않는다. 가상환경은 모두 홈 폴더 아래에 만들고 `uv` 로 관리한다.
- 모델마다 필요한 라이브러리 버전이 달라 환경을 셋으로 나눴다.

| 환경 | 용도 | 주요 패키지 | 크기 |
|---|---|---|---|
| `~/teleop_env` | 교시 프로그램, 테스트, 녹화/재생 | mediapipe 0.10.14, numpy 1.26.4, opencv 4.11, pyrealsense2 2.59, piper_sdk 0.6.2, mujoco 3.17 | — |
| `~/teleop_env_rtm` | RTMW (후보 A, B 의 팔 추정) | onnxruntime-gpu 1.23.2, rtmlib 0.0.16, CUDA 12.9 / cuDNN 9 (pip) | 3.7 GB |
| `~/teleop_env_wilor` | WiLoR (후보 B 의 손 추정) | torch 2.11.0+cu128, wilor-mini 1.1, ultralytics, smplx 0.1.28 | 9.6 GB |

## 1. 시스템 패키지 (sudo, 사용자가 직접)

```bash
sudo apt update && sudo apt install -y git gh build-essential cmake python3-dev can-utils v4l-utils
```

## 2. 교시 환경

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
~/.local/bin/uv venv --python 3.10 ~/teleop_env
~/.local/bin/uv pip install --python ~/teleop_env/bin/python mediapipe==0.10.14 "numpy<2" opencv-python pyrealsense2 piper_sdk python-can scipy matplotlib pytest pymupdf mujoco
```

확인: `~/teleop_env/bin/python -m pytest -q tests`

## 3. RTMW 환경

```bash
~/.local/bin/uv venv --python 3.10 ~/teleop_env_rtm
~/.local/bin/uv pip install --python ~/teleop_env_rtm/bin/python "onnxruntime-gpu[cuda,cudnn]" rtmlib opencv-python numpy
~/.local/bin/uv pip uninstall --python ~/teleop_env_rtm/bin/python onnxruntime onnxruntime-gpu
~/.local/bin/uv pip install --python ~/teleop_env_rtm/bin/python "onnxruntime-gpu[cuda,cudnn]"
```

- rtmlib 가 CPU 용 `onnxruntime` 을 같이 끌어와 GPU 용과 겹친다. 그래서 둘 다 지우고 GPU 용만 다시 설치한다.
- CUDA 와 cuDNN 은 pip 패키지로 들어오므로 시스템에 CUDA 를 설치하지 않는다. 코드에서 `onnxruntime.preload_dlls()` 를 먼저 불러야 한다.
- 모델 (ONNX) 은 처음 실행할 때 OpenMMLab 서버에서 받는다.

확인: `~/teleop_env_rtm/bin/python benchmarks/bench_rtmw.py` 의 `providers` 에 `CUDAExecutionProvider` 가 있어야 한다.

## 4. WiLoR 환경

```bash
~/.local/bin/uv venv --python 3.10 ~/teleop_env_wilor
~/.local/bin/uv pip install --python ~/teleop_env_wilor/bin/python torch torchvision --index-url https://download.pytorch.org/whl/cu128
~/.local/bin/uv pip install --python ~/teleop_env_wilor/bin/python "numpy<2" smplx==0.1.28 timm einops ultralytics opencv-python huggingface_hub scikit-image roma setuptools pip dill
~/.local/bin/uv pip install --python ~/teleop_env_wilor/bin/python --no-deps "git+https://github.com/warmshao/WiLoR-mini"
~/.local/bin/uv pip install --python ~/teleop_env_wilor/bin/python --no-deps --no-build-isolation "git+https://github.com/mattloper/chumpy"
```

- WiLoR-mini 는 `torch<=2.5` 와 `ultralytics==8.1.34` 를 요구하지만 RTX 5090 은 그 버전의 torch 로 동작하지 않는다. 그래서 `--no-deps` 로 설치하고 의존 패키지를 직접 넣었다. torch 2.11 과 ultralytics 8.4 에서 추론이 도는 것은 확인했고, 출력이 원래 버전과 같은지는 확인하지 않았다.
- `chumpy` 는 MANO 모델 파일을 여는 데, `dill` 은 손 검출기 가중치를 여는 데 필요하다.
- 가중치 (WiLoR, 손 검출기, MANO) 는 처음 실행할 때 HuggingFace 에서 받는다.
- **라이선스**: WiLoR 가중치는 CC BY-NC-ND 4.0, MANO 는 비상업 연구용이다. 연구 비교에는 쓸 수 있지만 상업적 사용과 재배포는 안 된다.
- 이 가중치 파일들은 pickle 형식이라 여는 과정에서 파일 안의 코드가 실행될 수 있다. 널리 쓰이는 배포본을 그대로 받았고 내용을 따로 검사하지는 않았다.

확인: `~/teleop_env_wilor/bin/python benchmarks/bench_wilor.py`

## 5. 추론 속도 (이 PC, 848x480, 무작위 영상)

속도만 잰 것이다. 영상에 사람이 없으므로 정확도는 알 수 없다. 원본은 `results/perception_speed/`.

| 모델 | 단계 | 중앙값 (ms) |
|---|---|---|
| RTMW `performance` (입력 384x288) | 사람 검출 YOLOX-m | 8.3 |
| | 자세 133 점, 1 명 | 5.1 |
| RTMW `balanced` (256x192) | 검출 / 자세 | 8.4 / 3.9 |
| RTMW `lightweight` (256x192) | 검출 / 자세 | 4.0 / 3.3 |
| WiLoR float16 | 손 검출 | 3.4 |
| | 복원, 손 1 개 / 2 개 | 15.8 / 17.0 |
| WiLoR float32 | 복원, 손 1 개 / 2 개 | 22.5 / 30.0 |

- 후보 B (RTMW 팔 + WiLoR 손 2 개, float16) 를 차례로 돌리면 약 34 ms 다. 카메라 주기 33 ms 와 비슷해 여유가 거의 없으므로, 실제로 쓰려면 두 모델을 별도 프로세스로 나누거나 사람 검출을 매 프레임 하지 않는 식의 조정이 필요하다.
- MediaPipe (Baseline, CPU) 의 시간은 녹화 영상으로 `replay_rgbd.py` 가 잰다. 아직 값이 없다.
