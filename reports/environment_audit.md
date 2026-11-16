# 실행 환경 조사 (2026-10-28, 실제 명령으로 확인)

| 항목 | 결과 | 확인 방법 |
|---|---|---|
| OS | Windows 11 Pro 10.0.26300 (build 26300) | `Get-CimInstance Win32_OperatingSystem` |
| CPU / RAM | AMD Ryzen 9 **5900X** 12-core / 63.9 GB (이전 STATUS 의 "5950X" 표기는 오류였음 — 정정) | `Win32_Processor`, `Win32_ComputerSystem` |
| GPU / 드라이버 | NVIDIA GeForce RTX 3090 24 GB, 드라이버 610.74 | `nvidia-smi` |
| Python | 3.12.10 (시스템), 프로젝트 venv `casil/.venv` | `python --version` |
| PyTorch / CUDA | torch 2.11.0+cu128, `cuda.is_available()=True`, CUDA 12.8, RTX 3090 인식 | venv python |
| MuJoCo | 3.17.0 (venv) | `mujoco.__version__` |
| NumPy | 2.5.4 | |
| Conda | **없음** | `Get-Command conda` |
| Git / gh | **없음** → 저장소 아님, 커밋·푸시 불가 (코드 상태는 `code_fingerprint` 로 식별) | `Get-Command git` |
| 디스크 | C: 여유 258.7 GB | `Get-PSDrive` |
| WSL2 | Ubuntu-22.04 (WSL 2) 등록돼 있으나 **시작 불가**: `HCS_E_HYPERV_NOT_INSTALLED` — 가상 머신 플랫폼/BIOS 가상화가 꺼져 있음 | `wsl -l -v`, `wsl -d Ubuntu-22.04 -- ...` |
| H200 서버 | 접속 정보·권한 확인 안 됨 (이 PC 에서 접근 경로 없음) | — |

## 이번 작업에서 추가 설치 (casil/.venv, 기존 패키지 버전 변경 없음 — `pip --dry-run` 으로 사전 확인)
`pytorch-kinematics 0.9.1`, `roma 1.8.0`, `trimesh 5.2.0`, `opencv-python-headless 5.0.0.93`, `lxml 6.1.3`, `arm_pytorch_utilities 0.5.0`, `pytorch_seed 0.2.0`
→ `requirements.lock.txt` 갱신. EgoInfinity 공식 고정 버전(MuJoCo 3.6.0, torch 2.4.1, numpy 2.2.6)과 다름 — 결과 차이 가능성 기록.

## 실행 경로 결론
- **Windows 네이티브 (현재 유일하게 가능)**: MuJoCo, PyTorch(CUDA), EgoInfinity `retarget/` 추론, 우리 Piper 양팔 환경
- **WSL2**: 사용자가 Windows 기능 "가상 머신 플랫폼"과 BIOS 의 SVM(AMD 가상화)을 켜야 함 — 시스템 설정 변경이라 사용자 조치 필요
- **H200**: 접속 방법 제공 시 검토
