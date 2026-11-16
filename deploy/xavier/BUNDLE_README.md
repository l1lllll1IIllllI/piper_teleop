# Xavier 오프라인 묶음 — 설치와 현장 확인 순서 (exp006 D, 2026-11-03)

대상: Jetson AGX Xavier, L4T R35.3.1 (JetPack 5.1.1), aarch64, Python 3.8.10, PyTorch 없음, 인터넷 없음, SSH 없음.
이 묶음은 **팔을 움직이는 명령을 보내는 코드를 포함하지 않는다.** 상태 읽기·명령 미리보기·dry-run 실행기·통신 시험만 가능하다.
PC 에서 Xavier 실기로 확인한 것은 아직 없다. 아래 순서는 계획이며, 각 단계 결과를 기록해 PC 로 가져와야 한다.

## 0. 옮기기 (USB)
1. PC 에서 이 폴더 전체를 USB 에 복사한다. 경로는 `xavier_bundle_<날짜>` 이다.
2. Xavier 의 홈 아래, 예를 들어 `~/casil_bundle` 에 복사한다.

## 1. 설치 (팔·CAN 연결 없이)
```
cd ~/casil_bundle
bash install_xavier.sh
```
- MANIFEST.sha256 로 무결성을 확인한다. 이어 휠을 `pip --user --no-index` 로 오프라인 설치하고, `verify_xavier.py` 를 실행한다.
- 출력 JSON 을 파일로 저장해 PC 로 가져온다: `python3 verify_xavier.py > verify.json`.
- 확인할 항목:
  - numpy·can·piper_sdk 버전
  - numpy 정책 추론 지연 (DDIM 50·20, policy/ 가 있을 때)
  - 가짜 팔 루프백 수락 수
  - CAN 인터페이스와 커널 모듈 목록
- pip 가 없으면(`python3 -m pip` 실패) 오프라인 설치가 불가능하다. 이때는 `python3-pip` .deb 반입이 필요하므로 PC 로 알려 준다.

## 2. CAN 과 팔 상태 읽기 (사람이 옆에서, 팔 전원 켬, 비상정지 손 닿는 곳)
1. CAN 어댑터를 꽂고 `ip -br link` 로 can 인터페이스가 생겼는지 본다.
   - 없으면 `lsmod | grep -i -E "gs_usb|can"` 로 확인한다. Piper 동봉 USB-CAN 이 gs_usb 드라이버를 쓰는지, L4T 커널에 그 모듈이 있는지는 **미확인**이다.
2. 활성화는 piper_sdk README 의 명령을 따른다 (Linux 전용): `piper-can activate can0 1000000`. 시스템 설정 변경이라 사용자가 직접 실행한다.
3. 상태 읽기 (쓰기 명령 없음):
   ```
   python3 code/deploy/tools/state_read.py --backend sdk --can can0 --interface v2 --seconds 10 --hz 100 --out state.jsonl
   ```
   - 펌웨어가 1.8-8 이상이면 `--interface v3` 를 쓴다 (piper_sdk README).
   - 관절 값이 팔 자세와 맞는지 확인한다. 부호·영점이 시뮬 모델(MJCF)과 같은지 손으로 자세를 바꿔 가며 보고, 사진과 함께 기록한다.
   - README 는 관절 피드백이 slave 모드에서 온다고 한다. 값이 안 오면 모드 설정이 필요할 수 있다. 이것은 쓰기 명령이라 이 도구는 하지 않는다.
4. 명령 미리보기 (전송 없음):
   ```
   python3 code/deploy/tools/command_preview.py --traj <에피소드.npz> --backend sdk --steps 50 --out preview.jsonl
   ```
   - 현재 자세에서 첫 목표까지의 거리, 감독 판정, SDK 정수 단위 명령(JointCtrl 0.001°, GripperCtrl 0.001 mm)을 확인한다.

## 3. PC 추론 연결 (로컬 유선 LAN 이 있을 때만 — 현재 미확정)
- 인터넷 연결과 로컬 연결은 별개다. 두 기계를 이더넷 케이블로 직접 잇거나 같은 스위치에 연결한다.
- IP 를 수동으로 정하고 `ping` 으로 확인한다. Xavier 의 네트워크 설정 변경은 사용자가 한다.
- Xavier 에서 실행합니다:
  ```
  python3 code/deploy/tools/robot_runtime.py --backend sdk --port 47100 --seconds 30 --log run.jsonl
  ```
  - 이 실행기는 dry-run 입니다. 팔에 명령을 보내지 않고, 정했을 목표만 기록합니다.
- PC 에서 실행합니다:
  ```
  python deploy/tools/pc_client.py --host <Xavier IP> --policy hold --seconds 20
  ```
  - 하트비트 왕복 시간과 수락·거부 수를 기록한다.
- 방화벽이 47100/TCP 를 막으면 연결되지 않는다.

## 4. LAN 이 없을 때 (USB 오프라인)
- 정책을 Xavier 에서 직접 돌린다. 정책은 numpy 런타임(`code/deploy/piper_runtime/np_policy.py`)과 `policy/*.npz` 를 쓴다.
- 지연은 `np_latency_bench.py` 로 현장에서 잰다.
- PC 측정에서는 DDIM 50 이 numpy 560 ms, PyTorch CPU 237 ms 였다. Xavier 의 ARM CPU 는 더 느릴 가능성이 크지만 측정 전에는 추정하지 않는다.
- 미리 계산한 궤적 재생(`--policy replay:…`, kind = open_loop_replay)은 관측을 보지 않는 열린 고리다. 폐루프 정책 실행과 다르다.

## 5. (선택) Xavier 에 PyTorch 를 넣을 때 — 이 묶음에는 없음
- NVIDIA 공식 안내: https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html
  - JetPack 5.1.x(v511) 예시 휠: `https://developer.download.nvidia.cn/compute/redist/jp/v511/pytorch/torch-2.0.0+nv23.05-cp38-cp38-linux_aarch64.whl`
  - 선행: `sudo apt-get install -y python3-pip libopenblas-dev`. apt 도 오프라인이면 .deb 반입이 필요하다.
  - 주의: 같은 안내가 `numpy==1.26.1` 을 고정한다. numpy 1.26 은 Python 3.9 이상만 지원하므로 Python 3.8 에서는 설치되지 않는다. 이 묶음은 1.24.4 를 쓴다.
  - JetPack 5.1.1 과의 정확한 호환은 릴리스 노트의 호환표로 확인해야 한다 (미확인).
  - 릴리스 노트: https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform-release-notes/pytorch-jetson-rel.html

## 6. 가져올 기록 (PC 로)
`verify.json`, `state.jsonl`, `preview.jsonl`, `run.jsonl`, `np_latency_bench` 결과, 펌웨어 문자열, 관절 부호·영점 확인 사진·메모.
