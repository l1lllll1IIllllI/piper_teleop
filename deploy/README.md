# deploy — 학습·추론과 하드웨어 제어 분리 (exp006 D, 2026-11-03)

**이 폴더의 어떤 코드도 Piper 를 움직이는 명령을 보내지 않는다.** 실제 이동 전송은 사용자가 현장에서 준비 상태와 실행 대상을 확인한 뒤 별도 단계로 구현·진행한다.
하드웨어·Xavier·LAN 에서 실행해 본 것은 없다. 아래 '검증' 은 PC 의 가짜 팔·같은 PC 루프백 결과다.

## 구조
```
PC (학습·추론, torch 또는 numpy)                    Xavier (실행, Python 3.8 + numpy)
  pc_client.Client ── action(chunk) ──TCP──▶  executor.Runtime ─ supervisor.Supervisor ─ backends (FakePiper | PiperSDKReader 읽기 전용)
                   ◀── state(q, grip, effort) ──                       └ 기록 run.jsonl (공통 시간축)
LAN 이 없을 때: Xavier 안에서 np_policy.NpPolicy 로 추론 (PyTorch 불필요) — 같은 실행기·감독을 지남
```
- `piper_runtime/` (Xavier 에 복사): protocol, supervisor, executor, transport, backends, pc_client, np_policy. 표준 라이브러리 + numpy 만.
- `tools/`
  - Xavier 용: state_read(읽기 전용), command_preview(명령 미리보기), robot_runtime(dry-run 실행기), pc_client, np_latency_bench
  - PC 전용: export_policy_npz(torch 필요), build_xavier_bundle
- `xavier/`: 오프라인 설치 스크립트, 점검 스크립트, 현장 순서 (BUNDLE_README.md).

## Xavier 없이 PC 한 대로 (2026-11-03 사용자: Xavier 대신 PC 사용 가능)
- 같은 코드가 PC 에서 그대로 돈다. PC 의 Python 3.12 에서 이미 루프백 시험을 통과했다 (`tests/test_deploy_runtime.py`).
- 같은 PC 에서 두 프로세스로 실행한다. 통신은 127.0.0.1 루프백이라 LAN 문제가 없고, 추론은 PC CPU·GPU 로 한다.
  - `python deploy/tools/robot_runtime.py --backend sdk …`
  - `python deploy/tools/pc_client.py --host 127.0.0.1 …`
- 남는 문제는 CAN 이다.
  - piper_sdk 공식 시험 환경은 Ubuntu 18.04/20.04/22.04 + SocketCAN 이다. `piper-can` 활성화 도구는 Linux 전용이다.
  - 이 PC 는 Windows 11 이다. Windows 에서 piper_sdk 로 CAN 을 여는 것은 공식 확인이 없다 (0.6.2 릴리스 노트에 Windows/macOS 버스 처리 언급만 있음).
  - 선택지 ① Ubuntu PC 또는 이 PC 에 Ubuntu 를 추가 설치한다 (지시: Windows 를 포기하라고 요구하지 않음 — 사용자 판단).
  - 선택지 ② Windows 에서 python-can 의 비SocketCAN 인터페이스를 쓴다. 어댑터 종류에 따라 다르며 현장 시험이 필요하다.
  - 어느 쪽이든 먼저 `state_read.py` (읽기 전용) 로 확인한다.
- 지연: PC CPU 단일 팔 DDIM 30 은 p95 167 ms 다. 같은 PC 루프백 통신은 1 ms 미만이다.

## 메시지 'casil-piper-msg 1' (protocol.py)
TCP 한 줄 JSON. 단위는 rad, m, s 이고, SDK 정수 단위 변환은 로봇 쪽 백엔드만 한다.

| type | 방향 | 필드 |
|---|---|---|
| state | 로봇→PC | seq, t_mono(로봇 단조 시계), q[6], grip, effort[6]·null(SDK 원값, 단위 미확정), mode, backend, flags |
| action | PC→로봇 | seq, ref_state_seq(보고 만든 상태), kind(closed_loop_policy / open_loop_replay), policy_id, dt, q_targets[n][6], grip_targets[n], t_infer_s, pred_wrist_tau[n]·null |
| heartbeat | 양방향 | seq, t_mono, echo_seq, echo_t → 왕복 시간 |
| status | 로봇→PC | mode, last_reject, counters |

시계는 맞추지 않는다. 로봇이 자기 시계로 'ref_state_seq 상태가 얼마나 오래됐는지'를 계산한다.

## 상황별 동작 (supervisor.py — 한계값은 모두 가정 ⚠️)
| 상황 | 동작 |
|---|---|
| 형식 오류, seq 중복·역순 | 그 action 거부 |
| 관측 나이 > 0.25 s, 또는 기록에 없는 상태 | 거부 (오래된 관측). 이전 chunk 가 남아 있으면 계속, 없으면 hold |
| 추론 지연 | chunk 앞 floor(나이/dt) 스텝을 건너뜀 (이미 지난 목표). 남은 스텝이 2 미만이면 거부 |
| 관절 한계(MJCF ∩ SDK, 여유 0.05 rad)·그리퍼 0–0.07 m 밖 목표 | chunk 전체 거부 (잘라 쓰지 않음) |
| 첫 목표가 현재 측정에서 0.15 rad 넘게 멂, 목표 사이 속도 > 2 rad/s | 거부 |
| chunk 소진 | hold (새 목표 없음 = 현재 자세 유지) |
| PC 메시지 0.3 s 없음 | hold |
| PC 메시지 1.0 s 없음 | stopped — 빗장. 사람이 reset 해야 풀림 |

- 'hold' 와 'stopped' 가 실제 팔에서 어떤 명령이 될지는 제어 모드에 달려 있고, 실이동 단계에서 정한다. 위치 유지 명령, 무명령, 비상정지 중 무엇인지는 미정이다.
- 시작 자세가 현재 자세에서 멀면(예: 홈 → 에피소드 시작 1.53 rad) 감독이 거부한다. 현장에서는 시작 자세로 천천히 옮기는 별도 단계가 필요하다.

## 기록 (executor.py, run.jsonl 한 줄/틱)
- 공통 시간축 t_mono 로 다음을 함께 남긴다.
  - 측정 q·그리퍼, 관측 손목 effort(SDK 원값)
  - 원래 명령(chunk 의 현재 목표), 적용 명령(감독 결과), 장치 전송 여부(항상 false)
  - 감독 결정·이유, 예측 손목 토크(PC 가 보낸 경우), 받은 action 의 판정·관측 나이·추론 시간
- **손목 토크(관절 effort) 와 나사 체결 토크는 다르다.** effort 는 모터 전류를 고정 계수로 환산한 관절 쪽 값이다 (SDK 문서). 나사 토크 실측은 별도 계측이 필요하다.
- 시뮬 손목 토크 CBF 의 1.2 N·m 는 시뮬 서보 모델 값이라 이 런타임에 넣지 않았다.

## 검증 (PC, 2026-11-03)
- `tests/test_deploy_runtime.py` 통과.
  - Python 3.8 문법 (ast feature_version; 실제 3.8 인터프리터 실행은 미검증)
  - 메시지 검증
  - 감독 규칙 9 종
  - 가짜 팔 루프백: open_loop_replay 수락 18, 거부 0, 추종 오차 중앙 0.003 rad
  - 0.35 s 지연이면 전부 거부, 연결 끊기면 1 s 뒤 stopped
  - numpy 추론 ≡ torch: DDIM 50 은 1.4e-6, DDIM 10 은 1.7e-5, MLP 는 1.4e-6
- 명령 미리보기: 시작 자세에서는 300 틱 모두 수락됐다. 홈 자세에서는 첫 목표 튐 1.53 rad 로 모두 거부되고 hold 가 유지됐다.
- 오프라인 묶음: 묶음 안 점검 스크립트를 PC 에서 실행해 루프백 수락 12, 거부 0 을 확인했다.

## 하지 않은 것
- 실제 이동 명령 백엔드
- piper_sdk 실제 읽기 (PC 에 SDK·CAN 없음)
- Xavier 실행, LAN 측정
- 단일 팔 실기 관측으로 학습한 정책 (ChunkPolicy 의 관측 함수는 학습 데이터 정의에 맞춰 작성해야 함)
- 비동기 추론 (chunk 실행 중 다음 추론)
