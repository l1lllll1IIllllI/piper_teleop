# 사람 조립 영상 촬영·기록 가이드 (exp006 B, 2026-11-02)

**현재 상태: 사람 조립 영상은 아직 한 편도 없다.** 아래 도구는 임시 폴더에 만든 합성 영상으로만 시험했다 (`tests/test_video_io_qc.py`).
촬영 카메라 기종과 RGB-D 기록 가능 여부가 정해지지 않아, 기종에 따라 갈리는 항목은 두 경우로 나눠 적었다.
이 카메라는 로봇 손목 RealSense 와 별개다.

## 1. 무엇을 찍나 — 테이크 1 개 = 다리 1 개를 끝까지
- 한 테이크는 컷 없이 다음 순서를 담는다: 손 없이 기준 마커 보여 주기(5 s) → 다리 집기 → 구멍으로 옮기기 → 정렬 → 삽입 → 돌리기(손을 고쳐 잡는 동작 포함) → 끝까지 체결 → 손 떼기 → 손 없이 2 s.
- **상판은 로봇 실험과 같은 자세로 고정한다.** 상판을 세우거나 15–45° 기울인 지그·클램프를 쓴다.
  - A 단계 도달성 검사에서 상판을 뒤집어 바닥에 두고 위에서 끼우는 방식은 같은 높이 베이스의 Piper 가 닿지 못했다 (README 5 절).
  - 사람이 다른 자세로 시연하면 리타게팅 때 자세 변환이 하나 더 생긴다.
- 사람 손이 다리를 쥐는 방식은 두 가지로 나눠 찍는다.
  - 자연 파지: 평소처럼 조립.
  - 로봇 흉내 파지: 다리 자유단을 축 방향으로 쥐고 손목으로만 돌린다. 로봇의 동축 파지와 비슷하다.
  - take.json notes 에 어느 쪽인지 적는다. 두 방식은 같은 split_group 안에 섞어도 되지만 분석은 따로 한다.
- 실패한 테이크도 지우지 않는다. 결과는 outcome 에 기록한다 (7 절).

## 2. 카메라
| | RGB-D 카메라가 있을 때 (권장) | 휴대폰 등 RGB 만 있을 때 |
|---|---|---|
| 기록 | 컬러 + 깊이 + 장치 타임스탬프 (RealSense 는 .bag 녹화 후 내보내기, 또는 직접 PNG 열) | RGB mp4. 깊이는 MoGe-2 추정으로 대신하며, 축척 오차가 생긴다 (기존 기록 −14 %). 그래서 기준 마커가 필수다 |
| 해상도·속도 | 1280×720 이상, 30 fps | 1920×1080, 30 fps 이상. 가변 프레임률을 끌 수 있으면 끈다 |
| 노출 | 자동 노출을 고정한다 (가능하면). 돌리는 손이 번지지 않게 밝은 조명을 쓴다 | 같음. 줌은 고정한다 (내부 파라미터가 바뀌므로) |

- 설치: 삼각대 고정 (mount = static). 촬영 중 카메라를 건드리지 않는다. 품질 검사가 마커 이동으로 흔들림을 잡는다.
- 시점: 구멍 입구와 다리 끝이 동시에 보이도록 결합축 옆 30–60° 에서 본다.
  - 거리는 기종의 깊이 측정 범위 안에 둔다. D405 계열은 판매처 표기로 약 0.07–0.5 m 이고, 데이터시트로 확인해야 한다.
  - 사람은 카메라 반대편에 서서 몸이 구멍을 가리지 않게 한다.
- 보조 카메라를 쓰면 (머리 시점 등) 테이크 폴더를 카메라마다 따로 만든다. 시작할 때 손뼉 같은 동기 사건을 남긴다.

## 3. 보정과 기준 좌표
1. **기준 마커**: AprilTag tag36h11 를 인쇄한다 (품질 검사 기본값). ChArUco 판도 된다.
   - 마커는 크게 만든다. 한 변 12 cm 이상, 또는 영상에서 한 변이 150 px 이상 보이게 둔다. 8 cm 마커를 0.7 m 에서 보면(약 68 px) 합성 시험에서 마커 위치 오차가 3.8 mm 였다.
   - 인쇄 후 검은 테두리 바깥 한 변을 자로 재서 scale_reference.tag_size_m 에 넣는다.
   - 작업면이나 지그에 테이프로 고정한다. 모든 테이크에서 같은 자리에 둔다.
2. **구멍·결합축 위치**: 마커 좌표계(마커 중심 원점, 마커 면 = xy)에서 구멍 입구 중심과 결합축 방향을 자·캘리퍼로 잰다. 값은 take.json scene_frame 에 적는다.
   - 로봇 쪽도 같은 마커를 손목 카메라로 보면 로봇–구멍 관계가 연결된다.
3. **내부 파라미터**:
   - RealSense 는 장치 내장값을 저장한다 (예: librealsense 의 장치 정보 출력. 정확한 도구 이름·옵션은 설치된 버전 문서로 확인).
   - 휴대폰은 같은 해상도·줌으로 체커보드를 15 장 이상 찍어 OpenCV 로 한 번 보정한다. intrinsics_source = calibrated.
4. **깊이 기록**: 깊이 단위(depth_scale)와 컬러 정렬 여부(depth_aligned_to_color)를 장치 설정에서 읽어 적는다. 추측해서 쓰지 않는다.
5. **세션 시작 때 손 없는 정적 장면 10 s**: 깊이 잡음과 마커 축척을 확인하는 데 쓴다.

## 4. 시간 정보
- 장치 타임스탬프가 있으면 timestamps.csv (frame, t_rgb_s, t_depth_s) 로 내보낸다. 테이크 시작이 0 이다.
- 없으면 mp4 의 프레임 표시 시각을 쓴다. 품질 검사가 "장치 시각 아님" 경고를 붙인다.
- 끊김이 0.5 s 를 넘는 테이크는 품질 검사에서 reject 된다. 삽입·맞물림 순간을 놓칠 수 있기 때문이다.

## 5. 폴더와 파일 (저장소 밖, Git 제외, 공개 데이터와 섞지 않음)
```
C:\Users\PC\Desktop\Claude\user_video\<제품>\<session_id>\<take_id>\
    take.json            spec/take_manifest_template.json 을 복사해 채움 (모르는 값은 null)
    rgb.mp4              또는 rgb\000000.png …
    depth\000000.png     uint16, 값 × depth_scale = m (선택)
    timestamps.csv       (선택)
    annotations.json     spec/annotations_template.json 형식, 촬영 직후 작성
    fixture.jpg          지그·마커 배치 사진
```

## 6. 반복 촬영과 학습·검증·최종평가 분리
- 분할 단위는 split_group 이다. 같은 날·같은 사람·같은 조명이면 같은 그룹으로 둔다. 테이크 단위로 나누면 거의 같은 장면이 학습과 평가에 동시에 들어간다.
- 제품·다리·구멍 조합을 그룹마다 고르게 섞는다. 최종평가용 그룹은 학습 그룹에 없는 조건(다른 날)으로 둔다.
- 분할 도구는 그룹이 3 개 이상일 때만 최종평가를 만든다. 처음 분할한 최종평가 그룹은 frozen 파일에 고정되고, 튜닝·모델 선택에 쓰지 않는다.
- 계획용 출발점 (근거 있는 수치 아님): 제품마다 세션 5 개 × 테이크 5 개. 첫 세션의 품질 검사 결과를 보고 조정한다.

## 7. 실패·재파지·가림 기록 (annotations.json)
- outcome: full_seat / partial / failed / aborted. turns_to_seat 은 끝까지 돌린 바퀴 수(느낌 기준이면 notes 에 "추정" 이라고 적음).
- 구간 라벨: idle, approach_leg, grasp_leg, transport, align, insert, engage, twist, regrasp_release, regrasp_grasp, seat_check, release, retreat, failure, recovery.
- 사건: thread_engaged, full_seat, regrasp, slip, cross_thread(나사 비뚤어짐), drop, abort.
  - 가림은 hand_occluded_start/end, hole_occluded_start/end, out_of_view_start/end 짝으로 기록한다.
- 사람이 실제로 한 동작은 source = human_demo 로 둔다. 라벨러가 로봇용으로 덧붙인 구간은 annotator_added 로 구분한다.
- 힘·토크는 영상으로 복원된다고 가정하지 않는다. 토크 드라이버·저울 등으로 따로 쟀다면 notes 에 기구와 값을 적는다.

## 8. 촬영 직후 검사
```
python experiments\exp006_single_piper_real\analysis_scripts\video_qc.py C:\Users\PC\Desktop\Claude\user_video --out results\video_qc\<날짜> --hands
python experiments\exp006_single_piper_real\analysis_scripts\video_split.py C:\Users\PC\Desktop\Claude\user_video --frozen C:\Users\PC\Desktop\Claude\user_video\frozen_test.json --out results\video_qc\<날짜>\split.json --qc results\video_qc\<날짜>\qc_summary.json
```
- reject 이면 그날 다시 찍는다 (같은 그룹).
- 합격 기준은 실촬영 전 초기값이다 (casil/single_arm/video_qc.py QCConfig). 첫 세션 뒤 조정하고 바꾼 이력을 남긴다.
