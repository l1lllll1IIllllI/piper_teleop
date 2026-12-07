"""
모방학습용 시연 기록 (episode 단위)

teleop.py --demo-task <이름> 으로 켠다. 추종이 시작되면 episode 가 시작되고, 추종이 끝나면 저장된다.

폴더 구조
    demos/<task>/episode_000000/
        meta.json          task, 팔 순서, 벡터 정의, 카메라 serial/해상도, 프레임 수, 누락 수, success
        steps.npz          t (s), state (N, 7·팔 수), action (N, 7·팔 수), engaged, 사람 손 (palm, R, grip, valid), 손목 카메라 프레임 시각
        main/000000.jpg    사람을 비추는 메인 카메라 컬러 (사람 시연 영상. 정책 입력으로는 쓰지 않음: 실행 때는 사람이 없음)
        main_depth/000000.png   메인 카메라 depth 16 bit (컬러에 정렬). --demo-no-depth 로 끔
        wrist_left/000000.jpg, wrist_right/000000.jpg   손목 카메라 컬러 (정책 입력)

벡터 정의 (팔마다 7 개, 팔 순서는 meta.json 의 arms)
    state   = 실제 관절각 6 (rad) + 실제 그리퍼 열림 (0 닫힘 ~ 1 최대)
    action  = 그 순간 로봇에 준 목표 관절각 6 (rad) + 그리퍼 명령 (0 ~ 1)
              목표 = IK 가 낸 추종 목표 (arm.q_target). 실행기는 같은 값을 arm.set_target 으로 넣으면 된다

한 step = teleop 메인 루프 한 바퀴 (메인 카메라 한 프레임, 약 24 ~ 30 Hz, 간격이 일정하지 않음 → t 를 같이 저장, 변환 때 일정 주기로 다시 뽑음)
디스크 쓰기는 별도 스레드. 대기열이 가득 차면 그 영상은 버리고 누락 수를 센다 (제어 루프를 막지 않기 위해).
"""

import json
import os
import queue
import shutil
import threading
import time

import cv2
import numpy as np

# 2026-11-26 확인: 손목 카메라를 하나씩 뺐을 때 사라지는 serial 로 구분
WRIST_CAMERA_SERIAL = {"left": "941322072725", "right": "939622074485"}
WRIST_RES = (640, 480)              # 손목 카메라는 USB 2.1 연결 → 640x480 까지 30 fps
WRIST_STALE_SEC = 0.5               # 손목 영상이 이보다 오래 안 오면 끊긴 것으로 봄
WRIST_RETRY_SEC = 2.0               # 끊긴 뒤 스트림을 다시 여는 주기
MIN_EPISODE_SEC = 1.0               # 이보다 짧은 episode 는 저장하지 않음 (잘못 누른 시작)


class WristCamera:
    """
    손목 RealSense 컬러 스트림. 별도 스레드가 가장 최근 프레임만 들고 있다

    2026-11-30 실기: 오른쪽 손목 카메라가 실행 중 USB 에서 떨어졌는데 (커널: device descriptor read error -71)
    경고 없이 마지막 한 장을 계속 돌려줘서 시연 2 개의 손목 영상 전부가 같은 영상이었다.
    → 프레임이 WRIST_STALE_SEC 넘게 안 오면 stale 로 표시하고 (화면 경고, 기록에서 제외), 스트림을 다시 연다.
    """

    def __init__(self, side, serial, res=WRIST_RES, fps=30):

        self.side, self.serial, self.res = side, serial, res
        self.frame, self.t, self.count = None, 0.0, 0
        self.n_lost = 0                      # 끊긴 횟수
        self._want_fps = fps
        self._lock = threading.Lock()
        self._running = True
        self._open()                         # 처음에 못 열면 RuntimeError
        self.t = time.perf_counter()         # 첫 프레임을 기다리는 동안은 stale 로 보지 않음
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _open(self):

        import pyrealsense2 as rs

        self.pipeline = rs.pipeline()
        last_exc = None
        for f in (self._want_fps, 15):
            cfg = rs.config()
            cfg.enable_device(self.serial)
            cfg.enable_stream(rs.stream.color, self.res[0], self.res[1], rs.format.bgr8, f)
            try:
                self.pipeline.start(cfg)
                self.fps = f
                return
            except RuntimeError as exc:
                last_exc = exc
        raise RuntimeError(f"{self.side} 손목 카메라 (serial {self.serial}) 를 열 수 없음: {str(last_exc).strip()[-60:]}")

    @property
    def stale(self):
        """프레임이 한동안 안 옴 (USB 끊김 등). latest() 의 영상은 오래된 것"""

        return time.perf_counter() - self.t > WRIST_STALE_SEC

    def _loop(self):

        lost = False
        t_retry = 0.0
        while self._running:
            c = None
            try:
                c = self.pipeline.wait_for_frames(1000).get_color_frame()
            except RuntimeError:
                pass
            if c:
                img = np.asanyarray(c.get_data()).copy()
                with self._lock:
                    self.frame, self.t = img, time.perf_counter()
                    self.count += 1
                if lost:
                    lost = False
                    print(f"[손목 카메라] {self.side}: 다시 연결됨")
                continue

            now = time.perf_counter()
            if now - self.t < WRIST_STALE_SEC:
                continue
            if not lost:
                lost = True
                self.n_lost += 1
                print(f"[!] {self.side} 손목 카메라 영상이 끊김 (USB 케이블·허브 확인). 다시 연결을 시도합니다")
            if now - t_retry < WRIST_RETRY_SEC:
                continue
            t_retry = now
            try:
                self.pipeline.stop()
            except RuntimeError:
                pass
            try:
                self._open()
            except RuntimeError:
                time.sleep(0.2)              # 장치가 아직 없음 → 다음 주기에 다시

    def latest(self):
        """(BGR 영상 또는 None, 받은 시각 perf_counter). 끊겼는지는 stale 로 확인"""

        with self._lock:
            return self.frame, self.t

    def close(self):

        self._running = False
        self._thread.join(timeout=2.0)
        try:
            self.pipeline.stop()
        except RuntimeError:
            pass


def open_wrist_cameras(sides, serials=None):
    """연결된 손목 카메라만 연다 → ({side: WristCamera}, [못 연 side 와 이유])"""

    import pyrealsense2 as rs

    serials = WRIST_CAMERA_SERIAL if serials is None else serials
    present = {d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()}
    cams, missing = {}, []
    for side in sides:
        sn = serials.get(side)
        if sn not in present:
            missing.append(f"{side} (serial {sn}: 연결돼 있지 않음)")
            continue
        try:
            cams[side] = WristCamera(side, sn)
        except RuntimeError as exc:
            missing.append(f"{side} ({exc})")
    return cams, missing


class DemoRecorder:

    def __init__(self, root, task, arms, cameras, save_depth=True, jpeg_quality=90, queue_size=400, extra_meta=None):
        """
        arms: 팔 이름 순서 (예: ["left", "right"]) — state / action 벡터의 순서
        cameras: 영상 이름 목록 (예: ["main", "wrist_left", "wrist_right"])
        """

        self.dir = os.path.join(root, task)
        os.makedirs(self.dir, exist_ok=True)
        self.task, self.arms, self.cameras = task, list(arms), list(cameras)
        self.save_depth, self.jpeg_quality = save_depth, int(jpeg_quality)
        self.extra_meta = extra_meta or {}

        self.ep_dir = None
        self.last_dir = None
        self.steps = None
        self.dropped = 0

        self._q = queue.Queue(maxsize=queue_size)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ---------------- episode ----------------

    def n_saved(self):

        return len([d for d in os.listdir(self.dir) if d.startswith("episode_")])

    def _next_index(self):

        used = [int(d.split("_")[1]) for d in os.listdir(self.dir) if d.startswith("episode_") and d.split("_")[1].isdigit()]
        return max(used) + 1 if used else 0

    @property
    def active(self):

        return self.ep_dir is not None

    def start_episode(self):

        self.ep_dir = os.path.join(self.dir, f"episode_{self._next_index():06d}")
        for cam in self.cameras + (["main_depth"] if self.save_depth and "main" in self.cameras else []):
            os.makedirs(os.path.join(self.ep_dir, cam), exist_ok=True)
        self.steps = []
        self.dropped = 0
        return self.ep_dir

    def add(self, t, state, action, images, depth=None, **extra):
        """
        images: {카메라 이름: BGR 영상 또는 None}. None 이면 그 step 의 영상은 없음 (변환 때 직전 영상으로 채움)
        extra: step 마다 저장할 배열 (같은 이름은 매 step 같은 모양이어야 함)
        """

        if self.ep_dir is None:
            return
        i = len(self.steps)
        have = {}
        for cam in self.cameras:
            img = images.get(cam)
            have[cam] = img is not None
            if img is not None:
                self._put(os.path.join(self.ep_dir, cam, f"{i:06d}.jpg"), img)
        if depth is not None and self.save_depth:
            self._put(os.path.join(self.ep_dir, "main_depth", f"{i:06d}.png"), depth)
        self.steps.append(dict(t=float(t), state=np.asarray(state, dtype=np.float32),
                               action=np.asarray(action, dtype=np.float32),
                               **{f"has_{c}": have[c] for c in self.cameras},
                               **{k: np.asarray(v) for k, v in extra.items()}))

    def end_episode(self, success=True, note=""):
        """저장하고 폴더 경로를 돌려준다. 너무 짧으면 지우고 None"""

        if self.ep_dir is None:
            return None
        ep_dir, steps = self.ep_dir, self.steps
        self.ep_dir, self.steps = None, None
        self._q.join()                           # 이 episode 의 영상이 다 써질 때까지

        dur = steps[-1]["t"] - steps[0]["t"] if len(steps) > 1 else 0.0
        if dur < MIN_EPISODE_SEC:
            shutil.rmtree(ep_dir, ignore_errors=True)
            return None

        keys = steps[0].keys()
        np.savez_compressed(os.path.join(ep_dir, "steps.npz"), **{k: np.stack([s[k] for s in steps]) for k in keys})
        meta = dict(
            task=self.task, arms=self.arms, cameras=self.cameras,
            n_steps=len(steps), duration_s=round(dur, 3), mean_hz=round((len(steps) - 1) / dur, 2),
            dropped_images=self.dropped, success=bool(success), note=note,
            state="per arm: 6 joint angles (rad, measured) + gripper opening (0 closed ~ 1 max, measured)",
            action="per arm: 6 joint targets (rad, as given to arm.set_target) + gripper command (0 ~ 1)",
            saved_at=time.strftime("%Y-%m-%d %H:%M:%S"),
            **self.extra_meta,
        )
        with open(os.path.join(ep_dir, "meta.json"), "w") as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)
        self.last_dir = ep_dir
        return ep_dir

    def mark_last_failed(self):
        """방금 저장한 episode 를 실패로 표시 (지우지 않음: 실패 시연도 분석에 쓴다). 변환기는 success 인 것만 쓴다"""

        if self.last_dir is None or not os.path.exists(os.path.join(self.last_dir, "meta.json")):
            return None
        path = os.path.join(self.last_dir, "meta.json")
        meta = json.load(open(path))
        meta["success"] = False
        with open(path, "w") as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)
        return self.last_dir

    # ---------------- 디스크 쓰기 ----------------

    def _put(self, path, img):

        try:
            self._q.put_nowait((path, img))
        except queue.Full:
            self.dropped += 1

    def _loop(self):

        while self._running or not self._q.empty():
            try:
                path, img = self._q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if path.endswith(".png"):
                    cv2.imwrite(path, img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                else:
                    cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            finally:
                self._q.task_done()

    def close(self):

        if self.active:
            self.end_episode(success=False, note="program ended during episode")
        self._running = False
        self._thread.join(timeout=5.0)
