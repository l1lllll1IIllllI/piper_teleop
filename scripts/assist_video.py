"""assist_demo.py 의 영상 기록: 조작자 쪽에서 본 장면 + 작업대 카메라 두 대 (읽은 축을 겹쳐 그림) + 지금 상태를 적은 글"""

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sim_assist
import sim_utter as U

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
W, H = 1600, 900
MAIN = (960, 540)
SIDE = (640, 360)
CROP = (960, 540)                    # 작업대 카메라 영상 (1920 x 1080) 에서 다루는 다리 둘레로 잘라 내는 크기
KIND_KO = dict(idle="쉬는 중", pick="집기", insert="맞추기", screw="조이기", reposition="위치 잡기", flip="뒤집기")


class Recorder:

    def __init__(self, path, d, op, helper, fps=30):
        self.d, self.op, self.helper = d, op, helper
        self.sim = d.sim.sim
        self.cams = helper.cams if helper.assist is not None else sim_assist.SimCameras(self.sim)
        self.main = self.sim.mj.Renderer(self.sim.model, MAIN[1], MAIN[0])
        self.out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
        self.font = {k: ImageFont.truetype(FONT, k, index=1) for k in (20, 24, 30)}
        self.path = path

    def side_view(self, name, focus, leg):
        img = cv2.cvtColor(self.cams.rgb(name), cv2.COLOR_RGB2BGR)
        line = lambda a, b, col, th: cv2.line(img, *(tuple(int(round(v)) for v in p) for p in self.cams.project(name, np.array([a, b]))), col, th, cv2.LINE_AA)
        near, tip, _ = self.sim.utter.leg_ends(leg)
        line(near, tip, (0, 200, 0), 5)                                   # 참값 (초록, 굵게 → 그 위에 읽은 축을 가늘게)
        if self.helper.assist is not None:
            for p in self.helper.assist.parts:
                line(p.a, p.b, (255, 255, 0), 2)                          # 읽은 부품 축 (하늘색)
            for r in self.helper.assist.receivers:
                line(r.point - 0.06 * r.dir, r.point + 0.02 * r.dir, (255, 0, 255), 2)      # 받는 쪽 축 (자주색)
        c = self.cams.project(name, focus[None])[0]
        x0 = int(np.clip(c[0] - CROP[0] / 2, 0, img.shape[1] - CROP[0]))
        y0 = int(np.clip(c[1] - CROP[1] / 2, 0, img.shape[0] - CROP[1]))
        return cv2.resize(img[y0:y0 + CROP[1], x0:x0 + CROP[0]], SIDE, interpolation=cv2.INTER_AREA)

    def frame(self, t, m):
        """m: assist_demo.truth 의 값 (다리 끝이 소켓 축에서 벗어난 양 mm, 기울기 deg, 축 방향 mm, TCP 가 다리 축에서 벗어난 양 mm, 툴 축과 다리 축의 각 deg)"""

        op, hp = self.op, self.helper
        job = min(op.job, op.n_jobs - 1)
        leg, side = U.LEGS[job], U.LEG_SIDE[job]
        canvas = np.full((H, W, 3), 24, np.uint8)
        self.main.update_scene(self.sim.data, camera="operator")
        canvas[:MAIN[1], :MAIN[0]] = cv2.cvtColor(self.main.render(), cv2.COLOR_RGB2BGR)
        focus = self.sim.data.xpos[self.sim.model.body(leg).id].copy()
        views = ("bench_top", "bench_left" if side == "left" else "bench_right")
        for i, nm in enumerate(views):
            canvas[i * SIDE[1]:(i + 1) * SIDE[1], MAIN[0]:] = self.side_view(nm, focus, leg)

        im = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        dr = ImageDraw.Draw(im)
        put = lambda xy, s, k=24, col=(235, 235, 235): dr.text(xy, s, font=self.font[k], fill=col)

        def tag(xy, s):                      # 밝은 영상 위에서도 읽히게 어두운 바탕을 깐 글
            x0, y0, x1, y1 = dr.textbbox(xy, s, font=self.font[20])
            dr.rectangle((x0 - 6, y0 - 4, x1 + 6, y1 + 4), fill=(24, 24, 24))
            put(xy, s, 20)
        kind = sim_assist.PHASE_KIND.get(op.phase, "idle")
        info = hp.assist.info.get(side, {}) if hp.assist is not None else {}
        tag((12, 8), "조작자 쪽에서 본 장면")
        tag((MAIN[0] + 12, 8), "작업대 카메라 (위)")
        tag((MAIN[0] + 12, SIDE[1] + 8), "작업대 카메라 (옆)")
        y = MAIN[1] + 16
        put((20, y), f"{t:6.1f} s", 30)
        put((170, y), f"단계: {KIND_KO[kind]}  (가짜 조작자: {op.phase})", 30)
        y += 52
        put((20, y), "손 입력: " + ("실제 손 추정 오차를 더함 (HO-Cap 에서 잰 것)" if hp.noise is not None else "오차 없음"), 24,
            (255, 190, 120) if hp.noise is not None else (200, 200, 200))
        y += 40
        if hp.assist is None:
            put((20, y), "교시 보조: 끔", 24, (200, 200, 200))
        elif info.get("label"):
            on = info["p"] > 0.5
            put((20, y), f"교시 보조: {info['label']}   확률 {info['p']:.2f}   고친 양 {info['moved_mm']:.1f} mm, {info['moved_deg']:.1f} deg", 24,
                (120, 230, 255) if on else (200, 200, 200))
        else:
            put((20, y), "교시 보조: 켬 (쓸 구속 없음)", 24, (200, 200, 200))
        y += 40
        if np.isfinite(m[0]):
            if kind == "pick":
                put((20, y), f"참값으로 본 어긋남 — gripper ↔ 다리 축: 옆 {m[3]:.1f} mm, 기울기 {m[4]:.1f} deg", 24)
            else:
                put((20, y), f"참값으로 본 어긋남 — 다리 끝 ↔ 소켓 축: 옆 {m[0]:.1f} mm, 기울기 {m[1]:.1f} deg", 24)
        y += 40
        put((20, y), f"조임: {self.sim.utter.turns(leg):.2f} / {U.TURNS} 바퀴" + ("   (나사 물림)" if leg in self.sim.utter.engaged else ""), 24)
        y += 56
        put((20, y), "MuJoCo 시뮬레이션. 받는 쪽 축과 단계 판단은 대신 넣은 값 (sim_assist.py).", 20, (150, 150, 150))
        put((20, y + 30), "방법의 평가가 아니라 이어 붙인 것이 도는지 보는 영상.", 20, (150, 150, 150))
        yl = 2 * SIDE[1] + 20
        put((MAIN[0] + 14, yl), "초록: 다리 축 (참값)", 20, (0, 200, 0))
        put((MAIN[0] + 14, yl + 32), "하늘색: 카메라로 읽은 다리 축", 20, (0, 255, 255))
        put((MAIN[0] + 14, yl + 64), "자주색: 받는 쪽 (소켓) 축", 20, (255, 0, 255))
        self.out.write(cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR))

    def close(self):
        self.out.release()
        self.main.close()
