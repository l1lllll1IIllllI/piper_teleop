"""
나사 물리기 동작 (소켓 좌표에서의 상태 기계). 로봇 · 시뮬레이터와 무관한 순수 계산이다.

    입력   소켓 축에 수직인 면에서 쥔 곳의 옆 위치 xy, 축 방향 높이 h (변화량만 씀), 축 둘레로 돈 각 (바퀴, + 가 조이는 방향),
           기울기 (rx, ry: 소켓 축에 대한 다리 축의 기울기, rad)                                              — 모두 측정값
    출력   옆 위치 지령 xy_cmd, 축 둘레 회전 속도 지령 (rad/s, + 가 조이는 방향), 상태 이름
    가정   축 방향으로는 일정한 힘으로 누르고 있다 (이 동작이 정하지 않음). 쥔 쪽에 옆 방향 유연함이 있다.

    land      닿아서 멈출 때까지 기다린다
    settle    다리를 나사 끝 위로 세운다 (옆 지령 = 나사 끝의 위치 → 옆으로 미는 힘과 기울기가 함께 빠짐). 따라가는 범위는 시작한 자리에서 comply 까지
    screw     세운 채 조이는 방향으로 돌린다. 돈 만큼 내려가면 (한 바퀴에 lead) 물린 것 → goal 만큼 내려가면 done
              try_turns 를 돌려도 내려가지 않으면 물리지 않은 것 → search
              돌지 않거나 (걸림) 많이 기울면 → unjam
    search    닿은 면 위에서 나선으로 훑는다 (Archimedean spiral). 훑는 동안 가장 높았던 높이 (= 면) 에서 drop 만큼 떨어지면 입구에 걸린 것 → settle
              spin_in_search 면 훑는 동안에도 조이는 방향으로 돌린다
    unjam     반대로 반 바퀴 돌리며 세운 뒤 search 로
    fail      나선이 r_max 를 넘었거나 시간 초과

    search=False 면 search 대신 fail.  stand=False 면 세우지 않고 처음 지령 자세를 그대로 둔다 (비교용).
    길이의 기준은 나사의 lead (한 바퀴에 들어가는 깊이), 반지름 radius, 쥔 곳에서 나사 끝까지의 거리 reach 다 → 부품과 쥠이 바뀌면 이 세 값만 바뀐다.
"""
import numpy as np


class EngageSkill:
    def __init__(self, lead, radius, reach, search=True, stand=True, spin_in_search=False, spin=1.5,
                 pitch=0.3, speed=0.6, r_max=1.6, drop=0.3, goal=1.0, try_turns=1.0, tilt_max=8.0, tau=0.2, timeout=120.0, comply=0.3, try_first=None, stand_always=True, face=None, seat=0.5, comply_seated=None, seek=0.0):
        self.lead, self.radius, self.reach = lead, radius, reach
        self.search, self.stand, self.spin_in_search, self.spin = search, stand, spin_in_search, spin
        self.pitch = pitch * radius               # 나선 한 바퀴에 바깥으로 나가는 거리. 물리는 범위의 지름보다 작아야 빈틈이 없다
        self.speed = speed * radius               # 훑는 속도 (m/s)
        self.r_max = r_max * radius
        self.drop = drop * lead                   # 입구에 걸렸다고 보는 높이 변화
        self.goal = goal * lead                   # 물렸다고 보는 깊이
        self.try_turns, self.tilt_max, self.tau, self.timeout = try_turns, np.radians(tilt_max), tau, timeout
        self.comply = comply * radius             # 옆 힘을 빼고 따라가는 범위 (세우기 시작한 자리에서). 이 밖으로는 따라가지 않는다 → 면 위에서 손이 끝없이 흘러가지 않음
        self.comply_seated = None if comply_seated is None else comply_seated * radius      # 입구에 든 뒤의 따라가는 범위. 받치는 쪽이 상판을 움직이면 (양손 돌리기) 소켓이 움직이므로, 든 뒤에는 다리가 있는 곳을 넓게 따라가야 한다
        self.catch, self.t_sink, self.sink_from, self.s_arm = 0.15 * lead, 1.5, None, 0.0      # 훑다가 끝이 이만큼 (윗면보다) 내려가면 멈추고 가라앉힌다 (sink): 그동안 위 층이 옆 힘을 0 으로 따라간다
        self.acc, self.win, self.win_h, self.win_turn = 0.0, 30.0 / 360.0, 0.0, 0.0
        self.anchor = None; self.seek, self.sought, self.h_top, self.h_low, self.click, self.seek_end = seek, False, None, None, None, None; self.click_drop, self.climb = 0.15 * lead, 0.20 * lead      # seek = 입구에 놓인 뒤 먼저 거꾸로 돌려 보는 양 (바퀴). 0 이면 하지 않는다
        self.try_first = try_turns if try_first is None else try_first      # 입구에 들어간 것 (높이가 떨어짐) 을 아직 못 본 상태에서 돌려 보는 양. 로봇이 놓지 않고 돌 수 있는 범위 안으로 준다
        self.stand_always = stand_always          # True: 쥔 쪽이 기울기에 유연해서 언제든 손을 옮겨 세울 수 있음 (이상화한 장면). False: 단단한 쥠 (PiPER) → 입구에 든 뒤에만
        self.seated = False                       # 탐색 중 높이가 떨어져 입구에 들어간 것을 봤는가
        self.face, self.seat = face, seat * lead  # face = 위 층이 준 소켓 윗면의 높이 (h 와 같은 좌표. 모르면 None). 내려앉은 높이가 윗면보다 seat 넘게 낮으면 처음부터 입구에 든 것으로 본다
        self.state = "land"; self.t0 = self.t_prev = self.t_state = None; self.h_prev = None; self.still = 0.0
        self.center = None; self.s = 0.0; self.h_face = None; self.h_ref = None; self.turn_ref = None; self.cmd = None; self.stall = 0.0; self.turn_prev = None; self.log = []
        self.hist = []; self.thread = 0.0                         # 나사를 타고 내려간 깊이 (m) = 입구에 놓였을 때의 높이 - 지금 높이. 돈 것보다 많이 내려간 것 (한 바퀴에 1.6 lead + 0.5 lead 넘게) 은 내려앉은 것으로 보고 기준을 다시 잡는다
                                                  # (주기마다 돈 만큼만 더하던 방식은 측정의 잔떨림을 잘라 내 실제 내려간 양의 절반도 세지 못했다: 확인됨, 4.9 mm 내려갔는데 2.0 mm)

    def _spiral(self):
        th = np.sqrt(4 * np.pi * self.s / self.pitch); r = self.pitch * th / (2 * np.pi)       # 지나온 길이 s → 각, 반지름
        return r, self.center + r * np.array([np.cos(th), np.sin(th)])

    def _to(self, state, t, h=None, turns=None):
        if state == "settle" and self.state == "search": self.seated = True
        if state == "search": self.seated = False
        self.state = state; self.t_state = t; self.log.append((t, state)); self.stall = 0.0
        if state in ("screw", "unjam", "seek"): self.h_ref, self.turn_ref = h, turns
        if state == "seek": self.h_top = self.h_low = h; self.sought = True; self.click = None
        if state == "search": self.h_face = h; self.thread = 0.0
        if state == "settle": self.anchor = self.cmd.copy(); self.hist = []
        if state == "sink": self.hist = []
        if state == "screw": self.acc = 0.0; self.win_h, self.win_turn = h, turns

    def _stand(self, xy, tilt, dt):
        r = self.reach if (self.seated or self.stand_always) else 0.0                          # 손을 나사 끝 위로 옮겨 세우는 것은 끝이 구멍에 잡혀 있을 때만 통한다 (단단히 쥔 다리는 공중 · 면 위에서는 손과 함께 움직일 뿐)
        tip = xy + r * np.array([-np.sin(tilt[1]), np.sin(tilt[0])])                           # 나사 끝의 옆 위치
        self.cmd += (tip - self.cmd) * min(1.0, dt / self.tau)
        if self.anchor is not None:
            d = self.cmd - self.anchor; n = np.linalg.norm(d)
            lim = self.comply_seated if (self.seated and self.comply_seated is not None) else self.comply
            if n > lim: self.cmd = self.anchor + d * (lim / n)

    def update(self, t, xy, h, turns, tilt, xy_cmd0, h_valid=True):
        """xy_cmd0 = 위 층 ('어디에') 이 준 소켓 위치 (어긋나 있을 수 있음). 한 주기마다 부른다"""
        xy, tilt = np.asarray(xy, float), np.asarray(tilt, float); dt = 0.0 if self.t_prev is None else t - self.t_prev; self.t_prev = t
        if self.cmd is None: self.cmd = np.array(xy_cmd0, float); self.center = self.cmd.copy(); self.t0 = self.t_state = t; self.h_prev = h; self.turn_prev = turns; self.log.append((t, "land"))
        spin = 0.0; rate = (turns - self.turn_prev) / dt * 2 * np.pi if dt > 0 else 0.0
        if self.state == "land":
            self.hist.append((t, h)); self.hist = [x for x in self.hist if x[0] > t - 0.5]      # 멈춤 = 0.5 s 동안 높이 변화가 0.03 lead 미만 (0.3 mm/s 미만).
            # 주기마다의 변화로 보면 (0.5 mm/s 까지 멈춤으로 봄) 아직 내려앉는 중에 돌리기 시작해, 그 내려앉음 (1 mm) 을 나사 깊이로 셌다 (확인됨: 0.8 줄에서 완료로 판단)
            if t - self.hist[0][0] > 0.45 and max(x[1] for x in self.hist) - min(x[1] for x in self.hist) < 0.03 * self.lead and (self.face is None or h < self.face + 0.5 * self.lead): self.seated = self.face is not None and h < self.face - self.seat; self.sink_from = "land"; self._to("sink" if (self.face is not None and not self.seated and h < self.face - 0.1 * self.lead) else "settle", t)      # 입구의 경사면에 반쯤 걸쳐 내려앉았다 (윗면보다 낮지만 다 들어가지는 않음) → 가라앉힌다
        elif self.state == "sink":                               # 멈춰서 누른 채 기다린다. 위 층이 옆 힘을 따라 손을 물리면 끝이 경사면을 타고 입구로 미끄러져 든다 (Suarez-Ruiz 2018: 구멍을 찾은 뒤 옆 힘을 0 으로)
            self.hist.append((t, h)); self.hist = [x for x in self.hist if x[0] > t - 0.4]; still = t - self.hist[0][0] > 0.35 and max(x[1] for x in self.hist) - min(x[1] for x in self.hist) < 0.03 * self.lead
            if h < self.face - self.seat and (still or t - self.t_state > 3.0): self.seated = True; self._to("settle", t)      # 다 가라앉아 멈춘 뒤에 넘어간다 (문턱만 넘으면 넘어가던 때에는 중심에서 2 mm 어긋난 경사면에 걸친 채 돌리기 시작했다: 확인됨)
            elif t - self.t_state > self.t_sink and not h < self.face - self.seat:
                if self.sink_from == "search": self.s_arm = self.s + 0.003; self._to("search", t, h)      # 들어가지 않았다: 3 mm 더 간 뒤에 다시 본다
                else: self._to("settle", t)
        elif self.state == "settle":
            if self.stand: self._stand(xy, tilt, dt)
            self.hist.append((t, h)); self.hist = [x for x in self.hist if x[0] > t - 0.5]; still = t - self.hist[0][0] > 0.45 and max(x[1] for x in self.hist) - min(x[1] for x in self.hist) < 0.03 * self.lead
            if t - self.t_state > 0.6 and (still or t - self.t_state > 3.0): self._to("screw" if (self.seated or self.face is None or not self.search) else "search", t, h, turns)      # 윗면의 높이를 알고, 내려앉은 곳이 입구가 아니면 (윗면 위) 헛돌리지 않고 바로 훑는다: 윗면에서 돌리면 다리가 돌면서 4 mm 더 밀려났다 (확인됨).   멈춘 뒤에 돌리기 시작한다: 이때의 높이가 깊이의 기준 (입구에 놓인 높이) 이 된다
        elif self.state == "screw":
            spin = self.spin
            if self.stand: self._stand(xy, tilt, dt)
            if self.face is not None and not self.seated and h < self.face - self.seat:      # 절대 깊이를 알면 (face) 입구에 든 것을 돌리는 중에도 안다 → 탐색으로 끌어내지 않는다. 돌리기를 멈추고 다 내려앉기를 기다렸다가 (settle) 그 높이를 기준으로 다시 돌린다
                self.seated = True; self.hist = []; self._to("settle", t); self.h_prev, self.turn_prev = h, turns; return self.cmd.copy(), 0.0, self.state
            if self.face is not None and self.seated and h > self.face - 0.5 * self.seat:      # 조이는 쪽으로 돌리는데 끝이 윗면 가까이 올라왔다: 나사를 탔다면 있을 수 없다 (돌린 만큼 내려가야 한다) → 입구에서 빠져나오는 중. 멈추고 다시 찾는다. 모르고 계속 돌리면 다리가 상판 밖으로 걸어 나갔다 (확인됨)
                self.seated = False; self.center = self.cmd.copy(); self.s = 0.0; self.s_arm = 0.0; self._to("search", t, h); self.h_prev, self.turn_prev = h, turns; return self.cmd.copy(), 0.0, self.state
            # 나사를 타고 내려간 깊이 = 도는 동안, 돈 만큼에 맞게 (lead x 돈 바퀴 x 1.3 이내) 내려간 양만 센다 (30 deg 씩 끊어서).
            # 돌리기 시작한 높이에서 지금 높이를 빼면, 나사산 위에 얹혀 있다가 툭 떨어진 것 (1.3 mm) 까지 깊이로 세어 0.66 줄에서 1 줄로 판단했다 (확인됨). 놓는 동안 내려앉은 것도 같은 이유로 세지 않는다
            n = turns - self.turn_ref; n_w = turns - self.win_turn; part = float(np.clip(self.win_h - h, -self.lead, 1.3 * self.lead * max(n_w, 0.0) + 0.02 * self.lead))
            if n_w >= self.win: self.acc = max(0.0, self.acc + part); self.win_h, self.win_turn = h, turns; part = 0.0
            down = max(0.0, self.acc + part)
            self.thread = down
            self.stall = self.stall + dt if rate < 0.2 * self.spin else 0.0
            helical = down > 0.5 * self.lead                                                  # 돌면서 반 줄 넘게 내려갔다 = 나사를 타고 있다
            if down > self.goal and helical and h_valid: self._to("done", t)      # h_valid = 높이가 방금 직접 잰 값인가. 아니면 (카메라가 다리를 못 보는 동안 손의 움직임으로 이어 붙인 값) 완료로 판단하지 않는다: 쓰러진 뒤 빈손이 내려가는 것을 나사 깊이로 세어 완료라 한 적이 있다
            elif (self.stall > 1.0 and not helical) or np.linalg.norm(tilt) > self.tilt_max: self._to("unjam" if self.search else "fail", t, h, turns)
            elif n > (self.try_turns if self.seated else self.try_first) and down < 0.3 * self.lead: self._to("search" if self.search else "fail", t, h)
            elif n > 6.0: self._to("fail", t)
        elif self.state == "seek":
            # 나사 시작점 찾기: 누른 채 거꾸로 (푸는 쪽으로) 돌린다. 수나사의 시작점이 암나사의 시작점을 지나면 다리가 한 단 떨어진다 ("딸깍"). 거기서 앞으로 돌리면 바로 물린다.
            # 시작점을 모른 채 앞으로만 돌리면 물릴 때까지 최대 한 바퀴가 걸리고, 그동안 다리는 나사산 위에 얹혀 있을 뿐이라 놓고 다시 쥘 때 넘어진다 (확인됨: 위상 180~260 deg)
            spin = -self.spin; self._stand(xy, tilt, dt); self.h_top = max(self.h_top, h); self.h_low = min(self.h_low, h); rev = self.turn_ref - turns
            self.stall = self.stall + dt if abs(rate) < 0.2 * self.spin else 0.0
            if self.click is None and self.h_top - h > self.click_drop: self.click = rev                       # 떨어졌다
            done = self.click is not None and (h > self.h_low + 0.03 * self.lead or rev - self.click > 20.0 / 360.0)      # 떨어진 뒤 바닥을 지났다 (다시 오르기 시작) → 멈춘다
            climb = self.click is None and h - self.h_low > self.climb                                        # 떨어짐 없이 오르기만 한다 = 시작점이 이쪽에 없다 → 그만두고 앞으로
            if done or climb or rev > self.seek or (self.stall > 0.5 and t - self.t_state > 1.0): self.seek_end = "click" if done else "climb" if climb else "range"; self._to("settle", t)
        elif self.state == "unjam":
            spin = -self.spin; self._stand(xy, tilt, dt)
            if self.turn_ref - turns > 0.5 or t - self.t_state > 4.0: self._to("search", t, h)
        elif self.state == "search":
            self.s += self.speed * dt; r, self.cmd = self._spiral(); spin = self.spin if self.spin_in_search else 0.0; self.h_face = max(self.h_face, h)
            if (self.h_face - h > self.drop) if self.face is None else (h < self.face - self.seat): self._to("settle", t)      # 윗면의 높이를 알면 절대 깊이로만 판단한다. 떨어진 양으로 보면, 훑다가 기울어 들렸던 끝이 면으로 되돌아온 것 (1.3 mm) 을 입구로 잘못 봤다 (확인됨 → 면 위에 선 다리를 놓아 쓰러뜨림)
            elif self.face is not None and h < self.face - self.catch and self.s >= self.s_arm: self.sink_from = "search"; self._to("sink", t)      # 끝이 입구 가장자리에 걸렸다: 더 가면 끝은 잡힌 채 손만 지나쳐 다리가 기운다 (확인됨: 5 deg, 그 뒤 걸림)
            elif r > self.r_max: self._to("fail", t)
        if self.state not in ("done", "fail") and (t - self.t0 > self.timeout or np.linalg.norm(tilt) > 3 * self.tilt_max): self._to("fail", t)      # 시간 초과, 또는 다리가 쓰러짐
        self.h_prev, self.turn_prev = h, turns
        return self.cmd.copy(), spin, self.state
