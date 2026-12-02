"""카메라 한 대 (RGB-D) 로 다리를 잰다 (축, 축의 위치, 위쪽 끝):  손 위치 (FK) 로 영상에서 다리를 찍음 → SAM 2.1 로 다리 영역 → depth 로 3 차원 점 → 원기둥 맞춤
   시뮬레이션에서는 MuJoCo 의 렌더링이 카메라다 (잡음 · 보정 오차 없음 → 실제 카메라의 성능을 말해 주지 않는다)"""
import os, sys, json, subprocess, tempfile, numpy as np, mujoco
import piper_scene as P
W, H, FOVY = 640, 480, 42.0
HAND = 0.045                    # 쥔 점에서 다리 축을 따라 이 거리 안은 손가락이 가리거나 닿아 있다고 본다 (m). 손가락 접촉면의 길이 60 mm 의 반 + 여유
SAM_PY = os.path.expanduser("~/teleop_env_wilor/bin/python")

class LegEye:
    def __init__(self, rig, camera="rgbd", tmp=None):
        self.r, self.cam = rig, camera; self.ren = mujoco.Renderer(rig.m, H, W); self.tmp = tmp or tempfile.mkdtemp(prefix="legeye_"); self.f = (H / 2) / np.tan(np.radians(FOVY) / 2)
        self.proc = subprocess.Popen([SAM_PY, os.path.join(P.HERE, "sam_server.py")], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        while True:
            line = self.proc.stdout.readline()
            if not line: raise RuntimeError("SAM server did not start")
            if line.startswith("{") and json.loads(line).get("ready"): break
        self.last = None; self.why = None
    def close(self):
        try: self.proc.stdin.close(); self.proc.wait(timeout=5)
        except Exception: self.proc.kill()
    def frame(self):
        d = self.r.d; self.ren.disable_depth_rendering(); self.ren.update_scene(d, camera=self.cam); rgb = self.ren.render().copy(); self.ren.enable_depth_rendering(); self.ren.update_scene(d, camera=self.cam); dep = self.ren.render().copy(); self.ren.disable_depth_rendering()
        cid = self.r.m.camera(self.cam).id; return rgb, dep, d.cam_xpos[cid].copy(), d.cam_xmat[cid].reshape(3, 3).copy()
    def project(self, Pw, cp, cR):
        c = (np.atleast_2d(Pw) - cp) @ cR; return np.stack([W / 2 + self.f * c[:, 0] / -c[:, 2], H / 2 - self.f * c[:, 1] / -c[:, 2]], 1)
    def look(self, hold_w, axis_w, noise=0.0, rng=None, radius=None, top_w=None):
        """손이 믿는 쥔 점 hold_w 와 다리 축 axis_w (공통 좌표) 를 받아, 카메라로 다리를 잰다. 다리의 모델 (CAD) 은 쓰지 않는다: 길쭉한 원기둥이라는 것만.
           반환 dict:  axis = 다리 축 (위쪽),  point = 축 위의 한 점 (쥔 점 높이),  top = 다리 위쪽 끝의 중심 (축 위),  radius = 맞춘 반지름,  n = 쓴 점 수
           또는 None (self.why = 버린 까닭).   noise = depth 에 더하는 잡음의 표준편차 (m, 민감도 시험용)
           방법   SAM 2.1 영역 → depth 로 3 차원 점 → 믿는 축에서 4 cm 안의 점만 → 원기둥 맞춤 (점마다 반지름만큼 안쪽으로 옮긴 점들에 직선을 맞추는 일을 되풀이)
                  → 원기둥 겉면에서 3 mm 안의 점만 남겨 다시 → 위쪽 끝 = 축에서 반지름 안에 든 점들 가운데 축 방향으로 가장 먼 곳
           depth 로 보이는 것은 원기둥의 카메라 쪽 겉면뿐이다. 점들의 평균은 축에서 카메라 쪽으로 반지름의 0.8 배 (10 mm) 치우쳐 있으므로 반드시 원기둥을 맞춰야 한다"""
        rgb, dep, cp, cR = self.frame(); pts = self.project(np.array([hold_w + axis_w * s for s in (0.05, 0.10)]), cp, cR); self.why = None
        if noise > 0: dep = dep + (rng or np.random).normal(0.0, noise, dep.shape).astype(dep.dtype)
        ip, op = os.path.join(self.tmp, "img.npy"), os.path.join(self.tmp, "mask.npy"); np.save(ip, rgb)
        self.proc.stdin.write(json.dumps(dict(img=ip, points=pts.tolist(), labels=[1, 1], out=op)) + "\n"); self.proc.stdin.flush(); rs = json.loads(self.proc.stdout.readline())
        if not rs.get("ok"): self.last = dict(rgb=rgb, mask=None, pts=pts, err=rs.get("err")); self.why = "segmentation failed"; return None
        mask = np.load(op); v, u = np.nonzero(mask & (dep > 0.05) & (dep < 2.0)); self.last = dict(rgb=rgb, mask=mask, pts=pts, score=rs["score"])
        if len(u) > 0.15 * W * H: self.why = "mask too large (background)"; return None
        z = dep[v, u]; C = np.stack([(u + 0.5 - W / 2) / self.f * z, -(v + 0.5 - H / 2) / self.f * z, -z], 1); Pw = cp + C @ cR.T      # 픽셀의 가운데 (+0.5). 빼먹으면 0.4 mm 어긋나고, 보이는 면이 반쪽뿐인 원기둥 맞춤은 이것을 3 mm 로 키운다 (확인됨)
        d = Pw - hold_w; s = d @ axis_w; near = np.linalg.norm(d - np.outer(s, axis_w), axis=1) < 0.04; Pn = Pw[near]; free = s[near] > HAND      # 원기둥 맞춤에는 손 위로 나온 쪽만 쓴다. 손가락이 닿은 구간과 일하는 쪽 끝 (굵은 나사 부분, 소켓 · 받치는 손에 가려짐) 을 넣으면 굵기가 다른 두 구간을 한 원기둥으로 맞추느라 축이 1.5 deg, 3 mm 틀어졌다 (확인됨)
        if len(Pn) < 200: self.why = "too few points near the believed leg (%d of %d)" % (len(Pn), len(Pw)); return None
        c = Pn.mean(0); U, S, Vt = np.linalg.svd(Pn - c, full_matrices=False); a = Vt[0] * np.sign(Vt[0] @ axis_w); R = radius or 0.013; use = np.ones(len(Pn), bool)
        view = c - cp; view /= np.linalg.norm(view); n0 = view - (view @ a) * a; n0 /= np.linalg.norm(n0); c = c + 0.010 * n0     # 처음 어림: 겉면 점들의 평균에서 카메라 반대쪽으로 1 cm
        if S[0] < 3.0 * S[1] or abs(a @ axis_w) < 0.9: a = axis_w.copy(); c = hold_w.copy()                                        # 다리 아닌 점이 많이 섞였으면 믿는 축에서 시작
        for it in range(14):                                    # 최소제곱 원기둥 맞춤 (Gauss-Newton): 잔차 = 축까지의 거리 - R. 미지수 = 축의 방향 2, 축의 옆 위치 2, R
            d = Pn - c; s = d @ a; perp = d - np.outer(s, a); rad = np.linalg.norm(perp, axis=1); band = 0.012 if it < 4 else 0.006 if it < 8 else 0.003 + 2 * noise
            use = free & (np.abs(rad - R) < band) if it >= 1 else free.copy()           # 원기둥 겉면에 있는 점만 (손가락, 굵은 나사 쪽, 끝면은 빠짐)
            if use.sum() < 150: self.why = "too few points on the cylinder (%d)" % use.sum(); return None
            e1 = np.cross(a, [1.0, 0, 0] if abs(a[0]) < 0.9 else [0, 1.0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1); n = perp[use] / np.maximum(rad[use, None], 1e-9); s0 = s[use].mean()
            J = np.stack([-(s[use] - s0) * (n @ e1), -(s[use] - s0) * (n @ e2), -(n @ e1), -(n @ e2), -np.ones(use.sum())], 1); dl = np.linalg.lstsq(J, -(rad[use] - R), rcond=None)[0]      # 방향은 쓰는 점들의 가운데 (s0) 둘레로 돌린다 → 위치와 섞이지 않음
            if radius: dl = np.r_[np.linalg.lstsq(J[:, :4], -(rad[use] - R), rcond=None)[0], 0.0]      # 반지름을 이미 알면 (처음 본 값) 고정한다: 반쪽 면만 보고 반지름까지 맞추면 축의 앞뒤 위치가 반지름과 섞여 잡음에 약하다
            c0 = c + a * s0; a = a + dl[0] * e1 + dl[1] * e2; a /= np.linalg.norm(a); c = c0 + dl[2] * e1 + dl[3] * e2; R = float(R + dl[4])
            if not 0.003 < R < 0.05: self.why = "cylinder fit diverged (radius %.0f mm)" % (R * 1000); return None
        d = Pn - c; s = d @ a; rad = np.linalg.norm(d - np.outer(s, a), axis=1); res = float(np.sqrt(np.mean((rad[use] - R) ** 2))); span = float(np.ptp(s[use]))
        if not 0.004 < R < 0.04 or res > 0.001 + 2 * noise: self.why = "bad cylinder fit (radius %.1f mm, residual %.1f mm)" % (R * 1000, res * 1000); return None
        if span < 0.05: self.why = "visible length too short (%.0f mm)" % (span * 1000); return None
        a = a * (1.0 if a[2] > 0 or abs(a[2]) < 0.3 else -1.0); s = (Pn - c) @ a; inside = rad < R + 0.002 + noise; s_top = float(np.percentile(s[inside], 99.5))
        if abs(a @ axis_w) < 0.966: self.why = "axis %.0f deg from the believed one" % np.degrees(np.arccos(abs(a @ axis_w))); return None      # 쥐고 있는 다리가 믿는 축에서 15 deg 넘게 벗어날 수는 없다. 60 deg 까지 받았더니 51 deg 틀린 축이 한 번 들어와 다리를 쓰러뜨렸다
        top = c + a * s_top; point = c + a * ((hold_w - c) @ a); tp = self.project(top, cp, cR)[0]
        if not (4 < tp[0] < W - 4 and 4 < tp[1] < H - 4): self.why = "top end out of view"; return None
        if top_w is not None and abs((top - top_w) @ a) > 0.03: self.why = "top end %.0f mm from the believed one" % (1000 * abs((top - top_w) @ a)); return None      # 다른 물체 (팔) 를 다리로 맞춘 것을 걸러낸다: 나사 끝 높이가 -166 mm 로 나온 적이 있다
        self.last["used"] = (v[near][use], u[near][use]); self.last["top"] = self.project(top, cp, cR)[0]
        return dict(axis=a, point=point, top=top, radius=R, n=int(use.sum()), span=span, resid=res, score=rs["score"])
    def find(self, guess_w, r=0.08, floor=0.02, noise=0.0, rng=None):
        """거친 위치 guess_w (쥘 자리, 몇 cm 틀려도 됨) 둘레에서 받침면 위로 솟은 길쭉한 것을 depth 만으로 찾는다. look() 에 줄 처음 믿음을 만든다 (SAM 을 찍을 점이 다리 위에 오게).
           반환 (쥘 높이의 한 점, 축) 또는 None.  받침면의 높이는 z = 0 으로 안다고 본다 (탁자). 로봇 손이 이 둘레에 들어오기 전에 써야 한다"""
        rgb, dep, cp, cR = self.frame(); self.why = None
        if noise > 0: dep = dep + (rng or np.random).normal(0.0, noise, dep.shape).astype(dep.dtype)
        v, u = np.nonzero((dep > 0.05) & (dep < 2.0)); z = dep[v, u]; Pw = cp + np.stack([(u + 0.5 - W / 2) / self.f * z, -(v + 0.5 - H / 2) / self.f * z, -z], 1) @ cR.T
        Pn = Pw[(np.linalg.norm(Pw[:, :2] - guess_w[:2], axis=1) < r) & (Pw[:, 2] > floor)]
        if len(Pn) < 300: self.why = "nothing stands out of the table near the guess (%d points)" % len(Pn); return None
        c = np.median(Pn[:, :2], 0)
        for _ in range(3):
            k = np.linalg.norm(Pn[:, :2] - c, axis=1) < 0.03
            if k.sum() < 300: self.why = "no compact object near the guess"; return None
            c = np.median(Pn[k, :2], 0)
        Q = Pn[k]; m = Q.mean(0); U, S, Vt = np.linalg.svd(Q - m, full_matrices=False); a = Vt[0] * np.sign(Vt[0][2] if abs(Vt[0][2]) > 1e-6 else 1.0)
        if S[0] < 3.0 * S[1]: self.why = "the object near the guess is not elongated"; return None
        return m + a * ((guess_w[2] - m[2]) / a[2] if abs(a[2]) > 0.3 else 0.0), a
    def see(self, hold_w, axis_w): return self.look(hold_w, axis_w)
    def overlay(self):
        import cv2
        im = cv2.cvtColor(self.last["rgb"], cv2.COLOR_RGB2BGR)
        if self.last.get("mask") is not None: im[self.last["mask"]] = (0.5 * im[self.last["mask"]] + 0.5 * np.array([0, 200, 255])).astype(np.uint8)
        if self.last.get("used") is not None: im[self.last["used"]] = (0, 160, 0)
        if self.last.get("top") is not None: cv2.circle(im, tuple(int(x) for x in self.last["top"]), 5, (255, 0, 255), 1)
        for x, y in self.last["pts"]: cv2.circle(im, (int(x), int(y)), 4, (0, 0, 255), -1)
        return im
