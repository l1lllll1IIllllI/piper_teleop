"""공개 원격조작 시연 (BitRobot G1 UTTER, LeRobot 형식) 에서 조작자의 오른손 궤적을 뽑는다: 다리 하나마다 [집기 시작 → 쥠 → 소켓에 가져감].
   교시 보조 시험 (teach_assist.py) 의 조작자 입력으로 쓴다: 사람이 실제로 낸 손 움직임 (속도, 머뭇거림, 돌아가는 길) 을 그대로 두고, 시작점 · 쥔 점 · 소켓 도착점만 시뮬레이션 장면에 맞춰 옮긴다.
   실행 (pandas 가 있는 환경): g1_operator.py <데이터셋 폴더> <out.npz>"""
import sys, numpy as np, pandas as pd
root, out = sys.argv[1], sys.argv[2]; NAMES = {0: "insert", 1: "move_to_table", 2: "flip_table", 3: "tighten", 4: "pick_leg", 5: "rotate_base", 6: "start", 7: "move_base"}
df = pd.read_parquet(root + "/data/chunk-000/file-000.parquet", columns=["observation.state.ee_state", "observation.state.hand_state", "episode_index", "task_index"]); rows = []
for e, g in df.groupby("episode_index"):
    y = g.task_index.values[::3]; ee = np.stack(g["observation.state.ee_state"].values)[::3]; h = np.stack(g["observation.state.hand_state"].values)[::3]      # 10 Hz
    ch = np.flatnonzero(np.diff(y)) + 1; a = np.r_[0, ch]; b = np.r_[ch, len(y)]; seg = [(int(y[i]), int(i), int(j)) for i, j in zip(a, b)]
    for k, (lab, i, j) in enumerate(seg):
        if lab != 4 or k + 1 >= len(seg): continue
        nxt = [s for s in seg[k + 1:k + 4] if s[0] == 0]                                  # 이 집기 다음의 끼우기 (사이에 이동이 낄 수 있다)
        if not nxt: continue
        _, i2, j2 = nxt[0]; pR = ee[i:j2, 6:9]; hR = h[i:j2, 1]; closed = hR < 0.5 * (hR[:5].mean() + hR.min())
        tg = next((t for t in range(len(closed) - 5) if closed[t:t + 5].all()), None)       # 쥠 = 손이 0.5 s 동안 닫혀 있는 첫 시각
        if tg is None or tg < 10 or tg > (j - i) + 50: continue
        end = pR[int(0.8 * (j2 - i2)) + (i2 - i):].mean(0) if j2 - i2 > 10 else pR[-1]     # 소켓 도착점 = 끼우기 구간 마지막 20 % 의 평균 손 위치
        d = np.linalg.norm(pR - end, axis=1); ta = next((t for t in range(tg + 5, len(pR)) if d[t] < 0.03), len(pR) - 1)      # 그 자리 3 cm 안에 처음 든 시각
        rows.append(dict(ep=int(e), t0=i / 10.0, pos=pR[:ta + 20].astype(np.float32), hand=hR[:ta + 20].astype(np.float32), label=y[i:i + ta + 20].astype(np.int8), t_grasp=tg / 10.0, t_arrive=ta / 10.0, end=end.astype(np.float32),
                         insert_s=(j2 - i2) / 10.0, reach_m=float(np.linalg.norm(np.diff(pR[:tg], axis=0), axis=1).sum()), carry_m=float(np.linalg.norm(np.diff(pR[tg:ta], axis=0), axis=1).sum())))
np.savez(out, cycles=np.array(rows, dtype=object), allow_pickle=True)
print("leg cycles: %d from %d episodes" % (len(rows), df.episode_index.nunique()))
for r in rows[:6]: print("ep %d t0 %6.1f s | grasp at +%4.1f s, at the socket at +%5.1f s | reach path %.2f m (straight %.2f), carry path %.2f m (straight %.2f) | teleoperated insert took %5.1f s" % (r["ep"], r["t0"], r["t_grasp"], r["t_arrive"], r["reach_m"], np.linalg.norm(r["pos"][int(r["t_grasp"] * 10)] - r["pos"][0]), r["carry_m"], np.linalg.norm(r["end"] - r["pos"][int(r["t_grasp"] * 10)]), r["insert_s"]))
A = np.array([[r["t_grasp"], r["t_arrive"] - r["t_grasp"], r["reach_m"], r["carry_m"]] for r in rows]); print("median: reach %.1f s, carry %.1f s, reach path %.2f m, carry path %.2f m" % tuple(np.median(A, 0)))
