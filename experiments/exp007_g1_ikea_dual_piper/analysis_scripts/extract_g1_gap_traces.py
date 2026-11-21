"""G1 IKEA 챌린지 데이터에서 '꽂기 · 다리 쥠' 구간의 손끝 어긋남을 시간 순서 그대로 뽑기 (exp007, 2026-11-18).

g1_tracking_gap.py 와 같은 계산 (허리는 실제값, 오른팔 7 관절만 명령 vs 실제, 골반 좌표, 손끝 = 손목 + 고정 오프셋) 을
30 Hz 로, 스칼라가 아니라 6 차원 벡터로 남긴다:
    e_pos = 실제 손끝 − 명령 손끝 (m),   e_rot = R_실제 · R_명령ᵀ 의 회전 벡터 (rad)   →  실제 = 명령 + 어긋남.
구간: task 0 (꽂기) · 그리퍼 닫힘 명령 · 한 에피소드 안에서 끊기지 않고 MIN_SEC 이상.
쓰임: casil.teleop_sim.track_disturb.G1TrackDisturb 가 이 기록을 시뮬 PiPER 의 관절 목표에 더해 재생한다.

    ~/casil_env/bin/python extract_g1_gap_traces.py   → results/exp007/g1_gap_traces_v1.npz
"""
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import g1_tracking_gap as G  # noqa: E402

MIN_SEC = 6.0
OUT = os.path.join(G.ROOT, "results/exp007/g1_gap_traces_v1.npz")


def rotvec(R):
    """(T,3,3) → (T,3) 회전 벡터."""
    c = np.clip((np.einsum("tii->t", R) - 1) / 2, -1, 1)
    th = np.arccos(c)
    w = np.stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], 1)
    s = np.sin(th)
    k = np.where(s[:, None] > 1e-9, w / (2 * np.where(s > 1e-9, s, 1)[:, None]), 0.0)
    return k * th[:, None]


def main():
    fk = G.FKArm()
    files = sorted(glob.glob(os.path.join(G.DATA, "data/*/*.parquet")))
    off, _ = G.fit_offset(fk, G.load(files[0]))
    traces, meta = [], []
    for fi, f in enumerate(files):
        D = G.load(f)
        for e in np.unique(D["ep"]):
            s = np.flatnonzero(D["ep"] == e)
            s = s[np.argsort(D["fr"][s])]
            sel = (D["task"][s] == 0) & (D["hcmd"][s][:, 1] < 2.25)
            edges = np.flatnonzero(np.diff(np.r_[0, sel.astype(int), 0]))
            for a, b in zip(edges[::2], edges[1::2]):
                if (b - a) / 30.0 < MIN_SEC:
                    continue
                idx = s[a:b]
                q, qd = D["q"][idx, 7:], D["qd"][idx, 7:]
                qa = q.copy(); qa[:, 22:29] = qd[:, 22:29]
                Pc, Rc = fk.tool(q, off)
                Pa, Ra = fk.tool(qa, off)
                ep_ = (Pc - Pa).astype(np.float32)
                er_ = rotvec(np.einsum("tij,tkj->tik", Rc, Ra)).astype(np.float32)
                traces.append(np.concatenate([ep_, er_], 1))
                meta.append(dict(ep=int(e), f0=int(D["fr"][idx[0]]), n=int(b - a)))
        print(f"[{fi + 1}/{len(files)}] 구간 {len(traces)}", flush=True)
    lens = np.array([len(t) for t in traces])
    allv = np.concatenate(traces)
    stat = dict(n_traces=len(traces), sec_med=float(np.median(lens) / 30), pos_mm_med=float(1000 * np.median(np.linalg.norm(allv[:, :3], axis=1))),
                pos_mm_p90=float(1000 * np.percentile(np.linalg.norm(allv[:, :3], axis=1), 90)),
                rot_deg_med=float(np.degrees(np.median(np.linalg.norm(allv[:, 3:], axis=1)))),
                rot_deg_p90=float(np.degrees(np.percentile(np.linalg.norm(allv[:, 3:], axis=1), 90))),
                pos_mean_mm=(1000 * allv[:, :3].mean(0)).round(2).tolist())
    np.savez_compressed(OUT, data=allv, starts=np.r_[0, np.cumsum(lens)[:-1]], lens=lens, offset=off,
                        meta=json.dumps(dict(note="실제 − 명령 (골반 좌표, 30 Hz). 열 = e_pos m (3) · e_rot rad (3). G1 IKEA 챌린지 (CC-BY-4.0) 꽂기·다리 쥠 구간.",
                                             min_sec=MIN_SEC, segments=meta, stat=stat), ensure_ascii=False))
    print(json.dumps(stat, ensure_ascii=False))


if __name__ == "__main__":
    main()
