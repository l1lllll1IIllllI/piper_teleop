"""
그림 1 의 ② 뒤쪽: 순서 filter — VLM 이 프레임마다 낸 단계 확률을, 단계가 이어지는 순서로 걸러 "지금 이 단계일 확률" 을 만든다

방법 (손으로 넣은 순서 · 문턱값 없음)
    상태 s_t = 지금 단계 (K 가지).  과거만 쓰는 Bayes filter (HMM forward):
        b_t(s) ∝ l_t(s) * sum_r A[r, s] * b_{t-1}(r)
    A      학습 episode 의 단계 label 에서 센 전이 비율 (2 Hz, 0.5 초마다).  한 번도 없던 전이도 0 이 되지 않게 칸마다 1 을 더한다
    l_t    VLM 의 답 확률을 likelihood 로 바꾼 것:  p_vlm(s | 영상) / p_train(s)   (Bourlard & Morgan 1994 의 scaled likelihood)
           p_train 은 VLM 을 학습할 때 단계가 뽑힌 비율 (빈도의 제곱근에 비례하게 뽑았음)
    b_0    학습 episode 가 시작한 단계의 비율
    세기 g  l_t 를 g 제곱해서 쓴다 (0 < g <= 1).  0.5 초 간격의 영상은 서로 거의 같아서, 그대로 곱하면 같은 증거를 여러 번 세어 확률이 지나치게
           한쪽으로 쏠린다 (음성 인식의 acoustic scale 과 같은 것).  g 는 손으로 정하지 않고, 따로 떼어 둔 episode (--calib-episodes) 에서
           정답 단계에 준 확률이 가장 커지는 값으로 정한다.  수치는 그 episode 를 뺀 나머지에서 낸다.

비교 (모두 같은 VLM 출력에서)
    VLM 그대로            프레임마다 확률이 가장 큰 단계
    최근 W 개 다수결       과거 W 개 (W/2 초) 의 다수결 — 흔한 기준선
    순서 filter           위의 것 (과거만)
    미래까지 봄 (참고)     forward-backward. 실시간에는 못 쓰고, 순서 정보로 얻을 수 있는 한계를 보는 용도

수치
    프레임 정확도, 단계별 F1 평균
    Edit, F1@50   구간 단위 수치 (Lea et al. 2017).  단계가 깜빡이면 (잘게 쪼개지면) 낮아진다
    구간 수 비율   낸 구간 수 / 실제 구간 수.  1 에 가까울수록 깜빡임이 없다
    늦음          실제로 단계가 바뀐 뒤 그 단계를 처음 낼 때까지 걸린 시간 (중앙값, 초).  그 구간 안에서 끝내 못 낸 비율도 같이
    정답 확률      정답 단계에 준 확률의 log 평균 (NLL, 작을수록 좋음) 과 ECE (확률과 실제 맞는 비율의 차이)

실행:  ~/lerobot_env/bin/python -I vt_model/step_filter.py --scores vt_model/runs/vlm_step_full/scores_last_lora_480-532.npz
"""

import argparse
import json
import os

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(REPO, "datasets/derived/g1_utter_2hz_448_full")
HZ = 2.0


def learn(data, train_eps, K, add=1.0):
    """학습 episode 의 label → 전이 행렬 A, 시작 분포 b0, VLM 학습 때의 단계 비율 p_train"""
    meta = json.load(open(os.path.join(data, "meta.json")))
    assert abs(meta["hz"] - HZ) < 1e-6
    task = np.load(os.path.join(data, "lowdim.npz"))["task"]
    C, first, freq = np.full((K, K), add), np.full(K, add), np.zeros(K)
    for e in meta["episodes"]:
        if e["episode"] in train_eps:
            y = task[e["start"]:e["start"] + e["length"]]
            np.add.at(C, (y[:-1], y[1:]), 1.0)
            first[y[0]] += 1
            freq += np.bincount(y, minlength=K)
    p_train = np.sqrt(np.maximum(freq, 1.0))
    return C / C.sum(axis=1, keepdims=True), first / first.sum(), p_train / p_train.sum()


def softmax(x):
    x = x - x.max(axis=1, keepdims=True)
    e = np.exp(x)
    return e / e.sum(axis=1, keepdims=True)


def forward(lik, A, b0):
    """과거만 쓰는 filter.  lik (T, K) → 확률 (T, K)"""
    out, b = np.zeros_like(lik), b0
    for t in range(len(lik)):
        b = lik[t] * (b if t == 0 else A.T @ b)
        b = b / b.sum()
        out[t] = b
    return out


def smooth(lik, A, b0):
    """미래까지 쓰는 forward-backward (참고용)"""
    T, K = lik.shape
    f, c, b = np.zeros((T, K)), np.zeros(T), b0
    for t in range(T):
        b = lik[t] * (b if t == 0 else A.T @ b)
        c[t] = b.sum(); b = b / c[t]; f[t] = b
    beta, out = np.ones(K), np.zeros((T, K))
    for t in range(T - 1, -1, -1):
        out[t] = f[t] * beta
        out[t] /= out[t].sum()
        beta = A @ (lik[t] * beta) / c[t]
    return out


def vote(pred, W, K):
    out = np.zeros_like(pred)
    for t in range(len(pred)):
        out[t] = np.bincount(pred[max(0, t - W + 1):t + 1], minlength=K).argmax()
    return out


def segments(y):
    cut = np.flatnonzero(np.diff(y)) + 1
    s = np.concatenate([[0], cut]); e = np.concatenate([cut, [len(y)]])
    return y[s], s, e


def edit_score(p, y):
    a, b = segments(p)[0], segments(y)[0]
    D = np.zeros((len(a) + 1, len(b) + 1))
    D[:, 0], D[0, :] = np.arange(len(a) + 1), np.arange(len(b) + 1)
    for i in range(1, len(a) + 1):
        for j in range(1, len(b) + 1):
            D[i, j] = min(D[i - 1, j] + 1, D[i, j - 1] + 1, D[i - 1, j - 1] + (a[i - 1] != b[j - 1]))
    return (1 - D[-1, -1] / max(len(a), len(b))) * 100


def seg_counts(p, y, thr):
    pl, ps, pe = segments(p)
    yl, ys, ye = segments(y)
    used, tp = np.zeros(len(yl), bool), 0
    for l, s, e in zip(pl, ps, pe):
        inter = np.minimum(e, ye) - np.maximum(s, ys)
        iou = np.where(yl == l, inter / (np.maximum(e, ye) - np.minimum(s, ys)), 0.0)
        j = int(iou.argmax())
        if iou[j] >= thr and not used[j]:
            used[j] = True; tp += 1
    return tp, len(pl) - tp, len(yl) - tp


def delays(p, y):
    """실제 구간 (첫 구간 제외) 마다: 구간이 시작한 뒤 그 단계를 처음 낼 때까지의 시간 (초).  끝내 못 내면 nan"""
    yl, ys, ye = segments(y)
    out = []
    for l, s, e in zip(yl[1:], ys[1:], ye[1:]):
        hit = np.flatnonzero(p[s:e] == l)
        out.append(hit[0] / HZ if len(hit) else np.nan)
    return out


def ece(prob, y, bins=10):
    conf, ok = prob.max(axis=1), prob.argmax(axis=1) == y
    idx = np.minimum((conf * bins).astype(int), bins - 1)
    return sum(abs(ok[idx == b].mean() - conf[idx == b].mean()) * (idx == b).mean() for b in range(bins) if (idx == b).any())


def measure(preds, probs, labels, K):
    """episode 별 예측 목록 → 수치"""
    p, y = np.concatenate(preds), np.concatenate(labels)
    f1 = []
    for c in np.unique(y):
        tp = ((p == c) & (y == c)).sum()
        rec, prec = tp / max((y == c).sum(), 1), tp / max((p == c).sum(), 1)
        f1.append(2 * rec * prec / max(rec + prec, 1e-9))
    tp = fp = fn = 0
    for a, b in zip(preds, labels):
        t, f, n = seg_counts(a, b, 0.5); tp += t; fp += f; fn += n
    d = np.array(sum((delays(a, b) for a, b in zip(preds, labels)), []))
    r = dict(acc=(p == y).mean() * 100, f1=np.mean(f1) * 100, edit=np.mean([edit_score(a, b) for a, b in zip(preds, labels)]),
             f1_50=2 * tp / max(2 * tp + fp + fn, 1) * 100,
             nseg=sum(len(segments(a)[0]) for a in preds) / sum(len(segments(b)[0]) for b in labels),
             delay=float(np.nanmedian(d)), delay90=float(np.nanpercentile(d, 90)), missed=float(np.isnan(d).mean() * 100),
             acc_ep=[float((a == b).mean() * 100) for a, b in zip(preds, labels)])
    if probs is not None:
        q = np.concatenate(probs)
        r["nll"] = float(-np.log(np.maximum(q[np.arange(len(y)), y], 1e-12)).mean())
        r["ece"] = float(ece(q, y) * 100)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scores", required=True, help="predict_step_vlm.py 가 저장한 npz")
    ap.add_argument("--data", default=DATA)
    ap.add_argument("--train-episodes", default="0-479", help="전이 행렬을 세는 episode (검증 episode 는 넣지 않는다)")
    ap.add_argument("--calib-episodes", default="480-489", help="세기 g 를 정하는 episode. 수치는 이것을 뺀 나머지에서 낸다. 비우면 g = 1 만")
    ap.add_argument("--out", default="")
    a = ap.parse_args()

    d = np.load(a.scores)
    options = [str(o) for o in d["options"]]
    K = len(options)
    lo, _, hi = a.train_episodes.partition("-")
    train_eps = set(range(int(lo), int(hi or lo) + 1))
    assert not (train_eps & set(d["episode"].tolist())), "검증 episode 가 전이 행렬에 들어가 있다"
    A, b0, p_train = learn(a.data, train_eps, K)

    def episode(e):
        m = d["episode"] == e
        assert (np.diff(d["t"][m]) == 1).all()
        return d["label"][m], d["logp"][m].astype(np.float64)

    def nll(q, y):
        return -np.log(np.maximum(q[np.arange(len(y)), y], 1e-12)).sum()

    eps = np.unique(d["episode"])
    calib, g, T = [], 1.0, 1.0
    if a.calib_episodes:
        lo, _, hi = a.calib_episodes.partition("-")
        calib = [e for e in eps if int(lo) <= e <= int(hi or lo)]
        eps = np.array([e for e in eps if e not in calib])
        grid = np.geomspace(0.02, 1.0, 40)
        g = float(grid[np.argmin([sum(nll(forward((softmax(lp) / p_train) ** x, A, b0), y) for y, lp in map(episode, calib)) for x in grid])])
        T = float(1 / grid[np.argmin([sum(nll(softmax(lp * x), y) for y, lp in map(episode, calib)) for x in grid])])   # VLM 확률 자체의 온도 (Guo et al. 2017)

    names = ["VLM 그대로", "VLM 그대로, 확률 보정", "최근 3 개 다수결 (1.5 초)", "최근 5 개 다수결 (2.5 초)", "최근 9 개 다수결 (4.5 초)",
             "순서 filter g=1 (과거만)", "순서 filter (과거만)", "미래까지 봄 (참고)"]
    rows = {k: ([], []) for k in names}
    labels = []
    for e in eps:
        y, lp = episode(e)
        p = softmax(lp)
        lik = p / p_train
        raw = p.argmax(axis=1)
        labels.append(y)
        for name, pred, prob in [("VLM 그대로", raw, p), ("VLM 그대로, 확률 보정", raw, softmax(lp / T)), ("최근 3 개 다수결 (1.5 초)", vote(raw, 3, K), None),
                                 ("최근 5 개 다수결 (2.5 초)", vote(raw, 5, K), None), ("최근 9 개 다수결 (4.5 초)", vote(raw, 9, K), None)]:
            rows[name][0].append(pred); rows[name][1].append(prob)
        for name, q in [("순서 filter g=1 (과거만)", forward(lik, A, b0)), ("순서 filter (과거만)", forward(lik ** g, A, b0)), ("미래까지 봄 (참고)", smooth(lik ** g, A, b0))]:
            rows[name][0].append(q.argmax(axis=1)); rows[name][1].append(q)

    n = sum(len(y) for y in labels)
    print(f"검증 episode {eps[0]}-{eps[-1]} ({len(eps)} 편), {n:,} 표본 (2 Hz, {n / HZ / 60:.0f} 분), 실제 구간 {sum(len(segments(y)[0]) for y in labels):,} 개")
    print(f"전이 행렬은 학습 episode {a.train_episodes} 의 label 에서 셈.  세기 g = {g:.3f}, VLM 확률 온도 T = {T:.2f}"
          + (f"  (episode {calib[0]}-{calib[-1]} 에서 정함, 수치에서는 뺌)" if calib else "  (보정 안 함)"))
    head = f"{'':30s}{'정확도':>7s}{'F1 평균':>8s}{'Edit':>7s}{'F1@50':>7s}{'구간 수 비율':>9s}{'늦음 (초)':>9s}{'90 %':>6s}{'못 냄':>6s}{'NLL':>7s}{'ECE':>6s}"
    print(head)
    res = {}
    for name, (preds, probs) in rows.items():
        r = measure(preds, probs if probs[0] is not None else None, labels, K)
        res[name] = r
        tail = f"{r['nll']:7.3f}{r['ece']:5.1f} %" if "nll" in r else f"{'-':>7s}{'-':>6s}"
        pad = 30 - sum(2 if ord(ch) > 0x1100 else 1 for ch in name)
        print(f"{name}{' ' * pad}{r['acc']:6.1f} %{r['f1']:6.1f} %{r['edit']:7.1f}{r['f1_50']:7.1f}{r['nseg']:9.2f}{r['delay']:9.1f}{r['delay90']:6.1f}{r['missed']:5.1f} %{tail}")
    base, filt = np.array(res["VLM 그대로"]["acc_ep"]), np.array(res["순서 filter (과거만)"]["acc_ep"])
    rng = np.random.default_rng(0)
    boot = [np.mean((filt - base)[rng.integers(0, len(eps), len(eps))]) for _ in range(5000)]
    print(f"episode 별 정확도 차이 (순서 filter - VLM 그대로): 평균 {np.mean(filt - base):+.2f} %p, 95 % 구간 [{np.percentile(boot, 2.5):+.2f}, {np.percentile(boot, 97.5):+.2f}] (episode 를 다시 뽑아 계산), "
          f"좋아진 episode {int((filt > base).sum())} / {len(eps)}")
    if a.out:
        json.dump(dict(g=g, T=T, calib=[int(e) for e in calib], test=[int(e) for e in eps], rows=res), open(a.out, "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
