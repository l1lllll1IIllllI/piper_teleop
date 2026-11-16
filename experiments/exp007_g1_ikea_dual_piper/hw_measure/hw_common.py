"""실물 측정 스크립트 공통 (2026-11-16). 저장·덮어쓰기 거부·움직임 확인·다리 끝 계산.

원칙: 실제 Piper 를 움직이는 경로는 사용자가 '--backend hw' 와 확인 입력을 둘 다 줄 때만 열린다. 이 대화(작성자)는 hw 경로를 한 번도 돌리지 않았다.
"""
from __future__ import annotations

import json
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))   # casil 프로젝트 뿌리 (casil 패키지가 있는 곳)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)


def refuse_overwrite(path):
    if os.path.exists(path):
        raise SystemExit(f"이미 있음 (덮어쓰지 않음): {path}")
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)


def save_record(path, meta: dict, **arrays):
    """npz 하나에 배열과 meta(JSON 문자열)를 함께 저장. meta 는 사람이 읽을 수 있게 같은 이름 .json 으로도 남긴다."""
    meta = dict(meta, saved_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    np.savez_compressed(path, meta=np.array(json.dumps(meta, ensure_ascii=False, default=_jsonable)), **arrays)
    with open(os.path.splitext(path)[0] + ".json", "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1, default=_jsonable)


def load_record(path):
    Z = np.load(path, allow_pickle=False)
    meta = json.loads(str(Z["meta"]))
    return meta, {k: Z[k] for k in Z.files if k != "meta"}


def _jsonable(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, np.bool_):
        return bool(x)
    return str(x)


def confirm_motion(lines, word="MOVE", input_fn=input):
    """실기 움직임 전 확인. 사용자가 정확히 word 를 입력해야 True."""
    print("\n" + "=" * 70)
    for s in lines:
        print("  " + s)
    print("=" * 70)
    ans = input_fn(f"계속하려면 {word} 를 입력하세요 (그 밖의 입력은 취소): ").strip()
    return ans == word


def load_upstream(real_tracker=False):
    """원본 모듈 (casil.teleop_sim.upstream.load). real_tracker=True 면 진짜 human_tracker (RealSense·MediaPipe) 를 먼저 import 한다 —
    load() 는 human_tracker 가 아직 없을 때만 '부르면 실패하는' 대역을 넣기 때문. 원본 위치는 환경변수 CASIL_PIPER_TELEOP 로 바꿀 수 있음."""
    from casil.teleop_sim import upstream
    if real_tracker and "human_tracker" not in sys.modules:
        d = upstream.upstream_dir()
        if d not in sys.path:
            sys.path.insert(0, d)
        try:
            import human_tracker  # noqa: F401  (원본 파일 그대로)
        except ImportError as e:
            raise SystemExit(f"원본 human_tracker 를 불러오지 못함 ({e}). pyrealsense2·mediapipe 가 설치된 PC 에서 실행하세요.")
    elif real_tracker and getattr(sys.modules["human_tracker"].HumanTracker, "__name__", "") == "_NoTracker":
        raise SystemExit("human_tracker 대역이 이미 들어와 있음 — 이 스크립트를 새 프로세스로 실행하세요.")
    return upstream.load()


def piper_kin():
    """원본 piper_kin (실제 Piper DH). 다리 끝 오차 환산에 씀."""
    from casil.teleop_sim.upstream import load
    up = load()
    return up.piper_kin


def tip_points(K, Q, tcp, o_tool):
    """Q (n, 6) 관절각 → 툴 좌표 점 o_tool 의 base 좌표 (n, 3)."""
    o = np.asarray(o_tool, float)
    out = np.empty((len(Q), 3))
    for i, q in enumerate(Q):
        T = K.fk(q, tcp)
        out[i] = T[:3, 3] + T[:3, :3] @ o
    return out


def pct(v, ps=(50, 95, 99)):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if v.size == 0:
        return {f"p{p}": None for p in ps} | {"max": None, "n": 0}
    return {f"p{p}": float(np.percentile(v, p)) for p in ps} | {"max": float(v.max()), "n": int(v.size)}
