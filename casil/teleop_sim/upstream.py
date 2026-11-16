"""piper_teleop 원본 모듈 불러오기 (수정 없이).

- 위치: 환경변수 CASIL_PIPER_TELEOP, 없으면 <작업폴더>/external/piper_teleop_src/piper_teleop-main
- teleop.py 는 human_tracker (mediapipe.solutions + pyrealsense2) 를 모듈 첫 줄에서 import 한다. 시뮬에서는 카메라를 쓰지 않으므로
  human_tracker 자리에 '부르면 실패하는' 대역 모듈을 넣는다 (ArmTeleop·StreamingArm·IK·안전 검사 코드는 원본 그대로 실행).
- 손 상태(HumanState)는 원본 human_tracker.HumanState 와 같은 필드의 데이터클래스를 여기서 정의 (원본 파일은 import 불가).
"""
from __future__ import annotations

import hashlib
import importlib
import os
import sys
import types
from dataclasses import dataclass, field

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))      # casil/
DEFAULT_DIR = os.path.join(os.path.dirname(_ROOT), "external", "piper_teleop_src", "piper_teleop-main")
FILES = ("arm_base.py", "piper_kin.py", "piper_arm.py", "milly_kin.py", "milly_arm.py", "teleop.py",
         "human_tracker.py", "MILLY.urdf", "README.md")
SOURCE = "https://github.com/l1lllll1IIllllI/piper_teleop (main, pushed 2026-11-08T10:05:08Z, 라이선스 파일 없음)"


def upstream_dir() -> str:
    d = os.environ.get("CASIL_PIPER_TELEOP", DEFAULT_DIR)
    if not os.path.isfile(os.path.join(d, "teleop.py")):
        raise FileNotFoundError(f"piper_teleop 원본이 없음: {d} (CASIL_PIPER_TELEOP 로 지정)")
    return d


def fingerprint() -> dict:
    d = upstream_dir()
    out = {}
    for f in FILES:
        p = os.path.join(d, f)
        if os.path.isfile(p):
            with open(p, "rb") as fh:
                out[f] = hashlib.sha256(fh.read()).hexdigest()
    return out


@dataclass
class HumanState:
    """human_tracker.HumanState 와 같은 필드 (ArmTeleop 가 읽는 것)."""
    t: float = 0.0
    hand_valid: bool = False
    palm: np.ndarray = None
    R_hand: np.ndarray = None
    grip_ratio: float = None
    arm_valid: bool = False
    shoulder: np.ndarray = None
    elbow: np.ndarray = None
    wrist: np.ndarray = None
    hand_vec: np.ndarray = None
    wrist_ang: np.ndarray = None
    pose_landmarks: object = None
    hand_landmarks: object = None
    palm_px: tuple = None
    palm_cam: np.ndarray = None
    R_hand_cam: np.ndarray = None
    msg: str = ""
    extra: dict = field(default_factory=dict)


class _NoTracker:
    def __init__(self, *a, **k):
        raise RuntimeError("시뮬 모드: 카메라 추적기(HumanTracker)는 쓰지 않음")


_cache = None


def load():
    """원본 모듈 네임스페이스 반환: .teleop .arm_base .piper_kin"""
    global _cache
    if _cache is not None:
        return _cache
    d = upstream_dir()
    if "human_tracker" not in sys.modules:
        stub = types.ModuleType("human_tracker")
        stub.HumanTracker = _NoTracker
        stub.HumanState = HumanState
        sys.modules["human_tracker"] = stub
    if d not in sys.path:
        sys.path.insert(0, d)
    ns = types.SimpleNamespace(
        arm_base=importlib.import_module("arm_base"),
        piper_kin=importlib.import_module("piper_kin"),
        teleop=importlib.import_module("teleop"),
        dir=d,
    )
    for name in ("arm_base", "piper_kin", "teleop"):
        f = os.path.abspath(getattr(ns, name).__file__)
        assert f.startswith(os.path.abspath(d)), f"{name} 가 다른 곳에서 import 됨: {f}"
    _cache = ns
    return ns
