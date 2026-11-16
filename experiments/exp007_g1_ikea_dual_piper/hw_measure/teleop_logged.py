"""원본 teleop 을 그대로 돌리면서 PiPER 팔의 100 Hz 명령·실제 관절각을 기록 (수동 측정, 2026-11-16).

- 원본 teleop.py 의 main() 을 그대로 부른다 (인자도 원본 것 그대로 — 이 스크립트 인자 --log-out 만 먼저 떼어 냄).
- 바뀌는 것은 PiPER 팔 객체의 100 Hz 루프가 rt_hooks.HookedLoopMixin 이 되는 것 하나 — 필터·보정 없이 기록만 하며,
  이때 보내는 값은 원본 루프와 같다 (tests/test_teleop_sim.py: test_hooked_loop_tick_matches_sim_tick_with_and_without_hooks).
  즉 로봇은 평소 원본 teleop 과 똑같이 움직이고, 추가로 '명령 − 실제' 가 남는다. 원본 파일은 고치지 않는다 (같은 프로세스 안에서
  teleop.make_arm 을 잠깐 감쌌다가 끝나면 되돌림).
- 끝날 때 (원본 종료 키·Ctrl+C·예외) 기록을 --log-out 에 저장. 분석: python analyze_measure.py teleop <파일>
- ⚠️ 작성자는 실기·실제 카메라로 돌려 본 적 없음 (이 PC 에 RealSense·CAN 없음). 원본 teleop 이 도는 Linux PC 에서 원본과 같은 방식으로 실행.

예:  python teleop_logged.py --log-out runs/teleop_log_001.npz --arms left
     (그 뒤 인자는 원본 teleop.py 와 같음: --dry-run, --piper-can, --max-vel ...)
선택 --comp wrist (2026-11-16 추가, 기본 none): PiPER 로 보내는 값에만 손목 보정 (wrist_response.py --comp wrist 와 같은 값). 이때는 원본과 다른 값을 보낸다.
"""
from __future__ import annotations

import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hw_common as H  # noqa: E402


def split_args(argv):
    """(이 스크립트 인자, 원본에 넘길 인자). --log-out PATH, --note TEXT, --comp none|wrist 만 떼어 냄."""
    mine, rest, i = {}, [], 0
    while i < len(argv):
        if argv[i] in ("--log-out", "--note", "--comp") and i + 1 < len(argv):
            mine[argv[i][2:].replace("-", "_")] = argv[i + 1]
            i += 2
        else:
            rest.append(argv[i])
            i += 1
    return mine, rest


def make_wrist_comp(arm):
    """wrist_response.py --comp wrist 와 같은 손목 보정 (손목 세 관절, 비례 4, 한도 4°, 적분 없음 — 시뮬에서 고른 값, 실기 손목 시험 003 에서 이상 없음)."""
    from casil.teleop_sim.servo_comp import EncoderCompensator
    return EncoderCompensator(joints=(3, 4, 5), kp=4.0, ki=0.0, lim_deg=4.0, dt=arm.command_dt, q_min=arm.joint_min, q_max=arm.joint_max)


def install_logging(T, store, comp="none"):
    """T.make_arm 을 감싸 PiPER 팔을 기록 자리 클래스로 바꾼다 (객체·상태는 그대로, 클래스만). 되돌리는 함수를 반환.
    comp='wrist' 면 서보로 보내는 값에만 손목 보정을 더한다 (q_cmd·원본 teleop 의 계산은 그대로). 기본 'none' = 원본과 같은 값을 보냄."""
    from casil.teleop_sim.rt_hooks import HookedLoopMixin
    assert comp in ("none", "wrist"), comp
    orig = T.make_arm

    def make_arm(robot, args):
        arm = orig(robot, args)
        if robot == "piper":
            base = type(arm)
            arm.__class__ = type("Logged" + base.__name__, (HookedLoopMixin, base), {})
            arm.hook_setup(None, make_wrist_comp(arm) if comp == "wrist" else None, log=True)
            store.append(arm)
        return arm

    T.make_arm = make_arm

    def restore():
        T.make_arm = orig
    return restore


def dump(store, path, meta):
    arrays, names = {}, []
    for k, arm in enumerate(store):
        L = arm.log_arrays()
        name = f"piper{k}_{getattr(arm, 'can_name', '')}".rstrip("_")
        names.append(name)
        arrays.update({f"{name}_t": L["t"], f"{name}_gap": L["gap"], f"{name}_q_cmd": L["q_cmd"], f"{name}_q_send": L["q_send"], f"{name}_q_meas": L["q_meas"]})
        meta.setdefault("timing", {})[name] = arm.timing_summary()
        if arm.send_comp is not None:
            meta.setdefault("comp_summary", {})[name] = arm.send_comp.summary()
    meta["arms"] = names
    H.save_record(path, meta, **arrays)
    counts = ", ".join("%s: %d 주기" % (n, len(arrays[n + "_t"])) for n in names)
    print(f"기록 저장: {path}  ({counts})")


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    mine, rest = split_args(argv)
    if "log_out" not in mine:
        raise SystemExit("--log-out PATH 가 필요합니다 (원본 teleop 인자는 그 뒤에 그대로)")
    comp = mine.get("comp", "none")
    if comp not in ("none", "wrist"):
        raise SystemExit("--comp 는 none 또는 wrist")
    H.refuse_overwrite(mine["log_out"])
    up = H.load_upstream(real_tracker=True)
    T = up.teleop
    store = []
    restore = install_logging(T, store, comp=comp)
    if comp == "wrist":
        print("[teleop_logged] PiPER 손목 세 관절에 보정 켬 (보내는 값만 바뀜, 한도 ±4°). 이상한 소리·떨림이 나면 x (비상정지) 또는 q")
    meta = dict(script="teleop_logged.py", upstream_args=rest, note=mine.get("note", ""), comp=comp, started=time.strftime("%Y-%m-%d %H:%M:%S"))
    old_argv = sys.argv
    sys.argv = ["teleop.py"] + rest
    reason = "done"
    try:
        T.main()
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    except SystemExit as e:
        reason = f"SystemExit {e.code}"
    except Exception as e:                                    # 기록은 남기고 예외는 다시 올림
        reason = f"error: {type(e).__name__}: {e}"
        raise
    finally:
        sys.argv = old_argv
        restore()
        meta["reason"] = reason
        if store:
            dump(store, mine["log_out"], meta)
        else:
            print("PiPER 팔이 만들어지지 않아 기록 없음")


if __name__ == "__main__":
    main()
