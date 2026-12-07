"""작업 명세 (task_spec.py) 의 순서 규칙"""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import task_spec as TS   # noqa: E402

P, I, T, R, M, F = "pick_leg", "insert_leg", "tighten_leg", "rotate_base", "move_to_table", "flip_table"
# 공개 데이터 (BitRobot G1 UTTER 시연) 에피소드 0, 1 의 단계 순서를 그대로 옮긴 것
EP0 = ["start", M, P, I, T, R, P, I, T, R, M, P, I, T, P, M, R, I, T, F]
EP1 = ["start", M, P, I, T, R, P, R, I, T, R, M, P, M, I, T, R, M, P, M, R, M, I, T, F]


def test_utter_accepts_demonstrated_orders():
    assert TS.accepts(TS.UTTER, EP0)
    assert TS.accepts(TS.UTTER, EP1)
    assert TS.accepts(TS.UTTER, [P, I, T] * 4 + [F])                 # start 와 위치 잡기 단계는 없어도 됨


@pytest.mark.parametrize("bad", [
    ["start", P, T, P, I, T, P, I, T, P, I, T, F],                   # 끼우지 않고 조임
    ["start"] + [P, I, T] * 3 + [F],                                 # 다리 3 개만
    ["start"] + [P, I, T] * 5 + [F],                                 # 다리 5 개
    ["start", P, I, R, T] + [P, I, T] * 3 + [F],                     # 끼우기와 조이기 사이에 상판을 돌림
    ["start"] + [P, I, T] * 4,                                       # 뒤집지 않고 끝
])
def test_utter_rejects_wrong_orders(bad):
    assert not TS.accepts(TS.UTTER, bad)


def test_automaton_never_goes_back_to_an_earlier_part():
    states, allowed, initial = TS.automaton(TS.UTTER)
    assert ("start", -1) in [states[i] for i in initial] and ("pick_leg", 0) in [states[i] for i in initial]
    for i, row in enumerate(allowed):
        assert row[i]
        for j, ok in enumerate(row):
            if ok:
                assert states[j][1] >= states[i][1], (states[i], states[j])
    assert sum(1 for n, _ in states if n == "tighten_leg") == 4


def test_json_round_trip_and_validation():
    assert TS.TaskSpec.from_json(TS.UTTER.to_json()) == TS.UTTER
    with pytest.raises(ValueError):
        TS.Step("x", "weld")
    with pytest.raises(ValueError):
        TS.TaskSpec("t", cycle=(TS.Step("a", "pick"), TS.Step("a", "insert")), repeat=1)
