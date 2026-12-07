"""
작업 명세 (task spec): 조립 작업을 "무엇을, 어떤 순서로, 두 팔이 어떤 역할로" 하는지 적은 것

왜 (2026-12-01 에 정한 순서)
    최종 목표는 가구 설명서를 읽고 세 층을 수행하는 것이다:
        무엇을 하려는가 (지금 단계 알아채기) → 어디에 (잡을 곳, 소켓 축) → 어떻게 (그 로봇에 맞는 잡기 · 맞추기 · 조이기)
    세 층을 먼저 만들고, 설명서를 읽는 모델 (LLM) 은 나중에 붙인다. 그 사이의 약속이 이 명세다.
    지금은 사람이 쓰고 (아래 UTTER), 나중에는 모델이 같은 형식 (JSON) 으로 낸다 → 세 층은 바뀌지 않는다.

적는 것 / 적지 않는 것
    적는 것     부품, 받는 쪽, 단계의 종류와 순서, 끝나는 조건, 두 팔의 역할 (작업하는 팔 / 받쳐 주는 팔)
    적지 않는 것  손이나 Gripper 의 자세, 잡는 점의 좌표, 관절각, 속도 — 로봇과 장면에 따라 달라지므로 아래 층이 정한다
                 (공개 시연의 G1 은 한 번에 약 50 deg 씩, PiPER 는 J6 로 약 158 deg 씩, 사람은 손끝으로 굴려서 돌린다. 명세는 같다)

순서 규칙 (TaskSpec)
    start      작업 전 (0 번 이상)
    cycle      부품 하나마다 순서대로 하는 단계. repeat 번 반복
    between    위치를 다시 잡는 단계 (상판 돌리기 등). cycle 의 gaps 에 적은 자리에 0 번 이상, 순서 없이 끼어든다
    final      모든 반복이 끝난 뒤 순서대로

근거: 공개 데이터 BitRobot/G1_WBT_Dex1_Building-Children-Table (사람이 G1 을 원격 조작한 UTTER 조립 시연) 의 에피소드 0~9 에서
    위치 잡기 단계를 빼면 10 개 모두 (집기 → 끼우기 → 조이기) x 4 → 뒤집기 였고,
    위치 잡기 단계 (rotate table base, move to table) 는 조이기 → 집기, 집기 → 끼우기 사이에만 나왔다 (끼우기 → 조이기 사이에는 0 번).
    533 개 중 10 개만 본 것이다.
"""

import json
from dataclasses import asdict, dataclass

KINDS = ("idle", "pick", "insert", "screw", "reposition", "flip")


@dataclass(frozen=True)
class Step:
    name: str
    kind: str                 # KINDS 중 하나. "어떻게" 층이 이 값으로 동작을 고른다
    part: str = ""            # 다루는 부품
    receiver: str = ""        # 받는 쪽 (끼워지는 곳)
    done_when: str = ""       # 끝나는 조건 (물체 상태로 적는다)
    act: str = ""             # 작업하는 팔의 역할
    support: str = ""         # 받쳐 주는 팔의 역할 (없으면 빈 문자열)

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"{self.name}: kind '{self.kind}' 는 {KINDS} 중 하나여야 함")


@dataclass(frozen=True)
class TaskSpec:
    name: str
    cycle: tuple
    repeat: int
    start: tuple = ()
    between: tuple = ()
    gaps: tuple = ()          # between 단계가 끼어들 수 있는 자리. i = cycle[i] 의 바로 앞 (0 이면 반복과 반복 사이도 포함)
    final: tuple = ()

    def __post_init__(self):
        names = [s.name for s in self.steps()]
        if len(set(names)) != len(names):
            raise ValueError(f"단계 이름이 겹침: {names}")
        if self.repeat < 1 or not self.cycle:
            raise ValueError("cycle 이 비었거나 repeat < 1")
        if any(not 0 <= g < len(self.cycle) for g in self.gaps):
            raise ValueError(f"gaps {self.gaps} 가 cycle 범위 밖")

    def steps(self):
        return (*self.start, *self.cycle, *self.between, *self.final)

    def to_json(self):
        return json.dumps(asdict(self), ensure_ascii=False, indent=2)

    @staticmethod
    def from_json(text):
        d = json.loads(text)
        st = lambda key: tuple(Step(**x) for x in d.get(key, ()))
        return TaskSpec(name=d["name"], cycle=st("cycle"), repeat=int(d["repeat"]), start=st("start"), between=st("between"),
                        gaps=tuple(d.get("gaps", ())), final=st("final"))


def automaton(spec):
    """
    명세의 순서 규칙을 상태 기계로 푼다 → (states, allowed, initial)

        states    [(단계 이름, 몇 번째 반복)] — 반복에 속하지 않는 단계는 반복 번호 −1 (start), repeat (final)
        allowed   allowed[i][j] = True 면 상태 i 다음에 j 가 올 수 있음 (제자리 포함)
        initial   처음에 있을 수 있는 상태 번호들

    되돌아가는 전이는 없다 (조인 다리를 다시 끼우는 일은 없다고 봄) → "지금 몇 번째 부품인지" 가 상태에 들어 있다.
    """

    states, allowed_pairs = [], []
    add = lambda name, rep: (states.append((name, rep)), len(states) - 1)[1]

    def link(src, dst):
        allowed_pairs.extend((a, b) for a in src for b in dst)

    prev = []                                     # 바로 앞 단계의 상태들 (여기서 다음으로 넘어감)
    initial = []
    for s in spec.start:
        i = add(s.name, -1)
        link(prev, [i])
        initial.append(i)                         # start 단계는 건너뛰어도 됨
        prev = [i]
    for r in range(spec.repeat):
        for k, s in enumerate(spec.cycle):
            if k in spec.gaps and spec.between:
                grp = [add(b.name, r) for b in spec.between]
                link(prev, grp)
                link(grp, grp)                    # 위치 잡기 단계끼리는 순서 없이 오갈 수 있음
                prev = prev + grp                 # 건너뛰어도 됨
                if r == 0 and k == 0:
                    initial.extend(grp)
            i = add(s.name, r)
            link(prev, [i])
            if r == 0 and k == 0:
                initial.append(i)
            prev = [i]
    for s in spec.final:
        i = add(s.name, spec.repeat)
        link(prev, [i])
        prev = [i]

    n = len(states)
    allowed = [[i == j for j in range(n)] for i in range(n)]
    for a, b in allowed_pairs:
        allowed[a][b] = True
    return states, allowed, sorted(set(initial))


def accepts(spec, names):
    """단계 이름의 나열 (같은 이름이 이어지면 한 단계) 이 명세의 순서 규칙에 맞는가"""

    states, allowed, initial = automaton(spec)
    cur = {i for i in initial if states[i][0] == names[0]} if names else set()
    for nm in names[1:]:
        cur = {j for i in cur for j in range(len(states)) if allowed[i][j] and states[j][0] == nm}
        if not cur:
            return False
    last = (spec.final or spec.cycle)[-1].name
    return any(states[i][0] == last and states[i][1] >= spec.repeat - (0 if spec.final else 1) for i in cur)


# IKEA UTTER: 상판 1 + 돌려 끼우는 다리 4. 사람이 쓴 명세 (설명서를 읽는 모델이 내야 할 것의 기준)
# 두 팔의 역할은 설계 의도다. 공개 시연에서 끼우는 동안 두 손이 함께 쥐고 있는 시간이 67 %, 조이는 동안 왼손은 94 % 쥐고 있었다
# (에피소드 0~9, 손 벌림 값 기준). 왼손이 무엇을 쥐고 있는지는 영상으로 확인하지 않았다.
UTTER = TaskSpec(
    name="ikea_utter",
    start=(Step("start", "idle"),),
    cycle=(
        Step("pick_leg", "pick", part="leg", done_when="다리가 들려 있음",
             act="다리를 집는다"),
        Step("insert_leg", "insert", part="leg", receiver="socket", done_when="다리 나사 끝이 소켓에 물림",
             act="다리 축을 소켓 축에 맞춰 넣는다", support="상판이 밀리지 않게 잡는다"),
        Step("tighten_leg", "screw", part="leg", receiver="socket", done_when="소켓 위로 드러난 나사산이 없음",
             act="다리를 축 둘레로 돌린다 (놓고 다시 잡기 반복)", support="상판이 따라 돌지 않게 잡는다"),
    ),
    repeat=4,
    between=(
        Step("rotate_base", "reposition", part="top", done_when="다음 빈 소켓이 작업 위치에 옴", act="상판을 돌린다"),
        Step("move_to_table", "reposition", done_when="작업 위치에 섬", act="작업대 쪽으로 옮겨 간다"),
    ),
    gaps=(0, 1),              # 집기 앞 (= 조이기와 다음 집기 사이), 집기와 끼우기 사이
    final=(Step("flip_table", "flip", part="table", done_when="탁자가 바로 섬", act="뒤집는다", support="함께 든다"),),
)
