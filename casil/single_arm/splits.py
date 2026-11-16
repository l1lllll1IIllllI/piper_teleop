"""촬영 테이크의 학습/검증/최종평가 분할 (2026-11-02, exp006 B).

원칙
- 분할 단위 = take.json 의 split_group (예: 같은 날·같은 사람·같은 조명 세션). 같은 그룹의 테이크는 모두 한 split.
  같은 동작을 연속으로 찍은 테이크는 서로 매우 비슷해서 테이크 단위로 나누면 검증·평가가 새는 것(누설)과 같다.
- 결정적: 그룹 순서 = sha256(seed:group) 정렬. 같은 입력이면 같은 결과.
- 최종평가(test) 고정: 처음 분할 때 test 그룹 목록을 frozen 파일로 쓰고, 이후 새 테이크가 늘어도 그 목록은 바꾸지 않는다.
  새 그룹은 train/val 로만 배정 (사용자가 new_test 로 명시할 때만 test 추가).
- QC 결과가 reject 인 테이크는 목록에 남기되 excluded 로 표시 (조용히 지우지 않음).
- 누설 검사: 한 그룹이 두 split 에 있는지, 같은 파일 내용(앞 1 MB + 크기 해시)이 다른 테이크 이름으로 중복됐는지.
"""
from __future__ import annotations
import hashlib, json, os
from casil.single_arm.video_io import find_takes


def _h(s):
    return hashlib.sha256(s.encode("utf-8")).hexdigest()


def content_key(take_dir):
    for name in ("rgb.mp4", "recording.bag"):
        p = os.path.join(take_dir, name)
        if os.path.exists(p):
            with open(p, "rb") as f:
                head = f.read(1 << 20)
            return hashlib.sha256(head).hexdigest() + f":{os.path.getsize(p)}"
    rd = os.path.join(take_dir, "rgb")
    if os.path.isdir(rd):
        fs = sorted(os.listdir(rd))
        if fs:
            with open(os.path.join(rd, fs[0]), "rb") as f:
                return hashlib.sha256(f.read()).hexdigest() + f":{len(fs)}"
    return None


def make_split(root, frozen_path, ratios=(0.6, 0.2, 0.2), seed=0, qc_status=None, new_test_groups=()):
    """qc_status: {take_dir: status} (없으면 QC 미실행으로 표시). 반환 dict, frozen 파일은 없을 때만 새로 씀."""
    takes = []
    for d in find_takes(root):
        m = json.load(open(os.path.join(d, "take.json"), encoding="utf-8"))
        takes.append(dict(dir=d, take_id=m.get("take_id"), group=m.get("split_group"), product=m.get("product"),
                          content=content_key(d), qc=(qc_status or {}).get(d, "not_run")))
    groups = sorted({t["group"] for t in takes if t["group"]}, key=lambda g: _h(f"{seed}:{g}"))
    frozen = None
    if os.path.exists(frozen_path):
        frozen = json.load(open(frozen_path, encoding="utf-8"))
    assign = {}
    if frozen is None:
        n = len(groups)
        n_test = int(round(ratios[2] * n)) if n >= 3 else 0
        n_val = int(round(ratios[1] * n)) if n >= 3 else 0
        test = groups[:n_test]
        for g in test:
            assign[g] = "test"
        for g in groups[n_test:n_test + n_val]:
            assign[g] = "val"
        for g in groups[n_test + n_val:]:
            assign[g] = "train"
        frozen = dict(test_groups=test, seed=seed, ratios=list(ratios), note="최종평가 그룹 — 이후 바꾸지 않음. 튜닝·모델 선택에 쓰지 말 것")
        if n >= 3:
            os.makedirs(os.path.dirname(os.path.abspath(frozen_path)), exist_ok=True)
            json.dump(frozen, open(frozen_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        else:
            frozen["note"] += " (그룹 3 개 미만 — test 를 만들지 않았고 frozen 파일도 쓰지 않음)"
    else:
        tg = set(frozen["test_groups"]) | set(new_test_groups)
        rest = [g for g in groups if g not in tg]
        r_val = ratios[1] / (ratios[0] + ratios[1])
        n_val = int(round(r_val * len(rest)))
        for g in groups:
            if g in tg:
                assign[g] = "test"
        for k, g in enumerate(rest):
            assign[g] = "val" if k < n_val else "train"
        if new_test_groups:
            frozen = dict(frozen, test_groups=sorted(tg))
            json.dump(frozen, open(frozen_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for t in takes:
        t["split"] = assign.get(t["group"], "unassigned")
        t["excluded"] = t["qc"] == "reject" or t["group"] is None
    leaks = []
    by_group = {}
    for t in takes:
        by_group.setdefault(t["group"], set()).add(t["split"])
    leaks += [f"그룹 {g} 가 여러 split: {sorted(s)}" for g, s in by_group.items() if len(s) > 1]
    seen = {}
    for t in takes:
        if t["content"] is None:
            continue
        if t["content"] in seen and seen[t["content"]]["dir"] != t["dir"]:
            o = seen[t["content"]]
            leaks.append(f"같은 파일 내용: {o['take_id']}({o['split']}) = {t['take_id']}({t['split']})")
        seen.setdefault(t["content"], t)
    missing_test = [g for g in frozen.get("test_groups", []) if g not in groups]
    return dict(takes=takes, groups={g: assign[g] for g in groups}, frozen=frozen, leaks=leaks,
                frozen_groups_missing_now=missing_test,
                counts={s: sum(1 for t in takes if t["split"] == s and not t["excluded"]) for s in ("train", "val", "test")})
