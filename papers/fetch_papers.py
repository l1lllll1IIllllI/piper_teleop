"""
찾은 논문 목록 (notes/*.json) 을 하나로 합치고, 원문 PDF 를 pdf/ 에 받는다

    python3 -I fetch_papers.py merge                  # notes/*.json → index.json (중복 제거)
    python3 -I fetch_papers.py fetch [--min-rel 1]    # index.json 의 논문을 받는다 (이미 받은 것은 건너뜀)
    python3 -I fetch_papers.py check                  # 받은 PDF 의 첫 쪽에 제목이 있는지 확인
    python3 -I fetch_papers.py readme                 # README.md (목록) 를 쓴다

받는 곳은 논문을 싣는 곳만 (ALLOWED). 그 밖의 주소는 받지 않고 목록에 "직접 받아야 함" 으로 남긴다.
arXiv 는 요청 사이를 3 s 띄운다.
"""

import glob
import json
import os
import re
import subprocess
import sys
import time
import urllib.parse
import urllib.request

ROOT = os.path.dirname(os.path.abspath(__file__))
NOTES, PDF, INDEX = os.path.join(ROOT, "notes"), os.path.join(ROOT, "pdf"), os.path.join(ROOT, "index.json")
OWNED = "/home/user/woo/teleop"                 # 사용자가 이미 모아 둔 논문
ALLOWED = ("arxiv.org", "openreview.net", "proceedings.mlr.press", "roboticsproceedings.org", "www.roboticsproceedings.org",
           "openaccess.thecvf.com", "proceedings.neurips.cc", "papers.nips.cc", "aclanthology.org", "publications.idiap.ch")
AGENT = "paper-fetch/1.0"
TOPIC_NAME = dict(shared_autonomy="교시 보조 (shared autonomy)", vision_teleop="비전 · 저가 teleoperation 과 데이터", assembly="가구 · 긴 조립",
                  vla_precision="VLA / VLM 과 정밀 접촉 작업", human_video="사람 영상 → 로봇 데이터", compliance_force="접촉 · 힘 · compliance")


def norm_title(s):
    return re.sub(r"[^a-z0-9]+", " ", (s or "").lower()).strip()


def norm_arxiv(s):
    if not s:
        return None
    m = re.search(r"(\d{4}\.\d{4,5})", str(s))
    return m.group(1) if m else None


def slug(item):
    name = re.sub(r"[^A-Za-z]", "", (item.get("first_author") or "Anon").split(",")[0].split()[-1]) or "Anon"
    words = [w for w in re.sub(r"[^A-Za-z0-9 ]", " ", item["title"]).split()][:8]
    return f"{item.get('year') or 0}_{name}_{'_'.join(words)}"[:90]


def merge():
    merged, order = {}, []
    for path in sorted(glob.glob(os.path.join(NOTES, "*.json"))):
        topic = os.path.splitext(os.path.basename(path))[0]
        try:
            items = json.load(open(path, encoding="utf-8"))
        except Exception as e:                                      # 아직 쓰는 중이거나 깨진 파일
            print(f"[merge] {topic}: 읽지 못함 ({e})")
            continue
        for it in items:
            if not isinstance(it, dict) or not it.get("title"):
                continue
            aid = norm_arxiv(it.get("arxiv_id"))
            key = aid or norm_title(it["title"])
            for k, v in merged.items():                             # 제목이 같으면 같은 논문 (한쪽에만 arXiv 번호가 있을 수 있다)
                if norm_title(v["title"]) == norm_title(it["title"]):
                    key = k
                    break
            if key not in merged:
                merged[key] = dict(title=it["title"].strip(), first_author=it.get("first_author"), year=it.get("year"), venue=it.get("venue"),
                                   venue_verified=bool(it.get("venue_verified")), venue_source=it.get("venue_source"), arxiv_id=aid,
                                   pdf_url=it.get("pdf_url"), project_url=it.get("project_url"), code_url=it.get("code_url"),
                                   relevance=0, topics=[], summary=it.get("summary"), detail={})
                order.append(key)
            m = merged[key]
            m["relevance"] = max(m["relevance"], int(it.get("relevance") or 1))
            m["topics"].append(topic)
            m["detail"][topic] = {k: v for k, v in it.items() if k not in m or k == "summary"}
            for f in ("arxiv_id", "pdf_url", "project_url", "code_url", "venue_source"):
                if not m.get(f) and it.get(f):
                    m[f] = norm_arxiv(it[f]) if f == "arxiv_id" else it[f]
            if it.get("venue_verified") and not m["venue_verified"]:
                m["venue"], m["venue_verified"], m["venue_source"] = it.get("venue"), True, it.get("venue_source")
    old = {}
    if os.path.exists(INDEX):
        old = {x["key"]: x for x in json.load(open(INDEX, encoding="utf-8"))}
    out = []
    for key in order:
        m = merged[key]
        m["key"] = key
        m["file"] = old.get(key, {}).get("file")
        m["status"] = old.get(key, {}).get("status")
        m["title_check"] = old.get(key, {}).get("title_check")
        out.append(m)
    json.dump(out, open(INDEX, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    by_topic = {}
    for m in out:
        for t in m["topics"]:
            by_topic[t] = by_topic.get(t, 0) + 1
    print(f"[merge] 논문 {len(out)} 편 (arXiv 번호 있음 {sum(1 for m in out if m['arxiv_id'])}), 분야별 {by_topic}")
    print(f"[merge] 관련도 3: {sum(1 for m in out if m['relevance'] == 3)}, 2: {sum(1 for m in out if m['relevance'] == 2)}, 1: {sum(1 for m in out if m['relevance'] <= 1)}")


def owned_files():
    return {norm_title(os.path.splitext(f)[0]): os.path.join(OWNED, f) for f in os.listdir(OWNED) if f.lower().endswith(".pdf")} if os.path.isdir(OWNED) else {}


def is_pdf(path):
    try:
        with open(path, "rb") as f:
            return f.read(5) == b"%PDF-" and os.path.getsize(path) > 20_000
    except OSError:
        return False


def download(url, dest):
    req = urllib.request.Request(url, headers={"User-Agent": AGENT})
    with urllib.request.urlopen(req, timeout=90) as r, open(dest + ".part", "wb") as f:
        while True:
            chunk = r.read(1 << 16)
            if not chunk:
                break
            f.write(chunk)
    if not is_pdf(dest + ".part"):
        os.remove(dest + ".part")
        raise ValueError("PDF 가 아님")
    os.replace(dest + ".part", dest)


def fetch(min_rel):
    items = json.load(open(INDEX, encoding="utf-8"))
    owned = owned_files()
    todo = [m for m in items if m["relevance"] >= min_rel]
    t0, done, got, size = time.time(), 0, 0, 0
    for m in todo:
        done += 1
        dest = os.path.join(PDF, slug(m) + ".pdf")
        if m.get("file") and is_pdf(m["file"]):
            continue
        if is_pdf(dest):
            m["file"], m["status"] = dest, "받음"
            continue
        tw = [w for w in norm_title(m["title"]).split() if len(w) > 2]
        hit = [p for t, p in owned.items() if len(t) > 12 and (t in norm_title(m["title"]) or norm_title(m["title"]) in t
                                                                or sum(1 for w in tw if w in t.split()) >= 0.85 * max(len(tw), 1))]
        if hit:
            m["file"], m["status"] = hit[0], "이미 있음"
            continue
        if m.get("arxiv_id"):
            url = f"https://arxiv.org/pdf/{m['arxiv_id']}"
        elif m.get("pdf_url") and urllib.parse.urlparse(m["pdf_url"]).hostname in ALLOWED:
            url = m["pdf_url"]
        else:
            m["status"] = "직접 받아야 함 (arXiv 에 없음)"
            continue
        try:
            download(url, dest)
            m["file"], m["status"] = dest, "받음"
            got += 1
            size += os.path.getsize(dest)
        except Exception as e:
            m["status"] = f"실패: {type(e).__name__} {e}"[:120]
        el = time.time() - t0
        print(f"[fetch] {done:3d}/{len(todo)}  걸린 {el / 60:4.1f} 분  남은 약 {el / done * (len(todo) - done) / 60:4.1f} 분  받은 {got} 편 {size / 1e6:6.0f} MB  {m['status'][:20]:20s} {m['title'][:60]}", flush=True)
        json.dump(items, open(INDEX, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        time.sleep(3.0)
    json.dump(items, open(INDEX, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    st = {}
    for m in todo:
        st[(m.get("status") or "?")[:14]] = st.get((m.get("status") or "?")[:14], 0) + 1
    print(f"[fetch] 끝: {st}")


def check():
    items = json.load(open(INDEX, encoding="utf-8"))
    bad = 0
    for m in items:
        if not m.get("file") or not os.path.exists(m["file"]):
            continue
        try:
            text = subprocess.run(["pdftotext", "-l", "2", m["file"], "-"], capture_output=True, timeout=60).stdout.decode("utf-8", "ignore")
        except Exception:
            text = ""
        page = norm_title(text)
        words = [w for w in norm_title(m["title"]).split() if len(w) > 2]
        hit = sum(1 for w in words if w in page) / max(len(words), 1)
        m["title_check"] = round(hit, 2)
        if hit < 0.7:
            bad += 1
            print(f"[check] 제목이 안 맞음 ({hit:.2f}): {m['title'][:70]}  ←  {os.path.basename(m['file'])}")
    json.dump(items, open(INDEX, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[check] 받은 것 {sum(1 for m in items if m.get('file'))} 편 가운데 제목이 안 맞는 것 {bad} 편")


def readme():
    items = json.load(open(INDEX, encoding="utf-8"))
    L = ["# 관련 논문 모음 (2026-12-06)", "",
         "비전 교시 · 교시 보조 · 긴 조립 연구의 방향을 다시 잡으려고 모은 논문입니다. 원문은 `pdf/` 에 받습니다 (이미 `woo/teleop/` 에 있던 것은 그 위치를 적었습니다).",
         "", "**원문 PDF 와 거기서 뽑은 글자 (`pdf/`, `txt/`) 는 저작권과 용량 때문에 저장소에 올리지 않습니다.** 아래 표의 PDF 링크는 `python3 -I fetch_papers.py fetch` 로 받은 뒤에 열립니다. "
         "분야별 메모는 `notes/`, 가장 가까운 36 편의 비교표는 `compare.html` (만드는 것: `build_compare.py`) 입니다.",
         "", "- 학회는 논문 페이지 · arXiv 의 Comments · 학회 사이트에서 확인한 것만 적고, 확인하지 못한 것은 `(미확인)` 을 붙였습니다.",
         "- 관련도: 3 = 꼭 읽을 것, 2 = 관련 있음, 1 = 배경.", "- 목록을 다시 만들려면 `python3 -I fetch_papers.py merge && python3 -I fetch_papers.py fetch && python3 -I fetch_papers.py readme`.", ""]
    L.append(f"모두 {len(items)} 편, 원문이 있는 것 {sum(1 for m in items if m.get('file'))} 편.")
    L.append("")
    for topic, name in TOPIC_NAME.items():
        sub = sorted([m for m in items if m["topics"] and m["topics"][0] == topic], key=lambda m: (-m["relevance"], -(int(m.get("year") or 0))))
        if not sub:
            continue
        L += [f"## {name} ({len(sub)} 편)", "", "| 관련도 | 논문 | 학회 | 코드 | 원문 |", "|---|---|---|---|---|"]
        for m in sub:
            venue = (m.get("venue") or "?") + ("" if m.get("venue_verified") else " (미확인)")
            code = f"[코드]({m['code_url']})" if m.get("code_url") else "-"
            if m.get("file"):
                rel = os.path.relpath(m["file"], ROOT) if m["file"].startswith(ROOT) else m["file"]
                src = f"[PDF]({urllib.parse.quote(rel)})" if m["file"].startswith(ROOT) else f"`{rel}`"
            else:
                src = m.get("status") or "-"
            link = f"https://arxiv.org/abs/{m['arxiv_id']}" if m.get("arxiv_id") else (m.get("project_url") or m.get("pdf_url") or "")
            title = f"[{m['title']}]({link})" if link else m["title"]
            L.append(f"| {m['relevance']} | {title} — {m.get('first_author') or '?'} {m.get('year') or ''} | {venue} | {code} | {src} |")
        L.append("")
    open(os.path.join(ROOT, "README.md"), "w", encoding="utf-8").write("\n".join(L))
    print(f"[readme] {os.path.join(ROOT, 'README.md')}")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "merge":
        merge()
    elif cmd == "fetch":
        fetch(int(sys.argv[sys.argv.index("--min-rel") + 1]) if "--min-rel" in sys.argv else 1)
    elif cmd == "check":
        check()
    elif cmd == "readme":
        readme()
    else:
        print(__doc__)
