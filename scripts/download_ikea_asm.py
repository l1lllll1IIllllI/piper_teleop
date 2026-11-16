"""IKEA-ASM 공개 데이터 받기 (CC BY-NC 4.0, https://ikeaasm.github.io/). 2026-11-16.

zip 을 통째로 받지 않고, 원격 zip 목차를 읽어 필요한 파일만 HTTP Range 로 받아 바로 풉니다(CRC 확인).
- action_annotations.zip : 통째로 받아 풂 (작음)
- pose_annotations.zip   : 통째로 받아 zip 그대로 둠 (작은 json 이 약 600만 개라 풀지 않음. zipfile 로 바로 읽음)
- ikea_asm_dataset_RGB_top.zip : 위 카메라(dev3) 컬러 영상 avi, 가구 순서대로
- ikea_asm_dataset_depth.zip   : 위 카메라(dev3) depth 영상 avi, 가구 순서대로
camera_params.zip 은 이전에 받아 둠.

    python scripts/download_ikea_asm.py [--out datasets/public/ikea_asm] [--only action,pose,video] [--furniture Lack_Side_Table,...]
            [--min-free-gb 20] [--limit N] [--dry-run]

- 이미 있고 크기가 같은 파일은 건너뜀 (다시 실행하면 이어 받기).
- 받은 파일마다 _download_log.jsonl 에 한 줄 (경로, 크기, CRC 일치, sha256, 시간).
- 남은 디스크가 --min-free-gb 보다 적어지면 멈춤.
- Google Drive 다운로드 한도(Quota exceeded)에 걸리면 한도를 우회하지 않고 --quota-wait-min 분 기다렸다 같은 파일부터 다시 시도.
  (2026-11-16 실제로 걸림: 작은 Range 는 되고 64 MB 이상 요청과 통째 받기는 HTML 한도 화면)
"""
import argparse
import hashlib
import json
import os
import shutil
import sys
import time
import zlib

import requests
from remotezip import RemoteZip

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IDS = {
    "action": "1SwBNLViktSpk99jhh3sMXVGTMVr6tpju",   # action_annotations.zip
    "pose": "1RE7Ya1gwogqJtJIi5WeYOH4_Cs1RuTx7",     # pose_annotations.zip
    "rgb_top": "1CFOH-W-6N50AVA_NqHnm06GUsfpcka0L",  # ikea_asm_dataset_RGB_top.zip
    "depth": "18FKRSzoUiO3EV_J2WmQyvmPGiHJcH28S",    # ikea_asm_dataset_depth.zip
}
FURNITURE = ["Lack_Side_Table", "Lack_Coffee_Table", "Lack_TV_Bench", "Kallax_Shelf_Drawer"]
CHUNK = 1 << 20


def url(fid):
    return f"https://drive.usercontent.google.com/download?id={fid}&export=download&confirm=t"


def free_gb(path):
    return shutil.disk_usage(path).free / 1e9


class QuotaError(RuntimeError):
    pass


def check_binary(r):
    ct = r.headers.get("Content-Type", "")
    if "text/html" in ct:
        raise QuotaError("Drive 가 파일 대신 HTML (Quota exceeded) 을 돌려줌")


def quota_wait(fn, args, what):
    """Drive 다운로드 한도에 걸리면 한도를 우회하지 않고 기다렸다 다시 시도."""
    for k in range(args.quota_retries + 1):
        try:
            return fn()
        except QuotaError as e:
            if k == args.quota_retries:
                raise
            print(f"{time.strftime('%H:%M')} {what}: {e}. {args.quota_wait_min} 분 뒤 다시 시도 ({k + 1}/{args.quota_retries})", flush=True)
            time.sleep(args.quota_wait_min * 60)


def log(out, rec):
    with open(os.path.join(out, "_download_log.jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")


def whole_file(fid, dst, out, sess, dry):
    """파일 통째로 받기 (Range 로 이어 받기)."""
    if os.path.exists(dst):
        print("있음:", dst)
        return dst
    part = dst + ".part"
    have = os.path.getsize(part) if os.path.exists(part) else 0
    if dry:
        print("[dry] 받을 것:", dst, "이어서", have)
        return None
    # 통째 GET 은 Drive 가 'Quota exceeded' HTML 을 줄 때가 있음 (2026-11-16 pose zip). Range 요청은 받아 줘서 구간 단위로 받음.
    t0 = time.time()
    r = sess.get(url(fid), headers={"Range": "bytes=0-0"}, timeout=120)
    r.raise_for_status()
    check_binary(r)
    if r.status_code != 206:
        raise RuntimeError(f"Range 응답이 아님 ({r.status_code})")
    total = int(r.headers["Content-Range"].split("/")[-1])
    seg = 256 * CHUNK
    done = have
    last = time.time()
    with open(part, "ab") as f:
        while done < total:
            end = min(done + seg, total) - 1
            for attempt in range(5):
                try:
                    with sess.get(url(fid), headers={"Range": f"bytes={done}-{end}"}, stream=True, timeout=120) as r:
                        r.raise_for_status()
                        check_binary(r)
                        if r.status_code != 206:
                            raise RuntimeError(f"Range 응답이 아님 ({r.status_code})")
                        buf = b"".join(r.iter_content(CHUNK))
                    if len(buf) != end - done + 1:
                        raise RuntimeError(f"구간 길이 불일치 {len(buf)} vs {end - done + 1}")
                    break
                except requests.RequestException as e:
                    print(f"  재시도 {attempt + 1}/5 (네트워크): {e}", flush=True)
                    time.sleep(10 * (attempt + 1))
            else:
                raise RuntimeError("구간 5번 실패")
            f.write(buf)
            f.flush()
            done = end + 1
            if time.time() - last > 30:
                print(f"  {os.path.basename(dst)} {done / 1e9:.2f}/{total / 1e9:.2f} GB  {(done - have) / 1e6 / (time.time() - t0):.1f} MB/s", flush=True)
                last = time.time()
    os.replace(part, dst)
    sha = hashlib.sha256()
    with open(dst, "rb") as f:
        for b in iter(lambda: f.read(CHUNK * 8), b""):
            sha.update(b)
    rec = dict(kind="whole", file=os.path.relpath(dst, out), size=os.path.getsize(dst), sha256=sha.hexdigest(), sec=round(time.time() - t0, 1))
    log(out, rec)
    print("받음:", rec, flush=True)
    return dst


def member(sess, fid, info, dst, out, tag):
    """원격 zip 안의 파일 하나를 Range 로 받아 풀기 + CRC 확인."""
    u = url(fid)
    r = sess.get(u, headers={"Range": f"bytes={info.header_offset}-{info.header_offset + 29}"}, timeout=120)
    r.raise_for_status()
    check_binary(r)
    hdr = r.content
    if r.status_code != 206 or len(hdr) != 30 or hdr[:4] != b"PK\x03\x04":
        raise RuntimeError(f"로컬 헤더를 못 읽음 ({r.status_code}, {len(hdr)} B)")
    n, m = int.from_bytes(hdr[26:28], "little"), int.from_bytes(hdr[28:30], "little")
    start = info.header_offset + 30 + n + m
    end = start + info.compress_size - 1
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    part = dst + ".part"
    crc, size = 0, 0
    sha = hashlib.sha256()
    dec = zlib.decompressobj(-15) if info.compress_type == 8 else None
    if info.compress_type not in (0, 8):
        raise RuntimeError(f"모르는 압축 방식 {info.compress_type}")
    t0 = time.time()
    with sess.get(u, headers={"Range": f"bytes={start}-{end}"}, stream=True, timeout=120) as r, open(part, "wb") as f:
        r.raise_for_status()
        check_binary(r)
        if r.status_code != 206:
            raise RuntimeError(f"Range 응답이 아님 ({r.status_code})")
        for b in r.iter_content(CHUNK):
            d = dec.decompress(b) if dec else b
            f.write(d)
            crc = zlib.crc32(d, crc)
            sha.update(d)
            size += len(d)
        if dec:
            d = dec.flush()
            f.write(d)
            crc = zlib.crc32(d, crc)
            sha.update(d)
            size += len(d)
    ok = (crc & 0xFFFFFFFF) == info.CRC and size == info.file_size
    if not ok:
        os.remove(part)
        raise RuntimeError(f"CRC/크기 불일치 {info.filename}: {size} vs {info.file_size}")
    os.replace(part, dst)
    sec = time.time() - t0
    rec = dict(kind=tag, member=info.filename, file=os.path.relpath(dst, out), size=size, crc_ok=True, sha256=sha.hexdigest(), sec=round(sec, 1))
    log(out, rec)
    return size, sec


def videos(fid, out, furniture, sess, tag, args):
    with RemoteZip(url(fid)) as z:
        infos = [i for i in z.infolist() if not i.is_dir()]
    sel = []
    for fu in furniture:
        sel += sorted((i for i in infos if f"/{fu}/" in "/" + i.filename), key=lambda i: i.filename)
    todo = [i for i in sel if not (os.path.exists(os.path.join(out, i.filename)) and os.path.getsize(os.path.join(out, i.filename)) == i.file_size)]
    print(f"[{tag}] 고른 파일 {len(sel)}개 ({sum(i.file_size for i in sel) / 1e9:.1f} GB), 받을 것 {len(todo)}개 ({sum(i.file_size for i in todo) / 1e9:.1f} GB)", flush=True)
    if args.limit:
        todo = todo[: args.limit]
    if args.dry_run:
        for i in todo[:5]:
            print("  [dry]", i.filename, i.file_size)
        return 0
    got = 0
    for k, i in enumerate(todo):
        if free_gb(out) < args.min_free_gb:
            print(f"남은 디스크 {free_gb(out):.1f} GB < {args.min_free_gb} GB 라 멈춤", flush=True)
            return 2
        for attempt in range(5):
            try:
                size, sec = quota_wait(lambda: member(sess, fid, i, os.path.join(out, i.filename), out, tag), args, i.filename)
                got += size
                print(f"[{tag}] {k + 1}/{len(todo)} {i.filename}  {size / 1e6:.0f} MB  {size / 1e6 / max(sec, 1e-3):.1f} MB/s  누적 {got / 1e9:.1f} GB  여유 {free_gb(out):.0f} GB", flush=True)
                break
            except QuotaError as e:
                print(f"한도가 {args.quota_retries} 번 기다려도 풀리지 않아 멈춤: {e}", flush=True)
                return 3
            except RuntimeError as e:
                print(f"  재시도 {attempt + 1}/5: {e}", flush=True)
                time.sleep(10 * (attempt + 1))
            except requests.RequestException as e:
                print(f"  재시도 {attempt + 1}/5 (네트워크): {e}", flush=True)
                time.sleep(10 * (attempt + 1))
        else:
            print("5번 실패, 멈춤:", i.filename, flush=True)
            return 4
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "datasets", "public", "ikea_asm"))
    ap.add_argument("--only", default="action,pose,video")
    ap.add_argument("--furniture", default=",".join(FURNITURE))
    ap.add_argument("--min-free-gb", type=float, default=20.0)
    ap.add_argument("--limit", type=int, default=0, help="영상 파일 수 제한 (시험용)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--quota-wait-min", type=float, default=60.0, help="Drive 한도에 걸렸을 때 기다릴 시간 (분)")
    ap.add_argument("--quota-retries", type=int, default=36, help="한도 기다림 최대 횟수")
    args = ap.parse_args()
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding="utf-8", errors="replace")
        except AttributeError:
            pass
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)
    only = set(args.only.split(","))
    furniture = args.furniture.split(",")
    print(f"저장 위치 {out}, 여유 {free_gb(out):.0f} GB, 라이선스 CC BY-NC 4.0 (연구용, 상업 사용 금지)", flush=True)
    sess = requests.Session()
    if "action" in only:
        z = quota_wait(lambda: whole_file(IDS["action"], os.path.join(out, "action_annotations.zip"), out, sess, args.dry_run), args, "action")
        if z:
            import zipfile
            with zipfile.ZipFile(z) as zz:
                zz.extractall(os.path.join(out, "action_annotations"))
            print("풀었음: action_annotations/", flush=True)
    if "pose" in only:
        quota_wait(lambda: whole_file(IDS["pose"], os.path.join(out, "pose_annotations.zip"), out, sess, args.dry_run), args, "pose")
    rc = 0
    if "video" in only:
        for fu in furniture:   # 가구 하나씩: 컬러 → depth (먼저 받은 장면부터 바로 쓸 수 있게)
            for tag in ("rgb_top", "depth"):
                rc = videos(IDS[tag], out, [fu], sess, tag, args)
                if rc:
                    print("멈춤 코드", rc, flush=True)
                    return rc
    print("끝. 여유 %.0f GB" % free_gb(out), flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
