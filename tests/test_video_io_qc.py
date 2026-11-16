"""casil/single_arm/video_io·video_qc·splits 검증 (2026-11-02, exp006 B).

⚠️ 여기서 만드는 테이크는 임시 폴더의 '합성' 영상(무늬 + AprilTag 그림)이다. 사람 시연이 아니며 데이터셋·결과에 쓰지 않는다.
  python tests/test_video_io_qc.py
"""
import copy, csv, json, os, shutil, sys, tempfile
import numpy as np
import cv2
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from casil.single_arm.video_io import load_take
from casil.single_arm.video_qc import run_qc, QCConfig, check_annotations
from casil.single_arm.splits import make_split

TEMPLATE = json.load(open(os.path.join(ROOT, "experiments", "exp006_single_piper_real", "spec", "take_manifest_template.json"), encoding="utf-8"))
ANN = json.load(open(os.path.join(ROOT, "experiments", "exp006_single_piper_real", "spec", "annotations_template.json"), encoding="utf-8"))


def synth_take(d, take_id, group, n=150, fps=30, gap_at=None, gap_s=0.0, blur=False, depth=True, csv_times=True, meta_patch=None,
               ann=None, seed=0):
    os.makedirs(d)
    rng = np.random.default_rng(seed)
    W, H = 320, 240
    bg = (rng.random((H, W)) * 255).astype(np.uint8)
    bg = cv2.GaussianBlur(bg, (3, 3), 0)
    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 3, 80)
    tag = cv2.copyMakeBorder(tag, 10, 10, 10, 10, cv2.BORDER_CONSTANT, value=255)
    vw = cv2.VideoWriter(os.path.join(d, "rgb.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    t = np.arange(n) / fps
    if gap_at is not None:
        t[gap_at:] += gap_s
    if depth:
        os.makedirs(os.path.join(d, "depth"))
    for i in range(n):
        g = np.roll(bg, i, axis=1).copy()
        g[20:20 + tag.shape[0], 20:20 + tag.shape[1]] = tag
        img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        if blur:
            img = cv2.GaussianBlur(img, (31, 31), 12)
        vw.write(img)
        if depth:
            dm = np.full((H, W), 800, np.uint16); dm[:, :40] = 0
            cv2.imwrite(os.path.join(d, "depth", f"{i:06d}.png"), dm)
    vw.release()
    if csv_times:
        with open(os.path.join(d, "timestamps.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f); w.writerow(["frame", "t_rgb_s", "t_depth_s"])
            for i in range(n):
                w.writerow([i, f"{t[i]:.6f}", f"{t[i] + 0.004:.6f}" if depth else ""])
    m = copy.deepcopy(TEMPLATE)
    m.update(take_id=take_id, session_id=group, split_group=group)
    m["camera"].update(model="SYNTHETIC_TEST", intrinsics_source="unknown", depth=depth, rgb_resolution=[W, H], fps_nominal=fps)
    m["scale_reference"]["tag_size_m"] = 0.05
    for k, v in (meta_patch or {}).items():
        if v is None:
            m.pop(k, None)
        else:
            m[k] = v
    json.dump(m, open(os.path.join(d, "take.json"), "w", encoding="utf-8"), ensure_ascii=False)
    if ann is not None:
        json.dump(ann, open(os.path.join(d, "annotations.json"), "w", encoding="utf-8"), ensure_ascii=False)
    return d


def ann_for(dur):
    a = copy.deepcopy(ANN)
    sc = dur / 25.0
    for s in a["segments"]:
        s["t0"] *= sc; s["t1"] *= sc
    for e in a["events"]:
        e["t"] *= sc
    return a


def run_all():
    tmp = tempfile.mkdtemp(prefix="exp006_synth_")
    try:
        # 1) 정상 합성 테이크
        good = synth_take(os.path.join(tmp, "g1", "good"), "good", "g1", ann=ann_for(149 / 30))
        tk = load_take(good)
        assert tk.rgb_kind == "mp4" and tk.n_frames == 150 and tk.has_depth and tk.time_source == "device_csv"
        fr = next(tk.frames())
        assert fr.rgb.shape == (240, 320, 3) and fr.depth_m is not None and abs(fr.depth_m[0, 100] - 0.8) < 1e-6
        r = run_qc(good)
        c = r["checks"]
        assert c["meta"]["status"] == "pass", c["meta"]
        assert c["timing"]["status"] == "pass", c["timing"]
        assert c["sync"]["status"] == "pass", c["sync"]
        assert c["depth"]["status"] == "pass" and abs(c["depth"]["valid_frac_median"] - 0.875) < 1e-6, c["depth"]
        assert c["marker"]["detect_rate_first_window"] >= 0.99, c["marker"]
        assert c["annotations"]["status"] == "pass", c["annotations"]
        assert r["status"] == "usable", r["status"]
        print("ok 정상 테이크 usable")
        # 2) 0.8 s 끊김 → timing fail
        gap = synth_take(os.path.join(tmp, "g2", "gap"), "gap", "g2", gap_at=60, gap_s=0.8, ann=ann_for(5.7))
        r = run_qc(gap)
        assert r["checks"]["timing"]["status"] == "fail" and r["checks"]["timing"]["n_gaps"] == 1 and r["status"] == "reject"
        print("ok 끊김 검출", r["checks"]["timing"]["gap_times_s"])
        # 3) 흐림 → image fail
        bl = synth_take(os.path.join(tmp, "g3", "blur"), "blur", "g3", blur=True, ann=ann_for(149 / 30))
        r = run_qc(bl)
        assert r["checks"]["image"]["status"] == "fail", r["checks"]["image"]
        print("ok 흐림 검출 blur_median", round(r["checks"]["image"]["blur_median"], 1))
        # 4) 필수 메타 누락 + 깊이·CSV 없음(컨테이너 시각) + 라벨 없음
        nm = synth_take(os.path.join(tmp, "g4", "nometa"), "nometa", "g4", depth=False, csv_times=False, meta_patch={"product": None})
        tk = load_take(nm)
        assert tk.time_source == "container_pts" and len(tk.t_rgb) == 150 and abs(np.median(np.diff(tk.t_rgb)) - 1 / 30) < 1e-3
        r = run_qc(nm)
        assert r["checks"]["meta"]["status"] == "fail" and "product" in r["checks"]["meta"]["missing"]
        assert r["checks"]["sync"]["status"] == "skip" and r["checks"]["depth"]["status"] == "skip"
        assert r["checks"]["annotations"]["status"] == "warn"
        print("ok 메타 누락·컨테이너 시각·라벨 없음")
        # 5) 라벨 오류
        bad = ann_for(10.0)
        bad["segments"].append({"t0": 1.0, "t1": 2.0, "label": "dance", "source": "human_demo"})
        tk = load_take(good)
        a = check_annotations(type("T", (), {"annotations": bad})(), 10.0)
        assert a["status"] == "fail" and any("dance" in e for e in a["errors"]) and any("겹침" in e for e in a["errors"])
        print("ok 라벨 오류 검출", len(a["errors"]))
        # 6) 손 검출 (합성 영상에는 손이 없음 → 0 → warn)
        r = run_qc(good, QCConfig(hands=True))
        assert r["checks"]["hands"]["detect_rate"] == 0.0 and r["checks"]["hands"]["status"] == "warn"
        print("ok 손 검출 경로 동작 (손 없음 → warn)")
        # 7) 분할: 그룹 5 개 (+ 같은 내용 복제 1)
        for k in range(5, 7):
            synth_take(os.path.join(tmp, f"g{k}", f"t{k}"), f"t{k}", f"g{k}", ann=ann_for(149 / 30), seed=k)
        shutil.copytree(good, os.path.join(tmp, "g6", "dup"))
        dj = json.load(open(os.path.join(tmp, "g6", "dup", "take.json"), encoding="utf-8")); dj["take_id"] = "dup"; dj["split_group"] = "g6"
        json.dump(dj, open(os.path.join(tmp, "g6", "dup", "take.json"), "w", encoding="utf-8"))
        fz = os.path.join(tmp, "frozen_test.json")
        s1 = make_split(tmp, fz, seed=0, qc_status={gap: "reject"})
        assert os.path.exists(fz) and len(s1["frozen"]["test_groups"]) >= 1
        assert not any("여러 split" in x for x in s1["leaks"]) and any("같은 파일 내용" in x for x in s1["leaks"])
        assert [t for t in s1["takes"] if t["dir"] == gap][0]["excluded"]
        test1 = set(s1["frozen"]["test_groups"])
        synth_take(os.path.join(tmp, "g7", "t7"), "t7", "g7", ann=ann_for(149 / 30), seed=7)       # 새 그룹 추가
        s2 = make_split(tmp, fz, seed=0)
        assert set(s2["frozen"]["test_groups"]) == test1 and s2["groups"]["g7"] in ("train", "val")
        assert all(s2["groups"][g] == "test" for g in test1)
        print("ok 분할: test 고정", sorted(test1), "새 그룹 g7 →", s2["groups"]["g7"], "| 복제 검출")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    run_all()
