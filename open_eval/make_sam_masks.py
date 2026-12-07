"""
HO-Cap 영상에서 부품 영역을 SAM 2.1 로 직접 딴다 — 부품 읽기 평가 (eval_part_axis2.py) 의 입력

왜: label 의 seg_mask 는 참값 자세에서 나온 것이라, 그 윤곽으로 축을 구하고 참값과 비교하면 답을 보고 푸는 셈이 된다.
    실제 시스템과 같게, 첫 장면에서 부품 위에 점 두 개를 찍어 주고 그 뒤는 SAM 2.1 (video) 이 따라가게 한다.

점 두 개는 조작자가 찍는 것을 대신해, 부품이 처음 잘 보이는 프레임의 참값 mask 안쪽에서 고른다 (긴 방향으로 가운데에서 ±25 % 지점).
참값은 그 한 프레임의 점 두 개를 고르는 데만 쓴다.

저장 (sequence · 카메라마다 npz): frames (T,) 프레임 번호, objects (n,), prompt_frame (n,), masks (n, T, H*W/8) 비트로 묶은 것, shape (H, W)

실행:  ~/lerobot_env/bin/python -I open_eval/make_sam_masks.py --subject subject_4 --objects G16_3,G11_1,G11_2
"""

import argparse
import glob
import os
import time

import cv2
import numpy as np
import torch
from transformers import Sam2VideoModel, Sam2VideoProcessor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
MODEL = "facebook/sam2.1-hiera-base-plus"
HAND_IDS = (5, 6)


def object_ids(seq):
    ids, on = [], False
    for line in open(os.path.join(seq, "meta.yaml")):
        if line.startswith("object_ids:"):
            on = True
        elif on and line.strip().startswith("- "):
            ids.append(line.strip()[2:].strip())
        elif on:
            break
    return ids


def two_points(mask):
    """mask 안쪽의 점 두 개: 긴 방향으로 가운데에서 ±25 % 지점에 가장 가까운 '안쪽 깊은' 픽셀"""

    ys, xs = np.nonzero(mask)
    q = np.column_stack([xs, ys]).astype(float)
    c = q.mean(axis=0)
    ax = np.linalg.eigh(np.cov((q - c).T))[1][:, 1]
    h = (q - c) @ ax
    dist = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    pts = []
    for s in (-0.25, 0.25):
        t = c + s * (h.max() - h.min()) * ax
        near = np.linalg.norm(q - t, axis=1) < max(4.0, 0.15 * (h.max() - h.min()))
        k = np.flatnonzero(near)[np.argmax(dist[ys[near], xs[near]])] if near.any() else int(np.argmax(dist[ys, xs]))
        pts.append([float(xs[k]), float(ys[k])])
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.join(REPO, "datasets/external/HO-Cap"))
    ap.add_argument("--subject", default="subject_4")
    ap.add_argument("--objects", default="G16_3,G11_1,G11_2")
    ap.add_argument("--out", default=os.path.join(REPO, "datasets/derived/hocap_sam_masks"))
    ap.add_argument("--cams", type=int, default=0, help="앞에서부터 이 수의 카메라만 (0 = 전부)")
    ap.add_argument("--seqs", type=int, default=0, help="앞에서부터 이 수의 sequence 만 (0 = 전부)")
    a = ap.parse_args()
    objects = a.objects.split(",")
    os.makedirs(a.out, exist_ok=True)

    proc = Sam2VideoProcessor.from_pretrained(MODEL, local_files_only=True)
    model = Sam2VideoModel.from_pretrained(MODEL, local_files_only=True).to("cuda", dtype=torch.bfloat16).eval()

    seqs = [s for s in sorted(glob.glob(os.path.join(a.root, a.subject, "2*"))) if os.path.exists(os.path.join(s, "meta.yaml"))]
    t0, done = time.time(), 0
    for seq in (seqs[:a.seqs] if a.seqs else seqs):
        ids = object_ids(seq)
        targets = [(i, o) for i, o in enumerate(ids) if o in objects]
        if not targets:
            continue
        serials = sorted(d for d in os.listdir(seq) if os.path.isdir(os.path.join(seq, d)) and not d.startswith("hololens"))
        for ci, serial in enumerate(serials[:a.cams] if a.cams else serials):
            dst = os.path.join(a.out, f"{os.path.basename(seq)}_cam{ci}.npz")
            if os.path.exists(dst):
                continue
            files = sorted(glob.glob(os.path.join(seq, serial, "color_*.jpg")))
            fids = [int(os.path.basename(f)[6:12]) for f in files]
            frames = [cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2RGB) for f in files]
            H, W = frames[0].shape[:2]

            # 대상 부품이 모두 잘 보이고 손이 닿지 않은 첫 프레임에서, 부품마다 점 두 개
            prompts = {}
            for k, fid in enumerate(fids):
                lf = os.path.join(seq, serial, f"label_{fid:06d}.npz")
                if not os.path.exists(lf):
                    continue
                seg = np.load(lf)["seg_mask"]
                hand = cv2.dilate(np.isin(seg, HAND_IDS).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
                ms = {o: seg == (i + 1) for i, o in targets}
                if all(m.sum() > 400 and not (m & hand).any() for m in ms.values()):
                    prompts = {o: (k, two_points(m)) for o, m in ms.items()}
                    break
            if not prompts:
                print(f"{os.path.basename(seq)} cam {ci}: 대상 부품이 모두 보이는 프레임이 없어 건너뜀", flush=True)
                continue
            names = list(prompts)
            masks = np.zeros((len(names), len(frames), H, W), bool)
            with torch.inference_mode():
                sess = proc.init_video_session(video=frames, inference_device="cuda", processing_device="cpu", video_storage_device="cpu", dtype=torch.bfloat16)   # 긴 영상은 GPU 에서 전처리하면 메모리가 모자란다
                k0 = prompts[names[0]][0]
                proc.add_inputs_to_inference_session(inference_session=sess, frame_idx=k0, obj_ids=list(range(1, len(names) + 1)),
                                                     input_points=[[prompts[o][1] for o in names]], input_labels=[[[1, 1]] * len(names)])
                out = model(inference_session=sess, frame_idx=k0)             # 점을 찍은 프레임을 먼저 계산해야 뒤가 이어진다
                res = proc.post_process_masks([out.pred_masks], original_sizes=[[H, W]], binarize=False)[0]
                masks[:, k0] = (res.float().cpu().numpy().reshape(len(names), H, W) > 0)
                for rev in (False, True):
                    for out in model.propagate_in_video_iterator(sess, start_frame_idx=k0, reverse=rev):
                        res = proc.post_process_masks([out.pred_masks], original_sizes=[[H, W]], binarize=False)[0]
                        masks[:, out.frame_idx] = (res.float().cpu().numpy().reshape(len(names), H, W) > 0)
            np.savez(dst, frames=np.array(fids), objects=np.array(names), prompt_frame=np.array([fids[prompts[o][0]] for o in names]),
                     prompt_points=np.array([prompts[o][1] for o in names]), masks=np.packbits(masks.reshape(len(names), len(frames), -1), axis=2), shape=np.array([H, W]))
            done += 1
            print(f"{os.path.basename(seq)} cam {ci}: 부품 {names}, {len(frames)} 프레임, mask 넓이 중앙값 {[int(np.median(masks[j].sum(axis=(1, 2)))) for j in range(len(names))]} px,"
                  f"  걸린 시간 {(time.time() - t0) / 60:.1f} 분", flush=True)
            del sess, frames, masks
            torch.cuda.empty_cache()


if __name__ == "__main__":
    main()
