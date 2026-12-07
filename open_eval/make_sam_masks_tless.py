"""
T-LESS 의 부품 영역을 SAM 2.1 로 직접 딴다 — 부품 읽기 평가 (eval_part_axis_tless.py) 의 입력

T-LESS 가 주는 mask 는 참값 자세로 그린 것이라, 그 윤곽으로 축을 구해 참값과 비교하면 답을 보고 푸는 셈이 된다.
부품마다 영상 1,296 장 (회전판 위, 방위 5 deg 간격 x 높이각 18 단계) 을 한 편의 영상처럼 이어서 SAM 2.1 (video) 로 따라간다.
부품이 어디 있는지는 놓은 방식이 바뀌는 곳 (위쪽 반구 → 아래쪽 반구, 부품을 뒤집어 놓음) 의 첫 장에서만 알려 준다: 부품을 둘러싼 상자 하나.
참값은 그 두 장의 상자에만 쓴다. (점 네 개로 알려 주면 위에서 본 첫 장에서 윗면의 안쪽 부분만 잡히는 부품이 5 종 있었다.)

저장 (부품마다 npz): frames (T,) 영상 번호, masks (T, H*W/8) 비트로 묶은 것, shape (H, W), prompt_frames

실행:  ~/lerobot_env/bin/python -I open_eval/make_sam_masks_tless.py
"""

import argparse
import json
import os
import time

import cv2
import numpy as np
import torch
from transformers import Sam2VideoModel, Sam2VideoProcessor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
MODEL = "facebook/sam2.1-hiera-base-plus"
SYMMETRIC = (1, 2, 3, 4, 13, 14, 15, 16, 17, 24, 30)        # models_info.json 에서 회전 대칭 (symmetries_continuous) 인 부품


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.join(REPO, "datasets/external/T-LESS"))
    ap.add_argument("--out", default=os.path.join(REPO, "datasets/derived/tless_sam_masks"))
    ap.add_argument("--objects", default=",".join(map(str, SYMMETRIC)))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    info = json.load(open(os.path.join(a.root, "models/models_cad/models_info.json")))

    proc = Sam2VideoProcessor.from_pretrained(MODEL, local_files_only=True)
    model = Sam2VideoModel.from_pretrained(MODEL, local_files_only=True).to("cuda", dtype=torch.bfloat16).eval()
    t0 = time.time()
    for o in (int(x) for x in a.objects.split(",")):
        dst = os.path.join(a.out, f"obj_{o:06d}.npz")
        if os.path.exists(dst):
            continue
        d = os.path.join(a.root, "train/train_primesense", f"{o:06d}")
        gt, cam = json.load(open(os.path.join(d, "scene_gt.json"))), json.load(open(os.path.join(d, "scene_camera.json")))
        gi = json.load(open(os.path.join(d, "scene_gt_info.json")))
        ids = sorted(gt, key=int)
        frames = [cv2.cvtColor(cv2.imread(os.path.join(d, "rgb", f"{int(k):06d}.png")), cv2.COLOR_BGR2RGB) for k in ids]
        H, W = frames[0].shape[:2]
        modes = np.array([cam[k].get("mode", 0) for k in ids])
        starts = [0] + [int(i) for i in np.flatnonzero(np.diff(modes)) + 1]
        masks = np.zeros((len(frames), H, W), bool)
        prompts = []
        with torch.inference_mode():
            for si, k0 in enumerate(starts):
                k1 = starts[si + 1] if si + 1 < len(starts) else len(frames)
                x, y, w, h = gi[ids[k0]][0]["bbox_visib"]
                box = [float(x - 3), float(y - 3), float(x + w + 3), float(y + h + 3)]
                prompts.append((int(ids[k0]), box))
                sess = proc.init_video_session(video=frames[k0:k1], inference_device="cuda", processing_device="cpu", video_storage_device="cpu", dtype=torch.bfloat16)
                proc.add_inputs_to_inference_session(inference_session=sess, frame_idx=0, obj_ids=[1], input_boxes=[[box]])
                out = model(inference_session=sess, frame_idx=0)
                res = proc.post_process_masks([out.pred_masks], original_sizes=[[H, W]], binarize=False)[0]
                masks[k0] = res.float().cpu().numpy().reshape(H, W) > 0
                for out in model.propagate_in_video_iterator(sess, start_frame_idx=0):
                    res = proc.post_process_masks([out.pred_masks], original_sizes=[[H, W]], binarize=False)[0]
                    masks[k0 + out.frame_idx] = res.float().cpu().numpy().reshape(H, W) > 0
                del sess
                torch.cuda.empty_cache()
        # 참값 mask 와의 일치 (확인용)
        iou = []
        for j, k in enumerate(ids[::8]):
            g = cv2.imread(os.path.join(d, "mask_visib", f"{int(k):06d}_000000.png"), cv2.IMREAD_GRAYSCALE) > 0
            mm = masks[8 * j]
            iou.append((mm & g).sum() / max((mm | g).sum(), 1))
        np.savez(dst, frames=np.array([int(k) for k in ids]), masks=np.packbits(masks.reshape(len(frames), -1), axis=1), shape=np.array([H, W]),
                 prompt_frames=np.array([p[0] for p in prompts]), prompt_boxes=np.array([p[1] for p in prompts]))
        print(f"부품 {o:2d}: {len(frames)} 장, 상자를 준 장 {[p[0] for p in prompts]}, 참값 mask 와의 IoU 중앙값 {np.median(iou):.3f} (10 % 값 {np.percentile(iou, 10):.3f}),"
              f"  걸린 시간 {(time.time() - t0) / 60:.1f} 분", flush=True)


if __name__ == "__main__":
    main()
