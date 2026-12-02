"""SAM 2.1 분할 서버 (torch 가 있는 환경에서 실행). 한 줄에 요청 하나 (JSON): {"img": 영상 npy 경로, "points": [[x, y], ...], "labels": [1, ...], "out": mask npy 경로}
   → 한 줄 응답 (JSON): {"ok": true, "score": IoU 예측}.   MuJoCo 쪽 (다른 Python 환경) 과 파이프로 주고받기 위한 것"""
import sys, json, numpy as np, torch
from transformers import Sam2Model, Sam2Processor
dev = "cuda" if torch.cuda.is_available() else "cpu"
sp = Sam2Processor.from_pretrained("facebook/sam2.1-hiera-base-plus", local_files_only=True); sm = Sam2Model.from_pretrained("facebook/sam2.1-hiera-base-plus", local_files_only=True).to(dev).eval()
print(json.dumps(dict(ready=True, device=dev)), flush=True)
for line in sys.stdin:
    try:
        rq = json.loads(line); img = np.load(rq["img"])
        with torch.no_grad():
            si = sp(images=img, input_points=[[rq["points"]]], input_labels=[[rq["labels"]]], return_tensors="pt").to(dev); so = sm(**si, multimask_output=False)
            pm = sp.post_process_masks(so.pred_masks.cpu(), si["original_sizes"])[0]
        m = pm.reshape(-1, img.shape[0], img.shape[1])[0].numpy() > 0; np.save(rq["out"], m); print(json.dumps(dict(ok=True, score=float(so.iou_scores.flatten()[0]), area=int(m.sum()))), flush=True)
    except Exception as e:
        print(json.dumps(dict(ok=False, err=repr(e))), flush=True)
