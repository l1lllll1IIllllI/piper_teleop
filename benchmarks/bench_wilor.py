"""
WiLoR (WiLoR-mini) 추론 속도 측정. 카메라와 손 영상 없이 실행한다.

    ~/teleop_env_wilor/bin/python benchmarks/bench_wilor.py

재는 것 (848x480 입력, ms)
    detector       손 검출기 (YOLO) 만
    recon_1 / _2   손 영역이 주어졌을 때의 복원 (MANO 자세, 전역 회전, 카메라 이동) — 손 1 개 / 2 개
입력은 무작위 영상이고 복원 단계에는 고정된 손 영역을 준다. 속도는 영상 내용과 거의 무관하지만 정확도는 알 수 없다.
가중치와 MANO 모델은 처음 실행할 때 HuggingFace 에서 받는다 (WiLoR 가중치 CC BY-NC-ND 4.0, MANO 비상업 라이선스).
"""

import json
import time

import numpy as np
import torch

from wilor_mini.pipelines.wilor_hand_pose3d_estimation_pipeline import WiLorHandPose3dEstimationPipeline


def timeit(fn, n=100, warmup=10):
    for _ in range(warmup):
        fn()
    t = []
    for _ in range(n):
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        fn()
        torch.cuda.synchronize()
        t.append((time.perf_counter() - t0) * 1e3)
    return dict(median_ms=float(np.median(t)), p95_ms=float(np.percentile(t, 95)))


def main():
    img = np.random.default_rng(0).integers(0, 255, (480, 848, 3), dtype=np.uint8)
    box1 = np.array([[300.0, 180.0, 420.0, 300.0]])
    box2 = np.array([[300.0, 180.0, 420.0, 300.0], [520.0, 200.0, 640.0, 320.0]])
    out = dict(torch=torch.__version__, gpu=torch.cuda.get_device_name(0), input="848x480 random")

    for name, dtype in (("float16", torch.float16), ("float32", torch.float32)):
        pipe = WiLorHandPose3dEstimationPipeline(device=torch.device("cuda"), dtype=dtype, verbose=False)
        r = pipe.predict_with_bboxes(img, box2, [0, 1])
        out[name] = dict(
            output_keys=sorted(r[0]["wilor_preds"].keys()),
            global_orient_shape=list(r[0]["wilor_preds"]["global_orient"].shape),
            detector=timeit(lambda: pipe.hand_detector(img, conf=0.3, verbose=False)),
            recon_1=timeit(lambda: pipe.predict_with_bboxes(img, box1, [1])),
            recon_2=timeit(lambda: pipe.predict_with_bboxes(img, box2, [0, 1])),
        )
        del pipe
        torch.cuda.empty_cache()

    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
