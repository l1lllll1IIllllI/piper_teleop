"""
RTMW (rtmlib, ONNX Runtime) 추론 속도 측정. 카메라와 사람 영상 없이 실행한다.

    ~/teleop_env_rtm/bin/python benchmarks/bench_rtmw.py

재는 것: 사람 검출기 (YOLOX) 와 자세 모델 (RTMW, 133 점) 각각의 프레임당 시간 (ms), 848x480 입력.
입력은 무작위 영상이고 자세 모델에는 고정된 사람 영역을 준다. 이 신경망들의 계산량은 영상 내용과 거의 무관하므로
속도 측정에는 충분하지만, 정확도는 전혀 알 수 없다 (실제 녹화로 따로 평가).
"""

import json
import sys
import time

import numpy as np
import onnxruntime as ort

if hasattr(ort, "preload_dlls"):
    ort.preload_dlls()                      # pip 로 설치한 CUDA / cuDNN 라이브러리를 먼저 불러옴

from rtmlib import Wholebody  # noqa: E402


def timeit(fn, n=200, warmup=20):
    for _ in range(warmup):
        fn()
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        t.append((time.perf_counter() - t0) * 1e3)
    return dict(median_ms=float(np.median(t)), p95_ms=float(np.percentile(t, 95)))


def main():
    device = sys.argv[1] if len(sys.argv) > 1 else "cuda"
    img = np.random.default_rng(0).integers(0, 255, (480, 848, 3), dtype=np.uint8)
    box = [[250, 20, 600, 470]]             # 화면 가운데의 사람 한 명 크기
    out = dict(onnxruntime=ort.__version__, device=device, input="848x480 random")

    for mode in ("lightweight", "balanced", "performance"):
        wb = Wholebody(mode=mode, backend="onnxruntime", device=device, to_openpose=False)
        prov = wb.pose_model.session.get_providers()
        kpts, scores = wb.pose_model(img, bboxes=box)
        out[mode] = dict(
            providers=prov, keypoints_shape=list(np.shape(kpts)),
            pose_input=list(wb.pose_model.model_input_size),
            detector=timeit(lambda: wb.det_model(img)),
            pose_one_person=timeit(lambda: wb.pose_model(img, bboxes=box)),
        )
        out[mode]["total_median_ms"] = out[mode]["detector"]["median_ms"] + out[mode]["pose_one_person"]["median_ms"]

    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
