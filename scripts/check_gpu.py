#!/usr/bin/env python3
"""GPU 와 추론 라이브러리 점검 (읽기만 함).  ~/teleop_env/bin/python scripts/check_gpu.py"""

import importlib
import shutil
import subprocess


def main():

    if shutil.which("nvidia-smi"):
        q = "name,driver_version,memory.total,memory.used,temperature.gpu,utilization.gpu"
        out = subprocess.run(["nvidia-smi", f"--query-gpu={q}", "--format=csv,noheader"], capture_output=True, text=True)
        print("GPU:", out.stdout.strip() or out.stderr.strip())
    else:
        print("[NOT FOUND] nvidia-smi")

    for name in ("torch", "onnxruntime", "mediapipe", "cv2", "numpy"):
        try:
            m = importlib.import_module(name)
            line = f"{name} {getattr(m, '__version__', '?')}"
            if name == "torch":
                line += f", CUDA 사용 가능: {m.cuda.is_available()}"
                if m.cuda.is_available():
                    line += f" ({m.cuda.get_device_name(0)}, CUDA {m.version.cuda})"
            if name == "onnxruntime":
                line += f", providers: {m.get_available_providers()}"
            print("[OK]", line)
        except ImportError:
            print(f"[NOT INSTALLED] {name}")


if __name__ == "__main__":
    main()
