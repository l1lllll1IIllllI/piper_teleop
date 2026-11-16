"""Experiment A (exp001): EgoInfinity 공식 예제 클립 → 공식 로봇 4종 리타게팅 재현 (Windows/Ubuntu 공통).

  python scripts/run_public_demo.py                     # franka g1 robonaut2 xlerobot
  python scripts/run_public_demo.py --robots franka
- 입력: third_party/EgoInfinity_src/EgoInfinity-main/retarget/examples/-QALmP1nHtM_678.2_682.2
  (공식 저장소에 포함된 '손 복원 완료' 클립: hand_joints.bin(카메라 좌표 MANO 21 관절), hand_meta.json, scene.json, depth.mp4)
- 실행: 공식 retarget/scripts/test.py 를 수정 없이 호출 (Windows 는 PYTHONUTF8=1 필요: MJCF 를 기본 인코딩 cp949 로 읽어 실패함)
- 출력: experiments/exp001_public_reproduction/<robot>/ (trajectory.npz, robot_sim.mp4, input_viz.mp4, metrics.npz, root_frames.npz),
        run_<robot>.log, summary.json
- 주의: RGB→손 복원 단계(WiLoR+MANO, MoGe, SAM)는 이 재현에 포함되지 않음.
"""
import argparse, json, os, subprocess, sys, time, platform
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RET = ROOT / "third_party" / "EgoInfinity_src" / "EgoInfinity-main" / "retarget"
CLIP = "examples/-QALmP1nHtM_678.2_682.2"
OUT = ROOT / "experiments" / "exp001_public_reproduction"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", nargs="+", default=["franka", "g1", "robonaut2", "xlerobot"])
    ap.add_argument("--rep", type=int, default=None, help="반복 번호 (공식 추론은 시드 고정이 없어 실행마다 결과가 달라짐 → rep 별 폴더)")
    a = ap.parse_args()
    global OUT
    if a.rep is not None:
        OUT = OUT / f"rep{a.rep}"
    OUT.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONUTF8="1", PYTHONIOENCODING="utf-8")
    runs = {}
    for r in a.robots:
        cmd = [sys.executable, "scripts/test.py", CLIP, "--robot", r, "--out", str(OUT / r), "--no-preview"]
        t0 = time.time()
        with open(OUT / f"run_{r}.log", "w", encoding="utf-8") as f:
            rc = subprocess.run(cmd, cwd=RET, env=env, stdout=f, stderr=subprocess.STDOUT).returncode
        runs[r] = dict(cmd=" ".join(cmd), cwd=str(RET.relative_to(ROOT)), exit_code=rc, wall_s=round(time.time() - t0, 1))
        mf = OUT / r / "metrics.npz"
        if rc == 0 and mf.exists():
            m = np.load(mf, allow_pickle=True)
            g = lambda k: float(m[k]) if k in m.files else None
            runs[r]["metrics"] = dict(ik_rate=g("ik_rate"), ik_rate_l=g("ik_rate_l"), ik_rate_r=g("ik_rate_r"),
                                      pos_err_l_m=g("pos_err_l_all"), pos_err_r_m=g("pos_err_r_all"),
                                      ori_err_l_rad=g("ori_err_l_all"), ori_err_r_rad=g("ori_err_r_all"),
                                      roughness=g("roughness"), n_frames=int(g("n_frames")), fps=g("fps"))
        print(r, runs[r].get("exit_code"), runs[r].get("metrics", {}).get("ik_rate"))
    import torch, mujoco
    summ = dict(experiment_id="exp001_public_reproduction", rep=a.rep, time=time.strftime("%Y-%m-%dT%H:%M:%S"), clip=CLIP,
                git_commit=None, note="git 미설치 — 코드 식별은 third_party/EgoInfinity_src/_download_manifest.json 의 sha256",
                env=dict(os=platform.platform(), python=platform.python_version(), torch=torch.__version__,
                         cuda=torch.version.cuda, gpu=torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
                         mujoco=mujoco.__version__),
                metrics_meaning="IK 수렴률·손목 목표 대비 위치/자세 오차(로봇 내부 지표). 사람 손 정답 대비 정확도 아님, 조립 성공 아님.",
                runs=runs)
    (OUT / "summary.json").write_text(json.dumps(summ, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
