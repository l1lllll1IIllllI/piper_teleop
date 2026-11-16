"""양팔 데이터셋 스키마·검증기·BC 로더 단위 검증.

  python tests/test_dataset.py [datasets/processed/bimanual_v1.h5]
1) 실제 생성 파일이 검증 오류 0
2) 검증기가 일부러 깨뜨린 합성 파일에서 오류를 잡는가: 영상 유래 success=true, 분할 누수, 실행값 NaN, shape 불일치
   (합성 파일은 임시 폴더에만 만들고 결과에 쓰지 않음)
3) BC 로더: train 통계로 정규화(train 평균≈0·표준편차≈1), val 은 train 통계 재사용, chunk 형태, 이미지 형태, DataLoader 배치·1 스텝 역전파
"""
import os, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.datasets.bimanual_h5 import open_dataset, write_episode, validate, BCDataset


def synth_episode(T=10, nan_action=False, bad_shape=False):
    obs = dict(left_joint_position=np.zeros((T, 6)), right_joint_position=np.zeros((T, 6)), left_gripper_position=np.zeros(T),
               right_gripper_position=np.zeros(T), left_ee_pose=np.zeros((T, 7)), right_ee_pose=np.zeros((T, 7)), object_pose=np.full((T, 7), np.nan))
    act = dict(left_arm_action=np.zeros((T, 6)), right_arm_action=np.zeros((T, 5 if bad_shape else 6)), left_gripper_action=np.zeros(T), right_gripper_action=np.zeros(T))
    if nan_action:
        act["left_arm_action"][3, 2] = np.nan
    val = {k: np.ones(T, bool) for k in ("left_input_valid", "right_input_valid", "left_ik_ok", "right_ik_ok", "collision_free")}
    return np.arange(T) * 0.02, obs, act, val


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "datasets", "processed", "bimanual_v1.h5")
    checks = {}
    rep = validate(path)
    print("실제 파일:", rep["summary"], "오류", len(rep["errors"]), "경고", len(rep["warnings"]))
    checks["실제 데이터셋 검증 오류 0"] = len(rep["errors"]) == 0
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "bad.h5"); f = open_dataset(p, "w")
        base = dict(task="t", fps=50.0, success_basis="x")
        t, o, a, v = synth_episode()
        write_episode(f, "vid_bad", t, o, a, v, dict(base, source_type="video_retarget", source_id="vidA", split="train", success="true"),
                      targets=dict(left_ee_target_pos=np.zeros((10, 3))))
        write_episode(f, "leak_a", t, o, a, v, dict(base, source_type="sim_expert", source_id="seedX", split="train", success="true"))
        write_episode(f, "leak_b", t, o, a, v, dict(base, source_type="sim_expert", source_id="seedX", split="val", success="true"))
        t, o, a, v = synth_episode(nan_action=True)
        write_episode(f, "nan_ep", t, o, a, v, dict(base, source_type="sim_expert", source_id="s1", split="train", success="false"))
        t, o, a, v = synth_episode(bad_shape=True)
        write_episode(f, "shape_ep", t, o, a, v, dict(base, source_type="sim_expert", source_id="s2", split="train", success="false"))
        f.close()
        r = validate(p)
        e = " | ".join(r["errors"])
        for name, key in (("영상 유래 success=true", "물리 판정 없이 성공 표시 금지"), ("분할 누수", "분할 누수"),
                          ("실행값 NaN", "NaN/Inf"), ("shape 불일치", "shape")):
            checks[f"검증기가 '{name}' 을 잡음"] = key in e
    tr = BCDataset(path, "train", chunk=1)
    va = BCDataset(path, "val", chunk=16, stats=tr.stats, with_images=True)
    Xn = (tr.X - tr.stats["x_mean"]) / tr.stats["x_std"]
    print(f"BC train 샘플 {len(tr)} (성공 sim 시연만), val 샘플 {len(va)}; 관측 {tr.X.shape[1]}차원, 행동 {tr.Y.shape[1]}차원")
    Yn = (tr.Y - tr.stats["y_mean"]) / tr.stats["y_std"]
    live_x, live_y = tr.X.std(0) > BCDataset.STD_FLOOR, tr.Y.std(0) > BCDataset.STD_FLOOR
    print(f"  변화가 있는 차원: 관측 {live_x.sum()}/{len(live_x)}, 행동 {live_y.sum()}/{len(live_y)} (나머지 = 쉬는 팔 등 거의 상수, 하한으로 증폭 안 함)")
    checks["train 정규화 평균≈0·표준편차≈1(하한 이상 차원), 상수 차원 증폭 없음"] = bool(
        np.allclose(Xn.mean(0), 0, atol=1e-3) and np.allclose(Yn.mean(0), 0, atol=1e-3)
        and np.allclose(Xn.std(0)[live_x], 1, atol=1e-2) and np.allclose(Yn.std(0)[live_y], 1, atol=1e-2)
        and (Xn.std(0)[~live_x] <= 1).all() and (Yn.std(0)[~live_y] <= 1).all())
    checks["val 은 train 통계 재사용"] = va.stats is tr.stats
    s = va[0]
    checks["chunk·이미지 형태"] = tuple(s["action"].shape) == (16, 14) and tuple(s["image"].shape) == (3, 96, 128)
    import torch
    dl = torch.utils.data.DataLoader(tr, batch_size=64, shuffle=True)
    b = next(iter(dl))
    net = torch.nn.Sequential(torch.nn.Linear(b["obs"].shape[1], 64), torch.nn.ReLU(), torch.nn.Linear(64, b["action"].shape[1]))
    loss = torch.nn.functional.mse_loss(net(b["obs"]), b["action"]); loss.backward()
    checks["DataLoader 배치 + 1 스텝 역전파"] = bool(torch.isfinite(loss)) and net[0].weight.grad is not None
    try:
        BCDataset(path, "test")
        checks["test split 비어 있음(사용자 영상 전용)"] = False
    except ValueError:
        checks["test split 비어 있음(사용자 영상 전용)"] = True
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k); bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
