"""PC 전용: torch 체크포인트(SkillRunner 형식 model.pt) → numpy 런타임용 .npz (가중치·cfg·정규화 통계·관측 열 선택).

  python deploy/tools/export_policy_npz.py <model.pt> <out.npz>

ACT 체크포인트는 numpy 런타임이 지원하지 않으므로 거부한다.
"""
import json, os, sys
import numpy as np
import torch
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)


def export(ckpt, out):
    from casil.policies.skill_bc import feat_keep_idx, ACT_DIM
    assert not os.path.exists(out), out
    c = torch.load(ckpt, map_location="cpu", weights_only=False)
    cfg = dict(c["cfg"])
    if cfg.get("arch", "mlp") not in ("mlp", "diffusion"):
        raise ValueError("numpy 런타임 미지원 arch: %s" % cfg.get("arch"))
    cfg.setdefault("act_dim", ACT_DIM)
    arrs = {k: v.detach().cpu().numpy().astype(np.float32) for k, v in c["model"].items()}
    for k, v in c["stats"].items():
        arrs["__stats__" + k] = np.asarray(v, np.float32)
    arrs["__keep__"] = feat_keep_idx(cfg.get("drop_feats", ())).astype(np.int32)
    cfg_j = {k: (list(v) if isinstance(v, tuple) else v) for k, v in cfg.items()}
    arrs["__cfg__"] = np.array(json.dumps(cfg_j, ensure_ascii=False, default=str))
    arrs["__source__"] = np.array(os.path.abspath(ckpt))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    np.savez(out, **arrs)
    return out


if __name__ == "__main__":
    print(export(sys.argv[1], sys.argv[2]))
