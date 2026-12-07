"""
학습한 단계 판단 VLM (그림 1 의 ②) 으로 episode 전체를 시간 순서대로 읽어, 단계별 확률을 저장한다 — 순서 filter 의 입력

generate 로 글을 받는 대신 선택지 (단계 이름) 마다 "이 글이 답으로 나올 log 확률" 을 잰다:
    log p(선택지 | 영상, 질문) = 답 token 들의 log 확률의 합 (끝 token 포함)
질문과 영상은 한 번만 계산하고 (cache), 선택지 글만 이어 붙여 잰다.

저장 (out npz)
    episode (N,), t (N,) 배열 안의 위치, label (N,) 정답 단계, logp (N, K) 선택지별 log 확률 (정규화 전), options

실행:  ~/lerobot_env/bin/python -I vt_model/predict_step_vlm.py --run vt_model/runs/vlm_step_full --episodes 480-532
"""

import argparse
import copy
import json
import os
import sys
import time

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from train_step_vlm import END, MODEL, Collate, Steps, hms, match, prompt_text, span   # noqa: E402


def load_model(run, which, dev):
    """기본 VLM + 저장한 LoRA + 영상-글 연결부"""
    from peft import PeftModel
    from transformers import AutoModelForImageTextToText

    model = AutoModelForImageTextToText.from_pretrained(MODEL, dtype=torch.bfloat16)
    path = os.path.join(run, which)
    model = PeftModel.from_pretrained(model, path)
    extra = torch.load(os.path.join(path, "connector.pt"), map_location="cpu")
    named = dict(model.named_parameters())
    with torch.no_grad():
        for n, v in extra.items():
            named[n].copy_(v)
    return model.to(dev).eval()


@torch.no_grad()
def option_logp(model, enc, answers):
    """enc: 질문 + 영상 (길이가 모두 같아 padding 없음).  answers: 선택지별 답 token 목록.  → (B, K) log 확률"""
    assert bool(enc["attention_mask"].all())
    with torch.autocast("cuda", dtype=torch.bfloat16):
        out = model(**enc, use_cache=True)
    first = torch.log_softmax(out.logits[:, -1].float(), dim=-1)
    B, mask = first.shape[0], enc["attention_mask"]
    res = []
    for ans in answers:
        lp = first[:, ans[0]]
        if len(ans) > 1:
            ids = torch.tensor(ans[:-1], device=first.device).repeat(B, 1)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                o = model(input_ids=ids, attention_mask=torch.cat([mask, torch.ones_like(ids)], dim=1),
                          past_key_values=copy.deepcopy(out.past_key_values), use_cache=True)
            nxt = torch.log_softmax(o.logits.float(), dim=-1)
            lp = lp + nxt[:, torch.arange(len(ans) - 1), torch.tensor(ans[1:], device=first.device)].sum(dim=1)
        res.append(lp)
    return torch.stack(res, dim=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="학습 결과 폴더 (config.json, last_lora 가 있는 곳)")
    ap.add_argument("--which", default="last_lora", help="last_lora (마지막 epoch, 검증으로 고르지 않은 것) 또는 best_lora")
    ap.add_argument("--episodes", default="480-532")
    ap.add_argument("--out", default="")
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--max-batches", type=int, default=0, help="시험용")
    a = ap.parse_args()

    from transformers import AutoProcessor

    cfg = json.load(open(os.path.join(a.run, "config.json")))
    data, n_img, options, task = cfg["data"], cfg["images"], cfg["options"], cfg["task"]
    eps = set()
    for x in a.episodes.split(","):
        lo, _, hi = x.partition("-")
        eps |= set(range(int(lo), int(hi or lo) + 1))
    ds = Steps(data, eps, n_img)
    episode = np.load(os.path.join(data, "lowdim.npz"))["episode"]
    dev = "cuda"

    processor = AutoProcessor.from_pretrained(MODEL)
    processor.image_processor.do_image_splitting = False
    msg = [{"role": "user", "content": [{"type": "image"}] * n_img + [{"type": "text", "text": prompt_text(task, options, n_img)}]}]
    prompt = processor.apply_chat_template(msg, add_generation_prompt=True)
    imgs0 = ds[0][0]
    base = processor(text=[prompt], images=[imgs0], return_tensors="pt")["input_ids"][0].tolist()
    answers = []
    for o in options:                                     # 학습 때와 똑같이 붙여서 token 으로 나눈다
        full = processor(text=[prompt + " " + o + END], images=[imgs0], return_tensors="pt")["input_ids"][0].tolist()
        assert full[:len(base)] == base
        answers.append(full[len(base):])
    print("선택지별 답 token 수:", {o: len(t) for o, t in zip(options, answers)})

    model = load_model(a.run, a.which, dev)
    loader = torch.utils.data.DataLoader(ds, batch_size=a.batch, shuffle=False, num_workers=a.workers, collate_fn=Collate(processor, prompt, options, False))
    print(f"{a.run}/{a.which} 로 episode {span(eps)} 의 {len(ds):,} 표본 (2 Hz, 시간 순서) 을 읽는다", flush=True)

    out, agree, n_chk, t0 = [], 0, 0, time.time()
    for b, (enc, _) in enumerate(loader):
        enc = {k: v.to(dev) for k, v in enc.items()}
        lp = option_logp(model, enc, answers)
        out.append(lp.cpu().numpy())
        if b < 2:                                         # 확인: 글로 답하게 했을 때와 같은 단계를 고르는가
            with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
                g = model.generate(**enc, max_new_tokens=12, do_sample=False)
            txt = processor.batch_decode(g[:, enc["input_ids"].shape[1]:], skip_special_tokens=True)
            agree += int((np.array([match(t, options) for t in txt]) == lp.argmax(dim=1).cpu().numpy()).sum()); n_chk += len(txt)
            if b == 1:
                print(f"확인: 글로 답한 것과 확률이 가장 큰 선택지가 같은 비율 {agree} / {n_chk}", flush=True)
        if (b + 1) % 50 == 0:
            el = time.time() - t0
            print(f"  {b + 1} / {len(loader)} batch  걸린 시간 {hms(el)}  남은 시간 {hms(el / (b + 1) * (len(loader) - b - 1))}", flush=True)
        if a.max_batches and b + 1 >= a.max_batches:
            break
    logp = np.concatenate(out)
    n = len(logp)
    t = np.array([i[1] for i in ds.items[:n]])
    dst = a.out or os.path.join(a.run, f"scores_{a.which}_{a.episodes.replace(',', '_')}.npz")
    np.savez(dst, episode=episode[t], t=t, label=ds.labels[:n], logp=logp, options=np.array(options))
    acc = float((logp.argmax(axis=1) == ds.labels[:n]).mean())
    print(f"저장 {dst}  ({n:,} 표본, 걸린 시간 {hms(time.time() - t0)}).  프레임 정확도 {acc * 100:.1f} %")


if __name__ == "__main__":
    main()
