"""
그림 1 의 ② "지금 단계를 판단한다" — VLM (SmolVLM2 500M) 이 카메라 영상을 보고 지금 조립의 어느 단계인지 답한다

입력    영상 3 장 (2 초 전, 1 초 전, 지금) + 글 (작업 설명과 단계 목록 — 작업 명세에서 온다. 코드에 단계 이름을 박아 두지 않는다)
출력    단계 이름 (글)
학습    사전 학습된 VLM 에 LoRA 를 붙여 공개 G1 UTTER 시연의 단계 label 로 추가 학습한다
비교    학습 전의 VLM 그대로 (zero-shot), 가장 흔한 단계만 답하는 경우

데이터: vt_model/prep_g1.py --size 336x448 로 만든 배열. 2 Hz 로 뽑아 쓴다.

실행:  ~/lerobot_env/bin/python -I vt_model/train_step_vlm.py --out vt_model/runs/vlm_step --epochs 5
"""

import argparse
import difflib
import json
import math
import os
import sys
import time

import numpy as np
import torch
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from train_vt import Hardware, hms, pad          # noqa: E402  진행 표시에 쓰는 것만

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(REPO, "datasets/derived/g1_utter_10hz_448")
MODEL = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"
END = "<end_of_utterance>"
SAMPLE_HZ = 2.0                  # 표본은 0.5 초마다
PAST_S = (2.0, 1.0, 0.0)         # 2 초 전, 1 초 전, 지금


def span(eps):
    """episode 번호 묶음을 짧게: 0-479 (480 편)"""
    e = sorted(eps)
    if not e:
        return "없음"
    same = e[-1] - e[0] + 1 == len(e)
    return (f"{e[0]}-{e[-1]}" if same else ",".join(map(str, e)) if len(e) <= 12 else f"{e[0]}..{e[-1]}") + f" ({len(e)} 편)"


def prompt_text(task, options, n_img):
    when = "The images show the scene 2 s ago, 1 s ago and now. " if n_img == 3 else ""
    return (f"A robot is doing this task: {task}. {when}Which step is the robot doing now? "
            f"Choose one of: {'; '.join(options)}. Answer with the step only.")


class Steps(torch.utils.data.Dataset):

    def __init__(self, root, episodes, n_img):
        meta = json.load(open(os.path.join(root, "meta.json")))
        self.root, self.shape, self.n_img = root, (meta["total"],) + tuple(meta["shape"]), n_img
        self.task = np.load(os.path.join(root, "lowdim.npz"))["task"]
        self.frames = None
        self.items = []
        every = max(1, int(round(meta["hz"] / SAMPLE_HZ)))                 # 배열이 10 Hz 면 5 step 마다, 2 Hz 면 매 step
        self.past = tuple(int(round(s * meta["hz"])) for s in PAST_S)
        for e in meta["episodes"]:
            if e["episode"] in episodes:
                n = min(e["length"], e["decoded"])
                self.items += [(e["start"], t) for t in range(e["start"], e["start"] + n, every)]
        self.labels = np.array([self.task[t] for _, t in self.items])

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        if self.frames is None:
            self.frames = np.memmap(os.path.join(self.root, "frames.u8"), dtype=np.uint8, mode="r", shape=self.shape)
        start, t = self.items[i]
        past = self.past if self.n_img == 3 else (0,)
        imgs = [Image.fromarray(np.array(self.frames[max(start, t - p)])) for p in past]
        return imgs, int(self.task[t])


class Collate:
    """영상과 글을 VLM 입력으로 묶는다. 학습 때는 정답 글까지 붙이고, 정답이 아닌 자리의 label 은 -100"""

    def __init__(self, processor, prompt, options, train):
        self.p, self.options, self.train = processor, options, train
        n_img = prompt.count("<image>")
        self.prompt = prompt
        self.n_img = n_img

    def __call__(self, batch):
        imgs = [b[0] for b in batch]
        y = torch.tensor([b[1] for b in batch])
        if not self.train:
            enc = self.p(text=[self.prompt] * len(batch), images=imgs, return_tensors="pt", padding=True)
            return enc, y
        texts = [self.prompt + " " + self.options[b[1]] + END for b in batch]
        enc = self.p(text=texts, images=imgs, return_tensors="pt", padding=True)
        n_prompt = self.p(text=[self.prompt], images=[imgs[0]], return_tensors="pt")["input_ids"].shape[1]
        labels = enc["input_ids"].clone()
        labels[:, :n_prompt] = -100
        labels[enc["attention_mask"] == 0] = -100
        enc["labels"] = labels
        return enc, y


def match(text, options):
    """VLM 이 낸 글 → 단계 번호. 선택지와 충분히 비슷하지 않으면 -1"""
    t = text.strip().lower().rstrip(".")
    for i, o in enumerate(options):
        if t == o.lower() or t.startswith(o.lower()):
            return i
    r = [difflib.SequenceMatcher(None, t, o.lower()).ratio() for o in options]
    return int(np.argmax(r)) if max(r) >= 0.6 else -1


@torch.no_grad()
def evaluate(model, processor, loader, options, dev):
    model.eval()
    processor.tokenizer.padding_side = "left"
    pred, true = [], []
    for enc, y in loader:
        enc = {k: v.to(dev) for k, v in enc.items()}
        with torch.autocast("cuda", dtype=torch.bfloat16):
            out = model.generate(**enc, max_new_tokens=12, do_sample=False)
        txt = processor.batch_decode(out[:, enc["input_ids"].shape[1]:], skip_special_tokens=True)
        pred += [match(t, options) for t in txt]
        true += y.tolist()
    processor.tokenizer.padding_side = "right"
    model.train()
    pred, true = np.array(pred), np.array(true)
    res = dict(acc=float((pred == true).mean()), none=float((pred < 0).mean()), by={})
    f1 = []
    for c in np.unique(true):
        tp = ((pred == c) & (true == c)).sum()
        rec, prec = tp / max((true == c).sum(), 1), tp / max((pred == c).sum(), 1)
        f = 2 * rec * prec / max(rec + prec, 1e-9)
        f1.append(f)
        res["by"][int(c)] = dict(n=int((true == c).sum()), recall=float(rec), precision=float(prec), f1=float(f), answered=int((pred == c).sum()))
    res["macro_f1"] = float(np.mean(f1))
    res["majority_acc"] = float(np.bincount(true).max() / len(true))
    return res


def report(res, options):
    rows = [f"  정확도 {res['acc'] * 100:.1f} %   단계별 F1 평균 {res['macro_f1'] * 100:.1f} %   선택지에 없는 답 {res['none'] * 100:.1f} %"
            f"   (가장 흔한 단계만 답하면 정확도 {res['majority_acc'] * 100:.1f} %)",
            pad("  단계", 38) + pad("검증 표본", 11) + pad("맞힌 비율", 11) + pad("답한 것 중 맞음", 17) + "이 답을 낸 횟수"]
    for c, v in res["by"].items():
        rows.append(pad("  " + options[c], 38) + pad(f"{v['n']:6d}", 11) + pad(f"{v['recall'] * 100:5.1f} %", 11) + pad(f"{v['precision'] * 100:5.1f} %", 17) + f"{v['answered']:6d}")
    return "\n".join(rows)


def save_weights(model, path):
    """LoRA (PEFT 형식) + 통째로 학습한 영상-글 연결부. PEFT 는 LoRA 만 저장하므로 연결부는 connector.pt 로 따로 둔다"""
    model.save_pretrained(path)
    torch.save({n: p.detach().cpu() for n, p in model.named_parameters() if p.requires_grad and "lora_" not in n}, os.path.join(path, "connector.pt"))


def save_state(path, model, opt, sched, **info):
    """이어서 학습하기 위한 것 전부를 파일 하나로 (다 쓴 뒤에 이름을 바꿔서, 쓰다가 죽어도 앞의 것이 남는다)"""
    torch.save(dict(trainable={n: p.detach().cpu() for n, p in model.named_parameters() if p.requires_grad},
                    opt=opt.state_dict(), sched=sched.state_dict(), **info), path + ".tmp")
    os.replace(path + ".tmp", path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=DATA)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=5)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--lr", type=float, default=1e-4)
    ap.add_argument("--val-episodes", default="8,9")
    ap.add_argument("--images", type=int, default=3, choices=[1, 3], help="VLM 에 주는 영상 수 (3 = 2 초 전, 1 초 전, 지금)")
    ap.add_argument("--task", default="assembling an IKEA children's table (screw four legs into the table base)")
    ap.add_argument("--zero-shot-only", action="store_true", help="학습하지 않고 사전 학습된 VLM 그대로 평가만")
    ap.add_argument("--epoch-steps", type=int, default=0, help="한 epoch 을 이 step 수로 끊는다 (데이터가 클 때 검증을 자주 보려고). 0 이면 데이터 한 바퀴")
    ap.add_argument("--resume", action="store_true", help="out 폴더에 state.pt 가 있으면 마지막으로 끝낸 epoch 다음부터 이어서 학습")
    ap.add_argument("--max-steps", type=int, default=0, help="시험용")
    ap.add_argument("--max-val", type=int, default=0, help="시험용: 검증 표본 수 제한")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--log-every", type=int, default=50)
    ap.add_argument("--run-index", type=int, default=1)
    ap.add_argument("--run-total", type=int, default=1)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    from peft import LoraConfig, get_peft_model
    from transformers import AutoModelForImageTextToText, AutoProcessor

    os.makedirs(a.out, exist_ok=True)
    name = os.path.basename(os.path.normpath(a.out))
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    dev = "cuda"
    hw = Hardware()
    meta = json.load(open(os.path.join(a.data, "meta.json")))
    options = meta["tasks"]
    val_eps = set()
    for x in a.val_episodes.split(","):
        lo, _, hi = x.partition("-")
        val_eps |= set(range(int(lo), int(hi or lo) + 1))
    val_eps &= {e["episode"] for e in meta["episodes"]}
    train_eps = {e["episode"] for e in meta["episodes"]} - val_eps
    tr, va = Steps(a.data, train_eps, a.images), Steps(a.data, val_eps, a.images)
    if a.max_val:
        keep = np.random.default_rng(0).choice(len(va), min(a.max_val, len(va)), replace=False)
        va.items = [va.items[i] for i in keep]; va.labels = va.labels[keep]

    processor = AutoProcessor.from_pretrained(MODEL)
    processor.image_processor.do_image_splitting = False          # 영상 한 장을 조각내지 않는다 (장당 token 수를 작게)
    processor.tokenizer.padding_side = "right"
    msg = [{"role": "user", "content": [{"type": "image"}] * a.images + [{"type": "text", "text": prompt_text(a.task, options, a.images)}]}]
    prompt = processor.apply_chat_template(msg, add_generation_prompt=True)
    model = AutoModelForImageTextToText.from_pretrained(MODEL, dtype=torch.bfloat16).to(dev)

    # 단계가 고르게 나오도록 드문 단계를 더 자주 뽑는다 (빈도의 제곱근에 반비례)
    freq = np.bincount(tr.labels, minlength=len(options)).astype(float)
    w = 1.0 / np.sqrt(np.maximum(freq[tr.labels], 1.0))
    sampler = torch.utils.data.WeightedRandomSampler(torch.as_tensor(w), num_samples=a.epoch_steps * a.batch if a.epoch_steps else len(tr), replacement=True)
    kw = dict(num_workers=a.workers, persistent_workers=a.workers > 0)
    tl = torch.utils.data.DataLoader(tr, batch_size=a.batch, sampler=sampler, drop_last=True, collate_fn=Collate(processor, prompt, options, True), **kw)
    vl = torch.utils.data.DataLoader(va, batch_size=32, shuffle=False, collate_fn=Collate(processor, prompt, options, False), **kw)

    bar = "=" * 118
    print(bar)
    print(f"단계 판단 VLM 학습 (그림 1 의 ②)  [{name}]  ({a.run_index} / {a.run_total} 번째)   VLM: {MODEL}")
    print(f"데이터: 공개 G1 UTTER 조립 시연, 2 Hz.  학습 {len(tr):,} 표본 (episode {span(train_eps)}),  검증 {len(va):,} 표본 (episode {span(val_eps)})")
    print(f"입력: 영상 {a.images} 장 ({meta['shape'][1]} x {meta['shape'][0]}) + 글.  단계 {len(options)} 가지: {'; '.join(options)}")
    print(f"VLM 에 주는 글: {prompt_text(a.task, options, a.images)}")
    print(hw.line())
    print(bar, flush=True)

    spath = os.path.join(a.out, "state.pt")
    state = torch.load(spath, map_location="cpu", weights_only=False) if a.resume and os.path.exists(spath) else None
    log = open(os.path.join(a.out, "log.jsonl"), "a")
    if state is None:
        t0 = time.time()
        zs = evaluate(model, processor, vl, options, dev)
        print(f"[{name}] 학습 전 (사전 학습된 VLM 그대로) — 평가에 {hms(time.time() - t0)}")
        print(report(zs, options), flush=True)
        log.write(json.dumps(dict(epoch=0, val=zs), ensure_ascii=False) + "\n"); log.flush()
    else:
        zs = state["zs"]
        print(f"[{name}] 이어서 학습: epoch {state['epoch']} 까지 끝낸 상태 (step {state['step']:,}, 걸린 시간 {hms(state['elapsed'])}) 에서 다시 시작", flush=True)
    if a.zero_shot_only:
        return

    model = get_peft_model(model, LoraConfig(r=16, lora_alpha=32, lora_dropout=0.05, target_modules=r".*text_model.*\.(q_proj|k_proj|v_proj|o_proj)"))   # 글 쪽에만 (영상 encoder 는 그대로 둠 → 메모리 절약)
    for n, p in model.named_parameters():
        if "connector" in n:
            p.requires_grad = True                                 # 영상 → 글 연결부는 통째로 학습
    params = [p for p in model.parameters() if p.requires_grad]
    n_train, n_all = sum(p.numel() for p in params), sum(p.numel() for p in model.parameters())
    opt = torch.optim.AdamW(params, lr=a.lr, weight_decay=0.01)
    total = a.max_steps or a.epochs * len(tl)
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda i: min(1.0, (i + 1) / 100) * 0.5 * (1 + math.cos(math.pi * min(i, total) / total)))
    print(f"학습하는 매개변수 {n_train / 1e6:.1f} M / 전체 {n_all / 1e6:.0f} M (글 쪽 LoRA + 영상-글 연결부).  계획: {a.epochs} epoch x {len(tl)} step = {total:,} step, batch {a.batch}"
          f"  (학습 표본을 {total * a.batch / max(len(tr), 1):.2f} 바퀴)", flush=True)
    json.dump(dict(vars(a), options=options, n_train=len(tr), n_val=len(va), model=MODEL), open(os.path.join(a.out, "config.json"), "w"), ensure_ascii=False, indent=1)

    step, best, best_epoch, t0, first = 0, -1.0, 0, time.time(), 0
    if state is not None:
        named = dict(model.named_parameters())
        with torch.no_grad():
            for n, v in state["trainable"].items():
                named[n].copy_(v)
        opt.load_state_dict(state["opt"]); sched.load_state_dict(state["sched"])
        step, best, best_epoch, first, t0 = state["step"], state["best"], state["best_epoch"], state["epoch"], time.time() - state["elapsed"]
        torch.manual_seed(a.seed + first)                          # 죽기 전과 같은 표본 순서를 되풀이하지 않게
    for epoch in range(first, a.epochs):
        run = []
        for enc, _ in tl:
            enc = {k: v.to(dev, non_blocking=True) for k, v in enc.items()}
            with torch.autocast("cuda", dtype=torch.bfloat16):
                loss = model(**enc).loss
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(params, 1.0)
            opt.step(); sched.step()
            run.append(loss.item())
            step += 1
            if step % a.log_every == 0:
                el = time.time() - t0
                print(f"  [{name}] epoch {epoch + 1}/{a.epochs}  step {step:,}/{total:,} ({step / total * 100:4.1f} %)  걸린 시간 {hms(el)}  남은 시간 {hms(el / step * (total - step))}"
                      f"  loss {np.mean(run[-a.log_every:]):.4f}  {step / el:.2f} step/s", flush=True)
            if a.max_steps and step >= a.max_steps:
                break
        te = time.time()
        ev = evaluate(model, processor, vl, options, dev)
        el = time.time() - t0
        left = (el / (epoch + 1)) * (a.epochs - epoch - 1) if not a.max_steps else 0.0
        left_all = left + (a.run_total - a.run_index) * (el / (epoch + 1)) * a.epochs
        if ev["macro_f1"] > best:
            best, best_epoch = ev["macro_f1"], epoch + 1
            save_weights(model, os.path.join(a.out, "best_lora"))
        save_weights(model, os.path.join(a.out, "last_lora"))
        save_state(spath, model, opt, sched, step=step, epoch=epoch + 1, best=best, best_epoch=best_epoch, zs=zs, elapsed=el)
        log.write(json.dumps(dict(epoch=epoch + 1, step=step, minutes=el / 60, loss=float(np.mean(run)), val=ev), ensure_ascii=False) + "\n"); log.flush()
        text = "\n".join([
            "-" * 118,
            f"[{name}] epoch {epoch + 1}/{a.epochs} 끝  ({a.run_index} / {a.run_total} 번째)   걸린 시간 {hms(el)} (그중 이번 평가 {hms(time.time() - te)})   이 학습 남은 시간 {hms(left)}   전체 남은 시간 약 {hms(left_all)}",
            hw.line(),
            f"학습 loss {np.mean(run):.4f}   속도 {step / el:.2f} step/s   학습률 {sched.get_last_lr()[0]:.1e}",
            f"검증 결과 (학습에 쓰지 않은 episode {span(val_eps)}, {len(va):,} 표본).  학습 전: 정확도 {zs['acc'] * 100:.1f} %, 단계별 F1 평균 {zs['macro_f1'] * 100:.1f} %",
            report(ev, options),
            f"  지금까지 가장 좋은 것: epoch {best_epoch} (단계별 F1 평균 {best * 100:.1f} %) → best_lora",
            "-" * 118])
        print(text, flush=True)
        open(os.path.join(a.out, "status.txt"), "w").write(time.strftime("%Y-%m-%d %H:%M:%S") + "\n" + text + "\n")
        if a.max_steps and step >= a.max_steps:
            break

    print(bar)
    print(f"[{name}] 학습 끝.  걸린 시간 {hms(time.time() - t0)},  가장 좋은 epoch {best_epoch} (단계별 F1 평균 {best * 100:.1f} %, 학습 전 {zs['macro_f1'] * 100:.1f} %)")
    print(f"저장: {a.out}/best_lora (가장 좋은 것: LoRA + connector.pt), last_lora, state.pt (이어서 학습용), log.jsonl, status.txt")
    print(bar, flush=True)


if __name__ == "__main__":
    main()
