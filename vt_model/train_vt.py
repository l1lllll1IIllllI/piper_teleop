"""
비전 교시 모델 — 한 network 로 "사람 명령 + 로봇이 본 장면 → 로봇 명령" 을 학습한다

입력 (10 Hz 한 시점)
    영상        카메라 1 대 (168 x 224 x 3)
    로봇 상태    양 손끝 자세 12 + 손 열림 2 + 관절 17 (허리 3, 왼팔 7, 오른팔 7)
    사람 명령    지난 1 초 (10 step) 의 손끝 목표 12 + 손 열림 명령 2. 학습 때 일부러 망가뜨린다 (아래)
    믿음 수준    사람 명령이 얼마나 망가졌는지 s (0 ~ 1) 와 "사람 명령 없음" 표시
출력
    앞으로 1.6 초 (16 step) 의 손끝 목표 12, 손 열림 2, 관절 목표 17
    지금 단계 (8 종류 중 하나)

학습 방법: 시연의 깨끗한 명령을 정답으로 두고, 입력 쪽 사람 명령에만 잡음 · 치우침 · 빠짐을 넣는다.
    s 가 0 이면 사람 명령을 그대로 내면 되고, s 가 크면 영상과 로봇 상태로 고쳐야 하며, 사람 명령이 없으면 혼자 정해야 한다 (정책).
    → 교시 보조와 혼자 하는 정책이 같은 network 의 두 끝이 된다.
    잡음 크기는 HO-Cap 에서 잰 손 추정 오차 (위치 90 % 값 17 ~ 33 mm, 방향 90 % 값 8 ~ 13 deg) 를 덮도록 최대 30 mm, 15 deg 로 둔다.

데이터: vt_model/prep_g1.py 가 만든 공개 G1 UTTER 조립 시연. 사람의 원래 입력은 데이터에 없어서, 조작자가 낸 손끝 목표 (ee_action) 를 사람 명령으로 쓴다.

실행:  ~/lerobot_env/bin/python -I vt_model/train_vt.py --out vt_model/runs/full --epochs 80
"""

import argparse
import json
import math
import os
import subprocess
import time
import unicodedata

import numpy as np
import psutil
import torch
import torch.nn as nn
import torch.nn.functional as F
import torchvision

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(REPO, "datasets/derived/g1_utter_10hz")
RESNET18 = os.path.expanduser("~/.cache/torch/hub/checkpoints/resnet18-f37072fd.pth")

HIST, CHUNK = 10, 16
MAX_POS_M, MAX_ROT_RAD, MAX_HAND = 0.03, math.radians(15.0), 0.5
FRAME_DROP = 0.3                 # s = 1 일 때 한 step 이 빠질 확률
P_NO_HUMAN = 0.25                # 학습 때 사람 명령을 통째로 지우는 비율
POS = [0, 1, 2, 6, 7, 8]         # 손끝 12 = 왼 (위치 3, 회전 3) + 오른 (위치 3, 회전 3)
ROT = [3, 4, 5, 9, 10, 11]


class Windows(torch.utils.data.Dataset):

    def __init__(self, root, episodes, stats=None):
        self.root = root
        meta = json.load(open(os.path.join(root, "meta.json")))
        self.meta = meta
        d = np.load(os.path.join(root, "lowdim.npz"))
        self.d = {k: d[k] for k in d.files}
        self.shape = (meta["total"],) + tuple(meta["shape"])
        self.frames = None
        idx = []
        for e in meta["episodes"]:
            if e["episode"] in episodes:
                n = min(e["length"], e["decoded"])
                idx.append(np.arange(e["start"] + HIST - 1, e["start"] + n - CHUNK + 1))
        self.idx = np.concatenate(idx)
        if stats is None:
            rows = np.unique(np.concatenate([self.idx + k for k in range(-HIST + 1, CHUNK)]))
            stats = {}
            for name, key in (("ee", "ee_action"), ("hand", "hand_cmd"), ("q", "q_des")):
                x = self.d[key][rows]
                stats[name] = (x.mean(0).astype(np.float32), np.maximum(x.std(0), 1e-3).astype(np.float32))
        self.stats = stats

    def __len__(self):
        return len(self.idx)

    def __getitem__(self, i):
        if self.frames is None:
            self.frames = np.memmap(os.path.join(self.root, "frames.u8"), dtype=np.uint8, mode="r", shape=self.shape)
        t = int(self.idx[i])
        d = self.d
        h, c = slice(t - HIST + 1, t + 1), slice(t, t + CHUNK)
        return dict(img=torch.from_numpy(np.array(self.frames[t])),
                    ee_state=torch.from_numpy(d["ee_state"][t]), hand_state=torch.from_numpy(d["hand_state"][t]), q=torch.from_numpy(d["q"][t]),
                    cmd=torch.from_numpy(np.concatenate([d["ee_action"][h], d["hand_cmd"][h]], axis=1)),
                    ee=torch.from_numpy(d["ee_action"][c]), hand=torch.from_numpy(d["hand_cmd"][c]), qd=torch.from_numpy(d["q_des"][c]),
                    task=int(d["task"][t]))


def corrupt(cmd, s, no_human, gen):
    """
    사람 명령 (B, HIST, 14, 실제 단위) 을 망가뜨린다. s (B,) 0 ~ 1, no_human (B,) bool
    위치와 방향 각각: 창 전체에 같은 치우침 + step 마다 다른 흔들림 (둘의 크기가 같음). s 에 비례.
    return: 망가진 명령, valid (B, HIST) — 빠진 step 은 0. 마지막 (지금) step 은 사람 명령이 있으면 항상 남긴다
    """

    B = cmd.shape[0]
    rn = lambda *shape: torch.randn(*shape, device=cmd.device, generator=gen)
    out = cmd.clone()
    sc = s.view(B, 1, 1) * 0.7071
    out[:, :, POS] += MAX_POS_M * sc * (rn(B, 1, 6) + rn(B, HIST, 6))
    out[:, :, ROT] += MAX_ROT_RAD * sc * (rn(B, 1, 6) + rn(B, HIST, 6))
    out[:, :, 12:] += MAX_HAND * sc * (rn(B, 1, 2) + rn(B, HIST, 2))
    valid = (torch.rand(B, HIST, device=cmd.device, generator=gen) > FRAME_DROP * s.view(B, 1)).float()
    valid[:, -1] = 1.0
    valid = valid * (~no_human).float().view(B, 1)
    return out, valid


def corrupt_real(cmd, s, no_human, bank, gen):
    """
    사람 명령에 실제 손 추정 오차 조각 (open_eval/make_noise_bank.py) 을 더한다. 팔마다 다른 조각을 뽑는다.
    s (B,) 0 ~ 1: 조각에 곱하는 배율은 2 s → s = 0.5 가 "잰 그대로", 1 이 두 배. 손을 못 찾은 step 은 valid 0 (두 팔 중 하나라도)
    손 열림 명령은 실제 오차를 잰 것이 없어 Gaussian 을 그대로 쓴다
    """

    B = cmd.shape[0]
    pos, rot, val = bank
    out = cmd.clone()
    k = (2.0 * s).view(B, 1, 1)
    valid = torch.ones(B, HIST, device=cmd.device)
    for pc, rc in (([0, 1, 2], [3, 4, 5]), ([6, 7, 8], [9, 10, 11])):
        i = torch.randint(0, pos.shape[0], (B,), device=cmd.device, generator=gen)
        out[:, :, pc] += k * pos[i]
        out[:, :, rc] += k * rot[i]
        valid = valid * torch.where((s > 0).view(B, 1), val[i], torch.ones_like(val[i]))
    out[:, :, 12:] += MAX_HAND * s.view(B, 1, 1) * 0.7071 * (torch.randn(B, 1, 2, device=cmd.device, generator=gen)
                                                           + torch.randn(B, HIST, 2, device=cmd.device, generator=gen))
    valid[:, -1] = 1.0
    valid = valid * (~no_human).float().view(B, 1)
    return out, valid


def mlp(i, o, d):
    return nn.Sequential(nn.Linear(i, d), nn.GELU(), nn.Linear(d, o))


class VTModel(nn.Module):

    def __init__(self, stats, n_tasks, d=256, use_image=True):
        super().__init__()
        for name, (m, sd) in stats.items():
            self.register_buffer(f"{name}_mean", torch.as_tensor(m))
            self.register_buffer(f"{name}_std", torch.as_tensor(sd))
        self.register_buffer("img_mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1) * 255)
        self.register_buffer("img_std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1) * 255)
        self.use_image = use_image
        if use_image:
            net = torchvision.models.resnet18(weights=None)
            net.load_state_dict(torch.load(RESNET18, map_location="cpu"))
            self.cnn = nn.Sequential(*list(net.children())[:-2])
            self.img_proj = nn.Conv2d(512, d, 1)
            self.img_pos = nn.Parameter(torch.zeros(1, 64, d))
        self.state_in = mlp(12 + 2 + 17, d, d)
        self.cmd_in = mlp(14 + 1, d, d)
        self.cmd_pos = nn.Parameter(torch.zeros(1, HIST, d))
        self.level_in = mlp(2, d, d)
        self.cls = nn.Parameter(torch.zeros(1, 1, d))
        self.kind = nn.Parameter(torch.zeros(5, d))                    # cls, 믿음 수준, 영상, 상태, 사람 명령
        self.enc = nn.TransformerEncoder(nn.TransformerEncoderLayer(d, 8, 4 * d, 0.1, batch_first=True, norm_first=True), 4)
        self.dec = nn.TransformerDecoder(nn.TransformerDecoderLayer(d, 8, 4 * d, 0.1, batch_first=True, norm_first=True), 3)
        self.query = nn.Parameter(torch.zeros(1, CHUNK, d))
        self.out_ee, self.out_hand, self.out_q, self.out_task = nn.Linear(d, 12), nn.Linear(d, 2), nn.Linear(d, 17), nn.Linear(d, n_tasks)
        for p in (self.cmd_pos, self.cls, self.kind, self.query):
            nn.init.normal_(p, std=0.02)
        for l in (self.out_ee, self.out_hand, self.out_q):
            nn.init.zeros_(l.weight); nn.init.zeros_(l.bias)             # 처음에는 "사람 명령 그대로 / 지금 자세 그대로"

    def norm(self, x, name):
        return (x - getattr(self, f"{name}_mean")) / getattr(self, f"{name}_std")

    def denorm(self, x, name):
        return x * getattr(self, f"{name}_std") + getattr(self, f"{name}_mean")

    def forward(self, img, ee_state, hand_state, q, cmd, valid, s, no_human):
        """cmd: 망가진 사람 명령 (B, HIST, 14, 실제 단위). return: 실제 단위의 ee (B, CHUNK, 12), hand, q 와 task logit"""

        B = cmd.shape[0]
        ee_s, hand_s, q_s = self.norm(ee_state, "ee"), self.norm(hand_state, "hand"), self.norm(q, "q")
        cmd_n = torch.cat([self.norm(cmd[..., :12], "ee"), self.norm(cmd[..., 12:], "hand")], dim=-1) * valid.unsqueeze(-1)
        nh = no_human.float()
        toks = [self.cls.expand(B, -1, -1) + self.kind[0],
                self.level_in(torch.stack([s * (1 - nh), nh], dim=1)).unsqueeze(1) + self.kind[1]]
        if self.use_image:
            f = self.img_proj(self.cnn((img.permute(0, 3, 1, 2).float() - self.img_mean) / self.img_std))
            f = f.flatten(2).transpose(1, 2)
            toks.append(f + self.img_pos[:, : f.shape[1]] + self.kind[2])
        toks.append(self.state_in(torch.cat([ee_s, hand_s, q_s], dim=-1)).unsqueeze(1) + self.kind[3])
        toks.append(self.cmd_in(torch.cat([cmd_n, valid.unsqueeze(-1)], dim=-1)) + self.cmd_pos + self.kind[4])
        mem = self.enc(torch.cat(toks, dim=1))
        h = self.dec(self.query.expand(B, -1, -1), mem)

        # 기준값에 더하는 꼴: 사람 명령이 있으면 지금의 사람 명령, 없으면 지금의 로봇 상태
        has = valid[:, -1:].unsqueeze(-1)
        base_ee = has * cmd_n[:, -1:, :12] + (1 - has) * ee_s.unsqueeze(1)
        base_hand = has * cmd_n[:, -1:, 12:] + (1 - has) * hand_s.unsqueeze(1)
        ee = self.denorm(base_ee + self.out_ee(h), "ee")
        hand = self.denorm(base_hand + self.out_hand(h), "hand")
        qd = self.denorm(q_s.unsqueeze(1) + self.out_q(h), "q")
        return ee, hand, qd, self.out_task(mem[:, 0])


def augment(img, gen):
    """영상 (B, H, W, 3 uint8) 을 조금 옮기고 밝기를 바꾼다"""

    B, H, W, _ = img.shape
    x = img.permute(0, 3, 1, 2).float()
    pad = 12
    x = F.pad(x, (pad, pad, pad, pad), mode="replicate")
    dx = torch.randint(0, 2 * pad + 1, (B,), device=img.device, generator=gen)
    dy = torch.randint(0, 2 * pad + 1, (B,), device=img.device, generator=gen)
    ix = (torch.arange(W, device=img.device).view(1, 1, W) + dx.view(B, 1, 1)).expand(B, H, W)
    iy = (torch.arange(H, device=img.device).view(1, H, 1) + dy.view(B, 1, 1)).expand(B, H, W)
    x = x[torch.arange(B, device=img.device).view(B, 1, 1), :, iy, ix]            # (B, H, W, 3)
    gain = 1.0 + 0.4 * (torch.rand(B, 1, 1, 1, device=img.device, generator=gen) - 0.5)
    return (x * gain).clamp(0, 255)


def errors(ee, qd, b):
    """(지금 step 의 손끝 위치 오차 mm, 방향 오차 deg, 창 전체 위치 오차 mm, 지금 step 의 관절 오차 deg) — 표본별"""

    dp = (ee - b["ee"])[..., POS].reshape(*ee.shape[:2], 2, 3).norm(dim=-1).mean(-1) * 1000
    dr = torch.rad2deg((ee - b["ee"])[..., ROT].reshape(*ee.shape[:2], 2, 3).norm(dim=-1).mean(-1))
    dq = torch.rad2deg((qd - b["qd"]).abs().mean(-1))
    return dp[:, 0], dr[:, 0], dp.mean(1), dq[:, 0]


CONDITIONS_REAL = [("사람 명령 깨끗함", 0.0, False), ("실제 오차의 절반 (s=0.25)", 0.25, False), ("실제 오차 그대로 (s=0.5)", 0.5, False),
                   ("실제 오차의 두 배 (s=1)", 1.0, False), ("사람 명령 없음 (정책)", 0.0, True)]
CONDITIONS = [("사람 명령 깨끗함 (s=0)", 0.0, False), ("잡음 작음 (s=0.25)", 0.25, False), ("잡음 중간 (s=0.5)", 0.5, False), ("잡음 큼 (s=1)", 1.0, False), ("사람 명령 없음 (정책)", 0.0, True)]


@torch.no_grad()
def evaluate(model, loader, dev, n_tasks, noise=corrupt, conditions=None):
    model.eval()
    res = {}
    for name, s_val, drop in (conditions or CONDITIONS):
        gen = torch.Generator(device=dev).manual_seed(1234)
        acc = {k: [] for k in ("pos0", "rot0", "pos", "q0", "raw_pos0", "raw_rot0", "filt_pos0", "filt_rot0", "task_ok", "task")}
        for b in loader:
            b = {k: v.to(dev, non_blocking=True) for k, v in b.items()}
            B = b["cmd"].shape[0]
            s = torch.full((B,), s_val, device=dev)
            nh = torch.full((B,), drop, device=dev, dtype=torch.bool)
            cmd, valid = noise(b["cmd"], s, nh, gen)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                ee, hand, qd, logit = model(b["img"], b["ee_state"], b["hand_state"], b["q"], cmd, valid, s, nh)
            p0, r0, p, q0 = errors(ee.float(), qd.float(), b)
            # 비교 기준: 망가진 사람 명령을 그대로 보냈을 때 (사람 명령이 없으면 지금 손끝 자세를 유지했을 때)
            raw = b["ee_state"] if drop else cmd[:, -1, :12]
            rp, rr, _, _ = errors(raw.unsqueeze(1).expand(-1, CHUNK, -1), b["qd"], b)
            # 두 번째 기준: 최근 3 step 중 남아 있는 사람 명령의 평균 (단순한 저역 통과 필터)
            w = valid[:, -3:].unsqueeze(-1)
            filt = b["ee_state"] if drop else (cmd[:, -3:, :12] * w).sum(1) / w.sum(1).clamp(min=1.0)
            fp, fr, _, _ = errors(filt.unsqueeze(1).expand(-1, CHUNK, -1), b["qd"], b)
            for k, v in (("pos0", p0), ("rot0", r0), ("pos", p), ("q0", q0), ("raw_pos0", rp), ("raw_rot0", rr), ("filt_pos0", fp), ("filt_rot0", fr),
                         ("task_ok", (logit.argmax(-1) == b["task"]).float()), ("task", b["task"].float())):
                acc[k].append(v.cpu())
        a = {k: torch.cat(v).numpy() for k, v in acc.items()}
        r = {k: float(a[k].mean()) for k in ("pos0", "rot0", "pos", "q0", "raw_pos0", "raw_rot0", "filt_pos0", "filt_rot0", "task_ok")}
        r["by_task"] = {int(t): dict(n=int((a["task"] == t).sum()), pos0=float(a["pos0"][a["task"] == t].mean()),
                                     raw_pos0=float(a["raw_pos0"][a["task"] == t].mean()), task_ok=float(a["task_ok"][a["task"] == t].mean()))
                        for t in range(n_tasks) if (a["task"] == t).any()}
        res[name] = r
    model.train()
    return res


def hms(sec):
    sec = int(max(sec, 0))
    return f"{sec // 3600}:{sec % 3600 // 60:02d}:{sec % 60:02d}"


def pad(s, w):
    """화면 폭 기준으로 오른쪽을 채운다 (한글은 두 칸)"""
    n = sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)
    return s + " " * max(w - n, 0)


class Hardware:
    """GPU · CPU · RAM 사용량. nvidia-smi 는 5 초에 한 번만 부른다"""

    def __init__(self):
        self.t, self.gpu = 0.0, None
        self.name = torch.cuda.get_device_name(0)
        psutil.cpu_percent(None)

    def read(self):
        if time.time() - self.t > 5.0:
            try:
                out = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu,power.draw", "--format=csv,noheader,nounits"],
                                     capture_output=True, text=True, timeout=5).stdout.strip().splitlines()[0]
                self.gpu = [float(x) for x in out.split(",")]
            except Exception:
                self.gpu = None
            self.t = time.time()
        return self.gpu

    def line(self):
        g = self.read()
        mine = torch.cuda.max_memory_allocated() / 2 ** 30
        vm = psutil.virtual_memory()
        cpu = f"CPU {psutil.cpu_percent(None):.0f} % ({os.cpu_count()} core)  RAM {vm.used / 2 ** 30:.0f} / {vm.total / 2 ** 30:.0f} GB"
        if g is None:
            return f"GPU {self.name}  이 학습이 쓴 메모리 최대 {mine:.1f} GB   {cpu}"
        return (f"GPU {self.name}  사용률 {g[0]:.0f} %  메모리 {g[1] / 1024:.1f} / {g[2] / 1024:.1f} GB (이 학습 최대 {mine:.1f} GB)"
                f"  온도 {g[3]:.0f} C  전력 {g[4]:.0f} W   {cpu}")


def table(ev):
    rows = [pad("  조건", 30) + pad("손끝 위치 mm: 모델", 22) + pad("그대로", 9) + pad("필터", 9) + pad("| 방향 deg: 모델", 18) + pad("그대로", 9)
            + pad("| 관절 deg", 12) + "| 단계 정확도"]
    for name, v in ev.items():
        rows.append(pad("  " + name, 30) + pad(f"{v['pos0']:6.1f}", 22) + pad(f"{v['raw_pos0']:5.1f}", 9) + pad(f"{v['filt_pos0']:5.1f}", 9)
                    + pad(f"| {v['rot0']:6.1f}", 18) + pad(f"{v['raw_rot0']:5.1f}", 9) + pad(f"| {v['q0']:5.2f}", 12) + f"| {v['task_ok'] * 100:4.0f} %")
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=DATA)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--batch", type=int, default=128)
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--val-episodes", default="8,9")
    ap.add_argument("--no-image", action="store_true", help="영상을 넣지 않는다 (영상이 도움이 되는지 비교용)")
    ap.add_argument("--policy-only", action="store_true", help="사람 명령을 항상 지우고 학습한다 (혼자 하는 정책 기준선)")
    ap.add_argument("--max-steps", type=int, default=0, help="시험용: 이 step 수만 학습")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--noise", choices=["synthetic", "real"], default="synthetic",
                    help="사람 명령에 넣는 잡음: synthetic = Gaussian, real = HO-Cap 에서 잰 실제 손 추정 오차 조각")
    ap.add_argument("--noise-bank", default=os.path.join(REPO, "datasets/derived/hand_noise_bank.npz"))
    ap.add_argument("--log-every", type=int, default=150, help="이 step 마다 진행 한 줄")
    ap.add_argument("--run-index", type=int, default=1, help="여러 학습을 차례로 돌릴 때 몇 번째인지 (전체 남은 시간 계산용)")
    ap.add_argument("--run-total", type=int, default=1)
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    name = os.path.basename(os.path.normpath(a.out))
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    dev = "cuda"
    hw = Hardware()
    meta = json.load(open(os.path.join(a.data, "meta.json")))
    val_eps = set()
    for x in a.val_episodes.split(","):                       # "8,9" 또는 "480-532" 처럼 범위도 받음
        lo, _, hi = x.partition("-")
        val_eps |= set(range(int(lo), int(hi or lo) + 1))
    val_eps &= {e["episode"] for e in meta["episodes"]}
    train_eps = {e["episode"] for e in meta["episodes"]} - val_eps
    tr = Windows(a.data, train_eps)
    va = Windows(a.data, val_eps, stats=tr.stats)
    n_tasks = len(meta["tasks"])

    kw = dict(num_workers=a.workers, pin_memory=True, persistent_workers=a.workers > 0)
    tl = torch.utils.data.DataLoader(tr, batch_size=a.batch, shuffle=True, drop_last=True, **kw)
    vl = torch.utils.data.DataLoader(va, batch_size=256, shuffle=False, **kw)

    model = VTModel(tr.stats, n_tasks, use_image=not a.no_image).to(dev)
    cnn = [p for n, p in model.named_parameters() if n.startswith("cnn.")]
    rest = [p for n, p in model.named_parameters() if not n.startswith("cnn.")]
    opt = torch.optim.AdamW([dict(params=rest, lr=a.lr), dict(params=cnn, lr=a.lr * 0.1)], weight_decay=1e-4)
    total = a.max_steps or a.epochs * len(tl)
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda i: min(1.0, (i + 1) / 500) * 0.5 * (1 + math.cos(math.pi * min(i, total) / total)))
    gen = torch.Generator(device=dev).manual_seed(a.seed)
    json.dump(dict(vars(a), n_train=len(tr), n_val=len(va), tasks=meta["tasks"], hist=HIST, chunk=CHUNK,
                   max_pos_m=MAX_POS_M, max_rot_deg=math.degrees(MAX_ROT_RAD)), open(os.path.join(a.out, "config.json"), "w"), ensure_ascii=False, indent=1)

    bar = "=" * 118
    noise_tr, noise_va, conditions = corrupt, corrupt, CONDITIONS
    if a.noise == "real":
        nb = np.load(a.noise_bank)
        part = lambda m: tuple(torch.as_tensor(nb[k][m]).to(dev) for k in ("pos", "rot", "valid"))
        bank_tr, bank_va = part(~nb["is_val"]), part(nb["is_val"])
        noise_tr = lambda c, s, nh, g: corrupt_real(c, s, nh, bank_tr, g)
        noise_va = lambda c, s, nh, g: corrupt_real(c, s, nh, bank_va, g)
        conditions = CONDITIONS_REAL
    kind = "영상 없음" if a.no_image else ("사람 명령 없이 (정책만)" if a.policy_only else "영상 + 망가뜨린 사람 명령")
    print(bar)
    print(f"비전 교시 모델 학습  [{name}]  ({a.run_index} / {a.run_total} 번째 학습)   종류: {kind}")
    print(f"데이터: 공개 G1 UTTER 조립 시연, 10 Hz.  학습 {len(tr):,} 창 (episode {sorted(train_eps)}),  검증 {len(va):,} 창 (episode {sorted(val_eps)})")
    print(f"모델: 매개변수 {sum(p.numel() for p in model.parameters()) / 1e6:.1f} M,  입력 = 영상 1 장 + 로봇 상태 31 + 사람 명령 {HIST} step,  출력 = 앞으로 {CHUNK} step 의 손끝 12 · 손 2 · 관절 17 + 단계")
    print("잡음: " + (f"실제 손 추정 오차 조각 (HO-Cap, 학습용 {bank_tr[0].shape[0]:,} 개 · 검증용 {bank_va[0].shape[0]:,} 개, sequence 가 서로 다름)" if a.noise == "real"
                    else f"Gaussian (s = 1 일 때 축마다 위치 {MAX_POS_M * 1000:.0f} mm, 방향 {math.degrees(MAX_ROT_RAD):.0f} deg)"))
    print(f"계획: {a.epochs} epoch x {len(tl)} step = {total:,} step,  batch {a.batch},  seed {a.seed}")
    print(hw.line())
    print(bar, flush=True)

    step, best, best_epoch, t0 = 0, 1e9, -1, time.time()
    log = open(os.path.join(a.out, "log.jsonl"), "a")
    ev = None
    for epoch in range(a.epochs):
        run = []
        for b in tl:
            b = {k: v.to(dev, non_blocking=True) for k, v in b.items()}
            B = b["cmd"].shape[0]
            s = torch.rand(B, device=dev, generator=gen)
            s = s * (torch.rand(B, device=dev, generator=gen) > 0.15)                      # 일부는 깨끗한 명령 그대로
            nh = torch.rand(B, device=dev, generator=gen) < (1.0 if a.policy_only else P_NO_HUMAN)
            cmd, valid = noise_tr(b["cmd"], s, nh, gen)
            img = augment(b["img"], gen) if not a.no_image else b["img"]
            with torch.autocast("cuda", dtype=torch.bfloat16):
                ee, hand, qd, logit = model(img, b["ee_state"], b["hand_state"], b["q"], cmd, valid, s, nh)
            l_ee = F.l1_loss(model.norm(ee.float(), "ee"), model.norm(b["ee"], "ee"))
            l_hand = F.l1_loss(model.norm(hand.float(), "hand"), model.norm(b["hand"], "hand"))
            l_q = F.l1_loss(model.norm(qd.float(), "q"), model.norm(b["qd"], "q"))
            l_task = F.cross_entropy(logit.float(), b["task"])
            loss = l_ee + l_hand + l_q + 0.2 * l_task
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            opt.step(); sched.step()
            run.append([loss.item(), l_ee.item(), l_hand.item(), l_q.item(), l_task.item()])
            step += 1
            if step % a.log_every == 0:
                el = time.time() - t0
                print(f"  [{name}] epoch {epoch + 1}/{a.epochs}  step {step:,}/{total:,} ({step / total * 100:4.1f} %)  걸린 시간 {hms(el)}  남은 시간 {hms(el / step * (total - step))}"
                      f"  loss {np.mean(run[-a.log_every:], axis=0)[0]:.4f}  {step / el:.1f} step/s", flush=True)
            if a.max_steps and step >= a.max_steps:
                break
        r = np.mean(run, axis=0)
        ev = evaluate(model, vl, dev, n_tasks, noise_va, conditions)
        score = float(np.mean([ev[c[0]]["pos"] for c in conditions]))
        el = time.time() - t0
        left = el / step * (total - step)
        left_all = left + (a.run_total - a.run_index) * (el / step * total)
        rec = dict(epoch=epoch, step=step, minutes=el / 60, loss=float(r[0]), l_ee=float(r[1]), l_hand=float(r[2]), l_q=float(r[3]), l_task=float(r[4]), score=score, val=ev)
        log.write(json.dumps(rec, ensure_ascii=False) + "\n"); log.flush()
        ck = dict(model=model.state_dict(), stats=tr.stats, config=vars(a), epoch=epoch, val=ev, tasks=meta["tasks"])
        torch.save(ck, os.path.join(a.out, "last.pt"))
        if score < best:
            best, best_epoch = score, epoch + 1
            torch.save(ck, os.path.join(a.out, "best.pt"))
        text = "\n".join([
            "-" * 118,
            f"[{name}] epoch {epoch + 1}/{a.epochs} 끝  ({a.run_index} / {a.run_total} 번째 학습)   걸린 시간 {hms(el)}   이 학습 남은 시간 {hms(left)}   전체 남은 시간 약 {hms(left_all)}",
            hw.line(),
            f"학습 loss {r[0]:.4f} (손끝 {r[1]:.3f}, 손 {r[2]:.3f}, 관절 {r[3]:.3f}, 단계 {r[4]:.3f})   속도 {step / el:.1f} step/s   학습률 {sched.get_last_lr()[0]:.1e}",
            f"검증 결과 (학습에 쓰지 않은 episode {sorted(val_eps)}). '그대로' = 망가진 사람 명령을 그냥 보냄, '필터' = 최근 3 step 평균. 숫자가 작을수록 좋음",
            table(ev),
            f"  점수 (다섯 조건의 손끝 위치 오차 평균, 1.6 초 구간) {score:.2f} mm   지금까지 가장 좋은 것: epoch {best_epoch} ({best:.2f} mm) → best.pt",
            "-" * 118])
        print(text, flush=True)
        open(os.path.join(a.out, "status.txt"), "w").write(time.strftime("%Y-%m-%d %H:%M:%S") + "\n" + text + "\n")
        if a.max_steps and step >= a.max_steps:
            break

    print(bar)
    print(f"[{name}] 학습 끝.  걸린 시간 {hms(time.time() - t0)},  가장 좋은 epoch {best_epoch} (점수 {best:.2f} mm)")
    print(f"저장: {a.out}/best.pt (가장 좋은 것), last.pt (마지막), log.jsonl (epoch 별 수치), status.txt (마지막 상태)")
    print(bar, flush=True)


if __name__ == "__main__":
    main()
