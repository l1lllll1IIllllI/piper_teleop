# Policy Learning from Camera-Captured Human Demonstrations and Teleoperation Data (2023–2026)

Scope: imitation-learning architectures and VLA foundation models that train on teleoperation data and/or co-train on human video; data-scale trends; how much data is needed; support for the AgileX PiPER; a practical 2026 pipeline for a small lab doing bimanual teaching.

Verification legend:
- **[V]** = re-checked this session against the arXiv abstract, project page, or docs.
- **[K]** = well-established paper whose arXiv ID, authors and headline numbers come from prior knowledge. Not re-fetched this session. The IDs are standard and widely cited, but check the exact numbers against the abstract before quoting them in a final report.
- **[U]** = uncertain; the detail could not be confirmed.

---

## 1. Core imitation learning and foundation-model architectures for (bimanual) manipulation

### Takeaway
Two families matter for a 2026 small lab:
- **Single-task policies trained from scratch**, mainly ACT and Diffusion Policy (plus DP3 if you have depth). They need about 50 demos per task and train on one consumer GPU.
- **Pretrained VLAs that you fine-tune**: π0 / π0-FAST / π0.5, GR00T N1.x, SmolVLA, RDT-1B, OpenVLA(-OFT). They bring cross-embodiment priors and language conditioning, and in 2025–2026 they increasingly co-train on human video. RDT-1B and RoboTwin are notable because their bimanual fine-tuning or benchmark embodiment is the AgileX dual-PiPER (Cobot Magic / "AgileX ALOHA") platform.

### Cited Findings

**Single-task imitation-learning policies**

- **ACT / ALOHA**: "Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware". Tony Z. Zhao, Vikash Kumar, Sergey Levine, Chelsea Finn (Stanford/Meta/UC Berkeley). RSS 2023, arXiv 2304.13705.
  - Method: Action Chunking with Transformers, a CVAE-transformer that predicts chunks of joint-position actions. Hardware is a sub-$20k bimanual leader-follower rig.
  - Results: 6 real bimanual tasks (e.g., slotting a battery, opening a cup, threading velcro) at 80–90% success from about 10 minutes / 50 demonstrations per task. [K] — [arXiv](https://arxiv.org/abs/2304.13705)
- **Mobile ALOHA**: Zipeng Fu, Tony Z. Zhao, Chelsea Finn (Stanford). CoRL 2024, arXiv 2401.02117.
  - Setup: whole-body teleop with ACT/Diffusion Policy/VINN, about 50 demos per task.
  - Result: co-training with existing static-ALOHA data raised success by up to 90% (absolute) on mobile tasks. This is a key early "co-training with off-task data" result. [K] — [arXiv](https://arxiv.org/abs/2401.02117)
- **ALOHA Unleashed**: Tony Z. Zhao, Jonathan Tompson, Danny Driess, Pete Florence, et al. (Google DeepMind). CoRL 2024, arXiv 2410.13126.
  - Method: a transformer diffusion policy trained on large-scale ALOHA 2 teleop data.
  - Results: dexterous bimanual tasks such as shoelace tying and hanging a shirt, showing that scaling teleop data plus a diffusion policy works for long, deformable bimanual tasks. Exact demo counts not re-verified. [K/U] — [arXiv](https://arxiv.org/abs/2410.13126)
- **Diffusion Policy**: "Visuomotor Policy Learning via Action Diffusion". Cheng Chi, Siyuan Feng, Yilun Du, Zhenjia Xu, Eric Cousineau, Benjamin Burchfiel, Shuran Song (Columbia/TRI/MIT). RSS 2023 and IJRR 2024, arXiv 2303.04137.
  - Method: DDPM denoising of action sequences with receding-horizon control.
  - Results: average improvement of 46.9% over prior state of the art across 12 tasks from 4 benchmarks. [K] — [arXiv](https://arxiv.org/abs/2303.04137)
- **3D Diffusion Policy (DP3)**: Yanjie Ze, Gu Zhang, Kangning Zhang, Chenyuan Hu, Muhan Wang, Huazhe Xu (Shanghai Qi Zhi / Tsinghua). RSS 2024, arXiv 2403.03954.
  - Method: a diffusion policy conditioned on a compact point-cloud encoding from a single depth camera.
  - Results: 72 simulated tasks with only 10 demos each, about 24% relative improvement over Diffusion Policy. About 85% success on 4 real-robot tasks with roughly 40 demos each. [K] — [arXiv](https://arxiv.org/abs/2403.03954)
- **UMI (Universal Manipulation Interface)**: Cheng Chi, Zhenjia Xu, Chuer Pan, Eric Cousineau, Benjamin Burchfiel, Siyuan Feng, Russ Tedrake, Shuran Song. RSS 2024, arXiv 2402.10329.
  - Method: a hand-held gripper with a GoPro fisheye camera captures in-the-wild demos without a robot. Visual-inertial SLAM recovers end-effector trajectories, which train a Diffusion Policy. Supports bimanual setups.
  - Relevance: the most relevant "camera-captured teaching" data-collection paradigm with real action labels. [K] — [arXiv](https://arxiv.org/abs/2402.10329)

**Generalist VLA foundation models**

- **Octo**: Octo Model Team (Dibya Ghosh, Homer Walke, Karl Pertsch, Kevin Black, Oier Mees, et al.; UC Berkeley/Stanford/CMU). RSS 2024, arXiv 2405.12213.
  - Model: transformer with a diffusion action head, 27M and 93M parameters.
  - Data: about 800k trajectories from Open X-Embodiment.
  - Fine-tuning: adapts to new observation and action spaces. [K] — [arXiv](https://arxiv.org/abs/2405.12213)
- **OpenVLA**: Moo Jin Kim, Karl Pertsch, Siddharth Karamcheti, et al. (Stanford/Berkeley/TRI). CoRL 2024, arXiv 2406.09246.
  - Model: 7B, Llama-2 with DINOv2+SigLIP and discretized action tokens.
  - Data: 970k OXE episodes.
  - Results: +16.5% absolute over RT-2-X (55B) across 29 tasks. LoRA fine-tuning fits on consumer GPUs. [K] — [arXiv](https://arxiv.org/abs/2406.09246)
- **OpenVLA-OFT**: "Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success". Moo Jin Kim, Chelsea Finn, Percy Liang. arXiv 2502.19645 (RSS 2025).
  - Method: parallel decoding, action chunking, continuous actions and an L1 loss.
  - Results: about 97% on LIBERO, plus real bimanual ALOHA tasks where it beat π0, RDT-1B, ACT and DP. [K] — [arXiv](https://arxiv.org/abs/2502.19645)
- **π0**: Kevin Black, Noah Brown, Danny Driess, et al. (Physical Intelligence). arXiv 2410.24164 (RSS 2025).
  - Model: about 3B, a PaliGemma VLM plus a flow-matching "action expert" that outputs 50 Hz action chunks.
  - Data: about 10k hours across 7 robot configurations and 68 tasks, plus OXE.
  - Fine-tuning tasks include laundry folding and box assembly, which are bimanual. [K] — [arXiv](https://arxiv.org/abs/2410.24164)
- **π0-FAST**: "FAST: Efficient Action Tokenization for VLA Models". Karl Pertsch, Kyle Stachowicz, Brian Ichter, et al. (Physical Intelligence). arXiv 2501.09747.
  - Method: DCT + BPE action tokenization, which lets autoregressive VLAs handle high-frequency dexterous tasks.
  - Result: matches diffusion π0 with up to about 5x faster training. [K] — [arXiv](https://arxiv.org/abs/2501.09747)
- **π0.5**: "a VLA with Open-World Generalization". Physical Intelligence. arXiv 2504.16054.
  - Method: co-trains on heterogeneous data (multi-robot, web VLM data, high-level semantic subtask prediction).
  - Results: mobile manipulators cleaning unseen homes.
  - Availability: weights are in openpi and LeRobot (`lerobot/pi05_base`, [V] via LeRobot docs below). [K] — [arXiv](https://arxiv.org/abs/2504.16054)
- **RDT-1B (Robotics Diffusion Transformer)**: Songming Liu, Lingxuan Wu, Bangguo Li, et al., Jun Zhu (Tsinghua). ICLR 2025, arXiv 2410.07864.
  - Model: 1.2B diffusion transformer with a "physically interpretable unified action space".
  - Data: pretrained on 46 datasets with more than 1M episodes. Fine-tuned on a self-collected bimanual dataset of more than 6k episodes on the **AgileX dual-arm (Cobot Magic / ALOHA-style, PiPER-based) robot**.
  - Results: reports 1–5-shot learning of new skills. Directly relevant to PiPER users. [K] — [arXiv](https://arxiv.org/abs/2410.07864)
- **GR00T N1**: NVIDIA (Johan Bjorck, Fernando Castañeda, Nikita Cherniadev, et al.; leads Linxi "Jim" Fan, Yuke Zhu). arXiv 2503.14734 (March 2025).
  - Model: dual-system VLA, an Eagle VLM ("System 2") plus a flow-matching DiT action head ("System 1").
  - Data pyramid: web data and human video at the base, then synthetic/sim, then real robot.
  - Human video without actions is labeled two ways: (a) latent actions from a VQ-VAE trained on frame pairs, whose encoder acts as an inverse-dynamics model and is treated as a distinct "LAPA" embodiment; (b) IDM pseudo-labels for "neural trajectories" from video generation. Real and neural trajectories were sampled 1:1 in post-training. [V] — [arXiv PDF](https://arxiv.org/pdf/2503.14734)
- **GR00T N1.5 / N1.6**: these exist and are integrated in LeRobot as `groot` [V via LeRobot hardware guide]. A CoRL 2026 paper benchmarks GR00T-N1.6 at 47.6% vs 64.8% for its own method [V]. I could not confirm N1.5/N1.6 data recipes from a primary source this session. Prior knowledge (not re-verified) says N1.5 added a FLARE-style future-latent objective so it could learn from human egocentric video. [U] — [LAPT-Scale arXiv](https://arxiv.org/abs/2610.13732)
- **SmolVLA**: Hugging Face. arXiv 2506.01844 (2025).
  - Model: about 450M parameters.
  - Data: pretrained on community LeRobot datasets (low-cost SO-100/101 arms).
  - Use: the designated "small VLA" in LeRobot. [K for paper; V for LeRobot integration] — [LeRobot docs](https://huggingface.co/docs/lerobot/hardware_guide)
- **Other VLAs integrated in LeRobot (late 2026)**: `pi0`, `pi0_fast`, `pi05`, `xvla` (X-VLA), `wall_x`, `groot`, `eo1`, `smolvla`, `act`, `diffusion`, `multi_task_dit`, `vqbet`, `tdmpc`, `sac`. [V] — [LeRobot Compute & HW Guide](https://huggingface.co/docs/lerobot/hardware_guide)

**Large datasets**

- **Open X-Embodiment (OXE) / RT-X**: Open X-Embodiment Collaboration. ICRA 2024, arXiv 2310.08864.
  - Data: more than 1M trajectories from 22 robot embodiments, pooled from 21 institutions, covering 527 skills.
  - Result: RT-1-X showed about 50% higher success than robot-specific models on the contributing labs' tasks. [K] — [arXiv](https://arxiv.org/abs/2310.08864)
- **DROID**: Alexander Khazatsky, Karl Pertsch, et al. RSS 2024, arXiv 2403.12945.
  - Data: 76k Franka teleop trajectories (about 350 hours) across 564 scenes and 86 tasks, collected by 13 institutions. [K] — [arXiv](https://arxiv.org/abs/2403.12945)
- **AgiBot World Colosseo**: AgiBot World Team (AgiBot / Shanghai AI Lab). arXiv 2503.06669 (2025).
  - Data: more than 1M trajectories from about 100 dual-arm robots covering 217 tasks.
  - Model: GO-1, a generalist policy using latent actions learned from video.
  - Results: claims large gains over policies trained on OXE. Exact percentage not re-verified. [K/U] — [arXiv](https://arxiv.org/abs/2503.06669)

### Inferences
- For bimanual "assembly-like" tasks with a camera-plus-leader-arm setup, ACT remains the lowest-risk baseline. Diffusion Policy is the typical second baseline. π0/π0.5 fine-tuning is the current strong option when GPU memory (≥40 GB) is available.
- RDT-1B and RoboTwin 2.0 (see §5) target the AgileX dual-PiPER platform, so they are the most embodiment-matched pretrained resources for a PiPER bimanual lab.

### Gaps
- GR00T N1.5 / N1.6 technical details (human-video objective, data mix) were not confirmed from a primary NVIDIA source in this session.
- AgiBot World GO-1's exact reported gain and the ALOHA Unleashed demo counts were not re-verified.

---

## 2. How human video is incorporated (latent actions, hand-pose-as-action, retargeting, co-training ratios) and reported gains

### Takeaway
By 2026 there are three dominant recipes:
1. **Latent-action pretraining** from unlabeled video: LAPA, GR00T N1, AgiBot GO-1, LAPT-Scale, EXE.
2. **Hand/wrist pose as an explicit action**, retargeted to the robot: EgoVLA, Being-H0, EgoScale, ACE-Ego-0, and Physical Intelligence's human-to-robot transfer.
3. **Embodiment-gap closing via co-training with a small amount of aligned human-robot data**: EgoMimic, EgoScale "mid-training".

Reported gains are substantial, for example:
- EgoScale: +54% average success.
- π0.5 + human data: about 2x on target generalization tasks.
- LAPT-Scale: 63.3% → 85.0% as human video grows from 1K to 5K hours.

Physical Intelligence finds that human-to-robot transfer emerges only with enough robot pretraining scale and diversity. A systematic TRI-affiliated study found that VL data and cross-embodiment robot data are reliably effective co-training modalities.

### Cited Findings

**Latent-action pretraining**

- **LAPA**: "Latent Action Pretraining from Videos". Seonghyeon Ye, Joel Jang, Byeongguk Jeon, et al., Minjoon Seo (KAIST, UW, Microsoft, NVIDIA, AI2). ICLR 2025, arXiv 2410.11758.
  - Method: (1) a VQ-VAE latent action quantizer on frame pairs; (2) a VLA pretrained to predict latent actions from video, including human Something-Something-v2; (3) fine-tuning on a small amount of robot data to map latents to real actions.
  - Results: reported to outperform OpenVLA trained with ground-truth robot actions on real tasks, at much lower pretraining compute. Exact % not re-verified. [K] — [arXiv](https://arxiv.org/abs/2410.11758)
- **GR00T N1**: VQ-VAE latent actions on human ego video, treated as a "LAPA" embodiment, plus IDM pseudo-labels on generated video; 1:1 real:neural sampling in post-training. [V] — [arXiv](https://arxiv.org/pdf/2503.14734)
- **LAPT-Scale**: "Scaling Embodied Policies with Latent Action Pre-Training on Human Videos". Zhiyuan Xiang, Peidong Liu, Mingyang Li, Jiawei Li, Wenhow Li, Wenbo Ding, Xiang Deng. arXiv 2610.13732 (Oct 2026), noted as accepted at CoRL 2026.
  - Method: continuous (not VQ) latent actions with perceptual, semantic and optical-flow alignment, trained on 23.3K hours of egocentric video. Pipeline: latent pretraining, then embodiment alignment, then task post-training.
  - Results: real-robot success 63.3% → 85.0% as annotated human video scales 1K → 5K hours. Reports 64.8% vs GR00T-N1.6's 47.6% on a benchmark. [V] — [arXiv](https://arxiv.org/abs/2610.13732)
- **EXE**: "Egocentric Cross-Embodiment Pretraining via Factorized Latent Actions for VLA Models". arXiv 2610.33685 (reported submitted 24 Oct 2026).
  - Method: factorizes latent actions into shared manipulation priors and embodiment-specific parts; a three-stage pipeline interleaves human hand-pose data with robot demos.
  - Status: only a search snippet was seen. Authors and numbers are unverified, so treat as [U]. — [arXiv](https://arxiv.org/abs/2610.33685)

**Hand-pose-as-action, retargeted to the robot**

- **EgoVLA**: "Learning Vision-Language-Action Models from Egocentric Human Videos". Ruihan Yang, Xiaolong Wang, et al. (UC San Diego / NVIDIA). arXiv 2507.12440 (July 2025).
  - Method: the VLA predicts human wrist pose and hand joint angles from egocentric video. Robot actions come from inverse kinematics (wrist → end-effector) and hand retargeting, then fine-tuning on a small set of robot demos.
  - Benchmark: introduces the Isaac-Lab "Ego Humanoid Manipulation Benchmark". [V-snippet] — [arXiv](https://arxiv.org/abs/2507.12440)
- **Being-H0**: "Vision-Language-Action Pretraining from Large-Scale Human Videos". BeingBeyond (Hao Luo, Zongqing Lu, et al.). arXiv 2507.15597 (July 2025).
  - Method: "physical instruction tuning" with discretized hand-motion tokens, a large curated hand-motion dataset (UniHand), and retargeting to dexterous robot hands.
  - Uncertain: the exact dataset size. A later "Being-H0.7" (latent world-action model) appeared only as a bibliography entry. [K/U] — [arXiv](https://arxiv.org/abs/2507.15597)
- **EgoScale**: "Scaling Dexterous Manipulation with Diverse Egocentric Human Data". Ruijie Zheng, Dantong Niu, Yuqi Xie, ..., Trevor Darrell, Furong Huang, Yuke Zhu, Danfei Xu, Linxi Fan (NVIDIA GEAR and academic collaborators). arXiv 2602.16710 (18 Feb 2026).
  - Data: flow-based VLA pretrained on more than 20,854 hours of action-labeled egocentric human video (about 20x prior efforts), using wrist motion plus retargeted dexterous-hand actions.
  - Recipe: large-scale human pretraining, then lightweight *aligned human-robot mid-training*.
  - Results: +54% average success over no-pretraining on a 22-DoF hand. Log-linear scaling of validation loss with human-data hours, and that loss correlates strongly with real-robot success. Transfers to lower-DoF hands, with one-shot task adaptation. [V] — [arXiv](https://arxiv.org/abs/2602.16710)
- **ACE-Ego-0**: "Unifying Egocentric Human and Robotic Data for VLA Pretraining". Hao Li, Ganlong Zhao, ..., Xiaogang Wang, Hongsheng Li (CUHK MMLab-affiliated authors). arXiv 2606.17200 (15 Jun 2026).
  - Method: a pipeline converts raw human video into robot-format pseudo-action trajectories. Unified camera-space actions, morphology conditioning, time-aligned chunking, and a reliability-aware objective with a human auxiliary loss.
  - Data: 4.53K hours of robot/sim data plus 1.48K hours of pseudo-labeled human data.
  - Results: claims SOTA on RoboCasa GR1 TableTop and **RoboTwin 2.0** (bimanual, AgileX-style), with strong real-world bimanual transfer. No numbers in the abstract. [V] — [arXiv](https://arxiv.org/abs/2606.17200)

**Co-training human and robot data**

- **Physical Intelligence, "Emergence of Human to Robot Transfer in VLAs"**: arXiv 2512.22414 (Dec 2025); blog at pi.website/research/human_to_robot.
  - Method: full π0.5 co-fine-tuned on human egocentric video, treated as just another embodiment with 3D hand positions as actions, with no special transfer mechanism.
  - Results: roughly doubled performance on target generalization tasks covering scene, object and task generalization (e.g., sorting eggs by color, shown only in human data).
  - Key finding: transfer emerges with the scale and diversity of robot pretraining. [V-search] — [PI blog](https://pi.website/research/human_to_robot); [arXiv](https://arxiv.org/pdf/2512.22414)
- **PhysBrain**: arXiv 2512.16793. Human egocentric data used to initialize VLA models; 53.9% on SimplerEnv. Its authors describe robot data as complementary to, not replaceable by, human data. [V-search snippet] — [arXiv](https://arxiv.org/abs/2512.16793v1)
- **Systematic study of co-training modalities for Large Behavior Models**: Fanqi Lin, Kushal Arora, Jean Mercat, ..., Jose Barreiros (authors consistent with Toyota Research Institute; affiliation not shown on the abstract page). arXiv 2602.01067 (Feb 2026).
  - Scale: 4,000 hours of robot and human data, 50M VL samples, 89 policies, 58k sim rollouts and 2,835 real rollouts.
  - Effective: VL data and cross-embodiment robot data, which bring cumulative gains and also restore the VLM backbone that degrades under robot-only training.
  - Not effective: discrete action tokens and chain-of-thought conditioning.
  - Not determined: whether human video helped was not stated in the abstract. [V] — [arXiv](https://arxiv.org/abs/2602.01067)
- **EgoMimic**: "Scaling Imitation Learning via Egocentric Video". Simar Kareer, Dhruv Patel, Ryan Punamiya, ..., Danfei Xu (Georgia Tech). ICRA 2025, arXiv 2410.24221.
  - Method: Project Aria glasses record human ego video with 3D hand tracking. Hand and robot actions share a normalized space and the policy is co-trained jointly.
  - Result: reports that an extra hour of human data is worth more than an extra hour of robot data. Exact % not re-verified. [K] — [arXiv](https://arxiv.org/abs/2410.24221)
- **Other related work [K]**:
  - "Humanoid Policy ~ Human Policy" (HAT/PH2D): arXiv 2503.13441.
  - Phantom (Lepert, Fang, Bohg): training robot policies from human video only via hand-inpainting and robot overlay, arXiv 2503.00779.
  - AoE "Always-on Egocentric Human Video Collection": arXiv 2602.23893, seen in search only, [U].
  - LUCID: arXiv 2606.11628, seen in search only, [U].
  - "World In Your Hands": an open human-centric manipulation ecosystem, arXiv 2512.24310, seen in search only, [U].

### Inferences
- For a *bimanual parallel-gripper* platform like the PiPER, hand pose maps most naturally to a wrist 6-DoF pose plus a scalar gripper open/close (thumb–index distance), as in EgoMimic, UMI and the PI human-to-robot work. Full 22-DoF hand retargeting (EgoScale, Being-H0) is overkill.
- At small-lab scale (tens of hours, not thousands), the strongest evidence-backed approach is:
  - start from a large pretrained VLA (π0.5 or GR00T) that already saw diverse robot and human data;
  - co-fine-tune your own robot teleop data together with a modest amount of matched human video, labeled with hand pose;
  - do not pretrain a latent-action model from scratch.
- The PI finding (transfer needs pretraining scale) implies that small from-scratch policies like ACT will likely gain little from raw human video. Human data helps mostly through big pretrained models.
- Commonly reported co-training ratios: 1:1 real:synthetic (GR00T N1). No universal human:robot ratio emerged from the verified sources.

### Gaps
- No verified source gave an explicit recommended human:robot sampling ratio for VLA co-fine-tuning. The PI paper and EgoMimic likely contain one, but they were not re-fetched.
- Whether human video helped in the TRI-affiliated co-training study (2602.01067) is not stated in its abstract; the full paper is needed.

---

## 3. Data requirements: demonstrations per task and success rates on bimanual / assembly-like tasks

### Takeaway
- **Single-task policies**: 50 demos per task is the de facto baseline (ACT: 80–90% on fine bimanual tasks with 50 demos, about 10 minutes). DP3 can work with 10–40 demos given depth.
- **Pretrained VLAs**: from a few to tens of demos up to hours of data for complex bimanual tasks (π0 fine-tuning tasks; RDT 1–5-shot on new skills after 6k+ episodes of in-domain bimanual fine-tuning).
- **Training cost**: LeRobot's own sizing assumes about 50 episodes of 30 s at 30 fps (about 45k frames). ACT trains in about 30–60 minutes on one RTX 4090; π0.5 takes about 4–8 hours on one A100-40GB.

### Cited Findings
- **ACT**: 6 real bimanual tasks at 80–90% success with about 50 demos (about 10 minutes) each. Velcro threading was notably harder. [K] — [arXiv](https://arxiv.org/abs/2304.13705)
- **Mobile ALOHA**: about 50 demos per task; co-training with static bimanual data gave up to +90% absolute success. [K] — [arXiv](https://arxiv.org/abs/2401.02117)
- **DP3**: 10 demos per simulated task; about 85% real-world success with about 40 demos per task. [K] — [arXiv](https://arxiv.org/abs/2403.03954)
- **RDT-1B**: fine-tuned on more than 6k bimanual episodes on the AgileX dual-arm robot; claims 1–5-shot learning of new skills and zero-shot generalization to unseen objects and scenes. [K] — [arXiv](https://arxiv.org/abs/2410.07864)
- **EgoScale**: one-shot task adaptation "with minimal robot supervision" after large human pretraining plus aligned mid-training. [V] — [arXiv](https://arxiv.org/abs/2602.16710)
- **LeRobot Compute & Hardware Guide [V]**:
  - IL converges in about 5–10 epochs over the dataset.
  - Reference dataset: 50 episodes × 30 s × 30 fps ≈ 45k frames.
  - Peak VRAM (batch size 8, AdamW): ACT about 2–6 GB; Diffusion about 8–14 GB; SmolVLA about 10–16 GB; π0/π0-FAST/π0.5/X-VLA/Wall-X about 24–40 GB (24 GB is "tight at BS 1"); GR00T/EO-1 about 24–40 GB.
  - Wall-clock (5 epochs, about 50 episodes): ACT about 30–60 min on an RTX 4090; Diffusion about 2–4 h on an RTX 4090; SmolVLA about 3–6 h on an L4; π0/π0.5 about 4–8 h on an A100-40GB.
  - On 4×H100, 5k steps: pi05 3h41m (from `lerobot/pi05_base`, bf16, gradient checkpointing); SmolVLA 28 min.
  - Source: [LeRobot HW guide](https://huggingface.co/docs/lerobot/hardware_guide)
- **OpenPI fine-tuning memory** (via the RoboTwin docs): about 46 GB of GPU memory for LoRA and more than 100 GB for full fine-tuning of π0/π0.5 in the JAX openpi codebase. [V-search snippet] — [RoboTwin Pi0 doc](https://robotwin-platform.github.io/doc/usage/Pi0.html); [RoboTwin Pi05 doc](https://robotwin-platform.github.io/doc/usage/Pi05.html)

### Inferences
- **Collection plan for each bimanual assembly-like task:**
  1. Collect 50 demos.
  2. Train ACT as a sanity baseline.
  3. If success is below about 60%, add 50–150 more demos with varied object poses, and try Diffusion Policy or a π0.5 fine-tune on the same data.
- High-precision insertion and assembly tends to need more demos and more camera views (wrist cameras on both arms plus one top view, as in ALOHA) than pick-and-place.
- LeRobot's PyTorch π0.5 fits in about 24–40 GB, so it is lighter than openpi's JAX LoRA figure of about 46 GB. A single RTX 4090 (24 GB) is marginal for π0.5; SmolVLA or ACT is the realistic option on one consumer GPU.

### Gaps
- No verified, apples-to-apples published numbers exist for ACT/DP/π0 on *PiPER-specific* bimanual assembly tasks.
- π0 / π0.5 paper fine-tuning dataset sizes per task (in hours) were not re-verified this session.

---

## 4. Support for the AgileX PiPER (LeRobot integration, datasets, policies)

### Takeaway
LeRobot core has **no** official PiPER driver. Maintainers closed a bimanual-Piper core PR (#1947) on 21 Oct 2026 "in favour of the plugin route". Instead, the official LeRobot Third-Party Robots page lists **three community PiPER plugins** plus a PiPER leader-arm teleoperator plugin, auto-discovered via the `lerobot_robot_*` naming. Several community repos cover bimanual recording and ACT/π0.5 training, and a handful of small PiPER datasets and π0-FAST checkpoints exist on the HF Hub. Separately, the AgileX dual-PiPER "Cobot Magic / AgileX ALOHA" platform is the embodiment behind RDT-1B fine-tuning and RoboTwin.

### Cited Findings
- **LeRobot Third-Party Robots page [V]**. Under "AgileX Piper" it lists:
  - `lerobot_robot_piper` (AgRobotics Research);
  - `lerobot_robot_piper` (WeGo Robotics: multi-arm teleop, safety limits, GUI tools);
  - `lerobot-robot-piper` (FashionStar, over CAN, companion to the PiperMate teleoperator).
  - Teleoperator: `lerobot-teleoperator-pipermate` (FashionStar UART-servo leader driving the PiPER).
  - Discovery: plugins are auto-discovered if the package name is prefixed `lerobot_robot_` or `lerobot_teleoperator_`.
  - Source: [LeRobot third-party robots](https://huggingface.co/docs/lerobot/en/third_party_robots)
- **LeRobot PR #1947 ("feat: bimanual piper implementation")**: closed, not merged, by maintainer pkooij on 21 Oct 2026. The maintainers would "prefer this to live in a community Piper plugin rather than add another hardware implementation to core". [V] — [GitHub PR](https://github.com/huggingface/lerobot/pull/1947)
  - The PR notes that the PiPER's native leader-follower teleop works by putting both arms on the same CAN bus, which bypasses LeRobot's teleop loop. [V-search snippet] — [GitHub PR](https://github.com/huggingface/lerobot/pull/1947)
- **Community repos** (search snippets; the SamithVa page timed out on fetch, [U] on details):
  - SamithVa/piper_lerobot: single-arm and bimanual teleop, recording, ACT/π0.5 training and deployment. Single-arm datasets are reportedly not directly compatible with a 14-dim bimanual policy. [GitHub](https://github.com/SamithVa/piper_lerobot)
  - junho85/lerobot_robot_piper: multi-arm teleop plugin. [GitHub](https://github.com/junho85/lerobot_robot_piper)
  - GrahamZen/lerobot_piper: fork with an ACT workflow. [GitHub](https://github.com/GrahamZen/lerobot_piper)
  - innovator-zero/piper-aio: full IL stack for PiPER and Cobot Magic covering bring-up, teleop collection, replay, LeRobot conversion and inference. [GitHub](https://github.com/innovator-zero/piper-aio)
  - Livioni/agilex_piper_lerobot_project: Cobot Magic + LeRobot. [GitHub](https://github.com/Livioni/agilex_piper_lerobot_project)
- **HF Hub datasets and checkpoints [V-search snippet]**:
  - `LegrandFrederic/Marker_pickup_piper`: robot_type "agilex-piper", 39 episodes, 30 fps. [HF](https://huggingface.co/datasets/LegrandFrederic/Marker_pickup_piper)
  - `Kavin60606/piper-pi0fast-multistage`: π0-FAST fine-tuned on a 6-DoF PiPER in three curriculum stages, Orbax checkpoint loaded through openpi. [HF](https://huggingface.co/Kavin60606/piper-pi0fast-multistage)
  - A π0-FAST LoRA validated in MuJoCo using `agilexrobotics/piper_isaac_sim` assets. [HF](https://huggingface.co/datasets/Kavin60606/piper-finetune-sim-validation-20260331)
- **HF forum reports**: PiPER integration can be fiddly; one user got dataset replay working; a separate thread covers training SmolVLA on a PiPER dataset. [V-search snippet] — [HF forum](https://discuss.huggingface.co/t/help-integrating-a-agilex-piper-robot-arm-to-lerobot/168828)
- **RDT-1B** was fine-tuned on more than 6k episodes collected on the AgileX dual-arm robot. [K] — [arXiv](https://arxiv.org/abs/2410.07864)

### Inferences
- **Recommended route:** install one of the listed plugins (the WeGo Robotics plugin for multi-arm/bimanual, or FashionStar for a CAN-based single arm) instead of a fork, so that `lerobot-record` / `lerobot-train` stay on upstream LeRobot.
- **Native CAN leader-follower teleop:** if you use it, you still need a recording path that logs the *leader* joint readings as the action and the follower state as the observation. Check that the chosen plugin does this.
- **Data compatibility:** keep the action/state dimension fixed at 14 (2 × [6 joints + 1 gripper]) for bimanual work so datasets stay mutually compatible.

### Gaps
- Official AgileX repositories (agilexrobotics/piper_sdk, cobot_magic / mobile_aloha forks, piper_ros) and any official AgileX LeRobot or openpi support were not verified this session.
- No large public bimanual-PiPER dataset on the HF Hub was found in this session's searches. The RDT-1B fine-tuning dataset was released by Tsinghua (prior knowledge, [U]), and RoboTwin offers simulated AgileX-ALOHA data.
- No end-to-end PiPER success-rate reports from community plugins were found.

---

## 5. Practical recommended pipeline for 2026 (small lab, bimanual PiPER, camera-based teaching)

### Takeaway
Record teleop demos in **LeRobotDataset (v3)** via a community PiPER plugin, with three cameras (top/front plus two wrist). Train **ACT** first, about 50 episodes per task, on one consumer GPU. Then fine-tune **π0.5** (`lerobot/pi05_base`) or **SmolVLA** on the same data, and optionally GR00T. Add **human video** only once the robot-data baseline works: use hand/wrist-pose labels in a shared action space and co-fine-tune a large pretrained VLA. The 2025–2026 evidence says human data helps mainly through scaled pretrained VLAs.

### Cited Findings
- **LeRobot workflow** [V]: "Teleoperate → Record → Train → Deploy". All datasets use the LeRobotDataset format (synchronized video plus action/state), streamable from the Hub. ACT is "our recommended first policy". LeLab is a browser GUI for record and train. — [LeRobot docs](https://huggingface.co/docs/lerobot/index)
- **Policy tiers and GPU** [V]:
  - RTX 3090/4090 (24 GB) is comfortable for light BC, Diffusion and SmolVLA, and "tight for VLAs at batch 1".
  - A100-40GB handles any policy.
  - Hugging Face Jobs (`--job.target=a10g-large`, `a100-large`) lets you train without owning GPUs.
  - When shortening training, set `--policy.scheduler_decay_steps≈--steps`.
  - Source: [LeRobot HW guide](https://huggingface.co/docs/lerobot/hardware_guide)
- **openpi workflow** (if training π0/π0.5 in JAX) [V-search snippet]: convert data to LeRobot format, compute norm stats, then choose LoRA (about 46 GB) or full fine-tune (more than 100 GB). — [RoboTwin Pi05 doc](https://robotwin-platform.github.io/doc/usage/Pi05.html)
- **Co-training priorities** [V]: VL data and cross-embodiment robot data are the reliably effective co-training modalities; robot-only fine-tuning degrades the VLM backbone. — [arXiv 2602.01067](https://arxiv.org/abs/2602.01067)
- **Human-video co-fine-tuning** [V-search]: treat human data as another embodiment with 3D hand positions as actions and co-fine-tune π0.5; this roughly doubled performance on target tasks. — [PI blog](https://pi.website/research/human_to_robot)
- **Aligned mid-training** [V]: a small set of *aligned* human-robot data, with the same tasks recorded both ways, bridges the embodiment gap after human pretraining. — [EgoScale](https://arxiv.org/abs/2602.16710)

### Inferences (recommended pipeline; synthesis, not a single-source claim)
1. **Hardware and recording**
   - Two PiPERs, with leader arms or a VR/phone teleop plugin.
   - Cameras: one fixed overhead/front RGB plus one wrist camera per arm (ALOHA layout), at 30 fps and 640×480.
   - Record into LeRobotDataset v3 through a listed PiPER plugin.
   - Action = leader joint positions (14-dim); state = follower joints.
   - Episodes of about 20–60 s, with a language task string per episode for VLAs.
2. **Baseline**
   - About 50 demos per task, varying object placement; train ACT on one 24 GB GPU (about 1 hour).
   - Evaluate with 20 or more trials per task.
3. **Scale up**
   - Extend to 100–200 demos per task and multi-task data.
   - Fine-tune π0.5 (LeRobot `pi05`, A100-class or HF Jobs) or SmolVLA (24 GB) on the multi-task set. Compare against ACT and Diffusion Policy.
   - Consider RDT-1B for embodiment-matched bimanual priors. It was pretrained/fine-tuned on AgileX dual-arm data; check its current repo for LeRobot compatibility.
4. **Human camera data** (the "camera-based teaching" angle)
   - Record egocentric or third-person human demos of the *same* tasks in the same workspace.
   - Extract 3D wrist pose plus a gripper aperture from hand tracking, expressed in the robot camera / base frame.
   - Add the human data as a separate embodiment and co-fine-tune the VLA.
   - Optionally collect a small aligned set (the same episodes done by the human and by the robot).
   - Expect gains mainly in generalization (new objects, scenes, task variants), not in precision.
5. **Alternative, UMI-style capture**
   - A hand-held gripper with a wrist camera and SLAM gives real end-effector action labels from camera-only capture, which is closer to robot data than bare-hand video.
   - It needs IK to the PiPER and a matching wrist-camera mount.

### Gaps
- No head-to-head study found compares ACT vs π0.5 vs SmolVLA specifically on PiPER bimanual assembly.
- The LeRobotDataset v3 specification details were not fetched (only referenced from the docs index).
- Real-world numbers for ACE-Ego-0 and EXE on RoboTwin 2.0 / AgileX-style bimanual tasks were unavailable from the abstracts.
