# Learned human-to-robot retargeting, learned IK, and human-video priors for single-RGB-D bimanual parallel-gripper teleoperation (AgileX PiPER ×2)

Research date: 2026-11-28. Reading-depth tags: **[read in full]** = full arXiv HTML/PDF text read (sometimes with an unread appendix tail, noted); **[partial]** = only some sections read; **[abstract only]** = arXiv abstract page only; **[search snippet only]** = only seen in search results, not opened. "Not found" means not found after the queries listed under Gaps; it does not mean the work does not exist.

Context assumed (from the brief): one RGB-D camera; WiLoR hand + depth for palm position, MediaPipe Pose for the arm; clutched relative palm displacement → TCP displacement; hand roll → J6 (with rate mode and automatic regrasp); hand pitch → tool pitch clamped to [0°, 90°]; five-finger openness → gripper; DLS IK; "yield" law when the gripper is closed. Observed problems: the right tool orientation depends on task phase; J5 ±70° makes some orientations unreachable at some heights; thread start needs ~1 mm alignment. Hard constraints: single camera, general mechanisms, no mode switches.

---

## Q1. Learned retargeting networks: what exists, how it is supervised, how limits are enforced, and what it gains over optimization

### Takeaway
Almost every "learned retargeter" that uses no paired data is an **amortization of a hand-designed geometric energy** (Robotic Telekinesis, GeoRT, AnyDexRT, ImitationNet). Human video supplies only the **input distribution**. It adds no task knowledge. The measured gains are speed (24 Hz to 1–1.5 kHz) and C-space coverage, mostly for dexterous hands, not 6-DoF arms. Joint limits are handled by a tanh-rescaled output, sampling inside the limits, or a downstream controller, never by a learned guarantee. Object- and contact-aware ("functional") retargeting is the area where learning helps clearly (ManipTrans: kinematic-only 4.6% vs 58.1% success). It is offline, runs in simulation, and needs object pose and mesh. I found no learned retargeter for a 6-DoF arm with a parallel gripper that learns task-dependent tool orientation for live teleoperation.

### Cited Findings

**Robotic Telekinesis (Sivakumar, Shaw, Pathak; RSS 2022) — [read in full]** — [arXiv 2202.10448](https://arxiv.org/html/2202.10448)
- Input is 55-D MANO (10 shape + 45 pose); global orientation is not used. Output is 16 Allegro joints. A final tanh is rescaled to each joint range, which enforces joint limits by construction. MLP forward pass about 3 ms. The paper is internally inconsistent: Sec. III-A2 says "two hidden layers", App. C-F says 256-256-128.
- Loss: keyvector energy E = Σ_{i=1..10} ‖v_i^h − c_i·v_i^a‖² over 4 fingertip→palm, 3 inter-finger and 3 finger→thumb vectors (c = 0.8 for finger–thumb and finger–finger, 0.5 for finger–palm). Trained as argmin_f E_x[E(x, f(x))], plus a frozen learned self-collision classifier term (weight swept 0–1; final value not stated). **No paired data**: "human data alone".
- Data: Sec. III-A2 cites about 20M frames (Epic Kitchens, 100 Days of Hands, FrankMocap); App. C-F says 30k FreiHand + 30k 100DOH samples. Not reconciled in the paper.
- Arm: SMPL-X wrist relative to torso, mapped to the robot wrist relative to a virtual torso 25 cm above the base. Outlier clipping, EMA α = 0.25, Selectively-Damped-LS IK for xArm6. Single uncalibrated RGB.
- Rates: hand retargeter 24 Hz to the robot vs 10 Hz for the online-gradient baseline. On 500 DexYCB sequences with a 40 ms budget, RMSE is 0.17 rad vs DexPilot-Mono* 0.25 rad. Success over 10 trials with one operator, e.g. box rotation 0.6 vs 0.3, two-cup stacking 0.3 vs 0.1, cup stack 0.6 vs 0.7 (baseline better).
- Limitations: depth ambiguity with a single camera; thumb-flexion errors; scaling constants below 1 force operators to over-squeeze.

**GeoRT (Yin et al., Meta FAIR / UC Berkeley, 2025) — [read in full; Table III column mapping garbled in HTML]** — [arXiv 2503.07541](https://arxiv.org/html/2503.07541v1)
- One MLP per finger. Input is the fingertip in the human wrist frame; output is joint positions in [−1, 1] via tanh.
- L = L_dir + λ1·L_cover + λ2·L_flat + λ3·L_pinch + λ4·L_col:
  - L_dir: cosine between human fingertip motion d and the robot FK motion.
  - L_cover: Chamfer distance between robot keypoint C-space samples and FK∘f(human samples). This is a distribution-level term that needs no pairs.
  - L_flat: finite-difference second derivative.
  - L_pinch: applies when human fingertips are closer than about 1 cm.
  - L_col: −log(1 − C(f(x))).
  - Weights: λ1 ∈ [10, 100], λ2 = 1, λ3 ∈ [10³, 10⁶], λ4 ∈ [10⁻⁴, 10⁻²].
- Data: under 5 minutes of one-time operator motion (mocap/glove) plus robot random sampling in simulation. "Fully unsupervised". Trains in 3–5 min on an RTX 3060. 1000 Hz vs "60–100 Hz" for DexPilot/AnyTeleop.
- Simulated Allegro: motion preservation 0.94 vs 0.73 and C-space coverage 90% vs 38% against the Eq. 1 optimization baseline.
- No wrist or arm: the arm is driven by a Vive tracker.

**AnyDexRT (Wang, Feng, Fang, Xia, Yang, Wen, Lu; SJTU/Noematrix; v2 5 Nov 2026) — [read in full]** — [arXiv 2607.08341](https://arxiv.org/html/2607.08341)
- Per-finger MLP 3→128→128→3 maps human fingertip to robot fingertip. Losses: one-way partial Chamfer + pairwise-distance preservation + local motion preservation + **few-shot anchor alignment** (the operator imitates reference gestures, which yields paired anchors). Joints come from nearest-neighbour search over sampled configurations seeded with the previous q.
- About 293 Hz vs GeoRT 281.7 Hz vs optimization 93.4 Hz.
- Simulation over 7 hands (×10⁻²): GMC 89.7 vs GeoRT 78.3 vs optimization 62.0. LMC 93.3 per the table; the text says 90.2.
- Ablation on Wuji LMC: **Chamfer alone 4.1** → +distance 83.8 → +motion 89.1 → +alignment 94.1.
- Real Wuji, 8 operators: Pick-10 in 105.8 s vs 150.4 s (optimization) vs 220.4 s (GeoRT); pinch success 62.0% vs 39.6% vs 29.2%.
- The authors list online adaptation from operator feedback as future work.

**AnyTeleop (Qin et al., RSS 2023) — [read in full]**, the optimization contrast — [arXiv 2307.04577](https://arxiv.org/html/2307.04577)
- min_q Σ‖α·v_t^i − f_i(q_t)‖² + β‖q_t − q_{t−1}‖² with hard joint limits.
- RGB-D wrist pose: keypoints are lifted with depth, then PnP. The arm goes through CuRobo (EE poses at 25 Hz → joint trajectories at 120 Hz).
- Timing: hand pose (RGB-D) 27±5 ms, retargeting 9±7 ms, motion generation 8±3 ms.
- Simulated piano study: single RGB 109 s / 28.1% error; single RGB-D 87 s / 21.8%; two RGB-D 74 s / 12.5%.
- Retargeting is learning-free. Limitations: tracking loss on fast motion; self-occlusion when the hand is perpendicular to the camera.

**DexPilot (Handa et al., ICRA 2020) — [read in full via ar5iv]** — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Learned components are **perception only**: GloveNet, a PointNet++ keypoint/segmentation network trained on about 100K DART-labelled point clouds, and JointNet.
- Retargeting is SLSQP on ½Σ s(d_i)‖r_i(q_a) − f(d_i)·r̂_i(q_h)‖² + γ‖q_a‖², with pinch switching weights 200/400, η1 = 1e-4 m, η2 = 3e-2 m, β = 1.6, γ = 2.5e-3. Hand at 30 Hz, about 1 s end-to-end latency, four D415 cameras.
- App. E, verbatim: "We also tried retargeting with neural networks but found the results to be unsatisfactory", because "it did not provide the accuracy commensurate with the online optimisation with sequential least squares."

**ImitationNet (Yan, Valls Mascaro, Lee; Humanoids 2023) — [read in full]** — [arXiv 2309.05310](https://arxiv.org/html/2309.05310v3)
- Unpaired learned **arm** retargeting. About 15M robot poses sampled uniformly in joint space and about 20M HumanML3D poses.
- Cross-domain similarity S = Σ_limbs(1 − ⟨q_h, q_r⟩²) selects triplets. L = 10·L_triplet (margin 0.05) + 5·L_rec + L_ltc, with an 8-D latent.
- Joint limits and self-collision are left to an external Stack-of-Tasks controller. 1.5 kHz vs 0.4 kHz for the baseline. MSE 0.21 vs S3LE 0.44 (S3LE trained on 200k generated pairs); 0.57 without the triplet loss. TIAGo++ arms, 11 annotated test motions.
- Follow-up: Yan & Lee, Jan 2026 — [arXiv 2601.15419](https://arxiv.org/html/2601.15419v1) [read in full]. Multi-robot latent. EE position NDS 0.0401 vs 0.1325 on TIAGo++, but rotation similarity is worse (3.83° vs 0.72°). RGB-camera teleoperation is shown qualitatively only.

**Humanoid "neural retargeting" (contrast)**
- **H2O** — [arXiv 2403.04436](https://arxiv.org/html/2403.04436) [read in full]. Retargeting is optimization (SMPL shape fit + Adam on 12 joint positions), giving about 10k of 13k AMASS sequences. "Sim-to-data" uses a privileged RL imitator to drop infeasible sequences (about 8.5k of 10k kept). The learned part is the RL tracker. Single RGB webcam + HybrIK at 30 Hz. Success: full 72.5%, without sim-to-data 67.9%, privileged 85.5%.
- **TWIST** — [arXiv 2505.02833](https://arxiv.org/html/2505.02833) [read in full]. Offline PHC-like optimization retargeting for datasets, a fast IK (Mink) online retargeter for teleoperation. In-house mocap is retargeted with the *online* retargeter for training because online retargeting "less stable" → distribution shift. Teleoperation delay about 0.9 s.
- **Neural Motion Retargeting (NMR; Zhao et al., Nanjing U./Huawei)** — [arXiv 2603.22201](https://arxiv.org/html/2603.22201) [read in full]. Non-causal Transformer. L1 regression on GMR targets, then about 30k RL-refined physics pairs; this is paired synthetic supervision, i.e. amortization. Joint-limit frames 16.80% vs GMR 43.21% vs PHUMA 21.32%; self-collision 0.87% vs 1.91%. No runtime reported; no teleoperation.
- **GMR "Retargeting Matters"** — [arXiv 2510.02252](https://arxiv.org/html/2510.02252v1) [search snippet only]: retargeting artifacts (penetration, self-intersection, joint jumps) make policy learning harder.
- **OmniH2O, HumanPlus, ExBody**: not opened in this pass (see Gaps).

**Functional / object-aware retargeting**
- **ManipTrans (CVPR 2025)** — [arXiv 2503.21860](https://arxiv.org/html/2503.21860) [read in full; last ~15k chars unread].
  - Stage 1: PPO generalist imitator on hand-only mocap. Stage 2: residual a = a_imitator + Δ, clipped to joint limits, warm-started near zero.
  - Reward = imitation + object-following (needs a 6-DoF reference object pose and mesh) + contact.
  - Success single / bimanual on OakInk-V2: 58.1 / 39.5 vs Retarget+Residual 47.8 / 13.9 vs RL-only 34.3 / 12.1 vs **Retarget-only 4.6 / 0.0**.
  - Offline, Isaac Gym, not teleoperation.
- **DexMachina (Mandi et al., ICML 2026)** — [arXiv 2505.24853](https://arxiv.org/abs/2505.24853v1) [search snippet only]. RL with a decaying virtual-object-controller curriculum plus kinematic-retargeting and contact auxiliary rewards. Kinematic retargeting alone "not feasible for completing the task".
- **ObjRetarget (Lai, Gao, Liang, Hu, Ju; Jul 2026)** — [arXiv 2607.03828](https://arxiv.org/abs/2607.03828) [abstract only]. Optimization-based. Arm initialized from human-video trajectories, refined with anthropomorphic constraints and redundancy-aware optimization. Hand contacts modelled as polytope clusters with geometric invariants. No learned retargeter per the abstract.
- **HOI-Retarget (Shin, López Escoriza, He, Heyrman, Hutter; Sep 2026)** — [arXiv 2609.34674](https://arxiv.org/abs/2609.34674) [abstract only]. Windowed trajectory optimization: labelled contacts are object-frame targets, balanced against tracking, foot support, smoothness and **kinematic limits**. Contacts can come from monocular video. Humanoid; optimization, not learned.
- **DexOAK (Spinola, Katzschmann, Schmid; Oct 2026)** — [arXiv 2610.26762](https://arxiv.org/abs/2610.26762) [abstract only].
  - Per-frame hand–object-graph optimization produces seed references.
  - A feed-forward net conditioned on human keypoints and an object point cloud learns from them, then is fine-tuned with contact, non-penetration and self-collision losses.
  - Inspire hand success on OakInk-v2 39.5% → 48.4%; ARCTIC ADD-AUC 62.7% → 77.9%; 46/56 hardware open-loop replays.
- **Generative Neural Retargeting (Gao et al.; Oct 2026)** — [arXiv 2610.12440](https://arxiv.org/abs/2610.12440) [abstract only]. Flow matching over dynamically feasible trajectories conditioned on human motion. Uses 8.5% of MPC's samples; success 56.20% vs MPC 27.20%. Offline.

**Hand → parallel gripper (two fingers)**
- **CosmoH2G (Zhao, Xu, Jin, Hao, Cui, Han; CUHK-SZ; 7 Sep 2026; listed for TOG)** — [arXiv 2609.07498](https://arxiv.org/html/2609.07498) [read in full; final ~11k chars unread].
  - Data is **paired**: a fixed-viewpoint RGB-D human demonstration, then a handheld UMI gripper imitates the same task. Pairs with trajectory similarity > 0.9 are kept. 6,189 episodes, 1,254 objects.
  - Pipeline: WiLoR hand meshes, SAM2, FoundationPose++, ReconViaGen.
  - Model: Point Transformer encoders over object points + contact map and hand points, feeding a diffusion Transformer. Stage I predicts start/end gripper pose; Stage II predicts the orientation sequence. Position comes from the hand trajectory plus grasp/smoothness/**IK-feasibility optimization**.
  - Grasp-orientation alignment error 7.53° vs Track2Act 10.67° vs MimicFunc 19.37° (sim). Success sim 83.87% vs 77.42%; real 70.43% vs 60.22%.
  - Rule-based thumb–index mappings (Phantom-style) "consistently failed" on rotation/flip tasks; shown qualitatively only.
  - Open-loop, non-causal, 500 DDPM steps.
- **Phantom (Lepert, Fang, Bohg, 2025)** — [arXiv 2503.00779](https://arxiv.org/html/2503.00779) [read in full].
  - Rule: position = thumb-tip/index-tip midpoint. Orientation from a plane through the thumb and index keypoints plus the principal axis of the thumb keypoints. Width = thumb–index distance, with the bottom 20th percentile set to closed.
  - HaMeR + SAM2 depth ICP on third-person RGB-D. Pinch grasps and quasi-static tasks only.
- **HumanEgo** — [arXiv 2605.24934](https://arxiv.org/html/2605.24934) [read in full; appendix tail unread]. Gripper frame is built from the **MCP joints**: x = thumb MCP→index MCP; y = wrist→MCP-midpoint, orthogonalized; z = x × y. Reason given: raw wrist orientation "doesn't align with the thumb–index action axis", and fingertip frames degenerate at pinch.
- **Large Video Planner** — [arXiv 2512.15840](https://arxiv.org/pdf/2512.15840) [search snippet only]: retargeting a five-finger hand to a two-finger gripper is "inherently under-constrained, particularly for grasping motions".
- A 2025 diffusion-policy paper uses WiLoR + RGB-D for gripper teleoperation following AnyTeleop, with thumb–index distance for the gripper — [arXiv 2502.08452](https://arxiv.org/pdf/2502.08452) [search snippet only].

### Inferences
- For a 6-DoF arm, the analogue of GeoRT/Telekinesis (a network trained to minimize a hand-designed retargeting energy over human hand poses) gains at most speed. The PiPER's DLS IK is already real-time; AnyTeleop's whole retargeting step is about 9 ms. DexPilot reports learned retargeting was *less* accurate than online SLSQP. Learning a pure geometric map is not where the value lies.
- Learning helps where the objective is **distributional or functional** rather than per-frame geometric:
  - GeoRT/AnyDexRT C-space coverage.
  - ManipTrans/DexMachina object-following.
  - CosmoH2G object-conditioned gripper orientation.
- The PiPER's phase-dependent tool orientation is exactly this kind of object-conditioned, multimodal quantity. CosmoH2G shows it is learnable (7.53° error), but its authors needed paired UMI data and ran offline.
- Joint-limit "enforcement" in learned retargeters is weak everywhere: tanh scaling, sampling inside limits, or a downstream controller. For J5 ±70°, feasibility should stay in an explicit optimizer (see Q5), not in network weights.

### Gaps
- OmniH2O, HumanPlus, ExBody: not opened in this pass. I believe they follow H2O's pattern (optimization retargeting + learned tracker), but this was not verified here.
- GeoRT's real-world Table III could not be mapped to methods from the HTML. PDF not checked.
- No learned retargeter for a 6-DoF arm with a parallel gripper that outputs task-dependent orientation in real time was found. Queries: "learned hand-to-gripper retargeting network parallel gripper teleoperation 2025 arXiv"; GeoRT forward citations (57 titles, none targeting arms/grippers by title).
- Titles in GeoRT's forward-citation list were not opened: HandSSR, MoReL (modular residual RL retargeting), TransRetarget, CARD, Smooth Operator (2607.07491), YOCO (2610.11657).
- "Residual retargeting learned by RL" for teleoperation was found only as offline/simulation (ManipTrans, MoReL by title) and as a teleoperation copilot (Real-to-Sim-to-Real SA, Q3).

---

## Q2. Learned IK / IK-free control: is replacing DLS IK by a network useful for a 6-DoF arm with joint limits?

### Takeaway
No. The evidence is consistent that learned IK is millimetre-to-centimetre accurate, not sub-millimetre, and is worst on 6-DoF arms. Its only proven value is **multimodal seeding** of a numerical solver. Task-space policies emit kinematically infeasible poses, and low-redundancy 6-DoF arms (ViperX, like the PiPER) push practitioners to joint space or to explicit feasibility handling. The valuable learned quantity is **which TCP orientation to request** (an under-determined, phase-dependent target), not how to invert the kinematics.

### Cited Findings
- **IKFlow (Ames, Morgan, Konidaris; arXiv 2111.08933; revised after RA-L submission)** — [arXiv abs](https://arxiv.org/abs/2111.08933) [abstract only; PDF text not extracted]. 2,000 solutions in under 10 ms, "within 10 millimeters and 2 degrees of an exact solution"; samples can be refined numerically.
- **IKSel (Yuan, Wan, Harada; Mar 2025)** — [arXiv 2503.22234](https://arxiv.org/html/2503.22234) [read in full]
  - "In most cases, learning-based IK solvers cannot achieve comparable precision with numerical-based methods". Learning-based errors are at the millimetre level vs about 10⁻³ mm for numerical methods.
  - Direct IKFlow on 6-DoF arms: Cobotta C0 7.58 mm / 4.65°; Cobotta Pro C1 50.67 mm / 31.48°; UR3 90.89 mm / 101.91°. IKDP C0 8.77 mm / 3.63°; MDN C0 17.77 mm / 7.79°.
  - As a seed for numerical IK, best-of-32 IKFlow reaches 96.72% success on C0 (14.06 ms) and 88.46% on UR3.
- **DexPilot**: a neural retargeter was less accurate than online SLSQP — [ar5iv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135) [read in full].
- **KADP (Lv, Yu, Jia, Zhang, Li; Dec 2025)** — [arXiv 2512.17568](https://arxiv.org/html/2512.17568) [read in full]
  - RLBench 8-task average: DP3-EE 40.2%, DP3-Joint 42.8%, DP3-ERJ 44.7%, KADP (arm-body 3D nodes + whole-body IK) 64.3%.
  - Most DP3-EE failures on close-microwave "stem from the generated kinematically infeasible end-effector poses".
  - Real push-button-with-elbow: EE 0/10 vs Joint 10/10. Pick cube (13 demos): EE 19/25 vs Joint 10/25.
- **EgoMimic (Kareer et al., 2024)** — [arXiv 2410.24221](https://arxiv.org/html/2410.24221) [partial, targeted sections]. Chose joint-space control because "the 6 DoF ViperX arms offer low solution redundancy", and differential IK met "singularities or non-smooth solutions".
- **Implicit Kinematic Policies (Ganapathi et al., 2022)** — [arXiv 2203.01983](https://arxiv.org/pdf/2203.01983) [search snippet only]. The better action space depends on the task: bimanual sweeping degrades in joint space; flipping degrades in Cartesian space.
- **RangedIK** (Q5) treats the non-redundant UR5 by exploiting task tolerances rather than null-space, which "requires the robot to have sufficient kinematic redundancy" — [arXiv 2302.13935](https://arxiv.org/pdf/2302.13935) [read in full].

### Inferences
- With a 6-DoF PiPER and ~1 mm insertion tolerance, a learned IK would be strictly worse than DLS/analytic IK unless followed by numerical refinement. IKSel's 6-DoF numbers are 7.6–91 mm without refinement.
- Learned IK is also not novel (IKFlow 2021, many since). It cannot be "fitted from human video" in any meaningful sense, because human video contains no robot joint information.
- The PiPER's real problem is that some *requested* orientations are infeasible (J5 ±70°). A 6-DoF arm has no null-space to absorb them. The only remedies are:
  - (i) relax unconstrained task DoFs (RangedIK-style);
  - (ii) choose a feasible orientation upstream (a learned prior + feasibility filter);
  - (iii) reposition (not possible on a fixed base).
- The learned part should therefore sit **upstream of IK** (target selection) or **beside it** (choosing tolerances and weights), not replace it.
- A learned **IK-branch seed** (IKFlow-style multimodal sampling) could still help pick, among analytic PiPER solutions, the one with the most J5 margin or continuity. This is a narrow engineering use, not a research contribution.

### Gaps
- No study was found that directly compares learned vs DLS IK in a *teleoperation* loop on a 6-DoF arm with joint limits. Queries: "learned inverse kinematics neural network accuracy vs numerical IK 2024 2025 joint limits benchmark".
- IKNet and other neural IK papers were not opened.
- IKFlow's own tables were not read (PDF text extraction succeeded locally but was not inspected); IKSel's re-evaluation numbers are used instead.

---

## Q3. Priors from human-only video, and whether such priors have been used inside a teleoperation loop to resolve or correct orientation

### Takeaway
Human-video priors are mature for **where** to interact and **how objects move**: contact points, post-contact trajectories, 3D flow, object-relative hand poses. They rarely predict **gripper orientation** directly. VRB samples it from a discrete set; General Flow uses an SVD rigid fit; Robo-ABC uses AnyGrasp. Their precision ceiling is about 1 cm and about 10°. Inside teleoperation loops, orientation assistance exists in four forms:
- HITL-D: a diffusion policy predicts absolute EE orientation, trained on **one robot demonstration**.
- TASC: AnyGrasp + VLM axis constraints, no training.
- RT-V3: a cVAE prior trained on **planner trajectories**, with Bayesian per-DoF fusion.
- Bowman et al.: single Kinect + MediaPipe, KL-weighted per-feature arbitration.

None of them trains the orientation prior from human-only hand–object video. That combination was not found and is the most defensible novelty in the researcher's idea.

### Cited Findings

**Human-video priors and how they get orientation**
- **VRB (Bahl et al., CVPR 2023)** — [ar5iv 2304.08488](https://ar5iv.labs.arxiv.org/html/2304.08488) [read in full]
  - Predicts a 2D contact heatmap (GMM) and 5 post-contact 2D waypoints. Trained on about 54K EPIC-Kitchens tuples with labels from the 100DOH hand–object detector + homography, on pre-contact frames (no hand visible).
  - **No orientation**: at deployment the Franka samples J5/J6 from {0, 30, 45}° and the Stretch samples roll from {0, 45, 90}°.
  - Average 57% vs Hotspots 25%.
- **Robo-ABC (ECCV 2024)** — [arXiv 2401.07487](https://arxiv.org/pdf/2401.07487v1.pdf) [search snippet only]. A memory of contact points from human videos, transferred by semantic correspondence. The grasp pose comes from AnyGrasp. Aff-Grasp reports Robo-ABC proposals failing in about 29% of its trials — [arXiv 2408.10123](https://arxiv.org/pdf/2408.10123) [search snippet only].
- **General Flow (Yuan et al.)** — [arXiv 2401.11439](https://arxiv.org/html/2401.11439) [read in full; tail unread]
  - RGB-D point cloud + CLIP language → 3D flow of query points within 10 cm of the gripper. Trained on HOI4D (44.4 h) + cloth videos.
  - Flow is converted to SE(3) with a weighted-SVD rigid fit; Deoxys OSC at about 20 Hz.
  - Zero-shot 146/180 = 81%. ScaleFlow 22.1 ms; FastSAM 347.6 ms. Manual initial arm placement and grasping.
- **Phantom** — [arXiv 2503.00779](https://arxiv.org/html/2503.00779) [read in full]. Rule-based gripper pose (see Q1). Examples: book 0.92, stack cups 0.72, rotate box 0.72. Kinova sweep with 50 demos: robot 0.52 vs human 0.44 (p = 0.778). HaMeR absolute-pose errors are inherited but not quantified.
- **EgoZero** — [arXiv 2505.20290](https://arxiv.org/html/2505.20290) [read in full]. Action = thumb and index 3D points + closure bit. 100 demos/task (about 20 min); 74/105 ≈ 70% with zero robot data. Hand-pose labels have about 1–2 cm error, which "blocks high-precision tasks".
- **HumanEgo (v3 Sep 2026)** — [arXiv 2605.24934](https://arxiv.org/html/2605.24934) [read in full]
  - Representation: per-entity tokens containing **hand poses in each object's local frame**.
  - 92.5% average on 4 tasks with 30 min of human video; 75% with 15 min; ACT on 30 min of teleoperation 51.2%.
  - "plateaus at ∼1 cm precision"; monocular hand-tracking substitutes "drop real-world success sharply". No orientation-error analysis.
- **Motion Tracks MT-π (Ren et al., 2025)** — [arXiv 2501.06994](https://arxiv.org/html/2501.06994) [read in full]. 5-keypoint 2D tracks shared by hand and gripper; 6-DoF from two-camera triangulation + rigid fit. About 10 min of human video + 25 robot demos per task.
- **ScrewMimic (Bahety et al., RSS 2024)** — [arXiv 2405.03666](https://arxiv.org/html/2405.03666) [read in full]
  - Screw axis from single-RGB-D human bimanual video. Natural-variation axis error 0.91–1.45 cm and 6.0–12.3°; open bottle 1.42 cm and 11.2°.
  - The paper says executing the predicted axis directly would "probably fail" and needs robot self-improvement (CEM, ≤25 episodes) to reach 16/18.
- **CosmoH2G** — paired hand→UMI data, 7.53° orientation alignment error, offline (see Q1) — [arXiv 2609.07498](https://arxiv.org/html/2609.07498) [read in full].
- **Track2Act** [not opened; numbers only as a CosmoH2G baseline: 10.67° orientation error, 77.42% sim SR].

**Priors / assistants inside a teleoperation loop**
- **HITL-D (Zilka, Khlynovskiy, Wang, Jagersand; ICRA 2026)** — [arXiv 2605.21460](https://arxiv.org/html/2605.21460) [read in full]
  - The diffusion policy outputs **only absolute EE orientation** (3D), horizon 1. It is conditioned on a hand-cropped colored point cloud (2048 FPS points → 128-D) + EE xyz. The user controls xyz with a joystick; orientation is P-controlled toward the prediction (gain 0.05, velocity cap).
  - Trained from **one expert robot demonstration per task**. Kinova Gen3 Lite; 12 participants.
  - Overall (HITL-D / Point-and-Go / Cartesian): time 62.9 / 108.2 / 98.0 s; NASA-TLX 30.0 / 51.1 / 46.1; success 99.1 / 88.0 / 93.5%. Screwdriver-in-cup: 36.5 / 88.1 / 72.9 s.
  - Failure modes: a light-grip user strategy let the tool rotate; shallow-angle grasps fell outside the policy's orientation range and needed resets.
- **TASC (Fu, Song, Hu, Detry; IROS 2026)** — [arXiv 2509.10416](https://arxiv.org/html/2509.10416) [read in full]
  - Goal inference: recursive Bayesian over goals with a MaxEnt-IOC likelihood from translational commands, pruned by a GroundedSAM + Qwen-VL interaction graph.
  - Grasp phase: AnyGrasp candidate needing the least rotation; rotation interpolated toward it. Interaction phase: VLM axis (anti-)alignment constraints, R* = argmin_R Σ‖R·a_i − s_i·b_i‖².
  - Arbitration: user translation passes through; rotation = user + assist (additive). Phase change happens "after a successful grasp", detection unspecified.
  - No training. Real results: Insert-Tube success 0.9 vs teleop 0.6; Open-Drawer 1.0 / 41.5 s vs teleop 0.8 / 71.3 s.
  - Limitations: VLM latency and instability.
- **Robot Trajectron V3 (Song, Li, Fu, Ulloa Rios, Detry; Jul 2026)** — [arXiv 2607.09315](https://arxiv.org/html/2607.09315) [read in full; tail unread]
  - Transformer cVAE over 6-D EE twists with a categorical maneuver class (Gaussian mixture). Rotation is conditioned on the sampled translation. Inputs: point cloud + grasp candidates + past motion.
  - Trained on **568,277 CuRobo planner trajectories** in simulation, not on humans.
  - The user command is a Gaussian observation, fused with the prior by a **Kalman-style posterior separately for translation and rotation**. Assistance near the object surface is disabled.
  - 20 Hz. Real study, 21 novices: success 86.90% vs Direct 78.57% vs Hindsight Optimization 74.70%.
  - Failure: the prior "dragging the robot toward a top-down grasp the user did not want".
- **Bowman, Zhang, Zhang (Colorado School of Mines), "Intent-based Task-aware Shared Control Framework for Intuitive Hands Free Telemanipulation"** — [arXiv 2003.03677](https://arxiv.org/pdf/2003.03677) [read in full via PDF text; venue not stated]
  - **Single Kinect RGB-D + MediaPipe hand** → palm pose + finger openness.
  - Objective: min ½Σ_k(P_k^R − P_k^H)² + γ·Σ_i λ_i(R_i − H_i)². The per-feature weights λ_i and global γ come from the **KL divergence between human and robot grasp-feature distributions**: features similar across embodiments are mimicked; dissimilar ones are delegated to intent.
  - 5 operators, 360 trials: Laplace success 0.761 (arbitration) vs 0.630 (intent only) vs 0.588 (mimic); p = 0.002 vs mimic.
- **"To the Noise and Back" (Yoneda, Sun, Yang, Stadie, Walter; RSS 2023)** — [arXiv 2302.12244](https://arxiv.org/html/2302.12244) [read in full except last ~4.5k chars]
  - Partially noise the user's action to k_sw = γK (K = 50), then denoise with a state-conditioned diffusion model trained **only on expert demonstrations** (no user data, no reward, goal removed).
  - γ chosen by sweep (0.4 Lunar, 0.2 block pushing).
  - Results: humans on Lunar Lander 1.76% → 32.35%; UR5 (14 participants) 0.89 → 1.00 success, 209.23 → 143.66 steps.
  - Limitation: no handling of state-distribution mismatch.
- **DiSCo (Wang, Yan, McMahan, …, Kao; HRI 2026)** — [arXiv 2603.22787](https://arxiv.org/html/2603.22787) [read in full]
  - Sequence-level diffusion (P = 16) with RePaint-style inpainting of past user actions (ρ), partial noising (γ) and blending with live input (β = 0.3). Trained on 200 / 120 SpaceMouse robot demos.
  - Inference delay 356 ms.
  - Real Block Choice success 0.80 vs no copilot 0.45 vs **per-step Yoneda copilot 0.09**; Drawers 0.42 vs 0.28 vs 0.00.
- **FlashBack / Consistency Shared Autonomy (Sun, Ji, Tan, Walter)** — [arXiv 2505.16892](https://arxiv.org/html/2505.16892) [read in full]. One-NFE consistency copilot, about 1.0–1.2 ms vs DDPM 2.7–5.3 ms. Real peg insertion (10 participants) 66.7% → 83.3%, 28.4 → 24.1 s. 180 robot teleoperation demos.
- **Human-Agent Joint Learning** — [arXiv 2407.00299](https://arxiv.org/html/2407.00299v2) [read in full]
  - Diffusion assistant using the same partial-noising scheme (γ = 0.4). **RGB-D vision hand tracking** interface. Trained iteratively on robot teleoperation data.
  - Pick-and-place success 51.53% → 86.96%; throughput 176 → 320 samples/h.
  - Agents trained on unskilled operators' data fail (0.02 vs 0.45).
- **Latent actions (Losey, Jeon, …, Bohg, Sadigh; Autonomous Robots 2022)** — [arXiv 2107.02907](https://ar5iv.labs.arxiv.org/html/2107.02907) [partial, first ~100k of 170k chars]
  - State-conditioned decoder φ(z, s) trained on ≤ about 20 min of robot kinesthetic demonstrations per task. Shared autonomy a = (1 − α)·φ(z, c) + α·Σ_g b(g)(g − s).
  - Controllability is only guaranteed between demonstrated states.
- **Real-to-Sim-to-Real Shared Autonomy (Sha, Wang, Huang, Loquercio, Li; Mar 2026)** — [arXiv 2603.17016](https://arxiv.org/abs/2603.17016) [abstract only]. A residual copilot is trained by model-free RL in simulation against a kNN operator surrogate fitted from under 5 min of real teleoperation. Tasks: nut threading, gear meshing, peg insertion. 16-participant study; no numbers in the abstract.
- **Stiffness Copilot (Wang, Xu, …, Chan; Meta Reality Labs Research)** — [arXiv 2603.14068](https://arxiv.org/html/2603.14068) [read in full]
  - Wrist RGB → 3×3 SPD translational stiffness (300–3000 N/m) at 90 Hz. Trained on 16 simulated teleoperation demos/task with privileged-force labels; zero-shot to real.
  - Peg-in-hole with 0.3 mm clearance: peak force 33 N vs 49 / 81 N for constant stiffness; success 0.81 vs 0.67 / 0.70 (not significant). NASA-TLX 39 vs 49 / 52.
- Search for "copilot pretrained on human videos assists teleoperation": **not found**. Closest were Real-to-Sim-to-Real SA and SAPS (pretrained VLA blending, [arXiv 2606.15568](https://arxiv.org/pdf/2606.15568), search snippet only).

### Inferences
- **What is already done**:
  - Learned orientation assistance during teleoperation, conditioned on scene + EE position (HITL-D, RT-V3).
  - Zero-shot orientation assistance from grasp planners and VLMs (TASC).
  - Per-feature human/robot confidence arbitration with a single RGB-D + MediaPipe pipeline (Bowman et al.).
  - Diffusion projection of user commands onto a demonstration manifold (Yoneda, DiSCo, FlashBack).
- **What was not found**:
  - Any of the above with the prior trained **from human-only bare-hand video** of the task (here, furniture assembly) and fed by **bare-hand RGB-D teleoperation**.
  - Human video is used to *train autonomous policies* (HumanEgo, EgoZero, Phantom, MT-π), never as a teleoperation copilot.
- **Data reality**: human video gives reliable **object-relative coarse structure**: which side to approach, grasp axis relative to the leg, screw axis direction. Accuracy is about 6–12° and about 1 cm (ScrewMimic, EgoZero, HumanEgo). This is good enough to choose the *orientation mode* (lying-leg grasp vs vertical screwing) and the axis to align. It is an order of magnitude too coarse for 1 mm thread start, which must come from robot-side compliance or sensing (Stiffness Copilot evidence) or from geometric constraint snapping.
- Two cautions carry over:
  - Per-step diffusion projection can be *worse than no assistance* on real tasks (DiSCo's Yoneda baseline 0.09 vs 0.45). Sequence-level conditioning on operator history matters.
  - Planner-trained or single-demo priors over-assist toward their own mode (RT-V3 top-down failure; HITL-D shallow-angle failure). Confidence-gated fusion and an always-available operator override are needed.

### Gaps
- HITL-D's inference latency is not reported. TASC's phase detection is unspecified.
- The 2025–26 copilot titles found via Yoneda's forward citations (Adaptor 2604.09462, Casper 2506.14727, Goal-Oriented SA as Particle Filter 2609.32576, Assistron 2606.23147, SAPS) were not read in full.
- Semantic Scholar forward-citation queries for Robotic Telekinesis, HITL-D and TASC failed (HTTP 429). Their 2025–26 forward citations were therefore only partially covered through web search.

---

## Q4. Phase / intent / constraint inference from the operator's hand stream without mode switches

### Takeaway
Online phase and constraint inference from hand motion is established. Classical: layered HMMs that set virtual-fixture compliance from recognition probability, and ProMP phase estimation. Modern: Bayesian goal inference (TASC, Intent-MPC), online kinematic-axis filtering from RGB-D hands at about 22 FPS (Pfisterer et al.), offline screw-axis fitting (ScrewMimic). Reported axis accuracy is about 7–16° tangent error online, and 6–12° / 0.9–1.5 cm offline. The pattern that removes explicit mode switches is **continuous, confidence-weighted arbitration**: entropy-scaled MPC weights, probability-scaled fixture stiffness, Kalman fusion. Discrete classification alone does not do it.

### Cited Findings
- **"A Helping (Human) Hand in Kinematic Structure Estimation" (Pfisterer, Li, Mengers, Brock; TU Berlin; v2 3 Nov 2025)** — [arXiv 2503.05301](https://arxiv.org/html/2503.05301) [read in full]
  - RGB-D (Azure Kinect). MediaPipe bbox + AlphaPose 21 landmarks. Recursive filters: per-landmark Kalman, RANSAC+EKF for hand pose, OMIP EKF for the kinematic model. Hand-specific landmark uncertainties. About 22 FPS on an A4000.
  - Tangent error vs Regal / Bahety (ScrewMimic init), degrees: chain lock 3 vs 50 / 23; slider 9 vs 17 / 31; bolt 7 vs 17 / 2; valve 14 vs 20 / 55; window lock 16 vs 49 / 23; key 13 vs 26 / 55. Removing the uncertainty model costs 34% accuracy.
  - Robot use: key and window lock 5/5 each.
  - Limits: prismatic/revolute only (no helical); assumes constant contact; contact-phase segmentation left to future work.
- **ScrewMimic** — axis from the relative motion of the two hands, with MAP selection among prismatic / revolute / revolute3D (see Q3) — [arXiv 2405.03666](https://arxiv.org/html/2405.03666) [read in full].
- **TASC** — online goal posterior from translational commands; phase shift "after a successful grasp" (mechanism unspecified) — [arXiv 2509.10416](https://arxiv.org/html/2509.10416) [read in full].
- **Intent-Informed MPC (Genua et al., Amazon/Northeastern; Oct 2026)** — [arXiv 2610.25436](https://arxiv.org/html/2610.25436) [read in full]
  - DBN goal inference from joystick + gaze.
  - Arbitration weight = normalized entropy Ĥ of the goal belief: Ĥ weights human tracking, (1 − Ĥ) weights goal attraction. Continuous, no switch.
  - Retrieval time 4.40 s vs 11.22 s vs 24.70 s (N = 20). Confidence reached 90% after 2.60 ± 1.88 s.
- **Aarno & Kragic, "Motion Intention Recognition in Robot Assisted Applications" (RAS; preprint 17 Nov 2007)** — [KTH PDF](https://www.csc.kth.se/~danik/Papers/2007_RAS_ak.pdf) [partial: PDF text, method and figure captions]
  - Layered HMM over gestemes for online subtask recognition in teleoperation.
  - Prior work by the same group (Aarno et al. 2005) sets virtual-fixture compliance from the probability that the user follows the fixture.
  - Gesteme recognition drops roughly linearly from 100% to about 70% at 25 gestemes (to about 60% under medium noise).
- **Maeda et al., IJRR 36(13–14):1579–1594, 2017** — [TU Darmstadt PDF](https://www.ias.tu-darmstadt.de/uploads/Team/PubGJMaeda/phase_estim_IJRR.pdf) [search snippet only]. Probabilistic phase estimation with Interaction ProMPs from partial or occluded observations; classifies an action before it completes.
- **CaFe-TeleVision (Tang, Chen, Rouxel, Li, Wu, Chen; CUHK; arXiv v2 Dec 2025)** — [arXiv 2512.14270](https://arxiv.org/html/2512.14270) [read in full]
  - Coarse-to-fine control that **does** use an explicit trigger (L2/R2) for the fine mode.
  - 24 participants: insert torus 97.87% / 33.90 s vs R-TeleVision 81.92% / 49.04 s.
  - This is evidence that decoupling fine orientation from coarse position helps, but via a manual switch.
- **Disentangling Coordinate Frames (Grobbel, Flögel, Rigoll, Hohmann; FZI/KIT; May 2025)** — [arXiv 2505.13054](https://arxiv.org/html/2505.13054) [read in full]. Separate translation and rotation frames for a bayonet-screwing scenario, reset at clutch events. Qualitative only; about 0.5 s latency; frames chosen manually.
- **LAMS: LLM-driven automatic mode switching** — [arXiv 2501.08558](https://arxiv.org/html/2501.08558) [search snippet only]. 10-person study with fewer manual switches.

### Inferences
- For the PiPER the phases are few and physically observable: free motion → pre-grasp (approaching a lying leg) → grasped transport → axis alignment over the socket → screwing. Cues:
  - hand openness and closure (already measured);
  - hand–object distance from depth;
  - the held object's axis relative to the socket;
  - sustained rotation about the finger axis (already used for J6 rate mode).
- This is a much easier problem than Aarno's 25-gesteme setting. A small classifier or HMM with hysteresis is defensible; a VLM is not needed, and its latency is a stated TASC limitation.
- The output should be **soft per-DoF weights** (entropy- or confidence-scaled, as in Intent-MPC and Aarno's fixtures), not a hard switch. That satisfies "no manual mode switching" and degrades gracefully.
- Online axis estimation from bare hands (Pfisterer) gives about 7–16° error: enough to *gate* which rotation is passed (e.g. lock tool pitch to vertical during screwing), not enough to place a thread.

### Gaps
- No online phase-segmentation accuracy or latency numbers were found specifically for **teleoperated furniture assembly / screwing from a bare-hand RGB-D stream**. Queries: "online task phase recognition teleoperation operator motion automatic mode switching assistance arbitration".
- Maeda's IJRR numbers were not read.

---

## Q5. Reachability- and manipulability-aware retargeting / workspace mapping

### Takeaway
The principled tool for "J5 ±70° makes some orientations unreachable" on a non-redundant arm is **ranged-goal / tolerance IK** (RangedIK, on top of RelaxedIK). Task DoFs that do not matter (e.g. rotation about a cylindrical leg's axis) get a tolerance band. The optimizer spends that slack on joint-limit margin, smoothness and Yoshikawa manipulability. This is shown to work on a 6-DoF UR5. Workspace-scaling systems (CaFe-TeleVision) and reach normalization (humanoid study) reduce limit hits but change the commanded poses. No learned reachability-aware retargeter for arms was found.

### Cited Findings
- **RangedIK (Wang, Praveena, Rakita, Gleicher; ICRA 2023)** — [arXiv 2302.13935](https://arxiv.org/pdf/2302.13935) [read in full]
  - q* = argmin Σ_j w_j·f_j(χ_j(q)) s.t. joint limits, with three loss families:
    - Groove, for specific goals: −exp(−(χ − g)²/2c²) + a2(χ − g)^m.
    - Swamp, for ranges of equally valid goals: flat inside [l, u], steep walls, polynomial funnel outside.
    - Swamp-Groove, for ranges with a preferred goal.
  - Tasks: per-DoF EE position and rotation in the goal frame; joint velocity, acceleration and jerk; capsule self-collision ≥ 0.02 m; Yoshikawa manipulability det(JJᵀ). Solver PANOC.
  - UR5 benchmark with tolerances such as rx, ry ±π/6 and rz ±∞. RangedIK vs RelaxedIK vs Trac-IK:
    - mean jerk 0.224 vs 0.336 vs 115.5 rad/s³;
    - manipulability 0.0544 vs 0.0533 vs 0.0487;
    - joint movement 16.7 vs 20.1 vs 24.2 rad;
    - all within tolerance.
  - Trac-IK's discontinuous tolerance handling causes "choppy motions".
  - Limitations: per-instant optimization (no foresight); local minima; weight tuning.
- **CaFe-TeleVision** — [arXiv 2512.14270](https://arxiv.org/html/2512.14270) [read in full]. Per-axis sphere workspace scaling s = [rC/rH, max(rC/rH, dC/dH), rC/rH]. No manipulability or joint-limit optimization. The fine mode is triggered manually (numbers in Q4).
- **Empirical study of wrist-target construction vs joint limits (Chang, Georgia Tech; Unitree H1-2)** — [arXiv 2610.37801](https://arxiv.org/html/2610.37801) [read in full]
  - Reach-normalized targets saturated 0/20 times vs 10/20 for reconstructed targets in a forward-reach sweep.
  - But normalized trajectories failed the arm-to-arm clearance check 10/10 (vs 5/10 for direction matching).
  - Conclusion: treat "target construction and posture matching as separate retargeting decisions". Fewer saturations do not by themselves show the task is preserved.
- **ByteDexter** — wrist-pose mapping as constrained optimization enforcing joint limits — [arXiv 2507.03227](https://arxiv.org/pdf/2507.03227) [search snippet only].
- **CosmoH2G** — IK-feasibility optimization is a separate stage after the learned orientation prediction — [arXiv 2609.07498](https://arxiv.org/html/2609.07498) [read in full].
- **KADP** — task-space policy failures are dominated by "kinematically infeasible end-effector poses" — [arXiv 2512.17568](https://arxiv.org/html/2512.17568) [read in full].
- **HOI-Retarget** — kinematic limits handled inside an object-frame contact optimization — [arXiv 2609.34674](https://arxiv.org/abs/2609.34674) [abstract only].

### Inferences
- Replace the hard clamp "tool pitch ∈ [0°, 90°]" and the independent DLS with a RangedIK-style per-frame optimization. Specific-goal on position; ranged-with-preference on pitch and roll; a J5 margin barrier; manipulability.
- The learned component would then supply the **per-phase tolerance bands and preferred values**, i.e. which orientation DoFs are free, preferred, or locked. This keeps feasibility exact and the learning interpretable.
- No teleoperation user study was found showing that joint-limit-margin-maximizing orientation selection improves human task performance. RangedIK reports kinematic metrics only. A PiPER user study would be new evidence.

### Gaps
- RelaxedIK (RSS 2018) and CollisionIK were not opened; their learned components were not checked.
- No learned, reachability-aware retargeter for arms was found. Queries: "reachability-aware retargeting teleoperation joint limits manipulability human hand orientation arm 2025".
- No study of "orientation choice maximizing joint-limit margin" in teleoperation was found.

---

## Q6. Operator-adaptive mappings and self-supervised signals available without robot labels

### Takeaway
Few-shot operator calibration works for hands: AnyDexRT's gesture anchors raised LMC from 89.1 to 94.1, and GeoRT needs under 5 minutes of calibration. **Distribution matching alone collapses** (Chamfer-only LMC 4.1). Structure-preserving losses or a few anchors are needed. Label-free supervision available to the PiPER setup without robot labels:
- (i) robot FK/IK feasibility, computable from the URDF;
- (ii) object-relative hand pose from the same RGB-D video (HumanEgo tokens, CosmoH2G contact maps, FoundationPose);
- (iii) distribution coverage of the robot's feasible workspace;
- (iv) temporal cycle consistency across embodiments (BATCH/TCC, not read).

No work using wrist-camera consistency as a retargeting training signal was found.

### Cited Findings
- **AnyDexRT** ablation and anchors (Q1) — [arXiv 2607.08341](https://arxiv.org/html/2607.08341) [read in full].
- **GeoRT**: under 5 min one-time calibration; training uses robot FK samples and human motion only — [arXiv 2503.07541](https://arxiv.org/html/2503.07541v1) [read in full].
- **Losey latent actions**: a user-specific alignment model f(u, c) from about 10 labelled + 1000 unlabelled motions (simulation) — [ar5iv 2107.02907](https://ar5iv.labs.arxiv.org/html/2107.02907) [partial].
- **Human-Agent Joint Learning**: assistant quality depends strongly on operator skill (0.02 vs 0.45) — [arXiv 2407.00299](https://arxiv.org/html/2407.00299v2) [read in full].
- **Real-to-Sim-to-Real SA**: a kNN operator surrogate from under 5 min of teleoperation enables RL copilot training — [arXiv 2603.17016](https://arxiv.org/abs/2603.17016) [abstract only].
- **Adaptor (ICRA 2026)**: few-shot cross-operator intent recognition — [arXiv 2604.09462](https://arxiv.org/abs/2604.09462) [abstract only].
- **HumanEgo**: hand poses expressed in each object's local frame as the transferable signal — [arXiv 2605.24934](https://arxiv.org/html/2605.24934) [read in full].
- **ImitationNet**: unpaired triplet / consistency losses with a cross-domain similarity metric — [arXiv 2309.05310](https://arxiv.org/html/2309.05310v3) [read in full].
- **BATCH (Nov 2026)**: cycle-consistency temporal alignment across embodiments; unalignable frames are down-weighted — [arXiv 2611.10148](https://arxiv.org/html/2611.10148) [search snippet only].
- **Bowman et al.**: KL divergence between human and robot feature distributions as an embodiment-discrepancy weight — [arXiv 2003.03677](https://arxiv.org/pdf/2003.03677) [read in full].

### Inferences
- The cleanest robot-label-free consistency for the PiPER is **object-relative**:
  - From human assembly video: virtual-gripper pose in the leg frame, T_leg^grip(human) (via the MCP-frame rule + depth-refined WiLoR), and leg pose in the socket frame.
  - At teleoperation: robot FK gives T_leg^grip(robot), and the leg/socket poses come from the same RGB-D camera.
  - Loss or prior: make the robot's relation match the human-video distribution, mod object symmetries, subject to IK feasibility.
  - This is a "cycle" between the human hand–object and robot gripper–object relations through the shared object frame. It needs no paired robot data.
- Online estimation "from the RGB-D stream": estimate the object and socket axes online (Pfisterer-style filter) and keep the prior fixed. Do not refit network weights online. AnyDexRT lists online adaptation as future work, and no evidence was found that online network refitting is safe during teleoperation.

### Gaps
- No paper was found that uses a robot wrist-camera view as a self-supervised consistency signal for a teleoperation retargeter. Queries: "unpaired human robot video cycle consistency object-relative correspondence self-supervised embodiment mapping".
- BATCH, RHyME, HARP-VLA and H2R-Grounder were not opened.

---

## Q7. Verdict on the researcher's idea ("implement the IK-related part as a NN, fit it from videos of a human assembling the furniture by hand, use it during RGB-D teleop, ideally online")

### Takeaway
Taken literally, as a network replacing IK, the idea is **unsound and not novel**:
- human video contains no robot joint information;
- PiPER IK is known exactly;
- learned IK is mm-to-cm accurate (IKSel), and DexPilot found NN retargeting less accurate than optimization;
- learned IK dates to 2021 (IKFlow).

Reinterpreted as **"a network fitted on human hand–object assembly video that predicts a phase- and object-conditioned distribution over the tool orientation (and which DoFs are free), fused with the noisy measured hand orientation by confidence, then passed to a feasibility-aware ranged IK"**, the idea is sound. Each component has precedent. The combination (human-only video → orientation prior → live bare-hand RGB-D teleoperation of a 6-DoF arm) was **not found** and is a defensible novelty.

### Cited Findings
- Learned IK precision: [IKSel 2503.22234](https://arxiv.org/html/2503.22234) [read in full]. NN retargeting worse than SLSQP: [DexPilot 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135) [read in full].
- Learned orientation-only assistance from scene + position is effective (−40% time, −37% workload) but robot-demo trained: [HITL-D 2605.21460](https://arxiv.org/html/2605.21460) [read in full].
- Bayesian per-DoF fusion of a learned SE(3) prior with user commands (86.90% vs 78.57%) but planner-trained: [RT-V3 2607.09315](https://arxiv.org/html/2607.09315) [read in full].
- Hand→gripper orientation needs object context; rule-based mappings fail on rotation tasks; their solution used paired data and ran offline: [CosmoH2G 2609.07498](https://arxiv.org/html/2609.07498) [read in full].
- The human-video precision ceiling is about 1 cm (HumanEgo, EgoZero) and 6–12° (ScrewMimic): [2605.24934](https://arxiv.org/html/2605.24934), [2505.20290](https://arxiv.org/html/2505.20290), [2405.03666](https://arxiv.org/html/2405.03666) [read in full].
- Learned compliance helps 0.3 mm-clearance insertion during teleoperation (peak force 33 vs 49/81 N): [Stiffness Copilot 2603.14068](https://arxiv.org/html/2603.14068) [read in full].

### Inferences
| Formulation of the idea | Status |
|---|---|
| NN replaces DLS IK (q = f(TCP)) | Unsound for 1 mm; not novel (IKFlow, IKSel) |
| NN amortizes a hand-designed hand→robot energy, trained on human poses | Done (Telekinesis, GeoRT, ImitationNet, AnyDexRT); only speed gain for a 6-DoF arm |
| NN maps hand → gripper 6-DoF with object context, offline, paired data | Done (CosmoH2G, 2026) |
| Learned orientation prior inside the teleop loop, robot-demo / planner / VLM data | Done (HITL-D, RT-V3, TASC) |
| Learned orientation **prior from human-only hand–object video**, bare-hand RGB-D teleop, confidence fusion, feasibility-aware ranged IK, 6-DoF bimanual | **Not found → candidate novelty** |
| Prior gives ~1 mm thread alignment | Unsupported by evidence (human-video ceiling ~1 cm); use compliance / geometric snapping / robot-side sensing |
| Online refitting of network weights during operation | No evidence of safety or benefit; prefer online estimation of object axes (Pfisterer) with a fixed prior |

- "Fitted from human assembly video" is a strength for data cost: HumanEgo used 15–30 min, EgoZero about 20 min, MT-π about 10 min per task. It also weakens the claim of "general mechanisms" unless the prior is conditioned on object geometry (point cloud / axis) rather than task identity. Conditioning on object-relative geometry (HumanEgo tokens, CosmoH2G contact maps) is the evidence-backed way to stay general.

### Gaps
- No direct evidence was found on whether operators accept an orientation prior that *overrides* their hand pitch in bare-hand teleoperation; all user studies use joysticks or VR/mocap except Bowman et al.
- No numbers were found for WiLoR wrist-orientation error under the PiPER camera geometry.

---

## Q8. Concrete candidate formulations (inputs, outputs, loss, data, label-free supervision, feasibility, causality, closest work, risks, ablations)

### Takeaway
Recommended core: **(a) an object-relative, phase-aware orientation prior learned from human assembly RGB-D video, fused per-DoF by confidence**, plus **(e) soft phase/constraint gating** that sets **(c′) RangedIK tolerances**. Keep exact IK. Treat 1 mm insertion as a compliance problem (learned stiffness or the existing yield law), not as a vision-retargeting target. (b) and (d) are secondary or ablation variants.

### Cited Findings
(Each formulation cites its supporting works inline. All tags are from Q1–Q7.)

**(a) Phase-conditioned tool-orientation prior p(R_tool | hand state, object-relative geometry), fused with measured hand orientation**
- **Inputs (causal, per frame, ≥30 Hz)**:
  - WiLoR MANO pose + depth-refined wrist pose (Phantom's ICP-to-depth refinement, [2503.00779](https://arxiv.org/html/2503.00779));
  - MCP-based gripper frame (HumanEgo, [2605.24934](https://arxiv.org/html/2605.24934));
  - hand openness;
  - a short history of hand velocity;
  - object-relative geometry: the target object's segmented depth points near the hand, or its 6-DoF pose / principal axis (leg axis, socket axis). Express hand pose in the object frame, as HumanEgo's tokens do.
- **Output**: a multimodal distribution over R_tool in the object frame. Options: mixture of Bingham / matrix-Fisher components, or a small flow / diffusion head with 1-NFE consistency distillation for latency (FlashBack, [2505.16892](https://arxiv.org/html/2505.16892)). Also output per-axis concentration, i.e. confidence.
- **Training data (human-only, same RGB-D camera)**:
  - Record the operator assembling the furniture by hand, about 15–30 min (HumanEgo / EgoZero scale).
  - Labels: virtual gripper orientation at grasp and during manipulation, from the MCP-frame rule. Object pose from model-based tracking, with CAD of legs and sockets (CosmoH2G pipeline uses FoundationPose++, [2609.07498](https://arxiv.org/html/2609.07498)).
  - Symmetry-aware: rotation about the leg axis is a free DoF.
- **Loss**: NLL of label orientations in the object frame, taking the min over object symmetry group elements. Optional contrastive term on phase.
- **Fusion at teleop time**: product of the prior and a measurement likelihood centred on the operator's hand orientation, with **per-axis covariances**:
  - per-DoF Kalman / posterior fusion as in RT-V3 ([2607.09315](https://arxiv.org/html/2607.09315));
  - per-feature weights as in Bowman's KL-weighted arbitration ([2003.03677](https://arxiv.org/pdf/2003.03677));
  - the operator keeps translation, as in HITL-D and TASC.
- **Feasibility**: the fused orientation becomes a *preferred goal with tolerance* in RangedIK; the J5 barrier is exact.
- **Closest prior work and delta**:
  - HITL-D: orientation from point cloud + EE xyz; joystick; one robot demo; no fusion with user orientation; no feasibility.
  - RT-V3: planner-trained prior; joystick.
  - TASC: AnyGrasp + VLM; no learning from humans.
  - CosmoH2G: paired, offline.
  - **Delta**: human-only video supervision + bare-hand RGB-D teleoperation + per-axis confidence fusion + ranged-IK feasibility, on a bimanual 6-DoF arm.
- **Expected benefits**: correct grasp orientation for a lying leg vs vertical screwing without the operator producing it; fewer J5-limit stalls; lower workload. HITL-D reports −40% time and −37% workload on similar orientation-offload tasks.
- **Risks**:
  - Label noise of about 6–12° (ScrewMimic).
  - Human grasp ≠ good parallel-jaw grasp; CosmoH2G says heuristic mappings fail on rotation tasks.
  - Over-assist toward a wrong mode (RT-V3, HITL-D failures).
  - Object-tracking failures under hand occlusion (HumanEgo, MT-π).
- **Ablations**:
  - current hand-engineered mapping;
  - prior only (orientation fully autonomous, HITL-D-like);
  - prior without object conditioning;
  - prior without phase input;
  - fixed-weight blend vs confidence-weighted per-axis fusion;
  - label rule: Phantom vs MCP-frame;
  - human-video prior vs a prior trained on a few robot teleoperation demos (HITL-D style).
- **Metrics**: orientation error at grasp vs post-hoc ideal; success; completion time; NASA-TLX; regrasp count; J5-limit hits; operator override frequency.

**(b) Learned residual on the hand-engineered mapping**
- **Input**: hand state + object-relative geometry. **Output**: ΔSE(3) added to the current mapping's TCP target, with small-norm and bounded rotation.
- **Label-free losses**:
  - object-relative consistency: the FK-predicted gripper-in-object pose should match the human-video distribution (as in (a));
  - feasibility: a differentiable PiPER FK/IK residual + J5 barrier;
  - smoothness (GeoRT's L_flat analogue, [2503.07541](https://arxiv.org/html/2503.07541v1));
  - ‖Δ‖ regularizer, preserving fidelity as in the γ trade-off of Yoneda, [2302.12244](https://arxiv.org/html/2302.12244).
- **Closest work**: ManipTrans residual over a kinematic imitator (RL, simulation, offline, needs object pose, [2503.21860](https://arxiv.org/html/2503.21860)); Real-to-Sim-to-Real residual copilot (RL against an operator surrogate, [2603.17016](https://arxiv.org/abs/2603.17016)).
- **Delta**: kinematic and label-free, trained from human video + URDF, causal.
- **Risks**: a residual hides operator intent and is hard to override; poorly constrained outside the human-video distribution (the human never commands "clutched" motions). **Ablation**: residual vs (a)'s explicit fusion, at equal data.

**(c) Reachability-aware retargeter amortizing a constrained optimization**
- Offline, solve RangedIK-type problems over sampled (hand pose, object pose, phase) to obtain feasible, max-margin TCP orientations; train a network to predict them, or the IK branch.
- **Evidence against full amortization**: online optimization is already real-time for 6-DoF (RangedIK; AnyTeleop 9 ms); DexPilot found NN accuracy inferior; learned IK is only useful as a seed (IKSel: best-of-32 seeds reach 96.72% success).
- **Useful variant (c′)**: keep the online RangedIK and learn only the per-phase tolerance bands, preferred values and weights; (e) supplies these.
- **Closest work**: RangedIK/RelaxedIK ([2302.13935](https://arxiv.org/pdf/2302.13935)); DexOAK (optimization-seeded network, [2610.26762](https://arxiv.org/abs/2610.26762)).
- **Ablation**: DLS + clamp (current) vs RangedIK with hand-set tolerances vs RangedIK with learned or phase-gated tolerances. Report J5 margin, joint jerk, TCP error, success.

**(d) Denoising / diffusion prior over operator command sequences**
- Train a sequence-level denoiser on virtual-gripper trajectories in the object frame, extracted from human assembly videos.
- At teleoperation, inpaint the operator's recent command window and denoise a short future window (DiSCo, [2603.22787](https://arxiv.org/html/2603.22787)). Use consistency distillation for about 1 ms latency (FlashBack).
- **Risks**:
  - per-step projection can underperform no assistance (DiSCo: Yoneda baseline 0.09 vs 0.45);
  - 356 ms delay for DDPM sequences;
  - state mismatch between natural human motion and clutched teleoperation commands (Yoneda: no mismatch handling; TWIST: online vs offline distribution shift, [2505.02833](https://arxiv.org/html/2505.02833));
  - about 1 cm precision ceiling.
- Best used as an ablation or for orientation only. **Ablation**: (a) vs (d) restricted to orientation DoFs, matched data.

**(e) Learned phase / constraint classifier that gates DoFs**
- **Inputs**: openness, hand–object distance (depth), held-object axis vs socket axis, hand roll-rate statistics, (a)'s predicted mode posterior.
- **Output**: soft phase posterior → per-DoF weights and RangedIK tolerances. Example: during "align/screw", pitch is locked to the socket axis and roll passes in rate mode; during "pick lying leg", rotation about the leg axis is free.
- **Training**: auto-labelled human assembly video. Contact from hand–object proximity (VRB-style 100DOH labels, [2304.08488](https://ar5iv.labs.arxiv.org/html/2304.08488)); rotation phases from online axis filters (Pfisterer, [2503.05301](https://arxiv.org/html/2503.05301)) or the ScrewMimic relative-hand fit. Add hysteresis and HMM smoothing (Aarno & Kragic).
- **Arbitration**: weights scaled by posterior entropy (Intent-MPC, [2610.25436](https://arxiv.org/html/2610.25436)); fixture compliance from recognition probability (Aarno).
- **Delta vs TASC**: learned from bare-hand human video; per-DoF soft gating instead of an unspecified discrete phase switch; no VLM latency.
- **Risks**: transition errors cause jumps (mitigate with rate limits); occlusion of the held object during screwing.
- **Ablation**: hard switch vs soft gating vs no gating; classifier accuracy and latency at transitions; downstream effect on success and time.

**Insertion (~1 mm) — cross-cutting**
- No human-video method above reaches sub-cm. Candidates:
  - a learned compliance policy (Stiffness Copilot, [2603.14068](https://arxiv.org/html/2603.14068)) generalizing the hand-coded yield law;
  - geometric snapping of the leg axis to the socket axis estimated from depth (gated by (e));
  - robot-side sensing.
- **Ablation**: yield law vs fixed stiffness vs learned stiffness during thread start; measure peak force, cross-threading rate, time to engagement.

### Inferences
- The most publishable and lowest-risk story: "human-video orientation prior + per-axis confidence fusion + phase-gated ranged IK", evaluated against the current hand-engineered mapping and against HITL-D-style robot-demo priors at matched data cost. Each design choice has a direct precedent (cited above). The unexplored element is the **supervision source** (human-only bare-hand video) combined with the **bare-hand RGB-D teleoperation loop**.
- The researcher should avoid claiming learned IK, or that human video provides millimetre alignment. Both are contradicted by the evidence.

### Gaps
- No evidence was found on the minimum human-video duration for such a prior on assembly tasks specifically. Proxies are HumanEgo (15 min → 75%, 30 min → 92.5%) and EgoZero (~20 min).
- No published measurement was found of WiLoR orientation error vs ground truth for this camera placement. It would need to be measured, e.g. against an ArUco-instrumented glove, to set the measurement covariance in (a).
- Not opened in this pass: OmniH2O, HumanPlus, ExBody, IKNet, RelaxedIK, Track2Act, Robo-ABC full text, Maeda IJRR full text, and the 2026 titles Adaptor, Casper, Assistron, SAPS, HandSSR, MoReL. Semantic Scholar citation API calls for Robotic Telekinesis, HITL-D and TASC failed with HTTP 429.
