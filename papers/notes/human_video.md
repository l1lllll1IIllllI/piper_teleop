# Human video -> robot demonstration data and policies; real-to-sim for manipulation

Literature notes, compiled 2026-12-06. Scope: 2023 - Dec 2026 plus a few earlier works.

- 63 entries. Each was checked on its arXiv abstract page, project page, proceedings page, or (two papers) the team's local PDF.
- Venue confirmed for 60; the other 3 are marked `venue_verified=false`.
- Relevance: 3 = must read, 2 = related, 1 = background.
- Entries that say "Only the abstract page was read" carry no numbers beyond the abstract.
- Same content as `human_video.json` (the JSON has one extra key, `theme`, used for the grouping below).

## Must read (relevance 3)

| Paper | Venue | Why |
|---|---|---|
| DUO Policy: Bridging Human Video Coverage and Robot Precision for Fine-Grained Manipulation (arXiv:2611.29101) | arXiv preprint | States that human-video-only policies fail at insertion; splits coarse (video) and precise (robot data) actors |
| DemoBot: Efficient Learning of Bimanual Manipulation with Dexterous Hands From Third-Person Human Videos (arXiv:2601.01651) | arXiv preprint (no venue on arXiv or project page; a copy hosted at Edinburgh is named "yxuicra26.pdf", which suggests ICRA 2026 but was not confirmed) | One RGB-D video -> bimanual assembly; video prior alone 0 sub-goals, with residual RL 11/11 (sim) |
| You Only Teach Once: Learn One-Shot Bimanual Robotic Manipulation from Video Demonstrations (YOTO) (arXiv:2501.14208) | RSS 2025 | One human video -> two 6-DoF arms with parallel grippers; unscrew bottle 76.7% |
| FMimic: Foundation Models are Fine-grained Action Learners from Human Videos (arXiv:2507.20622) | IJRR (accepted, per arXiv comments) | Peg insertion from 1-5 RGB-D videos: 0.51, 0.82 after contact-aided refinement |
| ScrewMimic: Bimanual Imitation from Human Videos with Screw Space Projection (arXiv:2405.03666) | RSS 2024 | Screw axis between two hands from one RGB-D video; needs force-rewarded refinement on the robot |
| Video2Sim2Real: Full-Stack Autonomous Dexterous Skill Acquisition from a Single Human Video (arXiv:2606.08828) | arXiv preprint | No CAD (SAM 3D), one RGB-D video, real 95.7%, but no insertion task |
| ConCent: Contact-Centric Real-to-Sim-to-Real Learning from One Demonstration (arXiv:2606.30268) | arXiv preprint | Mesh-free 2 mm-clearance insertion needs contact-geometry optimisation (20% -> 80%) |
| Crossing the Human-Robot Embodiment Gap with Sim-to-Real RL using One Human Demonstration (Human2Sim2Robot) (arXiv:2504.12609) | CoRL 2025 | Video gives object trajectory as reward, RL in simulation gives contacts |
| X-Sim: Cross-Embodiment Learning via Real-to-Sim-to-Real (arXiv:2505.07096) | CoRL 2025 (oral) | Same idea with a parallel-gripper arm and phone scans; no robot data |
| Dexterous Manipulation Policies from RGB Human Videos via 3D Hand-Object Trajectory Reconstruction (VideoManip) (arXiv:2602.09013) | arXiv preprint | RGB-only, mesh-free pipeline; screw bulb 4/10; authors name compounding error and missing force |
| DexFaith: Faithful Dexterous Replay from Monocular Videos via Metric Anchoring and Replay Verification (arXiv:2612.01407) | arXiv preprint | Measures replay fidelity on DexYCB / HO-Cap: 2.7% of clips within 3 cm / 30 deg |
| Do as I Do: Dexterous Manipulation Data from Everyday Human Videos (arXiv:2606.19333) | arXiv preprint | Internet video -> dexterous data; 4% clip yield, 5 cm / 0.28 rad error |
| HumanEgo: Zero-Shot Robot Learning from Minutes of Human Egocentric Videos (arXiv:2605.24934) | arXiv preprint | Bimanual grippers from 30 min of egocentric video; authors put the ceiling at about 1 cm |
| Phantom: Training Robots Without Robots Using Only Human Videos (arXiv:2503.00779) | CoRL 2025 | Reference for bare hand + RGB-D + HaMeR -> parallel gripper with no robot data |
| H2RBench: A Real-to-Sim Benchmark for Evaluating Human-to-Robot Transfer (arXiv:2609.24778) | CoRL 2026 | Same-data comparison of four methods; insertion at most 34.5%, human data can hurt it |
| What Matters When Cotraining Robot Manipulation Policies on Everyday Human Videos? (arXiv:2606.06627) | arXiv preprint | Controlled study on a PiPER arm; hand-label quality is first-order |
| Teleoperation, Simulation, or Human Video? Data Utilization Law for Robot Manipulation (no arXiv version found) | CVPR 2026 Findings | Exchange rates: 8 sim = 1 teleop; 10 human videos cancel 1 teleop in-domain |
| FurnitureVLA: Learning Long-Horizon Bimanual Furniture Assembly with Vision-Language-Action Model (arXiv:2607.01212) | arXiv preprint | Real bimanual IKEA assembly needs teleop + CAD sim and replaces threads by magnets |

## A. Precise / contact-rich / assembly from human video

### DUO Policy: Bridging Human Video Coverage and Robot Precision for Fine-Grained Manipulation
- **Who / where:** Mingxi Jia et al., 2026. arXiv preprint. arXiv:2611.29101. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2611.29101).
- **Links:** project: https://mingxi-jia.github.io/duo_policy_site/
- **Summary:** States explicitly that policies trained only on human video fail at precise steps such as insertion, and splits a skill into a human-video policy for coarse reaching and a small robot-data policy for the precise part, with a learned gate. Uses the same sensing as the team (bare hand, WiLoR, RGB-D, parallel gripper). Real-world gain of 51.7 points over single-policy baselines on three tasks.
- **Input:** Human: three calibrated third-person RGB-D cameras, bare hand; 10 min (candy sorting, 216 trajectories), 25 min (desk cleanup), 38 min (K-cup coffee). Robot: sparse intervention data with external RGB-D + wrist (in-hand) camera: 30 / 50 / 120 min. Sim: 300-500 noisy Panda demos as 'human' data + 20-40 UR5 intervention episodes.
- **Extraction and action mapping:** WiLoR hand pose per view, depth-corrected translation (as in Phantom), Savitzky-Golay smoothing; fixed hand-to-gripper offset gives gripper pose, thumb-index distance threshold gives open/close. Observation is a point cloud with the human removed (SAM3) and a rendered gripper inserted. Two separate actors: a 'hand policy' trained on human video for free-space motion and a 'robot policy' trained on in-hand robot data for local precise correction; a gate learned from human interventions switches between them. No object mesh, CAD or simulator needed (sim only used for benchmarks). Franka + Robotiq parallel gripper.
- **Tasks and numbers:** Real: desk cleanup 17/20 (DP3 9/20, Masquerade-3D 0/20), candy sorting 72/80 (28/80, 47/80), K-cup coffee making 14/20 (2/20, 2/20); +51.7 points over best baseline. Sim (MimicGen, 40 robot episodes): Stack 94%, Stack Three 66%, HammerCleanup 46%, Coffee D2 71%; average over 12 settings 63.8% vs 50.9%. Matches robot-only training with 2.75x less collection time. A 2 cm shift at a critical state lowers Coffee D2 success by 9.4 points. No mm/deg tolerance of the real task reported.
- **Embodiment gap and force:** Embodiment removed from the observation (canonicalization: delete actor points, render target gripper; ablation -31.7 points). Precision is not expected from human video at all: it is delegated to the robot-data actor with wrist view and relative actions. No force/torque sensing used or discussed.
- **Limitations:** Needs at least one calibrated RGB-D camera for collection and deployment; robot correction data is collected by intervening on one specific hand policy (changing the hand policy may require new robot data); egocentric / monocular-depth extension left to future work. No code release stated.

### DemoBot: Efficient Learning of Bimanual Manipulation with Dexterous Hands From Third-Person Human Videos
- **Who / where:** Yucheng Xu et al., 2026. arXiv preprint (no venue on arXiv or project page; a copy hosted at Edinburgh is named "yxuicra26.pdf", which suggests ICRA 2026 but was not confirmed). arXiv:2601.01651. Relevance 3. Venue verified: no (https://arxiv.org/abs/2601.01651).
- **Links:** project: https://demobot-seed.github.io/
- **Summary:** Closest existing work to 'bimanual assembly from one RGB-D human video': hand and object trajectories from WiLoR + FoundationPose become a motion prior, and residual RL in IsaacLab supplies the contact-rich correction. The video prior alone achieves 0 sub-goals; with residual RL the long-horizon bimanual assembly succeeds in simulation, and a single-arm version transfers to a real robot at 90% / 60%. Depends on known part meshes.
- **Input:** One unannotated third-person RGB-D video (single calibrated RealSense D455) of a human doing the bimanual assembly; operator marks keyframes (grasp, lift, insert) by hand. No robot data. Needs 3D models of the (3D-printed) parts.
- **Extraction and action mapping:** WiLoR-type MANO hand estimation aligned by 2D reprojection; Segment-and-Track-Anything masks + FoundationPose 6D object tracking, then a task-aware pose refinement (peg-hole alignment and end-point losses). Hands retargeted to robot hand joints + floating base, arms by IK -> base trajectory. A residual RL policy (IsaacLab, residual clipped to +-0.25 rad) refines it with temporal-segment RL, success-gated resets and an event-driven reward curriculum with adaptive thresholds. Requires object meshes and a simulator.
- **Tasks and numbers:** Sim (two Franka + Allegro hands): synchronous bimanual assembly 5/5 sub-goals (motion prior only 0/5, RL only 0/5); asynchronous bimanual assembly 11/11 sub-goals (prior only 0/11, RL only 1/11). Real (single UR3e + XHand only): one-step assembly 18/20; multi-step place-and-assemble 60%. Paper states millimetre-level contact as the goal but reports no measured mm/deg accuracy.
- **Embodiment gap and force:** Video trajectory is treated only as a prior; contact-rich correction is learned by residual RL in simulation with contact-distance rewards; sim-to-real by randomized actuator model (gain, bias, torque limit). No force/tactile sensing on the robot.
- **Limitations:** Manual keyframe selection; needs depth and parts with known 3D models; task objective for pose refinement specified by hand; rigid objects only; real failures mainly from object-pose drift under hand occlusion; real-world validation is single-arm only. No code released.

### You Only Teach Once: Learn One-Shot Bimanual Robotic Manipulation from Video Demonstrations (YOTO)
- **Who / where:** Huayi Zhou et al., 2025. RSS 2025. arXiv:2501.14208. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2501.14208).
- **Links:** project: https://hnuzhy.github.io/projects/YOTO
- **Summary:** Closest published system to the team's hardware concept: one human video (WiLoR hands) to two low-cost arms with parallel grippers on long-horizon bimanual tasks, including unscrewing a bottle at 76.7%. The human video only seeds keyframes; the training data are robot re-executions verified on the real robot.
- **Input:** One long-horizon bimanual human video per task from a binocular (stereo) camera; then 36-243 real-robot auto-rollouts per task (about 3 min of on-robot verification per taught trajectory), geometrically augmented to 5K-24K trajectories.
- **Extraction and action mapping:** WiLoR + MANO hands, hand centre lifted to 3D by stereo matching, gripper orientation from hand joints, open/close from contact detection; Florence-2 + SAM2 object segmentation. Trajectory reduced to 10-16 keyframes with a 'motion mask' saying which arm moves; keyposes mapped by hand-eye calibration and executed by IK; demonstrations multiplied by robot re-execution with offsets / object swaps and point-cloud augmentation; a bimanual diffusion policy (BiDP) is trained. Two Aubo i5 arms with parallel grippers. No object meshes or CAD.
- **Tasks and numbers:** Final-step success vs best baseline (EquiBot): pull drawer 79.6% vs 24%, pour water 77.8% vs 25%, unscrew bottle 76.7% vs 20%, uncover lid 80% vs 28%, open box 70% vs 20%; average 76.8% (DP3 19.4%, DP 15.8%, ACT 5.7%). Unseen objects: 4/8 and 4/20. No insertion/assembly; no mm precision.
- **Embodiment gap and force:** Hand motion reduced to parallel-gripper keyposes; vision errors handled by keyframe simplification, manual checking and real-robot verification. No force/torque or tactile sensing, named by the authors as a limitation.
- **Limitations:** Vision-based hand extraction has inherent errors and needs manual checking and real-robot verification; fixed workbench; parallel gripper; task-specific policies. No code release stated.

### FMimic: Foundation Models are Fine-grained Action Learners from Human Videos
- **Who / where:** Guangyan Chen et al., 2025. IJRR (accepted, per arXiv comments). arXiv:2507.20622. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2507.20622).
- **Links:** project: https://fmimic-page.github.io/; code: https://fmimic-page.github.io/
- **Summary:** Journal-level evidence that insertion can be reached from a few RGB-D human videos when the video is turned into object-centric constraints and then refined on the robot with contact: the unrefined video-derived skill gets 0.51 on peg insertion, the contact-refined one 0.82. Requires object meshes.
- **Input:** One to five RGB-D human videos per task; no robot data in the real world. Needs object mesh models (reconstructed from video or retrieved from a mesh library).
- **Extraction and action mapping:** FrankMocap hand pose aligned by ICP, FoundationPose object pose -> gripper poses; object-centric keypoint frames at contact moments and compressed waypoints; a VLM writes grasp constraints and manipulation constraints (trajectory code with parameter estimation); execution by grasp sampling + OMPL planning; a 'skill refiner with contact-aided optimisation' refines interaction and pose estimates; on failure, poses are fed back to the VLM for corrective actions. Franka with three RGB-D cameras.
- **Tasks and numbers:** High-precision peg insertion (FMB-style shapes): seen shapes 0.51, 0.82 with the skill refiner (DP 0.48, R3M-DP 0.47); unseen shapes 0.45, 0.73 with refiner (DP 0.19); socket insertion 0.70, battery placement 0.80. Long-horizon (6 tasks) 0.60 vs 0.13 best baseline. Real 14 tasks: 0.84 seen / 0.75 unseen with 5 videos, 0.73 / 0.63 with 1 video. RLBench multi-task 0.83. No clearances in mm given.
- **Embodiment gap and force:** Object-frame keypoints and constraints instead of hand motion; contact confirmed by force detection during pose refinement; iterative failure-driven correction.
- **Limitations:** IK failures when motion exceeds hardware limits; collisions from weak perception; VLMs lack dynamics knowledge for error analysis; object parts hard to separate; reconstructing objects from demo videos needs extra viewpoints; depth fails on transparent/thin objects.

### ScrewMimic: Bimanual Imitation from Human Videos with Screw Space Projection
- **Who / where:** Arpit Bahety et al., 2024. RSS 2024. arXiv:2405.03666. Relevance 3. Venue verified: yes (https://robin-lab.cs.utexas.edu/ScrewMimic/).
- **Links:** project: https://robin-lab.cs.utexas.edu/ScrewMimic/; code: https://github.com/UT-Austin-RobIn/ScrewMimic
- **Summary:** Bimanual constrained tasks (unscrewing a bottle, inserting a roll) from a single RGB-D human video by estimating a screw axis between the hands. The video estimate alone is not accurate enough; it becomes reliable only after real-robot refinement driven by a force/torque sensor.
- **Input:** One RGB-D human video per task (robot head camera, Orbbec Astra S). No teleoperation.
- **Extraction and action mapping:** FrankMocap wrist poses + hand-object detector for grasp contacts; the relative motion of the two hands is projected onto a one-DoF screw (axis + prismatic / revolute type by MAP); a PointNet predicts the screw action for new object views; self-supervised fine-tuning on the robot by cross-entropy search over screw-axis parameters with an autonomous reward from episode length and wrist force (ATI mini45 force/torque sensor; lower mean wrench is better). PAL Tiago++.
- **Tasks and numbers:** After fine-tuning, 3 trials each: open bottle 2/3, close zipper 3/3, insert roll 3/3, close laptop 3/3, stir 2/3, cut 3/3 (about 90%). Against 6-DoF action-space baselines: 100% vs 0-50% completion (bottle, roll, laptop). The initial video-derived screw action 'will probably fail' before fine-tuning.
- **Embodiment gap and force:** Bimanual coordination is reduced to a screw constraint that is embodiment-free; the error of the video estimate is removed by real-world trial and error rewarded by measured force. Missing force is supplied by a wrist force/torque sensor.
- **Limitations:** One screw axis per task (no multi-axis tasks); one model per object class; depth-sensor dependence; manual success verification; grasp points not fine-tuned; small trial counts.

### Ego2Contact: Predicting Touch from Egocentric Human Video for Contact-Rich Robot Manipulation
- **Who / where:** Qianqian Yang et al., 2026. arXiv preprint. arXiv:2610.22932. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2610.22932).
- **Summary:** One of the few works that tries to recover the force/touch information missing from human video, by predicting pressure maps from egocentric RGB. Gains are real but partial, and vanish where the contact is occluded.
- **Input:** Egocentric RGB video paired with tactile-glove pressure (EgoTouch, EgoTactile datasets) for training the predictor; robot adaptation data: about 70k simulated frames and about 123k real paired visual-tactile frames from five tasks.
- **Extraction and action mapping:** Predicts bimanual pressure fields (21x21 grid per hand) from an 8-frame RGB clip; predicted touch is appended to RL observations in simulation or used to annotate demonstration videos for visual-tactile-language-action post-training. Shadow hand (sim), BrainCo Revo 2 hands on dual xArm6 (real).
- **Tasks and numbers:** Real (10 trials; no touch / predicted / measured): bottle-cap removal 5/7/7, test-tube transfer 3/5/6, whiteboard erasing 2/3/4, bimanual pouring 1/3/5; average 27.5% -> 45.0% (55.0% with measured touch). Sim average 44.4 -> 48.5%; pen-cap removal 0 / 1 / 95%. Contact IoU on real robot 0.27.
- **Embodiment gap and force:** Directly targets the missing force/touch signal of human video by predicting it from vision; a canonical tactile grid maps between human glove and robot sensor layouts.
- **Limitations:** Fixed grid discards sub-cell detail; heavy occlusion is the main failure (pen-cap removal stays at the no-touch baseline); predicted touch recovers about two-thirds of the gain of measured touch.

### Learning Forward & Reverse Skills from a Single Unfinished Demonstration for Constrained Manipulation Tasks
- **Who / where:** Yexin Hu et al., 2026. arXiv preprint. arXiv:2607.13882. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2607.13882).
- **Links:** project: https://tuwien-asl.github.io/LfD-Screw/
- **Summary:** Shows that a screw-primitive description of the contact phase plus admittance control completes 1 mm-clearance insertion and screw driving from one (even partial) demonstration. It relies on a wrist force/torque sensor and a kinesthetic demonstration, neither of which a human video provides.
- **Input:** One kinesthetic demonstration on the robot (Franka Panda with wrist force/torque sensor), possibly unfinished; AprilTag for the initial object pose. Not human video.
- **Extraction and action mapping:** Free-space part encoded as a DMP until contact is detected from the wrench; contact part segmented by twist direction into screw motion primitives; executed with 6-D admittance pose correction and 1-D admittance speed regulation, spiral search when needed; reverse skill by negating twists.
- **Tasks and numbers:** 5 trials per task: complete demonstrations 20/20 forward and 20/20 reverse (DMP 15/20, 14/20); unfinished demonstrations 18/20 forward (DMP 2/20), 18/20 reverse; screw driving from an unfinished demonstration 3/5. Clearances: peg about 1 mm, lock <0.5 mm, screw about 1 mm.
- **Embodiment gap and force:** No embodiment gap (kinesthetic). Force is central: contact onset/release detection and admittance correction from the wrist wrench.
- **Limitations:** Execution speed not optimised; screw-driving failures from initial pose error and pitch deviation when stitching regrasps; extrapolates observed phases only; task-dependent thresholds.

### EgoTac: In-the-wild Tactile Prediction from Egocentric Vision
- **Who / where:** Wenkang Zhang et al., 2026. NeurIPS 2026. arXiv:2608.15060. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2608.15060).
- **Links:** project: https://egotac.github.io/
- **Summary:** Recovers hand contact force from egocentric video at scale. Evidence that the 'missing force' of human video is being addressed by prediction, so far for the human hand and not yet shown to improve a robot assembly policy. Only the abstract page was read.
- **Input:** Over 5.7M paired egocentric image - tactile samples (continuous force and binary contact) for training; at test time egocentric human video only.
- **Extraction and action mapping:** Predicts tactile information (force and contact) directly from egocentric video; no robot execution described in the abstract.
- **Tasks and numbers:** In-domain average force error below 0.06 N; out-of-domain contact prediction better than the previous best contact estimator; zero-shot prediction on unconstrained video; performance grows with data amount and diversity.
- **Embodiment gap and force:** Targets the missing force channel of human video by learned prediction from vision.
- **Limitations:** not confirmed from the pages opened

## B. Human video -> simulation -> RL (real-to-sim-to-real)

### Video2Sim2Real: Full-Stack Autonomous Dexterous Skill Acquisition from a Single Human Video
- **Who / where:** Yunhai Han et al., 2026. arXiv preprint. arXiv:2606.08828. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2606.08828).
- **Links:** project: https://video2sim2real.github.io/
- **Summary:** Full pipeline from a single RGB-D human video to a real dexterous policy with no CAD: SAM 3D reconstructs object meshes, the video gives keyframes, and imitation + residual RL in simulation produce the policy. Reports 95.7% average real success on seven everyday tasks, none of which is an insertion or assembly task.
- **Input:** One RGB-D human video per task from a single fixed RealSense D455 (same camera at robot inference) plus a reference RGB-D scene image and calibration. No robot data, no CAD.
- **Extraction and action mapping:** Gemini scene parsing, SAM3 segmentation, SAM 3D Objects image-to-mesh + initial pose, CoTracker 2D points lifted with depth for object motion, HaMeR hand keypoints retargeted with Mink IK. Keyframes (contact / interaction / detachment) detected from object motion; robot hand poses optimised at keyframes (Lightning Grasp) and used as IK anchors. Sim-to-real is split: an imitation policy handles geometry (object point cloud -> keyframe hand pose) and a residual PPO policy handles physics (finger residuals) in IsaacGym. Kinova Gen3 + 16-DoF LEAP hand.
- **Tasks and numbers:** Real, 10 trials each under object-pose variation: apple 10/10, peach 9/10, steak seasoning 10/10, toy 8/10, tissue-box handover 10/10, book passing 10/10, tray 10/10 (avg 95.7%; a FoundationPose-based baseline 15.7%). Sim refinement average 91.4% vs best baseline 52.9% (residual RL with auxiliary rewards). No insertion / assembly task; no mm/deg precision (randomisation +-5 cm, +-10 deg).
- **Embodiment gap and force:** Does not trust the retargeted trajectory: only object-centric keyframes are kept and robot configurations are re-optimised there. Physics gap handled by residual RL under randomised mesh scale, mass, friction, gains. Force not addressed (tactile named as future work).
- **Limitations:** Refinement only at sparse keyframes (not suited to continuous in-hand motion); keyframe detection is heuristic (may limit long-horizon tasks); non-articulated objects only. No code release stated.

### ConCent: Contact-Centric Real-to-Sim-to-Real Learning from One Demonstration
- **Who / where:** Heecheol Kim et al., 2026. arXiv preprint. arXiv:2606.30268. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2606.30268).
- **Summary:** Shows that reconstruction without CAD (3DGS from phone images) is not accurate enough for a 2 mm-clearance insertion until the contact geometry itself is optimised against the demonstrated motion (20% -> 80%). The demonstration is a robot demonstration, so the human-to-robot gap is not addressed.
- **Input:** One RGB-D demonstration with recorded robot actions (robot-executed, not human video) plus about 100 multi-view phone images per object for a 3D Gaussian Splatting model. No CAD.
- **Extraction and action mapping:** Object point tracks (SAM2 + TAPIR); contact geometry represented as sphere primitives sampled from the 3DGS model and optimised (evolution strategy, Chamfer distance) so that the simulator (MuJoCo/Brax) reproduces the demonstrated object motion; the contact-event sequence read from the replay is used as the RL reward (PPO, delta-joint + gripper). The RL policy is distilled into a VLA (FLOWER) through a hybrid 3DGS renderer.
- **Tasks and numbers:** One task: shape-sorter insertion, 40 mm block into 42 mm hole (about 2 mm clearance per side). Real success 16/20 (80%); without contact-geometry optimisation 4/20; hand-designed reward 10/20; unconstrained RL 6/20. Simulated block position error 13.1 mm -> 9.1 mm after contact-geometry optimisation.
- **Embodiment gap and force:** Same robot in demo and deployment (no human-robot gap). Dynamics gap handled by fitting contact geometry to the observed motion; visual gap by 3DGS rendering + distillation. Force not used.
- **Limitations:** Only single rigid-body insertion with a parallel gripper evaluated; multi-step assembly, deformables and multi-finger hands untested; contact-geometry optimisation and VLA distillation are costly. No code release stated.

### Crossing the Human-Robot Embodiment Gap with Sim-to-Real RL using One Human Demonstration (Human2Sim2Robot)
- **Who / where:** Tyler Ga Wei Lum et al., 2025. CoRL 2025. arXiv:2504.12609. Relevance 3. Venue verified: yes (https://human2sim2robot.github.io/).
- **Links:** project: https://human2sim2robot.github.io/; code: https://github.com/tylerlum/human2sim2robot
- **Summary:** Seminal formulation of 'video gives the object trajectory, RL gives the contacts': one RGB-D human video defines an object-centric reward and an initial hand pose, and simulation RL produces a real dexterous policy without any robot data. Replaying or cloning the retargeted human motion fails on most tasks (0-50%).
- **Input:** One RGB-D video of a human doing the task. No teleoperation, no wearables, no robot data. (Object mesh source not stated on the pages opened.)
- **Extraction and action mapping:** Two things only are taken from the video: (1) the object 6D pose trajectory, used as an embodiment-agnostic dense reward for RL in simulation; (2) the pre-manipulation hand pose, used to initialise and guide exploration. The human hand motion after contact is discarded. Policy trained by RL in simulation and transferred zero-shot to a real dexterous hand-arm.
- **Tasks and numbers:** Real success: plate lift onto rack 60% (replay 0%, object-aware replay 0%, Diffusion Policy BC 0%), pitcher pour 100% (30/50/40%), snackbox push 100%, pivot 100%, push-pivot 100% (40/70/20%), plate push 100%, multi-step plate pivot-lift-rack 86.6% (0/33.3/0%). Abstract: >55% over object-aware replay and >68% over imitation learning. No insertion / assembly task; no mm/deg precision.
- **Embodiment gap and force:** Embodiment gap crossed by RL: the robot finds its own contact strategy that reproduces the object motion; forces come from simulated physics, not from the video.
- **Limitations:** Not stated on the pages opened (abstract and project page). Lowest success on the plate-in-rack task (60%).

### X-Sim: Cross-Embodiment Learning via Real-to-Sim-to-Real
- **Who / where:** Prithwish Dan et al., 2025. CoRL 2025 (oral). arXiv:2505.07096. Relevance 3. Venue verified: yes (https://portal-cornell.github.io/X-Sim/).
- **Links:** project: https://portal-cornell.github.io/X-Sim/; code: https://github.com/portal-cornell/X-Sim
- **Summary:** Real-to-sim-to-real from a single RGB-D human video with a parallel-gripper arm: the object trajectory is the only thing transferred, RL in a reconstructed simulation produces actions, and an image policy is distilled. Matches behaviour cloning with ten times less collection time, on tasks that are mostly pick-and-place.
- **Input:** One RGB-D human video per task (ZED 2 stereo camera, about 20 s), a phone scan of each object (Polycam, <1 min) and a multi-view scene scan (2D Gaussian Splatting, <2 min). No robot teleoperation data; 10 real rollouts for optional online calibration.
- **Extraction and action mapping:** FoundationPose tracks objects using the scanned mesh; the object trajectory defines an object-centric reward (approach + goal tracking); privileged-state PPO in ManiSkill; 500 rendered rollouts per task distilled into an image-conditioned Diffusion Policy (7-D delta end-effector actions); InfoNCE alignment of real and simulated image embeddings at deployment. Franka arm with parallel gripper.
- **Tasks and numbers:** Five tasks in two environments: mustard place, corn in basket, shoe on rack, letter arrange (non-prehensile), mug insert (handle onto holder). About +30% average task progress over hand-tracking and sim-to-real baselines; letter arrange 83.3% vs 43.3% (Human2Sim2Robot, state-based); mustard place 90% with about 1 min of human video vs 70% for BC with 10 min of teleoperation; calibration +13% on mug insert. No bimanual or long-horizon task; no precision numbers.
- **Embodiment gap and force:** No retargeting of human motion at all: only object motion is transferred and RL finds robot-feasible motion. Physics parameters are simulator defaults (not identified); force/tactile not discussed.
- **Limitations:** Needs object meshes (scans) for tracking and an explicit 3D scan of the environment; rigid objects only; default physics parameters; approximate knowledge of the test camera viewpoint; applying it to in-the-wild internet video is stated as open.

### Real2Gym: Building Gyms from Videos, Bringing Skills to Robots
- **Who / where:** Kerui Ren et al., 2026. arXiv preprint. arXiv:2609.37089. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2609.37089).
- **Links:** project: https://real2gym.github.io/
- **Summary:** Builds an interactive simulation from one RGB video with image-to-3D generation and lets an LLM agent develop the robot skill there. Authors state that the code-level policy is not reactive enough for highly constrained manipulation.
- **Input:** Raw RGB video only: egocentric human video (EgoDex) or robot video (DROID); 12 scenes each for evaluation; one human demonstration video per real scenario. Single-view (MoGe-3) or multi-view (Pi3X) geometry. No robot data.
- **Extraction and action mapping:** Objects segmented (SAM2) and rebuilt as generated editable geometry, scene aligned by reprojection and instantiated in MuJoCo + Blender. Action is not learned by RL: an LLM agent writes code (goto_pose / open / close with SAM3 + Contact-GraspNet) and accumulates skills from simulated execution feedback. Franka + Robotiq 2F-85.
- **Tasks and numbers:** Sim success 0.92 (DROID scenes) / 0.92 (EgoDex scenes) with skills. Real, 10 trials: toast bread 1.0, cup in microwave + close door 1.0, hang mug 1.0, place plate on shelf (described as tight-tolerance grasp-and-insert) 1.0. A bimanual EgoDex assembly scene (wheels, nut, bolt) is reported in an appendix where the method did not pass the full criteria. No mm/deg numbers.
- **Embodiment gap and force:** Human motion is only a reference; robot behaviour is generated and checked in physics simulation (grasp retention, release). Force not modelled.
- **Limitations:** Multi-view misalignment in reconstruction; coarse stage-level code lacks the fine reactivity needed for highly constrained manipulation; parallel-gripper Franka only. No code release stated.

### Dex-One2Many: Learning Dexterous Manipulation from a Single Human Demonstration
- **Who / where:** Jusuk Lee et al., 2026. arXiv preprint. arXiv:2610.12470. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2610.12470).
- **Links:** project: https://dex-one2many.github.io/
- **Summary:** Uses a single human video only as a task specification (stage graph), reconstructs objects with SAM 3D, and learns multi-stage dexterous skills by large-scale RL. Authors name reconstruction geometry mismatch and pose noise as what limits contact-rich performance.
- **Input:** One human RGB video per task (640x480). No robot demonstrations or real training data.
- **Extraction and action mapping:** A VLM turns the video into a stage-wise scene graph; object meshes from SAM 3.1 + SAM 3D Objects (some CAD); the video motion itself is not used as guidance: the graph supplies predicates, reset states and dense rewards, and PPO learns the behaviour (49,152 parallel environments needed for >90%); a QP controller maps palm/fingertip velocities to joints. UR3 + 20-DoF Wuji hand; four embodiments in simulation.
- **Tasks and numbers:** Five multi-stage tasks (5-7 stages): doll, can, stamp, hammer, sweep. Real unseen configurations 60-85% (Do as I Do and CHORD <=15%); sim 85-100%; 71-point gap to baselines on unseen configurations. No insertion/assembly-specific or bimanual task; no mm/deg precision.
- **Embodiment gap and force:** Embodiment handled by a hand-agnostic stage graph + per-hand grasp set; force-closure reward and domain randomisation; no force sensing on the real robot.
- **Limitations:** Sim-to-real gap remains because deployment relies on estimated 6D object poses; pose noise and geometry mismatch hurt contact-rich performance; only rigid objects reconstructed. No code release stated.

### From Human Videos to Bimanual Dexterous Manipulation Data: Confidence-Guided RL Refinement of Video Priors (PriDex)
- **Who / where:** Yanghong Liu et al., 2026. arXiv preprint. arXiv:2611.21908. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2611.21908).
- **Summary:** Addresses the unreliability of object tracking under occlusion by weighting the object-trajectory prior and the bimanual wrist prior with a confidence. Includes a bimanual unscrewing task. Only the abstract page was read.
- **Input:** Human videos of bimanual tasks (details of camera and amount not on the abstract page).
- **Extraction and action mapping:** Human-object interaction guides selection among geometry-based robot grasp candidates; RL in simulation refines motion using the object trajectory as the main reference and the relative wrist trajectories of both hands as an additional reference; the two are weighted by object-motion confidence (more wrist guidance when object tracking is unreliable). RL rollouts become demonstrations for a vision-based diffusion policy.
- **Tasks and numbers:** Four bimanual tasks: pouring, sweeping into a dustpan, bottle-cap unscrewing, plate cleaning; evaluated for simulated data generation and downstream visuomotor policy learning (numbers not in the abstract).
- **Embodiment gap and force:** Behaviour is regenerated for the robot embodiment by RL under kinematic and physical constraints rather than retargeted. Force not mentioned in the abstract.
- **Limitations:** not confirmed from the pages opened

### Real2Render2Real: Scaling Robot Data Without Dynamics Simulation or Robot Hardware
- **Who / where:** Justin Yu et al., 2025. CoRL 2025 (PMLR 305:547-577). arXiv:2505.09601. Relevance 2. Venue verified: yes (https://proceedings.mlr.press/v305/yu25a.html).
- **Links:** project: https://real2render2real.com; code: https://github.com/uynitsuj/real2render2real
- **Summary:** Generates large robot datasets from one human video and phone scans by rendering only, with physics switched off. Useful as evidence that reconstructed assets were judged too inaccurate for simulated contact, and that kinematic data suffices for non-contact-rich tasks.
- **Input:** A smartphone scan of each object and a single monocular human demonstration video. No robot hardware, no teleoperation.
- **Extraction and action mapping:** 3D Gaussian Splatting assets for rigid and articulated objects; 6-DoF object (part) motion tracked from the human video; thousands of robot demonstrations are rendered in IsaacLab with collision computation turned off (kinematic object motion, robot placed by IK and grasp sampling), with randomised object placement, to train pi0-FAST and Diffusion Policy.
- **Tasks and numbers:** 1050 physical evaluations over 5 tasks; policies trained on data generated from one human demonstration match policies trained on 150 teleoperated demonstrations; data generated in 1/27 of the time. Per-task rates only in a plot.
- **Embodiment gap and force:** Object-centric: only object motion is transferred; robot motion is synthesised. Dynamics are deliberately not simulated because imperfect real-to-sim assets made gripper-object interaction diverge (interpenetration, unrealistic collisions). No force.
- **Limitations:** No dynamics simulation, so contact-rich behaviour cannot be generated; relies on object scans; (per project page) gripper-object contact with reconstructed assets was the reason simulation was dropped.

### Reconciling Reality through Simulation: A Real-to-Sim-to-Real Approach for Robust Manipulation (RialTo)
- **Who / where:** Marcel Torne et al., 2024. RSS 2024. arXiv:2403.03949. Relevance 2. Venue verified: yes (https://real-to-sim-to-real.github.io/RialTo/).
- **Links:** project: https://real-to-sim-to-real.github.io/RialTo/; code: https://github.com/real-to-sim-to-real/RialToPolicyLearning
- **Summary:** Seminal real-to-sim-to-real work: a digital twin of the user's scene is used to make an imitation policy robust by RL in simulation. Starts from robot demonstrations rather than human video.
- **Input:** A scan of the real scene turned into a digital twin through a GUI, plus a small number of real teleoperated robot demonstrations (not human video).
- **Extraction and action mapping:** 'Inverse distillation' transfers the real demonstrations into the simulated twin; RL fine-tuning in simulation under randomised object poses, disturbances and distractors; distilled back to a real point-cloud policy.
- **Tasks and numbers:** Eight real tasks (plate on rack, mug on shelf, book on shelf, open toaster, cup in trash, open drawer, ...); over 67% improvement in policy robustness compared with imitation only.
- **Embodiment gap and force:** Robot demonstrations, so no embodiment gap. Force not used.
- **Limitations:** Not stated on the pages opened. Requires scene scanning and manual articulation of the twin; teleoperated demonstrations still needed.

## C. Reconstruct-and-retarget: human video -> robot demonstrations

### Dexterous Manipulation Policies from RGB Human Videos via 3D Hand-Object Trajectory Reconstruction (VideoManip)
- **Who / where:** Hongyi Chen et al., 2026. arXiv preprint. arXiv:2602.09013. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2602.09013).
- **Links:** project: https://videomanip.github.io
- **Summary:** RGB-only, mesh-free (image-to-3D) reconstruction of hand and object trajectories that are turned into robot demonstrations and augmented with DemoGen. The contact-heaviest task (screwing a bulb) reaches only 4/10, and the authors name compounding perception error and missing force awareness as the limits.
- **Input:** Monocular RGB video from a static (mostly near-egocentric) camera, both calibrated in-scene videos and uncalibrated in-the-wild videos; one human video per manipulation task (7 tasks), 20-30 videos for grasping. No robot data, no depth sensor, no pre-scanned meshes.
- **Extraction and action mapping:** MoGe-2 metric depth/intrinsics, SAM 2 masks, image-to-mesh (MeshyAI) with scale estimated by GPT-4.1 and refined against FoundationPose render error, FoundationPose object pose, HaMeR hands with depth correction, GeoCalib gravity alignment, ContactOpt contact refinement, AnyTeleop-style keypoint retargeting. DemoGen then synthesises up to 1000 spatially randomised demonstrations and a 3D Diffusion Policy is trained. LEAP hand on xArm7; IsaacGym for grasp evaluation.
- **Tasks and numbers:** Real, 10 trials: pour tea 8/10 (in-scene) and 7/10 (in-the-wild), close drawer 9/10, pick-place can 5/10, hang hat 6/10, screw bulb 4/10, move Jenga box 5/10; average 62.86%, +15.87 points over retargeting baselines. Sim grasping 70.25% over 20 objects (30.7% without contact optimisation). Without gravity calibration pour tea drops to 0%. No mm/deg precision; no insertion/assembly/bimanual task.
- **Embodiment gap and force:** Kinematic retargeting + contact optimisation; point-cloud policy reduces the visual gap. No force modelling; authors report grasps that were kinematically plausible but failed force closure.
- **Limitations:** Errors compound across the chain of 3D vision models; assumes static camera; internet video not used (near-egocentric recordings chosen to filter errors); object tracking under robot-hand occlusion; only 10 trials per task. No code released.

### DexFaith: Faithful Dexterous Replay from Monocular Videos via Metric Anchoring and Replay Verification
- **Who / where:** Ruitong Tian et al., 2026. arXiv preprint. arXiv:2612.01407. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2612.01407).
- **Summary:** Quantifies how accurate monocular hand-object reconstruction really is when replayed on a robot hand, on public datasets (DexYCB, HO-Cap): centimetre-level object errors, and only 2.7% of clips replay within 3 cm / 30 deg. Demonstrates that 'success' rules in earlier work hide large deviations from the video.
- **Input:** Single-view monocular RGB video of a hand manipulating a rigid object plus the object mesh (dataset mesh, or SAM 3D mesh in the supplement). Evaluated on public data: 64 + 224 DexYCB clips and 60 HO-Cap clips. No robot data.
- **Extraction and action mapping:** WiLoR hand, FoundationPose object pose, SAM 2 masks, MoGe-2 intrinsics with a fitted focal correction (1.083); object depth optimised from silhouette overlap ('metric anchoring'); ContactOpt grasp refinement and up to eight alternative robot grasps; candidates are executed in MuJoCo with a floating XHand and the replay closest to the anchored trajectory is returned. Needs a metric object mesh and a simulator.
- **Tasks and numbers:** Replay faithful within 10 cm / 0.5 rad: 33.5% (224 clips); within 3 cm / 30 deg: 2.7%. Baselines: learned prior 12.9-16.5%, SPIDER 3.1% (58.5% under its own success rule), kinematic retargeting <=0.4%. With ground-truth scene 90.6%. Median object position error 11.4 cm -> 7.7 cm; object depth error along the camera ray 8.6 -> 4.1 cm; a 16% focal-length error collapses faithful success to 1.6%.
- **Embodiment gap and force:** Alternative robot grasps are synthesised and selected by simulated execution rather than copying finger poses. No real force; simulated wrist force/torque bounded (20 N, 2 N m).
- **Limitations:** Most failures come from monocular reconstruction, mainly object orientation (27 of 33 failed scenes); gap is in reconstruction not in replay; lift-and-hold clips only. No code release stated.

### Do as I Do: Dexterous Manipulation Data from Everyday Human Videos
- **Who / where:** Bhawna Paliwal et al., 2026. arXiv preprint. arXiv:2606.19333. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2606.19333).
- **Links:** project: https://do-as-i-do.com/
- **Summary:** The most complete 'internet video to dexterous robot data' pipeline so far, fully mesh-free through SAM 3D. Its own numbers show the yield and precision of in-the-wild video today: 4% of web clips survive quality checks and object error after physics refinement is about 5 cm / 0.28 rad.
- **Input:** Monocular RGB videos of hand-object interaction from internet, egocentric, exocentric and generated sources; 500 human-verified trajectories (53% internet, 31% egocentric, 16% generated); 150-video in-the-wild benchmark. No robot data.
- **Extraction and action mapping:** HaWoR hands; SAM 3 masks, MoGe depth/intrinsics, SAM 3D object mesh; SAM 3D repurposed as an object tracker by guided diffusion (shape fixed, pose guided frame to frame); near-metric scale and gravity alignment (GeoCalib); kinematic retargeting (mink) then sampling-based, dynamics-aware optimisation in MuJoCo Warp (builds on SPIDER; not RL). Bimanual UR3e + 22-DoF Sharpa Wave hands.
- **Tasks and numbers:** Retargeting success (object within 0.1 m and 0.5 rad): in-the-wild 25% (SPIDER) -> 71%; OakInk2 72% -> 81%; position error 0.08 -> 0.05 m (wild), 0.03 m (OakInk2); rotation error 0.28 rad (wild), 0.15 rad (OakInk2). Object tracking preferred over FoundationPose by raters 67% vs 18%. Of 2,000 clips from 100DOH only 83 (4%) passed reconstruction quality checks. Ten real tasks (whisking, pouring, hammering ...) shown without success rates. No insertion/assembly.
- **Embodiment gap and force:** Fingertip-matching retargeting, then physics sampling supplies the contacts and forces missing from the kinematic signal; robustness terms for noisy references (object held during warm-up, force perturbations).
- **Limitations:** Rigid objects and semi-accurate monocular metric depth assumed; contact cannot be told from occlusion in monocular video; only the hand and one object are reconstructed (no scene, no articulation); simulator dynamics cap real performance. No code release stated.

### C2Dex: Contact-Consistent Reconstruction and Retargeting for Dexterous Manipulation from Monocular Video
- **Who / where:** Jie Ren et al., 2026. arXiv preprint (submitted to RA-L). arXiv:2608.07045. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2608.07045).
- **Links:** project: https://k-jie.github.io/C2Dex/
- **Summary:** Monocular video to dexterous hand trajectories with explicit contact consistency and mesh-free object reconstruction (SAM 3D). Success is defined at 10 cm / 0.5-1.0 rad and real-robot results are qualitative.
- **Input:** Monocular RGB video, single camera. Benchmarks: 45 DexYCB + 30 TACO sequences; 24 own videos over 8 tasks for real replay. No robot data.
- **Extraction and action mapping:** Dyn-HaMR hands, SAM 3D object mesh, ProxyPose 6D object pose; frame-wise contacts from silhouette overlap + ray casting, clustered into stable contact points on the object; retargeting with stable-contact and Laplacian interaction terms, then residual RL (PPO, ManipTrans framework) in Isaac Gym. Inspire hand; real replay on Unitree G1.
- **Tasks and numbers:** End-to-end success (object within 0.10 m and 1.0 rad / 0.5 rad): DexYCB 57.8% / 55.6% (Do As I Do 17.8% / 6.7%, DexImit 11.1%); TACO 26.7% / 23.3%. Retargeting contact error 11.9 mm, alignment 18.1 deg, penetration 4.0 mm (best baseline 16.5 mm, 34.9 deg, 22.9 mm). Real-world tasks shown qualitatively only.
- **Embodiment gap and force:** Transfers object-side contact points instead of absolute keypoints; residual RL in simulation. Force/tactile not mentioned.
- **Limitations:** Contact extraction unreliable under heavy occlusion or extreme viewpoints; assumes accurate object pose; no finger gaiting. No code release stated.

### EgoMatrix: Physically Faithful Dexterous Robot Demonstrations from Egocentric Human Videos
- **Who / where:** Ziheng Wang et al., 2026. arXiv preprint. arXiv:2610.18822. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2610.18822).
- **Links:** project: https://spikew726.github.io/EgoMatrix/
- **Summary:** Bimanual dexterous demonstrations from egocentric RGB video with mesh-free reconstruction, evaluated on public hand-object datasets. Reports the reconstruction accuracy that such pipelines reach today: 2.5-3.4 cm object trajectory error and about 2 cm hand joint error.
- **Input:** Monocular egocentric RGB human video. Evaluated on public TACO (37 demos) and OakInk2 (14 demos) plus 11 self-collected videos. No robot data.
- **Extraction and action mapping:** SAM 3.1 masks, SAM 3D object meshes scaled by scene-scale estimate, MoGe-3 depth, HaWoR hands, FoundationPose + SpatialTracker object pose, HACO contact, multi-start pose and local contact refinement; keypoint retargeting then joint bimanual RL tracking (ManipTrans framework, PPO, Isaac Lab). Two UR5e + XHand.
- **Tasks and numbers:** End-to-end transfer success 54.84% (34/62) vs Do As I Do 14.52% and DexImit 12.90%; TACO screwdriver/box group 45.45%; bimanual 'rearrange tableware' 50%. Reconstruction: object Chamfer 0.56-0.57 cm, hand MPJPE 20-23 mm, object trajectory error (ATE) 2.5-3.4 cm.
- **Embodiment gap and force:** Keypoint retargeting followed by RL tracking with contact and power rewards; force not recovered from video.
- **Limitations:** Multi-stage pipeline with per-demonstration compute; monocular depth and occlusion ambiguity; usefulness of the generated demonstrations for policy training not evaluated. No code release stated.

### DexImit: Learning Bimanual Dexterous Manipulation from Monocular Human Videos
- **Who / where:** Juncheng Mu et al., 2026. arXiv preprint. arXiv:2602.10105. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2602.10105).
- **Links:** project: https://mujc2021.github.io/deximit/
- **Summary:** Turns monocular (including generated) human video into bimanual dexterous robot data by reconstructing hand-object interaction and re-synthesising robot grasps and motion per sub-task. Used as a baseline by later work (C2Dex, EgoMatrix), where it reaches 0-13% under stricter fidelity criteria.
- **Input:** Monocular RGB human videos from arbitrary viewpoints (internet, self-captured, or generated by Wan2.2 / Veo3); no depth or camera parameters; no robot data.
- **Extraction and action mapping:** Qwen3-VL task understanding and sub-task decomposition with bimanual scheduling, Grounded SAM2, SpatialTracker v2 depth scaled by hand-size prior, WiLoR hands, SAM3D object meshes, FoundationPose-variant tracking. Robot trajectories are generated, not retargeted: force-closure grasp synthesis (BODex) ranked by distance to the human hand, simulated stability check, end-effector motion from key-frame object poses + planning; then data augmentation. Two UR5e + XHand.
- **Tasks and numbers:** Sim success: put cup 100, grapefruit 100, fruits 100, pour 100, pot 78, stack cups 52 (RIGVid / DexMan fail on the last two). Reconstruction pipeline success 82% in its best setting. Real: four zero-shot tasks (place apple, potato & pepper, pot, pour water), numbers only in a figure. Long-horizon (make beverage, cook) shown qualitatively. No insertion/assembly; no precision numbers.
- **Embodiment gap and force:** Human finger motion is not copied; robot grasps are synthesised with force-closure constraints. No force sensing.
- **Limitations:** Errors propagate through sequential modules and make part of the data unusable; cannot handle complex in-hand manipulation; no deformable or articulated objects. No code release stated.

### EgoAERO: Learning Dexterous Manipulation from a Single Egocentric Video without Object Assets
- **Who / where:** Yichen Niu et al., 2026. arXiv preprint. arXiv:2606.08057. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2606.08057).
- **Summary:** Claims asset-free reconstruction from one egocentric RGB-D video reaches the same downstream success as CAD-based annotation on HOI4D, at a 3 cm / 30 deg success threshold. Real-robot evidence is qualitative.
- **Input:** One egocentric RGB-D human demonstration per task from a head-mounted camera; new dataset EgoDex-R (4.3M RGB-D frames, 5,600 sequences, >1,000 objects). No object assets, no robot data.
- **Extraction and action mapping:** HaWoR hands with depth-corrected translation; asset-free object tracking: RANSAC coarse pose, key-frame pose graph, online neural SDF mesh refined with SAM3D; RGB-D SLAM compensates ego-motion; adaptive contact optimisation; two-stage residual RL in Isaac Gym (track hand reference, then object/contact residual). Unitree G1 + Inspire hand.
- **Tasks and numbers:** Sim, EgoDex-R: success 49.5% (hand pose only 9.8%), object error 9.7 deg / 0.82 cm on successful rollouts. HOI4D: 44.7% vs 43.3% with CAD-based ground-truth annotations, object error 10.9 deg / 0.68 cm. Success thresholds 30 deg / 3 cm. Real-world results qualitative only. Single hand; no insertion/assembly.
- **Embodiment gap and force:** Kinematic retargeting + residual RL with simulated contact rewards. No real force handling.
- **Limitations:** Single hand; degrades under severe occlusion, reflective objects, fast motion; per-task simulation training. No code or project page listed.

### ManipTrans: Efficient Dexterous Bimanual Manipulation Transfer via Residual Learning
- **Who / where:** Kailin Li et al., 2025. CVPR 2025. arXiv:2503.21860. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2503.21860).
- **Summary:** Residual-learning framework that later video pipelines (C2Dex, EgoMatrix) use to make reconstructed trajectories physically executable. Only the abstract page was read.
- **Input:** Human bimanual hand-object motion data (motion-capture style datasets), not raw video.
- **Extraction and action mapping:** Two stages in simulation: a general hand-motion imitator, then a residual module fine-tuned under interaction constraints so that the object motion is reproduced.
- **Tasks and numbers:** Higher success, fidelity and efficiency than prior transfer methods; DexManipNet dataset of 3.3K robot episodes including pen capping and bottle unscrewing.
- **Embodiment gap and force:** Residual policy in simulation corrects the retargeted motion so that contacts are physically valid.
- **Limitations:** not confirmed from the pages opened

## D. Human hand data -> gripper / end-effector policy (with or without robot data)

### HumanEgo: Zero-Shot Robot Learning from Minutes of Human Egocentric Videos
- **Who / where:** Zhi (Leo) Wang et al., 2026. arXiv preprint. arXiv:2605.24934. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2605.24934).
- **Links:** project: https://humanego-ai.github.io/; code: https://github.com/TX-Leo/HumanEgo
- **Summary:** Bimanual parallel-gripper policies from 30 minutes of egocentric human video with no robot data, beating equal-time teleoperation by 41 points. The authors themselves put the precision ceiling of this route at about 1 cm and name RL or simulation fine-tuning as what is needed below that.
- **Input:** Project Aria Gen1 glasses (SLAM + stereo hand tracking); 30 min of human video per task (15 min also tested). No robot data, no internet-scale pre-training.
- **Extraction and action mapping:** Aria hand keypoints; thumb-index pair treated as a virtual parallel gripper (pose + grasp scalar); objects by Grounding DINO + SAM2 + CoTracker3 with triangulation, orientation by Orient-Anything V2; arm inpainted and virtual gripper + object keypoints rendered; entity-relative 'interaction-centric tokens'; flow-matching transformer policy with auxiliary objectives outputs bimanual actions. Bimanual Trossen WidowX; also Franka and UR10. No meshes, no simulator.
- **Tasks and numbers:** Average 92.5% with 30 min (75% with 15 min): serve bread, downstack cups (long-horizon, about 1 cm tolerance) 87.5%, water flowers (bimanual) 95%, adjust table (three crank revolutions). Five zero-shot human-video baselines (EgoZero, Point Policy, ZeroMimic, Track2Act, SPOT) 1.9-45%; ACT with 30 min teleoperation 51.2%. Authors state few-shot learning plateaus at about 1 cm precision.
- **Embodiment gap and force:** Visual gap by inpainting + rendered gripper keypoints; kinematic gap by hand-object relative representation. No force or tactile information.
- **Limitations:** Depends on Aria stereo hand tracking (monocular substitutes sharply reduce real success); quasi-static scene assumed (no in-hand reorientation, slip, re-grasp); parallel grippers only; perception failures cascade; authors state that sub-centimetre precision on contact-rich tasks will likely need RL refinement or simulation fine-tuning.

### Phantom: Training Robots Without Robots Using Only Human Videos
- **Who / where:** Marion Lepert et al., 2025. CoRL 2025. arXiv:2503.00779. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2503.00779).
- **Links:** project: https://phantom-human-videos.github.io; code: https://github.com/MarionLepert/phantom
- **Summary:** Reference method for the team's setting (bare hand, RGB-D, HaMeR, parallel gripper, no robot data): edit human video so it looks like robot data and train a standard policy. Reaches 0.4-0.9 on coarse tasks with 250-350 demonstrations each, and is the baseline that later work shows failing on insertion.
- **Input:** Third-person RGB-D camera, bare hand; 250-350 human demonstrations per task (950 for one out-of-distribution task); no robot data at all. Deployment camera must have known extrinsics and a similar viewpoint.
- **Extraction and action mapping:** HaMeR hand mesh per frame, refined in absolute position by ICP against the depth point cloud of the SAM2-segmented hand; gripper position = midpoint of thumb and index tips, orientation from a plane fitted to thumb/index keypoints, opening from thumb-index distance (lowest 20% of each trajectory forced to closed). The human arm is inpainted and a rendered robot overlaid (depth decides occlusion); an imitation policy is trained on the edited data and deployed zero-shot with the virtual robot overlaid on real observations. Franka and Kinova Gen3 + Robotiq gripper. No object meshes, no simulator.
- **Tasks and numbers:** Success (hand-inpaint variant, 25 rollouts): pick/place book 0.92, stack cups 0.72 (cups differ in diameter by 1.5 cm), tie rope 0.64, rotate box 0.72, grasp brush 0.88, sweep 0.40-0.80; new scenes 0.64-0.84. Baselines without data editing 0.0. In later controlled comparisons: insertion 7.8% (H2RBench); far below DUO Policy on fine tasks.
- **Embodiment gap and force:** Visual gap closed by data editing; action gap by a fixed thumb-index-to-gripper mapping. No force; authors note that fingertip and gripper surface properties differ and change object motion.
- **Limitations:** Bounded by hand-pose estimators that struggle under occlusion; the robot must be able to follow the human's strategy (may collide where the hand did not); pinch grasps only; quasi-static tasks only.

### GHOST: Hierarchical Sub-Goal Policies for Generalizing Robot Manipulation
- **Who / where:** Sriram Krishna et al., 2026. RSS 2026. arXiv:2606.10025. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2606.10025).
- **Links:** project: https://ghost-human-demo.github.io/
- **Summary:** Hierarchy in which human video trains only the sub-goal predictor and robot data trains the controller. Best-performing human-to-robot method in the H2RBench comparison, yet still limited by low-level control precision and hand-pose noise.
- **Input:** Multi-view RGB-D (two Azure Kinect + wrist RealSense). Human demos 17-50 per task (sub-goals annotated by hand); robot demos 20-50 per task.
- **Extraction and action mapping:** High-level policy predicts the next sub-goal as a distribution over 3D end-effector keypoints (palm, thumb tip, index tip, grasp centre from MANO for humans; gripper points for robots); trained on human and robot data. Low-level goal-conditioned Diffusion Policy trained on robot data only, conditioned on heat-maps of the projected goal. ALOHA right arm.
- **Tasks and numbers:** Success (n=30): mug on table (human data) 63.3% vs DP 13.3%, MimicPlay 28.3%; fold onesie OOD (human data) 56.7%; fold towel (long-horizon, human data) 36.7% vs 16.7%; hammer pin 70% vs 16.7 / 33.3%. On fold towel an oracle high-level policy trained on robot data reaches 90% vs 40% with human data. In H2RBench it is the best method on insertion (34.5%).
- **Embodiment gap and force:** Human data only supplies embodiment-agnostic 3D sub-goals; all low-level control comes from robot data. No force.
- **Limitations:** Depends on hand-pose estimation quality; heuristic/manual sub-goal extraction does not suit continuous skills; performance drops steeply as horizon grows because of the human-robot visual gap. No code listed.

### Object-Mesh-Free Dexterous Robot Demonstrations from Human RGB-D Video and Teleoperation
- **Who / where:** Juyong Hong et al., 2026. Machines (MDPI) 2026, 14, 1303 - not in the top-tier list. https://doi.org/10.3390/machines14111303. Relevance 2. Venue verified: yes (https://doi.org/10.3390/machines14111303).
- **Summary:** Composes bare-hand RGB-D video with a handful of teleoperation logs so that robot-feasible finger commands never have to be inferred from video. Published in an MDPI journal, not a top-tier venue.
- **Input:** Stationary RealSense D455 RGB-D video of a bare hand (20 human episodes per task) + a few teleoperation logs of the same task (5 demonstrations; Manus glove for fingers). (Read from the team's local PDF.)
- **Extraction and action mapping:** Video supplies the metric hand-root trajectory (MANO fit with measured-depth term) and the scene; teleoperation supplies finger position targets, transferred through a temporal alignment of hand-state transitions (PHTA). The human hand is inpainted and the robot rendered with part-aware visibility transfer; no object mesh or pose. N videos x M demonstrations give N x M composed demonstrations. Doosan M0609 + 15-DoF AIDIN hand.
- **Tasks and numbers:** Behaviour cloning, 20 trials: apple in cup 80%, cylinder in box 90%, sweeping 55%, pouring 50% with 5 teleop + 20 human episodes, vs 20%, 45%, 0%, 0% with the 5 teleop demonstrations alone; equals 100 teleop demonstrations on two tasks. Human-only (retargeted fingers) 5-60%.
- **Embodiment gap and force:** Executability gap is not solved from video: finger commands are taken from real teleoperation. Visual gap solved in image space. No force.
- **Limitations:** Stationary camera; object placement varied within about 5 cm only; single training seed; the two sources must show the same task and object; object penetration cannot be checked without an object model. Data on request.

### Masquerade: Learning from In-the-wild Human Videos using Data-Editing
- **Who / where:** Marion Lepert et al., 2026. ICRA 2026. arXiv:2508.09976. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2508.09976).
- **Links:** project: https://masquerade-robot.github.io/
- **Summary:** Extends Phantom's data editing to in-the-wild egocentric video and bimanual robots, but uses the video as pre-training rather than as demonstrations. Only the abstract page was read.
- **Input:** In-the-wild egocentric human videos (675K edited frames) + 50 robot demonstrations per task.
- **Extraction and action mapping:** 3D hand poses estimated, human arms inpainted, a rendered bimanual robot overlaid along the recovered end-effector paths; a visual encoder is pre-trained to predict future 2D robot keypoints on the edited video, and this objective is kept while a diffusion policy head is trained on the robot demonstrations.
- **Tasks and numbers:** Three long-horizon bimanual kitchen tasks, each in three unseen scenes: 5-6x higher success than baselines; both the robot overlay and co-training are necessary; performance grows logarithmically with the amount of edited human video.
- **Embodiment gap and force:** Visual gap by overlaying a robot; in-the-wild video is used only for representation/auxiliary prediction, actions come from robot data. No force.
- **Limitations:** Not stated on the abstract page; still requires 50 robot demonstrations per task.

### EgoMimic: Scaling Imitation Learning via Egocentric Video
- **Who / where:** Simar Kareer et al., 2025. ICRA 2025 (reported by a search snippet of a Georgia Tech news item and by citing papers; not stated on the arXiv or project page). arXiv:2410.24221. Relevance 2. Venue verified: no (https://arxiv.org/abs/2410.24221).
- **Links:** project: https://egomimic.github.io/; code: https://github.com/SimarKareer/EgoMimic
- **Summary:** Origin of the egocentric co-training line: human hand data and robot data are treated as two embodiments of one policy. Uses 6-DoF low-cost arms and reports that their low redundancy forced a joint-space output head.
- **Input:** Project Aria glasses (cloud SLAM + 3D hand tracking): 60-100 min of human data per task; plus 120-300 min of teleoperated robot data per task on a bimanual rig that also carries Aria glasses as head camera.
- **Extraction and action mapping:** Hand and robot end-effector trajectories expressed in a camera-centred frame, normalised per embodiment, human data slowed 4x; one transformer with a pose head (trained on both) and a joint head (robot only); SAM2 masking of hand/arm. Two 6-DoF ViperX 300 S arms with parallel grippers.
- **Tasks and numbers:** Object-in-bowl score 128 vs ACT 39; laundry 88% vs 55%; groceries 30% vs 22%. 2 h robot + 1 h human scores 128 vs 74 for 3 h robot only (one extra hour of hand data is worth more than one extra hour of robot data).
- **Embodiment gap and force:** Kinematic gap reduced by hardware design (robot built to match human reach, same glasses as sensor) and per-embodiment normalisation. Human data has no gripper signal; grasping is supervised by robot data only. No force.
- **Limitations:** Joint-space head needed because 6-DoF arms have low redundancy and hit singularities; human data lacks gripper information; single-task policies; 40-50 rollouts per task.

### EgoZero: Robot Learning from Smart Glasses
- **Who / where:** Vincent Liu et al., 2025. arXiv preprint (no venue on arXiv or project page). arXiv:2505.20290. Relevance 2. Venue verified: no (https://arxiv.org/abs/2505.20290).
- **Links:** project: https://egozero-robot.github.io; code: https://github.com/vliu15/egozero
- **Summary:** Zero robot data: policies are learned from smart-glasses recordings through a point-based state-action space and run on a parallel-gripper Franka at 70% over seven tasks.
- **Input:** Project Aria smart glasses only; 20 min of human data per task (100 demonstrations); no robot data, no depth sensor, no multi-camera calibration.
- **Extraction and action mapping:** Object points localised by triangulation over the glasses' trajectory; action points from Aria hand pose + a hand estimation model; both form a 3D point state-action space on which a closed-loop transformer policy is trained; deployed zero-shot on a Franka with parallel gripper (iPhone camera at inference).
- **Tasks and numbers:** Seven tasks, 15 trials each: open oven 13, pick bread 11, sweep broom 9, erase board 11, sort fruit 10, fold towel 10, insert book 9; average 70%. In HumanEgo's later comparison it is among baselines scoring 1.9-45%.
- **Embodiment gap and force:** Morphology-agnostic 3D point representation for both state and action. No force.
- **Limitations:** No explicit limitation section on the pages opened.

### HuRo: Robotizing Human Videos for Scalable VLA Pretraining
- **Who / where:** Jinho Jeong et al., 2026. CoRL 2026. arXiv:2609.10706. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2609.10706).
- **Links:** project: https://3587jjh.github.io/HuRo
- **Summary:** Phantom/Masquerade-style data editing at pre-training scale. Only the abstract page was read.
- **Input:** Five human-video sources converted into about 630K 'robotized' episodes (142M frames).
- **Extraction and action mapping:** Human videos are turned into robot-aligned observations (robot rendered in) and retargeted action trajectories, then used to pre-train a vision-language-action policy.
- **Tasks and numbers:** Four real tasks: task completion 51.5% -> 80.3% with more robotized data; under out-of-distribution shifts 34.9% -> 72.2%. Pre-training with retargeted actions beats visual-only transfer.
- **Embodiment gap and force:** Visual robotization + action retargeting. No force.
- **Limitations:** not confirmed from the pages opened

### EgoBridge: Domain Adaptation for Generalizable Imitation from Egocentric Human Data
- **Who / where:** Ryan Punamiya et al., 2025. NeurIPS 2025 (also oral at CoRL 2025, per arXiv comments). arXiv:2509.19626. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2509.19626).
- **Links:** project: https://ego-bridge.github.io
- **Summary:** Successor of EgoMimic that adds explicit latent alignment between human and robot data. Only the abstract page was read.
- **Input:** Egocentric human data + robot data (co-training).
- **Extraction and action mapping:** Aligns the policy latent spaces of human and robot data with an optimal-transport discrepancy on joint policy features and actions.
- **Tasks and numbers:** Three real tasks (single-arm and bimanual): +44% absolute success over human-augmented cross-embodiment baselines; generalises to objects, scenes and tasks seen only in human data where baselines fail.
- **Embodiment gap and force:** Embodiment gap treated as a domain-adaptation problem in latent space. No force.
- **Limitations:** not confirmed from the pages opened

### Humanoid Policy ~ Human Policy
- **Who / where:** Ri-Zhao Qiu et al., 2025. CoRL 2025 (PMLR 305:2888-2906). arXiv:2503.13441. Relevance 1. Venue verified: yes (https://proceedings.mlr.press/v305/qiu25a.html).
- **Links:** project: https://human-as-robot.github.io/; code: https://github.com/RogerQi/human-policy
- **Summary:** Treats the human as another humanoid embodiment and co-trains one policy. Only the abstract, project and proceedings pages were read.
- **Input:** PH2D: about 27k egocentric human demonstrations with language (headset app / ZED cameras) + a smaller set of humanoid teleoperation data.
- **Extraction and action mapping:** Human Action Transformer: a shared state-action space for humans and humanoids that is differentiably retargeted to robot actions; co-trained on both. Unitree H1 humanoids.
- **Tasks and numbers:** Human data improves generalisation and robustness with better collection efficiency; few-shot cross-humanoid transfer with 20 robot demonstrations (numbers not in the abstract).
- **Embodiment gap and force:** Unified human-centric state-action space. No force.
- **Limitations:** not confirmed from the pages opened

### MimicPlay: Long-Horizon Imitation Learning by Watching Human Play
- **Who / where:** Chen Wang et al., 2023. CoRL 2023 (oral). arXiv:2302.12422. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2302.12422).
- **Links:** project: https://mimic-play.github.io
- **Summary:** Seminal 'human video for the high-level plan, robot data for the low-level control' hierarchy for long-horizon tasks. Only the abstract page was read.
- **Input:** Video of humans freely interacting with the scene by hand (human play) + a small number of teleoperated robot demonstrations.
- **Extraction and action mapping:** Hierarchical: a high-level latent planner is learned from human play video (hand trajectories); a low-level visuomotor controller is trained on the teleoperated demonstrations and conditioned on the plan.
- **Tasks and numbers:** 14 long-horizon real tasks; outperforms prior imitation learning in success, generalisation and robustness (numbers not in the abstract). In GHOST's comparison: 0-65% vs GHOST 37-98%.
- **Embodiment gap and force:** Human data only informs the plan; robot data supplies control. No force.
- **Limitations:** not confirmed from the pages opened

## E. Benchmarks, co-training and data-value studies

### H2RBench: A Real-to-Sim Benchmark for Evaluating Human-to-Robot Transfer
- **Who / where:** Chuyang Xiao et al., 2026. CoRL 2026. arXiv:2609.24778. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2609.24778).
- **Links:** project: https://davidz2851.github.io/h2rbench.github.io/; code: https://davidz2851.github.io/h2rbench.github.io/
- **Summary:** First public benchmark that compares human-to-robot transfer methods under the same data, in a real-to-sim environment validated against the real robot. The contact-rich insertion task is where all methods fail (best 34.5%), and adding human video can hurt it.
- **Input:** Third-person fixed-camera RGB videos of several human operators (up to 100-300 human demos per task) plus 40-100 robot demos (Franka, GELLO teleoperation / cuRobo in sim). Real scenes reconstructed into Isaac Lab (PolaRiS pipeline with Marble; objects by TRELLIS image-to-3D scaled to real size).
- **Extraction and action mapping:** Benchmark, not a method. Evaluates four human-to-robot methods under identical data: Phantom (robot rendered over the human), Point Policy (shared 3D keypoints), AMPLIFY (latent dynamics from video), GHOST (hierarchical sub-goal planner + low-level controller); XSkill failed; Diffusion Policy as robot-only reference.
- **Tasks and numbers:** Success rate with robot + maximum human demos: pick-and-place 56.7-82.2%, stacking 25.6-76.7%, insertion (ring on peg) Phantom 7.8%, Point Policy 6.7%, AMPLIFY 2.2%, GHOST 34.5%; sequential (blocks into box) 0-38.9%. Sim-vs-real correlation Pearson 0.894. No mm/deg trajectory precision.
- **Embodiment gap and force:** Finding: human demos reliably improve high-level spatial behaviour (transport, placement) but not late-stage precise contact and alignment; insertion often gets worse as human data is added. Phantom's retargeted actions are geometrically imprecise; 3D hand-pose noise limits GHOST.
- **Limitations:** Tabletop rigid objects only; no bimanual, articulated or deformable tasks; controlled third-person cameras only; inherits fidelity limits of current real-to-sim reconstruction. Code and videos on the project site.

### What Matters When Cotraining Robot Manipulation Policies on Everyday Human Videos?
- **Who / where:** Richard Li et al., 2026. arXiv preprint. arXiv:2606.06627. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2606.06627).
- **Links:** project: https://richardrl.github.io/what-matters-cotraining-human-videos/index.html
- **Summary:** Controlled study on the same arm the team uses (PiPER): human-video co-training helps most when robot data is scarce, and the quality of the 3D hand label is a first-order factor (monocular hand estimates lose 17 points to triangulated ones).
- **Input:** Human: 532 EgoExo4D cooking videos (>28 h, 3.0M right-hand frames) with hands triangulated from one ego + 4-5 exo views ('TriHands'). Robot: 6-DoF AgileX PiPER arm with parallel gripper and egocentric RealSense D435i; about 3,000 demonstrations over six tasks (50 per environment, 10 environments per task).
- **Extraction and action mapping:** Hand action = MANO middle-finger proximal joint frame rotated to the robot TCP frame, expressed in the current head frame and normalised; image scale aligned by undistortion and camera placement; co-training with token-level fusion and untied action encoders/decoders.
- **Tasks and numbers:** Human co-training vs robot only: 41.7% vs 12.0% (3 environments), 53.6% vs 32.5% (5), 66.1% vs 53.6% (10). Triangulated hands 41.5% vs monocular HaWoR hands 24.7%; adding noise to hand labels 48.3% -> 30.0% -> 20.0%. Scale-aligned 51.2% vs heavy misalignment 25.0%. TriHands beats EgoDex (19.4%) with about 5x less data. Tasks: pick, stack, pull, reorient, book into shelf slot, pour.
- **Embodiment gap and force:** Shared encoder/decoder cannot fit the human-robot motion gap; embodiment-specific action heads and robot-data up-weighting needed. No force.
- **Limitations:** Authors state the recipe may be less effective on complex tasks because it relies on kinematic retargeting; right hand only; 1 s action horizon; not directly applicable to internet video today.

### Teleoperation, Simulation, or Human Video? Data Utilization Law for Robot Manipulation
- **Who / where:** Chenhao Shi et al., 2026. CVPR 2026 Findings. no arXiv version found. Relevance 3. Venue verified: yes (https://cvpr.thecvf.com/virtual/2026/poster/40650).
- **Summary:** Quantifies data value with an exchange rate: simulation is worth about 1/8 of teleoperation for generalisation, and naively labelled human video has negative value in-domain. No arXiv version was found; the team already holds the PDF.
- **Input:** Real teleoperation (AgileX dual-arm), RoboTwin 2.0 simulation data, and 500 human videos per task from a chest-mounted action camera (bimanual). Over 10,000 trajectories, more than 600 real rollouts. (Read from the team's local copy of the CVF open-access PDF.)
- **Extraction and action mapping:** Human video processed by stabilisation, MediaPipe hand landmarks and gripper-state estimation into a 14-D bimanual delta end-effector action. Diffusion Policy and pi0 trained on mixtures; an 'exchange rate' counts how many simulated or human samples equal one teleoperated sample.
- **Tasks and numbers:** Three dual-arm tasks: pick dual bottles, hand over block, rank RGB blocks. About 8 simulation trajectories give the generalisation benefit of 1 teleoperated trajectory. Human video degrades in-domain performance: about 10 human-video trajectories cancel the benefit of 1 teleoperated demonstration. Effect of human video on generalisation ranges from mildly helpful to harmful, task-dependent.
- **Embodiment gap and force:** Attributes the negative value of human video to embodiment and viewpoint mismatch when the data is added without alignment.
- **Limitations:** No limitation list in the part read. Scope: three dual-arm tasks on one platform (none contact-rich); human video is labelled with MediaPipe hand landmarks from a chest camera.

### Monkey See, Can Monkey Do? A Benchmark for Evaluating Robot Skill Learning by Observation (RoboReel)
- **Who / where:** Weiwei Gu et al., 2026. CoRL 2026. arXiv:2609.08209. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2609.08209).
- **Links:** project: https://roboreel.github.io
- **Summary:** Second CoRL 2026 benchmark for learning from human video. Concludes that long-horizon and low-tolerance tasks remain unsolved by current methods.
- **Input:** About 2,000 real human videos (>7 h) of ten tabletop tasks by six participants, RGB-D from three exocentric RealSense L515 + one helmet D435; digital twins of 18 objects (SAM 3D Objects) in ManiSkill3 with simulated Franka trajectories.
- **Extraction and action mapping:** Benchmark. Evaluates learning-from-observation methods: language-explicit (SeeDo, VLM + pi0.5), implicit video-conditioned (pi0.5 variants, Vid2Robot, UniSkill) and pose-defined (Point Policy).
- **Tasks and numbers:** Long-horizon tasks stay below 25% for the best family (video-conditioned pi0.5); stack cups (low tolerance) 8-12% at best and near zero for other methods; press toaster 88% clean -> 27% under evaluation-time distractors. Sim-real correlation Pearson 0.92. No insertion task; no mm tolerances.
- **Embodiment gap and force:** Finding: implicit video conditioning on a pre-trained VLA transfers best; keypoints capture overall trajectory but not enough grasp detail.
- **Limitations:** Ten goal-based tasks, rigid objects, no bimanual; simulated objects do not match real mass/friction; articulated objects not reconstructable; real evaluation on three tasks only.

### A Systematic Study of Data Modalities and Strategies for Co-training Large Behavior Models for Robot Manipulation
- **Who / where:** Fanqi Lin et al., 2026. arXiv preprint. arXiv:2602.01067. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2602.01067).
- **Summary:** Largest controlled co-training study to date (89 policies). The abstract singles out vision-language and cross-embodiment robot data as the reliably helpful modalities. Only the abstract page was read.
- **Input:** 4,000 hours of robot and human manipulation data and 50M vision-language samples; five co-training modalities: vision-language data, dense language annotation of robot trajectories, cross-embodiment robot data, human videos, discrete action tokens.
- **Extraction and action mapping:** Empirical study: 89 vision-language-action policies evaluated in 58,000 simulation rollouts and 2,835 real rollouts under single- and multi-phase co-training.
- **Tasks and numbers:** Vision-language data and cross-embodiment robot data substantially improve generalisation to distribution shift, unseen tasks and language following; discrete action tokens give no significant benefit; helpful modalities combine additively and allow fast adaptation to unseen long-horizon dexterous tasks. (Numeric effect of human video not given in the abstract.)
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### Sim-and-Human Co-training for Data-Efficient and Scene-Generalizable Bimanual Manipulation (SimHum)
- **Who / where:** Kaipeng Fang et al., 2026. CoRL 2026. arXiv:2601.19406. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2601.19406).
- **Links:** project: https://kaipengfang.github.io/sim-and-human/
- **Summary:** Argues that simulation and human data should be combined rather than compared: simulation gives feasible robot actions, human video gives real images. Only the abstract page was read.
- **Input:** Simulated robot data + real-world human demonstrations for pre-training; 80 real robot episodes per task for fine-tuning.
- **Extraction and action mapping:** Co-training that takes the kinematic (action) prior from simulation, where actions are robot-feasible, and the visual prior from human recordings, where images are real; then fine-tunes on a small real-robot set.
- **Tasks and numbers:** Four bimanual tabletop tasks: 62.5% success in unseen scenes with 80 real episodes per task, +53.7 points over real data only; under equal collection time, +35.0 points over the best single-source pre-training.
- **Embodiment gap and force:** Treats the sim-to-real visual gap and the human-to-robot embodiment gap as complementary: each source covers the other's weakness. No force.
- **Limitations:** not confirmed from the pages opened

### Emergence of Human to Robot Transfer in Vision-Language-Action Models
- **Who / where:** Simar Kareer et al., 2025. arXiv preprint. arXiv:2512.22414. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2512.22414).
- **Summary:** Human-to-robot transfer appears only when the base model was pre-trained on diverse robot data. Evaluated on scene/object/task generalisation, not on precision.
- **Input:** About 14 h of egocentric human data (head camera, optional wrist cameras) for four tasks + large multi-embodiment robot pre-training (pi0.5 mixture).
- **Extraction and action mapping:** Visual SLAM for head motion, 17 3D keypoints per hand -> end-effector pose from palm/finger keypoints; human gripper actions are not labelled; human data simply co-trained as another embodiment.
- **Tasks and numbers:** With human co-training: spice 32% -> 71%, dresser 25% -> 50%, bussing 53% -> 63%, egg sorting 57% -> 78%. With 0-25% of the robot pre-training diversity human data gives no gain; gains appear at 75-100%. No precise or contact-rich task.
- **Embodiment gap and force:** Claim: sufficiently diverse robot pre-training yields embodiment-agnostic representations, so no explicit alignment is needed. No force.
- **Limitations:** Tens of hours of human data only; no gripper actions from human data; transfer is non-linear in pre-training scale; 20-40 trials per experiment.

### EgoScale: Scaling Dexterous Manipulation with Diverse Egocentric Human Data
- **Who / where:** Ruijie Zheng et al., 2026. arXiv preprint. arXiv:2602.16710. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2602.16710).
- **Summary:** Scaling-law evidence for egocentric human pre-training (20k hours). Only the search-result abstract was read.
- **Input:** More than 20,854 hours of action-labelled egocentric human video + a small amount of aligned human-robot data.
- **Extraction and action mapping:** Two stages: large-scale human pre-training of a vision-language-action model, then light aligned human-robot mid-training.
- **Tasks and numbers:** Validation loss on human data falls predictably with data and tracks real-robot performance; +54% average success over no pre-training on a 22-DoF hand; transfers to hands with fewer DoF.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

## F. Object-centric / keypoint / flow interfaces and one-shot imitation

### Human2Any: Human-to-Robot Transfer via Constraint-Aware Compositional Planning
- **Who / where:** Shuo Cheng et al., 2026. arXiv preprint. arXiv:2606.28813. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2606.28813).
- **Links:** project: https://human2any.github.io/
- **Summary:** Transfers object-relative motion constraints from RGB-D human video to any robot through planning, without meshes. Explicitly limited to prehensile, non-contact-rich manipulation.
- **Input:** RGB-D human demonstration videos (number not stated). No real robot demonstrations; robot grasp data generated in simulation.
- **Extraction and action mapping:** Only object-object relative SE(3) trajectories (tool relative to target) and point clouds are kept (SAM 2 + SpatialTrackerV2, Kabsch + RANSAC); human arm and hand motion is discarded. Diffusion priors over relative pose trajectories + a robot-specific grasp prior; particle-filter steering with feasibility checks (kinematics, collision against observed point clouds) at test time; free-space motion by a planner. No object meshes needed. Franka and RBY-1 humanoid.
- **Tasks and numbers:** Real Franka (10 trials): pour in bowl 8/10, hang mug on tree 7/10, sort utensils 9/10 (avg 0.80; DP3 0.27, Im2Flow2Act 0.10); RBY-1: pour 0.6, roller 0.7. Sim: 0.63 in-distribution / 0.71 out-of-distribution. Long-horizon tasks included; no insertion/assembly/bimanual; no precision numbers.
- **Embodiment gap and force:** Embodiment removed from supervision (object-object motion only); robot-specific grasp prior and feasibility checks. Force and contact dynamics not modelled; rigid grasp assumed.
- **Limitations:** Prehensile manipulation with rigid tool attachment only; task skeleton given by hand; no online failure detection or replanning. No code release stated.

### From Pixel to Poses: Object-centric Tool Manipulation Learning from Human Demonstrations (P2P-T)
- **Who / where:** Bangjun Wang et al., 2026. arXiv preprint. arXiv:2609.35375. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2609.35375).
- **Links:** code: https://github.com/OpenDriveLab/P2P-T
- **Summary:** Uses mesh-free 6D tool-pose trajectories from thousands of human clips as a pre-training target, then needs 100 robot demonstrations per task. Human video alone gives 13% success; the robot data is what makes it work.
- **Input:** 3,094 in-the-wild tool-use clips over 17 tool categories (own collection + TACO), 27% discarded after human verification; plus 100 robot demonstrations per task for post-training.
- **Extraction and action mapping:** Grounded-SAM masks, SAM 3D tool mesh, FoundationPose 6D tool pose; a transformer world model is pre-trained to predict future tool-pose latents from human video; an RDT-based diffusion action expert conditioned on those latents is trained on robot data. UR10e + Robotiq 2F-140 parallel gripper. No simulator.
- **Tasks and numbers:** Six tool tasks, 50 trials each: hammer 0.59, cup 0.60, brush 0.55, screwdriver 0.54, knife 0.57, spoon 0.58; average 0.57 vs pi0.5 0.33. Stage 1 only 0.13, stage 2 only 0.34, both 0.60. No precision numbers.
- **Embodiment gap and force:** Only the tool's 6D pose trajectory is modelled (embodiment-independent); the hand is ignored. Force not used.
- **Limitations:** Single robot embodiment; occasional grasp instability; scaling beyond tested sizes unexplored.

### Parse-Augment-Distill: Learning Generalizable Bimanual Visuomotor Policies from Single Human Video (PAD)
- **Who / where:** Georgios Tziafas et al., 2025. arXiv preprint. arXiv:2509.20286. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2509.20286).
- **Links:** project: https://gtziafas.github.io/PAD_project/
- **Summary:** Bimanual policies from one human video by planning-based augmentation and a keypoint policy. Only the abstract page was read.
- **Input:** A single human video per bimanual task; no simulator.
- **Extraction and action mapping:** The video is parsed into a keypoint-action trajectory; bimanual task-and-motion planning generates augmented demonstrations directly (no simulation); these are distilled into a keypoint-conditioned policy.
- **Tasks and numbers:** Six real bimanual tasks; better success and efficiency than augmentation methods that use image policies and simulation; generalises to new layouts, object instances and distractors (no numbers in the abstract).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### Track2Act: Predicting Point Tracks from Internet Videos enables Generalizable Robot Manipulation
- **Who / where:** Homanga Bharadhwaj et al., 2024. ECCV 2024. arXiv:2405.01527. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2405.01527).
- **Links:** project: https://homangab.github.io/track2act/
- **Summary:** Point tracks learned from web video give a coarse open-loop plan; a residual policy from a little robot data corrects it. Early instance of 'video for the coarse part, robot data for the correction'. Only the abstract page was read.
- **Input:** Internet videos (humans and robots) for a goal-conditioned point-track predictor + a small set of robot demonstrations for a residual policy.
- **Extraction and action mapping:** Predicts how points in the image should move to reach a goal image; 2D tracks are converted to rigid object transforms and end-effector poses executed open-loop; a closed-loop residual policy trained on robot data corrects the plan.
- **Tasks and numbers:** Real-robot manipulation on unseen tasks, objects and scenes (no numbers in the abstract). In HumanEgo's comparison it is among baselines at 1.9-45%.
- **Embodiment gap and force:** Object point tracks are embodiment-free; residual policy on robot data absorbs execution error. No force.
- **Limitations:** not confirmed from the pages opened

### Flow as the Cross-Domain Manipulation Interface (Im2Flow2Act)
- **Who / where:** Mengda Xu et al., 2024. CoRL 2024. arXiv:2407.15208. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2407.15208).
- **Summary:** Object flow as a common interface: human video teaches what should move, simulation teaches how the robot moves it. Only the abstract page was read.
- **Input:** Human demonstration videos (for flow generation) + simulated robot play data (for the flow-conditioned policy). No real robot data.
- **Extraction and action mapping:** A flow generation network predicts object flow from an initial image and task description; a flow-conditioned policy trained in simulation maps flow to robot actions.
- **Tasks and numbers:** Rigid, articulated and deformable object manipulation in the real world without real robot data (no numbers in the abstract). As a baseline in Human2Any it scores 0.03-0.10.
- **Embodiment gap and force:** Object flow as the interface across both the human-robot and sim-real gaps. No force.
- **Limitations:** not confirmed from the pages opened

### Robot See Robot Do: Imitating Articulated Object Manipulation with Monocular 4D Reconstruction
- **Who / where:** Justin Kerr et al., 2024. CoRL 2024. arXiv:2409.18121. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2409.18121).
- **Links:** project: https://robot-see-robot-do.github.io
- **Summary:** One video + one scan to bimanual execution through object-part trajectories; a direct ancestor of Real2Render2Real. Only the abstract page was read.
- **Input:** One monocular RGB human video + one static multi-view scan of the object. No robot data, no training.
- **Extraction and action mapping:** 4D differentiable part models (feature fields from pre-trained vision models) recover 3D part motion from the video by differentiable rendering; the robot plans bimanual motions that reproduce the part trajectories, without copying the hands. Bimanual YuMi.
- **Tasks and numbers:** 9 articulated objects x 10 trials: each phase averages 87% success; end-to-end 60% over 90 trials.
- **Embodiment gap and force:** Object-centric: only part motion is imitated, robot motion is planned under its own limits. No force.
- **Limitations:** not confirmed from the pages opened

### R+X: Retrieval and Execution from Everyday Human Videos
- **Who / where:** Georgios Papagiannis et al., 2025. ICRA 2025. arXiv:2407.12957. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2407.12957).
- **Links:** project: https://www.robot-learning.uk/r-plus-x
- **Summary:** Retrieval + in-context imitation from unlabelled egocentric video, without any training. Only the abstract page was read.
- **Input:** Long, unlabelled first-person videos of everyday tasks; no robot data, no training.
- **Extraction and action mapping:** A vision-language model retrieves clips relevant to a language command; an in-context imitation method (KAT) conditioned on the retrieved clips produces the robot motion.
- **Tasks and numbers:** Several household tasks; outperforms recent alternatives (no numbers in the abstract).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### ZeroMimic: Distilling Robotic Manipulation Skills from Web Videos
- **Who / where:** Junyao Shi et al., 2025. ICRA 2025. arXiv:2503.23877. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2503.23877).
- **Links:** project: https://zeromimic.github.io/
- **Summary:** Skill policies distilled purely from in-the-wild egocentric web video for six coarse skill categories. Only the abstract page was read.
- **Input:** EpicKitchens egocentric web video only; no robot demonstrations.
- **Extraction and action mapping:** Semantic and geometric video understanding + grasp affordance detection + imitation policies give image-goal-conditioned skill policies for six categories (open, close, pour, pick-place, cut, stir).
- **Tasks and numbers:** Evaluated out of the box in real and simulated kitchens on two robot embodiments (no numbers in the abstract). In HumanEgo's comparison it is among baselines at 1.9-45%.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### General Flow as Foundation Affordance for Scalable Robot Learning
- **Who / where:** Chengbo Yuan et al., 2024. CoRL 2024 (PMLR 270:1541-1566). arXiv:2401.11439. Relevance 1. Venue verified: yes (https://proceedings.mlr.press/v270/yuan25a.html).
- **Links:** project: https://general-flow.github.io; code: https://github.com/michaelyuancb/general_flow
- **Summary:** 3D point flow learned from RGB-D human video as an affordance that a robot follows zero-shot.
- **Input:** Large RGB-D human video datasets only; no robot data.
- **Extraction and action mapping:** Language-conditioned prediction of 3D flow (future trajectories of 3D points on the object); a closed-loop policy follows the predicted flow.
- **Tasks and numbers:** 81% zero-shot human-to-robot success over 18 tasks in 6 scenes (rigid, articulated, soft objects).
- **Embodiment gap and force:** 3D object flow is embodiment-free. No force.
- **Limitations:** Project page lists failure cases: trajectory deviation, gripper drop, robot stuck.

## G. Real-to-sim without CAD (no human demonstration)

### ZeroBot: Learning from Scratch in Minutes with Generative Real2Sim
- **Who / where:** Ivan Kapelyukh et al., 2026. RA-L 2026. arXiv:2609.34010. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2609.34010).
- **Links:** project: https://zerobot-rl.github.io
- **Summary:** Shows that single-image generated meshes are good enough for RL on grasping, pushing and pulling. The authors state the image-to-3D precision limit and do not test insertion.
- **Input:** A single image of the object and a goal pose. No demonstrations, no pre-training, no object model.
- **Extraction and action mapping:** InstantMesh image-to-3D mesh, scaled by ICP to the depth point cloud; massively parallel RL in simulation with an action space that samples robot-object contact states on the generated geometry. Franka with compliant gripper.
- **Tasks and numbers:** 87% real success with 119 s average training on six tasks (multi-stage book, push up ramp, slide bowl, novel poses, pull from shelf, grasp handle); articulated microwave door 80% with generated geometry (higher with a ground-truth scan). No insertion or assembly task; no mm accuracy of the generated mesh reported.
- **Embodiment gap and force:** No demonstration, so no embodiment gap. Constant mass assumed; physics not identified.
- **Limitations:** Inherits image-to-3D precision limits; static background, single rigid object; constant mass; articulation parameters assumed known; execution not smooth or fast.

## H. Datasets and perception building blocks

### EgoDex: Learning Dexterous Manipulation from Large-Scale Egocentric Video
- **Who / where:** Ryan Hoque et al., 2026. ICLR 2026. arXiv:2505.11709. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2505.11709).
- **Links:** project: https://github.com/apple/ml-egodex; code: https://github.com/apple/ml-egodex
- **Summary:** Largest public egocentric dataset with accurate 3D hand tracking (on-device, not estimated from RGB). Public data the team could evaluate on. Only the abstract page was read.
- **Input:** 829 hours of egocentric video with paired 3D hand and finger tracking recorded with Apple Vision Pro, 194 tabletop tasks with household objects. No robot data.
- **Extraction and action mapping:** Dataset + benchmark: imitation models are trained to predict hand trajectories, with proposed metrics; no robot execution in the abstract.
- **Tasks and numbers:** 829 h, 194 tasks. Used as a source by later work (Real2Gym, What Matters: EgoDex co-training gave 19.4% vs 41.5% for a 5x smaller but more scene-diverse set).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### HO-Cap: A Capture System and Dataset for 3D Reconstruction and Pose Tracking of Hand-Object Interaction
- **Who / where:** Jikai Wang et al., 2025. NeurIPS 2025 Datasets and Benchmarks Track. arXiv:2406.06843. Relevance 2. Venue verified: yes (https://irvlutd.github.io/HOCap/).
- **Links:** project: https://irvlutd.github.io/HOCap/; code: https://github.com/IRVLUTD/HO-Cap
- **Summary:** Public multi-view RGB-D hand-object dataset with annotated poses, already held by the team.
- **Input:** Multiple RGB-D cameras + a HoloLens headset; nine subjects; pick-and-place, handover and affordance-use recordings.
- **Extraction and action mapping:** Capture system + semi-automatic annotation of 3D hand and object shape and pose; meant as human demonstrations for embodied AI. No robot execution.
- **Tasks and numbers:** Dataset; used by DexFaith as a public test set for replay fidelity.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### SAM 3D: 3Dfy Anything in Images
- **Who / where:** Xingyu Chen et al., 2025. arXiv preprint. arXiv:2511.16624. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2511.16624).
- **Links:** project: https://ai.meta.com/sam3d/
- **Summary:** Single-image 3D reconstruction model that replaced object scanning in almost every 2026 video-to-sim pipeline.
- **Input:** A single natural image (with object mask).
- **Extraction and action mapping:** Generative model that predicts object shape, texture and layout (pose) from one image; trained with synthetic pre-training and real-world alignment using human- and model-in-the-loop annotation.
- **Tasks and numbers:** At least 5:1 human-preference win rate over recent methods on real-world objects. In 2026 it is the common CAD-free mesh source: Video2Sim2Real, Dex-One2Many, Do as I Do, C2Dex, EgoMatrix, DexImit, P2P-T, RoboReel, EgoAERO.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** Meshes are unscaled and must be metrically scaled by other cues (EgoMatrix, VideoManip); no paper verified here measures its mm-level accuracy for mating parts.

### FoundationPose: Unified 6D Pose Estimation and Tracking of Novel Objects
- **Who / where:** Bowen Wen et al., 2024. CVPR 2024 (highlight). arXiv:2312.08344. Relevance 2. Venue verified: yes (https://nvlabs.github.io/FoundationPose/).
- **Links:** project: https://nvlabs.github.io/FoundationPose/; code: https://github.com/NVlabs/FoundationPose
- **Summary:** Standard 6D object tracker in video-to-robot pipelines; its model-free mode works from a few reference images, which matches the team's 'no CAD, few reference images' condition.
- **Input:** RGB-D + either a CAD model or a few reference images of a novel object.
- **Extraction and action mapping:** One model for 6D pose estimation and tracking of novel objects, model-based or model-free (neural implicit representation from reference images), trained on large-scale synthetic data.
- **Tasks and numbers:** Large gains over task-specific methods. Object-pose backbone of X-Sim, DemoBot, VideoManip, DexFaith, EgoMatrix, P2P-T. Reported downstream weaknesses: drift under hand occlusion (DemoBot), a FoundationPose-based baseline reaches 15.7% vs 95.7% (Video2Sim2Real), raters prefer a SAM 3D-based tracker 67% vs 18% on in-the-wild video (Do as I Do).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** See downstream reports above; needs a mesh or reference images of the object.

### WiLoR: End-to-end 3D Hand Localization and Reconstruction in-the-wild
- **Who / where:** Rolandos Alexandros Potamias et al., 2025. CVPR 2025. arXiv:2409.12259. Relevance 1. Venue verified: yes (https://arxiv.org/abs/2409.12259).
- **Links:** project: https://rolpotamias.github.io/WiLoR; code: https://rolpotamias.github.io/WiLoR
- **Summary:** Monocular hand reconstruction network used by the team and by most 2026 human-to-robot pipelines.
- **Input:** Single RGB image (multi-hand).
- **Extraction and action mapping:** Real-time fully convolutional hand detector + transformer 3D hand (MANO) reconstruction, trained with a 2M in-the-wild hand image dataset.
- **Tasks and numbers:** State of the art in speed and accuracy on 2D/3D hand benchmarks; smooth monocular tracking without temporal modules. Used as the hand estimator by DUO Policy, DemoBot, DexFaith, DexImit and the PiPER co-training study.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** Downstream papers report that monocular hand estimates must be depth-corrected for metric translation (Phantom, DUO Policy) and lose to triangulated hands as policy labels (24.7% vs 41.5%).

### Reconstructing Hands in 3D with Transformers (HaMeR)
- **Who / where:** Georgios Pavlakos et al., 2024. CVPR 2024. arXiv:2312.05251. Relevance 1. Venue verified: yes (https://geopavlakos.github.io/hamer/).
- **Links:** project: https://geopavlakos.github.io/hamer/; code: https://github.com/geopavlakos/hamer
- **Summary:** Monocular hand mesh recovery; the default hand estimator of the 2024-2025 human-to-robot papers.
- **Input:** Single RGB image.
- **Extraction and action mapping:** Large ViT-based transformer regressing MANO hand mesh, trained on pooled 2D/3D-labelled datasets.
- **Tasks and numbers:** Outperforms previous baselines on 3D hand pose benchmarks and on the in-the-wild HInt set. Used by Phantom, VideoManip and Video2Sim2Real.
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** Phantom states that it struggles with absolute 3D position, so depth + ICP is used to refine it.

## I. Furniture assembly (target task; not from human video)

### FurnitureVLA: Learning Long-Horizon Bimanual Furniture Assembly with Vision-Language-Action Model
- **Who / where:** Chenyang Ma et al., 2026. arXiv preprint. arXiv:2607.01212. Relevance 3. Venue verified: yes (https://arxiv.org/abs/2607.01212).
- **Links:** project: https://dannymcy.github.io/furniturevla/
- **Summary:** State of the art for real bimanual IKEA assembly with a learned policy, on the same LACK-type table-leg task: it needs teleoperation + CAD-based simulation data, and it removes the threaded fastening by using magnets. Success collapses when the alignment tolerance is tightened.
- **Input:** No human video. Simulation: 500 scripted planner demonstrations per furniture item (Isaac Gym, IKEA 3D models); real: VR teleoperation, 50 demonstrations (LACK table) and 100 (IVAR chair). RGB-D + wrist cameras; no force/torque sensing.
- **Extraction and action mapping:** pi0.5 fine-tuned on sub-task-segmented data; jointly predicts a 14-D bimanual action and a progress scalar that triggers sub-task transitions. Two Kinova Gen3 arms with parallel grippers.
- **Tasks and numbers:** IKEA LACK side table (4 sub-tasks), KALLAX shelf (4), IVAR chair (7; up to 1550 steps). Sim average 0.80 (LACK 0.98, KALLAX 0.85, IVAR 0.56) vs monolithic pi0.5 0.48, Diffusion Policy 0.15-0.31, ACT 0.33. Real: LACK 0.73 (0.93 with 50 added sim demos), IVAR 0.40. Tolerance about 1-2 cm and 4 deg; at 0.25x tolerance success falls to 0.18. Screwing is excluded: fasteners are replaced by magnets that snap parts together within about 1 cm.
- **Embodiment gap and force:** Robot data only. Contact is avoided rather than handled: magnets replace fastening; translation error at insertion named as the binding constraint.
- **Limitations:** Fixed-base workspace; magnets mean only pre-insertion alignment is evaluated, not fastening; tool use left open. No code release stated.

### Manual2Skill: Learning to Read Manuals and Acquire Robotic Skills for Furniture Assembly Using Vision-Language Models
- **Who / where:** Chenrui Tie et al., 2025. RSS 2025. arXiv:2502.10090. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2502.10090).
- **Links:** project: https://owensun2004.github.io/Furniture-Assembly-Web/
- **Summary:** Assembly knowledge taken from the paper manual instead of a demonstration: plan from a VLM, part poses from a learned estimator, motion from a planner. Only the abstract page was read.
- **Input:** Instruction-manual images (not video) + the furniture parts.
- **Extraction and action mapping:** A vision-language model reads the manual and builds a hierarchical assembly graph; a pose estimation model predicts the relative 6D pose of the components at each step; a motion planner produces robot actions.
- **Tasks and numbers:** Assembles several real IKEA furniture items (no numbers in the abstract).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

### IKEA Manuals at Work: 4D Grounding of Assembly Instructions on Internet Videos
- **Who / where:** Yunong Liu et al., 2024. NeurIPS 2024 Datasets and Benchmarks Track. arXiv:2411.11409. Relevance 2. Venue verified: yes (https://arxiv.org/abs/2411.11409).
- **Summary:** Public dataset of in-the-wild IKEA assembly videos with per-frame 6D part poses: a public test set for part-pose tracking in real assembly video, relying on 3D part models. Only the abstract page was read.
- **Input:** Internet IKEA assembly videos + 3D part models + manuals, densely aligned in space and time (IKEA Video Manuals dataset).
- **Extraction and action mapping:** Dataset and benchmarks only (no robot): assembly plan generation, part-conditioned segmentation, part-conditioned pose estimation, video object segmentation, assembly from video manuals.
- **Tasks and numbers:** Baselines show difficulty with occlusion, viewpoint change and long assembly sequences (no numbers in the abstract).
- **Embodiment gap and force:** not confirmed from the pages opened
- **Limitations:** not confirmed from the pages opened

## Gaps

What follows is limited to what the 63 entries above show. "Not done" means "not found in any paper opened for this note", not a proof of absence.

### G1. Threaded fastening of furniture parts from bare-hand human video: not done
- No paper screws a threaded leg (or any multi-turn thread with regrasps) into a part starting from human video.
- Closest:
  - **ScrewMimic** (RSS 2024): bottle cap and roll insertion on a bimanual robot from one RGB-D video. The video-derived screw axis "will probably fail"; it works after real-robot search rewarded by a wrist force/torque sensor. 3 trials per task.
  - **YOTO** (RSS 2025): unscrew bottle 76.7% with two 6-DoF arms and parallel grippers. The video only seeds keyframes; training data are 36-243 robot re-executions.
  - **PriDex** (arXiv 2611.21908): bottle-cap unscrewing with dexterous hands, through RL in simulation.
  - **VideoManip** (arXiv 2602.09013): "screw bulb" 4/10.
  - **Learning Forward & Reverse Skills** (arXiv 2607.13882): screw driving at about 1 mm clearance, but from a kinesthetic demonstration with a force/torque sensor.
  - **FurnitureVLA** (arXiv 2607.01212): real IKEA LACK-type assembly, but teleoperation data, CAD-based simulation, and the thread replaced by magnets.

### G2. Human video + no CAD + tight clearance: not done
- Every human-video pipeline that reconstructs objects with image-to-3D models (Video2Sim2Real, Dex-One2Many, Do as I Do, C2Dex, EgoMatrix, VideoManip, EgoAERO) is evaluated on grasping, transport, pouring or tool use.
- The pipelines that do reach insertion or assembly use known or scanned geometry: DemoBot (3D-printed parts with models), X-Sim (phone scans; mug onto holder), FMimic (meshes; peg insertion 0.51, 0.82 after contact-aided refinement).
- **ConCent** is the only mesh-free tight insertion (40 mm block, 42 mm hole). It needs a robot demonstration with recorded actions, about 100 phone images per object, and optimisation of the contact geometry (4/20 without it, 16/20 with it).
- No paper reports the millimetre accuracy of SAM 3D / InstantMesh / TRELLIS meshes on mating features. ZeroBot and Dex-One2Many state the precision limit in words only; Real2Render2Real switched physics off because reconstructed assets made contact diverge.

### G3. Precision of video-recovered trajectories is centimetre-level and is never measured against an assembly tolerance
- Reported numbers:
  - EgoMatrix: object trajectory error 2.5-3.4 cm, hand joints 20-23 mm.
  - Do as I Do: 5 cm / 0.28 rad on in-the-wild video after physics refinement.
  - DexFaith: median object error 7.7 cm; 2.7% of clips replay within 3 cm / 30 deg.
  - EgoAERO: 0.7-0.8 cm / 10 deg, counted on successful simulated rollouts only.
  - HumanEgo: authors put the ceiling of their route at about 1 cm.
  - What Matters When Cotraining: monocular hand labels 24.7% vs triangulated 41.5% policy success.
- Success thresholds in this literature are 3-10 cm and 30 deg - 1 rad.
- No paper measures the relative pose of two mating parts recovered from video (axis angle, axis offset, insertion depth), or how that error maps to assembly success.

### G4. The force that human video lacks is handled in only three ways, none for a low-cost arm without force sensing
- Predict touch from egocentric video for tactile-equipped dexterous hands: Ego2Contact (27.5% -> 45.0% real; fails when the contact is occluded), EgoTac (NeurIPS 2026; force error < 0.06 N in-domain, no robot assembly result).
- Let simulation RL supply the contact: Human2Sim2Robot, X-Sim, DemoBot, Video2Sim2Real, Dex-One2Many.
- Measure force on the robot during refinement: ScrewMimic, FMimic, Learning Forward & Reverse Skills.
- Not done: inferring an interaction wrench, a compliance target, or a contact-phase segmentation for the arm from third-person bare-hand video; contact-rich execution from video on arms without a force/torque sensor.

### G5. Splitting a skill into "video for the coarse part, something else for the precise part" exists, but not for bimanual assembly and not with a simulation-trained precise part
- **DUO Policy**: human video trains the free-space actor, in-hand robot data trains the precise actor, a gate switches. Single arm, no assembly, robot data collected by interventions.
- **GHOST**, **MimicPlay**: human video trains sub-goals only; best on H2RBench insertion at 34.5%.
- **Track2Act**: residual policy from robot data on top of a video-derived plan.
- **DemoBot**: video prior + residual RL in simulation; 0 sub-goals without the residual, 11/11 with it. Needs CAD; the real-robot result is single-arm.
- Not done: the same split where the precise part is trained in a simulation built without CAD; any real bimanual parallel-gripper assembly obtained this way.

### G6. No public benchmark for human video -> robot on bimanual or fastening tasks
- **H2RBench** and **RoboReel** (both CoRL 2026) are single-arm, tabletop, rigid. Their hardest tasks are ring-on-peg (best 34.5%) and cup stacking (8-12%).
- **DexFaith** scores replay fidelity on public DexYCB / HO-Cap, for lift-and-hold only.
- **IKEA Manuals at Work** (NeurIPS 2024 D&B) has in-the-wild assembly videos with 6D part poses; no paper opened here uses it to produce or score robot demonstrations.
- Not done: a public measure of the quality of video-derived demonstrations for contact-rich steps.

### G7. Internet assembly video -> robot demonstrations: not done
- Do as I Do: 83 of 2,000 web clips (4%) pass reconstruction checks.
- VideoManip avoids internet video because errors compound; X-Sim and What Matters When Cotraining state it as open.
- No paper handles the specific difficulties of assembly video (small fasteners, tools, long occlusions, two parts in contact).

### G8. Data-value studies do not cover contact-rich tasks
- Shi et al. (CVPR 2026 Findings): pick, hand-over, rank blocks; about 10 human-video trajectories cancel 1 teleoperated one in-domain, with MediaPipe labels.
- What Matters When Cotraining (PiPER): pick, stack, pull, reorient, book into slot, pour; +29.7 points when robot data is scarce.
- Kareer et al. 2025, the 89-policy co-training study, SimHum, EgoScale, HuRo: generalisation across scenes and objects.
- Not done: an exchange rate between teleoperation, simulation and human video for insertion or assembly; a study of how the label quality of human video (monocular, RGB-D, multi-view) changes its value, beyond the single comparison in What Matters.

### G9. Kinematic feasibility of human-derived bimanual motion on 6-DoF low-cost arms is not analysed
- EgoMimic reports singularities with 6-DoF ViperX arms and adds a joint-space head.
- YOTO uses two 6-DoF Aubo i5 arms with sparse keyposes and IK.
- What Matters When Cotraining uses one PiPER arm.
- Not done: reachability / singularity handling during retargeting for contact-rich bimanual tasks on 6-DoF arms.


## Verification notes
- The arXiv export API returned HTTP 429 after the first queries, so later discovery used arXiv's own search pages and web search. Coverage of Jun - Dec 2026 comes from those listings (comments-field searches for CoRL 2026, RSS 2026, NeurIPS 2026, IROS 2026, ECCV 2026 and keyword searches).
- Venue not confirmed: DemoBot (file name of a hosted copy suggests ICRA 2026), EgoMimic (ICRA 2025 according to a search snippet only), EgoZero (no venue found).
- "Teleoperation, Simulation, or Human Video?" has no arXiv version; venue from the CVPR 2026 virtual-conference page, content from the team's local PDF.
- "Object-Mesh-Free Dexterous Robot Demonstrations ..." is in Machines (MDPI) 2026, 14, 1303, which is outside the top-tier list; content from the team's local PDF.
- "Learning Forward & Reverse Skills ..." uses a kinesthetic demonstration, not human video.
- No PDF was downloaded. Details come from arXiv abstract / HTML pages and project pages; two papers were read from PDFs the team already has locally.
- The arXiv HTML page of Dex-One2Many contains an embedded block of text addressed to AI readers; it was ignored.
- EgoScale was read on the arXiv search-result listing (abstract shown there), not on its own abstract page.
