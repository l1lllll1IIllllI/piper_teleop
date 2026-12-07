# Shared autonomy / assistive teleoperation / copilots for robot manipulation

Literature notes compiled 2026-12-06. Scope: 2022 - Dec 2026 plus a few seminal older papers.
The machine-readable version of the same list is `shared_autonomy.json` (same folder), sorted by relevance.

## How this list was made

- Search: arXiv listing search (about 70 queries on shared autonomy, shared control, assistive / assisted teleoperation, copilot, virtual fixtures, policy steering, intent inference, and their combinations with contact-rich, assembly, bimanual, VLM / VLA, diffusion, hand tracking), general web search, the RSS 2026 proceedings index (roboticsproceedings.org/rss22, 210 papers) and a community-compiled CoRL 2026 accepted-paper list (687 titles, unofficial).
- Verification: every entry was opened - the arXiv abstract page (title, authors, Comments field, DOI) and, for most entries, the arXiv HTML full text or the project page. Venues were taken from the arXiv Comments / journal-ref field, the project page, the proceedings page, DBLP or a Crossref DOI record; where none of these names a venue the entry says "venue not verified" and is treated as an arXiv preprint.
- No PDF was downloaded. Four older papers that exist only as PDFs (Zeestraten 2018, Mühlbauer 2024, Dragan 2013, Rakita 2019) were verified from their publisher / institute record pages, so their notes are abstract-level.
- Of the 64 entries, 42 were read in full text (arXiv HTML) or on the project page; 22 are abstract-level - 18 whose summary ends with "Only the abstract was read" and the 4 PDF-only papers above; fields that could not be confirmed are left as "not confirmed" (null in the JSON).
- Numbers are quoted from the paper or project page; they were not re-derived. A small model was used to extract them from the pages, so check the original before citing a number.

## What the search found overall (one paragraph per sub-theme)

- **Contact-level copilots are obtained in three ways**: RL in a simulation that needs object models (Residual Copilot, DexterityGen, DexFLEX, IMCopilot; Stiffness Copilot uses simulated contact labels), hand design with a known task axis (SharedAssembly), or offline learning from logged teleoperation (Failure-Aware Bimanual). DexScrew is the one case where a deliberately crude simulated object was enough for a screwing assist.
- **Generative copilots** (diffusion / flow / consistency) need only demonstrations of good behaviour and are evaluated mostly on games and light manipulation; the only real-robot peg-insertion user study among them is CSA (66.7% -> 83.3%). The 2026 variants replace the small expert model with a frozen VLA (SAPS, Assistron, Flow Control) and report pick-and-place-level tasks.
- **VLM / LLM assistance** supplies intent, goals, skill choice or a geometric constraint (TASC, Casper, Perception-to-Assistance, particle-filter shared autonomy). None of the verified papers shows a VLM-derived assist improving a millimetre-precision contact task with numbers.
- **Virtual fixtures** have a mature probabilistic formulation with precision-weighted fusion (Zeestraten 2018; Mühlbauer 2024 and T-RO 2026). User-study evidence for geometric constraints on screwing / plugging tasks exists (Open-World Shared Control: 42.7% -> 75.8%; SharedAssembly: 91.0% -> 97.0%), with haptic or VR-controller input rather than camera hand tracking.
- **Effect on data and policies**: among papers that train a policy on assisted demonstrations and compare with unassisted data, three report a gain (Residual Copilot: insertion 9/20 vs 0/20; NestDex vs directly retargeted demos; BlenDAgger vs takeover-style corrections) and three report parity (Human-Agent Joint Learning, PATO, HATS). Others train on assisted data without an unassisted-data control (DexScrew, IMCopilot / MoDE-VLA, End-to-End Dexterous VLA, RoboPrompt) or compare with the policy's own rollouts (Flow Control).
- **Venues**: RSS 2026 has no shared-autonomy-for-manipulation paper in its proceedings index (the nearest are policy-steering and correction-learning papers); CoRL 2026 has Residual Copilot (spotlight) and Flow Control; IROS 2026 has TASC, Stiffness Copilot and IMCopilot / MoDE-VLA; ICRA 2026 has SUBTA, Adaptor, HITL-D, DexScrew and BarrierIK; HRI 2026 has DiSCo and GeoSACS.

## Reading order for the background problem

Background: bare-hand teleoperation of two low-cost 6-DoF arms from one RGB-D camera, contact-rich long-horizon assembly (screwing table legs first), demonstrations for policy learning; a purely geometric axis-alignment assist lost to the RL residual copilot on the Residual Copilot benchmark. The lines below say why each paper matters for that problem (the entry itself contains only what the paper reports).

1. **Residual Copilot** (CoRL 2026) - the benchmark in question; the only public contact-rich copilot benchmark; shows assistance trained against a poor human model is worse than none, and that assisted demos train a better policy.
2. **DexScrew** (ICRA 2026) - screwing / nut fastening assisted by an RL skill trained on a crude simulated object, then a policy learned from the assisted real demos.
3. **Human-Agent Joint Learning** (ICRA 2025) - same input modality (camera hand-pose estimation); the copilot is learned from the operator's own demos, no simulation; assisted data give policy parity.
4. **SharedAssembly** (preprint) - what a hand-designed assist needs beyond axis alignment for 0.02 - 0.25 mm insertion: a contact-triggered wiggle on the follower, plus bilateral force feedback.
5. **Open-World Shared Control** (ICRA 2024) - perception-derived geometric constraints do help jar unscrewing and plugging (42.7% -> 75.8%) when applied as operator-selected hard constraints with VR-controller input.
6. **Failure-Aware Bimanual Teleoperation** (preprint) - a learned bimanual assist obtained only from logged successes and failures, no simulation.
7. **From Perception to Assistance** (preprint) - single RGB-D bare-hand input with a measured 59 mm error and a VLM-grounded assist; shows where that line of work currently stops (the grasp).
8. **Adaptor** (ICRA 2026) - VLA-based assistive teleoperation evaluated on dual AgileX PIPER arms, robust across operators.
9. **Stiffness Copilot** (IROS 2026) - assist on impedance instead of pose; the operator's pose command is left untouched.
10. **BlenDAgger** (preprint) - how control is shared during data collection changes the policy trained on it; the executed blended action is the better label.
11. **TASC** (IROS 2026), **DexterityGen** (RSS 2025), **SUBTA** (ICRA 2026), **CSA / FlashBack** (CoRL 2025), **Flow Control** (CoRL 2026), **SAPS**, **Assistron**, and the probabilistic virtual-fixture papers (RA-L 2024, T-RO 2026) complete the relevance-3 set.



## Assistance for contact-rich / precise tasks and for demonstration collection

### Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy

- **Who / where**: Shuo Sha et al., 2026 — CoRL 2026 (Spotlight). Relevance 3/3. [arXiv 2603.17016](https://arxiv.org/abs/2603.17016) · [project](https://residual-copilot.github.io/) · [code](https://github.com/shuosha/Residual_Copilot)
- **Summary**: A residual RL copilot is trained in Isaac Lab against a kNN surrogate of the human fitted from under five minutes of real teleoperation, then added to GELLO teleoperation of an xArm7 on nut threading, gear meshing and peg insertion. A 16-person study shows higher success for novices and shorter times for experienced operators, and a Diffusion Policy trained on copilot-assisted demos beats one trained on direct-teleoperation demos (insertion 9/20 vs 0/20).
- **How the assist is obtained**: Residual copilot trained with model-free RL (PPO, LSTM+MLP) in NVIDIA Isaac Lab; gear-meshing and peg-insertion environments come from Factory, an M32 nut-and-bolt task was added with SDF collision. Real-to-sim step tunes joint PID / admittance gains, friction and object centre of mass to match real trajectories. The simulated human is a kNN 'pilot' fit from < 5 min of real teleoperation data (failed demos allowed), with action chunking and local stochastic perturbation. Simulation needs object meshes; real object poses come from FoundationPose.
- **Human input and sensors**: GELLO leader arm, 7-D task-space command (EE pose + gripper) at 15 Hz. No real noise/latency model; in simulation robustness is tested with a 'laggy' pilot (repeat previous action w.p. 0.8) and a 'noisy' pilot. Robot: UFactory xArm7 with wrist force-torque sensor (admittance control) and a RealSense D455; copilot observation is 35-D state (fingertip pose, pose relative to held / fixed object from FoundationPose, EE velocity, human base action, previous residual) - no images.
- **Tasks and numbers**: Gear meshing, M32 nut threading, 8 mm peg insertion; simulation + real robot. User study with 16 participants (12 novices on gear / peg, 4 experienced on nut). Project page: nut threading success 40% -> 100%, gear meshing time 16.4 s -> 10.9 s, peg insertion time 26.0 s -> 18.1 s. The paper text itself gives only 'up to 30%' success improvement for nut threading; the per-condition real-world values are in a figure. Simulation task progression, gear / peg / nut, kNN pilot, 1000 trials: residual copilot 1.00 / 0.99 / 0.81; no copilot 0.87 / 0.85 / 0.16; guided diffusion with expert data 0.95 / 0.90 / 0.27; guided diffusion with BC-pilot data 0.66 / 0.55 / 0.00; residual RL trained with a BC pilot 0.86 / 0.46 / 0.02 - i.e. two of the learned baselines are worse than no assistance. The same copilot evaluated with other pilots: laggy 0.99 / 0.92 / 0.65, noisy 0.96 / 0.92 / 0.69, expert 0.98 / 0.93 / 0.74, BC 0.97 / 0.83 / 0.21. Reward = shaping terms (action regularisation, tilt, force, axis alignment, smoothness, termination penalty) + sparse success. The paper describes the learned help as stabilising orientation and amplifying rotation (nut), small rotational corrections at contact and finishing the insertion (gear), and stabilising the end-effector above the hole (peg); it does not describe regrasping or lateral search.
- **Arms / horizon**: Single arm; short-horizon single contact skill per task.
- **Assisted data used for a policy?**: Yes (gear meshing only). Vision-based Diffusion Policy trained on copilot-assisted vs direct-teleoperation demos, 20 test configurations: matched successes - grasp 19/20 vs 6/20, insertion 9/20 vs 0/20; matched attempts - grasp 18 vs 7, insertion 11 vs 1.
- **Limitations**: Authors: assumes user behaviour during surrogate data collection matches behaviour under assistance (no co-adaptation model). Also evident from the method: one copilot per task trained in a tuned simulation with object models and pose tracking; state-based copilot, single arm.
- **Venue source**: https://residual-copilot.github.io/

### Learning Dexterous Manipulation Skills from Imperfect Simulations

- **Who / where**: Elvis Hsieh et al., 2026 — ICRA 2026. Relevance 3/3. [arXiv 2512.02011](https://arxiv.org/abs/2512.02011) · [project](https://dexscrew.github.io) · [code](https://dexscrew.github.io)
- **Summary**: For nut-bolt fastening and screwdriving, an RL policy trained on a crude simulated object is not transferred directly but used as an assistive primitive during real teleoperation, and the resulting real demos (with touch) train the final policy. Pipeline: RL skill from a crude simulation -> skill-assisted real teleoperation -> tactile behaviour-cloning policy.
- **How the assist is obtained**: RL in simulation with deliberately simplified object models (IsaacGym, 8192 envs; a thick triangular nut or polygonal handle on a revolute joint - no accurate thread or CAD). The resulting finger-rotation policy is used as a skill primitive inside teleoperation: the human moves the wrist and decides when to trigger the skill, the RL skill moves the fingers.
- **Human input and sensors**: Meta Quest controller (joystick + buttons). UR5e + 12-DoF XHand with fingertip tactile arrays (120 taxels, 3-axis force); no vision used.
- **Tasks and numbers**: Real robot. Skill-assisted teleoperation collected 50 demos each for square and triangular nuts (~80 s each) and 72 screwdriving demos. BC policy with tactile + history: nut-bolt fastening progress 97.5% / 96.3% / 95.0% / 98.8% (square / triangular / unseen hexagonal / unseen cross-shaped); screwdriving 95.0% vs 41.6% for direct sim-to-real (which never completed).
- **Arms / horizon**: Single arm + hand; short-horizon (nut already started on the bolt, screwdriver already seated).
- **Assisted data used for a policy?**: Yes - this is the point of the paper: sim-RL skill -> skill-assisted teleoperation -> tactile BC policy that generalises to unseen nuts and beats direct sim-to-real (95.0% vs 41.6% progress).
- **Limitations**: Teleoperation still limits data scale; nut and screwdriver are pre-placed, so the alignment / start-of-thread phase is not covered; long-horizon assembly would need vision and possibly force-torque sensing.
- **Venue source**: https://arxiv.org/abs/2512.02011

### Human-Agent Joint Learning for Efficient Robot Manipulation Skill Acquisition

- **Who / where**: Shengcheng Luo et al., 2025 — ICRA 2025 (Best Paper Finalist, per project page). Relevance 3/3. [arXiv 2407.00299](https://arxiv.org/abs/2407.00299) · [project](https://norweig1an.github.io/HAJL.github.io/) · code: none found
- **Summary**: A diffusion agent learned from the operator's own demos shares control during camera-hand-tracking teleoperation, and is retrained as data accumulate until it can run alone (gamma = 1). Collection success rose by about 30 points and speed nearly doubled, and policies trained on shared data performed about the same as on human-only data.
- **How the assist is obtained**: From demonstrations, no simulation RL: a DDPM-style diffusion agent is first trained on human-only demos and retrained as data accumulates. Sharing follows 'To the Noise and Back': the human action is diffused forward k steps and denoised by the agent, with control ratio gamma = k/K set by the user or from the angle between the last human and shared action.
- **Human input and sensors**: Vision-based bare-hand teleoperation: the operator's hand pose is obtained with off-the-shelf 3-D hand-pose estimation and hand-pose changes are mapped to the robot by IK. The capture sensor and estimator are not named (one cited reference concerns the Leap Motion controller); the paper notes that pose-estimation errors 'persist' and degrade teleoperation but gives no error or latency figure. Dexterous hand or parallel gripper (models not named); no force sensing mentioned.
- **Tasks and numbers**: Simulation: six settings (pick-and-place, articulated manipulation, push, tool use; hand and gripper), 10 operators - pick-and-place collection success 51.5% -> 87.0% and 45.4% -> 94.1%, speed 176 -> 320 and 120 -> 324 samples/hour. Real robot (gripper, 4 volunteers): success 0.79 vs 0.70, 151 vs 121 samples/hour.
- **Arms / horizon**: Single arm; short multi-stage tasks (134 - 511 steps).
- **Assisted data used for a policy?**: Yes. BC / BC-RNN / Diffusion Policy trained on 40 human-only vs 10 human + 30 shared demos: simulation DP 0.73 vs 0.76, 0.77 vs 0.78, 0.88 vs 0.89 (hand), 0.51 vs 0.60, 0.42 vs 0.67 (gripper); real robot 11/20 vs 12/20 and 16/20 vs 12/20 - reported as comparable quality.
- **Limitations**: No limitations section; small real-world study (4 volunteers); tasks are free-space / light contact, no precise insertion; the agent is the eventual policy, so assisted data stay close to its distribution.
- **Venue source**: https://norweig1an.github.io/HAJL.github.io/

### SharedAssembly: A Data Collection Approach via Shared Tele-Assembly

- **Who / where**: Yansong Wu et al., 2025 — arXiv preprint (v2 July 2026) (venue not verified). Relevance 3/3. [arXiv 2503.12287](https://arxiv.org/abs/2503.12287) · code: none found
- **Summary**: A bilateral teleoperation system that hard-codes two assists for tight-clearance insertion: an axis-alignment constraint on the leader and a contact-triggered wiggle on the follower. In a 29-person study on 0.02 - 0.25 mm clearances it raised success from 91.0% (bilateral) to 97.0% and let non-experts match experts.
- **How the assist is obtained**: Hand-designed, no learning. Leader side: a virtual constraint aligns the leader end-effector axis with the assembly axis, so the operator only commands translation and rotation about that axis. Follower side: a feed-forward sinusoidal 'wiggle' force is added when the in-plane contact force exceeds a threshold. The assembly axis is assumed given.
- **Human input and sensors**: Bilateral leader-follower teleoperation with two identical Franka Panda arms; force feedback rendered from the follower's estimated external joint torque (no dedicated F/T sensor named); two RealSense D435i on the follower for the operator's view. Time delay explicitly out of scope.
- **Tasks and numbers**: Real robot, peg-in-hole with clearances 0.25 / 0.13 / 0.07 mm (40 mm cylinder), 0.02 mm (20 mm cylinder), cuboid and hexagonal prism at 0.10 mm. 30 recruited / 29 analysed participants (8 expert, 10 intermediate, 11 novice). Average success: unilateral 67.4%, bilateral 91.0%, SharedAssembly 97.0%; intermediate users with SharedAssembly 97.2%, above experts with plain bilateral.
- **Arms / horizon**: Single arm; single insertion (move-to-contact + guided insertion).
- **Assisted data used for a policy?**: No. Motivated as data collection for visuo-tactile models, but no policy is trained.
- **Limitations**: Time delay not considered; fixed autonomy allocation; only peg-in-hole (authors list adaptive allocation and other assembly tasks as future work).
- **Venue source**: https://arxiv.org/abs/2503.12287

### Failure-Aware Bimanual Teleoperation via Conservative Value Guided Assistance

- **Who / where**: Peng Zhou et al., 2026 — arXiv preprint (venue not verified). Relevance 3/3. [arXiv 2602.01092](https://arxiv.org/abs/2602.01092) · code: none found
- **Summary**: Learns 'how close to failure am I' from offline teleoperation data including failed episodes and pushes back on the leader arms accordingly. It needs no simulation or object model - only logged successes and failures - and is evaluated on bimanual leader-follower teleoperation.
- **How the assist is obtained**: Offline from teleoperation logs that include failures (no simulation): a conservative critic (CQL plus a short-horizon failure head) is trained on 500 trajectories over 10 tasks to give a success score; the score sets the guidance gain and a learned actor gives the corrective direction. Assistance is rendered as joint-space impedance (haptic guidance) on the leader arms, so the human keeps authority.
- **Human input and sensors**: Two custom 3-D-printed leader arms mirroring the followers, with torque feedback. Followers: two UFACTORY xArm 7; multi-view RGB cameras (front, left, right, wrist); no F/T sensor mentioned.
- **Tasks and numbers**: Real robot, ten bimanual daily-life tasks, 40 trials per task and method: average success >= 98% vs about 80% for FACTR / GELLO / VR baselines, completion time about 25% shorter. Three operators for the baselines.
- **Arms / horizon**: Bimanual; single-stage and multi-step tasks, 30 s episodes.
- **Assisted data used for a policy?**: No.
- **Limitations**: Actor does not enforce contact constraints, which can cause local oscillation and inconsistent haptic feedback; failure awareness is limited to the support of the offline data.
- **Venue source**: https://arxiv.org/abs/2602.01092

### Adaptor: Advancing Assistive Teleoperation with Few-Shot Learning and Cross-Operator Generalization

- **Who / where**: Yu Liu et al., 2026 — ICRA 2026. Relevance 3/3. [arXiv 2604.09462](https://arxiv.org/abs/2604.09462) · [project](https://rainyrobo.github.io/Adaptor/) · code: none found
- **Summary**: A VLA-based assistive teleoperation policy for bimanual low-cost arms - including the AgileX PIPER - that is trained from few demonstrations and made robust to different operators by noise injection. One of its real platforms is a dual AgileX PIPER setup; input is VR controllers and the tasks do not involve tight-tolerance contact.
- **How the assist is obtained**: Few-shot from demonstrations on top of a pretrained VLA (pi0 initialises the VLM and action expert, LoRA-tuned): demonstration trajectories are perturbed with Gaussian noise to model operator variability and compressed to geometry-aware keyframes; an 'Intention Expert' encodes the operator's partial trajectory and conditions the action expert, which generates the assisting action.
- **Human input and sensors**: VR headset + hand-held controllers mapped by IK. Bimanual platforms: simulated ALOHA, AgileX PIPER (two 6-DoF arms, four cameras), Realman (two 7-DoF arms, three cameras); vision + proprioception only.
- **Tasks and numbers**: 11 operators. Success: simulated Insertion 67.3%, Cube Transfer 91.5%; real PIPER Pen Uncapping 89.4%, Shirt Folding 76.1%; real Realman Pen Organisation 90.3%, Cube Stacking 86.1%. Reported average +41.9% success and -32.2% teleoperation time vs baselines, with low variance across operators.
- **Arms / horizon**: Bimanual; short multi-step tasks.
- **Assisted data used for a policy?**: No.
- **Limitations**: Intent recognition degrades when the operator's behaviour leaves the demonstrator distribution (e.g. untrained novices); lower perceived-safety scores.
- **Venue source**: https://arxiv.org/abs/2604.09462

### Stiffness Copilot: An Impedance Policy for Contact-Rich Teleoperation

- **Who / where**: Yeping Wang et al., 2026 — IROS 2026. Relevance 3/3. [arXiv 2603.14068](https://arxiv.org/abs/2603.14068) · [project](https://stiffness-copilot.github.io) · code: none found
- **Summary**: Instead of correcting the commanded pose, the copilot predicts a direction-dependent stiffness matrix from the wrist image while the operator keeps full control of the pose. Labels come from privileged contact forces in simulation; on a real Franka with 18 users it matched low-stiffness safety and high-stiffness efficiency.
- **How the assist is obtained**: Supervised learning from simulation: 16 teleoperated demos per task collected in a simulated environment (Unreal Engine, custom physics); direction-dependent stiffness matrices are inferred from privileged simulator contact forces (kNN pooling, angular force bins, log-Euclidean mean) and used as labels for a small vision policy (frozen DINOv3-small CLS token + 2-layer MLP -> 6 Cholesky parameters). One policy for three tasks; zero-shot sim-to-real.
- **Human input and sensors**: Operator hand pose from OptiTrack motion capture at 120 Hz with a foot-pedal clutch, mapped through RelaxedIK; the operator commands pose only, the policy sets translational stiffness. Robot: Franka Research 3 (Deoxys impedance controller), Bota SensONE force-torque sensor (used for measurement), RealSense D405 wrist camera (policy input, 90 Hz).
- **Tasks and numbers**: Real-robot study, 18 participants, 3 tasks (vase wiping, peg-in-hole with 0.3 mm clearance, cabinet door opening), conditions low / copilot / high constant stiffness. Vase wiping: success 0.76 / 0.87 / 0.24, max force 60.6 / 59.3 / 117.5 N. Peg-in-hole: success 0.67 / 0.81 / 0.70 (n.s.), max force 49.0 / 33.4 / 80.6 N, time 35.4 / 24.2 / 22.0 s. Door: success 0.83 / 0.70 / 0.31. NASA-TLX 49.3 / 38.7 / 52.4.
- **Arms / horizon**: Single arm; short tasks (60 s limit), quasi-static contact.
- **Assisted data used for a policy?**: No (suggested as future work).
- **Limitations**: Only translational stiffness is modulated; wrist camera only, so occluded contact constraints can be missed; quasi-static contact only; generalisation to unseen objects / tasks not evaluated.
- **Venue source**: https://arxiv.org/abs/2603.14068

### DexterityGen: Foundation Controller for Unprecedented Dexterity

- **Who / where**: Zhao-Heng Yin et al., 2025 — RSS 2025. Relevance 3/3. [arXiv 2502.04307](https://arxiv.org/abs/2502.04307) · [project](https://zhaohengyin.github.io/dexteritygen) · code: none found
- **Summary**: A task-agnostic low-level 'foundation controller' is distilled from large-scale simulation RL and prompted by coarse human teleoperation, which it projects onto safe contact-maintaining actions. It is the dexterous-hand counterpart of a copilot that supplies contact behaviour rather than geometry.
- **How the assist is obtained**: RL in simulation, then generative distillation: PPO policies in IsaacGym learn in-hand primitives (anygrasp-to-anygrasp translation / reorientation, free finger motion, fine rotation) over many object meshes; 1e10 transitions (300 GPU-hours) train a diffusion model of fingertip keypoint motion plus an inverse-dynamics model. At run time the human teleoperation command guides diffusion sampling (gradient on keypoint-offset error), projecting unsafe coarse commands onto high-likelihood, stable actions.
- **Human input and sensors**: Manus glove (fingers) + Vive tracker (wrist 6-D); no explicit noise model. Allegro Hand on Franka Panda; proprioception (joint angles) only - no touch, no vision in the controller.
- **Tasks and numbers**: Real robot: in-hand reorientation 12/20 with DexGen vs 0/20 raw teleoperation; multi-stage screwdriver use 16/20, 11/20, 5/20, 3/20 per stage; syringe 15/20, 9/20, 4/20. Simulation: 10 - 100x longer object-holding time under noisy commands.
- **Arms / horizon**: Single arm + multi-finger hand; from primitives to long-horizon tool use.
- **Assisted data used for a policy?**: Not in this paper.
- **Limitations**: No tactile sensing and no vision in the controller; zero-shot sim-to-real may need real-world fine-tuning; later stages of long tasks have low success.
- **Venue source**: https://roboticsproceedings.org/rss21/p103.html

### SUBTA: A Framework for Supported User-Guided Bimanual Teleoperation in Structured Assembly

- **Who / where**: Xiao Liu et al., 2026 — ICRA 2026. Relevance 3/3. [arXiv 2603.10459](https://arxiv.org/abs/2603.10459) · code: none found
- **Summary**: Honda Research Institute's supported bimanual teleoperation: learned intent estimation plus a scene-graph plan decides when to switch on hand-designed snap / align assists during block assembly. It halves placement error, but the assists are geometric and depend on marker-tracked parts and known goal structures.
- **How the assist is obtained**: Hybrid: a learned intention estimator (graph network with self-attention, trained on 495 teleoperation demos = 480 min with nine action labels plus task labels) selects a goal scene graph; a rule-based scene-graph planner (graph edit distance to predefined goal graphs) decides the next step; nine hand-designed, context-dependent motion assists (snap, align, grasp, release) are switched on by thresholds. Requires predefined goal graphs of the assembly.
- **Human input and sensors**: VR teleoperation (HTC Vive Pro Eye headset, scene rendered in RViz); block poses from ArUco markers seen by three RealSense D435 - i.e. assistance relies on marker-based object pose. No force sensing.
- **Tasks and numbers**: 12 participants, bimanual block-assembly tasks: position error 0.016 m vs 0.033 m (standard teleoperation), orientation error 1.9 deg vs 4.9 deg, success 75.0% vs 55.6%, time 79.2 s vs 83.7 s, lower mental demand (p = 0.002).
- **Arms / horizon**: Bimanual; multi-step structured assembly.
- **Assisted data used for a policy?**: No.
- **Limitations**: Small sample (N = 12); sense-of-agency gain not significant; predefined goal graphs and fiducial markers; blocks with loose tolerances rather than tight-fit or threaded parts.
- **Venue source**: https://arxiv.org/abs/2603.10459

### PATO: Policy Assisted TeleOperation for Scalable Robot Data Collection

- **Who / where**: Shivin Dass et al., 2023 — RSS 2023. Relevance 2/3. [arXiv 2212.04708](https://arxiv.org/abs/2212.04708) · [project](https://clvrai.com/pato) · [code](https://clvrai.com/pato)
- **Summary**: A learned policy takes over the repetitive parts of demonstration collection and requests the human only when it is uncertain which subtask to do. It reduces operator load and lets one person run several robots; policies trained on the assisted data were about as good as on unassisted data collected in 2.5x the time.
- **How the assist is obtained**: From prior data, no simulation RL: a hierarchical assistive policy (conditional-VAE subgoal predictor + ensemble of 5 LSTM low-level policies) is trained on a pre-collected dataset (120 demos kitchen, 60 demos IKEA-sim). It acts autonomously and asks for the human when ensemble disagreement or subgoal variance exceed thresholds, or when the human overrides.
- **Human input and sensors**: DualShock 4 gamepad; Kinova Jaco 2 with front RGB camera + wrist RealSense D435 and proprioception, 10 Hz; no force sensing.
- **Tasks and numbers**: Real robot, kitchen-style long-horizon tasks, 16 participants: side tasks completed 0.25 (unassisted) vs 13.06 (ThriftyDAgger++) vs 15.88 (PATO); teleoperation time 109.5 / 105.9 / 85.0 s. Simulation: IKEA Furniture block stacking, 10 participants, one operator controlling up to four robots.
- **Arms / horizon**: Single arm; long-horizon multi-subtask.
- **Assisted data used for a policy?**: Yes (simulation). BC on four-robot PATO data (28 trajectories collected in 4 min) reached 56.8% vs 61.0% for single-robot unassisted data (28 trajectories, ~10 min).
- **Limitations**: Needs a pre-collected dataset of similar behaviour; real multi-robot deployment untested; scaling with number of robots is sub-linear because of context switching.
- **Venue source**: https://arxiv.org/abs/2212.04708

### DexFLEX: Contact-Aware Foundation Controller for Command-Guided Dexterity

- **Who / where**: Weikang Wan et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2610.14372](https://arxiv.org/abs/2610.14372) · [project](http://dex-flex.github.io) · code: none found
- **Summary**: Follow-up to DexterityGen that treats the teleoperation command as evidence of intent and selects among candidate motions by predicted contact consequence using tactile state. It raised real teleoperation success from 29.2% to 78.3% and also works as the action interface of a learned policy.
- **How the assist is obtained**: RL in simulation (Isaac Gym, procedurally generated objects, any-goal-pose reaching experts) distilled into a state-conditioned consistency-flow motion prior, a latent world model that predicts contact consequences, a score and an inverse-dynamics decoder. At run time 'Draft-Dream-Select': propose motion chunks from the prior and from the user's draft, predict contact outcome, pick the one that follows the command while keeping contact stable.
- **Human input and sensors**: Rokoko glove + Vive Ultimate tracker; trained / tested against degraded commands (additive noise, scaling, delay, missing support finger). 16-DoF LEAP hand on xArm7 with 10x6 FlexiTac tactile pads on each fingertip.
- **Tasks and numbers**: Real robot, six tool-use tasks, two operators, 20 trials per method per task: raw teleoperation 29.2%, DexGen 52.5%, DexFLEX 78.3%. As the low-level interface of a learned visuomotor policy (three tasks): 46.7% vs 13.3% direct joint actions vs 30.0% DexGen.
- **Arms / horizon**: Single arm + hand; long-horizon tool use.
- **Assisted data used for a policy?**: Used as a frozen low-level executor under a learned policy (46.7% vs 13.3% for direct joint actions).
- **Limitations**: Fixed embodiment, needs tactile sensing and a shared fingertip-motion command space; fails under tactile sim-to-real gap or drafts outside the prior's support.
- **Venue source**: https://arxiv.org/abs/2610.14372

### NestDex: Nested Policy Learning with Copilot Assisted Teleoperation for Dexterous Manipulation

- **Who / where**: James Zhao et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2608.13362](https://arxiv.org/abs/2608.13362) · [project](https://aus.bot/research/nestdex) · code: none found
- **Summary**: A 'nested' design in which learned hand skills assist demonstration collection and the final policy is trained on the assisted demos, then deployed without the assist. Supports the claim that copilot-collected data are more consistent and train better policies, for dexterous hands.
- **How the assist is obtained**: From human-hand demonstrations, no simulation: per-skill proprioception-only transformer hand policies are trained on 10 retargeted multi-view human-hand trajectories each; a pretrained vision-language agent picks the active skill from the wrist image. The operator drives the arm with a leader arm and advances the hand skill with a 1-DoF clutch.
- **Human input and sensors**: Leader arm (7-DoF Piper Nero) + 1-DoF clutch. Follower 7-DoF arm with 20-DoF WujiHand, wrist camera, joint positions and efforts.
- **Tasks and numbers**: Real robot, six tasks (four single-arm, two bimanual): demo success 100% on all six with the copilot vs 0 - 75% with AnyTeleop-style direct retargeting. Outer policy (BC on 20 copilot demos per task): Tongs 100%, Bottle 75%, Dual-Object 90%, Ingredient 100%; with AnyTeleop demos 40% / 20% / 75% on the three tasks where demos could be collected.
- **Arms / horizon**: Single-arm and bimanual; multi-stage.
- **Assisted data used for a policy?**: Yes. Copilot-assisted demos train a separate arm + hand visuomotor policy that runs without the inner skills; better than policies trained on directly retargeted demos.
- **Limitations**: No generalisation to unseen objects shown; statistical significance of closed-loop differences not established.
- **Venue source**: https://arxiv.org/abs/2608.13362

### Towards Human-Like Manipulation through RL-Augmented Teleoperation and Mixture-of-Dexterous-Experts VLA

- **Who / where**: Tutian Tang et al., 2026 — IROS 2026 (Crossref DOI 10.1109/IROS61738.2026.11777427). Relevance 2/3. [arXiv 2603.08122](https://arxiv.org/abs/2603.08122) · [project](https://sites.google.com/view/mode-vla) · code: none found
- **Summary**: An RL-trained in-hand skill is used twice: as a shared-autonomy assistant during bimanual dexterous teleoperation, and as a primitive the learned VLA can trigger. Shows that when the assist produces the fine motion, the policy should learn to call the assist rather than imitate its low-level actions.
- **How the assist is obtained**: RL in simulation: 'IMCopilot' atomic in-hand skills (stable grasp maintenance, in-hand rotation about a given axis) trained with PPO in IsaacLab (asymmetric actor-critic, teacher-student distillation). During teleoperation the operator moves the arms and triggers a skill with a foot pedal; the same skills are later called by the VLA through a trigger output.
- **Human input and sensors**: Upper-body exoskeleton + exoskeleton gloves + VR headset + foot pedals. Bimanual robot, two 7-DoF arms with 22-DoF hands; joint torques and 6-D wrench from ten fingertip tactile sensors.
- **Tasks and numbers**: Real robot: in-hand manipulation success 89% (80/90) with IMCopilot vs 34% (31/90) by direct teleoperation. Four tasks (apple peeling, tube rearranging, gear assembling, charger plugging): MoDE-VLA average 34% vs 15% for pi0.
- **Arms / horizon**: Bimanual (two tasks) and single-arm (two tasks); long multi-stage tasks.
- **Assisted data used for a policy?**: Yes. Assisted demos train the VLA, which calls IMCopilot as a primitive; training the VLA directly on IMCopilot's finger actions instead dropped apple-peel completion from 73% to 25%.
- **Limitations**: None stated; absolute policy success remains low (34% average).
- **Venue source**: https://api.crossref.org/works/10.1109/iros61738.2026.11777427

### HATS: A Human-Agent Teleoperation System for Multi-Arm Data Collection

- **Who / where**: Zesen Lin et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2606.16491](https://arxiv.org/abs/2606.16491) · code: none found
- **Summary**: Splits a multi-arm task so that a person drives two arms and an LLM agent drives the others, and shows the resulting data train policies as well as data from two human operators. The platform is four AgileX Piper arms; the assist works at the level of whole sub-tasks, not precision.
- **How the assist is obtained**: Training-free agent: an LLM planner (Gemini Flash-Lite class) decomposes the task and calls motion primitives (pick, place, pour, go home, Cartesian / joint / gripper moves) for two assistive arms, with Qwen-VL for semantic placement and AnyGrasp for grasps; the operator corrects it by voice ('pause', 'retry', 'stop').
- **Human input and sensors**: GELLO-style leader arms for the two primary arms + microphone. Four 7-DoF AgileX Piper arms; one RealSense D455 and two D435.
- **Tasks and numbers**: Real robot, seven four-arm tasks, 20 trials each: one operator with HATS 86.4% success / 10.25 s vs a two-human team 90.0% / 9.95 s.
- **Arms / horizon**: Four arms (two human-driven, two agent-driven); short tasks grouped by coupling.
- **Assisted data used for a policy?**: Yes. Diffusion Policy / DP3 trained on 100 demos per task: task-completion rate 71.3% (HATS data) vs 70.3% (two-human data) for DP, 70.0% vs 68.2% for DP3 - equivalent quality.
- **Limitations**: Relies on predefined primitives, structured decomposition and explicit voice supervision; not suited to fast, tightly coupled motion.
- **Venue source**: https://arxiv.org/abs/2606.16491

### XRoboToolKit-T: Teleoperation with High Stability and Precision with Tactile Sensing for Contact-rich Manipulation

- **Who / where**: Xiwen Dengxiong et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2609.16437](https://arxiv.org/abs/2609.16437) · code: none found
- **Summary**: A bimanual headset-hand-tracking teleoperation stack with tactile-driven assistance (force stabilisation plus VLA-predicted small corrections) aimed at contact-rich data collection. Relevant design, weak evidence.
- **How the assist is obtained**: Two tactile assist modules on the robot side: a hand-designed 'stabiliser' (~20 Hz) that infers pseudo shear force from the normal-pressure distribution and scales commands accordingly, and a 'refiner' (~7 Hz) in which a VLA takes tactile images + task text and outputs small xyz corrections (training data not stated).
- **Human input and sensors**: PICO 4 Ultra headset hand tracking (26 joints) or controller. Dual UR5e with Robotiq grippers carrying 6x5 piezoresistive tactile arrays, or dexterous hands with tactile arrays.
- **Tasks and numbers**: Real robot: syringe insertion into a venipuncture pad (baseline bent the needle and tripped an emergency stop; assisted system succeeded - no counts), pipette liquid transfer, grasping; 9.6 vs 8.5 manipulations per minute with vs without the tactile modules.
- **Arms / horizon**: Bimanual; short tasks.
- **Assisted data used for a policy?**: No (motivated as data collection; only collection throughput reported).
- **Limitations**: Thin evaluation - no success counts, no user study, operators not stated.
- **Venue source**: https://arxiv.org/abs/2609.16437

### DexTeleop-0: Force-Aware Bimanual Dexterous Teleoperation with Ego-Centric Perception towards Shared Autonomy

- **Who / where**: Haichao Liu et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2606.23431](https://arxiv.org/abs/2606.23431) · [project](https://henryhcliu.github.io/dexteleop-0) · code: none found
- **Summary**: Robot-side contact-force correction layered under vision-tracked bimanual dexterous teleoperation, formulated as a small QP rather than a learned policy. Shows the 'human gives motion, robot regulates contact force' split with tactile hands.
- **How the assist is obtained**: Model-based, no learning: a real-time residual QP adds bounded hand-joint corrections to the human tracking command, using a contact-stiffness x Jacobian model to track per-contact fingertip force vectors and regularise the predicted contact moment. Arm commands are left untouched.
- **Human input and sensors**: Egocentric hand tracking with a Meta Quest 3. Two UR7e arms with 22-DoF Sharpa hands (tactile images with force vectors) or Wuji hands (joint current only).
- **Tasks and numbers**: Simulation replay (100 trials), final-stage success: Ball Assembly 91% with the full method vs 88% with force tracking alone (11% with no residual, per the paper body); Stir in Cup 62% vs 49% with force tracking alone. Hardware (10 trials): e.g. food placement 40% -> 80%. Seven operators (5 novice, 2 experienced).
- **Arms / horizon**: Single-arm and bimanual tasks (ball assembly, gear mesh, peg insertion, stirring, tube operation).
- **Assisted data used for a policy?**: No.
- **Limitations**: Depends on tactile sensing and stiffness estimates; assumes fixed contacts and negligible object motion; small user samples.
- **Venue source**: https://arxiv.org/abs/2606.23431

### End-to-End Dexterous Arm-Hand VLA Policies via Shared Autonomy: VR Teleoperation Augmented by Autonomous Hand VLA Policy for Efficient Data Collection

- **Who / where**: Yu Cui et al., 2025 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2511.00139](https://arxiv.org/abs/2511.00139) · [project](https://dexvla-seed.github.io/dex-vla) · code: none found
- **Summary**: Divides teleoperation so that a learned tactile hand policy handles the fine part and the human only moves the arm, then trains a single policy on the result. Same macro / micro split as IMCopilot and DexScrew, for grasping.
- **How the assist is obtained**: From demonstrations: an autonomous hand policy (LSTM cloned from 68 force-controller and 150 teleoperated demos, then a pi0-based VLA with vision + touch) controls the 12-DoF hand, while the VR operator controls only the arm end-effector pose ('macro / micro' division).
- **Human input and sensors**: VR controller. UR3e + 12-DoF XHand with fingertip tactile arrays; three RGB-D cameras.
- **Tasks and numbers**: Real robot, pick-and-place and cluttered-table clearing: hand policy 95.5% grasp success over 50 objects; final end-to-end arm-hand policy 88.7% average (91.7% seen, 85.6% unseen objects). No number for collection efficiency vs full teleoperation.
- **Arms / horizon**: Single arm + hand; short-horizon grasping.
- **Assisted data used for a policy?**: Yes. 100 shared-autonomy demos train an end-to-end arm + hand VLA; failures are corrected by teleoperation and added for retraining.
- **Limitations**: Described by the authors as an initial proof of concept; grasping only.
- **Venue source**: https://arxiv.org/abs/2511.00139

### Hierarchical Deep Learning for Intention Estimation of Teleoperation Manipulation in Assembly Tasks

- **Who / where**: Mingyu Cai et al., 2024 — ICRA 2024. Relevance 1/3. [arXiv 2403.19770](https://arxiv.org/abs/2403.19770) · code: none found
- **Summary**: The intention-estimation component that SUBTA later builds on: recognise which assembly action and task the teleoperator is performing. Only the abstract was read.
- **How the assist is obtained**: Supervised learning of the operator's intention at two levels (low-level action, high-level task) with a hierarchical dependency loss and multi-window inputs; intended as the trigger for shared-control assistance.
- **Human input and sensors**: VR setup teleoperating robot hands in simulation.
- **Tasks and numbers**: Various simulated assembly tasks: higher prediction accuracy and earlier intention identification than non-hierarchical models (abstract; no numbers).
- **Arms / horizon**: Bimanual hands in simulation; multi-step assembly.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2403.19770

### ResPilot: Teleoperated Finger Gaiting via Gaussian Process Residual Learning

- **Who / where**: Patrick Naughton et al., 2024 — CoRL 2024. Relevance 1/3. [arXiv 2409.09140](https://arxiv.org/abs/2409.09140) · [project](http://respilot-hri.github.io) · code: none found
- **Summary**: Learns a small per-operator residual on the human-to-robot mapping itself, plus operator-toggled contact constraints. Background for correcting systematic input-mapping error with minutes of calibration.
- **How the assist is obtained**: A per-finger residual Gaussian process, fitted from 24 calibration poses (about 4.5 min per operator), corrects an optimisation-based hand retargeter; the operator can also lock a fingertip to move in concert with the thumb (foot pedal) to keep contacts stable.
- **Human input and sensors**: Manus glove; Allegro hand (tactile sensors present but unused).
- **Tasks and numbers**: Real hand, two operators, six finger-gaiting tasks: fingertip workspace +39%, average success 80%.
- **Arms / horizon**: Single hand; short in-hand tasks.
- **Assisted data used for a policy?**: No.
- **Limitations**: Calibration poses are robot-specific; constraints toggled by foot pedal; no force adjustment.
- **Venue source**: https://arxiv.org/abs/2409.09140


## Generative copilots: diffusion / flow shared autonomy and steering of pretrained policies

### FlashBack: Consistency Model-Accelerated Shared Autonomy

- **Who / where**: Luzhe Sun et al., 2025 — CoRL 2025. Relevance 3/3. [arXiv 2505.16892](https://arxiv.org/abs/2505.16892) · [project](https://ripl.github.io/CSA-website/) · [code](https://github.com/ripl/FlashBackSharedAutonomy)
- **Summary**: Makes diffusion-style shared autonomy real-time by distilling it into a one-step consistency model, and is one of the few diffusion copilots evaluated on real peg insertion with users (66.7% -> 83.3%). The expert data still come from RL experts trained in simulation.
- **How the assist is obtained**: From expert demonstrations: an EDM diffusion teacher is trained on state-action-next-state transitions of expert policies (SAC for Lunar Lander and peg insertion, PPO for charger plugging; 200K transitions in simulation) and distilled into a consistency model, so the user's action - treated as a noised sample at level alpha - is corrected in a single network evaluation (~11 ms).
- **Human input and sensors**: Hand-held Meta Quest 3 controller. Surrogate pilots are corrupted experts (noisy, laggy, noised, slow) with a flaw parameter. Simulation: Lunar Lander, ManiSkill peg insertion, charger-plug insertion; real UR5 peg insertion. State-based.
- **Tasks and numbers**: Lunar Lander noisy surrogate: 85.0% vs 55.7% for the DDPM copilot, with 1 vs 24 function evaluations. Real UR5 peg insertion, 10 participants: success 66.7% -> 83.3%, time 28.4 s -> 24.1 s.
- **Arms / horizon**: Single arm; short-horizon insertion.
- **Assisted data used for a policy?**: No.
- **Limitations**: Degrades for heavily flawed pilots; sensitive to variance of the demonstration data; assistance strength alpha should be adapted online but is fixed.
- **Venue source**: https://ripl.github.io/CSA-website/

### Flow Control: Steering Vision-Language-Action Models with Simple Real-Time Inputs

- **Who / where**: Jonathan C. Kao et al., 2026 — CoRL 2026. Relevance 3/3. [arXiv 2606.10180](https://arxiv.org/abs/2606.10180) · [project](https://jcykao.github.io/flowcontrol/) · code: none found
- **Summary**: User input is injected as the initial noise of a flow-matching VLA, so crude keyboard commands steer the policy while the flow keeps actions in-distribution. Steered trajectories are then used to fine-tune the VLA (48% -> 100% on cup stacking), a direct example of assisted data improving the autonomous policy.
- **How the assist is obtained**: No training: the user's command (a held key -> ~1 cm/s end-effector velocity -> joint velocities via IK, scaled) is written into the first 8 of 16 steps of the initial condition x0 of the flow-matching action expert of pi0.5-DROID; deterministic flow integration then pulls it toward the VLA's action distribution. Gripper never commanded by the user.
- **Human input and sensors**: Keyboard, six directions; inputs described as crude, no noise model; users held a key on 17.9% of time steps. Franka Panda, DROID setup (ZED scene camera + ZED Mini wrist camera), 15 Hz; no force sensing.
- **Tasks and numbers**: Real robot, 16 users: Marker-in-Bowl success 53.3% (autonomous) -> 99.4%; Cup-Stacking 48.0% -> 87.7%, time 50.3 s -> 35.2 s. Across-user variance of completion time 32x / 2.8x lower than Quest teleoperation. LIBERO with a scripted controller: 27/50 -> 47/50 and 23/50 -> 33/50.
- **Arms / horizon**: Single arm; short pick-and-place up to cup stacking.
- **Assisted data used for a policy?**: Yes. pi0.5 fine-tuned (BC) on 60 successful flow-control trials: Cup-Stacking autonomous success 48% -> 100% (25 trials); LIBERO 41.1% -> 75.6%, vs 47.8% when fine-tuning on the VLA's own successes.
- **Limitations**: Actions stay near the VLA distribution, so a VLA committed to a goal is hard to steer and behaviours the VLA cannot already produce are unreachable; one VLA family and one embodiment; not applicable to autoregressive-token VLAs.
- **Venue source**: https://arxiv.org/abs/2606.10180

### SAPS: Shared Autonomy for Policy Steering by Blending Teleoperation with a Pretrained VLA

- **Who / where**: Crystal Zhou et al., 2026 — arXiv preprint (venue not verified). Relevance 3/3. [arXiv 2606.15568](https://arxiv.org/abs/2606.15568) · [project](http://shared-autonomy-policy.github.io) · code: none found
- **Summary**: Action-level blending of a gamepad command with a frozen pi0.5 VLA, with three simple arbitration rules and no retraining. It turns an 8.3%-success autonomous policy and 34.5%-success teleoperation into up to 77.4% on hardware, but the tasks are pick-and-place level, not contact-rich.
- **How the assist is obtained**: No training of an assist: a pretrained pi0.5 VLA (fine-tuned checkpoints for LIBERO / CALVIN / DROID) supplies action chunks, and the human command is combined with them after inference by one of three arbitration rules - Takeover (alpha=0 while the human moves the stick), Blending (alpha=0.5), Cosine (alpha = sigmoid(6 cos(theta)) of the angle between human and VLA action).
- **Human input and sensors**: Gamepad (Xbox Adaptive Controller for the user with quadriplegia), viewing a webcam stream; ~15 ms controller-to-robot latency, no noise model. Franka Panda with third-person + wrist RGB cameras and proprioception; no force sensing.
- **Tasks and numbers**: 14-person study: hardware success full autonomy 8.3%, teleoperation 34.5%, Takeover 77.4%, Cosine 67.2%, Blending 64.3%; human input ~45% of the time; NASA-TLX -20.8% (sim) / -28.2% (hardware). LIBERO with >= 0.15 m object displacement: pi0.5 22.9% vs Blending 94.4%. CALVIN 5-chain: 63.3% -> 76.7% with human input on 13.7% of steps. Case study with one user with quadriplegia.
- **Arms / horizon**: Single arm; mostly short pick-and-place / drawer tasks, CALVIN 5-subtask chains.
- **Assisted data used for a policy?**: No.
- **Limitations**: Needs a human at test time and depends on operator timing / skill; fails when the policy is confidently wrong (no intent, uncertainty or safety estimate); blending can drive objects into obstacles; limited tasks, embodiments and backbones.
- **Venue source**: https://arxiv.org/abs/2606.15568

### Assistron: Bayesian Shared Autonomy with Off-the-shelf Vision-Language-Action Models

- **Who / where**: Pinhao Song et al., 2026 — arXiv preprint (venue not verified). Relevance 3/3. [arXiv 2606.23147](https://arxiv.org/abs/2606.23147) · [code](https://github.com/mousecpn/Assistron)
- **Summary**: Shared autonomy written as Bayesian inference: the VLA is the prior, the joystick command is the measurement, and flow-matching guidance samples the posterior. Formally this is a Gaussian-measurement (precision-weighted) fusion of command and policy prior carried out inside flow sampling; in a 17-person study it lowered workload but did not beat direct joystick control on success (91.3% vs 96.3%).
- **How the assist is obtained**: Frozen pi0.5 (flow-matching VLA) is the action prior; the joystick command u is treated as a Gaussian measurement of the intended action, p(a|u) ~ N(u; a, Sigma_u) p(a), and the posterior is sampled by adding a guidance term to the flow field (identity-Jacobian approximation for real time). A ResNet-18 on wrist images (trained on > 12k frames, 81.2% accuracy) detects interaction phases and asks the user to step in. Voice prompts via Whisper.
- **Human input and sensors**: Low-bandwidth joystick with haptic cue + voice; input noise modelled only as a diagonal covariance Sigma_u. Single-gripper arm with wrist camera; no force sensing. 15 Hz shared-control update with real-time chunking (60 ms VLA inference).
- **Tasks and numbers**: Real robot, 17 novices, 'scene recovery' with 5 sub-tasks (open drawer, objects into drawer / box / cups; 7 min cap): partial success Assistron 91.3%, direct joystick 96.3%, VLA alone 13.7%; time 324.5 s vs 305.9 s; autonomy active 43.5% of the time; significantly lower mental and physical NASA-TLX (p < 0.001). Guidance cut jerk RMS 6.7x vs diffusion-style initialisation.
- **Arms / horizon**: Single arm; long-horizon (5 sub-tasks, minutes).
- **Assisted data used for a policy?**: No.
- **Limitations**: Bounded by the frozen VLA (semantic failures cannot be fixed locally); assumes user corrections lie inside the VLA action distribution; only able-bodied novices tested. Success and time were not better than direct joystick - the gain is workload.
- **Venue source**: https://arxiv.org/abs/2606.23147

### To the Noise and Back: Diffusion for Shared Autonomy

- **Who / where**: Takuma Yoneda et al., 2023 — RSS 2023. Relevance 2/3. [arXiv 2302.12244](https://arxiv.org/abs/2302.12244) · [project](https://diffusion-for-shared-autonomy.github.io/) · [code](https://github.com/ripl/diffusion-for-shared-autonomy)
- **Summary**: Introduced partial forward-then-reverse diffusion of the user's action as a goal-agnostic copilot that needs only demonstrations of good behaviour. Established the noisy / laggy surrogate-pilot protocol later reused by IDA, CSA and Residual Copilot.
- **How the assist is obtained**: From expert demonstrations only (no reward, no user model, no goal set): a state-conditioned DDPM over actions is trained on goal-stripped expert state-action pairs; at run time the user's action is noised by a forward-diffusion ratio gamma (0.4 for Lunar Lander / Reacher, 0.2 for Block Pushing; K = 50) and denoised back, which trades fidelity to the user against conformity to expert behaviour.
- **Human input and sensors**: Two-joystick game controller. Surrogate pilots: 'noisy' (uniform random action with probability p) and 'laggy' (repeat previous action with probability p). State-based; no force or vision.
- **Tasks and numbers**: Lunar Lander: noisy surrogate success 20.7% -> 68.0%; Lunar Reacher 14.3% -> 45.3%; Block Pushing correct-goal rate 62.3% -> 75.7%. Humans in simulation (17 participants): Lunar Lander 1.8% -> 32.4%. Real UR5 block pushing (14 participants): 0.89 -> 1.00.
- **Arms / horizon**: Single arm (UR5 pushing) / 2-D control; short-horizon.
- **Assisted data used for a policy?**: No.
- **Limitations**: No mechanism for the mismatch between pilot-visited and expert-visited states; assumes the user's intent has non-zero likelihood in the demonstrations; a high gamma ignores the user's goal; gamma is fixed.
- **Venue source**: https://diffusion-for-shared-autonomy.github.io/

### DiSCo: Diffusion Sequence Copilots for Shared Autonomy

- **Who / where**: Andy Wang et al., 2026 — HRI 2026. Relevance 2/3. [arXiv 2603.22787](https://arxiv.org/abs/2603.22787) · [project](https://sites.google.com/view/disco-shared-autonomy/) · code: none found
- **Summary**: Extends diffusion shared autonomy from single actions to action sequences that stay consistent with the user's recent inputs, and tests it on a real arm with artificially corrupted joystick input. Absolute success on the multi-step drawer task stays low (0.42).
- **How the assist is obtained**: From demonstrations: a CNN diffusion policy over action sequences (200 SpaceMouse demos for Block Choice, 120 for Drawers). The denoising process is seeded with the user's recent actions (forward-diffused k_sw steps) and inpainted with them for k_ip steps, with hyper-parameters for conformity to the expert, alignment with the user and responsiveness.
- **Human input and sensors**: SpaceMouse, deliberately corrupted for the study (3-frame delay with p = 0.95, sign flips with p = 0.5). Real Franka Panda; MetaDrive simulation with a corrupted expert as surrogate human.
- **Tasks and numbers**: Real robot, 10 participants per task: Block Choice success 0.80 vs 0.45 (no copilot) vs 0.09 (state-based copilot), time 14.9 s vs 17.8 s; Drawers (open, pick, place) 0.42 vs 0.28 vs 0.00. MetaDrive: 0.47 vs 0.20.
- **Arms / horizon**: Single arm; short to multi-step (100 s).
- **Assisted data used for a policy?**: No.
- **Limitations**: Inference delay causes lag; 600 ms observation history may be too short for long tasks; brittle in out-of-distribution states.
- **Venue source**: https://arxiv.org/abs/2603.22787

### Flow-based Policy Adaptation without Policy Updates (GLOVES)

- **Who / where**: Luzhe Sun et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2606.06461](https://arxiv.org/abs/2606.06461) · [project](https://ripl.github.io/GLOVES_web) · [code](https://ripl.github.io/GLOVES_web)
- **Summary**: Same group as 'To the Noise and Back' and CSA: a small expert flow prior acts as a gated corrector for whatever proposes actions, intervening only on out-of-distribution chunks. Evaluated with VLA / program agents rather than human pilots.
- **How the assist is obtained**: From expert demonstrations: a goal-agnostic flow model of expert action chunks (200 - 450 trajectories per task). The reverse flow gives an in-distribution score, converted to a conformal p-value; action chunks proposed by the upstream agent pass unchanged unless flagged (p <= alpha), in which case they are corrected toward the expert prior.
- **Human input and sensors**: The corrected 'agent' is a VLA (FLOWER-based), a code-as-policy agent or a perturbed imitation policy - not a human teleoperator in the reported experiments, although the module is framed as shared control. RGB cameras; UR5 (real), Franka (Robosuite).
- **Tasks and numbers**: Simulation (Slalom, Can, Keypad): Slalom VLA 33.1% -> 76.7%, code-as-policy 63.7% -> 97.7%. Real UR5: charger insertion 18/40 -> 40/40, cup serving 2/30 -> 22/30. No human user study.
- **Arms / horizon**: Single arm; short-horizon, includes one near-contact insertion task.
- **Assisted data used for a policy?**: No.
- **Limitations**: No user study; gate recall is low for laggy-type errors (0.344); extra hyper-parameters.
- **Venue source**: https://arxiv.org/abs/2606.06461

### Shared Autonomy with IDA: Interventional Diffusion Assistance

- **Who / where**: Brandon J. McMahan et al., 2024 — NeurIPS 2024. Relevance 2/3. [arXiv 2409.15317](https://arxiv.org/abs/2409.15317) · code: none found
- **Summary**: Argues that an always-on copilot hurts autonomy and performance, and gates the diffusion copilot with a value-based test so it intervenes only when its action is better for all goals. Simulation only, but the 'intervene only when needed' rule is the main idea reused by later copilots.
- **How the assist is obtained**: Diffusion copilot as in Yoneda et al. trained on 10 M goal-masked state-action pairs from a SAC expert, plus an intervention rule: the copilot action replaces the human action only when an expert Q-function (SAC, trained in simulation) rates it higher for every possible goal. A lower bound on performance relative to the pilot is proved.
- **Human input and sensors**: Two-joystick game controller. Surrogate pilots: noisy (30% random actions) and laggy (85% repeat). Simulation only (Reacher, Lunar Lander); state-based.
- **Tasks and numbers**: Lunar Lander surrogate pilots: noisy 21% -> 83%, laggy 61% -> 100%. Eight human participants: 14.0% pilot-only, 68.2% always-on copilot, 91.7% IDA; participants reported more autonomy with IDA.
- **Arms / horizon**: No real manipulation; short-horizon control.
- **Assisted data used for a policy?**: No.
- **Limitations**: Needs an expert Q-function, obtained by RL in simulation; evaluated only on low-dimensional simulated control.
- **Venue source**: https://neurips.cc/virtual/2024/poster/93699

### HITL-D: Human In The Loop Diffusion Assisted Shared Control

- **Who / where**: Riley Zilka et al., 2026 — ICRA 2026. Relevance 2/3. [arXiv 2605.21460](https://arxiv.org/abs/2605.21460) · code: none found
- **Summary**: Splits the degrees of freedom: the human translates with a joystick while a diffusion policy trained on a single demonstration supplies orientation from the point cloud. A 40% time reduction in a 12-person study; a learned version of 'the assist owns the rotation', as in TASC.
- **How the assist is obtained**: From one expert demonstration per task: a DP3-style point-cloud diffusion policy takes a hand-cropped coloured point cloud and the end-effector position and outputs the end-effector orientation (horizon 1). The user controls translation only; the policy sets orientation.
- **Human input and sensors**: Joystick (translation x, y, z). Kinova Gen3 Lite with a depth camera for the point cloud; no force sensing.
- **Tasks and numbers**: Real robot, 12 non-disabled participants, three tasks (unstack cubes, place screwdriver in a cylinder, shape matching): success 100% / 100% / 97.2%; mean time 62.9 s vs 108.2 s (point-and-go) and 98.0 s (Cartesian mode switching); workload -37%.
- **Arms / horizon**: Single arm; multi-step but reactive one-step prediction; loose-tolerance insertion.
- **Assisted data used for a policy?**: No.
- **Limitations**: Hand-cropped point clouds; no invariance to object / camera / arm changes; one demonstration per task, no generalisation claim; no impaired users.
- **Venue source**: https://arxiv.org/abs/2605.21460

### Inference-Time Policy Steering through Human Interactions

- **Who / where**: Yanwei Wang et al., 2025 — ICRA 2025. Relevance 2/3. [arXiv 2411.16627](https://arxiv.org/abs/2411.16627) · [project](https://yanweiw.github.io/itps/) · code: none found
- **Summary**: Defines the trade-off between aligning a generative policy with human input and pushing it out of distribution, and compares six steering samplers. It is the reference baseline for later VLA-steering work (SAPS, Flow Control, RoboPrompt compare with or build on it).
- **How the assist is obtained**: No training on interaction data: frozen pretrained generative policies (ACT, Diffusion Policy) are steered at inference by biasing sampling toward the human input. Six strategies compared (random sampling, output perturbation, post-hoc ranking, biased initialisation, guided diffusion, stochastic sampling); the proposed stochastic sampling runs annealed MCMC inside diffusion sampling.
- **Human input and sensors**: Three interaction types: a 3-D point goal (pixel click + depth), a trajectory sketch, a physical correction that overwrites the first action steps. RGB-D scene camera, VR system for block stacking.
- **Tasks and numbers**: Maze2D: alignment error 0.12 vs 0.28 for random sampling at 1% collision rate. Simulated block stacking: guided diffusion 83% alignment / 84% constraint satisfaction. Real kitchen (>= 6-step sequences): stochastic sampling 71% alignment, 73% constraint satisfaction, 55% aligned success vs 34% for random sampling. No user study.
- **Arms / horizon**: Single arm; long-horizon multi-step.
- **Assisted data used for a policy?**: No.
- **Limitations**: Expensive sampling; no user study; steering is toward sub-goal or path choice, not continuous control.
- **Venue source**: https://arxiv.org/abs/2411.16627

### RoboPrompt: Intuitive Robot Policy Steering with Sparse Human Input

- **Who / where**: Yanwen Zou et al., 2026 — arXiv preprint (venue not verified). Relevance 1/3. [arXiv 2610.10534](https://arxiv.org/abs/2610.10534) · [project](https://yanwen-zou.github.io/Roboprompt-Website/) · code: none found
- **Summary**: Policy steering from sparse inputs (sketches, points) rather than continuous teleoperation, positioned explicitly against shared-autonomy methods that need teleoperation hardware; steered rollouts are reused as DAgger data.
- **How the assist is obtained**: A reusable 0.77B VLA (Evo-1) trained on 500 play trajectories converts sparse human prompts (drawn trace, target point, coarse direction) into an action draft, which is then refined inside the noise space of the base diffusion / flow policy (progressive biased denoising, noise-augmented flow reversal). Base policy unchanged.
- **Human input and sensors**: Drawing / clicking on the camera image, text directions - no teleoperation hardware. Flexiv Rizon4 with a fixed camera.
- **Tasks and numbers**: Real robot; base policies Diffusion Policy, pi0.5, FastWAM: target progress pi0.5 59.6% -> 77.5%, DP 46.5% -> 71.3%. Small user study (6 volunteers).
- **Arms / horizon**: Single arm.
- **Assisted data used for a policy?**: Yes. Steered rollouts mixed 50/50 with offline data for DAgger: pi0.5 +15.5% success over three tasks, interventions per episode 2.86 -> 1.60.
- **Limitations**: No dexterous end-effectors; trained on limited play data.
- **Venue source**: https://arxiv.org/abs/2610.10534


## VLM / LLM / foundation-model-based intent inference and constraint assistance

### Integrating Open-World Shared Control in Immersive Avatars

- **Who / where**: Patrick Naughton et al., 2024 — ICRA 2024 (pp. 17807-17813, per DBLP). Relevance 3/3. [arXiv 2401.03079](https://arxiv.org/abs/2401.03079) · code: none found
- **Summary**: Shows that perception-derived geometric constraints (lock axes, snap to a plane or circle) raise success on jar unscrewing and plug insertion from 42.7% to 75.8% in a 19-person study, with the operator choosing when to apply them. The constraints are selected by the operator from a menu and applied as hard axis locks / snaps, not as a soft blend.
- **How the assist is obtained**: Hand-designed assistive actions parameterised by open-world perception, no task training: geometric affordances are extracted from an RGB-D camera (planes from the point cloud, circles via Segment Anything) and offered as constrained teleoperation (7 Boolean axis locks), snap-to-plane and snap-to-circle actions through an in-headset menu; a learned predictor ranks the four most likely actions.
- **Human input and sensors**: VR headset + hand controllers with a foot-pedal clutch. TRINA avatar robot (two Franka Panda arms, Robotiq gripper / Psyonic hand, mobile base); only the right arm was used; RealSense L515 for affordances, end-effector force estimates available.
- **Tasks and numbers**: Real robot, N = 19, three tasks with rotational / contact constraints - unscrewing a jar lid, writing on a board, plugging in a plug: success 42.7% (direct teleoperation) vs 68.5% (manual menu) vs 75.8% (predictive menu), p = 0.0004; time 756 s vs 650 s.
- **Arms / horizon**: Single arm used (bimanual platform); each task up to 5 min.
- **Assisted data used for a policy?**: No.
- **Limitations**: Action predictor only 60% accurate on novice behaviour; assumes quasi-static manipulation; tasks had no distractors and used modified objects; automatic grasping and tool-centred shared control left for future work.
- **Venue source**: https://dblp.org/rec/conf/icra/NaughtonNSH24

### From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation

- **Who / where**: Murilo Vinicius da Silva et al., 2026 — arXiv preprint (venue not verified). Relevance 3/3. [arXiv 2607.17323](https://arxiv.org/abs/2607.17323) · [project](https://perception-to-assistance.github.io) · code: none found
- **Summary**: Bare hands are tracked by a single RGB-D camera (measured error 59 mm RMSE) and the error is compensated by VLM-grounded target attraction and MPC collision avoidance. Camera-only teleoperation without assistance scored 0/5 and 1/5; the evaluation has two operators and stops at grasping.
- **How the assist is obtained**: Training-free composition: Qwen3-VL grounds a free-form text prompt to a box and affordance point in the gripper camera, SAM 2 tracks the target across three cameras, cuRobo MPPI-MPC enforces self / environment collision avoidance against an online TSDF map, and an attractive potential field (0.4 m activation radius) pulls the operator's reference toward the grounded grasp frame in the final approach; a gesture can trigger autonomous completion.
- **Human input and sensors**: Bare-hand, markerless input from one RGB-D camera (ZED 2i) with MediaPipe Pose + Hands - no wearables or calibration. Measured tracking error 59 mm RMSE against OptiTrack (21 / 42 / 35 mm in x / y / z). Robot: Boston Dynamics Spot with 6-DoF arm, gripper camera + two body cameras; no force sensing.
- **Tasks and numbers**: Real robot, two operators, 5 trials each: wheel-valve turning and drill pick-and-place - full framework 5/5 and 5/5; teleoperation only 0/5 and 1/5; collision avoidance only 2/5, 2/5; potential field only 3/5, 4/5; autonomous mode 4/5, 4/5.
- **Arms / horizon**: Single arm on a quadruped; short-horizon reach-and-grasp.
- **Assisted data used for a policy?**: No.
- **Limitations**: Two operators only, no baseline interface, no user study or workload measure; grasp frame is a single affordance point; assistance ends at the grasp (no contact phase).
- **Venue source**: https://arxiv.org/abs/2607.17323

### TASC: Task-Aware Shared Control for Relational Telemanipulation

- **Who / where**: Ze Fu et al., 2026 — IROS 2026. Relevance 3/3. [arXiv 2509.10416](https://arxiv.org/abs/2509.10416) · [code](https://github.com/fitz0401/tasc)
- **Summary**: A VLM names which object axes should align and a closed-form solver turns that into rotation assistance while the user translates with a joystick. It is zero-shot across objects; the constraint is purely geometric (axis alignment between two objects) and contact is not handled.
- **How the assist is obtained**: Training-free. Qwen-VL builds an open-vocabulary interaction graph of object relations and, from images with object axes overlaid, predicts axis-alignment constraints between the held and target object; a closed-form optimisation gives the rotation satisfying them. Grasp assistance uses pretrained AnyGrasp; intent inferred with MaxEnt inverse optimal control.
- **Human input and sensors**: Keyboard in simulation, joystick on the real robot; user gives 3-D translation (rotation optional), assistance acts on rotation only. Franka Research 3, one top-down RealSense L515 RGB-D camera; no force sensing used.
- **Tasks and numbers**: Robosuite simulation (10 novices; Banana-Plate, Marker-Mug, Hammer-Peg): Marker-Mug 54.7 s / 95.6 inputs vs teleop 99.9 s / 228.3; Hammer-Peg 72.1 s vs 112.9 s; Banana-Plate teleop faster (54.7 s vs 66.4 s). Real robot (10 novices; Scale-Fruits, Insert-Tube, Open-Drawer): success 0.9 / 0.9 / 1.0; Insert-Tube teleop 0.6.
- **Arms / horizon**: Single arm; two-stage tasks (grasp, then place / insert relative to another object); long-horizon only as a qualitative demo.
- **Assisted data used for a policy?**: No.
- **Limitations**: VLM latency and occasional instability; target-pose (not trajectory) assistance; only axis-based affordances for rigid prehensile tasks; no contact handling.
- **Venue source**: https://arxiv.org/abs/2509.10416

### Casper: Inferring Diverse Intents for Assistive Teleoperation with Vision Language Models

- **Who / where**: Huihan Liu et al., 2025 — CoRL 2025. Relevance 2/3. [arXiv 2506.14727](https://arxiv.org/abs/2506.14727) · [project](https://ut-austin-rpl.github.io/casper/) · code: none found
- **Summary**: A VLM watches the scene and the first seconds of the user's motion, guesses the intended skill and object, and after confirmation executes a library skill. It is the reference for VLM-based intent inference with skill hand-over in long-horizon tasks; precision comes from the pre-built skills, not from the VLM.
- **How the assist is obtained**: Training-free: GPT-4o is prompted zero-shot with images and a snippet of the user's teleoperation to propose and select intents (parallel calls give a confidence); open-world perception with GroundingDINO / Grounded-SAM; execution through a hand-specified library of 88 parameterised skills. The user confirms before the robot takes over.
- **Human input and sensors**: 3Dconnexion SpaceMouse + keyboard confirmation. TIAGo mobile manipulator with head RGB-D camera; no force sensing.
- **Tasks and numbers**: Real robot, 13 participants, three long-horizon mobile-manipulation tasks (Shelf, Toy with five subtasks, Door): success Casper 88.9% vs full teleoperation 76.4% vs baselines 45.0% / 40.3%; time 218.5 s vs 256.0 s; lower cognitive load and higher satisfaction reported.
- **Arms / horizon**: Mobile manipulator (one arm used for skills); long-horizon.
- **Assisted data used for a policy?**: No.
- **Limitations**: Only able-bodied participants; skill library is fixed (no continual skill learning); cannot express fine-grained intents such as motion path or style - assistance is at the level of 'which skill, which object', not contact.
- **Venue source**: https://ut-austin-rpl.github.io/casper/

### Assisting for Open-Ended Tasks: Goal-Oriented Shared Autonomy as a Particle Filter

- **Who / where**: Mengxue Fu et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2609.32576](https://arxiv.org/abs/2609.32576) · [project](https://youtu.be/Ii26XuRqm9c) · code: none found
- **Summary**: Reformulates goal-inference shared autonomy with an open, growing goal set proposed by an LLM, and compares directly against SAPS and CASPER in a user study. Assistance is still goal-reaching with code primitives.
- **How the assist is obtained**: Foundation models, no task training: an LLM transition model proposes new candidate semantic goals as the interaction evolves (particles); weights are updated by the alignment between the human input and each goal's assistance; assistance for a goal is LLM-generated code over low-level primitives; human corrections are compressed to waypoints that condition later skill generation.
- **Human input and sensors**: Joystick; robot arm with a fixed camera and a wrist webcam.
- **Tasks and numbers**: Real robot, 12 participants, tabletop tasks in three scenes, compared with teleoperation, SAPS and CASPER: less time spent teleoperating and higher satisfaction; out of distribution SAPS succeeded about 67% while the method reached 100% after three interactions.
- **Arms / horizon**: Single arm; short tabletop tasks.
- **Assisted data used for a policy?**: No (corrections refine the generated skills online).
- **Limitations**: LLM-generated skills are imperfect and need human intervention.
- **Venue source**: https://arxiv.org/abs/2609.32576

### Robot Trajectron V3: A Probabilistic Shared Control Framework for SE(3) Manipulation

- **Who / where**: Pinhao Song et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2607.09315](https://arxiv.org/abs/2607.09315) · [project](https://mousecpn.github.io/RTV3_page/) · [code](https://mousecpn.github.io/RTV3_page/)
- **Summary**: Shared control as Bayesian inference with a learned trajectory prior and the user command as likelihood, trained entirely on planner-generated simulation data. Same Bayesian-fusion framing as Assistron, restricted to reach-to-grasp.
- **How the assist is obtained**: Learned intent prior from simulated planner data: a transformer CVAE over future SE(3) trajectories conditioned on point cloud, candidate grasps and past motion, trained on 303 objects / 22,265 scenes / 568,277 collision-free cuRobo trajectories. Shared control = Bayesian posterior combining this prior with a likelihood of the user's command.
- **Human input and sensors**: Xbox joystick; Franka Research 3; top-down RGB-D camera.
- **Tasks and numbers**: Real robot, 21 novices, 12 grasping scenes: success 86.9% vs 78.6% direct control vs 74.7% for a hindsight-optimisation baseline; significantly lower completion time than direct control (p = 0.01).
- **Arms / horizon**: Single arm; grasping only.
- **Assisted data used for a policy?**: No.
- **Limitations**: Shift between planner-generated training trajectories and human behaviour; depends on the grasp planner; collisions not strictly excluded; grasping only.
- **Venue source**: https://arxiv.org/abs/2607.09315

### Capability-Aware Arbitration for Semantic Intent-Based Shared Control

- **Who / where**: Zhaoda Du et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2609.25369](https://arxiv.org/abs/2609.25369) · code: none found
- **Summary**: Points out that giving authority to the robot because the human's intent is clear ('over-helping') fails when the autonomous policy itself is unreliable, and adds an online estimate of the VLA's competence to the arbitration. Intent-only arbitration (44%) and fixed blending (10%) were worse than no assistance (83%). Only the abstract was read.
- **How the assist is obtained**: No task training: a VLM infers the human's semantic intent with a confidence, a VLA generates the autonomous action, and the VLA's 'capability confidence' is estimated online from the dispersion and local instability of its sampled action trajectories. A sigmoid arbitration combines Bayesian-filtered intent confidence with capability confidence to set robot authority.
- **Human input and sensors**: Teleoperation device not given in the abstract; VLM + VLA on camera input.
- **Tasks and numbers**: 12 participants, pick-and-place and bidirectional stacking, in- and out-of-distribution: success 92% (proposed) vs 83% manual teleoperation vs 44% intent-only arbitration vs 10% fixed equal blending.
- **Arms / horizon**: Single arm; short tasks.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2609.25369

### I See What You Want: Decoding Hierarchical Operator Intent from Visual Teleoperation History

- **Who / where**: Xiangyi Jia et al., 2026 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2611.16419](https://arxiv.org/abs/2611.16419) · [project](https://see-want.github.io/) · code: none found
- **Summary**: Evidence that off-the-shelf VLMs are poor at reading operator intent from teleoperation video and that a fine-tuned VLM is substantially better, enabling mid-task hand-over to a VLA. Provides a dataset for step / mission recognition during teleoperation. Only the abstract was read.
- **How the assist is obtained**: A VLM fine-tuned on a new dataset (VI AMO: 6,600 teleoperation episodes from eleven robot sources, 13,653 action and 9,702 mission annotations) predicts the operator's current atomic action and overall mission from a short visual history, without any instruction; the predicted mission is then given to a VLA policy that takes over mid-task.
- **Human input and sensors**: Any teleoperation; only the camera history is used for intent prediction.
- **Tasks and numbers**: Sentence-BERT similarity for action / mission: GPT-4o 0.563 / 0.470, fine-tuned model 0.825 / 0.821 (0.726 / 0.717 on unseen labels). Real-world hand-over to a VLA reduced human teleoperation time by 34.6% relative to using GPT-4o for intent, with about 70% lower intent latency.
- **Arms / horizon**: Not specific; mission-level (long-horizon) intent.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2611.16419

### Toward Zero-Shot User Intent Recognition in Shared Autonomy

- **Who / where**: Atharv Belsare et al., 2025 — HRI 2025. Relevance 1/3. [arXiv 2501.08389](https://arxiv.org/abs/2501.08389) · [project](https://sites.google.com/view/zeroshot-sharedautonomy/home) · [code](https://sites.google.com/view/zeroshot-sharedautonomy/home)
- **Summary**: Shows that classic goal-blending shared autonomy can drop the 'known goal set' assumption by taking goals from off-the-shelf perception. Reach-to-grasp only.
- **How the assist is obtained**: Training-free: a wrist RGB-D point cloud is clustered (k from a pretrained YOLOv5 object count) and cluster centroids become candidate goals; confidence combines direction agreement and distance; linear blending u = (1 - a) u_h + a u_r with a <= 0.8.
- **Human input and sensors**: Xbox joystick; Kinova Gen3 with wrist RealSense D435i.
- **Tasks and numbers**: Real robot, 18 participants, pick-and-place, shelving, deceptive grasping: matches an oracle-goal baseline, faster than teleoperation (p = 0.03), better than the oracle baseline when goals change (p < .001).
- **Arms / horizon**: Single arm; short-horizon reaching / grasping.
- **Assisted data used for a policy?**: No.
- **Limitations**: Lighting sensitivity, detector failures; placement locations were given, not perceived.
- **Venue source**: https://arxiv.org/abs/2501.08389

### Conformalized Teleoperation: Confidently Mapping Human Inputs to High-Dimensional Robot Actions

- **Who / where**: Michelle Zhao et al., 2024 — RSS 2024. Relevance 1/3. [arXiv 2406.07767](https://arxiv.org/abs/2406.07767) · [project](https://conformalized-assistive-teleoperation.github.io) · code: none found
- **Summary**: Adds calibrated uncertainty to learned input-to-action assistance, so the system knows when its interpretation of a low-dimensional or imprecise human input should not be trusted. Only the abstract was read.
- **How the assist is obtained**: Learned assistive map from low-dimensional input to high-dimensional action (from demonstrations), extended to predict action quantiles that are calibrated online by adaptive conformal prediction; wide intervals flag inputs / states where the map is unreliable.
- **Human input and sensors**: Low-DoF joystick; 7-DoF Kinova Jaco.
- **Tasks and numbers**: 2-D assistive navigation and two Jaco tasks (cup grasping, goal reaching): the method detects high uncertainty caused by diverse user preferences and by low-precision training trajectories, but cannot tell the two apart (abstract).
- **Arms / horizon**: Single arm; short-horizon.
- **Assisted data used for a policy?**: No.
- **Limitations**: Detects but does not distinguish sources of uncertainty.
- **Venue source**: https://www.roboticsproceedings.org/rss20/p008.html

### LAMS: LLM-Driven Automatic Mode Switching for Assistive Teleoperation

- **Who / where**: Yiran Tao et al., 2025 — HRI 2025. Relevance 1/3. [arXiv 2501.08558](https://arxiv.org/abs/2501.08558) · [project](https://lams-assistance.github.io/) · [code](https://github.com/yirantao1000/lams)
- **Summary**: LLM-based assistance for low-DoF input devices that changes the input mapping rather than the motion. Only the abstract was read.
- **How the assist is obtained**: An LLM chooses which control mode (which robot DoFs the joystick axes drive) to switch to from the task context; no prior demonstrations, and it improves by adding the user's own mode-switch corrections as examples.
- **Human input and sensors**: Low-DoF joystick controlling a high-DoF arm.
- **Tasks and numbers**: Ablation + user study with 10 participants on complex long-horizon tasks: fewer manual mode switches, preferred over alternatives, improves over time (abstract).
- **Arms / horizon**: Single arm; long-horizon.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1109/hri61500.2025.10974127

### ASHA: Assistive Teleoperation via Human-in-the-Loop Reinforcement Learning

- **Who / where**: Sean Chen et al., 2022 — ICRA 2022. Relevance 1/3. [arXiv 2202.02465](https://arxiv.org/abs/2202.02465) · code: none found
- **Summary**: An early example of learning an interface for a noisy, camera-based input (eye gaze from a webcam) by RL from user feedback on top of a pretrained behaviour space. Simulation only. Only the abstract was read.
- **How the assist is obtained**: Offline pre-training gives a latent space of useful high-level robot behaviours; online RL from sparse user feedback then learns the mapping from the user's raw input to that latent space, with hindsight relabelling of what the user meant in failed attempts.
- **Human input and sensors**: Arbitrary high-dimensional noisy input - webcam images of eye gaze (128-D gaze features) mapped to 7-D joint torques.
- **Tasks and numbers**: User study with 12 participants in three simulated manipulation domains (flipping light switches, opening a shelf door, rotating a valve): the mapping is learned from sparse rewards in under 10 minutes of online training (abstract).
- **Arms / horizon**: Single simulated arm; short tasks.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2202.02465

### "No, to the Right" - Online Language Corrections for Robotic Manipulation via Shared Autonomy

- **Who / where**: Yuchen Cui et al., 2023 — HRI 2023. Relevance 1/3. [arXiv 2301.02555](https://arxiv.org/abs/2301.02555) · code: none found
- **Summary**: Shared autonomy in which language corrections reshape the low-dimensional control space the user steers in. Background for language as an assistance channel. Only the abstract was read.
- **How the assist is obtained**: Learned from a handful of demonstrations: language (instruction and online corrections such as 'to the right') is input to a model that produces a low-dimensional control space (latent actions) which the human then drives; each correction refines that control space (LILAC).
- **Human input and sensors**: Low-dimensional controller + spoken / typed language corrections; Franka Emika Panda.
- **Tasks and numbers**: User study on complex manipulation tasks: higher task completion and subjective preference than open-loop instruction following and single-turn shared autonomy baselines (abstract; no numbers).
- **Arms / horizon**: Single arm.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2301.02555


## Virtual fixtures and other geometric / constraint-based assistance

### A Unified Framework for Probabilistic Dynamic-, Trajectory- and Vision-based Virtual Fixtures

- **Who / where**: Maximilian Mühlbauer et al., 2026 — IEEE Transactions on Robotics (T-RO), 2026 (DOI 10.1109/TRO.2026.3751889). Relevance 3/3. [arXiv 2506.10239](https://arxiv.org/abs/2506.10239) · [project](https://youtu.be/t0JxJd0yE7M) · code: none found
- **Summary**: The journal-length consolidation of DLR's probabilistic virtual fixtures: demonstration-learned and vision-based fixtures expressed as Gaussians and fused by precision weighting, with stiffness derived from the fused precision. Precision-weighted (product-of-experts) fusion of fixtures is its core mechanism.
- **How the assist is obtained**: Learned from demonstrations + perception, no RL: (i) a probabilistic dynamical-system fixture learned with Kernelized Movement Primitives for coarse guidance / autonomous phases, (ii) a position-based trajectory fixture (GMM on time-aligned demos) for precise guidance, (iii) a visual-servoing fixture from probabilistic pose detections (mixture of experts). Fixtures are fused by a product of experts = precision-weighted sum of Gaussian wrenches; the precision matrix is decomposed into translational / rotational springs to set impedance gains. Supports manual, semi-automated and fully autonomous modes.
- **Human input and sensors**: Haptic teleoperation and hand guiding. Robots: DLR SARA (hand-guided), HUG (two 7-DoF arms, teleoperation), a 4-DoF arm (automated). Visual detections with (empirically set) covariances.
- **Tasks and numbers**: Real robots; evaluation with expert users reports lower interaction forces and favourable usability vs a baseline (numbers not in the part of the paper that could be read).
- **Arms / horizon**: Single arm per task (bimanual haptic device used as the interface); multi-phase tasks with different fixtures per phase.
- **Assisted data used for a policy?**: No (the fixture itself can be executed autonomously).
- **Limitations**: Dynamical-system policy is not guaranteed to converge; fusion assumes independent, calibrated uncertainties; detection covariances set empirically.
- **Venue source**: https://arxiv.org/abs/2506.10239

### A Probabilistic Approach to Multi-Modal Adaptive Virtual Fixtures

- **Who / where**: Maximilian Mühlbauer et al., 2024 — IEEE Robotics and Automation Letters 9(6):5298-5305, 2024. Relevance 3/3. [link](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf) · code: none found
- **Summary**: Vision-based virtual fixtures whose stiffness follows the pose-detection uncertainty, fused with position-based fixtures by a product of experts, shown on PCB connector insertion. Details beyond the record-page abstract were not read (the full text is a PDF).
- **How the assist is obtained**: Probabilistic, perception-driven: a Mixture-of-Experts model generates visual-servoing fixtures toward detected targets, taking the full pose-detection uncertainty and the teleoperation goal into account; the uncertainty sets fixture stiffness (level of assistance). These are fused with position-based fixtures by a Product of Experts so guidance exists over the whole workspace.
- **Human input and sensors**: Haptic teleoperation; camera-based pose detection of targets with uncertainty (record page; hardware details not on the page read).
- **Tasks and numbers**: Printed-circuit-board insertion into connectors under teleoperation: accurate insertion without manually designing a fixture per connector; performance matches hand-tuned baselines while being more flexible (record-page abstract; no numbers there).
- **Arms / horizon**: Single arm; short-horizon insertion.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://elib.dlr.de/204031/

### Programming by Demonstration for Shared Control with an Application in Teleoperation

- **Who / where**: Martijn J. A. Zeestraten et al., 2018 — IEEE Robotics and Automation Letters 3(3):1848-1855, 2018. Relevance 2/3. [link](https://calinon.ch/papers/Zeestraten-RAL2018.pdf) · code: none found
- **Summary**: Seminal paper for demonstration-learned shared control in which human and automation are combined according to their confidences. Its own user study found a preference benefit but no speed benefit. Details beyond the record-page abstract were not read (PDF only).
- **How the assist is obtained**: Learned from demonstrations of the task; the level of automation is set online by combining the confidence of the learned automation with that of the operator. Implemented both as haptic shared control (guidance forces) and as state shared control (blending of commanded states).
- **Human input and sensors**: Teleoperation with a haptic interface (record page; hardware details not on the page read).
- **Tasks and numbers**: User study: operators preferred the learned shared-control strategies, but task execution time did not improve (record-page abstract).
- **Arms / horizon**: Single arm.
- **Assisted data used for a policy?**: No.
- **Limitations**: By the authors' own result, preference improved but execution time did not.
- **Venue source**: https://publications.idiap.ch/publications/show/3882

### AssistDLO: Assistive Teleoperation for Deformable Linear Object Manipulation

- **Who / where**: Berk Guler et al., 2026 — arXiv preprint (submitted to a journal) (venue not verified). Relevance 2/3. [arXiv 2605.06323](https://arxiv.org/abs/2605.06323) · code: none found
- **Summary**: A bimanual user study showing that the same action-level assist helps novices and is rejected by experts, and that its value depends on the object. Evidence that assistance should adapt to the user. Only the abstract was read.
- **How the assist is obtained**: Model-based: real-time multi-view rope state estimation, visual assistance (overlay), and a geometry-aware shared-autonomy controller built on control barrier functions that funnels the gripper toward a valid grasp while the operator keeps high-level authority.
- **Human input and sensors**: Bimanual teleoperation with multi-view cameras for state estimation (device not in the abstract).
- **Tasks and numbers**: Bimanual knot untangling, N = 22, ropes of different length and stiffness: for naive users the CBF assist raised success from 71% to 88%; experts preferred visual assistance; long compliant ropes benefited more from visual support than from action assistance.
- **Arms / horizon**: Bimanual; multi-step.
- **Assisted data used for a policy?**: No.
- **Limitations**: Benefit depends strongly on operator expertise and object properties - the authors conclude a fixed assistance strategy is not adequate.
- **Venue source**: https://arxiv.org/abs/2605.06323

### Learning Geometry-Aware Virtual Fixtures From Sparse Demonstrations

- **Who / where**: Maximilian Mühlbauer et al., 2026 — arXiv preprint (venue not verified). Relevance 1/3. [arXiv 2609.32958](https://arxiv.org/abs/2609.32958) · code: none found
- **Summary**: Virtual fixtures from very few via points with uncertainty-scaled stiffness and an explicit region of validity. Included as the most recent step of the probabilistic-fixture line; benefits in the user study were modest.
- **How the assist is obtained**: From a few demonstrated via points (three in the example): Linear Quadratic Tracking reformulated on R^3 x SO(3) generates a guiding trajectory; a probabilistic reading of the LQT solution gives a covariance per point, whose inverse scales fixture stiffness; a Mahalanobis-distance fading function defines a validity region so the operator can leave the fixture.
- **Human input and sensors**: da Vinci Research Kit: haptic master manipulators, patient-side manipulators.
- **Tasks and numbers**: Cutting tissue phantoms, 10 participants: no effect on completion time, significant effect on cut length (p < .05), non-significant trend on cut offset; no significant NASA-TLX / SUS difference.
- **Arms / horizon**: Single tool; short-horizon path following.
- **Assisted data used for a policy?**: No.
- **Limitations**: Small sample; no workload or usability benefit; parameters not adapted to users.
- **Venue source**: https://arxiv.org/abs/2609.32958

### Shared Autonomy Assisted by Impedance-Driven Anisotropic Guidance Field

- **Who / where**: Sihan Chen et al., 2026 — IEEE Robotics and Automation Letters, 2026 (DOI 10.1109/LRA.2026.3692038). Relevance 1/3. [arXiv 2605.02410](https://arxiv.org/abs/2605.02410) · code: none found
- **Summary**: Addresses the legibility side of shared autonomy: users perform better when they can feel which way the assist is pulling. Only the abstract was read.
- **How the assist is obtained**: Hand-designed, impedance-inspired: on top of intent-inferring shared autonomy, the robot's dynamic response to human input is modulated anisotropically, so motion toward the robot's inferred goal is easy and motion away is damped - a physical channel that tells the user what the robot intends.
- **Human input and sensors**: Two teleoperation interfaces (not named in the abstract).
- **Tasks and numbers**: User studies in three scenarios: better task performance, human-robot agreement and subjective experience than standard shared autonomy (abstract; no numbers).
- **Arms / horizon**: Single arm.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1109/lra.2026.3692038

### A Safety-Aware Shared Autonomy Framework with BarrierIK Using Control Barrier Functions

- **Who / where**: Berk Guler et al., 2026 — ICRA 2026. Relevance 1/3. [arXiv 2603.01705](https://arxiv.org/abs/2603.01705) · [project](https://berkguler.github.io/barrierik) · code: none found
- **Summary**: Notes that linear blending of two individually safe commands can be unsafe, and adds a hard-constraint filter after the blend. Free-space collision avoidance only.
- **How the assist is obtained**: Hand-designed: operator pose and a heuristic reference pose are blended (linear position, SLERP orientation, sigmoid weight on their disagreement), then control barrier functions inside an optimisation-based IK solver enforce collision constraints on the blended command; a small network predicts self-collision distances.
- **Human input and sensors**: HTC Vive controllers in a Unity VR scene; simulated 7-DoF arm (no physical hardware).
- **Tasks and numbers**: Simulation: constraint-violation time 0.53% vs 4.26% (shelf) and 0.84% vs 4.04% (dynamic obstacle) against a soft-penalty baseline. VR study with 10 participants (pick three cubes into a basket): higher perceived safety and trust, differences not statistically significant.
- **Arms / horizon**: Single arm; short pick-and-place.
- **Assisted data used for a policy?**: No.
- **Limitations**: Hard safety causes detours and higher joint jerk; conservative for moving obstacles; no physical-robot test; user-study differences not significant.
- **Venue source**: https://arxiv.org/abs/2603.01705

### GeoSACS: Geometric Shared Autonomy via Canal Surfaces

- **Who / where**: Shalutha Rajapakshe et al., 2026 — HRI 2026 (DOI 10.1145/3757279.3785579; arXiv version April 2024). Relevance 1/3. [arXiv 2404.09584](https://arxiv.org/abs/2404.09584) · code: none found
- **Summary**: A geometric, few-demonstration alternative to learned latent-action shared autonomy: the user steers within a demonstrated tube. Only the abstract was read.
- **How the assist is obtained**: From as few as two demonstrations: possible robot trajectories are represented as a canal surface (a tube around a spine curve, extended to orientation); the robot moves along the canal autonomously and low-dimensional user corrections are mapped onto the canal cross-section.
- **Human input and sensors**: Low-dimensional input (e.g. 2-D joystick corrections).
- **Tasks and numbers**: Two preliminary studies, including loading laundry into a washer (abstract; no numbers).
- **Arms / horizon**: Single arm.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1145/3757279.3785579

### A Shared Autonomy Reconfigurable Control Framework for Telemanipulation of Multi-arm Systems

- **Who / where**: Idil Ozdamar et al., 2022 — IEEE Robotics and Automation Letters, 2022 (DOI 10.1109/LRA.2022.3191200). Relevance 1/3. [arXiv 2207.09813](https://arxiv.org/abs/2207.09813) · [project](https://youtu.be/zef-86tK8xU) · code: none found
- **Summary**: A reconfigurable multi-arm telemanipulation scheme where the operator switches between independent and coordinated control modes, with impedance transferred from the human. Background for bimanual / multi-arm coordination modes. Only the abstract was read.
- **How the assist is obtained**: Hand-designed control architecture: the operator chooses, through the interface, whether each arm acts independently, as one of a cooperating pair, or as a 'finger' of a virtual large hand; tele-impedance lets the robots copy the operator's arm impedance as well as position for tasks with physical interaction.
- **Human input and sensors**: Operator arm motion and arm impedance (tele-impedance interface); four 7-DoF Franka Emika Panda arms.
- **Tasks and numbers**: Validated with 8 subjects controlling 4 arms in a telemanipulation task; results reported qualitatively (abstract).
- **Arms / horizon**: Multi-arm (up to four); mode switching over task phases.
- **Assisted data used for a policy?**: No.
- **Limitations**: Only qualitative results.
- **Venue source**: https://api.crossref.org/works/10.1109/lra.2022.3191200


## Human-in-the-loop policies that share control in time (takeover, corrections)

### BlenDAgger: Blended Shared Control for Interactive Imitation Learning

- **Who / where**: Cailyn Smith et al., 2026 — arXiv preprint (venue not verified). Relevance 3/3. [arXiv 2609.37599](https://arxiv.org/abs/2609.37599) · code: none found
- **Summary**: Shows that when corrections are collected under blended shared control instead of full takeover, the fine-tuned policy is better (+30 points on two real tasks), because the correction data are smoother and closer to the policy's own distribution. Direct evidence that the way control is shared changes downstream policy quality.
- **How the assist is obtained**: No separate assist model: during a human intervention on a running diffusion policy, the executed action is (1 - alpha) human + alpha policy per DoF group ({x, y}, {z}, {roll, pitch, yaw}); alpha is a sigmoid of human-policy cosine similarity and a kNN policy-confidence term, scaled by input magnitude and smoothed.
- **Human input and sensors**: SpaceMouse (simulation, user study) or Oculus controller (expert data). Franka Panda in simulation, UFACTORY xArm 6 real; external + wrist RGB cameras and proprioception.
- **Tasks and numbers**: Autonomous success after fine-tuning vs HG-DAgger: real Cupboard Stowing 70% vs 40%, Almond Scooping 50% vs 15%; simulation Prepare Coffee 27% vs 19%, Microwave Thawing 12% vs 5%. Transitions between policy and human 57% smoother, 14% higher trajectory similarity to training data. User study n = 14: faster data collection (BF = 13.32).
- **Arms / horizon**: Single arm; long-horizon household tasks.
- **Assisted data used for a policy?**: Yes - the purpose. The blended (executed) action is the training label; training on the raw human action instead gave lower success (0.23 vs 0.27).
- **Limitations**: Fixed arbitration parameters and DoF grouping; few skilled operators; little gain from non-expert data.
- **Venue source**: https://arxiv.org/abs/2609.37599

### RoboCopilot: Human-in-the-loop Interactive Imitation Learning for Robot Manipulation

- **Who / where**: Philipp Wu et al., 2025 — arXiv preprint (venue not verified). Relevance 2/3. [arXiv 2503.07771](https://arxiv.org/abs/2503.07771) · code: none found
- **Summary**: A bilateral bimanual teleoperation system built so that human and policy can swap control seamlessly, used for DAgger-style interactive learning. Relevant as the bimanual counterpart where control is shared in time (takeover) rather than blended. A search snippet listed CoRL 2024 as venue; this could not be confirmed on the arXiv page.
- **How the assist is obtained**: Not an assist on the human: the human takes over a running learned policy at any time through bilateral leader arms that stay synchronised with the robot (roles reverse during policy execution), in HG-DAgger style; the corrections are aggregated to retrain the policy. Blending of policy and expert is used only in simulation experiments.
- **Human input and sensors**: Two 70%-scale kinematic replica leader arms with active motors, gravity compensation and bilateral force feedback, plus Quest controller. 20-DoF mobile bimanual robot with 7-DoF arms and two wrist RealSense D405.
- **Tasks and numbers**: Interactive learning vs offline BC with the same number of trajectories: simulated Robomimic Transport (30 traj.) 0.92 vs 0.65; real part transport (20) 91.7% vs 58.3%; real picking (36) 77.7% vs 66.7%; kitchen dial 20% vs 5%.
- **Arms / horizon**: Bimanual mobile; short and long-horizon (4-subtask kitchen), some contact-rich two-handed tasks.
- **Assisted data used for a policy?**: Yes - intervention data train the policy; consistently better than the same amount of offline demonstrations.
- **Limitations**: Needs a skilled operator; costly hardware; gearbox backlash limits fine manipulation.
- **Venue source**: https://arxiv.org/abs/2503.07771

### TRANSIC: Sim-to-Real Policy Transfer by Learning from Online Correction

- **Who / where**: Yunfan Jiang et al., 2024 — CoRL 2024. Relevance 2/3. [arXiv 2405.10315](https://arxiv.org/abs/2405.10315) · [project](https://transic-robot.github.io/) · [code](https://transic-robot.github.io/)
- **Summary**: The reverse arrangement of a copilot: the simulation-trained policy acts and the human supplies the residual, which is then learned. It is the main real-robot result on screwing a table leg and inserting furniture parts with human-in-the-loop data (Screw 85%, Insert 45%).
- **How the assist is obtained**: Human corrects a simulation-trained policy on the real robot, and a residual is learned from the corrections: base policies are students distilled from PPO teachers in Isaac Gym; a person intervenes with a SpaceMouse when the policy errs; a residual policy with a learned gating classifier is trained from 62 (Stabilize), 434 (Reach and Grasp), 489 (Insert) and 58 (Screw) corrections.
- **Human input and sensors**: 3Dconnexion SpaceMouse; single arm with multi-view cameras giving point clouds.
- **Tasks and numbers**: Real robot, FurnitureBench square-table skills, 20 trials each: Stabilize 100%, Reach and Grasp 95%, Insert 45%, Screw 85% (average 81%); chained into full lamp (160 s) and square-table (550 s) assembly. Under deliberately enlarged sim-to-real gaps: 77% vs 18% for an intervention-weighted-regression baseline.
- **Arms / horizon**: Single arm; long-horizon furniture assembly by chaining skills.
- **Assisted data used for a policy?**: Yes - the corrections train the residual policy that is deployed autonomously.
- **Limitations**: Single-arm tabletop only; the human decides when to intervene; needs simulation policies that already work reasonably (hence object models).
- **Venue source**: https://arxiv.org/abs/2405.10315

### Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning

- **Who / where**: Jianlan Luo et al., 2025 — Science Robotics, 2025 (DOI 10.1126/scirobotics.ads5033). Relevance 2/3. [arXiv 2410.21845](https://arxiv.org/abs/2410.21845) · [project](https://hil-serl.github.io/) · [code](https://hil-serl.github.io/)
- **Summary**: Real-robot RL acquires the contact behaviour directly, with a human correcting during training and no simulation or object model. Only the abstract was read.
- **How the assist is obtained**: Not an assist on teleoperation: real-world vision-based RL that starts from demonstrations and uses human corrections (interventions) during training; no simulation.
- **Human input and sensors**: Human interventions during on-robot RL training; vision-based policies (details not in the abstract).
- **Tasks and numbers**: Dynamic manipulation, precision assembly and dual-arm coordination tasks: near-perfect success after 1 - 2.5 h of real-world training; on average 2x the success rate and 1.8x faster execution than imitation-learning baselines (abstract).
- **Arms / horizon**: Single- and dual-arm; individual precise skills.
- **Assisted data used for a policy?**: Yes - corrections are part of RL training of the autonomous policy.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1126/scirobotics.ads5033

### ARMADA: Autonomous Online Failure Detection and Human Shared Control Empower Scalable Real-world Deployment and Adaptation

- **Who / where**: Wenye Yu et al., 2026 — IEEE Robotics and Automation Letters, 2026 (DOI 10.1109/LRA.2026.3709635). Relevance 1/3. [arXiv 2510.02298](https://arxiv.org/abs/2510.02298) · code: none found
- **Summary**: Automates the decision of when the human should step in, so one person can supervise several robots during deployment-time data collection. Only the abstract was read.
- **How the assist is obtained**: Policy runs autonomously on several robots; an online failure detector (FLOAT) requests human shared control only when needed; the intervention data are used for post-training.
- **Human input and sensors**: Human teleoperation on request; multi-robot deployment (details not in the abstract).
- **Tasks and numbers**: Four real-world tasks: failure detection about 95% accurate (over 20 points above prior methods); more than 4x higher success and more than 2x lower intervention rate over rounds of rollout and post-training than previous human-in-the-loop methods (abstract).
- **Arms / horizon**: not confirmed
- **Assisted data used for a policy?**: Yes - intervention data adapt the policy.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1109/lra.2026.3709635

### HACTS: a Human-As-Copilot Teleoperation System for Robot Learning

- **Who / where**: Zhiyuan Xu et al., 2025 — IROS 2025 (DOI 10.1109/IROS60139.2025.11247309). Relevance 1/3. [arXiv 2503.24070](https://arxiv.org/abs/2503.24070) · code: none found
- **Summary**: Low-cost leader-arm design that keeps leader and follower synchronised so the human can intervene mid-rollout ('human as copilot'). Only the abstract was read.
- **How the assist is obtained**: Hardware, not a learned assist: a low-cost 3-D-printed leader arm whose joints are kept synchronised with the robot during policy execution, so the human can take over at any moment and the corrections are recorded as action-correction data.
- **Human input and sensors**: Kinematically equivalent leader arm with bilateral joint synchronisation, off-the-shelf motors.
- **Tasks and numbers**: Improves imitation-learning recovery and data efficiency and enables human-in-the-loop RL (abstract; no numbers).
- **Arms / horizon**: not confirmed
- **Assisted data used for a policy?**: Yes - intervention data for imitation learning and RL.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://api.crossref.org/works/10.1109/iros60139.2025.11247309


## Evaluation protocols

### Surrogate Assisted Generation of Human-Robot Interaction Scenarios

- **Who / where**: Varun Bhatt et al., 2023 — CoRL 2023 (oral). Relevance 2/3. [arXiv 2304.13787](https://arxiv.org/abs/2304.13787) · code: none found
- **Summary**: An evaluation-protocol paper: instead of testing a shared-autonomy system on a few hand-picked scenes, search automatically for scenarios where it fails, using learned surrogates of human and robot behaviour. Only the abstract was read.
- **How the assist is obtained**: Not an assist - an evaluation method: quality-diversity search generates diverse scenarios that make a shared-control teleoperation system (and a shared-workspace collaboration system) fail; a learned surrogate model predicts human and robot behaviour so that scenarios need not all be simulated.
- **Human input and sensors**: Simulated human models in a shared-control teleoperation domain; failures reproduced with real users / robot.
- **Tasks and numbers**: Efficiently synthesises diverse datasets of challenging scenarios in both domains; the found failures are reproducible in real-world interaction (abstract; no single headline number).
- **Arms / horizon**: Single arm reaching among goals; collaboration task.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://arxiv.org/abs/2304.13787


## Seminal older work

### Shared control-based bimanual robot manipulation

- **Who / where**: Daniel Rakita et al., 2019 — Science Robotics 4(30):eaaw0955, 2019. Relevance 2/3. [link](https://doi.org/10.1126/scirobotics.aaw0955) · [project](https://peopleandrobots.wisc.edu/publications/shared-control-based-bimanual-robot-manipulation/) · code: none found
- **Summary**: The seminal bimanual shared-control paper: recognise which two-handed action the operator is performing (e.g. one hand holds while the other acts) and switch on the corresponding assist. Still the main reference for assistance that is specific to bimanual coordination.
- **How the assist is obtained**: Hand-designed assistance modes selected by a learned classifier: a 'bimanual action vocabulary' was derived from how people perform two-handed manipulation; a sequence-to-sequence recurrent network infers which vocabulary action is under way from the operator's motion, and the matching assistance mode adds control signals that make that action easier.
- **Human input and sensors**: The robot's two arms mimic the operator's arm motion (publication page; capture hardware not stated there).
- **Tasks and numbers**: Two user studies: novices completed a range of complex bimanual manipulation tasks more successfully than with alternative approaches (publication page; numbers not given there).
- **Arms / horizon**: Bimanual; multi-step household-type tasks.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://peopleandrobots.wisc.edu/publications/shared-control-based-bimanual-robot-manipulation/

### Residual Policy Learning for Shared Autonomy

- **Who / where**: Charles Schaff et al., 2020 — RSS 2020. Relevance 2/3. [arXiv 2004.05097](https://arxiv.org/abs/2004.05097) · code: none found
- **Summary**: Introduced the residual-copilot formulation (minimally correct the human action subject to constraints) trained with model-free RL against surrogate pilots - the direct ancestor of Residual Copilot (2603.17016). Only the abstract was read.
- **How the assist is obtained**: Model-free RL in simulation: a residual policy is trained to minimally adjust the human's action so that goal-agnostic constraints (e.g. do not crash) are satisfied; training uses surrogate human models, no knowledge of goal space, dynamics or user policy.
- **Human input and sensors**: Joystick-type continuous control; human and surrogate pilots. Lunar Lander and a 6-DoF quadrotor reaching task (simulation).
- **Tasks and numbers**: Significant improvement of task performance for human and surrogate pilots in both environments (abstract; numbers not extracted).
- **Arms / horizon**: No manipulation; short-horizon control.
- **Assisted data used for a policy?**: No.
- **Limitations**: Continuous-control games only; needs constraint / reward specification and a surrogate pilot for training.
- **Venue source**: https://arxiv.org/abs/2004.05097

### Shared Autonomy via Deep Reinforcement Learning

- **Who / where**: Siddharth Reddy et al., 2018 — RSS 2018. Relevance 2/3. [arXiv 1802.01744](https://arxiv.org/abs/1802.01744) · code: none found
- **Summary**: First model-free deep-RL shared autonomy: learn when to override the user from reward alone, staying as close as possible to the user's action. Uses synthetic pilots alongside human users in evaluation. Only the abstract was read.
- **How the assist is obtained**: Human-in-the-loop deep Q-learning with task reward as the only supervision: the agent maps observation + user input to action values and executes the above-threshold-value action closest to the user's input. No model of dynamics, goals or user policy.
- **Human input and sensors**: Game-style real-time control and a real quadrotor; synthetic pilots used alongside human users.
- **Tasks and numbers**: Controlled studies with 12 users and synthetic pilots on a video game, and a pilot study with 4 users flying a real quadrotor; the agent assists without access to the user's private goal information (abstract; no headline number there).
- **Arms / horizon**: No manipulation; short-horizon control.
- **Assisted data used for a policy?**: No.
- **Limitations**: Discrete actions, needs task reward and many human-in-the-loop or synthetic-pilot interactions; proof of concept.
- **Venue source**: https://arxiv.org/abs/1802.01744

### A Policy Blending Formalism for Shared Control

- **Who / where**: Anca D. Dragan et al., 2013 — International Journal of Robotics Research 32(7):790-805, 2013. Relevance 1/3. [link](https://publications.ri.cmu.edu/a-policy-blending-formalism-for-shared-control/) · code: none found
- **Summary**: The seminal formulation of shared control as intent prediction plus arbitration (policy blending). Later work is largely defined by which of its assumptions it removes: known goal set, hand-set arbitration, free-space reaching.
- **How the assist is obtained**: Formalism, hand-designed: assistance = prediction of the user's intent (inverse-RL-grounded goal inference from the motion so far) + arbitration that blends the user's input with the robot's policy toward the predicted goal.
- **Human input and sensors**: Teleoperation of a robot manipulator; known discrete set of goals.
- **Tasks and numbers**: User study on how different factors affect assistance; conclusion that arbitration should depend on the robot's confidence in itself and in the user, and on the particular user (record-page abstract; no numbers there).
- **Arms / horizon**: Single arm; reach-to-grasp.
- **Assisted data used for a policy?**: No.
- **Limitations**: not confirmed (not stated in the part read)
- **Venue source**: https://publications.ri.cmu.edu/a-policy-blending-formalism-for-shared-control/

### Shared Autonomy via Hindsight Optimization

- **Who / where**: Shervin Javdani et al., 2015 — RSS 2015 (Crossref DOI 10.15607/RSS.2015.XI.032). Relevance 1/3. [arXiv 1503.07619](https://arxiv.org/abs/1503.07619) · code: none found
- **Summary**: The standard probabilistic formulation of goal-uncertain shared autonomy and still a common baseline (used in TASC and RT-V3 comparisons). Reports that faster assistance was not uniformly preferred by users. Only the abstract was read.
- **How the assist is obtained**: Model-based: shared autonomy as a POMDP over the unknown user goal; maximum-entropy inverse optimal control gives a goal distribution from the input history; hindsight optimisation approximates the action minimising expected cost-to-go over goals, so the robot assists before it is certain of the goal.
- **Human input and sensors**: Joystick teleoperation of an arm; known discrete goal set and cost functions.
- **Tasks and numbers**: User study against predict-then-blend: tasks finished faster with less input, but user ratings were mixed because of the trade-off between control authority and speed (abstract).
- **Arms / horizon**: Single arm; reach-to-grasp.
- **Assisted data used for a policy?**: No.
- **Limitations**: Needs a known goal set and cost model; users were split on preference.
- **Venue source**: https://api.crossref.org/works/10.15607/rss.2015.xi.032


## Gaps

Each item says what, as far as the papers verified above show, nobody has done, and which verified papers come closest. "Nobody" means "not found in this search", not a proof of absence.

1. **A contact-level copilot evaluated under camera hand-tracking noise.**
   The contact-rich copilots assume a precise input device: GELLO leader arm (Residual Copilot), identical leader arm (SharedAssembly), motion capture (Stiffness Copilot), data glove (DexterityGen, DexFLEX). The papers with bare-hand camera input stop before contact: Human-Agent Joint Learning (off-the-shelf hand-pose estimation, sensor not named, + diffusion copilot; pick-and-place, push, articulated objects; no error figure for the input) and From Perception to Assistance (single RGB-D, measured 59 mm RMSE; assistance ends at the grasp; two operators). Robustness to bad input is tested only with synthetic pilots in simulation (Residual Copilot 'noisy' / 'laggy': nut 0.69 / 0.65 vs 0.81 with the kNN pilot; DexFLEX degraded commands). No verified paper reports a millimetre-precision contact task completed from centimetre-level camera hand input with an assist.

2. **A learned copilot for bimanual contact-rich assembly.**
   Contact-level copilots are single-arm (Residual Copilot, Stiffness Copilot, SharedAssembly, CSA). Bimanual assistance exists as: hand-designed modes chosen by an action recogniser (Rakita 2019), learned failure-aware haptic guidance on daily tasks (Failure-Aware Bimanual), snap / align assists in a VR block-assembly study with marker-tracked parts (SUBTA), a VLA-based assist on PIPER arms without tight-tolerance contact (Adaptor), a barrier-function grasp funnel for ropes (AssistDLO), and RL in-hand skills triggered by pedal (IMCopilot). None assists a 'one arm holds, the other threads / inserts' task, and none models the role split between the two arms in the assist.

3. **Contact-level assistance that does not need a simulation with object models, for parts not seen before.**
   Residual Copilot, DexterityGen, DexFLEX and IMCopilot train with RL in simulation on object meshes; Stiffness Copilot needs simulated contact forces for labels; SharedAssembly needs the assembly axis; TRANSIC needs a working simulation policy. The model-free alternatives learn from logged teleoperation (Failure-Aware Bimanual: 500 trajectories with failures; CSA / DiSCo / Human-Agent Joint Learning: expert demos) but are either not contact-specific or use simulation-RL experts as the data source (CSA). DexScrew is closest to 'no faithful model' - a crude simulated nut sufficed - but uses a multi-finger hand with touch and starts with the nut already on the thread. VLM-derived assists generalise to new objects but supply only geometry (TASC, Open-World Shared Control, From Perception to Assistance).

4. **A VLM / VLA-derived assist shown to help a precise contact task.**
   TASC predicts axis-alignment constraints (insert-tube success 0.9 vs 0.6, loose tolerance, no contact handling). Assistron states that contact-rich interaction is where the VLA fails and the human must take over, and its success was not above direct joystick control (91.3% vs 96.3%). SAPS and Flow Control report pick-and-place-level tasks. Capability-Aware Arbitration shows intent-based arbitration falling below unassisted teleoperation (44% vs 83%) when the VLA is unreliable. XRoboToolKit-T adds a VLA 'refiner' on tactile images for contact tasks but gives no success counts. Casper and the particle-filter method delegate precision to pre-built skills.

5. **Stage recognition connected to contact-level assistance over a long assembly.**
   Long-horizon assistance is semantic: which skill / goal next (Casper, PATO, Assistron, particle-filter shared autonomy, LAMS, the VI AMO intent model). Contact-level copilots are one policy per short skill and are switched by hand: foot pedal (IMCopilot), controller button (DexScrew), clutch (NestDex, which does use a VLM to pick the hand skill), operator menu (Open-World Shared Control). SUBTA links learned intention estimation and a scene-graph plan to assists, but the assists are geometric and the goal graphs predefined. No verified paper recognises the stage of a multi-step assembly and activates the matching contact-level copilot (grasp / align / thread / tighten) automatically.

6. **Head-to-head comparison of geometric constraint assistance and a learned residual copilot on one contact-rich benchmark.**
   Residual Copilot compares only learned baselines (guided diffusion with expert or BC-pilot data; residual RL with a BC pilot) - two of which are worse than no assistance. The virtual-fixture line (Zeestraten 2018; Mühlbauer 2024, T-RO 2026) and the constraint papers (Open-World Shared Control: 42.7% -> 75.8% on jar unscrewing / plugging; SharedAssembly: 91.0% -> 97.0%) are evaluated with haptic or VR input on their own tasks. None of them is run on the Isaac Lab nut / peg / gear tasks, and Residual Copilot is not compared with a fixture. The team's own 3/64 vs 47/64 result is, within what was verified here, the only such comparison.

7. **What assisted demonstrations do to the policy trained on them, beyond single-task evidence.**
   Gains are reported on one task each (Residual Copilot: gear meshing only, 9/20 vs 0/20; BlenDAgger: two real tasks; NestDex: three tasks vs retargeted demos) and parity elsewhere (Human-Agent Joint Learning, PATO, HATS). Open points that no verified paper settles: (a) a same-operator, same-budget comparison on a bimanual long-horizon contact task; (b) which action to record as the label - only BlenDAgger tests this (executed blended action better than the raw human action, 0.27 vs 0.23), and IMCopilot reports that imitating the assist's low-level actions hurts (25% vs 73%) so the policy should call the assist instead; (c) whether a policy trained on assisted data still works when the assist is removed (NestDex and Residual Copilot deploy without it; no paper analyses when this fails); (d) a public dataset of paired assisted / unassisted demonstrations (Residual Copilot releases data and checkpoints for its three tasks).

8. **A public benchmark with a human-pilot model for hand-tracking input, and any bimanual copilot benchmark.**
   Pilot models in use: synthetic noisy / laggy pilots (Reddy 2018, Schaff 2020, Yoneda 2023, IDA, CSA), a kNN surrogate fitted to five minutes of leader-arm data (Residual Copilot), artificially corrupted joystick input for real users (DiSCo), and quality-diversity search for failure scenarios (Bhatt 2023). None models the error structure of camera hand tracking (depth-direction bias, orientation jitter, dropouts under occlusion, latency). The only public contact-rich copilot benchmark found is Residual Copilot's (simulation code, deployment code, data), which is single-arm. Its authors also note that the surrogate ignores how users change behaviour once assisted.

9. **Contact-rich assistance on low-cost arms without force-torque or tactile sensing.**
   Residual Copilot uses a wrist F/T sensor for admittance control; SharedAssembly uses Franka joint-torque estimates; DexFLEX, DexTeleop-0, DexScrew and XRoboToolKit-T use tactile sensors. The papers on low-cost arms of the PIPER class (Adaptor, HATS) do not attempt tight-tolerance contact. No verified paper shows a contact-rich assist that relies only on vision and joint-level signals of a low-cost arm.

10. **Assistance that adapts its strength to the operator during contact tasks.**
    AssistDLO finds the same assist helps novices (71% -> 88%) and is rejected by experts; Residual Copilot finds success gains for novices and time gains for experienced users; IDA and GLOVES gate intervention by value or out-of-distribution score; Javdani 2015 reports mixed user ratings despite faster completion, Assistron scored lower than direct control on 'wanted' and 'trust' items, and the expert user with quadriplegia in SAPS ranked plain teleoperation first. No verified contact-level copilot adjusts its authority online to the measured skill or input quality of the operator.

## Things that could not be verified

- Venue of SharedAssembly (arXiv only, no Crossref record) and of RoboCopilot (a search snippet said CoRL 2024; not confirmed on any page opened). SAPS, Assistron, GLOVES, DexFLEX, NestDex, BlenDAgger, HATS, Failure-Aware Bimanual, From Perception to Assistance, Robot Trajectron V3 and the other entries marked "arXiv preprint" had no venue on their arXiv page or in Crossref as of 2026-12-06.
- Residual Copilot real-robot numbers: the project page gives nut threading 40% -> 100% and time reductions; the paper text gives only "up to 30%" for nut threading, with per-condition values in a figure that was not read.
- User-study numbers of the T-RO virtual-fixture paper (page too long to read fully) and all details of Zeestraten 2018, Mühlbauer 2024, Dragan 2013 and Rakita 2019 beyond their record-page abstracts.
- The CoRL 2026 venue of Residual Copilot is stated on its project page and that of Flow Control in its arXiv comments; the full CoRL 2026 list consulted is an unofficial community compilation.
- The arXiv API was rate-limited during the search, so discovery used the arXiv listing search, which matches title / abstract terms only; papers that never use the words shared autonomy / shared control / assist / copilot may have been missed.
