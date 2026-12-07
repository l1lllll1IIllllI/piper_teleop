# VLA / VLM models and precise, contact-rich, long-horizon manipulation: literature notes (2023 - Dec 2026)

Search date: 2026-12-06. 67 entries, 29 of them marked relevance 3 (must read). Same content and same order as `vla_precision.json`. Entry headings carry the rank from the index in square brackets; in the two evidence lists the bracket names the source paper. Sections: evidence lists, ranked index, entries by sub-theme (A-F), papers seen but not included, what could not be verified, and Gaps (last).

## How the list was made and how far to trust it

- Sources: arXiv API listings (queries combining "vision-language-action" with contact-rich / force / tactile / assembly / residual RL / human-in-the-loop / shared autonomy, sorted by date, newest submission seen 2026-12-03), web search, and then at least one page opened per paper: arXiv abstract page, arXiv HTML full text, project page or proceedings page. No PDF was downloaded.
- The facts in each entry come from the opened page. Full-text pages were read with an automated page reader; pages longer than about 100k characters were read only up to that point (appendices cut off). Numbers that a paper shows only in figures are marked "values in figures". Re-check any number against the PDF before quoting it.
- "venue verified" means the venue is stated in the arXiv Comments / Journal-ref field, on the project page, or on a proceedings page that was opened (36 of 67). The other 31 are marked as preprint or "not confirmed".
- A cross-reference such as "FACT re-measures ForceVLA at 40.5 %" is the number the citing paper reports for its own re-implementation on its own tasks.

## Evidence at a glance 1: what generalist VLAs score on precise tasks when measured by follow-up papers

All models were fine-tuned on the task unless stated. Source paper in brackets.

- pi0.5: plug insertion 30.0 %, USB insertion 37.5 %, key insertion 15.0 %, button push 12.5 %, 100 demos each [FACT].
- pi0.5: 0.15 mm connector insertion 35 %, 0.1-0.3 mm bimanual connector mating 35 %, screw tightening 45 %, 500 demos each; with 100 extra DAgger corrections 60-70 % [PRISM].
- pi0: charger plugging 0/20, USB plugging 0/20, button pushing 5/20, 400 demos each, ALOHA-class arm [TA-VLA].
- pi0: USB 5 %, charger 40 %, 100 demos [Tactile-VLA]. Gear assembly: pi0 0 %, pi0.5 20 % [ForceVLA2]. Gear assembling 40 %, charger plugging 5 % with dexterous hands [RL-augmented teleoperation / MoDE-VLA]. Wiping / pivoting / dispensing mean 31.5 % [CompVLA].
- pi0 on simulated wrench-nut tightening: 54.9 % end-to-end, 45.7 % on the insertion sub-task [Foresight Residual RL]. pi0.5 on simulated nut threading: 31.5 % [ForceBench].
- pi0.5: peg-in-hole with 2 mm clearance, 65.6 % (seen square peg) down to 18.8 % (unseen star peg), 64 demos [Tacmi]; 0.4 mm clearance 0/30 with 15 demos [Dual-channel HIL].
- pi0.5: pipette-tip attachment 30 %, bimanual pipette pressing 5 % [DEFT-VLA].
- pi0.6: screw installation, critical phase 20 % [RL Token].
- SmolVLA: plug insertion 7/30 with 50 demos [ForceRFT].
- GR00T N1: simulated threading 37.3 %, three-piece assembly 43.1 %, 100 demos [GR00T N1].
- Monolithic pi0.5 on furniture assembly with magnets instead of screws: 0.48 in simulation, 0 on the real IVAR chair [FurnitureVLA].
- Adding F/T as an input does not transfer uniformly: ForceVLA is 60.5 % in its own paper, 40.5 % in [FACT], 54.4 % in [CompVLA], 35.0 % in [ForceVLA2], 21.9 % (sim) / 33 % (real) in [ForceBench]; a force token on pi0.5 lowers 2 of 3 tasks in [DEFT-VLA]; on simulated nut threading the no-force baseline beats the temporal force designs [ForceBench].

## Evidence at a glance 2: what each way of adding precision reaches

- Training-recipe change only (more weight on the short precise phase): 39 -> 66 % [FACT]; 38 -> 87 %, screw tightening 85 % [PRISM].
- Force / torque as input or output: plugging 0/20 -> 17/20 with motor-current torque [TA-VLA]; 58.3 % mean with screw tightening 40 % [FR-VLA]; gear assembly 70 % [ForceVLA2]; 88.8 % mean [FAVLA]; stage-routed contact expert 70 / 50 / 90 % [DEFT-VLA].
- Human-in-the-loop real-world RL from scratch: 100 % on RAM / USB insertion, timing belt, IKEA panels [HIL-SERL]. Same idea on a VLA: 96.3 % [ConRFT]; screw critical phase 20 -> 65 % and up to 3x faster [RL Token]; USB 59 -> 94 % [ARISE]; 0.4 mm peg 0/30 -> 24/30 [Dual-channel HIL]; plug 7/30 -> 25/30 [ForceRFT]; 88-100 % on five insertion / routing tasks with 20 demos [Res-HIL].
- Residual RL trained in simulation: FurnitureBench one_leg 54 -> 98 % in simulation, 50-60 % on the real robot after distillation [ResiP]; wrench-nut 55 -> 86 % in simulation [Foresight Residual RL]; real lift / stack / drawer tasks 42 -> 76 % zero-shot [Object-centric residual RL]; four real contact tasks improved for two VLAs [VLaRL].
- Human corrections without RL: +64 points with 50-100 compliant corrections [CR-DAgger]; insertion 0.4 -> 0.6 [LIFT]; shirt hanging 78 % with 5 h of data [RaC].
- RL-generated data instead of human data for VLA fine-tuning: 45-150 RL roll-outs beat 300-900 human demos on connector insertion [RLDG]; 30/30 vs 10/30 [PLD].
- Shared autonomy: human + RL residual copilot on parts with < 1 mm clearance [Residual Copilot]; human + VLA 8 -> 64-77 % [SAPS], 14 -> 91 % [Assistron], with the contact phase left to the human.

## Ranked index (most relevant first)

1. [F] Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (Residual Copilot) (Shuo Sha, 2026; arXiv preprint) (relevance 3)
2. [C] RL Token: Bootstrapping Online RL with Vision-Language-Action Models (Charles Xu, 2026; arXiv preprint (Physical Intelligence)) (relevance 3)
3. [B] Demystifying When and Why VLAs Fail in Contact-Rich Tasks and How to Fix Them (Carlota Parés-Morlans, 2026; CoRL 2026 (Spotlight)) (relevance 3)
4. [A] FurnitureVLA: Learning Long-Horizon Bimanual Furniture Assembly with Vision-Language-Action Model (Chenyang Ma, 2026; arXiv preprint) (relevance 3)
5. [C] Foresight Residual RL for Long-Horizon Robot Manipulation with Vision-Language-Action Models (Yuhan Liu, 2026; IROS 2026) (relevance 3)
6. [C] Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL) (Jianlan Luo, 2024; Science Robotics 2025 (published 2025-08-20, DOI 10.1126/scirobotics.ads5033)) (relevance 3)
7. [C] RLDG: Robotic Generalist Policy Distillation via Reinforcement Learning (Charles Xu, 2024; RSS 2025) (relevance 3)
8. [F] Assistron: Bayesian Shared Autonomy with Off-the-shelf Vision-Language-Action Models (Pinhao Song, 2026; arXiv preprint) (relevance 3)
9. [F] TASC: Task-Aware Shared Control for Relational Telemanipulation (Ze Fu, 2025; IROS 2026) (relevance 3)
10. [F] SAPS: Shared Autonomy for Policy Steering by Blending Teleoperation with a Pretrained VLA (Crystal Zhou, 2026; arXiv preprint) (relevance 3)
11. [A] PRISM: Precision Forcing for Generalist Vision-Language-Action Policies (Chenghao Yue, 2026; arXiv preprint) (relevance 3)
12. [B] DEFT-VLA: Stage-Localized Force Specialization for Contact-Rich Robotic Manipulation (Zan Huang, 2026; arXiv preprint) (relevance 3)
13. [C] pi*0.6: a VLA That Learns From Experience (Ali Amin, 2025; RSS 2026) (relevance 3)
14. [C] From Imitation to Refinement - Residual RL for Precise Assembly (ResiP) (Lars Ankile, 2024; ICRA 2025 (not confirmed)) (relevance 3)
15. [C] Self-Improving Vision-Language-Action Models with Data Generation via Residual RL (PLD) (Wenli Xiao, 2025; ICLR 2026) (relevance 3)
16. [C] ConRFT: A Reinforced Fine-tuning Method for VLA Models via Consistency Policy (Yuhui Chen, 2025; RSS 2025) (relevance 3)
17. [C] ForceRFT: Refining VLA Actions through Force-Guided Residual Reinforcement Learning (Yichen Wang, 2026; arXiv preprint) (relevance 3)
18. [C] VLaRL: Augmenting Vision-Language-Action Models with Simulation-Trained Latent-Conditioned Residual RL (Namiko Saito, 2026; arXiv preprint) (relevance 3)
19. [C] Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections (Xiaomeng Xu, 2025; NeurIPS 2025 (arXiv v5 is an extended version)) (relevance 3)
20. [C] RaC: Robot Learning for Long-Horizon Tasks by Scaling Recovery and Correction (Zheyuan Hu, 2025; IEEE Transactions on Robotics (T-RO) 2026) (relevance 3)
21. [B] Never Too Late for Force: Accelerating VLA Post-Training with Reactive Force Injection (Yi Wang, 2026; CoRL 2026 (Spotlight)) (relevance 3)
22. [B] FR-VLA: Implicit Force Reasoning VLA for Contact-Rich Manipulation (Jiaju He, 2026; CoRL 2026) (relevance 3)
23. [B] ForceVLA2: Unleashing Hybrid Force-Position Control with Force Awareness for Contact-Rich Manipulation (Yang Li, 2026; CVPR 2026) (relevance 3)
24. [B] TA-VLA: Elucidating the Design Space of Torque-aware Vision-Language-Action Models (Zongzheng Zhang, 2025; CoRL 2025) (relevance 3)
25. [B] ForceBench: Benchmarking Force Integration for Robotic Manipulation (Xuan Han, 2026; arXiv preprint) (relevance 3)
26. [D] Grana: Compositional Reward Modeling for Long-Horizon Robot Manipulation (Zi-ang Cao, 2026; arXiv preprint (NVIDIA GEAR)) (relevance 3)
27. [D] Manual2Skill: Learning to Read Manuals and Acquire Robotic Skills for Furniture Assembly Using Vision-Language Models (Chenrui Tie, 2025; RSS 2025) (relevance 3)
28. [E] OmniManip: Towards General Robotic Manipulation via Object-Centric Interaction Primitives as Spatial Constraints (Mingjie Pan, 2025; CVPR 2025 (Highlight)) (relevance 3)
29. [E] ReKep: Spatio-Temporal Reasoning of Relational Keypoint Constraints for Robotic Manipulation (Wenlong Huang, 2024; CoRL 2024 (PMLR v270)) (relevance 3)
30. [F] Towards Human-Like Manipulation through RL-Augmented Teleoperation and Mixture-of-Dexterous-Experts VLA (Tutian Tang, 2026; arXiv preprint) (relevance 2)
31. [F] Learning to Assist: Collaborative VLAs for Implicit Human-Robot Collaboration (Leo Xu, 2026; CoRL 2026) (relevance 2)
32. [F] From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation (Murilo Vinicius da Silva, 2026; arXiv preprint) (relevance 2)
33. [F] Casper: Inferring Diverse Intents for Assistive Teleoperation with Vision Language Models (Huihan Liu, 2025; CoRL 2025 (PMLR v305)) (relevance 2)
34. [F] End-to-End Dexterous Arm-Hand VLA Policies via Shared Autonomy: VR Teleoperation Augmented by Autonomous Hand VLA Policy for Efficient Data Collection (ByteDance Seed, 2025; arXiv preprint (ByteDance Seed)) (relevance 2)
35. [C] ARISE: Understanding Failure Modes and Improving the Performance of RLT in Practice (Junyu Lu, 2026; arXiv preprint) (relevance 2)
36. [C] Dual-Channel Human Intervention Learning and Variable Residual Authority for Frozen-VLA Residual RL (Shohei Kamiguchi, 2026; arXiv preprint) (relevance 2)
37. [C] Object-Centric Residual RL for Zero-Shot Sim-to-Real VLA Enhancement (Kinam Kim, 2026; arXiv preprint) (relevance 2)
38. [C] Res-HIL: Human-Guided Residual Reinforcement Learning for Sample-Efficient Dexterous Manipulation (Mariia Iavorskaia, 2026; arXiv preprint) (relevance 2)
39. [C] Regularized Online Residual RL for High-Dimensional Action Chunks (Minsung Yoon, 2026; arXiv preprint) (relevance 2)
40. [C] Steering Your Diffusion Policy with Latent Space Reinforcement Learning (DSRL) (Andrew Wagenmaker, 2025; CoRL 2025) (relevance 2)
41. [C] GR-RL: Going Dexterous and Precise for Long-Horizon Robotic Manipulation (Yunfei Li, 2025; arXiv preprint (ByteDance Seed)) (relevance 2)
42. [C] Human-in-the-loop Online Rejection Sampling for Robotic Manipulation (Hi-ORS) (Guanxing Lu, 2025; arXiv preprint) (relevance 2)
43. [C] Residual Off-Policy RL for Finetuning Behavior Cloning Policies (ResFiT) (Lars Ankile, 2025; arXiv preprint (poster at an ICLR 2026 workshop)) (relevance 2)
44. [C] Policy Decorator: Model-Agnostic Online Refinement for Large Policy Model (Xiu Yuan, 2024; ICLR 2025) (relevance 2)
45. [C] Robot Learning on the Job: Human-in-the-Loop Autonomy and Learning During Deployment (Sirius) (Huihan Liu, 2022; RSS 2023 (Best Paper Finalist)) (relevance 2)
46. [B] CompVLA: A Variable Compliance Vision-Language-Action Model for Contact-rich Manipulation (Jongmin Kim, 2026; CoRL 2026) (relevance 2)
47. [B] FAVLA: A Force-Adaptive Multi-Rate VLA Model for Contact-Rich Robotic Manipulation (Yao Li, 2026; NeurIPS 2026) (relevance 2)
48. [B] Act with Sight, Verify by Touch: Adapting VLAs to Object Insertion via Tactile Memory Retrieval (Takuma Tsukakoshi, 2026; arXiv preprint) (relevance 2)
49. [B] ForceVLA: Enhancing VLA Models with a Force-aware MoE for Contact-rich Manipulation (Jiawen Yu, 2025; NeurIPS 2025) (relevance 2)
50. [B] Tactile-VLA: Unlocking Vision-Language-Action Model's Physical Knowledge for Tactile Generalization (Jialei Huang, 2025; arXiv preprint) (relevance 2)
51. [D] Don't Drop the BATON: Long-Horizon Robot Manipulation via Agentic Subtask Exploration and Transition-aware Memory (Bingxin Xu, 2026; arXiv preprint) (relevance 2)
52. [D] Hi Robot: Open-Ended Instruction Following with Hierarchical Vision-Language-Action Models (Lucy Xiaoyang Shi, 2025; ICML 2025) (relevance 2)
53. [D] SARM: Stage-Aware Reward Modeling for Long Horizon Robot Manipulation (Qianzhong Chen, 2025; arXiv preprint) (relevance 2)
54. [D] Code-as-Monitor: Constraint-aware Visual Programming for Reactive and Proactive Robotic Failure Detection (Enshen Zhou, 2024; CVPR 2025) (relevance 2)
55. [D] Vision Language Models are In-Context Value Learners (GVL) (Yecheng Jason Ma, 2024; ICLR 2025) (relevance 2)
56. [D] RT-H: Action Hierarchies Using Language (Suneel Belkhale, 2024; RSS 2024) (relevance 2)
57. [A] pi0.7: a Steerable Generalist Robotic Foundation Model with Emergent Capabilities (Bo Ai, 2026; arXiv preprint (Physical Intelligence)) (relevance 2)
58. [A] Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success (OpenVLA-OFT) (Moo Jin Kim, 2025; RSS 2025) (relevance 2)
59. [A] pi0.5: a Vision-Language-Action Model with Open-World Generalization (Kevin Black, 2025; CoRL 2025 (PMLR v305)) (relevance 2)
60. [A] SmolVLA: A Vision-Language-Action Model for Affordable and Efficient Robotics (Mustafa Shukor, 2025; arXiv preprint) (relevance 2)
61. [A] pi0: A Vision-Language-Action Flow Model for General Robot Control (Kevin Black, 2024; RSS 2025) (relevance 2)
62. [E] CoPa: General Robotic Manipulation through Spatial Constraints of Parts with Foundation Models (Haoxu Huang, 2024; IROS 2024 (not confirmed)) (relevance 2)
63. [A] Gemini Robotics: Bringing AI into the Physical World (Gemini Robotics Team, 2025; technical report (arXiv)) (relevance 1)
64. [A] GR00T N1: An Open Foundation Model for Generalist Humanoid Robots (Johan Bjorck, 2025; arXiv preprint / technical report (NVIDIA)) (relevance 1)
65. [A] OpenVLA: An Open-Source Vision-Language-Action Model (Moo Jin Kim, 2024; CoRL 2024 (PMLR v270)) (relevance 1)
66. [E] MOKA: Open-World Robotic Manipulation through Mark-Based Visual Prompting (Fangchen Liu, 2024; RSS 2024) (relevance 1)
67. [E] VoxPoser: Composable 3D Value Maps for Robotic Manipulation with Language Models (Wenlong Huang, 2023; CoRL 2023 (Oral)) (relevance 1)


## A. Generalist VLAs: what the authors report, and what follow-ups measure on precise tasks

### [4] FurnitureVLA: Learning Long-Horizon Bimanual Furniture Assembly with Vision-Language-Action Model
*Chenyang Ma, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2607.01212) | relevance 3*

- **Links:** arXiv:2607.01212 (https://arxiv.org/abs/2607.01212); project: https://dannymcy.github.io/furniturevla/; code: none confirmed
- **Method and inputs:** Progress-enhanced VLA built on pi0.5 (flow matching). Inputs: four RGB views (front, rear, two wrist), proprioception (discretised into the prompt), language. Outputs 50-step chunks of 14-D bimanual end-effector + gripper actions plus a scalar progress value; subtask transitions are triggered when predicted progress > 0.95 with a confirmation filter. No force input.
- **Precise / contact-rich / long-horizon results:** IKEA LACK side table (4 subtasks, ~650 steps), KALLAX shelf (4 subtasks), IVAR chair (7 subtasks, 25 skills, ~1550 steps); screws are replaced by magnets; success tolerance 1-2 cm / ~4 deg. Simulation mean success: FurnitureVLA 0.80 (LACK 0.98, KALLAX 0.85, IVAR 0.56) vs monolithic fine-tuned pi0.5 0.48, Hi Robot-style 0.06, Diffusion Policy 0.15-0.31, ACT 0.33-0.34, zero-shot pi0.5 0.00. Real (two Kinova Gen3 7-DoF, Robotiq Hand-E + 2F-85): LACK full assembly 0.73 (real data only) / 0.93 (real + sim co-training); IVAR 0.40 (monolithic pi0.5: 0). Data: 500 sim demos per furniture; real 50 demos (LACK), 100 (IVAR), collected by one operator with a Meta Quest 3 (Quest2ROS).
- **Failure modes:** Of 61 sim failures / 300 episodes: grasp failures 35, insertion misalignment 16, toppling 8, transport drops 2; premature subtask transitions co-occurred in 18. Success falls to 0.18 when the tolerance is tightened to 0.25x, translation being the binding constraint. Real IVAR subtasks 3-5 are bottlenecks (loss of visual detail, several magnet pairs to align). Threaded fastening is not attempted (magnets replace screws).
- **How precision is added:** None beyond task decomposition and a learned progress head (no force, RL or human correction). Real + simulation.
- **Latency and availability:** 10 Hz control, 10 flow-matching denoising steps; inference latency not stated. No code / weights link found on the arXiv page.
- **Summary:** Fine-tunes pi0.5 with a progress output to do full IKEA LACK / KALLAX / IVAR assembly with two arms, getting 0.93 real success on LACK with 50 real demos plus sim co-training. The furniture is modified so that magnets replace screws and success tolerance is 1-2 cm; performance collapses when tolerance is tightened. It is the closest VLA result to the team's target, and it explicitly avoids the screwing step.

### [11] PRISM: Precision Forcing for Generalist Vision-Language-Action Policies
*Chenghao Yue, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2610.14704) | relevance 3*

- **Links:** arXiv:2610.14704 (https://arxiv.org/abs/2610.14704); project: https://seen-e.github.io/PRISM/; code: none confirmed
- **Method and inputs:** Training-only strategy for flow-matching VLAs (pi0.5; StarVLA with Qwen3-VL-4B). Offline per-frame 'precision demand' labels computed from proprioception (joint / end-effector motion, gripper state); the flow-matching loss is re-weighted by precision demand, and an auxiliary head predicts precision demand from the VLM features. Inputs: head + two wrist cameras, proprioception, language. Architecture unchanged at inference; no force input.
- **Precise / contact-rich / long-horizon results:** Real dual-arm TianJi Marvin (7-DoF arms, parallel grippers), 500 demos per task via VR teleoperation (DPVR E4), 20 trials per task. Drive connector insertion (0.15 mm), bimanual connector mating (0.1-0.3 mm), screw tightening (0.2 mm): pi0.5 0.35 / 0.35 / 0.45 (mean 0.38); pi0.5 + DAgger (100 extra corrective demos per task) 0.65 / 0.60 / 0.70 (mean 0.65); pi0.5 + PRISM 0.95 / 0.80 / 0.85 (mean 0.87). Attempts per successful insertion: 4.1 (pi0.5) vs 2.1 (PRISM). RLBench-10: pi0.5 0.76 -> 0.88.
- **Failure modes:** Authors state that generalist VLAs become unreliable as tolerance tightens to sub-mm and call the cause 'flow-time starvation': the brief precision-critical frames get too little supervision. Baseline pi0.5 repeats attempts without resolving the misalignment.
- **How precision is added:** Loss re-weighting + auxiliary precision head during fine-tuning; vision + proprioception only, no force / RL. Real robot + simulation.
- **Latency and availability:** 15 Hz control, 15-step chunks, re-plan after 12 actions (~0.8 s); latency not reported. Project page only; no code / weights release stated.
- **Summary:** Shows that fine-tuned pi0.5 reaches only 35-45 % on 0.1-0.2 mm connector insertion and screw tightening with 500 demos per task, and that re-weighting the flow-matching loss toward precision-critical frames lifts this to 80-95 %. The same diagnosis (too little supervision on the short high-precision phase) is reached independently by the FACT paper.

### [57] pi0.7: a Steerable Generalist Robotic Foundation Model with Emergent Capabilities
*Bo Ai (authors listed alphabetically; Physical Intelligence), 2026 | arXiv preprint (Physical Intelligence) (venue NOT verified; source https://arxiv.org/abs/2604.15483) | relevance 2*

- **Links:** arXiv:2604.15483 (https://arxiv.org/abs/2604.15483); project: https://www.pi.website/blog/pi07; code: none confirmed
- **Method and inputs:** ~5B-parameter VLA (4B Gemma3 backbone, video-history encoder, 860M flow-matching action expert) conditioned on language + subtask instruction, optional multi-view subgoal images (from a world model), and episode metadata (speed, quality score 1-5, mistake flags). Trained on demonstrations, failed / sub-optimal episodes, autonomous roll-outs (incl. pi*0.6 RL data), human interventions, human video and web data. Inputs: cameras + joint state; no force.
- **Precise / contact-rich / long-horizon results:** Matches the pi*0.6 RECAP specialists on espresso, box building and laundry folding and exceeds their throughput on laundry and box building, as one generalist model (values in figures). Zero-shot on unseen tasks / task-robot pairs ~60-80 % vs > 90 % for seen tasks. Cross-embodiment shirt folding on UR5e: 80 % (human teleoperators 80.6 %). No insertion / assembly / screw task reported.
- **Failure modes:** Authors: unseen-task success 60-80 %; mistake labels are coarse human annotations; suggest coaching-based learning and autonomous RL as future work.
- **How precision is added:** None specific; quality / mistake metadata conditioning lets the model use sub-optimal and autonomous data. Real robot.
- **Latency and availability:** 50 Hz (20 Hz on UR5e), 5 denoising steps, 50-step chunks. No code / weights release stated.
- **Summary:** The latest generalist from Physical Intelligence found in this search: it absorbs RL and intervention data through metadata conditioning and reaches RL-specialist performance on long-horizon dexterous tasks. It reports no mm-level assembly, and the same lab's RL Token paper (same month) is where screw installation and connector insertion are handled.

### [58] Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success (OpenVLA-OFT)
*Moo Jin Kim, 2025 | RSS 2025 (venue verified; source https://arxiv.org/abs/2502.19645) | relevance 2*

- **Links:** arXiv:2502.19645 (https://arxiv.org/abs/2502.19645); project: https://openvla-oft.github.io/; code: https://openvla-oft.github.io/
- **Method and inputs:** Fine-tuning recipe for OpenVLA: parallel decoding, action chunking (K = 8 / 25), continuous actions with an MLP head and L1 regression; OFT+ adds FiLM language conditioning. Inputs: third-person + wrist images, proprioception, language (ALOHA: 3 cameras, 14-D joints).
- **Precise / contact-rich / long-horizon results:** LIBERO average 97.1 % (fine-tuned OpenVLA 76.5 %, pi0 94.2 %). Real bimanual ALOHA: fold shorts (20 demos), fold shirt (30), scoop into bowl (45), put into pot (300); OFT+ beats pi0, RDT-1B, Diffusion Policy, ACT by up to 15 points absolute average. No insertion / mm-level task.
- **Failure modes:** Authors: L1 regression may not capture truly multimodal action distributions; OpenVLA without FiLM ignored language on ALOHA (33 % = chance on language-dependent tasks).
- **How precision is added:** None. Simulation + real robot.
- **Latency and availability:** ALOHA 25 Hz control; throughput 109.7 Hz (LIBERO, A100, 73 ms latency) and 77.9 Hz with 25-step chunks (321 ms latency). Code and checkpoints released via the project page.
- **Summary:** Shows that OpenVLA can be made 26-43x faster and substantially more accurate by regressing continuous action chunks in parallel. It establishes the LIBERO 97 % reference and ALOHA results with 20-300 demos. No contact-rich precision task is evaluated.

### [59] pi0.5: a Vision-Language-Action Model with Open-World Generalization
*Kevin Black (Physical Intelligence), 2025 | CoRL 2025 (PMLR v305) (venue verified; source https://proceedings.mlr.press/v305/black25a.html) | relevance 2*

- **Links:** arXiv:2504.16054 (https://arxiv.org/abs/2504.16054); project: https://www.pi.website/blog/pi05; code: https://github.com/Physical-Intelligence/openpi
- **Method and inputs:** One model that first predicts a text subtask (high level) and then a flow-matching action chunk (low level action expert). Inputs: four cameras (front, back, two wrist), proprioception (joints, gripper, torso lift, base velocity), language; no force. Co-trained on ~400 h of mobile-manipulator data from ~100 homes plus cross-embodiment, web and verbal-instruction data.
- **Precise / contact-rich / long-horizon results:** 10-15 minute household tasks (dishes in sink, items in drawer, laundry, bed making) in three unseen homes, task progress averaged over 10 trials (values in figures). No precise / insertion task reported.
- **Failure modes:** Authors: unfamiliar drawer handles and hard-to-open cabinets, partial observability, high-level subtask inference that gets distracted (e.g. repeatedly opening and closing a drawer), limited context / memory. Follow-ups in this list report fine-tuned pi0.5 at 30-45 % on sub-mm insertion and screw tightening (FACT, PRISM) and 13.7 % on a 5-step scene task zero-shot (Assistron).
- **How precision is added:** None. Real robot.
- **Latency and availability:** 50 Hz action chunks, 10 denoising steps; latency not stated in the paper. pi0.5 base checkpoint (pi05_base) and fine-tuning code are public in openpi (github.com/Physical-Intelligence/openpi).
- **Summary:** Extends pi0 with co-training and built-in high-level subtask prediction for open-world household tasks. It targets semantic generalisation, not precision; no contact-rich benchmark is reported. It is the default backbone in most 2026 force-VLA and post-training papers.

### [60] SmolVLA: A Vision-Language-Action Model for Affordable and Efficient Robotics
*Mustafa Shukor, 2025 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2506.01844) | relevance 2*

- **Links:** arXiv:2506.01844 (https://arxiv.org/abs/2506.01844); code: https://github.com/huggingface/lerobot
- **Method and inputs:** ~450M-parameter VLA: SmolVLM-2 backbone (first 16 LLM layers, 64 visual tokens per frame) + ~100M flow-matching action expert with interleaved cross / self attention; 50-action chunks; asynchronous inference. Inputs: multiple RGB cameras, state, language. Pre-trained on 481 community datasets (~22.9K episodes, 10.6M frames), mostly SO-100 arms.
- **Precise / contact-rich / long-horizon results:** LIBERO 87.3 % (pi0 86.0 %), Meta-World 57.3 %. Real SO-100 with 50 demos per task: pick-place 75 %, stacking 90 %, sorting 70 % (mean 78.3 %; pi0 61.7 %, ACT 48.3 %); SO-101 Lego pick-place 90 % in-distribution, 50 % out-of-distribution. No insertion / assembly task.
- **Failure modes:** Authors: single robot type in pre-training, small data, VLM pre-trained mainly on document / OCR tasks, longer-horizon tasks remain a challenge, imitation only (RL not explored); async inference lowered sorting success (50 % vs 70 %). ForceRFT (this list) reports fine-tuned SmolVLA at 7/30 on plug insertion.
- **How precision is added:** None. Simulation + real low-cost arms.
- **Latency and availability:** Runs on consumer GPUs or CPU; ~40 % faster training and 6x less memory than pi0; async inference ~30 % faster task completion. Code, weights and data released in LeRobot.
- **Summary:** A small open VLA built on the same SmolVLM2 family the team already uses, designed for low-cost arms. It matches pi0 on LIBERO and reaches ~78 % on simple real pick / stack / sort tasks with 50 demos. No precise or contact-rich task is reported by the authors; one follow-up measures 23 % on plug insertion.

### [61] pi0: A Vision-Language-Action Flow Model for General Robot Control
*Kevin Black, 2024 | RSS 2025 (venue verified; source https://arxiv.org/abs/2410.24164) | relevance 2*

- **Links:** arXiv:2410.24164 (https://arxiv.org/abs/2410.24164); project: https://www.physicalintelligence.company/blog/pi0; code: https://github.com/Physical-Intelligence/openpi
- **Method and inputs:** Flow-matching VLA: PaliGemma VLM backbone + ~300M-parameter action expert (3.3B total). Inputs: 2-3 RGB cameras, language, proprioceptive joint state; no force. Pre-trained on > 10,000 h of robot data (7 robot configurations, 68 tasks) plus OXE / Bridge / DROID.
- **Precise / contact-rich / long-horizon results:** Complex tasks after fine-tuning: laundry folding, table bussing, box building, to-go box packing, packing eggs; the full model scores > 50 % of the maximum score on all complex tasks (per-task values in figures only). Fine-tuning data from ~5 h (simple) to 100+ h (most complex). No insertion / mm-level task reported.
- **Failure modes:** Authors: 'not all tasks in our evaluation work reliably'; unknown how much data is needed for near-perfect performance; training only on high-quality data gives a brittle model that does not recover from mistakes. Follow-up benchmarks in this list (FACT, PRISM, CompVLA, IMCopilot, Foresight Residual RL) report fine-tuned pi0 / pi0.5 at 0-55 % on insertion, screwing, wiping and plugging.
- **How precision is added:** None (imitation learning only; high-frequency action chunks). Real robot.
- **Latency and availability:** Up to 50 Hz action chunks; inference 73 ms on RTX 4090 (86 ms off-board); 10 flow steps. Base checkpoints pi0_base and pi0_fast_base and fine-tuning code are public in openpi (github.com/Physical-Intelligence/openpi).
- **Summary:** The reference flow-matching generalist VLA. It demonstrates multi-minute dexterous tasks (laundry, box building) after tens of hours of task data, with no force input and no reported mm-level tasks. It is the base model that most later precision work (force injection, residual RL, shared autonomy) builds on.

### [63] Gemini Robotics: Bringing AI into the Physical World
*Gemini Robotics Team (Google DeepMind; no author order), 2025 | technical report (arXiv) (venue NOT verified; source https://arxiv.org/abs/2503.20020) | relevance 1*

- **Links:** arXiv:2503.20020 (https://arxiv.org/abs/2503.20020); code: none confirmed
- **Method and inputs:** Cloud-hosted VLA backbone (distilled from Gemini Robotics-ER) plus an on-robot action decoder; Gemini Robotics-ER adds embodied reasoning outputs (pointing, 2D / 3D boxes, trajectories, grasp prediction, multi-view correspondence). Inputs: scene images + text.
- **Precise / contact-rich / long-horizon results:** Specialised models on six long-horizon dexterous tasks (origami fox, lunch-box packing, spelling game, card playing, salads) average 79 % with 2,000-5,000 episodes per task; fast adaptation: 7 of 8 short tasks > 70 % with <= 100 demos; bi-arm Franka 63 % after adaptation. Data from a fleet of ALOHA 2 robots over 12 months.
- **Failure modes:** Zero-shot control through Gemini Robotics-ER is limited by imprecise grasps (30 % on dress folding); the multi-task baseline struggled with 'insert shoe lace'; a diffusion policy trained from scratch on the specialisation data got 0 %.
- **How precision is added:** None (task specialisation with thousands of episodes). Real robot.
- **Latency and availability:** Backbone < 160 ms, end-to-end ~250 ms, effective 50 Hz with chunking. Weights not released; ERQA benchmark open.
- **Summary:** Google DeepMind's VLA and embodied-reasoning VLM. Dexterous long-horizon tasks reach ~79 % only after specialisation on thousands of episodes. The ER model (pointing, 3D boxes) is the kind of VLM spatial output used by later constraint-based methods.

### [64] GR00T N1: An Open Foundation Model for Generalist Humanoid Robots
*Johan Bjorck, 2025 | arXiv preprint / technical report (NVIDIA) (venue NOT verified; source https://arxiv.org/abs/2503.14734) | relevance 1*

- **Links:** arXiv:2503.14734 (https://arxiv.org/abs/2503.14734); code: https://github.com/NVIDIA/Isaac-GR00T
- **Method and inputs:** Dual-system VLA: Eagle-2 VLM (System 2, 10 Hz) + flow-matching diffusion transformer (System 1); 2.2B parameters. Inputs: camera images, language, proprioception. Trained on real teleoperation, human egocentric video, 780k simulated trajectories (DexMimicGen) and video-generated 'neural' trajectories.
- **Precise / contact-rich / long-horizon results:** Simulation (100 demos per task): RoboCasa 32.1 %, DexMimicGen 66.5 % (Threading 37.3 %, Three-Piece Assembly 43.1 %; Diffusion Policy 18.3 % / 32.5 %), GR-1 tabletop 50.0 %. Real GR-1 humanoid: 76.8 % average with full data, 42.6 % with 10 % (Diffusion Policy 46.4 % / 10.2 %); industrial tasks 70.0 %.
- **Failure modes:** Authors: mainly short-horizon tabletop tasks; pre-training benefit shrinks with larger fine-tuning sets; 'Pack Machinery' at 8 % in the low-data setting. Simulated threading / assembly stay below 45 %.
- **How precision is added:** None. Simulation + real robot.
- **Latency and availability:** 63.9 ms per 16-action chunk on an L40 (bf16); action module outputs at 120 Hz. Code and GR00T-N1-2B weights public (github.com/NVIDIA/Isaac-GR00T).
- **Summary:** An open dual-system humanoid VLA. On the simulated threading and three-piece assembly tasks it reaches 37 % and 43 % with 100 demos, better than Diffusion Policy but far from reliable. Later versions (N1.6, N1.7) are used as frozen bases in the residual RL papers of this list.

### [65] OpenVLA: An Open-Source Vision-Language-Action Model
*Moo Jin Kim, 2024 | CoRL 2024 (PMLR v270) (venue verified; source https://proceedings.mlr.press/v270/kim25c.html) | relevance 1*

- **Links:** arXiv:2406.09246 (https://arxiv.org/abs/2406.09246); project: https://openvla.github.io/; code: https://github.com/openvla/openvla
- **Method and inputs:** 7B-parameter VLA on the Prismatic VLM (DINOv2 + SigLIP vision encoder, Llama 2 7B); each of 7 action dimensions is discretised into 256 bins and predicted as tokens, one step at a time. Inputs: a single image + language (no proprioception, no history). Trained on ~970k Open X-Embodiment trajectories.
- **Precise / contact-rich / long-horizon results:** +16.5 points absolute over RT-2-X across 29 WidowX / Google Robot tasks. Franka fine-tuning on seven tasks with 10-150 demos: the only method >= 50 % on all, +20.4 % over Diffusion Policy on average; Diffusion Policy matches or beats it on narrow single-instruction tasks and gives smoother, more precise trajectories on highly dexterous ones. No insertion / assembly task.
- **Failure modes:** Authors: single-image input only; too slow for high-frequency control such as 50 Hz ALOHA; reliability typically below 90 %; no action chunking. RLDG (this list) reports that OpenVLA fine-tuned on human demonstrations plateaus on connector insertion and runs at 4 Hz.
- **How precision is added:** None. Real robot.
- **Latency and availability:** ~6 Hz on RTX 4090 (bfloat16); 4-bit quantisation 3 Hz on A5000 with no loss; LoRA rank 32 matches full fine-tuning. Code (github.com/openvla/openvla) and weights (huggingface.co/openvla) public.
- **Summary:** The open 7B autoregressive VLA baseline. The authors themselves list low control rate, single-image input and sub-90 % reliability as limits, and Diffusion Policy is better on narrow precise tasks. Background; superseded for fine-tuning by OpenVLA-OFT.


## B. Force / torque / tactile-aware VLAs (precision through sensing and control interface)

### [3] Demystifying When and Why VLAs Fail in Contact-Rich Tasks and How to Fix Them
*Carlota Parés-Morlans, 2026 | CoRL 2026 (Spotlight) (venue verified; source https://arxiv.org/abs/2608.01402) | relevance 3*

- **Links:** arXiv:2608.01402 (https://arxiv.org/abs/2608.01402); project: https://stanford-iprl-lab.github.io/fact/; code: none confirmed
- **Method and inputs:** FACT (Force-Aware Contact-rich manipulation via Timestep modulation): a post-training recipe for flow-matching VLAs (mainly pi0.5; also pi0, GR00T N1). Inputs: external RealSense D435 + wrist ZED Mini RGB, proprioception, 6-axis wrist F/T (Bota SensONE, 400 Hz), language. Two changes: (a) logit-normal flow-time sampling that puts ~6x more training mass on low noise levels (tau<0.2); (b) time-aware force injection (current force modulates AdaRMS scale in each action-expert layer; 30-step (~2 s) force history through a causal TCN as tokens; gradient gating below 0.5 N). ~2.2M added parameters.
- **Precise / contact-rich / long-horizon results:** Real Franka Research 3, 100 teleoperated demos per task (Haply Inverse 3 haptic device with force feedback), 40 rollouts per task per method (~2,500 total). pi0.5 -> FACT: plug insertion 30.0 -> 57.5 %, USB insertion 37.5 -> 47.5 %, button push 12.5 -> 75.0 %, board erasing 100 -> 90 %, key insertion 15.0 -> 60.0 %; mean 39.0 -> 66.0 %. Best prior force-VLA baseline (ForceVLA re-implemented on pi0.5) 40.5 %. Tolerances described as sub-millimetre for plug / USB (no mm values).
- **Failure modes:** Authors separate two failure classes. Precision failures: the policy cannot reproduce near-zero, sub-mm corrective actions during contact; vision is least informative there (occlusion), and the Beta flow-time schedule under-trains low-noise steps. Force failures: force is sparse (near zero in free space) so naive concatenation is ignored; instantaneous readings lose dynamics. USB still fails from sub-mm misalignment (47.5 %); key insertion fails by missing the hard stop.
- **How precision is added:** Training-schedule change (no new data / parameters) plus wrist F/T history injection; pure imitation learning, no RL, no human correction. Real robot only.
- **Latency and availability:** Policy at 15 Hz, Cartesian impedance / operational-space torque control at 1 kHz; inference latency not reported. Code, bill of materials and STL files announced as 'will be released' on the project page; no weights link found.
- **Summary:** A controlled study of why pi0.5-class VLAs fail on plug / USB / key insertion and button pushing, attributing failures to under-trained low-noise flow steps and to under-used force input. The proposed FACT recipe raises mean success from 39 % to 66 % over 5 real tasks with 100 demos each, while re-implemented ForceVLA and TA-VLA give ~41 %. Even after the fix, sub-mm USB insertion stays below 50 %.

### [12] DEFT-VLA: Stage-Localized Force Specialization for Contact-Rich Robotic Manipulation
*Zan Huang, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2610.14854) | relevance 3*

- **Links:** arXiv:2610.14854 (https://arxiv.org/abs/2610.14854); code: none confirmed
- **Method and inputs:** pi0.5 with a shared VLM prefix and two action experts: the base expert for non-contact motion and a contact expert (initialised from the base, plus a wrist F/T history token) trained only on contact segments with a curriculum that blurs images and masks state so that it must use force. Training labels: contact when the wrench norm exceeds a per-task threshold (2-5 N). At run time a light stage estimator (attention-pooled frozen VLM image tokens + state MLP + causal GRU on wrench history, with hysteresis) routes between the two experts.
- **Precise / contact-rich / long-horizon results:** Real Mercury B2 dual-arm with wrist F/T, 50-130 demos per task, 20 trials. Pipette-tip attachment / bimanual pipette aspiration / whiteboard wiping: pi0.5 30 / 5 / 70 %; pi0.5 + force token 10 / 20 / 45 %; pi0.5 + force token + global force-attention curriculum 25 / 5 / 30 %; DEFT-VLA 70 / 50 / 90 %.
- **Failure modes:** Authors: adding force globally degrades the non-contact alignment (force token alone lowers two of three tasks); remaining failures include repeated pressing and mistimed expert switching; wiping still uses manual switching; three task families only.
- **How precision is added:** A learned contact-stage estimator switches to a force-specialised action expert (imitation learning). Real robot.
- **Latency and availability:** 15 Hz. No code / project link.
- **Summary:** Finds that feeding force to the whole policy hurts the free-space part, and that confining force to a separate contact expert selected by a learned stage estimator gives 70 / 50 / 90 % versus 30 / 5 / 70 % for pi0.5. This is direct evidence for 'recognise the stage, then switch the contact behaviour'. The stage signal is binary contact / no-contact from wrench and VLM tokens, not a semantic assembly step.

### [21] Never Too Late for Force: Accelerating VLA Post-Training with Reactive Force Injection
*Yi Wang, 2026 | CoRL 2026 (Spotlight) (venue verified; source https://arxiv.org/abs/2607.14236) | relevance 3*

- **Links:** arXiv:2607.14236 (https://arxiv.org/abs/2607.14236); project: https://lift-policy.github.io/; code: https://github.com/y-wng/lift
- **Method and inputs:** LIFT (Late Reactive Injection of Force for VLA post-Training) on pi0.5. A 'reactive' action expert is copied from the pretrained action expert; recent 6-D end-effector force / torque is encoded by a causal GRU and injected through zero-initialised cross-attention. Force is added only in the post-training stage (base data from a handheld gripper has no force). Inputs: one wrist RGB camera, language, 6-D F/T.
- **Precise / contact-rich / long-horizon results:** Real Flexiv Rizon 4S + Robotiq 2F-85 with built-in 6-D F/T. Stage 1 data: handheld iPhone gripper (no force); stage 2: online DAgger with Flexiv bilateral teleoperation, 20-30 episodes and ~2-3 h per experiment. Book insertion: LIFT peak 0.6 vs pi0.5 + online DAgger 0.4; Hanoi ring on a 10 mm pole: 0.6 vs 0.3 (ends 0.2); towel folding 0.825 vs 0.725. 3 x 10 rollouts per checkpoint. Offline-only DAgger with LIFT falls to 0 on book insertion.
- **Failure modes:** Authors: human takeover timing is hard to judge and burdens the operator, limiting data efficiency; single arm only; towel task hurt by monocular depth ambiguity. Absolute success on the two insertion tasks stays at 0.6.
- **How precision is added:** Wrist F/T sensing + human corrections (online DAgger, RLPD-style symmetric sampling of old and new data). No RL. Real robot.
- **Latency and availability:** 10 Hz position control, chunk horizon 10, 3-step latency offset; latency in ms not stated. Code released (github.com/y-wng/lift, built on openpi); weights not stated.
- **Summary:** Adds force to pi0.5 late, during human-in-the-loop post-training, so that base data without force (handheld gripper) can still be used. With 20-30 corrective episodes it roughly doubles success of pi0.5 + DAgger on book insertion and ring placement, but tops out at 0.6. The authors name operator burden of deciding when to take over as the main limit.

### [22] FR-VLA: Implicit Force Reasoning VLA for Contact-Rich Manipulation
*Jiaju He, 2026 | CoRL 2026 (venue verified; source https://arxiv.org/abs/2610.25981) | relevance 3*

- **Links:** arXiv:2610.25981 (https://arxiv.org/abs/2610.25981); project: https://fr-vla.pages.dev/; code: none confirmed
- **Method and inputs:** VLA (VLA-Adapter-style action bridge) with learnable force-query tokens that estimate a 'force admission' signal from vision-language context; the signal gates a tokenised force pathway (VQ-VAE force tokenizer, 8 codes) feeding action generation. Inputs: third-view D455 + wrist D405, 6-D wrench history, robot state, language. Auxiliary contact-phase loss with labels derived offline from wrench deviation and gripper state.
- **Precise / contact-rich / long-horizon results:** Real UR5e / UR3e, 70-90 demos per task via 3D-mouse teleoperation with Cartesian impedance control, 20 trials per stage. FR-VLA: gear assembly 90 %, switch-cable top (Ethernet) 60 %, switch-cable side (power connector) 35 %, curved-surface cleaning 70 %, screw tightening 40 %, seat-belt buckle 55 %; mean 58.3 %, +20.8 points over the strongest baseline (VLA-Adapter with force / ForceVLA / TA-VLA). Without force admission 35.0 %. Tolerances not stated.
- **Failure modes:** Authors: fine force-conditioned corrections in precision phases remain difficult because small force-guided adjustments are diluted by behaviour cloning; phase prediction errors concentrate at contact onset and release; deformable cable variation generalises worse. Screw tightening is 40 %, side connector 35 %.
- **How precision is added:** Wrist F/T sensing with learned gating of when to use it; behaviour cloning only (authors suggest force-sensitive residual heads as future work). Real robot.
- **Latency and availability:** Control rate / latency not stated; images 10 Hz, force and actions 50 Hz, chunk 8; inference on one RTX 3090. Project page only; code / weights not stated.
- **Summary:** A force-aware VLA that learns from vision-language context when to admit force information into action generation. On six real contact-rich stages with 70-90 demos each it averages 58 %, about 21 points above ForceVLA / TA-VLA-style baselines, but screw tightening reaches only 40 %. The authors themselves propose residual heads for the fine corrections that behaviour cloning dilutes.

### [23] ForceVLA2: Unleashing Hybrid Force-Position Control with Force Awareness for Contact-Rich Manipulation
*Yang Li, 2026 | CVPR 2026 (venue verified; source https://arxiv.org/abs/2603.15169) | relevance 3*

- **Links:** arXiv:2603.15169 (https://arxiv.org/abs/2603.15169); project: https://sites.google.com/view/force-vla2/home; code: none confirmed
- **Method and inputs:** pi0-style flow-matching VLA whose action is hybrid: end-effector pose change plus a predicted contact force, executed by a hybrid force-position controller. Text 'force prompts' name the current sub-task and advance through a predefined sub-task list; a cross-scale mixture of experts (visual, state, force) fuses modalities; raw force also bypasses fusion as a reactive path. Inputs: multi-view RGB, task prompt, force prompt, end-effector pose, 6-D F/T.
- **Precise / contact-rich / long-horizon results:** Real Flexiv Rizon 4s, 1,000 trajectories over 5 tasks collected with a force-feedback GELLO, 20 trials per task. Press bottle / clean vase / clean board / retrieve plate / assemble gears: pi0 35 / 20 / 35 / 0 / 0 (mean 18.0 %), pi0.5 45 / 30 / 45 / 15 / 20 (31.0 %), ForceVLA 70 / 25 / 55 / 15 / 10 (35.0 %), ForceVLA2 80 / 75 / 70 / 35 / 70 (66.0 %).
- **Failure modes:** Baselines overload the arm or lose contact. Injecting force into the VLM pathway dropped mean success to 5 %; retrieve plate remains 35 %. Real-world only (authors: no suitable simulation benchmark for force).
- **How precision is added:** Force as both input and output (hybrid force-position control) with sub-task-indexed force prompts; imitation learning. Real robot.
- **Latency and availability:** 15 Hz inference on RTX 4090 (chunk 30). Project page; code / data URLs not stated.
- **Summary:** Moves from force-as-input to force-as-output: the VLA predicts a contact force that a hybrid controller tracks, with a sub-task prompt telling it which contact regime it is in. Gear assembly goes from 0-20 % (pi0, pi0.5, ForceVLA) to 70 %. The sub-task force prompt is advanced through a predefined list, i.e. stage recognition is assumed rather than learned.

### [24] TA-VLA: Elucidating the Design Space of Torque-aware Vision-Language-Action Models
*Zongzheng Zhang, 2025 | CoRL 2025 (venue verified; source https://arxiv.org/abs/2509.07962) | relevance 3*

- **Links:** arXiv:2509.07962 (https://arxiv.org/abs/2509.07962); project: https://zzongzheng0918.github.io/Torque-Aware-VLA.github.io/; code: none confirmed
- **Method and inputs:** Design study of how to feed joint torque into pi0 (and RDT): injecting a 2 s torque history as one token into the action expert (decoder) works better than into the VLM encoder; an auxiliary torque-prediction objective is added. Torque comes from motor currents (tau = k_t * i) of all 7 joints: no external F/T sensor.
- **Precise / contact-rich / long-horizon results:** Real Cobot Magic ALOHA (low-cost dual arm), 400 teleoperated demos per task, 20 trials. pi0 -> torque-aware pi0: button pushing 5 -> 18, charger plugging 0 -> 17, USB plugging 0 -> 17, socket unplugging 16 -> 19, door handle 2 -> 15 (out of 20). Regular tasks unchanged (16-19 / 20).
- **Failure modes:** Authors: motor-current torque depends on calibration, noise and thermal drift; may degrade in prolonged / high-load tasks. Re-implementations: 26.5 % on wiping / pivoting (CompVLA), ~41 % class on insertion (FACT).
- **How precision is added:** Joint torque from motor current as input and as prediction target (imitation learning). Real robot.
- **Latency and availability:** Inference 94 ms vs 91 ms for pi0 on RTX 4090; 50-step chunks. Project page; code repository not stated.
- **Summary:** Shows on a low-cost ALOHA-class arm that pi0 without torque gets 0/20 on charger and USB plugging and 17/20 with motor-current torque injected into the action expert. Important for low-cost arms without F/T sensors (like PiPER). Needs 400 demos per task.

### [25] ForceBench: Benchmarking Force Integration for Robotic Manipulation
*Xuan Han, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2610.19604) | relevance 3*

- **Links:** arXiv:2610.19604 (https://arxiv.org/abs/2610.19604); project: https://forcebench-platform.github.io/; code: none confirmed
- **Method and inputs:** Simulation benchmark (Isaac Lab, Franka + parallel gripper) for comparing ways of feeding six-axis wrist force into a VLA with a shared pi0.5 backbone: no force, token fusion, prompt fusion, cross-attention, token fusion + future-force prediction, temporal prompt, dual-path fusion; external references pi0, ForceVLA, ForceFlow. Inputs: external + wrist RGB, 7-D state, language, 6-axis F/T.
- **Precise / contact-rich / long-horizon results:** 8 sim tasks incl. Nut Thread (centre error <= 2.5 mm, height within -2 / +1 mm, axis <= 10 deg), 200 scripted demos per task. Mean sim success: no-force pi0.5 23.25 %, prompt fusion 35.31 %, dual-path 35.13 %, ForceVLA 21.94 %, pi0 23.31 %, ForceFlow 6.88 %. On Nut Thread the no-force baseline (31.5 %) beats the temporal force designs (22.0 %, 16.5 %). Real Franka Research 3 (5 tasks incl. plug insert, block insert; 200 demos per task; 20 trials): no force 40 %, prompt fusion 63 %, dual-path 63 %, ForceVLA 33 %.
- **Failure modes:** Force integration does not help uniformly: gains concentrate on physical-property inference; several force designs lower success on nut threading and block insertion; many methods are near zero on stove press / drawer pull. All pi0.5 variants stay at or below ~35 % mean in simulation.
- **How precision is added:** Compares force-input architectures only (imitation learning). Simulation + real robot.
- **Latency and availability:** 15 Hz control, 50-step chunks; latency not stated. Project page; repository URL not stated in the paper text read.
- **Summary:** A benchmark that isolates how wrist force is injected into a pi0.5-based VLA. Simple prompt-level fusion is as good as more complex designs (35 % vs 23 % without force), and on nut threading force input does not beat the vision-only baseline. Evidence that 'add F/T to the VLA' alone does not solve threaded assembly.

### [46] CompVLA: A Variable Compliance Vision-Language-Action Model for Contact-rich Manipulation
*Jongmin Kim, 2026 | CoRL 2026 (venue verified; source https://arxiv.org/abs/2609.23614) | relevance 2*

- **Links:** arXiv:2609.23614 (https://arxiv.org/abs/2609.23614); project: https://compvla.github.io; code: none confirmed
- **Method and inputs:** pi0 with an added 'compliance expert' that predicts time-varying diagonal stiffness and a virtual displacement, executed by a geometric impedance controller. Stiffness / displacement labels are derived from F/T recorded in demonstrations; force is not needed at inference. Inputs: three D435i cameras (front, side, wrist), TCP pose + gripper state, language.
- **Precise / contact-rich / long-horizon results:** Real Franka Research 3, 100 demos per task from leader-follower teleoperation with haptic feedback (ATI Axia F/T on the follower), 20 episodes x 3 runs. Contact-rich average (erase whiteboard, pivot, cup dispense): pi0 31.5 %, ForceVLA 54.4 %, TA-VLA 26.5 %, CompVLA 67.1 %, Diffusion Policy 3.3 %, ACT 15.0 %. No insertion / threaded task; tolerances not stated.
- **Failure modes:** Authors: compliance cannot compensate for large errors of the predicted reference motion; cup dispense limited by reaching a small button (35 %); only one dominant compliance direction is modelled; compliance labels give little guidance before contact.
- **How precision is added:** Learned variable impedance (stiffness + virtual displacement) from force-labelled demonstrations; no RL / corrections. Real robot.
- **Latency and availability:** Policy rate / latency not stated; data at 10 Hz, action horizon 25, 10 denoising steps. Dataset and conversion code announced; no repository URL or weights stated.
- **Summary:** Extends pi0 to output stiffness and virtual displacement for an impedance controller, trained from leader-follower demonstrations with force labels. It raises contact-rich average success from 31.5 % (pi0) and 54.4 % (ForceVLA) to 67.1 % on wiping / pivoting / dispensing. It does not test insertion or screwing.

### [47] FAVLA: A Force-Adaptive Multi-Rate VLA Model for Contact-Rich Robotic Manipulation
*Yao Li, 2026 | NeurIPS 2026 (venue verified; source https://arxiv.org/abs/2602.23648) | relevance 2*

- **Links:** arXiv:2602.23648 (https://arxiv.org/abs/2602.23648); project: https://nmll.github.io/favla_project/; code: none confirmed
- **Method and inputs:** pi0-style VLA (LoRA from pi0 weights) split into two rates: a slow VLM encodes vision, language and a 10-step 6-axis force history and predicts future force mean / variance; a fast action expert refines 32-step chunks with the latest force tokens injected into every layer through learned gates. The VLM : action-expert execution ratio is scheduled from 1:1 to 1:4 by the predicted force variance. Inputs: wrist + external RGB, 7-D state, F/T (flange sensor), language.
- **Precise / contact-rich / long-horizon results:** Real dual-arm xArm platform, 310 SpaceMouse-teleoperated demos (80 per high-precision task, 50 per contact-rich task; force rendered to the operator as audio), 20-30 trials. Mean 88.8 % over USB insertion (sub-mm), gear assembly (90.0 %), box flipping (95.0 %), board wiping (75.0 %), cucumber peeling (96.0 %); about 46 points above pi0 and 19 above ForceVLA (per-task baselines in a figure). Peak contact force in gear assembly 7.6 N vs 12.5 N (pi0).
- **Failure modes:** Authors: depends on demonstration quality and on a force-aware teleoperation system; fixed large fusion weights caused early gripper release in gear assembly; no error bars; combining with RL and recovery is future work.
- **How precision is added:** Force history + faster force-reactive action expert whose rate adapts to predicted contact (imitation learning). Real robot.
- **Latency and availability:** RTX 4090: VLM ~47 ms, action expert ~27 ms; 13.5 Hz at 1:1, up to ~25.8 Hz action updates at 1:4. Code announced for the project page; not open at submission.
- **Summary:** Raises the reaction rate of a force-aware VLA during contact by running the action expert up to four times per VLM pass, scheduled by predicted force variance. Reports 88.8 % mean on five real tasks including sub-mm USB insertion and gear assembly with 50-80 demos each. Reaction rate stays at ~26 Hz, far below a 50-500 Hz residual or impedance loop.

### [48] Act with Sight, Verify by Touch: Adapting VLAs to Object Insertion via Tactile Memory Retrieval
*Takuma Tsukakoshi, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2612.05625) | relevance 2*

- **Links:** arXiv:2612.05625 (https://arxiv.org/abs/2612.05625); code: none confirmed
- **Method and inputs:** Tacmi: a test-time verifier for a LoRA-adapted pi0.5. The VLA (external + wrist RGB, end-effector pose, gripper, language; it never reads touch) samples N candidate chunks; a non-parametric memory of tactile-array (3x3 three-axis) + wrist F/T embeddings re-ranks them by nearest-neighbour distance. A compliance controller and force guard execute the chosen target.
- **Precise / contact-rich / long-horizon results:** Real UR5e + Robotiq Hand-e + PapillArray tactile sensor; pre-grasped 3D-printed pegs, 2 mm tolerance; 64 VR-teleoperated demos (32 square, 32 round); 32 trials per condition. pi0.5 alone -> with Tacmi: round 84.4 -> 100 %, square 65.6 -> 84.4 %, unseen triangle 59.4 -> 87.5 %, pentagon 65.6 -> 93.8 %, star 18.8 -> 75.0 %.
- **Failure modes:** Failures: misalignment, tilting, aborts on force limits. Authors: the selector cannot produce an action absent from the VLA's candidates; distance is not a calibrated success probability; one task, one VLA, one sensor; rigid wrist without passive compliance.
- **How precision is added:** Touch-based re-ranking of VLA action samples + low-level compliance control with force guards; no RL / retraining of the VLA on touch. Real robot.
- **Latency and availability:** Policy queried at 15 Hz, compliance controller at 500 Hz, RTX 4090; latency not stated. No code / project link.
- **Summary:** Keeps the VLA vision-only and uses a tactile / force memory to choose among sampled action chunks at test time. On 2 mm-clearance peg insertion with 64 demos it raises pi0.5 from 19-84 % to 75-100 % across seen and unseen peg shapes. An example of adding contact awareness by action selection rather than by changing the policy.

### [49] ForceVLA: Enhancing VLA Models with a Force-aware MoE for Contact-rich Manipulation
*Jiawen Yu, 2025 | NeurIPS 2025 (venue verified; source https://arxiv.org/abs/2505.22159) | relevance 2*

- **Links:** arXiv:2505.22159 (https://arxiv.org/abs/2505.22159); project: https://sites.google.com/view/forcevla2025/; code: none confirmed
- **Method and inputs:** pi0 plus FVLMoE: the 6-axis force / torque reading is projected to a token, appended to the VLM's vision-language features and routed through a sparse mixture of 4 experts; the fused features are added to the flow action head. Inputs: static + wrist RGB, 7-D proprioception, 6-axis F/T (estimated external wrench of a Flexiv Rizon), language.
- **Precise / contact-rich / long-horizon results:** Real Flexiv Rizon, ~50 demos per task via Meta Quest 3 teleoperation (ForceVLA-Data: 244 trajectories). Five tasks (bottle pumping, plug insertion, USB insertion, whiteboard wiping, cucumber peeling): mean 60.5 % vs pi0 without force 37.3 % and pi0 with force 40.2 %. Multi-task model: 67.5 % mean but USB insertion 10 %. Unstable-socket generalisation 20 %.
- **Failure modes:** Authors: uses estimated wrench, not a high-fidelity F/T sensor; validated only on arms with integrated force sensing. Later re-implementations report ForceVLA at 40.5 % (FACT, on pi0.5), 54.4 % (CompVLA), 21.9 % sim / 33 % real (ForceBench), i.e. the gain does not transfer uniformly.
- **How precision is added:** Force / torque input fused after the VLM (imitation learning). Real robot.
- **Latency and availability:** Not stated. Code and data announced on the project page ('will be released').
- **Summary:** The first widely cited force-aware VLA: a mixture-of-experts fuses wrist force with pi0's features. It raises mean success on five contact-rich tasks from 37 % to 61 % with ~50 demos each. Independent 2026 re-implementations find smaller or no gains.

### [50] Tactile-VLA: Unlocking Vision-Language-Action Model's Physical Knowledge for Tactile Generalization
*Jialei Huang, 2025 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2507.09160) | relevance 2*

- **Links:** arXiv:2507.09160 (https://arxiv.org/abs/2507.09160); code: none confirmed
- **Method and inputs:** pi0 fine-tuned with tactile tokens (two high-resolution tactile sensors on a UMI gripper, normal + shear force) and a hybrid position-force controller: the policy outputs position and target force; a correction is applied only when the force error exceeds a threshold. Tactile-VLA-CoT adds chain-of-thought reasoning about failures at fixed intervals. Inputs: vision history, language, tactile, proprioception.
- **Precise / contact-rich / long-horizon results:** USB / charger insertion-extraction: pi0-base 5 % / 40 %, pi0-fast 0 % / 25 %, Tactile-VLA 35 % / 90 %; 100 demos per task collected with a handheld UMI device with tactile sensors. Wiping: 80 % in-domain; on an unseen blackboard 15 % -> 80 % with CoT reasoning.
- **Failure modes:** USB insertion stays at 35 %. Authors note that conventional teleoperation is insufficient for collecting tactile data because operators have no force feedback (hence the handheld device).
- **How precision is added:** Tactile sensing + hybrid position-force control; language-conditioned force level. Real robot.
- **Latency and availability:** Tactile 100 Hz, vision 20 Hz; control rate / latency not stated. No code link.
- **Summary:** Adds tactile input and a force target to pi0 and uses the VLM's language knowledge to choose force levels. Charger insertion reaches 90 % but USB only 35 % with 100 demos. Notes that teleoperation without force feedback gives poor contact data.


## C. RL on top of VLAs / BC policies, residuals, and human-in-the-loop correction (precision through experience)

### [2] RL Token: Bootstrapping Online RL with Vision-Language-Action Models
*Charles Xu, 2026 | arXiv preprint (Physical Intelligence) (venue NOT verified; source https://arxiv.org/abs/2604.23073) | relevance 3*

- **Links:** arXiv:2604.23073 (https://arxiv.org/abs/2604.23073); project: https://www.pi.website/research/rlt; code: none confirmed
- **Method and inputs:** A small encoder transformer is added to a frozen pi0.6 VLA to produce a compact 'RL token' (trained with a reconstruction bottleneck) from the VLA's final-layer embeddings. Online, only a small actor and TD3-style twin critics are trained on the RL token + proprioception; the actor also receives the VLA's reference action chunk and is regularised toward it; it outputs 10-step chunks. A human operator intervenes by teleoperation, decides when to hand the critical phase to the RL policy and gives sparse success labels. Vision + proprioception only (no force input listed).
- **Precise / contact-rich / long-horizon results:** Four real tasks: screw installation (sub-mm alignment), zip-tie fastening (mm precision), Ethernet insertion, charger insertion. 400-1,000 RL episodes, ~15 min to 5 h of robot data per experiment. Screw critical phase 20 % -> 65 %; full-task success +40 % (screw) and +60 % (zip tie); up to 3x faster on the critical phase; Ethernet steps to completion halved, some episodes faster than every teleoperated demo. Single-step baselines HIL-SERL and PLD failed to learn on Ethernet.
- **Failure modes:** Authors: the base VLA 'probes' near contact with repeated retries; full-task success is lower because errors compound from earlier stages; humans are still needed for reward labels, interventions and for switching between the base policy and the RL policy (automation is future work).
- **How precision is added:** Real-world online RL (chunked actor-critic on a VLA-derived token) + human interventions, applied only to the critical contact phase. Real robot.
- **Latency and availability:** 50 Hz control; VLA chunk 50, RL chunk 10; latency not stated. No code / weights stated.
- **Summary:** Physical Intelligence's method for the last-millimetre phase: a frozen pi0.6 exposes a learned token, and a tiny actor-critic is trained online for minutes to hours on just the critical phase. Screw installation in the critical phase goes from 20 % to 65 % and insertion becomes up to 3x faster. A human still decides when to switch to the RL policy, which is exactly the role a stage recogniser could take.

### [5] Foresight Residual RL for Long-Horizon Robot Manipulation with Vision-Language-Action Models
*Yuhan Liu, 2026 | IROS 2026 (venue verified; source https://arxiv.org/abs/2607.16506) | relevance 3*

- **Links:** arXiv:2607.16506 (https://arxiv.org/abs/2607.16506); project: https://jaysparrow.github.io/foresight-residual-rl; code: none confirmed
- **Method and inputs:** Residual RL (PPO) on a frozen pi0 that is fine-tuned per subtask. Each subtask's sparse success reward is multiplied by an offline-trained visual 'foresight predictor' that estimates, from the terminal image, whether the next subtask will succeed. Base policy: third-person + wrist RGB and 8-D proprioception; residual: wrist camera only (frozen DINOv2 features + LSTM); residual scale 0.1. No force, no object poses.
- **Precise / contact-rich / long-horizon results:** Simulation only (Isaac Gym; Kuka IIWA + Robotiq 3-finger): wrench-on-nut tightening in three phases (grasp wrench, move-insert on nut with < 2 mm clearance, rotate >= 60 deg). Full task, 512 episodes x 4 seeds: pi0 end-to-end 54.9 %, pi0 chained 41.4 %, pi0 + residual (plain reward) 54.5 %, pi0 + foresight residual 85.6 %. Oracle-initialised insert subtask: pi0 45.7 % -> residual 92.2 %. Demos: 2,560 per subtask from a scripted / RL expert with privileged state.
- **Failure modes:** Authors: simulation only; on-hardware online RL cost expected to be the main obstacle; one task with a known phase decomposition; demonstrations contain no recovery behaviour; predictor accuracy may degrade as the residual shifts terminal states. Plain per-subtask residual RL does not improve the full task (54.5 %) because subtask success ignores downstream feasibility.
- **How precision is added:** Residual RL with a learned stage-transition (downstream-success) predictor shaping the reward. Simulation.
- **Latency and availability:** 20 Hz control, base chunk horizon 20; latency / GPU not stated. Project page; code / weights not stated.
- **Summary:** Shows on a simulated wrench-nut tightening task that a fine-tuned pi0 reaches 55 % and that naive per-stage residual RL does not help the full task, while weighting each stage's reward by a predictor of next-stage success gives 86 %. It directly combines a stage-level success predictor with residual RL on a VLA for a threaded-fastener task, but only in simulation and without force.

### [6] Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL)
*Jianlan Luo, 2024 | Science Robotics 2025 (published 2025-08-20, DOI 10.1126/scirobotics.ads5033) (venue verified; source https://www.eurekalert.org/news-releases/1095406) | relevance 3*

- **Links:** arXiv:2410.21845 (https://arxiv.org/abs/2410.21845); project: https://hil-serl.github.io/; code: https://github.com/rail-berkeley/hil-serl
- **Method and inputs:** Real-world vision-based RL (RLPD, 50/50 sampling of demo and online buffers) with human corrections through a SpaceMouse, a learned binary reward classifier (~200 positive / 1,000 negative images) and a low-level impedance controller with reference limiting. Inputs: wrist / side cameras (pretrained ResNet-10), end-effector pose, twist, force / torque, gripper state. 20-30 demos per task.
- **Precise / contact-rich / long-horizon results:** 100 trials per task, BC (same data budget) vs HIL-SERL: RAM insertion 29 -> 100 % (1.5 h), SSD assembly 79 -> 100 % (1 h), USB grasp-insertion 26 -> 100 % (2.5 h), IKEA side panels 77-79 -> 100 %, IKEA top panel 35 -> 100 %, whole IKEA assembly 1/10 -> 10/10, car dashboard 41 -> 100 %, timing belt 2 -> 100 %, Jenga whipping 8 -> 100 %; mean 49.7 -> 100 %, cycle time 9.6 -> 5.4 s. On RAM insertion: Diffusion Policy (200 demos) 27 %, HG-DAgger 29 %, residual RL 0 %, HIL-SERL without interventions 48 %.
- **Failure modes:** Authors: without online human corrections success drops sharply (0 % on dashboard); long sparse interventions can cause value over-estimation early in training. Policies are trained per task from scratch (the whole IKEA assembly uses scripted grasps with +/- 1 cm randomisation); no language and no generalist backbone. RL Token reports HIL-SERL failing to learn on Ethernet insertion in their setting; ConRFT reports 31.9 % for HIL-SERL within the same budget.
- **How precision is added:** Real-world off-policy RL + human interventions + impedance control with force / torque in the observation. Real robot.
- **Latency and availability:** Trained on a single RTX 4090; control frequency not stated in the text read. Code released (github.com/rail-berkeley/hil-serl).
- **Summary:** The reference result for precise assembly by real-world RL with human corrections: 100 % on RAM / USB insertion, timing-belt and IKEA panel assembly after about 1-2.5 h of training for most tasks, versus ~50 % for BC. Each policy is task-specific and trained from scratch. It defines the performance level that VLA-based methods are compared with on mm-level tasks.

### [7] RLDG: Robotic Generalist Policy Distillation via Reinforcement Learning
*Charles Xu, 2024 | RSS 2025 (venue verified; source https://www.roboticsproceedings.org/rss21/index.html) | relevance 3*

- **Links:** arXiv:2412.09858 (https://arxiv.org/abs/2412.09858); project: https://generalist-distillation.github.io/; code: none confirmed
- **Method and inputs:** Train task-specific policies with HIL-SERL (wrist image, end-effector pose, velocity, wrench), roll them out, and fine-tune generalist policies (OpenVLA with LoRA, Octo) on the RL-generated successful trajectories instead of human demonstrations.
- **Precise / contact-rich / long-horizon results:** Connector insertion (USB, Ethernet, VGA; unseen Type-C, HDMI, DisplayPort, XLR): OpenVLA on RL data +23 % over human data on trained connectors and > 2x on unseen (73/80 vs RL specialist 49/80); VGA 100 % with 45 RL episodes vs 300 human demos; unseen Type-C 100 % with 150 RL roll-outs while human data plateaus at 90 % with 900 demos. FMB multi-stage assembly insertion: 20/20 (RL data) vs 12/20 (human data).
- **Failure modes:** Authors' analysis: relabelling human states with RL actions recovers most of the gain, so action quality in the contact phase is the main factor; human data leaves a 'stuck' state where the part touches the board but does not align. Needs a reward per task; OpenVLA runs at 4 Hz vs 10 Hz for the RL policy.
- **How precision is added:** RL specialists (with wrench input) as data generators for a VLA. Real robot.
- **Latency and availability:** OpenVLA 4 Hz; RL policy 10 Hz. Project page states code is available there.
- **Summary:** Evidence that for mm-level insertion the quality of the actions in the data matters more than its quantity: a VLA fine-tuned on 45-150 RL roll-outs beats one trained on 300-900 human demonstrations. The analysis isolates the contact-phase actions as the cause. Directly relevant to judging and improving teleoperated data quality.

### [13] pi*0.6: a VLA That Learns From Experience
*Ali Amin (authors listed alphabetically; Physical Intelligence), 2025 | RSS 2026 (venue verified; source https://www.roboticsproceedings.org/rss22/p087.html) | relevance 3*

- **Links:** arXiv:2511.14759 (https://arxiv.org/abs/2511.14759); project: https://www.pi.website/blog/pistar06; code: none confirmed
- **Method and inputs:** RECAP (RL with Experience and Corrections via Advantage-conditioned Policies): a distributional value function (201 bins) is trained from sparse episode outcomes; the VLA is conditioned on a binarised advantage token ('Advantage: positive / negative'). Data: demonstrations, autonomous roll-outs labelled by outcome, and expert teleoperated interventions during roll-outs (always labelled positive). Policy: Gemma 3 4B backbone + 860M flow-matching action expert; inputs cameras (base + two wrist), joint / gripper positions, language. No force.
- **Precise / contact-rich / long-horizon results:** Real bimanual 6-DoF arms with parallel grippers. Box assembly: throughput roughly doubled after two iterations, ~90 % success within 600 s (600 autonomous trials + 360 trials with interventions per iteration). T-shirt / shorts folding > 90 % (300 trajectories on 4 robots per iteration). Strict failure-mode task 97 %. Espresso making run for 13 h. Headline: more than doubles throughput and roughly halves failure rate on the hardest tasks. No mm tolerance stated.
- **Failure modes:** Authors: box-assembly failures are mostly time-outs; diverse laundry does not reach 90 %; corrections alone do not fix subtle issues such as speed, and interventions are disruptive; the system still needs human labels, rewards, interventions and resets; exploration is naive; updates are offline batches, not online RL.
- **How precision is added:** Offline RL (advantage conditioning) from autonomous experience + human interventions; no force sensing. Real robot.
- **Latency and availability:** 50 Hz joint-position chunks; latency not stated. No code / weights release stated; the openpi repository lists only pi0, pi0-FAST and pi0.5 checkpoints.
- **Summary:** The main industrial-scale evidence that a VLA becomes reliable on long-horizon contact tasks (box assembly, espresso) through hundreds of autonomous roll-outs plus teleoperated interventions and advantage-conditioned training. It reaches ~90 % with doubled throughput, at a data cost of ~1,000 real episodes per iteration and task. The tasks are deformable / articulated, not mm-level threaded assembly.

### [14] From Imitation to Refinement - Residual RL for Precise Assembly (ResiP)
*Lars Ankile, 2024 | ICRA 2025 (not confirmed) (venue NOT verified; source https://arxiv.org/abs/2407.16677) | relevance 3*

- **Links:** arXiv:2407.16677 (https://arxiv.org/abs/2407.16677); project: https://residual-assembly.github.io; code: https://github.com/ankile/robust-rearrangement
- **Method and inputs:** A frozen chunked Diffusion Policy (32-step chunks, 8 executed) plus a per-step residual MLP trained with PPO in simulation (state + base action as input, sparse reward). The state-based result is then distilled to a vision policy (front + wrist RGB, ResNet-18) with ~400 synthetic + 10-40 real demos for the real robot.
- **Precise / contact-rich / long-horizon results:** FurnitureBench in simulation, 50 demos per task, low / medium randomness: one_leg (insert and screw a table leg) BC 54 / 26 % -> ResiP 98 / 76 %; round_table 12 / 4 % -> 94 / 77 %; lamp 7 / 2 % -> 97 / 70 %. Real one_leg after distillation: 5-6 / 10 with 40 real + synthetic demos, vs ~20-30 % real-only.
- **Failure modes:** Authors: relies on the base policy for the coarse motion and fails under high scene randomness; distillation to vision loses much of the 98 % state-based performance (real 50-60 %); simulator contact modelling can be unrealistic.
- **How precision is added:** Simulation residual RL at every control step on a chunked BC policy, then sim-to-real distillation. Sim + real.
- **Latency and availability:** Code and data released (github.com/ankile/robust-rearrangement).
- **Summary:** Directly on the team's target task: screwing a table leg in FurnitureBench. BC alone gets 54 % and a closed-loop RL residual gets 98 % in simulation, but only 50-60 % survives distillation to a real vision policy. It shows the gain comes from per-step reactive correction that chunked BC lacks.

### [15] Self-Improving Vision-Language-Action Models with Data Generation via Residual RL (PLD)
*Wenli Xiao, 2025 | ICLR 2026 (venue verified; source https://proceedings.iclr.cc/paper_files/paper/2026/hash/163a875ab0c2631ed30b7435c4c9b8f1-Abstract-Conference.html) | relevance 3*

- **Links:** arXiv:2511.00091 (https://arxiv.org/abs/2511.00091); project: https://wenlixiao.com/self-improve-VLA-PLD; code: none confirmed
- **Method and inputs:** Probe-Learn-Distill: (1) freeze the VLA (pi0, OpenVLA) and train a light residual actor with off-policy RL (critic warm-started by Cal-QL); (2) collect data with hybrid roll-outs: the base policy runs for a random number of steps, then the residual specialist takes over, so the data contains recoveries from the states the VLA actually visits; (3) distil back into the VLA by supervised fine-tuning (LoRA). Inputs: RGB, proprioception, language.
- **Precise / contact-rich / long-horizon results:** LIBERO: pi0 93.4 -> 97.2 %, OpenVLA 91.8 -> 99.2 %; SimplerEnv 71.8 -> 96.6 %. Real Franka pick-cube: PLD data 30/30, RLPD data 16/30, human teleoperation data 10/30; peg insertion 30/30 for all. Real YAM dual 6-DoF arms: GPU insertion / unplugging cycle run >= 1 h without human resets. Real-world RL: <= 2 h (Franka), up to 8 h per sub-task (YAM).
- **Failure modes:** Authors: RL-expert-only data lacks diversity; per-task reward classifier and human supervision needed; one-shot long-horizon (LIBERO-10) performance from PLD data is below human demonstrations; per-stage one-shot success on GPU insertion is not 100 % (relies on retries).
- **How precision is added:** Residual RL specialists generate policy-aligned recovery data that is distilled into the VLA. Real robot + simulation.
- **Latency and availability:** 20 Hz end-effector control (Franka). Project page; code repository not stated.
- **Summary:** Uses residual RL not as the deployed controller but as a data generator: RL takes over from the VLA mid-episode, and the resulting recovery data improves the VLA more than human teleoperation data (30/30 vs 10/30). This is the autonomous counterpart of a human-in-the-loop data loop, demonstrated on GPU insertion with low-cost 6-DoF arms.

### [16] ConRFT: A Reinforced Fine-tuning Method for VLA Models via Consistency Policy
*Yuhui Chen, 2025 | RSS 2025 (venue verified; source https://cccedric.github.io/conrft/) | relevance 3*

- **Links:** arXiv:2502.05450 (https://arxiv.org/abs/2502.05450); project: https://cccedric.github.io/conrft/; code: https://github.com/cccedric/conrft
- **Method and inputs:** Two-stage RL fine-tuning of a VLA (Octo-small; also RoboVLM): offline Cal-QL + consistency-policy BC on 20-30 demos, then online human-in-the-loop RL (SpaceMouse interventions) keeping the BC term. Only the consistency action head and critic are trained; encoders and transformer are frozen. Inputs: wrist (128 px) + side (256 px) RGB, end-effector pose, twist, force / torque, gripper.
- **Precise / contact-rich / long-horizon results:** Eight real Franka tasks incl. the contact-rich Insert Wheel and Hang Chinese Knot: 96.3 % mean after 45-90 min of online fine-tuning (about 80-120 roll-outs), vs HG-DAgger 65 %, PA-RL 71.3 %, HIL-SERL trained from scratch 31.9 % in the same budget; episodes 1.9x shorter than the offline baseline. Tolerances not stated.
- **Failure modes:** Authors: sensitive to reward engineering (binary classifier, reward hacking under distribution shift); frozen encoders and backbone limit adaptation of perception.
- **How precision is added:** Human-in-the-loop online RL on the VLA's action head; force / torque in proprioception. Real robot.
- **Latency and availability:** 10 Hz control. Code released (github.com/cccedric/conrft).
- **Summary:** Applies HIL-SERL-style human-in-the-loop RL to a pretrained VLA instead of training from scratch, reaching 96.3 % on eight real tasks in 45-90 minutes each. Starting from a VLA is about three times more effective than from-scratch HIL-SERL under the same time budget. Single-arm, single-stage tasks.

### [17] ForceRFT: Refining VLA Actions through Force-Guided Residual Reinforcement Learning
*Yichen Wang, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2609.22840) | relevance 3*

- **Links:** arXiv:2609.22840 (https://arxiv.org/abs/2609.22840); code: none confirmed
- **Method and inputs:** A frozen SmolVLA-based prior with ForceVLA-style wrench-vision-language fusion, plus a lightweight residual actor (twin critics) that refines each end-effector pose command using the wrist wrench and its temporal change. Trained on the real robot with human corrective supervision (SpaceMouse). Inputs: external + wrist RGB, 7-D proprioception, 6-D wrist wrench, language.
- **Precise / contact-rich / long-horizon results:** Real Franka Research 3 + Robotiq 2F-85 + OnRobot HEX-E F/T; 50 demos per task; 30 min of online collection + training per task; 30 trials. Plug insertion: SmolVLA fine-tuned 7/30, force-conditioned prior 12/30, residual imitation 19/30, ForceRFT 25/30. Ring-on-peg: 10 / 17 / 22 / 27. Whiteboard wiping: 2 / 4 / 8 / 11. Tolerances not stated.
- **Failure modes:** All 5 remaining insertion failures are timeouts; wiping remains unreliable (incomplete cleaning, no autonomous termination). Authors name coordinating local contact recovery with task-level progress in multi-stage tasks as future work.
- **How precision is added:** Wrist F/T + real-world residual RL with human corrections (30 min per task). Real robot only.
- **Latency and availability:** 10 Hz decisions, 50-slot chunks re-planned every ~8 commands; latency / GPU not stated. No code / project link.
- **Summary:** Puts a force-conditioned residual RL actor on a frozen SmolVLA-based policy and trains it for 30 minutes per task on the real robot with human corrections. Plug insertion rises from 7/30 (fine-tuned SmolVLA) to 25/30. It is the closest verified work to 'small VLA + force residual + human corrections', but single-arm, single-stage and without a venue.

### [18] VLaRL: Augmenting Vision-Language-Action Models with Simulation-Trained Latent-Conditioned Residual RL
*Namiko Saito, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2609.30868) | relevance 3*

- **Links:** arXiv:2609.30868 (https://arxiv.org/abs/2609.30868); code: none confirmed
- **Method and inputs:** Residual RL (TD3, residual scale 0.10) trained in MuJoCo on top of a frozen VLA (Flower; GR00T N1.7) and deployed on the real robot with no real-world RL. The residual is conditioned on the VLA's mean-pooled vision-language latent, the nominal VLA action, proprioception and wrist Cartesian force, so pixels never cross the sim-to-real gap; a transformer 'latent mapper' trained with Sinkhorn optimal transport shifts simulated latents toward real ones during training.
- **Precise / contact-rich / long-horizon results:** Real Franka Research 3; 32 demos per task by 3D-mouse teleoperation; tasks: button pressing, block pushing, cup stacking, drawer closing (cm-level success criteria). Base -> with residual: Flower button 67.5 -> 100 %, Flower block pushing 22.5 -> 50 %, GR00T N1.7 cup stacking 17.5 -> 45 %; improvement reported in all 8 task-backbone pairs (others only in a figure). No insertion / threading.
- **Failure modes:** Authors: the mapper needs roughly corresponding sim-real trajectories from a digital twin; it does not address contact-dynamics, friction or compliance gaps; the mapper is backbone-specific and the residual is trained per task category; sim and real trends do not always match.
- **How precision is added:** Simulation-trained residual RL conditioned on VLA latents + wrist force; zero real-world RL. Sim-to-real.
- **Latency and availability:** Control rate / latency not stated. No code / project page (video only).
- **Summary:** Trains a residual policy in simulation for a frozen VLA and transfers it by conditioning on the VLA's own latent instead of images. It improves real success on four contact tasks for two backbones without any real-world RL. Structurally the same recipe as Residual Copilot (sim-trained residual, real deployment) but with a VLA instead of a human as the base.

### [19] Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections
*Xiaomeng Xu, 2025 | NeurIPS 2025 (arXiv v5 is an extended version) (venue verified; source https://arxiv.org/html/2506.16685v5) | relevance 3*

- **Links:** arXiv:2506.16685 (https://arxiv.org/abs/2506.16685); project: https://compliant-residual-dagger.github.io/; code: https://github.com/yifan-hou/force_control
- **Method and inputs:** Two parts. (1) Compliant intervention interface: a handle with a 6-D F/T sensor on the end-effector and admittance control let a human push the robot to give small delta corrections while the policy keeps running (no takeover). (2) Compliant residual policy: takes the base policy's vision / proprioception plus force and outputs a residual pose and a target wrench, at ~50 Hz on top of a ~1 Hz Diffusion Policy; admittance controller at 500 Hz.
- **Precise / contact-rich / long-horizon results:** Real UR arm; book flipping (base 40 %), belt assembly (base 15.6 %; 43.8 % with force input), cable routing, gear insertion; base policies trained on 150-405 demos. With ~50-100 correction episodes per task the residual improves the base success by 64 points on average over the four tasks (+60 on book flipping, +50 on belt assembly); 45 points better than residuals trained from takeover (HG-DAgger-style) corrections. Retraining from scratch or fine-tuning the base policy with the same data gives -30 to +19 points.
- **Failure modes:** Authors: the base policy needs ~10-20 % success for the residual to work; limited robustness to large variations; kinesthetic correction needs a person at the robot. Takeover corrections introduce force discontinuities and distribution shift.
- **How precision is added:** Human delta corrections given through a compliant (force-sensing) interface + a fast force-aware residual predicting target wrench. Real robot.
- **Latency and availability:** Base 1 Hz, residual 50 Hz, admittance 500 Hz. Hardware design, data and code linked from the project page; admittance controller at github.com/yifan-hou/force_control.
- **Summary:** Shows that the form of the human correction decides whether it helps: small on-policy corrections applied through a compliant interface, learned by a 50 Hz force-aware residual, add ~64 points with 50-100 episodes, while takeover corrections and fine-tuning do not. A non-RL route to the same per-step contact correction that residual RL provides. Requires an F/T sensor.

### [20] RaC: Robot Learning for Long-Horizon Tasks by Scaling Recovery and Correction
*Zheyuan Hu, 2025 | IEEE Transactions on Robotics (T-RO) 2026 (venue verified; source https://rac.huzheyuan.io) | relevance 3*

- **Links:** arXiv:2509.07953 (https://arxiv.org/abs/2509.07953); project: https://rac.huzheyuan.io; code: https://github.com/Leo428/RAC
- **Method and inputs:** A data-collection protocol after BC pre-training: when the policy is about to fail, the operator takes over, first rewinds the robot to an in-distribution state (recovery), then completes the current sub-task (correction), and the episode is terminated after the intervention. Imitation objective unchanged. Policy: 368M flow-matching multi-modal diffusion transformer, 60-step (1 s) chunks. Inputs: overhead + two wrist RGB, robot state. No force.
- **Precise / contact-rich / long-horizon results:** Real bimanual xArm-7 with soft grippers: shirt hanging 78.3 % full-task success with ~5 h of data (ALOHA Unleashed 75.0 % with ~89 h / 5,345 demos); also airtight-container lid sealing and takeout-box packing (values in figures); a simulated bimanual assembly task. Claims ~10x less data-collection time than prior state of the art; at least 2x more data-efficient than batched full demonstrations and better than HG-DAgger. Success correlates with the number of recovery segments per roll-out.
- **Failure modes:** Terminating after the intervention means later sub-tasks get no data from that roll-out; full-demonstration policies show inconsistent sub-task progress. Whether VLAs show recovery behaviour is left open.
- **How precision is added:** Human recovery + correction data (data composition), no RL, no force. Real robot + simulation.
- **Latency and availability:** 60 Hz streams, policy inference every 0.5 s. Code: github.com/Leo428/RAC. Interface: Quest VR controllers with a clutch for takeover.
- **Summary:** Shows that what the human does during an intervention matters: explicitly demonstrating 'go back, then redo' gives long-horizon contact-rich policies with an order of magnitude less data. It is a human-policy alternation protocol defined at the sub-task level, which matches a system that already recognises stages.

### [35] ARISE: Understanding Failure Modes and Improving the Performance of RLT in Practice
*Junyu Lu, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2612.05720) | relevance 2*

- **Links:** arXiv:2612.05720 (https://arxiv.org/abs/2612.05720); code: none confirmed
- **Method and inputs:** An independent study of RL Token (frozen VLA + small actor-critic on a token read-out and proprioception) on pi0.5-based and other VLAs. Identifies two failure modes: 'critic hacking' (the actor exploits Q-values in unseen action regions; Q grew to ~2e6) and failed capability inheritance (a small MLP actor must reproduce whole action chunks). ARISE adds five fixes, incl. a zero-initialised bounded residual actor on the clipped VLA reference, critic layer norm, success anchors and chunk-level exploration noise.
- **Precise / contact-rich / long-horizon results:** ManiSkill side peg insertion: base 86 %, RLT 97 %, ARISE 99 %. Letter insertion (8 mm planar tolerance): base 28 %, RLT 0 % after warm-up, ARISE 86 % (78 % with 560 online episodes). Bimanual tower building (1,050 steps): 60 % / 0 % / 74 %. Real USB insertion on a Dobot arm: frozen VLA 59.2 %, RLT reproduction 15.8 % average before collapsing, ARISE 47/50 (94 %) in its last 50 episodes.
- **Failure modes:** No limitations section; one real task; no seed variance reported.
- **How precision is added:** Online RL on a frozen VLA with a bounded residual actor instead of a full chunk actor. Simulation + real robot.
- **Latency and availability:** Not stated; implementation described as open-sourced but no URL in the text read.
- **Summary:** Reports that a straightforward reproduction of RL Token collapsed (0 % in simulation, 15.8 % on real USB insertion) and that turning the actor into a bounded residual on the VLA's reference fixes it (94 %). Independent evidence that the residual form is the stable way to do online RL on a frozen VLA. Posted three days before this search; not peer reviewed.

### [36] Dual-Channel Human Intervention Learning and Variable Residual Authority for Frozen-VLA Residual RL
*Shohei Kamiguchi, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2612.05206) | relevance 2*

- **Links:** arXiv:2612.05206 (https://arxiv.org/abs/2612.05206); code: none confirmed
- **Method and inputs:** pi0.5 fine-tuned on 15 demos and frozen; a residual actor proposes bounded edits to sampled action chunks and a 10-head critic ensemble chooses among base and edited candidates. Human SpaceMouse interventions are used in two channels: the actor regresses onto the operator's correction (relative to the replaced base proposal), and the critic lowers bootstrap targets for the autonomous actions just before the takeover. 'Variable residual authority': the residual bound is a learned scalar in [0.02, 1.0] adapted toward a quantile of the corrections the operator demands. Inputs: front + wrist RGB, end-effector pose, gripper, language; no force.
- **Precise / contact-rich / long-horizon results:** Real UR5e, autonomous evaluation. Peg insertion (40 mm peg, 40.4 mm hole): pi0.5 0/30, EXPO-FT 6/30, proposed 24/30 after 6,000 steps (67 online episodes). Lever press with displaced toaster: 0/30 -> 21/30. Cube pick: 15/35 -> 23/35.
- **Failure modes:** Authors: single training runs, three tasks, one operator; no ablation against a fixed authority; no comparison with HIL-SERL / ConRFT / RL Token.
- **How precision is added:** Human-in-the-loop residual RL on a frozen VLA with an adaptive residual bound. Real robot.
- **Latency and availability:** 10 Hz Cartesian control. No code link.
- **Summary:** A frozen pi0.5 plus a residual whose allowed magnitude adapts to how large the human's corrections are. Peg insertion with 0.4 mm clearance goes from 0/30 to 24/30 in 67 online episodes. The adaptive authority is a single learned scalar, not stage-dependent. Posted three days before this search; not peer reviewed.

### [37] Object-Centric Residual RL for Zero-Shot Sim-to-Real VLA Enhancement
*Kinam Kim, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2606.18953) | relevance 2*

- **Links:** arXiv:2606.18953 (https://arxiv.org/abs/2606.18953); project: https://www.microsoft.com/en-us/research/articles/object-centric-residual-rl/; code: none confirmed
- **Method and inputs:** A 2-layer MLP residual trained with TD3 in MuJoCo on top of a frozen VLA (GR00T N1.5; also pi0.5). The residual sees only 6-DoF poses of task-relevant objects (FoundationPose + SAM2 on the real robot), proprioception and the base VLA action: no images, no force. A 'sim VLA' is trained by replaying the same teleoperation actions in simulation so that the residual meets base behaviour similar to the real one; pose noise (5 mm, 0.1 rad) and 10 % pose dropout for transfer.
- **Precise / contact-rich / long-horizon results:** Real Franka Research 3, 30 demos per task, 20 trials: cube lift 7 -> 17, pick-and-place 9 -> 16, stack cube 7 -> 15, close drawer 14 -> 20, stand cup up 5 -> 8; mean 42 % -> 76 %. No insertion task.
- **Failure modes:** Authors: pose tracking fails under occlusion / clutter / specular surfaces; objects must be specified manually; the dynamics gap may give sub-optimal corrections in contact-rich tasks; tasks needing sub-mm precision may exceed the pose accuracy.
- **How precision is added:** Simulation-trained residual RL on object poses, zero-shot to real. Sim-to-real.
- **Latency and availability:** VLA ~140 ms, residual ~0.06 ms, pose tracking ~18 ms per frame. Project page; code not stated.
- **Summary:** The same recipe as Residual Copilot (pose-based residual trained in simulation, deployed zero-shot) but with a VLA as the base. Mean real success rises from 42 % to 76 % on lift / stack / drawer-type tasks (no tolerances stated). The authors themselves say sub-mm tasks are beyond the pose accuracy.

### [38] Res-HIL: Human-Guided Residual Reinforcement Learning for Sample-Efficient Dexterous Manipulation
*Mariia Iavorskaia, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2609.30023) | relevance 2*

- **Links:** arXiv:2609.30023 (https://arxiv.org/abs/2609.30023); project: https://iavorskaiamariia.github.io/Res-HIL-website/; code: none confirmed
- **Method and inputs:** A zero-initialised residual (TD3 + BC term) on a frozen imitation policy (ACT). Each human intervention (SpaceMouse) gives two signals: direct supervision of the residual (human action minus base action) and a decaying reward penalty on the autonomous steps just before the intervention. Inputs: two wrist cameras (+ optional side camera), proprioception; no force input stated.
- **Precise / contact-rich / long-horizon results:** Real UR5, 20 demos, five tasks. Success after 10 min online: Res-HIL 100 / 64 / 50 / 66 / 92 % (peg easy / peg hard / vent insertion / cable routing 2-cam / 3-cam) vs HIL-SERL 90 / 30 / 10 / 0 / 0 % and ResFiT (no human) 0 %. Final (20-45 min): Res-HIL 100 / 96 / 100 / 88 / 100 %, HIL-SERL 100 / 94 / 84 / 0 / 0 %, ACT with 100 demos 84 / 60 / 80 / 80 / 92 %, ACT with 20 demos 36 / 28 / 44 / 46 / 70 %.
- **Failure modes:** HIL-SERL gives faster insertion cycles (2.0-2.7 s vs 2.7-3.4 s); without the BC term success drops to 20 %; the hard task needs human intervention for longer; scaling to diverse tasks is future work.
- **How precision is added:** Human-in-the-loop residual RL on a frozen BC policy. Real robot.
- **Latency and availability:** 7 Hz control. Project page; code not stated.
- **Summary:** Combines the residual idea with HIL-SERL-style interventions: the human correction supervises the residual directly and penalises what the policy did just before. With 20 demos and 10 minutes it beats full-policy HIL-SERL on five real insertion / routing tasks. Not a VLA, single arm.

### [39] Regularized Online Residual RL for High-Dimensional Action Chunks
*Minsung Yoon, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2612.01035) | relevance 2*

- **Links:** arXiv:2612.01035 (https://arxiv.org/abs/2612.01035); project: https://minsungyoon.org/projects/rrl-ac/; code: none confirmed
- **Method and inputs:** RRL-AC: online residual actor-critic that keeps the base VLA frozen (GR00T N1.6 in simulation; a BC policy on the real robot) and learns chunk-level corrections with conservative critic regularisation, ensemble pessimism and adaptive BC anchoring; asynchronous collectors. Inputs: camera images (head-mounted ZED Mini on the real robot), proprioception, instruction. No force.
- **Precise / contact-rich / long-horizon results:** Real bimanual kettle assembly (strainer insertion, lid seating, hand withdrawal) with two OpenArm manipulators + Tesollo DG-5F hands: BC 10/30 (33.3 %) -> RRL-AC 24/30 (80.0 %) after ~150 min of real-world RL (200 episodes, 133,502 transitions). Simulation (DexJoCo, 264 / 528-D chunks): consistent gains over the GR00T N1.6 base on six tasks (numbers in figures). Tolerances not stated.
- **Failure modes:** Authors: sparse online coverage of high-dimensional chunk spaces makes value gradients unreliable; higher Q does not always give better roll-outs; residual anchoring restricts the method to local refinement.
- **How precision is added:** Online residual RL on action chunks; no force, no human corrections described. Simulation + real robot (150 min).
- **Latency and availability:** 30 Hz per-step actions on the real robot; latency not stated. Project page; no code link found.
- **Summary:** A residual RL method for frozen chunked VLAs with very high-dimensional actions (bimanual dexterous hands). On a real bimanual kettle assembly it lifts success from 33 % to 80 % in about 150 minutes of on-robot learning. Shows that chunk-level residuals can be learned online on low-cost open hardware (OpenArm).

### [40] Steering Your Diffusion Policy with Latent Space Reinforcement Learning (DSRL)
*Andrew Wagenmaker, 2025 | CoRL 2025 (venue verified; source https://diffusion-steering.github.io) | relevance 2*

- **Links:** arXiv:2506.15799 (https://arxiv.org/abs/2506.15799); project: https://diffusion-steering.github.io; code: https://github.com/nakamotoo/dsrl_pi0
- **Method and inputs:** RL over the input noise of a frozen diffusion / flow policy (black-box access: choose the noise, observe the action); the policy weights are never changed. Applied to a single-task diffusion policy, a Bridge-trained DiT and pi0.
- **Precise / contact-rich / long-horizon results:** Real Franka with pi0 (DROID checkpoint): toaster 5/20 -> 18/20 after 80 episodes, spoon on plate 15/20 -> 19/20 after 65 episodes; single-task pick-and-place 2/10 -> 9/10 in ~40 episodes (RLPD 0/10). LIBERO with pi0: ~20 % -> ~100 % in ~10k samples. No insertion-type task.
- **Failure modes:** Authors: improvement is bounded by what the base policy's action distribution contains; narrow distributions leave little to steer; needs rewards and resets. Residual RL (ResiP) and V-GPS did not improve pi0 in their LIBERO test.
- **How precision is added:** Online RL in noise space (stays on the base policy's action manifold). Real robot + simulation.
- **Latency and availability:** Code released (github.com/ajwagen/dsrl, github.com/nakamotoo/dsrl_pi0).
- **Summary:** A sample-efficient way to improve a frozen flow / diffusion VLA with tens of real episodes by choosing its latent noise. It cannot create behaviours the base policy never produces, which is the limiting case for contact behaviours such as searching or re-pressing. GR-RL uses the same idea for shoe lacing.

### [41] GR-RL: Going Dexterous and Precise for Long-Horizon Robotic Manipulation
*Yunfei Li (ByteDance Seed; author list alphabetical in the paper), 2025 | arXiv preprint (ByteDance Seed) (venue NOT verified; source https://arxiv.org/abs/2512.01801) | relevance 2*

- **Links:** arXiv:2512.01801 (https://arxiv.org/abs/2512.01801); project: https://seed.bytedance.com/gr_rl; code: none confirmed
- **Method and inputs:** Turns a 5B-parameter generalist VLA (Qwen2.5-VL-3B + flow-matching action transformer) into a specialist in three steps: (1) an offline distributional critic (TD3+BC, sparse reward) used as a task-progress score to filter out demonstration segments where progress drops; (2) mirror-symmetry augmentation; (3) online RL that steers the frozen flow policy through a learned latent-noise predictor. Inputs: three RGB views, proprioception, language. No force.
- **Precise / contact-rich / long-horizon results:** Real bimanual shoe lacing (threading a lace through eyelets, 'millimetre-level' precision) on ByteMini-v2 (two 7-DoF arms): BC on all data 45.7 %, filtered BC 61.6 %, + symmetry augmentation 72.7 %, + online RL 83.3 % (moving average > 90 %).
- **Failure modes:** Authors: behaviour drift during online RL (sparse noisy reward), early dip from offline-to-online shift, threading into eyelets remains the main failure stage; improved behaviour is not yet distilled back into the base VLA.
- **How precision is added:** Learned progress / value for filtering sub-optimal human data, then online RL in the policy's noise space. Real robot.
- **Latency and availability:** Not stated. No code / weights stated.
- **Summary:** Shows that human demonstrations of a precise long-horizon task are noisy enough to cap a VLA at 46 %, and that filtering them with a learned progress critic plus online RL raises shoe-lacing success to 83 %. The learned progress estimator is used to judge demonstration quality, which is the 'data quality' angle the team is interested in.

### [42] Human-in-the-loop Online Rejection Sampling for Robotic Manipulation (Hi-ORS)
*Guanxing Lu, 2025 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2510.26406) | relevance 2*

- **Links:** arXiv:2510.26406 (https://arxiv.org/abs/2510.26406); project: https://hiors-project.github.io/; code: none confirmed
- **Method and inputs:** Online post-training of pi0 without a value function: roll-outs (with teleoperated human corrections) are kept only if the outcome is successful (rejection sampling), and the VLA is trained on the accepted data with a reward-weighted flow-matching loss. Inputs: top + wrist cameras, proprioception, language.
- **Precise / contact-rich / long-horizon results:** Three real tasks (raise hand, pack detergent from a conveyor, insert a thin moisturiser into its base): Insert-Moisturizer 80 % after 1.5 h; average +23.3 % over behaviour cloning; compared with HIL-SERL and Q-chunking (curves in figures). Without human corrections 0 %.
- **Failure modes:** HIL-SERL showed oscillating regressions when applied to the VLA; Hi-ORS performance dipped when new recovery demonstrations were added; long-horizon / multi-task use is future work.
- **How precision is added:** Human corrections + outcome-filtered supervised fine-tuning (no critic). Real robot.
- **Latency and availability:** ~160 ms inference, 400 ms communication; ~20 s per episode. Project page; code not stated.
- **Summary:** A critic-free alternative to RL fine-tuning of pi0: keep only successful (human-corrected) roll-outs and retrain. It reaches 80 % on a thin-part insertion in 1.5 h and reports that value-based HIL-SERL is unstable on a large VLA. Without human corrections it gets 0 %.

### [43] Residual Off-Policy RL for Finetuning Behavior Cloning Policies (ResFiT)
*Lars Ankile, 2025 | arXiv preprint (poster at an ICLR 2026 workshop) (venue verified; source https://iclr.cc/virtual/2026/10012529) | relevance 2*

- **Links:** arXiv:2509.19301 (https://arxiv.org/abs/2509.19301); project: https://residual-offpolicy-rl.github.io; code: none confirmed
- **Method and inputs:** Per-step residual on a frozen action-chunking BC policy (ACT on the real robot), trained with sample-efficient off-policy RL (DDPG / TD3 style with ensembled critics, layer norm, n-step returns, update-to-data ratio > 1) from sparse binary reward. Inputs: head-camera images + proprioception.
- **Precise / contact-rich / long-horizon results:** Real 29-DoF bimanual humanoid with five-fingered hands: woolly-ball pick-and-place 14 -> 64 % after 134 roll-outs (~15 min), package handover 23 -> 64 % after 343 episodes (~76 min). Simulation: ~200x fewer samples than on-policy PPO residual (200k vs 40M steps on BoxCleanup). No insertion task.
- **Failure modes:** Authors: behaviour stays near the base policy and cannot discover different strategies; humans still do resets, reward labels and success detection.
- **How precision is added:** Off-policy residual RL directly on the real robot. Real + simulation.
- **Latency and availability:** 20 Hz in simulation. Project page; code not stated.
- **Summary:** Makes residual RL on a chunked BC policy sample-efficient enough for the real world (15-76 minutes) on a high-DoF humanoid. Complements ResiP (on-policy, simulation) by the same first author. Final success is 64 %, and tasks are not precision assembly.

### [44] Policy Decorator: Model-Agnostic Online Refinement for Large Policy Model
*Xiu Yuan, 2024 | ICLR 2025 (venue verified; source https://policydecorator.github.io) | relevance 2*

- **Links:** arXiv:2412.13630 (https://arxiv.org/abs/2412.13630); project: https://policydecorator.github.io; code: https://github.com/tongzhoumu/policy_decorator
- **Method and inputs:** A small residual policy (SAC) on a frozen black-box base policy (Behavior Transformer, Diffusion Policy) with two stabilisers: a bounded residual (tanh scaled by alpha) and a progressive exploration schedule (probability of applying the residual rises from 0 to 1). The residual sees observations only.
- **Precise / contact-rich / long-horizon results:** Simulation only: ManiSkill (StackCube, PegInsertionSide with ~3 mm clearance, TurnFaucet, PushChair) and Adroit; both base policies are raised to near-perfect success on all tasks with state observations (per-task values in figures); fine-tuning baselines (RLPD, Cal-QL, ROT) generally fail.
- **Failure modes:** Authors: residual training still needs substantial online interaction, especially with slow diffusion base policies; suggest correcting only the few critical states as future work.
- **How precision is added:** Bounded residual RL with scheduled exploration. Simulation.
- **Latency and availability:** Code released (github.com/tongzhoumu/policy_decorator).
- **Summary:** Establishes the two design rules most later residual-on-large-policy papers reuse: bound the residual and phase it in gradually. On 3 mm peg insertion in simulation it lifts frozen imitation policies to near-perfect. No real robot.

### [45] Robot Learning on the Job: Human-in-the-Loop Autonomy and Learning During Deployment (Sirius)
*Huihan Liu, 2022 | RSS 2023 (Best Paper Finalist) (venue verified; source https://ut-austin-rpl.github.io/sirius/) | relevance 2*

- **Links:** arXiv:2211.08416 (https://arxiv.org/abs/2211.08416); project: https://ut-austin-rpl.github.io/sirius/; code: https://github.com/UT-Austin-RPL/sirius
- **Method and inputs:** Deployment loop in which the robot acts autonomously, a human monitors and takes over by teleoperation when needed, and the policy is retrained each round with behaviour cloning weighted by the intervention signal (pre-intervention samples down-weighted, interventions up-weighted) plus a memory-management rule for the growing data set.
- **Precise / contact-rich / long-horizon results:** Four contact-rich tasks incl. real gear insertion and coffee-pod packing over three deployment rounds: +8 % (simulation) and +27 % (real) success over prior human-in-the-loop methods, 3x faster convergence, 15 % of the memory; human workload decreases every round (per-task values in figures).
- **Failure modes:** Not stated on the page read. (Later work in this list, e.g. RaC and LIFT, points out that takeover timing and what the human does during the intervention strongly affect the result.)
- **How precision is added:** Human interventions + weighted BC; no RL / force. Real robot + simulation.
- **Latency and availability:** Code released (github.com/UT-Austin-RPL/sirius).
- **Summary:** The reference formulation of the human-policy alternation loop: deploy, intervene, re-weight, retrain. It improved real success by 27 points over earlier intervention methods on gear insertion and pod packing. Its weighting idea is the baseline that RECAP, RaC and LIFT refine.


## D. Hierarchy: VLM planners and stage / progress / failure recognisers

### [26] Grana: Compositional Reward Modeling for Long-Horizon Robot Manipulation
*Zi-ang Cao, 2026 | arXiv preprint (NVIDIA GEAR) (venue NOT verified; source https://arxiv.org/abs/2611.24926) | relevance 3*

- **Links:** arXiv:2611.24926 (https://arxiv.org/abs/2611.24926); project: https://research.nvidia.com/labs/gear/grana/; code: none confirmed
- **Method and inputs:** One VLM (Qwen3.5-4B, LoRA rank 32) does both sub-task selection and local progress prediction; whole-task progress = (k + p) / K, so progress resets on regression while completed sub-tasks keep their credit. Trained from sub-task boundaries, 'action-quality' intervals marking sub-optimal execution, and a binary outcome per sub-task. Inputs: 8 time steps x 4 camera views, task instruction, ordered sub-task list. Used as reward for offline RL, as weights for progress-weighted BC, and to guide test-time MPC.
- **Precise / contact-rich / long-horizon results:** Long-horizon toy / kit assembly (circuit, firetruck, airplane, cars; up to 18 sub-tasks), star insertion, tube transfer, tractor assembly. Zero-shot progress RMSE 0.180 vs 0.227 (RoboMeter) on 50 held-out tasks; lowest RMSE vs SARM / RoboMeter after adaptation with 15 trajectories per task. Policy: star insertion 65.0 vs 50.0 %, tube transfer 66.7 vs 41.7 % (offline RL); progress-weighted BC 75 vs 50 % (airplane); tractor assembly with Grana-guided MPC 9/10 vs 2/10 without.
- **Failure modes:** Authors: a wrong sub-task selection distorts the whole-task estimate (zero-shot sub-task selection accuracy 69.5 % on car assembly; base Qwen 25.4 %); composition assumes earlier sub-tasks stay completed; sub-task-only annotation misses failures inside an unfinished sub-task; ~15 labelled trajectories per new long-horizon task still needed.
- **How precision is added:** Not a control method: learned sub-task + progress model used as reward, data weight and MPC selector.
- **Latency and availability:** 156 ms per query on H100, 334 ms on RTX 5090, 451 ms on RTX 4090 (two sequential VLM calls), i.e. ~2-6 Hz. Project page; code not stated.
- **Summary:** A 4B VLM fine-tuned to say which sub-task is active and how far along it is, evaluated on multi-part assembly with up to 18 sub-tasks. It runs at 2-6 Hz and already steers a controller at test time (9/10 vs 2/10 on tractor assembly). The closest published counterpart of a VLM stage recogniser used in closed loop; sub-task selection is 69.5 % zero-shot.

### [27] Manual2Skill: Learning to Read Manuals and Acquire Robotic Skills for Furniture Assembly Using Vision-Language Models
*Chenrui Tie, 2025 | RSS 2025 (venue verified; source https://roboticsproceedings.org/rss21/p150.html) | relevance 3*

- **Links:** arXiv:2502.10090 (https://arxiv.org/abs/2502.10090); project: https://owensun2004.github.io/Furniture-Assembly-Web/; code: none confirmed
- **Method and inputs:** GPT-4o reads IKEA manual pages plus a photo of the parts and outputs a hierarchical assembly graph; a learned model (image + point-cloud encoders, graph transformer) predicts the 6D pose of each part at every step; RRT-Connect plans the motions, with FoundationPose + SAM for part poses and heuristic grasps. Two UFactory xArm6 arms, one RealSense D435.
- **Precise / contact-rich / long-horizon results:** Assembly-graph success on 102 IKEA-Manuals items: 32.4 % overall (78.6 % for 2-4 parts, 8.3 % for 7-8 parts, 0 % for 9+). Simulation, 50 items with < 7 parts: 58 % (baseline 30 %). Real, 10 trials each: FLISAT 60.0 %, VARIERA 80.0 %, SUNDVIK 68.0 %, KNAGGLIG 85.0 %. Insertion is performed manually by human experts.
- **Failure modes:** Authors: fastening (screwing) and force-dependent insertion are not automated and need force / tactile sensing; graph accuracy collapses beyond ~6 parts; real failures mainly from motion planning in clutter and poor grasps; fine manual details (connector locations) are not read.
- **How precision is added:** None; VLM planning + pose estimation + motion planning, with humans doing the insertion. Real robot + simulation.
- **Latency and availability:** Not stated. Project page; code not stated.
- **Summary:** A VLM turns IKEA manuals into an assembly plan and part poses that two low-cost 6-DoF arms execute, reaching 60-85 % on four real items. The contact part of every step (insertion, screwing) is left to a human. It marks the boundary between what VLM planning solves and what remains for a contact-level method.

### [51] Don't Drop the BATON: Long-Horizon Robot Manipulation via Agentic Subtask Exploration and Transition-aware Memory
*Bingxin Xu, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2608.16889) | relevance 2*

- **Links:** arXiv:2608.16889 (https://arxiv.org/abs/2608.16889); code: none confirmed
- **Method and inputs:** A frozen VLA (a pi-family checkpoint with RL post-training) is called as a contact-rich primitive by an LLM coding agent (GPT-5.6) that plans and keeps memory per sub-task. Three transition mechanisms: a verifier that checks a language-stated readiness condition on the wrist image before each VLA call, a hand-off step that restores the next sub-task's entry state with analytic primitives, and a look-ahead scheduler. No training; improves by test-time exploration (20 episodes per task). Vision + language only.
- **Precise / contact-rich / long-horizon results:** RoboMemArena simulation (26 household tasks, 33-99 stages): task success 63.5 %, cumulative success 82.9 % vs strongest prior 38.5 % / 55.2 % and Harness VLA 23.1 % / 37.9 %. Real PiPER-X 6-DoF arm, two pick-and-place tasks, 20 trials: 47.5 % vs 27.5 % (Harness VLA). No assembly task.
- **Failure modes:** Most full episodes still fail in simulation (63.5 %); real evaluation is small; reported headline gains do not match the table differences; baseline pi0.5 follows a fixed trajectory regardless of prior state.
- **How precision is added:** None at the control level; sub-task verification and state restoration between VLA calls.
- **Latency and availability:** Latency / cost of the agent not stated. No code link.
- **Summary:** An agentic wrapper that treats each sub-task as the unit of exploration and verifies entry conditions between calls to a frozen VLA. It shows that explicit transition checking raises long-horizon success from 23-38 % to 64 % in simulation, and it was run on a PiPER-X arm. It adds nothing inside the contact phase.

### [52] Hi Robot: Open-Ended Instruction Following with Hierarchical Vision-Language-Action Models
*Lucy Xiaoyang Shi, 2025 | ICML 2025 (venue verified; source https://arxiv.org/abs/2502.19417) | relevance 2*

- **Links:** arXiv:2502.19417 (https://arxiv.org/abs/2502.19417); project: https://www.pi.website/research/hirobot; code: none confirmed
- **Method and inputs:** Two-level system, both PaliGemma-3B based: a high-level VLM reads camera images + the open-ended user prompt / interjections and outputs a short low-level language command (re-run every ~1 s or on new user input); a low-level pi0 VLA executes it. Synthetic user prompts and interjections are generated by a large VLM for training the high level. Inputs: base + wrist cameras, speech / text, joint state.
- **Precise / contact-rich / long-horizon results:** Table bussing, sandwich making, grocery shopping; 20 trials per task; > 40 % higher instruction accuracy than a GPT-4o high-level policy (per-task values in figures). No precise / mm-level task. FurnitureVLA reports a Hi Robot-style baseline at 0.06 on simulated furniture assembly.
- **Failure modes:** Authors: no memory (fails on long-context instructions); the low level sometimes ignores the command; errors accumulate and recovery from out-of-distribution states is weak; the two levels are trained separately and do not know each other's capabilities.
- **How precision is added:** None; hierarchy addresses semantics and user feedback only. Real robot.
- **Latency and availability:** High level 47 ms prefill + 13 ms decode on RTX 4090; low level 73 ms; 50 Hz with chunking. No code / weights stated.
- **Summary:** A VLM high-level policy that turns open-ended speech and corrections into atomic language commands for pi0. It improves instruction following on multi-stage household tasks. It does not judge sub-task completion from contact outcome and was reported to score 0.06 as a baseline on furniture assembly.

### [53] SARM: Stage-Aware Reward Modeling for Long Horizon Robot Manipulation
*Qianzhong Chen, 2025 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2509.25358) | relevance 2*

- **Links:** arXiv:2509.25358 (https://arxiv.org/abs/2509.25358); project: https://qianzhong-chen.github.io/sarm.github.io/; code: none confirmed
- **Method and inputs:** A video reward model with two heads on a shared backbone (frozen CLIP ViT-B/32 frame + text features, 8-layer transformer over 9 frames spanning ~8 s, plus joint states): a stage estimator classifies the current sub-task and a progress estimator predicts progress within that stage. Stage labels come from natural-language sub-task annotations (start / end frames); 'rewind' augmentation makes it robust to failures. Used for Reward-Aligned BC (weighting demonstration segments by predicted progress gain).
- **Precise / contact-rich / long-horizon results:** T-shirt folding with ~200 h of demonstrations: RA-BC with SARM 83 % (from flattened) and 67 % (from crumpled) vs BC on all data 8 % and 0 %, RA-BC with ReWiND rewards 50 % and 25 % (12 trials each). SARM beats ReWiND, GVL, LIV and others on progress-estimation metrics on demonstrations and on robot roll-outs. No rigid assembly task.
- **Failure modes:** A weak reward model degrades RA-BC; without rewind augmentation the model is over-optimistic on failed roll-outs; needs sub-task boundary annotation of full sequences. Inference speed not stated.
- **How precision is added:** Not a precision method: stage + progress model used to weight long-horizon demonstration data.
- **Latency and availability:** Inference speed not stated. Project page; code repository not stated in the paper text read.
- **Summary:** A small stage-plus-progress video model trained from sub-task annotations, used to weight demonstration data so that BC on 200 h of noisy folding data goes from 8 % to 83 %. Architecturally close to a fine-tuned stage recogniser. It is used offline for data weighting, not for closed-loop switching.

### [54] Code-as-Monitor: Constraint-aware Visual Programming for Reactive and Proactive Robotic Failure Detection
*Enshen Zhou, 2024 | CVPR 2025 (venue verified; source https://arxiv.org/abs/2412.04455) | relevance 2*

- **Links:** arXiv:2412.04455 (https://arxiv.org/abs/2412.04455); project: https://zhoues.github.io/Code-as-Monitor/; code: none confirmed
- **Method and inputs:** Failure detection posed as spatio-temporal constraint satisfaction: GPT-4o generates the next sub-goal, textual constraints and monitor code; task-relevant entities are abstracted into 'constraint elements' (points, lines, surfaces) by a segmentation model (ConSeg) and tracked in 3D (CoTracker); the code is evaluated continuously on the tracked elements, covering reactive (after failure) and proactive (before failure) detection. Monitors CLIPort, ReKep, an autoregressive policy and DexGraspNet 2.0. Inputs: two RGB-D views.
- **Precise / contact-rich / long-horizon results:** Under severe disturbances: +28.7 % success and -31.8 % execution time vs baselines across three simulators and a real robot. Stack-in-order 88.3 % vs 76.7 % (DoReMi); real pick-and-place 90-97 % vs 60-87 %; cluttered reasoning tasks 60 % / 90 % vs 10 % / 0 %.
- **Failure modes:** Authors: cannot detect failures without visible displacement, e.g. force-related failures (a gripper failing to open a drawer); VLM code hallucination; occlusion; weaker on unseen objects.
- **How precision is added:** Not a precision method: geometric-constraint monitors for failure detection and re-planning.
- **Latency and availability:** VLM called once per sub-goal, monitor code runs continuously on tracked elements (rate not stated). Project page; code not stated.
- **Summary:** Uses VLM-written geometric constraints not to generate motion but to monitor it, detecting and anticipating failures in real time. The authors state it misses failures with no visible displacement, i.e. the force-related ones that dominate in assembly. Relevant to using a part-axis estimate as a monitor.

### [55] Vision Language Models are In-Context Value Learners (GVL)
*Yecheng Jason Ma, 2024 | ICLR 2025 (venue verified; source https://generative-value-learning.github.io/) | relevance 2*

- **Links:** arXiv:2411.04549 (https://arxiv.org/abs/2411.04549); project: https://generative-value-learning.github.io/; code: none confirmed
- **Method and inputs:** A frozen VLM (Gemini-1.5-Pro) is given ~30 shuffled frames of a trajectory plus the task text and outputs a task-completion percentage for each frame; shuffling prevents trivially monotone answers; few-shot in-context examples (also human videos) improve it. No training.
- **Precise / contact-rich / long-horizon results:** Value-order correlation (VOC) on 50 OXE datasets (e.g. RT-1 0.74, Bridge 0.51, DROID -0.01) and 250 bimanual ALOHA tasks (median VOC 0.12 zero-shot, 0.37 one-shot). Success detection on 6 simulated ALOHA tasks: accuracy 0.71 zero-shot / 0.75 one-shot. Advantage-weighted regression with GVL values on real ALOHA improves a diffusion policy on most tasks but not on open-drawer (4/10 vs 6/10) and remove-gears (4.67/10 vs 7/10), where VOC is low (0.09, 0.19).
- **Failure modes:** Low VOC on tasks where the camera cannot resolve fine progress (remove-gears, open-drawer); weaker on long-horizon bimanual data; not suitable for periodic tasks; evaluated only offline (no closed-loop use, no latency reported).
- **How precision is added:** Not a control method; offline progress / value labels for filtering and weighting data.
- **Latency and availability:** Uses a cloud VLM over 30 frames per query; latency not reported; no code released (demo only).
- **Summary:** Shows that a general VLM can estimate task progress zero-shot well enough to rank dataset quality and detect success. Its accuracy drops exactly on fine contact stages (gear removal), and it is not run in closed loop. Motivates fine-tuned small stage / progress models such as the team's SmolVLM2 recogniser.

### [56] RT-H: Action Hierarchies Using Language
*Suneel Belkhale, 2024 | RSS 2024 (venue verified; source https://www.roboticsproceedings.org/rss20/index.html) | relevance 2*

- **Links:** arXiv:2403.01823 (https://arxiv.org/abs/2403.01823); project: https://rt-hierarchy.github.io; code: none confirmed
- **Method and inputs:** One VLM (PaLI-X 55B, RT-2 style) is queried twice: first for a fine-grained 'language motion' (e.g. 'move arm forward'), then for the action conditioned on it. Language motions are labelled automatically from proprioception (> 2,500 distinct). A human can correct the robot by typing / speaking a new language motion during execution, and the corrections are used to retrain only the language-motion query. Inputs: camera image + task text.
- **Precise / contact-rich / long-horizon results:** Eight kitchen tasks described as needing complex motion and high precision, 10 trials each: RT-H ~15 points above RT-2. With 30 language-correction episodes per task: 40 -> 63 % mean; the same number of teleoperated corrections for RT-2 (IWR) dropped success 25 -> 13 %.
- **Failure modes:** Authors: systematic language-motion errors cause oscillation (e.g. repeating 'close gripper'); correction quality is capped by the action model; absolute success still leaves room after corrections.
- **How precision is added:** Human corrections in language-motion space (no force / RL). Real robot.
- **Latency and availability:** Not stated; no code released.
- **Summary:** Introduces an intermediate 'language motion' layer so that humans can correct a VLA in words instead of by teleoperation. Language corrections improve the policy (40 -> 63 %) where teleoperated corrections hurt. A precedent for a correction interface that is easier to learn from than raw teleoperation.


## E. VLM-derived geometric constraints, keypoints and object-centric frames

### [28] OmniManip: Towards General Robotic Manipulation via Object-Centric Interaction Primitives as Spatial Constraints
*Mingjie Pan, 2025 | CVPR 2025 (Highlight) (venue verified; source https://omnimanip.github.io) | relevance 3*

- **Links:** arXiv:2501.03841 (https://arxiv.org/abs/2501.03841); project: https://omnimanip.github.io; code: none confirmed
- **Method and inputs:** Interaction primitives (a point + a direction) defined in each object's canonical frame, obtained from single-view 3D mesh generation and 6D pose estimation; GPT-4o selects primitives and writes spatial constraints. Dual closed loop: planning (render the candidate interaction, let the VLM check it, resample if wrong) and execution (6D pose tracking + constrained optimisation of the end-effector target). Inputs: RGB-D + language.
- **Precise / contact-rich / long-horizon results:** Real Franka, 12 tasks, 10 trials each. Six rigid tasks: VoxPoser 15.0 %, CoPa 30.0 %, ReKep 45.0 %, OmniManip 68.3 % (open-loop 51.7 %). Six articulated tasks: 61.7 %. Insert pen in holder 7/10 (ReKep 3/10, CoPa 4/10); pour tea 7/10. Behaviour cloning on 150 OmniManip-generated trajectories per task: 86-95 %.
- **Failure modes:** Authors: cannot handle deformable objects (pose representation); depends on the quality of generated meshes; multiple VLM calls are costly. Precision is not quantified and no tolerance is stated for any task.
- **How precision is added:** Closed-loop pose tracking + VLM self-check of the planned interaction; no force / contact model. Real robot.
- **Latency and availability:** Latency not stated. No code link on the project page.
- **Summary:** Object-centric axis / point constraints with closed-loop pose tracking, the strongest zero-shot constraint result verified here (68 % rigid, 7/10 on a loose insertion). It also shows that the generated trajectories can train a BC policy to ~90 %. There is no contact phase and no stated tolerance for any task.

### [29] ReKep: Spatio-Temporal Reasoning of Relational Keypoint Constraints for Robotic Manipulation
*Wenlong Huang, 2024 | CoRL 2024 (PMLR v270) (venue verified; source https://proceedings.mlr.press/v270/huang25g.html) | relevance 3*

- **Links:** arXiv:2409.01652 (https://arxiv.org/abs/2409.01652); project: https://rekep-robot.github.io/; code: https://github.com/huangwl18/ReKep
- **Method and inputs:** Keypoint candidates from DINOv2 features clustered inside SAM masks; GPT-4o writes, per task stage, sub-goal and path constraints as Python functions over the 3D keypoints; a hierarchical optimiser (SciPy; sub-goal then path) produces SE(3) end-effector actions; keypoints are tracked with a 3D point tracker; rigid attachment between gripper and grasped keypoints is assumed. Inputs: calibrated RGB-D cameras (2-3) + language.
- **Precise / contact-rich / long-horizon results:** Seven real tasks (pour tea, recycle can, stow book, tape box, bimanual garment folding, pack shoes, collaborative folding), 10 trials each: VoxPoser 10.0 %, ReKep with automatically generated constraints 44.3 %, with human-annotated constraints 68.6 %; under disturbances 26.7 % / 46.7 %. No mm-level task; precision not quantified. OmniManip re-measures ReKep at 45.0 % on six rigid tasks and 3/10 on pen-in-holder insertion.
- **Failure modes:** Authors' error breakdown: the point tracker (occlusion) causes the largest share, then keypoint proposal and the VLM (missed or wrongly referenced keypoints); optimisation and low-level control are minor. Fixed stage sequence per task; rigid-body assumption; re-planning stages would need frequent VLM calls.
- **How precision is added:** None beyond geometric constraint optimisation in free space (no contact model, no force). Real robot.
- **Latency and availability:** Optimisation ~10 Hz after a ~1 s first solve; tracking at 20 Hz; VLM called once per task. Code released.
- **Summary:** The standard VLM-derived constraint method: a VLM writes keypoint cost functions that an optimiser tracks at 10 Hz. Success is 44 % with automatic constraints and limited by perception (tracking, keypoint choice), not by optimisation. Constraints describe free-space geometry only, the same limitation the team's axis-alignment fusion ran into.

### [62] CoPa: General Robotic Manipulation through Spatial Constraints of Parts with Foundation Models
*Haoxu Huang, 2024 | IROS 2024 (not confirmed) (venue NOT verified; source https://arxiv.org/abs/2403.08248) | relevance 2*

- **Links:** arXiv:2403.08248 (https://arxiv.org/abs/2403.08248); project: https://copa-2024.github.io/; code: https://github.com/HaoxuHuang/copa
- **Method and inputs:** Two modules using GPT-4V with Set-of-Mark prompts and coarse-to-fine part grounding: task-oriented grasping (GraspNet candidates filtered by the grounded part) and task-aware motion planning, where task-relevant parts are modelled as vectors or surfaces and GPT-4V states spatial constraints between them (e.g. parallel, collinear); a non-linear solver finds the post-grasp SE(3) pose. Inputs: RGB-D + language.
- **Precise / contact-rich / long-horizon results:** Ten real tasks, 10 trials each (Franka): CoPa 63 % vs VoxPoser 18 %; hammer nail 30 %, pour water 30 %, insert flower into vase 70 %, press button 80 %. Without the constraint module 37 %. OmniManip re-measures CoPa at 30.0 % (rigid) and 4/10 on pen-in-holder.
- **Failure modes:** Authors: geometry limited to simple primitives (vectors, surfaces); VLMs lack 3D grounding and output discrete text where continuous values are needed; open-loop execution of the solved pose.
- **How precision is added:** None beyond part-level geometric constraints (vector / surface alignment). Real robot.
- **Latency and availability:** Latency not stated. Code released.
- **Summary:** Part-level vector / surface alignment constraints stated by GPT-4V and solved for a target pose, i.e. the same kind of axis constraint the team's part-axis estimator provides. It reaches 63 % on everyday tasks and 30 % on those needing accurate alignment (hammering, pouring). Execution is open-loop with no contact handling.

### [66] MOKA: Open-World Robotic Manipulation through Mark-Based Visual Prompting
*Fangchen Liu, 2024 | RSS 2024 (venue verified; source https://moka-manipulation.github.io) | relevance 1*

- **Links:** arXiv:2403.03174 (https://arxiv.org/abs/2403.03174); project: https://moka-manipulation.github.io; code: https://github.com/moka-manipulation/moka
- **Method and inputs:** GPT-4V is shown the image with marked candidate keypoints (from GroundedSAM contours) and a grid, and selects a point-based affordance: grasp, function and target points plus pre / post-contact waypoints; a high-level step decomposes the task. Points are lifted to 3D with depth; grasps from an analytical sampler. Inputs: top-down RGB-D + language.
- **Precise / contact-rich / long-horizon results:** Four two-stage tabletop tasks, 10 trials: zero-shot 0.5-1.0 per sub-task; with two in-context examples 0.9-1.0; distilled into Octo with 50 trajectories 0.7-1.0. Comparable to or better than VoxPoser / Code-as-Policies.
- **Failure modes:** Authors: VLMs lack understanding of 3D space and contact physics, limiting fine SE(3) motion; high VLM latency forces open-loop execution; near-misses on buttons, slipping cables.
- **How precision is added:** None. Real robot.
- **Latency and availability:** Open-loop; latency not quantified. Code released.
- **Summary:** Keypoint / waypoint selection by visual prompting of a VLM, executed open-loop. The authors themselves state that VLMs lack contact physics and fine SE(3) understanding. Background for the constraint line.

### [67] VoxPoser: Composable 3D Value Maps for Robotic Manipulation with Language Models
*Wenlong Huang, 2023 | CoRL 2023 (Oral) (venue verified; source https://voxposer.github.io) | relevance 1*

- **Links:** arXiv:2307.05973 (https://arxiv.org/abs/2307.05973); project: https://voxposer.github.io; code: https://github.com/huangwl18/VoxPoser
- **Method and inputs:** An LLM writes code that calls vision-language models to build 3D affordance and constraint 'value maps' in the observation space; a model-based planner (closed-loop MPC re-planning) synthesises 6-DoF end-effector trajectories zero-shot. Inputs: RGB-D + free-form language. No training.
- **Precise / contact-rich / long-horizon results:** The project page gives no numbers. As a baseline in later papers of this list: 10.0 % on ReKep's seven tasks, 18 % on CoPa's ten tasks, 15.0 % / 16.7 % on OmniManip's rigid / articulated tasks, 0/10 on pen-in-holder insertion.
- **Failure modes:** As measured by successors: coarse voxel-level targets without orientation / part-level constraints give low success on tasks needing 6-DoF alignment.
- **How precision is added:** None. Simulation + real robot.
- **Latency and availability:** Code released (github.com/huangwl18/VoxPoser).
- **Summary:** The first widely used LLM + VLM value-map planner for zero-shot manipulation. Later constraint papers consistently measure it at 10-18 % on tasks that need alignment. Background for the constraint line.


## F. VLA / VLM inside teleoperation and shared autonomy; human-policy data loops

### [1] Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (Residual Copilot)
*Shuo Sha, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2603.17016) | relevance 3*

- **Links:** arXiv:2603.17016 (https://arxiv.org/abs/2603.17016); project: https://residual-copilot.github.io/; code: none confirmed
- **Method and inputs:** A residual copilot (PPO, LSTM policy) adds a scaled correction to the human's teleoperation command. It is trained in Isaac Lab (Factory tasks) against a kNN human surrogate fitted from < 5 min of real teleoperation. Copilot input is a 35-D state vector (fingertip pose, gripper, poses relative to held / fixed objects from FoundationPose, velocities, base action, previous residual); no images, no force input. Pilot interface: GELLO; xArm 7 in F/T admittance mode.
- **Precise / contact-rich / long-horizon results:** Nut threading, gear meshing, peg insertion on NIST board #1 parts (radial clearance < 1 mm). Simulation task progression with the kNN pilot: no copilot 0.87 / 0.85 / 0.16 (gear / peg / nut) vs residual copilot 1.00 / 0.99 / 0.81. Real user study with 16 participants (> 20 h): improves novice success and expert efficiency; nut-threading success up to +30 % (values in figures). Downstream diffusion policy on gear meshing: copilot-collected data 9-11 / 20 insertions vs direct-teleoperation data 0-1 / 20.
- **Failure modes:** Authors: operator co-adaptation to the copilot is not modelled; residual BC and guided-diffusion copilots are sensitive to the pilot model. The copilot needs object poses (state-based) and a per-task simulation with calibrated dynamics.
- **How precision is added:** Sim-trained RL residual on top of the human command + admittance control; sim-to-real with domain randomisation. Real robot.
- **Latency and availability:** 15 Hz joint-position streaming and pose estimation. Project page; code repository not stated in the paper text read.
- **Summary:** The benchmark on which the team's geometric fusion lost. An RL residual trained against a kNN model of the operator assists sub-mm insertion and nut threading, and the assisted data trains a markedly better diffusion policy (0-1/20 -> 9-11/20). It is state-based and task-specific: no VLM / VLA, no language, no stage recognition.

### [8] Assistron: Bayesian Shared Autonomy with Off-the-shelf Vision-Language-Action Models
*Pinhao Song, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2606.23147) | relevance 3*

- **Links:** arXiv:2606.23147 (https://arxiv.org/abs/2606.23147); code: https://github.com/mousecpn/Assistron
- **Method and inputs:** Shared autonomy on a frozen pi0.5 (no fine-tuning). Voice (Whisper) gives the prompt; the VLA does macro reaching; a ResNet-18 on the wrist camera plus the VLA's predicted gripper change detect contact-rich phases and hand control to the human. During intervention the joystick command is injected as guidance inside the flow-matching sampler (posterior inference with an identity-Jacobian approximation); real-time action chunking. Inputs: wrist + external cameras, robot state, voice, joystick.
- **Precise / contact-rich / long-horizon results:** Real-robot scene-recovery task with 5 subtasks (open drawer, grape into drawer, avocado into box, marker into cup, toothpaste into cup), 17 novice users. Partial success: VLA-only 13.7 %, Assistron 91.3 %, direct joystick 96.3 %; completion time 324.5 s vs 305.9 s (joystick); the user was active 56.5 % of the time. No mm-level or threaded tasks.
- **Failure modes:** Capped by the frozen VLA: wrong grounding cannot be fixed by local shared control; assumes user corrections stay inside the VLA's action distribution. Slightly slower than direct joystick and rated lower on trust. The contact-rich phases are given to the human, i.e. the model does not assist where precision is needed.
- **How precision is added:** None by the model; contact phases are delegated to the human. Real robot.
- **Latency and availability:** pi0.5 with Triton ~60 ms (JAX ~150 ms) on RTX A6000; shared-control update ~15 Hz with real-time chunking. Code: github.com/mousecpn/Assistron.
- **Summary:** Blends joystick commands with a frozen pi0.5 by guiding its flow-matching sampler, and switches to the human whenever a learned detector flags a contact-rich phase. In a 17-person study it reaches 91 % partial success versus 14 % for the VLA alone but is not faster than direct teleoperation. It is evidence that, in current VLA shared autonomy, the human (not the model) handles the contact phases.

### [9] TASC: Task-Aware Shared Control for Relational Telemanipulation
*Ze Fu, 2025 | IROS 2026 (venue verified; source https://arxiv.org/abs/2509.10416) | relevance 3*

- **Links:** arXiv:2509.10416 (https://arxiv.org/abs/2509.10416); code: https://github.com/fitz0401/tasc
- **Method and inputs:** Shared control for two-object ('relational') tasks. Qwen-VL names task-relevant objects and candidate (object A, action, object B) triplets for an open-vocabulary interaction graph (GroundedSAM + RGB-D); a VLM also predicts axis-alignment constraints from axis-overlaid images. Bayesian intent inference (MaxEnt IOC) over the graph; assistance acts only on rotation (AnyGrasp pose with least rotation while grasping, then axis alignment), blended with the user's translation. Inputs: one top-down RGB-D camera, keyboard / joystick.
- **Precise / contact-rich / long-horizon results:** Robosuite, 10 novices: marker-mug 99.9 s -> 54.7 s, hammer-peg 112.9 s -> 72.1 s, inputs roughly halved; banana-plate slower (54.7 -> 66.4 s). Real Franka Research 3, 10 novices: insert-tube success 0.6 -> 0.9 (65.5 s vs 78.3 s), open-drawer 0.8 -> 1.0, scale-fruits 0.9 = 0.9. No numeric precision reported.
- **Failure modes:** Authors: VLM reasoning adds latency and occasional instability; rigid objects and axis-based alignment only; gives target-pose assistance, not interaction trajectories; occlusion gives incomplete point clouds. No contact handling.
- **How precision is added:** VLM-predicted axis-alignment constraints on orientation; no force / RL. Simulation + real robot.
- **Latency and availability:** Latency / rate not stated. Code: github.com/fitz0401/tasc.
- **Summary:** The closest published system to the team's geometric fusion: a VLM proposes object relations and axis-alignment constraints and the controller assists the rotational DoF during teleoperation. It improves time and input effort on alignment tasks but gives no assistance once parts are in contact. Accepted at IROS 2026.

### [10] SAPS: Shared Autonomy for Policy Steering by Blending Teleoperation with a Pretrained VLA
*Crystal Zhou, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2606.15568) | relevance 3*

- **Links:** arXiv:2606.15568 (https://arxiv.org/abs/2606.15568); project: https://shared-autonomy-policy.github.io; code: none confirmed
- **Method and inputs:** Action-level blending of gamepad teleoperation with a pretrained pi0.5 (fine-tuned on LIBERO / CALVIN / DROID), no retraining. Three arbitration rules: takeover (human overrides), fixed 50/50 blending, and cosine (blend weight from the cosine similarity of human and policy actions). Inputs: third-person + wrist RGB, proprioception, language, gamepad.
- **Precise / contact-rich / long-horizon results:** 14-person study (13 on hardware, Franka): hardware success full autonomy 8.3 %, teleoperation 34.5 %, takeover 77.4 %, blending 64.3 %, cosine 67.2 %; human active 32-47 % of the time; NASA-TLX reduced by 28.2 % on hardware. Expert on LIBERO-PRO: pi0.5 15.0 %, SAPS 92.6-97.4 %, teleoperation 98.8 % but 46.0 s vs 11.1-13.2 s. Tasks: pick-and-place, drawer closing, cabinet opening; no mm-level task.
- **Failure modes:** Authors: blending does not estimate task progress, intent, uncertainty or safety, so it can fail when the policy is confidently wrong; cosine / blending can drive objects into obstacles when directions diverge; depends on operator timing.
- **How precision is added:** None; the human corrects the VLA. Simulation + real robot.
- **Latency and availability:** Real: 15 Hz control, VLA re-planning at 2 Hz (8-step chunk); LIBERO 20 Hz with 3 Hz re-planning. Project page; code repository not stated.
- **Summary:** The simplest VLA shared autonomy: blend the gamepad command with pi0.5's action. It turns an 8 % autonomous policy into a 64-77 % shared system and cuts workload by about a quarter. The authors state that the blend has no notion of task progress or stage, and no contact-rich task is tested.

### [30] Towards Human-Like Manipulation through RL-Augmented Teleoperation and Mixture-of-Dexterous-Experts VLA
*Tutian Tang, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2603.08122) | relevance 2*

- **Links:** arXiv:2603.08122 (https://arxiv.org/abs/2603.08122); project: https://sites.google.com/view/mode-vla; code: none confirmed
- **Method and inputs:** Two parts. IMCopilot: RL (PPO in IsaacLab, teacher-student) in-hand manipulation skills that the teleoperator triggers by foot pedal while moving the arms with an exoskeleton; at inference the VLA outputs a trigger scalar that activates the same skill. MoDE-VLA: pi0 plus a mixture-of-experts module that injects joint torque (14-D) and fingertip tactile wrench (60-D) as residuals into action prediction. Inputs: 3 RGB views, proprioception, torque, tactile, language.
- **Precise / contact-rich / long-horizon results:** Real Sharpa North (two 7-DoF arms, 22-DoF hands), 20 trials per task. pi0 vs proposed: apple peeling 0 -> 30 %, tube rearranging 15 -> 30 %, gear assembling 40 -> 60 %, charger plugging 5 -> 15 %; mean 15 -> 34 %. Data collection: in-hand manipulation success 89 % with IMCopilot vs 34 % with plain teleoperation.
- **Failure modes:** Without force the policy performs the motion in free space without making contact; without tactile, slips increase; charger plugging stays at 15 %.
- **How precision is added:** RL-trained skill primitives shared between teleoperation and the VLA; torque + tactile inputs. Sim-trained RL, real evaluation.
- **Latency and availability:** Not stated (action horizon 50, 10 denoising steps). No code / weights links.
- **Summary:** Uses RL-trained in-hand skills as a copilot during teleoperation (raising data-collection success from 34 % to 89 %) and lets the VLA call the same skills at run time. Even with force and tactile inputs, the VLA reaches only 15 % on charger plugging and 60 % on gear assembly. It is one of the few works where an RL copilot serves both the teleoperator and the VLA.

### [31] Learning to Assist: Collaborative VLAs for Implicit Human-Robot Collaboration
*Leo Xu, 2026 | CoRL 2026 (venue verified; source https://arxiv.org/abs/2606.12475) | relevance 2*

- **Links:** arXiv:2606.12475 (https://arxiv.org/abs/2606.12475); project: https://learning-to-assist.github.io; code: none confirmed
- **Method and inputs:** pi0.5 fully fine-tuned on human-robot collaborative assembly demonstrations so that the robot infers the human co-worker's intent from images (no explicit commands); inference-time Feynman-Kac steering (16 particles) toward 'basin points' found by clustering the training data, and chunk truncation for 1.5x speed. Inputs: scene + wrist D435i, end-effector pose, gripper, language prompt.
- **Precise / contact-rich / long-horizon results:** Real UFactory xArm 6, 100 demos per task (one person teleoperates by SpaceMouse while a seated collaborator works). Abstract assembly and mini-chair (handovers): pi0.5 100 % progress, 0 failures in 10 rollouts (DiT baseline 95 % / 50 %). Radio assembly (long-horizon, ~5.5 min demos): 16-person user study; roughly one failure per trial; handover reliable from ~60 demos. The robot hands over / fetches parts; the human does the fastening.
- **Failure modes:** Authors: 'action leakage' (chunks crossing intent transitions cause premature handovers), drift while waiting, more collisions with longer horizons, about one failure per trial, usability score below the 50th percentile; no co-manipulation; no memory.
- **How precision is added:** None (inference-time steering toward demonstrated basins only). Real robot.
- **Latency and availability:** pi0.5 inference 67 ms, 89 ms with 16-particle steering on RTX 5090; data at 10 Hz. Project page; code / weights not stated.
- **Summary:** Fine-tunes pi0.5 as an assistant that hands parts and tools to a human who assembles, inferring intent from vision. It is a human-plus-VLA assembly system in which the VLA does the non-contact support work. The authors report about one failure per trial in a 16-person study.

### [32] From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation
*Murilo Vinicius da Silva, 2026 | arXiv preprint (venue NOT verified; source https://arxiv.org/abs/2607.17323) | relevance 2*

- **Links:** arXiv:2607.17323 (https://arxiv.org/abs/2607.17323); project: https://perception-to-assistance.github.io; code: none confirmed
- **Method and inputs:** Qwen3-VL grounds a free-form text prompt in the gripper-camera image (box + affordance point); SAM 2 segments and tracks the target, giving a grasp frame; a potential field inside a 0.4 m radius pulls the operator's reference toward the frame (gain 0.2, operator stays dominant); cuRobo MPPI avoids collisions against an nvblox map. The operator commands by camera-based body / hand tracking and gestures. Robot: Boston Dynamics Spot arm.
- **Precise / contact-rich / long-horizon results:** Five trials per condition: valve quarter-turn 0/5 (teleoperation only) -> 5/5 (full framework); drill pick-and-place 1/5 -> 5/5; autonomous execution 4/5. Target tracking RMSE 59 mm. No insertion task, no workload measures, two operators.
- **Failure modes:** Authors: tracking lags on fast reversals; depth errors misplace the grasp pose in autonomous mode; single affordance point; no baseline interface and no workload study.
- **How precision is added:** None; VLM-grounded attractor toward a grasp frame + collision avoidance. Real robot.
- **Latency and availability:** Controller 50 Hz; VLM grounding call median 2.2 s; SAM 2 ~2-2.5 Hz. Project page; code not stated.
- **Summary:** A VLM-grounded target frame turned into an attractive field that is blended into the operator's command. Positional accuracy is ~6 cm, enough for grasping a valve or a drill. Another instance of VLM shared autonomy that assists the approach only.

### [33] Casper: Inferring Diverse Intents for Assistive Teleoperation with Vision Language Models
*Huihan Liu, 2025 | CoRL 2025 (PMLR v305) (venue verified; source https://proceedings.mlr.press/v305/liu25d.html) | relevance 2*

- **Links:** arXiv:2506.14727 (https://arxiv.org/abs/2506.14727); project: https://ut-austin-rpl.github.io/casper/; code: none confirmed
- **Method and inputs:** While the user teleoperates (SpaceMouse), GPT-4o runs in the background: one call proposes candidate intents from the scene, another selects the intent from the teleoperation history (images with Set-of-Marks labels, gripper mask and motion arrows, poses). Help is offered only when several parallel calls agree (self-consistency); after the user confirms by key press, a parameterised skill from an 88-skill library is executed.
- **Precise / contact-rich / long-horizon results:** TIAGo mobile manipulator, three multi-step tasks (shelf, toy, door), 13 users: success 88.9 % vs full teleoperation 76.4 %; time 218.5 s vs 256.0 s; significantly lower NASA-TLX. Skills include pouring, pressing buttons, tapping key cards, pushing doors; no mm-level task.
- **Failure modes:** Users reported slow response at hand-offs and non-smooth fine control (button pressing, card tapping); VLM mispredictions (e.g. wrong container); skills are a fixed library.
- **How precision is added:** None; the VLM infers intent and triggers library skills. Real robot.
- **Latency and availability:** VLM latency named as a challenge (not quantified); inference runs in the background in parallel. Project page; code not stated.
- **Summary:** A VLM watches the teleoperation, infers what the user is trying to do and offers to finish the step with a pre-built skill. It is the published form of 'VLM recognises the stage, then assistance is triggered', for coarse household skills. Fine contact skills were where users reported it was not smooth.

### [34] End-to-End Dexterous Arm-Hand VLA Policies via Shared Autonomy: VR Teleoperation Augmented by Autonomous Hand VLA Policy for Efficient Data Collection
*ByteDance Seed (author order not given on the page read), 2025 | arXiv preprint (ByteDance Seed) (venue NOT verified; source https://arxiv.org/abs/2511.00139) | relevance 2*

- **Links:** arXiv:2511.00139 (https://arxiv.org/abs/2511.00139); project: https://dexvla-seed.github.io/dex-vla; code: none confirmed
- **Method and inputs:** Shared autonomy for data collection: the human teleoperates the arm end-effector in VR while an autonomous hand policy (DexGrasp-VLA, built on pi0; in-hand camera, language, hand proprioception, fingertip force vectors and tactile embeddings) controls the five-finger hand as a copilot. The collected data trains an end-to-end arm-hand VLA; when the deployed policy fails, a human takes over through the same interface and the recovery data is added (corrective teleoperation).
- **Precise / contact-rich / long-horizon results:** Real UR3e + 12-DoF hand. Final arm-hand policy 88.7 % grasp success over 50 objects (91.7 % seen, 85.6 % unseen); hand copilot alone 95.5 % in cluttered scenes; tactile ablation 21 % (none) / 70 % (force only) / 90 % (force + spatial). No quantitative comparison of collection efficiency against full teleoperation. Grasping only; no assembly.
- **Failure modes:** Authors call it a proof of concept (100 demos, 20 objects, single-object scenes); no failure analysis in detail.
- **How precision is added:** Tactile-driven autonomous hand policy shares control with the human; corrective teleoperation loop. Real robot.
- **Latency and availability:** VR at 90 Hz, policy at 30 Hz. Project page; code not stated.
- **Summary:** A division-of-labour shared autonomy: the human moves the arm, a tactile VLA closes the hand, and the resulting data trains a full policy that the human later corrects. It is the VLA analogue of an RL copilot for the fine sub-skill. Limited to grasping.


## Also seen but not included as entries

Title, ID, first author, date and comment are as returned by the arXiv listing. The pages were not opened unless stated, so nothing else is claimed about these papers.

**Force / tactile VLAs and contact-aware policies**

- arXiv:2609.05832, CR-VLA-Force: Learning Control-aware Compliance VLA Model for Robust Contact-rich Robotic Manipulation (Zhaohong Mai et al., submitted 2026-09-05). Comment: 14 pages, 8 figures. Accepted by IEEE Robotics and Automation Letters (RA-L)
- arXiv:2607.03387, Feeling the Unexpected: ResTacVLA for Contact-Rich Manipulation via Residual Tactile Representation (Pengwei Zhang et al., submitted 2026-07-03). Comment: 8 pages, 6 figures, 3 tables. Accepted by IROS 2026, Project page: https://awilekong.github.io/ResTacVLA/
- arXiv:2603.14604, Tactile Modality Fusion for Vision-Language-Action Models (Charlotte Morissette et al., submitted 2026-03-15). Comment: Accepted to the European Conference on Computer Vision (ECCV), 2026, 20 pages, 5 figures
- arXiv:2609.14156, Visible Touch: Rendering Contact for Visuomotor Policies (Metin Alp Dogan et al., submitted 2026-09-12). Comment: Accepted as a Spotlight at the 10th Conference on Robot Learning (CoRL 2026). Project website: https://visibletouch.github.io/
- arXiv:2602.12532, CRAFT: Adapting VLA Models to Contact-rich Manipulation via Force-aware Curriculum Fine-tuning (Yike Zhang et al., submitted 2026-02-13).
- arXiv:2609.18242, ForceDelta-VLA: Distilling Force-Conditioned Action Corrections for Contact-Rich Manipulation (Ju Dong et al., submitted 2026-09-16). Comment: 8 pages, 8 figures
- arXiv:2606.00515, PaCo-VLA: Passivity-Shielded Compliance Prior for Contact-Rich Vision-Language-Action Manipulation (Haofan Cao et al., submitted 2026-05-30). Comment: 8 pages, 8 figures
- arXiv:2610.02784, SimpleTouch: Can Vision-Language-Action Models Master Contact-Rich Manipulation Without Tactile Policy Pretraining? (Chen Yang et al., submitted 2026-10-02). Comment: 27 pages, 11 figures
- arXiv:2507.17294, VLA-Touch: Enhancing Vision-Language-Action Models with Dual-Level Tactile Feedback (Jianxin Bi et al., submitted 2025-07-23). Comment: 19 pages, 5 figures
- arXiv:2601.15541, CompliantVLA-adaptor: VLM-Guided Variable Impedance Action for Safe Contact-Rich Manipulation (Heng Zhang et al., submitted 2026-01-21). Comment: under review
- arXiv:2611.37034, MXI-ReTac (Wen Xiao et al., 2026-11-27). Opened: a tactile VLA with a learned keep / correct / re-plan selector and a residual head, no human intervention despite the title; pi0.5 baseline 52.2 % (UniVTAC), 46.7 % (OpenViTac), 43.8 % (real).

**RL post-training and human-in-the-loop learning for VLAs**

- arXiv:2606.22860, HiL-ResRL: A Model-Agnostic Finetuning Adapter via Human-in-the-loop Residual Reinforcement Learning (Jingyi Liu et al., submitted 2026-06-22). Comment: 8 pages, 9 figures
- arXiv:2605.30226, BORA: Bridging Offline Reinforcement Learning and Online Residual Adaptation for Real-World Dexterous VLA Models (Zhongxi Chen et al., submitted 2026-05-28). Comment: 9 pages,7 figures
- arXiv:2606.09337, TORL-VLA: Tactile Guided Online Reinforcement Learning for Contact-Rich Manipulation (Huaihang Zheng et al., submitted 2026-06-08). Comment: Project page: https://torl-vla.github.io/
- arXiv:2601.03044, SOP: A Scalable Online Post-Training System for Vision-Language-Action Models (Mingjie Pan et al., submitted 2026-01-06).
- arXiv:2605.00416, Learning While Deploying: Fleet-Scale Reinforcement Learning for Generalist Robot Policies (Yi Wang et al., submitted 2026-05-01). Comment: Project page: https://learning-while-deploying.github.io/
- arXiv:2609.32069, Find Something You Can't Do: Agentic Real-World Reinforcement Learning for Self-Improving VLA Models (Yuan Fang et al., submitted 2026-09-25).
- arXiv:2607.09776, HELP: Human-Efficient Large-Scale Robot Post-Training with Rollout Segmentation (Shaopeng Zhai et al., submitted 2026-07-08).
- arXiv:2611.05667, Correct Robots Before They Make Mistakes: Proactive Human-in-the-Loop Intervention via Preference Learning (Xinkai Jiang et al., submitted 2026-11-03).
- arXiv:2609.20659, HIL-UMI: Bringing Human-in-the-Loop Post-Training of Vision-Language-Action Models to Universal Manipulation Interface (Zimu Han et al., submitted 2026-09-17).
- arXiv:2611.35507, SteerUMI: Robot-Free Human-in-the-Loop Post-Training on Distributed UMI Devices (Jiafeng Xu et al., submitted 2026-11-26).
- arXiv:2505.18793, Genie Centurion: Accelerating Scalable Real-World Robot Training with Human Rewind-and-Refine Guidance (Wenhao Wang et al., submitted 2025-05-24).
- arXiv:2506.07127, Human-assisted Robotic Policy Refinement via Action Preference Optimization (Wenke Xia et al., submitted 2025-06-08). Comment: Accepted By NeurIPS 2025
- arXiv:2606.17011, ROVE: Unlocking Human Interventions for Humanoid Manipulation via Reinforcement Learning (Wei Xiao et al., submitted 2026-06-15).
- arXiv:2605.15157, Hand-in-the-Loop: Improving VLA Policies for Dexterous Manipulation via Seamless Hand-Arm Intervention (Zhuohang Li et al., submitted 2026-05-14).
- arXiv:2609.27450, BEE: Intervention-Adaptive Real-World Reinforcement Learning with Vision-Language-Action Models (Weihui Zhao et al., submitted 2026-09-23).
- arXiv:2602.20715, IG-RFT: An Interaction-Guided RL Framework for VLA Models in Long-Horizon Robotic Manipulation (Zhian Su et al., submitted 2026-02-24).
- arXiv:2602.09023, TwinRL: Digital Twin-Driven Reinforcement Learning for Real-World Robotic Manipulation (Qinwen Xu et al., submitted 2026-02-09).
- arXiv:2509.13774, Dual-Actor Fine-Tuning of VLA Models: A Talk-and-Tweak Human-in-the-Loop Approach (Piaopiao Jin et al., submitted 2025-09-17).

**Hierarchy, agents, failure handling, benchmarks**

- arXiv:2607.08448, Harness VLA: Steering Frozen VLAs into Reliable Manipulation Primitives via Memory-Guided Agents (Yixian Zhang et al., submitted 2026-07-09).
- arXiv:2608.26645, FLARE: A Failure-Aware Framework for Autonomous Correction and Recovery in Visual-Language Robotic Manipulation (Ganlong Zhao et al., submitted 2026-08-27). Comment: Accepted to CVPR 2026
- arXiv:2608.30536, Behavior-Skill: A Fine-Grained Benchmark for Evaluating Vision-Language-Action Policies in Long-Horizon Tasks (Chunyun Ma et al., submitted 2026-08-31).
- arXiv:2605.12369, GuidedVLA: Specifying Task-Relevant Factors via Plug-and-Play Action Attention Specialization (Xiaosong Jia et al., submitted 2026-05-12). Comment: Accepted to RSS 2026. Project page: https://guidedvla.github.io/project_page/
- arXiv:2610.30097, AtomicRL: Atomic Reinforcement Learning for Long-Horizon Robotic Manipulation (Likui Zhang et al., submitted 2026-10-21).
- arXiv:2606.09630, ReCoVLA: VLM-Guided Reward Compilation for Failure Recovery in Vision-Language-Action Policies (Haodi Hu et al., submitted 2026-06-08). Comment: 19 pages, 7 figures
- arXiv:2610.16782, LIBERO-Industry (Ming Shin Cindy Sung et al., 2026-10-12). Opened: conveyor loading / unloading benchmark; pi0.5, OpenVLA-OFT, UniVLA, X-VLA and Cosmos Policy all score 0.0 % task success on the 36 held-out tasks; no insertion or screwing.

**Assembly-specific and shared autonomy**

- arXiv:2612.04796, Repair2Skill: A Vision-Language-Action Framework for Robotic Furniture Repair (Mukesh Mani Tripathi et al., submitted 2026-12-03). Comment: 9 pages, 8 figures, 5 tables. Published in the AAAI Spring Symposium Series (SSS 2026)
- arXiv:2603.11080, SELF-VLA: A Skill Enhanced Agentic Vision-Language-Action Framework for Contact-Rich Disassembly (Chang Liu et al., submitted 2026-03-10).
- arXiv:2512.02013, ManualVLA: A Unified VLA Model for Chain-of-Thought Manual Generation and Robotic Manipulation (Chenyang Gu et al., submitted 2025-12-01).
- arXiv:2406.16093, Towards Natural Language-Driven Assembly Using Foundation Models (Omkar Joglekar et al., submitted 2024-06-23).
- arXiv:2606.18097, WireCraft: A Simulation Benchmark for Industrial DLO Manipulation (Chongyu Zhu et al., submitted 2026-06-16). Comment: Accepted at CoRL 2026 (Spotlight). Camera-ready version with additional simulation and real-robot experiments. 29 pages including references and appendices
- arXiv:2511.04664, SAFe-Copilot: Unified Shared Autonomy Framework (Phat Nguyen et al., submitted 2025-11-06).
- arXiv:2609.38989, Cue the Flow: Steering Flow-Matching Policies for Open-World Delivery Manipulation (Haoxuan Wang et al., submitted 2026-09-30). Comment: CoRL 2026. Project page at https://hatchetproject.github.io/delivery_steer/

**Other generalist models seen in the listings**

- arXiv:2605.03269, RLDX-1 Technical Report (Dongyoung Kim et al., submitted 2026-05-05). Comment: Project page: https://rlwrld.ai/rldx-1
- arXiv:2607.15275, RoboTTT: Context Scaling for Robot Policies (Yunfan Jiang et al., submitted 2026-07-16). Comment: Project website: http://research.nvidia.com/labs/gear/robottt/

**Returned by web search only (title and ID as given by the search result; page not opened)**

- arXiv:2603.17312, R2VLM (recurrent VLM reasoning for long-horizon task progress).
- arXiv:2601.07060, PALM (progress-aware policy learning via affordance reasoning).
- arXiv:2601.15224, ProgressLM (progress reasoning in VLMs).
- arXiv:2610.18352, "Let the Mind Conceive, Let the Hand Achieve" (grounded action + progress evaluation for long-horizon manipulation).
- arXiv:2510.16344, Manual2Skill++ (follow-up to Manual2Skill).
- arXiv:2602.23253, SPARR (sim-to-real assembly with a simulation-trained base policy and a vision residual; not a VLA).

## Could not verify

- **Venues.** ResiP is commonly cited as ICRA 2025 and CoPa as IROS 2024; neither the arXiv page, the project page nor the code repository states a venue, and no proceedings page could be opened, so both are marked not verified. HIL-SERL's Science Robotics publication was confirmed through the journal's press release (publication date and DOI), not on the publisher page (HTTP 403). ResFiT was found only as an ICLR 2026 workshop poster. All 2026 preprints without a Comments field are marked as preprints; some may have been accepted somewhere since.
- **Numbers shown only in figures.** Per-task values for pi0, pi0.5, pi0.7, Hi Robot, the Residual Copilot real user study, RaC's lid-sealing and box-packing tasks, VLaRL (5 of 8 task-backbone pairs), FAVLA's baselines and OpenVLA-OFT's ALOHA comparison were not available as text.
- **Ambiguities in the text read.** RL Token's "+40 %" (screw) and "+60 %" (zip tie) full-task gains: not stated whether absolute or relative. HIL-SERL's per-task training hours: the table columns were ambiguous in the extracted text. ForceVLA's baseline numbers (37.3 % vs 40.2 %) and ForceVLA2's ForceVLA baseline (31 % vs 35.0 %) are inconsistent inside the papers. BATON's headline gains (37.7 / 29.7 points) do not match its table (25.0 / 27.7 points).
- **Code and weights.** "code: none confirmed" means no repository link was found on the pages opened; it does not prove that none exists. pi*0.6, pi0.7 and Gemini Robotics weights were not found; openpi lists pi0, pi0-FAST and pi0.5 checkpoints only.
- **Truncated pages.** For pages over about 100k characters (among them pi0, pi0.5, pi*0.6, pi0.7, OpenVLA-OFT, GR00T N1, SmolVLA, Gemini Robotics, HIL-SERL, RT-H, ReKep, Policy Decorator, ResiP, DSRL, Manual2Skill, Code-as-Monitor, RRL-AC, FurnitureVLA, FAVLA) the appendix was not read.
- **Not covered.** GR00T N1.5 / N1.6 / N1.7 were not opened as separate entries; they appear only as base models inside other entries (Object-centric residual RL, RRL-AC, VLaRL). Gemini Robotics 1.5 and later Gemini Robotics releases were not searched.

## Gaps

The statements below are limited to the papers opened for this list and the arXiv listings used to find them.

1. **No VLM / VLA shared autonomy assists inside the contact phase.** SAPS, Assistron, TASC, Casper and Perception-to-Assistance help with reaching, orientation alignment or triggering a skill. Assistron explicitly detects the contact-rich phases and hands them to the human; TASC's authors state it gives target-pose assistance, not interaction trajectories. The only copilot that assists during sub-mm contact, Residual Copilot, is state-based (object poses from FoundationPose), trained per task in simulation, and has no language input, no image input and no notion of stage. The RL-augmented teleoperation paper (IMCopilot) has RL contact skills, but the human triggers them by foot pedal. A learned stage / contact recogniser that changes the kind of contact-level assistance has not been reported.
2. **No VLA result on real threaded fastening of furniture parts.** FurnitureVLA replaces screws by magnets and uses 1-2 cm tolerance. Manual2Skill leaves insertion and fastening to humans. ResiP does the FurnitureBench leg screwing (98 % in simulation) without a VLA and keeps 50-60 % on the real robot. Foresight Residual RL does wrench-nut tightening only in simulation. HIL-SERL's IKEA task is panel assembly, with a separately trained policy per panel according to its results table. PRISM (85 %), FR-VLA (40 %) and RL Token (65 % in the critical phase) do small screw tasks. Bimanual screwing where one arm braces the part is not reported in this set.
3. **Stage / progress recognisers are used for rewards, data weighting and sub-task transitions, not for switching the low-level contact behaviour or the authority of an assistant.** SARM, Grana, GR-RL and GVL use progress to weight or filter data or as an RL reward. FurnitureVLA and Foresight Residual RL use it for sub-task transitions. ForceVLA2 advances its force prompt through a predefined sub-task list. RL Token leaves the decision of when to hand the critical phase to the RL policy to a human operator and lists automating it as future work. Dual-channel HIL adapts residual authority as one learned scalar, not per stage. The closest are DEFT-VLA (a learned binary contact estimator routes to a force expert) and Grana (VLM progress selects among MPC futures at 2-6 Hz). A semantic stage recogniser (for example align / engage thread / tighten) that gates a residual or a controller mode is not reported.
4. **Residual / online RL on VLAs is single-arm and single-stage.** ForceRFT, Dual-channel HIL, ARISE, VLaRL, Object-centric residual RL, ConRFT and PLD each treat one arm and one stage. RRL-AC is bimanual (kettle assembly) but has no force input. RL Token reports that full-task success is lower than critical-phase success because errors compound from earlier stages. ForceRFT names coordinating local contact recovery with task-level progress as future work. Foresight Residual RL addresses stage coupling only in simulation.
5. **Simulation-trained residuals for a VLA have not reached mm-level tasks on real robots.** VLaRL and Object-centric residual RL transfer zero-shot, but on tasks such as button pressing, stacking and drawer closing, and the latter's authors state that sub-mm tasks may exceed pose accuracy. Residual Copilot reaches sub-mm clearance on the real robot, but its base is a human and it runs on F/T admittance control. Foresight Residual RL's < 2 mm wrench-nut result is simulation only.
6. **Low-cost arms without F/T sensors are almost untested for contact-level correction.** TA-VLA shows motor-current torque works as a VLA input on an ALOHA-class arm (400 demos per task). PLD runs GPU insertion on YAM 6-DoF arms. BATON runs on a PiPER-X. No residual RL, compliant correction interface (CR-DAgger needs an F/T handle) or RL copilot (Residual Copilot uses xArm F/T admittance) has been shown with current-based torque only.
7. **Whether assisted teleoperation gives better VLA training data is open.** RLDG and PLD show RL-generated data beats human teleoperation data for VLA fine-tuning on insertion, and RLDG isolates contact-phase action quality as the cause. Residual Copilot shows copilot-assisted demonstrations train a much better diffusion policy (0-1/20 -> 9-11/20) on one task. No paper here fine-tunes a VLA on copilot-assisted human data, compares plain teleoperation vs assisted teleoperation vs RL roll-outs on the same mm-level task, or uses a stage / progress model as a quality score for contact-rich assembly demonstrations (SARM, GR-RL and GVL do this for folding, shoe lacing and generic tasks).
8. **VLM-derived constraints stop at free-space geometry and never report metric precision.** ReKep, CoPa, OmniManip, MOKA and TASC report only task success rates (best insertion-type result: OmniManip 7/10 on pen-in-holder). None states a tolerance in mm or the position / angle error of the constraint, none handles the phase after contact, and ReKep's own breakdown puts most failures in tracking and keypoint choice. Code-as-Monitor states that failures without visible displacement (force-related) cannot be detected. Using a geometry-derived object frame as the observation or action frame of a learned contact residual appears only in Object-centric residual RL (poses as residual input; lift / stack / drawer tasks).
9. **Force-aware VLA results are not comparable across papers.** Each paper uses its own 3-6 tasks, 20-40 trials, a different force source (wrist sensor, estimated wrench, motor current, tactile) and a different teleoperation interface; re-implemented baselines move by tens of points between papers (ForceVLA 21.9-60.5 %). ForceBench is the only shared benchmark, is simulation-first and has one threading task.
10. **Human-in-the-loop methods assume a skilled operator with a full takeover interface.** LIFT, pi*0.6 and RL Token list operator burden or the need to decide when to take over as limits. CR-DAgger and RaC show that the form of the correction matters more than its amount. No paper in this set uses shared autonomy as the correction interface (the operator gives a coarse command, a copilot refines it) inside a DAgger or human-in-the-loop RL loop.
