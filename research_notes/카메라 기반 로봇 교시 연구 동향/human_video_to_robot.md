# Learning Robot Manipulation from Recorded Human Videos (Human Video -> Robot Data, No Robot in the Loop), 2021-2026

Verification legend used below:
- **[V]** = existence, arXiv ID and key facts verified via web search/fetch in this session (Nov 2026).
- **[K]** = from prior knowledge; arXiv ID believed correct but NOT re-verified this session. Treat numbers marked [K] as "recalled, check before citing".
- **[?]** = uncertain detail (venue, number, or affiliation).

User context for the "Relevance" notes: bimanual teleop, one Intel RealSense D435i (RGB-D, third-person), MediaPipe Hands for hand keypoints, target = IKEA furniture assembly, robots = AgileX PiPER (6-DoF arm + parallel gripper) + "Motomind Milly" arms (I found no public information on Milly; assumed a parallel-gripper arm).

---

## Q1. Which landmark and recent papers turn human video into robot data?

### Takeaway
The field moved from sim-only dexterous retargeting (DexMV, 2021) and internet-video priors (VideoDex, 2022), through hierarchical "human plans + robot low-level" (MimicPlay, 2023) and object-flow/point-track interfaces (ATM, Track2Act, General Flow, Im2Flow2Act, 2024), to hand-pose-to-gripper retargeting + visual "robotization" (Phantom, Masquerade, HumanEgo, 2025-2026) and large-scale egocentric pretraining of VLAs (EgoVLA, HAT, EgoDex, Physical Intelligence's pi0.5 study, EgoScale, 2025-2026). Zero-robot-data results now reach ~70-92% success on simple/medium tabletop tasks, but almost always with metric 3D hand tracking (Aria/Vision Pro/RGB-D), not monocular RGB.

### Cited Findings (per paper)

**2021-2023: foundations**

- **DexMV: Imitation Learning for Dexterous Manipulation from Human Videos** [K] — Yuzhe Qin, Yueh-Hua Wu, Shaowei Liu, Hanwen Jiang, Ruihan Yang, Yang Fu, Xiaolong Wang (UC San Diego); ECCV 2022; arXiv 2108.05877. Sensors: multi-camera RGB-D recording of human hand-object interaction [K]. Core idea: estimate 3D hand + object pose from videos, retarget hand motion to a simulated multi-finger (Adroit) hand via optimization, then use these demos for demo-augmented RL in simulation. Results: sim-only; demos substantially improve RL on relocate/pour/place tasks [K]. Relevance: introduced the hand-pose -> robot-hand retargeting optimization template that later works reuse; sim-only, multi-finger, so limited direct use for PiPER grippers. — [arXiv](https://arxiv.org/abs/2108.05877)
- **VideoDex: Learning Dexterity from Internet Videos** [K] — Kenneth Shaw, Shikhar Bahl, Deepak Pathak (CMU); CoRL 2022; arXiv 2212.04498. Sensors: monocular internet egocentric video (EPIC-Kitchens) with off-the-shelf 3D hand pose estimation and camera-motion estimation [K]. Core idea: retarget human hand trajectories to a 16-DoF robot hand on an arm, use them as action priors plus physical priors (neural dynamic policies), then fine-tune on a small amount of robot data. Relevance: early demonstration that noisy monocular in-the-wild hand estimates are usable only as priors, not as precise demos. — [arXiv](https://arxiv.org/abs/2212.04498)
- **AR2-D2: Training a Robot Without a Robot** [V] — Jiafei Duan, Yi Ru Wang, Mohit Shridhar, Dieter Fox, Ranjay Krishna (University of Washington / NVIDIA); arXiv 2306.13818, June 2023; venue reported as CoRL 2023 [?]. Sensors: iOS app on iPhone/iPad (ARKit, LiDAR-equipped devices [K]). Core idea: user manipulates an object while an AR-rendered virtual robot gripper is projected onto the scene, so recorded data are robot-like demos without a robot. Results: authors report training on AR data is as effective as training on real robot demonstrations. Relevance: "AR overlay at capture time" is a way to make the human operator move in ways a parallel gripper can reproduce; worth considering as a capture-time feedback for D435i recording. — [arXiv](https://arxiv.org/abs/2306.13818)
- **MimicPlay: Long-Horizon Imitation Learning by Watching Human Play** [K] — Chen Wang, Linxi Fan, Jiankai Sun, Ruohan Zhang, Li Fei-Fei, Danfei Xu, Yuke Zhu, Anima Anandkumar (Stanford / NVIDIA / Georgia Tech / UT Austin); CoRL 2023; arXiv 2302.12422. Sensors: calibrated multi-view (two-camera) RGB recording of human "play" to triangulate 3D hand trajectories [K]. Core idea: hierarchical—high-level latent planner learned from cheap human play (3D hand trajectories), low-level policy learned from a small amount of teleoperated robot data. Results: large gains on 14 long-horizon tasks vs. baselines [K]. Relevance: very relevant for long-horizon IKEA assembly—human video for "what/where" plans, teleop for low-level contact skills. — [arXiv](https://arxiv.org/abs/2302.12422)

**2024: point tracks, flow, mocap rigs**

- **ATM: Any-point Trajectory Modeling for Policy Learning** [K] — Chuan Wen, Xingyu Lin, John So, Kai Chen, Qi Dou, Yang Gao, Pieter Abbeel (Tsinghua / UC Berkeley / CUHK et al.); RSS 2024; arXiv 2401.00025. Sensors: RGB video (action-free). Core idea: pretrain a model predicting future 2D trajectories of arbitrary points from video (incl. human video), then a track-conditioned policy learned from few action-labeled demos. Results: strong gains over video-pretraining baselines on 130+ language-conditioned tasks (LIBERO) and real-world tasks; human-video transfer shown [K]. Relevance: embodiment-agnostic interface; 2D-only, still needs robot demos for actions. — [arXiv](https://arxiv.org/abs/2401.00025)
- **General Flow as Foundation Affordance for Scalable Robot Learning** [K] — Chengbo Yuan, Chuan Wen, Tong Zhang, Yang Gao (Tsinghua); CoRL 2024; arXiv 2401.11439. Sensors: RGB-D human video datasets (e.g., HOI4D) [K]. Core idea: predict language-conditioned 3D point flow of objects, then derive robot actions via heuristic pose estimation from flow; zero-shot human-to-robot. Results: zero-shot real-robot success reported ~81% across 18 tasks [K, check]. Note: my search did not return the primary page; Im2Flow2Act uses it as a baseline. Relevance: same lab as MotionTrans; RGB-D 3D flow matches a D435i setup. — [arXiv](https://arxiv.org/abs/2401.11439); baseline mention in [Im2Flow2Act](https://arxiv.org/abs/2407.15208)
- **Track2Act: Predicting Point Tracks from Internet Videos enables Generalizable Robot Manipulation** [V-partial] — Homanga Bharadhwaj, Roozbeh Mottaghi, Abhinav Gupta, Shubham Tulsiani (CMU / Meta) [K]; ECCV 2024 [K]; arXiv 2405.01527 [K]. Sensors: web video (RGB) for training; robot uses RGB(-D). Core idea: goal-conditioned prediction of future 2D point tracks, lifted to a sequence of rigid object transforms -> end-effector poses, plus a residual policy trained on a small amount of robot data to correct errors. — [search summary of arXiv](https://arxiv.org/abs/2405.01527)
- **Im2Flow2Act: Flow as the Cross-Domain Manipulation Interface** [V] — Mengda Xu, Zhenjia Xu, Yinghao Xu, Cheng Chi, Gordon Wetzstein, Manuela Veloso, Shuran Song (Columbia / Stanford / JPMorgan) [authors K]; CoRL 2024 [K]; arXiv 2407.15208. Core idea: flow generator trained on human demo videos predicts object flow from image + task text; a flow-conditioned policy trained on *simulated* robot play data executes it. Results: 81% average success over four real-world tasks with no real-world robot training data. Relevance: object-centric flow sidesteps hand-vs-gripper mismatch entirely; good for rigid furniture parts but weak for contact/force-critical steps. — [arXiv](https://arxiv.org/abs/2407.15208)
- **DexCap: Scalable and Portable Mocap Data Collection System for Dexterous Manipulation** [V] — Chen Wang, Haochen Shi, Weizhuo Wang, Ruohan Zhang, Li Fei-Fei, C. Karen Liu (Stanford); RSS 2024 [K]; arXiv 2403.07788. Sensors: chest-mounted rack with one RGB-D LiDAR camera + three SLAM tracking cameras, motion-capture gloves for fingers, backpack mini-PC + power bank (~40 min collection) [V]; specific models believed to be RealSense L515 + RealSense T265 and Rokoko gloves [K]. Core idea: DexIL learns directly from human hand mocap, retargeting to a LEAP hand in a shared 3D point-cloud observation space [K]. Results: six dexterous tasks; collection ~3x faster than teleop. Limitations: limited session length; no force sensing. Relevance: shows that a single wearable RGB-D (LiDAR) + gloves gives clean metric hand data; IKEA assembly lacks force info in this paradigm. — [arXiv](https://arxiv.org/abs/2403.07788); [project](https://dex-cap.github.io)
- **R+X: Retrieval and Execution from Everyday Human Videos** [V] — Georgios Papagiannis, Norman Di Palo, Pietro Vitiello, Edward Johns (Imperial College London Robot Learning Lab); arXiv 2407.12957 (July 2024); venue ICRA 2025 [?]. Sensors: long unlabelled first-person human videos (head-mounted RGB-D in their setup [K/?]). Core idea: a VLM retrieves relevant clips from long daily-life video; 3D visual keypoints of the first frame + extracted hand-joint trajectories are fed as context to KAT (keypoint action tokens, in-context imitation) to execute without training. Results: secondary summary reports 12 household tasks, outperforming R3M-DiffLang and Octo (not verified against full paper). — [arXiv](https://arxiv.org/abs/2407.12957); [summary](https://www.themoonlight.io/review/rx-retrieval-and-execution-from-everyday-human-videos)
- **EgoMimic: Scaling Imitation Learning via Egocentric Video** [V] — Simar Kareer, Dhruv Patel, Ryan Punamiya, Pranay Mathur, Shuo Cheng, Chen Wang, Judy Hoffman, Danfei Xu (Georgia Tech) [authors K]; arXiv 2410.24221; ICRA 2025 (Atlanta) per GT news. Sensors: Project Aria glasses for human data; low-cost bimanual manipulator (ViperX-style) with Aria also mounted on robot [K]. Core idea: co-train one policy on human egocentric hand data and teleop robot data with cross-domain alignment (normalization, masking of hand/arm). Results: up to 200% relative improvement (paper) on continuous object-in-bowl, clothes folding, grocery packing; an extra hour of hand data beats an extra hour of robot data; GT news reports "up to 400%" with 90 min of footage (different measurement). — [arXiv](https://arxiv.org/abs/2410.24221); [project](https://egomimic.github.io); [GT news](https://hg.gatech.edu/node/680585)

**2025: zero-robot-data + egocentric scaling**

- **Phantom: Training Robots Without Robots Using Only Human Videos** [V] — Marion Lepert, Jiaying Fang, Jeannette Bohg (Stanford); CoRL 2025 (PMLR v305); arXiv 2503.00779. Sensors: fixed third-person RGB-D camera recording single-hand demos [K: RGB-D]. Core idea: estimate hand pose per frame -> convert to robot action; inpaint the hand out and overlay a rendered virtual robot so train images look like robot images. Results: zero-shot deployment on Franka and Kinova Gen3, up to 92% success (deformable manipulation, multi-object sweeping, insertion); robot-only policy drops to 0% in a new scene while co-training with diverse-scene human videos gives 80%. Relevance: **closest match to the user's D435i third-person setup**; single-arm in paper. — [arXiv](https://arxiv.org/abs/2503.00779); [PMLR](https://proceedings.mlr.press/v305/lepert25a.html); [project](https://phantom-human-videos.github.io)
- **ZeroMimic: Distilling Robotic Manipulation Skills from Web Videos** [V] — Junyao Shi, Zhuolun Zhao, ..., Dinesh Jayaraman (UPenn); ICRA 2025 per search summary [?]; arXiv 2503.23877. Sensors: EPIC-Kitchens egocentric web video (monocular RGB) for training. Core idea: per skill, grasp phase via grasp-affordance detectors + post-grasp imitation policy predicting 6D wrist trajectories. Results: 71.0% real-world out-of-the-box success, 73.8% in simulation across 9 skills (open, close, pour, pick-place, cut, stir). — [arXiv](https://arxiv.org/abs/2503.23877); [UPenn page](https://seas.upenn.edu/~dineshj/publication/shi-2025-zeromimic)
- **Humanoid Policy ~ Human Policy (HAT, PH2D)** [V] — Ri-Zhao Qiu, Shiqi Yang, Xuxin Cheng et al. (UC San Diego, CMU, UW, MIT, Apple); arXiv 2503.13441 (Mar 2025); venue CoRL 2025 [?]. Sensors: consumer VR headsets (e.g., Apple Vision Pro / Meta Quest [K]) for automatic 3D hand-finger poses. Dataset PH2D: ~3.02M human frames / 26,824 demos vs ~668k robot frames / 1,552 demos. Core idea: Human Action Transformer treats humans as another humanoid embodiment with a shared state-action space, differentiably retargeted to robot. Results: human data improves generalization/robustness and is much cheaper to collect than teleop. — [arXiv](https://arxiv.org/abs/2503.13441)
- **EgoZero: Robot Learning from Smart Glasses** [V] — Vincent Liu, Ademi Adeniji, Haotian Zhan, Raunaq Bhirangi, Pieter Abbeel, Lerrel Pinto (NYU / UC Berkeley); arXiv 2505.20290 (May 2025). Sensors: Project Aria glasses only (no robot data). Core idea: policy acts in a morphology-agnostic 3D point representation; object points triangulated over the Aria camera trajectory, action points from Aria MPS hand poses. Results: ~70% zero-shot success over 7 tasks on Franka Panda, ~20 min (100 demos) per task. Limits: 7 tasks, Aria-dependent. — [arXiv](https://arxiv.org/abs/2505.20290); [project](https://egozero-robot.github.io)
- **DexWild: Dexterous Human Interactions for In-the-Wild Robot Policies** [V] — Tony Tao, Mohan Kumar Srirama, Jason Jingzhou Liu, Kenneth Shaw, Deepak Pathak (CMU); RSS 2025. Sensors: portable rig—mocap glove, palm-mounted cameras, wrist-tracking camera with ArUco markers, mini-PC. Results: 9,290 demos in 93 environments at 201 demos/h (4.6x teleop); 68.5% success in unseen environments (~4x robot-only, robot-only 22.0%); 5.8x better cross-embodiment generalization; scales positively with human data. — [arXiv](https://arxiv.org/abs/2505.07813); [RSS](https://roboticsproceedings.org/rss21/p075.html)
- **EgoDex: Learning Dexterous Manipulation from Large-Scale Egocentric Video** [V] — Ryan Hoque, Peide Huang, David J. Yoon, Mouli Sivapurapu, Jian Zhang (Apple); arXiv 2505.11709; ICLR 2026 poster. Sensors: Apple Vision Pro, 30 FPS 1080p + on-device 3D hand/finger tracking and SLAM. Scale: 829 h, 90M frames, 338K demos, 194 tabletop tasks (Fig. 1 says 800 h / 300K—figures vary). Benchmarks hand-trajectory prediction; noted tracking inaccuracy under occlusion/fast motion. — [arXiv](https://arxiv.org/abs/2505.11709); [ICLR](https://iclr.cc/virtual/2026/poster/10010617); [github](https://github.com/apple/ml-egodex)
- **EgoVLA: Learning Vision-Language-Action Models from Egocentric Human Videos** [V] — Ruihan Yang, Qinxi Yu et al., Xiaolong Wang (UC San Diego, UIUC, MIT, NVIDIA); arXiv 2507.12440. Core idea: NVILA-2B VLM backbone; human/robot actions unified as wrist pose + MANO hand parameters; predicted wrist motion -> robot EE via IK + hand retargeting; pretrain on egocentric data (TACO, HoloAssist, HOI4D, HOT3D...), post-train on robot demos. Results: on a simulated Ego Humanoid Manipulation Benchmark, human pretraining improves in-domain and OOD performance; diversity helps. — [arXiv](https://arxiv.org/abs/2507.12440); [project](https://rchalyang.github.io/EgoVLA)
- **Masquerade: Learning from In-the-wild Human Videos using Data-Editing** [V] — Marion Lepert, Jiaying Fang, Jeannette Bohg (Stanford); arXiv 2508.09976. Core idea: extends Phantom to uncurated internet video—3D hand poses -> inpaint arms -> overlay rendered **bimanual** robot; pretrain visual encoder on 675K edited frames, fine-tune with diffusion policy on 50 robot demos/task. Results: 5-6x over baselines on three long-horizon bimanual kitchen tasks in unseen scenes; overlay and co-training both indispensable. — [arXiv](https://arxiv.org/abs/2508.09976)
- **MotionTrans: Human VR Data Enable Motion-Level Learning for Robotic Manipulation Policies** [V] — Chengbo Yuan, Rui Zhou, Mengzhen Liu, ..., Shanghang Zhang, Yang Gao (Tsinghua / PKU et al.); arXiv 2509.17759 (Sep 2025). Sensors: Meta Quest 3 VR headset with a ZED2 stereo camera (per secondary source). Robot: Franka + 6-DoF dexterous hand (secondary source). Dataset: 3,213 demos, 15 human + 15 robot tasks, 10+ scenes. Core idea: motion-level transfer—human-only tasks become executable by the robot via weighted human-robot co-training. Results: co-training and task-related motion coverage are the key factors; weighted co-training improves few-shot finetuning by up to 40% (secondary summaries). Open code/data. — [arXiv](https://arxiv.org/abs/2509.17759); [project](https://motiontrans.github.io)
- **Emergence of Human to Robot Transfer in Vision-Language-Action Models** [V] — Physical Intelligence; arXiv 2512.22414 (Dec 2025). Core idea: fine-tune pi0.5 with egocentric human data; transfer emerges from diverse VLA pretraining. Results: ~2x score on target tasks; transfer scales with amount/diversity of robot pretraining data. — [arXiv](https://arxiv.org/abs/2512.22414)
- **PhysBrain** [V-snippet] — arXiv 2512.16793 (Dec 2025): egocentric human video as a bridge from VLMs to VLA control. — [arXiv](https://arxiv.org/html/2512.16793v2)

**2026**

- **EgoScale: Scaling Dexterous Manipulation with Diverse Egocentric Human Data** [V] — arXiv 2602.16710 (Feb 2026; NVIDIA [?]). Flow-based VLA pretrained on 20,854 h of action-labeled egocentric human video (wrist motion + retargeted hand actions), then small aligned human-robot mid-training; reports a log-linear scaling law between human data scale and validation loss. — [arXiv](https://arxiv.org/html/2602.16710v1)
- **EgoVerse** — arXiv 2604.07607 (2026), cited by the Robotizing paper; details not checked [?]. — [arXiv](https://arxiv.org/abs/2604.07607)
- **HumanEgo: Zero-Shot Robot Learning from Minutes of Human Egocentric Videos** [V] — Zhi (Leo) Wang, Botao He, Kelin Yu, Seungjae Lee, Ruohan Gao, Furong Huang, Yiannis Aloimonos (U. Maryland); arXiv 2605.24934 (May 2026). Sensors: Aria Gen1 (RGB + stereo mono SLAM + IMU, no depth); robot: two Trossen WidowX AI arms, one top RealSense D405 as only observation. Retargeting: gripper position = thumb-index fingertip midpoint; orientation via Gram-Schmidt frame on MCP joints (avoids pinch degeneracy); gripper open/close from normalized thumb-index distance (binarized). Arm inpainting + virtual gripper rendering. Results: 4 bimanual tasks, 92.5% avg with 30 min human video/task (75% with 15 min); five human-video baselines 1.9-45%; ACT on 30 min teleop 51.2%. Key ablation: monocular hand estimators collapse—WiLoR <=45%, HaMeR 32.5%, **MediaPipe 0%** vs Aria MPS 95%; monocular trackers show 5-11 cm systematic depth offset. Visual-gap reduction alone gives modest gains (raw human RGB 7.5% -> keypoint render + arm inpaint 20% -> robot RGB 32.5%). — [arXiv](https://arxiv.org/abs/2605.24934)
- **HumanScale: Egocentric Human Video Can Outperform ...** — arXiv 2606.20521 (2026); title truncated in search, content not checked [?]. — [arXiv](https://arxiv.org/pdf/2606.20521)
- **Ego2Robot: Scalable Robot Data Synthesis from Egocentric Human Data** [V-snippet] — arXiv 2608.02580: egocentric hand poses -> robot EE trajectories, visual alignment, quality curation, plus *robot base-pose search* since human trajectories have no base reference. — [arXiv](https://arxiv.org/html/2608.02580v1)
- **LD4WAM: Learning Latent Dynamics from Human Videos for World Action Models** [V-snippet] — arXiv 2608.22403: learns latent dynamics from human video instead of retargeting actions. — [arXiv](https://arxiv.org/pdf/2608.22403)
- **Robotizing Human Videos with Physically Consistent Interactions** [V] — Ching-Lam Cheng, Shengfeng He, Bin Zhu (Singapore Management University); arXiv 2610.06137 (Oct 2026). Real setup: Franka FR3 + **single RealSense D435if** (closest to user's sensor). Method: hand/object masks (VISOR, CaRe-Ego) -> LatentAct per-vertex contact map on MANO -> split thumb/non-thumb contacts, normal filtering, temporal smoothing -> two grasp points for a parallel jaw; E2FGVI inpainting; depth predicted on inpainted frame for depth-aware compositing (gripper hidden where scene is nearer). Results (sim, DP-ViT ID/OOD): baseline 42.25/16.50, Masquerade 65.50/23.50, ours 68.00/45.75; real-world gains small (e.g., sponge OOD 8/10 vs Masquerade 7/10; box tasks 4/10 and 2/10, limited by single-camera depth ambiguity). — [arXiv](https://arxiv.org/html/2610.06137v1)
- **Generative Neural Retargeting for Human-to-Robot Dexterous Manipulation** [V-snippet] — arXiv 2610.12440: physics-based (not IK) retargeting to five-finger hands from egocentric video + mocap. — [arXiv](https://arxiv.org/html/2610.12440)
- **Surveys (2026)**: "Robot Learning from Human Videos: A Survey" arXiv 2604.27621 — [arXiv](https://arxiv.org/html/2604.27621v1); "From Human Videos to Robot Manipulation: A Survey on Scalable VLA Learning with Human-Centric Data" arXiv 2606.00054 — [arXiv](https://arxiv.org/html/2606.00054v1).

**Datasets used for robot learning (not methods)** [K unless noted]
- Ego4D (arXiv 2110.07058, CVPR 2022), Ego-Exo4D (arXiv 2311.18259, CVPR 2024), HOT3D (Meta, arXiv 2406.09598, Aria + Quest 3 with mocap-grade 3D hand/object poses), EPIC-Kitchens (used by VideoDex, ZeroMimic, Robotizing [V]), HOI4D (RGB-D; used by General Flow [K] and EgoVLA [V]), TACO, HoloAssist (EgoVLA [V]), EgoDex [V], PH2D [V]. EgoDex authors note Ego4D lacks native hand-pose annotations and is not manipulation-focused [V: [arXiv](https://arxiv.org/pdf/2505.11709v2)].
- Other related, from prior knowledge, not re-verified: OKAMI (UT Austin, arXiv 2410.11792, humanoid imitation from a single RGB-D human video), Point Policy (NYU, arXiv 2502.20391, keypoint-based policy from human videos), X-Sim (Cornell, real-to-sim-to-real from human video, arXiv 2505.07096 [?]), Being-H0 (arXiv 2507.15597 [?]), VITRA (Microsoft, arXiv 2510.21571 [?]).

### Inferences
- Relevance ranking for the user's D435i + MediaPipe + bimanual parallel-gripper setup: (1) Phantom / Masquerade / HumanEgo / Robotizing (hand-pose -> parallel-gripper retargeting + robot overlay; HumanEgo is bimanual and gives an explicit gripper-frame recipe; Robotizing uses a D435if), (2) MimicPlay / EgoMimic (human video for plans + co-training with the user's existing teleop data), (3) flow/track methods (General Flow, Im2Flow2Act, ATM) for object-part motion in assembly, (4) VLA-scale pretraining (EgoVLA, EgoScale, pi0.5) only if using a pretrained VLA.
- For IKEA assembly (insertion, screwing dowels, holding parts bimanually), the 2025-2026 consensus that human data works best as **co-training** with some robot teleop data (EgoMimic, Phantom 80% vs 0%, DexWild 68.5% vs 22%, MotionTrans, pi0.5) suggests the user should keep teleop and add human video, not replace teleop.

### Gaps
- No public information found on "Motomind Milly" arms.
- No paper found that targets IKEA furniture assembly specifically from human videos to robot policy (IKEA ASM [K, arXiv 2007.00394] is a human-activity dataset, not robot data).
- Exact venues for AR2-D2, R+X, ZeroMimic, HAT not confirmed from primary proceedings in this session.
- HumanScale (2606.20521) and EgoVerse (2604.07607) content not checked.

---

## Q2. How do methods handle the embodiment gap (hand vs gripper)?

### Takeaway
Four families: (a) explicit kinematic retargeting of wrist/fingertips to EE pose + gripper width; (b) visual gap closing by inpainting the hand and overlaying a rendered robot (Phantom, Masquerade, HumanEgo, Robotizing) or AR overlay at capture time (AR2-D2); (c) embodiment-agnostic intermediate representations—3D points/keypoints (EgoZero, R+X/KAT, DexCap point clouds), 2D point tracks (ATM, Track2Act), 3D object flow (General Flow, Im2Flow2Act); (d) shared latent/unified action spaces learned at scale (HAT, EgoVLA MANO+wrist, EgoScale, pi0.5 emergent alignment, LD4WAM latent dynamics). 2026 work argues visual overlay alone is insufficient; interaction geometry (contacts) matters.

### Cited Findings
- Phantom: hand pose -> robot action; inpaint hand + overlay virtual robot — [arXiv](https://arxiv.org/abs/2503.00779)
- Masquerade: inpaint arms + overlay rendered bimanual robot tracking recovered EE trajectories; overlay and co-training both indispensable — [arXiv](https://arxiv.org/abs/2508.09976)
- HumanEgo parallel-gripper retargeting: position = thumb-index midpoint; orientation = Gram-Schmidt frame on MCP joints (avoids degeneracy in pinch); grasp = normalized thumb-index distance, binarized; "kinematic latching" rigidly attaches object pose to hand after grasp onset to handle occlusion — [arXiv](https://arxiv.org/abs/2605.24934)
- HumanEgo ablation: visual-gap reduction alone yields modest gains (7.5% -> 20% -> 32.5%) — [arXiv](https://arxiv.org/abs/2605.24934)
- Robotizing Human Videos: hand-pose-only retargeting can give grasps kinematically plausible but inconsistent with the human grasp; naive overlay ignores scene geometry/occlusion; proposes contact-map-based two-point grasp + depth-aware compositing — [arXiv](https://arxiv.org/html/2610.06137v1)
- Ego2Robot: needs a robot base pose search because human hand trajectories have no base reference (reachability) — [arXiv](https://arxiv.org/html/2608.02580v1)
- EgoZero: shared 3D point representation (object points triangulated + hand action points) — [arXiv](https://arxiv.org/abs/2505.20290)
- R+X: 3D keypoints + hand-joint trajectories as in-context tokens for KAT — [arXiv](https://arxiv.org/abs/2407.12957)
- Im2Flow2Act: object flow as interface; policy from simulated robot play — [arXiv](https://arxiv.org/abs/2407.15208)
- Track2Act: 2D tracks -> rigid object transforms -> EE poses + residual correction policy — [arXiv](https://arxiv.org/abs/2405.01527)
- EgoVLA: wrist pose + MANO params unified action space -> IK + hand retargeting — [project](https://rchalyang.github.io/EgoVLA)
- HAT: human as another humanoid embodiment; differentiable retargeting — [arXiv](https://arxiv.org/abs/2503.13441)
- EgoScale: wrist motion + retargeted hand actions, then aligned human-robot mid-training — [arXiv](https://arxiv.org/html/2602.16710v1)
- Generative Neural Retargeting: physics-based retargeting instead of IK, which authors say worsens infeasibility — [arXiv](https://arxiv.org/html/2610.12440)
- 2026 survey taxonomy: latent action abstraction, predictive world modeling, explicit 2D cues, explicit 3D structure; head-mounted viewpoint shifts/occlusions are extra mismatch beyond kinematics — [arXiv](https://arxiv.org/html/2606.00054v1)
- AR2-D2: AR-projected gripper at capture time — [arXiv](https://arxiv.org/abs/2306.13818)

### Inferences
- For PiPER parallel grippers, the HumanEgo recipe (thumb-index midpoint + MCP-based frame + aperture threshold) is directly implementable on MediaPipe's 21 landmarks (indices 4, 8 for tips; 5, 9, 13, 17 MCPs), but the orientation will only be as good as MediaPipe's 3D landmark accuracy (see Q4).
- For bimanual IKEA tasks, the base-pose/reachability issue (Ego2Robot) is concrete: human arm reach and shoulder width differ from PiPER/Milly mounting geometry; a reachability/IK feasibility filter should be added to any retargeting pipeline.

### Gaps
- Few papers quantify retargeting orientation error (degrees) directly; most report only downstream task success.

---

## Q3. What sensors are used and what accuracy/success rates are reported?

### Takeaway
Most successful 2024-2026 zero/low-robot-data systems use sensors that give metric 3D hand pose: Project Aria (EgoMimic, EgoZero, HumanEgo), Apple Vision Pro / VR headsets (EgoDex, HAT/PH2D, MotionTrans with Quest 3 + ZED2), wearable RGB-D + gloves (DexCap, DexWild), or fixed RGB-D (Phantom; Robotizing with D435if). Monocular-RGB web video (VideoDex, ZeroMimic, Masquerade, Track2Act) is used for priors/pretraining, typically with some robot data. Reported success: 70-92% zero-shot on tabletop tasks (EgoZero ~70%, ZeroMimic 71%, Phantom up to 92%, HumanEgo 92.5%, Im2Flow2Act 81%), 68.5% in-the-wild with co-training (DexWild).

### Cited Findings
| Paper | Sensor(s) | Robot | Headline result | Source |
|---|---|---|---|---|
| DexCap | chest RGB-D LiDAR + 3 SLAM tracking cams + mocap gloves | LEAP hand [K] | 6 tasks; 3x faster than teleop; no force | [arXiv](https://arxiv.org/abs/2403.07788) |
| EgoMimic | Project Aria | low-cost bimanual | up to 200% relative improvement | [arXiv](https://arxiv.org/abs/2410.24221) |
| Phantom | third-person RGB-D [K] | Franka, Kinova Gen3 | up to 92% zero-shot; 80% vs 0% new scene | [arXiv](https://arxiv.org/abs/2503.00779) |
| ZeroMimic | EPIC-Kitchens monocular | real + sim | 71.0% real / 73.8% sim, 9 skills | [arXiv](https://arxiv.org/abs/2503.23877) |
| HAT / PH2D | consumer VR hand tracking | humanoids | 26,824 human demos | [arXiv](https://arxiv.org/abs/2503.13441) |
| EgoZero | Aria | Franka | ~70% zero-shot, 7 tasks | [arXiv](https://arxiv.org/abs/2505.20290) |
| DexWild | glove + palm cams + ArUco wrist tracking | dexterous hands | 68.5% unseen env vs 22.0% robot-only | [RSS](https://roboticsproceedings.org/rss21/p075.html) |
| EgoDex | Apple Vision Pro | (benchmark) | 829 h, 338K demos | [arXiv](https://arxiv.org/abs/2505.11709) |
| MotionTrans | Quest 3 + ZED2 (secondary) | Franka + dex hand | up to +40% few-shot (secondary) | [arXiv](https://arxiv.org/abs/2509.17759) |
| Im2Flow2Act | human RGB video + sim play | real arm | 81% avg, 4 tasks | [arXiv](https://arxiv.org/abs/2407.15208) |
| HumanEgo | Aria Gen1 (no depth) | 2x WidowX AI + D405 | 92.5% (30 min/task) | [arXiv](https://arxiv.org/abs/2605.24934) |
| Robotizing | EPIC + single D435if (real) | Franka FR3 | sim OOD 45.75 vs 23.50 (Masquerade) | [arXiv](https://arxiv.org/html/2610.06137v1) |
| pi0.5 H2R | egocentric human data | PI robots | ~2x on target tasks | [arXiv](https://arxiv.org/abs/2512.22414) |

### Inferences
- The user's D435i provides metric depth, which in principle addresses the monocular depth-scale problem that destroyed MediaPipe performance in HumanEgo's ablation; but D435i depth at a fingertip pixel often lands on the occluding finger/back of hand or object surface, so per-keypoint depth sampling needs robust filtering (median over neighborhood, rejection of depth jumps) or a model-fitting step (MANO/WiLoR/HaMeR fit aligned to the depth point cloud).
- Third-person fixed RGB-D (Phantom-style) is a validated configuration; bimanual third-person overlay is shown in Masquerade (from internet video).

### Gaps
- No paper found reporting a pipeline specifically of MediaPipe + RealSense D435i -> robot policy with quantitative results; the closest evidence is HumanEgo's negative MediaPipe ablation (monocular) and Robotizing's single-D435if real-world test.

---

## Q4. Known failure modes (depth scale, orientation, occlusion, missing contact/force)

### Takeaway
The dominant failure modes are (1) monocular depth-scale error (5-11 cm systematic offset; MediaPipe 0% success in HumanEgo), (2) jittery/missing hand detections, especially under occlusion during grasp and fast motion, (3) retargeted grasps that are kinematically plausible but inconsistent with true contacts, plus overlay occlusion violations, (4) missing force/tactile information, and (5) cascading errors across chained perception modules, with precision plateauing around ~1 cm.

### Cited Findings
- Monocular trackers produce 5-11 cm systematic depth offset; real-world success falls from 95% (Aria MPS) to <=45% WiLoR, 32.5% HaMeR, 0% MediaPipe — [HumanEgo](https://arxiv.org/abs/2605.24934)
- Jittery/missing hand detections teach inconsistent actions; chained off-the-shelf modules compound failures; few-shot precision plateau ~1 cm; per-frame (non-real-time) object detection limits dynamic / in-hand tasks — [HumanEgo](https://arxiv.org/abs/2605.24934)
- Hand occludes object during grasp, handled by "kinematic latching" — [HumanEgo](https://arxiv.org/abs/2605.24934)
- Masquerade-style grippers can miss demonstrated contacts and violate scene occlusions; hand-pose-only retargeting gives grasps inconsistent with human grasp; single-camera depth ambiguity limited the real-world box grasp — [Robotizing](https://arxiv.org/html/2610.06137v1)
- EgoDex tracking may be inaccurate under heavy occlusion or fast motion; mostly tabletop — [Emergent Mind summary](https://www.emergentmind.com/papers/2505.11709.md)
- DexCap captures only 3D observations and motion, no force sensing — [DexCap search summary/arXiv](https://arxiv.org/abs/2403.07788)
- Masquerade lists future work: better overlays, egocentric camera motion, more expressive retargeting to dexterous grippers — [arXiv](https://arxiv.org/abs/2508.09976)
- IK-based retargeting worsens infeasibility under the embodiment gap (motivating physics-based retargeting) — [Generative Neural Retargeting](https://arxiv.org/html/2610.12440)
- Head-mounted viewpoint shifts and occlusions as additional mismatch — [2026 survey](https://arxiv.org/html/2606.00054v1)

### Inferences
- For IKEA assembly, failure modes (3)-(4) dominate: dowel insertion, cam-lock turning, and holding a panel while the other arm inserts require force/compliance that human video does not record; human video is best used for approach/transport/bimanual coordination phases, with teleop (or impedance control/force feedback) for contact phases.
- Hand orientation from MediaPipe is the weakest component for a 6-DoF gripper pose: its z-coordinates are relative/weak; computing the frame from MCP joints (HumanEgo) and lifting with D435i depth, then smoothing (e.g., One-Euro/Kalman), is the practical mitigation.

### Gaps
- No found paper quantifies wrist orientation error in degrees for MediaPipe vs. RGB-D-lifted keypoints in a robot-learning context.
- Little quantitative literature on how contact-force absence affects success for assembly-type tasks specifically.

---

## Q5. Trends for 2025-2026

### Takeaway
(1) Scaling egocentric human data as VLA pretraining (EgoDex 829 h -> EgoScale 20,854 h with a log-linear scaling law; pi0.5 emergent human-to-robot transfer); (2) co-training rather than pure replacement of robot data; (3) "robotization" of human videos via inpainting/overlay, now moving to physically consistent contacts and depth-aware compositing; (4) wearable metric 3D capture (Aria, Vision Pro, Quest) as the de facto sensor, with monocular RGB recognized as insufficient for zero-shot; (5) bimanual and humanoid targets (Masquerade, HumanEgo, HAT, EgoVLA); (6) latent-dynamics/world-model alternatives to explicit retargeting (LD4WAM); (7) survey consolidation (two 2026 surveys).

### Cited Findings
- EgoScale: 20,854 h, log-linear scaling law, two-stage human pretrain + human-robot mid-training — [arXiv](https://arxiv.org/html/2602.16710v1)
- pi0.5: human-to-robot transfer emerges from diverse VLA pretraining; ~2x on target tasks; scales with robot pretraining diversity — [arXiv](https://arxiv.org/abs/2512.22414)
- Co-training gains: Phantom 0% -> 80% new scene; DexWild 68.5% vs 22%; EgoMimic up to 200%; MotionTrans up to +40% — [Phantom](https://arxiv.org/abs/2503.00779), [DexWild](https://arxiv.org/abs/2505.07813), [EgoMimic](https://arxiv.org/abs/2410.24221), [MotionTrans](https://arxiv.org/abs/2509.17759)
- Physically consistent robotization (contact + depth-aware compositing) — [Robotizing](https://arxiv.org/html/2610.06137v1); data synthesis with quality curation and base-pose search — [Ego2Robot](https://arxiv.org/html/2608.02580v1)
- Minutes-scale zero-shot bimanual learning from Aria (92.5% with 30 min) — [HumanEgo](https://arxiv.org/abs/2605.24934)
- Latent dynamics instead of retargeting — [LD4WAM](https://arxiv.org/pdf/2608.22403)
- Physics-based dexterous retargeting — [arXiv](https://arxiv.org/html/2610.12440)
- Surveys — [2604.27621](https://arxiv.org/html/2604.27621v1), [2606.00054](https://arxiv.org/html/2606.00054v1)

### Inferences
- Practical path for the user: keep D435i+MediaPipe bimanual teleop as robot data; additionally record human-only demos with the same D435i, convert with (MCP-frame + depth-lifted) gripper retargeting, optionally inpaint + overlay PiPER renders (Phantom/Masquerade style), and co-train; consider a better hand estimator (WiLoR/HaMeR fitted to D435i depth) or a wearable (Aria / Quest 3 / Vision Pro) if zero-shot is the goal, given HumanEgo's MediaPipe result.

### Gaps
- Most 2026 items are arXiv preprints; peer-review status and reproducibility not established.
- Claims on HumanScale (2606.20521) not checked.
