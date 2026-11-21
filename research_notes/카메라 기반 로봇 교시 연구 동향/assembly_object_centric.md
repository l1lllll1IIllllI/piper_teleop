# Robot Furniture / Contact-Rich Assembly from Human Demonstration, and Object-Centric Demonstration Transfer (2019–2026)

Context for the reader: the target user teaches bimanually from cameras (RealSense D435i + MediaPipe hands) on an AgileX PiPER + Motomind Milly setup, for IKEA-style assembly such as the Lack table. "Relevance" notes are written for that setup.

Verification legend:
- **[V]**: existence and key facts were checked against a primary or near-primary source in this research session.
- **[K]**: well-known paper, with title, ID and venue taken from prior knowledge and not re-fetched this session. The IDs are high-confidence, but numeric details should be spot-checked before final citation.
- **[S]**: seen only as a search-result title or snippet (mostly 2026 preprints). It exists on arXiv, but the content is unverified.

---

## Q1. Datasets and benchmarks: what annotations they provide, and how usable they are for robot teaching

### Takeaway
No existing dataset gives everything needed for camera-based robot teaching of furniture assembly: human hand pose, 6-DoF part poses in a metric frame, contact/force, and step labels, all on real IKEA furniture. Each covers part of it:
- IKEA ASM, Assembly101/AssemblyHands and HA-ViD give human video with actions and hand or body pose.
- IKEA-Manual and IKEA Video Manuals give part meshes, manual steps and 6-DoF part poses. IKEA Video Manuals is the only one aligned to real assembly videos, but those are monocular internet videos.
- FurnitureBench and REASSEMBLE give robot-side teleop demos with proprioception, with AprilTag part poses (FurnitureBench) or force/torque (REASSEMBLE).

For a robot-teaching pipeline, the most reusable assets are the part meshes and assembly graphs (IKEA-Manual), the 6-DoF part-pose annotation protocol (IKEA Video Manuals) and the FurnitureBench task and hardware protocol. The human-video datasets are mainly useful for step segmentation and for pretraining hand and object trackers.

### Cited Findings

**IKEA ASM [K]**
- Ben-Shabat, Yu, Saleh, Campbell, Rodriguez-Opazo, Li, Gould (ANU / Australian Centre for Robotic Vision), WACV 2021, arXiv 2007.00394. [arXiv](https://arxiv.org/abs/2007.00394)
- Content: multi-view RGB-D video of people assembling 4 IKEA furniture types, with roughly 371 assemblies and about 3M frames.
- Sensors: three Kinect v2 views.
- Annotations: atomic action labels, object segmentation and tracking of furniture parts, and 2D/3D human body pose.
- Gaps for robot teaching: no 6-DoF part poses and no hand articulation.
- Relevance: best used for action and step segmentation of furniture assembly. It is not usable for metric trajectory transfer.

**IKEA-Manual [K]**
- Ruocheng Wang, Yunzhi Zhang, Jiayuan Mao, Ran Zhang, Chin-Yi Cheng, Jiajun Wu (Stanford / Autodesk), NeurIPS 2022 Datasets & Benchmarks, arXiv 2302.01881. [arXiv](https://arxiv.org/abs/2302.01881)
- Content: 102 IKEA objects paired with 3D part models, hierarchical assembly plans, manual-image segmentation, and 2D–3D part correspondences from the manuals.
- Gaps: no human or robot motion.
- Relevance: a source of CAD part meshes and assembly graphs. Those meshes are what a FoundationPose-style model-based tracker needs. Check whether the Lack table is included before relying on it (not verified).

**IKEA Video Manuals [V]**
- Paper: "IKEA Manuals at Work: 4D Grounding of Assembly Instructions on Internet Videos". Yunong Liu et al. (Jiajun Wu group, Stanford), NeurIPS 2024 Datasets & Benchmarks, arXiv 2411.11409. [NeurIPS proceedings](https://proceedings.neurips.cc/paper_files/paper/2024/hash/936c72edff325b2ad5eda320e916487f-Abstract-Datasets_and_Benchmarks_Track.html), [arXiv](https://arxiv.org/abs/2411.11409v1)
- Scale: 34,441 annotated frames from 98 internet assembly videos, covering 6 furniture categories. [NeurIPS proceedings](https://proceedings.neurips.cc/paper_files/paper/2024/hash/936c72edff325b2ad5eda320e916487f-Abstract-Datasets_and_Benchmarks_Track.html)
- Annotations: 6-DoF part poses and segmentation masks over time. The NeurIPS slides report 1,120 fine-grained substeps aligned to 137 manual steps. [NeurIPS slides](https://neurips.cc/media/neurips-2024/Slides/97790.pdf)
- Benchmark tasks: assembly plan generation, part-conditioned segmentation, part-conditioned pose estimation, video object segmentation, and furniture assembly from video manuals. Occlusion, viewpoint variation and long sequences are the stated difficulties. [arXiv](https://arxiv.org/abs/2411.11409v1)
- Relevance: the closest public data to "object-centric furniture-assembly demonstrations", because it pairs part 6-DoF trajectories with step labels. Poses come from monocular internet video, so metric scale and accuracy are limited, and there is no hand pose. It is a good benchmark for testing whether a part tracker survives hand occlusion during assembly.

**IKEA Furniture Assembly Environment [K] / [V]**
- Youngwoon Lee, Edward S. Hu, Joseph J. Lim (USC CLVR), ICRA 2021, arXiv 1911.07246. [arXiv](https://arxiv.org/abs/1911.07246)
- Content: a MuJoCo/Unity simulator with 80+ furniture models, multiple robots and randomization [K].
- The environment includes a TABLE_LACK task. Lee et al.'s adversarial skill chaining paper (CoRL 2021, arXiv 2111.07999) used it with a 7-DoF Sawyer, with 200 scripted demos per part assembly. [arXiv 2111.07999](https://arxiv.org/pdf/2111.07999)
- Relevance: an existing simulated Lack table for prototyping skill chaining. Its parts snap together (simplified connectors), so it does not model the real screw-in leg contact.

**FurnitureBench / FurnitureSim [V]**
- Minho Heo, Youngwoon Lee, Doohyun Lee, Joseph J. Lim (KAIST), RSS 2023, arXiv 2305.12821. [arXiv](https://arxiv.org/abs/2305.12821)
- Content: 3D-printable furniture with "200+ hours of pre-collected data (5000+ demonstrations)". [arXiv](https://arxiv.org/abs/2305.12821)
- A proceedings snippet reports 219 hours of teleop from two operators across eight furniture models. [RSS proceedings](https://www.roboticsproceedings.org/rss19/p041.pdf)
- Hardware [K]: Franka Panda with an Oculus/VR teleop interface, a wrist RealSense plus front and rear RealSense D435 cameras, and AprilTags on parts for pose and reward.
- Benchmark finding: offline RL and IL baselines are far from solving the real tasks. [arXiv](https://arxiv.org/abs/2305.12821)
- Relevance: the de facto real-world furniture benchmark. Its "one_leg" and square-table tasks are structurally similar to a Lack table (leg screwed into a top), and it uses the same D435 family as the user. It provides robot teleop data, not human-hand demos.

**Assembly101 and AssemblyHands [K]**
- Assembly101: Sener et al. (Meta Reality Labs / NUS), CVPR 2022, arXiv 2203.14712. [arXiv](https://arxiv.org/abs/2203.14712)
  - Content: 4,321 videos of people assembling and disassembling take-apart toy vehicles.
  - Sensors: 12 synchronized views (8 static and 4 egocentric).
  - Annotations: fine-grained and coarse action labels, plus 3D hand poses.
- AssemblyHands: Ohkawa et al., CVPR 2023, arXiv 2304.12301. Adds accurate 3D hand-pose annotation for egocentric assembly. [arXiv](https://arxiv.org/abs/2304.12301)
- Relevance: good for benchmarking hand-pose accuracy under heavy hand-object occlusion, which is exactly where MediaPipe degrades. There are no object 6-DoF poses.

**HA-ViD [K]**
- Zheng et al., NeurIPS 2023 Datasets & Benchmarks, arXiv 2307.05721. [arXiv](https://arxiv.org/abs/2307.05721)
- Content: a human assembly video dataset on a generic assembly box with industrial-style parts.
- Sensors: multi-view RGB-D (Azure Kinect).
- Annotations: action, subtask, tool and collaboration labels, including two-handed collaboration.
- Relevance: useful for bimanual action-structure modeling. There are no metric object poses.

**HOI4D [K]**
- Yunze Liu et al. (Tsinghua), CVPR 2022, arXiv 2203.01577. [arXiv](https://arxiv.org/abs/2203.01577)
- Content: about 2.4M egocentric RGB-D frames from about 4,000 sequences covering 800 object instances in 16 categories.
- Annotations: panoptic segmentation, 3D hand pose (MANO), and category-level object 6-DoF pose and motion.
- Gaps: single-hand, everyday objects, no assembly.
- Relevance: pretraining data for hand-object pose estimators.

**REASSEMBLE [V]**
- Content: a multimodal dataset for contact-rich robotic assembly and disassembly (arXiv 2502.05086, Feb 2025), with force/torque and multi-view RGB.
- Source of demonstrations: not clear from the snippet; it appears to be robot-side. [arXiv](https://arxiv.org/html/2502.05086v1)
- Relevance: one of the few datasets with F/T signals during insertion. It uses NIST-board-style parts, not furniture.

**ARMBench [V]: not an assembly dataset**
- Mitash et al. (Amazon), arXiv 2303.16382, ICRA 2023. Warehouse pick-and-place: 235K+ picks of 190K+ objects, with segmentation, identification and defect-detection tasks. [arXiv](https://arxiv.org/pdf/2303.16382), [Amazon Science](https://www.amazon.science/publications/armbench-an-object-centric-benchmark-dataset-for-robotic-manipulation)
- It is "object-centric" in name only; it has no relevance to assembly.

**Other relevant hand-object datasets [K]**
- ARCTIC (bimanual dexterous manipulation of articulated objects, CVPR 2023, arXiv 2204.13662). [arXiv](https://arxiv.org/abs/2204.13662)
- HOT3D (Meta, egocentric hand plus object 6-DoF tracking, arXiv 2411.19167). [arXiv](https://arxiv.org/abs/2411.19167)
- Both give bimanual hand and object-pose ground truth for evaluating trackers, but neither involves assembly.

### Inferences
- For a Lack table, nothing public offers matched human-hand plus part-pose demos. The user will likely have to create their own small dataset: D435i RGB-D, MediaPipe hands, plus a FoundationPose (or AprilTag) track of the tabletop and each leg. IKEA Video Manuals is the closest precedent for the annotation format.
- FurnitureBench's choice of AprilTags on parts is a pragmatic precedent. When part pose matters more than hand pose, tagging parts removes the hardest perception problem.

### Gaps
- Could not confirm whether IKEA-Manual or IKEA Video Manuals contain the Lack table specifically.
- Found no dedicated 2025–2026 public dataset of real bimanual human-hand demonstrations of furniture assembly with metric object poses. One search surfaced only FurnitureVLA (sim plus VR teleop) and REASSEMBLE (robot-side).
- REASSEMBLE's demonstration source and sensor list were not confirmed in detail.

---

## Q2. Robot furniture assembly systems (classical to VLA)

### Takeaway
Real-robot IKEA assembly has moved through four stages:
1. Scripted multi-robot or planner systems (IkeaBot 2013; Suárez-Ruiz 2018, a scripted IKEA chair with F/T sensing).
2. IL or RL on simplified, 3D-printed furniture (FurnitureBench, JUICER, ResiP).
3. Hierarchical or VLM-planned pipelines that read IKEA manuals and estimate part poses (Manual2Skill, RSS 2025; ARCH, CoRL 2025).
4. 2026 bimanual VLAs with progress estimation (FurnitureVLA).

Fully learned, long-horizon, bimanual real-IKEA assembly is still not robustly solved. The systems that work on real IKEA pieces still use explicit 6D pose estimation plus motion planning, or specialized insertion controllers, for the contact phases.

### Cited Findings

**Classical systems**
- **IkeaBot [V]**: Knepper et al. (MIT), ICRA 2013. Two KUKA youBots assembled an IKEA LACK table from CAD-derived plans, with cooperative leg screwing; the software handled only the LACK table. [element14 summary](https://community.element14.com/technologies/robotics/b/blog/posts/ikeabot-robots-build-easy-to-assemble-furniture), [paper PDF](https://typeset.io/pdf/ikeabot-an-autonomous-multi-robot-coordinated-furniture-4al9xaf973.pdf)
  - Relevance: the direct ancestor of "two arms screw Lack legs". The screwing problem is a rotate-while-pushing contact task.
- **Calinon group (IIT) [V]**: an early learning-from-demonstration robot that collaborates with a user on an IKEA table, with compliance learned from kinesthetic demonstrations. [video page](https://calinon.ch/video33.htm)
  - Relevance: shows the human-holds and robot-screws shared role, a plausible design for PiPER plus Milly.
- **"Can robots assemble an IKEA chair?" [K]**: Suárez-Ruiz, Zhou, Pham (NTU Singapore), Science Robotics 2018, DOI 10.1126/scirobotics.aat6385. [DOI](https://doi.org/10.1126/scirobotics.aat6385)
  - Hardware: two Denso VS-060 arms with parallel grippers and wrist 6-axis F/T sensors, plus an Ensenso 3D camera.
  - Behavior: scripted perception, planning and force-controlled pin insertion; the chair (STEFAN) frame was assembled in about 20 minutes.
  - Relevance: proves that force-controlled insertion with off-the-shelf arms works. It used no learning from demonstration.

**Assembly sequence planning and sim RL (NVIDIA / MIT)**
- **ASAP [K]**: Yunsheng Tian et al. (MIT CDFG / Autodesk), "Automated Sequence Planning for Complex Robotic Assembly with Physical Feasibility", ICRA 2024, arXiv 2309.16909. [arXiv](https://arxiv.org/abs/2309.16909)
  - Core idea: physics-based disassembly search gives a feasible assembly order and grasps.
  - Relevance: for a Lack table the sequence is trivial, but ASAP-style feasibility checks apply to larger furniture.
- **Factory [K]**: Narang et al. (NVIDIA), RSS 2022, arXiv 2205.03532. Fast contact simulation for nuts, bolts and pegs. [arXiv](https://arxiv.org/abs/2205.03532)
- **IndustReal [K]**: Tang et al. (NVIDIA), RSS 2023, arXiv 2305.17110. Sim-to-real RL for peg-in-hole and gear insertion, using SDF-based rewards and sampling-based curricula. [arXiv](https://arxiv.org/abs/2305.17110)
- **AutoMate [K]**: Tang et al. (NVIDIA / USC), RSS 2024, arXiv 2407.08028. Specialist and generalist assembly policies over about 100 diverse assembly geometries, with sim-to-real transfer. [arXiv](https://arxiv.org/abs/2407.08028)
- **SRSA [K]**: Guo et al. (NVIDIA), ICLR 2025, "Skill Retrieval and Adaptation for robotic assembly". arXiv 2503.04538 (ID not re-verified). [arXiv](https://arxiv.org/abs/2503.04538)
- Relevance of these NVIDIA works: they are the source of the "insertion is an RL primitive" component used later by ARCH.

**Imitation learning on FurnitureBench**
- **JUICER [V]**: Lars Ankile, Anthony Simeonov, Idan Shenfeld, Pulkit Agrawal (MIT Improbable AI / Harvard), IROS 2024, arXiv 2404.03729. [arXiv](https://arxiv.org/abs/2404.03729)
  - Targets a small-data regime of about 50 user-collected demos, using expressive (diffusion) policies plus dataset expansion and sim-based augmentation.
  - In sim it assembled up to 5 parts over about 2,500 timesteps from RGB, outperforming IL and augmentation baselines. [arXiv HTML](https://arxiv.org/html/2404.03729)
- **ResiP [V]**: Ankile et al., "From Imitation to Refinement — Residual RL for Precise Assembly", arXiv 2407.16677 (venue reported as ICRA 2025 [K], not verified).
  - Finding: BC performance plateaus on precision tasks because of distribution shift and open-loop action chunks.
  - Method: a frozen, chunked BC policy plus a closed-loop residual RL policy. [arXiv](https://arxiv.org/abs/2407.16677)
  - Relevance: directly applicable recipe of a coarse demo policy plus a residual corrector.

**Hierarchical and VLM-planned assembly**
- **ARCH [V]**: Jiankai Sun, Hui Li et al. (Stanford MSL, MIT, Michigan, Autodesk), CoRL 2025 (PMLR v305), arXiv 2409.16451. [PMLR](https://proceedings.mlr.press/v305/sun25b.html), [arXiv](https://arxiv.org/abs/2409.16451)
  - Method: a low-level library of parameterized primitives (grasp, insert), from RL and model-based controllers, plus a high-level IL policy trained from a handful of demos that picks primitives and their continuous parameters.
  - Results: three long-horizon tasks with 4–9 objects. The insertion RL was trained in sim and transferred zero-shot, and the system generalizes to unseen objects. [arXiv](https://arxiv.org/pdf/2409.16451)
  - Relevance: high. It shows that a few coarse demos can parameterize primitives while the precision comes from dedicated insertion skills, which fits the low-precision MediaPipe demo setting.
- **Manual2Skill [V]**: Chenrui Tie et al. (NUS and others), RSS 2025 (RSS XXI p150), arXiv 2502.10090. [arXiv](https://arxiv.org/abs/2502.10090v1), [RSS](https://roboticsproceedings.org/rss21/p150.html)
  - Pipeline: (1) a VLM reads IKEA manual images plus real-part photos and builds a hierarchical assembly graph, (2) a per-step 6D pose estimator gives target part poses, (3) motion planning executes on the robot arms.
  - Results: tested on 4 real IKEA items, extended to toy car axles and aircraft models. [arXiv HTML](https://arxiv.org/html/2502.10090v2)
  - Relevance: shows that object-centric targets (relative part poses) plus planning, not human motion, can drive real IKEA assembly. Human demos could supply the grasp and approach that manuals lack.

**Bimanual assembly and VLAs**
- **BiAssemble [V]**: "Learning Collaborative Affordance for Bimanual Geometric Assembly", arXiv 2506.06221 (ICML 2025 per [K]; venue not verified). [arXiv](https://arxiv.org/pdf/2506.06221)
  - Scope: bimanual affordance for fractured-part geometric reassembly, not furniture.
- **FurnitureVLA [V]**: Chenyang Ma, Yue Yang, Radu Corcodel, Siddarth Jain, Andrew Wu, Chiori Hori, Diego Romeres. Affiliation not shown on the abstract page; the author list suggests MERL. arXiv 2607.01212, July 2026. [arXiv](https://arxiv.org/abs/2607.01212)
  - Tasks: real-scale bimanual furniture assembly with up to 7 subtasks and 1,550 control steps, across 3 furniture types.
  - Data: expert demos generated in sim by motion planning, plus a single-operator VR teleop system for real data.
  - Method: a "progress-enhanced" VLA, finetuned on semantically grounded subtasks, jointly predicts actions and a continuous progress signal for automatic subtask switching.
  - Results: average sim success rises from 48% to 80% over baselines, with a further 21% gain from a design-factor study. On a real Kinova Gen3 there is only a 16% drop on the hardest task.
  - Relevance: the most direct 2026 precedent for bimanual furniture VLAs. Note that it uses VR teleop and sim, not human-video demos.
- **HIL-SERL [V]**: Jianlan Luo, Charles Xu, Jeffrey Wu, Sergey Levine (UC Berkeley), arXiv 2410.21845. [arXiv](https://arxiv.org/html/2410.21845v2)
  - Method: human demos plus online human corrections, using RLPD with a pretrained vision backbone.
  - Results: near-perfect success after 1–2.5 h of real training, on average 2x success and 1.8x faster than IL, with dual-arm image-based RL (e.g., timing belt assembly).
  - IKEA: found no IKEA furniture task in the search results. Earlier recollection of an "IKEA shelf" task is unconfirmed.
- **FMB [K]**: Jianlan Luo et al., "Functional Manipulation Benchmark", IJRR 2024, arXiv 2401.08553. [arXiv](https://arxiv.org/abs/2401.08553)
  - Content: 3D-printed peg and board multi-stage assembly with a large teleop dataset.

### Inferences
- A practical Lack table pipeline for PiPER plus Milly has three layers:
  1. Human video gives step segmentation and per-step object-relative goals (the leg's pose relative to the tabletop insert).
  2. A planner or IL policy moves the leg into a pre-insertion pose.
  3. A dedicated "screw-in" primitive does the contact phase: a compliant rotate-while-pressing motion, possibly with bimanual hold/rotate roles.

  This mirrors ARCH and Manual2Skill more than end-to-end VLAs.
- The Lack leg uses a double-ended screw that the leg is rotated onto. This is arguably easier than peg-in-hole (it self-aligns once threads engage) but needs many wrist rotations. PiPER's joint-6 range and torque should be checked (not verified here).

### Gaps
- Not verified: ResiP venue, BiAssemble venue, FurnitureVLA affiliation, and furniture types.
- Found no 2024–2026 paper that teaches real IKEA assembly purely from human-hand video. All real-IKEA systems found use manuals or CAD, teleop, or scripted primitives.
- No literature was found on AgileX PiPER or Motomind Milly assembly specifically.

---

## Q3. Object-centric transfer of human demonstrations (avoiding hand-pose errors)

### Takeaway
The dominant strategy for transferring human video is to discard most of the hand. Methods record what the object does relative to other objects, and re-solve robot grasps and motion at execution time. Three object representations are used:
- **6-DoF object or part pose trajectories**: DITTO, ORION, OKAMI, SPOT, ICLR-2025 internet-video tracking, and MimicGen-style subtask segments. These usually come from model-based trackers such as FoundationPose.
- **Keypoints or semantic correspondences**: kPAM.
- **Dense flow / 3D motion fields**: Im2Flow2Act, Track2Act, ATM, and the 2025 object-centric 3D motion field work.

The hand is used mainly for (i) temporal segmentation, i.e. when contact starts and ends, (ii) coarse grasp region, and (iii) occasionally retargeted wrist poses (OKAMI). This makes these methods robust to MediaPipe's depth and occlusion errors. The remaining weak point is object-pose accuracy during heavy hand occlusion.

### Cited Findings

**Pose-trajectory methods**
- **DITTO [V]**: Nick Heppert, Max Argus, Tim Welschehold, Thomas Brox, Abhinav Valada (Univ. Freiburg), IROS 2024, arXiv 2403.15203. [arXiv](https://arxiv.org/abs/2403.15203v2), [project](https://ditto.cs.uni-freiburg.de/)
  - Input: a single RGB-D human video.
  - Offline: segment the manipulated object and measure its motion relative to secondary objects (e.g., a container).
  - Online: re-detect objects, warp the relative trajectory to the new scene, then execute.
  - Evaluation: 10 tasks, including pick-place and articulated objects, plus real-robot tests. Code is GPLv3.
  - Relevance: high. Its "relative to the secondary object" formulation is exactly a leg pose relative to a tabletop hole.
- **ORION [V]**: Yifeng Zhu, Arisrei Lim, Peter Stone, Yuke Zhu (UT Austin RPL). arXiv 2405.20321 (May 2024; v2 in Sep 2025 adds RGB-only demos); journal version in Autonomous Robots 2026. [arXiv](https://arxiv.org/html/2405.20321v2), [UT RPL](https://rpl.cs.utexas.edu/publications/2026/05/01/zhu-auro26-orion/)
  - Method: from one human video, build a sequence of Open-World Object Graphs per keyframe (task-relevant objects plus hand info), then derive the policy.
  - Results: 74.4% average success across tasks and RGB-D/RGB demos, robust to background, viewpoint, layout and novel instances.
  - Relevance: keyframe object graphs naturally encode assembly subgoals. It is single-arm.
- **OKAMI [K]**: Jinhan Li, Yifeng Zhu et al. (UT Austin / NVIDIA), CoRL 2024, arXiv 2410.11792. [arXiv](https://arxiv.org/abs/2410.11792)
  - Method: object-aware retargeting from a single RGB-D human video to a humanoid (GR1). It tracks objects and uses SMPL-H body/hand reconstruction, retargets the arm motion relative to object locations, and is bimanual.
  - Relevance: the closest bimanual analog. It shows the hybrid of an object-anchored trajectory plus a retargeted hand.
- **SPOT [K] / [V]**: Cheng-Chun Hsu, Bowen Wen et al. (UT Austin / NVIDIA), arXiv 2411.00965, "SE(3) Pose Trajectory Diffusion for Object-Centric Manipulation". [ResearchGate](https://www.researchgate.net/publication/385528942_SPOT_SE3_Pose_Trajectory_Diffusion_for_Object-Centric_Manipulation), [arXiv](https://arxiv.org/abs/2411.00965)
  - Method: learns object pose trajectories (tracked with FoundationPose) rather than robot actions, which enables transfer from human video demos to the robot. Venue is reportedly ICRA 2025 (unverified).
- **6D Object Pose Tracking in Internet Videos [V]**: Ponimatkin et al., ICLR 2025.
  - Method: retrieve a mesh, track the 6D pose across frames, then optimize a Franka trajectory imitating the object's relative motion. [ICLR PDF](https://proceedings.iclr.cc/paper_files/paper/2025/file/50e13537f46656a94a7acaf022921385-Paper-Conference.pdf)
- **FoundationPose [K]**: Bowen Wen, Wei Yang, Jan Kautz, Stan Birchfield (NVIDIA), CVPR 2024, arXiv 2312.08344. [arXiv](https://arxiv.org/abs/2312.08344)
  - Content: unified model-based (CAD) or model-free (reference views) 6D pose estimation and tracking of novel objects from RGB-D.
  - Relevance: the de facto tracker for pose-based transfer. Lack parts are simple boxes with symmetry, so leg-axis symmetry and textureless surfaces are expected failure modes (inference).
- **MimicGen / DexMimicGen [K]**
  - MimicGen: Mandlekar et al. (NVIDIA), CoRL 2023, arXiv 2310.17596. Segments demos into object-centric subtasks and replays each segment transformed into the new object frame to generate data. [arXiv](https://arxiv.org/abs/2310.17596)
  - DexMimicGen: arXiv 2410.24185, ICRA 2025. Extends this to bimanual dexterous manipulation. [arXiv](https://arxiv.org/abs/2410.24185)
  - Relevance: object-frame segment transformation is the same math as hole-referenced trajectories, and can multiply a few human-derived demos.
- **Robot See Robot Do (RSRD) [K]**: Kerr et al. (UC Berkeley), CoRL 2024, arXiv 2409.18121. Builds a 4D part-level model of an articulated object from a monocular human video and plans bimanual robot motions to reproduce the part motion, not the hand motion. [arXiv](https://arxiv.org/abs/2409.18121)

**2025–2026 pose-based variants [S]**
These were seen as search results only; content is unverified.
- Trajectory-based Diffusion from One-shot Human Video (arXiv 2610.21792, uses FoundationPose). [arXiv](https://arxiv.org/html/2610.21792v1)
- From Pixel to Poses, P2P-T (arXiv 2609.35375, 6D tool poses via FoundationPose plus a pose world model). [arXiv](https://arxiv.org/html/2609.35375)
- FOCI Policy (arXiv 2609.08743, object-centric interactions for relational manipulation). [arXiv](https://arxiv.org/pdf/2609.08743)
- DexMan (arXiv 2510.08475, bimanual dexterous manipulation from human and generated videos). [arXiv](https://arxiv.org/pdf/2510.08475)

**Keypoint methods**
- **kPAM [K]**: Manuelli, Gao, Florence, Tedrake (MIT), ISRR 2019, arXiv 1903.06684. [arXiv](https://arxiv.org/abs/1903.06684)
  - Represents category-level tasks as semantic 3D keypoint constraints, e.g. a peg tip aligned to a hole axis, and solves for the target pose by optimization.
  - Relevance: ideal for "leg-screw axis colinear with insert axis, leg top touching table underside". Such constraints can be extracted from a human demo's final frame instead of a full trajectory.

**Flow and motion-field methods**
- **Im2Flow2Act [K]**: Mengda Xu et al. (Columbia / Stanford, Shuran Song lab), CoRL 2024, arXiv 2407.15208. [arXiv](https://arxiv.org/abs/2407.15208)
  - Method: generates object flow from human videos, then uses a flow-conditioned policy trained on sim play data.
  - Relevance: embodiment-agnostic, but too coarse for millimeter insertion.
- **Track2Act [K]**: Bharadhwaj et al., arXiv 2405.01527. Predicts point tracks from web videos and adds a residual policy. [arXiv](https://arxiv.org/abs/2405.01527)
- **ATM [K]**: Wen et al., RSS 2024, arXiv 2401.00025. Any-point trajectory modeling. [arXiv](https://arxiv.org/abs/2401.00025)
- **Object-centric 3D Motion Field [V]**: arXiv 2506.04227 (2025). Learns robot control from human videos via object 3D motion fields rather than explicit pose; better cross-embodiment transfer is claimed. [arXiv](https://arxiv.org/pdf/2506.04227)

**Hand-pose tools in the user's stack [K]**
- MediaPipe Hands: Zhang et al., arXiv 2006.10214. Gives 21 landmarks with only relative depth, so a metric 3D hand requires fusion with D435i depth, which is noisy at fingertips and during occlusion. [arXiv](https://arxiv.org/abs/2006.10214)
- HaMeR: Pavlakos et al., CVPR 2024, arXiv 2312.05251. A stronger MANO-based monocular hand reconstruction alternative. [arXiv](https://arxiv.org/abs/2312.05251)

### Inferences
- How object-centric methods avoid hand-pose errors:
  1. Express the trajectory as T_hole←part(t), computed from object trackers and not from the hand.
  2. Use the hand only to time-segment grasp, transport, align and insert phases, and to pick a grasp region.
  3. Re-plan robot grasps with a grasp planner or a fixed grasp per part.
  4. Execute T_world←part(t) = T_world←hole · T_hole←part(t) via the robot's grasp transform.

  Errors in MediaPipe depth then affect only grasp selection, not the insertion geometry.
- For Lack parts, consider fiducials (AprilTag on the leg end, as in FurnitureBench) as a fallback when FoundationPose struggles with textureless, symmetric boxes.
- For bimanual teaching, OKAMI and DexMimicGen suggest assigning roles per arm, such as "holder" (tabletop or stabilizer) and "actor" (leg rotation). Object-centric segments are then transformed per arm.

### Gaps
- OKAMI, Im2Flow2Act, SPOT, kPAM and FoundationPose details are from prior knowledge ([K]) and were not re-fetched this session.
- No quantitative comparison was found of hand-centric versus object-centric transfer on insertion-precision tasks.
- The 2026 [S] papers (TDV, P2P-T, FOCI, DexMan) were not verified beyond their titles and snippets.

---

## Q4. Achieving insertion precision after a coarse demonstration

### Takeaway
Across 2019–2026 the consensus is that demonstrations, especially human-video ones, provide coarse alignment (roughly cm-level) and a final precision layer does the rest. Five layers recur:
1. **Compliance or impedance control**, sometimes predicted per step by the policy (Adaptive Compliance Policy).
2. **Residual RL** on top of a BC or demo policy (Johannink 2019; ResiP; Track2Act's residual).
3. **Sim-trained RL insertion primitives** (IndustReal, AutoMate, used inside ARCH).
4. **Force- or tactile-aware policies**, including 2025–2026 force-VLAs (ForceVLA, FD-VLA, FM-VLA, FR-VLA, TacVLA, HapticVLA) and Reactive Diffusion Policy.
5. **Human-in-the-loop correction** (HIL-SERL) or shared autonomy.

### Cited Findings

**Residual RL and BC limits**
- **Residual RL for Robot Control [K]**: Johannink et al. (Siemens / Berkeley), ICRA 2019, arXiv 1812.03201. An RL residual on top of a hand-designed controller for block insertion. [arXiv](https://arxiv.org/abs/1812.03201)
- **ResiP [V]**: a closed-loop residual RL on a frozen chunked BC policy, addressing BC's precision plateau. [arXiv](https://arxiv.org/abs/2407.16677)
- **ARCH [V]**: a sim-trained insertion RL primitive transferred zero-shot, with IL only at the high level. [arXiv](https://arxiv.org/pdf/2409.16451)

**Human-in-the-loop RL**
- **HIL-SERL [V]**: human demos plus corrections with off-policy RL. It reaches near-perfect success in 1–2.5 h on precise tasks, including dual-arm ones. [arXiv](https://arxiv.org/html/2410.21845v2)

**Force-aware VLAs [V] / [S]**
- **ForceVLA** (arXiv 2505.22159, 2025): fuses 6-axis F/T into VLA action decoding and is evaluated on plug and USB insertion. [arXiv](https://arxiv.org/pdf/2505.22159)
- **FD-VLA** (arXiv 2602.02142, reportedly ICRA 2026): distills force awareness so that no physical F/T sensor is needed at inference. [arXiv](https://arxiv.org/abs/2602.02142)
- **FM-VLA** (arXiv 2607.18231): force-based memory, evaluated on 3 contact-rich bimanual tasks. [arXiv](https://arxiv.org/html/2607.18231v1)
- **FR-VLA** (arXiv 2610.25981): implicit force reasoning, with tasks including gear assembly, connector insertion, screw tightening and buckle insertion. [arXiv](https://arxiv.org/html/2610.25981)
- **TacVLA** (2603.12665) and **HapticVLA** (2603.15257) cover tactile fusion and tactile-free inference respectively. [TacVLA](https://arxiv.org/pdf/2603.12665), [HapticVLA](https://arxiv.org/html/2603.15257v1)
- **Survey**: "Learning Physical Interaction: A Survey of Tactile- and Force-aware Robot Learning" (arXiv 2608.07558, 2026) covers this area. [arXiv](https://arxiv.org/pdf/2608.07558)

**Compliance and reactive policies [K]**
- **Adaptive Compliance Policy**: Hou et al. (Stanford, Shuran Song lab), arXiv 2410.09309. The policy predicts a target pose plus a spatially varying stiffness from vision and force. [arXiv](https://arxiv.org/abs/2410.09309)
- **Reactive Diffusion Policy**: Xue et al., RSS 2025, arXiv 2503.02881. A slow-fast visual-tactile and force policy for contact-rich tasks. [arXiv](https://arxiv.org/abs/2503.02881)
- **ForceMimic**: arXiv 2410.07554. Force-centric imitation using a handheld force-capturing device. [arXiv](https://arxiv.org/abs/2410.07554)

**Kinesthetic compliance learning**
- **Calinon group [V]**: learned how much the robot should comply from multiple demos while collaborating with a human on an IKEA table. [Calinon](https://calinon.ch/video33.htm)
- **Suárez-Ruiz 2018 [K]**: used wrist F/T with force-controlled search and insertion for IKEA chair dowels. [DOI](https://doi.org/10.1126/scirobotics.aat6385)

### Inferences
- PiPER is a low-cost arm, likely without a wrist F/T sensor (not verified here), so the realistic options are:
  - (a) Joint-current-based force estimation, the FD-VLA idea of sensorless force.
  - (b) Passive compliance in the gripper or fixture.
  - (c) Spiral or wiggle search primitives.
  - (d) A residual RL trained in sim (IndustReal-style) for the screw-engagement phase.
- For a Lack leg, the "insertion" is thread engagement. A scripted primitive (press lightly, rotate, detect torque rise or loss of progress) may beat learned policies. Learning should focus on reaching a good pre-engagement pose, where object-centric demo transfer works well.

### Gaps
- No paper was found that quantifies how much precision a MediaPipe plus D435i demo yields. A cm-level error estimate is an inference, not a cited figure.
- Force-VLA 2026 results were not compared head to head, and individual numbers were not verified.
- Shared-autonomy papers specific to assembly were not searched in depth because of the tool budget.

---

## Q5. Trends and open problems for long-horizon, bimanual furniture assembly

### Takeaway
2023–2026 trends:
1. Move from simulated snap-fit environments (IKEA Furniture Env) to real reproducible benchmarks (FurnitureBench) and then to real IKEA items (Manual2Skill).
2. Hierarchical decomposition, with IL or VLM high-level planning and RL or model-based primitives (ARCH, Manual2Skill).
3. Object-centric demo representations replacing hand retargeting for human-video transfer (DITTO, ORION, SPOT, 2026 FoundationPose-based work).
4. Bimanual VLAs with progress or subtask awareness (FurnitureVLA, 2026).
5. Force and tactile integration into VLAs (2025–2026 force-VLA wave).

Open problems:
- Data scarcity for real bimanual furniture assembly with human hands.
- Object-pose tracking under occlusion for textureless and symmetric parts.
- Error compounding over 1,000+ step horizons.
- Screwing and threaded fastening (rarely addressed; most work is peg or dowel insertion).
- Bimanual role allocation (holder versus actor).
- Evaluation standards outside 3D-printed kits.

### Cited Findings
- **Error compounding in long horizons**: FurnitureVLA frames compounding errors over up to 7 subtasks and 1,550 steps as the core issue, and addresses it with a learned progress signal for subtask transitions. [arXiv](https://arxiv.org/abs/2607.01212)
- **IL versus precision trade-off**: ARCH says end-to-end IL needs lots of data and often misses assembly precision, while RL is precise but sample-inefficient for long horizons. [arXiv](https://arxiv.org/pdf/2409.16451)
- **Real benchmark gap**: FurnitureBench states that current offline RL and IL algorithms "need improvement" to solve its real tasks. [arXiv](https://arxiv.org/abs/2305.12821)
- **Video-grounded assembly difficulty**: IKEA Video Manuals identifies occlusion, viewpoint change and long sequences as the key challenges for grounding assembly in video. [arXiv](https://arxiv.org/abs/2411.11409v1)
- **Full-pipeline gap**: Manual2Skill argues prior work tackled isolated subproblems rather than the end-to-end pipeline from manual to robot. [arXiv](https://arxiv.org/html/2502.10090v2)
- **Small-data regime**: JUICER targets about 50 user-collected demos for long-horizon assembly via augmentation. [arXiv](https://arxiv.org/abs/2404.03729)
- **Data-multiplication trend**: object-centric demo synthesis is a scalable route. A 2025 preprint does one-shot real-world demonstration synthesis for bimanual manipulation (arXiv 2512.09297 [S]). [arXiv](https://arxiv.org/pdf/2512.09297)
- **Bimanual geometric assembly as its own research line**: BiAssemble. [arXiv](https://arxiv.org/pdf/2506.06221)

### Inferences
- For the user's Lack table project, the most defensible 2026-era design combines current trends:
  - Camera-based human demo, used for segmentation into subtasks and for object-relative goals (DITTO, ORION, MimicGen frames).
  - A FoundationPose or fiducial part tracker.
  - Per-arm role assignment: Milly or PiPER holds and stabilizes the tabletop or leg while the other rotates it.
  - Scripted or RL compliant screw-in primitives (ARCH-style).
  - Optionally, a small IL or VLA high-level policy with progress estimation (FurnitureVLA idea), trained on demos synthesized from few human demos (MimicGen/DexMimicGen idea).
- A novel contribution opportunity: very few papers teach threaded fastening (rotate-to-screw) from human video. A Lack-table study measuring hand-centric versus object-centric transfer under MediaPipe noise would fill a visible gap.

### Gaps
- Could not verify any 2025–2026 paper that teaches real IKEA furniture assembly from human RGB-D video without teleop. This appears to be an open area, but absence of evidence is limited by the 15-call search budget.
- The detailed content of the 2026 preprints FOCI, P2P-T, TDV and 2512.09297 is unverified.
- No public results were found for low-cost arms (PiPER-class) on assembly benchmarks.
