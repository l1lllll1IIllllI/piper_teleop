# Vision-Based (Camera / Hand-Tracking) Robot Teleoperation for Demonstration Collection, 2019–2026

Context for the report writer: the user runs bimanual teleop with **one RealSense D435i + MediaPipe Hands** (shoulder-relative absolute mapping and clutch-relative mapping already implemented) on **AgileX PiPER (6-DoF arm + parallel gripper)** and **Motomind Milly**, targeting **IKEA furniture assembly** (contact-rich insertion of dowels/cam-locks/screws). Parallel grippers mean finger retargeting is mostly irrelevant; arm/wrist pose quality and gripper aperture matter most.

Verification legend: **[V]** = details checked by fetching the primary source (arXiv abs/HTML) in this session. **[K]** = arXiv ID/venue from prior knowledge and believed correct, but details not re-fetched in this session; the writer should treat specific numbers marked [K] with caution. Anything uncertain is flagged explicitly.

## Key question 1: Which systems exist (arms, dexterous hands, bimanual, humanoids), and how do they compare to leader-follower, VR controllers, exoskeletons and gloves?

### Takeaway
Vision-based teleop has evolved from multi-camera RGB-D rigs (DexPilot 2020) through single-RGB learned retargeting (Telekinesis 2022) and general frameworks (AnyTeleop 2023) to XR-headset hand tracking (Holo-Dex, OPEN TEACH, Open-TeleVision, Bunny-VisionPro, Vision Pro tools 2023–2024), and then to humanoid whole-body systems driven by RGB/VR (H2O, OmniH2O, HumanPlus). The only controlled cross-modality benchmark found (TeleOpBench, 2025) ranks monocular vision tracking clearly last (~42–49% success vs 93–98% for MoCap/Vision Pro). Leader-follower rigs (ALOHA, GELLO) and exoskeletons remain the preferred choice for precise, contact-rich arm work.

### Cited Findings

**Multi-camera / single-camera markerless (RGB or RGB-D, external camera)**
- **DexPilot: Vision-Based Teleoperation of Dexterous Robotic Hand-Arm System.** Handa, Van Wyk, Yang, Liang, Chao, Wan, Birchfield, Ratliff, Fox (NVIDIA). ICRA 2020. arXiv 1910.03135. Uses several RealSense RGB-D cameras around the workspace (four, I believe) with a learned depth-based hand pose estimator (PointNet-style). Retargeting is a kinematic optimization over fingertip/palm vectors with distance-dependent weighting so pinches are reproduced. Hardware: KUKA arm + Allegro hand. Relevance: it originated the "keypoint vector retargeting" cost that AnyTeleop/dex-retargeting reuse, but it is mainly for dexterous hands. [K] — [arXiv](https://arxiv.org/abs/1910.03135)
- **Single RGB-D Camera Teleoperation for General Robotic Manipulation.** arXiv 2106.14396 (2021). One RGB-D camera, no operator markers, drives robot arms. Authors not verified in this session (I believe Vuong, Qin, Guo, Wang, Su, Christensen of UCSD; flag). Relevance: the closest early analogue to a single-D435 setup. — [arXiv PDF](https://arxiv.org/pdf/2106.14396) (existence confirmed via search)
- **Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on YouTube.** Sivakumar, Shaw, Pathak (CMU). RSS 2022. arXiv 2202.10448. One uncalibrated RGB camera. A learned retargeter trained on human internet video maps human hand pose to Allegro joint angles, and the arm is driven from the estimated wrist pose. Relevance: shows single-RGB teleop is possible but coarse. Its 10 tasks later became the "Telekinesis benchmark". [K] — [arXiv](https://arxiv.org/abs/2202.10448)
- **AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System.** Qin, Yang, Huang, Van Wyk, Su, Wang, Chao, Fox (UCSD + NVIDIA). RSS 2023. arXiv 2307.04577. A unified system across arms, hands, sim/real and camera setups. It reports a "higher success rate" than a prior hardware-specific system on the same robot and better imitation learning results in simulation. [V] (abstract) — [arXiv](https://arxiv.org/abs/2307.04577). Pipeline details [K]: one or more RGB-D cameras, MediaPipe-based hand detection plus a 3D hand-pose estimator, optimization-based retargeting (vector / DexPilot / position modes) released as the `dex-retargeting` library, and a collision-aware motion generator for the arm. — [dex-retargeting GitHub](https://github.com/dexsuite/dex-retargeting) [K]
- **Vision-Based Hand Shadowing for Robotic Manipulation via Inverse Kinematics.** Chiche, Jamme (OMGrab / UC Berkeley), Martinez, Gomes (UC Berkeley ME). IEEE Access (accepted manuscript). arXiv 2603.11383 (2026). [V] — [arXiv HTML](https://arxiv.org/html/2603.11383v2)
  - Sensor: a **RealSense D435i** on 3D-printed glasses (egocentric), 640×480 RGB-D at 30 FPS. Tracking: **MediaPipe Hands** on CPU, with WiLoR also evaluated.
  - Mapping: damped-least-squares IK in PyBullet for a 5-DoF SO-ARM101. Gripper aperture comes from the thumb–index angle, with a multi-level depth fallback.
  - Filtering: landmark EMA (α=0.8) plus joint EMA (α=0.5), which cut joint jerk by 57–68%.
  - Latency: 23 ms MediaPipe + 80 ms IK + 110 ms visualisation = 213 ms/frame (~5 FPS). The authors call the processing offline, not real-time.
  - Accuracy: mean IK position error 36.4 mm.
  - Success: 86.7% on tabletop tiles, vs 92% for ACT trained on 50 leader-follower demos. Only 9.3% (7/75) in the wild.
  - Main failure modes: occlusion and thumb/index self-occlusion. Reflective packaging also causes depth noise.
  - **Most directly comparable published system to the user's stack (D435i + MediaPipe).**

**XR headset hand tracking (Quest / Vision Pro / PICO)**
- **Holo-Dex: Teaching Dexterity with Immersive Mixed Reality.** Arunachalam, Silwal, Pinto (NYU). ICRA 2023. arXiv 2210.06463. Meta Quest 2 hand tracking, mixed-reality robot view, Allegro hand. [K] — [arXiv](https://arxiv.org/abs/2210.06463)
- **OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation.** Iyer, Peng, Dai, Guzey, Chintala, Pinto (NYU / Meta). CoRL 2024. arXiv 2403.07870. Meta Quest 3 hand tracking with a mixed-reality interface. Supports Franka, xArm, Jaco, Allegro and Stretch, including bimanual use, across dozens of tasks (38 as I recall). [K] — [arXiv](https://arxiv.org/abs/2403.07870)
- **Open-TeleVision: Teleoperation with Immersive Active Visual Feedback.** Cheng, Li, Yang, Yang, Wang (UCSD / MIT). arXiv 2407.01512, CoRL 2024 [K for venue]. The operator perceives the scene in stereo through an active (head-following) camera, and the robot mirrors arm and hand motion. Tested on two humanoids with four long-horizon precise tasks: Can Sorting, Can Insertion, Folding, Unloading. IL policies were deployed. [V] — [arXiv](https://arxiv.org/abs/2407.01512). Hardware details [K]: Vision Pro or Quest via WebXR, Unitree H1 and Fourier GR-1 with Inspire hands.
- **Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning.** Ding, Qin, Zhu, Jia, Yang, Yang, Qi, Wang (UCSD / HKU). arXiv 2407.03162 (2024). An earlier search snippet said IROS 2025; not confirmed on the arXiv page, so flag it. [V] — [arXiv HTML](https://arxiv.org/html/2407.03162)
  - Hardware: Vision Pro hand/wrist tracking driving two xArm-7 arms with Ability hands.
  - Retargeting: SQP fingertip-vector retargeting, 3.43 ms.
  - Arm control: IK + self-collision (sphere models) + singularity avoidance, 15.93 ms combined, ">60 Hz".
  - Haptics: low-cost ERM vibrotactile feedback driven by fingertip FSRs.
  - Telekinesis benchmark: summed score 95 vs AnyTeleop 86 vs Telekinesis 70 (summed by the fetch tool from Table 2).
  - Imitation learning: about 22% higher policy success than with AnyTeleop+ data.
- **VisionProTeleop / Tracking Streamer** (Younghyo Park, Pulkit Agrawal, MIT Improbable AI). An open-source app that streams Vision Pro head, wrist and finger poses over the network, widely reused for robot teleop. [K] — [GitHub](https://github.com/Improbable-AI/VisionProTeleop)
- **XRoboToolkit: A Cross-Platform Framework for Robot Teleoperation.** Zhao, Yu, Jing, Yang (ByteDance / PICO). arXiv 2508.00097 (Jul 2025). Built on OpenXR with a Unity client. Features low-latency stereo feedback, optimization-based IK, and head/controller/hand/motion-tracker inputs. Validated on dual ARX R5 arms and a Galaxea R1-Lite, and used to train VLAs. [V] (search abstract) — [arXiv](https://arxiv.org/abs/2508.00097)

**Hybrid camera + exoskeleton**
- **ACE: A Cross-Platform Visual-Exoskeleton System for Low-Cost Dexterous Teleoperation.** S. Yang, M. Liu, Qin, Ding, Li, Cheng, R. Yang, Yi, X. Wang (UCSD). CoRL 2024. arXiv 2408.11805. A lightweight arm exoskeleton gives accurate wrist and end-effector pose (no camera drift or occlusion), and a hand-facing camera on the exoskeleton gives finger keypoints. It is cross-embodiment (humanoid hands, grippers, quadruped arm). Relevance: a hybrid that fixes exactly the wrist-pose weakness of pure vision. [K] — [arXiv](https://arxiv.org/abs/2408.11805)

**Humanoid whole-body, camera/VR driven**
- **H2O: Learning Human-to-Humanoid Real-Time Whole-Body Teleoperation.** He, Luo, Xiao, Zhang, Kitani, Liu, Shi (CMU). IROS 2024. arXiv 2403.04436. An RGB camera feeds a monocular human pose estimator. AMASS motions are filtered by "sim-to-data" retargeting into a feasible set, and an RL tracking policy is trained in simulation for Unitree H1. [K] — [arXiv](https://arxiv.org/abs/2403.04436)
- **OmniH2O: Universal and Dexterous Human-to-Humanoid Whole-Body Teleoperation and Learning.** He et al. (CMU). CoRL 2024. arXiv 2406.08858. The kinematic pose is the universal interface: VR headset (Vision Pro) sparse keypoints, RGB camera, or language/LLM. Uses teacher-student distillation and releases the OmniH2O-6 dataset. [K] — [arXiv](https://arxiv.org/abs/2406.08858)
- **HumanPlus: Humanoid Shadowing and Imitation from Humans.** Fu, Q. Zhao, Q. Wu, Wetzstein, Finn (Stanford). CoRL 2024. arXiv 2406.10454. A **single RGB camera** with off-the-shelf body (WHAM) and hand (HaMeR) pose estimators drives a "Humanoid Shadowing Transformer" (RL in sim on AMASS) on H1 with dexterous hands. Demos from shadowing train HIT behaviour-cloning policies. [K] — [arXiv](https://arxiv.org/abs/2406.10454)
- **Mobile-TeleVision** (arXiv 2412.07773, UCSD, 2024): Vision Pro upper-body teleop with a learned lower-body policy for humanoids. [K, flag details] — [arXiv](https://arxiv.org/abs/2412.07773)
- **TWIST** (Ze et al., arXiv 2505.02833, 2025): whole-body humanoid teleop from optical MoCap, so not markerless. Contrast case. [K] — [arXiv](https://arxiv.org/abs/2505.02833)
- **HOMIE** (Ben et al., arXiv 2502.13013, RSS 2025): exoskeleton arms + gloves + pedal "cockpit" for humanoid loco-manipulation. Exoskeleton contrast. [K] — [arXiv](https://arxiv.org/abs/2502.13013)

**Leader-follower, exoskeleton and glove baselines (contrast)**
- **ALOHA / ACT: Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware.** Zhao, Kumar, Levine, Finn (Stanford). RSS 2023. arXiv 2304.13705. Joint-space leader-follower puppeteering with two ViperX followers and WidowX leaders, under $20k. Fine-grained tasks include battery insertion, cup opening and velcro. ACT reached high success from about 50 demos per task (80–90% on several tasks as I recall). [K] — [arXiv](https://arxiv.org/abs/2304.13705); [RSS proceedings](https://www.roboticsproceedings.org/rss19/p016.pdf)
- **Mobile ALOHA.** Fu, Zhao, Finn. arXiv 2401.02117 (CoRL 2024). A whole-body mobile leader-follower; co-training with static ALOHA data improves success. [K] — [arXiv](https://arxiv.org/abs/2401.02117)
- **GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators.** Wu, Shentu, Yi, Lin, Abbeel (UC Berkeley). arXiv 2309.13037 (IROS 2024). A 3D-printed, kinematically matched leader with Dynamixel joints, under $300. A user study found GELLO more reliable and efficient than a VR controller and a 3D SpaceMouse. [K] — [arXiv](https://arxiv.org/abs/2309.13037)
- **AirExo** (Fang et al., ICRA 2024, arXiv 2309.14975) and **AirExo-2** (arXiv 2503.03081, 2025): low-cost arm exoskeletons for in-the-wild demonstrations. [K] — [AirExo](https://arxiv.org/abs/2309.14975), [AirExo-2](https://arxiv.org/abs/2503.03081)
- **DexCap** (C. Wang et al., Stanford, RSS 2024, arXiv 2403.07788): EM/mocap gloves plus a chest SLAM camera, used for non-teleop capture of dexterous data. [K] — [arXiv](https://arxiv.org/abs/2403.07788)
- **KUKAloha** (arXiv 2603.20129, 2026). On a construction robot arm, VR/AR teleop had the lowest success (35%) and the highest collision rate (55%). Pure leader-follower had 60% success and a 77.59 s completion time, and their shared-control leader-follower is the proposed improvement. Single-study numbers taken from a search snippet; verify. — [arXiv](https://arxiv.org/pdf/2603.20129)

**Non-teleop contrast (in-the-wild handheld capture)**
- **UMI: Universal Manipulation Interface.** Chi, Xu, Pan, Cousineau, Burchfiel, Feng, Tedrake, Song (Stanford / Columbia / TRI). RSS 2024. arXiv 2402.10329. A handheld GoPro gripper with fisheye and side mirrors; SLAM provides the pose. No robot is needed during collection. [K] — [arXiv](https://arxiv.org/abs/2402.10329)
- **DexUMI: Using Human Hand as the Universal Manipulation Interface for Dexterous Manipulation.** M. Xu, H. Zhang, Hou, Z. Xu, Fan, Veloso, Song. arXiv 2505.21864 (CoRL 2025 [K]). A wearable hand exoskeleton plus robot-hand inpainting closes the embodiment gap. I recall an average success of about 86%; flag as unverified. [K] — [arXiv](https://arxiv.org/abs/2505.21864)

**Cross-modality benchmark**
- **TeleOpBench: A Simulator-Centric Benchmark for Dual-Arm Dexterous Teleoperation.** H. Li, Q. Zhao et al. arXiv 2505.12748 (May 2025, v2 Sep 2025). [V] — [arXiv HTML](https://arxiv.org/html/2505.12748v2)
  - Setup: 30 tasks; four pipelines (Xsens inertial MoCap, Vision Pro VR, upper-body exoskeleton, monocular vision). Simulated platforms: Unitree H1-2, Fourier GR1-T2, Unitree G1.
  - Results (10-task averages, computed from Tables 2–3):

    | Pipeline | Sim success | Real success |
    |---|---|---|
    | MoCap | 98% | 98% |
    | VR (Vision Pro) | 94% | 93% |
    | Exoskeleton | 89% | 83% |
    | Monocular vision | 49% | 42% |

  - Vision got 0% on tasks 7 and 10 and was the slowest (up to 56.5 s per task in sim).
  - The vision pipeline was SMPLer-X body pose + PHC-style body scaling + PINK IK for arms, MediaPipe + dex-retargeting for fingers, and a Kalman filter.
  - The authors attribute vision's limits to "low frame-rate, coarse wrist-orientation estimates, and occlusion".

### Inferences
- For the user's PiPER + gripper bimanual setup, the relevant reference points are the single-camera arm pipelines: 2106.14396, Hand Shadowing 2603.11383, and the vision arm of TeleOpBench. Dexterous-finger retargeting papers matter mainly for their filtering, IK and safety layers.
- TeleOpBench plus Hand Shadowing are consistent evidence that a single external or egocentric camera with MediaPipe has its weakest axis in **wrist orientation**, plus occlusion and depth noise. That axis is exactly what dowel and cam-lock insertion needs.
- XR headsets (Quest 3, Vision Pro, PICO) give much better wrist 6-DoF (on-device fused tracking at high rate) for modest cost. They are the natural "upgrade path" that still counts as camera-based hand tracking.

### Gaps
- Exact camera count, latency and success numbers for DexPilot, AnyTeleop, OPEN TEACH, HumanPlus and OmniH2O were not re-fetched in this session ([K]).
- No published system was found that uses **exactly one D435-class camera for bimanual 6-DoF arm teleop** for IL data collection on furniture assembly. Hand Shadowing (2603.11383) is single-arm, 5-DoF and offline.
- No source found on PiPER or Motomind Milly vision teleop specifically.

## Key question 2: Retargeting / IK methods, filtering and latency compensation, and safety

### Takeaway
There are four mapping families:
- **Absolute, frame-registered mapping:** human wrist pose in a camera, headset or shoulder frame, scaled, then IK.
- **Relative / clutch (incremental) mapping:** deltas applied from an engage point.
- **Optimization-based keypoint (vector) retargeting** for multi-finger hands: DexPilot-style, SQP or NLopt, 1–4 ms.
- **Learned whole-body retargeting plus RL tracking policies** for humanoids.

Real-time systems pair these with EMA or Kalman smoothing and with IK-level collision and singularity terms. Neural retargeters (GeoRT, 1 kHz) are a 2025 trend for hands.

### Cited Findings
- Bunny-VisionPro's arm controller combines IK + manipulability-based singularity term + sphere-model self-collision term: 0.74 ms IK only, 15.93 ms with both safety terms. Hand retargeting uses SQP on scaled fingertip vectors with a temporal smoothness term, 3.43 ms. — [Bunny-VisionPro](https://arxiv.org/html/2407.03162)
- Hand Shadowing uses damped-least-squares IK (PyBullet, up to 100 iterations, residual 1e-4). Smoothing is two-stage EMA (landmarks α=0.8, joints α=0.5), cutting jerk by 57–68% and per-frame end-effector change from 5.75 to 4.52 mm. 5-DoF arms cannot meet 6-DoF targets (a large orientation error was reported). — [Hand Shadowing](https://arxiv.org/html/2603.11383v2)
- TeleOpBench's vision pipeline decouples arm/wrist pose (SMPLer-X → PHC-inspired body scaling → PINK differential IK) from fingers (MediaPipe → dex-retargeting) and uses a Kalman filter against jitter. This is effectively **body/shoulder-relative scaled mapping**, like the user's shoulder-relative mode. — [TeleOpBench](https://arxiv.org/html/2505.12748v2)
- AnyTeleop provides the retargeting optimizers as the open-source `dex-retargeting` package (vector, DexPilot and position optimizers). — [AnyTeleop](https://arxiv.org/abs/2307.04577); [dex-retargeting](https://github.com/dexsuite/dex-retargeting) [K for package details]
- **GeoRT** (Yin, Wang, Pineda, Bodduluri, Wu, Abbeel, Mukadam; Meta FAIR / UC Berkeley; arXiv 2503.07541, Mar 2025) is a neural retargeter running at **1 kHz**. It is trained without paired annotations, using geometric objectives (preserve fingertip motion direction, C-space coverage, self-collision avoidance), and needs no test-time optimization. It is the retargeting front-end of DexterityGen. — [GeoRT](https://arxiv.org/abs/2503.07541)
- **DexterityGen** (Yin et al., arXiv 2502.04307, 2025) treats teleop commands as a "prompt" to a learned generative low-level dexterous controller. This is a shared-autonomy form of retargeting. [K] — [arXiv](https://arxiv.org/abs/2502.04307)
- TeleDexter (Tsinghua / BIGAI, arXiv 2607.11481, Jul 2026) uses MoCap-glove input and vector retargeting (DexPilot/AnyTeleop style) for pre-grasp. Contact-rich control is handed to a learned co-tracking policy. On a SharpaWave hand, kinematic retargeting (DexRT) got 5.7% average success and GeoRT 0.0%, vs 75.2% for TeleDexter, across seven tool-use and reorientation tasks. In other words, **pure kinematic retargeting fails in contact-rich dexterous tasks**. — [TeleDexter](https://arxiv.org/html/2607.11481v1)
- Humanoid retargeting: H2O uses "sim-to-data" filtering of AMASS motions plus an RL tracking policy from RGB pose. OmniH2O uses the kinematic pose as a universal interface with teacher-student distillation. HumanPlus uses WHAM / HaMeR → shadowing transformer. [K] — [H2O](https://arxiv.org/abs/2403.04436), [OmniH2O](https://arxiv.org/abs/2406.08858), [HumanPlus](https://arxiv.org/abs/2406.10454)
- Safety: "Safe Bimanual Teleoperation with Language-Guided Collision Avoidance" (arXiv 2507.04791, Jul 2025) adds intent-aware collision avoidance to VR 6-DoF bimanual teleop, with speech commands specifying which objects may be contacted and a head-mounted RGB-D camera for scene perception. — [arXiv](https://arxiv.org/abs/2507.04791) (from search snippet)

### Inferences
- The user's two modes map onto the literature as follows:
  - Shoulder-relative absolute mapping ≈ TeleOpBench / H2O-style body-scaled mapping. Good for reach, but inherits estimator noise directly.
  - Clutch-relative mapping ≈ the "indexing" or clutch used in surgical and VR teleop. It lets the user re-center and pairs naturally with motion scaling.
- For a parallel gripper, the Hand Shadowing recipe (thumb–index distance or angle → aperture, with depth fallback) is directly reusable.
- The Bunny-VisionPro IK formulation (IK + self-collision + singularity terms at >60 Hz) is a good template for bimanual PiPER, especially **inter-arm collision**, which neither MediaPipe mode handles by itself.

### Gaps
- No paper found that quantitatively compares absolute vs clutch-relative mapping for vision teleop data quality.
- Explicit latency *compensation* (prediction / extrapolation of hand pose) is rarely reported in these robot-learning papers. Most use only low-pass/EMA/Kalman filtering, which *adds* lag. No quantitative source found on the filter-lag trade-off.

## Key question 3: Reported precision, latency and success, and limits of camera-based teleop vs leader-follower for contact-rich, precise tasks

### Takeaway
Pure vision teleop has measurably lower success and speed than MoCap, VR or exoskeleton (TeleOpBench: 42% real vs 83–98%). A D435i + MediaPipe pipeline reported 36 mm mean IK position error and 213 ms/frame. Even optimized kinematic retargeting from high-quality tracking fails in contact-rich dexterous tasks. Leader-follower and shared-control approaches dominate for insertion and assembly. The main limits of vision are wrist-orientation error, occlusion (hand-over-hand, object), depth noise, no force or haptic feedback, and filter-induced lag.

### Cited Findings
- **TeleOpBench:** real-world 10-task success was MoCap 98%, Vision Pro 93%, exoskeleton 83%, monocular vision 42%. Vision was slowest (up to 53.34 s real) and failed completely on 2 of 10 tasks. Even the VR pipeline failed one task because "hand-over-hand occlusion breaks pose estimation". — [TeleOpBench](https://arxiv.org/html/2505.12748v2)
- **Hand Shadowing (D435i + MediaPipe):**
  - Latency: 23 ms detection + 80 ms IK, 213 ms with visualization (~5 FPS).
  - Accuracy: 36.4 mm mean IK position error.
  - Success: 86.7% tabletop vs ACT-on-leader-follower 92%; 9.3% in the wild.
  - Failure modes: occlusion, thumb/index self-occlusion, reflective-surface depth noise.

  — [Hand Shadowing](https://arxiv.org/html/2603.11383v2)
- **Bunny-VisionPro:** "Vision Pro hand tracking is inaccurate under finger self-occlusion, causing jerky commands". Still, it beats AnyTeleop (camera-based) on the Telekinesis benchmark (95 vs 86 summed), and policies trained on its data had about 22% higher success than on AnyTeleop+ data. One completion time was reported as "129.4 to 45.4 minutes" by the fetch summary, which is likely seconds; verify the units in Table 3. — [Bunny-VisionPro](https://arxiv.org/html/2407.03162)
- **TeleDexter:** with MoCap-quality input, kinematic retargeting (DexRT 5.7%, GeoRT 0.0%) almost fails on contact-rich tool use. The authors cite missing tactile observations and compliance mismatch as residual failure sources. — [TeleDexter](https://arxiv.org/html/2607.11481v1)
- **KUKAloha (2026):** VR/AR teleop 35% success / 55% collision vs leader-follower 60% on construction-arm tasks (search snippet; verify). — [KUKAloha](https://arxiv.org/pdf/2603.20129)
- **GELLO user study:** the joint-space leader outperformed a VR controller and a SpaceMouse in success and time. [K] — [GELLO](https://arxiv.org/abs/2309.13037)
- **ALOHA:** fine-grained insertion-type tasks (battery slotting, velcro, cup lid) done with joint-matched leader-follower. Low-cost backdrivable leaders give intuitive "proprioceptive" control. [K] — [ALOHA](https://arxiv.org/abs/2304.13705)
- **Mixed-reality semi-autonomous bimanual telemanipulation** (arXiv 2610.25006, 2026) on fine-grained peg-in-hole: shared control helps most in the insertion phase, where "manual finalization at millimeter precision" is hard without local visual feedback. Force/torque sensing is proposed as future work. — [arXiv](https://arxiv.org/html/2610.25006) (search snippet)
- **Brown desktop-vs-VR grasping study:** hand tracking contributes to speed gains, but full VR was not significantly faster than positional hand tracking with a monitor. — [Brown PDF](https://cs.brown.edu/people/gdk/pubs/vr_teleop.pdf) (search snippet; year not checked)
- HRI'26 user study "A User Study on the Suitability of Teleoperation Interfaces for Primitive Manipulation Tasks" (Aoki, Itadera; arXiv 2603.00020) exists. Its results could not be extracted from the PDF in this session. — [arXiv](https://arxiv.org/abs/2603.00020)

### Inferences
- IKEA assembly requires about 1–3 mm and a few degrees of alignment for dowel and cam-lock insertion. A 36 mm-class absolute error (Hand Shadowing) or "coarse wrist-orientation estimates" (TeleOpBench) is roughly an order of magnitude too coarse for direct absolute mapping during insertion. Clutch + scaling, or assistance, is needed for the final approach.
- Monocular/RGB-D vision is reasonable for gross transport, part pick-up and coarse placement. The insertion phase is where vision teleop data quality is most likely to fall below leader-follower, and therefore where IL policies trained on that data will be weakest.

### Gaps
- No paper found that reports vision-teleop success specifically on **furniture-assembly insertion** (e.g., the FurnitureBench / IKEA tasks with vision teleop). FurnitureBench (Heo et al., RSS 2023) used Quest controllers + keyboard as I recall [K, not verified this session].
- End-to-end camera-to-motion latency for Vision Pro / Quest systems (glass-to-glass) was not found with verified numbers in this session.

## Key question 4: Techniques to improve precision (motion scaling, clutching, shared autonomy / virtual fixtures, haptics, visual feedback) and 2025–2026 trends

### Takeaway
The 2025–2026 literature improves precision mostly by **shared autonomy and learned copilots** that take over the contact-rich last centimetres (residual RL copilots, RL-skill copilots, guided insertion, generative low-level controllers). Secondary approaches are immersive stereo / active visual feedback (Open-TeleVision, XRoboToolkit), cheap vibrotactile feedback (Bunny-VisionPro), and IK-level safety constraints. Motion scaling and clutching are standard but rarely evaluated in learning-oriented papers.

The trends are:
- XR-standard frameworks (OpenXR / PICO / Vision Pro).
- Unified benchmarks across modalities (TeleOpBench).
- Neural ultrafast retargeting (GeoRT).
- Humanoid whole-body teleop with RL tracking policies.
- Hybrid capture (exoskeleton + camera: ACE, DexUMI).
- A shift from pure kinematic mapping to teleop-as-prompt for learned controllers (DexterityGen, TeleDexter).

### Cited Findings

**Shared autonomy / copilots**
- **Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy** (Sha, Y. Wang, B. Huang, Loquercio, Y. Li; arXiv 2603.17016, Mar 2026):
  - A kNN human-surrogate is fit from under 5 minutes of teleop data, and a residual RL copilot is trained in simulation against it, then deployed on real hardware.
  - User study (n=16) on nut threading, gear meshing and peg insertion: novices had higher success and experts were more efficient, vs direct teleop and BC-based or expert-prior baselines.
  - Copilot data gave better downstream IL. No exact numbers were available in the abstract.

  — [arXiv](https://arxiv.org/abs/2603.17016)
- **SharedAssembly: A Data Collection Approach via Shared Tele-Assembly** (arXiv 2503.12287, 2025). Bilateral teleop with shared autonomy for assembly. Leader-side assistance runs throughout, and the follower adjusts object orientation during guided insertion. — [arXiv](https://arxiv.org/html/2503.12287)
- **IMCopilot** (arXiv 2603.08122, 2026): RL-trained skills act as a shared-autonomy copilot, triggered by foot pedal during in-hand manipulation data collection. — [arXiv](https://arxiv.org/html/2603.08122v1)
- **PATO: Policy Assisted TeleOperation** (arXiv 2212.04708): a policy assists the operator to scale data collection. I believe it is Dass et al. (USC), CoRL 2022 / RSS 2023; venue not verified. — [arXiv](https://arxiv.org/pdf/2212.04708)
- Mixed-reality semi-autonomous bimanual peg-in-hole (arXiv 2610.25006): shared control is most useful in the insertion phase. — [arXiv](https://arxiv.org/html/2610.25006)
- KUKAloha (arXiv 2603.20129): shared control on a leader-follower for a construction arm. — [arXiv](https://arxiv.org/pdf/2603.20129)

**Generative controllers (teleop as prompt)**
- DexterityGen (2502.04307) + GeoRT (2503.07541): teleop is a prompt to a learned dexterous controller, with retargeting at 1 kHz. — [GeoRT](https://arxiv.org/abs/2503.07541); [DexterityGen](https://arxiv.org/abs/2502.04307) [K]
- TeleDexter (2607.11481, Jul 2026): a learned co-tracking controller raises contact-rich dexterous teleop success from 0–6% (kinematic retargeting) to 75.2%. — [TeleDexter](https://arxiv.org/html/2607.11481v1)

**Feedback (haptic, visual) and safety**
- Haptic: Bunny-VisionPro's $1.2-per-motor ERM vibrotactile feedback maintained or improved success in 9 of 10 comparisons (n=5 operators). Light touches were hard to perceive. — [Bunny-VisionPro](https://arxiv.org/html/2407.03162)
- Visual: Open-TeleVision's active stereo camera view targets precise tasks, including Can Insertion. — [Open-TeleVision](https://arxiv.org/abs/2407.01512). XRoboToolkit offers low-latency stereoscopic feedback. — [XRoboToolkit](https://arxiv.org/abs/2508.00097)
- Safety: language-guided, intent-aware collision avoidance for bimanual teleop (2507.04791). — [arXiv](https://arxiv.org/abs/2507.04791)

**Filtering**
- EMA cuts jitter by 57–68% in jerk ([Hand Shadowing](https://arxiv.org/html/2603.11383v2)), and a Kalman filter is used in TeleOpBench's vision pipeline ([TeleOpBench](https://arxiv.org/html/2505.12748v2)).

**Hybrid hardware (trend)**
- ACE puts a camera on an exoskeleton ([arXiv](https://arxiv.org/abs/2408.11805)). DexUMI uses a wearable exoskeleton + inpainting ([arXiv](https://arxiv.org/abs/2505.21864)). AirExo-2 targets in-the-wild exoskeleton capture ([arXiv](https://arxiv.org/abs/2503.03081)). [K]

**Humanoid trend**
- Camera/VR → RL whole-body tracking: H2O → OmniH2O → HumanPlus (2024), then TWIST and HOMIE (2025) move to MoCap and exoskeleton cockpits for higher fidelity. [K] — [OmniH2O](https://arxiv.org/abs/2406.08858), [TWIST](https://arxiv.org/abs/2505.02833), [HOMIE](https://arxiv.org/abs/2502.13013)

### Inferences (for the user's D435i + MediaPipe bimanual PiPER/Milly IKEA setup)
- **Use the two modes for different phases.** Keep shoulder-relative absolute mapping for gross transport. Switch to clutch-relative mode with **motion scaling (e.g., 0.2–0.5×)** and **orientation lock / axis constraints** for the final approach and insertion. The scaling range is the reviewer's suggestion, not a published value.
- **Add simple virtual fixtures.** For example, snap tool z-axis to the hole axis once within a few mm or degrees, or constrain motion to a line along the dowel axis. This is the cheapest analogue of SharedAssembly's guided-insertion orientation adjustment.
- **Add a learned or scripted residual copilot for the insertion phase** (2603.17016 style), possibly with wrist F/T or motor-current compliance.
- **Add IK-level self- and inter-arm collision and singularity terms** (Bunny-VisionPro style).
- **Fix wrist orientation**, which is the dominant weakness of MediaPipe on a single D435i. Options:
  - a cheap marker or IMU on the wrist (hybrid, ACE-like);
  - a Quest 3 / PICO headset with hand tracking via XRoboToolkit / OPEN TEACH for a likely large accuracy gain;
  - a GELLO-style leader for the insertion-heavy subset of demonstrations.
- **Give the operator a close-up wrist-camera view** of the hole during insertion. TeleOpBench and 2610.25006 both point to missing local visual feedback as a bottleneck.
- **Log raw human keypoints alongside robot actions.** This enables future re-retargeting (GeoRT-style) and copilot training.

### Gaps
- Quantitative evaluations of motion scaling and clutch ratios in vision-based data-collection teleop were not found. The evidence is mostly from surgical / classical teleop literature, which was not covered in this session.
- No verified numbers for haptic or force feedback improving insertion success in *camera-based* teleop specifically.
- Results tables for 2025–2026 copilot papers (2603.17016, 2503.12287, 2610.25006) were not fetched; only abstracts and snippets were seen.
