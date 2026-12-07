# Vision-based (camera, bare-hand, markerless) teleoperation systems for arm + gripper / dexterous-hand manipulation

Notes on how to read this file

- "Verified" = the number was extracted from the paper's own full text (arXiv HTML / ar5iv / PMC) through a page-fetch tool that summarises the page with a small model. I did not read PDFs by eye, so a transcription slip by the fetch model is possible; numbers that looked odd are flagged in place.
- "UNVERIFIED" = seen only in a search-result snippet or abstract; full text could not be opened.
- "Venue (from memory)" = the fetched page did not state the venue; the venue is my recollection and was not checked on the page.
- "Not stated" = the fetched full text does not report it. "Not found" = I searched and did not find it; this is not proof that it does not exist.
- Search date: 2026-12-04.

---

## Q1. Which systems exist (2018-2026), and what does each one do?

### Takeaway
About 25 relevant systems were identified. They fall into five groups: (A) fixed external camera(s) watching bare hands (DexPilot, Vuong et al., Robotic Telekinesis, AnyTeleop, DIME, Gao et al., TeleMoMa-vision, TeleOpBench-vision, OAT, da Silva et al., Yonemaru et al.); (B) camera worn or carried by the operator (Transteleop, ACE, Hand Shadowing, ViHaTeleop, TeleDex); (C) headset cameras (Open-TeleVision, Bunny-VisionPro, Open Teach); (D) humanoid whole-body from a single RGB camera (H2O, HumanPlus, MoViC; OmniH2O supports RGB but mainly reports VR); (E) camera plus a hand-held or worn aid (VITAL). Almost every fixed-camera system was shown on ONE real arm; precise contact-rich results are rare and, where reported, poor or slow.

### Cited Findings

#### Group A — fixed external camera(s), bare hands

**A1. DexPilot: Vision Based Teleoperation of Dexterous Robotic Hand-Arm System** — Handa et al.; venue (from memory) ICRA 2020; arXiv 1910.03135. Verified.
- Sensors: four calibrated, time-synchronised RealSense D415 RGB-D cameras in a studio; glove-free and markerless at run time (a coloured glove was used only to create training labels) — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Estimator: DART model-based tracker initialised by learned priors (PointNet++-based keypoint network on fused point cloud, JointNet for joint angles); average keypoint error 9.7 mm, 1.33 deg per joint — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Mapping: fingertip-to-palm task-space vectors minimised with SLSQP (NLopt) plus a projection scheme for pinches; arm driven by Riemannian Motion Policies; orientation aligned by an initial calibration pose; working volume 80 x 55 x 38 cm — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Robot: ONE KUKA iiwa7 + Allegro hand — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Tasks: pick-and-place, block stacking (down to 2.3 cm blocks), pouring, jar opening, drawer, card sliding, wallet, cup insertion; finest task = NIST peg-in-hole (16 x 10 x 49.5 mm peg, 0.1 mm clearance), for which the extraction reports results "mostly unsatisfactory" — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Numbers: latency about one second; arm control 200 Hz, hand commands 30 Hz; two pilots, five consecutive trials per task; per-task success/time are only in figures — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Filtering: first-order low-pass on retargeted joint angles — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Stated limitations: limited observable work volume; projection scheme interferes with finger gaiting and releasing small objects; "The lack of tactile feedback makes precision tasks difficult to complete"; latency; robustness across hand sizes — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Extra inputs / clutch: not stated.

**A2. Single RGB-D Camera Teleoperation for General Robotic Manipulation** — Vuong et al.; arXiv 2106.14396 (2021), venue not stated on page. Verified. This is the closest prior work to a single-RGB-D, gripper, relative-mapping system.
- Sensors: ONE RGB-D camera watching the operator; robot side has a wrist camera and a side camera streamed to a display — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Estimator: MediaPipe 2D keypoints -> crop -> FrankMocap hand regressor for wrist orientation; wrist 3D position by depth de-projection; estimator runs at 10 Hz — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Mapping: relative; wrist displacement in an operator frame (defined at run time by RANSAC line fits to wrist motions) is scaled by alpha and applied in the robot wrist-camera frame — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Extra input = the LEFT HAND: alpha = 0.02 when the left wrist is low, 0.3 otherwise, and 0 (pause / re-centre, i.e. a clutch) when left thumb and pinky tips touch; gripper closes from right thumb-index distance — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Robot: ONE real arm with parallel gripper; dual-arm coordination only in simulation (Drake) "due to a lack of hardware" — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Real tasks: pick-and-place, peg-in-hole (clearance "no more than 3 mm"), hammering, cutting fruit, cloth folding, cord untangling, drawer storage — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Numbers: all evaluation trials succeeded (3 trials per task, 5 for pick-and-place); completion time in MINUTES: pick-and-place 8.9 +/- 1.3, peg-in-hole 9.7 +/- 0.8, hammering 3.8 +/- 0.8, cutting 3.9 +/- 0.1, folding 5.7 +/- 0.7, drawer 7.0 +/- 1.2, cord 4.4 +/- 1.1; robot controller needs 2-3 s to reach each pose — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Ablation: with constant alpha (0.03, 0.3, 0.5 or 1.0) the operator FAILED peg-in-hole within 15 minutes; RGB-only (monocular depth) variant succeeded 1 of 3 pick-and-place trials — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Stated limitations: monocular depth breaks when thumb and index touch; dual-arm only in simulation; closing the gripper without grasping is a common failure (poor visual feedback for small objects); jitter filtering and occlusion handling not described — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)

**A3. Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on YouTube** — Sivakumar et al.; venue (from memory) RSS 2022; arXiv 2202.10448. Verified.
- Sensors: ONE uncalibrated RGB camera (a D415 with only the RGB stream) — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Estimator: FrankMocap hand + body (SMPL-X); wrist pose = wrist-to-torso transform through the SMPL-X chain, no depth, refined with the hand estimator's global orientation — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Mapping: learned retargeting network for the hand (key-vector energy), damped least-squares IK for the arm; EMA alpha = 0.25, outlier clipping, waypoint interpolation — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Robot: ONE xArm6 + Allegro hand — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Tasks (10): dice pickup, doll pickup, box rotation, scissor pickup, cup stack, two-cup stacking, pouring cubes, cup into plate, open drawer, open drawer + pick cup; no clearance given — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Numbers (10 trials, vs a monocular DexPilot re-implementation): dice 0.9 vs 0.7, doll 0.9 vs 0.6, box rotation 0.6 vs 0.3, cup stack 0.6 vs 0.7, drawer 0.9 vs 0.9; pipeline about 25 Hz (hand 27 Hz, body 16 Hz); retargeting RMSE 0.17 rad on DexYCB; user study with 10 novices, 3 tasks; end-to-end latency not stated — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- Stated limitations: inter-hand occlusion and depth ambiguity of a single camera; body estimator "can produce incorrect estimates for the rotation of the right-hand wrist"; poor tracking when the open palm is parallel to the camera; small slippery objects hard — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)

**A4. AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System** — Qin et al.; venue (from memory; figure file names mention it) RSS 2023; arXiv 2307.04577. Verified. The dex-retargeting library comes from this work.
- Sensors: RGB or RGB-D, one or several cameras; real-robot tests used a SINGLE RealSense; no extrinsic calibration needed — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Estimator: MediaPipe (21 keypoints); RGB-D wrist pose via keypoint depth + PnP; RGB-only wrist orientation analytic from keypoints, position from a weak-perspective scale network (after FrankMocap) — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Mapping: optimisation over robot hand joints matching scaled key-vectors with a temporal smoothness term; arm motion by CuRobo (25 Hz poses in, 120 Hz joint trajectories out) — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Robot (real): ONE xArm6 + Allegro; two-operator collaboration and other arms only through a simulation server — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Tasks: the same ten tasks as Telekinesis; higher success on 8 of 10 and equal on 2 (e.g. cup stack 0.9 vs 0.6, two-cup stacking 0.7 vs 0.3, box rotation 0.6 vs 0.6); no clearance given — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Latency per module (ms, RTX 3090): hand pose 26 +/- 5 (RGB) / 27 +/- 5 (RGB-D), fusion 1, retargeting 9 +/- 7, motion generation 8 +/- 3 — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Camera-count ablation (simulated piano, 10 trials): single RGB 109 s / 28.1 % error; single RGB-D 87 s / 21.8 %; two RGB-D 74 s / 12.5 % — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Stated limitations: tracking loss in fast motion (operator asked to slow down; system pauses and re-detects); unreliable pose under self-occlusion (multiple cameras recommended when the hand rotates a lot); RGB-only wrist position "has a larger error than depth camera" — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Extra inputs / clutch / workspace: not stated.

**A5. Dexterous Imitation Made Easy (DIME)** — Arunachalam et al.; ICRA 2023 (venue as listed in the reference list of survey 2504.03515); arXiv 2203.13251. Verified.
- ONE RGB camera, MediaPipe, HAND ONLY (Allegro; no arm, wrist not tracked); fingertip pixel coordinates mapped to fingertip targets at a fixed height (depth ignored) — [arXiv 2203.13251](https://ar5iv.labs.arxiv.org/html/2203.13251)
- Demos take 30 s (flip), 120 s (spin), 150 s (rotate); four novices needed 210 s on first attempt (about 40 % longer than an expert) — [arXiv 2203.13251](https://ar5iv.labs.arxiv.org/html/2203.13251)
- Stated limitation: single-camera occlusion causes detector errors that operators compensate for by adjusting their hands — [arXiv 2203.13251](https://ar5iv.labs.arxiv.org/html/2203.13251)

**A6. From One Hand to Multiple Hands** — Qin et al.; venue (from memory) RA-L 2022; arXiv 2204.12490. Verified.
- iPad front RGB-D camera at 25 fps, MediaPipe crop + FrankMocap, wrist pose by PnP; teleoperation is IN SIMULATION ONLY (SAPIEN); the real xArm6 + Allegro is used only to deploy learned policies — [arXiv 2204.12490](https://ar5iv.labs.arxiv.org/html/2204.12490)

**A7. Dual-Hand Motion Capture by Using Biological Inspiration for Bionic Bimanual Robot Teleoperation** — Gao et al.; Cyborg and Bionic Systems 2023 (4:0052). Verified via PMC. The only fixed-single-camera, bare-two-hands, two-real-arms paper with tracking-error and delay numbers that I found.
- Sensors: ONE RGB-D camera; custom networks (DuHandLocNet hand detector with body-pose branch for handedness; 3DHandPoseNet from RGB) — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)
- Orientation: palm normal from the cross product of two palm vectors, a wrist-to-MCP axis, third axis by cross product; mapped incrementally with an orientation scaling factor — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)
- Robot: real Baxter (two 7-DoF arms) with Inspire five-finger hands — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)
- Tasks: dual-arm box carry; "cup insertion" (a smaller cup in the left hand inserted into a larger cup in the right hand) — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)
- Numbers: teleoperation tracking error about 9.3 mm; delay about 0.68 s; box carry within 100 s, cup insertion within 90 s; 2 pilots x 3 trials, reported 100 % although the text also says an object dropped once — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)

**A8. TeleMoMa (vision modality)** — Dass et al.; arXiv 2403.07869 (2024). Verified.
- ONE RGB-D camera, MediaPipe body + hand keypoints with depth for absolute scale; hand maps to end-effector from "the position and orientation of the palm with respect to the hip"; per-frame relative Cartesian deltas — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- Robot: PAL Tiago++ (bimanual) and Toyota HSR; tasks are coarse (cover table, slide chair, serve bread, towel, dusting, open fridge) — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- User study (12 people): vision alone had 3 failures out of 12 dusting trials, attributed to "noise and inaccuracies in the pose tracking"; pure VR was slower than Vision or VR+Vision on dusting; cover-table times comparable — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- How the gripper is commanded in vision-only mode, filters, clutch: not stated. The policy-learning demos were all collected with VR+Vision, not vision alone — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)

**A9. TeleOpBench (monocular-vision pipeline)** — Li et al.; arXiv 2505.12748 (v2 Sep 2025), venue not stated. Verified. See Q5 for the full table.
- Vision pipeline: monocular camera, SMPLer-X body pose, PINK IK for arms, MediaPipe + dex-retargeting for fingers, Kalman smoothing; real robot = dual-arm platform with two 6-DoF dexterous hands — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- Authors' verdict: "low frame-rate, coarse wrist-orientation estimates, and occlusion limit it to easy tasks" — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)

**A10. OAT — Pose Retargeting from a Single RGB Camera: Optimization-Based Hand Pose Retargeting and Wrist Pose Estimation** — Chen et al.; accepted ICRA 2026 (White Rose repository). UNVERIFIED (the PDF and landing page refused connections three times; only search snippets seen).
- Snippet claims: single RGB camera, MediaPipe, wrist pose in the camera frame by 2D/3D hand-joint matching optimisation, a hand-based camera-intrinsics calibration for webcams with unknown intrinsics, a grasp-stabilisation mechanism, support for "both single-arm and multi-arm configurations", no network training — [White Rose eprint 238695](https://eprints.whiterose.ac.uk/id/eprint/238695)

**A11. A Vision-Based Shared-Control Teleoperation Scheme for Controlling the Robotic Arm of a Four-Legged Robot** — da Silva et al.; arXiv 2508.14994 (2025). Verified.
- ONE RealSense D435i (30 Hz, 640x480); MediaPipe Pose wrist pixel + depth; orientation = palm normal from hand landmarks 0, 5, 17 converted to a ROLL quaternion only; absolute position commands at about 5 Hz to a Spot arm with jaw gripper — [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2)
- Mean positional error 0.07 m against OptiTrack, growing with wrist speed; EMA alpha = 0.5, jumps > 25 cm discarded, depth = median of 5x5 window; finger counting selects mode (1 finger manual, 2 fingers semi-autonomous), open palm / fist for gripper; only two users, pick-and-place of two objects — [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2)

**A12. Learning to Push, Group, and Grasp (teleop component)** — Yonemaru et al.; arXiv 2502.08452 (2025). Verified. A WiLoR + D435 gripper teleoperation used as a data-collection tool.
- RealSense D435 + WiLoR skeleton + depth; gripper position tied to the index MCP joint; approach direction FIXED vertically downward, only rotation about that axis taken from thumb-tip / index-tip; gripper open/close from normalised thumb-index distance; ONE UR3 + Robotiq 2F-85; 300 demos collected; filter, frame rate, latency, teleop success not stated — [arXiv 2502.08452](https://arxiv.org/html/2502.08452)

**A13. Skeletal Image Features Based Collaborative Teleoperation Control of the Double Robotic Manipulators** — MDPI Electronics 14(19):3897 (2025). UNVERIFIED (publisher returned HTTP 403; snippets only).
- Snippet claims: RealSense D435 + MediaPipe skeletal features, contactless control of TWO six-DoF manipulators under MoveIt; demonstrated task is transferring an object from one manipulator to the other — [MDPI Electronics 14/19/3897](https://www.mdpi.com/2079-9292/14/19/3897)

**A14. THETA** — Karthik et al.; arXiv 2601.07768 (2026). Verified. Three RGB webcams 120 deg apart, classifier to 15 joint-angle bins, robot HAND ONLY, wrist tracking listed as future work — [arXiv 2601.07768](https://arxiv.org/html/2601.07768v1)

#### Group B — camera worn or carried by the operator

**B1. A Mobile Robot Hand-Arm Teleoperation System by Vision and IMU (Transteleop)** — Li et al.; venue (from memory) IROS 2020; arXiv 2003.05212. Verified.
- Depth camera (RealSense SR300) on a forearm-mounted holder (holder 248 g) for the hand; arm/wrist pose from a Perception Neuron IMU suit, not from vision — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212)
- Robot: PR2 right arm + 19-DoF Shadow hand; left gripper used for handover — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212)
- Results: pick 100 %, cup insertion 100 %, pushing (error < 5 mm required) 80 %, dual-arm handover 60 %; arm 20 Hz, hand 10 Hz — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212)
- Stated limitations: holder is uncomfortable for long use; dataset lacks hand poses for high-precision tasks "such as bottle opening and screw tightening"; no slip detection / force estimation — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212)

**B2. ACE: A Cross-Platform Visual-Exoskeletons System** — Yang et al.; venue (from memory) CoRL 2024; arXiv 2408.11805. Verified.
- Two hand-facing RGB webcams at the ends of a 3D-printed bimanual exoskeleton; MediaPipe for fingers; wrist position AND orientation from exoskeleton encoders (forward kinematics), because "Wrist pose estimation in the world coordinate can also be inaccurate and noisy" and vision is "sensitive to occlusion" — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)
- Mapping: x_e = gamma (x_h - c_h) + c_t then IK; gripper from thumb-index distance — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)
- Numbers: FK error about 1 mm; end-to-end tape-extension test error 3 mm; hand tracking about 27 Hz; six-operator simulated reaching vs GELLO: small targets 97.1 % vs 47.6 %, reach time 4.69 s vs 13.6 s — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)
- Cost table: ACE about 0.6k USD, AnyTeleop about 0.3k, DexCap 4k, ALOHA 20k — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)

**B3. Vision-Based Hand Shadowing for Robotic Manipulation via Inverse Kinematics** — Chiche et al.; IEEE Access 2026 (accepted manuscript); arXiv 2603.11383. Verified.
- ONE RealSense D400 RGB-D (640x480, 30 fps) on 3D-printed GLASSES (egocentric); MediaPipe Hands, WiLoR evaluated as alternative — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- Target = midpoint of thumb MCP and index MCP; orientation from axes built from those landmarks; absolute mapping through a fixed CAD-derived camera-to-robot transform; damped-least-squares IK in PyBullet; landmark EMA alpha = 0.8 and joint EMA alpha = 0.5 (jerk reduced 57-68 %) — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- Robot: ONE SO-ARM101 (5 arm joints + gripper); task: pick a 5 cm foam cube from a tile grid into a box — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- Numbers: 86.7 % +/- 4.2 % (130/150); mean IK position error 36.4 mm (max 43.3 mm); reported mean orientation error 163.4 deg (5-DoF arm prioritises position; odd-looking figure, reproduced as extracted); pipeline is OFFLINE at 213 ms per frame (about 5 FPS); in-the-wild success 7/75 (9.3 %) because of hand occlusion by objects; MediaPipe found the right hand in 77.3 % of frames; on 347 frames WiLoR 67.7 % vs MediaPipe 62.8 % detection — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- Comparison in the paper: policies trained on LEADER-FOLLOWER data (50 episodes each): ACT 92 %, SmolVLA 50 %, pi0.5 40 %, GR00T N1.5 35 %; this is the IK pipeline versus learned policies, not a device-versus-device teleoperation comparison — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)

**B4. ViHaTeleop** — Zhu et al.; IROS 2026; arXiv 2608.16572. Verified. Not bare-hand (0.7 kg wrist unit), listed because it is the newest "camera for the hand" design and states why.
- Wrist pose from an HTC Vive Ultimate tracker (VSLAM + IMU); a wrist-mounted 160 deg fisheye camera + LED ring + MediaPipe for fingers; three vibrotactile rings; Franka FR3 + LEAP hand; control loop 20 Hz; latency not reported — [arXiv 2608.16572](https://arxiv.org/html/2608.16572v1)
- Nine participants: success without -> with haptics: egg transfer 66.7 -> 80.0 %, chip grasp 46.7 -> 48.9 %, peg-in-hole (simulation) 42.2 -> 51.1 %, cube stacking 24.4 -> 28.9 %, handover 51.1 -> 66.7 % (no per-task difference reached p < 0.05) — [arXiv 2608.16572](https://arxiv.org/html/2608.16572v1)
- Its descriptive comparison table marks AnyTeleop as cost 50 USD, no wearable, no haptics, NOT occlusion-robust — [arXiv 2608.16572](https://arxiv.org/html/2608.16572v1)

**B5. TeleDex** — Rayyan et al.; arXiv 2603.17065 (2026). Verified. Phone-based, not bare-hand: wrist 6-DoF from ARKit phone pose (phone held or strapped to the hand); fingers from the phone's front camera; relative mapping from a reset pose; on-screen buttons lock axes, reset the reference frame, or change motion scaling; real-robot mean completion times 74.0 +/- 39.0 s (pick-and-place), 75.8 +/- 19.7 s (piano), 18.7 +/- 6.6 s (egg carton) vs human 23 / 21 / 7 s; latency and tracking error not given — [arXiv 2603.17065](https://arxiv.org/html/2603.17065)

#### Group C — headset cameras track bare hands

**C1. Open-TeleVision** — Cheng et al.; venue (from memory) CoRL 2024; arXiv 2407.01512. Verified.
- Apple Vision Pro hand/wrist/head poses; end-effector position relative to the robot head mirrors wrist-to-head; wrist orientation absolute; closed-loop IK (Pinocchio), SE(3) group filter on input poses; fingers via dex-retargeting; loop 60 Hz — [arXiv 2407.01512](https://arxiv.org/html/2407.01512)
- Robots: Unitree H1 (two 7-DoF arms, Inspire hands) and Fourier GR-1 (parallel grippers, pinch = gripper) — [arXiv 2407.01512](https://arxiv.org/html/2407.01512)
- Finest tasks: can insertion (5.6 cm can into 7.6 cm slot, about 2 cm clearance derived), pipetting into a 1.5 cm tube, drilling, earplug packing — [arXiv 2407.01512](https://arxiv.org/html/2407.01512)
- User study (4 people), stereo vs mono view: completion 66 vs 91 s (sorting), 58 vs 85 s (insertion); success 100 % vs 71 % (insertion), 100 % vs 50 % (unloading) — [arXiv 2407.01512](https://arxiv.org/html/2407.01512)
- Stated limitation: no haptic feedback, which matters for occluded and tactile-intensive tasks — [arXiv 2407.01512](https://arxiv.org/html/2407.01512)

**C2. Bunny-VisionPro** — Ding et al.; arXiv 2407.03162 (2024). Verified.
- Vision Pro; RELATIVE mapping from an initial human frame to the robot initial frame, with alignment modes when the robot starts; IK with self-collision spheres and a manipulability (singularity) penalty; two xArm-7 + two Ability hands; finger haptics — [arXiv 2407.03162](https://arxiv.org/html/2407.03162)
- Motion-control step 15.93 ms (> 60 Hz); against a bimanual AnyTeleop variant ("AnyTeleop+"): 11 % higher success and 45 % shorter completion time (as worded in the introduction), and policies trained on its data scored on average 22 % higher — [arXiv 2407.03162](https://arxiv.org/html/2407.03162)
- Stated limitation: Vision Pro hand tracking is inaccurate under finger self-occlusion, giving jerky commands — [arXiv 2407.03162](https://arxiv.org/html/2407.03162)

**C3. Open Teach** — Iyer et al.; venue (from memory) CoRL 2024; arXiv 2403.07870. Verified.
- Meta Quest 3 built-in hand tracking at up to 90 Hz; palm frame from wrist + index/pinky knuckles; gripper TOGGLES on a thumb-pinky pinch; a pause function lets the operator halt, reorient and resume — [arXiv 2403.07870](https://arxiv.org/html/2403.07870)
- Robots include a BIMANUAL pair of xArm7 with two-finger grippers (90 Hz control) — [arXiv 2403.07870](https://arxiv.org/html/2403.07870)
- New users, Franka-Allegro: flip cube median 5.5 s (Holo-Dex 6.58 s, AnyTeleop 13.71 s); pinch grasp success 0.8 (Holo-Dex 0, AnyTeleop 0.2); 15 users; average policy success 86 % — [arXiv 2403.07870](https://arxiv.org/html/2403.07870)
- Stated limitation: "Inaccuracies, particularly when fingers are occluded from view, can diminish the quality of hand tracking"; mis-read fingers make pinch-based gripper closing difficult — [arXiv 2403.07870](https://arxiv.org/html/2403.07870)

#### Group D — humanoid whole-body from a single RGB camera

**D1. H2O** — He et al.; venue (from memory) IROS 2024; arXiv 2403.04436. Verified. One 1080p webcam, HybrIK at 30 Hz, eight body keypoint positions (no wrist orientation, no fingers); Unitree H1 without hands; simulation tracking error 166.7 mm global MPJPE; root velocity still from a mocap system; authors: "the 3D pose estimation from the RGB camera is noisy and can suffer from perspective bias" — [arXiv 2403.04436](https://arxiv.org/html/2403.04436)

**D2. OmniH2O** — He et al.; venue (from memory) CoRL 2024; arXiv 2406.08858. Verified. Supports VR (Vision Pro), RGB camera, language, GPT-4o; finger and wrist commands come "directly mapped from the Vision Pro data"; the RGB-camera interface is not characterised separately (no per-interface error or task list); real tracking error 47.94 mm global MPJPE — [arXiv 2406.08858](https://arxiv.org/html/2406.08858)

**D3. HumanPlus** — Fu et al.; venue (from memory) CoRL 2024; arXiv 2406.10454. Verified. ONE RGB camera; WHAM body at 25 fps + HaMeR hands at 10 fps (RTX 4090); 33-DoF H1-based humanoid with Inspire hands and only 1-DoF wrists (wrist angle = relative rotation between forearm and hand orientations); shadowing demos: boxing, cabinet + pot, tossing, piano, table tennis, typing; stated limits: pose estimators "do no work well" under large occlusion; each arm has 5 DoF including wrist so 6-DoF end-effector control is restricted — [arXiv 2406.10454](https://arxiv.org/html/2406.10454)

**D4. MoViC** — Han et al.; arXiv 2611.19998 (Nov 2026). Verified. ONE Logitech BRIO webcam (1080p, 30 fps), SAM 3D Body at about 10 Hz extrapolated to 50 Hz; no finger tracking, wrist orientation not stated; EngineAI PM01 humanoid; bimanual box clamp/lift and bag carry; authors: "monocular reconstruction provides limited depth cues for such fine alignment" — [arXiv 2611.19998](https://arxiv.org/html/2611.19998)

#### Group E — camera plus a hand-held aid

**E1. VITAL** — Kasaei et al.; arXiv 2407.21244 (2024). Verified. ONE external RGB-D camera (D435) + MediaPipe upper-body skeleton, PLUS two Bluetooth selfie sticks carrying ArUco markers (stick gives orientation and the grasp button); two UR5e + Robotiq 2F-140; hand positions relative to a hip-centred frame; correction deltas scaled by factors < 0.1; tasks: bottle collecting, stacking, hammering; no teleoperation latency, time, or tracking numbers — [arXiv 2407.21244](https://arxiv.org/html/2407.21244v1)

#### Systems on the requested list that turned out NOT to be camera/bare-hand
- HATO (Lin et al., arXiv 2404.16823): Meta Quest 2 CONTROLLERS; grip button = finger flexion, thumbstick = thumb, trigger = start/pause arm control (a clutch); two UR5e + Ability hands; the paper argues retargeting-based hand teleoperation adds "unavoidable latency" and is "not intuitive to use" — [arXiv 2404.16823](https://arxiv.org/html/2404.16823)
- MonoDuo (Bajamahal et al., arXiv 2605.29298): teleoperation is by Meta Quest; HaMeR + SAM2 + ICP hand tracking is applied to a human collaborator's hand offline to synthesise a second robot arm, not for live teleoperation — [arXiv 2605.29298](https://arxiv.org/html/2605.29298)
- TelePreview (Guo et al., arXiv 2412.13548): IMU suit + strain-gauge gloves; a foot pedal switches between preview and execute — [arXiv 2412.13548](https://arxiv.org/html/2412.13548v4)

### Inferences
- The fixed-camera bare-hand line of work has produced few new real-robot systems since AnyTeleop (2023); the 2024-2026 activity moved to headsets (Vision Pro / Quest), exoskeleton hybrids (ACE), wrist-worn cameras with SLAM trackers (ViHaTeleop), and phones (TeleDex). Several of those papers give "world-frame wrist pose from an external camera is noisy / occluded" as the explicit reason for moving away.
- The 2025-2026 fixed-camera entries (da Silva, Chiche, Yonemaru, Electronics 2025) are engineering-level demonstrations on pick-and-place with few users; none reports a contact-rich task.
- WiLoR has appeared in teleoperation only as a component (Yonemaru; Chiche as an alternative detector); I did not find a paper whose contribution is a WiLoR/HaMeR-based real-time bimanual teleoperation system.

### Gaps
- OAT (ICRA 2026): full text unreachable; robot platforms, tasks, wrist-accuracy numbers unverified.
- Electronics 2025 dual-manipulator paper: full text blocked; accuracy, latency, clutch unverified.
- "Precise Hand-Arm Teleoperation of Dexterous Robotic Manipulator via Markerless Vision and High Density sEMG Fusion" (IEEE RA-L, DOI 10.1109/LRA.2025.3641037, Dec 2025): only the bibliographic record was found; content not read.
- "Teleoperation System for Service Robots Using a Virtual Reality Headset and 3D Pose Estimation" (PMC12845624; arXiv 2611.01759): page blocked by a verification wall; a search snippet quotes it saying vision-only estimation "remains limited for axial rotations (e.g., elbow and wrist yaw), particularly under occlusions" — UNVERIFIED.
- A Biomimetics 2026 laptop-camera + MediaPipe arm teleoperation paper and CHILD (arXiv 2508.00162) were seen in snippets only.
- Leap Motion / Ultraleap-based bimanual gripper teleoperation for imitation learning (2024-2026): searched, nothing found beyond a 2019 single-arm UR5 chapter.

---

## Q2. Per system: cameras, RGB vs RGB-D, arms on the real robot, effector, finest task, extra input, clutch

### Takeaway
Among fixed-camera bare-hand systems, only Vuong et al. reports a millimetre-level insertion (<= 3 mm clearance, about 10 minutes per trial, one arm, with the second hand consumed as the scale/clutch switch); DexPilot attempted 0.1 mm peg-in-hole with four cameras and called the results unsatisfactory. Extra input channels are common wherever precision is attempted (second hand, pedal, on-screen buttons, finger-count gestures, controller trigger).

### Cited Findings

| System | Cameras on operator | RGB / RGB-D | Real arms | Effector | Finest real task | Extra input / mode switch | Clutch / engage | Source |
|---|---|---|---|---|---|---|---|---|
| DexPilot | 4 fixed | RGB-D | 1 | Allegro hand | NIST peg-in-hole 0.1 mm clearance (unsatisfactory); 2.3 cm block stacking | not stated | initial calibration pose | [1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135) |
| Vuong et al. | 1 fixed | RGB-D | 1 (2 in sim only) | parallel gripper | peg-in-hole <= 3 mm, 9.7 +/- 0.8 min | left hand height sets scale 0.02 / 0.3 | left thumb-pinky touch = scale 0 (pause, re-centre) | [2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396) |
| Robotic Telekinesis | 1 fixed | RGB | 1 | Allegro hand | cup stacking (no clearance given) | none stated | not stated | [2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448) |
| AnyTeleop | 1 in real tests (multi supported) | RGB or RGB-D | 1 | Allegro hand | two-cup stacking 0.7 (no clearance) | none stated | pauses and re-detects on tracking loss | [2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577) |
| DIME | 1 fixed | RGB | 0 (hand only) | Allegro hand | in-hand flip / spin / rotate | calibration poses | not stated | [2203.13251](https://ar5iv.labs.arxiv.org/html/2203.13251) |
| Gao et al. 2023 | 1 fixed | RGB-D | 2 (Baxter) | Inspire hands | cup-in-cup insertion; 9.3 mm tracking error | orientation scaling factor | incremental mapping; clutch not stated | [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/) |
| TeleMoMa (vision) | 1 fixed | RGB-D | 2 (Tiago++) | grippers | dusting, cover table | none stated | not stated | [2403.07869](https://arxiv.org/html/2403.07869) |
| TeleOpBench (vision) | 1 fixed | RGB (monocular) | 2 | 6-DoF dexterous hands | pen into brush pot: 0 %; ball into mug: 20 % | none stated | not stated | [2505.12748](https://arxiv.org/html/2505.12748) |
| da Silva et al. | 1 fixed | RGB-D (D435i) | 1 (Spot arm) | jaw gripper | pick-and-place of a can; 0.07 m mean error | finger count = mode; palm/fist = gripper | not stated | [2508.14994](https://arxiv.org/html/2508.14994v2) |
| Yonemaru et al. | 1 fixed | RGB-D (D435) + WiLoR | 1 (UR3) | Robotiq 2F-85 | pushing/grasping 120x20x20 mm cuboids | approach axis fixed downward | not stated | [2502.08452](https://arxiv.org/html/2502.08452) |
| Hand Shadowing | 1 on glasses | RGB-D | 1 (SO-ARM101) | gripper | 5 cm cube pick; 36.4 mm IK error; offline 5 FPS | gripper mode selector | none (absolute mapping) | [2603.11383](https://arxiv.org/html/2603.11383) |
| Transteleop | 1 on forearm + IMU suit | depth | 1 (+ left gripper for handover) | Shadow hand | pushing to < 5 mm: 80 % | IMU suit for the arm | not stated | [2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212) |
| ACE | 2 on exoskeleton | RGB | 2 | hands or grippers | soldering, pipetting shown; 3 mm tape test | exoskeleton encoders for wrist | not stated | [2408.11805](https://arxiv.org/html/2408.11805v1) |
| VITAL | 1 fixed + 2 selfie sticks | RGB-D | 2 (UR5e) | Robotiq 2F-140 | stacking, hammering | selfie-stick button; ArUco for orientation | switch between correction and full teleop | [2407.21244](https://arxiv.org/html/2407.21244v1) |
| Open-TeleVision | headset | headset tracking | 2 | Inspire hands / grippers | can insertion (~2 cm clearance), pipetting (1.5 cm tube) | ending gesture | not stated | [2407.01512](https://arxiv.org/html/2407.01512) |
| Bunny-VisionPro | headset | headset tracking | 2 | Ability hands | scissor pickup, coffee preparation | none stated | alignment modes at start | [2407.03162](https://arxiv.org/html/2407.03162) |
| Open Teach | headset | headset tracking | 1 or 2 | Allegro / 2-finger grippers | "USB insertion" named as high-precision (no number) | pinch toggles gripper; resolution adjustment | pause function | [2403.07870](https://arxiv.org/html/2403.07870) |
| HumanPlus | 1 fixed | RGB | humanoid, 2 arms | Inspire hands, 1-DoF wrists | typing; piano | none stated | not stated | [2406.10454](https://arxiv.org/html/2406.10454) |
| H2O | 1 fixed webcam | RGB | humanoid, no hands | none | box catch and drop | mocap for root velocity | not stated | [2403.04436](https://arxiv.org/html/2403.04436) |
| MoViC | 1 fixed webcam | RGB | humanoid, 2 arms | no finger control | bimanual box clamp/lift | none stated | not stated | [2611.19998](https://arxiv.org/html/2611.19998) |

Additional facts on extra inputs in neighbouring (non-camera) systems, as evidence of how precision is obtained elsewhere:
- A leader-device system for a Piper-class 6-joint arm (Global-Local Interface, Zhou et al., arXiv 2502.09960) uses two pairs of FOOT PEDALS to switch between coarse joint-replica mode and fine haptic-stylus Cartesian mode with motion scaling, and shows key insertion, needle threading (eye of about 1.5 mm radius) and SIM-pin insertion; nested-bucket picking 6/7 with switching vs 3/7 coarse-only — [arXiv 2502.09960](https://ar5iv.labs.arxiv.org/html/2502.09960)
- TelePreview uses a foot pedal to switch preview/execute; HATO uses the controller trigger to start/pause arm control — [arXiv 2412.13548](https://arxiv.org/html/2412.13548v4); [arXiv 2404.16823](https://arxiv.org/html/2404.16823)
- TeleDex exposes on-screen buttons to lock axes, reset the reference frame, and change motion scaling — [arXiv 2603.17065](https://arxiv.org/html/2603.17065)
- TelePreview notes for vision-based systems that raising the motion scale factor to enlarge the workspace makes fine-grained tasks harder — [arXiv 2412.13548](https://arxiv.org/html/2412.13548v4)

### Inferences
- In Vuong et al. the constant-scale ablation failing peg-in-hole within 15 minutes is direct evidence that, with camera-tracked hands, variable motion scaling was necessary for millimetre-level insertion; their solution spends the second hand on it, which rules out bimanual use of that design.
- No camera-based bare-hand system in this table changes scale or mode automatically; every one that changes it uses an explicit operator signal (second hand, finger count, button, pedal).

### Gaps
- Clutch behaviour is undocumented in most papers (AnyTeleop, Telekinesis, TeleMoMa-vision, TeleOpBench-vision): "not stated" in the full text, not "absent".
- No paper in the table reports a screw-thread start or a nut/bolt task by camera teleoperation. Transteleop names "screw tightening" as something its data cannot cover.

---

## Q3. Is there any real-robot result with a single camera driving two arms from two bare hands on a precise / contact-rich task?

### Takeaway
I did not find one. Single-camera, two-bare-hands, two-real-arms results exist only for coarse tasks (box carry, cup-in-cup, handover, cloth/table tasks, bimanual pot or box lifting), and the one benchmark that includes precise bimanual tasks reports 0-10 % success for its monocular-vision pipeline. This is "not found after targeted searching", not proof of absence.

### Cited Findings
- Closest positive result: Gao et al. 2023, one RGB-D camera, Baxter two arms + Inspire hands, box carry and cup-in-cup insertion, about 9.3 mm tracking error and about 0.68 s delay, 2 pilots x 3 trials — [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/)
- TeleOpBench real-world, monocular vision, dual-arm dexterous (success % / time s): push_cube 100 / 14.41; pick_cube 70 / 30.79; pick_place_cube 80 / 14.95; uprear_cup 40 / 24.79; ball_trashcan 60 / 23.11; ball_mug 20 / 26.21; ball_bimanual 0; pot_bimanual 40 / 26.34; pot_tomato_plate 10 / 53.34; pen_brushpot 0 — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- TeleMoMa vision-only on bimanual Tiago++: coarse tasks, 3 failures in 12 dusting trials from pose-tracking noise — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- Vuong et al.: millimetre-level insertion (<= 3 mm) with one RGB-D camera, but one real arm; two arms only in simulation, and the left hand is used as the scale/clutch controller — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- VITAL: one RGB-D camera, two UR5e, but orientation and grasp come from hand-held selfie sticks with ArUco markers (not bare hands) and tasks are bottle collecting, stacking, hammering — [arXiv 2407.21244](https://arxiv.org/html/2407.21244v1)
- HumanPlus and MoViC: one RGB camera driving two humanoid arms; tasks are typing/piano/cabinet (HumanPlus, 1-DoF wrists) and box clamp/bag carry (MoViC, no fingers) — [arXiv 2406.10454](https://arxiv.org/html/2406.10454); [arXiv 2611.19998](https://arxiv.org/html/2611.19998)
- Electronics 2025 (D435 + MediaPipe, two 6-DoF arms, object transfer between arms) — UNVERIFIED snippet — [MDPI Electronics 14/19/3897](https://www.mdpi.com/2079-9292/14/19/3897)
- OAT (ICRA 2026) claims multi-arm support from a single RGB camera — UNVERIFIED snippet; tasks unknown — [White Rose eprint 238695](https://eprints.whiterose.ac.uk/id/eprint/238695)
- Headset-camera systems do reach bimanual tasks with moderate precision (Open-TeleVision can insertion with about 2 cm clearance; Open Teach bimanual xArm7 at 90 Hz and a named USB insertion), but the camera is head-worn, not a single fixed camera — [arXiv 2407.01512](https://arxiv.org/html/2407.01512); [arXiv 2403.07870](https://arxiv.org/html/2403.07870)
- For contrast, the precise bimanual results that exist use leader devices: GELLO USB-cable plugging 0.83 success on two UR5 (VR controllers 0.5, SpaceMouse 0.58); Global-Local Interface needle threading and key insertion — [arXiv 2309.13037](https://ar5iv.labs.arxiv.org/html/2309.13037); [arXiv 2502.09960](https://ar5iv.labs.arxiv.org/html/2502.09960)

### Inferences
- The combination {one fixed RGB-D camera, two bare hands, two arms with parallel grippers, mm-level insertion or thread starting, real robot, measured success/time} appears unoccupied in the literature I could reach. The nearest neighbours each miss one element: Vuong (one arm, second hand used as switch), Gao (coarse tasks, dexterous hands, 9.3 mm error), TeleOpBench (fails), VITAL (hand-held sticks), headset systems (not a fixed camera).
- TeleOpBench's 0 % on pen-into-brush-pot for vision, against 70-100 % for the other three modalities, is the strongest published quantitative statement that today's off-the-shelf monocular pipeline cannot do precise bimanual placement.

### Gaps
- Could not open OAT and Electronics 2025 full texts, so their bimanual tasks are unconfirmed.
- Did not search Chinese-language venues, theses, or non-indexed workshop papers; GitHub/LeRobot community projects (webcam + MediaPipe for SO-100/ALOHA-class arms) were searched for but no paper with measured results was found — code-only projects may exist.

---

## Q4. How is wrist ORIENTATION obtained and how reliable is it? Occlusion, depth noise, jitter filtering, latency

### Takeaway
Four ways of getting wrist orientation recur: a mesh regressor's global orientation (FrankMocap / HaMeR / WiLoR class), analytic frames from palm keypoints, PnP between a canonical hand and detected keypoints, or giving up on vision for the wrist (IMU, exoskeleton encoders, SLAM tracker, ARKit). Almost nobody quantifies orientation error; the published statements are qualitative and negative ("coarse", "inaccurate and noisy", "incorrect estimates"). Filters are simple (EMA, low-pass, Kalman, SE(3) interpolation), and end-to-end latency is rarely measured; the reported values are about 0.2 s offline per frame, about 0.68 s, and about 1 s.

### Cited Findings

Orientation source
- Regressor global orientation: Vuong (FrankMocap on a MediaPipe crop); Telekinesis (SMPL-X chain refined by the hand estimator's global orientation) — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396); [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- PnP on keypoints with depth: AnyTeleop (RGB-D), From One Hand to Multiple Hands — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577); [arXiv 2204.12490](https://ar5iv.labs.arxiv.org/html/2204.12490)
- Analytic palm frame: Open Teach (wrist + index/pinky knuckles); Gao et al. (palm normal + wrist-to-MCP axis); da Silva (palm normal from landmarks 0, 5, 17, roll only); Hand Shadowing (axes from thumb-MCP/index-MCP and a pointing direction); TeleMoMa (palm relative to hip) — [arXiv 2403.07870](https://arxiv.org/html/2403.07870); [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/); [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2); [arXiv 2603.11383](https://arxiv.org/html/2603.11383); [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- Orientation deliberately reduced: Yonemaru fixes the approach axis downward and takes only yaw from thumb/index tips; HumanPlus uses a 1-DoF wrist angle; H2O tracks positions only — [arXiv 2502.08452](https://arxiv.org/html/2502.08452); [arXiv 2406.10454](https://arxiv.org/html/2406.10454); [arXiv 2403.04436](https://arxiv.org/html/2403.04436)
- Vision abandoned for the wrist: Transteleop (IMU suit), ACE (exoskeleton encoders), ViHaTeleop (VSLAM tracker), TeleDex (ARKit phone pose), VITAL (ArUco on a stick) — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212); [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1); [arXiv 2608.16572](https://arxiv.org/html/2608.16572v1); [arXiv 2603.17065](https://arxiv.org/html/2603.17065); [arXiv 2407.21244](https://arxiv.org/html/2407.21244v1)

Reliability statements
- TeleOpBench: "low frame-rate, coarse wrist-orientation estimates, and occlusion limit it to easy tasks" — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- ACE: "Wrist pose estimation in the world coordinate can also be inaccurate and noisy" — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)
- Telekinesis: the body estimator "can produce incorrect estimates for the rotation of the right-hand wrist" — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448)
- AnyTeleop: unreliable pose under self-occlusion; multiple cameras suggested for tasks with significant hand rotation; RGB-only wrist position has larger error than with depth — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Vuong: claims hand pose estimation is "accurate enough" for mm-level peg-in-hole, but gives no tracking error — [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)
- Hand Shadowing: thumb/index detection fails at some hand orientations (tiles 6-9 of the grid were excluded for this reason) — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- H2O: RGB pose is "noisy and can suffer from perspective bias", and "latency and error from RGB cameras and pose estimation also lead to an inevitable trade-off" — [arXiv 2403.04436](https://arxiv.org/html/2403.04436)
- Position-error numbers that do exist: DexPilot 9.7 mm keypoint error (4 RGB-D cameras); Gao 9.3 mm; da Silva 70 mm mean vs OptiTrack (growing with wrist speed); Hand Shadowing 36.4 mm (IK tracking, 5-DoF arm); ACE 1 mm FK / 3 mm end-to-end (encoders, for contrast) — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135); [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/); [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2); [arXiv 2603.11383](https://arxiv.org/html/2603.11383); [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)

Occlusion handling
- Multi-camera fusion choosing the most confident view (AnyTeleop); four-camera point-cloud fusion (DexPilot) — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577); [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135)
- Camera that moves with the hand (Transteleop, ACE, ViHaTeleop) — [arXiv 2003.05212](https://ar5iv.labs.arxiv.org/html/2003.05212); [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1); [arXiv 2608.16572](https://arxiv.org/html/2608.16572v1)
- Fallback rules: Hand Shadowing substitutes landmarks, holds the last valid gripper angle, rejects a pose if < 50 % of landmarks have valid depth, and uses an EMA-based heuristic that cut left/right hand swaps from 5.6 % to 2.8 % — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- Inter-hand occlusion: listed as a failure mode (Telekinesis); hand-over-hand occlusion made ball_bimanual 0 % even for Vision Pro in TeleOpBench — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448); [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- Object-induced occlusion: Hand Shadowing in-the-wild success fell to 7/75 (9.3 %) — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)

Depth noise
- Median of a 5x5 depth window and rejection of > 25 cm jumps (da Silva); valid-depth range 0.1-5.0 m and reflective packaging named as a failure source (Hand Shadowing); Vuong's monocular-depth variant knocked an object over — [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2); [arXiv 2603.11383](https://arxiv.org/html/2603.11383); [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396)

Jitter filters
- First-order low-pass on joint angles (DexPilot); EMA alpha 0.25 + outlier clipping + interpolation (Telekinesis); temporal-smoothness term inside retargeting (AnyTeleop, ACE, Bunny-VisionPro); landmark EMA 0.8 + joint EMA 0.5 (Hand Shadowing); EMA 0.5 (da Silva); Kalman (TeleOpBench vision); SE(3) group filter (Open-TeleVision); 10-sample moving average (Jia et al., IMU interface) — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135); [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448); [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577); [arXiv 2603.11383](https://arxiv.org/html/2603.11383); [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2); [arXiv 2505.12748](https://arxiv.org/html/2505.12748); [arXiv 2407.01512](https://arxiv.org/html/2407.01512); [arXiv 2410.15414](https://arxiv.org/html/2410.15414v1)
- Vuong, TeleMoMa (vision), Yonemaru, VITAL, Open Teach: no live filter described — sources as in Q1.

Latency and rate
- End-to-end figures actually reported: DexPilot about 1 s; Gao about 0.68 s; Hand Shadowing 213 ms per frame offline; Vuong estimator 10 Hz with a robot controller needing 2-3 s per pose; da Silva about 5 Hz command loop — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135); [PMC10499487](https://pmc.ncbi.nlm.nih.gov/articles/PMC10499487/); [arXiv 2603.11383](https://arxiv.org/html/2603.11383); [arXiv 2106.14396](https://ar5iv.labs.arxiv.org/html/2106.14396); [arXiv 2508.14994](https://arxiv.org/html/2508.14994v2)
- Module-level only: AnyTeleop about 26 + 9 + 8 ms; Bunny-VisionPro 15.93 ms motion-control step; Telekinesis about 25 Hz pipeline; HumanPlus HaMeR 10 fps on an RTX 4090 — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577); [arXiv 2407.03162](https://arxiv.org/html/2407.03162); [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448); [arXiv 2406.10454](https://arxiv.org/html/2406.10454)
- Not reported at all: Telekinesis (end-to-end), TeleMoMa, TeleOpBench (no latency, frame-rate or tracking-error numbers for any modality), Open Teach ("low latency" only), TeleDex, ViHaTeleop — sources as in Q1.
- Survey remark: 2507.11840 says teleoperation systems show latencies "exceeding tens of milliseconds" in one section and "several milliseconds" in another (internally inconsistent) — [arXiv 2507.11840](https://arxiv.org/html/2507.11840v2)

### Inferences
- There is no published benchmark of wrist ORIENTATION error (degrees) for camera-based teleoperation against a ground-truth tracker; position error against mocap appears once (da Silva, 70 mm). A measured orientation-accuracy and latency characterisation of a modern estimator (WiLoR/HaMeR class + depth) in a teleoperation loop would be new data.
- A system at about 0.2 s end-to-end would be at or below every end-to-end camera-teleoperation latency I found reported (0.21 s offline, 0.68 s, about 1 s), but most recent systems report only module timings, so the comparison set is thin.
- Systems that needed precision removed orientation freedom (fixed approach axis, roll-only, 1-DoF wrist) or moved the wrist measurement off the camera; full 6-DoF wrist orientation from a single fixed camera during contact is the least-supported part of the stack.

### Gaps
- No paper found that reports orientation jitter (deg RMS) at rest or orientation error as a function of palm angle to the camera.
- No paper found that evaluates temporal hand-pose models or the One-Euro filter specifically for teleoperation command quality; filter choice is never ablated except Hand Shadowing's jerk reduction (57-68 %).

---

## Q5. User studies: camera-based bare-hand teleoperation vs VR controllers / leader-follower / SpaceMouse; quality of trained policies

### Takeaway
Head-to-head device studies that include a camera-based bare-hand arm exist but are few: TeleOpBench (vision loses to VR, exoskeleton and IMU mocap on all but the easiest task), TeleMoMa (vision roughly as fast as VR on coarse tasks but the only modality with failures), HumanPlus (single-RGB shadowing fastest on one coarse task), and Open Teach (headset hand tracking vs AnyTeleop). I found NO study comparing camera-based bare-hand teleoperation with a leader-follower arm or a SpaceMouse on completion time or success, and NO study comparing the downstream policy quality of fixed-camera bare-hand data with leader-follower data.

### Cited Findings

Vision vs other devices, teleoperation performance
- TeleOpBench real-world (success % / time s; Vision | VR (Vision Pro) | Exoskeleton | Xsens+Manus): pick_cube 70/30.79 | 100/9.82 | 100/9.77 | 100/8.31; pick_place_cube 80/14.95 | 100/10.16 | 100/8.48 | 100/6.12; uprear_cup 40/24.79 | 70/14.32 | 80/15.22 | 90/11.33; ball_mug 20/26.21 | 90/13.86 | 60/16.75 | 100/8.18; pot_bimanual 40/26.34 | 100/11.18 | 100/5.49 | 100/12.02; pot_tomato_plate 10/53.34 | 90/36.32 | 80/22.43 | 100/17.97; pen_brushpot 0 | 80/24.31 | 70/27.49 | 100/16.47; ball_bimanual 0 | 0 | 70/24.82 | 90/12.90; push_cube 100/14.41 | 100/15.29 | 90/18.47 | 100/10.44 — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- TeleOpBench caveats: the simulation study had four participants; no latency or tracking-error numbers; no haptics in any modality — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)
- HumanPlus (6 participants, 3 trials, "Rearrange Objects"): single-RGB shadowing 5.20 s; kinesthetic teaching 6.60 s; ALOHA 7.15 s; Meta Quest 8.87 s; shadowing needs 1 operator and about 50 USD (the fetch tool notes the table layout was partly garbled) — [arXiv 2406.10454](https://arxiv.org/html/2406.10454)
- TeleMoMa (12 participants): cover-table "comparable across teleoperation modalities"; dusting: pure VR slower than Vision or VR+Vision, but Vision had 3/12 failures; numeric times only in a figure — [arXiv 2403.07869](https://arxiv.org/html/2403.07869)
- Open Teach (15 new users): Quest hand tracking vs AnyTeleop (fixed camera) on Franka-Allegro: flip cube 5.5 s vs 13.71 s median, pinch grasp success 0.8 vs 0.2; arm tasks could not be compared because the others' arm retargeting code was not open — [arXiv 2403.07870](https://arxiv.org/html/2403.07870)
- Bunny-VisionPro vs "AnyTeleop+": 11 % higher success, 45 % shorter completion time — [arXiv 2407.03162](https://arxiv.org/html/2407.03162)
- Telekinesis and AnyTeleop compare only with other camera systems on the ten-task set, 10 trials per task — [arXiv 2202.10448](https://ar5iv.labs.arxiv.org/html/2202.10448); [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)

Reference studies without a camera arm (for baselines the lab could compare against)
- GELLO (12 participants, two UR5, 5 tasks): average success GELLO 0.92, VR controllers 0.72, SpaceMouse 0.63; USB plugging 0.83 / 0.5 / 0.58; the paper remarks "both VR and camera-based solutions can suffer from occlusion and additional latency" — [arXiv 2309.13037](https://ar5iv.labs.arxiv.org/html/2309.13037)
- ACE vs GELLO (6 operators, simulated reaching): small targets 97.1 % vs 47.6 % — [arXiv 2408.11805](https://arxiv.org/html/2408.11805v1)
- Smith and Kennedy (25 participants; HoloLens 2 hand-ray pinch interface vs SpaceMouse vs kinesthetic; includes PEG-in-HOLE and RING-on-PEG): teleoperation took about 1.5-2x longer than kinesthetic and was "up to four times less successful"; MR vs SpaceMouse differed significantly only on peg-in-hole (p = 0.0288) and ring-on-peg (p = 0.0081); numeric means only in figures — [arXiv 2409.18394](https://arxiv.org/html/2409.18394v3)
- Jia et al. (7 subjects; IMU+sEMG armbands vs Omega.7): pick-and-place 82 % vs 83 %, 20.8 s vs 19.4 s — [arXiv 2410.15414](https://arxiv.org/html/2410.15414v1)

Policy quality as a function of the interface
- AnyTeleop (simulation, policies from its data vs data from the earlier single-camera system): arm-hand Relocate 70.0 +/- 9.8 vs 40.3 +/- 36.7; Flip Mug 53.7 +/- 24.0 vs 36.0 +/- 32.4; Open Door 79.7 +/- 15.5 vs 51.3 +/- 30.7 — [arXiv 2307.04577](https://ar5iv.labs.arxiv.org/html/2307.04577)
- Bunny-VisionPro data vs AnyTeleop+ data: average 22 % higher policy success over three tasks and three policy classes (ACT, Diffusion Policy, DP3) — [arXiv 2407.03162](https://arxiv.org/html/2407.03162)
- Li, Cui and Sadigh, "How to Train Your Robots? The Impact of Demonstration Modality on Imitation Learning" (arXiv 2503.07017): kinesthetic vs VR controller vs SpaceMouse (no camera hand tracking); kinesthetic data gave the best policies on tasks without strong contact; mixing a small amount of kinesthetic data with VR data gave about 20 % higher success on average than single-modality data — [arXiv 2503.07017](https://arxiv.org/html/2503.07017v1)
- Hand Shadowing: its camera/IK pipeline (86.7 %) is reported alongside policies trained on leader-follower data (ACT 92 %); no policy was trained on the camera-derived data for comparison — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
- The dexterous-IL survey notes interfaces with high fidelity and low latency "generally enable richer demonstrations" and lists tracking precision, latency, control bandwidth and feedback resolution as the evaluation criteria — [arXiv 2504.03515](https://arxiv.org/html/2504.03515v5)

### Inferences
- The only like-for-like, multi-device evidence involving a monocular camera (TeleOpBench) is strongly negative for precise tasks and uses a body-pose (SMPLer-X) pipeline with dexterous hands; nothing equivalent exists for an RGB-D, hand-centric, gripper pipeline, so a controlled study against a leader arm on the same robot would be new evidence either way.
- Where vision "wins" (HumanPlus, TeleMoMa dusting), the task is coarse and whole-body; the advantage reported is setup cost, single operator, and natural motion rather than precision.
- Policy-quality claims between interfaces are confounded by the systems being different in several respects at once (tracking source, retargeting, collision handling); no study isolates the effect of pose-estimation noise on the trained policy.

### Gaps
- Not found: camera bare-hand vs leader-follower (GELLO/ALOHA-style) on the same arm with completion time, success and NASA-TLX.
- Not found: camera bare-hand vs SpaceMouse.
- Not found: policy success from fixed-camera bare-hand demonstrations vs leader-follower demonstrations on the same task.
- Not found: Quest/Vision Pro hand tracking vs controllers for bimanual robot teleoperation with downstream policy success (searched; only general VR-HCI studies surfaced).

---

## Q6. What do recent surveys say are the open problems of vision-based teleoperation?

### Takeaway
Surveys consistently list the same weaknesses for vision-based teleoperation — occlusion (especially with a single fixed camera), lighting/background sensitivity, limited 3D/depth precision, vision-processing latency, sensitivity to fast motion and pose-estimation error — and, for teleoperation in general, the absence of force/tactile feedback in contact-rich tasks and the lack of metrics linking interface design to policy performance. I did not find a 2024-2026 survey devoted specifically to vision-based teleoperation.

### Cited Findings
- "Dexterous Manipulation through Imitation Learning: A Survey" (An et al., arXiv 2504.03515, v5 Dec 2025), Table VI: vision-based = low cost, easy to deploy, no wearables; limitations = occlusion, lighting, limited 3D precision and depth estimation, latency from vision processing. Mocap gloves = accurate and fast but costly and need calibration. VR/AR = intuitive but limited haptic realism. Exoskeleton/bilateral = high fidelity but bulky and expensive — [arXiv 2504.03515](https://arxiv.org/html/2504.03515v5)
- Same survey, verbatim: "their accuracy in capturing hand movements is often compromised by factors such as occlusion, lighting"; "These methods still suffer from occlusion issues due to the single fixed camera setting." — [arXiv 2504.03515](https://arxiv.org/html/2504.03515v5)
- Same survey, future directions: low-cost capture, shared autonomy to reduce operator effort, standardised protocols and data-quality metrics; "The high cost and complexity of data collection pose barriers to scaling IL for dexterous manipulation." — [arXiv 2504.03515](https://arxiv.org/html/2504.03515v5)
- "Data Pyramid for Embodied Manipulation: A Survey" (Ye et al., arXiv 2607.24744, v3 Nov 2026), Sec. 2.3.2: vision-based teleoperation infers motion "without requiring physical markers or dedicated wearable sensors", is "a low-cost and accessible interface", but performance "remains sensitive to occlusion, fast motion, and pose-estimation errors"; device-mediated (VR) inputs "may introduce latency, scaling ambiguities, and reduced precision" for contact-intensive tasks; leader-follower is precise but depends on "specialized, and often embodiment-specific, hardware" — [arXiv 2607.24744](https://arxiv.org/html/2607.24744v3)
- Same survey: calls for teleoperation offering "simpler, smoother, and more intuitive control" while preserving fine-grained trajectories and interaction feedback, and suggests the degree of shared-autonomy assistance be reported as a dataset property (its Section 8 on challenges was beyond the part I could read) — [arXiv 2607.24744](https://arxiv.org/html/2607.24744v3)
- "The Developments and Challenges towards Dexterous and Embodied Robotic Manipulation: A Survey" (Li et al., arXiv 2507.11840, v2 Nov 2025): "most of the current telerobotic systems are "weakly coupled" systems based only on visual feedback"; missing force/tactile feedback makes human haptic skill hard to capture in contact-rich tasks; "How to ensure the agility of the telerobotic system remains an understudied critical issue"; proposes high-DoF haptic teleoperation as the direction — [arXiv 2507.11840](https://arxiv.org/html/2507.11840v2)
- "Teleoperation of Humanoid Robots: A Survey" (Darvish et al., arXiv 2301.04317, 2023): for camera-based motion capture "The main problems with these methods are the occlusion and the low portability of the setup"; open issues include retargeting, delay ("time delay can represent a destabilizing factor"), and evaluation ("Designers need metrics to evaluate the teleoperation systems", which are "highly task-dependant") — [arXiv 2301.04317](https://ar5iv.labs.arxiv.org/html/2301.04317)
- Statements in system papers that function as problem lists: TelePreview (hands must stay in the camera field of view; raising the scale factor hurts fine tasks; overlapping fingers hard; keypoint retargeting computationally heavy) — [arXiv 2412.13548](https://arxiv.org/html/2412.13548v4); TeleMoMa (occlusion, camera placement, need for better pose-tracking models) — [arXiv 2403.07869](https://arxiv.org/html/2403.07869); DexPilot ("The lack of tactile feedback makes precision tasks difficult to complete") — [arXiv 1910.03135](https://ar5iv.labs.arxiv.org/html/1910.03135); HATO (retargeting adds "unavoidable latency") — [arXiv 2404.16823](https://arxiv.org/html/2404.16823)
- TeleOpBench names missing haptic feedback and a loco-manipulation benchmark as its open items; it is the only cross-modality benchmark with a vision arm that I found — [arXiv 2505.12748](https://arxiv.org/html/2505.12748)

### Inferences
- Synthesising Q1-Q6, the items that the literature leaves open for a fixed-camera bare-hand system specifically are: (1) precise, contact-rich tasks on a real robot, above all bimanual ones, with measured success and time; (2) quantified wrist-orientation accuracy and end-to-end latency against ground truth; (3) fine/coarse scaling and clutching without consuming a hand, pedal or keyboard; (4) robustness to self-, inter-hand and object occlusion with one camera; (5) controlled comparison with leader-follower / VR on the same robot, including the quality of policies trained from the data; (6) feedback for contact when there is nothing on the operator's hand.
- Surveys treat vision-based teleoperation as the cheap, low-precision option and point future work at haptic and wearable devices; none of the surveys read here cites a result that would overturn that ranking for precise tasks, so a positive precise-task result with a single camera would run against the stated consensus.
- Benchmarks are a recognised need (dexterous-IL survey roadmap; Darvish; TeleOpBench), and TeleOpBench does not report latency or tracking error per modality, so standardised measurement itself is still open.

### Gaps
- No dedicated 2024-2026 survey of vision-based teleoperation was found; the statements above come from broader surveys' teleoperation subsections.
- Could not read: Section 8 of the Data Pyramid survey; the data-collection section (7.1) of "Towards a Unified Understanding of Robot Manipulation" (arXiv 2510.10903; page truncated); the teleoperation tables of "Dexterous Robotic Hands in the Foundation-Model Era" (arXiv 2611.06724; PDF not decodable by the fetch tool). Their positions on vision-based teleoperation are therefore unrecorded here.
- A 2026 review of teleoperation in hazardous environments (Complex Engineering Systems 6:15) was opened but does not cover markerless data-collection teleoperation.
