# Vision-based / bare-hand / low-cost teleoperation and its effect on demonstration data

Literature notes, compiled 2026-12-06. 74 entries; every entry was opened (arXiv record, project page, proceedings / repository page, or publisher metadata via Semantic Scholar for the five papers not on arXiv); full texts were read through arXiv HTML where available, otherwise only the abstract, as stated per entry. Relevance: 3 = must read, 2 = related, 1 = background. `[have]` marks PDFs the team already holds.

Venue rule: taken from the arXiv Comments field, the project page, or the publisher record (DOI). "venue not verified" means no such source stated a venue.

## Reading order (relevance 3, ranked)

1. Scalable, Intuitive, Mixed Reality-Based Semi-Autonomous Robotic Telemanipulation for the Execution of a Fine-Grained Bimanual Task (IROS 2026)
2. Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (CoRL 2026 (Spotlight))
3. TeleOpBench: A Simulator-Centric Benchmark for Dual-Arm Dexterous Teleoperation (venue not verified)
4. Bimanual Dexterity for Complex Tasks (CoRL 2024)
5. From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation (arXiv preprint)
6. Bridging Handheld and Teleoperated Supervision for Contact-Rich Manipulation via State-Gated Experts (arXiv preprint)
7. Human-in-the-Loop Task and Motion Planning for Imitation Learning (CoRL 2023)
8. Hidden Variables Behind Real-Robot Data Quality: Lessons from Hundreds of Thousands of Hours (arXiv preprint (technical report))
9. Single RGB-D Camera Teleoperation for General Robotic Manipulation `[have]` (venue not verified)
10. AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System `[have]` (RSS 2023)
11. ACE: A Cross-Platform Visual-Exoskeletons System for Low-Cost Dexterous Teleoperation (CoRL 2024)
12. Stiffness Copilot: An Impedance Policy for Contact-Rich Teleoperation (IROS 2026)
13. SharedAssembly: A Data Collection Approach via Shared Tele-Assembly (venue not verified)
14. Hybrid Imitation Learning: Teleoperation Augmentation Primitives that Policies Learn to Trigger (venue not verified)
15. FACTR 2: Learning External Force Sensing for Commodity Robot Arms Improves Policy Learning `[have]` (CoRL 2026)
16. FACTR: Force-Attending Curriculum Training for Contact-Rich Policy Learning (RSS 2025)
17. GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators (IROS 2024)
18. Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware (RSS 2023)
19. DexPilot: Vision-Based Teleoperation of Dexterous Robotic Hand-Arm System (ICRA 2020)
20. Pose Retargeting from a Single RGB Camera: Optimization-Based Hand Pose Retargeting and Wrist Pose Estimation `[have]` (ICRA 2026)
21. Hand2Robot: An End-user Friendly Demonstration Collection Framework to Facilitate Home Deployment of Imitation Learning (arXiv preprint)
22. ObjRetarget: An Object-Aware Motion Retargeting Framework with Anthropomorphic Arm Constraints and Polyhedral Hand Modeling `[have]` (IROS 2026)
23. A Monocular Vision-based Robotic Arm Teleoperation Method for Human Arm Configuration Imitation `[have]` (IROS 2025)
24. Training Humans to Teach Robots: Upskilling, Transfer and Retention of Visuomotor Demonstration Skills (arXiv preprint)
25. Perfect Demo Makes Poor Teacher: Learning Robust Alignment from Critical Motion Segments (arXiv preprint)
26. The Relative Value of Demonstration Data: Execution Time Limits and Operator Mixtures in Behavior Cloning (arXiv preprint)
27. How to Train Your Robots? The Impact of Demonstration Modality on Imitation Learning (ICRA 2025)
28. Data Quality in Imitation Learning (NeurIPS 2023)
29. Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections (NeurIPS 2025)
30. Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (Science Robotics 10(105), 2025)
31. FurnitureBench: Reproducible Real-World Benchmark for Long-Horizon Complex Manipulation (RSS 2023 (journal version: IJRR 44, 2025))
32. JUICER: Data-Efficient Imitation Learning for Robotic Assembly (IROS 2024)
33. Learning Beyond What Humans Can Demonstrate (CoRL 2026)

## Cross-cutting facts from the verified papers

- Camera-only hand input, reported errors: 59 mm RMSE wrist-to-wrist with one RGB-D camera (From Perception to Assistance); 36.4 mm IK position error and 213 ms per frame with MediaPipe + depth (Vision-Based Hand Shadowing); 9.7 mm keypoint error but about 1 s latency with four RGB-D cameras (DexPilot); 3-4 cm metric wrist error for fine-tuned WiLoR / HaWoR / HaMeR on the WinDEX benchmark; elbow depth error 8-11 cm under self-occlusion (Seeing Through Occlusion).
- Same-task interface comparisons: monocular vision about 49% mean success vs near 100% for inertial MoCap (TeleOpBench); Vision Pro 40-70% vs gloves + teacher arms 75-95% (Bidex); GELLO 0.92 vs VR controller 0.72 vs SpaceMouse 0.63 (GELLO); camera-only AnyTeleop 0.2 vs Quest 3 hand tracking 0.8 on a pinch grasp for new users (OPEN TEACH).
- Latency: 0 -> 200 ms extra latency doubles completion time for a 2 cm target; recommended end-to-end budget below about 100 ms (Hidden Variables). ALOHA: 5 Hz instead of 50 Hz control is about 62% slower.
- Tight tolerances reached by teleoperation in the verified set, and with what: 0.02-0.25 mm (bilateral Franka + shared autonomy, SharedAssembly); 0.3 mm (OptiTrack hand pose + stiffness copilot); < 1 mm (GELLO + residual copilot); 1 mm (Vision Pro hand tracking + semi-autonomy); 3 mm (single RGB-D camera, about 10 min per trial); 0.1 mm attempted and mostly failed (DexPilot).
- Data from assisted or phase-split collection trains better policies than plain teleoperation on precise tasks: 11/20 vs 1/20 (Residual Copilot, gear meshing); 77% vs 3% (IROS 2026 semi-autonomous peg-in-hole); 100% vs 15.3% (HITL-TAMP, Square Broad); 67% vs 38% (Hybrid Imitation Learning, unscrewing).

## 1. Camera-only / bare-hand teleoperation (hand pose from RGB or RGB-D)

### Single RGB-D Camera Teleoperation for General Robotic Manipulation `[have]`
- **Quan Vuong et al., 2021** | arXiv preprint (no venue stated on arXiv or project page; Semantic Scholar lists arXiv only) (venue not verified) | relevance 3 | arXiv:2106.14396
- Links: https://arxiv.org/abs/2106.14396 ; https://sites.google.com/view/manipulation-teleop-with-rgbd
- Interface and sensing: One RGB-D camera facing the operator. MediaPipe 2D hand keypoints + FrankMocap wrist orientation + depth deprojection for wrist position. Controls one arm with a parallel gripper (gripper from thumb-index distance); a two-arm task only in simulation (Drake).
- Precision, latency, tasks: Hand pose published at 10 Hz; robot end-effector controller takes 2-3 s to reach a target. Peg-in-hole with clearance of at most 3 mm (cylinder, pentagon, hexagon pegs) completed, mean 9.7 +/- 0.8 min; pick-and-place 8.9 min, hammering 3.8, cutting fruit 3.9, cloth folding 5.7, drawer storage 7.0, cord untangling 4.4 min; 3 trials per task. No screwing.
- Policy learning: No policy trained.
- Assistance / comparison: Operator-defined control frame (RANSAC line fits to wrist motion) and dynamic motion scaling: left-hand height switches the scale between 0.02 and 0.3, left-hand pinch freezes the robot (clutch). With a constant scale (0.03 / 0.3 / 0.5 / 1.0) the peg-in-hole failed within 15 min. No comparison with other interfaces.
- Limitations: Slow (controller latency inflates task times), depth noise in RGB-only mode, dual-arm task only simulated, no multi-finger control, no tactile feedback.
- Summary: Shows that a single RGB-D camera plus MediaPipe/FrankMocap can teleoperate a gripper arm through a 3 mm-clearance peg-in-hole when the motion scale is switched by the other hand. Tasks take minutes each and no policy learning is shown. The arXiv page and project site state no venue.

### AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System `[have]`
- **Yuzhe Qin et al., 2023** | RSS 2023 | relevance 3 | arXiv:2307.04577
- Links: https://arxiv.org/abs/2307.04577 ; https://yzqin.github.io/anyteleop/
- Interface and sensing: One or more RGB or RGB-D cameras (real tests: a single Intel RealSense), no extrinsic calibration (auto-calibrates on the hand over the first 50 frames). MediaPipe 21 keypoints; wrist pose by PnP with depth, or a FrankMocap-style network for RGB only. Controls arm + dexterous hand (Allegro, Shadow, DLR, Schunk SVH; XArm6, UR10, Kuka). Not bimanual for one operator; collaborative mode uses two operators, one robot each.
- Precision, latency, tasks: Hand detection up to 25 Hz, motion generation 120 Hz. Latency (RTX 3090): hand pose 26-27 ms, retargeting 9 ms, motion generation 8 ms. No positional precision reported. Ten real-world tasks from the Telekinesis suite (cup stacking, box rotation, drawer...), sim tasks Relocate / Flip Mug / Open Door. No insertion, screwing or assembly task. Camera study (Play Piano): single RGB 109 s / 28.1% error, single RGB-D 87 s / 21.8%, two RGB-D 74 s / 12.5%.
- Policy learning: DAPG imitation learning in SAPIEN from 50 demos per task: arm-hand success Relocate 70.0%, Flip Mug 53.7%, Open Door 79.7% (vs 40.3 / 36.0 / 51.3% with demonstrations from the baseline teleoperation system it compares against, and 33.7 / 31.0 / 34.7% for pure RL).
- Assistance / comparison: CuRobo motion generation gives collision-free, joint-limited trajectories; retargeting has a temporal smoothness term; multi-camera fusion picks the highest-confidence camera. Versus Robotic Telekinesis on 10 real tasks: higher on 8, tied on 2.
- Limitations: Tracking lost on fast hand motion; unreliable under self-occlusion (hand perpendicular to camera); RGB-only wrist position has larger error than depth; new hand morphologies need manual keypoint mapping.
- Summary: Unified camera-based arm-hand teleoperation that works across several arms, hands, simulators and camera configurations. Reports per-module latency and policy learning in simulation, but no positional accuracy and no contact-rich insertion task.

### DexPilot: Vision-Based Teleoperation of Dexterous Robotic Hand-Arm System
- **Ankur Handa et al., 2020** | ICRA 2020 | relevance 3 | arXiv:1910.03135
- Links: https://arxiv.org/abs/1910.03135 ; https://sites.google.com/view/dex-pilot
- Interface and sensing: Four calibrated, synchronized RealSense D415 RGB-D cameras fused into one point cloud; bare hand tracked by DART initialized by neural networks. Controls a KUKA iiwa7 arm + 16-DoF Allegro hand (23 actuated DoF), one arm.
- Precision, latency, tasks: Hand keypoint error 9.7 mm; about 1 s end-to-end latency; work volume 80 x 55 x 38 cm. 15 tasks, 5 trials per pilot, two trained pilots; times from 16 s (card sliding) to 358 s (container). NIST-board peg-in-hole (16 x 10 x 49.5 mm peg, 0.1 mm clearance) was attempted: results 'mostly unsatisfactory', one successful insertion reported.
- Policy learning: No policy trained (data proposed for future learning).
- Assistance / comparison: Kinematic retargeting with fingertip projection for precision grasps and a low-pass filter; Riemannian Motion Policies for palm motion with collision avoidance; 200 Hz torque-level impedance control. No quantitative comparison with other interfaces.
- Limitations: No tactile feedback makes precision tasks hard; high latency; limited work volume; tracking robustness across hand sizes; peg-in-hole unsatisfactory.
- Summary: Seminal markerless multi-camera arm-hand teleoperation. It is the only verified vision-based bare-hand paper that reports trying a tight (0.1 mm) insertion, and it reports failure.

### Pose Retargeting from a Single RGB Camera: Optimization-Based Hand Pose Retargeting and Wrist Pose Estimation `[have]`
- **L. Chen et al., 2026** | ICRA 2026 | relevance 3 | not on arXiv
- Links: https://eprints.whiterose.ac.uk/id/eprint/238695/1/ICRA26_0903_FI.pdf
- Interface and sensing: OAT: one RGB camera, MediaPipe hand pose; wrist pose in the camera frame estimated by an optimization that matches 2D and 3D hand joints, plus a hand-based camera calibration optimization. Single-arm and multi-arm robots.
- Precision, latency, tasks: Abstract states real-time operation and better performance than state-of-the-art vision-based teleoperation; numbers not read (only the repository abstract page was opened).
- Policy learning: not confirmed
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Open-source toolkit for retargeting both hand and wrist pose from one RGB camera without extra network training or special hardware, motivated by data collection for imitation learning. Only the abstract was verified.

### Hand2Robot: An End-user Friendly Demonstration Collection Framework to Facilitate Home Deployment of Imitation Learning
- **Moniruzzaman Akash et al., 2026** | arXiv preprint | relevance 3 | arXiv:2611.36978
- Links: https://arxiv.org/abs/2611.36978
- Interface and sensing: Not live teleoperation: a headband-mounted iPhone records egocentric RGB + LiDAR depth at 30 Hz of the bare hand; HaMeR gives a MANO hand scaled to metric by depth; a Myo sEMG armband supervises grip force. Hand motion is converted offline to a parallel-jaw gripper (six grasp-specific contact frames + predicted manipulation phases), then replayed in Gaussian-splat scenes to render robot images. Targets: Spot and Stretch 4, single gripper.
- Precision, latency, tasks: Grasp-onset error 0.11-0.14 s, grasp-type accuracy 0.979, grip-force MAE 1.19 N. Tasks: cube, stove, serve coffee, salt strawberry, downstack cups, serve bread, tomato pick-and-place. No insertion / screwing / assembly.
- Policy learning: pi0.5 fine-tuned on 20 original + 80 augmented demos: lab macro-average 88.9% (Spot) and 87.8% (Stretch 4) with force supervision, 85.0 / 80.0% without.
- Assistance / comparison: Same Cube task, three adults, 20 demos per interface: policies from H2R data 86.7% vs SpaceMouse 45.6% vs Meta Quest 3 12.2% (fixed interface order, not counterbalanced). Unseen-object replays 32/36 vs 16/36 and 15/36 for single-rule contact frames.
- Limitations: Parallel jaws cannot reproduce finger contact; errors from hand reconstruction, depth association and occlusion; needs scanned assets; rigid objects only; three participants.
- Summary: Bare-hand RGB-D demonstrations (HaMeR) converted to gripper trajectories and rendered robot views, used to fine-tune pi0.5. Policies from these demonstrations beat those from SpaceMouse and Quest 3 teleoperation on a simple task, but nothing contact-rich is attempted.

### DexTele: A Dual-Arm Dexterous Teleoperation System Based on Motion Retargeting and Adaptive Force Control
- **Yuanchuan Lai et al., 2026** | ICRA 2026 | relevance 2 | arXiv:2607.05883
- Links: https://arxiv.org/abs/2607.05883
- Interface and sensing: Vision-based motion retargeting from human images to a dual-arm dexterous robot (motion-graph encoder + latent optimization for cross-platform retargeting); a VLM + MPC module predicts and regulates grasp force.
- Precision, latency, tasks: Not read beyond the abstract.
- Policy learning: not confirmed
- Assistance / comparison: Adaptive grasping: the system, not the operator, sets grasp force (VLM prediction + gradient-based online optimization).
- Limitations: not confirmed
- Summary: Camera-based dual-arm dexterous teleoperation in which grasp force is automated. Same group as ObjRetarget; only the abstract was read.

### Object-Mesh-Free Dexterous Robot Demonstrations from Human RGB-D Video and Teleoperation `[have]`
- **Ju-Yong Hong et al., 2026** | Machines (MDPI) 2026 (not in the top-tier list) | relevance 2 | not on arXiv
- Links: https://doi.org/10.3390/machines14111303
- Interface and sensing: Stationary RGB-D video of a bare human hand is composed with a few teleoperation logs of the same task: the video gives the metric hand trajectory and scene, the log gives finger command targets for a five-fingered robot hand; the human hand is replaced by the rendered robot hand with part-aware visibility, without object mesh or pose.
- Precision, latency, tasks: Four real-robot tasks (not insertion-specific in the abstract).
- Policy learning: Five teleoperation demos composed with twenty human episodes raise behaviour-cloning success from 0-45% to 50-90%, matching 100 teleoperation demos on two tasks.
- Assistance / comparison: Compared with using the teleoperation demos alone (5 and 100 demos).
- Limitations: not confirmed
- Summary: Combines cheap bare-hand RGB-D video with a handful of teleoperated demos to multiply demonstrations (N videos x M logs). Verified from the publisher abstract via Semantic Scholar; not on arXiv.

### ViHaTeleop: A Low-Cost, Lightweight Visual-Haptic Teleoperation System for Dexterous Manipulation Learning
- **Fucai Zhu et al., 2026** | IROS 2026 | relevance 2 | arXiv:2608.16572
- Links: https://arxiv.org/abs/2608.16572
- Interface and sensing: Wearable, 0.7 kg, $550: SLAM-based wrist tracking, fisheye camera-based hand tracking with LED illumination, finger-wise vibrotactile feedback (LRA). Drives Franka + LEAP hand + 9DTact in real and simulation.
- Precision, latency, tasks: Nine participants, six contact-critical tasks, with vs without haptics: success +2.2 to +15.6 percentage points; completion-time effect task-dependent. Includes a peg-in-hole subtask.
- Policy learning: Visual-tactile policies from the collected demos: peg-in-hole +17 percentage points over vision-only.
- Assistance / comparison: Tactile-aware retargeting constraints; haptic feedback as the operator aid.
- Limitations: not confirmed
- Summary: A $550, 0.7 kg wearable with SLAM wrist tracking, camera-based hand tracking and vibrotactile feedback for a Franka + LEAP hand. In a nine-person matched study haptics raised success on six contact-critical tasks by 2.2-15.6 points, and tactile policies trained on the data gained 17 points on peg-in-hole.

### Vision-Based Hand Shadowing for Robotic Manipulation via Inverse Kinematics
- **Hendrik Chiche et al., 2026** | IEEE Access 2026 (not in the top-tier list) | relevance 2 | arXiv:2603.11383
- Links: https://arxiv.org/abs/2603.11383 ; https://github.com/chichonnade/Vision-Based-Hand-Shadowing
- Interface and sensing: Egocentric RealSense D435i on 3D-printed glasses, MediaPipe Hands (WiLoR as an alternative detector), depth deprojection, PyBullet IK. Offline replay on one low-cost SO-ARM101 (5 joints + gripper). Not live.
- Precision, latency, tasks: Mean IK position error 36.4 mm; about 213 ms per frame (about 5 FPS). Pick-and-place of a 5 cm foam cube: 86.7% +/- 4.2%; in-the-wild (grocery, pharmacy) 7/75. WiLoR detects the hand in 67.7% of frames vs 62.8% for MediaPipe. No insertion.
- Policy learning: Policies were trained on 50 leader-follower episodes, not on the vision data: ACT 92%, SmolVLA 50%, pi0.5 40%, GR00T N1.5 35%.
- Assistance / comparison: EMA on landmarks (0.8) and on IK joints (0.5): jerk reduced 57-68%. Hand shadowing (86.7%) is compared with the learned policies on the same pick-and-place.
- Limitations: Hand occlusion (17.1% no-detection in the lab, 9.3% success in the wild); 5-DoF arm cannot meet 6-DoF targets; offline only.
- Summary: Offline hand-shadowing pipeline (egocentric RGB-D + MediaPipe or WiLoR + IK) on a low-cost SO-ARM101. It gives concrete error figures (36.4 mm, 213 ms per frame) and shows hand occlusion as the dominant failure (9.3% success in the wild).

### WinDEX: Metric 3D Hand Motion Reconstruction in the Wild for Dexterous Teleoperation and Policy Learning
- **Hongyu Ma et al., 2026** | arXiv preprint | relevance 2 | arXiv:2611.21143
- Links: https://arxiv.org/abs/2611.21143 ; https://fruitrabbit.github.io/WinDEX/
- Interface and sensing: Head-worn low-cost stereo fisheye camera pair + IMU (CyberCap), no gloves or external cameras; WinDEX-Net gives metric MANO hands in the world frame with visual-inertial SLAM; a causal streaming model drives a 7-joint arm with a 20-joint Wuji hand.
- Precision, latency, tasks: Streaming model 171 FPS; errors against motion capture 42.7 mm wrist, 33.2 mm MPJPE, 12.5 mm PA-MPJPE. Offline model: 15.7 mm wrist error vs 38.2 mm for fine-tuned WiLoR, 31.9 mm HaWoR, 43.3 mm HaMeR; 37.29 mm world-frame joint error with VIO. A bread-insertion teleoperation task is mentioned in the paper (details not read).
- Policy learning: RL policies tracking WinDEX motion references reach 7.6x and 3.6x the task success of those using WiLoR and HaWoR references (61% vs 8% and 17% in simulated grasp-lift-place).
- Assistance / comparison: No teleoperation interface comparison in the part read.
- Limitations: not confirmed
- Summary: A 2026 stereo-egocentric hand reconstruction system built for robot use. Its own evaluation puts monocular WiLoR / HaMeR wrist error at 3-4 cm in metric space, which is a useful published number for the noise level of single-view hand input.

### From One Hand to Multiple Hands: Imitation Learning for Dexterous Manipulation from Single-Camera Teleoperation
- **Yuzhe Qin et al., 2022** | RA-L 2022 (vol. 7, no. 4) | relevance 2 | arXiv:2204.12490
- Links: https://arxiv.org/abs/2204.12490 ; https://yzqin.github.io/dex-teleop-imitation ; https://github.com/yzqin/dex-hand-teleop
- Interface and sensing: A single iPad camera streams the operator's bare hand; hand pose and shape are estimated and a customized robot hand with the operator's own kinematics is built in the physics simulator (no retargeting during collection). Trajectories are converted afterwards to Schunk, Adroit and Allegro hands. Teleoperation happens in simulation.
- Precision, latency, tasks: Tasks: Relocate, Flip Mug, Open Door (simulation). No insertion / assembly.
- Policy learning: Imitation learning from the converted demos gives large improvement over pure RL on several robot hands and transfers more robustly to a real Allegro hand on an xArm6 (abstract; numbers not read).
- Assistance / comparison: Avoids unstable online human-to-robot hand retargeting by teleoperating a hand that matches the operator. No interface comparison read.
- Limitations: not confirmed
- Summary: Single-camera teleoperation used purely as a data source in simulation, then converted to several robot hands for imitation learning with sim-to-real transfer. Predecessor of AnyTeleop.

### Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on Youtube
- **Aravind Sivakumar et al., 2022** | RSS 2022 | relevance 2 | arXiv:2202.10448
- Links: https://arxiv.org/abs/2202.10448 ; https://robotic-telekinesis.github.io/
- Interface and sensing: One uncalibrated RGB camera (no depth); OpenPose crops + FrankMocap hand and body pose; a learned retargeting network maps human hand pose to a 16-DoF Allegro hand, arm IK drives an xArm6. Right hand only.
- Precision, latency, tasks: Full pipeline about 25 Hz. Retargeting error 0.17 rad. Ten tasks, expert operator, 10 trials each: success 0.3-0.9 (e.g. dice pickup 0.9 / 8.6 s, two-cup stacking 0.3 / 27.3 s). 10 untrained users on 3 tasks. No insertion / screwing / assembly.
- Policy learning: No robot policy trained.
- Assistance / comparison: Outlier clipping, exponential moving average (0.25), interpolation, damped least-squares IK, learned self-collision penalty. Beats a monocular DexPilot-style optimization baseline on 7 of 10 tasks.
- Limitations: Single-camera depth ambiguity, poor tracking when the palm is parallel to the camera, thumb retargeting errors, small slippery objects.
- Summary: Single uncalibrated RGB camera arm-hand teleoperation with a learned hand retargeter. Its 10-task suite became the common benchmark for later vision teleoperation papers; success rates stay well below 100% even for grasping-level tasks.

### HumanPlus: Humanoid Shadowing and Imitation from Humans
- **Zipeng Fu et al., 2024** | CoRL 2024 | relevance 1 | arXiv:2406.10454
- Links: https://arxiv.org/abs/2406.10454 ; https://humanoid-ai.github.io/
- Interface and sensing: A single RGB camera tracks human body and hand motion; a low-level RL policy trained on 40 hours of human motion data makes the humanoid shadow the operator in real time.
- Precision, latency, tasks: Not read beyond the abstract.
- Policy learning: Shadowing data is used for imitation learning of autonomous skills from egocentric vision (numbers not read).
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: A humanoid shadows a human's body and hand motion in real time from a single RGB camera, and the shadowing data trains autonomous skills. It is whole-body humanoid work, listed only because its teleoperation interface is monocular body and hand pose estimation.

## 2. Human arm to robot arm mapping (elbow, redundancy, DoF mismatch)

### ObjRetarget: An Object-Aware Motion Retargeting Framework with Anthropomorphic Arm Constraints and Polyhedral Hand Modeling `[have]`
- **Yuanchuan Lai et al., 2026** | IROS 2026 | relevance 3 | arXiv:2607.03828
- Links: https://arxiv.org/abs/2607.03828 ; https://3469627147abc.github.io/ObjRetarget/
- Interface and sensing: RGB-D video (RealSense D435i); human body motion from SLAHMR; a VLM identifies manipulated objects and their poses are tracked. Target: RealMan dual-arm platform with 6-DoF arms and 6-DoF Inspire hands (bimanual). Offline optimization, not a real-time teleoperation loop.
- Precision, latency, tasks: Arm retargeting MPJPE 0.088 m, orientation 0.192 rad; latency not reported. Tasks: sequential place, soft place, drawer close, fruit place, pour water, bimanual place. No insertion / screwing.
- Policy learning: No policy trained.
- Assistance / comparison: Wrist tracking + soft arm-plane regularizer (keeps the 6-DoF arm human-like) + polytope hand model that preserves hand-object geometry during contact. Success 75.8% vs OKAMI 61.6% and ORION 50.8%; without the arm-plane term 57.5%.
- Limitations: Dynamic feedback in hand-object interaction not exploited; upper limb only.
- Summary: Vision-based human-to-robot retargeting onto 6-DoF arms with an explicit human-like arm-plane constraint and object-aware hand constraints. One of the few verified papers that maps a human arm to 6-DoF robot arms from camera input.

### A Monocular Vision-based Robotic Arm Teleoperation Method for Human Arm Configuration Imitation `[have]`
- **Jindong Xiang et al., 2025** | IROS 2025 | relevance 3 | not on arXiv
- Links: https://doi.org/10.1109/IROS60139.2025.11246483
- Interface and sensing: A single RGB camera captures human arm motion; a kinematic mapping transfers it to robot arms so that both the end-effector pose and a human-like joint configuration are reproduced, adaptable to different arm structures including those with multiple offset links.
- Precision, latency, tasks: No noticeable error once the robot completes its motion; during motion a maximum position error of 17.03% and maximum orientation error of 0.0925 rad, attributed to filter and communication delay. Obstacle avoidance through arm-configuration imitation shown.
- Policy learning: No policy learning in the abstract.
- Assistance / comparison: Compared with traditional methods that ignore the human arm pose: robot poses closer to the human configuration.
- Limitations: Delays from filters and communication (as stated in the abstract).
- Summary: The verified paper closest to the 'monocular camera, human arm shape to differently structured robot arm' question. Only the publisher abstract was read (not on arXiv), so DoF details are unconfirmed.

### A Closed-Form Geometric Retargeting Solver for Upper Body Humanoid Robot Teleoperation `[have]`
- **Chuizheng Kong et al., 2026** | arXiv preprint | relevance 2 | arXiv:2602.01632
- Links: https://arxiv.org/abs/2602.01632 ; https://sew-mimic.com/
- Interface and sensing: SEW-Mimic: takes 3D shoulder, elbow, wrist keypoints + hand orientation from any source (demos with MediaPipe or Meta Quest; user study with Quest 3); dual Kinova Gen3 (7-DoF), RB-Y1, Unitree G1; bimanual.
- Precision, latency, tasks: Closed-form solve, median 0.587 ms (about 3 kHz); aligns upper-arm and forearm directions and hand orientation exactly. Tasks: cabinet, glass gap, handover.
- Policy learning: Diffusion Policy on Glass Gap, 50 demos: about 3x the success rate of policies trained on hand-only IK (MINK) data.
- Assistance / comparison: 8-user study: 125 vs 68 task successes against hand-only IK; hand-only IK fails for users with shorter arms and causes unwanted elbow motion. Safety filter reduces self-collision poses from about half to 1.3%.
- Limitations: Kinematic only; for 7-DoF arms with humanoid mounting, 6-DoF arms not claimed; accuracy depends on keypoint detection.
- Summary: Matches the whole arm shape (shoulder-elbow-wrist) in closed form instead of only the hand pose, and shows the collected data trains better policies. Limited to 7-DoF arms.

### DexTwist: Dexterous Hand Retargeting for Twist Motion via Mixed Reality-based Teleoperation `[have]`
- **Dongmyoung Lee et al., 2026** | IEEE ARSO 2026 (not in the top-tier list) | relevance 2 | arXiv:2605.12182
- Links: https://arxiv.org/abs/2605.12182
- Interface and sensing: Apple Vision Pro hand tracking; Franka FR3 + Allegro hand, single arm.
- Precision, latency, tasks: Cap screwing and key unlocking. Twist-angle tracking RMSE against ArUco ground truth 14.3 deg vs 23.2 deg for vector retargeting; correlation 0.96 vs 0.83. Success rates and completion times not reported.
- Policy learning: No policy trained.
- Assistance / comparison: Detects a tripod pinch, takes the screw axis as the tripod normal and accumulates the twist angle across re-grasps, then refines joints online; i.e. the twist is retargeted as a task-level quantity, not finger by finger.
- Limitations: Tripod-pinch twisting only; self-occlusion biases the inferred twist; one operator, no user study.
- Summary: Vision-tracked bare-hand teleoperation of a screwing motion with a dexterous hand, where the retargeting is made twist-aware. The only verified vision-hand-tracking paper whose target task is screwing, but it reports angle tracking, not task success.

### Human-Like Redundancy Resolution for Real-Time Bimanual Humanoid Teleoperation `[have]`
- **Chao Tan et al., 2026** | arXiv preprint | relevance 2 | arXiv:2610.16855
- Links: https://arxiv.org/abs/2610.16855 ; https://human-like-redundancy.github.io/
- Interface and sensing: XR tracking (PICO 4 Ultra or Vive trackers) of shoulder, elbow and wrist keypoints; JAKA K1 dual 7-DoF arms (also GR-1, H1 qualitatively).
- Precision, latency, tasks: Arm-plane error 2.42 deg (body-geometry retargeting baseline 23.99 deg), wrist error 2.87 mm / 0.53 deg on static poses; 4.35 ms per solve. Tasks: stack rings, peel cucumber.
- Policy learning: No policy trained.
- Assistance / comparison: Elbow-offset direction aligned in the wrist-task null space with a singularity-robust inverse (peak joint velocity 124 -> 2.6 rad/s near singularity). Compared with wrist-only IK and posture-regularized IK.
- Limitations: Assumes one redundant DoF per 7-DoF arm; mismatched DoF (6-DoF arms) not addressed; arms solved independently.
- Summary: Null-space elbow alignment for 7-DoF arms from tracked elbow keypoints. Does not cover the 7-DoF human to 6-DoF robot case.

### Seeing Through Occlusion: Deterministic Arm Kinematic Correction for Robot Teleoperation
- **Thomas M. Kwok et al., 2026** | arXiv preprint | relevance 2 | arXiv:2606.19240
- Links: https://arxiv.org/abs/2606.19240
- Interface and sensing: Single RealSense D435 (480p, 10 Hz) + MediaPipe body landmarks with depth back-projection; both arms tracked; drives a TIAGo Pro arm (Gazebo and physical).
- Precision, latency, tasks: Against Vicon: elbow depth RMSE 8.3 cm with the correction (raw 11.2 cm); right elbow with EKF 3.75 cm; static shoulder 3.3-5.2 cm (raw 28-35 cm); arm-length variation 0 cm vs 242 cm raw. Correction adds about 11 ms; raw pipeline about 270 ms. Physical pick-and-place demo.
- Policy learning: No policy trained.
- Assistance / comparison: Constant-arm-length constraint reconstructs occluded elbow / shoulder depth in closed form (Pythagorean), compared with a Kalman filter and a constrained-optimization IK baseline (about 212 ms).
- Limitations: Assumes the wrist is reliable; one participant; weights sensitive to motion type.
- Summary: Quantifies how badly single-RGB-D arm joints degrade under self-occlusion (tens of cm) and fixes it with a deterministic limb-length constraint. Useful numbers for the arm (elbow) part of camera teleoperation.

### WARM-T: A Whole Arm Teleoperation Framework for Dexterous Manipulation and Robot Learning
- **Liyou Zhou et al., 2026** | arXiv preprint (submitted to RA-L) | relevance 2 | arXiv:2612.03667
- Links: https://arxiv.org/abs/2612.03667 ; https://cam-cambridge.github.io/warm-t-website ; https://github.com/cam-cambridge/warm_t_ros2
- Interface and sensing: Retargets a 3D human arm pose (capture hardware not named on the project page) to the whole robot arm with virtual model control: ten tether points along the arm and two end-effector orientation points pulled by virtual springs and dampers, converted to joint torques without iterative IK. Demonstrated on Franka Research 3, OpenArm 2.0 (bimanual) and Sciurus17 (bimanual), all 7-DoF.
- Precision, latency, tasks: 14 ms latency, 1 kHz controller. Tasks where elbow / null-space control matters: peg retrieval from a deep cupboard, cable retrieval, elbow box holding, cable untangling, bimanual basket lifting. No insertion / screwing.
- Policy learning: Abstract states policies were trained from the collected data; no numbers on the pages read.
- Assistance / comparison: Compliance comes from the torque-level virtual model controller; no quantitative interface comparison on the pages read.
- Limitations: not confirmed
- Summary: Whole-arm (not just hand-pose) teleoperation of redundant arms through virtual springs, one algorithm for several arm morphologies. Only 7-DoF arms are shown; details beyond the abstract and project page were not readable (no HTML version).

## 3. Other low-cost interfaces (leader-follower, VR / AR, handheld, exoskeleton / glove)

### Bimanual Dexterity for Complex Tasks
- **Kenneth Shaw et al., 2024** | CoRL 2024 | relevance 3 | arXiv:2411.13677
- Links: https://arxiv.org/abs/2411.13677 ; https://bidex-teleop.github.io/ ; https://bidex-teleop.github.io
- Interface and sensing: Bidex: Manus motion-capture gloves for fingers + GELLO-style teacher arms for wrists; two xArm 6 with LEAP hands, also a mobile base. Teleoperation system about $7k.
- Precision, latency, tasks: Same-task comparison (completion rate, time): handover Vision Pro 60% / 21.6, SteamVR 80% / 17.5, Bidex 95% / 6.5; cup stacking 40 / 85 / 75%; pouring 70 / 60 / 85%; mobile tasks Vision Pro 50-75% vs Bidex 75-95%. No insertion / screwing evaluated.
- Policy learning: ACT from about 50 demos: handover 7/10, cup stacking 14/20, pouring 16/20; with 100 demos per system, Bidex data reaches higher policy success with less data than Vision Pro data.
- Assistance / comparison: Problems reported for Vision Pro hand-tracking teleoperation: jittery arm tracking, latency from low-pass filtering, occasional stoppage, sensitivity to hand size and lighting, occlusion, abrupt wrist movements in the learned policies.
- Limitations: No haptic feedback, kinematic control only.
- Summary: A direct comparison in which camera-based (Vision Pro) hand tracking loses to gloves + teacher arms in teleoperation success, speed and downstream policy quality. The clearest evidence that wrist tracking jitter and filter latency propagate into the learned policy.

### Bridging Handheld and Teleoperated Supervision for Contact-Rich Manipulation via State-Gated Experts
- **Vidullan Surendran et al., 2026** | arXiv preprint | relevance 3 | arXiv:2606.26603
- Links: https://arxiv.org/abs/2606.26603 ; https://nperi-rai.github.io/bridge-project/
- Interface and sensing: A dual-mode UMI-style device (SLAM camera for 6-DoF pose, magnetic gripper-width sensing) used both handheld (robot-free) and as a teleoperation device for a Franka FR3 under Cartesian impedance control.
- Precision, latency, tasks: NIST pulley routing, tight pipe insertion, spring-loaded battery insertion. Device pose error 25.9 mm / 6.3 deg absolute, 1.1 mm / 0.2 deg relative. Demos (handheld / partial teleoperation / full teleoperation): pulley 201 / 50 / 60, pipe 100 / 81 / 60, battery 290 / 59 / 100.
- Policy learning: Success handheld-only / teleoperation-only / naive mix / state-gated: pulley 44 / 84 / 0 / 76%; pipe 13.3 / 63.3 / 6.7 / 50%; battery 10 / 40 / 0 / 33.3%.
- Assistance / comparison: Finding: handheld demos record observed motion, which is valid in free space but a poor target in contact phases; teleoperation records commanded (desired) actions. Only the contact segments where the handheld policy fails are re-collected by teleoperation and a router switches between two expert heads.
- Limitations: Finding which phases need teleoperated data requires training and evaluating a base policy first.
- Summary: Separates free-space phases (any cheap interface suffices) from contact phases (need on-robot commanded actions) and shows naive mixing fails. The same split applies to bare-hand video or vision teleoperation versus leader-follower data.

### ACE: A Cross-Platform Visual-Exoskeletons System for Low-Cost Dexterous Teleoperation
- **Shiqi Yang et al., 2024** | CoRL 2024 | relevance 3 | arXiv:2408.11805
- Links: https://arxiv.org/abs/2408.11805 ; https://ace-teleop.github.io/ ; https://github.com/ACETeleop/ACETeleop
- Interface and sensing: Hybrid: a 3D-printed 6-DoF-per-arm exoskeleton measures wrist pose by encoders + forward kinematics, and two low-cost webcams at each exoskeleton end track the bare hand with MediaPipe. Bimanual; drives xArm + Ability hand, H1 + Inspire hand, Franka / GR-1 / quadruped with grippers. About 0.6k.
- Precision, latency, tasks: Wrist forward-kinematics error about 1 mm; tape-extension test about 3 mm end-to-end error; hand tracking about 27 Hz. Tasks include soldering, pipetting, stacking, tennis-ball insertion, box packing. No tolerance figures, no screwing.
- Policy learning: 3D Diffusion Policy (xArm) and ACT (H1) from 25-120 demos: per-step success 0.4-1.0 (e.g. grasp dolls 0.9 / 0.8, put in tennis 0.9 / 0.9); 11.6-45.6 s per demo.
- Assistance / comparison: Versus GELLO in simulated target reaching (6 operators): small workspace / small target 4.69 s and 97.1% vs 13.6 s and 47.6%; GELLO better in the medium / medium case (93.8% vs 87.5%).
- Limitations: Camera mount prevents bringing the hands together and adds rotational load.
- Summary: Replaces vision-estimated wrist pose with exoskeleton encoders (mm accuracy) while keeping camera-based finger tracking. It is the clearest published statement that the wrist pose, not the fingers, is what camera-only systems get wrong.

### FACTR 2: Learning External Force Sensing for Commodity Robot Arms Improves Policy Learning `[have]`
- **Steven Oh et al., 2026** | CoRL 2026 | relevance 3 | arXiv:2606.12406
- Links: https://arxiv.org/abs/2606.12406 ; https://jasonjzliu.com/factr2 ; https://github.com/philiphan0109/factr2_next/tree/main
- Interface and sensing: NEXT: an LSTM estimates external joint torque without force sensors from 50 steps of joint position, velocity and command error, trained on about 10 min of free-space motion; runs at 100 Hz on AgileX Piper (also YAM, Nero). Bimanual Piper setup with leader-follower force-feedback teleoperation.
- Precision, latency, tasks: Joint torque L1 error on Franka in contact 0.547 Nm (disturbance observer 1.471, FILIC 4.395); Piper free space 0.018 Nm. Five contact-rich tasks, 250 demos each: LEGO assembly, NIST belt, NIST insertion, tool clean-up, cap screwing.
- Policy learning: ACT success without -> with learned torque and contact-phase up-sampling: NIST belt 0.220 -> 0.770; NIST insertion 0.220 -> 0.567; cap screwing 0.440 -> 0.525; over 17% more task progress than prior force-aware policies.
- Assistance / comparison: 20-participant wiping study on Franka under five feedback conditions: NEXT-based feedback rated easier than baselines and comparable to sensor-based FACTR (numbers only in figures).
- Limitations: Torque scale depends on the motor constant; the estimator is robot-specific and needs retraining per arm.
- Summary: Brings force feedback teleoperation and force-aware policies to sensorless low-cost arms (including the Piper) and reports insertion and cap-screwing policies. The human interface is a leader arm.

### FACTR: Force-Attending Curriculum Training for Contact-Rich Policy Learning
- **Jason Jingzhou Liu et al., 2025** | RSS 2025 | relevance 3 | arXiv:2502.17432
- Links: https://arxiv.org/abs/2502.17432 ; https://jasonjzliu.com/factr/ ; https://github.com/RaindragonD/factr_teleop/
- Interface and sensing: Low-cost bilateral leader-follower: follower external joint torques are scaled and rendered on actuated leader servos, plus gravity and friction compensation, null-space regulation and joint-limit avoidance; about $1,230 per leader arm + gripper; Franka followers; bimanual.
- Precision, latency, tasks: User study vs an un-actuated GELLO-style leader: completion rate +64.7%, completion time -37.4%, ease of use +83.3%. Tasks: box lift, non-prehensile pivot, fruit pick-place, dough rolling. No insertion.
- Policy learning: Vision-only / vision + force / FACTR curriculum on unseen objects: 21.3% / 61.2% / 87.5% on average.
- Assistance / comparison: Force feedback as the operator aid; compared with an un-actuated leader arm.
- Limitations: Needs joint-torque sensing on the follower; torque noise limits fine manipulation; curriculum needs tuning.
- Summary: Adds force feedback to GELLO-style leader arms for about $1,230 per arm. A user study shows better teleoperation (+64.7% completion rate), and policies using force through a curriculum reach 87.5% on unseen objects versus 21.3% for vision only.

### GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators
- **Philipp Wu et al., 2024** | IROS 2024 | relevance 3 | arXiv:2309.13037
- Links: https://arxiv.org/abs/2309.13037 ; https://wuphilipp.github.io/gello_site/ ; https://github.com/wuphilipp/gello_software
- Interface and sensing: Scaled kinematic replica leader arm (3D-printed, Dynamixel servos as encoders), joint-to-joint mapping, under $300; built for UR5, xArm7, Franka; bimanual.
- Precision, latency, tasks: 12 untrained users, five bimanual tasks incl. USB cable plug-in: average success GELLO 0.92, VR controllers 0.72, 3D SpaceMouse 0.63; USB insertion 0.83 / 0.50 / 0.58; GELLO consistently faster.
- Policy learning: No policy trained in the paper.
- Assistance / comparison: No force feedback; passive springs / rubber bands for gravity. Direct same-task comparison with VR controllers and SpaceMouse (above).
- Limitations: No force feedback, which limits contact-rich teleoperation; short user training.
- Summary: The reference low-cost leader-follower interface, with a same-task user study showing it beats VR controllers and SpaceMouse, most clearly on an insertion task. Hardware and software are open.

### Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware
- **Tony Z. Zhao et al., 2023** | RSS 2023 | relevance 3 | arXiv:2304.13705
- Links: https://arxiv.org/abs/2304.13705 ; https://tonyzhaozh.github.io/aloha/ ; https://github.com/tonyzhaozh/aloha
- Interface and sensing: ALOHA: leader-follower with joint-space mapping, two WidowX leaders and two 6-DoF ViperX followers with parallel grippers, 50 Hz, about $20k, four webcams.
- Precision, latency, tasks: Follower arm accuracy 5-8 mm, yet tasks include zip-tie threading (0.8 x 3.5 mm tie into a 4 x 1.5 mm hole), velcro threading (3 mm loop), battery slotting. User study: zip tie 20 s at 50 Hz vs 33 s at 5 Hz.
- Policy learning: ACT from 50 demos (10-20 min of data): slot battery 96%, slide ziploc 88%, open cup 84%, put on shoe 92%, prep tape 64%, thread velcro 20%. In simulation, human data is harder than scripted data (transfer 82 vs 97%, insertion 60 vs 90%); removing the CVAE drops human-data success from 35.3% to 2%.
- Assistance / comparison: No force feedback, no assistance; closed-loop visual feedback by the operator compensates for arm inaccuracy.
- Limitations: Low force, no multi-finger dexterity; perception of transparent / low-contrast objects.
- Summary: Leader-follower teleoperation of two low-cost 6-DoF arms with 5-8 mm accuracy collects mm-precision bimanual data because the operator closes the loop visually at 50 Hz. ACT trained on 50 demos reaches 64-96% on five of six real tasks (thread velcro 20%), and the paper shows human demonstration variability needs a multimodal (CVAE) policy.

### In-the-Wild Compliant Manipulation with UMI-FT
- **Hojung Choi et al., 2026** | ICRA 2026 | relevance 2 | arXiv:2601.09988
- Links: https://arxiv.org/abs/2601.09988 ; https://umi-ft.github.io/
- Interface and sensing: Handheld UMI gripper with compact six-axis force/torque sensors on each finger, plus RGB, depth and pose.
- Precision, latency, tasks: Whiteboard wiping, skewering zucchini, lightbulb insertion.
- Policy learning: Adaptive compliance policy predicting position targets, grasp force and stiffness outperforms baselines without compliance or force sensing (numbers not read).
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: A handheld UMI gripper with six-axis force/torque sensors on each finger records finger-level wrenches during robot-free collection. An adaptive compliance policy trained on this data performs whiteboard wiping, skewering and lightbulb insertion better than baselines without force or compliance.

### ARCap: Collecting High-quality Human Demonstrations for Robot Learning with Augmented Reality Feedback
- **Sirui Chen et al., 2025** | ICRA 2025 | relevance 2 | arXiv:2410.08464
- Links: https://arxiv.org/abs/2410.08464 ; https://stanford-tml.github.io/ARCap
- Interface and sensing: Portable robot-free collection with AR visual feedback and haptic warnings that show, during the demonstration, whether the motion is executable by the robot (kinematics, collisions).
- Precision, latency, tasks: Manipulation in clutter and long-horizon cross-embodiment tasks (abstract).
- Policy learning: Policies trained from ARCap data perform these tasks (numbers not read).
- Assistance / comparison: User studies: novices collect robot-executable data with the feedback.
- Limitations: not confirmed
- Summary: Addresses the main weakness of robot-free collection (no on-robot feedback) with AR feedback about feasibility. Later used as the baseline interface in the 'Training Humans to Teach Robots' study.

### Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning `[have]`
- **Runyu Ding et al., 2025** | IROS 2025 | relevance 2 | arXiv:2407.03162
- Links: https://arxiv.org/abs/2407.03162 ; https://dingry.github.io/projects/bunny_visionpro.html ; https://github.com/Dingry/BunnyVisionPro
- Interface and sensing: Apple Vision Pro hand and wrist tracking; bimanual: two xArm-7 arms with 6-DoF Ability hands; fingertip FSR tactile sensors drive low-cost ERM vibration motors on the operator's fingers.
- Precision, latency, tasks: Hand retargeting 3.43 ms, arm control with collision and singularity avoidance 15.93 ms (>60 Hz). Telekinesis 10-task suite plus grasp toy, clean pan, uncover-and-pour, wipe glass, sweep floor, prepare coffee. No insertion / screwing / assembly task.
- Policy learning: ACT, Diffusion Policy and DP3 trained on 30-50 demos: e.g. clean pan ACT 9/10, uncover-and-pour ACT 8/10 (AnyTeleop+ data: 2/10); long-horizon DP3 wipe glass 7/10, sweep floor 4/10, prepare coffee 4/10.
- Assistance / comparison: Self-collision cost on sphere-modelled links, manipulability penalty near singularities, haptic feedback. Versus an AnyTeleop-based bimanual baseline: about 11% higher success and about 45% shorter completion time; matches or beats baselines on 9 of 10 Telekinesis tasks.
- Limitations: Vision Pro hand tracking is inaccurate under finger self-occlusion (jerky commands); light touches give weak haptic cues; limited hand DoF.
- Summary: Vision Pro based bimanual arm-hand teleoperation with collision / singularity avoidance and cheap haptics, evaluated by downstream imitation learning. Venue taken from the publisher record (IROS 2025, pp. 12248-12255); the arXiv page and project page do not state it.

### ALOHA Unleashed: A Simple Recipe for Robot Dexterity
- **Tony Z. Zhao et al., 2024** | CoRL 2024 | relevance 2 | arXiv:2410.13126
- Links: https://arxiv.org/abs/2410.13126 ; https://aloha-unleashed.github.io
- Interface and sensing: ALOHA 2 leader-follower puppeteering, two 6-DoF ViperX arms with parallel grippers.
- Precision, latency, tasks: Over 26,000 episodes for 5 tasks from 35 non-expert operators on 10 robots over 8 months (GearInsert 4,005, FingerReplace 5,247 episodes); gear insertion is a mm-precision friction fit.
- Policy learning: Diffusion policy: gear insert 95% (1 gear), 75% (2), 40% (3); finger replace 75%; shirt 70-75%; lace 40-70%. Using only the shortest 50% of episodes raised ShirtEasy from 30% to 55% at equal base data; 25% of the data gives 30% / 0%.
- Assistance / comparison: Operator protocol documents and reviewed test episodes; no assistance.
- Limitations: Thousands of demonstrations per task; one policy per task; out-of-distribution starts fail.
- Summary: Diffusion policies trained on over 26,000 leader-follower episodes from 35 operators reach 95% on single-gear mm-precision insertion and 75% on finger replacement with 6-DoF ViperX arms. Keeping only the shortest half of episodes raised success from 30% to 55% at equal base data, so episode duration acts as a quality signal.

### DexCap: Scalable and Portable Mocap Data Collection System for Dexterous Manipulation
- **Chen Wang et al., 2024** | RSS 2024 | relevance 2 | arXiv:2403.07788
- Links: https://arxiv.org/abs/2403.07788 ; https://dex-cap.github.io ; https://github.com/j96w/DexCap
- Interface and sensing: Electromagnetic mocap gloves for fingers, SLAM cameras on the hands for 6-DoF wrist pose, chest RGB-D LiDAR camera for the scene; no robot during collection; bimanual.
- Precision, latency, tasks: Six dexterous tasks (tea preparation, scissor cutting, ...). No insertion-specific numbers read.
- Policy learning: DexIL: inverse kinematics + point-cloud imitation learning directly from human mocap data (numbers not read).
- Assistance / comparison: Human-in-the-loop correction during policy rollouts: a residual mode applies the operator's wrist motion as small adjustments, a teleoperation mode takes over fully, switched by a foot pedal.
- Limitations: Collection time limited to about 40 minutes by power consumption (from the proceedings summary).
- Summary: Portable capture of human hand motion with electromagnetic gloves, SLAM wrist cameras and a chest RGB-D camera, used directly as robot training data. A foot-pedal-switched residual or full teleoperation correction during policy rollouts closes the remaining embodiment gap.

### OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation
- **Aadhithya Iyer et al., 2024** | CoRL 2024 | relevance 2 | arXiv:2403.07870
- Links: https://arxiv.org/abs/2403.07870 ; https://open-teach.github.io/
- Interface and sensing: Meta Quest 3 ($500) onboard hand-pose estimation at 90 Hz with mixed-reality feedback; Franka-Allegro, Kinova-Allegro, bimanual xArm7, Stretch.
- Precision, latency, tasks: 38 tasks demonstrated. 15 new users: pinch grasp success Holo-Dex 0, AnyTeleop (RGB camera) 0.2, Open Teach 0.8; flip cube time 6.6 / 13.7 / 5.5 s. USB insertion shown without numbers.
- Policy learning: Policies on 10 tasks from 3-50 demos: 86% average success.
- Assistance / comparison: User study against the camera-only AnyTeleop and Holo-Dex.
- Limitations: Depends on headset hand-pose accuracy; occluded fingers and misread pinches.
- Summary: Open-source teleoperation with Meta Quest 3 hand tracking at up to 90 Hz for arms, hands and bimanual setups, with policies trained on 10 tasks (86% average). Its 15-user study reports the camera-only AnyTeleop baseline at 0.2 success on a pinch grasp versus 0.8 for Quest 3 tracking.

### Open-TeleVision: Teleoperation with Immersive Active Visual Feedback
- **Xuxin Cheng et al., 2024** | CoRL 2024 | relevance 2 | arXiv:2407.01512
- Links: https://arxiv.org/abs/2407.01512 ; https://robot-tv.github.io/ ; https://github.com/OpenTeleVision/TeleVision
- Interface and sensing: Apple Vision Pro hand / wrist / head tracking with stereo video streamed from an actuated robot head (ZED Mini). Bimanual: Unitree H1 with 6-DoF Inspire hands, Fourier GR-1 with jaw grippers.
- Precision, latency, tasks: 60 Hz loop. Tasks: can sorting, can insertion (5.6 cm can into 7.6 cm slot, about 2 cm clearance), towel folding, unloading; teleoperation-only demos of drilling, earplug packing, pipetting, cross-country remote control. User study (4 people): stereo vs mono time 58 vs 85 s and success 100% vs 71% on insertion.
- Policy learning: ACT with DINOv2 and stereo input, 10-20 demos per task: can insertion pick / insert 90% / 87%, sorting 92% / 88% (H1), folding 100%, unloading 100%.
- Assistance / comparison: No assistance; the contribution is active stereo visual feedback. No quantitative comparison with other teleoperation systems.
- Limitations: No haptic feedback; no way to relabel imperfect expert data; occlusion by the gripper.
- Summary: VR-headset hand tracking plus active stereo egocentric view for bimanual humanoid upper bodies, with ACT policies from 10-20 demos. The insertion shown has cm-level clearance.

### Universal Manipulation Interface: In-The-Wild Robot Teaching Without In-The-Wild Robots
- **Cheng Chi et al., 2024** | RSS 2024 | relevance 2 | arXiv:2402.10329
- Links: https://arxiv.org/abs/2402.10329 ; https://umi-gripper.github.io ; https://github.com/real-stanford/universal_manipulation_interface
- Interface and sensing: Handheld 3D-printed parallel gripper with a GoPro (fisheye, side mirrors), pose from inertial-monocular SLAM, gripper width from fiducials; no robot during collection; bimanual with two grippers; about $371.
- Precision, latency, tasks: SLAM accuracy vs MoCap 6.1 mm / 3.5 deg. Cup arrangement: more than 3x faster than SpaceMouse teleoperation, 48% of bare-hand speed; tossing 64% of bare-hand speed (teleoperation: zero successful demos). No mm-precision task.
- Policy learning: Diffusion Policy: cup arrangement 100%, in-the-wild 71.7%, tossing 87.5% (57.5% without latency matching), bimanual cloth folding 70%, dish washing 70%.
- Assistance / comparison: Latency of each stream is measured and compensated at deployment. Throughput compared with SpaceMouse teleoperation and bare hands.
- Limitations: Robot kinematic limits unknown during collection (needs filtering), SLAM needs texture, no force sensing, slower than bare hands.
- Summary: Robot-free handheld data collection that transfers to robots through relative actions and latency matching. Recorded actions are observed motions, not commanded ones, which later work identifies as a problem for contact phases.

### Miniature Tangible Cube: Concept and Design of Target-Object-Oriented User Interface for Dual-Arm Telemanipulation `[have]`
- **Shingo Kitagawa et al., 2021** | RA-L 2021 (vol. 6, no. 4) | relevance 2 | not on arXiv
- Links: https://doi.org/10.1109/LRA.2021.3096475
- Interface and sensing: A tangible miniature cube with which the operator indicates the target object's orientation and contact state, instead of commanding end-effector poses; a state-machine motion planner turns this into dual-arm motions on a PR2.
- Precision, latency, tasks: Real-world dual-arm manipulation tasks with geometric and physical constraints (details not read; publisher abstract elided).
- Policy learning: not confirmed
- Assistance / comparison: Object-centred command interface: the robot plans the arm motions, the human specifies object state.
- Limitations: not confirmed
- Summary: Object-oriented (not end-effector-oriented) telemanipulation interface. Bibliographic record verified (RA-L 6(4):6977-6984); content taken from index summaries only.

## 4. Interface comparisons, operator studies, and what makes demonstration data good

### TeleOpBench: A Simulator-Centric Benchmark for Dual-Arm Dexterous Teleoperation
- **Hangyu Li et al., 2025** | arXiv preprint (no venue stated on arXiv or project page; Semantic Scholar lists arXiv only) (venue not verified) | relevance 3 | arXiv:2505.12748
- Links: https://arxiv.org/abs/2505.12748 ; https://gorgeous2002.github.io/TeleOpBench/ ; https://github.com/cyjdlhy/TeleOpBench
- Interface and sensing: Four interfaces under one protocol: Xsens inertial MoCap suit + Manus gloves, Apple Vision Pro, isomorphic upper-body exoskeleton with Hall-sensor gloves, and monocular vision (SMPLer-X body/arm pose + MediaPipe fingers + Kalman filter, Pink IK). Dual-arm humanoid upper bodies with dexterous hands, in simulation (Unitree H1-2, GR1-T2, G1) and on a real dual-arm platform.
- Precision, latency, tasks: 30 simulated tasks; 10 evaluated in sim and real with 4 participants. Monocular vision success per task (sim): 80, 100, 80, 40, 70, 60, 0, 50, 10, 0% (mean about 49%); real: 100, 70, 80, 40, 60, 20, 0, 40, 10, 0%. Xsens MoCap: 100% on 8 of 10 sim tasks and fastest on most tasks. No insertion task evaluated (twist_bottle_cap and stack_toyblocks exist in the task list but were not in the 10).
- Policy learning: No policy trained (logging is provided for future imitation learning).
- Assistance / comparison: Direct, same-task comparison of four interface families; monocular vision is the weakest, attributed to low frame rate, coarse wrist orientation and occlusion.
- Limitations: Upper-body tabletop only; no haptic feedback in any modality; four participants.
- Summary: The only verified benchmark that puts monocular-vision teleoperation next to MoCap, VR and exoskeleton interfaces on identical bimanual tasks. Vision reaches roughly half the success of the others and fails outright on the hardest tasks.

### Hidden Variables Behind Real-Robot Data Quality: Lessons from Hundreds of Thousands of Hours
- **Maniformer Real-World Manipulation Team et al., 2026** | arXiv preprint (technical report) | relevance 3 | arXiv:2611.22388
- Links: https://arxiv.org/abs/2611.22388 ; https://teleop.agibot.com/
- Interface and sensing: Industrial-scale study over VR with body tracking, hand controllers, SpaceMouse, force-feedback exoskeleton; position vs compliant control; one-channel (mode-switched) vs parallel body-part control; absolute vs relative mapping; 25 dual-arm robot models.
- Precision, latency, tasks: Latency: for a 2 cm target, 0 -> 200 ms extra latency doubles completion time (13 -> 26 s), 800 ms gives 62 s; each 100 ms of gripper latency adds about 200 ms per pick-and-place; target below about 100 ms end-to-end. Parallel control cuts completion time 43-53%. Compliant vs position control: success 100% vs 80-87% on door opening, wiping, box carrying; peak force -55 to -71%.
- Policy learning: pi0.5: policies keep about 90% of the extra path length and 45% of the extra jerk in detour-contaminated demos (time +29%); active-search demos raise arm-selection accuracy from 50% to 100%; inference-time joint-zero miscalibration gives 0/30.
- Assistance / comparison: Recommends accepting demonstrations on path efficiency, continuity and duration, not success alone; compliant control for contact tasks.
- Limitations: Few tasks and operators per experiment, one policy model, mostly single training runs.
- Summary: Quantifies how latency, control-interface friction and operator detours enter the data and are reproduced by the learned policy. The latency numbers are directly applicable to budgeting a vision pipeline.

### Training Humans to Teach Robots: Upskilling, Transfer and Retention of Visuomotor Demonstration Skills
- **Endong Sun et al., 2026** | arXiv preprint | relevance 3 | arXiv:2611.36212
- Links: https://arxiv.org/abs/2611.36212
- Interface and sensing: Bare-hand AR demonstration (Meta Quest 3, ARCap-based): participants align fingertips with a virtual gripper of a Franka digital twin; AR cues show a spatial corridor, contact orientation and a speed bar.
- Precision, latency, tasks: In simulation all demos complete the task, yet varying path, contact orientation or timing lowers policy success by 70 points on average (grasp 87.5% -> 2.5-10%; insertion 62.5% -> 0-12.5%).
- Policy learning: 3D Diffusion Policy, 30 demos: trained participants 14% -> 75% vs control 17% -> 15%; held-out cube 91% vs 25%; two months later 84.6% vs 45.6% on new objects.
- Assistance / comparison: Guidance is derived from which demonstrations make the trained policy succeed (deployment success), not from task completion. Baseline: online ARCap feedback 20-27%.
- Limitations: Expert-defined cues, one learner, one platform, 10 participants per group.
- Summary: Demonstration consistency (path, contact orientation, timing) dominates policy success even when every demonstration completes the task: variation lowered success by 70 points on average in simulation. Twenty novices trained with AR guidance produced data giving 75% versus 15% policy success, and the advantage persisted two months later.

### Perfect Demo Makes Poor Teacher: Learning Robust Alignment from Critical Motion Segments
- **Mingyu Liu et al., 2026** | arXiv preprint | relevance 3 | arXiv:2606.15587
- Links: https://arxiv.org/abs/2606.15587
- Interface and sensing: Teleoperated demonstrations for fine-grained insertion, stacking and alignment (interface not read).
- Precision, latency, tasks: Finding: a skilled teleoperator compresses alignment and recovery into a brief window, so fluent demos starve the policy of supervision where precision matters.
- Policy learning: Slowing down near alignment and resampling critical segments help mainly by broadening coverage of recovery states. STAIR (motion-aware feature between VLM and action expert) on fluent data: 50.0% -> 62.2%, close to 64.4% with deliberate demonstrations.
- Assistance / comparison: Compares fluent versus deliberate demonstration styles.
- Limitations: not confirmed
- Summary: For insertion and alignment, slower, deliberate demonstrations with visible corrections teach better than fast expert ones. Suggests that the corrective motion a noisy interface forces is not purely harmful if it covers recovery states.

### The Relative Value of Demonstration Data: Execution Time Limits and Operator Mixtures in Behavior Cloning
- **Jiaxuan Guo et al., 2026** | arXiv preprint | relevance 3 | arXiv:2611.11947
- Links: https://arxiv.org/abs/2611.11947
- Interface and sensing: Uses robomimic's simulated Square and Can datasets, whose demos come from teleoperators labelled Better and Worse.
- Precision, latency, tasks: Defines a data multiple: ratio of demo counts two operator groups need for equal policy success.
- Policy learning: Square, 25 s limit: all-Worse data needs 1.55x as many demos as all-Better; with a 100 s limit 1.11x (most of the gap is slowness copied by the policy). A half-and-half mixture needs 13% more than the proportional prediction. Worse operators are only cheaper if paid less than a third of Better operators.
- Assistance / comparison: Compares operator skill groups, not devices.
- Limitations: Simulation, two tasks, behaviour cloning only.
- Summary: Puts a number on operator quality: slower, less consistent demonstrations cost about 1.5x more data, and mixing qualities is worse than proportional. A model for how to price the data from a noisier interface.

### How to Train Your Robots? The Impact of Demonstration Modality on Imitation Learning
- **Haozhuo Li et al., 2025** | ICRA 2025 | relevance 3 | arXiv:2503.07017
- Links: https://arxiv.org/abs/2503.07017
- Interface and sensing: Kinesthetic teaching vs VR-controller teleoperation (Oculus Quest) vs SpaceMouse on a Franka Panda with Cartesian impedance control.
- Precision, latency, tasks: Tasks: open drawer, flip glass, push sanitizer. Data quality metrics: action variance among nearest neighbours (consistency), state variance (diversity), jerk. 12-person study: kinesthetic has the lowest mental demand and frustration but the highest physical demand; most users would choose teleoperation for large-scale collection.
- Policy learning: Diffusion Policy: kinesthetic data gave the best policies on two of three tasks; mixing a few kinesthetic demos with VR data beat single-modality data by 20% on average (flip glass 75% vs 70%).
- Assistance / comparison: Explains the effect by action consistency: kinesthetic data is more consistent and less jerky, teleoperated data covers more states.
- Limitations: Small study, single demonstrator for policy data, metrics ignore visual state, no force sensor.
- Summary: Compares kinesthetic teaching, VR-controller and SpaceMouse teleoperation through to Diffusion Policy success. Interface choice changes policy success through action consistency and jerk, and mixing a few kinesthetic demos with VR data beats either alone by 20% on average.

### Data Quality in Imitation Learning
- **Suneel Belkhale et al., 2023** | NeurIPS 2023 | relevance 3 | arXiv:2306.02437
- Links: https://arxiv.org/abs/2306.02437
- Interface and sensing: Not an interface paper: a formalism for demonstration data quality through distribution shift.
- Precision, latency, tasks: Two properties: action divergence (mismatch between expert and learned policy at given states) and transition diversity (system noise for a given state and action).
- Policy learning: Theory plus experiments across data sources: state diversity is not always beneficial; action divergence and transition diversity interact.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: The reference formalization of what makes demonstration data good: consistent actions at similar states and enough transition diversity to keep the policy in distribution. Gives the vocabulary used by later interface studies.

### Can the General Public Teach Robots Using Vision-Language-Action Models? A Study on the Utility of VLAs and Data Collection Interfaces for Diverse User Populations
- **Weiwei Gu et al., 2026** | HRI 2027 | relevance 2 | arXiv:2612.02385
- Links: https://arxiv.org/abs/2612.02385
- Interface and sensing: GELLO leader arm (joint-to-joint) vs Meta Quest controller (Cartesian pose + IK) on a Franka FR3; pi0.5 fine-tuned per user and per interface.
- Precision, latency, tasks: Two pick-and-place teaching tasks, 5 demos per task per interface; 24 younger and 12 older adults. Teaching time (younger): GELLO 17.6 min vs VR 18.7 min (n.s.); NASA-TLX VR 6.94 vs GELLO 5.82 (p<.05). Older adults preferred GELLO.
- Policy learning: Downstream pi0.5 success, younger adults: GELLO 74.8% vs VR 60.2% (p=.051, n.s.); older adults 62.5% vs 69.2% (n.s.). Task effect significant (75.2% vs 59.8%, p<.005).
- Assistance / comparison: Within-subject comparison of two interfaces through to trained-policy success.
- Limitations: Simple tabletop tasks, short interaction, one round of learning.
- Summary: A controlled user study in which the collection interface (GELLO vs VR controller) did not significantly change downstream VLA success, while the task did. Evidence that for easy tasks the interface matters less than for precise ones.

### Static Is Not Enough: A Comparative Study of VR and SpaceMouse in Static and Dynamic Teleoperation Tasks
- **Yijun Zhou et al., 2026** | HRI 2026 Companion (Late-Breaking Reports) | relevance 2 | arXiv:2601.13042
- Links: https://arxiv.org/abs/2601.13042 ; https://github.com/ZoExOr/VR2Arm-Proj
- Interface and sensing: Quest 3 controller (pose control) vs SpaceMouse (velocity control) on a Franka Panda.
- Precision, latency, tasks: 25 participants; static tasks 94.0 vs 84.0% and 77.7 vs 76.7% (n.s.); dynamic tasks 31.2 vs 0% and 50.9 vs 33.3%; VR faster on all tasks; NASA-TLX 2.87 vs 3.91; 92% prefer VR.
- Policy learning: No policy trained; trajectories not logged.
- Assistance / comparison: Within-subject interface comparison.
- Limitations: Fixed interface order; no data-quality measurement.
- Summary: A 25-person within-subject study of a VR controller versus a SpaceMouse on a Franka. The two are statistically equal on static tasks, but on dynamic tasks VR reaches 31.2% and 50.9% versus 0% and 33.3%, so interface evaluations on quasi-static tasks alone can mislead.

### Teleoperation, Simulation, or Human Video? Data Utilization Law for Robot Manipulation `[have]`
- **Chenhao Shi et al., 2026** | CVPR 2026 Findings | relevance 2 | not on arXiv
- Links: https://doi.org/10.1109/CVPRF71909.2026.00138
- Interface and sensing: Compares three data sources: real teleoperation, simulation, human video.
- Precision, latency, tasks: Three manipulation tasks, Diffusion Policy and pi0, over 10,000 trajectories.
- Policy learning: Exchange rates with one teleoperated demo as the unit: about 8 simulation samples equal 1 teleoperated sample for generalization; about 10 human-video samples can negate the benefit of one teleoperated sample in-domain; effects vary by task.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Quantifies how much cheaper data sources are worth relative to teleoperated robot data. Verified from the CVPR page and the publisher abstract; not on arXiv.

### What Novice Operators See Changes What the Policy Learns: A User Study of Keypoint Hand Visual Representation for Teleoperated Demonstration
- **Amane Yamaguchi et al., 2026** | arXiv preprint | relevance 2 | arXiv:2610.27907
- Links: https://arxiv.org/abs/2610.27907 ; https://omron-sinicx.github.io/point-hand/
- Interface and sensing: PointHand: teleoperation of a multi-fingered robot hand in simulation where the hand is rendered to the operator as sparse keypoints, the same keypoints the policy observes.
- Precision, latency, tasks: Mug-in-box task; 18 novices and 4 experts, 2,200 trials: thumb-and-index rendering gave 441 / 600 successful demos vs 320 / 600 with the real hand shape.
- Policy learning: Diffusion policies: those demos went from weakest (46.3%, point-cloud policy) to strongest (57.3%, keypoint policy).
- Assistance / comparison: Three visual renderings compared.
- Limitations: Simulation, one task.
- Summary: Rendering the robot hand to the operator as the same sparse keypoints the policy observes changed both collection and learning: 441 vs 320 successful demos out of 600, and 57.3% policy success with a keypoint policy. The value of a demonstration therefore depends jointly on what the operator saw and what the policy observes.

### Consistency Matters: Defining Demonstration Data Quality Metrics in Robot Learning from Demonstration
- **Maram Sakr et al., 2024** | ACM Transactions on Human-Robot Interaction, vol. 15 (journal, not in the top-tier list; arXiv Dec 2024) | relevance 2 | arXiv:2412.14309
- Links: https://arxiv.org/abs/2412.14309
- Interface and sensing: Demonstrations by users of varied expertise on a PR2 (button pressing, N = 24) and a UR5 (pick-and-place, N = 30).
- Precision, latency, tasks: Evaluates motion characteristics as consistency measures that predict learning performance before training.
- Policy learning: Consistency metrics predict 70% and 89% of task success in the two studies, and generalization success with 76% and 91% accuracy.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Evaluates motion characteristics of demonstrations as consistency metrics in two user studies (PR2, N = 24; UR5, N = 30). The metrics predict 70% and 89% of task success before training, without expert reference data.

### What Matters in Learning from Offline Human Demonstrations for Robot Manipulation
- **Ajay Mandlekar et al., 2021** | CoRL 2021 (Oral) | relevance 2 | arXiv:2108.03298
- Links: https://arxiv.org/abs/2108.03298 ; https://arise-initiative.github.io/robomimic-web/
- Interface and sensing: robomimic: human demonstration datasets of varying operator quality on five simulated and three real multi-stage tasks.
- Precision, latency, tasks: Six offline learning algorithms studied.
- Policy learning: Lessons include strong dependence on demonstration quality and on design choices such as history and stopping criteria.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: The robomimic study of six offline learning algorithms on human demonstration datasets of varying operator quality. It shows strong dependence of policy success on who collected the data; its Better / Worse operator splits are the testbed of the 2026 Relative Value study in this list.

## 5. Assisted or semi-automatic collection, shared autonomy, human corrections, assembly data

### Scalable, Intuitive, Mixed Reality-Based Semi-Autonomous Robotic Telemanipulation for the Execution of a Fine-Grained Bimanual Task
- **Shifei Duan et al., 2026** | IROS 2026 | relevance 3 | arXiv:2610.25006
- Links: https://arxiv.org/abs/2610.25006
- Interface and sensing: Apple Vision Pro hand tracking (wrist poses, thumb-index distance for the gripper), i.e. camera-based bare-hand input; two 6-DoF UR5e arms with parallel grippers, bimanual.
- Precision, latency, tasks: Bimanual peg-in-hole (connector into enclosure) with 1 mm tolerance. Collection success for 30 successful demos: conventional teleoperation 0.78 (insertion 0.81, 35.5 s), autonomous grasp + manual insertion 0.77 (0.91, 36.5 s), expert-trajectory replay with operator increments 0.86 (1.00, 41.3 s).
- Policy learning: ACT from 30 demos per mode, 30 autonomous rollouts: conventional data 0.03, autonomous-grasp data 0.67, trajectory-replay data 0.77.
- Assistance / comparison: FoundationPose gives object poses for autonomous grasping; in the replay mode an expert insertion trajectory is played back, pausing while the operator's hand displacement is added as a correction. Only compared with its own fully manual mode.
- Limitations: No force/torque feedback; face-up objects only; few demonstrations.
- Summary: Vision-tracked bare-hand bimanual teleoperation of 6-DoF gripper arms on a 1 mm insertion, where semi-autonomy (autonomous grasp + replay with human corrections) raises policy success from 3% to 77%. The nearest published match to the team's hardware class and task precision.

### Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy
- **Shuo Sha et al., 2026** | CoRL 2026 (Spotlight) | relevance 3 | arXiv:2603.17016
- Links: https://arxiv.org/abs/2603.17016 ; https://residual-copilot.github.io/ ; https://github.com/shuosha/Residual_Copilot
- Interface and sensing: GELLO leader arm (joint angles -> task-space pose) driving an xArm 7 with a wrist force-torque sensor, 15 Hz commands, admittance control. Object poses from FoundationPose (RealSense D455).
- Precision, latency, tasks: Gear meshing (NIST board, radial clearance < 1 mm), M32 nut threading (>= 180 deg), 8 mm peg insertion (< 2.5 mm position error). 16-participant study, > 20 h. Project page (demo section): nut threading success 40% -> 100%; gear meshing time 16.4 -> 10.9 s; peg insertion 26.0 -> 18.1 s. Simulation task progress without -> with copilot: gear 0.87 -> 1.00, peg 0.85 -> 0.99, nut 0.16 -> 0.81.
- Policy learning: Vision Diffusion Policy on gear meshing, 20 trials: trained on direct teleoperation data 1/20 insertions (matched attempts) and 0/20 (matched successes); on copilot-assisted data 11/20 and 9/20.
- Assistance / comparison: Residual copilot (PPO, LSTM) trained in Isaac Lab against a kNN surrogate of the human fit from under 5 min of real teleoperation; observations are fingertip and object-relative poses, velocities, the human's base action (no images). Beats a guided-diffusion expert and residual BC baselines.
- Limitations: Assumes operators behave the same with and without assistance; needs object pose tracking and a simulation of each task.
- Summary: Learned residual assistance for leader-follower teleoperation on sub-mm contact tasks, with a user study and a demonstration that assisted data trains much better policies. The human interface is a GELLO arm, not vision.

### From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation
- **Murilo Vinicius da Silva et al., 2026** | arXiv preprint | relevance 3 | arXiv:2607.17323
- Links: https://arxiv.org/abs/2607.17323 ; https://perception-to-assistance.github.io
- Interface and sensing: A single ZED 2i RGB-D camera watches the operator's bare arm and hand (MediaPipe Pose + Hands), no wearables or calibration. Hand gestures open/close the gripper and switch modes. Controls the 6-DoF Spot arm with jaw gripper; single arm.
- Precision, latency, tasks: Positional RMSE 59 mm (x 21, y 42, z 35 mm) between operator wrist and robot wrist against OptiTrack, full pipeline. Controller 50 Hz. Tasks: quarter-turn of a wheel valve, pick-and-place of a power drill. No insertion / screwing / assembly.
- Policy learning: No policy trained.
- Assistance / comparison: Target named by text, grounded by a VLM and tracked by SAM 2; an attractive potential field (0.4 m radius) corrects the operator's reference toward the grasp frame; cuRobo MPPI enforces collision avoidance; gesture-triggered autonomous grasp. Success over 5 trials (valve / pick): teleoperation only 0/5, 1/5; + collision avoidance 2/5, 2/5; + potential field 3/5, 4/5; full 5/5, 5/5; autonomous 4/5, 4/5.
- Limitations: Two operators, no user study, no wearable/joystick baseline; a single affordance point per target; depth errors in the grasp service.
- Summary: Camera-only bare-hand teleoperation (59 mm RMSE) made usable by target-aware assistance: raw teleoperation succeeds 1/10, the assisted system 10/10. The closest verified example of a geometric assistance layer on top of noisy vision teleoperation, but at grasp-level precision only.

### Human-in-the-Loop Task and Motion Planning for Imitation Learning
- **Ajay Mandlekar et al., 2023** | CoRL 2023 | relevance 3 | arXiv:2310.16014
- Links: https://arxiv.org/abs/2310.16014 ; https://hitltamp.github.io
- Interface and sensing: Smartphone 6-DoF teleoperation (phone pose displacement -> end-effector displacement); single arm; robosuite simulation and a real arm.
- Precision, latency, tasks: TAMP plans free-space motion, grasps and approaches; the human teleoperates only contact-rich segments (insertions in Square, Coffee, Tool Hang, Three Piece Assembly). 15-user study, 10 min per system: Coffee 431 vs 168 demos, Square Broad 747 vs 166, Three Piece Assembly Broad 227 vs 117. 200 demos x 9 tasks: 321.7 vs 655.1 min.
- Policy learning: BC on the human segments with TAMP-gated control: 100% on Square / Coffee / Three Piece Assembly, Tool Hang 78.7-80.7%; real robot 62-74%. From the same 200 demos, image policies: Square Broad 100% vs 15.3% for full-trajectory teleoperation data.
- Assistance / comparison: One operator serves a fleet of robots through a queue. Direct comparison with conventional full-trajectory teleoperation (above).
- Limitations: Needs prior knowledge of which segments are hard for TAMP, a PDDLStream task description, coarse object models and pose estimation.
- Summary: Splits each demonstration into planner-driven segments and short human-teleoperated contact segments, more than tripling throughput and improving policies. The human interface is only needed for the precise part, which changes what the interface has to be good at.

### Stiffness Copilot: An Impedance Policy for Contact-Rich Teleoperation
- **Yeping Wang et al., 2026** | IROS 2026 | relevance 3 | arXiv:2603.14068
- Links: https://arxiv.org/abs/2603.14068 ; https://stiffness-copilot.github.io
- Interface and sensing: Operator hand pose tracked by OptiTrack (120 Hz) with a foot-pedal clutch commands the pose of a Franka FR3 under impedance control; a wrist RGB camera feeds the stiffness policy.
- Precision, latency, tasks: Vase wiping, peg-in-hole (gear-shaped pin, 0.3 mm clearance), cabinet door opening; 18 participants. Peg-in-hole (low / copilot / high stiffness): success 0.67 / 0.81 / 0.70, max force 49.0 / 33.4 / 80.6 N, time 35.4 / 24.2 / 22.0 s.
- Policy learning: No manipulation policy trained from the data.
- Assistance / comparison: Shared control: human commands pose, a vision policy (frozen DINOv3 + MLP) sets a direction-dependent stiffness matrix (300-3000 N/m, 90 Hz); trained in simulation from privileged contact forces with 16 demos per task, zero-shot to real images.
- Limitations: Translational stiffness only; quasi-static contact; generalization to unseen objects not evaluated.
- Summary: Free-hand (tracked) pose teleoperation completing a 0.3 mm insertion when the robot, not the human, chooses compliance. Assistance on the impedance channel, leaving the geometric command to the operator.

### SharedAssembly: A Data Collection Approach via Shared Tele-Assembly
- **Yansong Wu et al., 2025** | arXiv preprint (no venue stated on arXiv or project page; Semantic Scholar lists arXiv only) (venue not verified) | relevance 3 | arXiv:2503.12287
- Links: https://arxiv.org/abs/2503.12287
- Interface and sensing: Two identical Franka Panda arms in position-force bilateral leader-follower teleoperation; stereo view from two RealSense D435i.
- Precision, latency, tasks: Peg-in-hole with clearances 0.25, 0.13, 0.07, 0.10, 0.10 and 0.02 mm (round, cuboid, hexagonal pegs). Average success: unilateral 67.4%, bilateral 91.0%, SharedAssembly 97.0%; at 0.07 mm: 48.2 / 66.7 / 94.1%. 29 participants (8 expert, 10 intermediate, 11 novice).
- Policy learning: No policy trained.
- Assistance / comparison: Leader side: soft virtual fixtures keep orientation aligned (operator controls translation and rotation about the assembly axis). Follower side: sinusoidal wiggle in rx, ry when lateral contact force exceeds a threshold, hidden from the operator's force feedback.
- Limitations: Fixed vertical assembly axis, peg-in-hole only, time delay out of scope.
- Summary: Shared autonomy for sub-mm tele-assembly that brings intermediate users above experts using plain bilateral teleoperation. Shows hand-designed geometric assistance working, but with a known assembly axis and force-feedback hardware.

### Hybrid Imitation Learning: Teleoperation Augmentation Primitives that Policies Learn to Trigger
- **Jonne Van Haastregt et al., 2025** | arXiv preprint (no venue stated on arXiv or project page; Semantic Scholar lists arXiv only) (venue not verified) | relevance 3 | arXiv:2512.04960
- Links: https://arxiv.org/abs/2512.04960 ; https://hybrid-imitation.github.io/
- Interface and sensing: Quest VR / AR controller teleoperation with operator-triggered primitives (speech, AR menu or button): axis locks, perching waypoints, pose anchors, and open-loop routines such as unscrewing. ViperX 300 S and UR16e.
- Precision, latency, tasks: Simulated square peg insertion (wrist camera only), mug clean-up; real vial aspiration, liquid transfer, container unscrewing; industrial clutch assembly proof of concept (70 consecutive insertions). Operator time / workload not measured.
- Policy learning: Diffusion Policy without -> with primitives: square 0.372 -> 0.531, mug clean-up 0.203 -> 0.323. Real unscrewing: policy that triggers the routine 14/21 (67%) vs plain policy 8/21 (38%).
- Assistance / comparison: Primitive activations are recorded as extra action channels so the policy learns to invoke them. Compared with unassisted demonstrations and with the same data without the channel.
- Limitations: Routines are open-loop and hand-authored per task; misfires in 7-20% of episodes; small real-robot sample.
- Summary: Lets the operator hand over motions that are hard for a human interface (exact axis, multi-turn unscrewing) to robot-side primitives that the policy later triggers itself. Directly relevant to multi-turn screwing with limited wrist range.

### Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections
- **Xiaomeng Xu et al., 2025** | NeurIPS 2025 | relevance 3 | arXiv:2506.16685
- Links: https://arxiv.org/abs/2506.16685 ; https://compliant-residual-dagger.github.io ; https://github.com/yifan-hou/force_control
- Interface and sensing: Kinesthetic handle on the end-effector of a UR5 under admittance control: the human pushes on the robot while the policy keeps running, giving delta corrections; a force sensor records correction and contact force.
- Precision, latency, tasks: Book flipping, NIST belt assembly, cable routing, NIST gear insertion (sub-mm). 50-100 correction episodes.
- Policy learning: Base diffusion policy 40% (book) and 15.6% (belt). Compliant residual policy with force input: +60% and +50%; 64% average improvement over four tasks; belt assembly 96.8% with the MLP residual. Fine-tuning on the corrections lowers success (-30%, -15.6%).
- Assistance / comparison: Compared with take-over (HG-DAgger style) correction: on-policy delta correction is 45% higher on book flipping and gives smoother data with less distribution shift.
- Limitations: Base policy needs 10-20% success first; kinesthetic correction is labour-intensive; single arm only.
- Summary: Human corrections given as small compliant deltas during policy execution, learned by a fast force-aware residual policy. Strong evidence that correction data, not more full demonstrations, fixes contact-rich failures.

### Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning
- **Jianlan Luo et al., 2025** | Science Robotics 10(105), 2025 | relevance 3 | arXiv:2410.21845
- Links: https://arxiv.org/abs/2410.21845 ; https://hil-serl.github.io/ ; https://github.com/rail-berkeley/hil-serl
- Interface and sensing: SpaceMouse for 20-30 initial demonstrations and for interventions during on-robot RL; single-arm and dual-arm setups.
- Precision, latency, tasks: RAM insertion, SSD assembly, USB grasp-insertion, cable clipping, IKEA shelf panels and whole assembly, car dashboard, timing belt, handover, Jenga whipping, flipping. 1-2.5 h of training per task (timing belt 6 h); 100% success on all.
- Policy learning: BC with the same data -> HIL-SERL: RAM 29 -> 100%, USB 26 -> 100%, IKEA top panel 35 -> 100%, IKEA whole assembly 1/10 -> 10/10, timing belt 2 -> 100%. HG-DAgger on the same episodes: 49.7% average and 9.6 s cycle vs 100% and 5.4 s.
- Assistance / comparison: Interventions go to both demo and RL buffers; policy transitions to the RL buffer. Without online corrections: RAM 48%, dashboard 0%.
- Limitations: Task-specific reward classifiers and on-robot training per task; long sparse interventions can destabilize training.
- Summary: Human demonstrations plus interventions inside real-world RL reach near-perfect precise assembly, including IKEA parts, within hours. A low-fidelity interface (SpaceMouse) suffices because RL, not the demonstrations, supplies the precision.

### FurnitureBench: Reproducible Real-World Benchmark for Long-Horizon Complex Manipulation
- **Minho Heo et al., 2023** | RSS 2023 (journal version: IJRR 44, 2025) | relevance 3 | arXiv:2305.12821
- Links: https://arxiv.org/abs/2305.12821 ; https://clvrai.com/furniture-bench ; https://github.com/clvrai/furniture-bench
- Interface and sensing: Oculus Quest 2 controller + keyboard teleoperation of one Franka Panda (delta end-effector pose at 10 Hz); the keyboard rotates the wrist in place for screwing.
- Precision, latency, tasks: Eight 3D-printed IKEA-style furniture models; screwing a leg needs at least five 90-degree screw-and-regrasp motions. 5,100 demonstrations, 219.6 hours, two operators; demos 37-228 s.
- Policy learning: BC and IQL fail to complete any full assembly. one_leg with 1,000 demos: IQL 40% success, failing at insertion 60% of the time; insertion skill alone 0-20%; screwing 0-90% depending on the model.
- Assistance / comparison: No assistance beyond the keyboard wrist rotation; no interface comparison.
- Limitations: Single arm; parts enlarged relative to real IKEA screws; sim-to-real gap in FurnitureSim.
- Summary: The public benchmark closest to the team's target task (screwing table legs). Even 1,000 teleoperated demos give 40% on one leg, with insertion as the bottleneck, so it documents how hard this task is for plain teleoperation + imitation.

### JUICER: Data-Efficient Imitation Learning for Robotic Assembly
- **Lars Ankile et al., 2024** | IROS 2024 | relevance 3 | arXiv:2404.03729
- Links: https://arxiv.org/abs/2404.03729 ; https://imitation-juicer.github.io/ ; https://github.com/ankile/imitation-juicer
- Interface and sensing: SpaceMouse teleoperation in the FurnitureBench simulator, with an undo button; about 50 demos per task (1-3 h).
- Precision, latency, tasks: one_leg, round_table, lamp, square_table (1-4 precise insertions each).
- Policy learning: Diffusion policy baseline / with trajectory augmentation + collect-and-infer: one_leg 59 / 74%, round_table 18 / 32%, lamp 6 / 28%, square_table 6 / 15%. With 10 demos + 90 rollouts + 100 augmentations about 71% on one_leg (10 demos alone 19%).
- Assistance / comparison: Trajectory augmentation: reset to an annotated bottleneck state, perturb the end-effector, record the corrective path back (synthetic recovery data around insertion); annotation adds about 15% collection time.
- Limitations: Simulation only; fixed initial pose distributions.
- Summary: Synthesizes recovery behaviour around bottleneck (insertion) states from few furniture-assembly demos. Concrete baseline numbers for the team's target task family in simulation.

### Learning Beyond What Humans Can Demonstrate
- **Yuchen Song et al., 2026** | CoRL 2026 | relevance 3 | arXiv:2609.24996
- Links: https://arxiv.org/abs/2609.24996 ; http://guardrail-policy.github.io/
- Interface and sensing: VR teleoperation; GLIDE takes a task description and the teleoperation code and writes guardrails that use system state to filter teleoperation and policy commands.
- Precision, latency, tasks: Three tasks that are hard or impossible to teleoperate directly (tomato plate transfer, marker handover and stand, wine serving): data-collection success 0-10% -> 70-90%.
- Policy learning: Guarded policies trained on mixed data: 70%, 60%, 60%.
- Assistance / comparison: Automatically generated command filters (constraints on failure-prone actions) refined from trajectory feedback; better than naive VR teleoperation and expert hand-coded guardrails.
- Limitations: not confirmed
- Summary: Addresses tasks where teleoperation yields 0-10% successful demonstrations by generating state-based guardrails that filter operator and policy commands. Data-collection success rises to 70-90% and guarded policies reach 60-70%.

### BlenDAgger: Blended Shared Control for Interactive Imitation Learning
- **Cailyn Smith et al., 2026** | arXiv preprint | relevance 2 | arXiv:2609.37599
- Links: https://arxiv.org/abs/2609.37599
- Interface and sensing: Interventions during policy rollouts are blended with the policy's own action by shared control instead of full take-over.
- Precision, latency, tasks: Five manipulation tasks (two real, three simulated); user study n = 14.
- Policy learning: 30 or more percentage points higher autonomous success than HG-DAgger on two real tasks.
- Assistance / comparison: 57% smoother transitions between policy and human control, 14% higher trajectory similarity to the training data, faster collection.
- Limitations: not confirmed
- Summary: During interventions the human's action is blended with the policy's by shared control instead of replacing it. This gives 57% smoother transitions and 30+ points higher autonomous success than HG-DAgger on two real tasks.

### RoboPocket: Improve Robot Policies Instantly with Your Phone
- **Junjie Fang et al., 2026** | CoRL 2026 | relevance 2 | arXiv:2603.05504
- Links: https://arxiv.org/abs/2603.05504 ; https://robo-pocket.github.io
- Interface and sensing: Smartphone-based robot-free handheld collection; the current policy's predicted trajectory is shown in AR so the user can see where it would fail and record corrective data without a robot.
- Precision, latency, tasks: Diverse real-world tasks (abstract).
- Policy learning: Online corrective collection improves sample efficiency by up to 2x over adding offline demonstrations; policy updated within minutes.
- Assistance / comparison: DAgger-inspired loop without deploying the imperfect policy on hardware.
- Limitations: not confirmed
- Summary: A smartphone handheld interface shows the current policy's predicted trajectory in AR so users record corrective data exactly where the policy would fail, without a robot. Online corrective collection is up to 2x more sample-efficient than adding offline demonstrations.

### Human-Agent Joint Learning for Efficient Robot Manipulation Skill Acquisition
- **Shengcheng Luo et al., 2025** | ICRA 2025 | relevance 2 | arXiv:2407.00299
- Links: https://arxiv.org/abs/2407.00299 ; https://norweig1an.github.io/HAJL.github.io/
- Interface and sensing: Teleoperation of an arm with dexterous hand or gripper in which the operator shares control of the end-effector with a learned assistive agent; the control ratio is adjustable.
- Precision, latency, tasks: Simulation and real experiments with user studies.
- Policy learning: Data collected under shared control is of sufficient quality for downstream training (abstract). An earlier arXiv version states +30% collection success rate and nearly doubled collection speed.
- Assistance / comparison: The assistive agent is trained on the data as it accumulates, so the human does progressively less.
- Limitations: not confirmed
- Summary: The operator shares end-effector control with an assistive agent that is trained online on the demonstrations it helps collect, with an adjustable control ratio. User studies report more efficient collection with data still adequate for downstream training.

### RoboCopilot: Human-in-the-loop Interactive Imitation Learning for Robot Manipulation
- **Philipp Wu et al., 2025** | arXiv preprint (no venue stated on arXiv or project page; Semantic Scholar lists arXiv only) (venue not verified) | relevance 2 | arXiv:2503.07771
- Links: https://arxiv.org/abs/2503.07771
- Interface and sensing: Compliant bilateral teleoperation system that allows seamless switching of control between the human and an autonomous policy on a bimanual robot.
- Precision, latency, tasks: Simulation and hardware bimanual tasks (numbers not read).
- Policy learning: Interactive teaching more efficient than passive demonstration collection (abstract).
- Assistance / comparison: The interface is designed for take-over and hand-back (DAgger-style) rather than for full demonstrations.
- Limitations: not confirmed
- Summary: A compliant bilateral teleoperation system for bimanual arms built for seamless switching between human and policy control. It supports intervention-based (DAgger-style) teaching rather than full passive demonstrations; numbers were not read.

### PATO: Policy Assisted TeleOperation for Scalable Robot Data Collection
- **Shivin Dass et al., 2023** | RSS 2023 | relevance 2 | arXiv:2212.04708
- Links: https://arxiv.org/abs/2212.04708 ; https://clvrai.com/pato
- Interface and sensing: Teleoperation with a learned assistive policy that executes repetitive behaviours and asks for human input only when uncertain about which subtask to do.
- Precision, latency, tasks: User studies with a real robot and a simulated robot fleet.
- Policy learning: not confirmed
- Assistance / comparison: Reduces operator mental load, improves collection efficiency, lets one operator control multiple robots.
- Limitations: not confirmed
- Summary: A learned assistive policy executes repetitive parts of a demonstration and asks the human only when uncertain about the next subtask. User studies show lower mental load and one operator controlling several robots; the aim is throughput, not precision.

## 6. Demonstration generation from few demos (MimicGen family)

### One-Shot Real-World Demonstration Synthesis for Scalable Bimanual Manipulation
- **Huayi Zhou et al., 2026** | RSS 2026 | relevance 2 | arXiv:2512.09297
- Links: https://arxiv.org/abs/2512.09297 ; https://hnuzhy.github.io/projects/BiDemoSyn/
- Interface and sensing: BiDemoSyn: from one real bimanual demonstration, decomposes the task into invariant coordination blocks and object-dependent adjustments, adapted by vision-guided alignment and light trajectory optimization, without simulation.
- Precision, latency, tasks: Six dual-arm contact-rich tasks; thousands of demos generated within hours.
- Policy learning: Policies generalize to new object poses and shapes and outperform recent baselines; zero-shot cross-embodiment transfer with a 6-DoF end-effector action representation.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Synthesizes thousands of physically feasible bimanual demonstrations from a single real demonstration within hours, without simulation. Policies trained on them generalize across object poses and shapes on six contact-rich dual-arm tasks.

### IntervenGen: Interventional Data Generation for Robust and Data-Efficient Robot Imitation Learning
- **Ryan Hoque et al., 2024** | IROS 2024 | relevance 2 | arXiv:2405.01472
- Links: https://arxiv.org/abs/2405.01472 ; https://sites.google.com/view/intervengen2024
- Interface and sensing: Generates corrective interventions automatically from a small number of human interventions.
- Precision, latency, tasks: Four simulated environments and one physical environment with object pose estimation error.
- Policy learning: Up to 39x higher policy robustness with only 10 human interventions.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Synthesizes a large set of corrective interventions from as few as 10 human interventions. Policy robustness under object pose estimation error improves by up to 39x.

### SkillMimicGen: Automated Demonstration Generation for Efficient Skill Learning and Deployment
- **Caelan Garrett et al., 2024** | CoRL 2024 | relevance 2 | arXiv:2410.18907
- Links: https://arxiv.org/abs/2410.18907 ; https://skillgen.github.io
- Interface and sensing: Segments human demos into manipulation skills, adapts them to new contexts and connects them with motion-planned transit.
- Precision, latency, tasks: 24K demos across 18 task variants from 60 human demos; 3 real tasks and zero-shot sim-to-real on a long-horizon assembly task.
- Policy learning: Hybrid Skill Policy agents on average 24% more successful than with the prior generation framework.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Segments human demos into skills, adapts them to new scenes and connects them with motion-planned transit, generating 24K demos from 60. Only the contact-rich skill segments come from the human, both at generation and at test time, and the method transfers zero-shot from simulation to a real long-horizon assembly task.

### MimicGen: A Data Generation System for Scalable Robot Learning using Human Demonstrations
- **Ajay Mandlekar et al., 2023** | CoRL 2023 | relevance 2 | arXiv:2310.17596
- Links: https://arxiv.org/abs/2310.17596 ; https://mimicgen.github.io
- Interface and sensing: Takes about 200 teleoperated human demos and adapts object-centric segments to new scene configurations in simulation.
- Precision, latency, tasks: Over 50K generated demos across 18 tasks, including multi-part assembly and coffee preparation.
- Policy learning: Imitation learning on generated data reaches strong performance on long-horizon and high-precision tasks; compares favourably with collecting more human demos.
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: Generates over 50K demonstrations for 18 tasks from about 200 human demos by transforming object-centric segments to new scene configurations. Policies trained on the generated data perform long-horizon and high-precision tasks such as multi-part assembly.

## 7. Hand pose estimation and capture (background)

### YOCO: You Only Calibrate Once! Fast Mocap Calibration for Dexterous Teleoperation
- **Yu Zhang et al., 2026** | CoRL 2026 | relevance 2 | arXiv:2610.11657
- Links: https://arxiv.org/abs/2610.11657
- Interface and sensing: Corrects biased hand-pose streams from low-cost mocap gloves and markerless trackers: a HyperNet conditioned on a few paired raw / target poses predicts LoRA-style updates for a frozen MANO hand-estimation module.
- Precision, latency, tasks: Evaluated on augmented InterHand2.6M, real glove data and dexterous teleoperation tasks.
- Policy learning: not confirmed
- Assistance / comparison: Compared with uncalibrated input and standard calibration baselines.
- Limitations: not confirmed
- Summary: Treats per-user and per-session bias of gloves and markerless hand trackers as a few-shot calibration problem solved by a feed-forward HyperNet. It improves hand-state estimation and teleoperation performance over uncalibrated input and standard calibration.

### HO-Cap: A Capture System and Dataset for 3D Reconstruction and Pose Tracking of Hand-Object Interaction `[have]`
- **Jikai Wang et al., 2025** | NeurIPS 2025 Datasets and Benchmarks Track | relevance 1 | arXiv:2406.06843
- Links: https://arxiv.org/abs/2406.06843 ; https://irvlutd.github.io/HOCap/ ; https://github.com/IRVLUTD/HO-Cap
- Interface and sensing: Eight RealSense RGB-D cameras + a HoloLens, no motion capture; semi-automatic annotation of hand and object shape and pose.
- Precision, latency, tasks: Dataset, not teleoperation.
- Policy learning: not confirmed
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: A capture system (eight RGB-D cameras and a HoloLens, no motion capture) and dataset with semi-automatic hand and object shape and pose annotation. Usable as public data for evaluating hand and object pose estimation.

### WiLoR: End-to-end 3D Hand Localization and Reconstruction in-the-wild `[have]`
- **Rolandos Alexandros Potamias et al., 2025** | CVPR 2025 | relevance 1 | arXiv:2409.12259
- Links: https://arxiv.org/abs/2409.12259 ; https://rolpotamias.github.io/WiLoR
- Interface and sensing: Monocular RGB multi-hand detection + transformer-based 3D hand reconstruction.
- Precision, latency, tasks: Not a teleoperation paper. In robot-oriented evaluations: 67.7% hand detection vs 62.8% for MediaPipe on egocentric manipulation frames (hand-shadowing paper); 38.2 mm wrist error after fine-tuning on the WinDEX benchmark.
- Policy learning: not confirmed
- Assistance / comparison: not confirmed
- Limitations: Non-commercial licence (noted by the hand-shadowing paper).
- Summary: End-to-end monocular multi-hand detection and 3D hand reconstruction. Robot-oriented 2026 papers in this list measured it at 67.7% hand detection on egocentric manipulation frames (vs 62.8% for MediaPipe) and 38.2 mm metric wrist error after fine-tuning.

### Reconstructing Hands in 3D with Transformers `[have]`
- **Georgios Pavlakos et al., 2024** | CVPR 2024 | relevance 1 | arXiv:2312.05251
- Links: https://arxiv.org/abs/2312.05251
- Interface and sensing: HaMeR: monocular RGB hand mesh recovery (MANO) with a large ViT.
- Precision, latency, tasks: Not a teleoperation paper. For metric wrist error in robot use see the WinDEX entry (fine-tuned HaMeR 43.3 mm wrist error on its benchmark).
- Policy learning: not confirmed
- Assistance / comparison: not confirmed
- Limitations: not confirmed
- Summary: HaMeR, a transformer-based monocular hand mesh recovery model. In this list it is the hand estimator of Hand2Robot and is measured at 43.3 mm metric wrist error (fine-tuned) on the WinDEX benchmark.

## Also seen, not detailed

Title, arXiv ID and (where given) venue were confirmed from the arXiv record or Semantic Scholar; these were judged secondary and have no full entry.

- Interfaces: DexUMI (CoRL 2025, 2505.21864); AirExo-2 (CoRL 2025, 2503.03081); TacUMI (ICRA 2026, 2601.14550); RUMI (2611.15802; AR feasibility feedback cut joint-limit episodes from 16/50 to 3/50); FOMI (2610.19839; handheld with mechanical force feedback); YUBI (CoRL 2026, 2606.10244); DITTO-X (2610.00781); EXOperation (2612.02910; operator wears the robot hand, 94.7% vs 10.0% for teleoperation on the same benchmark); COBALT (ICRA 2026, 2605.19138; smartphone cloud teleoperation); HATO (ICRA 2025, 2404.16823); LeVR (2509.14349); TeleMoMa (2403.07869); a bare-hand AR digital-twin interface (2610.05081); a MediaPipe + RGB-D service-robot system that reports wrist yaw as hard to capture (2611.01759); MonoDuo (ICRA 2026, 2605.29298).
- Arm mapping: HL-IK (2509.20263); geometry-preserving upper-body retargeting from monocular video (2609.37776); human arm gestures to a redundant manipulator through a learned latent space (2502.02036).
- Data quality and curation: episode-level quality feedback for operators (IEEE CASE 2026, 2605.26349); CUPID (CoRL 2025, 2506.19121); DemInf (RSS 2025, 2502.08623); Quality over Quantity (ICRA 2026, 2603.09056); Data Scaling Laws (ICLR 2025, 2410.18647); gripper design vs bare hands for demonstration quality (ICRA 2026, 2603.17189); kinesthetic vs joystick vs hand-gesture teaching (2605.28033); RoboCade (ICRA 2026, 2512.21235); GUILD (2611.05368).
- Assistance and corrections: XRoboToolKit-T (2609.16437); failure-aware haptic guidance for bimanual teleoperation (2602.01092); RL-trained in-hand copilot for teleoperation (IROS 2026, 2603.08122); TAMEn (2604.07335); Hand-in-the-Loop (2605.15157); Human-Robot Copilot (2604.03613); Res-HIL (2609.30023); operator-intent decoding for take-over (2611.16419); diffusion for shared autonomy (2302.12244).
- Demonstration generation: DexMimicGen (ICRA 2025, 2410.24185); DemoGen (RSS 2025, 2502.16932); MoMaGen (ICLR 2026, 2510.18316).

## Gaps

Each item states what, as far as the papers verified here show, has not been done, and which papers come closest. "Not found" means not found in the searches run for this note (arXiv metadata search through early Dec 2026, web search, project pages), not proof of absence.

1. **Screwing or threaded assembly from camera-only bare-hand teleoperation, followed by policy learning.** Not found. Closest: DexTwist (Vision Pro hand tracking, Allegro hand, cap screwing, reports twist-angle RMSE only, no task success, no policy); the IROS 2026 mixed-reality semi-autonomous system (Vision Pro hand tracking, two 6-DoF gripper arms, 1 mm bimanual peg-in-hole, ACT 3% -> 77% with semi-autonomy, no screwing); Single RGB-D Camera Teleoperation (3 mm peg-in-hole in about 10 min, no policy); DexPilot (0.1 mm peg-in-hole, "mostly unsatisfactory"). Screwing data in the verified set comes from other interfaces: FurnitureBench (VR controller + keyboard wrist rotation), FACTR 2 (leader arms on Piper), Hybrid Imitation Learning (VR controller + unscrewing routine), Residual Copilot (GELLO, nut threading in three 60 degree turns).

2. **A same-task comparison, through to trained policies, between monocular or single-RGB-D hand tracking and leader-follower arms on a contact-rich task.** Not found. TeleOpBench compares monocular vision with MoCap, VR and exoskeleton but only on teleoperation success and time, without insertion and without policies. Bidex compares Vision Pro tracking with gloves + teacher arms including policies, but on handover / stacking / pouring. The HRI 2027 study (GELLO vs VR controller) and How to Train Your Robots (kinesthetic vs VR vs SpaceMouse) reach policy success but have no hand-tracking arm and only easy tasks. Hand2Robot compares bare-hand RGB-D capture with SpaceMouse and Quest 3 on a cube task with a fixed interface order.

3. **Assistance that brings cm-level, camera-only hand input to mm-level contact tasks.** The verified assistance methods for sub-mm tasks all start from precise input devices: Residual Copilot (GELLO), SharedAssembly (bilateral Franka), Stiffness Copilot (OptiTrack hand pose). The one verified assistance layer on camera-only input (From Perception to Assistance, 59 mm RMSE, single RGB-D) works at grasp-level precision (valve turn, pick-and-place). Whether a learned residual copilot trained against a surrogate of a noisy vision operator still helps on threading or insertion is untested; Residual Copilot's surrogate pilot was fit to GELLO operators.

4. **Human arm (7 DoF) to 6-DoF robot arm mapping evaluated by operator performance or data quality.** The arm-shape methods with user or policy evidence (SEW-Mimic: 125 vs 68 successes and about 3x policy success over hand-only IK; Human-Like Redundancy Resolution; WARM-T) are all for 7-DoF arms and explicitly do not cover 6-DoF. The two verified methods on non-7-DoF or differently structured arms (the IROS 2025 monocular arm-configuration paper; ObjRetarget on 6-DoF RealMan arms) report kinematic similarity or pick-and-place success, not whether elbow-posture matching versus hand-pose-only control changes teleoperation success, effort or downstream policies on 6-DoF arms.

5. **Bimanual teleoperation of two gripper arms from one external RGB-D camera on real hardware, with policy learning.** Not found. Single RGB-D Camera Teleoperation did its two-arm task only in simulation; AnyTeleop uses one operator per robot; From Perception to Assistance and Vision-Based Hand Shadowing are single-arm (the latter offline); the bimanual vision systems use headsets (Vision Pro: Bunny-VisionPro, Open-TeleVision, the IROS 2026 semi-autonomous system) or body-pose models with dexterous hands (TeleOpBench's monocular baseline, about 49% mean success).

6. **Phase-split collection that uses bare-hand vision input for free-space phases and a precise mechanism for contact phases.** The split itself is established: HITL-TAMP (planner for free space, human for contact), Bridging Handheld and Teleoperated Supervision (handheld for free space, teleoperation for contact; naive mixing fails, state-gated experts work), the IROS 2026 semi-autonomous system (autonomous grasp, human fine adjustment), SkillMimicGen (planned transit, demonstrated skills). No verified paper puts camera-only hand teleoperation or bare-hand video in the free-space role and leader-follower (or RL / primitives) in the contact role. Object-Mesh-Free composes bare-hand RGB-D video with a few teleoperation logs, but for dexterous-hand tasks without a contact-phase analysis.

7. **Closed-loop precision of vision hand-tracking teleoperation as a function of target tolerance.** ALOHA shows operators completing mm tasks on arms with 5-8 mm accuracy by closing the loop visually at 50 Hz; Hidden Variables gives completion time versus latency for a 2 cm target; ACE reports about 3 mm end-to-end with encoder-measured wrists. For camera-only hand input the verified numbers are open-loop errors (59 mm RMSE; 36.4 mm IK error; 3-4 cm monocular wrist error in the WinDEX benchmark; 8 cm elbow depth error) plus two task-level data points (3 mm peg-in-hole needing a 0.02 motion scale and about 10 minutes; 0.2 success on a pinch grasp for new users in the OPEN TEACH study). No paper reports achievable tolerance versus time for this interface class, with or without motion scaling.

8. **How artefacts specific to vision hand tracking (jitter, filter lag, dropouts under occlusion) enter demonstrations and policies on precise tasks.** General mechanisms are documented: policies copy detours and pauses (Hidden Variables), inconsistent paths / contact orientation / timing destroy policy success even when all demos succeed (Training Humans to Teach Robots), slower operators cost about 1.5x data (Relative Value), and deliberate demonstrations can teach insertion better than fluent ones (Perfect Demo Makes Poor Teacher). For vision tracking specifically there is only Bidex's qualitative remark about abrupt wrist movements in policies trained on Vision Pro data. No quantitative study on insertion or screwing was found.

9. **Multi-turn screwing under human wrist-range limits with a hand-tracking interface.** Existing answers are interface-specific workarounds: keyboard wrist rotation (FurnitureBench), an operator-triggered open-loop unscrewing routine that the policy learns to call (Hybrid Imitation Learning, 67% vs 38%), repeated 60 degree turns (Residual Copilot), twist-angle accumulation across re-grasps for a dexterous hand (DexTwist). None is evaluated for parallel grippers driven by camera-tracked bare hands.
