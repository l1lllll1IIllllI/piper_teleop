# 07 — Notes on the seven user-supplied papers (A–G)

Source: the seven PDFs in `/home/user/woo/piper_teleop_ws/`. Every page of every PDF was read (page images via the Read tool; `pdftotext` on the same PDFs was used only to double-check wording and numbers; a few figures were re-rendered at higher resolution to read plot values). No web or prior knowledge was used. No page range was unreadable.

Conventions
- "p.N" = page N of the PDF file (1-based). For B, E and G the journal/proceedings page number is also given where useful.
- **[figure]** = value read off a plot or picture, therefore approximate.
- **[inference]** = my deduction, not stated by the paper.
- **[not given]** = I looked for it and the paper does not state it.
- Material that the papers defer to a website / supplementary / appendix that is not inside the PDF is flagged as such. This matters: paper A defers all numeric gains and thresholds to its website, and paper B gives no numeric thresholds at all.

Purpose of the notes: reuse/compare for our four planned mechanisms on dual AgileX PiPER (no F/T sensor): (1) accumulated-rotation-triggered grasp–rotate–release–rotate-back–regrasp strokes, (2) contact detection/softening from command-vs-measured joint angle or motor current, (3) automatic motion scaling near contact, (4) automatic "fully tightened" stop.

---

## A. Hu, Zheng, Heidersberger, Lee — "Learning Forward & Reverse Skills from a Single Unfinished Demonstration for Constrained Manipulation Tasks" (TU Wien; arXiv:2607.13882v1, 15 Jul 2026; 8 pages)

### A.1 What it is
One-shot LfD (not teleoperation). One kinesthetic demonstration, possibly truncated, is split into a non-contact phase (DMP) and a contact phase represented as an ordered sequence of constant screw primitives; execution is wrench-driven (6D admittance pose correction + 1D admittance on progress speed), which lets a primitive run past the demonstrated length and stop by itself. The same primitives, sign-flipped and in reverse order, give the reverse skill (p.1–3, Fig. 2).

Hardware: Franka Emika Panda with wrist-mounted SCHUNK FT-AXIA80 force/torque sensor; demonstrations by kinesthetic teaching; AprilTags only for initial object pose, "no visual feedback is used during task execution"; "only the end-effector pose and wrench measurements are used" (p.5).

### A.2 Screw primitive: definition (p.2)
- Twist ξ = (ω, v) ∈ R^6; matrix form ξ^ = [[ω]×, v; 0ᵀ, 0] (Eq. 1).
- General case ω ≠ 0: unit axis direction ŝ, a point q on the axis, pitch h (translation along the axis per unit rotation), rotational speed θ̇:
  ξ = [ω; v] = [θ̇ ŝ; −θ̇ ŝ × q + h θ̇ ŝ] (Eq. 2).
- Pure translation: ω = 0 (pitch h → ∞), ξ = (0, v).
- Finite displacement: T(θ) = exp(ξ^ θ) ∈ SE(3) (Eq. 3): rotation θ about the axis plus translation hθ along it.
- Stored primitive: π_n = {ŝ_n, q_n, h_n, θ_n^end}. "The terminal progress value θ_n^end is only used as a reference to initialize execution speed and is not used as a termination condition." (p.4)

### A.3 Segmentation of the contact phase ("twist-direction-based", p.3–4)
Only geometric directions are used (no time, speed or dwell cues).
0. Pre-smoothing: "the demonstrated pose trajectory is smoothed in SE(3) by filtering incremental twists" (filter type/cutoff [not given]).
1. Direction-only twist features: ΔT_i = T_i⁻¹ T_{i+1}; ξ^_i Δθ_i = log(ΔT_i); take rotation-axis direction d_i^ω and translation direction d_i^v in the local frame; f_i = (d_i^ω, d_i^v) ∈ R^6. "Negligible rotations and translations are treated as directionless and set to zero."
2. Block-wise dominant direction: fixed-length blocks of length B; in each block the dominant rotation axis μ^ω and translation direction μ^v are the PCA principal directions of the unit direction samples; PCA sign ambiguity resolved with reference directions computed from the block endpoints.
3. Block scanning: keep current-segment directions (g^ω, g^v). Block j is a candidate boundary if ⟨μ_j^ω, g^ω⟩ < τ_ω ∨ ⟨μ_j^v, g^v⟩ < τ_v (cosine similarity). To suppress short fluctuations, also require that block j+1 is not consistent with the current segment: ¬(⟨μ_{j+1}^ω, g^ω⟩ > τ_ω ∧ ⟨μ_{j+1}^v, g^v⟩ > τ_v). Both true → block j is a transition block; otherwise it is absorbed.
4. In-block refinement to sample level: k* = argmin_{k∈{0..B−1}} Σ_{i<k} ℓ(f_i; g^ω, g^v) + Σ_{i≥k} ℓ(f_i; μ_{j+1}^ω, μ_{j+1}^v) (Eq. 4), with ℓ(f_i; a^ω, a^v) = w_ω(1 − ⟨d_i^ω, a^ω⟩) + w_v(1 − ⟨d_i^v, a^v⟩) (Eq. 5).
5. Global geometric refinement: recompute dominant directions of each adjacent segment pair; merge if both rotational and translational cosine similarities exceed the same τ_ω, τ_v.
6. Short-motion (dwell) cleanup: segments whose accumulated translation and rotation are below magnitude thresholds are merged into neighbours.
Output: segment indices {(s_n, e_n)}.
- Numeric values of B, τ_ω, τ_v, w_ω, w_v, dwell thresholds: **[not given in the PDF]** — "Segmentation parameters are fixed across all tasks ... Full values are listed on the website" (p.5; website https://tuwien-asl.github.io/LfD-Screw/, p.1). Not consulted.

### A.4 Fitting one screw primitive to one segment (p.4)
- Relative poses T_i^rel = T_0⁻¹ T_i (T_0 = first pose of the segment). Want T_i^rel ≈ exp(ξ^ θ_i) (Eq. 6).
- Residual in se(3): r_i = log( exp(ξ^ θ_i)⁻¹ T_i^rel ) ∈ R^6 (Eq. 7), split into r_i^ω, r_i^v.
- Robust weighted least squares: min over ŝ, q, h, {θ_i} of Σ_i ρ(‖[w_R r_i^ω; w_T r_i^v]‖₂), ρ = Huber (Eq. 8). Values of w_R, w_T [not given].
- Before optimisation the segment is resampled to approximately uniform progress in SE(3).
- One-shot trick: instead of a free θ_i per sample, "we initialize a monotone progress sequence θ_i* with a global scale s such that θ_i = s θ_i*", giving the low-dimensional problem over (ŝ, q, h, s).
- Pure translation: if accumulated rotation in a segment is negligible, direction d̂ from PCA, ω = 0, v = d̂, θ_i = displacement along d̂.

### A.5 Regrasps in the demonstration and stitching (p.5–6, Eq. 14, Fig. 3)
- Why: "Due to the wrist joint limits of the Panda robot, continuous rotation beyond a full revolution is not feasible without regrasping. During demonstration, human operator periodically releases, reorients and regrasps multiple times."
- Stitching rule ("grasped rotation segments are stitched by chaining relative motions across regrasp intervals"):
  ΔT_k = T_0⁻¹ T_k, T'_k = T'_last ΔT_k,
  with T_0 = first pose of the current grasp segment, T'_last = last pose of the previous stitched segment, T_k / T'_k = raw / stitched pose. Result: one continuous screw-driving motion used directly for primitive fitting.
- "For screw task, the segmentation is applied to each grasped rotation segment before stitching." (p.7)
- How grasped vs. released intervals are detected in the demonstration: **[not given]** ([inference]: from the gripper open/close state, since the demo is kinesthetic on the robot).

### A.6 Execution-time regrasp loop (p.6) — the directly relevant rule
Exact text: "We track the accumulated rotation about the learned screw axis. When the accumulated rotation exceeds approximately 90°, the robot (1) opens the gripper, (2) rotates the tool back by 90° about the screw axis, (3) regrasps before continuing execution. This periodical execution enables arbitrary long screw rotations without violating the Panda robot's wrist joint limits."
- Trigger: accumulated rotation about the learned screw axis ≳ "approximately 90°".
- Rotate-back amount: 90° about the same screw axis (i.e., the full stroke).
- Gripper opening width, dwell times, retreat/approach along the axis during rotate-back, speed of rotate-back, how the pitch advance h·θ is handled during rotate-back: **[not given]**.
- The trigger is internal progress of an autonomous primitive, not an operator input.

### A.7 Controller, wrench use, termination (p.4–5)
- Nominal pose each control cycle: T_des(θ) = T_0 exp(ξ^_n θ) (Eq. 9), T_0 = robot EE pose at the start of the primitive.
- 6D admittance correction in the EE frame: M Δẍ_ee + B Δẋ_ee + K Δx_ee = w_ee, with w_ee = [F_ee, τ_ee] measured (Eq. 10).
- Wrench decomposition about the screw axis (axis ŝ_n and point q_n transformed into the current EE frame as ŝ_ee, q_ee):
  F∥ = F_eeᵀ ŝ_ee, τ∥ = (τ_ee − q_ee × F_ee)ᵀ ŝ_ee (Eq. 11); F⊥, τ⊥ = magnitudes of the remainders.
- Scalar load: L = k_F^∥ F∥ + k_T^∥ τ∥ + k_F^⊥ F⊥ + k_T^⊥ τ⊥ (Eq. 12), with k_F^⊥, k_T^⊥ ≪ k_F^∥, k_T^∥ ("speed regulation is primarily governed by resistance along the intended screw direction, while lateral interaction is mainly handled by 6D pose admittance").
- Progress (1D admittance): M_θ v̇_θ + B_θ v_θ = −L, θ̇ = θ̇_0 + v_θ (Eq. 13); θ̇_0 = nominal speed assigned from θ_n^end. "As contact resistance increases, θ̇ is smoothly reduced."
- **Termination (stall rule), exact text:** "A screw primitive is considered complete when the effective progress velocity remains below a threshold for a sustained duration, after which the next primitive is executed until all the screw primitives are finished."
  - Variable: effective progress velocity θ̇ (rad/s for a rotation primitive, m/s for translation).
  - Threshold value and duration: **[not given]**.
- Numeric M, B, K, M_θ, B_θ, k weights, control rate: **[not given in the PDF]**. "only safety threshold and scalar load weight in Eq. 12 are task-dependent due to contact properties. Full values are listed on the website." (p.5)
- Contact onset handling (p.3): DMP runs until contact is detected via wrench feedback; then short-window demo motion directions before/after the detected contact point are compared; if they stay consistent (high cosine similarity) while significant contact force is measured, the motion is considered blocked by misalignment → "basic sampled spiral search" after re-aligning the EE approach axis with the insertion direction (rotation about that axis preserved). Details on the website.
- Wrench safety limits enforced in all tasks (p.5).
- [figure] Fig. 4 (p.6), lock opening from an unfinished demo: whole run ≈ 68 s; free space ≈ 0–11.5 s, spiral search ≈ 11.5–31 s (Fz spikes ≈ 5–11 N, torques up to ≈ ±0.7 N·m), insertion ≈ 31–47.5 s (Fz ramps to ≈ 17–18 N then drops), rotation ≈ 47.5–65 s (torques ≈ 0.1–0.3 N·m).

What F/T sensing is used for, i.e. what is lost without it [inference from the above]: (i) contact-onset detection, (ii) spiral-search trigger, (iii) 6D admittance pose correction, (iv) the scalar load L and therefore the speed regulation and the stall-based termination, (v) reverse-direction contact-release test, (vi) safety limits. Every interaction-aware element of the method depends on the wrist wrench; without a sensor only the geometric part (segmentation, screw fit, stitching, 90° stroke loop) is directly reusable, and L would have to be replaced by an estimated axial torque (e.g., paper D's τ̂_ext on the wrist-roll joint, or its tracking error).

### A.8 Reverse skill (p.5)
- Edit each primitive: (ω, v) ↦ (−ω, −v); execute {π̃_N, …, π̃_1} under the same admittance control.
- Starts in contact. For each reversed primitive, contact release is tested "every short period" by an active probe: "a small circular dither motion orthogonal to the screw axis is executed, and the load is monitored during this interval. The median absolute load is compared to a predefined threshold". On release → next primitive or leave the contact phase. Dither radius/period/threshold [not given].
- Remaining free-space motion: DMP relearned from the time-reversed forward demonstration.

### A.9 Tasks and results (p.5–7)
Protocol: 4 methods × 4 tasks × 5 randomized trials × forward/reverse × complete/unfinished demo = 80 trials per method. Unfinished demos = truncating the contact phase of the full demo (Fig. 5). "each task-critical contact phase must be at least partially observed; the method extrapolates observed primitives but does not infer absent phases" (p.3).

Tasks (p.5–6):
- Peg-in-hole: rectangular peg, ≈ 1 mm clearance; success forward = insertion depth > 2.3 cm (max 2.5 cm); reverse = complete extraction within wrench limits.
- Battery insertion: slide along spring channel → tilt to bottom → seat; forward success ≥ 75% of battery left surface inside the bed.
- Lock opening: pre-grasped key, < 0.5 mm clearance, rotate until fully open.
- Screw driving: screw pre-inserted and partially threaded, ≈ 1 mm clearance, demo recorded "with two threads remaining before full tightening"; evaluation trials start "with 1–3 threads remaining"; execution begins directly in contact. Success forward = "reach the screw tightening point, and stop by method's own mechanism"; reverse = back out until the last thread where the screw can no longer stand upright unsupported.

Table I — complete demonstrations (p.6), successes/5 (Peg, Battery, Lock, Screw | total):
| Method | Forward | Reverse |
|---|---|---|
| Ours | 5,5,5,5 → 20/20 | 5,5,5,5 → 20/20 |
| DMP | 5,3,5,2 → 15/20 | 5,5,4,0 → 14/20 |
| DMP+Adm | 5,5,0,2 → 12/20 | 5,5,5,0 → 15/20 |
| DMP+Twist+Adm | 5,5,5,0 → 15/20 | 5,5,0,0 → 10/20 |

Table II — unfinished demonstrations (p.7):
| Method | Forward | Reverse |
|---|---|---|
| Ours | 5,5,5,3 → 18/20 | 5,5,5,3 → 18/20 |
| DMP | 0,0,0,2 → 2/20 | 5,5,5,0 → 15/20 |
| DMP+Adm | 0,0,0,2 → 2/20 | 5,5,5,0 → 15/20 |
| DMP+Twist+Adm | 5,5,4,0 → 14/20 | 5,5,0,0 → 10/20 |

Screw driving specifically: ours 5/5 (complete) and 3/5 (unfinished) in both directions; all baselines 0–2/5 forward and 0/5 reverse.

Table III — segmentation on 20 trajectories (5 demos × 4 tasks), F1@0.2 s / F1@0.5 s / F1@0.8 s / VI / segment-count error (p.7): Ours 0.67±0.44 / 0.92±0.24 / 0.98±0.07 / 0.29±0.32 / 0.05±0.22; HGS 0.6±0.48 / 0.75±0.41 / 0.91±0.25 / 0.39±0.43 / 0.00±0.00; KTS 0.65±0.46 / 0.90±0.26 / 0.94±0.23 / 0.32±0.36 / 0.05±0.22; AWE 0.56±0.38 / 0.67±0.31 / 0.79±0.23 / 0.72±0.56 / 2.50±3.68.

Generalisation: the same primitives completed all four tasks on a novel object of different dimension with only a new target position (p.7, Fig. 6; no counts).

Execution times: **[not given]** per task; the only timing is the Fig. 4 time axis (≈ 68 s lock opening). The number of 90° strokes per screw trial is also not given.

### A.10 Failure causes and limitations stated by the authors
- "Failures occur only in screw driving and are mainly caused by initial pose errors and pitch deviations from trajectory stitching, which accumulate over multiple rotations and lead to axis misalignment." (p.7)
- "Execution speed was not optimized and could be improved with faster alignment and primitive-speed selection. Remaining limitations include possible axis/pitch misalignment from sustained Cartesian admittance offsets during screw-driving motions with regrasping, and generalization mainly to objects with similar contact topology; future work will explore screw-aware admittance and online primitive adaptation." (p.8)
- DMP+Adm fails on lock/screw because "admittance-induced deviations can prevent the required geometric configurations to initialize next primitive" (p.6) — a warning for our softening mechanism: compliance offsets shift the start pose of the next stroke.

---

## B. Lee, Li, Lee — "DexTwist: Dexterous Hand Retargeting for Twist Motion via Mixed Reality-based Teleoperation" (TU Wien / DLR; IEEE ARSO 2026, pp. 149–154; 6 pages)

### B.1 System (p.3–4 = pp.151–152)
- Operator: Apple Vision Pro; its built-in hand estimator gives hand joint configuration q_h ∈ R^27 and 3D joint positions in the headset frame {H}. Robot: Franka Emika FR3 + Allegro Hand. The headset shows the workspace camera stream only (no virtual overlays).
- Palm frame {P} (Eqs. 1–3): origin = wrist keypoint p_w; x_P = (p_k,ind − p_w)/|…| (wrist → index knuckle); v = p_k,pnk − p_w (wrist → pinky knuckle); z_P = (x_P × v)/|…| (palm normal); y_P = z_P × x_P.
- Arm command: T_cmd = T_H^B · T_scale · T_P^H (Eq. 4), T_H^B a static headset-to-robot-base alignment, T_scale "the workspace scaling between human and robot reach" (value [not given]). The text says "relative Cartesian motions guide the robot to an initial configuration" (p.152). Arm runs a Cartesian impedance controller (gains [not given]); hand is joint-position commanded.

### B.2 Twist-intent detection (p.3 = p.151)
- "DexTwist activates twist retargeting when the operator forms a sustained tripod pinch (thumb–index–middle), detected using a hysteresis gate to prevent spurious switching under tracking noise."
- The pinch metric, on/off thresholds, and the "sustained" duration: **[not given]**. Only the mechanism (hysteresis gate + sustained) is stated.
- So the mode switch is a gesture gate (tripod pinch), not an accumulated-rotation trigger.

### B.3 Twist axis (p.3 = p.151, Eq. 5)
- Fingertips p_th, p_ind, p_mid in the human palm frame {P_h}. Axis = normal of the fingertip triangle:
  a_h(t) = unit( (p_ind − p_th) × (p_mid − p_th) ).
- "the axis direction is disambiguated using the palm normal and temporally aligned to avoid sign flips."
- A "stabilized axis a_task" is used for projection (Eq. 6); how it is stabilised (latched at activation? low-pass?) is [not given]. On the robot the reference axis a_r,ref is explicitly "latched at tripod activation" (Eq. 7, and p.153 for the evaluation axis).

### B.4 Accumulated rotation across the operator's regrasps (p.3 = p.151, Eq. 6) — the directly relevant rule
- "Since twisting is frequently executed with ratcheting, DexTwist tracks turning as an accumulated scalar that persists across re-grasps. Specifically, we maintain an accumulated task angle θ_task that is updated only while tripod contact is active."
- Increment: Δθ(t) = a_taskᵀ log( (R_{T_h}^{P_h}(t−1))ᵀ R_{T_h}^{P_h}(t) ), then θ_task ← θ_task + clip(Δθ(t)).
  - R_{T_h}^{P_h} = orientation of a "tripod-defined tool frame" built from the three fingertips, expressed in palm coordinates.
  - Per-frame relative rotation → log map → projection on the fixed axis → clip → integrate. Clip bound [not given].
- Rule in words: hand rotation counts only while the tripod-pinch gate is active; while the pinch is open (operator re-positions fingers) nothing is added and θ_task keeps its value (never reset within an "episode-level turning state", p.2).
- Important detail: because the tool frame is expressed in the palm frame, what is integrated is rotation of the fingertip tripod relative to the palm (in-hand finger twist). Wrist/forearm rotation that carries palm and fingers together is not counted by Eq. 6 [inference from the frame definitions]. For our parallel-gripper case the operator's twist will mostly be wrist/forearm roll, so we need the analogous quantity in a camera/world-fixed frame.
- Ambiguity [inference]: the robot progress θ_r(q) is measured relative to a reference {T_r,ref} "latched at tripod activation", while θ_task persists across re-grasps; the paper does not explain how the two are reconciled after a regrasp (re-latching would require an offset on θ_task).

### B.5 Mapping gain, robot side, filtering, drift avoidance (p.3–4)
- Robot turning progress: θ_r(q) = a_r,refᵀ log( (R_{T_r,ref}^{P_r})ᵀ R_{T_r}^{P_r}(q) ) (Eq. 7).
- Gain human → robot twist: 1:1 — the objective drives θ_r(q) to θ_task; no scale factor appears.
- Residual refinement objective (Eq. 8), solved every control cycle starting from the vector-retargeted hand configuration:
  J(q) = w_rot (θ_r(q) − θ_task)² + w_conn ‖e_r(q) − e_r,ref‖² + w_axis (1 − (a_r(q)ᵀ a_r,ref)²) + w_pos ‖c_r(q) − c_r,ref‖²,
  e_r = three pairwise fingertip distances (closure proxy), a_r = instantaneous robot tripod normal, c_r = tripod centroid. "The closure, axis, and centroid terms suppress grip opening, axis drift, and translational drift during turning."
- Solver: "five iterations of finite-difference gradient descent per control cycle, using central differences for gradient estimation and clipped updates"; applied only to tripod-related joints with bounded joint updates. Weights, step size, clip bounds, control rate: [not given].
- Filtering: no explicit low-pass filter is described. Noise/drift handling consists of: hysteresis gate; counting only while gated; projection on a fixed/latched axis; clip on Δθ; axis sign alignment; the three regularisers.
- Robot-side regrasp: no explicit robot regrasp/ratchet logic is described. The module "switches between nominal free-space hand motion and functional tripod-pinch twisting" (p.2), so [inference] when the operator opens the pinch the robot fingers follow by ordinary vector retargeting and re-close with the operator. There is no robot-initiated "rotate back".

### B.6 Evaluation (p.4–6 = pp.152–154)
- Baseline: Vector Retargeting (palm-to-fingertip and fingertip-to-fingertip vector matching).
- Metrics: turning-angle tracking error e(t) = θ_m(t) − θ_gt(t), evaluated only while the tripod pinch is active (Eq. 9); RMSE (Eq. 10), MAE (Eq. 11), Pearson correlation (Eq. 12); axis deviation δ_axis(t) = arccos(|a(t)ᵀ a_ref|) (Eq. 13, simulation only).
- Table I, simulation (ground truth = human intent): Vector Retargeting RMSE 27.7°, MAE 23.3°, AxisDev 13.6°; DexTwist 18.8°, 15.6°, 6.1°.
- Table II, real world (5 trials per method, one operator, ArUco marker on the object):
  - Reference = ArUco: Vector Retargeting RMSE 23.2°, MAE 15.6°, Corr 0.83; DexTwist 14.3°, 11.9°, 0.96.
  - Reference = Human intent: Vector Retargeting 40.3°, 32.8°, 0.60; DexTwist 33.7°, 25.9°, 0.67.
- [figure] Fig. 4 (p.5): over ≈ 2–18 s the object (ArUco) rotates to ≈ 100–110° in a staircase (plateaus = operator regrasps, roughly 20–30° per step); the "Human Intent" estimate is much noisier (bands of several tens of degrees, late spike to ≈ 150°).
- Demonstrated tasks (qualitative, Fig. 5): cap screwing and key unlocking, stages approach–contact–twist–release. No success rates, completion times, or number of turns are reported.
- User study: none. "all trials are conducted by one operator after familiarization within 10 hours usage" (p.5).
- Error sources named: "Late-phase errors can increase due to partial fingertip occlusion, re-grasping, and accumulated orientation mismatch, which bias the visual estimate of human intent" (p.5).

### B.7 Limitations stated (p.6)
- Only tripod-pinch twisting; two/four-finger pinches, cylindrical, power or tool grasps would need other grasp-dependent representations.
- "The system also relies on visual hand tracking, so severe self-occlusion can bias the inferred twist intent. Incorporating tactile or contact-state sensing could improve robustness to slip and unreliable visual updates."

---

## C. Vuong, Qin, Guo, Wang, Su, Christensen — "Single RGB-D Camera Teleoperation for General Robotic Manipulation" (UCSD; arXiv:2106.14396v3, 9 Oct 2021; 12 pages, pp.9–12 are references)

### C.1 Pipeline (p.3–4, Figs. 2–3)
- Hardware [figure, Fig. 6 on p.7]: robot xArm6; robot-space wrist camera RealSense D415 and side camera Kinect2; operator-space hand-capture camera RealSense D435, a laptop, a display with the two robot views. Operator has no tactile feedback (Fig. 1 caption).
- Operator space: hand-capture camera → edge computer (hand pose) → network → PC in robot space → manufacturer's built-in controller (handles self-collision and table collision; "no further motion planning is required").
- Hand pose estimator (p.4): input RGB-D; output 21 2D keypoints per hand and the wrist pose in camera space. MediaPipe → 2D keypoints → axis-aligned crop → FrankMocap hand regressor → wrist orientation in camera frame. Wrist 3D position = deprojection of the wrist pixel from the depth map. ROS node, "publish rate of 10Hz".
- Depth is used only for the wrist 3D position.
- Filtering/smoothing: **none described**.
- Gripper: "We use the distance between right thumb and index tips to determine when the gripper should close" (p.3); output is an open/close state (Fig. 3). Threshold [not given].

### C.2 Hand → gripper pose mapping (p.4–6)
- Operator frame is defined at run time to remove viewpoint mismatch. The desired EE pose is expressed in a robot wrist-camera frame {wcf} that is defined before teleoperation and then kept fixed in the world.
- Calibration gesture: for each axis of {wcf} the GUI asks the operator to move the right wrist in the direction that should move the EE along that axis → three sets of wrist positions → RANSAC line fit each, normalise → [n_x, n_y, n_z] projected to the closest R ∈ SO(3); p = least-squares closest point to the three lines → Cartesian operator frame {cf}, ᶜT^cf = (p, R).
- Position (absolute w.r.t. the operator-frame origin, scaled; not incremental): ᶜᶠp^wr = ᶜᶠTᶜ · ᶜp^wr; ʷᶜᶠp^e = α · ᶜᶠp^wr; ʷp^e_desired = ʷT^wcf · ʷᶜᶠp^e.
- Orientation: the wrist orientation ᶜR^wr is expressed in {cf} and {wcf} is used as a "bridge" to get ʷR^e_desired; "We elaborate on the rotational transformation procedure in the supplementary" — the supplementary is not in this PDF, so the orientation convention is **[not given]**.
- Oblique operator frame {of} (p.5–6): because the three fitted lines are not orthogonal, projecting to SO(3) makes repeated operator motions move the robot in slightly different directions. They instead keep the three fitted directions as non-orthogonal axes ᶜᶠof_x, ᶜᶠof_y, ᶜᶠof_z and take measure numbers by projecting parallel to the hyperplane of the other two axes: with n_yz = of_y × of_z etc., ᵒᶠp_x = ⟨ᶜᶠp^wr, n_yz⟩ / ⟨of_x, n_yz⟩ (similarly y with n_xz, z with n_xy); ʷᶜᶠp^e = α · [ᵒᶠp_x, ᵒᶠp_y, ᵒᶠp_z]; ʷp^e_desired = ʷT^wcf · ʷᶜᶠp^e (steps 1–6, p.6).
- Dual arm: same procedure applied to the left wrist (only shown in the DRAKE simulator).

### C.3 Dynamic motion scaling (Section 4.3, p.6) — exactly how the operator switches
- α = translational scaling factor. "if α = 0.02, then the end effector will only move 2mm if the operator right wrist moves by 10cm."
- Used only when a single robot arm is controlled; the **left hand** is the switch:
  - "if the y coordinate of the left hand wrist wrt the camera frame is below a certain threshold, we set α to 0.02. Otherwise, we set α to 0.3."
  - "if the distance in image space between the left hand thump and pinky tips is below a threshold, we set α to 0. If α = 0, there is no robot motion."
  - "Whenever α changes, we reinitialize the origin of the operator frame to be the current right wrist 3d position wrt camera frame." (acts as a clutch / re-centering when the hand nears the edge of the camera view.)
- The two operating values are α = 0.3 (coarse) and α = 0.02 (fine), plus α = 0 (freeze). Thresholds [not given]. Scaling applies to translation only.
- The switch is entirely manual (operator's left hand); nothing is automatic or contact-driven.
- [figure] Fig. 7a (p.8): peg-in-hole trial ≈ 7 min; α alternates between 0.3 and ≈ 0.02 with about six fine-scale intervals (≈ 0.1–0.7 min each); Fig. 7b: pick-and-place uses a constant 0.3 for ≈ 2 min.

### C.4 Control rate and latency
- Hand pose published at 10 Hz (p.4).
- No end-to-end latency measurement. Only statement (Table 1 caption, p.8): the manufacturer's end-effector controller "has high latency and usually requires 2–3 seconds to reach a desired end effector pose, leading to high task time-to-completion."

### C.5 Experiments (p.6–9)
- Protocol: 3 evaluation trials per task after practice, except Pick and Place (5 trials) and Moving Large Container (1 trial, simulation). Cord Untangling and Object Storage in Drawer were unseen by the operator before evaluation. Number of operators [not given] ("a trained human operator").
- Result: "For all the tasks, our teleoperation system successfully completes the evaluation trials." (p.7)
- Peg in hole: three peg/hole types ranked easy→hard: cylinder, pentagon, hexagon; "When the pegs are fully inserted in the holes, the clearance between them is no more than 3 mm." 3 trials, 3 successes [from the all-success statement], time 9.7 ± 0.8 min.
- Table 1, time to completion in minutes (mean ± std): Pick and Place 8.9±1.3; Peg in Hole 9.7±0.8; Hammering 3.8±0.8; Cutting Fruit 3.9±0.1; Folding Cloth 5.7±0.7; Object Storage in Drawer 7.0±1.2; Cord Untangling 4.4±1.1.
- Scaling ablation (p.8): peg-in-hole with constant α ∈ {0.03, 0.3, 0.5, 1.0}: "the operator was not able to successfully accomplish the task when given 15 minutes." α = 0.03 → cannot reach the peg before leaving the camera field of view; α ∈ {0.3, 0.5, 1.0} → not precise enough to insert. (Note: the ablation uses 0.03 while Section 4.3 states 0.02.)
- RGB-only variant (p.8–9): depth ≈ C·f / s_h from FrankMocap's weak-perspective scale s_h; 1 of 3 pick-and-place trials succeeded; one trial knocked an object over due to noisy depth; one was stopped early because the estimated depth dropped when thumb and index came together to close the gripper.

### C.6 Failure cases and limitations
- Common failure mode: closing the gripper without the object between the fingers (small objects; neither camera shows it well); recoverable by retrying (p.8).
- EE got stuck under a table in Cord Untangling trial 1; operator recovered without reset (p.7–8).
- High controller latency (2–3 s) dominates task time (p.8).
- No tactile feedback; single-arm on the real robot; dual-arm only in simulation, one trial (p.7).
- No dedicated limitations section. No contact-rich screwing/twisting task; orientation mapping deferred to a supplementary not in the PDF.

---

## D. Oh, Liu, Tao, Han, Shaw, Funabashi, Salakhutdinov, Pathak — "FACTR 2: Learning External Force Sensing for Commodity Robot Arms Improves Policy Learning" (CMU / Waseda; arXiv:2606.12406v2, 12 Aug 2026; 22 pages)

Two parts: NEXT (Neural External Torque estimation) and FIRST (Force-Informed Re-Sampling Training).

### D.1 NEXT — external joint torque from motor current (p.3–4, 13–15)
- Physics: τ_m = K·I_m (I_m measured motor current, K torque constant); τ_ext = τ_m − τ_f, τ_f = M(q)q̈ + C(q,q̇)q̇ + g(q) + τ_other (Eq. 1). Model-based τ_f is poor on low-cost arms because of "nonlinear friction, stiction, backlash, hysteresis, temperature-dependent drive behavior, sensing noise, torque ripple, deadzones, and saturation" (p.3; generic statement, not Piper measurements).
- Learned free-space inverse dynamics: τ̂_f = f_θ(x), τ̂_ext = τ_m − τ̂_f (Eq. 2).
- **Input** (Eq. 3): x_i = [q_{i−H:i}, q̇_{i−H:i}, Δq_{d,i−H:i}], where Δq_d = "the difference between the commanded joint position target q_{d,i} and the current joint position q_i" — i.e., the commanded-minus-measured tracking error is an explicit model input. **Output**: predicted free-space motor torque per joint. **Target**: measured motor torque τ_m,i = K·I on contact-free data. Loss: L2 regression (Eq. 4).
- Network (Table 3, p.13): 2-layer LSTM, hidden 128 + 2-layer MLP head, hidden 256; dropout 0.1; MSE; AdamW; lr 1e-3; weight decay 1e-6; gradient clipping 1.0; early stopping (validation loss, patience 20, warmup 10, min Δ = 1e-5); RTX 3090; "Approximately 1 minute with early stopping"; data frequency 100 Hz.
- Stateless sliding window (hidden state reset per window; rolling buffer at deployment). Final choice: history H = 50 steps (0.5 s at 100 Hz [inference]) with input (q, q̇, Δq_d) (p.14).
- Inference: ≈ 1.76 ms per forward pass on one thread of an Intel Core i9-10920X → 568 Hz possible; "In practice, we run the model at 100 Hz." (p.13)
- Training data: "approximately 10 minutes of free-space robot motion, generated either by teleoperation, motion planning, or replay of known free-space trajectories"; no F/T sensor, payload calibration or system identification (p.4).
- Data-collection procedure on the Piper (A.3, p.14): "first, each joint is moved independently across its range of motion; next, the end effector is moved through Cartesian-like motions involving multiple joints; finally, both slow and fast motions are repeated to capture velocity-dependent dynamics." Can be recorded once and replayed on new setups.
- [figure] Fig. 8 (p.14), Piper 10-minute dataset coverage, 6 joints: Δq mostly within ≈ ±0.5 rad (tails to ≈ ±1 rad on joints 1–3, small on joint 6); q̇ up to ≈ ±4–6 rad/s; free-space torque τ_f ≈ −4…+6 N·m, with joint 1 centred ≈ +1 N·m, joint 2 ≈ −1.2 N·m, joint 3 ≈ −0.7 N·m, joints 4 and 6 near 0.
- Ablation, Franka (Table 4, p.14), L1 error N·m free motion / contact for the LSTM: q only, H=50: 2.15±2.15 / 1.09±0.908; (q, q̇), H=50: 1.12±1.12 / 0.578±0.526; (q, q̇, Δq_d), H=50: **0.414±0.278 / 0.547±0.348**. With (q, q̇, Δq_d): H=10 → 0.504±0.503 / 0.876±0.244; H=25 → 0.490±0.489 / 0.789±0.453. GRU with the same input: 0.423–0.429 free but 1.47–1.94 in contact; MLP 0.706–0.813 free, 1.47–1.89 contact. Conclusion: "tracking error provides useful information about controller effort and actuator response".

### D.2 Accuracy numbers
- Franka (Table 1, p.7; ground truth = Franka built-in external torque estimate; 5 min held-out contact data and 5 min held-out free-space data), average joint L1 error (N·m): contact — FILIC 4.395±1.531, Disturbance Observer 1.471±0.761, NEXT 0.547±0.348; free space — FILIC 2.460±1.358, DO 2.429±1.298, Franka external sensor 0.449±0.208, NEXT 0.414±0.278. NEXT is "87.6% lower than FILIC and 62.8% lower than the disturbance observer" in contact.
- [figure] Fig. 5 (p.7): pushing table and foam with the Franka gives ‖τ_ext‖ plateaus ≈ 15–23 N·m which NEXT tracks; in free space NEXT stays near zero while FILIC/DO drift by a few N·m.
- **AgileX Piper** (Table 5, p.16; free space only, ground truth zero): FILIC 0.435±0.225, Disturbance Observer 0.248±0.132, **NEXT 0.018±0.012 N·m** average joint L1 error. Baselines on the Piper use "the dynamics model derived from the manufacturer-provided URDF" (agx_arm_urdf, p.12, 15).
- Piper contact accuracy: **not measured** — "Since the Piper lacks external torque sensing, we cannot repeat the contact evaluation; instead, we assess contact performance through a force-feedback teleoperation user study." (p.6). There is no contact-detection accuracy, no force/torque error in contact, and no detection threshold for the Piper anywhere in the paper.
- [figure] Fig. 9 (p.16), Piper user study, subjective ease of use (1–5): No Feedback ≈ 2.2, DO ≈ 2.6, PP ≈ 2.5, Ours (NEXT) ≈ 4.6. Number of participants for the Piper study is not restated (Franka study: 20 participants, wiping task; p.6).
- [figure] Fig. 4 (p.6), Franka user study: ease of use ≈ 2.2 / 2.4 / 2.4 / 4.2 / 4.1 (No Feedback / DO / PP / FACTR Teleop with real sensors / Ours); average applied joint torque ≈ 12 / 15.5 / 14.5 / 3.3 / 3.3 N·m.

### D.3 How the estimate is used
- Teleoperation (p.6, 15): bilateral leader–follower. Force-feedback law τ_feedback = K_{f,p} τ_ext (Eq. 8) applied on the leader arm; the FACTR Teleop framework adds gravity compensation, friction compensation and null-space regulation on the leader. Baselines: GELLO without feedback; disturbance-observer feedback; position-position feedback (scaled leader–follower joint position difference). K_{f,p} value [not given]. This requires a leader arm; it is not a bare-hand/camera interface.
- Contact segmentation for FIRST (p.5): scalar contact score f_t = ‖τ̂_ext,t‖₁; hysteresis: contact indicator c_t turns on when f_t ≥ T_high, off when f_t ≤ T_low, else holds. Contact onset = c_{t−1}=0, c_t=1 (Eq. 6). Pre-contact = the F timesteps (one second at control frequency F) before each onset (Eq. 7). **T_high and T_low numeric values: [not given].**
- [figure] Fig. 10 (p.18): normalised τ_ext stays ≈ 0–0.05 in free motion and rises to 0.3–1.0 during contact over a ≈ 36 s belt-assembly demo; labels alternate cleanly between free / pre-contact / contact.
- Policy learning (p.5–6, 16–17): observation o_t = (M camera images, joint positions q_t, τ̂_ext,t); action = chunk of absolute joint angles + gripper width, chunk 30; flow-matching DiT policy (also ACT), DINOv3-Base image encoder, 20 epochs; bimanual Piper setup with four RGB cameras (two wrist, two overhead); 250 demonstrations per task; 20 rollouts per policy.
- FIRST = weighted sampling of phases, w_F : w_PC : w_C. Best ratios (Table 8, p.19): 1:5:1 for LEGO, NIST Belt, NIST Insertion, Tool Clean Up; 1:3:3 for Cap Screwing "since sustained contact is central". Magnitude around m = 5 is best; larger saturates or degrades (Fig. 12).
- Results: FIRST "outperforms prior force-aware policies by over 17% in task progress" (abstract). Upsampling ablation (Table 2, p.8), task progress C / PC / PC+C: LEGO 0.697/0.913/0.875; NIST Belt 0.494/0.767/0.649; NIST Insertion 0.800/0.933/0.933; Tool Clean Up 0.650/0.805/0.775; Cap Screwing 0.707/0.673/0.825; average 0.670/0.818/0.811.
- Relevance to "fully tightened" (p.16, 21, Table 10): the cap-screwing score subtracts 0.02 per over-turn because "a policy can fail by continuing to rotate the cap after it is already tightened". ACT / ACT with raw current / ACT with τ̂_ext: NIST Insertion 0.220 / 0.431 / 0.567; Cap Screwing 0.440 / 0.440 / 0.525. "policies conditioned on raw joint current often continue rotating the cap after it is already tightened, leading to over-screwing failures. Policies conditioned on learned external torque are better able to detect the tightened contact state and terminate the screwing motion appropriately." There is no explicit tightness rule or torque threshold — the stop is learned implicitly by the policy.
- Reason raw current is insufficient (p.21): it mixes free-space actuation effort, contact, and hardware/controller effects; separating them needs temporal context (the 50-step history).

### D.4 Piper control mode and hardware facts
- Stated: Piper price "$2,500" vs Franka "$30,000" (p.2); the Piper "lacks external torque sensing" / "does not provide dedicated joint torque sensing" (p.6, 15); motor current is available; 6 joints (Fig. 8); manufacturer URDF used for baselines; parallel gripper used for four of the five tasks, LEAP Hand V2 for LEGO assembly (p.16); actions are absolute joint position targets (p.16). Other arms named: YAM, Nero (Fig. 1).
- **Not stated anywhere:** MIT mode, PD stiffness/damping gains, control-loop details on the Piper, joint friction or backlash measurements, payload, gripper model/stroke/force, repeatability, CAN rate, torque constants. (Checked by reading all 22 pages and by text search.) The only control-mode fact is that the arm tracks commanded joint position targets and that the tracking error Δq_d is informative.

### D.5 Limitations stated (p.9)
- "its absolute torque scale depends on the motor torque constant K ... If K is inaccurate, absolute scale requires calibration against an external force sensor." Less limiting when forces are scaled anyway (teleop feedback) or normalised (policy input).
- "NEXT is robot-specific and may require retraining across arms due to hardware variation."
- [inference] Further caveats for us: trained on free-space data only, so a carried payload (e.g., the table leg) changes gravity torque and would appear as external torque unless the data include it; joint-space torque only (no Cartesian wrench mapping is given); the Piper contact accuracy is unverified.

---

## E. Kitagawa, Hasegawa, Yamaguchi, Okada, Inaba — "Miniature Tangible Cube: Concept and Design of Target-Object-Oriented User Interface for Dual-Arm Telemanipulation" (JSK, Univ. of Tokyo; IEEE RA-L 6(4), Oct 2021, pp. 6977–6984; 8 pages)

### E.1 What the interface is (p.1–5)
- Concept "Target-object-oriented User Interface" (TOOUI) versus "End-effector-oriented User Interface" (EEOUI): the pilot manipulates a tangible stand-in for the target object and thereby expresses the object's orientation and contact state; the robot plans its own arm motions to reproduce them.
- Device: a cube with 6 side boards, 5 proximity sensors per side in a cross pattern (30 total, Vishay VCNL4040, infrared, 0–200 mm) covered by silicone rubber (SYLGARD 184), 4 full-colour LEDs per side for feedback, Bosch BNO055 9-DoF IMU, Raspberry Pi Zero WH, LiPo battery, buzzer; data over Wi-Fi/ROS; orientation by an unscented Kalman filter on an external computer (Table I, Figs. 5–8).
- Sensed: orientation (IMU) and which face / which of 5 positions per face is touched, by hand or by the table. No position sensing; lifting is inferred from release of the bottom-face contact.

### E.2 Mapping to dual-arm motion; autonomous vs operator-driven (p.5–6)
- Discrete motion symbols: Contacting, Releasing, Rotating, Lifting-up, Placing. Contacting/releasing from the proximity sensors, rotating from the IMU, lifting/placing from the bottom-side contact.
- A state machine (Fig. 9: released, left/right contacted, held, lifted-up, rotated ±45°) selects the symbol; "For each selected motion symbol, a sequence of joint angles to be executed is obtained by solving inverse kinematics with prepared programs". Symbols have execution preconditions (object held between the two arms).
- Operator-driven: which symbol happens and when (touch the faces, lift, rotate the cube). Autonomous: all arm trajectories, IK, contact making. The authors list as disadvantages: handles only pre-assumed constraints and motions; limited to objects similar in shape/rigidity to the device; "less real-time than EEOUI because the robot performs the motion planning" (p.3).

### E.3 Tasks and results (p.6–7)
- Robot: PR2 (dual-arm), real world; target object: a box.
- Recognition test (Fig. 10): released, contacting, holding, lifting detected. Box lifting and placing (Fig. 11): succeeded. Box tilting 45° about X (Fig. 12): succeeded.
- Box rotating ≈ 90° about Z with dual-arm re-holding (Fig. 13–14): hold → rotate 45° → pilot releases the device to change the contact side → PR2 re-holds → rotate another 45°. [figure] Fig. 14: box yaw follows the cube yaw to ≈ 45° and ≈ 90° with a lag of some tens of seconds over a ≈ 150 s trace.
- Table II (p.7): time for the dual-arm box rotation: Miniature Tangible Cube 109 s vs VR controller (EEOUI) 131 s ("22 seconds faster"). Single comparison; no success rates, no multi-user study.

### E.4 Limitations stated (p.7–8)
- Cannot express dexterous manipulation such as slipping an object between the arms (only contact state and orientation are sensed; shear sensors are future work).
- Fixed cube shape; splitting into sensor units and 3D-printed shells is future work.
- Future: whole-body manipulation with search-based planning.

### E.5 Answers to the two questions
- Is it "the operator manipulates a physical proxy of the target object"? **Yes** in concept and implementation — but the proxy is a generic instrumented cube and the mapping is symbolic: its contact state and orientation select pre-programmed dual-arm motion primitives. It is not continuous pose mirroring.
- How close to "operator assembles a real duplicate and the robot mirrors relative part pose"? **Far.** (i) One device representing one object; relations between two objects (adjacency, overlap) appear only in the concept drawing (Fig. 2) and were neither built nor tested. (ii) No relative pose between parts is measured — orientation only, no position. (iii) The proxy is not a duplicate of the real part. (iv) Tasks are hold/lift/place/tilt/rotate a box in 45° steps; no assembly, insertion or screwing. (v) Robot motion comes from a state machine with prepared programs. The shared idea is only object-centric commanding with autonomous arm motion.

---

## F. Hong, Um, Son, Kwon, Ahn, Bae, Leeu, Yun, Ko, Choi — "Object-Mesh-Free Dexterous Robot Demonstrations from Human RGB-D Video and Teleoperation" (Sungkyunkwan Univ.; Machines 2026, 14, 1303; published 5 Nov 2026; 33 pages)

### F.1 Pipeline (p.5–8, Figs. 1–2)
An offline data-generation pipeline that composes two independently recorded sources of the same task into image–command pairs for behaviour cloning.
- **From human RGB-D video (stationary camera, bare hand):** the scene images, the metric 6-DoF hand-root trajectory, and hand–object occlusion relations.
- **From teleoperation logs (same robot, separate sessions):** the robot finger position-target commands (15 finger targets) — "the control quantities transferred by our method" — plus the 6 arm joint positions used for alignment context.
- Per human episode (run N times): text-prompted object masks + amodal silhouette; metric hand trajectory; background inpainting (human arm/hand removed).
- Per pairing (N×M): PHTA temporal alignment; fingertip-anchored hand-root placement + arm IK; velocity-constrained output scheduling; part-aware visibility transfer, rendering (Unity, robot URDF meshes, real camera intrinsics/extrinsics) and compositing.
- N human episodes × M teleoperation demos → N×M composed demos, which are not independent (M command trajectories, N scenes) (p.8).

Components relevant to a single-RGB-D hand tracker:
- Hand recovery (p.8–10): follows Dyn-HaMR's multi-stage structure; per-frame transformer hand reconstructor init, MANO model, root fitting then temporal smoothing (L-BFGS 50 and 300 steps, Table 2), one hand shape per episode; stationary camera.
- Depth supervision: masked dense depth term over the 778 MANO vertices, L_dense = mean over admissible vertices of SmoothL1_β(d_v − d̂(π(v))), β = 5 mm (Eq. 3), nearest-neighbour depth sampling. Admissible vertex: projects inside the image, valid depth, sensor confidence ≥ 0.8, not under the visible object mask, frame visible, faces the camera, passes self-occlusion test, residual < 100 mm. Weights (Table 2): 2D keypoint reprojection 100/300, pose prior 1/1, shape prior 0.05/0.05, masked dense depth 50,000/50,000; wrist-depth and fingertip-depth terms disabled.
- Self-occlusion gate (p.10): reject vertex v if another vertex w falls in the same six-pixel screen cell and is closer to the camera by more than 15 mm.
- Temporal filtering (p.10, Table A1 p.30): impulse repair — a sample more than 30 mm from the midpoint of its two neighbours, while those neighbours are within 10 mm of each other, is replaced by the midpoint; then a One-Euro filter at 30 Hz with minimum cutoff 4.0 (translation) and 3.0 (rotation, pose), β = 1.5, derivative cutoff 3.0; rotations re-projected by SVD. Diagnostic (p.24): raw max inter-frame translation 162.3 mm → 25.0 mm after impulse repair → 10.8 mm after One-Euro.
- Depth-term effect (Table 5, p.24): median surface residual 15.3 mm (no depth term) → 11.1 mm; 95th percentile 29.9 → 21.6 mm; max 40.6 → 32.9 mm (one episode).
- Fingertip-anchored retargeting (p.11–13): orthogonal Procrustes between the five robot fingertips (FK at the transferred finger targets) and the five human fingertips (Eqs. 4–5), plus a heuristic wrist-direction correction (Eq. 6). Wrist-aligned placement leaves a grasp-centre offset averaging 109 mm versus 0.8 mm with fingertip anchoring (Fig. 5; wrist-to-middle-fingertip length 146 mm human vs 268 mm robot).
- PHTA (p.13–17): 25-D dimensionless intrinsic hand state (Eq. 7), multi-scale transition events on a 257-sample phase grid at half-widths {2,4,8,16,32,64}, event association by dynamic programming with a score combining event log-odds, von Mises–Fisher direction agreement (κ = 90.0) and translation-progress overlap (Eq. 13), then isotonic-regression timing within events. No training; 0.02 s per pair on CPU for the correspondence itself.
- Output scheduling (p.18): each interval gets the longest of source time and the durations implied by arm/finger velocity limits; 30 Hz source, 15 Hz output; limits 20°/s arm and 90°/s fingers (15 and 20°/s for the cylinder task).
- Visibility transfer thresholds (Table A1): observed fraction ≥ 70% → front; < 30% → behind; otherwise the decided state within ±20 frames.

### F.2 Robot, hand, capture (p.21)
- Doosan Robotics M0609 six-axis arm + AIDIN ROBOTICS Gen1 five-fingered hand (15 DoF), right side.
- Intel RealSense D455, 1280×720, stored as an 848×480 crop, depth registered to colour; the same fixed camera is used for the human recordings and for policy evaluation. Human episodes 30 Hz; teleoperation logs 15 Hz.
- Teleoperation devices: custom leader arm (sweeping, pouring) and HTC Vive trackers (apple, cylinder) for the arm; Manus data glove for the fifteen finger targets in all tasks.
- Policy: diffusion policy with flow-matching objective, 1000 epochs, two observation frames (image + 21-D joint state), predicts 16 targets and executes the first 8.

### F.3 Tasks and numbers — verifying the "0–45% → 50–90%" claim
Tasks: apple in cup, cylinder in box, sweeping with a brush, pouring from a cup. One demonstrator; per task 20 human episodes × 5 teleoperation demos = 100 composed demos; 20 real-robot trials per policy; objects within about 5 cm of a reference position; one training seed per condition (p.21–23).

Table 4 (p.24), successes/20 (%) [95% Wilson interval]:
| Condition (teleop / human / demos) | Apple in Cup | Cylinder in Box | Sweeping | Cup Pouring |
|---|---|---|---|---|
| Teleop-only (5 / 0 / 5) | 4/20 (20) [8, 42] | 9/20 (45) [26, 66] | 0/20 (0) [0, 16] | 0/20 (0) [0, 16] |
| Human-only (0 / 100 / 100) | 6/20 (30) [15, 52] | 12/20 (60) [39, 78] | 1/20 (5) [1, 24] | 3/20 (15) [5, 36] |
| Ours (5 / 20 / 100) | 16/20 (80) [58, 92] | 18/20 (90) [70, 97] | 11/20 (55) [34, 74] | 10/20 (50) [30, 70] |
| Teleop-only, 20× budget (100 / 0 / 100) | 16/20 (80) | 18/20 (90) | 12/20 (60) | 14/20 (70) |

**Verification: the claim is exact.** Teleop-only with five demos spans 0–45% (20, 45, 0, 0); composed data spans 50–90% (80, 90, 55, 50). "Same observed success rate as one hundred teleoperation demonstrations" holds on apple and cylinder; sweeping is one trial short and pouring four trials short. Caveats stated by the authors: Holm-adjusted improvement over teleop-only is significant on all four tasks (p = 0.004, 0.040, 0.002, 0.004) and over human-only on apple and sweeping only (p = 0.029, 0.011); no significant difference from the 100-demo reference but "the absence of a detected difference does not establish equivalence"; "ours" is trained on the composed demos only (the five teleop demos are not added); "human-only" is one retargeting baseline, not every video-only method.

Other numbers: compositing ablation (Table 6, p.25) full 80%/90% (apple/cylinder), paste without occlusion reasoning 50%/75%, human removed and no robot drawn 20%/55% (full vs paste not significant, p = 0.096 and 0.41). Alignment (Table 7, p.25): apple — PHTA median 0.061 s, 90th pct 0.192 s, max 0.517 s vs pairwise DTW 2.033 / 3.817 / 5.233 s and normalised DTW 0.317 / 4.933 / 9.333 s; pouring — PHTA 0.372 / 1.358 / 10.491 s vs DTW 0.900 / 7.167 / 10.233 s and normalised DTW 0.633 / 2.467 / 9.500 s. Cost (Table 8, p.26): per human episode a = 2673.8 s (object masks 1947.3, hand trajectory recovery 122.0, provisional root path 6.8, visible hand masks 172.0, inpainting 425.8); per pair b = 347.2 s (PHTA + teleop preparation 48.9, anchoring + IK 8.7, scheduling 0.1, visibility transfer/rendering/compositing 289.4); per generated demo with M = 5: 881.9 s; 24.5 h of wall-clock computation per task for 20 episodes and 100 pairs. A human episode takes < 30 s to record by one person; a teleoperation demo about 1–2 min and two to three people.

### F.4 Is the same algorithm used live and offline?
**No.** Everything from video is an offline batch computation (whole-episode L-BFGS optimisation, segmentation, inpainting, rendering — minutes per demo, Table 8). Live teleoperation is done with different hardware (leader arm or Vive trackers plus a Manus glove) and does not use the RGB-D hand-tracking pipeline. The paper mentions online vision-based retargeting only as related work (p.4). The statement "The same robot-joint input interface supports virtual-reality and leader-arm teleoperation" (p.17) is about PHTA accepting logs from either teleoperation device, not about live use. The composed demonstrations "were not replayed open-loop on the robot" (p.28).

### F.5 Limitations stated (p.27–28)
PHTA produces isolated multi-second errors on pouring and requires nonzero translation; one robot, four tasks; single training seed; objects within about 5 cm; URDF render without appearance adaptation; task times not recorded; transparent/specular/dark objects not evaluated; stationary camera only; the two sources must show the same task on the same object; depends on a depth sensor, the robot URDF, camera calibration and velocity limits; recovered hand surface deviates 11 mm (median) from measured depth.

---

## G. Shi, Zhu, Wen, Chen, Liu, Fang — "Teleoperation, Simulation, or Human Video? Data Utilization Law for Robot Manipulation" (East China Normal Univ. / Univ. of Toronto; CVPR 2026 Findings, pp. 1388–1397; 10 pages)

### G.1 Main finding ("exchange rate" between data sources)
Unit of account: one real teleoperated demonstration. η = number of non-teleoperated samples equivalent to one teleoperated sample (negative η = that many samples hurt as much as one teleoperated sample helps).
1. Simulation: "an approximate exchange rate of 8 simulation samples providing the equivalent benefit of 1 teleoperated sample" for out-of-domain (unseen-background) generalisation (abstract p.1, p.2, p.8).
2. Human video: tends to degrade in-domain performance; "adding approximately 10 human video samples can negate the benefit of a single teleoperated data point" (abstract).
3. Whether human video helps generalisation, and whether simulation helps in-domain, varies by task.

### G.2 Setup (p.3–5)
- Tasks (dual-arm): Pick Dual Bottles (easy), Hand Over Block (medium), Rank RGB Blocks (hard).
- Teleoperation: Aloha-Agilex-2.0 and Dual-ARX-R5 (written "Dual-ARX-X5" in places); 200–500 trajectories per platform per task, about 1500 total; 14-DoF action (joint angles of both arms + binary grippers).
- Simulation: RoboTwin 2.0 with background randomisation; 1,000 trajectories per task (three tasks on Aloha-Agilex-2.0, two on Dual-ARX-X5), 5,000 total.
- Human video: 500 per task (1,500), chest-mounted DJI Action Pro 5, same physical environment; optical-flow stabilisation, MediaPipe hand landmarks, 14-D delta end-effector action [Δp_L, Δr_L, g_L, Δp_R, Δr_R, g_R].
- Policies: Diffusion Policy (CNN U-Net, ResNet-50, DistilBERT) and π0 (PaliGemma weights).
- Protocols: teleop-from-scratch vs pre-train on non-teleop then fine-tune on teleop, with equal total steps T_nt + T_tele = T_total.
- Evaluation: real Aloha-Agilex-2.0, 10 trials per scenario; success rate S ∈ [0,1] aggregates sub-step completion; scenarios in-domain, unseen background (for simulation), unseen position (for human video). "over 10,000 demonstrations and more than 600 real-world rollouts".
- Teleop subset sizes: Pick Dual Bottles 50/100/200; Hand Over Block 50/100/200/300; Rank RGB Blocks 100/300/500. N*_tele = 200, 300, 500. Non-teleop fixed at 1000 simulation or 500 human-video trajectories.
- Local ratio: assume S = γ_tele N_tele + γ_nt N_nt (Eq. 1); two experiments → η_local = γ_tele/γ_nt.
- Global ratio: optimality gap G = 1 − S fitted as G_tele(N_tele) = α N_tele^(−β) by log-log linear regression (Eq. 2); mixed-data points below the curve → η_global > 0 (Eq. 3).

### G.3 Numbers
Table 1 (p.5), simulation added: S(tele) → S(+sim), η_local
- Pick Dual Bottles: in-domain 0.70 → 0.55, −23; unseen background 0.20 → 0.30, 16.
- Hand Over Block: in-domain 0.70 → 0.60, −23; unseen background 0.50 → 0.65, 11.
- Rank RGB Blocks: in-domain 0.45 → 0.50, 18; unseen background 0.13 → 0.20, 4.

Table 2 (p.6), human video added: S(tele) → S(+human), η_local
- Pick Dual Bottles: in-domain 0.70 → 0.45, −7; unseen position 0.25 → 0.30, +12.
- Hand Over Block: in-domain 0.70 → 0.50, −6; unseen position 0.25 → 0.30, +8.
- Rank RGB Blocks: in-domain 0.45 → 0.25, −2; unseen position 0.17 → 0.13, −4.

Fitted teleop-only power laws [figure, read from re-rendered Figs. 4–7, p.6–7], G = a·N^(−b), Pearson r of the log-log fit:
- In-domain: Pick Dual Bottles 10.400·N^−0.6321 (r = −0.9630); Hand Over Block 4.5831·N^−0.4290 (r = −0.9229); Rank RGB Blocks 3.2586·N^−0.9930 (r = −0.9930) — exponent and r print as the same digits; possibly a typo in the paper [inference].
- Unseen background: 1.8607·N^−0.1588 (r = −0.9980); 3.1975·N^−0.3121 (r = −0.9591); 1.5537·N^−0.0949 (r = −0.9808).
- Unseen position: 1.8181·N^−0.1585 (r = −0.9704); 1.7664·N^−0.1432 (r = −0.9610); 1.5485·N^−0.1010 (r = −0.9933).
- Signs: simulation in-domain negative on the two simpler tasks at every scale, positive on Rank RGB Blocks; simulation on unseen background positive on all tasks at all scales; human video in-domain negative on all tasks at all scales; human video on unseen position positive for the two simpler tasks (shrinking with scale), negative for the hard task.

π0 on ARX-R5 (Fig. 8, p.8) [figure bar labels]: in-domain Rank RGB Blocks real 0.80 / sim+real 0.75 / human+real 0.60; Hand Over Block 0.75 / 0.55 / 0.50. Unseen background: Rank 0.60 → 0.75, Hand Over 0.55 → 0.65 with simulation. Unseen position: Rank 0.50 → 0.40, Hand Over 0.50 → 0.35 with human video.

Budget experiment (Table 3, p.8), Pick Dual Bottles, unseen backgrounds, Diffusion Policy, fixed 4-hour collection budget: 200 real + 0 sim → 0.20; 122 real + 1951 sim → 0.30. Text: one teleoperation demo ≈ 16 simulation demos for this task, while "simulation produces 40 demos per hour vs. teleoperation's 1", so the speed ratio (40) exceeds the utilisation ratio (16).

### G.4 Caveats
- Stated: effects are goal- and task-dependent; neither simulation-only nor human-video-only training solves the tasks (hence pre-train + fine-tune); future work on deformable and long-horizon tasks.
- [inference] 10 trials per scenario gives coarse success rates; several differences (0.45 → 0.50, 0.17 → 0.13) are within one or two trials. η_local comes from a two-point local linear model; power laws are fitted on 3–4 points. The headline "8" and "10" are rough: Table 1 unseen-background ratios are 16, 11, 4; the text also says "seven human videos" for simple tasks (p.7) and "~16 simulation demos" for one task (p.8). "40 demos per hour vs. teleoperation's 1" reads as a ratio, since 200 teleop demos were collected in 4 hours.
- The appendices cited (7.3 greedy allocation, 8.3 video pipeline) are not in this PDF.
- [inference] Scope for us: the human video here is egocentric video converted to delta-EE actions and used for pre-training; it does not test retargeted/composed data (paper F) or camera-based teleoperation data, which is robot data in this taxonomy. Tasks are pick/hand-over/rearrange, not contact-rich assembly.

---

## Directly reusable design choices (A–D), with page numbers

Regrasp / stroke logic
1. **Stroke threshold ≈ 90°** of accumulated rotation about the screw axis; then (1) open gripper, (2) rotate back by 90° about the same axis, (3) regrasp, continue (A p.6). For our 3.5-turn leg this is 14 strokes [inference: 3.5 × 360 / 90].
2. **Stitching across regrasps**: ΔT_k = T_0⁻¹ T_k, T'_k = T'_last ΔT_k — only motion relative to the start of each grasped interval is chained (A p.5–6, Eq. 14). The same rule applies to the operator's hand: chain rotation relative to the pose at each re-engagement.
3. **Count rotation only while the grasp/pinch gate is active; keep an accumulated scalar that is never reset by a regrasp** (B p.3 = p.151, Eq. 6): per-frame Δθ = a_taskᵀ log(R(t−1)ᵀ R(t)); θ_task ← θ_task + clip(Δθ).
4. **Project every increment on one fixed (latched/stabilised) axis** and latch reference axis/frame at activation; resolve axis sign with the palm normal and temporal continuity (B p.3, Eqs. 5–7). On the robot side track accumulated rotation "about the learned screw axis" (A p.6).
5. **Hysteresis gate plus "sustained" condition** for switching into twist mode (B p.3). No numbers are given; we must choose them.
6. **Clip per-frame increments** against tracking glitches (B p.3, Eq. 6; bound not given).
7. **Human→robot twist gain 1:1** (B p.3–4, Eqs. 7–8). Expected tracking quality with headset hand tracking: RMSE 14.3°, MAE 11.9°, correlation 0.96 against measured object rotation; raw "human intent" is much noisier, RMSE 33.7° (B p.5 = p.153, Table II).
8. **Regularise while turning**: keep closure, axis direction and centroid at their latched references (B p.4, Eq. 8). Parallel-gripper analogue [inference]: hold gripper width and the tool-centre point on the screw axis during a stroke.
9. **Screw description**: axis ŝ, point q, pitch h; commanded pose T_des(θ) = T_0 exp(ξ^ θ) (A p.2 Eq. 2, p.5 Eq. 9); fit by Huber-robust least squares in se(3) with a single global progress scale (A p.4, Eqs. 6–8).
10. **Known failure to design against**: pitch/axis errors accumulate over multiple strokes and admittance offsets shift the next primitive's start pose (A p.6, p.7, p.8) → re-reference the axis at each regrasp [inference].

Stall / "fully tightened" stop
11. **Stall rule**: primitive complete "when the effective progress velocity remains below a threshold for a sustained duration" (A p.5). Progress velocity from M_θ v̇_θ + B_θ v_θ = −L, θ̇ = θ̇_0 + v_θ (Eq. 13); L = k_F^∥ F∥ + k_T^∥ τ∥ + k_F^⊥ F⊥ + k_T^⊥ τ⊥ with axial weights ≫ lateral (Eqs. 11–12). Threshold, duration and gains are not in the PDF (website). Sensorless substitute [inference]: use τ̂_ext about the screw axis from D, or wrist-roll tracking error, as L.
12. **Do not terminate on demonstrated/expected angle**: θ_end only initialises speed (A p.4); the screw test starts with 1–3 threads remaining and must "stop by method's own mechanism" (A p.5–6).
13. **Release / loosened test**: small circular dither orthogonal to the screw axis; compare the median absolute load in the window to a threshold (A p.5).
14. **Raw motor current is not enough to detect "tight"**: policies on raw current over-screw; residual external torque works better (D p.21, Table 10: cap screwing 0.440 → 0.525). Over-turn is the named failure, penalised 0.02 per over-turn (D p.16).

Contact detection without F/T
15. **Estimator**: τ̂_ext = K·I − f_θ([q, q̇, Δq_d] over the last H = 50 samples at 100 Hz), Δq_d = commanded − measured joint position (D p.4 Eqs. 2–3, p.13–14). 2-layer LSTM (128) + 2-layer MLP (256), about 1 min training, 1.76 ms per inference, run at 100 Hz (D p.13, Table 3).
16. **Training data**: about 10 min contact-free motion — each joint alone over its range, then multi-joint Cartesian-like motions, each repeated slow and fast (D p.4, p.14).
17. **Tracking error is the most valuable added input**: adding Δq_d to (q, q̇) cuts free-space error 1.12 → 0.414 N·m on the Franka (D p.14, Table 4).
18. **Piper noise floor**: free-space average joint L1 error 0.018 ± 0.012 N·m, vs 0.435 (URDF inverse dynamics) and 0.248 (momentum observer) (D p.16, Table 5). [inference] The summed score ‖τ̂_ext‖₁ over 6 joints then has a free-space floor near 0.1 N·m; thresholds must sit above that.
19. **Contact flag**: f_t = ‖τ̂_ext‖₁ with two-threshold hysteresis (on at ≥ T_high, off at ≤ T_low); "pre-contact" = the 1 s before onset (D p.5, Eqs. 6–7). T_high/T_low are not given.
20. **URDF-model residuals are an order of magnitude worse on the Piper** (0.435 N·m) — a pure model-based current residual will need a much higher threshold (D p.16).

Motion scaling
21. **Two-level translation scale α = 0.3 (coarse) / 0.02 (fine), α = 0 freeze**, and **re-origin the operator frame to the current wrist position whenever α changes** to avoid a jump (C p.6). α = 0.02 means 2 mm of robot motion per 10 cm of hand motion.
22. **Evidence that switching is necessary**: no constant α ∈ {0.03, 0.3, 0.5, 1.0} completed peg-in-hole (≤ 3 mm clearance) within 15 min; with switching 3/3 trials in 9.7 ± 0.8 min (C p.7–8).
23. **Operator-frame calibration by gesture** with RANSAC line fits and an oblique (non-orthogonal) frame so repeated hand motions map to repeatable robot directions (C p.4–6).
24. **Speed reduction proportional to load** (1D admittance, A p.5 Eq. 13) as the automatic counterpart of C's manual switch.
25. Hand-signal conditioning for a single RGB-D camera (from F, not A–D, but directly applicable): impulse repair (> 30 mm from neighbour midpoint, neighbours within 10 mm) then One-Euro filter at 30 Hz, min cutoff 4.0 translation / 3.0 rotation, β = 1.5, derivative cutoff 3.0; depth confidence ≥ 0.8; self-occlusion gate 6 px / 15 mm (F p.10, p.30).

---

## What none of these papers does (relative to our four mechanisms)

1. **Automatic conversion of continuous operator twisting into parallel-gripper grasp–rotate–release–rotate-back–regrasp strokes, triggered only by accumulated rotation.**
   - A has the stroke loop and the ≈ 90° accumulated-rotation trigger, but in autonomous execution of a learned primitive on a Panda with an F/T sensor; no operator is in the loop and timing/opening details are unreported.
   - B accumulates operator twist across the operator's own regrasps during live teleoperation, but (i) activation is a gesture gate (sustained tripod pinch), (ii) it drives a multi-finger Allegro hand 1:1 as in-hand twist, measured relative to the palm, and (iii) it never generates robot-initiated release/rotate-back/regrasp strokes — the robot regrasps only when the human does.
   - No paper decouples the operator's ratcheting rhythm from the robot's stroke rhythm, counts wrist/forearm roll in a world-fixed frame for a parallel gripper, or handles the pitch advance during rotate-back.
2. **Contact detection and softening from commanded-vs-measured joint angle or motor current.**
   - D is the only sensorless estimator and it uses both signals, but as inputs to a learned model. It reports no contact-detection accuracy or thresholds on the Piper, and it uses the estimate for haptic feedback to a leader arm and as a policy input — never to lower stiffness/gains or modify commands. No paper uses tracking error alone as a detector, and none states Piper MIT-mode gains.
   - A relies on a wrist F/T sensor; B and C have no contact sensing.
3. **Automatic motion scaling near contact.**
   - C's scaling is switched manually by the operator's left hand (two fixed values + freeze). B uses a fixed workspace scale. A slows autonomous progress with load but that is not operator-motion scaling. Nobody ties teleoperation scale to detected or predicted contact.
4. **Automatic "fully tightened" stop.**
   - A has an explicit stall rule but it needs the F/T-derived load and gives no numbers in the PDF; D obtains stopping only implicitly from a learned policy conditioned on τ̂_ext; B and C have none. No explicit sensorless tightness criterion, and none inside a teleoperation loop where the operator may keep twisting.

Also absent from all seven: bimanual hold-and-screw with one arm stabilising the workpiece under teleoperation; bare-hand single-RGB-D teleoperation of a contact-rich twisting task (C is single-arm on the real robot, 10 Hz, 2–3 s controller latency, no screwing; B uses a headset); furniture or multi-turn threaded fasteners beyond 1–3 remaining threads (A) or a bottle cap (B, D); any user study of twist teleoperation (B: one operator, five trials). E, F and G do not address any of the four mechanisms: E is symbolic object-proxy commanding, F is offline data composition, G is a data-mixing study.
