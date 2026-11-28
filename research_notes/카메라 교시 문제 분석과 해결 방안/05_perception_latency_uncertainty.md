# Single-RGB-D Bare-Hand State Estimation for Real-Time Teleoperation: Accuracy, Robustness, Latency, Uncertainty

Research date: 2026-11-28. Setting: one D435i (848x480@30, 0.6–1.2 m, frontal), WiLoR-mini + palm-depth median + One-Euro, two PiPER arms, RTX 5090 + H200 available.
Reading tags: [read in full] = full text / README / source file read; [partial] = substantial parts read (page truncated or only sections); [abstract only] = abstract, landing page or search snippet only. Numbers are copied exactly from the source; my own arithmetic is labelled "my calc". A raw-notes backup of this session is at /tmp/claude-1000/-home-user-woo-piper-teleop-ws/a5519758-d626-4cd7-bdc5-659b56085a82/scratchpad/05_raw_notes_backup.md.

## 1. Real-time 3D hand pose in camera space (WiLoR, HaMeR, Hamba, HaWoR, Dyn-HaMR, FAH, WiLoR-mini, RGB-D methods, uncertainty, occlusion, end-on views)

### Takeaway
FAH (arXiv 2611.07711, Nov 2026) is the strongest causal, real-time option found. The "8.9 mm root error at 65 fps" claim checks out, but only on HOT3D (egocentric, true intrinsics) with an RTX 4070 Ti SUPER + TensorRT FP16. On EgoStandard its root error is 30.2 mm, and it has no per-joint uncertainty. Its weights are non-commercial. Monocular camera-space root error for third-person views is still about 3–4 cm (HO3D/DexYCB), so the sensor depth already in the pipeline remains the right source of metric hand position. WiLoR-mini as configured puts a focal length roughly 27x too large into its own translation output.

### Cited Findings
- **FAH root error [read in full].** HOT3D v1 per-frame root error: FAH-L **8.89 mm**, FAH-B 9.76, FAH-H 9.12, FAH-S 11.94 mm. Baselines: WiLoR 43.89, HaMeR 41.62, Hamba 40.66, SAM 3D Body hand 40.00 mm. — [FAH HTML](https://arxiv.org/html/2611.07711v1)
  - MRRPE: FAH-L 12.13 vs WiLoR 48.57 mm.
  - PA-MPJPE: FAH-L 4.31 vs WiLoR 6.72 vs HaMeR 9.46 mm.
  - Video mode: FAH-L root 8.55 mm. HaWoR (video) root 29.51 mm.
- **FAH root error is dataset-dependent [read in full].** On EgoStandard the FAH-L root error is 30.21 mm (FAH-H 28.53; WiLoR 64.18). The paper never defines the root metric explicitly. Baselines were run with true intrinsics. Both benchmarks are egocentric, so no third-person frontal root-error benchmark exists. — [FAH HTML](https://arxiv.org/html/2611.07711v1)
- **FAH speed [read in full].** Measured on an RTX 4070 Ti SUPER (16 GB), TensorRT FP16, WSL2, with pre-decoded frames; model loading and decoding are excluded. — [FAH HTML](https://arxiv.org/html/2611.07711v1); [FAH README](https://github.com/noahcao/FAH)
  - Per-frame: FAH-S 101, FAH-B 89, FAH-L 65, FAH-H 27 fps.
  - Video mode: 88 / 79 / 59 / 26 fps.
  - FAH-L with parts: 54 fps; with parts + contact: 49 fps. FAH-S without fitting: 125 fps.
  - Detector alone: 253 fps (TensorRT FP16, 640 px).
  - Baselines run as official fp32 code on the same machine: WiLoR 4.7, HaMeR 4.6, Hamba 5.0, HaWoR 11, SAM 3D Body hand 10 fps.
- **FAH causal temporal model [read in full].** — [FAH HTML](https://arxiv.org/html/2611.07711v1)
  - Architecture: a 4-layer, 256-d causal transformer over the last 32 frames of each handedness track. It predicts residuals to the root-relative joints and the root.
  - Blending and filtering: refined and per-frame articulation are blended 0.75/0.25, then passed through a One-Euro filter (12 Hz min cutoff, β = 1).
  - Root rule: the refined root replaces the per-frame root unless it moves the hand by more than 5 cm.
  - Track handling: handedness memory 0.8, and track proposals fill missed detections.
  - Effect (HOT3D): accel 3.83 → 1.65 mm/frame² (−57%), jitter 4.19 → 1.92, PA-MPJPE 4.31 → 4.16 mm.
- **FAH camera model and outputs [read in full].** The root depth head predicts log(z·s/f), so it is intrinsics-aware. The model is monocular only; world mode uses DPVO + MoGe-2. — [FAH HTML](https://arxiv.org/html/2611.07711v1)
  - The API runs causally frame by frame (`model(frame, K)`) and returns joints3d in the camera frame (metres), 2D joints, an instance mask and a part map in which label 1 is the palm.
  - `fah-live` runs on Linux/CUDA or on a video file. — [FAH usage.md](https://github.com/noahcao/FAH/blob/main/docs/usage.md); [FAH acceleration.md](https://github.com/noahcao/FAH/blob/main/docs/acceleration.md)
- **FAH uncertainty and limitations [read in full].**
  - There is no per-joint uncertainty. Only detector presence/handedness logits and contact probabilities are output.
  - Stated limitation: "edge-on fingers remain difficult".
  - Overlap recall: FAH-L 0.84, WiLoR/HaMeR 0.80, RTMW-l 0.94. — [FAH HTML](https://arxiv.org/html/2611.07711v1)
- **FAH licence [read in full].** Code is Apache-2.0. The weights fall under a WEIGHTS_LICENSE for "research and non-commercial use". MANO and SAM terms also apply. — [FAH README](https://github.com/noahcao/FAH)
- **WiLoR [read in full].** — [WiLoR arXiv](https://arxiv.org/html/2409.12259v2)
  - Detector: DarkNet + PANet, 138 FPS (M, 25 MB) or 175 FPS (S, 7 MB) on an RTX 4090.
  - Reconstruction: ViT-L plus a refinement module.
  - Accuracy: FreiHAND PA-MPJPE 5.5 mm; HO3D v2 7.5 mm.
  - Temporal stability on HO3D (no temporal module): jitter 5.92 vs HaMeR 20.43.
  - Camera: weak-perspective. The authors say camera-space estimation "may lead to inaccurate assumptions about the overall 3D scene".
- **WiLoR licence and fast mode [read in full].** WiLoR models are CC-BY-NC-ND. The `--fast` flag (fp16 + depth pruning) gives up to 1.6x speed at about 0.05 mm Δ-MPJPE. The README calls WiLoR-mini "a simplified version… can be used for demo only". — [WiLoR README](https://github.com/rolpotamias/WiLoR)
- **WiLoR-mini source [read in full].** — [WiLoR-mini pipeline](https://github.com/warmshao/WiLoR-mini/blob/main/wilor_mini/pipelines/wilor_hand_pose3d_estimation_pipeline.py)
  - Defaults: device CPU, float32, `focal_length` 5000 at IMAGE_SIZE 256. The scaled focal is therefore 5000/256 × max(W,H).
  - The docstring says to pass the real focal scaled by 256/max side.
  - Both hands are batched in one ViT forward pass.
  - `predict_with_bboxes()` accepts external boxes, so the detector can be skipped.
  - No LICENSE file was returned by the GitHub API.
- **Monocular camera-space SOTA in third person [partial].** Ren et al. (ACM MM '26) report the following on HO3D, as camera-space MJE / root-relative / PA / root translation error (mm): — [CS-ViT arXiv 2609.24424](https://arxiv.org/html/2609.24424)
  - HaMeR ViT-H + PnP: 33.8 / 19.1 / 7.2 / 36.0.
  - Their method: 31.7 / 17.9 / 8.1 / 31.4.
  - DexYCB, their method: 43.7 / 15.5 / 6.4 / 42.7.
- **RGB-D hand model, AnyHandNet-D [read in full].** It adds RGB–depth cross-attention fusion to WiLoR. — [AnyHand arXiv](https://arxiv.org/html/2603.25726v3)
  - HO-3D v2 STA-MPJPE / PA-MPJPE (cm): Keypoint-Fusion 1.87 / 0.94; AnyHandNet-D 1.09 / 0.81.
  - Evaluated with MoGe-2 estimated depth instead of sensor depth: 1.06 / 0.79.
  - RGB fine-tuning lowers WiLoR PA-MPJPE on HO3D from 7.5 to 7.355 mm.
- **AnyHand release status [read in full].** The RGB-D model is "being prepared for release". The checkpoints and WiLoR code are CC-BY-NC-ND, and the detector falls under the Ultralytics licence. — [AnyHand README](https://github.com/chen-si-cs/AnyHand)
- **Probabilistic hand pose [read in full].** A correlation-aware aleatoric head on HaMeR leaves accuracy unchanged (FreiHAND 6.1 → 6.0 mm). — [arXiv 2509.01242](https://arxiv.org/html/2509.01242)
  - Error–uncertainty Pearson ρ: 0.569 (FreiHAND) and 0.600 (HO3Dv2), vs 0.393 / 0.448 for a diagonal head.
  - It reports no NLL, ECE or coverage. Its uncertainties are root-relative.
- **HaWoR and Dyn-HaMR are offline [abstract only].** HaWoR's authors say its runtime is "still far from real-time". Dyn-HaMR is a multi-stage optimization with SLAM. — [HaWoR](https://arxiv.org/html/2501.02973v1); [Dyn-HaMR](https://arxiv.org/html/2412.12861v2)
- **Hand-object occlusion (holding objects) [read in full].** On HO3D v2, which contains hand-object occlusion, WiLoR PA-MPJPE is 7.5 mm vs 5.5 mm on FreiHAND. — [WiLoR](https://arxiv.org/html/2409.12259v2)
  - FAH contact head (no object geometry): HOT3D vertex F1 0.80, hand-level flag 0.98. — [FAH](https://arxiv.org/html/2611.07711v1)

### Inferences
- The default WiLoR-mini focal is about 27x the real one. At 848 px width the scaled focal is about 16,560 px, while the real D435 colour focal is about 617 px (my calc from the 69° HFOV). So `pred_cam_t_full` depth is not metric. The existing design that takes palm position from sensor depth is correct. If model translation is used as a fallback, pass `focal_length = f_px·256/848`.
- FAH-L is the most promising drop-in upgrade:
  - Its 2D joints are better aligned (PCK 0.83 vs WiLoR 0.69), it has a built-in causal refiner and handedness memory, and it outputs a palm part map.
  - At 65 fps on a 4070 Ti SUPER it should take at most about 15 ms on a 5090 (my extrapolation; not measured).
  - Its non-commercial weights licence matches WiLoR's (CC-BY-NC-ND), so licensing is no worse.
- Do not expect FAH's 8.9 mm root error from a frontal camera. That figure is HOT3D-specific; keep depth fusion.
- An RGB-D-native WiLoR (AnyHandNet-D) would be ideal, but it is unreleased.

### Gaps
- No third-person, frontal, 0.6–1.2 m benchmark of absolute root error or global-orientation error exists for WiLoR, FAH or HaMeR. HOT3D and EgoStandard are egocentric.
- FAH's root-error definition (absolute vs aligned; which intrinsics) is not explicit in the paper.
- None of these models reports orientation error (global wrist rotation, in degrees).
- No speed numbers on an RTX 5090 were found for any model.
- No calibrated (NLL/ECE/coverage) per-frame uncertainty exists for any real-time hand model.

## 2. Fusing metric depth with monocular hand models (palm median vs model fit vs keypoint-wise depth; D435 noise; filters; presets)

### Takeaway
At 0.6–1.0 m the D435 (848x480, default preset, no post-processing) gives under 5 mm standard deviation and under 1 cm error on table-top scenes. Per-pixel depth noise grows with the square of distance, and surface-normal error is roughly twice that of competing cameras. The temporal filter smears motion, and the default hole filling biases edges toward the background. Neither should be applied to the hand. The best evidence for fusion is AnyHandNet-D (learned fusion, about 1.1 cm STA-MPJPE), which is unreleased. A robust median over palm-mask pixels, followed by a rigid depth alignment of the model's root-relative keypoints, is the practical engineering choice; it rests on inference rather than a head-to-head paper.

### Cited Findings
- **D435 accuracy [read in full].** Rustler, Volprecht, Hoffmann (IEEE Access 2025) tested the D435 at 848x480@30, Default preset, without post-processing. — [arXiv 2501.07421](https://arxiv.org/html/2501.07421v2)
  - Standard deviation under 0.5 cm up to 100 cm for all cameras; beyond 100 cm the D435 "starts losing precision".
  - Bias under 2 cm up to 175 cm.
  - Normal-angle error under about 0.2 rad (~10°) up to 80 cm, with RealSense devices showing about twice the error of the others.
  - Table-top up to 1 m: error "under 1 cm in all of the tested scenarios".
  - Recommended for ranges up to about 90–100 cm. Presets other than Default were not tested.
- **D435 specs [read in full].** Ideal range 0.3–3 m, "<2% at 2 m", depth FOV 87°×58°, RGB FOV 69°×42°. — [arXiv 2501.07421](https://arxiv.org/html/2501.07421v2)
- **Stereo error model [abstract only, forum citing Intel's tuning whitepaper].** Depth RMS (mm) = Z(mm)² × subpixel RMS / (focal_px × baseline_mm). The original whitepaper could not be opened because dev.intelrealsense.com failed DNS. — [Intel community](https://community.intel.com/t5/Items-with-no-label/D435-accuracy/m-p/607374)
- **Older-generation reference (R200) [read in full].** Disparity RMS 0.08 px; 2.1 mm RMS at 1 m and 8.0 mm at 2 m. Errors are roughly constant in disparity space. — [Keselman et al. 2017](https://arxiv.org/pdf/1705.05548)
- **librealsense post-processing filters [read in full].** — [librealsense post-processing](https://github.com/IntelRealSense/librealsense/blob/master/doc/post-processing-filters.md)
  - Recommended order: decimation → depth2disparity → spatial → temporal → disparity2depth → hole filling.
  - Temporal filter defaults: α 0.4, δ 20, persistency 3. It "may introduce visible blurring/smearing artifacts" and is "best-suited for static scenes".
  - Hole-filling default: "farthest from around".
- **Depth under motion [read in full].** — [Intel high-speed whitepaper](https://dev.realsenseai.com/?p=41327)
  - The D435 global-shutter depth showed minimal artifacts at about 4 m/s at 1 m.
  - With the projector on, blur of the dot pattern is smaller than the object's blur.
  - Exposure is 0.24 ms at 500 lux and 1.3 ms at 100 lux.
- **Practical deprojection rules from a D435i hand system [read in full].** — [Chiche et al. arXiv 2603.11383](https://arxiv.org/html/2603.11383)
  - Valid depth range 0.1–5.0 m.
  - Substitute the partner landmark's depth when one gripper landmark lacks depth.
  - Reject the hand if fewer than 50% of its 21 landmarks have valid depth.
  - Reflective packaging causes depth noise.
- **Small-window sampling [read in full].** da Silva et al. use a 5x5 px median window for wrist depth. — [arXiv 2508.14994](https://arxiv.org/html/2508.14994)
- **Learned fusion and estimated depth [read in full].** — [AnyHand](https://arxiv.org/html/2603.25726v3)
  - On HO-3D, learned RGB-D fusion lowers STA-MPJPE from 1.87 cm (Keypoint-Fusion) to 1.09 cm.
  - Using MoGe-2 *estimated* depth at evaluation gives 1.06 cm, so on that benchmark a monocular metric-depth model was as good as sensor depth.
- **Ensembles and depth [read in full].** In ensemble 6D pose UQ, depth improved position calibration on YCB-V (UCS 33.6% → 44.3%) but not on T-LESS (65.2% → 57.6%). — [arXiv 2403.07741](https://arxiv.org/html/2403.07741v2)

### Inferences
- **Per-pixel depth noise (my calc).** With HFOV ~87° at 848 px, f ≈ 447 px; B ≈ 50 mm; assume 0.1 px subpixel RMS. Then σz ≈ 1.6 mm at 0.6 m, 4.5 mm at 1.0 m and 6.4 mm at 1.2 m. A median over about 100 palm pixels cuts random noise well below 1 mm. The remaining error is dominated by bias:
  - mixed or flying pixels at hand edges;
  - depth-to-colour misregistration;
  - the palm surface lying in front of the MANO palm centroid by about half the palm thickness (~1–1.5 cm).
- **Recommended fusion.** Each step is reasoned, not benchmarked:
  1. Align depth to colour, with no temporal filter, no hole filling and decimation off.
  2. Take the palm mask (FAH part map label 1, or the WiLoR mesh palm vertices projected into the image), eroded by 2–3 px.
  3. Compute a robust median plus MAD of depth, rejecting pixels more than 3 MAD away or more than 3 cm from the model-predicted depth.
  4. Estimate a single translation offset t that aligns the model's root-relative 3D keypoints to depth. Use only visible, inlier keypoints: sample 3x3 medians at the projected 2D joints, apply a Huber loss, and correct for the finger and palm surface offset.
  5. Report the MAD, the inlier ratio and the alignment residual as per-frame uncertainty features (see Q4).
- **MANO fitting to the depth point cloud with ICP** has no real-time benchmark in this literature set. It would add complexity, and gains beyond the rigid offset are unproven. Keep it as an offline evaluation tool.
- **Preset.** The High Accuracy preset rejects more uncertain pixels and so lowers the fill rate on thin fingers. Default or "Hand" presets favour density. This is untested in the papers read, so evaluate it with the protocol in Q10.

### Gaps
- No paper reports D435 depth error specifically on hands or hand edges (mixed pixels) at 0.6–1.2 m.
- No head-to-head comparison of palm-median, keypoint-wise depth and MANO-to-depth fit was found.
- Intel's tuning/BKM whitepaper (exact subpixel RMS for the D435 at 848x480) could not be opened.
- Ahn et al.'s D435 noise model PDF was blocked (Box redirect).

## 3. Orientation robustness (hand-frame definitions, swing–twist, SO(3) filtering, outlier rejection)

### Takeaway
Several 2026 robot-learning papers converge on a thumb-MCP/index-MCP frame for parallel grippers (HumanEgo, ForceBand, Chiche et al.). It is justified qualitatively: it avoids the raw-wrist misalignment and does not degenerate at pinch. No paper gives a quantitative comparison of frame definitions. Gating on angular change, sign consistency and EMA/SLERP on axes are the documented anti-flip tools. Swing–twist separation is standard practice but has no hand-teleop robustness study.

### Cited Findings
- **HumanEgo frame [partial, ~78%].** — [HumanEgo arXiv 2605.24934](https://arxiv.org/html/2605.24934)
  - Position: midpoint of the thumb tip and index tip.
  - Axes: x = norm(index_MCP − thumb_MCP); y = wrist→MCP-midpoint, orthogonalized against x; z = x × y.
  - It rejects the raw wrist frame as "misaligned with the thumb–index action axis", and the wrist→fingertip-midpoint frame as "degenerate at the moment of grasp".
  - Filtering: confidence below 0.8 dropped; gaps of 10 frames or fewer filled by linear interpolation/SLERP; Savitzky–Golay (window 21, order 2; non-causal); EMA α = 0.15 on the x and y axes; Gram–Schmidt plus sign consistency to stop 180° flips.
  - The tracker is Aria MPS stereo. Monocular substitutes "drop real-world success sharply" (no numbers given).
- **ForceBand [partial].** Uses the same thumb/index-midpoint position, an MCP-based Gram–Schmidt frame and normalized thumb–index aperture, from Aria MPS keypoints. — [ForceBand arXiv 2606.26093](https://arxiv.org/html/2606.26093)
- **Hand shadowing with a D435i [read in full].** — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
  - Axes: e1 = norm(index_MCP − thumb_MCP); d = norm(sum of the unit MCP→tip vectors of thumb and index); e3 = norm(e1 × d); e2 = e3 × e1.
  - The vectors are normalized before averaging so that depth-noise length differences do not bias the frame.
  - Filtering: 2D landmark EMA α 0.8 and joint-space EMA 0.5. This reduces RMS jerk by 57–68%, giving 4.5 mm position jitter and 2.3° orientation jitter.
  - Mean orientation error was 163.4° because the 5-DoF arm sacrifices orientation.
- **Gating in vision teleop [read in full].**
  - da Silva et al. 2026 accept landmark updates only if displacement ≤ 0.40 m, velocity ≤ 1.5 m/s and angular change ≤ 30°; otherwise they hold the previous value. EMA α 0.3–0.5. Gripper roll comes from the palm normal. — [arXiv 2607.17323](https://arxiv.org/html/2607.17323)
  - da Silva 2025 rejects jumps over 25 cm per frame. — [arXiv 2508.14994](https://arxiv.org/html/2508.14994)
- **Orientation as the weak point [read in full].** TeleOpBench attributes vision teleop's low success (about 42% real vs 83–99% for other modalities; averages computed from its tables) to "low frame-rate, coarse wrist-orientation estimates, and occlusion". — [TeleOpBench](https://arxiv.org/html/2505.12748)
- **Swing–twist practice [abstract only].** Swing–twist is a standard decomposition. — [Clifford algebra treatment, arXiv 1506.05481](https://arxiv.org/pdf/1506.05481)
  - An avatar robot extracts the twist of the wrist rotation and distributes it to the forearm with α_e = 0.4. — [arXiv 2303.02546](https://arxiv.org/pdf/2303.02546)
- **Representation affects uncertainty calibration [read in full].** Orientation UCS was 90.5% for Rodrigues vs 76.7% for quaternion on T-LESS. — [arXiv 2403.07741](https://arxiv.org/html/2403.07741v2)

### Inferences
- **Recommended frame for a parallel gripper:**
  - Approach axis a = wrist → mean(index_MCP, middle_MCP).
  - Jaw axis j = index_MCP − thumb_MCP, orthogonalized against a.
  - Use the model's root-relative 3D joints (from WiLoR/FAH), not depth-deprojected joints, for the rotation. Depth noise at 1 m (4–6 mm per pixel) over a 2–4 cm MCP baseline would cause degree-scale wobble, around 8° for 5 mm over 35 mm (my calc).
  - Use depth only for translation.
  - The palm normal (cross product of the MCP spread and the approach axis) equals the third axis.
- **Swing–twist decomposition about the approach axis.**
  - Pointing (swing) usually comes from wrist flexion/deviation plus forearm pointing and is visible.
  - Twist (roll about the approach axis) is the component that degenerates when the hand is end-on or edge-on to the camera.
  - Filter and gate swing and twist separately, with heavier filtering and lower confidence on twist when the palm normal is near perpendicular to the camera ray. Optionally clamp twist rate.
- **SO(3) filter design.**
  - Run a One-Euro filter on the rotation-vector increment log(R_prev⁻¹ R_meas) in the tangent space, update by exponential map, and set the speed term from angular velocity.
  - Alternatively, use an error-state Kalman filter on SO(3) with constant angular-velocity dynamics.
  - Gate innovations with an angle threshold of about 25–30° per frame at 30 fps (≈ 750–900°/s). This is consistent with da Silva's 30° gate.
  - Better still, use a chi-square NIS gate scaled by per-frame uncertainty (Q4).
  - Keep sign consistency (choose the quaternion hemisphere; prevent 180° jaw-axis swaps).
- **Expected effect on the ~13 jumps >20° per 40 s.** Most should be caught by the NIS/angle gate plus hold-last-good with covariance inflation. Verify with the protocol in Q10.

### Gaps
- No quantitative comparison of hand-frame definitions (MCP frame vs palm-plane fit vs MANO global orientation) for jitter or flip rate was found.
- The user-cited "hand-shadowing papers" argument was found only in Chiche et al., HumanEgo and ForceBand, all of them qualitative.
- No published One-Euro-on-SO(3) evaluation for hands was found.

## 4. Uncertainty: calibrated per-frame covariance and its uses in teleop / learning

### Takeaway
No real-time hand estimator outputs calibrated uncertainty. The best hand-specific learned head reaches only Pearson ρ ≈ 0.57–0.60 with error and reports no NLL or coverage. Ensembles are often miscalibrated for translation, and heatmap confidences are "poorly calibrated". Render/consistency checks (MaskVal) beat ensembles for 6D pose. A pragmatic per-frame covariance should combine depth-consistency residuals, 2D–3D reprojection consistency, detector score and filter innovation statistics. It should then be recalibrated post hoc (variance scaling or conformal quantiles) against leader-arm ground truth. In SPIRIT, uncertainty drives a binary authority switch.

### Cited Findings
- **Correlation-aware head [read in full].** AUSE 42.2 vs 54.6 (diagonal) on FreiHAND. ρ is 0.569 and 0.600 (FreiHAND, HO3Dv2). AMVUR's ρ is 0.127. No NLL, ECE or runtime is reported. — [arXiv 2509.01242](https://arxiv.org/html/2509.01242)
- **Heatmap confidence calibration [abstract only].** Heatmap-max confidences are "poorly calibrated". A post-hoc CCNet gives up to +1.4% AP and −1.0 mm in downstream mesh error. — [Gu, Chen, Yao arXiv 2311.17105](https://arxiv.org/abs/2311.17105)
- **Deep ensembles for 6D pose [read in full].** — [arXiv 2403.07741](https://arxiv.org/html/2403.07741v2)
  - Setup: N = 10 SurfEmb.
  - Orientation UCS: 88.5% / 80.6% (T-LESS / YCB-V, unrefined), falling to 79.6% / 69.3% after refinement.
  - Position UCS: only 33.6–65.2%.
  - Runtime: "high computational and memory costs".
- **MaskVal [abstract only].** Render-vs-segmentation consistency "significantly outperforms a state-of-the-art ensemble method". — [arXiv 2409.03556](https://arxiv.org/abs/2409.03556)
- **Conformal keypoints → pose [abstract only].** Conformal keypoint prediction sets are propagated to a pose uncertainty set with guaranteed coverage. — [Yang & Pavone, CVPR 2023, arXiv 2303.12246](https://arxiv.org/abs/2303.12246)
- **Conformal calibration in video [abstract only].** On video 3D human pose, conformal calibration reaches about 88% ± 3% empirical coverage at a 90% target. Video frames are not exchangeable, and the authors bound the coverage gap. — [CUPS, ICML 2025, arXiv 2412.10431](https://arxiv.org/abs/2412.10431)
- **SPIRIT, uncertainty use in teleop [partial, ~75%].** Lee, Balachandran et al. (DLR) model object-pose uncertainty with a GP/NTK covariance, sampling-free. — [arXiv 2603.05111](https://arxiv.org/html/2603.05111)
  - Calibration is reported only as test NLL.
  - Control: if trace(Σ) > β (β set from validation data), virtual fixtures are switched off and the operator teleoperates by haptics alone; otherwise shared control.
  - User study, N = 15: success 100% vs 40% for vanilla virtual fixtures under injected failures; time 61.86 s vs 160.46 s; SUS 71.33 vs 51.00.
  - The uncertainty concerns the object pose, not the operator's hand.
- **arXiv 2606.06627 is mis-cited [read in full].** It is not a label-noise-aware BC paper; it is Li et al., "What Matters When Cotraining Robot Manipulation Policies on Everyday Human Videos?". — [arXiv 2606.06627](https://arxiv.org/html/2606.06627)
  - Adding Gaussian hand-label noise (σ fit to the TriHands-vs-HaWoR error) lowers success from 48.3% to 30.0% (0.5x) and 20.0% (1.0x).
  - Triangulated hands reach 41.5% vs 24.7% for monocular HaWoR.
  - It uses no per-sample uncertainty weighting.
- **FAH uncertainty outputs [read in full].** FAH outputs log-variances only for camera motion (uncalibrated) and contact probabilities. — [FAH](https://arxiv.org/html/2611.07711v1)

### Inferences
- **Recommended per-frame uncertainty vector u_t:**
  - (a) Depth: palm-depth MAD and inlier fraction, plus the residual between model-predicted and sensor depth at visible joints.
  - (b) Reprojection: disagreement between the model's 2D keypoints and the projection of its 3D joints (FAH argues these agree better when 3D joints are predicted directly).
  - (c) Detector and handedness scores, and the handedness-flip flag.
  - (d) Frame-to-frame Mahalanobis innovation from the Kalman/SO(3) filter.
  - (e) Viewpoint: angle between the palm normal and the camera ray (end-on or edge-on hands are hard).
  - (f) Optional test-time augmentation: flip, or ±small scale/shift of the crop, batched with the two hands. This costs about one extra ViT pass, and its spread approximates epistemic error.
- **Map u_t to covariance and recalibrate.** Map u_t to a diagonal covariance (translation 3, rotation 3 in the tangent space, aperture 1) with a small regression fitted on leader-arm ground-truth data. Then recalibrate by global variance scaling and check NEES/NIS. Use split-conformal quantiles to get per-dimension intervals at 90/95% coverage, and report empirical coverage.
- **Consumption downstream:**
  - The learned assistance layer can weight imitation losses by 1/σ² (heteroscedastic BC). Note that 2606.06627 shows label noise strongly hurts transfer, which supports down-weighting noisy frames.
  - The teleop layer can use SPIRIT-style thresholds, or continuous gain scheduling: reduce the command gain and hold orientation when σ_rot is high.

### Gaps
- No paper evaluates calibrated per-frame uncertainty for camera-space hand root and orientation in real time.
- No quantitative uncertainty-weighted imitation-learning result specific to vision-tracked teleop demonstrations was found.
- The "label-noise-aware BC 2606.06627" reference provided does not match its content.

## 5. Filtering vs latency, and motion prediction to compensate 100–300 ms

### Takeaway
Onset latency at or above 250 ms significantly degrades mimicry teleop, and operators cannot adapt to it; they can adapt to a slow robot. The observed 0.2–0.3 s is therefore squarely in the harmful range. Prediction recovers only part of the lag. Even a learned predictor's error is about 42–47% of the motion over a 50 ms horizon, and errors peak at direction reversals. Reduce latency first, and use prediction for at most about 50–100 ms. Prefer gain reduction or slowing to long-horizon extrapolation.

### Cited Findings
- **Rakita, Mutlu, Gleicher (HRI 2020) [read in full].** Mimicry control (Vive → Sawyer). End-to-end latency was measured with a Vive tracker on the robot end effector: base about 90 ms. — [PDF](https://par.nsf.gov/servlets/purl/10172199)
  - Conditions: total latency 250 / 500 / 750 ms, plus matched slowness conditions; 21 participants.
  - Onset latency significantly degraded performance and fluency, trust and predictability on all tasks.
  - No participant completed the toy task within 1 minute at 500 or 750 ms.
  - Slowness did not significantly degrade performance; tracing accuracy actually trended better when the robot was slower.
  - The paper cites 250 ms as the onset of degradation found in prior work.
- **ExtremControl, added delay [partial, ~87%].** Adding 50 → 200 ms delay dropped ping-pong return success from 80% to 20% and raised cube-stacking time from 7.6 s to 10.1 s. — [arXiv 2602.11321](https://arxiv.org/html/2602.11321)
- **N-euro predictor (Shao et al., IMWUT 2023) [read in full].** — [PDF](https://cave.cs.columbia.edu/Statics/publications/pdfs/Shao_Mob23.pdf)
  - Framing: smoothing filters (including One-Euro) trade jitter for lag, and One-Euro "does not make predictions and cannot handle scenarios with high initial system lag".
  - Model: 300 ms observation window, 50 ms prediction horizon, 1.2k parameters, under 1 ms per call.
  - Against a tuned double-exponential predictor: −36% prediction error and +42% smoothness.
  - Classical filters are comparable at low speed. Errors are largest at direction changes.
  - Error as a percentage of the 50 ms displacement: head 42% (N-euro) vs 46% (double exponential); cursor 47%; boxing 60%.
  - MediaPipe palm centre at 40 fps: 1.1 cm error at 50 ms ahead for waving/drinking, 27.6 cm for boxing.
  - User study, n = 34: users preferred lower lag even with slightly more jitter.
- **FAH's documented causal filter settings [read in full].** One-Euro with 12 Hz min cutoff and β = 1 for 3D; 30 Hz and β = 0.05 per px/s for 2D. — [FAH](https://arxiv.org/html/2611.07711v1)
- **Spatial motion scaling [read in full].** With delays of 100 / 250 / 400 ms on a dVRK (20 participants), personalized sub-unity scaling reduced overshoot by 0.035 / 0.068 / 0.122. The sim-to-real benefits were smaller, and endpoint accuracy got worse at 250 ms. The authors argue for spatial scaling over temporal correction but do not test prediction. — [Jiang & Chua arXiv 2608.08200](https://arxiv.org/html/2608.08200)
- **Prescient teleoperation [abstract only].** Learned command prediction under stochastic delays up to 2 s. — [Penco, Mouret, Ivaldi arXiv 2107.01281](https://arxiv.org/abs/2107.01281)
- **Hand-tracking latency from rest vs in motion [read in full].** Quest Pro hand tracking showed 177.4 ± 78.0 ms latency from rest vs 27.8 ± 13.7 ms during ongoing motion, and it sometimes leads because of internal prediction. — [Godden & Pan arXiv 2406.04491](https://arxiv.org/html/2406.04491v1)
- **Lag in vision teleop shows up at reversals [read in full].** da Silva 2026: the largest deviations occur at rapid direction reversals, "lag rather than drift"; overall RMSE 59 mm against OptiTrack. — [arXiv 2607.17323](https://arxiv.org/html/2607.17323)
  - da Silva 2025: position error 0.07 m, growing with wrist velocity. — [arXiv 2508.14994](https://arxiv.org/html/2508.14994)
- **Unopened source.** "So Predictable!" (UIST 2021) returned ACM 403. The snippet claims 0.80 / 0.85 / 3.15 cm RMSE at 100 ms ahead, unverified. — [ACM](https://dl.acm.org/doi/fullHtml/10.1145/3472749.3474753)

### Inferences
- **Latency budget for the current system (my reconstruction, about 200–300 ms):**
  - Camera age ~90 ms (matches Intel's 95 ms measured at 30 fps).
  - Processing 42 ms.
  - Waiting for the 16–20 fps loop: average ~25–30 ms.
  - One-Euro lag at low speed: tens of ms. With min cutoff f_c, the steady-state lag is about 1/(2π f_c), i.e. ~160 ms at 1 Hz and ~16 ms at 10 Hz. This is first-order low-pass theory, my calc.
  - Robot closed-loop tracking: tens of ms (ExtremControl measured 46 ms for its PD loop).
  - CAN/USB and IPC.
- **Prediction recommendation.**
  - Use a constant-velocity Kalman filter (or the double-exponential predictor) with a horizon equal to the *measured* residual latency, capped at about 60–100 ms.
  - Blend the predicted horizon down when speed is low, the uncertainty is high, or acceleration reversal is detected. This avoids overshoot at the reversals where all predictors fail (N-euro, da Silva).
  - Learned predictors (N-euro style) give about 36% further error reduction at high speed, but they need in-domain training data. That data can be collected with the leader arm (Q10).
- **Lower the One-Euro min cutoff only on degrees of freedom that need it.** Do not exceed the FAH-validated setting (12 Hz, β = 1) for position when using prediction, because heavy smoothing is itself lag.

### Gaps
- No study was found that measures how much predictive compensation recovers task performance for vision-based hand teleop at 100–300 ms (with success or overshoot metrics).
- The UIST 2021 hand-trajectory prediction paper could not be opened.

## 6. System latency reduction (D435i latency, async inference, TensorRT/fp16, batching, skip-detector tracking, 60 fps, command interpolation, measured teleop latencies)

### Takeaway
Two levers have measured backing:
- Switching the D435 from 30 to 60 fps roughly halves camera-to-app latency (95 → 47 ms, Intel measurement).
- Moving from a slow fp32 PyTorch model to a TensorRT FP16 pipeline (FAH: 65 fps for ViT-L including the detector) cuts processing several-fold.

Together with an asynchronous "latest-frame" pipeline (queue size 1), skipping the detector on tracked frames, and high-rate interpolated or velocity-feedforward commands to the arm, about 100–130 ms photon-to-motion is a realistic target. That target is my estimate, not a measured result.

### Cited Findings
- **D435 latency by frame rate [read in full].** — [Intel high-speed whitepaper](https://dev.realsenseai.com/?p=41327)
  - Measured with rs-latency-tool (Win10, including display and USB, so an upper bound) at 848x100: 15 fps 127 ms, 30 fps 95 ms, 60 fps 47 ms, 90 fps 39 ms, 400 fps 25 ms.
  - The ASIC has no full-frame buffer (~100 lines); the worst case is "a little over a single frame time".
  - 848x480 is supported at 60 and 90 fps.
- **librealsense buffering [read in full].** Latency is dominated by system buffering. Use queue capacity 1 (depth) or 2 (depth + colour). The pipeline's internal queue is fixed at 1 and returns the most recent frameset. — [librealsense wiki](https://github.com/IntelRealSense/librealsense/wiki/Frame-Buffering-Management-in-RealSense-SDK-2.0)
- **Measuring camera-side latency [abstract only, forum].** FRAME_TIMESTAMP − SENSOR_TIMESTAMP, or TIME_OF_ARRIVAL − FRAME_TIMESTAMP; Global Time is on by default. — [RealSense support](https://support.realsenseai.com/hc/en-us/community/posts/51102543951123/comments/51110167622931)
- **TensorRT FP16 speeds [read in full].** FAH-L 65 fps with fitting, 59 fps in video mode; detector 253 fps. Mesh-stage split: closed-form init 37%, learned fitter 42%, Gauss–Newton 21%. FAH-S without fitting reaches 125 fps. — [FAH](https://arxiv.org/html/2611.07711v1)
- **WiLoR fast mode [read in full].** fp16 + depth pruning: up to 1.6x faster. — [WiLoR README](https://github.com/rolpotamias/WiLoR)
- **WiLoR-mini batching and detector skipping [read in full].** WiLoR-mini batches the hands into one forward pass and offers `predict_with_bboxes` (skip YOLO). — [source](https://github.com/warmshao/WiLoR-mini/blob/main/wilor_mini/pipelines/wilor_hand_pose3d_estimation_pipeline.py)
  - Per hand, it copies the full image and Gaussian-blurs it on CPU when downsampling. This CPU cost is my inference from the code.
- **WiLoR detector speed [read in full].** 138–175 FPS on an RTX 4090. — [WiLoR](https://arxiv.org/html/2409.12259v2)
- **Robot-side latency [partial].** — [ExtremControl](https://arxiv.org/html/2602.11321)
  - The closed-loop robot motion-tracking component was 46 ms of a 54 ms end-to-end budget.
  - Scaled velocity feedforward (η = 0.9) cut about 70 ms of tracking delay.
  - Discrete-time overshoot bound: η ≤ 1 − ω_n Δt/4.
- **Measured teleop latencies.**
  - Rakita base system: ~90 ms (Vive-based). — [Rakita 2020](https://par.nsf.gov/servlets/purl/10172199)
  - XRoboToolkit: mean 82.00 ms; 27 ms (22%) lower than Open-TeleVision on identical hardware [abstract only; numbers from search snippet]. — [arXiv 2508.00097](https://arxiv.org/abs/2508.00097)
  - AnyTeleop: hand pose module ~26–27 ms; 25 Hz detection feeding a 120 Hz motion generator [snippet only]. — [arXiv 2307.04577](https://arxiv.org/pdf/2307.04577)
  - Chiche et al. hand shadowing: 213 ms per frame offline (MediaPipe 23 ms + overlay 110 ms + IK 80 ms). — [arXiv 2603.11383](https://arxiv.org/html/2603.11383)
  - da Silva 2025: control loop "typically at 5 Hz". — [arXiv 2508.14994](https://arxiv.org/html/2508.14994)
- **Exposure and motion blur [read in full].** Short exposure needs light: 0.24 ms at 500 lux. A 33 ms exposure caps the frame rate at 30 fps. — [Intel whitepaper](https://dev.realsenseai.com/?p=41327)

### Inferences
- **Concrete steps, in order of expected payoff (estimates):**
  1. Stream 848x480 colour + depth at 60 fps. The RGB module supports 848x480@60 (not verified here). Disable auto-exposure priority so exposure stays ≤ 10 ms with good lighting. Saves ~45 ms of camera age.
  2. Use three threads: capture (latest-frame, queue 1), GPU inference, and control. Never wait for the loop. Each estimate carries its sensor timestamp, so the filter and predictor know its true age.
  3. Build TensorRT FP16 engines (FAH-L, or WiLoR with fp16), with the two hands in one batch.
  4. Run the detector every N frames, or only when tracking confidence drops. Otherwise derive the next box from the previous keypoints (`predict_with_bboxes`, or FAH track proposals).
  5. Move CPU pre-processing (crop, then blur) onto the GPU.
  6. Send arm commands at a high fixed rate (100–200 Hz), interpolated or extrapolated from the latest timestamped estimate. Add velocity feedforward where the PiPER controller allows it.
- **Two arms.** The 16 fps rate with two hands suggests per-hand serial work, either in the user's code path or in per-hand CPU blur. Batching already happens inside WiLoR-mini's ViT.
- **Expected outcome (estimate):**
  - Camera ~50 ms + inference ~15–25 ms + queueing ~8 ms + robot loop tens of ms gives about 100–130 ms before prediction.
  - A 50 ms prediction horizon brings the effective lag to about 50–80 ms on smooth motion.
  - All of this must be verified with Q10.
- **H200 offload.** It only helps if the network round-trip stays under a few ms. The local 5090 is the right place for the per-frame model; the H200 is for training the uncertainty and prediction models.

### Gaps
- No measured photon-to-motion latency was found for any RGB-D bare-hand teleop system (none of da Silva, TeleOpBench or Chiche measured it).
- The Intel latency table is for 848x100. No 848x480 colour-path latency at 60 fps was found.
- GELLO and ALOHA latency numbers were not retrieved; these papers are not about vision tracking.
- RTX 5090 timings for FAH and WiLoR are unmeasured.

## 7. Camera placement for hand tracking in manipulation teleop

### Takeaway
There is no controlled frontal vs oblique vs overhead study for bare-hand teleop. The best quantitative evidence, from older depth-image hand pose work, shows errors rising sharply once the angle between the camera direction and the hand axis exceeds about 30°, most of all at 75–150°. Edge-on and end-on fingers are a stated weak point even for FAH. D435 depth works best at or below about 1 m.

### Cited Findings
- **Viewpoint vs joint error [partial].** Shuang Li's dissertation (Univ. Hamburg 2021) bins depth-image hand pose error by the angle β between the camera direction and the hand's Y-axis. — [Dissertation PDF](https://ediss.sub.uni-hamburg.de/bitstream/ediss/9564/1/main.pdf)
  - Errors rise noticeably for β in [75°, 150°] because of self-occlusion.
  - Thumb joint error is 0.096 rad in [165°, 180°].
  - The thesis recommends keeping the hand within [0°, 30°].
  - It cites claims that SOTA single-camera hand pose stays under 10 mm "only when the angle between the camera direction and the human hand is less than 30°". This motivated an active-vision camera on a robot arm (IEEE TCYB 2022).
- **Egocentric self-occlusion [abstract only].** Over 20% of egocentric captures are affected by self-occlusion, which can increase SOTA angular error by more than 15°. Top-down views occlude the thumb. — [DeltaDorsal arXiv 2601.15516](https://arxiv.org/html/2601.15516)
- **FAH limitation [read in full].** "Edge-on fingers remain difficult". — [FAH](https://arxiv.org/html/2611.07711v1)
- **Head-mounted D435i [read in full].** 17.1% of lab frames had no detection, and thumb/index detection fails at some hand orientations. — [Chiche et al.](https://arxiv.org/html/2603.11383)
- **D435 range [read in full].** Recommended up to ~90–100 cm. Precision degrades beyond 100 cm, and normal-angle error is under ~10° only up to 80 cm. — [Rustler et al.](https://arxiv.org/html/2501.07421v2)
- **FOVs [read in full].** D435 depth 87°×58°, RGB 69°×42°. — [Rustler et al.](https://arxiv.org/html/2501.07421v2)
- **Multi-view is the usual fix [read in full].** Triangulated hands give 41.5% policy success vs 24.7% for monocular. — [arXiv 2606.06627](https://arxiv.org/html/2606.06627)

### Inferences
- **Recommended placement.**
  - Place the camera in front of and above the operator, pitched down about 30–45°, at 0.6–0.9 m from the hands' working volume.
  - Rationale: a grasping hand's palm faces down or forward and the fingers point away from the operator. A level frontal camera sees the fingers end-on, which is the worst case. An elevated oblique view brings the dorsum and palm normal closer to the camera axis, staying within the ~30° guideline more often, while keeping D435 depth in its good range.
  - The IMU tilt already measured lets you express everything in a gravity-aligned frame.
- **Portrait mounting.** It trades horizontal FOV (needed for two hands and shoulders) for vertical FOV. Use it only if two-hand spacing fits within 42° (RGB vertical FOV in portrait) at the working distance. At 0.8 m, 42° covers about 0.61 m and 69° covers about 1.1 m (my calc).
- **IR stream.** The left IR imager is pixel-aligned with depth and has a wider FOV than RGB. It is monochrome with projector dots, unless the emitter is toggled on alternate frames, which halves the effective rate. It is not a good primary input for RGB-trained hand models without fine-tuning.
- **Choose placement empirically.** Use the evaluation protocol (Q10) to compare two or three candidate placements on dropout rate, flip rate and error vs the leader arm.

### Gaps
- No modern (2024–2026) quantitative per-viewpoint error analysis for RGB hand models (WiLoR, FAH) was found.
- No study of portrait vs landscape mounting or IR-stream input for hand tracking was found.

## 8. Arm/forearm estimation as a stable approach-axis signal

### Takeaway
Evidence on single-camera arm accuracy is weak. MediaPipe elbow-angle errors are about 10–31° RMSE in clinical validations. No paper shows that forearm direction is more reliable than the hand-model orientation. RTMW gives stronger 2D whole-body keypoints, and RTMW3D is available. Depth-lifting 2D elbow and wrist keypoints is the most direct way to get a metric forearm axis.

### Cited Findings
- **RTMW [read in full].** — [RTMW arXiv 2407.08634](https://arxiv.org/html/2407.08634v1)
  - COCO-WholeBody AP (whole / body / hand): RTMW-l 384x288 70.1 / 76.1 / 66.3; RTMW-m 256x192 58.0 / 67.6 / 49.1.
  - CPU latency: RTMW-l 35.3 ms (256x192) and 47.6 ms (384x288).
  - RTMW3D-l H3WB MPJPE 0.056 vs JointFormer 0.088.
- **2D hand accuracy across models [read in full].** RTMW-l hand 2D PCK@0.1 is 0.68, about equal to WiLoR's 0.69, with the best overlap recall (0.94). — [FAH](https://arxiv.org/html/2611.07711v1)
- **MediaPipe elbow-angle accuracy [abstract only].**
  - Elbow flexion RMSE about 24–31° across three viewpoints vs optoelectronic mocap. — [PMC13667498](https://pmc.ncbi.nlm.nih.gov/articles/PMC13667498/)
  - Right elbow ~13°, left ~20°, wrist ~10° RMSE. — [MDPI Appl. Sci. 16(3):1202](https://www.mdpi.com/2076-3417/16/3/1202)
- **MediaPipe Pose + depth in teleop [read in full].**
  - Wrist from MediaPipe Pose with depth back-projection: 0.07 m mean error (including robot lag). — [da Silva 2025](https://arxiv.org/html/2508.14994)
  - MediaPipe Pose (33) + Hands (21): 59 mm RMSE. — [da Silva 2026](https://arxiv.org/html/2607.17323)
- **Swing–twist distribution [abstract only].** An avatar robot distributes wrist twist to the forearm (α_e = 0.4), which indicates that forearm roll and hand roll are coupled but not equal. — [arXiv 2303.02546](https://arxiv.org/pdf/2303.02546)
- **Forearm vs palm rotation [partial].** Li's dissertation notes "the rotation of the human forearm is not consistent with the rotation of the hand palm". — [Hamburg dissertation](https://ediss.sub.uni-hamburg.de/bitstream/ediss/9564/1/main.pdf)

### Inferences
- **Use the forearm as a prior or regularizer, not a replacement.** Compute the forearm axis as elbow → wrist, deprojected with sensor depth (median over a small disc, with outlier rejection).
  - It constrains the approach direction (swing) when the hand estimate is uncertain, for example when the hand is end-on.
  - It says nothing about wrist flexion or deviation, and it cannot provide roll, since forearm roll ≠ palm roll.
  - Fuse it in the SO(3) filter as a weak measurement on the swing component, with a variance that grows with the wrist flexion angle the hand model estimates.
- **Shoulder and elbow for workspace mapping.** RTMW (via MMPose, run on GPU) is a better 2D source than MediaPipe. It runs on the same frame and can share the person crop. Its latency on a 5090 was not measured.

### Gaps
- No camera-space (mm) accuracy for elbow and wrist from MediaPipe, RTMW, SMPLer-X, 4DHumans or WHAM with RGB-D at 0.6–1.2 m was found.
- No head-to-head of forearm direction vs hand-model orientation stability was found.
- SMPLer-X, 4DHumans, WHAM and TRAM were not opened in this session; they are mostly offline or world-frame methods.

## 9. "Estimate everything from the RGB-D stream": task quantities and what is unobservable

### Takeaway
From the same operator-facing stream, several quantities can be estimated causally:
- hand-object contact (FAH, without object geometry, hand-level F1 about 0.98 on HOT3D);
- gripper aperture (thumb–index distance);
- object-in-hand pose, with FoundationPose-style RGB-D tracking at about 32 Hz once initialized (it fails under heavy occlusion), or hand-joint-assisted RGB methods (ComPose, apparently non-causal).

Forces, and the rotation of a symmetric object about its axis, are essentially unobservable from vision. sEMG roughly halves force error relative to vision baselines.

### Cited Findings
- **FAH contact [read in full].** Per-vertex contact (HOT3D F1 0.80, AP 0.85; hand-level flag 0.98; DexYCB F1 0.76) beats HACO zero-shot (0.58/0.66) at 49 fps with parts + contact. Contact-flag hysteresis costs about 1 frame of latency. — [FAH](https://arxiv.org/html/2611.07711v1); [FAH usage](https://github.com/noahcao/FAH/blob/main/docs/usage.md)
- **ComPose [partial, ~94%].** Monocular RGB with SAM3 masks and a SAM3D-Object initial mesh. A weighted Procrustes over 21 learned joint weights is blended with the object estimate. — [arXiv 2605.23523](https://arxiv.org/html/2605.23523)
  - DexYCB RRE / RTE / ARE / ATE: 1.5 / 0.6 / 19.5 / 3.0, vs FoundPose 55.0 / 4.9 / 66.5 / 6.2 and MegaPose 46.1 / 2.1 / 62.6 / 5.0.
  - Ablation ARE: hand-only 30.65, object-only 35.02, fused 19.88–23.72.
  - It uses sliding windows and post-hoc smoothing, so it is not causal (my inference). No code; paper licence CC BY-NC-ND.
- **FoundationPose [read in full].** — [arXiv 2312.08344](https://arxiv.org/html/2312.08344)
  - Tracking runs at about 32 Hz on an RTX 3090; initialization takes about 1.3 s per object.
  - YCBInEOAT ADD-S / ADD AUC: 96.42 / 93.09.
  - It needs external 2D detection and fails with textureless objects under severe occlusion. It has no explicit symmetry handling and reports ADD-S.
- **FoundationPose during grasping [abstract only].** "visual tracking alone can yield inaccurate results or fail to track the object". — [visuo-tactile arXiv 2503.19893](https://arxiv.org/html/2503.19893v1)
- **ForceBand [partial].** sEMG "roughly halves" force error vs vision baselines. Ring-finger contact PR-AUC is 0.763 (sEMG) vs 0.398 (vision FEEL). — [arXiv 2606.26093](https://arxiv.org/html/2606.26093)
- **FAH contact limitations [read in full].** Contact without object geometry is ambiguous, and most contact vertices are hidden on 96% of HOT3D contact hands. — [FAH](https://arxiv.org/html/2611.07711v1)
- **Hand-tracking noise and learning [read in full].** Hand-tracking noise reduces policy transfer: 48.3% → 20.0% success at 1x noise. — [arXiv 2606.06627](https://arxiv.org/html/2606.06627)

### Inferences
- **Causal, real-time candidates on this hardware.** Each is listed with the evidence behind it.
  - **Aperture.** Normalized thumb–index tip distance (all three gripper papers use it) plus FAH contact. These give a grasp/release phase signal with about 1 frame of hysteresis.
  - **Approach axis.** Hand MCP frame fused with the forearm (Q3, Q8).
  - **Object axis (cylinder).**
    - With a mesh or CAD model: FoundationPose tracking on depth, with the hand masked out using FAH instance masks. Expect dropouts under full-hand occlusion.
    - Without a model: fit a cylinder by RANSAC on depth points inside the object mask (SAM-type mask minus the hand mask). This is my suggestion, not benchmarked.
    - Use ComPose-style hand-joint cues as a rotation prior.
  - **Grasp type and phase.** These can be derived from the contact vertices and finger openness. No benchmark for causal grasp-type classification was read.
- **Unobservable or poorly observable quantities:**
  - rotation of a symmetric part about its own axis (ADD-S-type metrics hide it, and nothing in the image constrains it);
  - grip and contact forces and finger torques (ForceBand);
  - hidden contact on the palm side away from the camera (the 96% occluded-contact figure).
  - These should come from the robot side (gripper current, F/T sensor) or be left to the assistance layer. Do not infer them from vision.

### Gaps
- No causal, real-time evaluation of FoundationPose or ComPose under human-hand grasp occlusion on third-person RGB-D was found.
- HOLD and EasyHOI were not opened; both are offline reconstruction methods.
- No grasp-type classifier latency or accuracy for live third-person video was read.

## 10. Recommended pipeline, expected accuracy/latency, and measurement protocol

### Takeaway
Recommended pipeline:
- 60 fps D435i streaming with latest-frame threading;
- a TensorRT FP16 hand model (FAH-L, or WiLoR fp16 with the corrected focal and detector skipping);
- sensor-depth translation from a robust palm-mask median, plus a rigid keypoint-depth alignment;
- an MCP-based hand frame with swing–twist split;
- an SO(3) error-state filter with NIS gating;
- a short-horizon (≤ 60–100 ms) constant-velocity prediction;
- an empirically recalibrated per-frame covariance;
- high-rate interpolated or velocity-feedforward arm commands.

Use the PiPER leader arm held by the operator as 6-DoF ground truth. Report bias, jitter, lag (cross-correlation plus step-onset), dropout and covariance calibration (NEES/coverage).

### Cited Findings
- **Robot-as-ground-truth precedents.**
  - An industrial robot (repeatability < 0.2 mm) holding a reference pen: Leap Motion deviation < 0.2 mm static and ~1.2 mm dynamic [abstract only]. — [Weichert et al., Sensors 2013](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC3690061/)
  - A robot-mounted replica hand with sinusoidal motion: latency from phase difference, reported separately from rest (177.4 ms) and in motion (27.8 ms); position checked against Vicon over 30 static points [read in full]. — [Godden & Pan](https://arxiv.org/html/2406.04491v1)
- **Latency by signal alignment.**
  - Optical-flow 1D signals of the human hand and robot hand, with latency taken as the offset that maximizes alignment [partial]. — [ExtremControl](https://arxiv.org/html/2602.11321)
  - Cross-convolution between commanded and measured gripper width [snippet only]. — [UMI arXiv 2402.10329](https://arxiv.org/pdf/2402.10329)
  - End-to-end latency from a Vive tracker on the robot end effector [read in full]. — [Rakita 2020](https://par.nsf.gov/servlets/purl/10172199)
- **Jitter metrics.** Jitter as mm/frame² acceleration and jitter error. — [FAH](https://arxiv.org/html/2611.07711v1)
  - Position jitter 4.5 mm and orientation jitter 2.3° for an EMA pipeline. — [Chiche et al.](https://arxiv.org/html/2603.11383)
- **Calibration metrics.**
  - UCS, a reliability-curve area. — [arXiv 2403.07741](https://arxiv.org/html/2403.07741v2)
  - Empirical coverage at α = 0.1, with a non-exchangeability caveat for video. — [CUPS](https://arxiv.org/abs/2412.10431)
  - NLL, as in SPIRIT. — [SPIRIT](https://arxiv.org/html/2603.05111)
- **Camera timestamps.** Camera-side latency can be logged from frame metadata; Global Time is on by default [abstract only, forum]. — [RealSense support](https://support.realsenseai.com/hc/en-us/community/posts/51102543951123/comments/51110167622931)

### Inferences
- **Recommended pipeline (each step points to its evidence in Q1–Q9):**
  1. **Capture.** D435i colour + depth at 848x480@60. Use fixed exposure ≤ 8–10 ms with adequate light. Depth aligned to colour. Emitter on. No temporal filter and no hole filling. Queue size 1 in a dedicated thread. Timestamp every frame and log metadata.
  2. **Hand model.**
     - Option A: FAH-L, TensorRT FP16, video mode, with true intrinsics K. Use its instance masks and palm part map.
     - Option B: WiLoR fp16 on CUDA, with `focal_length = f·256/848`, the detector run every 5–10 frames or on low confidence, and `predict_with_bboxes` otherwise.
     - Pick between A and B with the protocol below. The licences are similar (non-commercial weights for both).
  3. **Translation.** Palm-mask depth median with MAD and inlier gating, then a robust rigid offset of the model's root-relative keypoints to sensor depth at visible joints. Fall back to model translation (with corrected focal) when the depth inlier ratio is low. Inflate the covariance when the fallback is used.
  4. **Orientation.** Approach axis = wrist → mean(index, middle MCP); jaw axis = index_MCP − thumb_MCP, orthogonalized. Build from the model's 3D joints only. Apply swing–twist about the approach axis. Inflate twist variance when the palm normal is near perpendicular to the camera ray. Add the forearm axis from depth-lifted RTMW elbow/wrist as a weak swing prior.
  5. **Filtering.** An error-state Kalman filter with constant velocity (position) and constant angular velocity (SO(3)).
     - Measurement covariance R_t comes from the calibrated uncertainty model (Q4).
     - Use a chi-square NIS gate (e.g. 99%) plus hard gates (angle > 30°/frame, position > 0.4 m or speed > 1.5 m/s, following da Silva). On rejection, hold and inflate the covariance.
     - Handedness flips are rejected with track memory (FAH 0.8 memory, or nearest-track assignment).
  6. **Prediction.** Predict to "now + measured downstream latency", capped at about 60–100 ms. Scale the horizon down with uncertainty and near velocity reversals.
  7. **Output.** Pose, aperture, contact flag and a 7×7 covariance (or per-DoF σ) at 100–200 Hz to the assistance layer and controller, with velocity feedforward to the arm.
- **Expected numbers (to verify, not established by any paper).**
  - Translation bias ≤ 10–15 mm (mostly the palm-surface offset, calibratable) and jitter RMS ≤ 2–3 mm at ≤ 1 m.
  - Orientation jitter ≤ 2–3° (Chiche et al. reached 2.3° with heavy EMA).
  - Photon-to-robot-motion onset latency about 100–130 ms, plus prediction effects. Today's figure is 200–300 ms.
- **Measurement protocol with the PiPER leader arm.**
  1. **Calibration.**
     - Mount an ArUco/AprilTag board on the leader arm base, or touch three or more known points, to solve camera ↔ leader-base extrinsics. Hand-eye calibration: move the leader end effector with a fiducial cube attached (evaluation only), and solve with ≥ 20 poses.
     - Record leader joint encoders at ≥ 200 Hz with host timestamps. Forward kinematics gives the ground-truth end-effector pose.
     - Define a fixed hand-to-end-effector transform: the operator grips a 3D-printed handle at the leader end effector. Estimate this transform per session by least squares over a static calibration segment; this removes constant bias but leaves real bias reported separately.
  2. **Tasks.**
     - (a) Static holds at 9 positions × 3 orientations × 3 distances (0.6 / 0.8 / 1.0 m), 5 s each.
     - (b) Sinusoidal sweeps per axis at 0.25, 0.5, 1 and 2 Hz, amplitude 10 cm or 30°.
     - (c) Step onsets from rest (quick 15 cm moves) for onset latency.
     - (d) Pick-and-place-like free motion, 2 min.
     - (e) Occlusion trials holding a cylinder.
     - (f) End-on and edge-on poses.
     - Repeat across 2–3 camera placements and 3+ operators.
  3. **Metrics.**
     - Bias: mean error per axis after time alignment.
     - Accuracy: RMSE, and geodesic rotation error in degrees.
     - Jitter: RMS of the high-pass residual (e.g. > 5 Hz) during static holds; mm and degrees.
     - Acceleration error (FAH-style mm/frame²).
     - Lag: (i) the cross-correlation peak between estimate and ground-truth velocity during sinusoids and free motion; (ii) onset latency from motion start (velocity threshold) in GT vs estimate vs robot follower encoders; (iii) phase lag per frequency from sinusoid fits.
     - Dropout rate (frames without a valid estimate). Flip rate (> 20° and > 90° jumps per minute). Handedness swaps.
     - Uncertainty calibration: NEES/NIS mean against the chi-square expectation, NLL, empirical coverage of 68/90/95% intervals per DoF, reliability curves, and Spearman rank correlation between σ and |error|. Use split-conformal recalibration on a held-out operator and session to respect non-exchangeability.
  4. **Sample sizes.**
     - At 60 fps, a 2-min trial gives 7,200 frames, but frames are autocorrelated. Report confidence intervals with a block bootstrap (1–2 s blocks), as FAH uses paired sequence bootstrap.
     - For coverage estimates to ±2% at 90% nominal you need about 900 *independent* samples (binomial; my calc). With ~1 s decorrelation that is about 15 min of varied motion per condition.
     - For latency, at least 30 step onsets per condition gives a mean onset latency with SE ≈ σ/√30. With σ ≈ 20–80 ms (Godden & Pan saw SD 78 ms from rest), that is about ±4–15 ms.
  5. **Optional checks.**
     - A linear stage or turntable carrying a hand replica (Godden & Pan, Weichert) for repeatable sinusoids without human variability.
     - An evaluation-only fiducial on the back of the hand to separate hand-to-handle slip from tracker error.
     - A high-speed phone camera (240 fps) filming both the operator's hand and the follower robot, analysed with ExtremControl-style optical-flow alignment, for an independent photon-to-motion latency.

### Gaps
- No published protocol uses a leader arm held by the operator as ground truth for vision hand tracking. The design above is an adaptation of the Weichert, Godden & Pan, and ExtremControl methods.
- The expected-accuracy numbers above are estimates that must be measured.
- Not opened or verified: Intel BKM/tuning whitepaper (DNS failure); Ahn et al. D435 noise model (Box redirect); UIST 2021 hand trajectory prediction (ACM 403); One-Euro CHI paper full text (core.ac.uk returned HTML); XRoboToolkit full text (latency method); FoundationPose code licence; MMPose licence (believed Apache-2.0, not verified); WiLoR-mini licence (no LICENSE file found).
