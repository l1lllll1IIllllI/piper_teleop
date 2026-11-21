# Perception Foundations for Camera-Based Robot Teaching: 3D Hand, Whole-Body, and Hand-Object Pose (RGB / RGB-D), 2020–2026

Research date: 2026-11-08. Verification legend:
- **[V]**: number or claim read directly from the primary paper or source page in this session.
- **[S]**: taken from a search-engine summary of the cited page. Likely right, but check the table before quoting.
- **[K]**: the citation or ID comes from prior knowledge and was not re-fetched this session. Existence is high-confidence, but any numbers are marked as unverified.

Cross-paper caution: authors evaluate the same dataset (especially HOT3D and DexYCB) under different protocols. For example, WiLoR's HOT3D PA-MPJPE is 6.00 mm in the HaWoR paper and 6.72 mm in the FAH paper. Compare numbers only within a single table.

---

## Q1. 3D hand pose and shape: MediaPipe, FrankMocap, HaMeR, WiLoR, Hamba, HaWoR, newer MANO-based methods, and RGB-D tracking (accuracy and runtime)

### Takeaway
On standard benchmarks, ViT-based MANO regressors (HaMeR, then WiLoR and Hamba) reach about 5.5–6 mm PA-MPJPE on FreiHAND and about 7.5 mm on HO3Dv2. On HOT3D egocentric data they roughly halve or third MediaPipe's error (about 6.7–9.5 mm vs 19.6 mm PA-MPJPE). These numbers are root-aligned and scale-aligned, though. Absolute or root error stays around 40 mm for all monocular per-frame methods, and the heavy ViT-H models run at only about 5 fps on a desktop GPU. Lighter or distilled 2025–2026 models (WiLoR's fast detector, FAH, Fast-HaMeR, M3DHMR) are closing the speed gap.

### Cited Findings

**MediaPipe Hands (Google)**
- "MediaPipe Hands: On-device Real-time Hand Tracking", Zhang et al., CVPR Workshop 2020, arXiv:2006.10214. It is a two-stage pipeline: a palm detector, then a landmark model that outputs 21 2.5D keypoints, with the z value relative to the wrist and not metric. It is designed for real-time mobile CPU/GPU use. [K] — [arXiv](https://arxiv.org/abs/2006.10214)
- On HOT3D v1, measured by the FAH paper: MediaPipe PA-MPJPE 19.61 mm and root error 87.72 mm. HaMeR is 9.46 / 41.62 mm and WiLoR 6.72 / 43.89 mm. MediaPipe's 2D PCK@0.1 is 0.65 against 0.71 for HaMeR, and its recall in a hard-pose stress test is 0.05. [V] — [FAH, arXiv:2611.07711](https://arxiv.org/html/2611.07711)
- A different HOT3D evaluation (search summary) gives MediaPipe 54.43 mm vs HaMeR 57.03 mm on a metric that is not clearly identified, but MediaPipe's recall is 0.58 vs 0.96 for HaMeR. MediaPipe's main failure mode is missed detections. [S] — [arXiv:2611.07711 / related search result](https://arxiv.org/html/2611.07711). Note: the search summary attributed this table to a page it could only partly read, so treat it as low-confidence.
- On zero-shot surgical egocentric data (EgoSurgHands), HaMeR's PA-MPJPE is 24.99 mm vs 30.45 mm for MediaPipe, and MediaPipe produced output on only about 24% of frames. [S] — [EgoSurgHands](https://egosurghands.github.io/)

**FrankMocap**
- "FrankMocap: A Monocular 3D Whole-Body Pose Estimation System via Regression and Integration", Rong, Shiratori, Joo, ICCV Workshops 2021, arXiv:2008.08324. It regresses a MANO hand and an SMPL-X body and integrates them. It is open source (facebookresearch/frankmocap). DexMV and other early robot-teaching works used it. Benchmark numbers were not re-verified. [K] — [arXiv](https://arxiv.org/abs/2008.08324)

**HaMeR**
- "Reconstructing Hands in 3D with Transformers", Pavlakos, Shan, Radosavovic, Kanazawa, Fouhey, Malik, CVPR 2024, arXiv:2312.05251. It uses a ViT-H backbone with a transformer MANO head, trained on about 2.7M images, and is open source. [K for ID; paper on CVF] — [CVF PDF](https://openaccess.thecvf.com/content/CVPR2024/papers/Pavlakos_Reconstructing_Hands_in_3D_with_Transformers_CVPR_2024_paper.pdf)
- FreiHAND PA-MPJPE 6.0, PA-MPVPE 5.7, F@5 0.785, F@15 0.990. HO3Dv2 PA-MPJPE 7.7, PA-MPVPE 7.9, AUC_J 0.846. [V] — [WiLoR tables, arXiv:2409.12259](https://arxiv.org/html/2409.12259)
- Speed: 4.6 fps on an RTX 4070 Ti SUPER (FAH's measurement, full pipeline). [V] — [FAH](https://arxiv.org/html/2611.07711)

**WiLoR**
- "WiLoR: End-to-end 3D Hand Localization and Reconstruction in-the-wild", Potamias, Zhang, Deng, Zafeiriou, arXiv:2409.12259 (v2, Mar 2025). The search summary says CVPR 2025, but the arXiv page lists no venue, so treat CVPR 2025 as likely but unconfirmed here. Code, models and the WHIM dataset (over 2M in-the-wild hand images) are released at rolpotamias.github.io/WiLoR. [V] — [arXiv HTML](https://arxiv.org/html/2409.12259)
- FreiHAND: PA-MPJPE 5.5, PA-MPVPE 5.1, F@5 0.825, F@15 0.993. HO3Dv2: PA-MPJPE 7.5, PA-MPVPE 7.7, AUC_J 0.851. [V] — [arXiv HTML](https://arxiv.org/html/2409.12259)
- The detector runs at 138 fps (M, 25 MB) or 175 fps (S, 7 MB) on an RTX 4090. The paper does not report reconstruction runtime. FAH measured the full WiLoR pipeline at 4.7 fps on an RTX 4070 Ti SUPER. [V] — [WiLoR](https://arxiv.org/html/2409.12259); [FAH](https://arxiv.org/html/2611.07711)
- On DexYCB (camera-frame), WiLoR has MPJPE 5.01 mm overall and 5.68 mm at 75–100% occlusion. These are the HaWoR paper's numbers; the root-alignment protocol is not stated in the extract. [V] — [HaWoR](https://arxiv.org/html/2501.02973)

**Hamba**
- "Hamba: Single-view 3D Hand Reconstruction with Graph-guided Bi-Scanning Mamba", Dong, Chharia, Gou, Vicente Carrasco, De la Torre (CMU), arXiv:2407.09646. The arXiv page lists no venue; NeurIPS 2024 is [K]. The project page is humansensinglab.github.io/Hamba, and the appendix refers to released weights. [V] — [arXiv HTML](https://arxiv.org/html/2407.09646)
- FreiHAND PA-MPJPE 5.8 and PA-MPVPE 5.5 (5.7 / 5.3 with test-time augmentation). HO3Dv2 PA-MPJPE 7.5 and PA-MPVPE 7.7. HO3Dv3 PA-MPJPE 6.9 and PA-MPVPE 6.8. HInt-Ego4D PCK@0.05 is 41.7 vs 38.9 for HaMeR. The paper reports no runtime, and the ViT-H backbone alone has about 630M parameters. [V] — [arXiv HTML](https://arxiv.org/html/2407.09646)
- Measured speed: 5.0 fps on an RTX 4070 Ti SUPER. [V] — [FAH](https://arxiv.org/html/2611.07711)

**HaWoR (world-frame hands from egocentric video)**
- "HaWoR: World-Space Hand Motion Reconstruction from Egocentric Videos", Zhang, Ma, Deng, Potamias, arXiv:2501.02973 (CVPR 2025 per [K]). It extends WiLoR with temporal attention, uses an adaptive DROID-SLAM that masks hands with Metric3D metric scale, and adds a transformer infiller for frames where hands are out of view. Code is at hawor-project.github.io. [V] — [arXiv HTML](https://arxiv.org/html/2501.02973)
- HOT3D world-space results: HaWoR PA-MPJPE 4.79, W-MPJPE 33.20, WA-MPJPE 11.27 mm, RTE 0.78%. WiLoR-SLAM gives 6.00 / 151.67 / 39.49 mm and HaMeR-SLAM 9.39 / 156.03 / 43.37 mm. On DexYCB, HaWoR's MPJPE is 4.76 mm. [V] — [arXiv HTML](https://arxiv.org/html/2501.02973)
- Runtime is about 40 ms per frame for the forward pass, vs about 160 ms for HMP-SLAM. The authors say it is "still far from real-time" because it is an offline pipeline with SLAM. FAH measured it at 11 fps. [V] — [HaWoR](https://arxiv.org/html/2501.02973); [FAH](https://arxiv.org/html/2611.07711)

**Newer (2025–2026) MANO-style methods**
- HandOS ("3D Hand Reconstruction in One Stage", Chen et al., CVPR 2025, arXiv:2412.01537) reports FreiHAND PA-MPJPE 5.0 mm. [S] — [CVF PDF](https://openaccess.thecvf.com/content/CVPR2025/papers/Chen_HandOS_3D_Hand_Reconstruction_in_One_Stage_CVPR_2025_paper.pdf)
- GeoHand (arXiv:2605.17354) uses frozen MoGe-2 geometry priors and reports FreiHAND PA-MPJPE 5.1 mm (vs WiLoR 5.5 and HaMeR 6.0 in its table). It claims better results under grasp occlusion. [S] — [arXiv PDF](https://arxiv.org/pdf/2605.17354)
- M3DHMR (arXiv:2505.20058) is a real-time monocular method at FreiHAND PA-MPJPE 6.5 mm. [S] — [arXiv PDF](https://arxiv.org/pdf/2505.20058)
- Fast-HaMeR (arXiv:2603.16444) distils HaMeR into a lighter student and trades some accuracy for speed. [S] — [arXiv HTML](https://arxiv.org/html/2603.16444v1)
- FAH ("Fast and Accurate Hand Estimation in Pixels, Interaction and World Space", Jinkun Cao, arXiv:2611.07711, 5 Nov 2026, single-author personal project, not peer-reviewed) fine-tunes and distils SAM 3D Body's hand branch. It uses a heatmap head plus a MANO/MHR mesh fitter, has optional contact and part heads, and adds causal video refinement and a causal world-space camera model. On HOT3D v1, FAH-L reaches PA-MPJPE 4.31, PVE 4.02 and root error 8.89 mm at 65 fps on an RTX 4070 Ti SUPER. The variants span 27–101 fps, ViT-S reaches 125 fps without the mesh fit, and the smallest model exceeds 30 fps on an M3 Pro. World-space W-MPJPE100 on HOT3D is 26.60 mm vs 31.96 mm for HaWoR. Code is at github.com/noahcao/FAH. [V] — [arXiv HTML](https://arxiv.org/html/2611.07711). **Flag:** published 3 days before this note was written, with no independent replication yet.
- Other speeds in the FAH table: SAM 3D Body hand branch 10 fps, RTMPose-m 89 fps, RTMW-l 32 fps (2D whole-body). [V] — [FAH](https://arxiv.org/html/2611.07711)

**RGB-D hand tracking in robot systems**
- OSMO (tactile glove, arXiv:2512.08920) runs HaMeR on hand crops, noting HaMeR "predictions can be noisy from depth ambiguity". It computes stereo depth from the RealSense IR pair, builds a masked hand point cloud, translates the HaMeR mesh to match the point cloud near the wrist, and smooths the result before retargeting. [S] — [arXiv PDF](https://arxiv.org/pdf/2512.08920)
- An ICRA 2026 retargeting paper separates finger retargeting from wrist retargeting. It notes that wrist depth from images is the hardest part, while wrist-position error has limited influence on teleoperation. [S] — [White Rose PDF](https://eprints.whiterose.ac.uk/id/eprint/238695/1/ICRA26_0903_FI.pdf)
- A D435i-based VLA data system maps relative wrist motion to end-effector velocity and uses AnyTeleop retargeting. [S] — [InDex, arXiv:2606.12109](https://arxiv.org/pdf/2606.12109)

### Inferences
- PA-MPJPE removes global translation, rotation and scale, so FreiHAND and HO3D leaderboard gains of 5–8 mm say little about the wrist position a robot needs. Root error of about 40 mm for HaMeR and WiLoR on HOT3D is the relevant number for teleoperation, and it is about 5–10 times worse than the articulation error.
- MediaPipe's weaknesses are (a) recall collapse under hard poses or occlusion and (b) non-metric z. Its articulation error on HOT3D is 2–3 times that of the ViT methods.
- HaMeR and WiLoR full pipelines at about 5 fps are adequate for offline demonstration extraction but too slow for closed-loop teleoperation without a lighter backbone (FAH-S/B, Fast-HaMeR, M3DHMR) or TensorRT optimisation.

### Gaps
- MediaPipe Hands' own paper metrics and official FPS were not re-fetched. FAH also notes that MediaPipe timing was measured on a different setup.
- No standardised FPS for WiLoR or Hamba from the authors. The available numbers are third-party measurements from FAH.
- DexYCB numbers for HaMeR and Hamba under one protocol were not collected.
- Peer-reviewed venues for WiLoR (CVPR 2025?), Hamba (NeurIPS 2024?) and HaWoR (CVPR 2025?) are not confirmed by the arXiv pages fetched.
- Dyn-HaMR (world-frame bimanual hands from monocular video, CVPR 2025 [K]) was not verified.

---

## Q2. Whole-body pose: BlazePose, 4DHumans/HMR2.0, WHAM, GVHMR, SMPL-X methods, SAM 3D Body; world-grounded motion; accuracy and latency

### Takeaway
Camera-frame body mesh recovery on 3DPW is about 44 mm PA-MPJPE for HMR2.0 and about 36 mm for the video methods WHAM and GVHMR. World-grounded methods (WHAM, GVHMR) cut world-frame error and jitter substantially, and GVHMR is best on RICH and EMDB. The networks themselves are very fast; the latency comes from preprocessing (detection, ViTPose, ViT features, visual odometry). Body pose matters for teaching mostly for arm and shoulder context and whole-body or humanoid retargeting. For a tabletop arm, the hand and wrist estimate dominates.

### Cited Findings
- BlazePose ("BlazePose: On-device Real-time Body Pose tracking", Bazarevsky et al., CVPR Workshop 2020, arXiv:2006.10204) gives 33 keypoints in real time on mobile. MediaPipe Pose/BlazePose GHUM 3D outputs relative 3D, not metric. Numbers not re-verified. [K] — [arXiv](https://arxiv.org/abs/2006.10204)
- 4DHumans / HMR2.0 ("Humans in 4D: Reconstructing and Tracking Humans with Transformers", Goel et al., ICCV 2023, arXiv:2305.20091) is a ViT-H SMPL regressor with PHALP tracking, and it is open source. [K] — [arXiv](https://arxiv.org/abs/2305.20091)
- In the GVHMR paper's table, HMR2.0 scores 3DPW PA-MPJPE 44.4, MPJPE 69.8, PVE 82.2 and Accel 18.1. On EMDB it scores PA-MPJPE 60.6 and MPJPE 98.0. [V] — [GVHMR arXiv:2409.06662](https://arxiv.org/html/2409.06662)
- WHAM ("World-grounded Humans with Accurate Motion", Shin, Kim, Halilaj, Black, CVPR 2024, arXiv:2312.07531 [K]) scores 3DPW PA-MPJPE 35.9, MPJPE 57.8, PVE 68.7, Accel 6.6. On EMDB it reaches PA-MPJPE 50.4. World-frame EMDB-2 with DPVO gives WA-MPJPE100 135.6, W-MPJPE100 354.8 and RTE 6.0%. The core network takes 2.0 s for a 1430-frame video on an RTX 4090. [V] — [GVHMR tables](https://arxiv.org/html/2409.06662)
- GVHMR ("World-Grounded Human Motion Recovery via Gravity-View Coordinates", Shen, Pi et al., SIGGRAPH Asia 2024, arXiv:2409.06662) scores 3DPW PA-MPJPE 36.2, MPJPE 55.6, Accel 5.0; RICH PA-MPJPE 39.5; EMDB PA-MPJPE 42.7. World-frame RICH gives WA-MPJPE100 78.8 and RTE 2.4%; EMDB-2 gives WA 111.0, W 276.5 and RTE 2.0%. The network takes 0.28 s for 1430 frames, but preprocessing (YOLOv8, ViTPose, ViT features, DPVO) takes 46 s, which works out to about 31 fps end to end, offline and batched. Code is at zju3dv.github.io/gvhmr. [V] — [arXiv HTML](https://arxiv.org/html/2409.06662)
- SAM 3D Body ("SAM 3D Body: Robust Full-Body Human Mesh Recovery", Yang, Kukreja, ..., Malik, Dollár, Kitani; Meta; arXiv:2602.15989, Feb 2026) is a promptable full-body model (body, feet, hands) using 2D keypoints or mask prompts. It introduces the Momentum Human Rig (MHR) parametric model. Code is at github.com/facebookresearch/sam-3d-body, and MHR is open source. The abstract gives no benchmark numbers. [V] — [arXiv](https://arxiv.org/abs/2602.15989). Its hand branch is 8.30 mm PA-MPJPE on HOT3D at 10 fps per FAH. [V] — [FAH](https://arxiv.org/html/2611.07711)
- Other SMPL-X / whole-body methods (not re-verified): SMPLer-X (NeurIPS 2023, arXiv:2309.17448), Multi-HMR (ECCV 2024, arXiv:2402.14654), TRAM (ECCV 2024, arXiv:2403.17346). [K]

### Inferences
- For real-time single-camera teaching, a full world-grounded pipeline (WHAM/GVHMR) is offline-oriented because it needs VO/SLAM and a sequence window. A static RealSense makes camera-motion estimation unnecessary, since the camera frame is the world frame after extrinsic calibration. That removes most of what these methods add.
- Whole-body models' hand outputs (SMPLer-X, SAM 3D Body) are less accurate than dedicated hand models, so use a dedicated hand model for the fingers.

### Gaps
- BlazePose and MediaPipe Pose accuracy and latency numbers were not fetched.
- SAM 3D Body body-benchmark numbers (3DPW, EMDB) were not retrieved.
- TRAM numbers were not retrieved, and the GVHMR table rows for SLAHMR and TRACE were ambiguous in extraction.

---

## Q3. Hand-object and object pose: FoundationPose, BundleSDF, HOI reconstruction (HOLD, ARCTIC methods), datasets

### Takeaway
FoundationPose (NVIDIA, CVPR 2024) is the practical default for 6D pose of novel objects from RGB-D: it works model-based (CAD) or model-free (reference images), tracks in real time, and has TAO/NGC deployable models. BundleSDF reconstructs and tracks unknown objects but is near real-time at best (about 0.8–2 s per frame in third-party tests). Monocular HOI reconstruction (HOLD, ARCTIC baselines) is offline. The 2023–2025 dataset push (ARCTIC, OakInk2, HOT3D, GigaHands) supplies the training data for modern hand models.

### Cited Findings
- FoundationPose ("FoundationPose: Unified 6D Pose Estimation and Tracking of Novel Objects", Wen, Yang, Kautz, Birchfield, arXiv:2312.08344, CVPR 2024 [K]) is a single framework for model-based and model-free settings. It uses a neural implicit representation for novel-view synthesis, LLM-aided large-scale synthetic training, a transformer, and contrastive learning, and it needs no fine-tuning for a new object. Project page: nvlabs.github.io/FoundationPose. [V] — [arXiv](https://arxiv.org/abs/2312.08344)
- YCB-Video results reported in a table of the FoundationPose paper: ADD AUC 91.52, ADD-S AUC 97.40. The row's exact setting (pose estimation vs tracking) is unconfirmed. [S] — [arXiv PDF](https://arxiv.org/pdf/2312.08344)
- NVIDIA TAO/NGC provides deployable FoundationPose refine and score networks with per-GPU throughput figures (e.g., refine network on A100: 638 images/s per the card). Units are ambiguous in the extraction. [S] — [NGC catalog](https://catalog.ngc.nvidia.com/orgs/nvidia/tao/models/foundationpose)
- BundleSDF ("BundleSDF: Neural 6-DoF Tracking and 3D Reconstruction of Unknown Objects", Wen et al., CVPR 2023, arXiv:2303.14158) does near real-time tracking and reconstruction of an unknown object from monocular RGB-D. Third-party measurements give 0.82 s per frame on YCBInEOAT and 2.10 s per frame on HO3D, with ADD-S 94.86 on HO3D. [S] — [BundleSDF](https://arxiv.org/pdf/2303.14158); [6DOPE-GS comparison, arXiv:2412.01543](https://arxiv.org/pdf/2412.01543)
- HOLD ("HOLD: Category-agnostic 3D Reconstruction of Interacting Hands and Objects from Video", Fan et al., CVPR 2024, arXiv:2311.18448) does template-free per-video optimisation, so it is offline. Numbers not re-verified. [K]
- Contact estimation: FAH-L reaches vertex F1 0.80 (HOT3D) and 0.76 (DexYCB s0) vs 0.58 / 0.66 for HACO, without object geometry at inference. [V] — [FAH](https://arxiv.org/html/2611.07711)

**Datasets**
- DexYCB (Chao et al., CVPR 2021, arXiv:2104.04631) is multi-view RGB-D grasps of YCB objects, captured with RealSense cameras. [K]
- HO-3D (Hampali et al., CVPR 2020, arXiv:1907.01481) is RGB-D hand-object data with v2 and v3 benchmarks (see the HO3D tables in Q1). [K]
- ARCTIC (Fan et al., CVPR 2023, arXiv:2204.13662) has 2.1M RGB images of 10 subjects with 11 articulated objects, using marker-based mocap. [S] — [search summary of GigaHands/OakInk2 comparisons](https://arxiv.org/html/2412.04244v2)
- OakInk (CVPR 2022, arXiv:2203.15709 [K]) and OakInk2 (CVPR 2024, arXiv:2403.19417) cover bimanual hand-object manipulation in complex tasks. OakInk2 has 4.01M frames; the subject and object counts in the search summary (4 subjects, 9 objects, 75 affordances) look inconsistent with the paper and should be checked. [S] — [arXiv PDF](https://arxiv.org/pdf/2403.19417)
- HOT3D (Banerjee et al., Meta, arXiv:2406.09598; CVPR 2025 [K]) is egocentric multi-view data from Project Aria and Quest 3: 833 minutes, 33 objects, about 3.7M frames, with OptiTrack ground truth. [S] — [arXiv PDF](https://arxiv.org/pdf/2406.09598)
- GigaHands (Fu et al., CVPR 2025, arXiv:2412.04244) has 2,034 minutes of bimanual activity from 56 subjects with 417 objects, 14k motion clips and 51 camera views. Frame counts conflict across sources (3.7M vs 183M), probably because of different counting units. [S] — [arXiv HTML](https://arxiv.org/html/2412.04244v2); [CVF PDF](https://openaccess.thecvf.com/content/CVPR2025/papers/Fu_GigaHands_A_Massive_Annotated_Dataset_of_Bimanual_Hand_Activities_CVPR_2025_paper.pdf)

### Inferences
- For demonstration extraction with a RealSense, a strong combination is FoundationPose for object pose (CAD or a quick reference scan) plus a ViT hand model with depth-based wrist alignment. HOLD/BundleSDF-style reconstruction fits only offline unknown-object cases.
- DexYCB and HO-3D were captured with RealSense-class RGB-D sensors, so models that report on them are relevant to a RealSense deployment domain.

### Gaps
- FoundationPose's official tracking Hz and GPU, and its BOP scores, were not verified this session. The figure "tracking at about 30 Hz" commonly quoted from the paper is [K] and should be checked.
- HOLD and ARCTIC baseline numbers were not retrieved.
- The OakInk2 subject and object counts look suspicious and need checking.

---

## Q4. Depth fusion: RGB-D vs monocular metric 3D hand position; RealSense noise on hands; monocular metric depth models and scale errors

### Takeaway
Monocular hand models are accurate in articulation but poor in absolute position: root error is about 40 mm on HOT3D for HaMeR and WiLoR, and only FAH's newer camera model gets about 9 mm. Stereo RGB-D gives roughly millimetre-level plane-fit noise at arm's length, so anchoring the hand's wrist or root translation to RealSense depth, rather than trusting the model's own depth, is the standard fix (e.g., OSMO). General monocular metric-depth models still have about 14–30% relative depth error, which is not good enough to replace a depth sensor for metric hand position.

### Cited Findings
- Intel's BKMs tuning guide gives the D4xx depth RMS error formula: RMS (mm) = Z² × subpixel RMS / (focal length in px × baseline). Error grows with the square of distance, and a well-calibrated unit should have subpixel RMS below 0.1 (0.08 is typical). [S] — [Intel BKMs Tuning RealSense D4xx](https://forums.intel.com/cipcp26785/attachments/cipcp26785/feeditem_no_topic/6364/1/BKMs_Tuning_RealSense_D4xx_Cam.pdf); [Subpixel linearity white paper](https://dev.realsenseai.com/docs/white-paper-subpixel-linearity-improvement-for-intel-realsense-depth-cameras/)
- A forum calculation for a D435 at 848×480 (baseline 50 mm, subpixel 0.08) gives about 2.9–3.5 mm theoretical RMS at about 1.07 m. The Depth Quality Tool measured 3.32 mm. These are user figures, not official. [S] — [Intel community](https://community.intel.com/t5/Items-with-no-label/D435-Resolution-VS-Depth-Image-Quality/m-p/548105)
- The D455 has a longer baseline and about twice the D435's accuracy at a given distance. [S] — [RealSense support forum](https://support.realsenseai.com/hc/en-us/community/posts/4412175528979-Z-accuracy-for-D455)
- The D405 is a short-range camera (7–50 cm) without an IR projector. Vendor accuracy claims vary (±2% at 50 cm; under 0.7% at 25 cm), and one user found a D435 more accurate at 25–30 cm. [S] — [RealSense support](https://support.realsenseai.com/hc/en-us/community/posts/28247890145043-Depth-accuracy-in-D400-series?page=1); [RealSense store](https://store.realsenseai.com/buy-realsense-depth-camera-d405.html)
- OSMO fuses RealSense IR-stereo depth with a hand mask and translates the HaMeR mesh to the point cloud near the wrist, because of HaMeR's depth ambiguity. [S] — [arXiv:2512.08920](https://arxiv.org/pdf/2512.08920)
- HaWoR uses Metric3D for SLAM scale. Its HOT3D camera-trajectory ATE-S is 14.61 m-scaled vs 21.07 for DROID+Metric3Dv2, so scale is still a major error source. [V] — [HaWoR](https://arxiv.org/html/2501.02973)
- MoGe-2 ("MoGe-2: Accurate Monocular Geometry with Metric Scale and Sharp Details", Wang et al., Microsoft Research, arXiv:2507.02546), averaged over 7 datasets:

  | Model | Depth Reld (rel. error, %) | δ1 (%) |
  |---|---|---|
  | MoGe-2 | 15.7 | 76.8 |
  | UniDepth V2 | 21.3 | 75.3 |
  | Depth Pro | 27.6 | 54.4 |
  | Depth Anything V2 (metric) | 29.9 | 56.6 |

  With GT intrinsics: MoGe-2 13.6 / 87.4, Metric3D V2 18.3 / 73.9, UniDepth V2 18.5 / 82.6. Latency on A100 at FP16: MoGe-2 29 ms (326M params), DA V2 24 ms, UniDepth V2 33 ms, Metric3D V2 87 ms, Depth Pro 139 ms. [V] — [arXiv HTML](https://arxiv.org/html/2507.02546)
- Model citations (not re-verified): MoGe (CVPR 2025, arXiv:2410.19115), Depth Anything V2 (NeurIPS 2024, arXiv:2406.09414), Metric3D v2 (TPAMI 2024, arXiv:2404.15506), Depth Pro (Apple, arXiv:2410.02073), UniDepth (CVPR 2024, arXiv:2403.18913). [K]
- GeoHand injects frozen MoGe-2 features to improve hand reconstruction under grasp occlusion (5.1 mm FreiHAND PA-MPJPE). [S] — [arXiv:2605.17354](https://arxiv.org/pdf/2605.17354)

### Inferences
- Applying the BKMs formula (my calculation, not a source figure) to a D435 at 848 px width, HFOV of about 87° (f ≈ 447 px), baseline 50 mm and subpixel 0.08 gives about 0.9 mm RMS at 0.5 m and about 3.6 mm at 1.0 m. A D455 (95 mm baseline) is about half that. These are plane-fit noise values for good textured surfaces. Finger-edge pixels (mixed foreground/background, "flying pixels"), thin fingers at 848×480, occlusion shadows and IR-projector interference will be worse. That argues for using a robust statistic (median) over interior palm and wrist pixels, not fingertip depth.
- A 15% relative depth error at 0.6 m is about 90 mm, more than double the 40 mm root error of monocular hand regressors. So monocular metric-depth models are useful for priors or scale (HaWoR, GeoHand) but should not replace the RealSense depth channel.
- The best use of depth is a "hybrid": RGB model for articulation and orientation, RealSense depth for root translation (and optionally an ICP refinement of the MANO mesh to the masked hand point cloud).

### Gaps
- No primary source quantifying RealSense depth error specifically on hands or fingers (edge or flying-pixel statistics) was found.
- No controlled study measuring wrist-position error for RGB-only vs RGB-D fusion with HaMeR or WiLoR was found.
- MoGe-2 code availability was not confirmed in the fetched content (MoGe-1 is open source [K]).

---

## Q5. Practical recommendation: a real-time single-RealSense pipeline (2026) that beats MediaPipe on hand position and orientation, and its GPU cost

### Takeaway
Use a fast hand detector (WiLoR's YOLO-style detector, 138–175 fps on an RTX 4090), a ViT MANO regressor for articulation and wrist orientation, and RealSense depth for wrist translation (median depth over the masked palm/wrist region, optionally ICP-aligned), then temporal filtering. For the regressor, a lighter or distilled model is needed for a real-time budget of 30 Hz or more: FAH (65 fps for ViT-L on an RTX 4070 Ti SUPER, 2026 preprint), Fast-HaMeR or M3DHMR. Full HaMeR, WiLoR or Hamba run at about 5 fps on the same class of GPU, so use them for offline demonstration extraction.

### Cited Findings
- WiLoR detector: 138 fps (M) and 175 fps (S) on an RTX 4090. [V] — [WiLoR](https://arxiv.org/html/2409.12259)
- Full-pipeline speeds on an RTX 4070 Ti SUPER: HaMeR 4.6, Hamba 5.0, WiLoR 4.7, SAM 3D Body hand 10, HaWoR 11 fps; FAH-L 65 fps with mesh fitting; FAH variants 27–101 fps. [V] — [FAH](https://arxiv.org/html/2611.07711)
- Accuracy on HOT3D under one protocol: MediaPipe PA-MPJPE 19.61 mm vs WiLoR 6.72 vs FAH-L 4.31. Root error is 87.7 / 43.9 / 8.9 mm. [V] — [FAH](https://arxiv.org/html/2611.07711)
- RealSense wrist anchoring of the HaMeR mesh is used in practice (OSMO). [S] — [arXiv:2512.08920](https://arxiv.org/pdf/2512.08920)
- FoundationPose for objects is available as a TAO/NGC deployable model. [S] — [NGC](https://catalog.ngc.nvidia.com/orgs/nvidia/tao/models/foundationpose)

### Inferences
- **Real-time teleoperation (about 30 Hz or more, single RTX 4070–4090 class GPU):**
  1. RealSense D435/D455, or a D405 if the hand stays within about 50 cm, with RGB and depth aligned.
  2. WiLoR detector (or MediaPipe palm detection as a cheap fallback).
  3. FAH-B/L or Fast-HaMeR on the crop for MANO pose and wrist orientation. FAH is very new and single-author, so validate it; the fallback is WiLoR or HaMeR with TensorRT/FP16 at reduced rate.
  4. Wrist or root translation from the median RealSense depth over the hand mask near the wrist, with the D4xx spatial and temporal filters. Optionally run a few ICP iterations of the MANO mesh to the hand point cloud.
  5. One-Euro or Kalman filter, then retargeting (e.g., AnyTeleop/dex-retargeting) to the Piper arm and gripper.

  Expected outcome: wrist position in the few-mm to roughly 10 mm range at 0.5–1 m. That is an inference from the depth-noise formula plus segmentation and edge errors, not a measured value. Wrist orientation and finger articulation should be about 2–3 times more accurate than MediaPipe, based on the HOT3D numbers.
- **GPU cost:** an RTX 4070 Ti SUPER (16 GB) is enough for FAH-L at about 65 fps, per the paper. ViT-H models (HaMeR, WiLoR, Hamba, about 630M-parameter backbone) at about 5 fps need an RTX 4090-class card, plus TensorRT, to approach real time. For a parallel object-pose thread, budget extra GPU for FoundationPose tracking.
- **Offline demonstration extraction:** run WiLoR or HaMeR, or HaWoR for moving or egocentric cameras, at full quality, plus FoundationPose for objects and GVHMR when whole-body context is needed. Then fuse with depth and smooth over time.

### Gaps
- No published end-to-end benchmark exists of "HaMeR/WiLoR + RealSense depth fusion" wrist error vs MediaPipe+depth on a teleoperation task. The recommendation's position-accuracy estimate is an inference.
- FAH's runtime and accuracy are unreplicated (released 5 Nov 2026).
- TensorRT-optimised FPS for WiLoR and HaMeR was not found.
- Jetson Orin-class runtimes for these models were not found.
