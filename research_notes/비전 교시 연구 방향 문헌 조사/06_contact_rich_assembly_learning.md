# Contact-rich, precise robot assembly: learning- and demonstration-based methods (state as of December 2026)

Reading notes on how the numbers were obtained:
- "Verified" = read from the paper's own arXiv HTML / project page / repository through a fetch tool. The tool reads only the first ~100k characters of a page, so appendix tables were often not seen; where this matters it is stated.
- "UNVERIFIED (snippet)" = seen only in a search-result summary, paper not opened.
- Venue marked "†" = venue is my recollection, the fetched arXiv page did not state it. Unmarked venues were on the page.
- Flags such as "source inconsistent" are kept where a paper's text and table disagree.

---

## 1. Benchmarks and datasets (what is provided, licence, SOTA numbers, what remains hard)

### Takeaway
There is now an open real-robot dataset of exactly the IKEA UTTER twist-on-leg furniture (533 teleoperated Unitree G1 episodes, CC-BY-4.0, IROS 2026 challenge) plus a 494-episode human-video counterpart, but no published results or baselines were found for it. On the established robot benchmarks (FurnitureBench, FMB, AutoMate/IndustReal, NIST boards), insertion and screwing remain the steps where success collapses; most furniture systems published in 2025–2026 still side-step fastening (magnets, human-performed insertion).

### Cited Findings

**Real-robot furniture / stool-type data**
- Humanoid IKEA Assembly Challenge (IROS 2026, Pittsburgh, 27 Sep–1 Oct 2026): furniture is the IKEA UTTER children's table (one top, four twist-on polypropylene legs, hand-tight, no tools); robot Unitree G1; fully autonomous runs, scored on checkpoints (Inventory / Partial = legs attached / Final) and time against a human reference; human touch = scored intervention. "500+ teleoperated G1 episodes" and a matched simulation scene released before the event. The page states the twist-on fasteners "are not the difficulty" and names bimanual coordination and 3D spatial reasoning as the main challenge. No results, winners or baselines are posted on the page (not found; this does not mean they do not exist). — [Challenge site](https://humanoid-ikea-assembly-challenge.github.io/)
- Dataset `BitRobot/2026-humanoid-ikea-assembly-challenge`: raw ROS bag / MCAP, 1.16 TB, head stereo RGB, wrist stereo RGB+IR, joint states and actions, end-effector data, IMU, "annotations" (content not described); hardware reference Unitree Dex1-1 gripper; licence CC-BY-4.0; no baseline results; torque/current streams not mentioned. — [Hugging Face dataset card](https://huggingface.co/datasets/BitRobot/2026-humanoid-ikea-assembly-challenge)
- Companion repo `BitRobot/G1_WBT_Dex1_Building-Children-Table`: 533 episodes, tagged Unitree G1 (dataset card itself not opened; episode count from the organisation listing). — [BitRobot dataset list](https://huggingface.co/BitRobot/datasets)
- RoboCap-IKEA-500: 494 episodes of HUMANS assembling IKEA furniture (mean 119 s, 16.3 h wall-clock, 129.3 stream-hours, 8 synchronized 1080p30 streams: three head stereo pairs + one wrist view per hand, IMU 200 Hz), released unannotated (no step labels, no hand poses, no intrinsics/extrinsics; the furniture item is not recorded per episode), CC BY 4.0; described as the human counterpart of the teleoperated G1 dataset. — [Hugging Face dataset card](https://huggingface.co/datasets/BitRobot/RoboCap-IKEA-500)
- FurnitureVLA (Ma et al., arXiv 2607.01212, v2 Nov 2026): two Kinova Gen3 + Robotiq grippers, IKEA LACK / KALLAX / IVAR; screws are replaced by 6 mm neodymium magnets, screwing is called "an orthogonal and harder problem" and excluded. Real data: 50 (LACK) and 100 (IVAR) Quest 3 teleop demos; sim: 500 planner demos per furniture. Sim success LACK/KALLAX/IVAR = 0.98/0.85/0.56 (ACT per-furniture 0.41/0.51/0.11; Diffusion Policy 0.20/0.18/0.06; monolithic π0.5 0.91/0.11/0.41). Real full assembly 0.73 (LACK), 0.40 (IVAR); 50 real + 50 sim co-training lifts LACK to 0.93. Halving the alignment tolerance drops average success 0.80 → 0.65, quartering → 0.18. Dataset release / licence not stated. — [arXiv 2607.01212](https://arxiv.org/html/2607.01212)
- Other humanoid teleoperation sets (Humanoid Everyday 10.3k trajectories/260 tasks; TWIST2 data): UNVERIFIED (snippet) and no evidence in the snippet that they contain screw-in-leg stools. — [arXiv 2510.08807](https://arxiv.org/html/2510.08807v1)

**FurnitureBench / FurnitureSim** (Heo et al., RSS 2023†, arXiv 2305.12821)
- 8 furniture models (lamp, square_table, desk, drawer, cabinet, round_table, stool, chair; one_leg is a square_table subtask); one Franka Panda, three RealSense D435 (policy uses front + wrist RGB); teleop with Oculus Quest 2 controller + keyboard (keyboard for wrist rotation during screwing); 5,100 demos / 219.6 h; operational-space control, policy at 10 Hz; no F/T sensor mentioned. FurnitureSim is built on Isaac Gym + Factory. — [ar5iv 2305.12821](https://ar5iv.labs.arxiv.org/html/2305.12821)
- Baselines: neither BC nor IQL completes a single part assembly on full tasks; single-skill "inserting" is 0–20 %; IQL screwing 90 % (square_table), 70 % (desk), 10 % (lamp), 0 % (round_table); one_leg with IQL-R3M and 1,000 demos reported as 40 % at low randomness with insertion failing ~60 % of the time (as extracted by the tool; check Table/Fig. 9 before citing). Authors list insertion alignment, screwing of round parts, long horizon and sensitivity to viewpoint/lighting as hard. — [ar5iv 2305.12821](https://ar5iv.labs.arxiv.org/html/2305.12821)
- Licence: repository code MIT; no separate dataset licence stated. — [GitHub clvrai/furniture-bench](https://github.com/clvrai/furniture-bench)
- Later numbers on FurnitureBench tasks (simulation unless noted): Diffusion Policy with 50 demos: one_leg 54 % (low) / 26 % (med), round_table 12/4, lamp 7/2; ResiP: 98/76, 94/77, 97/70 — [arXiv 2407.16677](https://arxiv.org/html/2407.16677). JUICER: DP 59/18/6/6 % (one_leg/round_table/lamp/square_table) → 74/32/28/15 with augmentation + collect-and-infer — [arXiv 2404.03729](https://arxiv.org/html/2404.03729). DPPO real one_leg zero-shot sim-to-real 80 % (16/20) — [arXiv 2409.00588](https://arxiv.org/html/2409.00588). DAM-VLA (2026, simulation, 500 demos, 50 trials): final step 56 % vs CogACT 42 % vs OpenVLA 29 %; steps 1–3 ≈ 100 %, step 4 only 62 % — [arXiv 2603.00926](https://arxiv.org/html/2603.00926).

**FMB – Functional Manipulation Benchmark** (Luo et al., IJRR†, arXiv 2401.08553)
- 66 3D-printable objects, 22,550 trajectories (intro says 22,500), Franka, SpaceMouse at 10 Hz on a 1 kHz impedance controller, four RealSense D405 (RGB + depth), logged force/torque is Franka's model-based estimate; paper CC BY 4.0. Insertion (rectangle, 25 trials): RGB 2/25, + depth 2/25, + force/torque 11/25, depth + F/T 5/25. Flat end-to-end policies 0/30 on the multi-stage task; hierarchical 15–19/30; multi-object 5–7/10. — [arXiv 2401.08553](https://arxiv.org/html/2401.08553)

**REASSEMBLE** (Sliwowski et al., arXiv 2502.05086)
- 4,551 demos (4,035 successful), 781 min, 17 objects of NIST Assembly Task Board #1, pick/insert/remove/place; Franka FR3; bilateral haptic teleop (Force Dimension omega.6); 3 RGB cameras, event camera, 3 microphones, 6-axis F/T, proprioception, no depth; CC BY 4.0. Temporal action segmentation (DiffAct, wrist cam) 61.5 % accuracy, F1@50 44.1 (same model reaches 83.7 on 50Salads). A language/goal-conditioned diffusion model reached ~1.3 cm goal error, "not sufficient for high-precision insertion"; DMP insert 7/10. No ACT/DP insertion success rates reported. — [arXiv 2502.05086](https://arxiv.org/html/2502.05086)

**Simulation assembly suites**
- AutoMate (Tang et al., RSS 2024†, arXiv 2407.08028): 100 two-part assemblies with simulation environments, 1 mm diametral clearance in sim (0.5–1.0 mm on 3D prints). Sim specialists 81.5 ± 24.4 % (IndustReal baseline 38.45 %); real specialists 86.5 %, generalist 84.5 % over 20 assemblies/200 trials each; Franka, wrist RGB-D, impedance control, NO F/T sensor; perception = SAM + CAD-based 6-DoF pose. Limits: two-part only, no regrasp, needs meshes, ~20 assemblies stay below 80 %, plug pre-grasped by lead-through. Licence not stated. — [arXiv 2407.08028](https://arxiv.org/html/2407.08028)
- IndustReal (Tang et al., RSS 2023†, arXiv 2305.17110): IndustRealKit (20 printable parts) + IndustRealLib; pegs/gears/connectors with 0.5–0.6 mm clearance; sim 82–89 %; real insert 100/120 (83.3 %), pick-place-insert 107/120; Franka + wrist D435, no F/T; failures from in-gripper slip and wedging. Licence not stated. — [ar5iv 2305.17110](https://ar5iv.labs.arxiv.org/html/2305.17110)
- ManiSkill3 (Tao et al., arXiv 2410.00425): Apache-2.0; PegInsertionSide etc.; per-task insertion baselines were beyond the text read (not verified). — [arXiv 2410.00425](https://arxiv.org/html/2410.00425)
- RoboTwin 2.0 (Chen et al., arXiv 2506.18088): 50 bimanual tasks, 5 embodiments including Piper and Aloha-AgileX, >100k trajectories; no task classified as assembly/screwing; average success Easy/Hard: π0 46.4/16.3 %, DP3 55.2/5.0 %, ACT 29.7/1.7 %, DP 28.0/0.6 %. Code/data licence not stated on the page. — [arXiv 2506.18088](https://arxiv.org/html/2506.18088)
- BiGym (Chernyadev et al., arXiv 2407.07788): 40 home tasks with human demos, no assembly/insertion tasks in the abstract. — [arXiv 2407.07788](https://arxiv.org/abs/2407.07788)

**Human assembly video datasets (no robot actions)**
- IKEA Manuals at Work (Liu et al., NeurIPS 2024 D&B†, arXiv 2411.11409): 98 internet videos, 36 IKEA models, 34,441 frames with masks, 6-DoF part poses, manual-step alignment; CC BY 4.0. Baselines are weak: part-conditioned segmentation IoU 0.09 (CNOS) / 0.16 (SAM-6D); SAM2 video segmentation J&F 73.6; hard cases are occlusion, symmetric/textureless and look-alike parts (e.g. legs). — [arXiv 2411.11409](https://arxiv.org/html/2411.11409)
- Assembly101 (Sener et al., CVPR 2022): 4,321 videos, 8 static + 4 egocentric views, 101 take-apart toy vehicles, 1M fine action segments, 18M 3D hand poses. Dataset licence not stated on arXiv page. — [arXiv 2203.14712](https://arxiv.org/abs/2203.14712)
- HA-ViD (Zheng et al., arXiv 2307.05721): 3,222 multi-view videos, 1.5M frames, 96K temporal + 2M spatial labels; CC BY-NC-SA 4.0. — [arXiv 2307.05721](https://arxiv.org/abs/2307.05721)
- HoloAssist (Wang et al., ICCV 2023): 166 h, 350 instructor–performer pairs, mistake-detection benchmarks; CC BY 4.0. — [arXiv 2309.17024](https://arxiv.org/abs/2309.17024)
- ASAP (Tian et al., ICRA 2024) is a physics-based assembly-sequence planner over "hundreds" of assemblies, not a demonstration dataset. — [arXiv 2309.16909](https://arxiv.org/abs/2309.16909)

**NIST boards**
- NIST Assembly Task Boards measure peg insertion, gear meshing, connector insertion and nut threading — [NIST benchmark doc](https://www.nist.gov/document/benchmarknistassemblytaskboard1v10). A 2021 RL+demonstration study reported 99.8 % over ~13k trials: UNVERIFIED (snippet) — [arXiv 2103.11512](https://arxiv.org/pdf/2103.11512).
- Recent use: SPARR (2026) on NIST board #1: 4 mm round peg 80 %, 12 mm rectangular peg 20/20, small gear with 0.005–0.014 mm clearance "succeeded" (no rate) — [arXiv 2602.23253](https://arxiv.org/html/2602.23253). FACTR 2 uses "NIST insertion" and "NIST belt assembly" on a bimanual Piper (see §4).

### Inferences
- For a stool/UTTER-type task the only directly matching open data are the G1 UTTER set (robot, 533 episodes) and RoboCap-IKEA-500 (human video); both are 2026 releases with no published baselines found, so any careful, reproducible result on them would be among the first.
- For a "vision-teaching" contribution without robot hardware in the loop, IKEA Manuals at Work (part pose/segmentation from internet video), REASSEMBLE (action segmentation; DiffAct F1@50 = 44.1) and Assembly101/HA-ViD are the open sets with clear headroom; for closed-loop policy numbers, FurnitureSim (one_leg / round_table / lamp, includes screwing) and AutoMate/IndustReal are the standard simulated testbeds.
- RoboTwin 2.0 is the only benchmark found that ships a Piper embodiment, but it contains no screwing/assembly task.

### Gaps
- Results/leaderboard of the IROS 2026 Humanoid IKEA Assembly Challenge: not found on the challenge page.
- Whether the G1 UTTER dataset includes torque/current streams, subtask labels, or failure episodes: card does not say; the LeRobot-format card was not opened.
- No open real-robot teleoperation dataset specifically of a screw-in-leg STOOL was found (the UTTER set is the children's table). "Not found", not "does not exist".
- Dataset licences for AutoMate, IndustReal, RoboTwin 2.0, BiGym, Assembly101 were not stated on the pages read.
- "ARNOLD-style" residual method named in the brief: no assembly paper under that name was found.

---

## 2. Methods and numbers

### Takeaway
The consistent pattern across 2024–2026 is: imitation alone (DP/ACT) gets through reach/grasp but fails at mm-level insertion and screwing; the gains come from (a) a local residual or RL refinement on top of BC, (b) human-in-the-loop RL on the real robot, (c) adding a force/tactile signal, or (d) replacing pixels by an explicit relative-pose signal. Screwing/threading specifically is still treated with force/tactile sensing, known initial phase, or pre-started threads.

### Cited Findings

**Imitation alone on assembly**
- DP with 50 SpaceMouse demos: one_leg 54 %, round_table 12 %, lamp 7 % (low randomness, sim) — [arXiv 2407.16677](https://arxiv.org/html/2407.16677).
- HIL-SERL paper baselines (real): Diffusion Policy with 200 demos 27 % RAM insertion, 18 % dashboard (text says 28 %; source inconsistent); HG-DAgger average 49.7 % over the task suite — [arXiv 2410.21845](https://arxiv.org/html/2410.21845).
- Pose-guided IL paper: ACT and RISE with 50 demos score 0 % on 0.01–0.28 mm clearance insertions — [arXiv 2505.09424](https://arxiv.org/html/2505.09424v1).
- ALOHA Unleashed: diffusion beats L1/ACT-style regression (ShirtMessy 70 % vs 25 %) — [arXiv 2410.13126](https://arxiv.org/html/2410.13126).

**Residual RL on imitation**
- ResiP (Ankile et al., ICRA 2025†, arXiv 2407.16677): frozen chunked DP + per-step PPO residual (scale 0.1), sparse reward. Sim: one_leg 98/76, round_table 94/77, lamp 97/70 (low/med), peg-in-hole 99, bimanual insert 93. Real one_leg (10 trials, two columns per cell as printed): 40 real demos only → 2–3/10 complete; 40 real + ~400 sim-distilled → 5–6/10; 10 real demos → 0–3/10. Failure: "imprecise alignment before release"; residual cannot fix base-policy OOD states. — [arXiv 2407.16677](https://arxiv.org/html/2407.16677)
- JUICER (Ankile et al., arXiv 2404.03729): simulation only; see §1 for numbers; 10 demos + 90 rollouts + 100 augmentations → one_leg ~71 % vs 19 %. — [arXiv 2404.03729](https://arxiv.org/html/2404.03729)
- DPPO (Ren et al., ICLR 2025†, arXiv 2409.00588): fine-tunes diffusion policy with PPO; real one_leg 16/20; a fine-tuned Gaussian policy with 88 % in sim got 0 % on hardware. — [arXiv 2409.00588](https://arxiv.org/html/2409.00588)
- TRANSIC (Jiang et al., CoRL 2024†, arXiv 2405.10315): sim RL base + residual learned from human online corrections; FurnitureBench square-table skills: Stabilize 100 %, Reach-and-Grasp 95 %, Insert 45 %, Screw 85 % (avg 81 %); deployed with joint position control and multi-view point clouds. — [arXiv 2405.10315](https://arxiv.org/html/2405.10315)
- ResFiT (Ankile et al., arXiv 2509.19301): off-policy residual on real bimanual humanoid, 14 → 64 % and 23 → 64 % in 15–76 min; no assembly task. — [arXiv 2509.19301](https://arxiv.org/html/2509.19301)
- SPARR (Guo et al., arXiv 2602.23253, Feb 2026): sim state-based base + real-world vision residual (two wrist D405 + force/torque proprioception), no human demos, ≤ 0.5 h real training per task; 95–100 % on 10 AutoMate assemblies, +38.4 % success over zero-shot AutoMate; plug must be pre-grasped. — [arXiv 2602.23253](https://arxiv.org/html/2602.23253)
- VT-Refine (Huang et al., CoRL 2025†, arXiv 2510.14930): 30 real demos → DP pretrain → sim DPPO fine-tune with simulated tactile → real; bimanual in-air insertion of 5 AutoMate pairs (~2 mm clearance). Real, tabletop WidowX pair: vision-only 0.20–0.40 → 0.30–0.75 after RL; visuo-tactile 0.35–0.65 → 0.75–0.95. Needs CAD and a digital twin; more demos (30 → 50) gave limited gains. — [arXiv 2510.14930](https://arxiv.org/html/2510.14930v1)
- Compliant Residual DAgger (Xu, Hou et al., NeurIPS 2025, arXiv 2506.16685): force-aware residual (50 Hz) on a 1 Hz diffusion base; book flipping 40 % → ~100 %, belt assembly 15.6 % base; ~50–100 correction episodes; compliant residual beats position-only residual by 45–53 points; fine-tuning the base instead made it worse. UR5 + ATI F/T. — [arXiv 2506.16685](https://arxiv.org/html/2506.16685)
- Object-centric residual RL for VLAs (42 → 76 % avg, zero-shot sim-to-real): UNVERIFIED (snippet). — [arXiv 2606.18953](https://arxiv.org/pdf/2606.18953)

**Human-in-the-loop RL and successors**
- HIL-SERL (Luo et al., Science Robotics 2025†, arXiv 2410.21845): 20–30 SpaceMouse demos + interventions, 1–2.5 h per task (timing belt 6 h); 100 % on RAM insertion, SSD, USB grasp-insertion, IKEA panels, whole IKEA assembly 10/10 (HG-DAgger 1/10), dashboard, timing belt. Impedance control with bounded reference; wrist force/torque (tcp_f/t) is in the observation for the insertion/assembly tasks. Authors: unclear whether it extends to much longer horizons; no extensive randomization. — [arXiv 2410.21845](https://arxiv.org/html/2410.21845)
- ConRFT (Chen et al., RSS 2025†, arXiv 2502.05450): VLA (Octo-small) + consistency policy + interventions, 20–30 demos, 45–90 min; average 96.3 % over 8 tasks; "Insert Wheel" 35 → 80 %, HIL-SERL from scratch 5 %, HG-DAgger 30 %. — [arXiv 2502.05450](https://arxiv.org/html/2502.05450)
- RLDG (Xu et al., arXiv 2412.09858): data from converged HIL-SERL policies fine-tunes OpenVLA/Octo better than human demos: FMB assembly 12/20 → 20/20; 45 RL episodes match 300 human demos on VGA insertion; human data plateaus at 90 % with 900 demos on unseen Type-C. — [arXiv 2412.09858](https://arxiv.org/html/2412.09858)

**Data multiplication**
- DexMimicGen (Jiang et al., ICRA 2025†, arXiv 2410.24185): 60 source demos → 21K; Piece Assembly 3.3 % → 80.7 %, Threading 1.3 % → 69.3 % (sim, DP); real can sorting 0 → 90 % from 4 source demos via digital twin; does not model collisions; threading limited by occlusion. — [arXiv 2410.24185](https://arxiv.org/html/2410.24185)

**Sim-to-real assembly**
- AutoMate, IndustReal: §1.
- FORGE (Noseworthy et al., arXiv 2408.04587): force-threshold-conditioned RL; real (45 trials/row): 8 mm peg 0.84, gear meshing 0.98, M16 nut threading 0.69 (IndustReal 0.36); trained with 2.5 mm pose noise, degrades beyond ~2.5 mm; uses Franka joint-torque-derived force (no dedicated F/T); nut threading assumes known initial orientation; success = a quarter thread. Planetary gearbox 3/5. — [arXiv 2408.04587](https://arxiv.org/html/2408.04587)
- Match Policy (Huang et al., arXiv 2409.15517) — the closest match found for "MATCH": training-free point-cloud registration to demos, 1–10 demos; RLBench Plug-Charger 40 %, Insert-Knife 61 % (10 demos); real Inserting-Flower ~27 %; open-loop keyframes. — [arXiv 2409.15517](https://arxiv.org/html/2409.15517)
- Fabrica (arXiv 2506.05168): CAD-driven dual-arm multi-part assembly, planned path + RL residual, joint encoders only (no vision, no F/T); ~80 % of steps without intervention on real robots; whole-assembly success 15 % with zero interventions, 95 % with two; no regrasps/handovers; includes a "Stool" (76.7 % steps in sim). — [arXiv 2506.05168](https://arxiv.org/html/2506.05168)
- Manual2Skill (Tie et al., RSS 2025†, arXiv 2502.10090): VLM manual parsing + pose prediction on two xArm6; in real experiments "human experts manually perform the insertion action"; screws not handled; needs scanned meshes. — [arXiv 2502.10090](https://arxiv.org/html/2502.10090)
- ConCent (arXiv 2606.30268): real-to-sim-to-real RL with contact-event sequence from one demo as reward; abstract only read, no numbers. — [arXiv 2606.30268](https://arxiv.org/abs/2606.30268)

**Screwing / threading / twisting specifically**
- FurnitureBench screwing: 0–90 % by furniture (§1); TRANSIC Screw 85 %; FORGE M16 nut 0.69.
- "Failure Forecasting Boosts Robustness of Sim2Real Rhythmic Insertion Policies" (Liu et al., IROS 2025 per snippet, arXiv 2507.06519): nut tightening with a wrench as repeated insert–rotate ≥ 60°–lift–reset cycles; RGB-D only (FoundationPose tracking), KUKA iiwa; wrench opening 1–2 mm larger than nut; real single-insertion success 92–94 % object-centric, 96–100 % with failure forecasting, vs IndustReal 23–37 %; rotation and reset are open-loop; bolt rigidly fixed. — [arXiv 2507.06519](https://arxiv.org/html/2507.06519v1)
- DexScrew (Hsieh et al., arXiv 2512.02011; ICRA 2026 per snippet): multi-finger nut-bolt fastening and screwdriving, no vision, fingertip tactile; sim-trained finger skill + skill-assisted VR teleop (50–72 demos) + BC; progress 95–98.75 % with tactile + history vs 30–75 % without; direct sim-to-real screwdriving 41.6 % and never completes. Nut is pre-installed and screwdriver pre-inserted; authors say long-horizon assembly "will require vision sensing and possibly high-accuracy force-torque sensing". — [arXiv 2512.02011](https://arxiv.org/html/2512.02011v1)
- ScrewMimic (Bahety et al., RSS 2024†, arXiv 2405.03666): bimanual motion as a 1-DoF screw axis from ONE RGB-D human video, refined on robot by CEM with a wrist F/T-based reward; ~90 % over six tasks (2–3/3 each); direct execution of the video-derived action "will probably fail" (no number). — [arXiv 2405.03666](https://arxiv.org/html/2405.03666)
- Twisting Lids Off with Two Hands (Lin et al., CoRL 2024†, arXiv 2403.02338): sim-to-real RL, two Allegro hands, vision only (two tracked keypoints from one depth camera); household lid removal 33.75 % overall. — [arXiv 2403.02338](https://arxiv.org/html/2403.02338)
- Hybrid Control for Robotic Nut Tightening (Kovalenko, arXiv 2511.21366): parallel gripper with regrasp cycles over hex faces, hybrid force/position on the bolt-axis moment (0.2 N·m), needs F/T; simulation only, oracle perception; "success" = one turn. — [arXiv 2511.21366](https://arxiv.org/html/2511.21366v1)
- FACTR 2 cap screwing on bimanual Piper: task progress 0.440 → 0.525 with estimated torque input (§4). — [arXiv 2606.12406](https://arxiv.org/html/2606.12406)

**Peg-in-hole from vision (no force input to the policy)**
- Pose-guided IL (Sun et al., arXiv 2505.09424): diffusion policy on the relative SE(3) pose of the two objects from RGB-D FoundationPose tracking; low-cost AgileX Cobot Mobile ALOHA arm "with passive compliance but no force sensors"; 7–10 human video demos; clearances 0.28 / 0.08 / 0.03 / 0.01 mm → RPDP 100/90/90/70 %, USB-C 100 %; avg 91.7 % vs ACT 1.7 % (10 trials each). Limits: small parts such as screws cannot be pose-tracked; occlusion. — [arXiv 2505.09424](https://arxiv.org/html/2505.09424v1)
- Learning to Fill the Seam by Vision (Xie et al., arXiv 2204.07776): sim-trained, one RGB camera for x/y/yaw, but a wrist F/T sensor still regulates z contact; real ~0.6 mm clearance, 62–67 % at 5–10 mm initial error. — [ar5iv 2204.07776](https://ar5iv.labs.arxiv.org/html/2204.07776)
- AutoMate / IndustReal / "Failure Forecasting" run without F/T sensors at 0.5–2 mm clearance but rely on Franka/iiwa impedance or force-limited control.

**Learning compliance from demonstrations**
- Adaptive Compliance Policy (Hou et al., ICRA 2025†, arXiv 2410.09309): diffusion policy outputs reference pose + virtual target + stiffness, admittance control on UR5e + ATI F/T; kinesthetic demos (230 / 200); 96 % and 93.75 % vs stiff policy 14 % and compliant-uniform 23 %/43.75 %. — [arXiv 2410.09309](https://arxiv.org/html/2410.09309)
- Comp-ACT (Kamijo et al., IROS 2024†, arXiv 2406.14990): ACT + stiffness output on position-controlled UR5e via forward-dynamics compliance control; 20–30 VR demos with vibration haptics; with/without F/T input: pick-and-insert 70/35 %, bimanual peg (cylinder) 100/40 %, cuboid 70/50 %. — [arXiv 2406.14990](https://arxiv.org/html/2406.14990)
- DIPCOM (Aburub et al., arXiv 2410.19235): diffusion version; bimanual round/cuboid peg insertion 100 %/95 % (same as Comp-ACT), 40–60 demos. — [arXiv 2410.19235](https://arxiv.org/html/2410.19235)
- ForceVLA (Yu et al., arXiv 2505.22159): π0 + force token MoE on Flexiv (estimated wrench); 244 Quest 3 trajectories; avg 60.5 % vs π0 37.3 %; plug insertion 80 % vs 45 %. — [arXiv 2505.22159](https://arxiv.org/html/2505.22159)

**Tactile for insertion**
- 3D-ViTac (Huang et al., CoRL 2024†, arXiv 2410.24091): ~$20 piezoresistive pads on ALOHA-style arms; peg insertion step 0.30 (RGB only) → 0.85 with tactile, 30 demos. — [arXiv 2410.24091](https://arxiv.org/html/2410.24091)
- TacDiffusion (Wu et al., arXiv 2409.11047): force-domain diffusion from 1,500 scripted-expert demos, Franka wrench signals; zero-shot 95.7 % on 0.02–0.05 mm clearance pegs. — [arXiv 2409.11047](https://arxiv.org/html/2409.11047)
- SI-Diff (Liu et al., arXiv 2605.12247, 2026): search + insertion with one force-domain diffusion policy; 90.6–97.9 % at 0.1–0.2 mm clearance; tolerates 5 mm x–y misalignment (TacDiffusion 2 mm). — [arXiv 2605.12247](https://arxiv.org/html/2605.12247)
- GelSight/BeadSight USB insertion with tactile pretraining (70–85 %), ReTac-ACT (90 % NIST peg), GelFusion: UNVERIFIED (snippet). — [arXiv 2406.15639](https://arxiv.org/html/2406.15639v1)

### Inferences
- Two independent results (pose-guided IL at 0.01 mm clearance; "Failure Forecasting" at 92–100 %) show that an explicit object-relative pose observation from RGB-D can substitute for both pixels and force on rigid insertions when the arm has some compliance — the opposite of the "force is mandatory" reading of FMB/Comp-ACT, where the comparison is pixels vs pixels + force.
- No paper read here demonstrates thread START plus multi-turn tightening with regrasps on a parallel gripper from demonstrations without F/T or tactile sensing: FORGE assumes known phase and counts a quarter thread, DexScrew pre-installs the nut, Kovalenko is sim-only with F/T, FurnitureVLA uses magnets, Manual2Skill has a human insert.
- Residual/RL refinement results depend on a reset-able, reward-labelled setting (sim twin with CAD, or a real success classifier); neither is free for a no-CAD stool task.

### Gaps
- MimicGen-family results on real screwing: not found.
- HIL-SERL-style results on screwing/threading: not found in the papers read.
- π*0.6/RECAP-class VLA+RL results on precise assembly: not checked (outside the calls made).
- Appendix tables of several papers (TRANSIC baselines, DPPO Fig. 8 numbers, ManiSkill3 baselines) were not read.

---

## 3. How many demonstrations and which teaching interface; does the interface / demonstration quality limit contact-rich success?

### Takeaway
Real-robot assembly results use anywhere from 1 human video to >5,000 teleoperated episodes; the small-data results (≤ 50 demos) all add structure (residual RL, force/tactile, pose representation, bilateral control). There is direct, though small-sample, evidence that the teaching interface changes demonstration quality and downstream policy success on contact-rich steps.

### Cited Findings

| Work | Demos | Teaching interface | Result context |
|---|---|---|---|
| FurnitureBench | 5,100 (219.6 h) | Quest 2 controller + keyboard | full assembly unsolved by BC/IQL — [src](https://ar5iv.labs.arxiv.org/html/2305.12821) |
| JUICER / ResiP / DPPO | 50 per task (sim); ResiP real 10 or 40 | SpaceMouse | [JUICER](https://arxiv.org/html/2404.03729), [ResiP](https://arxiv.org/html/2407.16677) |
| TRANSIC | 20 / 100 / 90 / 17 correction trajectories per skill | SpaceMouse interventions | [src](https://arxiv.org/html/2405.10315) |
| HIL-SERL / ConRFT | 20–30 + interventions, 1–2.5 h / 45–90 min | SpaceMouse | [HIL-SERL](https://arxiv.org/html/2410.21845), [ConRFT](https://arxiv.org/html/2502.05450) |
| FMB | 22,550 | SpaceMouse | [src](https://arxiv.org/html/2401.08553) |
| REASSEMBLE | 4,551 | bilateral haptic device (omega.6) | [src](https://arxiv.org/html/2502.05086) |
| ALOHA (ACT) | 50 (100 for Thread Velcro) | joint-space leader–follower | [src](https://ar5iv.labs.arxiv.org/html/2304.13705) |
| ALOHA Unleashed | 4,005 (gear), 5,247 (finger) | ALOHA 2 leader–follower, 35 operators | [src](https://arxiv.org/html/2410.13126) |
| ACP | 230 / 200 | kinesthetic, with F/T | [src](https://arxiv.org/html/2410.09309) |
| CR-DAgger | 150–405 base + 50–100 corrections | kinesthetic handle on compliant robot | [src](https://arxiv.org/html/2506.16685) |
| Comp-ACT / DIPCOM | 20–30 / 40–60 | VR controllers (vibration haptics in Comp-ACT) | [Comp-ACT](https://arxiv.org/html/2406.14990), [DIPCOM](https://arxiv.org/html/2410.19235) |
| 3D-ViTac / VT-Refine | 30–50 / 30 | ALOHA-style leader–follower with on-screen tactile display / Quest 2 | [3D-ViTac](https://arxiv.org/html/2410.24091), [VT-Refine](https://arxiv.org/html/2510.14930v1) |
| FACTR | 50 | bilateral leader with force feedback (~$1,230 per leader) | [src](https://arxiv.org/html/2502.17432) |
| FACTR 2 | 250 per task | bimanual Piper (collection interface not named) | [src](https://arxiv.org/html/2606.12406) |
| Bi-ACT / Yamane et al. | 5 (expanded to 50) / 10 per task | sensorless 4-channel bilateral control | [Bi-ACT](https://arxiv.org/html/2411.09942), [Yamane](https://arxiv.org/html/2507.06174) |
| FILIC | 30 real | VR with AR force arrows | [src](https://arxiv.org/html/2509.17053v1) |
| DexScrew | 50 / 72 | Quest VR with sim-trained skill assistance | [src](https://arxiv.org/html/2512.02011v1) |
| ScrewMimic / pose-guided IL | 1 / 7–10 | human RGB-D video | [ScrewMimic](https://arxiv.org/html/2405.03666), [pose-guided](https://arxiv.org/html/2505.09424v1) |
| ForceVLA / FurnitureVLA | 244 total / 50–100 real | Quest 3 | [ForceVLA](https://arxiv.org/html/2505.22159), [FurnitureVLA](https://arxiv.org/html/2607.01212) |

Evidence that interface / demo quality limits contact-rich success:
- RLDG: human demonstrations "often lack the precision and repeatability needed for contact-rich manipulation tasks"; 900 human demos plateau at 90 % where 150 RL rollouts reach 100 %. — [arXiv 2412.09858](https://arxiv.org/html/2412.09858)
- FACTR user study: force-feedback leader vs un-actuated leader gave 64.7 % higher task completion rate, 37.4 % shorter completion time, 83.3 % better ease-of-use rating (absolute values only in a figure). — [arXiv 2502.17432](https://arxiv.org/html/2502.17432)
- HapCompass (Tan et al., ICRA 2026): key-insertion teleop success 63.2 % (vision only) → 100 % (directional haptic cue); policies from 10 demos: 90 % with the device vs 60 % with controller vibration, peak force 24.6 N vs 65.8 N (authors call it preliminary). — [arXiv 2603.30042](https://arxiv.org/html/2603.30042v1)
- Cuan et al.: wrist-force → vibration haptics; demonstrators 9.5 % higher success, policy 11 % better overall (door opening). — [arXiv 2211.03020](https://arxiv.org/html/2211.03020v2)
- "How to Train Your Robots?" (Li, Cui, Sadigh, arXiv 2503.07017): kinesthetic data gave the best policies on two tasks but the WORST on the contact-rich one, because replaying kinesthetic poses under contact did not reproduce the forces and the lab had no force sensor; mixed kinesthetic + teleop data beat single-modality by ~20 %. — [arXiv 2503.07017](https://arxiv.org/html/2503.07017v1)
- ALOHA: joint-space leader–follower was chosen because fine manipulation happens near singularities where IK fails on a 6-DoF arm, and the leader's mass damps hand tremor; "better precision than with a VR controller" (authors' statement, no number). — [ar5iv 2304.13705](https://ar5iv.labs.arxiv.org/html/2304.13705)
- ALOHA Unleashed: keeping the 50 % shortest (cleanest) episodes raised ShirtEasy 30 → 55 %, but the shortest 25 % dropped to 40 %; less data hurts sharply (70 → 20 → 0 % at 100/50/25 %). — [arXiv 2410.13126](https://arxiv.org/html/2410.13126)
- JUICER: lack of depth perception during teleoperation is "a major impediment"; an undo button and a projected laser dot were added to make 50 demos feasible. — [arXiv 2404.03729](https://arxiv.org/html/2404.03729)
- CR-DAgger: on-policy delta corrections beat take-over corrections by 45 points; when corrections are small (gear insertion), robot tracking error causes the human's intent to be mis-recorded. — [arXiv 2506.16685](https://arxiv.org/html/2506.16685)
- VT-Refine: going from 30 to 50 demos gave limited gains because "the bottleneck is fine insertion adjustments". — [arXiv 2510.14930](https://arxiv.org/html/2510.14930v1)
- DexScrew: direct teleoperation of the fine skill was replaced by a triggered sim-trained skill; authors still call teleoperation the constraint on scaling. — [arXiv 2512.02011](https://arxiv.org/html/2512.02011v1)
- Tsuji et al. survey: robot dynamics interfere with the demonstrator's skill, so bilateral-control "transparency" is essential; video is "hard to extract low-level control skills" from, which matters more for contact-rich tasks. — [arXiv 2506.13498](https://arxiv.org/html/2506.13498v1)
- FOMI (arXiv 2610.19839): sensor-free mechanical force-feedback handheld interface, ~29 % (robot-free) and ~18 % (teleop) collection-efficiency gain on four contact-rich tasks; abstract only. — [arXiv 2610.19839](https://arxiv.org/abs/2610.19839)
- TacGELLO reports the effect of tactile feedback as still unresolved (single operator): UNVERIFIED (snippet). — [arXiv 2610.05583](https://arxiv.org/pdf/2610.05583)

### Inferences
- The literature read contains no controlled study of camera-based bare-hand (vision-only) teleoperation against leader–follower or haptic interfaces on insertion or thread start; the nearest evidence is HapCompass's vision-only teleop condition (63 % on key insertion) and the ALOHA authors' unquantified VR comparison.
- Two workable responses to "the human cannot demonstrate the contact phase well" recur: (i) do not teleoperate it at all (human video → pose trajectory, as in pose-guided IL and ScrewMimic; or a triggered skill as in DexScrew), (ii) let RL or corrections supply the contact phase (HIL-SERL, RLDG, CR-DAgger).

### Gaps
- No paper found that measures demonstration quality as a function of teaching interface specifically for screwing / thread start.
- Per-task intervention counts for HIL-SERL were not tabulated in the text read.

---

## 4. Low-cost, position-controlled arms without F/T sensors

### Takeaway
mm-level friction-fit insertion has been shown on ALOHA-class arms from vision alone, but only with thousands of demonstrations; with tens to hundreds of demonstrations the published low-cost results add a signal (tactile pads, current-derived torque, bilateral force estimates, or RGB-D relative pose). FACTR 2 (2026) is the one result found on AgileX Piper arms for insertion/assembly/screwing-type tasks.

### Cited Findings
- ALOHA (Zhao et al., RSS 2023†, arXiv 2304.13705): ViperX arms with stated accuracy 5–8 mm, Dynamixel position PID, no force sensing; 50 demos; Slot Battery 96 %, Open Cup 84 %, Thread Velcro 20 % (3 mm × 25 mm loop); "Millimeters of error would lead to task failure"; hardware cannot do high-force tasks. — [ar5iv 2304.13705](https://ar5iv.labs.arxiv.org/html/2304.13705)
- ALOHA Unleashed (Zhao et al., CoRL 2024†, arXiv 2410.13126): authors state the arms "have low precision and lack force-torque feedback", policies use vision only; gear insertion ("millimeter precision with a friction fit") 95 % / 75 % / 40 % for 1 / 2 / 3 gears from 4,005 demos; finger replacement 75 % from 5,247 demos; 50-step chunks executed open-loop; 265 h training on 64 TPUs per task. — [arXiv 2410.13126](https://arxiv.org/html/2410.13126)
- FACTR 2 (Oh et al., arXiv 2606.12406, v2 Aug 2026): NEXT estimates external joint torque as (K·motor current) − (LSTM prediction of free-space torque from a 50-step history of position, velocity and tracking error), trained in ~1 min from ~10 min of free motion. Free-space L1 error 0.018 ± 0.012 Nm vs 0.248 Nm for a disturbance observer and 0.435 Nm for FILIC's model. Policy experiments on a bimanual AgileX Piper setup, 250 demos/task, five tasks: LEGO assembly, NIST belt assembly, NIST insertion, tool clean-up (screwdriver insertion), cap screwing. Task progress with torque input (ACT): NIST insertion 0.220 → 0.567 (raw current instead: 0.431); cap screwing 0.440 → 0.525; belt assembly 0.220 → 0.347, and → 0.687–0.770 when pre-contact/contact segments are up-sampled (FIRST). Contact accuracy on the Piper was not measured; low-level control mode on the Piper not stated; absolute scale depends on the torque constant K. — [arXiv 2606.12406](https://arxiv.org/html/2606.12406)
- Pose-guided IL on an AgileX Cobot Mobile ALOHA arm without force sensors: 0.01–0.28 mm clearance insertions at 70–100 % from 7–10 human video demos (§2). — [arXiv 2505.09424](https://arxiv.org/html/2505.09424v1)
- 3D-ViTac on ALOHA-style arms: peg insertion 0.30 → 0.85 with ~$20 tactile pads. — [arXiv 2410.24091](https://arxiv.org/html/2410.24091)
- VT-Refine on WidowX pair: in-air AutoMate insertion up to 0.75–0.95 with tactile + sim RL. — [arXiv 2510.14930](https://arxiv.org/html/2510.14930v1)
- Bi-ACT / ALPHA-α (Kobayashi et al., arXiv 2411.09942): Dynamixel XM430 arms (~$8.9k system) in current mode at 1 kHz; DOB + reaction-force observer for sensorless 4-channel bilateral control; policy predicts leader position/velocity/torque; bimanual Open Cap 80 %, egg handling 80 % (5 trials, no position-only baseline for bimanual). — [arXiv 2411.09942](https://arxiv.org/html/2411.09942)
- Yamane et al. (IEEE Access 2026, arXiv 2507.06174): CRANE-X7, no torque sensors, 1 kHz, identified dynamics + minimal-order disturbance observer (50 rad/s cutoff); ACT with 10 demos: nut turning 0/5 without force → 5/5 with estimated force input; dual-arm place 0/25 → 14/25 (force input) → 25/25 (force input + output). — [arXiv 2507.06174](https://arxiv.org/html/2507.06174)
- SO-101 VLA benchmark (Yu & Qiu, arXiv 2606.08881): 100 demos/task; "Precision Pen Placement" (pen into holder): ACT 50 %, SmolVLA 45 %, π0.5 65 %, Wall-X 80 %; paper attributes failures to actuator noise, backlash, latency and limited repeatability. — [arXiv 2606.08881](https://arxiv.org/html/2606.08881)
- RISE on PiPER ("precision box assembly", 95 %): UNVERIFIED (snippet, vendor forum post). — [Open Robotics Discourse](https://discourse.openrobotics.org/t/embodied-intelligence-upgraded-self-improving-robot-policies-via-rise-world-model-reasoning/55125)

**Documented PiPER facts (manufacturer SDK; nothing assumed beyond these)**
- SDK licence MIT; CAN at 1 Mbps (fixed); README warns "The MIT protocol for controlling individual joints is an advanced feature; misuse of this protocol can damage the robot arm!"; firmware ≥ 1.8-8 uses `C_PiperInterface_V3`. — [piper_sdk README](https://github.com/agilexrobotics/piper_sdk)
- `JointMitCtrl(motor_num, pos_ref, vel_ref, kp, kd, t_ref)`: pos_ref rad [-12.5, 12.5], vel_ref [-45, 45], kp [0, 500] (reference 10), kd [-5, 5] (reference 0.8), t_ref [-8, 8]; MIT move mode 0x04 "Based on version V1.5-2 and later"; `is_mit_mode` 0xAD. — [INTERFACE_V2.MD](https://raw.githubusercontent.com/agilexrobotics/piper_sdk/master/assets/V2/INTERFACE_V2.MD)
- Feedback `GetArmHighSpdInfoMsgs()` per motor: speed (0.001 rad/s), current (0.001 A), position, effort ("Torque converted using a fixed coefficient", 0.001 N·m); low-speed message gives driver voltage, temperatures, bus current. No fixed feedback/control rate is documented; a Q&A demo mentions a CAN frame rate "around 3040" for a single arm. Teaching (drag) mode and master–slave configuration exist. — [INTERFACE_V2.MD](https://raw.githubusercontent.com/agilexrobotics/piper_sdk/master/assets/V2/INTERFACE_V2.MD), [Q&A.MD](https://raw.githubusercontent.com/agilexrobotics/piper_sdk/master/assets/Q%26A.MD)
- Q&A §3.1–3.2: MIT mode adds parallel position and velocity loops to a feed-forward torque; "When you send a target torque, the actual torque the motor executes is 4 times the input value"; for firmware 1.8-2 and earlier, feedback effort of J1–3 must be multiplied by 4, J4–6 used as is. — [Q&A.MD](https://raw.githubusercontent.com/agilexrobotics/piper_sdk/master/assets/Q%26A.MD)
- User reports (not manufacturer-confirmed): pure torque command works by zeroing the other arguments; scaling 0.25 for J1–3 and 1.25 for J4–6 tracked best on firmware V1.8-2; no maintainer reply; control-loop architecture and torque-tracking accuracy unanswered. — [piper_sdk issue #91](https://github.com/agilexrobotics/piper_sdk/issues/91)

### Inferences
- Motor current and a derived effort value ARE exposed by the PiPER SDK, and a per-joint MIT (impedance-like) command exists; what remains unknown is torque accuracy, loop rate/latency, friction/backlash in the gearing and the firmware-dependent scaling — i.e. whether a classical DOB is usable. FACTR 2's own comparison (DOB 0.248 Nm vs learned 0.018 Nm free-space error) suggests unmodelled free-space torque is large on this class of arm.
- The data-hungry route (ALOHA Unleashed: 4–5k demos per task, open-loop 1 s chunks) is not reachable for a small lab; the reachable published routes at ≤ 250 demos all rely on an added contact or pose signal.

### Gaps
- PiPER repeatability/backlash figures and MIT-mode torque bandwidth: not found in the SDK docs read.
- Whether FACTR 2 ran the Piper in position or MIT mode, and its absolute success (only task progress) on screwing: not stated in the text read.
- No peer-reviewed SO-100/Koch result on tight-clearance insertion was found (snippets only).

---

## 5. Control-side substitutes for missing force sensing, and their combination with imitation learning (2024–2026)

### Takeaway
Sensorless force/torque estimation feeding a learned policy became an active line in 2025–2026 (Bi-ACT, Yamane et al., FILIC, Minimalist Compliance Control, FACTR 2), and every one of them reports gains over position-only policies on contact tasks. Visual servoing appears mainly as a coarse-alignment stage before a learned or force-domain insertion policy; no work was found that couples an adaptive/uncertainty-aware controller or a formal visual-servo loop with an imitation policy for threading.

### Cited Findings
- Sensorless estimation + IL (details in §4): Yamane et al. nut turning 0/5 → 5/5 with DOB-estimated force — [arXiv 2507.06174](https://arxiv.org/html/2507.06174); Bi-ACT with DOB/RFOB — [arXiv 2411.09942](https://arxiv.org/html/2411.09942); FACTR 2 with current-based learned estimator on Piper — [arXiv 2606.12406](https://arxiv.org/html/2606.12406).
- Yamane et al. state the limits of the DOB route on cheap arms: encoder quantization limits the observer cutoff, the constant-disturbance assumption is "not strictly satisfied" in contact, and force is over-estimated at high contact forces. — [arXiv 2507.06174](https://arxiv.org/html/2507.06174)
- FILIC (Ge et al., arXiv 2509.17053): AIRBOT Play 6-DoF arm in MIT mode at 2 kHz; EE wrench = pseudo-inverse Jacobian-transpose of (measured joint torque − MuJoCo digital-twin inverse dynamics); charging-plug insertion (30 real demos): position only 46.7 %, + joint torque 63.3 %, + estimated EE force 80.0 %; estimator accuracy not quantified; translation-only. — [arXiv 2509.17053](https://arxiv.org/html/2509.17053v1)
- Minimalist Compliance Control (Shi et al., arXiv 2603.00913, 2026): external wrench from motor current or even raw PWM via a motor model + Jacobian, fed to task-space admittance on position-controlled servos; force MAE 0.69 ± 0.73 N (Dynamixel humanoid) and 1.05 ± 1.60 N (ARX X5 QDD arm) against an ATI Mini45; diffusion policy with 200 demos collected under the compliance controller: 16/20 vs 8/20 for position control. Limits: quasi-static assumption, stiction/backlash unmodelled, not for non-backdrivable actuators. Piper not tested. — [arXiv 2603.00913](https://arxiv.org/html/2603.00913)
- FACTR (Liu, Li et al., RSS 2025†, arXiv 2502.17432): joint-torque input + curriculum that blurs vision early in training: 87.5 % vs 61.2 % (force, no curriculum) vs 21.3 % (vision only) on unseen objects; without the curriculum the policy tends to ignore force. — [arXiv 2502.17432](https://arxiv.org/html/2502.17432)
- Compliance on position-controlled robots + IL: Comp-ACT (FDCC on UR5e), ACP and CR-DAgger (admittance on UR5/UR5e) — all with a real F/T sensor (§2).
- Learning-enhanced wrench observer (Chen et al., arXiv 2610.28769, Oct 2026): NN-compensated observer + hybrid pose/force control, sensorless; not combined with IL; abstract only. — [arXiv 2610.28769](https://arxiv.org/abs/2610.28769)
- NeuralActuator (RSS 2026; actuator model for low-cost servos predicting torque surrogate, EE force and contact probability): UNVERIFIED (snippet). — [project page](https://people.csail.mit.edu/frankzydou/projects/NeuralActuator/)
- Visual servoing: SI-Diff states visual-servo accuracy "is typically limited to the millimeter level" in cost-constrained settings and therefore uses force-domain search for sub-mm insertion — [arXiv 2605.12247](https://arxiv.org/html/2605.12247). "Learning to Fill the Seam by Vision" servoes x/y/yaw from one RGB camera at ~0.6 mm clearance but keeps a force loop on z — [ar5iv 2204.07776](https://ar5iv.labs.arxiv.org/html/2204.07776). Pose-guided IL closes the loop on tracked relative pose rather than image features and reaches 0.01 mm clearance — [arXiv 2505.09424](https://arxiv.org/html/2505.09424v1).
- RodForesight (bounded visual servoing stage, then world-model diffusion policy for rod insertion; radial error ≤ 0.5 mm criterion), DiffusionVS, VGM-VS, DOME (one-shot IL with learned visual servoing, 2022): UNVERIFIED (snippet). — [arXiv 2609.12103](https://arxiv.org/pdf/2609.12103)

### Inferences
- The recurring empirical fact — a contact signal helps only if the policy is made to use it (FACTR curriculum; FACTR 2 pre-contact up-sampling; force input alone moved belt assembly only 0.22 → 0.35) — is a training-side issue, separate from estimator accuracy.
- Open combinations not found in the search: (i) an adaptive or uncertainty-aware low-level controller under an imitation policy on a low-cost arm; (ii) classical IBVS/PBVS with stability arguments as the alignment layer under a learned assembly policy, evaluated on threads; (iii) estimator comparisons (model-based DOB vs learned) under CONTACT on low-cost arms — FACTR 2 only reports free-space error for the Piper.
- A lab with a DOB/adaptive-control background would be entering a line where the incumbents are learned estimators (NEXT, NeuralActuator) and simple motor models (Minimalist Compliance Control); the stated weak points of those are calibration of the torque constant, robot-specific retraining, stiction/backlash and the quasi-static assumption.

### Gaps
- No 2024–2026 paper was found that combines adaptive control or a formally analysed disturbance observer with a diffusion/ACT/VLA policy for assembly ("not found" after two searches; not proof of absence).
- No learned-or-classical visual-servoing result on thread start was found.
- Contact-phase accuracy of any sensorless estimator on the PiPER: not reported in what was read.

---

## 6. What authors and surveys list as unsolved

### Takeaway
Across papers the same items recur: precise alignment at the insertion/thread-start instant, fastening itself, long-horizon accumulation of small errors, dependence on CAD/digital twins and reward classifiers, scarcity of suitable contact-rich demonstration technology, and force observability from vision.

### Cited Findings
- Survey (Tsuji et al., arXiv 2506.13498, June 2025): lists the "highly nonlinear nature of contact-rich dynamics", the "scarcity of technologies suitable for data-collection of contact-rich tasks", partial observability when relying on vision alone, third-person imitation gaps, "data efficiency and generalization", sim-to-real, and "precise force regulation amid variable contact conditions"; calls for "development of adaptive control strategies" and "efficient learning methods from limited training data"; says using foundation models where force must be regulated "remains to be a challenge". It does not discuss sensorless force estimation or screwing. — [arXiv 2506.13498](https://arxiv.org/html/2506.13498v1)
- Other 2025 surveys (safe learning for contact-rich tasks, arXiv 2512.11908; interactive IL for dexterous manipulation, Frontiers 2025): UNVERIFIED (snippet); reported themes are benchmark standardisation, safety, generalisation across contact dynamics. — [arXiv 2512.11908](https://arxiv.org/pdf/2512.11908)
- FurnitureBench: full assembly unsolved; insertion alignment and screwing of round parts. — [ar5iv 2305.12821](https://ar5iv.labs.arxiv.org/html/2305.12821)
- FurnitureVLA (Nov 2026): magnets "only test pre-insertion alignment rather than fastening"; translation tolerance is the binding constraint; mobile bases and tool use open. — [arXiv 2607.01212](https://arxiv.org/html/2607.01212)
- Manual2Skill: automated fastening "depends heavily on force and tactile sensing" and is left out; needs part meshes. — [arXiv 2502.10090](https://arxiv.org/html/2502.10090)
- DexScrew: thread start is bypassed (nut pre-installed); long-horizon assembly needs vision and possibly high-accuracy F/T. — [arXiv 2512.02011](https://arxiv.org/html/2512.02011v1)
- FORGE: nut threading assumes known initial orientation; training unstable at high pose noise; a single force threshold does not fit all phases. — [arXiv 2408.04587](https://arxiv.org/html/2408.04587)
- AutoMate / SPARR / Fabrica: no regrasping, plug pre-grasped, meshes/CAD required, insertion-only; whole-assembly success without interventions only ~15 % in Fabrica. — [AutoMate](https://arxiv.org/html/2407.08028), [SPARR](https://arxiv.org/html/2602.23253), [Fabrica](https://arxiv.org/html/2506.05168)
- ResiP: residual corrections cannot repair base-policy OOD states; saturates at 70–77 % under medium randomisation. — [arXiv 2407.16677](https://arxiv.org/html/2407.16677)
- HIL-SERL: extension to much longer horizons uncertain; little randomisation tested. ConRFT/RLDG: need a reward classifier; policies specialise. — [HIL-SERL](https://arxiv.org/html/2410.21845), [ConRFT](https://arxiv.org/html/2502.05450), [RLDG](https://arxiv.org/html/2412.09858)
- Pose-guided IL: small parts such as screws cannot be pose-tracked; occlusion breaks tracking. — [arXiv 2505.09424](https://arxiv.org/html/2505.09424v1)
- REASSEMBLE: 1.3 cm goal error from a generic diffusion policy is far from insertion precision; multimodal fusion under-explored. — [arXiv 2502.05086](https://arxiv.org/html/2502.05086)
- IKEA Manuals at Work: part pose/segmentation in real assembly video is far from solved (IoU 0.09–0.16), look-alike parts and occlusion. — [arXiv 2411.11409](https://arxiv.org/html/2411.11409)
- FACTR / FACTR 2 / ForceVLA: joint-torque signals are noisy for subtle forces; estimated wrench lacks precision; validation on low-cost platforms named as future work by ForceVLA. — [FACTR](https://arxiv.org/html/2502.17432), [ForceVLA](https://arxiv.org/html/2505.22159)

### Inferences
- Gaps that match a lab with two low-cost position-controlled arms, one RGB-D camera, no F/T and no CAD, and that the read literature leaves open:
  1. Thread start and multi-turn tightening with regrasps on a parallel gripper, learned from demonstrations, without F/T or tactile — explicitly excluded or bypassed by FurnitureVLA, Manual2Skill, DexScrew, FORGE, Fabrica.
  2. CAD-free object-relative pose (or screw-axis) representations extracted from human RGB-D video for screw-type parts — pose-guided IL shows the representation works for insertion (but notes screws are too small to track; legs are not), ScrewMimic shows the screw-axis idea needs on-robot refinement with F/T.
  3. A teaching-interface study: vision-based bare-hand teleoperation vs alternatives, measured on the contact phase and on downstream policy success — no such controlled comparison found.
  4. Evaluation on the new open UTTER data (G1 robot episodes + human RoboCap video) and on IKEA Manuals at Work / REASSEMBLE for perception and segmentation, where baselines are missing or weak.
- Items 1–2 would need care to avoid single-scene tuning: the public benchmarks with screwing (FurnitureSim one_leg / round_table / lamp, NIST nut threading, FACTR 2 cap screwing) use different parts and could serve as unseen-part checks.

### Gaps
- A dedicated 2025–2026 survey on robotic ASSEMBLY learning (as opposed to contact-rich IL in general) was not found/opened.
- Only the first and second halves of the Tsuji survey were machine-read; it has no explicit "open problems" section, so the list above is assembled from its conclusion and application sections.
