# Long-horizon and furniture assembly by robots: literature notes

Search date: 2026-12-06. Scope: 2021 - Dec 2026 plus a few seminal older works.
Companion file: `assembly.json` (same entries, machine-readable).

How to read this file

- Every entry was checked by opening its arXiv abstract page, arXiv HTML full text, project page or proceedings page. Facts are taken from those pages only.
- `venue_verified = no` means the venue could not be confirmed on an arXiv / project / proceedings page.
- "null" or "not read" means the page(s) opened did not give the information. arXiv HTML pages were read up to about 100,000 characters, so appendices of long papers were usually not read.
- Relevance: 3 = must read, 2 = related, 1 = background.
- Counts: 55 entries (16 must read, 24 related, 15 background); venue confirmed for 51.

Contents

1. Table: reported success on FurnitureBench tasks
2. Table: what the main systems need (CAD, simulator, force sensing, markers) and how demonstrations were collected
3. Notes by sub-theme (A - H)
4. Seen but not entered
5. Could not verify
6. Gaps

## 1. Reported success on FurnitureBench tasks

FurnitureBench parts are 3D-printed, scaled-down models; one_leg = grasp the table top into the corner, pick a leg, insert it, screw it in (5 phases). "low / med / high" are the benchmark's initial-pose randomness levels. Numbers are as reported by each paper; they are not directly comparable across rows (different inputs, randomness and evaluation counts).

### Real robot

| Method | Task | Success | Demonstrations | Source |
|---|---|---|---|---|
| BC, IQL (benchmark baselines) | full furniture (8 models) | 0: "neither BC nor IQL achieve a single part assembly" | 100-250 teleoperated demos per furniture and randomness level | FurnitureBench, arXiv 2305.12821 |
| IQL + R3M | one_leg, low randomness | 40% (about 4 of 5 phases); inserting fails most | 1,000 teleoperated demos (Quest 2 + keyboard) | FurnitureBench, arXiv 2305.12821 |
| ResiP distilled to images | one_leg | 5/10 and 6/10; insert 6-7/10, screw 5-6/10 | 40 real demos + about 350-400 simulated rollouts | ResiP, arXiv 2407.16677 |
| Diffusion policy, real data only | one_leg | 2/10 and 3/10 | 40 real demos | ResiP, arXiv 2407.16677 |
| DPPO (state input, zero-shot from simulation) | one_leg | 16/20 | 50 simulated demos + RL fine-tuning | DPPO, arXiv 2409.00588 |
| TRANSIC (simulation policy + residual from corrections) | square-table skills | stabilize 100%, reach-and-grasp 95%, insert 45%, screw 85% | 17-100 corrected trajectories per skill (SpaceMouse) | TRANSIC, arXiv 2405.10315 |
| TEST (tactile, offline RL over scripted skills) | one_leg on a Kinova Gen3 | 0.9 (scripted heuristic 0.7) | 2,000 scripted real trajectories, no human demos | arXiv 2404.17684 |
| QDP (VLM planner + point-cloud diffusion policy) | one_leg on a Kinova Gen3 | 7/18 | 300 scripted simulated demos | arXiv 2509.18686 |
| Play2Perfect (22-DoF hand, leg 3x longer) | Screw-Leg | insertion 7/10, screwing 5/7 given insertion | none (RL in simulation) | arXiv 2606.26428 |

### Simulation (FurnitureSim)

| Method | Task | Success | Demonstrations | Source |
|---|---|---|---|---|
| Diffusion Policy BC, image input | one_leg / round_table / lamp / square_table | 59 / 18 / 6 / 6 % (average) | 50 SpaceMouse demos per task | JUICER, arXiv 2404.03729 |
| JUICER (augmentation + collect-and-infer), image input | same | 74 / 32 / 28 / 15 % (average) | 50 demos per task + synthetic augmentation | JUICER, arXiv 2404.03729 |
| Diffusion Policy, state input | one_leg / round_table / lamp, low and med | 54, 26 / 12, 4 / 7, 2 % | 50 demos per task | ResiP, arXiv 2407.16677 |
| ResiP (residual PPO on frozen diffusion policy) | same | 98, 76 / 94, 77 / 97, 70 % | 50 demos + RL | ResiP, arXiv 2407.16677 |
| DPPO | one_leg / lamp / round_table | 57 -> 97, 12 -> 87, 1 -> 86 % (randomness level not given on the page read) | 50 demos + RL | DPPO project page, arXiv 2409.00588 |
| IN-RIL | one_leg low, med / round_table low / lamp low, med | 0.94, 0.82 / 0.93 / 0.98, 0.67 | 50 demos + RL | arXiv 2505.10442 |
| KORR | one_leg low, med, high / round_table low, med / lamp low, med | 98.7, 87.2, 44.0 / 96.8, 67.2 / 89.7, 74.5 % | not stated | arXiv 2509.12562 |
| DIA (vs DPPO) | one_leg med / lamp med | 0.82 (0.79) / 0.47 (0.35) | 50 demos | arXiv 2609.12245 (table row only, not in the JSON) |
| QDP | one_leg | 32% overall; insert 0.59, screw 0.80 | 300 scripted demos | arXiv 2509.18686 |

Observations that follow directly from the tables

- No paper reports a full multi-leg FurnitureBench model (square_table, desk, chair ...) completed on a real robot with a success rate. TRANSIC shows a square table as a long-horizon demo; JUICER reaches about 15% on square_table in simulation.
- In every paper that reports stages, insertion (aligning the leg before release) is the weakest stage; screwing fails next.
- All simulation numbers above 90% use reinforcement learning in a simulator of the parts on top of 50 demonstrations. Pure imitation from 50 demos stays at 54-59% on one_leg and below 20% on the other tasks; 10,000 demos gave 56% on round_table (ResiP).

## 2. What the main systems need, and how their demonstrations were collected

| System | Real robot result | CAD / simulator of the parts | Force / tactile | Markers | Demonstrations and interface |
|---|---|---|---|---|---|
| FurnitureBench | one_leg 40% | printed CAD + FurnitureSim | no | AprilTags on parts (reward, reset) | 5,100 demos, 219.6 h, Quest 2 controller + keyboard |
| ResiP | one_leg 5-6/10 | yes (training only) | no | no | 50 sim demos (SpaceMouse); 10-40 real demos |
| TRANSIC | insert 45%, screw 85% | yes | no | no | 17-100 corrections per skill (SpaceMouse) |
| HIL-SERL | IKEA shelf 10/10 (3 stages chained) | no | optional wrench in observation | no | 20-30 demos + 1-2.5 h supervised RL per stage (SpaceMouse) |
| FurnitureVLA | LACK 73-93%, IVAR 40% (magnets instead of fasteners) | 3D models for co-training in simulation | no | coloured tape | 50-100 real demos, Meta Quest 3 VR |
| Manual2Skill | 60-85% completion, human does the insertion | scanned meshes of every part | no | no | none |
| ARCH | 55% on 9-object FMB board | CAD + simulator | wrist force-torque sensor | no | about 10 keyboard-selected primitive sequences |
| Fabrica | 80% per step, 15% full assemblies without help | CAD + simulators + fixtures | no | no | none |
| VT-Refine | bimanual insertion 0.75-0.95 | CAD + tactile simulation | tactile pads | no | 30 real demos, leader-follower (ALOHA-style) |
| FORGE | M16 nut 69%, gearbox 3/5 | simulated assets | joint-torque force estimate | no | none |
| Residual Copilot | nut threading 40% -> 100% in a side-by-side demo | simulated twin of the task | wrist force-torque sensor | no (FoundationPose tracking) | GELLO leader arm; under 5 min of teleoperation to fit the operator model |
| DexScrew | nut / screwdriver about 95% progress | simplified simulation only | fingertip tactile | no | 50-72 skill-assisted teleoperation trajectories (Quest controller) |
| Play2Perfect | screw leg 5/10 overall | CAD + simulator | no | coloured tape | none |
| BrickCraft-Duo | 3/5-5/5 on 4-9 step brick builds | no | force in state | no | 790 single-step demos (SpaceMouse) + corrections |
| RL Token | screw insertion 20% -> 65% | no | no | no | 1-10 h demos + up to 5 h supervised real RL |
| RoboTTT | 10-stage toy assembly 2/10 | no | no | no | 5-8 h teleoperated data per task |

No verified assembly paper collected its demonstrations by camera-based bare-hand teleoperation. The interfaces found are SpaceMouse, VR controllers, leader-follower arms (ALOHA-style, GELLO), keyboard primitive selection, and scripted or planner-generated demonstrations.

## 3. Notes by sub-theme

### A. Furniture assembly benchmarks and datasets

#### FurnitureVLA: Learning Long-Horizon Bimanual Furniture Assembly with Vision-Language-Action Model

- First author / year: Chenyang Ma, 2026
- Venue: arXiv preprint (2026); project page lists "The Action Gap Workshop @ CoRL 2026" (venue_verified = yes; source https://dannymcy.github.io/furniturevla/)
- Link: arXiv 2607.01212 (https://arxiv.org/abs/2607.01212); project https://dannymcy.github.io/furniturevla/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Real-scale IKEA furniture, bimanual: LACK side table (4 subtasks, ~650 steps), KALLAX-style shelf (4 subtasks), IVAR chair (7 subtasks, ~1,550 steps). Simulation (Isaac Gym, FurnitureBench codebase) and real robot (two Kinova Gen3 7-DoF arms with Robotiq grippers; front, rear and two wrist RGB-D cameras). Fasteners are replaced by magnets, so parts attach once aligned; screwing is excluded.
- Success rates and failing stage: Simulation full-assembly success: FurnitureVLA 0.98 LACK / 0.85 KALLAX / 0.56 IVAR (avg 0.80); monolithic fine-tuned pi0.5 0.91 / 0.11 / 0.41 (avg 0.48); zero-shot pi0.5 0; Diffusion Policy avg 0.15; ACT avg 0.34; motion planner 0.66. Real: LACK 0.73 (50 real demos), 0.93 with 50 real + 50 sim; IVAR 0.40 (monolithic pi0.5 0%). Failure analysis (61 failures in 300 sim episodes): grasp 35, insertion misalignment 16, toppling 8, drop 2. Halving the alignment tolerance drops success 0.80 -> 0.65, quartering -> 0.18. Authors: 'physical execution, not coordination, is the main limit'.
- Demonstrations and interface: Simulation: 500 motion-planned demonstrations per furniture. Real: 50 (LACK) and 100 (IVAR) demonstrations by one operator with a Meta Quest 3 VR teleoperation system; IVAR demos average 2.5-3 min each.
- Requirements (CAD / simulator / force sensing / markers): 3D models of the furniture for the simulator (from 3D Warehouse); magnets substituted for fasteners; coloured tape on parts to help the operator; no force/torque sensing; pi0.5 base checkpoint, 8 L40S GPUs for training. Affiliations: MERL (Mitsubishi Electric Research Laboratories), Oxford, UNC Chapel Hill, Amazon.
- Limitations stated: Authors: fixed-base arms limit furniture size; magnets evaluate pre-insertion alignment rather than fastening; mobile bimanual platforms and tool use are open; code / data / simulator release not stated on the paper or project page.
- Summary: First systematic study of real-scale bimanual furniture assembly with a VLA (pi0.5 plus a learned progress signal for subtask switching). Works on magnet-joined LACK / IVAR furniture at 40-93% real success, and explicitly leaves real fastening (screws, dowels) out.

#### Humanoid IKEA Assembly Challenge (IROS 2026 competition, IKEA UTTER table)

- First author / year: Organisers: Jie Tan, Yuchen Xiao, Steve Xie, Michael Cho, Yinbei Li, Santiago Pravisani, 2026
- Venue: IROS 2026 competition (no paper found) (venue_verified = yes; source https://humanoid-ikea-assembly-challenge.github.io/)
- Link: https://humanoid-ikea-assembly-challenge.github.io/
- Code / data: https://huggingface.co/datasets/BitRobot/G1_WBT_Dex1_Building-Children-Table
- Relevance: 3
- Tasks and setup: Assemble the IKEA UTTER children's table (1 top + 4 twist-on legs, hand-tight) on a carpet with a Unitree G1 humanoid, fully autonomous (no teleoperation), one live run per team at IROS 2026 (Pittsburgh, Sept 27 - Oct 1). Checkpoints: inventory (parts identified and staged), partial (legs attached), final (table assembled). Remote G1 labs (Singapore, Shenzhen) for pre-event evaluation.
- Success rates and failing stage: No public leaderboard or numeric scores found. MERL / Mitsubishi Electric team 'MEL-Craft' reports first place (highest score) among about 34 registered teams (a BitRobot post says 9 teams ran); their run used the full 18-minute limit without human intervention and was scored on how far the assembly got - neither source says how many legs were attached or whether the table was completed. Scoring: progress and time against a human reference run, per-touch penalty for human help, damage ends the run.
- Demonstrations and interface: Organisers' data is public on Hugging Face (CC-BY-4.0, no gating shown): BitRobot/G1_WBT_Dex1_Building-Children-Table - 533 teleoperated episodes, about 6.28 M frames at 30 fps (about 58 h by that count), 8 cameras, Unitree G1 with Dex1-1 parallel grippers, LeRobot format, 212 GB; raw ROS bag / MCAP version BitRobot/2026-humanoid-ikea-assembly-challenge (1.16 TB). The challenge site describes it as '500+ teleoperated G1 episodes'. Teleoperation interface not stated. One participant (Team-RAMEN) published per-skill datasets: insert-table-leg 1.66k episodes, rotate-table-base 1.4k, pick-table-leg 786, flip-table 429, move-table-base 384, rotate-leg-to-tighten 290, plus per-skill policies, GR00T-named 'insert and tighten' checkpoints and a YOLO oriented-box detector.
- Requirements (CAD / simulator / force sensing / markers): Simulation scene (G1 + UTTER) is obtained through a registration form on the challenge site; no CAD / USD of the table is linked on the dataset cards. Winning team: a perception module for recognising / grasping parts plus a VLA for upper-body control with separate lower-body control (model not named); real-robot testing started two weeks before the event. Team-RAMEN: skill-decomposed policies (flip table, rotate table base, pick leg, insert leg, rotate leg to tighten) with an object detector.
- Limitations stated: No technical report or paper from the organisers or the winning team was found as of 2026-12-06; results are known only from team press releases.
- Summary: First competition on exactly the team's first target (UTTER legs screwed into the top), on a humanoid with autonomous policies. Public information shows that the winning entry combined a perception module with a VLA, but no method paper, per-stage results or completion evidence has been published.

#### RoboBuilder: A Precision Assembly Benchmark for Robot Foundation Models

- First author / year: Vineet Bhat, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2611.41336)
- Link: arXiv 2611.41336 (https://arxiv.org/abs/2611.41336); project https://vineet2104.github.io/RoboBuilder/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Simulation benchmark (RoboLab tabletop, single Franka + Robotiq 2F-85, up to 4 cameras): RoboBuilder-Short, 280 single-step place / insert tasks; RoboBuilder-Long, 15 multi-step assemblies (chairs, stools, tables, shelf, beam; 2-9 steps, 65 parts) from Fusion360 and IKEA-Manual CAD. Qualitative real test on two 3D-printed assemblies (Mammut table, beam). No screws.
- Success rates and failing stage: Zero-shot, Short, success within 10 mm: pi0.5 0.7%, GR00T N1.7 0.0%, Cosmos 1.4%; frontier multimodal LLM agents with a code harness up to 60.7% (language goal) and 69.3% (CAD goal); within 1 mm at most 5.7%. Long: best agent completes 31/65 steps (47.7%), only 11 within 10 mm and 0 within 1 mm; only one assembly has every part within 10 mm. Placement precision, not step completion, is the shortfall. Real beam assembly failed.
- Demonstrations and interface: None (zero-shot evaluation; oracle trajectories from the ASAP planner are used only to verify tasks).
- Requirements (CAD / simulator / force sensing / markers): CAD of all assemblies (benchmark construction, goal diagrams); simulator; no force sensing.
- Limitations stated: Authors: real study only qualitative; measuring millimetre poses of assembled parts is itself open; stability after release not checked; benchmark release announced ('will release').
- Summary: Benchmark showing that current robot foundation models (pi0.5, GR00T N1.7) are near 0% on millimetre-precision furniture-style assembly steps without task-specific data, and that even the best agentic pipelines rarely reach 1-2 mm accuracy.

#### FurnitureBench: Reproducible Real-World Benchmark for Long-Horizon Complex Manipulation

- First author / year: Minho Heo, 2023
- Venue: RSS 2023 (venue_verified = yes; source https://arxiv.org/abs/2305.12821)
- Link: arXiv 2305.12821 (https://arxiv.org/abs/2305.12821); project https://clvrai.com/furniture-bench
- Code / data: https://github.com/clvrai/furniture-bench
- Relevance: 3
- Tasks and setup: 8 3D-printed furniture models (lamp 3 parts/7 phases, square_table 5/16, desk 5/16, drawer 3/8, cabinet 4/11, round_table 3/8, stool 4/11, chair 6/17) plus one_leg (2 parts/5 phases, sub-task of square_table). Real robot: one Franka Panda (single arm, parallel gripper), 3 RealSense D435 (front, wrist, rear). Simulator FurnitureSim (Isaac Gym + Factory). Demonstrations are about 300-3000 steps; horizons 60-230 s.
- Success rates and failing stage: Full assembly: 'neither BC nor IQL achieve a single part assembly on the full-assembly tasks'. one_leg (real): IQL-R3M reaches about 4 of 5 phases and 40% success at low randomness (Table IV avg completed phases 3.8 low, 3.0 med; 4.6 / 3.7 with mixed data). Single-skill tests: inserting is the hardest skill, 0-20% for both BC and IQL; IQL screwing 90% (square_table, low) and 70% (desk, low) but 0-10% on round parts (lamp, round_table). Reproducibility: 10 participants rebuilt the setup (about 3 h each), reaching 75-93% (avg 84%) of the original performance.
- Demonstrations and interface: 5,100 successful demonstrations, 219.6 h in total ('200+ hours'): 100-250 per furniture at low and at medium randomness plus 50 at high; one_leg 1000/1000/500. Interface: Oculus Quest 2 controller for motion plus a keyboard for wrist rotation (fine control such as screwing). Per-demo collection time not stated.
- Requirements (CAD / simulator / force sensing / markers): 3D-printable CAD of all furniture (provided; up to 24 h printing per model); AprilTags on every part (used for reward / initialisation / reset, not as policy input); FurnitureSim for simulation; no force/torque sensor; Franka Panda + 3 RealSense + specific table / backdrop / light.
- Limitations stated: Authors: models are simplified and smaller than real furniture, screws are wider than real IKEA screws; single-arm only (multi-arm, mobile manipulation left open); mostly single-task evaluation; visual and physical sim-to-real gap (system identification is hard).
- Summary: Real-world, reproducible furniture assembly benchmark with a matching simulator and 5,100 teleoperated demonstrations. Offline RL and BC baselines complete at most single phases; insertion is identified as the bottleneck skill and no baseline completes a full furniture model.

#### RoCo Challenge at AAAI 2026: Benchmarking Robotic Collaborative Manipulation for Assembly Towards Industrial Automation

- First author / year: Haichao Liu, 2026
- Venue: AAAI 2026 workshop (HCM) challenge report; arXiv preprint (venue_verified = yes; source https://arxiv.org/abs/2603.15469)
- Link: arXiv 2603.15469 (https://arxiv.org/abs/2603.15469); project https://rocochallenge.github.io/RoCo2026/
- Code / data: https://rocochallenge.github.io/RoCo2026/
- Relevance: 2
- Tasks and setup: Planetary gearbox assembly (3 planet gears, sun gear, ring gear on a carrier) with a Galaxea R1 Lite dual-arm mobile manipulator; three tasks in Isaac Sim and on the real robot (assembly from scratch, resume from partial state, error recovery).
- Success rates and failing stage: 60+ teams. Winner (ARC-VLA, built on pi0.5): final score 0.279 (sim 0.126, real 0.344). 2nd 0.109, 3rd 0.097. The two simulation leaders (modular pose-estimation + spiral-search pipelines) scored 0.000 on every real task ('sim-to-real cliff'). Error recovery was hardest; occlusion by the gear was the bottleneck in assembly.
- Demonstrations and interface: 300+ scripted simulation demonstrations and 300+ teleoperated real demonstrations (many with error recovery) provided; winner used 600 sim + 400 real episodes.
- Requirements (CAD / simulator / force sensing / markers): CAD files and an Isaac Sim digital twin are provided; no force/tactile sensing on the platform.
- Limitations stated: Authors: modular pipelines were brittle on site (calibration, latency); teams lacked force / tactile sensing; data quality and recovery data mattered more than model size.
- Summary: Competition report on dual-arm gearbox assembly: fine-tuned VLAs with recovery data won, but absolute scores stayed low (0.28 of 1), and simulation-tuned modular pipelines failed completely on the real robot.

#### FMB: a Functional Manipulation Benchmark for Generalizable Robotic Learning

- First author / year: Jianlan Luo, 2024
- Venue: IJRR 2024 (venue_verified = yes; source https://arxiv.org/abs/2401.08553)
- Link: arXiv 2401.08553 (https://arxiv.org/abs/2401.08553); project https://functional-manipulation-benchmark.github.io
- Code / data: https://functional-manipulation-benchmark.github.io
- Relevance: 2
- Tasks and setup: Real single Franka, four RealSense D405. Single-object multi-stage (grasp, place on fixture, regrasp, rotate, move, insert; 54 3D-printed parts) and multi-object multi-stage (three 4-part interlocking assemblies); 1-2 mm tolerance.
- Success rates and failing stage: Flat end-to-end policies: 0/10 on multi-stage tasks; Diffusion policy 0/10. Hierarchical (human-sequenced skills) Transformer: 19/30 single-object, 7/10 multi-object. Per skill: grasp 56%, insertion 16-60% depending on conditioning. Insertion is the limiting skill.
- Demonstrations and interface: 22,550 segmented trajectories (2,700 end-to-end single-object demos + 4,050 insertion-only; 150 per multi-object assembly) by SpaceMouse; collection time not stated.
- Requirements (CAD / simulator / force sensing / markers): 3D-printable CAD provided; no simulator; no external force sensor (Franka estimates used); no markers.
- Limitations stated: Authors: flat policies fail from compounding error; hierarchical results rely on a human oracle for sequencing; single robot type.
- Summary: Real-world benchmark of printable parts with 22.5k demonstrations; even with thousands of demos, end-to-end imitation gets 0% on multi-stage assembly and insertion tops out at about 60%.

#### IKEA Manuals at Work: 4D Grounding of Assembly Instructions on Internet Videos

- First author / year: Yunong Liu, 2024
- Venue: NeurIPS 2024 Datasets and Benchmarks (venue_verified = yes; source https://arxiv.org/abs/2411.11409)
- Link: arXiv 2411.11409 (https://arxiv.org/abs/2411.11409); project https://yunongliu1.github.io/ikea-video-manual
- Code / data: https://github.com/yunongLiu1/IKEA-Manuals-at-Work
- Relevance: 2
- Tasks and setup: Dataset: 36 IKEA furniture models, 98 internet assembly videos (about 90 environments), 34,441 annotated frames, 137 manual steps / 1,120 sub-steps, 268 parts; per-frame part masks and 6-DoF part poses aligned to manual steps. No robot experiments.
- Success rates and failing stage: Baselines are weak: part-conditioned segmentation IoU 0.09-0.16; pose estimation and plan generation low (plan hard-matching F1 2.7-11.5); SAM2 video segmentation J&F 73.6. Occlusion, viewpoint change, similar / small parts and long sequences are the stated challenges.
- Demonstrations and interface: Human assembly videos from the internet (not robot demonstrations).
- Requirements (CAD / simulator / force sensing / markers): 3D part models from IKEA-Manual; dataset CC BY 4.0.
- Limitations stated: Authors: small scale for training; manual annotation; vision only.
- Summary: First dataset that grounds IKEA manual steps in real assembly videos with 6-DoF part trajectories. It shows that current part segmentation and pose estimation are far from reliable on furniture assembly video, which matters for learning from video.

#### IKEA Furniture Assembly Environment for Long-Horizon Complex Manipulation Tasks

- First author / year: Youngwoon Lee, 2021
- Venue: ICRA 2021 (venue_verified = yes; source https://clvrai.github.io/furniture/)
- Link: arXiv 1911.07246 (https://arxiv.org/abs/1911.07246); project https://clvrai.com/furniture
- Code / data: https://github.com/clvrai/furniture
- Relevance: 2
- Tasks and setup: Simulation only. Abstract: 80+ furniture models (project page body says 60+), Sawyer and Baxter robots (page also lists Jaco, Panda, Fetch and a 'Cursor' abstraction), Unity rendering, domain randomisation, Gym interface.
- Success rates and failing stage: No success rates on the project page (null). Part attachment is not physically realistic: the page lists 'Realistic part attachment: peg insertion, screwing, nailing mechanisms' as future work.
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): Simulator only; 3D models of the furniture are part of the environment. No real-robot counterpart.
- Limitations stated: Project page: realistic attachment (insertion, screwing, nailing) and use of demonstrations are listed as future work.
- Summary: First large simulated furniture assembly environment (80+ IKEA-style models). Connections are abstracted, so it tests long-horizon planning rather than contact-rich insertion or screwing.

#### LABIT: Long-Horizon Robotic Assembly Benchmark for Industrial Tasks

- First author / year: Constantin Schempp, 2026
- Venue: arXiv preprint (2026; submitted to an Elsevier journal) (venue_verified = yes; source https://arxiv.org/abs/2610.16398)
- Link: arXiv 2610.16398 (https://arxiv.org/abs/2610.16398); project https://irp-hka.github.io/robotic-assembly-benchmark/
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Benchmark of DIN-norm industrial assembly primitives in sequence - screwing, placing, inserting, snapping - at high and low tolerance, with parts list and CAD models (abstract only read).
- Success rates and failing stage: Baseline is classical force-position control, reported per primitive / sub-assembly; numbers not in the abstract (null).
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): CAD models and parts list provided by the benchmark.
- Limitations stated: null (not found on the pages read)
- Summary: A new long-horizon industrial benchmark that, unlike most learning benchmarks, includes screwing and snap-fit steps; only the abstract was read.

#### IKEA-Manual: Seeing Shape Assembly Step by Step

- First author / year: Ruocheng Wang, 2022
- Venue: NeurIPS 2022 Datasets and Benchmarks (venue_verified = yes; source https://proceedings.neurips.cc/paper_files/paper/2022/hash/b645d1a085bcb39bece5c03703b62464-Abstract-Datasets_and_Benchmarks.html)
- Link: arXiv 2302.01881 (https://arxiv.org/abs/2302.01881); project https://cs.stanford.edu/~rcwang/projects/ikea_manual
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Dataset of 102 IKEA objects with 3D part models paired with their manuals; annotations of assembly plans and 2D-3D part correspondences; tasks: plan generation, part segmentation, pose estimation, 3D part assembly. No robot.
- Success rates and failing stage: null (not found on the pages read)
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): Vision dataset only.
- Limitations stated: null (not found on the pages read)
- Summary: Source of the IKEA 3D part models and manual annotations used by Manual2Skill, IKEA Manuals at Work, RoboBuilder and others.

#### The IKEA ASM Dataset: Understanding People Assembling Furniture through Actions, Objects and Pose

- First author / year: Yizhak Ben-Shabat, 2021
- Venue: WACV 2021 (not confirmed on the arXiv page; not in the top-tier list) (venue_verified = no; source https://arxiv.org/abs/2007.00394)
- Link: arXiv 2007.00394 (https://arxiv.org/abs/2007.00394)
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Human-activity dataset: about three million frames of multi-view RGB-D video of people assembling IKEA furniture, with atomic-action labels, object segmentation and human pose. No robot.
- Success rates and failing stage: null (not found on the pages read)
- Demonstrations and interface: Human assembly videos.
- Requirements (CAD / simulator / force sensing / markers): Vision dataset only.
- Limitations stated: null (not found on the pages read)
- Summary: Early multi-view video dataset of human furniture assembly for action recognition; relevant only as a source of human assembly video.

### B. Imitation learning and RL refinement on FurnitureBench-style tasks

#### Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL)

- First author / year: Jianlan Luo, 2025
- Venue: Science Robotics 2025 (per search listings: vol. 10, issue 105, eads5033; the journal page returned HTTP 403 and the arXiv page lists no journal reference) (venue_verified = no; source https://arxiv.org/abs/2410.21845)
- Link: arXiv 2410.21845 (https://arxiv.org/abs/2410.21845); project https://hil-serl.github.io/
- Code / data: https://github.com/rail-berkeley/hil-serl
- Relevance: 3
- Tasks and setup: Real robot only (Franka arms; code uses a Franka impedance controller): motherboard assembly (RAM, SSD, USB grasp-insert, cable clip), IKEA shelf (4 boards: two side panels into a fixed panel, then a top panel), car dashboard (two arms), object handover (two arms), timing belt (two arms), Jenga whipping, object flipping. Wrist / side cameras, SpaceMouse for demonstrations and interventions.
- Success rates and failing stage: Success BC (HG-DAgger, matched data) -> HIL-SERL, with real training time: IKEA side panel 1 77 -> 100% (2 h), side panel 2 79 -> 100% (1.75 h), top panel 35 -> 100% (1 h), IKEA whole assembly 1/10 -> 10/10; RAM 29 -> 100 (1.5 h); USB 26 -> 100 (2.5 h); dashboard 41 -> 100 (2 h); timing belt 2 -> 100 (6 h). Average 49.7 -> 100%, cycle time 9.6 -> 5.4 s. Diffusion Policy with 200 demos: RAM 27%, dashboard 18%.
- Demonstrations and interface: 20-30 SpaceMouse demonstrations per task for the demo buffer, then online RL with human SpaceMouse interventions for 1-2.5 h (6 h for the timing belt); reward classifier trained from about 200 positive / 1,000 negative frames (about 5 min of collection).
- Requirements (CAD / simulator / force sensing / markers): No CAD, no simulator, no markers; a learned binary reward classifier per task; wrist force/torque readings can be part of the observation; impedance controller with reference limiting; each sub-task trained separately and chained by scripted transitions; fixtures hold the base parts.
- Limitations stated: Paper (visible part): long sparse interventions can destabilise value learning; one policy per sub-task; a human supervisor is needed for the whole training time. (Dedicated limitations section not read.)
- Summary: Real-world off-policy RL with demonstrations and human corrections that reaches 100% on each stage of a 4-board IKEA shelf and on several insertion tasks within 1-2.5 h per stage, far above BC on the same data. It needs no CAD or simulator, but each stage is short (seconds) and trained separately.

#### From Imitation to Refinement -- Residual RL for Precise Assembly (ResiP)

- First author / year: Lars Ankile, 2024
- Venue: ICRA 2025 (venue_verified = yes; source https://ankile.com/)
- Link: arXiv 2407.16677 (https://arxiv.org/abs/2407.16677); project https://residual-assembly.github.io
- Code / data: https://github.com/ankile/robust-rearrangement
- Relevance: 3
- Tasks and setup: Simulation: one_leg, round_table, lamp (FurnitureBench; 700-1000 steps at 10 Hz), Factory peg-in-hole (0.2 mm clearance), mug-rack, and a bimanual insertion task (two Franka arms, MuJoCo, 50 Hz). Real robot: one_leg only, single Franka, RGB front + wrist cameras.
- Success rates and failing stage: Simulation, low / medium randomness (%, 1024 episodes): Diffusion Policy one_leg 54/26, round_table 12/4, lamp 7/2; ResiP 98/76, 94/77, 97/70; peg-in-hole 5 -> 99; bimanual insert 33 -> 93. DP with 10,000 demos reaches only 56% on round_table. Real one_leg (10 trials, two conditions): 40 real demos only: complete 2/10 and 3/10; 40 real + ~350-400 sim rollouts: 5/10 and 6/10. Per-stage for 40 real + sim: corner 10/10, grasp 9-10/10, insert 6-7/10, screw 5-6/10 - insertion (alignment before release) is where it breaks.
- Demonstrations and interface: 50 SpaceMouse demonstrations per task in simulation for the base diffusion policy; real: 10-40 teleoperated demonstrations co-trained with about 350-400 synthetic trajectories rendered from the RL teacher. Collection time not stated.
- Requirements (CAD / simulator / force sensing / markers): Simulator of the parts (Isaac Gym / Factory) and therefore CAD or scans, needed for training only; state-based RL teacher distilled to an image policy; sparse task-completion reward; no force/torque sensor, no markers at deployment.
- Limitations stated: Authors: struggles with very high initial randomness; residual is local and depends on the base policy; a gap remains in teacher-student distillation and sim-to-real for vision policies; scaling study used RL-expert data, not human data.
- Summary: Trains a closed-loop residual PPO policy on top of a frozen chunked diffusion policy, lifting FurnitureBench simulation success from 5-50% to above 90%. On the real robot the distilled image policy completes one_leg in only 5-6 of 10 trials, with insertion and screwing still failing.

#### JUICER: Data-Efficient Imitation Learning for Robotic Assembly

- First author / year: Lars Ankile, 2024
- Venue: IROS 2024 (venue_verified = yes; source https://arxiv.org/abs/2404.03729)
- Link: arXiv 2404.03729 (https://arxiv.org/abs/2404.03729); project https://imitation-juicer.github.io/
- Code / data: https://github.com/ankile/imitation-juicer
- Relevance: 3
- Tasks and setup: FurnitureSim only (single Franka arm): one_leg (2 parts, ~550 steps), round_table (3 parts, ~1,100), lamp (3 parts, ~900), square_table (5 parts, ~2,500). RGB (front + wrist) + proprioception input.
- Success rates and failing stage: Avg / max success (%): Diffusion Policy BC one_leg 59/68, round_table 18/21, lamp 6/7, square_table 6/9; JUICER (trajectory augmentation + collect-and-infer) 74/85, 32/35, 28/30, 15/17. Authors: for one_leg and round_table 'the primary bottleneck ... involves precise insertion'; lamp fails on grasping the rolling bulb; square_table on sheer length.
- Demonstrations and interface: 50 human demonstrations per task with a 3Dconnexion SpaceMouse in simulation; about 70 min (one_leg), 85 min (round_table), 95 min (lamp), 210 min (square_table) for 50 demos, plus 10-30 min of bottleneck annotation.
- Requirements (CAD / simulator / force sensing / markers): Simulator with resets (augmentation replays backwards from bottleneck states); CAD only for the success check; no force sensing; AprilTags present in the scene but not used by the policy.
- Limitations stated: Authors: simulation only (no real-world transfer yet); real-world augmentation would need success classification and resets; cannot handle arbitrary initial part poses; augmentation unsuited to rolling objects.
- Summary: Shows that 50 SpaceMouse demonstrations plus synthetic 'disassemble-and-reassemble' augmentation around bottleneck states raise image-based diffusion-policy success on FurnitureBench simulation tasks, but full square_table still only reaches about 15%.

#### TRANSIC: Sim-to-Real Policy Transfer by Learning from Online Correction

- First author / year: Yunfan Jiang, 2024
- Venue: CoRL 2024 (venue_verified = yes; source https://arxiv.org/abs/2405.10315)
- Link: arXiv 2405.10315 (https://arxiv.org/abs/2405.10315); project https://transic-robot.github.io/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Four skills needed for the FurnitureBench square table: Stabilize, Reach-and-Grasp, Insert, Screw; plus long-horizon demos of a lamp (160 s) and a full square table (550 s). Simulation RL teachers (Isaac Gym) distilled to point-cloud students, then real single-arm tabletop deployment with a learned residual from human corrections.
- Success rates and failing stage: Real success per skill (TRANSIC): Stabilize 100%, Reach-and-Grasp 95%, Insert 45%, Screw 85%, average 81%. Insert is the weakest skill. Across five injected sim-to-real gaps TRANSIC averages 77% vs 18% for the best baseline (IWR). Full square-table success rate is not given in the part read (shown as a demo).
- Demonstrations and interface: Human-in-the-loop corrections via 3Dconnexion SpaceMouse: 20 / 100 / 90 / 17 corrected trajectories (62 / 434 / 489 / 58 corrections) for Stabilize / Grasp / Insert / Screw. No full demonstrations needed.
- Requirements (CAD / simulator / force sensing / markers): Simulation assets of the furniture parts (FurnitureBench 3D-printed models); point clouds from multiple calibrated cameras; simulation policies with reasonable performance; no force sensing or markers mentioned. Abstract states that code is available via the project page.
- Limitations stated: Authors: single-arm tabletop only; the human decides when to intervene; requires simulation policies that already work reasonably.
- Summary: Sim-to-real for furniture skills where a small set of real human corrections trains a residual policy on top of a simulation policy. It is the first to chain FurnitureBench skills (including screwing at 85%) into a real square-table assembly, with insertion (45%) remaining the bottleneck.

#### Demystifying When and Why VLAs Fail in Contact-Rich Tasks and How to Fix Them (FACT)

- First author / year: Carlota Parés-Morlans, 2026
- Venue: CoRL 2026 (Spotlight) (venue_verified = yes; source https://arxiv.org/abs/2608.01402)
- Link: arXiv 2608.01402 (https://arxiv.org/abs/2608.01402)
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Five real contact-rich tasks (abstract; task list not read), VLA post-training.
- Success rates and failing stage: Abstract: FACT 66% average success vs 41% for the best prior baseline over almost 2,500 real rollouts. Two failure modes identified: precision failures (cannot produce small corrective actions in contact) and force failures (does not react to contact force).
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): Force signal as policy conditioning (contact state and force history); no simulator mentioned in the abstract.
- Limitations stated: null (not found on the pages read)
- Summary: Diagnoses why VLAs fail in contact and fixes it at post-training time with more low-noise sampling and structured force conditioning. Only the abstract was read; details are null.

#### RL Token: Bootstrapping Online RL with Vision-Language-Action Models

- First author / year: Charles Xu, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2604.23073)
- Link: arXiv 2604.23073 (https://arxiv.org/abs/2604.23073); project https://pi.website/research/rlt
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real bimanual robot, pi0.6 base model: M3 screw installation with an electric screwdriver, zip-tie fastening, Ethernet insertion, charger insertion. Tasks last 30-120 s; the critical contact phase lasts 5-20 s.
- Success rates and failing stage: Screw insertion (critical phase) success 20% -> 65%; full-task success +40% (screwdriver) and +60% (zip tie); critical phases up to 3x faster; Ethernet steps halved. The base VLA slows down, 'probes' or fails in the high-precision contact phase.
- Demonstrations and interface: 1-10 h of teleoperated demonstrations per task for fine-tuning the VLA, then 400-1,000 real RL episodes (about 15 min to 5 h) with a human giving sparse success labels, switching control to the RL policy for the critical phase, and occasional corrections.
- Requirements (CAD / simulator / force sensing / markers): No CAD, simulator, markers or force sensing mentioned; human reward labelling and supervision on the real robot.
- Limitations stated: Authors: requires human intervention for reward signals, corrections and phase switching; automation of these is future work.
- Summary: Small actor-critic trained online on a frozen VLA's 'RL token' improves the precise phase of real tasks within hours; shows that even a strong VLA reaches only 20% on screw insertion before real-world RL.

#### RoboTTT: Context Scaling for Robot Policies

- First author / year: Yunfan Jiang, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2607.15275)
- Link: arXiv 2607.15275 (https://arxiv.org/abs/2607.15275); project https://research.nvidia.com/labs/gear/robottt
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real bimanual YAM arms (low-cost 6-DoF), four RealSense D405: Pup Go Car (attach roof and wheel to a toy car with screwing by a toy drill, handoffs and a flip; 14 milestones, ~2 min), Circuit (snap 2-3 components, ~1 min, ~80 configurations), Gear Bot (gears and wheels on both sides of a chassis, two flips, head; ten stages, ~5 min).
- Success rates and failing stage: Fully successful trials, RoboTTT vs GR00T N1.7: Pup Go Car 9/20 vs 3/20; Circuit 13/20 vs 3/20; Gear Bot 2/10 vs 0/10. Average completion score 79% vs 42%. Baselines confuse visually similar stages; missing the screw with the drill was a common failure.
- Demonstrations and interface: 8 h (Pup Go Car), 6 h (Circuit), 5 h (Gear Bot) of teleoperated data, plus 30 min of perturbation-recovery data; interface not stated.
- Requirements (CAD / simulator / force sensing / markers): No CAD, simulator, force sensing or markers; GR00T N1.7 base model with test-time-training layers for long context; large pre-training compute.
- Limitations stated: Authors: long-context training cost; does not address every failure mode; RL fine-tuning is future work.
- Summary: Adds long-context memory to a VLA so it can track progress in multi-stage assembly; with 5-8 h of data per task on low-cost bimanual arms, a ten-stage toy assembly is still completed in only 2 of 10 trials.

#### Diffusion Policy Policy Optimization (DPPO)

- First author / year: Allen Z. Ren, 2025
- Venue: ICLR 2025 (venue_verified = yes; source https://proceedings.iclr.cc/paper_files/paper/2025/hash/c0749c39aaff9e9e4c91f7118bf21b1e-Abstract-Conference.html)
- Link: arXiv 2409.00588 (https://arxiv.org/abs/2409.00588); project https://diffusion-ppo.github.io
- Code / data: https://github.com/irom-lab/dppo
- Relevance: 2
- Tasks and setup: Among other benchmarks: FurnitureBench simulation tasks one_leg, lamp, round_table at low and medium randomness (single Franka); zero-shot sim-to-real on one_leg with a state-based policy.
- Success rates and failing stage: Project page (sparse reward, before -> after fine-tuning): one_leg 57% -> 97%, lamp 12% -> 87%, round_table 1% -> 86%. Real one_leg zero-shot: DPPO 16/20 (80%); a Gaussian policy fine-tuned to 88% in simulation gets 0% on hardware; Gaussian with BC regularisation 53% sim / 50% real.
- Demonstrations and interface: 50 human demonstrations collected in simulation per task for pre-training; no real demonstrations.
- Requirements (CAD / simulator / force sensing / markers): Simulator of the parts (FurnitureSim); the real one_leg policy is state-based (needs part poses; the benchmark obtains these from AprilTags). No force sensing.
- Limitations stated: Authors: lower sample efficiency than off-policy methods; on-manifold exploration can hurt when aggressive exploration is needed (lamp, low randomness); only 50 demos used for pre-training.
- Summary: PPO fine-tuning of a pre-trained diffusion policy; on FurnitureBench simulation it raises one_leg / lamp / round_table to 86-97% and transfers one_leg zero-shot to a real Franka at 16/20 with state input.

#### FlowDPG: Deterministic Policy Gradient on Flow Matching Policies for Real-World Manipulation

- First author / year: Kexin Shi, 2026
- Venue: CoRL 2026 (venue_verified = yes; source https://arxiv.org/abs/2606.22303)
- Link: arXiv 2606.22303 (https://arxiv.org/abs/2606.22303); project https://flowdpg.github.io
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Real bimanual: AirPods assembly (8 stages incl. two insertions; two Franka arms) and scrambled-egg cooking (14 stages; two YAM arms). No simulation.
- Success rates and failing stage: AirPods: BC 64% -> FlowDPG offline 88%, with online data 92%; other offline-RL baselines 68-80%. Weakest stage: inserting the right pod (86%).
- Demonstrations and interface: GELLO leader-follower demonstrations (number not stated); learned stage-aware reward model.
- Requirements (CAD / simulator / force sensing / markers): No CAD / simulator / force sensing; stage-annotated subset of demos for the reward model.
- Limitations stated: Authors: relies on a learned critic and reward model; assumes stage decomposition; two tasks only.
- Summary: Offline-to-online RL for flow-matching policies on real long-horizon bimanual tasks; insertion stages remain the weakest even after RL.

#### IN-RIL: Interleaved Reinforcement and Imitation Learning for Policy Fine-Tuning

- First author / year: Dechen Gao, 2025
- Venue: arXiv preprint (2025) (venue_verified = yes; source https://arxiv.org/abs/2505.10442)
- Link: arXiv 2505.10442 (https://arxiv.org/abs/2505.10442)
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: FurnitureBench simulation: one_leg, lamp, round_table at low / medium randomness (plus mug-rack and peg-in-hole from ResiP).
- Success rates and failing stage: Best checkpoint, IN-RIL (residual PPO) / residual PPO / DPPO / IDQL: lamp low 0.98 / 0.63 / 0.85 / 0.11; lamp med 0.67 / 0.46 / 0.36 / 0.01; round_table low 0.93 / 0.73 / 0.88 / 0.09; one_leg low 0.94 / 0.95 / 0.92 / 0.45; one_leg med 0.82 / 0.74 / 0.80 / 0.24.
- Demonstrations and interface: 50 human demonstrations per task; sparse stage-completion reward.
- Requirements (CAD / simulator / force sensing / markers): Simulator.
- Limitations stated: null (not found on the pages read)
- Summary: Interleaves imitation updates with RL fine-tuning to stabilise it; gives the best published lamp numbers on FurnitureBench simulation.

#### Robust Online Residual Refinement via Koopman-Guided Dynamics Modeling (KORR)

- First author / year: Zhefei Gong, 2025
- Venue: arXiv preprint (2025) (venue_verified = yes; source https://arxiv.org/abs/2509.12562)
- Link: arXiv 2509.12562 (https://arxiv.org/abs/2509.12562)
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: FurnitureBench simulation, state-based: one_leg (low / med / high randomness), round_table, lamp, with and without external disturbances.
- Success rates and failing stage: Success % without / with disturbance, KORR vs ResiP: one_leg low 98.7 / 90.4 vs 98.1 / 85.4; one_leg med 87.2 / 52.3 vs 85.0 / 46.1; one_leg high 44.0 / 8.3 vs 30.0 / 3.2; round_table med 67.2 / 27.3 vs 52.7 / 22.7; lamp med 74.5 / 39.2 vs 51.7 / 30.0.
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): Simulator; state input (part poses).
- Limitations stated: Paper: simulation only; real-world transfer untested.
- Summary: Residual RL conditioned on a Koopman dynamics model; shows that even the best residual methods collapse at high initial randomness (44%) and under disturbances (8%).

### C. Hierarchical, skill-chaining and planning methods for multi-step assembly

#### ARCH: Hierarchical Hybrid Learning for Long-Horizon Contact-Rich Robotic Assembly

- First author / year: Jiankai Sun, 2025
- Venue: CoRL 2025 (venue_verified = yes; source https://arxiv.org/abs/2409.16451)
- Link: arXiv 2409.16451 (https://arxiv.org/abs/2409.16451); project https://long-horizon-assembly.github.io
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Real: FMB multi-peg assembly (9 objects; grasp, reorient on a fixture, insert; 20-40 s per object) with a single UR10e, wrist force-torque sensor and Zivid RGB-D camera. Simulation (IsaacLab): 5-part beam assembly and 9-part stool assembly (legs into a fixed base, then feet onto legs).
- Success rates and failing stage: Success (%) FMB real / beam sim / stool sim, 20 trials: end-to-end PPO 0/0/0, Diffusion Policy 0/0/0, MimicPlay 20/15/10, Luo et al. 25/15/20, ARCH 55/55/45, human oracle for the high level 65/60/50. Per object (FMB): grasped 65-95%, inserted 50-90%; authors: failure 'primarily stems from grasping and insertion' (pose-estimation error and RL insertion limits).
- Demonstrations and interface: About 10 demonstrations for the high-level policy, given by keyboard selection of a primitive and object index (no teleoperation; pose estimation fills in continuous parameters). Baselines used teleoperated demonstrations.
- Requirements (CAD / simulator / force sensing / markers): CAD models of all parts (assumed known) for CPPF++ pose estimation; simulator for the RL insertion primitive (IsaacLab, 1,000 envs); wrist force-torque sensor; base parts and fixture fixed to the table; objects manually labelled and indexed.
- Limitations stated: Authors: high-level policy is task-specific and must be retrained per task; manual object labelling; assumes tasks decompose into a fixed primitive library (grasp, insert, move, ...); failures dominated by pose estimation and the RL insertion policy.
- Summary: Hierarchy of an imitation-learned primitive selector over a library of motion-planning primitives and an RL insertion primitive. Reaches 45-55% on 5-9 part assemblies where end-to-end diffusion policy and PPO score 0%, but needs CAD, a force-torque sensor and does not include screwing.

#### Foresight Residual RL for Long-Horizon Robot Manipulation with Vision-Language-Action Models

- First author / year: Yuhan Liu, 2026
- Venue: IROS 2026 (venue_verified = yes; source https://arxiv.org/abs/2607.16506)
- Link: arXiv 2607.16506 (https://arxiv.org/abs/2607.16506); project https://jaysparrow.github.io/foresight-residual-rl
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Simulation only (Isaac Gym): wrench-nut tightening in three phases - grasp wrench, move-insert onto nut (clearance < 2 mm), rotate at least 60 deg; Kuka iiwa with a Robotiq 3-finger gripper; RGB + proprioception input.
- Success rates and failing stage: Full task: proposed 85.6%, standard per-subtask residual RL 54.5%, pi0 end-to-end 54.9%, pi0 chained 41.4%. Each subtask alone is 91-99% from oracle starts; the loss is at the grasp -> insert hand-over (87.3% vs 55.5% consecutive success).
- Demonstrations and interface: 2,560 scripted (state-machine) demonstrations per subtask; pi0 fine-tuned per subtask; PPO residual in 128 environments.
- Requirements (CAD / simulator / force sensing / markers): Simulator with privileged state for the scripted expert; no force sensing; no real robot.
- Limitations stated: Authors: simulation only; one task with a known phase decomposition; online RL cost on hardware.
- Summary: Trains each subtask's residual with a predictor of the next subtask's success so that terminal states suit the following skill; the gain comes entirely from the hand-over between grasp and insertion.

#### Query-Centric Diffusion Policy for Generalizable Robotic Assembly (QDP)

- First author / year: Ziyi Xu, 2025
- Venue: arXiv preprint (2025) (venue_verified = yes; source https://arxiv.org/abs/2509.18686)
- Link: arXiv 2509.18686 (https://arxiv.org/abs/2509.18686)
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: FurnitureBench square table (four legs) and one_leg; skills stabilize / grasp / insert / screw selected by a VLM (GPT-4o) that issues a query (skill, part, contact point) to a point-cloud diffusion policy. Isaac Gym training, zero-shot on a real Kinova Gen3 with four RealSense D435.
- Success rates and failing stage: Simulation one_leg skill success: QDP stabilize 0.95, grasp 0.64, insert 0.59, screw 0.80 (BC: insert 0.00, screw 0.08; DP3: insert 0.09, screw 0.17); overall one_leg 32%. Real one_leg 7/18. Failures mostly in pose estimation, insert and grasp.
- Demonstrations and interface: 300 scripted (finite-state-machine) simulated demonstrations of the square table in random part order; no human teleoperation.
- Requirements (CAD / simulator / force sensing / markers): Meshes of the parts (to synthesise point clouds); simulator; VLM API; multi-camera point clouds; no force sensing.
- Limitations stated: Paper: modest real success (7/18); one table design; assumes z-axis rotation invariance and quasi-static motion; some contact points collide with already-assembled legs.
- Summary: Hierarchy of a VLM planner and a query-conditioned point-cloud diffusion policy that can attach table legs in arbitrary order; the full real one-leg task still succeeds only 7 of 18 times.

#### ASAP: Automated Sequence Planning for Complex Robotic Assembly with Physical Feasibility

- First author / year: Yunsheng Tian, 2024
- Venue: ICRA 2024 (venue_verified = yes; source https://arxiv.org/abs/2309.16909)
- Link: arXiv 2309.16909 (https://arxiv.org/abs/2309.16909); project http://asap.csail.mit.edu
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Assembly sequence planning (disassembly-based tree search, gravity stability with a limited number of held parts) on 2,146 CAD assemblies with 3 to 50+ parts; real demo of a 5-part 3D-printed beam with one xArm 7.
- Success rates and failing stage: Planning success with 2 / 3 / 4 parts held, 400 evaluations: ASAP (learned) 67.1 / 76.3 / 82.1% vs Assemble-Them-All 30.4 / 46.3 / 56.7%. No policy success rates (planner only).
- Demonstrations and interface: None.
- Requirements (CAD / simulator / force sensing / markers): Watertight meshes (CAD) of all parts; physics simulator; real demo relies on careful calibration and a part placemat, no vision or force feedback.
- Limitations stated: Authors: fails on loosely fitting parts or when more grippers are needed; slow for complex contact; real transfer would benefit from vision / force feedback; screwdrivers and learning are future work.
- Summary: CAD-based planner that finds physically stable assembly sequences for general multi-part products; the planning front-end later used by Fabrica, Refinery and RoboBuilder.

#### Generalize by Touching: Tactile Ensemble Skill Transfer for Robotic Furniture Assembly (TEST)

- First author / year: Haohong Lin, 2024
- Venue: not confirmed (venue_verified = no; source https://arxiv.org/abs/2404.17684)
- Link: arXiv 2404.17684 (https://arxiv.org/abs/2404.17684)
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real single Kinova Gen3 with GelSight Mini tactile sensors on both fingers: FurnitureBench-style one-leg assembly of a square table (pick, reach, insert, screw, adjust) and transfer to a stool leg with different geometry / thread angle.
- Success rates and failing stage: Success (square table / stool, 10 episodes): TEST 0.9 / 0.9; scripted heuristic policy 0.7 / 0.7 (4x more skill steps); without tactile ensemble 0.7 / 0.4; without skill-transition model 0.4 / 0.2; BC 0.3 / 0.0. Insertion is described as the hardest skill.
- Demonstrations and interface: No human demonstrations: 2,000 real trajectories from finite-state-machine heuristic policies with skill labels (offline RL).
- Requirements (CAD / simulator / force sensing / markers): Tactile sensors; AprilTags for object state during data collection; skill labels; no CAD or simulator.
- Limitations stated: Authors: needs accurate skill labels (not available in ordinary teleoperation data); assumes skills connect seamlessly; tactile fusion harder for complex geometry.
- Summary: Offline RL over tactile-conditioned skills with a learned skill-transition model reaches 90% on real one-leg screw-in assembly and transfers to a different leg, without CAD or simulation. Venue could not be confirmed from the arXiv page.

#### Adversarial Skill Chaining for Long-Horizon Robot Manipulation via Terminal State Regularization

- First author / year: Youngwoon Lee, 2021
- Venue: CoRL 2021 (venue_verified = yes; source https://arxiv.org/abs/2111.07999)
- Link: arXiv 2111.07999 (https://arxiv.org/abs/2111.07999); project https://clvrai.com/skill-chaining
- Code / data: https://github.com/clvrai/skill-chaining
- Relevance: 1
- Tasks and setup: Two long-horizon furniture assembly tasks in the IKEA Furniture Assembly Environment (simulation).
- Success rates and failing stage: Abstract: first model-free RL method to solve these tasks, where prior skill-chaining approaches fail (numbers not read: null).
- Demonstrations and interface: null (not found on the pages read)
- Requirements (CAD / simulator / force sensing / markers): Simulation; sub-task decomposition.
- Limitations stated: null (not found on the pages read)
- Summary: Chains separately learned sub-task policies by regularising each policy's terminal states toward the next policy's initial-state distribution; the standard reference for the skill hand-over problem in furniture assembly.

### D. Manual- and VLM-guided assembly planning

#### Manual2Skill: Learning to Read Manuals and Acquire Robotic Skills for Furniture Assembly Using Vision-Language Models

- First author / year: Chenrui Tie, 2025
- Venue: RSS 2025 (venue_verified = yes; source https://arxiv.org/abs/2502.10090)
- Link: arXiv 2502.10090 (https://arxiv.org/abs/2502.10090); project https://owensun2004.github.io/Furniture-Assembly-Web/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Real: 4 IKEA items (FLISAT stool, VARIERA shelf, SUNDVIK chair, KNAGGLIG box) with two UFactory xArm6 arms and a RealSense D435. Simulation (PyBullet): 50 IKEA-Manual items with fewer than 7 parts. Assembly-graph generation evaluated on 102 IKEA manuals.
- Success rates and failing stage: Manual -> assembly graph (GPT-4o): 32.4% overall; 78.6% for 2-4 parts, 55.6% for 5-6, 8.3% for 7-8, 0% for 9+ parts. Simulation end-to-end: 29/50 (58%) vs 15/50 baseline. Real (10 trials each, average completion rate): FLISAT 60.0, VARIERA 80.0, SUNDVIK 68.0, KNAGGLIG 85.0 (oracle pose 72.5-90). Main failures: wrong assembly graph (sim), motion planning / grasp failures (real). Insertion is NOT done by the robot: 'human experts manually perform the insertion action'.
- Demonstrations and interface: No teleoperated demonstrations. Pose-estimation network trained on rendered data (12,000 train samples per category from 100 objects each).
- Requirements (CAD / simulator / force sensing / markers): 3D mesh of every part (obtained by scanning the real parts); manual pages; FoundationPose + SAM for part poses; no force/tactile sensing (authors say fastening would need it); no markers.
- Limitations stated: Authors: ignores manual details such as connector (screw) locations and grasp markings; fastening (screwing, insertion) is not automated; planner collisions and poor grasps; graph generation collapses beyond about 7 parts.
- Summary: VLM reads an IKEA manual into a hierarchical assembly graph, a network predicts per-step part poses and a planner moves the parts into place with two arms. It covers 'what goes where' but a human does every insertion, and it needs scanned meshes of all parts.

#### AssemState: Manual and Physical-State-Guided Reasoning for Zero-shot Furniture Assembly

- First author / year: Zhiyuan Qi, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2610.08446)
- Link: arXiv 2610.08446 (https://arxiv.org/abs/2610.08446); project https://togekiss0603.github.io/AssemState
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: No robot. Zero-shot multimodal-LLM reasoning from IKEA-style manuals: (a) manual -> assembly tree, (b) 6D part-pose reasoning per operation, checked by a simplified release-stability test in IsaacLab; 102 products for structure, 243 operations for pose.
- Success rates and failing stage: Assembly-tree recovery F1 / exact match: AssemState 62.8 / 53.9% vs Manual2Skill 36.8 / 27.5%. Pose: judge acceptance only 5.3-11.5%, pose accuracy within 0.01 is 0 in every setting, release stability 34-40%. Failure modes: collision, floating, wrong side, mirrored, not fully seated.
- Demonstrations and interface: None (zero-shot).
- Requirements (CAD / simulator / force sensing / markers): Part meshes and labelled step masks from the manual; no force sensing.
- Limitations stated: Authors: pose results assume correct operations (no end-to-end error propagation); VLMs accept visually plausible but geometrically wrong poses; no fastening or insertion evaluated; 'reliable end-to-end, contact-accurate furniture assembly remains an open problem'.
- Summary: Improves manual-to-assembly-tree recovery over Manual2Skill but shows that zero-shot VLM pose reasoning is nowhere near the accuracy needed for mating furniture parts.

#### ManualVLA: A Unified VLA Model for Chain-of-Thought Manual Generation and Robotic Manipulation

- First author / year: Chenyang Gu, 2025
- Venue: arXiv preprint (2025) (venue_verified = yes; source https://arxiv.org/abs/2512.02013)
- Link: arXiv 2512.02013 (https://arxiv.org/abs/2512.02013); project https://sites.google.com/view/maunalvla
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real dual-arm Franka Research 3: 2D LEGO assembly, 3D LEGO assembly, object rearrangement toward an unseen goal state; the model first generates a 'manual' (sub-goal images, positions, text) and then actions. RLBench in simulation.
- Success rates and failing stage: Real final success (20 unseen goals): ManualVLA 0.85 / 0.65 / 0.65 (2D LEGO / 3D LEGO / rearrangement); pi0 0.15 / 0.10 / 0.10; pi0.5 0.25 / 0.15 / 0.15; VLM + pi0.5 hierarchy 0.60 / 0.35 / 0.50. Baselines succeed early and fail later in the sequence.
- Demonstrations and interface: 100 leader-follower ('master-puppet') demonstrations per task; manual-generation data (10K+ frames per task) rendered from a 3D-Gaussian-splatting digital twin.
- Requirements (CAD / simulator / force sensing / markers): No CAD (assets reconstructed from multi-view capture); no force sensing or markers.
- Limitations stated: Paper: generated manuals may contain minor inaccuracies; no dedicated limitations section in the part read.
- Summary: A VLA that plans its own intermediate 'manual' before acting, tripling pi0.5's success on goal-conditioned LEGO assembly; an example of manual-style sub-goal generation without CAD.

#### CAPER: PartGround and PlanRefine for Reliable Manual-Guided Robotic Assembly Planning

- First author / year: Hanzhao Xi, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2611.32986)
- Link: arXiv 2611.32986 (https://arxiv.org/abs/2611.32986); project https://xhzzzz123.github.io/CAPER/
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Planning from IKEA manuals (IKEA Assembly in the Wild test set: 15 furniture items, 297 steps); executed only in Isaac Sim with a single Franka on five items.
- Success rates and failing stage: Step-report F1 41.3% (Manual2Skill 30.1%); inventory-consistency 83.3% vs 41.7%; part-ID F1 only 55.8%; the pipeline produced no output for 5 of 15 items. No robot success numbers.
- Demonstrations and interface: None.
- Requirements (CAD / simulator / force sensing / markers): PDF manual with parts inventory; simulator for execution.
- Limitations stated: Authors: choosing the right part from ambiguous manual drawings remains hard; compute overhead.
- Summary: Grounds manual steps to the parts inventory and repairs plans that over-use parts; confirms that part identification from manuals is still unreliable.

### E. Sim-to-real contact-rich insertion and threading

#### Play2Perfect: What Matters in Dexterous Play Pretraining for Precise Assembly?

- First author / year: Tyler Ga Wei Lum, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2606.26428)
- Link: arXiv 2606.26428 (https://arxiv.org/abs/2606.26428); project https://play2perfect.github.io
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Tight-Insertion (T-peg, clearance down to 0.2 mm), Assemble-Beam (two steps of the Fabrica beam, 3x scale), Screw-Leg (FurnitureBench table leg: insert, then screw; leg 3x longer). Simulation (Isaac Sim) and real robot: single 7-DoF KUKA iiwa 14 with a 22-DoF Sharpa five-finger hand; one policy for arm + hand.
- Success rates and failing stage: Real: Tight-Insertion 10/10 at 10 mm, 9/10 at 2 mm, 6/10 at 0.5 mm clearance; Assemble-Beam step 1 16/20, step 2 12/16, end-to-end 12/20; Screw-Leg insertion 7/10, screwing 5/7 given insertion (i.e. 5/10 overall). Of 18 failures in 60 real rollouts: 6 timeouts, 5 drops during insertion, 3 drops during reorientation, 4 pose-tracking losses; most failures are in the final contact-rich phase. Simulation: 95% at 4 mm, 80% at 0.2 mm; training from scratch has no success after 24 h.
- Demonstrations and interface: No demonstrations. RL 'play' pre-training on 1,000 procedurally generated objects (24,576 envs, 7 days on one GPU), then 1 day of task fine-tuning.
- Requirements (CAD / simulator / force sensing / markers): CAD of the parts (assembly environments, goal poses, and meshes for FoundationPose tracking at 30 Hz); simulator; no force/tactile sensing; coloured tape on the leg to disambiguate orientation; fixtures taped to the table.
- Limitations stated: Authors: short-horizon skills only, not a full assembly pipeline; sequencing, part selection and goal poses are given externally; fine-tuned per task; depends on pose tracking, which fails under occlusion or fast motion.
- Summary: Dexterous-hand RL pre-trained on generic 'play' and fine-tuned per assembly task transfers zero-shot to a real KUKA + Sharpa hand. It is one of the few 2026 papers reporting a real screw-a-furniture-leg result (insert 7/10, screw 5/7), and it needs CAD and pose tracking.

#### FORGE: Force-Guided Exploration for Robust Contact-Rich Manipulation under Uncertainty

- First author / year: Michael Noseworthy, 2025
- Venue: RA-L 2025 (venue_verified = yes; source https://research.nvidia.com/labs/srl/publication/noseworthy-2025-forge/)
- Link: arXiv 2408.04587 (https://arxiv.org/abs/2408.04587); project https://noseworm.github.io/forge/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Nut threading (M16), gear meshing, 8 mm peg insertion (Factory tasks), a snap-fit buckle (15 N), and a multi-stage planetary gearbox (ring, 3 small gears, large gear, M16 nut). Trained in Isaac Gym, zero-shot on a single Franka Panda (policy 15 Hz, impedance control).
- Success rates and failing stage: Real, 45 trials per cell, FORGE / IndustReal / baseline: peg 0.84 / 0.82 / 0.64; gear 0.98 / 0.87 / 0.69; M16 nut 0.69 / 0.36 / 0.40. Snap-fit insertion 10/10. Gearbox (5 runs): ring 5/5, small gears 15/15, large gear 3/5, nut 15/15; complete assembly 3/5. Nut threading is the weakest single task; in the gearbox the large gear (must mesh with three gears) fails most.
- Demonstrations and interface: None (pure simulation RL). Fixed-part poses are calibrated by guiding the arm, then noise is injected.
- Requirements (CAD / simulator / force sensing / markers): Simulation assets of the parts (Factory); force estimate from Franka joint torques (a force-torque sensor is optional); part pose estimate with up to 5 mm error (trained at sigma 2.5 mm); gearbox demo uses the IndustReal Mask R-CNN detector; nut orientation assumed known.
- Limitations stated: Authors: degrades above about 2.5 mm position error; unobserved thread orientation left to future work; a single force threshold may not suit all phases; poor transfer between gear sizes. Project page lists code as 'coming soon'.
- Summary: Sim-to-real RL with a commanded force threshold, dynamics randomisation and success prediction, giving robust peg / gear / nut policies under several millimetres of pose error. It is the strongest published sim-to-real nut-threading baseline (69% on M16) but relies on simulated assets of each part.

#### AlphaNIST: Emergent Assembly Skills from Binary Task Rewards

- First author / year: Octi Zhang, 2026
- Venue: arXiv preprint (2026; comment mentions ICRA, acceptance not stated) (venue_verified = no; source https://arxiv.org/abs/2610.13354)
- Link: arXiv 2610.13354 (https://arxiv.org/abs/2610.13354); project https://alpha-nist.github.io/
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Simulation only (Isaac Lab, single Franka): all 20 part pairs of NIST Assembly Task Board #1 (pegs, gears, electrical connectors, nut threading incl. M4), plus episodes with 1-10 pairs assembled in any order. Point-cloud + proprioception input.
- Success rates and failing stage: One shared policy with binary reward: 98.2% overall, >98% on every task; separately trained policies average 81.4% and get <= 0.3% on M4 nut threading and 4 mm peg from random starts. Multi-pair: 99% (1 pair) falling to 84% (10 pairs). Grasping small parts from the table is the main obstacle for single-task policies.
- Demonstrations and interface: None; binary success reward, 64K-256K parallel environments (410 GPU-hours for the shared policy).
- Requirements (CAD / simulator / force sensing / markers): Simulation assets of all parts; no force input; no real-robot validation.
- Limitations stated: Authors: all results in simulation; robustness to perception error, latency and contact mismatch untested; 20-pair episodes still open.
- Summary: Mega-scale multi-task RL from a binary reward solves the whole NIST board in simulation, including grasp-to-thread nut assembly, but has not been transferred to hardware.

#### Blind Precise Assembly: Proprioceptive Sim-to-Real Peg-in-Hole for Diverse Parts

- First author / year: Antonia Bronars, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2610.23849)
- Link: arXiv 2610.23849 (https://arxiv.org/abs/2610.23849); project https://younghyopark.me/blind-proprioceptive-assembly/
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Peg insertion (1.0-1.5 mm clearance per side), gear meshing, nut threading (M24-M42, 0.05-0.2 mm thread clearance) in MuJoCo; real robot for peg insertion only (Flexiv Rizon 4S + Robotiq 2F-85, 50 Hz).
- Success rates and failing stage: Simulation: blind policy 99.4% peg, >99.9% gear, 99.7% nut. Unseen parts, blind vs visual policy: tighter peg 93.8% vs 54.1%; extreme nut size 98.8% vs 25.5%. Real peg insertion: 173/237 (73%); per peg 66-80%.
- Demonstrations and interface: None (PPO in simulation, 12,288 parallel worlds).
- Requirements (CAD / simulator / force sensing / markers): No CAD of the specific part (trained on procedurally generated parts); no camera and no force-torque sensor (joint positions / velocities only); starts in contact a few centimetres from the hole.
- Limitations stated: Authors: local behaviour only; assumes a start near the hole; slower than visual policies; real pose estimates drift.
- Summary: Shows that a proprioception-only policy trained on procedurally generated geometry generalises to unseen pegs, gears and nuts better than a wrist-camera policy in simulation, with 73% real peg insertion; nut threading is shown in simulation only.

#### SPARR: Simulation-based Policies with Asymmetric Real-world Residuals for Assembly

- First author / year: Yijie Guo, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2602.23253)
- Link: arXiv 2602.23253 (https://arxiv.org/abs/2602.23253); project https://research.nvidia.com/labs/srl/projects/sparr/
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: 10 two-part AutoMate assemblies and 3 NIST board tasks (4 mm round peg, 12 mm rectangular peg, small gear), real single Franka arm with two wrist RealSense D405 cameras; state-based base policy from Isaac Lab plus a vision / force residual learned on the real robot.
- Success rates and failing stage: AutoMate base policy 0.65-0.8 on listed tasks -> SPARR 0.95-1.0; 38.4% relative success gain and 29.7% shorter cycle time over AutoMate on 10 tasks, comparable to HIL-SERL (95-100%). NIST: round peg about 80%, rectangular peg 20/20; base zero-shot 0.4-0.7.
- Demonstrations and interface: No human demonstrations or interventions: 20 successful rollouts of the simulation policy seed the buffer; 0.5 h of real-world RL per task. (HIL-SERL comparison used 20 SpaceMouse demos plus interventions.)
- Requirements (CAD / simulator / force sensing / markers): CAD (simulation and FoundationPose socket localisation); simulator; force/torque readings and wrist RGB for the residual; automatic success detection on the real robot.
- Limitations stated: Authors: plug must be rigidly pre-grasped (no grasp stage); needs a base policy with non-trivial zero-shot success; assumes automated reward / success detection.
- Summary: Combines a state-based simulation policy with a real-world RLPD residual that sees wrist images and force, reaching 95-100% on AutoMate insertions after 30 minutes of real training without human input.

#### AutoMate: Specialist and Generalist Assembly Policies over Diverse Geometries

- First author / year: Bingjie Tang, 2024
- Venue: RSS 2024 (venue_verified = yes; source https://bingjietang718.github.io/automate/)
- Link: arXiv 2407.08028 (https://arxiv.org/abs/2407.08028); project https://bingjietang718.github.io/automate/
- Code / data: https://github.com/isaac-sim/IsaacGymEnvs/blob/automate/docs/automate.md
- Relevance: 2
- Tasks and setup: 100 two-part (plug / socket) assemblies with 0.5-1.0 mm real clearance, 3D-printed. Single Franka Panda, wrist RealSense D435; the socket is held by a fixed Schunk gripper. Simulation in Isaac Gym / Isaac Sim.
- Success rates and failing stage: Simulation specialists: mean 81.5% over 100 assemblies (>= 80% on 80 of them); generalist 80.4% on 20 assemblies. Real: specialists 86.5% and generalist 84.5% over 20 assemblies (200 trials each); with perception-initialised poses 90.0% (45/50) and 86.0% (43/50). Failures attributed to unstable grasps on irregular geometry and plug-socket slip.
- Demonstrations and interface: No human demonstrations: demonstrations come from assembly-by-disassembly in simulation and are imitated inside RL (dynamic time warping). Generalist distilled from 5,000 specialist episodes per assembly.
- Requirements (CAD / simulator / force sensing / markers): CAD mesh of every part (for simulation and for pose estimation); simulator; no force-torque sensor; no markers; 3D-printed parts and fixed socket.
- Limitations stated: Authors: 20 assemblies stay below 80%; only two-part assemblies (no sequence planning); translation-only trajectory matching; plug is handed to the gripper manually in real trials (1-3 mm, 5-10 deg perturbation).
- Summary: Large CAD-derived dataset of 100 insertion-type assemblies with simulation-trained specialist and generalist RL policies that transfer zero-shot at about 85% real success. Entirely dependent on CAD and limited to single two-part insertions.

#### IndustReal: Transferring Contact-Rich Assembly Tasks from Simulation to Reality

- First author / year: Bingjie Tang, 2023
- Venue: RSS 2023 (venue_verified = yes; source https://arxiv.org/abs/2305.17110)
- Link: arXiv 2305.17110 (https://arxiv.org/abs/2305.17110); project https://sites.google.com/nvidia.com/industreal
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Pick, place, insert for pegs (round / rectangular, 8-16 mm, 0.5-0.6 mm clearance), gears (20-60 mm) and NEMA connectors. Isaac Gym (Factory) training, zero-shot on a single Franka Panda with wrist RealSense D435.
- Success rates and failing stage: Real: pick 158/160 (98.8%); insert 100/120 (83.3%; pegs 76.7%, gears 92.5%, connectors 85%); pick-place-insert 107/120 (89.2%). Simulation insert: pegs 88.6%, gears 82.0%. Insertion is the weakest stage; failures are gripper slip and wedging.
- Demonstrations and interface: None (simulation RL only).
- Requirements (CAD / simulator / force sensing / markers): CAD of parts for simulation; no force-torque sensor (deliberately avoided); one AprilTag for camera calibration; RGB detector for part localisation; tolerates about 2 mm observation noise.
- Limitations stated: Authors: only NIST-board-style parts; slip and wedging failures (suggest tactile sensing and better friction models); no passive compliance; simulator may be inadequate for harder tasks.
- Summary: Simulation-aware policy update, SDF reward, curriculum and a policy-level action integrator that make Factory-trained insertion policies transfer to a real Franka at 83-99% without force sensing. It is the base that AutoMate, FORGE and later NVIDIA work build on.

#### FINEST: A Benchmark for Submillimeter Robotic Insertion with Exploratory Demonstrations and Force Feedback

- First author / year: Pengwei Zhang, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2612.04960)
- Link: arXiv 2612.04960 (https://arxiv.org/abs/2612.04960); project https://awilekong.github.io/FINEST-Paper/
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Simulation benchmark of insertion tasks at controlled clearances with a pipeline that generates exploratory (search-through-contact) demonstrations and a force-torque interface; real-robot check (abstract only read).
- Success rates and failing stage: Abstract: policies trained only on direct-insertion demonstrations degrade sharply at sub-millimetre clearance; exploratory demonstrations and force feedback each help and are best combined. No numbers in the abstract.
- Demonstrations and interface: Generated demonstrations (no teleoperation described in the abstract).
- Requirements (CAD / simulator / force sensing / markers): Simulator; force-torque input.
- Limitations stated: null (not found on the pages read)
- Summary: Argues with a benchmark that demonstration content matters for tight insertion: demos must include contact-search behaviour, not only clean straight-in insertions.

#### MatchMaker: Automated Asset Generation for Robotic Assembly

- First author / year: Yian Wang, 2025
- Venue: ICRA 2025 (venue_verified = yes; source https://arxiv.org/abs/2503.05887)
- Link: arXiv 2503.05887 (https://arxiv.org/abs/2503.05887)
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Generates simulation-ready mating part pairs (single-axis, two-part) from nothing, one part, or an existing pair, with user-set clearance; policies trained in Isaac and tested with 3D-printed parts.
- Success rates and failing stage: Real: five generated pairs, 10 trials each, 82% average. Valid-pair yield per diffusion sample 0.01-0.10.
- Demonstrations and interface: None.
- Requirements (CAD / simulator / force sensing / markers): B-rep CAD of at least one part; GPT-4o + BrepGen; simulator.
- Limitations stated: Authors: shapes limited to 50 surfaces; single-axis two-part only; no rotational / helical assemblies.
- Summary: Generative pipeline that creates the mating counterpart of a CAD part and sets clearances, to scale up simulation training assets for insertion policies.

#### SRSA: Skill Retrieval and Adaptation for Robotic Assembly Tasks

- First author / year: Yijie Guo, 2025
- Venue: ICLR 2025 (venue_verified = yes; source https://proceedings.iclr.cc/paper_files/paper/2025/file/2b3a408f243e5bad72c19fc9db732229-Paper-Conference.pdf)
- Link: arXiv 2503.04538 (https://arxiv.org/abs/2503.04538); project https://srsa2024.github.io/
- Code / data: https://github.com/NVlabs/SRSA
- Relevance: 1
- Tasks and setup: AutoMate two-part assemblies: 90 prior tasks as a skill library, 10 new tasks; real Franka on 5 assemblies.
- Success rates and failing stage: Simulation (dense reward): 82.6% vs AutoMate 69.4%; real: 90% vs 54% (50 trials each); 2.4x fewer samples.
- Demonstrations and interface: None (disassembly paths generated automatically).
- Requirements (CAD / simulator / force sensing / markers): CAD meshes for all tasks; simulator; no force sensing.
- Limitations stated: Authors: does not handle rotational / helical (nut-and-bolt) assemblies; specialist policies only; 90% is below industrial needs.
- Summary: Retrieves the most relevant existing insertion policy by geometry / dynamics / action embeddings and fine-tunes it, improving sample efficiency and real success over AutoMate.

#### Factory: Fast Contact for Robotic Assembly

- First author / year: Yashraj Narang, 2022
- Venue: RSS 2022 (venue_verified = yes; source https://arxiv.org/abs/2205.03532)
- Link: arXiv 2205.03532 (https://arxiv.org/abs/2205.03532); project https://sites.google.com/nvidia.com/factory
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Simulation methods (SDF contact, contact reduction) and assets: 60 part models (nuts / bolts, pegs, gears, connectors), 3 environments, 7 controllers; 1,000 nut-and-bolt interactions simulated in real time. Proof-of-concept RL for nut-and-bolt assembly in simulation.
- Success rates and failing stage: null (not found on the pages read)
- Demonstrations and interface: None.
- Requirements (CAD / simulator / force sensing / markers): CAD of parts with thread geometry; GPU simulator (Isaac Gym).
- Limitations stated: null (not found on the pages read)
- Summary: The simulation foundation for threaded and tight-clearance contact used by FurnitureSim, IndustReal, AutoMate, FORGE and Residual Copilot.

### F. Bimanual and multi-part assembly

#### Fabrica: Dual-Arm Assembly of General Multi-Part Objects via Integrated Planning and Learning

- First author / year: Yunsheng Tian, 2025
- Venue: CoRL 2025 (Oral, Best Paper Award) (venue_verified = yes; source https://fabrica.csail.mit.edu)
- Link: arXiv 2506.05168 (https://arxiv.org/abs/2506.05168); project https://fabrica.csail.mit.edu
- Code / data: https://github.com/yunshengtian/Fabrica
- Relevance: 3
- Tasks and setup: 7 multi-part assemblies: beam (5 parts), plumber block (5), car (6), gamepad (6), cooling manifold (7), duct (8), stool (9). Dual-arm: two Franka Panda arms with parallel grippers; one arm holds, the other inserts. Planning in RedMax, RL in Isaac Gym, zero-shot to real.
- Success rates and failing stage: Real step-wise success without intervention: Fabrica 80% overall (beam 75, plumber block 83, car 80, gamepad 87, manifold 72, duct 71, stool 92) vs adapted ASAP 55% and open-loop tracking 23%. Whole-assembly completion with 0 / 1 / 2 human interventions: 15% / 81% / 95%. Simulation step success 70-99%. Failures: small parts slipping in the gripper during insertion, accumulated error in large assemblies, earlier parts shifting.
- Demonstrations and interface: No human demonstrations or teleoperation; planner output guides a generalist RL insertion policy (residual on planned path).
- Requirements (CAD / simulator / force sensing / markers): CAD meshes of all parts; simulators; automatically generated pickup fixtures (parts must start in a fixture, no vision); no force-torque sensor and no camera feedback (joint encoders only, impedance control).
- Limitations stated: Authors: insertion-only (no screwing or sliding); no sub-assembly reorientation, regrasps or handovers; parts must be light; no vision-based alignment or bin picking; visible sim-to-real gap; only 15% of full assemblies finish with zero interventions.
- Summary: End-to-end planner (sequence, grasps, fixtures, dual-arm motion) plus a learned insertion policy that assembles 5-9 part objects from CAD on two Franka arms at 80% per-step success. It is the closest published system to dual-arm 'one holds, one inserts' assembly, but excludes screwing and needs CAD and fixtures.

#### VT-Refine: Learning Bimanual Assembly with Visuo-Tactile Feedback via Simulation Fine-Tuning

- First author / year: Binghao Huang, 2025
- Venue: CoRL 2025 (venue_verified = yes; source https://arxiv.org/abs/2510.14930)
- Link: arXiv 2510.14930 (https://arxiv.org/abs/2510.14930); project https://binghao-huang.github.io/vt_refine/
- Code / data: none confirmed
- Relevance: 3
- Tasks and setup: Five bimanual plug-socket assemblies from AutoMate (about 2 mm clearance): both parts grasped and inserted in the air. Real + simulation. Platforms: two 6-DoF WidowX arms (ALOHA-style, soft fin grippers) and a semi-humanoid with two Kinova Gen3 arms; FlexiTac tactile pads (12x32 taxels per finger, about $10 each); one RealSense D455.
- Success rates and failing stage: Real tabletop (per asset): vision-only BC 0.20-0.40 -> 0.30-0.75 after simulation RL fine-tuning; visuo-tactile BC 0.35-0.65 -> 0.75-0.95 after fine-tuning. Semi-humanoid: visuo-tactile 0.30-0.35 -> 0.60-0.65. RL without BC pre-training: 0.00. Authors: the bottleneck is 'the fine, real-time adjustments required during the insertion phase'.
- Demonstrations and interface: 30 real demonstrations per task (ablation 10 / 30 / 50). Tabletop: leader-follower (ALOHA 2 style, second pair of identical arms). Semi-humanoid: Meta Quest 2 controllers. Collection time not reported.
- Requirements (CAD / simulator / force sensing / markers): CAD of the parts and a digital twin with tactile simulation (Isaac Gym + TacSL), manually calibrated; tactile pads (normal force only); point cloud from one depth camera; sparse reward; no markers.
- Limitations stated: Authors: needs object CAD (they want a CAD-free pipeline); manual real-sim calibration; no shear sensing; no deformables; longer horizons need much more training.
- Summary: Real-to-sim-to-real: a visuo-tactile diffusion policy trained from 30 leader-follower demos is fine-tuned with RL (DPPO) in a tactile-capable simulator and transferred back, raising bimanual in-air insertion from about 0.5 to 0.75-0.95. Uses low-cost 6-DoF arms similar to the team's hardware, but depends on CAD.

#### BrickCraft-Duo: Efficient Dual-Arm Skill Learning and Refinement for Compositional Long-Horizon Assembly

- First author / year: Jichuan Yu, 2026
- Venue: arXiv preprint (2026) (venue_verified = yes; source https://arxiv.org/abs/2609.28281)
- Link: arXiv 2609.28281 (https://arxiv.org/abs/2609.28281); project https://jichuan-yu.github.io/BrickCraft-Duo
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real-world only: LEGO Duplo structures of 4-9 steps (Snake, Toy Gun, Gate, Scale, Eagle), each with 1-2 'CoAssembly' steps where one arm inserts while the other arm supports a partially supported / overhanging structure. Two Franka Panda arms facing each other, wrist cameras + one workspace camera, force in the proprioceptive state.
- Success rates and failing stage: Single-step on partially supported bricks (20 trials): one-arm insertion 0% (structure detaches), insertion with the second arm supporting 75%. Long-horizon success before -> after human-in-the-loop refinement: Snake 5/5, Toy Gun 4/5, Gate 1/5 -> 4/5, Scale 0/5 -> 4/5, Eagle 0/5 -> 3/5; step completion 73-100% -> 95-100%. Misalignment during insertion is the common failure.
- Demonstrations and interface: SpaceMouse teleoperation, one demonstration per assembly step: 560 single-arm and 230 dual-arm (support + insert) demonstrations; a few corrective demonstrations added only for failing steps (about 3 extra relevant demos per step).
- Requirements (CAD / simulator / force sensing / markers): No CAD, no simulator, no markers (bricks tracked with SAM 2); target structure given as brick types and grid positions; force readings; a human places the first anchor brick.
- Limitations stated: Authors: predefined assembly modes and standard brick geometry only; no autonomous skill discovery; cross-arm domain gap.
- Summary: Real-world diffusion-policy skills for single-arm and dual-arm brick insertion, composed by a stability-aware planner and refined with targeted human corrections. It gives direct evidence that a supporting second arm is what makes insertion on unstable sub-assemblies possible (0% -> 75%).

#### Refinery: Active Fine-tuning and Deployment-time Optimization for Contact-Rich Policies

- First author / year: Bingjie Tang, 2025
- Venue: arXiv preprint (2025; 'in submission') (venue_verified = yes; source https://arxiv.org/abs/2510.11019)
- Link: arXiv 2510.11019 (https://arxiv.org/abs/2510.11019); project https://refinery-2025.github.io/refinery/
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: 100 two-part AutoMate assemblies and 5 multi-part assemblies (5-9 parts, 26 steps in total, from ASAP). Simulation and real: single Franka Research 3 with a table-mounted gripper holding the base; 3D-printed parts.
- Success rates and failing stage: Two-part: simulation 80.5% -> 91.5%; real 76/100 -> 97/100. Multi-part full sequences in simulation: baseline 21-83% -> Refinery 61-98%. Real multi-part fully autonomous sequences: 8/10, 6/10, 5/10 on three assemblies; per-step 146/160 (90.6%). Failures: grasp slip / rotation during transport, previously assembled parts displaced by insertion forces, 3D-print tolerance.
- Demonstrations and interface: No human demonstrations (AutoMate-style RL with imitation of disassembly paths); a human corrected failed steps in real long-sequence trials.
- Requirements (CAD / simulator / force sensing / markers): CAD mesh of every part; simulator; state-based policy with given goal poses; no perception pipeline or force sensing described.
- Limitations stated: Authors: grasp instability, disturbance of earlier parts, part flex; perception-driven initialisation, tighter tolerances and force control are future work.
- Summary: Bayesian-optimisation-guided fine-tuning and deployment-time selection of initial conditions make chained insertion policies robust enough for 5-9 part assemblies, completing 50-80% of full real sequences autonomously.

#### Assembling Two Parts in One Hand

- First author / year: Liuao Pei, 2026
- Venue: CoRL 2026 (venue_verified = yes; source https://arxiv.org/abs/2609.10137)
- Link: arXiv 2609.10137 (https://arxiv.org/abs/2609.10137); project https://ltbgbird.github.io/in-hand-assembly-page/
- Code / data: https://ltbgbird.github.io/in-hand-assembly-page/
- Relevance: 1
- Tasks and setup: One dexterous hand mates two rigid parts without a second arm or fixture (bottle cap, syringe, marker); simulation RL, zero-shot to hardware with one camera (abstract only read).
- Success rates and failing stage: null (not found on the pages read)
- Demonstrations and interface: None (RL with one human reference hand pose).
- Requirements (CAD / simulator / force sensing / markers): Dexterous hand; simulator.
- Limitations stated: null (not found on the pages read)
- Summary: In-hand assembly as an alternative to bimanual hold-and-insert; not applicable to parallel grippers but shows the 2026 direction of dexterous-hand assembly.

#### BiAssemble: Learning Collaborative Affordance for Bimanual Geometric Assembly

- First author / year: Yan Shen, 2025
- Venue: ICML 2025 (venue_verified = yes; source https://arxiv.org/abs/2506.06221)
- Link: arXiv 2506.06221 (https://arxiv.org/abs/2506.06221); project https://sites.google.com/view/biassembly/
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: Bimanual re-assembly of broken object fragments (pick-up, alignment, assembly) in SAPIEN on Breaking Bad shapes (15 categories); qualitative real tests with two Franka arms.
- Success rates and failing stage: Simulation: 24.1% on novel instances and 17.4% on unseen categories vs 8.4% / 7.2% for DualAfford and 0.3-0.4% for ACT. No quantitative real results.
- Demonstrations and interface: None (simulation samples).
- Requirements (CAD / simulator / force sensing / markers): Point clouds of the fragments plus an imagined assembled shape; no CAD; FoundationPose for part poses.
- Limitations stated: Authors: grasp failures on heavy / smooth / flat parts; collisions at seams; real evaluation qualitative.
- Summary: Affordance-based two-arm policy for geometric (fracture) assembly without CAD; shows how low absolute success still is (about 24%) for bimanual alignment of arbitrary geometry.

#### Two by Two: Learning Multi-Task Pairwise Objects Assembly for Generalizable Robot Manipulation

- First author / year: Yu Qi, 2025
- Venue: CVPR 2025 (venue_verified = yes; source https://arxiv.org/abs/2504.06961)
- Link: arXiv 2504.06961 (https://arxiv.org/abs/2504.06961)
- Code / data: none confirmed
- Relevance: 1
- Tasks and setup: 2BY2 dataset: 517 object pairs (1,034 instances), 18 everyday pairwise assembly tasks (plug-socket, flower-vase, bread-toaster, lids ...); two-step SE(3)-equivariant pose prediction from point clouds; real UR5 tests on 4 tasks.
- Success rates and failing stage: Real (10 trials each): cup 8, flower 10, bread 6, plug 7 of 10 (77.5% overall) vs 22.5% for the SE(3) baseline.
- Demonstrations and interface: None (pose supervision from meshes).
- Requirements (CAD / simulator / force sensing / markers): Object point clouds (scanned); no CAD at test time; no force sensing.
- Limitations stated: null (not found on the pages read)
- Summary: Pose-prediction approach to everyday pairwise assembly from point clouds; predicts where the parts should end up but not the contact-rich motion.

### G. Assisted teleoperation and data collection for assembly

#### Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (Residual Copilot)

- First author / year: Shuo Sha, 2026
- Venue: CoRL 2026 (Spotlight) (venue_verified = yes; source https://residual-copilot.github.io/)
- Link: arXiv 2603.17016 (https://arxiv.org/abs/2603.17016); project https://residual-copilot.github.io/
- Code / data: https://github.com/shuosha/Residual_Copilot ; https://github.com/shuosha/Residual_Copilot_Deployment
- Relevance: 3
- Tasks and setup: Gear meshing, nut threading, peg insertion (NIST board #1, radial clearance < 1 mm). Single UFactory xArm7 with wrist force-torque sensor (admittance control), GELLO leader arm for teleoperation, FoundationPose object tracking from a RealSense D455. Simulation in Isaac Lab (Factory assets).
- Success rates and failing stage: Simulation task progression with a kNN pilot (1000 trials): copilot 1.00 gear / 0.99 peg / 0.81 nut vs no copilot 0.87 / 0.85 / 0.16. User study with 16 people (12 novices on gear and peg, 4 experienced on nut): higher success for novices, faster for experts; nut-threading success improves 'by up to 30%' (exact per-task study numbers are only in a figure). Project-page side-by-side demo: nut threading 40% -> 100% success; gear meshing 16.4 s -> 10.9 s; peg insertion 26.0 s -> 18.1 s. Downstream vision diffusion policy on gear meshing: trained on plain teleoperation data grasp 7/20, insert 1/20; trained on copilot data grasp 18/20, insert 11/20 (matched attempts). Insertion / threading is the stage that fails without assistance.
- Demonstrations and interface: GELLO leader-follower; kNN human surrogate fitted from 'less than five minutes' of real teleoperation per task; residual copilot trained with model-free RL against the surrogate in simulation.
- Requirements (CAD / simulator / force sensing / markers): A simulated twin of the task (real-to-sim with system identification; Factory nut / gear / peg assets, i.e. part geometry is known); wrist force-torque sensor; object pose tracking (FoundationPose, which itself needs a mesh); no markers.
- Limitations stated: Authors: assumes the operator behaves the same with and without assistance (operators may adapt, causing distribution shift); GELLO limits forced nut threading to three 60-degree turns instead of 180 degrees.
- Summary: Shared autonomy where a residual RL policy, trained in simulation against a kNN model of the operator, corrects teleoperation commands on contact-rich tasks. It improves operator success / speed and yields demonstrations that train a much better downstream policy, but it needs a simulation of the specific parts.

#### Learning Dexterous Manipulation Skills from Imperfect Simulations (DexScrew)

- First author / year: Elvis Hsieh, 2026
- Venue: ICRA 2026 (venue_verified = yes; source https://dexscrew.github.io/)
- Link: arXiv 2512.02011 (https://arxiv.org/abs/2512.02011); project https://dexscrew.github.io/
- Code / data: https://github.com/x-robotics-lab/dexscrew ; https://github.com/x-robotics-lab/skill-teleop
- Relevance: 3
- Tasks and setup: Nut-bolt fastening (square, triangular, and unseen hexagonal / cross-shaped nuts) and screwdriving with a 12-DoF XHand on a UR5e; fingertip tactile arrays (120 three-axis elements each); no vision. Real robot.
- Success rates and failing stage: Nut-bolt progress ratio (10 trials): BC without tactile / history 30-75%; BC with tactile + history 95-98.75% on all four nut shapes. Screwdriving: direct sim-to-real 41.6% and expert replay 50.8% (never complete), BC without tactile 69.2%, BC with tactile + history 95.0%. Direct sim-to-real can rotate the nut but cannot drive it down the thread.
- Demonstrations and interface: Skill-assisted teleoperation: a finger-rotation skill trained by RL in a simplified simulation (nut / handle on a revolute joint, no thread) is triggered by the operator, who controls only the wrist with a Quest controller. 50 trajectories per nut type (about 80 s each) and 72 screwdriver trajectories (120-180 s each).
- Requirements (CAD / simulator / force sensing / markers): No thread-accurate CAD or simulation (simplified revolute-joint model only); tactile sensing required; multi-fingered hand; no markers; nut pre-installed on the bolt and screwdriver pre-inserted.
- Limitations stated: Authors: assisted teleoperation still limits data scaling; starts after the nut is on / the driver is seated; long-horizon assembly would need vision and possibly force-torque sensing.
- Summary: Uses an imperfect simulation only to learn a rotation primitive, then collects real tactile data through skill-assisted teleoperation and trains a BC policy that reaches about 95% progress on nut fastening and screwdriving. It is the closest published pattern to 'assisted teleoperation -> data -> policy' for threaded fastening without accurate CAD.

#### SUBTA: A Framework for Supported User-Guided Bimanual Teleoperation in Structured Assembly

- First author / year: Xiao Liu, 2026
- Venue: ICRA 2026 (venue_verified = yes; source https://arxiv.org/abs/2603.10459)
- Link: arXiv 2603.10459 (https://arxiv.org/abs/2603.10459)
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Eight block-structure assembly tasks with five wooden blocks (pick, place, stand, lie ...), bimanual robot teleoperated through VR (HTC Vive Pro Eye) with a digital twin; blocks tracked with ArUco markers and three RealSense D435.
- Success rates and failing stage: User study, N = 12: success 55.6% (plain teleoperation) / 69.7% (motion support only) / 75.0% (SUBTA: intent estimation + scene-graph planning + snapping / alignment); position error 0.033 / 0.021 / 0.016 m; orientation error 4.9 / 2.4 / 1.9 deg; completion time about 84 / 78 / 79 s; lower mental demand. Success gain not statistically significant.
- Demonstrations and interface: 495 teleoperated demonstrations (480 min) used only to train the intention estimator; no manipulation policy is trained from the data.
- Requirements (CAD / simulator / force sensing / markers): Known goal structure (goal scene graph with relative transforms); fiducial markers on parts; VR headset; no force sensing.
- Limitations stated: Authors: small study; agency improvement not significant; snapping needs more adaptive triggering.
- Summary: Assisted bimanual VR teleoperation for block assembly that predicts the operator's intended sub-goal and snaps motion to it. Shows accuracy and workload benefits, but on marker-tracked block stacking without contact-rich insertion, and without training a downstream policy.

#### RaC: Robot Learning for Long-Horizon Tasks by Scaling Recovery and Correction

- First author / year: Zheyuan Hu, 2025
- Venue: arXiv preprint (2025) (venue_verified = yes; source https://arxiv.org/abs/2509.07953)
- Link: arXiv 2509.07953 (https://arxiv.org/abs/2509.07953); project https://rac-scaling-robot.github.io/
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: Real bimanual xArm-7 pair: shirt hanging (5 sub-tasks), airtight container lid sealing (5), clamshell take-out box packing (7); one simulated bimanual assembly task (3 sub-tasks).
- Success rates and failing stage: Shirt hanging: 78.3% full-task success with 5 h of data, versus 75.0% reported by ALOHA Unleashed with about 89 h. At least 2x data efficiency over collecting only full demonstrations; better than HG-DAgger (exact baselines in figures).
- Demonstrations and interface: Oculus Quest controllers. After an initial round of full demos, the operator intervenes on policy rollouts: each intervention must contain a recovery segment (back to a familiar state) followed by a correction segment, and the episode ends after the intervention; 6-10 rounds.
- Requirements (CAD / simulator / force sensing / markers): No CAD, markers or force sensing; simulator only for the simulated task.
- Limitations stated: No explicit limitations section in the part read; online RL and VLA integration listed as future work.
- Summary: Data-collection protocol that deliberately gathers recovery and correction segments instead of more clean demonstrations, giving an order-of-magnitude data saving on long-horizon bimanual tasks.

### H. Seminal earlier work

#### Can robots assemble an IKEA chair?

- First author / year: Francisco Suárez-Ruiz, 2018
- Venue: Science Robotics 3(17), 2018 (venue_verified = yes; source https://www.ntu.edu.sg/mae/news-events/news/detail/-mae-robot-assembles-an-ikea-chair)
- Link: https://www.science.org/doi/10.1126/scirobotics.aat6385
- Code / data: none confirmed
- Relevance: 2
- Tasks and setup: IKEA Stefan chair assembled by two six-axis industrial arms with parallel grippers, wrist force sensors and a 3D camera (wooden-pin insertion, bimanual transport of parts).
- Success rates and failing stage: One complete assembly in 20 min 19 s: 11 min 21 s motion planning, 8 min 55 s execution, 3 s part localisation. No success-rate statistics on the pages opened.
- Demonstrations and interface: None (model-based planning and force control).
- Requirements (CAD / simulator / force sensing / markers): Wrist force sensors, 3D camera, hand-engineered task sequence (the step sequence was hard-coded; learning from demonstration / manuals named as future work).
- Limitations stated: Sequence hard-coded through considerable engineering effort; no learning. (Journal page itself returned HTTP 403; facts taken from the NTU release.)
- Summary: Seminal demonstration that off-the-shelf arms with force control can assemble a real IKEA chair when every step is engineered; the reference point for 'CAD + planning + force control' approaches.

## 4. Seen but not entered

These appeared on pages opened during the search (arXiv listings, an unofficial CoRL 2026 paper list, or abstract pages) but were not read in enough detail to enter, or are outside the topic. IDs are as shown on those pages.

- JARVIS: From Visual Manuals to Autonomous Robotic Assembly, arXiv 2610.27618 - LEGO brick assembly benchmark for LLM agents in Isaac Sim (50 tasks); best model matches 25% of required steps. Not furniture, no real robot.
- AssemblyWorld: Rethinking 3D Assembly with General-Purpose Agents, arXiv 2609.40353 - agents assemble parts in a rendered 3D environment (100 tasks incl. furniture); best 59.4% complete-assembly success. No robot.
- Learning to Assist: Collaborative VLAs for Implicit Human-Robot Collaboration, arXiv 2606.12475, CoRL 2026 - human-robot collaborative assembly, 16-person study.
- DIA: Denoising Intermediate Advantage for Diffusion Policy Optimization, arXiv 2609.12245 - used for one table row above.
- PACE: Temporal-Role Tactile Conditioning for Chunk-Based Insertion Policies, arXiv 2610.16308 - listed as a CoRL 2026 oral on an unofficial list; not opened.
- AssemLM: A Spatial Reasoning Multimodal Large Language Model for Robotic Assembly, arXiv 2604.08983 - listed as CoRL 2026; not opened.
- FACA: Force-Aware Contact Adaptation for Task-Parameterized Robotic Assembly - listed as CoRL 2026, no arXiv link shown; not opened.
- From Reach to Insert: Tactile-Augmented Precision Assembly under Sub-Millimeter Tolerances, arXiv 2605.04649 - not opened.
- ForceRFT: Refining VLA Actions through Force-Guided Residual Reinforcement Learning, arXiv 2609.22840 - not opened.
- A Balanced Data Diet: Addressing the Exploration Bottleneck in Mega-Scale RL for Robot Control, arXiv 2610.12465, CoRL 2026 - not opened (same first author as AlphaNIST).
- BrickCraft (arXiv 2605.07605), BrickSim (arXiv 2603.16853, RA-L), APEX-MR (arXiv 2503.15836, RSS 2025), WorkBenchMark (arXiv 2606.19358) - LEGO / brick assembly line of work; only BrickCraft-Duo was entered.
- Flat-Pack Bench (arXiv 2605.21625, CVPR 2026) and Repair2Skill (arXiv 2612.04796) - furniture-assembly video understanding for VLMs and furniture repair; not opened.
- RoboAssembly (arXiv 2112.10143), Blocks Assemble! (arXiv 2203.13733), Bi-Manual Block Assembly via Sim-to-Real RL (arXiv 2303.14870), REDS (arXiv 2502.20630, FurnitureBench reward learning), DECAF (arXiv 2408.16125, human-robot furniture assembly) - abstract pages or listings seen, venues not confirmed.

## 5. Could not verify

- Humanoid IKEA Assembly Challenge (IROS 2026): no leaderboard, score table or technical report was found. First place for MERL / Mitsubishi Electric "MEL-Craft" comes from the two organisations' own pages. Team count is inconsistent (MERL: about 34 registered; a BitRobot post quoted in search results: 9 teams ran; the post itself could not be opened). Neither page says how many legs were attached or whether the table was finished.
- HIL-SERL: the Science Robotics page returned HTTP 403; the arXiv page and the code repository list only the preprint. Journal details come from search-result listings.
- Can robots assemble an IKEA chair? (Science Robotics 2018): journal page returned HTTP 403; facts come from the NTU press page.
- TEST (Generalize by Touching): no venue on the arXiv page.
- AlphaNIST: arXiv comment says "ICRA" without saying accepted.
- IKEA ASM: venue not on the arXiv page.
- FurnitureVLA: arXiv gives no venue; the project page names a CoRL 2026 workshop.
- "Assemble Them All" (assembly-by-disassembly planner cited by ASAP / AutoMate): the arXiv ID tried was a different paper, so it is not entered.
- Abstract only (no full text read): LABIT, FINEST, FACT (Demystifying ... VLAs), Assembling Two Parts in One Hand, Adversarial Skill Chaining, Factory, IKEA-Manual, IKEA ASM.
- The arXiv API returned HTTP 429 for the whole session; arXiv listing, abstract and HTML pages were used instead. Late-2026 coverage therefore depends on arXiv search-page listings and web search, and may miss papers whose abstracts do not contain the searched terms.

## 6. Gaps

Statements below are limited to the papers verified in this file and to the parts of them that were read.

1. No published method paper on the IKEA UTTER table. The only sources are the IROS 2026 challenge site, two press pages, and public data: 533 teleoperated Unitree G1 episodes (CC-BY-4.0, Hugging Face) and one team's per-skill datasets and checkpoints. No per-stage success numbers exist publicly. Closest papers: FurnitureVLA (same lab as the winning team; real IKEA LACK / IVAR, bimanual, VLA) and FurnitureBench (scaled 3D-printed table legs).

2. No learned policy has been shown to finish a real, full-size piece of furniture with its real fasteners. FurnitureVLA replaces fasteners with magnets and says so. Manual2Skill has a human do every insertion. HIL-SERL assembles a 4-board IKEA shelf at 10/10 but with one separately trained policy per stage and fixtures. FurnitureBench baselines complete no full model. The 2018 Science Robotics chair was hard-coded. Fabrica and Refinery finish 5-9 part assemblies but exclude screwing.

3. Screwing a threaded leg is reported only on FurnitureBench-size printed legs, mostly single-arm: TRANSIC screw skill 85%, ResiP 5-6/10 for the whole one_leg task, DPPO 16/20 with state input, TEST 0.9 with tactile sensors, QDP 7/18, Play2Perfect 5/7 with a five-finger hand. None of these reports multi-turn threading with repeated regrasps on a full-length leg, and none (in the parts read) reports randomising the thread start phase. For nuts: FORGE reaches 69% on M16 with nut orientation assumed known, Residual Copilot limits the task to three 60-degree turns, DexScrew starts with the nut already on the bolt.

4. High success on tight insertion or threading almost always rests on CAD plus a simulator of the specific parts: IndustReal, AutoMate, SRSA, FORGE, Fabrica, Refinery, VT-Refine, Play2Perfect, ARCH, SPARR, Residual Copilot. VT-Refine's authors name a CAD-free pipeline as future work. The CAD-free routes that work are (a) real-world RL with a human supervisor (HIL-SERL 1-2.5 h per stage; RL Token up to 5 h), (b) scripted skills plus tactile sensing (TEST), (c) a simplified simulation used only for a rotation primitive (DexScrew), (d) procedurally generated training parts (Blind Precise Assembly, real result for pegs only). No verified paper does threaded fastening of an object known only from a few reference images.

5. Assistance during teleoperation for contact-rich assembly, with evidence that the assisted data trains a better policy, exists in two papers: Residual Copilot (downstream insertion 1/20 -> 11/20) and DexScrew. Both depend on things outside a no-CAD, parallel-gripper setup: Residual Copilot needs a simulated twin of the parts, a wrist force-torque sensor and mesh-based pose tracking; DexScrew needs a multi-finger hand with tactile arrays. SUBTA assists bimanual VR teleoperation but only for marker-tracked block placement and trains no policy. No verified paper assists camera-based bare-hand teleoperation, assists a bimanual hold-and-screw task, or learns the assistance without a simulator of the parts.

6. Bimanual "one arm holds or supports, the other fastens" is covered only for insertion: Fabrica (CAD, fixtures, no vision), VT-Refine (in-air plug-socket, about 2 mm clearance), BrickCraft-Duo (support arm raises brick insertion on unstable structures from 0% to 75%), FurnitureVLA (magnets). No verified paper reports bimanual screwing with a success rate.

7. Low-cost 6-DoF arms appear in VT-Refine (WidowX), RoboTTT (YAM) and the RoCo challenge platform, on small parts. No verified paper studies furniture-size parts on such arms (payload, stiffness, reach), and RoboTTT completes its 10-stage toy assembly only 2/10 times with 5 h of data.

8. End-to-end policies do not yet carry long assembly horizons: flat policies 0/10 on FMB multi-stage tasks with thousands of demos; end-to-end diffusion policy and PPO 0% in ARCH; monolithic pi0.5 0% on the real IVAR chair; pi0.5 and GR00T N1.7 at or below 1.4% within 10 mm on RoboBuilder. Every system that works decomposes the task and adds something for the hand-over between skills (progress signal, terminal-state regularisation, foresight residual, human-sequenced skills). Recovery from a failed insertion or a jammed thread in furniture is not evaluated anywhere; RaC and the RoCo winner show that recovery data matters on other tasks.

9. Manuals and video cover "what goes where", not contact. Manual-to-plan accuracy drops to 0% beyond 9 parts (Manual2Skill), part identification from manuals is about 56% F1 (CAPER), zero-shot VLM pose reasoning has 0 accuracy at the 0.01 threshold (AssemState), and part segmentation / pose on internet assembly videos is poor (IoU 0.09-0.16 in IKEA Manuals at Work). No verified paper turns internet assembly video into robot demonstrations for a contact-rich step.

10. Reporting practice: per-stage success is given by FurnitureBench, ResiP (real), TRANSIC, ARCH, Fabrica, FORGE, FurnitureVLA, Play2Perfect and FlowDPG, and in all of them insertion / alignment is the stage that fails most. Robustness to initial-pose randomness is rarely pushed: KORR shows the best residual methods falling to 44% at high randomness and 8% under disturbances.
