# Leg screwing with a position-controlled arm: literature note (2026-12-03)

Every URL below was opened and read. "Unverified" marks what I could not confirm in the text.

## 1. Thread-start finding, engagement, cross-threading

- **Back-spin until a spike, then forward.** Reverse rotation under axial preload gives one axial-force spike per revolution, coincident with a sudden drop in end-effector height. Robot version: contact at |Fz| >= 10 N, 10 Hz low-pass, spike = Fz range >= 5 N in a rolling window, then one fixed forward turn and release. No success rate reported; Kinova Gen3 with a compliant controller. Golani et al., *Robotics* (MDPI) 14(12):182, 2025. https://www.mdpi.com/2218-6581/14/12/182
- **The same heuristic is old:** manual threading rotates "the wrong way for half a turn" first. Nicolson & Fearing, ICRA 1993. https://people.eecs.berkeley.edu/~ronf/PAPERS/icra93.pdf
- **Torque variant:** drive counter-clockwise, watch for negative torque/relaxation; the point where the screw drops back after climbing the first helix is taken as thread start. US 7549204 (Western Digital, 2009). https://patents.google.com/patent/US7549204B1/en
- **Engage primitive in the loosening direction** before screwing; screwing ends on a sensed moment. Galbally et al., "Elly", arXiv 2022. https://arxiv.org/abs/2208.11845
- **Tilt, not lateral offset, is the problem.** Lateral errors (0.3 cm tested) are corrected by simple compliance; tilt causes cross-threading or jamming, and a linear controller cannot tell the two apart. The torque-vs-angle "fastening signature" slope indicates tilt only roughly. Nicolson & Fearing 1993 (same URL).
- **Engagement check by pulling up:** success defined as nut lowered 2.5 mm so it "cannot be lifted by a vertical motion". Noseworthy et al., FORGE, arXiv 2408.04587. https://arxiv.org/html/2408.04587v2
- **Cross-threading corrected online** with force servoing (6-axis F/T) keeping nut and stud concentric; 97% over 100 trials. Wellington et al., *Robotics and Autonomous Systems* 203, 2026 (lab page read, not the article). https://web.uri.edu/icrl/1074-2/
- Jia et al., "A Survey of Automated Threaded Fastening", IEEE T-ASE 16(1), 2019: only the abstract page opened; content unverified. https://publications.ri.cmu.edu/a-survey-of-automated-threaded-fastening

## 2. Limited wrist range: turn, release, rewind, regrasp

- **~90 degree strokes are the norm.** FurnitureBench: 540 degrees "requires at least five 90-degree screwing and re-grasping motions" (Heo et al., RSS 2023). https://ar5iv.labs.arxiv.org/html/2305.12821
- Hu et al., arXiv 2607.13882 (2026): at ~90 degrees accumulated rotation, open, rotate back 90 degrees, regrasp. Screw starts pre-inserted and partially threaded. Failures come from axis/pitch misalignment accumulating over regrasps. https://arxiv.org/html/2607.13882
- Elly: regrasp is triggered near a joint limit; most task failures were dropping the cap during regrasp. https://arxiv.org/html/2208.11845
- FORGE avoids regrasping entirely by assuming a start orientation where one wrist revolution suffices; failures were rotating before alignment and nut slip (URL above).
- Sha et al., arXiv 2603.17016 (2026): teleoperated nut threading done as three 60-degree turns. https://arxiv.org/html/2603.17016v1
- **Keeping an un-engaged part upright: I found no paper that treats this directly.** What systems do instead:
  - Insert into the socket first, then screw (FurnitureBench one_leg phases: push tabletop to corner, pick leg, insert, screw).
  - A second robot places and holds the leg while the first applies an encircling elastic-cable tool, the Torq gripper, which gives continuous rotation and tolerates pose error. Knepper et al., IkeaBot, ICRA 2013. https://rpal.cs.cornell.edu/docs/KneEtal_ICRA_2013.pdf
  - A ratchet tool turns gripper open/close into continuous rotation, so no regrasp of the part. Hu et al., arXiv 2006.10366. https://arxiv.org/abs/2006.10366
- Side grasp vs top-down grasp for FurnitureBench legs: not stated in the text I read; unverified.

## 3. Socket search under a few mm of error

- **Touch, spiral, detect by force.** Move down to contact, slide at 15 N normal force on a spiral (pitch 1.5 mm, 5 mm/s), detect the hole when normal force vanishes, then push with lateral force regulated to zero. 28/28 insertions; vision had to give < 2 mm. Position-controlled arms with wrist F/T (admittance). Suarez-Ruiz, Zhou, Pham, *Science Robotics* 2018. https://personal.ntu.edu.sg/cuong/docs/IKEA-chair-paper.pdf
- **Spiral plus controller compliance:** 1 N touch-down, spiral within 5 mm radius, peg self-inserts once aligned; 55% first attempt, 88.3% with retries. Yajima et al., arXiv 2503.06026. https://arxiv.org/html/2503.06026
- **Learned force-limited search:** trained with 2.5 mm position noise, degrades beyond; real nut threading 0.69 vs 0.40 without force input (FORGE).
- **Elastic end-effector compliance** "permits considerable error in position and orientation" (IkeaBot).

## 4. Furniture assembly systems

- **FurnitureBench** (Heo et al., RSS 2023; URL above). 3D-printed parts, Franka with operational-space control, single arm; tabletop pushed into a corner. Screwing skill success (low/medium randomness): square_table IQL 90/30%, desk IQL 70/20%. Full real one_leg: IQL-R3M about 40% at low randomness (digits garbled in the HTML I read; the appendix says 15-30%), mostly failing at insertion. Reported failures: stuck at insertion, repeating screwing after tight, tilted stool leg.
- **ResiP** (Ankile et al., arXiv 2407.16677): one_leg 98% in simulation (SDF contact); real 50-60%. Common errors: pushing the leg down before alignment, imprecise alignment before release. https://arxiv.org/html/2407.16677v4
- **IKEA chair** (Suarez-Ruiz et al. 2018; URL above): dowel insertion only, no screwing; 20 min 19 s; sequence hard-coded.
- **IkeaBot** (URL above): Lack table inverted, screw-in 45 s per leg; 12 trials, 9 fully successful; "a screw missed the hole" in 3; 44/48 placements, 47/48 attaches.
- **IKEA Furniture Assembly Environment** (Lee et al., arXiv 1911.07246): no screws; parts welded when connectors align. https://ar5iv.labs.arxiv.org/html/1911.07246
- **FurnitureVLA** (Ma et al., arXiv 2607.01212, 2026): bimanual Kinova, LACK/KALLAX/IVAR; screwing replaced by magnets and stated to be excluded by prior benchmarks. https://arxiv.org/html/2607.01212
- **Manual2Skill** (RSS 2025, arXiv 2502.10090): fastening not automated; humans do insertion. https://arxiv.org/html/2502.10090v3

## 5. Assisted teleoperation: who decides the hand-over

- **SharedAssembly** (Wu et al., arXiv 2503.12287): orientation assist always on; follower wiggle switches on when lateral contact force exceeds a threshold. 97.0% vs 91.0% bilateral. https://arxiv.org/html/2503.12287v1
- **SUBTA** (Liu et al., arXiv 2603.10459): GNN intention estimate plus state machine; transitions by inferred intent, hand-object distance and feasibility. 75.0% vs 55.6%. https://arxiv.org/html/2603.10459v1
- **Residual copilot** (Sha et al., arXiv 2603.17016): no hand-over; learned residual always added to the operator command. Nut threading progress 0.16 to 0.81 in simulation.
- **Chen et al.** (arXiv 2611.14062): operator does pick, coarse approach, hole identification; robot does fine alignment and screw fastening. State machine on alignment-error threshold and stable contact, VR grip button overrides. Screw fastening 68% semi-auto vs 3% teleop vs 93% auto. https://arxiv.org/html/2611.14062
- **HITL-TAMP** (Mandlekar et al., CoRL 2023): planner hands over at actions tagged as human; takes back when action postconditions hold. https://arxiv.org/html/2310.16014
- **Genua et al.** (arXiv 2610.25436): autonomy level from entropy of a goal belief (gaze + arm motion). https://arxiv.org/abs/2610.25436
- **Elly:** autonomy raises "need help?" after 15 s without progress.

## What this suggests for the design

1. Find the thread start by back-spinning under light preload and triggering on the Fz spike / height drop, then go forward (Golani 2025; Nicolson & Fearing 1993). With a ~5 mm lead the drop should be large relative to noise (my inference).
2. Pre-wind the wrist to its limit before contact so back-spin plus the first engaging turn fit in one grasp (FORGE's single-revolution assumption).
3. Confirm engagement with a small upward pull before the first release (FORGE).
4. Keep tilt small and lateral axes compliant; lateral error self-corrects, tilt does not (Nicolson & Fearing).
5. Use ~90 degree strokes and re-estimate the screw axis at each regrasp, since misalignment accumulates (Hu 2026; FurnitureBench).
6. Never open the gripper before the leg is seated or engaged; otherwise hold it with a second effector or an encircling grasp (FurnitureBench phase order; IkeaBot).
7. Socket search: touch down, spiral at ~1.5 mm pitch within ~5 mm, detect by loss of normal force (Suarez-Ruiz 2018; Yajima 2025).
8. Hand-over by explicit state machine with contact/alignment triggers, an operator override button, hand-back on postconditions, and a stuck timer (Chen 2026; HITL-TAMP; Elly).
