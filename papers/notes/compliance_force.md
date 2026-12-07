# Contact-rich manipulation at the control and policy-interface level: compliance, force and precision on low-cost arms

Literature notes, compiled 2026-12-06. Scope: 2021 - Dec 2026 plus seven seminal older works.

- Entries: 64 (18 must read, 33 related, 13 background). The same list is in `compliance_force.json`, ordered by relevance.
- Every 2021 - 2026 entry was checked by opening its arXiv abstract page and, for the content fields, its arXiv HTML full text, project page or proceedings page (exceptions are listed at the end under 'Items that could not be fully verified'). The seminal works were read from their Crossref / OpenAlex records. Venues come from the arXiv Comments / Journal-ref field, the project page, the proceedings page, or the Crossref DOI record. `venue_verified = false` means no venue could be confirmed (the paper is then listed as an arXiv preprint).
- Numbers are quoted from the papers. Where a field says 'not stated' or 'not read', the page that was opened did not give it.
- No hardware specification of the AgileX PiPER is asserted here beyond what FACTR 2 itself states (a low-cost arm without force sensors, quoted price $2,500). None of the opened pages states whether PiPER accepts torque commands.

## Reading order (relevance 3)

1. **Mind the Gap: Rethinking I/O Design for Contact-Rich Visuomotor Policy Learning** - Cuijie Xu et al., CoRL 2026  arXiv:2602.08776
2. **FACTR 2: Learning External Force Sensing for Commodity Robot Arms Improves Policy Learning** - Steven Oh et al., arXiv preprint (venue not confirmed) arXiv:2606.12406
3. **Minimalist Compliance Control** - Haochen Shi et al., RSS 2026  arXiv:2603.00913
4. **Design and Experimental Validation of Sensorless 4-Channel Bilateral Teleoperation for Low-Cost Manipulators** - Koki Yamane et al., IEEE Access 2026 (not in the top-tier venue list)  arXiv:2507.06174
5. **Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (Residual Copilot)** - Shuo Sha et al., arXiv preprint (venue not confirmed) arXiv:2603.17016
6. **Force-Modulated Dexterity: Unified Compliance for Contact-Rich Manipulation (FOMO-Dex)** - Ying Yuan et al., arXiv preprint (venue not confirmed) arXiv:2610.17161
7. **SharedAssembly: A Data Collection Approach via Shared Tele-Assembly** - Yansong Wu et al., arXiv preprint (venue not confirmed) arXiv:2503.12287
8. **Stiffness Copilot: An Impedance Policy for Contact-Rich Teleoperation** - Yeping Wang et al., IROS 2026  arXiv:2603.14068
9. **UniReflex: Plug-and-Play Force Control for Pretrained Generative Policies via Fast-Slow Reflex** - Yan Huang et al., arXiv preprint (venue not confirmed) arXiv:2608.17432
10. **Adaptive Compliance Policy: Learning Approximate Compliance for Diffusion Guided Control** - Yifan Hou et al., ICRA 2025  arXiv:2410.09309
11. **Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections** - Xiaomeng Xu et al., NeurIPS 2025 (extended version: IJRR 2026)  arXiv:2506.16685
12. **TA-VLA: Elucidating the Design Space of Torque-aware Vision-Language-Action Models** - Zongzheng Zhang et al., CoRL 2025  arXiv:2509.07962
13. **FORGE: Force-Guided Exploration for Robust Contact-Rich Manipulation under Uncertainty** - Michael Noseworthy et al., RA-L 2025  arXiv:2408.04587
14. **From Imitation to Refinement -- Residual RL for Precise Assembly (ResiP)** - Lars Ankile et al., ICRA 2025  arXiv:2407.16677
15. **Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL)** - Jianlan Luo et al., Science Robotics 2025  arXiv:2410.21845
16. **VT-Refine: Learning Bimanual Assembly with Visuo-Tactile Feedback via Simulation Fine-Tuning** - Binghao Huang et al., CoRL 2025  arXiv:2510.14930
17. **Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware (ALOHA / ACT)** - Tony Z. Zhao et al., RSS 2023  arXiv:2304.13705
18. **ShapeForce: Low-Cost Soft Robotic Wrist for Contact-Rich Manipulation** - Jinxuan Zhu et al., ICRA 2026  arXiv:2511.19955

## A. Command-vs-execution gap and sensorless force on low-cost arms

### Mind the Gap: Rethinking I/O Design for Contact-Rich Visuomotor Policy Learning
- **Who / where**: Cuijie Xu et al., 2026. Venue: CoRL 2026 (venue_verified = true; source: https://arxiv.org/abs/2602.08776 (Comments: 'Accepted to CoRL 2026')). Relevance: 3.
- **Links**: https://arxiv.org/abs/2602.08776 | code: none found
- **Robot, sensors, control**: Bimanual low-cost leader-follower set: two ARX-R5 followers + ARX-X5 leaders (6-DoF). Three RGB cameras (2 wrist, 1 head). No force, tactile or motor-current input to the policy. Position control at 60 Hz; cameras 20 Hz; policy predicts 30-step chunks and executes 15 (0.75 s).
- **How contact behaviour is obtained**: Learned from leader-follower teleoperation demonstrations. Logs both follower execution state (E) and leader command state (C). Proposed EC2C ('Dual-State Conditioning') conditions on E and C and predicts future C, so the command-execution mismatch acts as an implicit contact / force cue. Compared with E2E (predict execution) and E2C. Works with Diffusion Policy and pi0; adds latency-adaptive inpainting for chunked policies.
- **Tasks, tolerances, numbers**: Real robot. Plug insertion (blind), pi0: E2E 0/20, E2C 8/20, EC2C 16/20. Wiping (strict), pi0: 1/20, 4/20, 18/20. Microwave open, DP: 0/20, 14/20, 20/20. Conveyor weight sorting (50 g vs 350 g), DP final sort: E2E 17/33, E2C 20/36, EC2C 41/46. Payload-shift test: E2C 0/10 vs EC2C 8/10 and 10/10. Clearances are not stated; the mismatch is not reported in mm (they report effective Cartesian stiffness 314-3501 N/m depending on axis and arm extension).
- **CAD / simulator needed**: No CAD and no simulator.
- **Limitations (authors)**: Authors: mismatch is a composite signal (contact, latency, friction, gravity, payload, gains, configuration); the force-like reading holds mainly for local quasi-static contact; best observation horizon is task dependent (long histories can cause causal confounding); learned mismatch semantics are tied to the teleoperation device, low-level controller and embodiment.
- **Summary**: Shows that on a position-controlled low-cost bimanual set, cloning the executed pose (E2E) throws away the command offsets that generate contact force and fails on contact tasks, while conditioning on both command and execution and predicting the command (EC2C) recovers them without any force sensing. It is the closest published treatment of the commanded-vs-actual pose gap as a policy I/O design question.

### FACTR 2: Learning External Force Sensing for Commodity Robot Arms Improves Policy Learning
- **Who / where**: Steven Oh et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2606.12406 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2606.12406 | project: https://jasonjzliu.com/factr2 | code: https://jasonjzliu.com/factr2
- **Robot, sensors, control**: AgileX Piper (paper: 'a low-cost arm without force sensors', quoted cost $2,500), YAM and Nero arms; Franka (built-in joint torque sensors, $30,000) as the sensorised reference. NEXT input: history (H = 50) of joint position, velocity and commanded-position error; target is motor torque tau_m = K * I_m from motor current; external torque = measured motor torque minus predicted free-space torque. 2-layer LSTM (128) + MLP head; runs at 100 Hz (1.76 ms per forward pass on CPU). Policies output absolute joint angles + gripper width (flow matching or ACT, horizon 30). The paper does not state Piper's torque-command interface.
- **How contact behaviour is obtained**: Learned from demonstrations: 250 per task on a bimanual Piper set-up with four RGB cameras (the teleoperation device used for these demonstrations is not stated). NEXT also gives force-feedback teleoperation on a GELLO-style leader-follower system (tau_feedback = K * tau_ext), evaluated in a 20-participant wiping study on a Franka. FIRST (Force-Informed Re-Sampling Training) segments demos into free / pre-contact (1 s before onset) / contact by hysteresis thresholding of the estimated torque norm and up-samples (typically 1:5:1; 1:3:3 for cap screwing).
- **Tasks, tolerances, numbers**: Real robot. NEXT trains in about 1 min from about 10 min of free-space motion. Franka, in contact, L1 error: NEXT 0.547 Nm vs disturbance observer 1.471 vs FILIC 4.395. Piper free-space error 0.018 Nm (DOB 0.248, FILIC 0.435). Tasks: LEGO assembly, NIST belt assembly, NIST insertion, tool clean-up, cap screwing. Abstract: FIRST beats prior force-aware policies by over 17% in task progress (Section 5 of the paper says 'task success'). ACT / ACT + raw current / ACT + NEXT torque (metric not named in the table, higher is better): NIST insertion 0.220 / 0.431 / 0.567; cap screwing 0.440 / 0.440 / 0.525. Clearances not stated.
- **CAD / simulator needed**: No CAD or simulator for NEXT (only free-space data of the target arm). Baselines need a URDF / MuJoCo inverse dynamics model.
- **Limitations (authors)**: Authors: absolute torque scale depends on the motor torque constant K (calibration with an external force sensor needed if K is inaccurate); the model is robot-specific and may need retraining per arm.
- **Summary**: Learns a free-space torque model from 10 minutes of data and treats the residual of current-derived motor torque as external joint torque, giving force-feedback teleoperation and force-aware policy training on arms such as the AgileX Piper with no added sensors. Force is used as policy input and for data re-weighting, not for closed-loop compliance control.

### Minimalist Compliance Control
- **Who / where**: Haochen Shi et al., 2026. Venue: RSS 2026 (venue_verified = true; source: https://www.roboticsproceedings.org/rss22/index.html (lists p123 'Minimalist Compliance Control'); Crossref DOI 10.15607/RSS.2026.XXII.123). Relevance: 3.
- **Links**: https://arxiv.org/abs/2603.00913 | project: https://minimalist-compliance-control.github.io | code: none found
- **Robot, sensors, control**: ARX X5 arm (quasi-direct-drive, gear ratio about 10:1), Unitree G1, ToddlerBot (Dynamixel, gear ratio > 200:1), LEAP Hand. No F/T sensor; some platforms have no current sensing (current is then reconstructed from PWM x bus voltage, back-EMF and winding resistance). External torque from torque constant, efficiency with direction-dependent (forward / back-drive) gains, gravity subtraction; mapped to a task-space wrench through the Jacobian (regularised least squares). Task-space admittance (spring-mass-damper), IK to joint position targets. About 12 ms per control step on a Jetson Orin NX.
- **How contact behaviour is obtained**: Hand-designed admittance controller, no learning. Used underneath three kinds of high-level planner: VLM waypoint pipeline, diffusion-policy imitation learning, and model-based hybrid force-velocity planning.
- **Tasks, tolerances, numbers**: Real robots. Force accuracy against ATI Mini45: ARX arm 1.05 +/- 1.60 N, ToddlerBot 0.69 +/- 0.73 N. Spatula egg placement (imitation): 16/20 with compliance vs 8/20 position control. Whiteboard drawing / wiping with a VLM; ball rotation 21 deg vs 2-3 deg baseline. Tracking comparison: position error 15.9 +/- 5.1 mm (theirs) vs 57.8 mm (UniFP) and 22.4 mm (FACET). No mm-clearance insertion task.
- **CAD / simulator needed**: No part CAD. MuJoCo robot model used for kinematics / IK; motor identification on an open-source motor test bed.
- **Limitations (authors)**: Authors: not for non-backdrivable or self-locking actuators; stiction and backlash not modelled; no acceleration, Coriolis or thermal terms (quasi-static assumption); friction not explicitly modelled; ill-conditioned Jacobians cause transient spikes.
- **Summary**: Estimates external wrench from motor current or PWM alone and closes a task-space admittance loop on position-controlled servos and QDD arms without F/T sensors, current control or learning. Demonstrated on wiping, drawing and non-prehensile tasks, not on tight-clearance assembly.

### Design and Experimental Validation of Sensorless 4-Channel Bilateral Teleoperation for Low-Cost Manipulators
- **Who / where**: Koki Yamane et al., 2026. Venue: IEEE Access 2026 (not in the top-tier venue list) (venue_verified = true; source: https://arxiv.org/abs/2507.06174 (Journal ref: IEEE Access, vol. 14, pp. 109407-109428, 2026)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2507.06174 | code: none found
- **Robot, sensors, control**: CRANE-X7 (7-DoF + gripper) with only 12-bit output-side encoders and no torque sensors; torque commands. Identified rigid-body dynamics with non-linear compensation; disturbance-observer-based minimal-order observer estimating velocity and external force; 4-channel bilateral control at 1 kHz (Kp = 800, Kd = 40, observer cut-off 50 rad/s). RealSense D435i camera.
- **How contact behaviour is obtained**: Learned from 4-channel bilateral teleoperation demonstrations (10 per task) with ACT; compares no force, estimated force as input, and force as input + output.
- **Tasks, tolerances, numbers**: Real robot. ACT success, no force / force input / force input+output: dual-arm place 0/25, 14/25, 25/25; nut turning 0/5, 5/5, 5/5; cucumber peeling 0/5, 3/5, 2/5. Teleoperation torque MAE in wiping 0.11 Nm; force estimate agrees with a force sensor except overshoot at large forces (no numeric error given).
- **CAD / simulator needed**: No part CAD; needs identified dynamic parameters of the arm.
- **Limitations (authors)**: Authors: encoder quantisation limits the observer cut-off; constant-disturbance assumption not strictly met in contact; force overshoot from model error; imitation results are an application demo, not a statistically exhaustive benchmark.
- **Summary**: Classical control route to sensorless force feedback on a low-cost arm: identified dynamics plus a disturbance observer for velocity and external force, used for 4-channel bilateral teleoperation at 1 kHz. Adding the estimated force to ACT inputs and outputs turns 0% into 100% on nut turning and placing.

### TA-VLA: Elucidating the Design Space of Torque-aware Vision-Language-Action Models
- **Who / where**: Zongzheng Zhang et al., 2025. Venue: CoRL 2025 (venue_verified = true; source: https://arxiv.org/abs/2509.07962 (Comments: 'Accepted to CoRL 2025'); https://proceedings.mlr.press/v305/zhang25k.html). Relevance: 3.
- **Links**: https://arxiv.org/abs/2509.07962 | project: https://zzongzheng0918.github.io/Torque-Aware-VLA.github.io/ | code: none found
- **Robot, sensors, control**: Cobot Magic ALOHA dual-arm platform (cross-embodiment test on a ROKAE SR arm); joint torque estimated from motor current (tau = k_t * i) without external force sensors; three D435 cameras. Torque history of 10 frames over 2 s.
- **How contact behaviour is obtained**: Learned from teleoperated demonstrations by fine-tuning pi0 / RDT. Torque enters the action decoder as a single history token and future torque is predicted as an auxiliary output.
- **Tasks, tolerances, numbers**: Real robot, 20 trials, pi0 -> pi0 + torque input and prediction: button pushing 5 -> 18, charger plugging 0 -> 17, USB plugging 0 -> 17, door handle 2 -> 15, socket unplugging 16 -> 19. Clearances not stated.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: current-based torque depends on motor calibration, sensor noise and thermal drift; robustness in more diverse scenes untested.
- **Summary**: On an ALOHA-class dual-arm platform (Cobot Magic), feeding current-derived joint torque to the action decoder and predicting future torque turns plugging tasks from 0/20 into 17/20. Evidence that motor-current torque is usable as a contact signal for policies on such arms.

### NeuralActuator: Neural Actuation Modeling for Robot Dynamics and External Force Perception
- **Who / where**: Zhiyang Dou et al., 2026. Venue: RSS 2026 (Outstanding Systems Paper Award per arXiv Comments) (venue_verified = true; source: https://arxiv.org/abs/2607.11734 (Comments: 'RSS 2026. Outstanding Systems Paper Award'); https://www.roboticsproceedings.org/rss22/index.html (lists p159)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2607.11734 | project: https://frank-zy-dou.github.io/projects/NeuralActuator/index.html | code: https://frank-zy-dou.github.io/projects/NeuralActuator/index.html
- **Robot, sensors, control**: OpenManipulator-X (Dynamixel XM430-W350), 6-DoF SO-101 (STS3215 servos, LeRobot stack), Franka Panda (offline benchmark). A fixture-mounted six-axis F/T sensor provides force labels for training only; no force sensor at inference. Inputs: nine-step history of commanded targets, joint position / velocity, tracking error and actuator telemetry (motor current on OpenManipulator-X, signed load register on SO-101, commanded torque on Franka, plus voltage and temperature). Outputs: torque surrogate, 3-D external force, contact-probability gate, motor-condition score. 60 Hz control; 0.25 ms inference on GPU.
- **How contact behaviour is obtained**: Learned actuator model (supervised with F/T labels and a differentiable MuJoCo MJX simulator). Predicted force is fed as an extra observation to behaviour-cloning policies; data from a leader-follower twin-arm rig. Admittance / impedance use is motivated but not demonstrated.
- **Tasks, tolerances, numbers**: Real robot. Force MAE 0.36-0.39 N (100-step contact trajectories), SO-101 0.47-0.73 N at 500 steps; payload benchmark 0.12 N vs 0.66 N for the best classical baseline (generalised momentum observer). Behaviour cloning, 40 trials each: pick-and-place 80% -> 92.5%, go-up-and-stay 85% -> 95% with predicted force. No insertion / assembly task.
- **CAD / simulator needed**: Needs a robot model in a differentiable simulator (MuJoCo MJX); no part CAD.
- **Limitations (authors)**: Authors: payloads <= about 50 g are near the noise floor of the low-cost platform; Franka benchmark is offline only; SO-101 errors larger than OpenManipulator-X; only two unseen objects tested.
- **Summary**: A neural actuator model for hobby-servo arms (SO-101, OpenManipulator-X) that predicts external force and contact probability from command history, tracking error and servo telemetry, replacing the linear current-to-torque model that breaks down on such servos. Dataset, code and hardware configuration are released; downstream use is force-as-observation for behaviour cloning on simple tasks.

### FILIC: Dual-Loop Force-Guided Imitation Learning with Impedance Torque Control for Contact-Rich Manipulation Tasks
- **Who / where**: Haizhou Ge et al., 2026. Venue: IROS 2026 (venue_verified = true; source: https://doi.org/10.1109/IROS61738.2026.11777365 (Crossref: 2026 IEEE/RSJ IROS, pp. 7119-7126)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2509.17053 | code: https://github.com/OpenGHz/mujoco-wrench-estimator
- **Robot, sensors, control**: 6-DoF AIRBOT Play named for the force test; joint torques from the actuators ('joint current-derived torques'), two external RGB cameras, no wrist F/T. Joint-space impedance law tau = B(v_d - v) + K(q_d - q) + tau_ff realised through the actuators' 'MIT control mode' at 2 kHz; feed-forward gravity / Coriolis at 250 Hz; policy 25 Hz. End-effector wrench = pseudo-inverse of J^T applied to (measured torque - torque predicted by a synchronised MuJoCo digital twin).
- **How contact behaviour is obtained**: Learned from demonstrations collected with a low-cost handheld teleoperation interface with vibrotactile feedback of the estimated force; transformer policy takes two RGB images, end-effector pose and the estimated 6-D wrench and outputs end-effector pose chunks.
- **Tasks, tolerances, numbers**: Simulation peg-in-hole (0.95 cm peg, 1 cm hole, 1 mm offset): position only 68%, + joint torque 80%, + estimated wrench 90%. Real robot (30 demos, 30 trials, about 2 cm initial lateral offset): plug 46.7 / 63.3 / 80.0%, e-stop 43.3 / 60.0 / 83.3%, C-clamp 30.0 / 63.3 / 76.6%, bottle cap 26.6 / 70.0 / 80.0%.
- **CAD / simulator needed**: Needs a MuJoCo model of the arm (digital twin); no part CAD.
- **Limitations (authors)**: Authors: sensorless reconstruction relies on modelled dynamics; fixed impedance parameters. (FACTR 2 reports FILIC's estimate as much less accurate than its learned model.)
- **Summary**: Estimates the end-effector wrench on a low-cost QDD arm from current-derived joint torques minus digital-twin inverse dynamics and feeds it to an imitation policy running over a joint impedance loop. Requires an actuator interface that accepts position, velocity and feed-forward torque.

### Fine Robotic Manipulation without Force/Torque Sensor
- **Who / where**: Shilin Shan et al., 2024. Venue: RA-L 2024 (venue_verified = true; source: https://doi.org/10.1109/LRA.2023.3341770 (Crossref: IEEE Robotics and Automation Letters, vol. 9, pp. 1206-1213); arXiv Comments also state RA-L). Relevance: 2.
- **Links**: https://arxiv.org/abs/2301.13413 | code: none found
- **Robot, sensors, control**: Denso VS060, a 6-axis position-controlled industrial robot. At run time no F/T sensor and no joint torque sensors: an MLP (2 x 1024) maps joint currents, positions, velocities and accelerations to the 6-D end-effector wrench (2.43 ms inference). An F/T sensor is needed once for training data. Admittance control on the estimated wrench; 100 Hz data.
- **How contact behaviour is obtained**: Hand-designed admittance / hybrid force control fed by a learned wrench estimator trained on contact-sliding, hand-guiding and free-space datasets.
- **Tasks, tolerances, numbers**: Real robot. Pin insertion with 100 micron (0.1 mm) clearance reaching full 18 mm depth after fine-tuning (no success rate reported); hand guiding. Force RMSE vs generalised momentum observer: free motion Fx 2.17 N vs 5.22 N; pin insertion Fx 1.07 N vs 5.53 N.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: data collected at low speed only; a changed end-effector needs recalibration; limited workspace coverage; multi-point contact still gives large errors; hysteresis at low speed.
- **Summary**: Shows that a learned current-to-wrench model on a geared, position-controlled industrial arm is accurate enough for admittance-controlled 0.1 mm pin insertion, where a momentum observer is not. Needs one-off F/T-labelled contact data.

### Input-gated Bilateral Teleoperation: An Easy-to-implement Force Feedback Teleoperation Method for Low-cost Hardware
- **Who / where**: Yoshiki Kanai et al., 2026. Venue: IEEE/ASME AIM 2026 (not in the top-tier venue list) (venue_verified = true; source: https://doi.org/10.1109/AIM65483.2026.11658259 (Crossref; published title: 'Input-gated Bilateral Teleoperation: A Force Feedback Method via Dynamic Control-Input limiting for Low-Cost Hardware')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2509.08226 | code: none found
- **Robot, sensors, control**: OpenMANIPULATOR-X and ALOHA (Dynamixel servos, bench test with XM430-W350-R). No force sensors and no force estimation; position control on leader and follower, with the leader's control input clipped (current limit) to the magnitude of the follower's scaled control input. High-level loop 100 Hz (1 kHz in bench tests).
- **How contact behaviour is obtained**: Hand-designed bilateral controller (input gating); intended for collecting demonstrations, no policy trained.
- **Tasks, tolerances, numbers**: Simulation and bench tests versus symmetric-position and force-reflecting bilateral control: comparable free-motion operability to force-reflecting control and more stable contact; works at 100 Hz. USB insertion demonstrated on OpenMANIPULATOR-X (success on third attempt) and ALOHA with default parameters.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: not verified on high-end robots or low-backdrivability industrial robots; unclear whether it beats acceleration-based bilateral control.
- **Summary**: A minimal force-feedback scheme for servo-based leader-follower sets that needs neither force sensors nor a dynamics model: the leader's effort is gated by the follower's. Evaluation is qualitative (Hitachi / Waseda).

### Zero Wrench Control via Wrench Disturbance Observer for Learning-free Peg-in-hole Assembly
- **Who / where**: Kiyoung Choi et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2601.04881 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2601.04881 | code: none found
- **Robot, sensors, control**: 7-DoF torque (current) controlled manipulator with an AIDIN AFT200 F/T sensor, 1 kHz on Xenomai. Dynamic wrench disturbance observer whose nominal model embeds the task-space inertia; PD regulation of the wrench to zero; Q-filter cut-off 15 Hz. (DGIST.)
- **How contact behaviour is obtained**: Hand-designed, learning-free: zero-wrench control plus a constant -20 N feed-forward along the insertion axis.
- **Tasks, tolerances, numbers**: Real robot. 20 mm H7/h6 peg-in-hole, maximum clearance 0.034 mm: 15/15 with the proposed observer from 15 initial angular misalignments (initial tilt 0.02 rad stated); PD baselines jam or trigger emergency stops.
- **CAD / simulator needed**: Robot CAD model for the task-space inertia; no part CAD.
- **Limitations (authors)**: Assumes the hole is already localised and only small orientation error remains; single task; uses an F/T sensor and current control.
- **Summary**: A disturbance-observer formulation of zero-wrench (compliant) control that separates the robot's own dynamic reaction from external wrench and inserts a 0.034 mm-clearance peg without learning. Relevant as the DOB route, but on a torque-controlled arm with an F/T sensor.

## E. Teleoperation: assistance, impedance and force feedback in the contact phase

### Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy (Residual Copilot)
- **Who / where**: Shuo Sha et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2603.17016 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2603.17016 | project: https://residual-copilot.github.io/ | code: none found
- **Robot, sensors, control**: UFactory xArm 7 with wrist F/T sensor, front RealSense D455 for object pose (15 Hz). GELLO leader arm streaming joint commands at 15 Hz. Task-space admittance using the xArm's built-in F/T admittance mode.
- **How contact behaviour is obtained**: RL in simulation (PPO, Isaac Lab Factory-style environments) against a kNN human surrogate fitted from under five minutes of real teleoperation. Copilot outputs a 7-D residual (fingertip position delta, rotation delta, gripper delta) added to the human action; observes fingertip pose and velocity, base action, previous residual and fingertip position relative to the fixed and held objects (so it needs object pose tracking).
- **Tasks, tolerances, numbers**: Gear meshing (NIST board, radial clearance < 1 mm), M32 nut threading, 8 mm peg insertion. Simulation task progression with the kNN pilot (1000 trials): no copilot 0.87 / 0.85 / 0.16, copilot 1.00 / 0.99 / 0.81 (gear / peg / nut). Real user study, 16 participants; text states up to 30% success gain on nut threading. Imitation learning from the data (gear, matched attempts): insert 1/20 (plain teleop data) vs 11/20 (copilot data).
- **CAD / simulator needed**: Yes: simulation assets of the parts with SDF collision, real-to-sim tuning of controller gains, friction and centre of mass, and object pose estimation at run time.
- **Limitations (authors)**: Authors: assumes the operator behaves the same with and without assistance (no co-adaptation model); surrogate is fitted offline.
- **Summary**: Trains a residual assistance policy by RL in simulation against a nearest-neighbour model of the operator and deploys it on an F/T-equipped xArm 7 under admittance control. The benefit comes from learned contact behaviour, and it requires simulated part models and an F/T sensor.

### Force-Modulated Dexterity: Unified Compliance for Contact-Rich Manipulation (FOMO-Dex)
- **Who / where**: Ying Yuan et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2610.17161 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2610.17161 | code: none found
- **Robot, sensors, control**: 7-DoF Tianji Marvin arm with 22-DoF Sharpa Wave hand; wrist six-axis F/T sensor plus fingertip tactile and joint-torque measurements. Glove + Vive tracker teleoperation. Direction-wise admittance law shifts the equilibrium of the arm impedance controller and the finger commands; 90 Hz.
- **How contact behaviour is obtained**: Hand-specified compliance during teleoperation: per task, a subset of directions defined by task geometry and contact normals is force-modulated (with force targets or limits) while the other directions pass the operator command unchanged. Policies are trained on the corrected (force-modulated) commands, not the raw operator commands.
- **Tasks, tolerances, numbers**: Real robot. Card picking success 90.9% (stiff), 37.5% (naive uniform compliance), 93.8% (FOMO-Dex). Screwdriving: 4.2 -> 34.7 turns per episode, slips 1.00 -> 0.28. Successful data per hour after practice: bolt-nut 30.3 -> 50.2 min/h, screwdriving 12.4 -> 30.7 min/h. Policies: card lift 56% (stiff demos), 0% (raw commands), 67% (corrected actions); bolt-nut turns 24.5 vs 60.8; screwdriving 0.6 vs 6.3.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Directions and force targets are configured by hand per task; four-participant study; authors list online inference of directions and uncertainty-aware contact estimation as future work.
- **Summary**: Assistance in the contact phase of teleoperation by selective, direction-wise admittance: the operator keeps the motion directions and force feedback corrects the contact directions. Shows that imitating raw commands recorded under compliance gives 0% while imitating the corrected commands works, and that uniform compliance hurts.

### SharedAssembly: A Data Collection Approach via Shared Tele-Assembly
- **Who / where**: Yansong Wu et al., 2025. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2503.12287 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2503.12287 | code: none found
- **Robot, sensors, control**: Two torque-controlled Franka Panda arms (leader and follower) using external-torque estimates; follower joint impedance control with time-domain passivity; leader Cartesian law with force feedback; two RealSense D435i.
- **How contact behaviour is obtained**: Hand-designed. Leader side (shared control): operator keeps translation along and rotation about the assembly axis, the other orientation DoFs are constrained to the known axis. Follower side (shared autonomy): a sinusoidal feed-forward 'wiggle' wrench on rx, ry is switched on when the lateral contact force exceeds a threshold; that component is removed from the operator's force feedback.
- **Tasks, tolerances, numbers**: Real robot, 29 operators. Peg-in-hole with clearances 0.25, 0.13, 0.07, 0.10, 0.10 and 0.02 mm. Mean success: unilateral 67.4%, bilateral 91.0%, SharedAssembly 97.0% (0.07 mm task: 48.2 / 66.7 / 94.1%). No policy trained from the data.
- **CAD / simulator needed**: No CAD or simulator; assembly axis assumed known (vertical).
- **Limitations (authors)**: Authors: time delay not considered; fixed autonomy allocation; peg-in-hole only.
- **Summary**: Splits teleoperated tight-clearance insertion into operator-controlled motion along the assembly axis and an automatic force-domain wiggle on the follower triggered by contact force. A hand-designed example of assistance in the contact phase that works down to 0.02 mm clearance on torque-controlled arms.

### Stiffness Copilot: An Impedance Policy for Contact-Rich Teleoperation
- **Who / where**: Yeping Wang et al., 2026. Venue: IROS 2026 (venue_verified = true; source: https://arxiv.org/abs/2603.14068 (Comments: 'Accepted to IROS 2026'); Crossref DOI 10.1109/IROS61738.2026.11777180). Relevance: 3.
- **Links**: https://arxiv.org/abs/2603.14068 | project: https://stiffness-copilot.github.io | code: none found
- **Robot, sensors, control**: Franka Research 3 with Cartesian impedance control (Deoxys); wrist RealSense D405; Bota SensONE F/T sensor at 1 kHz used for measurement. Operator hand pose from OptiTrack at 120 Hz with a foot-pedal clutch. Stiffness policy inference at 90 Hz.
- **How contact behaviour is obtained**: Operator commands the pose; a vision policy sets the translational stiffness. Labels: direction-dependent environment stiffness computed in simulation from privileged contact forces, robot stiffness set complementary to it. Policy: frozen DINOv3-small + MLP regressing a normalised 3x3 SPD stiffness matrix from wrist images (eigenvalues scaled to 300-3000 N/m); zero-shot sim-to-real. 16 simulated demonstrations per task.
- **Tasks, tolerances, numbers**: Real user study, 18 participants. Peg-in-hole (gear-shaped pin, 0.3 mm clearance): max force 49.0 / 33.4 / 80.6 N, success 0.67 / 0.81 / 0.70, time 35.4 / 24.2 / 22.0 s (low / copilot / high stiffness). Vase wiping success 0.76 / 0.87 / 0.24. Door opening success 0.83 / 0.70 / 0.31.
- **CAD / simulator needed**: Needs a simulator of the task scene with contact forces (custom Unreal-based simulator); no CAD stated.
- **Limitations (authors)**: Authors: only translational stiffness is modulated; wrist images can miss occluded constraints; quasi-static contact only; generalisation to unseen objects or tasks not evaluated.
- **Summary**: Shared control in which the human keeps full control of the pose and a vision policy chooses a direction-dependent Cartesian stiffness, addressing the compliant-vs-stiff trade-off of impedance-controlled teleoperation. It needs a torque-controlled arm with Cartesian impedance and scene simulation for labels.

### UniReflex: Plug-and-Play Force Control for Pretrained Generative Policies via Fast-Slow Reflex
- **Who / where**: Yan Huang et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2608.17432 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2608.17432 | project: https://unireflex.github.io/ | code: none found
- **Robot, sensors, control**: Bimanual platform (not named) with wrist F/T sensing only; variable impedance control (virtual mass-spring-damper with scheduled stiffness and damping). Fast reflex network runs each control cycle on latents of a frozen policy (DP, pi0, DreamZero).
- **How contact behaviour is obtained**: Learned from bilateral teleoperation logs: the master-minus-slave Cartesian offset dx = x_m - x_s is taken as force-direction intent (F ~ K_virtual * dx); its normalised direction gives a diagonal anisotropic stiffness label. A small reflex head predicts stiffness directions and a gate between position-dominant and force-dominant execution, without fine-tuning the backbone.
- **Tasks, tolerances, numbers**: Real robot (10-trial percentages). With DP: wipe curve 30 -> 70%, peel note 30 -> 90%, flip box 30 -> 70%; plug charger 50 -> 50% (no gain). Recovery under disturbance 80-100% vs 10-20%. Baselines RDP 50-70%, TA-VLA 30-50%, ForceVLA 0-30%.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: smaller gains with slowly refreshed long-horizon backbones; suited to sustained contact rather than brief rigid insertion (no gain on plugging); bounded by force-sensing and controller bandwidth.
- **Summary**: Uses the leader-minus-follower offset recorded during bilateral teleoperation as a label for the direction in which the operator intended to push, and trains a fast head that sets anisotropic stiffness for a frozen policy. Directly exploits the command-vs-actual gap as supervision, but reports no benefit on rigid plugging.

### A Unified Framework for Probabilistic Dynamic-, Trajectory- and Vision-based Virtual Fixtures
- **Who / where**: Maximilian Muehlbauer et al., 2026. Venue: T-RO 2026 (venue_verified = true; source: https://doi.org/10.1109/TRO.2026.3751889 (Crossref: IEEE Transactions on Robotics, 2026)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2506.10239 | code: none found
- **Robot, sensors, control**: DLR SARA (hand-guided), HUG bimanual haptic device with two torque-controlled 7-DoF arms (teleoperation), RoboGrav arm. Variable impedance: each fixture outputs a Gaussian wrench; joint torques tau = J^T w.
- **How contact behaviour is obtained**: Hand-designed probabilistic arbitration with learned components: dynamical-system fixture (kernelised movement primitives), trajectory fixture (GMM / GMR) and visual-servoing fixture (mixture of experts over detections) are fused as a product of Gaussians, so stiffness follows each fixture's precision; includes a zero-force-along-insertion-axis mode.
- **Tasks, tolerances, numbers**: Hand-guiding and teleoperation experiments; the abstract reports lower interaction forces and favourable usability against a baseline. User-study numbers and insertion tolerances were not read (page truncated).
- **CAD / simulator needed**: Known object / task geometry assumed for the vision-based fixture.
- **Limitations (authors)**: Assumes independent, calibrated uncertainties; stabilising policy gives soft stability only; several empirically set thresholds.
- **Summary**: Extends the uncertainty-weighted virtual-fixture line (precision-weighted fusion of guidance wrenches) to dynamic, trajectory and vision-based fixtures on torque-controlled arms. It is geometric guidance with variable stiffness and does not learn contact search behaviour.

## B. Learning compliance / force behaviour from demonstrations

### Adaptive Compliance Policy: Learning Approximate Compliance for Diffusion Guided Control
- **Who / where**: Yifan Hou et al., 2025. Venue: ICRA 2025 (venue_verified = true; source: https://doi.org/10.1109/ICRA55743.2025.11128452 (Crossref: 2025 IEEE ICRA, pp. 4829-4836); project page BibTeX states the same). Relevance: 3.
- **Links**: https://arxiv.org/abs/2410.09309 | project: https://adaptive-compliance.github.io/ | code: https://github.com/yifan-hou/adaptive_compliance_policy
- **Robot, sensors, control**: UR5e ('high accuracy position-controlled robot'), single and bimanual; ATI Mini45 wrist F/T sensor (up to 7 kHz); one GoPro fisheye camera per arm (60 Hz). Admittance control producing Cartesian position targets at 500 Hz.
- **How contact behaviour is obtained**: Learned from kinesthetic demonstrations (robot in low-stiffness admittance mode, operator moves the arm). Labels computed from demos: low stiffness along the measured force direction (value decreasing with force magnitude), high stiffness elsewhere; a 'virtual target' pose from a spring model so that tracking it produces the demonstrated force. Diffusion policy outputs reference pose, virtual target pose and a scalar stiffness (19-D per arm).
- **Tasks, tolerances, numbers**: Real robot. Item flipping (230 demos): ACP 96% vs compliant policy 23% vs stiff policy 14% (100 trials each). Bimanual vase wiping (200 demos): ACP 93.75% vs compliant policy 43.75% (stiff policy broke the tool). No mm-clearance insertion.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: assumes contact force dominates other forces, all contacts carry non-zero force, no pinching contacts; lightweight objects and slow motion; does not recover the true human stiffness (mass and damping preselected); 6-D extension not evaluated.
- **Summary**: A diffusion policy that outputs a reference pose, a virtual target pose and a direction-dependent stiffness, executed by an admittance controller on a position-controlled UR5e. The explicit separation of 'where the tool is' from 'where it is commanded' is the same quantity that appears as the command-vs-actual gap in compliant teleoperation.

### Compliant Residual DAgger: Improving Real-World Contact-Rich Manipulation with Human Corrections
- **Who / where**: Xiaomeng Xu et al., 2025. Venue: NeurIPS 2025 (extended version: IJRR 2026) (venue_verified = true; source: https://doi.org/10.52202/085713-4660 (Crossref: Advances in Neural Information Processing Systems 38); extended version https://doi.org/10.1177/02783649261498061 (IJRR)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2506.16685 | project: https://compliant-residual-dagger.github.io/ | code: https://github.com/yifan-hou/force_control
- **Robot, sensors, control**: UR5 (not back-drivable) with ATI 6-D F/T sensor, wrist camera, WSG-50 gripper. Admittance loop at 500 Hz (stiffness about 1000 N/m). Base diffusion policy about 1 Hz (32-frame chunks); residual policy about 50 Hz (5-frame chunks).
- **How contact behaviour is obtained**: Learned from on-policy human corrections: a handle with F/T sensor on the end-effector lets a person push the compliant robot while the base policy keeps running (delta corrections, no take-over). Residual policy takes vision, proprioception and force and outputs a 9-D delta pose plus a 6-D target wrench; trained on 50-100 correction episodes.
- **Tasks, tolerances, numbers**: Real robot. Base success raised by 64% on four tasks (book flipping, belt assembly, cable routing, gear insertion); e.g. book flipping base 40%, belt assembly base 15.6%. Gear insertion is described as sub-millimetre; exact clearance not given. Tracking error during fastest motion reduced from 30 mm to under 5 mm.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: base policy must already reach roughly 10-20% success; limited robustness to large variations; MLP head may struggle with multimodal tasks; kinesthetic correction is labour-intensive.
- **Summary**: Adds a small force-aware residual policy (delta pose + target wrench) on top of a position-only diffusion policy, trained from compliant in-the-loop human corrections. Shows that a fast residual with force input and force output fixes contact-phase failures with tens of correction episodes.

### CompVLA: A Variable Compliance Vision-Language-Action Model for Contact-rich Manipulation
- **Who / where**: Jongmin Kim et al., 2026. Venue: CoRL 2026 (venue_verified = true; source: https://arxiv.org/abs/2609.23614 (Comments: 'Conference on Robot Learning (CoRL) 2026')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2609.23614 | project: https://compvla.github.io | code: none found
- **Robot, sensors, control**: Two Franka Research 3 arms (leader-follower with haptic feedback); follower under task-space geometric impedance control; three RealSense D435i. A wrist ATI Axia F/T sensor is recorded only to build labels and is not used by the policy or controller at inference.
- **How contact behaviour is obtained**: Learned from 100 force-feedback leader-follower demonstrations per task. Labels from measured force: stiffness by a piecewise-linear rule on force magnitude (500 -> 200 N/m between 1 and 15 N), virtual displacement = force / low stiffness along the measured force direction. A 'Compliance Expert' head on a VLA predicts time-varying stiffness and virtual displacement from RGB + language + robot state.
- **Tasks, tolerances, numbers**: Real robot, 3 x 20 episodes. Erase whiteboard 92.9% (pi0 17.8, ForceVLA 68.1, TA-VLA 52.8); pivot 73.3% (31.7, 45.0, 26.7); cup dispense 35.0% (45.0, 50.0, 0.0); contact-task average 67.1% vs 54.4% best baseline. Ablation on erase: without virtual displacement 7.0%, full 96.0%. No tight-clearance task.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: compliance cannot compensate large reference-trajectory errors (small targets); labels need F/T measurements and give little guidance before contact; one dominant compliance direction.
- **Summary**: A VLA that outputs stiffness and a virtual displacement (the commanded-beyond-actual offset) in addition to motion, trained from F/T-labelled demonstrations and run without force sensing at inference. Shows the virtual-displacement output is what makes force-requiring tasks work (7% -> 96% on erasing).

### Wrench-ACT: Enhancing Robot Policies for Contact Rich Behavior Using Direct Wrench Control
- **Who / where**: Johannes Hechtl et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2609.37552 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2609.37552 | code: none found
- **Robot, sensors, control**: Two UR5e arms (leader and follower), each with a Schunk FTN-AXIA 80 six-axis F/T sensor; UR Force Mode (admittance on the external F/T sensor) at 500 Hz; three RealSense D405. Policy outputs a 6-D target wrench + gripper at about 50 Hz.
- **How contact behaviour is obtained**: Learned from bilateral teleoperation in which the operator pushes the leader arm and the leader's measured wrench is recorded as the action (follower position is mirrored back as haptic feedback). ACT policies predict wrench only, executed by a pure force controller. Compared with VR teleoperation + impedance control with pose actions.
- **Tasks, tolerances, numbers**: Real robot. Peg insertion at 0.02 mm clearance (ManipulationNet): wrench policy 74% vs position policy 6%; fan insertion 58% vs 8%; industrial connector 80% vs 12%; fuse clipping 88% vs 96%; pen writing 84% vs 78%; average 76.8% vs 40%. Wrench policy trained on VR data only 28.8%. Connector success falls from 80% at 50 Hz inference to 20% at 15 Hz.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: From the text: viability study with single-task models; needs F/T sensors on both arms; wrenches reconstructed after the fact differ systematically from deliberately commanded ones, so existing force datasets may not transfer; sensitive to inference rate.
- **Summary**: Makes the wrench the only action: demonstrations are recorded as the wrench the operator applies on a force-feedback leader, and the policy drives a pure force controller. On 0.02 mm peg insertion it reaches 74% against 6% for a pose-action policy, and shows that the data-collection interface matters as much as the action space.

### DexForce: Extracting Force-informed Actions from Kinesthetic Demonstrations for Dexterous Manipulation
- **Who / where**: Claire Chen et al., 2025. Venue: RA-L 2025 (venue_verified = true; source: https://clairelc.github.io/dexforce.github.io/ (states 'RA-L June 2025')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2501.10356 | project: https://clairelc.github.io/dexforce.github.io/ | code: none found
- **Robot, sensors, control**: Allegro hand with two CoinFT six-axis F/T sensors at thumb and index bases, wrist RealSense. Cartesian fingertip impedance control F = kp (x_d - x) - kv x_dot with kp = 310.
- **How contact behaviour is obtained**: Learned from kinesthetic demonstrations. Because the observed fingertip position during kinesthetic teaching produces no force when replayed, the action is recomputed as a force-informed position target x_f = x_o + k_f * f (k_f = 0.0045, hand-tuned), replayed through the impedance controller, and the replay is used for training.
- **Tasks, tolerances, numbers**: Real robot, six tasks (slide cube, reorient, open AirPods, grasp battery, unscrew nut, flip box): 76% average with force-informed actions vs near-zero when trained on observed positions. Adding F/T to observations improved unscrew-nut by 136% over RGB only.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: one- and two-finger tasks only; k_f hand-tuned and task dependent; contact model ignores soft contact and friction; not suited to large-scale collection.
- **Summary**: Makes the commanded-vs-actual distinction explicit for impedance-controlled fingers: actions must be position targets displaced beyond the observed pose by measured force divided by stiffness. Policies trained on observed poses fail almost completely; force-informed targets reach 76%.

### Force Policy: Learning Hybrid Force-Position Control Policy under Interaction Frame for Contact-Rich Manipulation
- **Who / where**: Hongjie Fang et al., 2026. Venue: RSS 2026 (venue_verified = true; source: https://arxiv.org/abs/2602.22088 (Comments: 'accepted by RSS 2026'); https://www.roboticsproceedings.org/rss22/index.html (lists p128)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2602.22088 | project: https://force-policy.github.io | code: none found
- **Robot, sensors, control**: Flexiv Rizon 4 with flange 6-DoF F/T sensor and GN-02 gripper; global + wrist RealSense D415. Non-real-time hybrid force-position controller; global (vision) and local (force) policy outputs resampled to 50 Hz.
- **How contact behaviour is obtained**: Learned from 50 demonstrations per task collected by arm-to-arm teleoperation with force feedback. An 'interaction frame' is recovered from each demonstration (z-axis along the dominant wrench, x-axis from the twist; a VLM classifies the contact type); a global vision policy handles free space, a high-rate local force policy estimates the frame and runs hybrid force-position control after contact.
- **Tasks, tolerances, numbers**: Real robot. Push-and-flip: flip 95% (best baseline 60%); EV-charger plug-in: contact 100%, match 90%, plug-in 65% (best baseline 10%); sticker scraping 100% / 90%. Clearances not stated.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: theory covers stable, locally conservative contact; contact point not estimated so torque control is not supported; evaluation limited to peg-in-hole-like and surface interaction.
- **Summary**: Recovers a per-instant hybrid force / position frame from teleoperated demonstrations and learns a two-level policy that switches to hybrid force-position control on contact. Needs an F/T sensor and a force-controllable arm.

### FACTR: Force-Attending Curriculum Training for Contact-Rich Policy Learning
- **Who / where**: Jason Jingzhou Liu et al., 2025. Venue: RSS 2025 (venue_verified = true; source: https://jasonjzliu.com/factr/ (states 'RSS 2025'); Crossref DOI 10.15607/RSS.2025.XXI.079). Relevance: 2.
- **Links**: https://arxiv.org/abs/2502.17432 | project: https://jasonjzliu.com/factr/ | code: https://github.com/RaindragonD/factr/ (training), https://github.com/RaindragonD/factr_teleop/ (teleoperation), https://github.com/JasonJZLiu/FACTR_Hardware (hardware)
- **Robot, sensors, control**: Franka Panda followers (external joint torque from built-in joint torque sensors) with OpenManipulator-X grippers (gripper force from servo current). Leader: 3D-printed, kinematically equivalent arm with Dynamixel servos, $1229.95 per arm. Leader torque = force feedback + null-space + gravity + friction compensation + joint-limit avoidance; 500 Hz loop. Policy outputs joint position targets (chunk 100).
- **How contact behaviour is obtained**: Learned from bilateral leader-follower teleoperation with force feedback (tau_feedback proportional to follower external joint torque). Policy input: RGB + external joint torque; curriculum blurs the visual input with decreasing strength so the transformer attends to force. 50 demonstrations per task.
- **Tasks, tolerances, numbers**: Real robot. Box lift, non-prehensile pivot, fruit pick-and-place, dough rolling. Test objects: vision-only 21.3%, vision + force without curriculum 61.2%, FACTR 87.5%. Teleoperation study: 64.7% higher completion rate and 37.4% shorter time with force feedback. No mm-level task.
- **CAD / simulator needed**: No part CAD; Isaac Lab used only for follower collision avoidance.
- **Limitations (authors)**: Authors: joint-torque sensing too noisy for subtle fine force adjustment; assumes follower arms with external joint torque sensing; curriculum hyper-parameters may need per-task tuning.
- **Summary**: Low-cost leader arm that renders the follower's external joint torques as force feedback, plus a visual-corruption curriculum that makes a transformer policy actually use the torque input. Requires a torque-sensing follower, which FACTR 2 later removes.

### Demystifying When and Why VLAs Fail in Contact-Rich Tasks and How to Fix Them (FACT)
- **Who / where**: Carlota Pares-Morlans et al., 2026. Venue: CoRL 2026 (spotlight) (venue_verified = true; source: https://arxiv.org/abs/2608.01402 (Comments: '17 pages, Spotlight at CoRL 2026')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2608.01402 | project: https://stanford-iprl-lab.github.io/fact/ | code: none found
- **Robot, sensors, control**: Franka Research 3 with wrist Bota SensONE F/T sensor (400 Hz), external RealSense D435 and wrist ZED Mini (15 Hz). Policy outputs Cartesian displacements at 15 Hz; Cartesian impedance controller at 1 kHz with hand-tuned gains.
- **How contact behaviour is obtained**: Learned from demonstrations by fine-tuning pi0 / pi0.5. Two diagnosed failure causes and fixes: (i) precision - action deltas shrink to near zero at contact and the Beta flow-matching noise schedule under-samples low noise, fixed with a logit-normal schedule; (ii) force under-use - fixed by modulating every action-expert layer with the current force, adding a 30-step force history, and gating force-encoder gradients when there is no contact.
- **Tasks, tolerances, numbers**: Real robot, 40 rollouts per task; pi0.5 -> + logit-normal -> full method: plug 30.0 -> 50.0 -> 57.5%, USB 37.5 -> 47.5 -> 47.5%, button 12.5 -> 57.5 -> 75.0%, key insertion 15.0 -> 37.5 -> 60.0%, erasing 100 -> 87.5 -> 90.0%; all tasks 39.0 -> 56.0 -> 66.0% (ForceVLA 40.5%, TA-VLA 37.5%). Insertions described as needing sub-millimetre corrections; no numeric clearances.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: one platform with a wrist F/T sensor; noise-schedule fix applies only to flow-matching heads; needs broader evaluation.
- **Summary**: A diagnosis paper: VLAs fail in contact because the small corrective actions needed at contact are poorly learned and because the force input is ignored. Half of the gain comes from a training-schedule change alone, without any force sensing.

### In-the-Wild Compliant Manipulation with UMI-FT
- **Who / where**: Hojung Choi et al., 2026. Venue: ICRA 2026 (venue_verified = true; source: https://doi.org/10.1109/ICRA57385.2026.11697261 (Crossref: 2026 IEEE ICRA, pp. 18039-18046)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2601.09988 | project: https://umi-ft.github.io/ | code: https://umi-ft.github.io/
- **Robot, sensors, control**: Handheld UMI gripper with a six-axis CoinFT F/T sensor on each finger (360 Hz, 2 g) and an iPhone 15 Pro (RGB 60 Hz, depth 30 Hz, ARKit pose). Deployment on UR5e + WSG50 with the same fingers: 6-D task-space admittance at 500 Hz plus a grasp-force admittance loop at 30 Hz.
- **How contact behaviour is obtained**: Learned from robot-free handheld demonstrations with finger-level force. Policy (ACP formulation) outputs reference pose, virtual target pose, scalar stiffness, gripper width and grasp force; stiffness / virtual target labels from a spring model of the recorded force-motion data.
- **Tasks, tolerances, numbers**: Real robot. Whiteboard wiping 92% (DP with force input 28%, DP 16%); zucchini skewering 80% (70%, 30%); lightbulb insertion (needs >= 15 N) 95% (60%, 0%). In-the-wild data 20/20 vs in-lab data 4/20 on new scenes.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: tethered sensors; CoinFT can delaminate under large tensile force; sensitivity traded for range.
- **Summary**: A handheld demonstration device with fingertip F/T sensors that yields compliance-labelled data without a robot, executed through admittance control on a position-controlled UR5e. Hardware and software are open-sourced.

### TDC: Sim-to-Real Transferable Directional Compliance for Contact-Rich Manipulation (v1 title: Direction Matters: Learning Force Direction Enables Sim-to-Real Contact-Rich Manipulation)
- **Who / where**: Yifei Yang et al., 2026. Venue: CoRL 2026 (venue_verified = true; source: https://arxiv.org/abs/2602.14174 (Comments: 'Accepted by CoRL 2026')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2602.14174 | project: https://yifei-y.github.io/project-pages/TDC/ | code: none found
- **Robot, sensors, control**: Franka arm + Franka Hand, two RealSense D435 (global + wrist). External wrench estimated from joint torque measurements and the dynamics model (no wrist F/T sensor mentioned). Cartesian admittance controller with per-axis stiffness / damping in a predicted task frame.
- **How contact behaviour is obtained**: Imitation of 2,000 simulation demonstrations per task from a privileged scripted expert; a VLA-derived policy predicts end-effector pose, task-frame orientation and a 6-D control-mode vector (which axes are force-controlled). Stiffness and target force magnitude are set by hand at deployment (e.g. 2 N for peg-in-hole).
- **Tasks, tolerances, numbers**: Real robot, zero real data. Peg-in-hole with 1 mm clearance: 90% (100% under disturbance); microwave 95 / 80, wiping 100 / 100, door 95 / 80; overall 95 / 90 vs best baseline 71 / 50 (ACP trained on real data 53 / 10).
- **CAD / simulator needed**: Yes: 3D-scanned textured meshes of the objects in a simulator.
- **Limitations (authors)**: Authors: task-frame origin fixed at the end-effector; hand-authored expert planners scale poorly; constant stiffness / target force must suit all stages; multi-contact not evaluated.
- **Summary**: Decomposes force regulation into a direction (task frame + control-mode vector), which transfers from simulation, and a magnitude, which is hand-tuned on the real robot. A hybrid force / motion structure learned from simulated demonstrations only.

### Learning Variable Compliance Control From a Few Demonstrations for Bimanual Robot with Haptic Feedback Teleoperation System (Comp-ACT)
- **Who / where**: Tatsuya Kamijo et al., 2024. Venue: IROS 2024 (venue_verified = true; source: https://arxiv.org/abs/2406.14990 (Comments: 'Accepted to IROS 2024')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2406.14990 | code: https://github.com/omron-sinicx/CompACT
- **Robot, sensors, control**: Two UR5e ('rigid' position / velocity-commanded robots) with built-in wrist F/T sensing; Cartesian compliance control (FZI forward-dynamics compliance controller); wrist + static cameras. Teleoperation with HTC Vive controllers, contact force rendered as vibration.
- **How contact behaviour is obtained**: Learned from VR teleoperation. The operator switches between predefined stiffness modes (250 / 500 / 750) with a button; ACT predicts pose, gripper and a stiffness matrix (Cholesky form) per arm.
- **Tasks, tolerances, numbers**: Real robot, with vs without F/T input: picking + insertion 70% vs 35%; peg-in-hole cylinder 100% vs 40%, cuboid 70% vs 50%; wiping 70% vs 100%. In simulation plain ACT applied over 5x higher table force. (Peg-hole tolerance value could not be read reliably from the HTML.)
- **CAD / simulator needed**: No (MuJoCo twin used only for simulated experiments).
- **Limitations (authors)**: Authors: stiffness modes are predefined per task and chosen by the operator; only stiffness is learned; one policy per task.
- **Summary**: Operator-selected stiffness levels during teleoperation are recorded and predicted together with the pose by an ACT policy on position-controlled UR5e arms with F/T-based compliance control. Simple example of a policy that outputs stiffness.

### Reactive Diffusion Policy: Slow-Fast Visual-Tactile Policy Learning for Contact-Rich Manipulation
- **Who / where**: Han Xue et al., 2025. Venue: RSS 2025 (venue_verified = true; source: https://arxiv.org/abs/2503.02881 (Comments: 'Accepted to RSS 2025')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2503.02881 | project: https://reactive-diffusion-policy.github.io | code: https://github.com/xiaoxiaoxh/reactive_diffusion_policy
- **Robot, sensors, control**: Flexiv Rizon 4 arms with joint torque sensors (estimated TCP wrench from the Flexiv RDK, 120 Hz), GelSight Mini / MCTac tactile sensors, wrist and external cameras. Slow latent diffusion policy re-planned at 1-2 Hz, fast tokenizer decoder at 24 Hz, robot commands above 500 Hz.
- **How contact behaviour is obtained**: Learned from teleoperation with TactAR (Meta Quest 3, about $500, AR rendering of tactile / force feedback); 50-80 demonstrations per task. The fast network closes the loop on tactile / force within an action chunk.
- **Tasks, tolerances, numbers**: Real robot. Peeling 0.90-0.95 vs diffusion policy 0.44; wiping 0.77-0.87 vs 0.57; bimanual lifting 0.48-0.70 vs 0.00. No insertion task.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: AR teleoperation less intuitive than direct hand operation; parallel grippers only; single-task policies.
- **Summary**: A slow-fast architecture in which a chunked diffusion policy plans in latent space and a small fast decoder reacts to force or tactile signals at control rate. The standard reference for closing the force loop inside an action chunk.

### ForceMimic: Force-Centric Imitation Learning with Force-Motion Capture System for Contact-Rich Manipulation
- **Who / where**: Wenhai Liu et al., 2025. Venue: ICRA 2025 (venue_verified = true; source: https://arxiv.org/abs/2410.07554 (Comments: 'accepted by ... ICRA 2025')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2410.07554 | project: https://forcemimic.github.io | code: https://forcemimic.github.io
- **Robot, sensors, control**: ForceCapture handheld device: six-axis F/T sensor (1 kHz) between tool and handle, T265 SLAM camera, external L515 RGB-D. Deployment on Flexiv Rizon 4 using its hybrid force-position primitive; joint-position primitive below 6 N.
- **How contact behaviour is obtained**: Learned from robot-free handheld demonstrations with measured wrench; diffusion policy (HybridIL) predicts pose and wrench for 20 steps; execution switches to hybrid force-position control when the predicted force exceeds 6 N.
- **Tasks, tolerances, numbers**: Real robot, zucchini peeling only: peel length > 10 cm in 85% (HybridIL) vs 55% (vision-only diffusion policy) vs 10-20% (force as input only). Collection: 5 min per zucchini with the handheld device vs over 13 min with force-feedback teleoperation.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: one skill; two control primitives; switching threshold tuned by hand; force-as-input variants performed poorly.
- **Summary**: A handheld force-motion capture tool and a policy that outputs wrench targets executed by a hybrid force-position controller. Shows that predicting force as an action helps where feeding force as an observation does not.

### FoAR: Force-Aware Reactive Policy for Contact-Rich Robotic Manipulation
- **Who / where**: Zihao He et al., 2025. Venue: RA-L 2025 (venue_verified = true; source: https://arxiv.org/abs/2411.15753 (Comments: 'Accepted to Robotics and Automation Letters'); Crossref DOI 10.1109/LRA.2025.3560871). Relevance: 2.
- **Links**: https://arxiv.org/abs/2411.15753 | project: https://tonyfang.net/FoAR/ | code: none found
- **Robot, sensors, control**: Flexiv Rizon with OptoForce F/T sensor (about 100 Hz) between flange and gripper, front RGB-D camera. Deployment uses simple end-effector position control at about 10 Hz (no compliance controller).
- **How contact behaviour is obtained**: Learned from haptic teleoperation demonstrations (40-50 per task). Point-cloud policy (RISE) plus F/T history; a future-contact predictor gates how much the force feature is used; reactive rule nudges the action 6 mm along the predicted motion when contact is expected but force is low.
- **Tasks, tolerances, numbers**: Real robot. Wiping score 0.875 vs RISE 0.500; peeling 0.756 vs 0.377 (ACT 0.120, DP 0.386); chopping 3.9 vs 1.8 segments. No insertion task.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: static force thresholds; reliance on simple position control limits adaptability (compliance / hybrid control is future work).
- **Summary**: Adds a contact-gated force observation and a reactive correction to a point-cloud policy while keeping plain position control. A data point for how far force-as-input can go without a compliance controller.

### CR-VLA-Force: Learning Control-aware Compliance VLA Model for Robust Contact-rich Robotic Manipulation (CC-VLA)
- **Who / where**: Zhaohong Mai et al., 2026. Venue: RA-L 2026 (venue_verified = true; source: https://arxiv.org/abs/2609.05832 (Comments: 'Accepted by IEEE Robotics and Automation Letters (RA-L)')). Relevance: 1.
- **Links**: https://arxiv.org/abs/2609.05832 | code: none found
- **Robot, sensors, control**: Position-controlled UR5e with six-axis F/T sensor, wrist + side cameras, UMI-like gripper. Compliance law with feedback stiffness / damping and feed-forward force; the VLA supplies desired pose and feed-forward force, and stiffness is adapted online from the force error within 400-2500 N/m. VLA inference once per second (horizon 40), control at 500 Hz.
- **How contact behaviour is obtained**: Learned from shared teleoperation with a 'compensated virtual impedance' that softens contact so that small position errors do not cause protective stops (50-100 demos per task); force history encoded by a mixture-of-experts.
- **Tasks, tolerances, numbers**: Real robot. Average over button pressing, plug insertion, window opening and wiping under six conditions: CC-VLA 89.2% vs ForceVLA 73.2% vs pi0 47.3%. Wiping force-tracking error 5.5% vs 35.6% (ForceVLA).
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: relies on precise force control and temporally consistent demonstrations; object-level impedance only.
- **Summary**: Pairs a force-aware VLA that outputs pose and feed-forward force with an adaptive compliance controller that retunes stiffness between slow policy updates. Example of putting the fast force loop in a controller rather than in the policy.

### ForceVLA: Enhancing VLA Models with a Force-aware MoE for Contact-rich Manipulation
- **Who / where**: Jiawen Yu et al., 2025. Venue: NeurIPS 2025 (venue_verified = true; source: https://doi.org/10.52202/085713-3124 (Crossref: Advances in Neural Information Processing Systems 38)). Relevance: 1.
- **Links**: https://arxiv.org/abs/2505.22159 | project: https://sites.google.com/view/forcevla2025/ | code: none found
- **Robot, sensors, control**: Flexiv Rizon 7-DoF arm with adaptive gripper; force = estimated external wrench at the TCP (6-axis); actions are target TCP pose + gripper width; cameras 30 fps. Data collected with a Quest 3 VR interface.
- **How contact behaviour is obtained**: Learned from VR-teleoperated demonstrations (244 trajectories, about 50 per task). Force enters pi0 as a token fused by a mixture-of-experts module feeding the action head.
- **Tasks, tolerances, numbers**: Real robot. Average over bottle pumping, plug insertion, USB insertion, wiping, peeling: 60.5% vs pi0 with force input 40.2% and without 37.3%; plug insertion up to 80%. Clearances not stated.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: estimated wrench less precise than direct measurement; validated on arms with integrated, high-cost force sensing.
- **Summary**: A force-conditioned VLA where a mixture-of-experts fuses the wrench with vision-language features. The standard force-as-input VLA baseline used by later 2026 work; position-only outputs.

## C. Insertion / threading under pose uncertainty: sim-to-real RL, residual RL, search

### FORGE: Force-Guided Exploration for Robust Contact-Rich Manipulation under Uncertainty
- **Who / where**: Michael Noseworthy et al., 2025. Venue: RA-L 2025 (venue_verified = true; source: https://research.nvidia.com/labs/srl/publication/noseworthy-2025-forge/ (lists 'RA-L', January 2025); Crossref DOI prefix 10.1109/LRA.2025.3551637). Relevance: 3.
- **Links**: https://arxiv.org/abs/2408.04587 | project: https://noseworm.github.io/forge/ | code: none found
- **Robot, sensors, control**: Franka Panda, task-space impedance control (1 kHz) with policy targets at 15 Hz; end-effector force estimated from the Panda's joint-torque sensing (no separate F/T sensor). Policy observes noisy end-effector pose / velocity, estimated contact force, noisy fixed-part pose (up to 5 mm error) and the force threshold; 4-D action (x, y, z, yaw).
- **How contact behaviour is obtained**: RL in simulation (IsaacGym / Factory, recurrent PPO, asymmetric actor-critic) with a force-threshold penalty given as policy input and randomisation of controller gains, mass, friction and a robot dead zone. Search behaviour emerges (resolve lateral uncertainty by contact, place the nut on the bolt before rotating). Policy also predicts success for early termination.
- **Tasks, tolerances, numbers**: Real robot, 855 trials in Table I. 8 mm peg (0.5 mm diametral clearance) 0.84; gear meshing (0.5 mm) 0.98; M16 nut threading 0.69 (IndustReal baseline 0.82 / 0.87 / 0.36). Snap-fit needing 15 N: 10/10 insertions. Planetary gearbox full assembly 3/5.
- **CAD / simulator needed**: Yes: simulation assets (meshes) of the parts; fixed-part pose from calibration or perception.
- **Limitations (authors)**: Authors: training unstable for position noise above sigma = 2.5 mm; nut thread orientation assumed known; parts upright and only 4 action dimensions; a single force threshold may not fit all phases; poor transfer between gear sizes.
- **Summary**: Sim-to-real RL for peg insertion, gear meshing and M16 nut threading with up to 5 mm pose error, where a force-threshold-conditioned policy learns gentle contact search. It uses force estimated from joint-torque sensors and an impedance-controlled Franka.

### From Imitation to Refinement -- Residual RL for Precise Assembly (ResiP)
- **Who / where**: Lars Ankile et al., 2025. Venue: ICRA 2025 (venue_verified = true; source: https://doi.org/10.1109/ICRA55743.2025.11127442 (Crossref: 2025 IEEE ICRA)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2407.16677 | project: https://residual-assembly.github.io/ | code: https://github.com/ankile/robust-rearrangement
- **Robot, sensors, control**: Franka Panda (two for biman-insert); end-effector pose targets converted by differential IK to joint position targets tracked by a 1 kHz PD loop; policy at 10 Hz (50 Hz bimanual). Real deployment uses front + wrist RGB and proprioception. No force sensing.
- **How contact behaviour is obtained**: Diffusion-policy BC from 50 simulated teleoperation demonstrations, then a small closed-loop residual MLP trained with PPO in simulation on sparse reward; for the real robot the residual policy is distilled into an RGB diffusion policy using 10-40 real demos + about 400 synthetic ones.
- **Tasks, tolerances, numbers**: FurnitureBench tasks in simulation, BC -> ResiP: one_leg (grasp, insert and screw a table leg) 54 -> 98% (low randomness), 26 -> 76% (medium); round_table 12 -> 94%; lamp 7 -> 97%; peg-in-hole 5 -> 99%. Real one_leg: 5/10-6/10 with sim+real co-training vs 2/10-3/10 real-only. Clearances not stated.
- **CAD / simulator needed**: Yes for training (simulatable CAD / scanned assets, IsaacGym Factory); not at deployment.
- **Limitations (authors)**: Authors: struggles under very high initial randomness; relies on the base policy for macro behaviour; gaps remain in teacher-student distillation and sim-to-real.
- **Summary**: Shows that chunked BC policies fail at the insertion / screwing bottlenecks of furniture assembly and that a per-step RL residual trained in simulation fixes them (one_leg 54 -> 98% in sim). Real-world transfer by distillation reaches about 50-60% on the table-leg task.

### Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL)
- **Who / where**: Jianlan Luo et al., 2025. Venue: Science Robotics 2025 (venue_verified = true; source: https://doi.org/10.1126/scirobotics.ads5033 (Crossref record: Science Robotics, vol. 10, 2025-08-20; publisher page blocks automated access)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2410.21845 | project: https://hil-serl.github.io/ | code: https://github.com/rail-berkeley/hil-serl
- **Robot, sensors, control**: Single- and dual-arm set-ups with wrist and side cameras (128x128); observations may include end-effector pose, twist, force / torque. Impedance controller with reference limiting in the real-time layer for contact tasks. SpaceMouse for interventions.
- **How contact behaviour is obtained**: RL in the real world (RLPD, 50/50 demo / on-policy sampling) starting from 20-30 demonstrations, with human interventions by SpaceMouse during training and an image-based binary reward classifier. 1-2.5 h of training per task.
- **Tasks, tolerances, numbers**: Real robot. RAM insertion, SSD assembly, USB insertion, cable clipping, IKEA shelf side / top panel and whole assembly, dashboard, handover, timing belt, Jenga whipping, flipping. HIL-SERL 100% on every task (IKEA whole assembly 10/10) vs HG-DAgger average 49.7% (timing belt 2%, RAM 29%, IKEA whole 1/10); cycle time 5.4 s vs 9.6 s. No numeric clearances.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Per the arXiv text: reward classifiers need extra data to remove false positives / negatives; long sparse interventions can destabilise value learning; RL from scratch (no demos / corrections) reached 0%.
- **Summary**: Real-world RL with human corrections reaches near-perfect success on precise assembly (including an IKEA shelf) in 1-2.5 hours on impedance-controlled arms, without CAD or simulation. Contact behaviour is discovered by on-robot RL instead of being demonstrated.

### VT-Refine: Learning Bimanual Assembly with Visuo-Tactile Feedback via Simulation Fine-Tuning
- **Who / where**: Binghao Huang et al., 2025. Venue: CoRL 2025 (venue_verified = true; source: https://arxiv.org/abs/2510.14930 (Comments: 'Accepted by 9th Conference on Robot Learning (CoRL 2025)')). Relevance: 3.
- **Links**: https://arxiv.org/abs/2510.14930 | project: https://binghao-huang.github.io/vt_refine/ | code: none found
- **Robot, sensors, control**: Tabletop bimanual set with two 6-DoF WidowX arms (ALOHA 2-style leader-follower) and a Kinova Gen3 semi-humanoid; FlexiTac piezoresistive tactile pads (12 x 32 taxels, normal force, 23 Hz) on each finger; one egocentric RealSense D455.
- **How contact behaviour is obtained**: Real-sim-real: 30 real teleoperated demonstrations pre-train a visuo-tactile diffusion policy; it is fine-tuned by RL (DPPO, sparse reward) in a digital twin with tactile simulation (TacSL / Isaac Gym); the fine-tuned policy is deployed back on the robot.
- **Tasks, tolerances, numbers**: Five AutoMate plug-socket pairs assembled in the air, about 2 mm clearance, 3 cm pose randomisation. Real tabletop: visuo-tactile 0.35-0.65 after BC -> 0.75-0.95 after fine-tuning; vision-only 0.20-0.40 -> 0.30-0.75. RL from scratch without pre-training: 0.00.
- **CAD / simulator needed**: Yes: CAD models of the parts and a calibrated digital twin with tactile simulation.
- **Limitations (authors)**: Authors: manual real-to-sim calibration of vision, tactile and low-level control; no shear sensing; rigid objects only; CAD required.
- **Summary**: Bimanual in-air insertion on low-cost WidowX arms: behaviour cloning from 30 demonstrations gives about 50%, and RL fine-tuning in simulation with simulated tactile pads raises it to 75-95% on the real robot. The closest published recipe for low-cost bimanual assembly, but it needs part CAD and a tactile digital twin.

### IndustReal: Transferring Contact-Rich Assembly Tasks from Simulation to Reality
- **Who / where**: Bingjie Tang et al., 2023. Venue: RSS 2023 (venue_verified = true; source: https://arxiv.org/abs/2305.17110 (Comments: 'Accepted to Robotics: Science and Systems (RSS) 2023'); Crossref DOI 10.15607/RSS.2023.XIX.039). Relevance: 2.
- **Links**: https://arxiv.org/abs/2305.17110 | project: https://sites.google.com/nvidia.com/industreal | code: none found
- **Robot, sensors, control**: Franka Panda with task-space impedance control (1 kHz), policy at 60-100 Hz, wrist RealSense D435. No F/T sensor ('avoid F/T sensors due to their cost, noise, and fragility'); joint velocities and torques excluded from observations.
- **How contact behaviour is obtained**: RL in simulation (PPO, Isaac Gym Factory) with simulation-aware policy update (down-weights interpenetrating samples), SDF-based dense reward, sampling-based curriculum; at deployment a policy-level action integrator (PLAI) applies actions to the last desired state rather than the current state to overcome steady-state error under impedance control.
- **Tasks, tolerances, numbers**: Real robot. Pegs (8-16 mm, 0.5-0.6 mm clearance), gears (0.5 mm diametral clearance), NEMA connectors. Insert 83.33% (100/120) with +/- 2 mm target noise; pick-place-insert 89.16% (107/120).
- **CAD / simulator needed**: Yes: CAD meshes of the parts for simulation (SDF, interpenetration checks).
- **Limitations (authors)**: Authors: failures from slip in the gripper and wedging; passive compliance not explored; relies on an accurate simulator.
- **Summary**: First sim-to-real pipeline for all phases of small-part assembly on a Franka without force sensing. The policy-level action integrator is an explicit fix for the commanded-vs-actual pose gap of an impedance-controlled arm: commands are accumulated on the previous command, not on the measured pose.

### InsertAnything: Generalizable Contact-Rich Precision Insertion from Simulation to Reality
- **Who / where**: Zhenghua Ma et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2609.24511 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2609.24511 | project: https://mzhsoul.github.io/InsertAnything/ | code: https://mzhsoul.github.io/InsertAnything/
- **Robot, sensors, control**: Franka arm with Paxini fingertip tactile sensors giving a 3-D fingertip force; Cartesian impedance controller at 1 kHz (SERL), policy at 15 Hz. Observations: relative target pose, velocities, 3-D fingertip force, previous action.
- **How contact behaviour is obtained**: RL in simulation only (PPO in Isaac Lab / Factory assets, asymmetric actor-critic, randomisation) with a decoupled gated reward (planar alignment, yaw, insertion); search under hole-position error is learned, not scripted.
- **Tasks, tolerances, numbers**: Real robot, zero-shot. Five geometries at nominal clearances 2, 0.5, 0.1 and 0.02 mm; at 0.02 mm: circular 20/20, hexagonal 20/20, triangular 17/20, L-shaped 18/20 (pose-only policy 15, 10, 14, 6). With 0-3 mm hole-position bias: 84.4% vs 68.9% pose-only. One hexagon policy: 152/160 (95.0%) on eight unseen connectors / gears. 20/20 on the ManipulationNet peg-in-hole benchmark.
- **CAD / simulator needed**: Simulator needed for training; real target pose from hand-guided calibration.
- **Limitations (authors)**: From the discussion: relies on prior hole-pose calibration (vision-based localisation is future work); cross-geometry transfer depends on the pair; only insertion is learned.
- **Summary**: A simulation-trained RL insertion policy using a 3-D fingertip force signal that reaches 0.02 mm clearances on a real Franka and transfers to unseen connectors. Shows that a compact force signal plus pose is enough for learned search, but relies on an impedance-controlled arm.

### SI-Diff: A Framework for Learning Search and High-Precision Insertion with a Force-Domain Diffusion Policy
- **Who / where**: Yibo Liu et al., 2026. Venue: RA-L 2026 (venue_verified = true; source: https://doi.org/10.1109/LRA.2026.3693991 (Crossref: IEEE Robotics and Automation Letters, vol. 11, pp. 8244-8251)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2605.12247 | project: https://yorklyb.github.io/SI-Diff/ | code: none found
- **Robot, sensors, control**: 7-DoF Franka; observations are external wrench, internal wrench (from joint torques) and end-effector velocity; impedance controller at 1 kHz with a feed-forward force term; the policy outputs a 6-DoF feed-forward force at about 100 Hz.
- **How contact behaviour is obtained**: Imitation of teachers on the real robot: a rule-based randomised spiral search teacher (successful runs under 2.5 s kept) and an existing behaviour-tree tactile insertion skill (1,500 demos); one mode-conditioned diffusion policy covers search and insertion.
- **Tasks, tolerances, numbers**: Real robot. Trained on a cuboid peg with 0.1 mm clearance; tolerates 2-5 mm x-y misalignment: cuboid 95.8% vs TacDiffusion 29.1%; zero-shot prisms / cylinder / USB-A 90.6-97.9% (FORGE baseline 91.7% on cuboid, 44.8% on a pentagonal prism).
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: search-to-insertion switch is triggered by z displacement, not learned; only x-y misalignment handled (no tilt / yaw).
- **Summary**: Distils a randomised spiral search and a wiggle-based insertion skill into one force-domain diffusion policy that outputs feed-forward wrenches. Evidence that search + insertion for 0.1 mm clearance can be learned without vision or CAD, given torque-level control and wrench sensing.

### Integrating Model-based Control and RL for Sim2Real Transfer of Tight Insertion Policies
- **Who / where**: Isidoros Marougkas et al., 2025. Venue: ICRA 2025 (venue_verified = true; source: https://doi.org/10.1109/ICRA55743.2025.11128860 (Crossref: 2025 IEEE ICRA, pp. 2102-2109)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2505.11858 | project: https://dhruvmetha.github.io/insert | code: none found
- **Robot, sensors, control**: KUKA iiwa 14 with a position controller and Robotiq 3-finger gripper; RealSense D435 with model-based 6-D tracking (M3T) of plug and socket at 30 Hz; no force sensing. (Training on a simulated Franka with impedance control.)
- **How contact behaviour is obtained**: A hand-designed potential-field controller (attractive + repulsive) plus a residual RL policy trained in simulation (PPO, sparse reward, penetration penalty, noise / action-scale curriculum); zero-shot transfer.
- **Tasks, tolerances, numbers**: Clearances 0.5-0.6 mm (NIST-style) and custom sockets at about 2, 1 and 0.1 mm. Simulation with 5 mm / 5 deg plug noise: about 96%. Real: plugs, cups, marker, HAN connector 9-10/10; custom triangular parts 6/10, 6/10, 3/10 (easy / medium / hard).
- **CAD / simulator needed**: Yes: 3-D models of plug and socket at execution time (tracking) and for simulation.
- **Limitations (authors)**: Authors: needs 3-D models at inference; occlusion prevents small objects; tracking accuracy drops near engagement.
- **Summary**: Vision-only tight insertion on a position-controlled arm: a potential-field controller carries the nominal motion and a sim-trained RL residual handles the contact phase. Shows the 'model-based base + learned residual' structure working without force sensing, at the price of CAD-based tracking.

### Efficient Sim-to-real Transfer of Contact-Rich Manipulation Skills with Online Admittance Residual Learning
- **Who / where**: Xiang Zhang et al., 2023. Venue: CoRL 2023 (venue_verified = true; source: https://arxiv.org/abs/2310.10509 (Comments: 'Conference on Robot Learning (CoRL) 2023'); https://proceedings.mlr.press/v229/zhang23e.html). Relevance: 2.
- **Links**: https://arxiv.org/abs/2310.10509 | project: https://sites.google.com/view/admitlearn | code: none found
- **Robot, sensors, control**: FANUC LRMate 200iD industrial robot with wrist ATI Mini45 F/T sensor; Cartesian admittance control over a 1 kHz position / velocity loop; motion commands at 125 Hz.
- **How contact behaviour is obtained**: RL in simulation (SAC, MuJoCo, domain randomisation) learns motion and initial admittance gains; on the real robot the residual of the (diagonal) admittance gains is optimised online from recorded force data.
- **Tasks, tolerances, numbers**: Real robot. Square peg assembly 10/10 (direct transfer 3/10), pivoting 9/10 (0/10); generalises to other pegs and Ethernet / waterproof connectors (9-10/10). Screwing: M8 bolt aligned with the learned assembly policy then rotated 20 deg under downward push, 5/5. A follow-up (ICRA 2024, arXiv 2311.07499) tunes admittance stiffness to track a planned force and handles 0.02-0.05 mm clearances at 7-10/10.
- **CAD / simulator needed**: Simulator needed for the offline phase (generic peg geometry).
- **Limitations (authors)**: Authors: starts from a sub-optimal policy (risk for fragile parts); object pre-grasped; only diagonal admittance gains adapted.
- **Summary**: Separates what transfers from simulation (the motion) from what does not (the compliance gains) and adapts the latter online from measured force. A control-oriented alternative to end-to-end RL for insertion and bolt screwing, on an F/T-equipped industrial arm.

### PHASE: Compliance-Enabled Tactile Phase Retrieval for Few-Shot Insertion Learning
- **Who / where**: Jeremy Siburian et al., 2026. Venue: IROS 2026 (venue_verified = true; source: https://arxiv.org/abs/2609.30889 (Comments: 'Accepted ro IROS 2026')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2609.30889 | code: none found
- **Robot, sensors, control**: UR5e with Robotiq Hand-E, a passive soft wrist (three coil springs, 6-D compliance) and a PapillArray 3x3 tactile array (3-D force per taxel); 50 Hz.
- **How contact behaviour is obtained**: Learned from VR-teleoperated demonstrations: 122 prior demos (square, circle pegs) plus 4 target demos; tactile-torque statistics segment search vs insert phases; phase-wise retrieval of prior data; ACT policy.
- **Tasks, tolerances, numbers**: Real robot, 100 trials: PHASE 77% vs BC on prior data 64% vs target-only 50%; with +/- 2 cm unseen start positions 47% vs 17% vs 0%. Clearances not given.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: torque heuristics specific to insertion; few geometries; failures from protective stops and not finding the hole in time.
- **Summary**: Uses a passive soft wrist so that a position-controlled arm can search by contact safely, and reuses search / insert segments of prior demonstrations for new pegs from four demos. Evidence for the 'passive compliance + learned search' route.

### Failure Forecasting Boosts Robustness of Sim2Real Rhythmic Insertion Policies
- **Who / where**: Yuhan Liu et al., 2025. Venue: IROS 2025 (venue_verified = true; source: https://arxiv.org/abs/2507.06519 (Comments: 'Accepted at IROS2025'); Crossref DOI 10.1109/IROS60139.2025.11247676). Relevance: 2.
- **Links**: https://arxiv.org/abs/2507.06519 | project: https://jaysparrow.github.io/rit | code: none found
- **Robot, sensors, control**: KUKA iiwa14 with Robotiq 3-finger gripper holding a wrench; RealSense D435 with FoundationPose 6-D tracking of wrench and nut; real robot uses a position controller (simulation uses task-space impedance).
- **How contact behaviour is obtained**: RL in simulation (PPO, Isaac Gym, IndustReal rewards) with the tool pose expressed in the nut frame; a learned failure forecaster triggers a lift-and-retry recovery.
- **Tasks, tolerances, numbers**: Wrench onto nut (nut widths 30-46 mm, wrench opening 1-2 mm larger), repeated tighten cycles. Real single insertion: object-centric policy 94% (IndustReal-style 30%), with failure forecasting 100%; 20-round repetitive trials.
- **CAD / simulator needed**: Simulator and part models needed; 3D-printed parts; pose tracking needs object models.
- **Limitations (authors)**: Rotation and reset steps are open-loop programs; bolt rigidly fixed; one forecaster variant did not transfer because of control-rate mismatch.
- **Summary**: Repeated place-wrench-turn-reset cycles on a nut using vision-only 6-D tracking and a sim-trained insertion policy, with a failure predictor that triggers retries. Shows the value of object-frame observations and explicit retry for regrasp-and-turn tasks.

### Learning Dexterous Manipulation Skills from Imperfect Simulations (DexScrew)
- **Who / where**: Elvis Hsieh et al., 2026. Venue: ICRA 2026 (venue_verified = true; source: https://arxiv.org/abs/2512.02011 (Journal ref: 2026 IEEE International Conference on Robotics & Automation)). Relevance: 1.
- **Links**: https://arxiv.org/abs/2512.02011 | code: none found
- **Robot, sensors, control**: UR5e with a 12-DoF XHand; fingertip tactile arrays (120 three-axis elements each). Policy outputs relative joint targets tracked by PD; 20 Hz control.
- **How contact behaviour is obtained**: Three stages: RL in simulation with simplified objects (revolute joint, no thread model) to obtain finger gaits; the RL skill is used as a primitive inside teleoperation (operator moves the wrist, triggers rotation) to collect real tactile data; behaviour cloning with tactile + proprioceptive history.
- **Tasks, tolerances, numbers**: Real robot. Nut-bolt fastening progress 95-98.75% including unseen hexagonal and cross-shaped nuts; screwdriving 95.0% vs 41.6% for direct sim-to-real and 50.8% for expert replay.
- **CAD / simulator needed**: Simulator needed, but only simplified object models (no thread geometry).
- **Limitations (authors)**: Authors: nut pre-installed and screwdriver pre-inserted (no thread starting); skill-based teleoperation limits scale; long-horizon assembly would need vision and possibly force sensing.
- **Summary**: For fastening with a multi-fingered hand, simulation supplies only the turning gait and real tactile demonstrations supply the contact behaviour that simulation cannot model. Thread engagement itself is not addressed.

### TacSL: A Library for Visuotactile Sensor Simulation and Learning
- **Who / where**: Iretiayo Akinola et al., 2025. Venue: T-RO 2025 (venue_verified = true; source: https://doi.org/10.1109/TRO.2025.3547267 (Crossref: IEEE Transactions on Robotics, vol. 41, pp. 2645-2661)). Relevance: 1.
- **Links**: https://arxiv.org/abs/2408.06506 | code: none found
- **Robot, sensors, control**: GPU-based simulation of visuotactile (camera-based) sensors in Isaac simulation: tactile images and contact-force distributions, stated as over 200x faster than the prior state of the art. Robot details not read (abstract only).
- **How contact behaviour is obtained**: RL in simulation with tactile observations; proposes asymmetric actor-critic distillation (AACD) for learning tactile policies that transfer to the real world.
- **Tasks, tolerances, numbers**: Abstract only: contact-rich tasks with sim-to-real transfer; specific tasks, clearances and success rates not read.
- **CAD / simulator needed**: Yes (it is a simulator library).
- **Limitations (authors)**: not read
- **Summary**: Simulation library and RL toolkit for visuotactile sensors used for sim-to-real tactile policies; it is the tactile simulator that VT-Refine builds on. Entry verified at abstract level only.

### AutoMate: Specialist and Generalist Assembly Policies over Diverse Geometries
- **Who / where**: Bingjie Tang et al., 2024. Venue: RSS 2024 (venue_verified = true; source: https://bingjietang718.github.io/automate/ (BibTeX: Robotics: Science and Systems, 2024)). Relevance: 1.
- **Links**: https://arxiv.org/abs/2407.08028 | project: https://bingjietang718.github.io/automate/ | code: https://github.com/isaac-sim/IsaacGymEnvs/blob/automate/docs/automate.md
- **Robot, sensors, control**: Franka Panda with task-space impedance control, wrist RealSense D435; socket held by a Schunk gripper. No F/T sensor. Actions are incremental pose targets.
- **How contact behaviour is obtained**: RL in simulation with an imitation reward from 'assembly-by-disassembly' demonstrations (disassembly paths reversed), demonstration selection by dynamic time warping; generalist by distillation (BC, DAgger) + RL fine-tuning with a PointNet geometry encoding.
- **Tasks, tolerances, numbers**: 100 two-part assemblies, 0.5-1.0 mm diametral clearance in the real world. Simulation specialists 81.5% mean (5M+ trials). Real world (20 assemblies, 200 trials each set): specialists 86.5%, generalist 84.5%; with perception-initialised poses 90.0% / 86.0%. Initial perturbation xy +/- 10 mm, yaw +/- 5 deg; observation noise +/- 2 mm.
- **CAD / simulator needed**: Yes: a mesh per part for simulation and grasp sampling; CAD-based 6-DoF pose estimation for perception.
- **Limitations (authors)**: Authors: about 20 assemblies below 80%; two-part, top-down (within 30 deg cone) assemblies without regrasp; trajectory matching in R^3 only.
- **Summary**: Scales sim-to-real assembly RL to 100 geometries using reversed disassembly paths as demonstrations, with zero-shot transfer to a Franka without force sensing. Insertion only (no rotation / threading) and CAD models are required.

### FurnitureBench: Reproducible Real-World Benchmark for Long-Horizon Complex Manipulation
- **Who / where**: Minho Heo et al., 2023. Venue: RSS 2023 (venue_verified = true; source: https://arxiv.org/abs/2305.12821 (Comments: 'Robotics: Science and Systems (RSS) 2023')). Relevance: 1.
- **Links**: https://arxiv.org/abs/2305.12821 | project: https://clvrai.com/furniture-bench | code: https://github.com/clvrai/furniture-bench
- **Robot, sensors, control**: Franka Panda with parallel gripper, operational space control (about 333 Hz torque updates), policy 10 Hz, three RealSense D435. Teleoperation with Oculus Quest 2 + keyboard. No force sensing.
- **How contact behaviour is obtained**: Benchmark: behaviour cloning and offline RL (IQL) from 219.6 h / 5,100 teleoperated demonstrations.
- **Tasks, tolerances, numbers**: Eight 3D-printed IKEA-style furniture models (scaled down) plus one_leg. Single skills: inserting 0-20%; screwing up to 90% (square_table) but 0-10% on lamp / round_table. No baseline assembles a full piece; one_leg 40% at low randomness with 1,000 demos. Assembled = within 7 mm and rotation cosine > 0.96.
- **CAD / simulator needed**: 3D-printable models provided; FurnitureSim (Isaac Gym / Factory) available.
- **Limitations (authors)**: Authors: scaled-down parts, real IKEA screws not modelled; single arm; sim-to-real gap; sensitivity to camera viewpoint.
- **Summary**: The standard real-world furniture-assembly benchmark; it identifies inserting and screwing as the bottleneck skills for imitation from teleoperation (insertion 0-20%). Its one_leg task (insert and screw a table leg) is the closest public analogue to the team's first target, on a torque-controlled Franka.

## D. Vision-based alignment and visual servoing for the last centimetre

### Vision-driven Compliant Manipulation for Reliable, High-Precision Assembly Tasks
- **Who / where**: Andrew S. Morgan et al., 2021. Venue: RSS 2021 (venue_verified = true; source: https://roboticsproceedings.org/rss17/p070.html). Relevance: 2.
- **Links**: https://arxiv.org/abs/2106.14070 | code: none found
- **Robot, sensors, control**: 7-DoF Barrett WAM ('low-impedance manipulator', translational errors up to 2.6 cm) with an adapted Yale OpenHand Model O (under-actuated, no joint encoders or tactile sensors); external static RealSense D415 RGB-D camera; 6-D object tracker at 30 Hz. No force-torque sensors.
- **How contact behaviour is obtained**: Hand-designed sequence closed on vision: the tracker estimates peg and hole poses; the arm servos translation, the hand performs within-hand rotation using an offline-learned, object-agnostic model (network trained on 200k transitions), followed by a spiral insertion; passive compliance of hand and arm absorbs residual misalignment.
- **Tasks, tolerances, numbers**: Real robot. Five peg shapes in 3D-printed holes with tolerance < 0.25 mm, 12 trials each: small circle 10/12, large circle 11/12, pear 9/12, triangle 8/12, rectangle 9/12; total time 78-106 s. Ablations: without within-hand rotation 2/12, 0/12, 0/12; open loop 0/12. With 5 mm / 5 deg tracking noise 7/12, 4/12, 4/12.
- **CAD / simulator needed**: Yes: the tracker needs a CAD model of each object (can be an imperfect scan); trained on synthetic data only.
- **Limitations (authors)**: Authors: tracker struggles with shiny or transparent objects and requires a CAD model; arm inaccuracy causes poor initial grasps (most failures); sharp-edged pegs are hardest.
- **Summary**: Closed-loop visual tracking of the relative peg-hole pose plus passive compliance of an under-actuated hand reaches < 0.25 mm insertion on an arm with centimetre-level error and no force sensing (8-11 of 12 trials, about 90 s each). The clearest precedent for 'visual servoing + passive compliance' on imprecise hardware.

### EasyInsert: A Data-Efficient and Generalizable Insertion Policy
- **Who / where**: Guanghe Li et al., 2026. Venue: IROS 2026 (venue_verified = true; source: https://doi.org/10.1109/IROS61738.2026.11776553 (Crossref: 2026 IEEE/RSJ IROS, pp. 4093-4100)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2505.16187 | project: https://easyinsert.github.io/ | code: none found
- **Robot, sensors, control**: Franka Panda with two wrist RealSense D405 RGB cameras; no force sensing mentioned; multi-phase closed-loop low-level controller (control mode not specified).
- **How contact behaviour is obtained**: Learned visual alignment: the policy regresses the relative plug-socket pose (delta pose) from the two wrist images. 5 h of data, 80% collected automatically by moving away from the seated pose; 1 h of kinesthetic close-contact data with noisy wiggling. Execution: coarse XY / yaw alignment, 5 mm descent steps, then close-contact phase with +/- 3 mm random perturbation.
- **Tasks, tolerances, numbers**: Real robot, zero-shot on 15 unseen objects from 3-6 cm XY and 15-40 deg yaw offsets: over 90% on 13 of 15 (e.g. HDMI 9/10, Type-C 8/10, Ethernet 9/10); on five AutoMate parts 10, 10, 10, 9, 9 out of 10 vs FoundationPose-based insertion 0-2. Fine-tuning with about 4 min of data lifts Type-C to 10/10. Clearances not given.
- **CAD / simulator needed**: No ('CAD-free').
- **Limitations (authors)**: From the text: without the manual close-contact data the last millimetres fail; pitch / roll assumed constrained (4-DoF); tight sockets need fine-tuning.
- **Summary**: Treats insertion as closed-loop regression of the relative plug-socket pose from two wrist cameras, which generalises to unseen connectors without CAD. A learned visual-servoing answer to the last centimetre, with random perturbation as the contact strategy.

### VGM-VS: Rethinking Visual Geometry Model for High-Precision Visual Servoing
- **Who / where**: Yimin Pan et al., 2026. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2609.28312 (no venue in Comments; no Crossref record found on 2026-12-06)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2609.28312 | code: none found
- **Robot, sensors, control**: Franka Panda and an Agile Robots arm with wrist RealSense D405 (eye-in-hand); closed-loop pose-based visual servoing at 30 Hz through a Cartesian motion controller.
- **How contact behaviour is obtained**: No contact behaviour: a feed-forward visual geometry model (VGGT-based; camera head and hand-eye transform fine-tuned on about 10,000 image-pose pairs from a two-minute recording per scene) estimates the relative pose to a reference image taken at the target pose. The final short contact motion is open loop.
- **Tasks, tolerances, numbers**: Real robot. Terminal error: USB-C cable picking 0.58 mm / 0.20 deg; cable insertion 0.67 mm / 0.08 deg; RAM insertion 0.95-1.15 mm, 3.4-4.2 mm under 25-50% occlusion. Dynamic task success 90-100% vs ORB-IBVS 30% and ART-VS 10%.
- **CAD / simulator needed**: No object model; needs a reference image at the goal and per-scene fine-tuning (about two hours on eight GPUs).
- **Limitations (authors)**: Authors: scene-specific adaptation; final contact motion is open loop (force feedback suggested as future work).
- **Summary**: Pose-based visual servoing with a fine-tuned visual geometry foundation model reaches sub-millimetre terminal error on connector tasks with a wrist camera. It stops at pre-insertion alignment and leaves the contact phase open loop.

### InsertionNet 2.0: Minimal Contact Multi-Step Insertion Using Multimodal Multiview Sensory Input
- **Who / where**: Oren Spector et al., 2022. Venue: ICRA 2022 (venue_verified = true; source: https://arxiv.org/abs/2203.01153 (Comments: 'Accepted to ICRA 2022'); Crossref DOI 10.1109/ICRA46639.2022.9811798). Relevance: 2.
- **Links**: https://arxiv.org/abs/2203.01153 | project: https://sites.google.com/view/insertionnet | code: none found
- **Robot, sensors, control**: UR5e with two wrist RealSense D435 cameras tilted 45 deg and the arm's built-in force / moment sensing (500 Hz); impedance controller, commands at 125 Hz.
- **How contact behaviour is obtained**: Learned regression of a residual pose correction from two wrist images + force / moment. Data by 'backward learning': start at the inserted pose, move to random nearby poses (within 10 mm, 10 deg, 50 mm height) and label the correction back; 150 points augmented to about 192,000 samples; contrastive pre-training.
- **Tasks, tolerances, numbers**: Real robot. 16 insertion and threading tasks (AC plug, HDMI, USB-C, VGA, pulleys, threads): above 97.5% over 200 trials each; mean time up to 1.54 s. Clearances not stated. InsertionNet 1.0 (RA-L 2021) covered 16 tasks with vision + force regression after under 10 minutes of data each.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: needs extra data for unseen plugs (0/50 without) and for large angular or grasp changes; speed limited by the controller.
- **Summary**: A per-task learned residual 'servo' that maps wrist images and force to a pose correction, trained from automatically collected data around the goal pose. Shows that vision + force regression solves 16 industrial insertions at above 97.5% with minutes of data, on an arm with built-in F/T sensing.

## F. What low-cost position-controlled arms achieve without force sensing

### Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware (ALOHA / ACT)
- **Who / where**: Tony Z. Zhao et al., 2023. Venue: RSS 2023 (venue_verified = true; source: https://roboticsproceedings.org/rss19/p016.html). Relevance: 3.
- **Links**: https://arxiv.org/abs/2304.13705 | project: https://tonyzhaozh.github.io/aloha/ | code: https://tonyzhaozh.github.io/aloha/
- **Robot, sensors, control**: Two ViperX 6-DoF followers (about $5,600 each, stated accuracy 5-8 mm) and two WidowX leaders; whole system under $20k. Joint-space leader-follower mapping; actions are absolute target joint positions tracked by the Dynamixel motors' internal PID. 50 Hz teleoperation and policy. Four RGB webcams. No force sensing.
- **How contact behaviour is obtained**: Learned end-to-end from leader-follower demonstrations (50 per task, 10-20 min of data). The paper states it is 'important to use the leader joint positions instead of the follower's, because the amount of force applied is implicitly defined by the difference between them, through the low-level PID controller'.
- **Tasks, tolerances, numbers**: Real robot: slot battery 96%, open cup 84%, slide ziploc 88%, put on shoe 92%, prep tape 64%, thread velcro 20% (3 mm x 25 mm loop). Simulated bimanual insertion has about 5 mm clearance. Battery-slot tolerance not stated.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: cannot do high-force tasks (low-cost motors lack torque), multi-finger or fingernail tasks; perception failures on low-contrast small parts.
- **Summary**: The reference low-cost position-controlled bimanual system. It already encodes contact force implicitly as leader-minus-follower joint error and uses the leader position as the action, which is why later work (Mind the Gap) treats command-vs-execution mismatch as a signal.

### ShapeForce: Low-Cost Soft Robotic Wrist for Contact-Rich Manipulation
- **Who / where**: Jinxuan Zhu et al., 2026. Venue: ICRA 2026 (venue_verified = true; source: https://doi.org/10.1109/ICRA57385.2026.11697322 (Crossref: 2026 IEEE ICRA, pp. 5741-5748)). Relevance: 3.
- **Links**: https://arxiv.org/abs/2511.19955 | project: https://shapeforce.github.io/ | code: none found
- **Robot, sensors, control**: Passive soft wrist (TPU core, PLA connectors, about six US dollars of material) on a UFactory xArm7; a wrist RGB camera tracks a ChArUco tag to measure the wrist's 6-D deformation, used as a force-like signal (a linear stiffness matrix fitted against an F/T sensor maps it to wrench).
- **How contact behaviour is obtained**: Both hand-designed (threshold-triggered search and PID force control on the deformation signal) and learned (ACT / diffusion policy with a 15-step deformation history as input; 50 GELLO demonstrations per task).
- **Tasks, tolerances, numbers**: Real robot, 20 trials. Search-and-control, F/T sensor vs ShapeForce: peg 100 / 100%, USB (about 1 mm tolerance) 100 / 90%, toy desk assembly 65 / 80%, bottom-cap screw tightening 100 / 100%. Learned (no sensor / F/T / ShapeForce): peg ACT 60 / 85 / 90%, USB ACT 40 / 85 / 75%, toy desk ACT 45 / 65 / 80%.
- **CAD / simulator needed**: No part CAD.
- **Limitations (authors)**: Authors: passive compliance makes precise motion difficult under high payload; material ageing (drop after 10k-20k cycles, recoverable by fine-tuning).
- **Summary**: A six-dollar compliant wrist whose deformation, read by a camera, serves as both passive compliance and a force-like signal, matching an F/T sensor on insertion, screw-tightening and toy-desk assembly. A hardware route to compliance for position-controlled arms without torque interfaces.

### Exploring Pose-Guided Imitation Learning for Robotic Precise Insertion
- **Who / where**: Han Sun et al., 2025. Venue: arXiv preprint (venue_verified = false; source: https://arxiv.org/abs/2505.09424 (no venue in Comments; not found in Crossref)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2505.09424 | code: https://github.com/sunhan1997/PoseInsert
- **Robot, sensors, control**: Cobot Mobile ALOHA (AgileX), described as 'a low-cost robotic arm' with no force sensors that 'exhibits passive compliance during task execution'. Front Orbbec RGB-D camera; object poses from FoundationPose tracking. Inference about 70 ms (pose only) / 140 ms (with RGB-D).
- **How contact behaviour is obtained**: Learned from 7-10 demonstrations per task. Diffusion policy whose observation is the SE(3) pose of the held object relative to the target object and whose action is a future relative-pose trajectory; an RGB-D branch with gated fusion compensates pose-estimation error. No explicit contact strategy; relies on the arm's passive compliance.
- **Tasks, tolerances, numbers**: Real robot, six tasks: plug insertion, four metal-part insertions with clearances 0.28, 0.08, 0.03 and 0.01 mm, USB Type-C. Average success: ACT 1.7%, RISE 3.3% (both with 50 demos), SPOT 71.7%, pose-only policy 81.7%, pose + RGB-D 91.7%; out-of-distribution 78.3%.
- **CAD / simulator needed**: Needs object models for FoundationPose tracking ('fixed object models'); no simulator.
- **Limitations (authors)**: Authors: pose estimation unreliable for small or visually ambiguous parts such as screws (tactile / force feedback likely needed); tracking fails under severe occlusion; rigid objects with fixed models only.
- **Summary**: Reports sub-0.1 mm-clearance metal insertions on a low-cost AgileX-based ALOHA arm with no force sensing, using relative object pose as the policy's observation and action space and only 7-10 demonstrations. It depends on model-based 6-D pose tracking and on the arm's passive compliance; not peer-review verified.

### Tune to Learn: How Controller Gains Shape Robot Policy Learning
- **Who / where**: Antonia Bronars et al., 2026. Venue: RSS 2026 (venue_verified = true; source: https://www.roboticsproceedings.org/rss22/index.html (lists p139 'Tune to Learn: How Controller Gains Shape Robot Policy Learning')). Relevance: 2.
- **Links**: https://arxiv.org/abs/2604.02523 | project: https://younghyopark.me/tune-to-learn | code: none found
- **Robot, sensors, control**: Franka Research 3 (real), Unitree G1 and Allegro hand (simulation). Joint-space PD position control and task-space OSC; gain grid over two orders of magnitude in Kp and Kd (compliant / stiff x over- / under-damped). Demonstrations recorded at 500 Hz torque level and retargeted to each gain setting; policies at 50 Hz.
- **How contact behaviour is obtained**: Study, not a method: behaviour cloning with gain-retargeted position targets, RL from scratch (PPO) and sim-to-real under different controller gains.
- **Tasks, tolerances, numbers**: BC (6 tasks, 100 rollouts per gain cell): compliant and over-damped gains learn best. RL: all gain regimes reach 99%+ with tuned shaping. Sim-to-real: stiff over-damped gains transfer worst (oscillation); jitter failures 21.8% at 100 Hz vs 5.0% at 10 Hz. A policy with 32x lower actuator stiffness can still realise about 5x higher effective stiffness. No insertion task.
- **CAD / simulator needed**: Simulator used for data generation and RL.
- **Limitations (authors)**: Authors: trends for cross-embodiment or whole-body control are open; RL hyper-parameter study covers a subset of parameters.
- **Summary**: Argues that position-controller gains act as an inductive bias for learning rather than as the behaviour's stiffness: compliant, over-damped gains are easiest for imitation learning, and task-level stiffness can be produced by the policy through its targets. Directly relevant to how position-commanded demonstrations encode force.

### ALPHA-alpha and Bi-ACT Are All You Need: Importance of Position and Force Information/Control for Imitation Learning of Unimanual and Bimanual Robotic Manipulation with Low-Cost System
- **Who / where**: Masato Kobayashi et al., 2025. Venue: IEEE Access 2025 (not in the top-tier venue list) (venue_verified = true; source: https://arxiv.org/abs/2411.09942 (Journal ref: IEEE Access, vol. 13, pp. 29886-29899, 2025)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2411.09942 | project: https://mertcookimg.github.io/alpha-biact/ | code: none found
- **Robot, sensors, control**: ALPHA-alpha: bimanual leader-follower built from Dynamixel XM430-W350 servos (6 DoF + gripper per arm), about $8,663 for the robots; position / velocity / current control at 1 kHz. No F/T sensors: torque from a disturbance observer and reaction force observer. 4-channel bilateral control (position + torque). Four RGB cameras. Inference 70 Hz.
- **How contact behaviour is obtained**: Learned from bilateral-control demonstrations. Bi-ACT takes images plus follower joint angle, velocity and torque and predicts leader joint angle, velocity and torque chunks, which the bilateral controller converts to follower currents.
- **Tasks, tolerances, numbers**: Real robot. Unimanual pick-and-place over nine objects: with force 80-100% vs without force 50-100% (e.g. glue jar 80 vs 50, eye cream 100 vs 50). Bimanual (5 trials): put cup-ball 100%, egg handling 80%, open cap 80%. No mm-level tasks.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: limited tasks and robots; no bimanual baseline without force.
- **Summary**: A low-cost Dynamixel bimanual system with observer-based (sensorless) 4-channel bilateral control whose demonstrations carry position and torque for both leader and follower; the policy predicts leader position and torque. Earlier Bi-ACT appeared at IEEE AIM 2024.

### ALOHA Unleashed: A Simple Recipe for Robot Dexterity
- **Who / where**: Tony Z. Zhao et al., 2024. Venue: CoRL 2024 (venue_verified = true; source: https://proceedings.mlr.press/v270/zhao25b.html (Proceedings of The 8th Conference on Robot Learning, PMLR 270)). Relevance: 2.
- **Links**: https://arxiv.org/abs/2410.13126 | project: https://aloha-unleashed.github.io | code: none found
- **Robot, sensors, control**: ALOHA 2 (two 6-DoF ViperX arms with parallel grippers), absolute joint-position actions at 50 Hz in 50-step chunks, four RGB cameras. No force-torque feedback (the paper cites 'lack of force-torque feedback').
- **How contact behaviour is obtained**: Diffusion policy per task from large-scale leader-follower teleoperation: over 26,000 demonstrations for 5 real tasks (4,005 for gear insertion), collected over 8 months on 10 robots.
- **Tasks, tolerances, numbers**: Real robot, 20 trials each. GearInsert (three plastic gears, 'millimeter precision with a friction fit'): 95% for the first gear, 75% two gears, 40% all three. Finger replacement 75%, shirt hanging 70-75%, shoelace 40-70%.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: Authors: one task per policy; replanning about once per second may be too slow for reactive tasks; very many demonstrations.
- **Summary**: Shows what brute-force data achieves on a position-controlled low-cost arm without force sensing: mm-level friction-fit gear insertion at 95% for one gear but 40% for three in sequence, with 4,005 demonstrations. Useful as an upper bound for vision-only, sensorless imitation.

## G. Seminal background

### Residual Reinforcement Learning for Robot Control
- **Who / where**: Tobias Johannink et al., 2019. Venue: ICRA 2019 (venue_verified = true; source: https://doi.org/10.1109/ICRA.2019.8794127 (Crossref); abstract at https://arxiv.org/abs/1812.03201). Relevance: 1.
- **Links**: https://arxiv.org/abs/1812.03201 | code: none found
- **Robot, sensors, control**: Real robot (details not read; abstract only).
- **How contact behaviour is obtained**: Hand-designed feedback controller plus a residual learned by RL; the control signals are superposed.
- **Tasks, tolerances, numbers**: Real-world block assembly involving contacts and unstable objects.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Splits control into a part solved by conventional feedback control and a residual solved by RL that covers contact and friction. The template for ResiP, Residual Copilot, CR-DAgger and the potential-field + RL insertion work.

### Collision Detection and Safe Reaction with the DLR-III Lightweight Manipulator Arm
- **Who / where**: Alessandro De Luca et al., 2006. Venue: IROS 2006 (venue_verified = true; source: https://doi.org/10.1109/IROS.2006.282053 (Crossref / OpenAlex record: pp. 1623-1630)). Relevance: 1.
- **Links**: https://doi.org/10.1109/IROS.2006.282053 | code: none found
- **Robot, sensors, control**: DLR-III lightweight arm; proprioceptive sensors only.
- **How contact behaviour is obtained**: Hand-designed observer.
- **Tasks, tolerances, numbers**: not read
- **CAD / simulator needed**: Needs the robot's dynamic model.
- **Limitations (authors)**: not read
- **Summary**: Collision detection from the robot's total energy and generalised momentum using only proprioceptive sensing, with directional information for reaction; extended to elastic joints. Origin of the generalised momentum observer used as the classical sensorless baseline (surveyed in Haddadin, De Luca, Albu-Schaeffer, T-RO 2017).

### Visual servo control. I. Basic approaches
- **Who / where**: Francois Chaumette et al., 2006. Venue: IEEE Robotics & Automation Magazine (seminal; outside the listed venues) (venue_verified = true; source: https://doi.org/10.1109/MRA.2006.250573 (Crossref / OpenAlex record: vol. 13, pp. 82-90)). Relevance: 1.
- **Links**: https://doi.org/10.1109/MRA.2006.250573 | code: none found
- **Robot, sensors, control**: Tutorial.
- **How contact behaviour is obtained**: Hand-designed.
- **Tasks, tolerances, numbers**: not read
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Tutorial formulating visual servoing and its two archetypes, image-based and position-based, with their performance and stability issues. Reference for the classical side of last-centimetre alignment.

### Search strategies for peg-in-hole assemblies with position uncertainty
- **Who / where**: Siddharth R. Chhatpar et al., 2001. Venue: IROS 2001 (venue_verified = true; source: https://doi.org/10.1109/IROS.2001.977187 (Crossref / OpenAlex record)). Relevance: 1.
- **Links**: https://doi.org/10.1109/IROS.2001.977187 | code: none found
- **Robot, sensors, control**: Real robot (details not read; abstract only).
- **How contact behaviour is obtained**: Hand-designed blind search.
- **Tasks, tolerances, numbers**: Addresses assemblies 'whose position uncertainty far exceeds assembly clearance'.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Proposes blind search strategies that cover the uncertainty region efficiently when no vision is available, plus a tilt strategy that uses contact cues to guide the search. The classical statement of the 'uncertainty larger than clearance' problem that learned search policies now address.

### Impedance Control: An Approach to Manipulation: Part I - Theory
- **Who / where**: Neville Hogan et al., 1985. Venue: ASME Journal of Dynamic Systems, Measurement, and Control (seminal; outside the listed venues) (venue_verified = true; source: https://doi.org/10.1115/1.3140702 (Crossref / OpenAlex record: vol. 107, pp. 1-7)). Relevance: 1.
- **Links**: https://doi.org/10.1115/1.3140702 | code: none found
- **Robot, sensors, control**: Theory paper.
- **How contact behaviour is obtained**: Hand-designed (control theory).
- **Tasks, tolerances, numbers**: not read
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Argues that controlling position or force alone is inadequate for manipulation and that the dynamic relation between them must be controlled; because the environment contains inertial objects, the manipulator must behave as an impedance. Foundation of the impedance / admittance controllers used throughout this list.

### Quasi-Static Assembly of Compliantly Supported Rigid Parts
- **Who / where**: Daniel E. Whitney et al., 1982. Venue: ASME Journal of Dynamic Systems, Measurement, and Control (seminal; outside the listed venues) (venue_verified = true; source: https://doi.org/10.1115/1.3149634 (Crossref / OpenAlex record: vol. 104, pp. 65-77)). Relevance: 1.
- **Links**: https://doi.org/10.1115/1.3149634 | code: none found
- **Robot, sensors, control**: Analysis with experimental verification; passive Remote Center Compliance device.
- **How contact behaviour is obtained**: Hand-designed (mechanics of part mating).
- **Tasks, tolerances, numbers**: Geometric and force-equilibrium conditions for successful peg-hole mating; insertion-force models verified experimentally.
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Gives the geometric and force conditions for mating rigid parts, explains the Remote Center Compliance and how to choose its parameters. The basis for using passive compliance to tolerate lateral and angular error in insertion.

### Hybrid Position/Force Control of Manipulators
- **Who / where**: Marc H. Raibert et al., 1981. Venue: ASME Journal of Dynamic Systems, Measurement, and Control (seminal; outside the listed venues) (venue_verified = true; source: https://doi.org/10.1115/1.3139652 (Crossref / OpenAlex record: vol. 103, pp. 126-133)). Relevance: 1.
- **Links**: https://doi.org/10.1115/1.3139652 | code: none found
- **Robot, sensors, control**: Force-sensing wrist + joint position sensors.
- **How contact behaviour is obtained**: Hand-designed.
- **Tasks, tolerances, numbers**: not read
- **CAD / simulator needed**: No.
- **Limitations (authors)**: not read
- **Summary**: Introduces hybrid control in which position and force constraints are specified per axis in a task-related coordinate frame and satisfied simultaneously. The structure that Force Policy, TDC and ForceMimic learn from data.

## Further candidates (arXiv abstract page opened, full text not read)

These were found during the search and their arXiv metadata (title, authors, date, Comments) was checked, but the content fields were not extracted. They are not in the JSON.

| arXiv | Title (first author) | Venue as found | Why it may matter |
|---|---|---|---|
| 2311.07499 | Bridging the Sim-to-Real Gap with Dynamic Compliance Tuning for Industrial Insertion (X. Zhang) | ICRA 2024 (arXiv Comments) | Full text read: UR10e + wrist F/T, admittance stiffness tuned to track a planned force; 0.02-0.05 mm clearances at 7-10/10 |
| 2609.14133 | Vision-Force Admittance Learning for Peg Insertion into a Movable Hole (Y. Chen) | RA-L 2026 (arXiv Comments) | Fuses low-rate visual pose with a high-rate force-based admittance model |
| 2507.10961 | EquiContact: A Hierarchical SE(3) Vision-to-Force Equivariant Framework (J. Seo) | not confirmed ('Preparing for submission again') | Policy outputs pose commands and admittance gains; 39/40 and 40/40 on 1 mm-clearance pegs (abstract) |
| 2605.29564 | VE2VF: Vision-Enabled to Vision-Free Distillation via Real-world RL (V. Kowalski) | not confirmed | HIL real-world RL on the NIST board; 95% after about 50 min (abstract) |
| 2603.08342 | PhaForce: Phase-Scheduled Visual-Force Policy Learning (M. Wang) | not confirmed | Contact / phase predictor + slow planner + fast force corrector; 86% average (abstract) |
| 2610.18852 | ForceWAM: Decoupling Future and Response Learning from Demo and Play Data (Z. Xu) | arXiv, Oct 2026 | World model predicting video + wrench; play data adds 15-45 points (abstract) |
| 2509.19047 | ManipForce: Force-Guided Policy Learning with Frequency-Aware Representation (G. Lee) | ICRA 2026 (Crossref) | Force-guided policy learning |
| 2601.14550 | TacUMI: A Multi-Modal Universal Manipulation Interface for Contact-Rich Tasks (T. Cheng) | not confirmed | Handheld UMI with tactile + wrist F/T |
| 2604.10647 | OmniUMI: Towards Physically Grounded Robot Learning (S. Luo) | not confirmed | Handheld device with tactile, grasp force and external wrench |
| 2603.03627 | Touch2Insert: Zero-Shot Peg Insertion by Touching Intersections of Peg and Hole (M. Yajima) | ICRA 2026 (arXiv Comments) | Tactile estimation of hole pose |
| 2603.28475 | Tac2Real: GPU Visuotactile Simulation for Online RL and Zero-Shot Deployment (N. Yan) | not confirmed | Tactile sim-to-real peg insertion |
| 2503.05887 | MatchMaker: Automated Asset Generation for Robotic Assembly (Y. Wang) | ICRA 2025 (arXiv Comments) | Generates assembly asset pairs with controlled clearance for simulation |
| 2503.04538 | SRSA: Skill Retrieval and Adaptation for Robotic Assembly Tasks (Y. Guo) | not opened (search result: ICLR 2025) | Reuse of sim-trained assembly skills |
| 2104.14223 | InsertionNet - A Scalable Solution for Insertion (O. Spector) | RA-L 2021 (Crossref) | Predecessor of InsertionNet 2.0 |
| 2206.08800 | Self-supervised deep visual servoing for high precision peg-in-hole insertion (R. Haugaard) | IEEE CASE 2022 (arXiv Comments) | Learned visual servoing for in-plane alignment |
| 2011.06399 | Fast robust peg-in-hole insertion with continuous visual servoing (R. Haugaard) | not confirmed | Multi-camera learned visual servoing trained on synthetic data |
| 2409.14440 | Admittance Visuomotor Policy Learning for General-Purpose Contact-Rich Manipulations (B. Zhou) | IEEE TIE 2025 (Crossref) | Diffusion policy predicting trajectory and desired contact force, admittance execution |
| 2410.19235 | Learning Diffusion Policies from Demonstrations For Compliant Contact-rich Manipulation (M. Aburub) | IEEE/SICE SII 2026 (Crossref) | Force-conditioned diffusion policy with compliance controller, bimanual peg insertion |
| 2401.17698 | Bi-ACT: Bilateral Control-Based Imitation Learning via Action Chunking with Transformer (T. Buamanee) | IEEE AIM 2024 (arXiv Journal-ref) | First Bi-ACT paper (see ALPHA-alpha entry) |
| 2602.02142 | FD-VLA: Force-Distilled Vision-Language-Action Model (R. Zhao) | ICRA 2026 (arXiv Comments) | Force distilled into a VLA |
| 2602.12532 | CRAFT: Adapting VLA Models to Contact-rich Manipulation via Force-aware Curriculum Fine-tuning (Y. Zhang) | ICRA 2026 (Crossref) | Curriculum for force use in VLAs |
| 2604.01414 | Learning When to See and When to Feel: Adaptive Vision-Torque Fusion (J. Lei) | not confirmed | Vision-torque fusion gating |
| 2607.28596 | FA-RDP: A Frequency-Adaptive Reactive Diffusion Policy (L. Zhuo) | not confirmed | Follow-up of Reactive Diffusion Policy |
| 2610.05755 | Demonstration Calibrated Port-Hamiltonian Retuning for Manipulation Policies (Y. Yang) | not confirmed | Controller retuning from demonstrations |
| 2602.10013 | Learning Force-Regulated Robotic Manipulation with a Low-Cost Tactile-Force-Controlled Gripper (X. Kang) | not confirmed | Low-cost force-controlled gripper |
| 2606.14218 | Universal Manipulation Exoskeleton (L. Liang) | not confirmed | Exoskeleton with torque feedback for compliant policies |
| 2605.19255 | Bilateral Teleoperation with Compliant 6-DOF Pose-and-Force Sensing (Y. Feng) | not confirmed | Low-cost compliant end-effector sensor on both sides, 150 Hz bilateral control |
| 2509.19301 | Residual Off-Policy RL for Finetuning Behavior Cloning Policies (L. Ankile) | ICRA 2026 (Crossref) | Real-world residual RL on top of BC |
| 2603.09565 | ReTac-ACT: A State-Gated Vision-Tactile Fusion Transformer for Precision Assembly (M. Ruan) | not confirmed | Vision-tactile fusion for the last millimetre |

Leads seen only in search results or in the RSS 2026 table of contents (not opened; identifiers as returned by the search engine, to be checked): TouchGuide (RSS 2026, p078), Contact-Grounded Policy (RSS 2026, p005), TACTIC (RSS 2026, p060), CompliantVLA-adaptor (arXiv 2601.15541), PaCo-VLA (arXiv 2606.00515), AutoSERL (arXiv 2607.01651), Tube Diffusion Policy (arXiv 2604.23609), DexTeleop-0 (arXiv 2606.23431).

## Gaps

Statements below are limited to the papers verified above; "nobody" means "none of these papers".

1. **Sensorless closed-loop compliance has not been shown on a mm-clearance assembly task with a low-cost geared arm.**
   Minimalist Compliance Control closes an admittance loop on motor current / PWM on an ARX X5 and hobby servos, but its tasks are wiping, drawing and egg placement (force error about 1 N, tracking error about 16 mm) and it excludes stiction, backlash and non-backdrivable gears. FACTR 2 (on PiPER), NeuralActuator (SO-101) and TA-VLA (ALOHA-class) estimate external torque from current but use it only as a policy observation, a data re-weighting signal or teleoperation feedback, not inside a controller. Shan and Pham (RA-L 2024) do reach 0.1 mm pin insertion with a current-based wrench estimate under admittance control, but on a Denso industrial arm and with F/T-labelled training contacts. Yamane et al. use a DOB force estimate for bilateral control and as policy input / output on a CRANE-X7 with torque commands. An estimated-force admittance or search controller evaluated by insertion / threading success at a stated clearance on a PiPER-class arm is missing.

2. **The command-vs-actual pose gap is used as a signal, but never modelled or controlled.**
   ALOHA takes the leader position as action because force is "implicitly defined by the difference"; Mind the Gap conditions on both and predicts the command; UniReflex turns the leader-minus-follower offset into stiffness-direction labels; DexForce shifts the target by k_f * f; ACP, UMI-FT and CompVLA output a virtual target; IndustReal accumulates actions on the last command (PLAI). None of them identifies the configuration-dependent stiffness that links gap to force (Mind the Gap measures 314-3501 N/m across axes and arm extension but does not use it), predicts the actual pose from the command, or reports the gap in millimetres. For teleoperation assistance in particular, no paper applies a geometric constraint to the predicted actual pose instead of the commanded pose; Residual Copilot avoids the question by learning a residual in simulation.

3. **Assistance during the contact phase of teleoperation exists only with CAD / simulation or with hand-specified rules, and always with force sensing.**
   Residual Copilot needs simulated part models, real-to-sim tuning, object pose tracking and an F/T-based admittance arm. Stiffness Copilot needs a scene simulator for stiffness labels and a torque-controlled arm. SharedAssembly (wiggle wrench triggered by a force threshold, known assembly axis) and FOMO-Dex (per-task compliant directions and force targets) are hand-designed and use joint-torque or wrist F/T sensing. Nobody learns the contact-phase assistance (pressing, lateral search, wiggle, regrasp-and-turn) from a handful of real demonstrations, and nobody runs any of these on an arm without force sensing.

4. **No contact-rich results with camera-based bare-hand teleoperation.**
   The demonstration interfaces in the verified papers are leader-follower arms (ALOHA, FACTR, FACTR 2, Mind the Gap, Yamane, Bi-ACT, Force Policy, CompVLA, Wrench-ACT), kinesthetic teaching (ACP, CR-DAgger, DexForce), handheld devices with F/T (UMI-FT, ForceMimic), VR controllers (Comp-ACT, ForceVLA, TactAR in RDP, PHASE), glove + tracker (FOMO-Dex) and motion capture of the hand (Stiffness Copilot). Wrench-ACT reports that the interface decides the outcome (wrench policy 76.8% with bilateral data vs 28.8% with VR data). With a bare hand there is no leader arm, hence no leader-follower offset and no force channel; how force intent is conveyed or inferred in that setting is not addressed. Closest: Stiffness Copilot (hand pose input, stiffness chosen automatically) and FOMO-Dex (glove input, direction-wise admittance).

5. **Threading with a parallel gripper, from thread start through repeated regrasp-and-turn, on low-cost bimanual arms is not demonstrated.**
   FORGE threads an M16 nut on a Franka (0.69, thread orientation assumed known). Residual Copilot turns an M32 nut by three 60 deg turns on an xArm 7 with F/T. Zhang et al. (CoRL 2023) rotate an M8 bolt by 20 deg. DexScrew uses a multi-fingered hand with the nut pre-installed. The rhythmic-insertion paper repeats wrench placement with open-loop rotation and a fixed bolt. FurnitureBench / ResiP screw a scaled, 3D-printed table leg with a Franka (98% in simulation, 5-6 of 10 on the real robot). FACTR 2 includes a cap-screwing task on a bimanual PiPER (score 0.525 with estimated torque as policy input; the table does not name the metric). None covers full-size threaded furniture legs, multi-turn regrasping by a parallel gripper with a second arm supporting, or detection of thread engagement / cross-threading from estimated torque.

6. **Visual servoing and force feedback are not combined in one loop on hardware without an F/T sensor.**
   Morgan et al. combine a CAD-based tracker with passive compliance (0.25 mm, about 90 s per insertion, Barrett WAM). EasyInsert is CAD-free and closes the loop on wrist images but ends with random perturbation instead of force. VGM-VS reaches sub-millimetre alignment and leaves the contact motion open loop ("force feedback" is listed as future work). PoseInsert relies on CAD-based pose tracking and the arm's passive compliance. InsertionNet 2.0 fuses images and force but on a UR5e with built-in F/T sensing. A servo law that uses the relative part pose from vision and a current-based contact estimate together is not in these papers.

7. **Classical observers and learned estimators have not been compared by what they enable in contact.**
   FACTR 2 compares its learned model with a disturbance observer and FILIC by torque error (in contact only on the Franka; on PiPER only in free space). NeuralActuator compares with a generalised momentum observer on payload estimation; Shan and Pham compare with a momentum observer on force RMSE. No paper evaluates estimators by closed-loop task success, and no observer design in the list targets the friction, backlash and unknown inner servo loop of high-ratio geared joints (Minimalist Compliance Control and Yamane et al. both state these as limits).

8. **Controller interface on PiPER-class arms is undocumented in this literature.**
   FACTR 2 commands joint positions on PiPER; FILIC needs position + velocity + feed-forward torque ("MIT mode") on an AIRBOT Play; Yamane et al. and the Bi-ACT line need torque / current commands. Tune to Learn shows that compliant, over-damped position gains are best for imitation learning, but on a Franka whose gains can be set freely. None of the opened pages states whether PiPER's torque-command path is usable, or studies policy learning when the inner servo gains are fixed.

9. **No public contact-rich benchmark result exists for a sensorless low-cost arm.**
   The Residual Copilot environments assume an xArm 7 with wrist F/T under admittance control; the ManipulationNet peg-in-hole benchmark (0.02 mm) is reported by InsertAnything (Franka + fingertip force) and Wrench-ACT (UR5e + F/T); NIST-board results come from Franka / UR arms. Results on low-cost arms (Mind the Gap, FACTR 2, TA-VLA, VT-Refine, PoseInsert) use each group's own tasks, mostly without stated clearances.

## Items that could not be fully verified

- HIL-SERL: venue taken from the Crossref record (Science Robotics landing page returned HTTP 403); the arXiv HTML does not name the robot model.
- A Unified Framework for Probabilistic ... Virtual Fixtures (T-RO 2026): only the first part of the arXiv HTML was read; user-study numbers and the insertion-axis experiment were not read.
- TacSL: abstract only.
- Seminal works (Hogan, Whitney, Raibert and Craig, De Luca et al., Chaumette and Hutchinson, Chhatpar and Branicky): publisher pages blocked automated access; title, venue and abstract were read from the Crossref / OpenAlex records. Johannink et al.: arXiv abstract page.
- Comp-ACT: the peg-hole tolerance value in the HTML could not be read reliably.
- Residual Copilot: user-study success rates and times are only in a figure; the text gives "up to 30%" for nut threading.
- Venue not confirmed (listed as arXiv preprints): FACTR 2, Residual Copilot, SharedAssembly, InsertAnything, UniReflex, FOMO-Dex, Wrench-ACT, VGM-VS, Zero Wrench Control (DOB), PoseInsert.
- The arXiv API (export.arxiv.org) returned HTTP 429 throughout, so bulk keyword sweeps were replaced by web search plus direct abstract-page fetches; coverage of arXiv Oct - Dec 2026 therefore depends on what the search engine had indexed (latest items found: ForceWAM and FOMO-Dex, both October 2026; TDC v2 and CompVLA v2, October / November 2026).
