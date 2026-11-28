# Project evidence: what has gone wrong and what has worked in camera-based bimanual PiPER teleoperation (quantified problem inventory)

Scope: only local repository files (`/home/user/woo/piper_teleop_ws/piper_teleop`, branch `research/dual-piper-precision`, HEAD 880da59), its 24 real-robot CSV logs, 26 recorded demo episodes, 3 RGB-D recordings, figures, and the earlier report / research notes. Nothing was modified; no camera, CAN or robot program was run. Written 2026-11-28.

**Tags.** **[measured from log]** = computed by me from CSV / npz / jpg with the scripts in the Appendix; **[stated in commit/doc]** = written in a commit message, README, doc, source comment, test name or report (file and line given); **[inference]** = my reasoning from cited facts. Abbreviation in tables: (M) = measured from log.

**Conventions.** All CSV logs are in `teleop_logs/` and named `teleop_20261127_HHMMSS_{left,right}_piper.csv`; below they are referred to by `HHMMSS L/R`. Row numbers are CSV line numbers (header = line 1). "@+N s" = seconds after the file's first row. All 24 logs are dated **2026-11-27** (none on 26 or 28 Nov) [measured from log]. "Engaged" = `engaged == 1`. Joint error = |`qN_deg` − `fbN_deg`| (command − measured). TCP = `piper_kin.fk(deg2rad(fb), 0.13)`; tool pitch = asin(−R[2,2]) (0° horizontal, 90° pointing straight down). `warn` is a sticky field (it persists until overwritten; `teleop.py:663-670, 1172`), so warning shares are computed over engaged rows only.

---

## 1. Timeline of capability: per-session statistics and the software state each session ran

### Takeaway
Fourteen robot sessions (24 arm-files) on 27 Nov 2026 between 01:58 and 21:29 give 2 572 s (42.9 min) of engaged teleoperation summed over arm-files, in 68 engagement segments; three sessions never engaged. Every session ran an *uncommitted* working tree that the next commit later recorded, so the exact code of each run is not recoverable from git. Capability grew from free-space following (01:58) → continuous closed-gripper rotation in free air (16:39) → ~4 turns of a pre-inserted leg (20:20) → a first, unsuccessful bimanual pick-and-insert attempt with vertical tools (21:20).

### Cited Findings

**Commit times and session → code mapping**
- Commit times (`git log --date=iso`): 61bc593 02:10:46, 534e248 16:47:34, 96d9871 20:50:49, 880da59 21:37:53 (+0900) [stated in commit/doc].
- CSV schema dates the code: `hand_open, grip_cmd, regrasp, turned_deg` first appear in 163943 R (features committed in 534e248); `yield1..5_deg` first appear in 200433 R (committed in 96d9871); "desk edge" rejections first appear in 212055 (committed in 880da59) [measured from log].
- An engage-refusal message seen in 184052 ("지금 자세가 안전 범위 밖 (gripper near base) 이라 시작 불가", 310 rows per arm) does not exist in any commit (`git log -S` finds the phrase only in run_policy.py) and the current code prints the older "접힌 자세에서는 시작 불가" for the same condition (`teleop.py:573-575`), i.e. a working-tree change was lost [measured from log + stated in commit/doc; loss = inference].

| Code state | Sessions | Evidence |
|---|---|---|
| A: pre-61bc593 tree | 015819 L | 61bc593: "왼팔 손 추종 1 회 (기록 91 초)" = this file (91.1 s) [stated in commit/doc + measured from log]. Joint-error message lacks "미는 힘 풂" ⇒ release-on-jam not yet active [measured from log] |
| B: 61bc593 | 021153 L+R, 021502 L+R | after 02:10; first dual-arm runs; message "… 추종 해제, 미는 힘 풂" present [measured from log] |
| C: tree before 534e248, MediaPipe hands, thumb–index grip | 154842 R | no `hand_open` column; `twist_extra_deg` −287.6…+150.0 ⇒ continuous twist already on [measured from log]; WiLoR comparison recordings were made later (16:25–16:27) [measured from log, `rgbd_20261127_1625*/meta.json`] ⇒ MediaPipe [inference] |
| D: 534e248 tree (WiLoR, five-finger grip, hold-twist, auto-regrasp) | 163943 R | the run cited by 534e248 and README:87 [stated in commit/doc] |
| E: tree between 534e248 and 96d9871 | 171444 L+R, 184052 L+R, 184604 L+R, 190410 L+R, 192909 R, 193604 R | no yield columns [measured from log]; screw_only demo recording starts 19:29 (`demos/screw_only/episode_000000/meta.json` saved_at 19:29:38) |
| F: 96d9871 tree (yield, ready-pitch, split gripper collision model, furniture desk lowered 12 cm) | 200433 R, 201556 R | 96d9871: "가구 책상을 12 cm 낮춘 뒤의 32 분 실행" = 201556 (1 949.9 s) [stated in commit/doc + measured from log] |
| G: 880da59 tree (desk-edge check, table-z −0.08, ready-pitch 90, wrist-camera window; `--rot pitch` never run) | 211839 R, 212055 L+R, 212938 L+R | 880da59: "--ready-pitch 90 + --table-z -0.08 + --desk-edge 0.15 로 양팔 실행 1 회 … '안 됨'" = 212055 [stated in commit/doc + measured from log] |

**Per-file table [measured from log]** — dur = last − first t; eng = Σdt over engaged rows (number of segments); fps = rows/s over the file / 1÷median dt over engaged rows; hv = hand_valid % of engaged rows; jerr = per-joint |q−fb| over engaged rows (deg, J1…J6); cam = `cam_age_ms` median / p95.

| File | code | dur s | eng s (n) | fps all / eng | hv eng % | jerr median J1–J6 | jerr p95 J1–J6 | jerr max (joint) | % eng rows any joint >5° | cam ms |
|---|---|---|---|---|---|---|---|---|---|---|
| 015819 L | A | 91.1 | 20.9 (3) | 23.6 / 20.8 | 94.7 | .62 2.26 2.15 .56 1.58 2.06 | 1.4 5.4 4.6 3.6 21.0 4.8 | 21.0 (J5) | 43.3 | 88.5/107.5 |
| 021153 L | B | 168.9 | 61.6 (3) | 19.7 / 17.9 | 97.9 | .42 .42 .46 .42 .93 .50 | 1.2 1.4 1.5 1.6 3.3 5.5 | 7.1 (J5/J6) | 7.7 | 92.0/108.8 |
| 021153 R | B | 168.9 | 73.3 (3) | 19.7 / 17.5 | 99.8 | .19 .16 .39 .65 .57 .68 | 1.5 1.7 1.3 2.9 1.7 5.2 | 23.2 (J5) | 7.6 | 94.4/113.6 |
| 021502 L | B | 243.3 | 100.1 (5) | 19.6 / 16.4 | 97.1 | .41 .57 .58 .57 .56 1.16 | 2.2 3.0 3.6 3.2 3.2 6.0 | 6.9 (J6) | 19.4 | 90.8/111.2 |
| 021502 R | B | 243.3 | 110.3 (5) | 19.6 / 16.7 | 99.5 | .41 .38 .54 .70 .51 .63 | 2.5 1.8 2.0 4.7 3.6 6.1 | 10.5 (J4) | 15.2 | 93.3/119.2 |
| 154842 R | C | 191.5 | 119.8 (2) | 20.0 / 19.2 | 95.6 | .33 .49 .52 .40 .50 1.24 | 3.3 2.2 3.1 2.4 2.8 8.3 | 10.0 (J6) | 23.9 | 94.7/112.1 |
| 163943 R | D | 276.1 | 215.5 (2) | 18.9 / 17.9 | 99.7 | .45 .68 .56 .18 .62 1.06 | 1.8 3.6 4.2 2.1 5.2 8.3 | 9.8 (J6) | 27.7 | 100.5/126.7 |
| 171444 L/R | E | 47.2 | 0 (0) | 18.7 / – | – | – | – | – | – | 97.3/123.5 |
| 184052 L | E | 155.2 | 38.6 (2) | 21.7 / 16.4 | 97.1 | .42 .57 .64 .04 .77 .94 | 3.7 3.4 4.0 3.4 7.6 6.2 | 19.3 (J5) | 18.7 | 82.4/125.7 |
| 184052 R | E | 155.2 | 56.9 (2) | 21.7 / 16.4 | 99.9 | .40 .82 .62 .04 1.19 .84 | 2.3 6.6 4.2 5.0 5.8 7.2 | 11.9 (J6) | 31.6 | 82.5/128.0 |
| 184604 L | E | 154.9 | 113.0 (2) | 18.5 / 15.9 | 99.3 | .35 .32 .42 .35 .67 .57 | 1.9 2.6 2.1 1.6 5.3 4.8 | 9.6 (J6) | 10.6 | 99.0/126.6 |
| 184604 R | E | 154.9 | 113.0 (2) | 18.5 / 15.9 | 99.9 | .34 .33 .59 .05 .93 .78 | 1.8 2.3 2.0 2.3 3.5 5.5 | 12.6 (J4) | 8.7 | 100.5/127.8 |
| 190410 L | E | 159.6 | 133.0 (1) | 16.3 / 15.2 | 98.7 | .41 .51 .60 .35 1.04 1.22 | 1.7 3.0 3.5 2.8 8.6 6.2 | 17.4 (J5) | 28.5 | 105.1/128.7 |
| 190410 R | E | 159.6 | 136.6 (1) | 16.3 / 15.2 | 99.9 | .22 .28 .33 .41 .65 1.48 | 1.6 2.9 2.6 2.8 4.4 8.6 | 12.0 (J5) | 31.9 | 107.7/131.1 |
| 192909 R | E | 100.2 | 39.5 (3) | 20.9 / 17.5 | 88.6 | .36 .41 .30 .26 .43 5.28 | 1.1 1.0 1.1 4.3 1.6 9.0 | 9.6 (J6) | 50.6 | 91.0/120.4 |
| 193604 R | E | 142.6 | 115.4 (2) | 17.7 / 16.9 | 90.1 | .40 .40 .37 .19 .81 1.57 | 1.1 1.8 2.3 1.7 3.0 9.1 | 10.1 (J6) | 35.1 | 103.4/132.9 |
| 200433 R | F | 122.3 | 86.7 (3) | 19.0 / 17.9 | 98.1 | .47 .84 1.11 .60 1.20 .99 | 1.6 3.1 4.6 2.0 5.6 5.3 | 9.2 (J6) | 16.6 | 99.0/122.3 |
| 201556 R | F | 1949.9 | 429.2 (9) | 25.2 / 17.2 | 99.9 | .35 .41 .40 .86 .88 1.81 | 1.2 2.6 2.3 3.1 5.5 9.0 | 14.7 (J5) | 32.1 | 58.5/115.9 |
| 211839 R | G | 7.4 | 0 (0) | 21.7 / – | – | – | – | – | – | 86.4/115.2 |
| 212055 L | G | 396.4 | 197.8 (9) | 16.1 / 12.7 | 96.5 | .32 .35 .34 .34 .50 .47 | 1.8 2.9 2.4 1.6 3.9 3.5 | 12.5 (J4) | 7.4 | 102.9/134.8 |
| 212055 R | G | 396.4 | 200.9 (9) | 16.1 / 12.7 | 97.2 | .28 .38 .42 .02 .50 .53 | 1.4 2.7 2.8 .6 3.2 3.8 | 8.1 (J5) | 4.1 | 104.2/138.8 |
| 212938 L/R | G | 11.9 | 0 (0) | 26.3 / – | – (hv 0 % of all rows) | – | – | – | – | 78.1/94.0 |

Notes on the table [measured from log]:
- J6 has the largest median joint error in most later sessions (e.g. 192909 R 5.28°, 201556 R 1.81°, p95 8.3–9.1°) — consistent with continuous-rotation commands that lead the measured joint.
- 201556 R: engaged only 22 % of its 32.5 min; one idle stretch from 20:21:25 to 20:38:55 (rows ≈5728–34359, ~17.5 min) with hand_valid 5.3 % of idle rows [measured from log]. What happened in that gap is not documented [gap].
- No feedback stalls: in no file did all six `fb` values stay identical for ≥0.5 s while the command moved >2°, and there are no NaN feedback rows [measured from log] ⇒ no CAN dropout during any logged run.
- Start-up anomaly: first row of 154842 R and 171444 L has q_cmd J2 = −2.17 / −1.73°, J3 = +1.51 / +1.83° (outside the software limits J2 ≥ 0, J3 ≤ 0 of `piper_kin.py:27-28`) while fb is −0.43 / −0.23°, +0.59 / +0.28° [measured from log]. Cause unknown [gap].

**Warnings while engaged, % of engaged rows [measured from log]** (rows where the hand is lost or the fingers are moving keep the previous frame's warning, so shares are slight over-counts)

| File | other-arm reject | below-table reject | desk-edge reject | workspace cut (dir) | tool-direction limit | reach limit (IK 20–40 mm) | unreachable reject (>40 mm) | base keep-out reject |
|---|---|---|---|---|---|---|---|---|
| 015819 L | – | 20.2 | – | – | 4.4 | – | – | – |
| 021153 L | 26.0 | – | – | bottom 0.2 | 5.2 | 2.1 | – | – |
| 021153 R | 38.1 | – | – | bottom 0.2 | 0.9 | 3.9 | – | – |
| 021502 L | – | 1.9 | – | bottom 11.6, front 1.3 | 11.9 | 0.8 | 5.0 | – |
| 021502 R | – | 15.5 | – | front 0.2 | 18.1 | 14.1 | 1.4 | – |
| 154842 R | – | – | – | front 5.3, back 3.2 | 6.7 | 3.0 | – | – |
| 163943 R | – | 2.9 | – | bottom 1.6, front 1.3 | 9.5 | 0.3 | 0.3 | 1.1 |
| 184052 L | 19.3 | – | – | front 9.5 | 2.7 | – | – | – |
| 184052 R | 26.5 | – | – | – | 11.3 | – | – | – |
| 184604 L | 24.7 | – | – | bottom 0.3, back 0.1 | 4.2 | – | – | – |
| 184604 R | 27.8 | – | – | front 0.1 | 0.7 | – | – | – |
| 190410 L | – | – | – | front 2.8 | 5.3 | – | – | 0.1 |
| 190410 R | – | – | – | front 1.4 | 5.1 | – | – | – |
| 192909 R | – | – | – | – | – | – | – | – |
| 193604 R | – | – | – | front 2.1 | 0.6 | – | – | – |
| 200433 R | – | – | – | front 4.7, top 0.9 | 11.4 | – | – | – |
| 201556 R | – | 0.4 | – | bottom 0.4 | 2.4 | – | 1.0 | – |
| 212055 L | 7.4 | 2.9 | 3.5 | bottom 1.1, front 0.2 | 2.0 | – | 0.1 | – |
| 212055 R | 8.7 | 5.3 | 0.4 | bottom 3.6 | 6.0 | – | 0.1 | – |

**Disengagement causes, 68 arm-segments [measured from log]** (automatic disengages write a reason into `warn` on the next row; SPACE/1/2 do not, so a stale/other message ⇒ key press)
- operator key (SPACE / 1 / 2): **51**;
- automatic "tracking lost > 1 s" (`추적 끊김 → 추종 해제`, `LOST_DISENGAGE_SEC = 1.0`, `teleop.py:216`): **12** — 015819 L (row 601, "no depth at palm"), 021153 L (row 842), 021502 L (row 1262), 154842 R ×2 (rows 1022, 3398), 184052 L (row 2318), 192909 R (row 645), 193604 R ×2 (rows 616; 2460 "depth jump rejected"), 212055 L ×1, R ×2;
- automatic "joint error > 15° for > 0.5 s" (`관절 오차`, `teleop.py:217-218`): **5** — 015819 L ×2 (21°, rows 812, 907), 021153 R (21°, row 1352), 184052 L (19°, row 993), 190410 L (17°, row 2158);
- motor-driver fault: 0; "tight" (다 조여짐) stop: **0 rows in all 24 logs**.

**Workspace actually used, measured TCP over engaged rows [measured from log]**

| File | x min–max m | y min–max m | z min–max (p5–p95) m | tool pitch min / median / max ° |
|---|---|---|---|---|
| 015819 L | 0.296–0.558 | −0.151–0.035 | 0.175–0.413 | 17.1 / 40.8 / 47.3 |
| 021153 L | 0.193–0.380 | −0.167–0.022 | 0.060–0.248 | 41.1 / 58.9 / 69.0 |
| 021153 R | 0.290–0.501 | −0.026–0.211 | 0.046–0.252 | 14.1 / 43.0 / 47.5 |
| 021502 L | 0.225–0.546 | −0.078–0.231 | 0.045–0.377 | 33.9 / 68.7 / 90.0 |
| 021502 R | 0.165–0.435 | −0.082–0.117 | 0.051–0.402 | 19.9 / 49.2 / 70.8 |
| 154842 R | 0.188–0.552 | −0.092–0.280 | 0.093–0.354 | 33.6 / 54.6 / 60.7 |
| 163943 R | 0.122–0.571 | −0.096–0.394 | 0.038–0.392 | 37.7 / 58.9 / 74.8 |
| 184052 L | 0.296–0.567 | −0.244–0.061 | 0.179–0.322 | −12.1 / 0.8 / 22.3 |
| 184052 R | 0.333–0.547 | −0.020–0.305 | 0.157–0.355 | −13.7 / −0.1 / 2.1 |
| 184604 L | 0.181–0.427 | −0.266–0.170 | 0.110–0.328 | 31.5 / 45.7 / 66.6 |
| 184604 R | 0.236–0.542 | −0.113–0.193 | 0.103–0.336 | 38.9 / 45.7 / 55.1 |
| 190410 L | 0.207–0.552 | −0.222–0.060 | 0.108–0.395 | 28.1 / 47.0 / 59.3 |
| 190410 R | 0.222–0.551 | −0.032–0.294 | 0.122–0.332 | 35.9 / 45.5 / 62.8 |
| 192909 R | 0.296–0.349 | −0.018–0.052 | 0.249–0.375 | 43.0 / 46.2 / 48.2 |
| 193604 R | 0.247–0.550 | −0.089–0.136 | 0.240–0.430 | 35.2 / 41.3 / 52.5 |
| 200433 R | 0.265–0.551 | −0.060–0.151 | 0.262–0.549 | 8.4 / 27.8 / 43.0 |
| 201556 R | 0.118–0.384 | 0.002–0.282 | 0.048–0.351 (0.090–0.141) | 44.0 / **84.1** (p5 65.0) / 90.0 |
| 212055 L | 0.212–0.552 | −0.175–0.194 | **−0.087**–0.320 | 44.9 / 66.3 / 90.0 |
| 212055 R | 0.154–0.537 | −0.093–0.259 | **−0.088**–0.280 | 42.7 / 88.9 / 90.0 |

- Horizontal-tool episode (17:14–18:43): in 171444 both arms were commanded to [0, 51.5, −14.2, 0, −32.3, 0]° (TCP (0.299, 0, 0.253) m, pitch 0°, same TCP as the default READY); `pose_problem()` of the current code returns "gripper near base" for this pose, and the log shows 610 rows (~32 s) of engage refusals and zero engagement [measured from log + my evaluation of `teleop.pose_problem`]. In 184052 both arms did engage with pitch ≈ 0° (median 0.8° L, −0.1° R), and J5 was measured at −74.8 / −74.9° while commanded at the −70° limit (331 / 319 rows beyond the software limit) [measured from log]. The 3° margin in `adapt_tool_pitch` is documented to have prevented "다리를 수평으로 들고 돌리기" (`teleop.py:368-369`) [stated in commit/doc].

**Closed-gripper rotation, regrasps, yield [measured from log]** — `turned_deg` = commanded continuous rotation accumulated in the current engagement (resets at engage); "J6 net closed" = Σ ΔJ6_fb over consecutive rows with `grip_cmd` < 0.35 and no regrasp phase (signed, measured).

| File | Σ turned (Σ of per-segment max) ° | largest segment ° | J6 measured net while closed ° | regrasps started / completed | median regrasp cycle s | time in regrasp % eng | grip closed % eng | yield max abs J1…J5 ° | eng rows with yield >1° % |
|---|---|---|---|---|---|---|---|---|---|
| 154842 R (C) | n/a (`twist_extra` −287.6…+150.0) | – | – | – | – | – | – | – | – |
| 163943 R (D) | 891.1 | 891 (seg 1, 139.9 s, rows 248–2696) | −330, −38 (travel 1 412, 231) | 10 / 10 | 3.12 | 13.3 | 63.6 | – | – |
| 184052 R | 38.4 | 38 | +97 | 0 | – | 0 | 20.7 | – | – |
| 190410 L | 93.8 | 94 | −159 | 1 / 1 | 3.18 | 2.4 | 57.5 | – | – |
| 190410 R | 1 061.2 | 1 061 (136.5 s) | −1 042 | 7 / 7 | 3.15 | 16.1 | 46.1 | – | – |
| 192909 R | 642.6 | 643 (30.8 s) | −663 | 5 / 5 | 3.11 | 39.4 | 87.0 | – | – |
| 193604 R | 1 434.9 | 1 435 (93.0 s) | +1 311 | 9 / 9 | 3.15 | 24.2 | 69.0 | – | – |
| 200433 R (F) | 4.2 | 3 | +143 | 0 | – | 0 | 39.9 | 0.31 2.07 2.71 0.26 7.63 | 35.5 |
| 201556 R (F) | 3 521.3 | **1 514** (20:20:03, 82.5 s, rows 4318–5727) | **+3 345** over 9 segments (+1 393 in the 1 514° segment) | **29 / 28** | 3.14 | 20.5 | 79.1 | 1.12 3.46 1.99 **10.01 12.00** | 58.9 |
| 212055 L / R (G) | 0 / 0 | – | −3 / −27 | 0 | – | 0 | 7.5 / 39.4 | 0.01 0.59 0.60 0.44 2.39 / 0.55 2.05 0.88 0.00 5.98 | 3.5 / 19.5 |

- Pooled over 61 regrasps: median cycle 3.14 s (range 0.71–3.21 s); J6 rewind per regrasp median magnitude 140–147° (REGRASP_STROKE_DEG = 150°, `teleop.py:151`) [measured from log + stated in commit/doc].
- Commit 96d9871 numbers reproduced: tool-pitch median 84.1° (stated 84); "누적 1514 deg" = the single largest segment, not the run total (3 521° commanded / 3 345° measured J6); "자동 다시 잡기 29 회" = 29 starts, 28 completed; yield J4 10.01° / J5 12.00° (= YIELD_MAX_DEG 12°, `teleop.py:166`) [measured from log vs stated in commit/doc].
- Commit 534e248 / README:87 numbers reproduced for 163943: hand-valid 99.7 %, 891°, 10 regrasps. README says "276 s 중 추종 200 s"; measured engaged Σdt = 215.5 s (139.9 + 75.5 s) [measured from log vs stated in commit/doc]. That run was "허공 시험 … 다리를 쥐고 조인 적은 아직 없다" (README:87) [stated in commit/doc].
- Commit 96d9871's "양팔 기록에서 프레임의 18 % 가 'other arm' 으로 거부": the pooled share over engaged rows of the three pre-change dual sessions is 2 066 / 7 452 = 27.7 %; over all rows 3 710 / 19 154 = 19.4 %; over all rows of 184052+184604 only 2 155 / 12 494 = 17.2 % [measured from log]. The commit's denominator is not documented [gap].
- Gain column: position scale was 1.0 in every engaged row except 021502 (precision mode `p`, gain 0.20, L 252 rows, R 426 rows); 0.40 values are the reset value written at re-anchor (`teleop.py:632`) [measured from log + stated in commit/doc]. ⇒ precision mode, `[`/`]` scaling and relative-fine mode were essentially unused in real runs [inference].
- `mapping` column = "camera" in all 24 files [measured from log].

### Inferences
- [inference] The capability curve is driven more by changes in *task set-up* (desk height, pre-inserted leg, ready pose) than by perception changes: hand-valid while engaged was already 94.7–99.8 % before WiLoR.
- [inference] Because each run used an uncommitted tree and CLI arguments are not logged, no session can be re-run exactly; this is a reproducibility problem for a paper.

### Gaps
- CLI arguments per run (`--base-sep`, `--table-z`, `--ready-pitch`, `--rot`, `--no-arm-collision`, `--no-yield`, `--engage-delay`) are not in the CSV; e.g. 021502 and 190410 (dual-arm) show zero "other arm" rejections although 190410 reached a measured TCP–TCP distance of 0.077 m (assuming base separation 0.35 m) — whether collision checking was off cannot be determined.
- What happened during the 17.5-min idle gap in 201556 is not recorded.

---

## 2. Measured effect of each change, and strength of evidence

### Takeaway
Only the WiLoR-vs-MediaPipe change has a controlled offline comparison (2 recordings × 40 s, 1 operator, no ground truth). Every other change (five-finger gripper, hold-twist + auto-regrasp, yield, split collision model, ready-pitch / lower desk, release-on-jam) is supported only by "the mechanism activated in a later session", with task and set-up confounded; there is no A/B run (e.g. no `--no-yield`, no `--no-auto-regrasp`, no single-capsule control) and N = 1 operator.

### Cited Findings

**(a) WiLoR vs MediaPipe hand estimation** — evidence: moderate (offline), weak (on robot)
- Offline, same video through both models (`teleop_logs/rgbd_20261127_162556_hand_test`: 834 frames / 40.0 s, camera pitch +4.4°; `…_162654_hand_test_top`: 815 frames / 39.9 s, pitch −7.2°): orientation flips >90° between frames MediaPipe 16 / 4 vs WiLoR 0 / 0; left/right label switches 14 / 11 vs 0 / 2; >30° jumps 7.4 % / 3.6 % vs 0.6 % / 2.2 %; ~23 ms per frame for both on RTX 5090 (`hand_wilor.py:4-8`, commit 534e248, README:81) [stated in commit/doc]. The figure `teleop_logs/wrist_check/hand_estimator_comparison.png` shows MediaPipe roll estimates scattering between ±180° and a lower, noisier fist openness (≈0.45–0.55) than WiLoR (≈0.60–0.70) [stated in commit/doc, figure].
- Those two recordings were captured at 20.8 and 20.4 fps (not 30), camera frame number step mean 1.44–1.46 ⇒ ~30 % of camera frames skipped [measured from log, `frames.csv`].
- In the robot logs (uncontrolled; different tasks), frame-to-frame change of the logged (already filtered and jump-rejected) hand orientation while engaged: MediaPipe-era files (015819 L, 021153 L/R, 021502 L/R, 154842 R) >90° in 58 of 8 176 pairs (7.09 per 1 000; 7.16 per engaged minute), >30° 1.14 %; WiLoR-era files (163943 R … 212055 R, 13 files) >90° in 43 of 28 627 pairs (1.50 per 1 000; 1.38 per minute), >30° 0.31 % [measured from log].
- Hand-valid while engaged did not improve: MediaPipe era 94.7–99.8 %; WiLoR era 88.6–99.9 % (lowest 192909 R 88.6 %, 193604 R 90.1 %) [measured from log].
- Loop rate while engaged: single-arm MediaPipe 19.2–20.8 Hz (015819, 154842) vs single-arm WiLoR 16.9–17.9 Hz (163943, 192909, 193604, 200433, 201556) [measured from log] — slower, despite equal per-frame inference time offline (other features such as wrist-camera capture for demo recording were added at the same time) [inference].
- Unverified per 534e248: "왼손의 WiLoR 처리" [stated in commit/doc]; later dual-arm runs did process the left hand with 96.5–99.3 % hand-valid while engaged (184052 L, 184604 L, 190410 L, 212055 L) [measured from log].
- Earlier MediaPipe evidence: 219 orientation jumps >35° and 53 re-anchors in 85 s (both hands) on `rgbd_20261126_030157`; palm-normal jitter 8.4° vs forearm 0.9° when still (`docs/BASELINE_ANALYSIS_KR.md:266-285`) [stated in commit/doc].

**(b) Five-finger proportional gripper (`--grip hand`)** — evidence: weak
- Motivation: thumb–index ratio "문턱 근처에서 흔들려 그리퍼가 계속 바뀌었음" (534e248) [stated in commit/doc]; on 26 Nov the thumb–index ratio ranged 0.08–1.39 and crossed both thresholds (`docs/BASELINE_ANALYSIS_KR.md:231`) [stated in commit/doc].
- Measured gripper opening crossing 35 mm, per engaged minute: thumb–index era 3.3–22.5 (015819 5.7, 021153 6.8/3.3, 021502 16.8/7.6, 154842 22.5); five-finger era 6.2–27.3 (163943 14.5, 184604 16.5/10.1, 192909 27.3, 193604 25.0, 201556 17.2, 212055 6.4/7.8) [measured from log]. Not comparable: the later counts include 2 toggles per automatic regrasp (e.g. 201556: 58 of ~123 toggles) [inference].
- `hand_open` p5–p95 spans 0.0–1.0 in every five-finger session except 201556 (0–0.79) and 212055 L (0.16–1.0) [measured from log] ⇒ the full range is used.

**(c) Continuous closed-gripper twist + automatic regrasp** — evidence: moderate that the mechanism produces multi-turn rotation; no evidence that the leg advanced
- Produced 891° in free air (163943), 1 061° (190410 R), 643° (192909), 1 435° (193604) and 3 521° in 201556 (largest single engagement 1 514° ≈ 4.2 turns in 82.5 s) [measured from log]; measured J6 follows the command (1 393° measured vs 1 514° commanded in that segment) [measured from log].
- 61 automatic regrasps, all but one completed, median 3.14 s per cycle, consuming 13–39 % of engaged time in screwing sessions [measured from log].
- Was something in the gripper while it turned? In the screw_only demos, rows with gripper command closed (<0.35) and *measured* opening >0.2 (>14 mm) are "holding"; the measured opening while holding has median 27.1–34.1 mm per episode, matching the 23–38 mm leg diameter (README:168) [measured from log + stated in commit/doc]. Holding share of closed rows: 97–98 % in episodes 011, 012, 014, 015 (201556) but 67–75 % in 002/004 and 4 % in 007 [measured from log]. J6 net rotation while holding: +3 228° summed over the 201556 episodes 008–016 (+1 310° in ep 012, +1 014° in ep 015) vs +18° while closed on nothing; in ep 004 (19:38) +767° holding vs +520° closed-empty, i.e. ~40 % of that episode's turning was done with an empty gripper (missed grasps) [measured from log].
- Direction: net J6 rotation while closed was negative in 163943, 190410 R and 192909 but positive in 193604 and every 201556 segment [measured from log]. With the tool pointing down (pitch ≈ 84–90° in 201556), positive J6 is clockwise seen from above, i.e. the tightening sense for a right-hand thread [inference]; which earlier runs tightened vs loosened is not recorded [gap].
- "다 조여짐" (tight) detection never triggered in any log (0 rows) [measured from log]; 96d9871 lists it as unverified [stated in commit/doc].
- Test: `tests/test_auto_regrasp.py::test_holding_a_twist_with_closed_gripper_turns_more_than_three_revolutions` (simulated arm) [stated in commit/doc].

**(d) Yield ("닿으면 물러지기")** — evidence: weak (mechanism active; effect not isolated)
- Active in 200433, 201556, 212055: max |yield| J5 7.63° / 12.00° / 2.39–5.98°, J4 up to 10.01° (201556); engaged rows with any yield >1°: 35.5 % (200433), 58.9 % (201556), 3.5 % / 19.5 % (212055 L/R) [measured from log]. J4/J5 hit the 12° cap ⇒ the limit, not the contact, bounded the correction [inference].
- In 201556, measured J5 exceeded the +70° software limit in 869 rows (max 75.7°) while the command is clipped to 70° [measured from log] ⇒ external push beyond what yield can follow [inference].
- No joint-error disengage occurred in 200433/201556 (0 of 12 segments) vs 5 of 56 segments before [measured from log] — confounded by set-up (desk lowered, vertical tool) [inference].
- Explicitly not done: "yield 를 켠 것과 끈 것의 비교" (96d9871) [stated in commit/doc]. The design intent is to replace the operator's left hand that aligned the top (`teleop.py:161`) [stated in commit/doc]; whether it did so is untested.

**(e) Split gripper collision model (body r = 75 mm + fingers 10 cm, r = 45 mm)** — evidence: weak/confounded
- Before: other-arm rejections 19.3–38.1 % of engaged rows in 021153, 184052, 184604 [measured from log]. Assuming the 0.35 m base separation of the task description, rejections in 184604 occurred at measured TCP–TCP distance median 0.191 m (min 0.180 m), matching the "그때 TCP 간 0.18 m" note (`collision.py:18-19`) [measured from log + stated in commit/doc].
- After (212055, vertical tools, different task): 7.4 % / 8.7 %; rejections at median 0.196 m (min 0.121 m); minimum TCP–TCP distance reached 0.121 m vs 0.133–0.190 m before [measured from log, same base-separation assumption].
- FINGER_LEN 0.10 m is "사용자가 잰 대략값" (`collision.py:20`) [stated in commit/doc].

**(f) Ready-pitch + lowered furniture desk + negative table-z** — evidence: moderate for "steeper tool achieved"; negative for task success
- Tool pitch median rose from 27.8–68.7° (all sessions up to 200433) to 84.1° in 201556 after the furniture desk was lowered 12 cm, with TCP z p5–p95 0.090–0.141 m; tool-direction-limit warnings fell from 11.4 % (200433) to 2.4 % (201556) of engaged rows [measured from log + stated in commit/doc].
- PiPER can hold a vertical tool only at TCP z ≲ 0.10 m (J5 ±70°) (`docs/BASELINE_ANALYSIS_KR.md:249-257`; 96d9871) [stated in commit/doc].
- 212055 (ready-pitch 90, table-z −0.08, desk-edge 0.15): TCP reached z = −0.088 m, right-arm pitch median 88.9°, but new rejection types appeared — below-table 2.9 / 5.3 %, desk-edge 3.5 / 0.4 % of engaged rows — and 9 short segments (3.9–50.7 s) ended mostly by key [measured from log]. Verdict "안 됨: 툴 각도가 고정이라 집기와 끼우기를 같이 할 수 없었음" (880da59) [stated in commit/doc]. The ready-pose search took 35 s before being cut to 2 s (880da59, `teleop.py:341`) [stated in commit/doc].

**(g) Release-on-jam (61bc593)** — evidence: good (before/after in logs)
- Before (015819 L): after the joint-error disengage the 21° J5 offset stayed — 1 330 idle rows carry the joint-error warning, idle |q−fb| max 21.2°, 783 idle rows >5° [measured from log]; "J5 가 가구에 걸려 21 deg 밀린 채 50 초 넘게 유지" (61bc593) [stated in commit/doc].
- After: in 190410 L the command was set to the measured pose in the first row after disengage (row 2158: q = fb = [−22.4, 85.2, −68.2, 8.5, 16.4, −8.2]) and the residual error decayed within ~1 s [measured from log]. 61bc593 still lists it as "실제 로봇 추종에서 아직 미확인" — later logs verify it [measured from log].

**(h) Start countdown, auto-record, sounds (61bc593)**
- 3-s countdown exists "키보드를 누르느라 뻗은 손이 기준이 되지 않게" (`teleop.py:213-214`) [stated in commit/doc]; countdown events are not logged [gap]. With 46 key-initiated engagement starts over the day (simultaneous dual-arm starts counted once) the countdown alone cost ≈2.3 min [measured from log ×3 s, inference].
- Auto-record was introduced because "c 키를 잊거나 키가 안 먹어 기록이 없던 일: 2026-11-27" (`teleop.py:2026`) [stated in commit/doc]; since then every robot run has a CSV, including non-engaged runs 171444, 211839, 212938 [measured from log].

**(i) `--rot pitch` and wrist-camera window (880da59)** — no evidence: pitch mode "실제 로봇에서 한 번도 실행하지 않음" [stated in commit/doc]; the wrist window ran only in 212055 (engaged fps 12.7 Hz, the lowest of the day) [measured from log].

### Inferences
- [inference] For a paper, the WiLoR result can be stated as an offline estimator comparison; claims about the robot-level effect of any other mechanism currently rest on single, confounded sessions.
- [inference] The yield cap (12°) and J5 ±70° limit interact: in the configuration where yield is most needed (vertical tool, J5 near +70°), J5 has no headroom in the push direction.

### Gaps
- No A/B (`--no-yield`, `--no-auto-regrasp`, MediaPipe vs WiLoR on the robot, old vs new collision model, with/without wrist view), no repeated trials, one operator.
- No ground truth for hand pose, TCP, leg rotation or insertion depth.

---

## 3. Failure taxonomy (perception, mapping, kinematic limits, contact, operator interface, software, hardware)

### Takeaway
The dominant measured limiters while engaged are kinematic/workspace (tool-direction limit up to 18.1 %, other-arm rejection up to 38.1 %, below-table rejection up to 20.2 % of engaged rows) and the operator interface (51 of 68 disengagements are key presses; every engagement needs a key). Perception loss caused 12 automatic disengages; contact caused 5 joint-error disengages, all before the yield change.

### Cited Findings

**3.1 Perception**
| Failure | Evidence | Frequency / severity | Mitigation | Residual risk |
|---|---|---|---|---|
| Hand orientation flips (palm normal / roll jumps) | MediaPipe 16 / 4 flips per 40 s (`hand_wilor.py:4-8`); 219 jumps / 85 s (`docs/BASELINE_ANALYSIS_KR.md:275`) [stated]; logs: 7.09 → 1.50 per 1 000 engaged frame pairs >90° after WiLoR [measured from log] | caused tool spins / J6 limit hits (`human_tracker.py:846` comment) [stated] | WiLoR default; 35° jump rejection, accept after 4 frames + re-anchor (`human_tracker.py:88-89`) [stated] | WiLoR still 43 >90° events in 28 627 pairs [measured]; re-anchor silently changes the reference [inference] |
| Left/right hand confusion | 14 / 11 switches per 40 s (MediaPipe) vs 0 / 2 (WiLoR) [stated] | would drive the wrong arm | WiLoR + Pose-wrist pairing (`human_tracker.py:1040-1063`) [stated] | not logged online [gap] |
| Hand not found / tracking lost | 12 automatic disengages; while engaged "hand not found" up to 183 rows (193604 R) [measured]; whole-file "hand not found" 14.8–79.9 % of rows (operator out of view while idle) [measured] | each costs a re-engage (key + 3 s) | hold 0.3 s, disengage 1 s (`teleop.py:215-216`) [stated] | high when hand faces away / occluded |
| No depth at palm, depth jumps | "no depth at palm" 4.30 % of rows in 154842 R; up to 0.64 % elsewhere; "depth jump rejected" up to 1.86 % (192909 R) [measured]; 1 disengage by depth jump (193604 R row 2460) [measured] | moderate | region depth, 0.25 m jump gate (`human_tracker.py:665, 1094`) [stated] | — |
| Low / variable rate | engaged loop 12.7–20.8 Hz [measured]; MediaPipe with a person 40.7 ms → 20 fps (`docs/BASELINE_ANALYSIS_KR.md:232, 239`) [stated]; recordings 20.4–20.8 fps vs 30 nominal [measured] | limits bandwidth | — | worse with dual arm + wrist cameras (12.7 Hz) [measured] |
| Camera start-up / config | depth-config "busy" after Ctrl+C, "2026-11-26, 27 에 3 번" (`human_tracker.py:447`); 3 RealSense units ⇒ wrong device opened (61bc593); IMU unreadable without udev (BASELINE:217); first two USB connections failed due to cable (BASELINE:206); negative camera timestamps for the first 119 frames (BASELINE:235); right wrist camera "인식되지 않고" on 27 Nov ~03:00 (report §5) [stated] | blocks start | auto camera restart (96d9871), serial pinning, sysfs IMU (61bc593) [stated]; right-wrist frames exist from 19:29 [measured] | cold-start robustness untested |
| Fist/open calibration differs per model | MediaPipe fist 0.46–0.50, WiLoR 0.60–0.70 raw openness (`human_tracker.py:104`, `hand_wilor.py:30`) [stated] | grip thresholds tuned on one recording | per-model ranges [stated] | operator/lighting dependence untested |

**3.2 Mapping / retargeting**
| Failure | Evidence | Frequency / severity | Mitigation | Residual risk |
|---|---|---|---|---|
| Fixed tool orientation cannot serve both pick and insert | 880da59 verdict "안 됨"; twist mode keeps start orientation (96d9871) [stated]; sim users "위에서 수직으로 접근해 잡기와 옆에서 수평으로 잡기가 안 되고" (BASELINE:243) [stated] | blocked the 21:20 bimanual attempt | `--rot pitch` (never run on robot) [stated] | untested |
| Hand flip re-anchoring changes reference | `_reject_rot_jump` → `rot_reset` → re-anchor (`teleop.py:1155-1157`) [stated] | 53 re-anchors / 85 s with MediaPipe (BASELINE:275) [stated] | WiLoR | silent drift of correspondence [inference] |
| Motion attenuation (robot moves less than hand) | mean |v| TCP / palm e.g. 0.029 / 0.065 m/s (021153 R seg 1), 0.062 / 0.088 (163943 R seg 1) [measured from log] | common | MAX_LEAD_M 0.03 m, 60 °/s limit (`teleop.py:82,189`) [stated] | operator over-moves; clutching [inference] |
| Silent workspace clipping (before 61bc593) | "앞 5 cm / 아래 8 cm 가 조용히 잘림" (`teleop.py:705`) [stated]; after: ws-cut warnings up to 11.6 % of engaged rows (021502 L bottom) [measured] | — | warning + sound (61bc593) | — |
| Precision scaling requires a key | `p` used once (021502, 252 / 426 rows at 0.2) [measured]; Vuong et al.'s only working recipe was manual scale switching (report §2) [stated] | — | none automatic | principle conflict (no mode switches) |
| 180° reference wrap | "기준을 다시 잡지 않고 180° 넘게 돌리면 목표가 뒤집힌다" (README:178) [stated] | — | continuous-twist integrator + regrasp re-anchor (`teleop.py:1006-1015`) [stated] | — |

**3.3 Kinematic / workspace limits of the robot**
| Failure | Evidence | Frequency / severity |
|---|---|---|
| Tool-direction limit (requested orientation not reachable) | 0.6–18.1 % of engaged rows; up to 28° short (212055 L) [measured from log]; offline replay 27–67 % in arm/full modes (BASELINE:286-292) [stated] | most frequent single warning |
| J5 ±70° ⇒ vertical tool only at TCP z ≲ 0.10 m; horizontal only z ≳ 0.20 m | BASELINE:249-257; 96d9871 [stated]; measured J5 at/over limit: 015819 L fb 70.0, 184052 −74.9, 201556 75.7 [measured] | forced desk lowering and negative table-z |
| J6 ±120° range | J6 fb reached ±119–120° in 11 files (021153 L/R, 021502 L/R, 154842, 163943, 190410 R, 193604, 200433, 201556, 212055 L) [measured]; needs regrasp every ~140° [measured] | 13–39 % of screwing time spent regrasping [measured] |
| Inter-arm proximity | other-arm rejections 19.3–38.1 % (before) / 7.4–8.7 % (after) of engaged rows [measured]; TCP–TCP ≥ 0.18 m enforced before change [measured, base-sep assumption] | blocks "one arm holds top, other inserts" (`collision.py:18-19`) [stated] |
| Floor / desk edge / base keep-out | below-table up to 20.2 % (015819 L), desk-edge 3.5 % (212055 L), base keep-out 1.1 % (163943) [measured]; horizontal READY rejected as "gripper near base" (171444) [measured] | — |
| Reach | unreachable rejects up to 5.0 % (021502 L); reach-limit warnings up to 14.1 % (021502 R) [measured] | — |
| Wrist singularity with horizontal gripper | "J4 와 J6 축이 겹치는 특이 자세라 돌릴 수 없었음" (README:173, sim) [stated] | sim only |

**3.4 Contact / compliance**
| Failure | Evidence | Mitigation | Residual |
|---|---|---|---|
| Gripper/arm catches furniture, robot keeps pushing | J5 pushed 21° for >50 s unnoticed (015819 L; 61bc593) [measured + stated]; 5 joint-error disengages 17–21° [measured] | release-on-jam (verified 190410 L) [measured]; yield (96d9871) | contact detected only after 15° × 0.5 s; no force sensing |
| Misalignment between held leg and socket | operator's left hand had to hold/align the top ("사람이 왼손으로 상판 각도를 맞춰 줘야 겨우 조여지던", `teleop.py:161`; 96d9871) [stated]; J4/J5 yield saturated at 10–12° (201556) [measured] | yield | saturation; untested A/B |
| Measured joint beyond command under load | J5 fb up to 75.7° vs cmd ≤70° (201556, 869 rows) [measured] | — | position-controlled arm has no torque limit in the loop [inference] |
| End of thread not detected | tight detection 0 triggers [measured] | operator stops | over-tightening / stall risk unmeasured |
| Top rotates / slips | a bagged cable coil lies on the top next to the socket in wrist frames of screw_only episodes 011, 012, 014, 015 and insert_try 002, 004, 008 [measured from images]; its role (ballast) is not documented [inference] | ad-hoc fixture | not a general mechanism |

**3.5 Operator interface** (full list in §6)
| Failure | Evidence |
|---|---|
| Every engagement needs a key; 51 / 68 disengagements by key [measured from log] | key loop `teleop.py:2098-2204` [stated] |
| Engage refused from folded / unsafe pose; operator must press `r` first: 610 rows (171444), 310 rows (184052), 349 rows (212055) of refusals [measured from log] | message "접힌 자세 …" is shown even when the cause is a pose_problem such as "gripper near base" (`teleop.py:573-575`) — misleading [stated + inference] |
| Keys not registering / forgotten (recording lost) | `teleop.py:2026` comment [stated]; sim needs "click this window first" (`teleop.py:1525`) [stated] |
| Operator watches the robot, not the screen | sounds added (`teleop.py:2053`) [stated]; Korean text not renderable in OpenCV → ASCII summaries (`teleop.py:1383`) [stated] |
| Terminal confirmations at every start | `y` per arm before enable (`piper_arm.py:124, 159`), `y` to clear motor faults (`piper_arm.py:199`) [stated] |
| Stale / inconsistent documentation | README key table says `b` default binary, `t` default OFF, `1/2` "Milly", `o` order without `pitch/arm` (README:95-104) while code defaults are grip "hand", TWIST_BOOST True, modes list including pitch/arm (`teleop.py:141,194,2137`) [stated] |

**3.6 Software defects (found and fixed, or open)**
- `update_sim()` call dropped in 61bc593 → `--sim` window not updated; fixed in 534e248 (`teleop.py:2066`) [stated in commit/doc].
- Ready-pose search ran 35 s with no output; reduced to 2 s (880da59) [stated in commit/doc].
- 3° pitch margin prevented horizontal tool far from base (`teleop.py:368-369`) [stated in commit/doc].
- Sim gripper fingers jammed when closed empty (fixed 26 Nov, BASELINE:237) [stated in commit/doc].
- `record_rgbd.py` / `replay_rgbd.py --show` crashed on first frame (fixed 26 Nov, BASELINE:220) [stated in commit/doc].
- Before 61bc593 `check_robot` did not run before engagement, so an arm not following commands was silent ("2026-11-26 왼팔", `teleop.py:2058`) [stated in commit/doc].
- Lost working-tree engage message (see §1) [measured from log + inference].
- Date inconsistency: the pitch-mode rationale is dated "2026-11-28" (`teleop.py:132`) although committed 2026-11-27 21:37 [stated in commit/doc].
- Demo success labels: all 26 episodes have `success: true` and empty `note` (no episode marked with `n`), although insert_try never inserted a leg [measured from log] ⇒ labels are uninformative.
- Test count: 76 `def test_` functions in `tests/` vs "85 개 통과" in 880da59 (parametrisation presumably) [measured + stated; reason = inference].

**3.7 Hardware faults**
- CAN: adapters indistinguishable by product name ⇒ fixed by USB port path; "왼팔 전원만 껐을 때 3-5.4.1 쪽 (can0) 프레임이 끊김" (`piper_arm.py:59`); CAN must be brought up with sudo after every reboot/sleep (README:51-54) [stated in commit/doc]. No feedback stall or NaN feedback in any of the 24 logs [measured from log]. piper_sdk has no bus-off recovery (`docs/research_notes/04_piper_official_facts.md:55`) [stated in commit/doc].
- Left arm not following commands before engagement on 26 Nov (`teleop.py:2058`) [stated in commit/doc]; no CSV of that event exists [gap].
- "Corrupted joint-limit configuration of the left arm": **no file in the repository, logs, docs or notes mentions it** (searched for corrupt / 각도 제한 / MotorAngleLimit / joint-limit wording) [gap]. The only related data: J5 measured −74.8° beyond −70° on both arms in 184052, and start-up command/feedback offsets in J2/J3 (§1) [measured from log].
- Camera hardware: cable failures on first connection (BASELINE:206) [stated].

### Inferences
- [inference] The two largest residual risks for the final system are (i) the operator-interface keys, which violate the "no key during a task" principle in every session, and (ii) the J5/J6 range of the PiPER, which forces task-specific set-up changes (desk height, ready pitch) rather than general mechanisms.

### Gaps
- Handedness confusion, re-anchor events and countdowns are not logged, so their online frequency cannot be measured.
- No current/torque logging, so contact events are detected only through position error.

---

## 4. Which assembly steps have been demonstrated on the real robot, and under what conditions

### Takeaway
Demonstrated: free-space bimanual following with collision checking; continuous rotation with automatic regrasp in free air; and ≈4.2 turns (1 514° commanded, 1 393° measured J6; the gripper measured a ~33 mm object in 98 % of its closed rows) of a leg that was already standing in its socket, single right arm, with the operator's left hand aligning the top and a weight on the top. Never succeeded: robot-initiated thread start, bimanual hold + screw, picking a leg and reorienting/inserting it, end-of-thread detection, rotating or flipping the top, any learned-policy execution.

### Cited Findings
- **Screwing a pre-inserted leg (single arm)** — 201556 R and demo episodes `demos/screw_only/episode_000008…016` (20:16–20:42): wrist frames show a white leg standing vertically in a socket of the upside-down top from the first frame of each episode, viewed from above while the scene rotates [measured from images: episodes 011, 012, 014, 015 sampled]; 96d9871: "상판을 고정하고 다리를 조이는 방향으로 약 4 바퀴 (사람이 왼손으로 상판 각도를 맞춰 준 상태)" [stated in commit/doc]. Episodes 002 and 004 (19:30, 19:38, before lowering the desk) show the same: leg already in the socket at a ~45° tool [measured from images]. Who started the thread is not recorded; 96d9871 and 880da59 both list "나사를 로봇이 처음 물리는 것" as unverified ⇒ the leg was started by hand [stated in commit/doc + inference].
- screw_only: 17 episodes, 670.0 s total, 15.2–20.5 Hz, J6 net rotation while closed up to +1 359° (ep 012) and +1 287° (ep 004) [measured from log, `steps.npz`]. Episode boundaries equal engagement segments (192909: ep 000–002; 193604: 003–004; 200433: 005–007; 201556: 008–016) [measured from log].
- **Free-air rotation**: 163943 R, 891° with 10 regrasps (README:87 "허공 시험") [stated + measured].
- **Bimanual pick / insert attempt** — 212055 L+R and `demos/insert_try/episode_000000…008` (21:22–21:27): 9 episodes, 205.9 s total, 11.6–13.0 Hz [measured from log]. Wrist frames: right gripper over a leg lying on the desk / top (ep 002, 008), left gripper grasping a leg near a socket (ep 004, frames 0–320) and then empty (frame 374); in the last frame of ep 008 the leg lies horizontally next to the socket [measured from images]. Grippers did hold legs at times (closed command with measured opening 20–42 mm: right arm 75 % of closed rows in ep 002 and 91 % in ep 008; left arm 78 % in ep 004 and 66 % in ep 005), and several grasps closed on nothing (measured opening ≈0) [measured from log]; J6 net rotation while closed was ≤ |13°| in every episode [measured from log] ⇒ no screwing occurred. The left arm commanded a closed gripper in only 3 of 9 episodes (000, 004, 005) and the right in 5 of 9 (000, 001, 002, 007, 008) [measured from log]. Verdict "안 됨" (880da59) [stated in commit/doc].
- **Bimanual free-space with collision checking**: 021153, 021502, 184052, 184604, 190410, 212055 (both arms engaged simultaneously 621–2 377 rows per session) [measured from log].
- **Horizontal-tool hold (17:14–18:43)**: engaged with pitch ≈ 0° in 184052 for 38.6 / 56.9 s; 38° of closed-gripper turning (R) [measured from log]; the task goal of that attempt is not documented [gap].
- **Never succeeded / never tried on the robot** [stated in commit/doc unless noted]: robot-initiated thread start (96d9871, 880da59); bimanual assembly ("양팔 조립", 96d9871 미확인); end-of-thread stop (0 triggers, [measured]); `--rot pitch` (880da59); imitation-learning policy, even in shadow mode (README:203 "실제 로봇에서는 그림자 모드도 아직 미확인"); flipping or rotating the top (no log evidence); picking a leg and reorienting it to vertical (880da59 reason) ; pick-and-place "아직 어렵고" as of 27 Nov 03:00 (report §5).
- Simulation only (for contrast): all four legs screwed in MuJoCo with a jig and 30°-tilted top, 3.21 turns each, ~8 regrasps of 160° per leg (README:166-178) [stated in commit/doc].
- Reference strategy from the public G1 dataset: one gripper holds the top edge while the other ratchets the leg, median 11 strokes of ~37° per leg (~1.5 s each); insert median 66.2 s vs tighten 36.7 s (report §1, self-analysis of 10 episodes) [stated in commit/doc]. Our regrasp stroke is ~140–147° per 3.14 s cycle [measured from log].

### Inferences
- [inference] The real-robot result supports only the claim "a camera-teleoperated parallel gripper can keep turning a pre-started, human-stabilised leg through multiple regrasps"; it does not support any claim about thread engagement, insertion, or bimanual coordination.

### Gaps
- No record of whether the leg ended hand-tight, how far it advanced, or whether it slipped in the gripper.
- No record of the leg's start state (number of turns already engaged) in each screw_only episode.

---

## 5. Latency and rate

### Takeaway
Measured robot TCP lags the logged palm position by a median 190 ms (IQR 180–200 ms; 44 segments with r > 0.5): ~90 ms in the command pipeline (interpolation + velocity limit) and ~80 ms in the PiPER's own tracking. Adding the camera age (median 82–108 ms) gives an estimated ~280–300 ms from image capture to robot motion. Engaged loop rate was 12.7–20.8 Hz and decreased as features were added.

### Cited Findings
- Cross-correlation of 100 Hz-resampled velocities (Σ over x, y, z; max over lag 0–1 s), engaged segments ≥ 8 s with ≥ 90 % valid hand, 55 segments (44 with r > 0.5): palm → FK(q_cmd) median **90 ms** (IQR 80–115); palm → FK(fb) median **190 ms** (IQR 180–200); FK(q_cmd) → FK(fb) median **80 ms** (IQR 80–90) [measured from log]. Outliers of 350–650 ms (e.g. 212055 L @+119.6 s 650 ms r = 0.38; 021153 R @+64.7 s 460 ms) coincide with heavy clipping/rejection [measured from log; interpretation = inference].
- Interpolation design: "명령이 갱신 간격 하나 (약 50 ms) 만큼 늦습니다. 실제 로봇에서의 효과는 아직 확인 전" (README:19) [stated in commit/doc] — the measured 90 ms palm → command lag includes it [inference].
- `cam_age_ms` (host time at logging − camera timestamp, global_time domain): medians 58.5–107.7 ms, p95 94–139 ms, max 128–304 ms per file [measured from log]; without inference, capture→host was 31.8 ms median (BASELINE:213) [stated in commit/doc].
- Engaged loop rate (1 / median dt): single-arm 16.9–20.8 Hz (015819 20.8, 154842 19.2, 163943 17.9, 192909 17.5, 193604 16.9, 200433 17.9, 201556 17.2); dual-arm 15.2–17.9 Hz (021153 17.5–17.9, 021502 16.4–16.7, 184052 16.4, 184604 15.9, 190410 15.2) and **12.7 Hz** in 212055 (dual arm + wrist-camera window) [measured from log]. Idle rows run at 16–30 Hz because no hand is processed [measured from log]. Per-row dt max 60–227 ms [measured from log].
- Demo episodes: screw_only 15.2–20.5 Hz, insert_try 11.6–13.0 Hz (`meta.json` mean_hz) [measured from log].
- Earlier report figure: "자유 공간에서 변위의 약 90 %를 올바른 방향으로 재현했고 빠른 동작에서 0.2–0.3초 lag" from the 91-s log (report §2) [stated in commit/doc] — consistent with the 160 ms palm → measured lag of 015819 L [measured from log].
- In simulation the scripted assembly succeeded 1 in 3 when sim and operator ran asynchronously, "지연에 민감하다는 신호" (README:156) [stated in commit/doc].

### Inferences
- [inference] ~0.3 s end-to-end latency at 13–18 Hz is within the range literature cites as the main source of closed-loop error for single-RGB-D teleoperation (59 mm RMSE / 0.07 m mean, mostly lag — report §2); mm-level insertion by direct position mapping is therefore unlikely without a robot-side contact layer.

### Gaps
- No photon-to-motion measurement (e.g. LED + high-speed camera); `cam_age_ms` covers only capture → logging.
- Command timing on the CAN bus (100 Hz thread) and PiPER internal latency are not logged separately.

---

## 6. Operator-interface dependence: every key press / terminal action currently needed

### Takeaway
A normal session needs at least: sudo CAN bring-up, two terminal `y` confirmations (one per arm), `r` to move to READY, SPACE (or 1/2) plus a 3-s countdown for every engagement and re-engagement after each automatic disengage, SPACE to clutch, and `z`/`q` to finish. In the logs this amounted to 46 engagement starts and 51 key disengages across 14 sessions (201556 alone: 9 engages + 9 disengages for 7.2 engaged minutes). All of these violate the "no key during a task" principle and define the automation work list.

### Cited Findings
Key handling is in `teleop.py:2098-2204`; documentation in `teleop.py:18-38` and README:90-112 [stated in commit/doc].

| When | Action | Source | Needed in normal operation? | Log evidence |
|---|---|---|---|---|
| Before start, after every reboot/sleep | `sudo ip link set canX … up` for both CAN | README:51-54 | yes | – |
| Start, per arm | terminal `y` "제어 명령을 보낼까요? [y/N]" | `piper_arm.py:124, 159` | yes (×2 for dual arm) | – |
| Start, if motor fault | terminal `y` to clear fault | `piper_arm.py:199` | on fault | – |
| Start | `r` READY move (engage refused from folded pose) | `teleop.py:572-575, 2126-2131` | yes (robot powers up folded) | refusals 610 rows 171444, 310 rows 184052, 349 rows 212055 [measured] |
| Start (absolute map only) | `k` calibration | `teleop.py:2153` | no (camera map used everywhere) | mapping = camera in 24/24 files [measured] |
| Engage | SPACE (both) / `1` / `2` + 3-s countdown | `teleop.py:2106-2124, 1918-1928` | yes, every engagement | 46 engagement starts (015819 3, 021153 3, 021502 5, 154842 2, 163943 2, 184052 2, 184604 2, 190410 1, 192909 3, 193604 2, 200433 3, 201556 9, 212055 9) [measured] |
| After tracking lost >1 s, joint error, motor fault, depth-method change, mode change with lost hand | re-engage with SPACE | `teleop.py:216, 1126-1127, 1203, 2177, 2251` | yes | 12 + 5 automatic disengages [measured] |
| Clutch / reposition | SPACE to disengage and re-engage | README:114 | yes | 51 key disengages [measured] |
| Cancel countdown | SPACE during countdown | `teleop.py:2107` | occasionally | not logged |
| Tool-angle / rotation mode | `o` (twist → pitch → arm → yaw → full → off → wrist) | `teleop.py:2136-2139` | needed to change pick vs insert angle (880da59 problem) | not logged |
| Continuous twist on/off | `t` | `teleop.py:2148` | default on | not logged |
| Precision scale | `p`, `[`, `]`, `f` (relative fine), `a` (adaptive) | `teleop.py:2156-2186` | used once (021502) | gain 0.20 rows [measured] |
| Rigid bimanual lock | `l` | `teleop.py:2166` | for bimanual carry | not logged |
| Gripper follow / mode | `g`, `b` | `teleop.py:2133, 2179` | occasional | not logged |
| Palm depth method | `d` (forces disengage) | `teleop.py:2169-2177` | debugging | – |
| Recording | `c` (CSV, now automatic), `v` (RGB-D) | `teleop.py:2188-2192` | `v` to record RGB-D (rgbd_20261127_212542 exists, 1 660 frames) [measured] | – |
| Demo labelling | `n` mark last episode failed | `teleop.py:2194-2198` | needed for IL labels | never used: 26/26 success = true [measured] |
| Emergency stop | `x` | `teleop.py:2200-2204` | safety | – |
| End | `z` fold, `q`/ESC quit | `teleop.py:2098-2104, 2126` | yes | 212938: both arms folded to zero in ~7 s, hand_valid 0 % [measured] |
| Window focus | click the OpenCV window before keys work | `teleop.py:1525` (sim message), `teleop.py:2026` (keys "안 먹어") | implicit | – |
| Policy execution | terminal `y` "정책 실행을 시작할까요?"; any key stops | `run_policy.py:233, 313` | for IL | never run on robot [stated] |
| Recorder | SPACE start/stop, `k`, `q` | `record_rgbd.py:82-88` | for data collection | – |
| CLI flags chosen per task | `--ready-pitch`, `--table-z`, `--desk-edge`, `--base-sep`, `--arms`, `--demo-task` | `teleop.py:2284-2368` | yes (task-specific set-up) | 212055 run used three of them [stated 880da59] |

### Inferences
- [inference] Items that can be automated with general mechanisms: engage/clutch (hand-presence + stillness gesture or workspace-entry), READY move (automatic on connect), re-engage after tracking loss (auto-resume when the hand returns near the last anchor), rotation-mode switching (continuous pitch mapping, already implemented as `--rot pitch`), precision scaling (automatic from speed/proximity), episode success labels (from task-state detection), CAN bring-up (udev/systemd). The terminal `y` safety confirmation is a safety interlock; replacing it needs an equivalent hardware interlock argument.

### Gaps
- Key presses and countdowns are not logged, so operator workload (presses per minute, time lost to countdown) can only be lower-bounded from engagement transitions.

---

## 7. Open measurements needed for a paper (cannot be quantified from current logs)

### Takeaway
The repository lacks ground truth (hand, TCP, part pose, leg turns/depth), force/current data, success labels, run configuration, operator-interface events, and any controlled comparison or multi-operator data; each of these is required for top-tier claims.

### Cited Findings (what is missing, with the evidence that it is missing)
- Ground-truth accuracy of hand pose and TCP tracking — no motion capture or reference in any recording; WiLoR comparison has "정답이 없어" (BASELINE:266, hand_wilor docstring) [stated in commit/doc].
- Leg rotation and advance (turns actually engaged, slip in gripper, final tightness) — only J6 angle is logged; tight detection never fired [measured from log].
- Task success per attempt (thread start, insertion, per-leg completion time) — demo `success` is always true [measured from log]; no attempt-level annotation exists.
- Contact force / motor current — not logged (CSV columns list, `teleop.py:1215-1224`) [stated in commit/doc]; report suggests current-based external torque estimation (NEXT on Piper) [stated in commit/doc].
- Photon-to-motion latency — only `cam_age_ms` + log-time cross-correlation available (§5).
- Run configuration — CLI arguments not stored in CSV (demo `meta.json` stores only mapping, rot_mode, camera pitch) [measured from log].
- Base layout and furniture pose relative to the robots — not recorded (base separation 0.35 m and the 12 cm desk offset appear only in the task description / commit message).
- Operator-interface events (keys, countdown, mode switches) — not logged.
- Controlled A/B for yield, auto-regrasp, collision model, estimator on robot, wrist view — none exist (96d9871 "yield 를 켠 것과 끈 것의 비교" 미확인) [stated in commit/doc].
- Multi-operator, repeated-trial data; workload (e.g. NASA-TLX); learning curve — N = 1 operator, no questionnaires [inference from absence].
- Thread geometry (lead, clearance) — "실제 나사산 형상과 lead는 측정이 필요" (report §2); sim lead 5 mm is assumed (README:169) [stated in commit/doc].
- Left-arm joint-limit configuration status — not documented anywhere in the repository [gap].
- Offline re-processing of the 21:25 RGB-D recording (`teleop_logs/rgbd_20261127_212542`, 1 660 frames, 109.4 s, overlapping 212055) through the same code to test "live = offline" equivalence (report §5 proposal) — data exists, analysis not done [measured from log + stated in commit/doc].

### Inferences
- [inference] Cheapest high-value additions to the logger: CLI args + git hash + dirty diff hash in a header row; key/countdown events; PiPER motor current/effort; regrasp/tight/re-anchor events; per-attempt success annotation at episode end (could be automatic from wrist-camera leg-marker rotation).

### Gaps
- Whether the 61bc593–880da59 working-tree diffs (e.g. the lost engage message) changed behaviour in ways that affect the numbers above cannot be determined.

---

## Appendix — scripts used (re-runnable; read-only; run from the repository directory)

All scripts were kept in the session scratchpad (`/tmp/claude-1000/-home-user-woo-piper-teleop-ws/a5519758-d626-4cd7-bdc5-659b56085a82/scratchpad/`, may be cleared); their logic is summarised here so they can be re-written. Interpreter: `~/teleop_env/bin/python`, `PYTHONPATH=.` so `import piper_kin` works. Inputs: `teleop_logs/teleop_*.csv`, `demos/*/episode_*/{meta.json,steps.npz,wrist_*/,main/}`, `teleop_logs/rgbd_*/frames.csv`.

**A1 `sess.py` — per-file metrics (§1 tables).** `csv.DictReader`; `t`, `engaged`, `hand_valid`, `qN_deg`, `fbN_deg`, `warn`, `msg`. dur = t[-1]−t[0]; fps = (n−1)/dur; engaged time = Σ diff(t)[engaged[:-1]==1]; segments = maximal runs of engaged==1; hv% = mean(hand_valid[engaged]); jerr = |q−fb| over engaged rows → nanmedian / nanpercentile 95 / nanmax per joint, share of rows with max>5°; warning categories by prefix (`관절 오차`, `추적 끊김`, `workspace <dir> limit`, `other arm`, `below table`, `desk edge`, `wrist too close`/`gripper near base`, `tool direction limit`, `도달 한계`, `도달 불가`, `접힌 자세`/`시작 불가`, `다 조여짐`, `모터 오류`) counted over engaged rows; TCP = `piper_kin.fk(np.deg2rad(fb), 0.13)[:3,3]`, pitch = degrees(arcsin(clip(−T[2,2]))); `turned_total` = Σ over segments of max(`turned_deg`); regrasp starts = count of rows where `regrasp=="open"` and previous ≠ "open"; completed = rows where previous == "close" and current ≠ "close"; yield = nanmax |`yieldN_deg`|; `cam_age_ms` nanmedian / p95 / max.

**A2 `seg.py` — per-segment details (§1, §2).** For each segment: start time, CSV row range (index+2), the `warn` of the first row after the segment; for files with `grip_cmd`: closed = grip_cmd<0.35 and regrasp=="" ; J6 net = Σ diff(fb6) over consecutive closed rows; idle |q−fb| max and rows >5° over engaged==0 rows.

**A3 disengage classifier (§1).** For k with engaged[k−1]==1 and engaged[k]==0: warn[k] startswith `추적 끊김` → tracking-lost; `관절 오차` → joint error; `모터 오류` → fault; else → key. Also engaged fps = 1/median(diff(t)[engaged]), idle fps likewise; other-arm counts over all rows and engaged rows.

**A4 `lag.py` — latency (§5).** Segments ≥8 s with ≥90 % valid palm; palm = (`palm_x,y,z`), C = FK(q_cmd), M = FK(fb); resample to 100 Hz with `np.interp` on `t`; velocity = (X[i+10]−X[i])·10 (0.1 s difference); for lag k = 0…100 samples compute r(k) = Σ_d Σ (a_d−ā_d)(b_d−b̄_d) / Σ_d sqrt(Σ(a_d−ā_d)² Σ(b_d−b̄_d)²) with a = palm velocity truncated, b = robot velocity shifted by k; lag = argmax r. Report medians/IQR over segments with r>0.5.

**A5 `percep.py` + pooled comparison (§2a, §3.1).** Rotation from rotvec (`hand_rx,ry,rz`) by Rodrigues; angle between consecutive valid rows = degrees(arccos((trace(R_k R_{k−1}ᵀ)−1)/2)); counts >30° and >90° over engaged rows; groups: MediaPipe = {015819 L, 021153 L/R, 021502 L/R, 154842 R}, WiLoR = the 13 later engaged files. `msg` shares over all rows. Gripper toggles = crossings of `gripper_um` = 35 000 between consecutive engaged rows ÷ engaged minutes.

**A6 regrasp cycles (§1, §2c).** Cycle = from first row with regrasp=="open" to first following row with regrasp==""; duration = t difference; stroke = fb6 difference over the cycle; time in regrasp = Σ diff(t) over rows with regrasp≠"" ÷ engaged time.

**A7 inter-TCP distance (§2e).** For rows where both files of a dual session are engaged (same row index): p_L = FK(fb_L), p_R = FK(fb_R) + (0, −0.35, 0) (base separation 0.35 m assumed, right base at −y); distance min / p5 / median and at rows whose `warn` contains "other arm".

**A8 stale feedback (§1, §3.7).** Runs of rows with all six fb identical; event if run duration ≥0.5 s and max |q_end − q_start| > 2°; plus NaN fb rows.

**A9 demos (§4).** `meta.json` fields (saved_at, duration_s, n_steps, mean_hz, success, note); `steps.npz` `state` (per arm 6 joints rad + gripper 0–1) and `action` (6 targets + gripper cmd); J6 net while closed = Σ diff(deg(state[:, a*7+5])) over consecutive rows with action[:, a*7+6] < 0.35. Wrist / main frames sampled with `np.linspace` and tiled with OpenCV into contact sheets, then inspected visually (screw_only 002, 004, 011, 012, 014, 015; insert_try 002, 004, 008).

**A9b holding analysis (§2c, §4).** Per demo episode and arm: closed = action gripper < 0.35; holding = closed and state gripper > 0.2 (×70 mm = measured opening); J6 net while holding = Σ diff(J6) over consecutive holding rows; same for closed-but-not-holding.

**A10 RGB-D recordings (§2a).** `frames.csv`: rate = (n−1)/(t_wall[-1]−t_wall[0]); mean diff(frame_no); age = median(t_wall·1000 − t_cam_ms).

**A11 pose check (§1).** `teleop.pose_problem(teleop.ROBOTS["piper"], deg2rad(q))` and FK for q = [0, 51.5, −14.2, 0, −32.3, 0], [0, 60, −55, 0, 45, 0], [0.3, 94.9, −66.5, 0, 66.4, 0] (importing teleop does not open devices).
