# ToDo

Cumulative command history for Claude Code sessions in this repository.
Append new tasks below; never overwrite or reorder existing entries.

---

## Task 1 — Bootstrap conventions and implement URWorkCell (2026-08-13)

**Request**: Add `coport-uni/CommonClaude` as a submodule under `external/`,
adopt its `CLAUDE.md` and hooks in this repository, then implement the UR
robot control class per `docs/URWorkCell_개발사양서.md` and verify it on the
real robot at `192.168.1.238`. Virtual/simulated testing is out of scope.

**Reference material reviewed**:
- `docs/URWorkCell_개발사양서.md` (v1.0, 2026-08-13)
- `external/CommonClaude/CLAUDE.md`

### Conventions bootstrap
- [x] Add `external/CommonClaude` as a git submodule
- [x] Copy `CLAUDE.md` to the repository root
- [x] Copy `.claude/settings.json` and `.claude/hooks/*.sh`
- [x] Add `.gitignore` (CLAUDE.md §13) and `pyproject.toml` with Ruff
      `line-length = 80` (§6)
- [x] Create GitHub issue via `gh issue create`
- [x] Cut working branch `feature/ur-workcell`

### URWorkCell implementation (spec §3 — §8)
- [x] `ur_workcell/errors.py` — `WorkCellError` hierarchy, codes E100 — E600
      (spec §6)
- [x] `ur_workcell/types.py` — `GripperAction`, `MotionResult`, `Mode`
      (spec §4.2, §4.3)
- [x] `ur_workcell/_gripper.py` — Robotiq socket client, port 63352
- [x] `ur_workcell/_camera.py` — Wrist Camera HTTP client, port 4242
- [x] `ur_workcell/_program.py` — Dashboard 29999 + Secondary 30002
- [x] `ur_workcell/_motion.py` — `ur_rtde` control/receive wrapper
- [x] `ur_workcell/workcell.py` — `URWorkCell` public API, mode state
      machine, trigger watch loop (spec §4.4)

### Hardware verification on 192.168.1.238 (spec §8, CLAUDE.md §5.1)
- [x] V1 — Connect all interfaces, print connection report
- [x] V2 — Move joint 1 by +20 deg and return, verify arrival error
      (PASS, arrival error 0.000121 rad against the 0.001 rad limit)
- [x] V3 — Gripper 0 % -> 100 % -> 0 % travel
      (PASS 2026-08-18 after the firewall was opened: POS 3 -> 249 -> 3,
      OBJ 3 at every stop, about 1.05 s per stroke)
- [x] V4 — Wrist Camera frame acquisition over URCap HTTP
      (PASS 2026-08-18: all four image types decoded at 640x480 BGR)
- [x] Identify the real cause of the two blocked ports. An
      on-controller URScript probe with a 29999 control
      (`claude_test/debug_urcap_daemons.py`) shows both ports OPEN from
      inside while they time out from outside, so the **controller
      firewall** drops external traffic to them. A first version of
      this probe read stale RTDE registers and wrongly concluded the
      URCaps were not installed; the operator's correction prompted
      the re-test.
- [x] Rule out driving the gripper by URCap `rq_*` URScript functions
      instead (`claude_test/debug_urcap_script_api.py`): none of the 14
      candidates exist in an externally supplied script, because the
      URCap injects them only into pendant-built programs.
- [x] Record the real console output for the PR `## Testing` section

### Consolidation into one class (follow-up request, 2026-08-13)

**Request**: The features are spread across a package; put them all into
a single god-class file named `URRobotController`.

- [x] Merge the seven `ur_workcell/*.py` modules into
      `URRobotController.py`, with the four internal modules dissolved
      into methods of one `URRobotController` class
- [x] Keep the exception hierarchy and the `GripperAction`,
      `MotionResult`, `Mode` data types as module-level definitions in
      the same file
- [x] Delete the `ur_workcell/` package and repoint `claude_test/`,
      `pyproject.toml` and `claude_test/README.md`
- [x] Re-run V1 against the real robot to confirm no behaviour changed

### Demo scenarios in main.py (follow-up request, 2026-08-13)

**Request**: Once the tests are complete, write demo scenarios in
`main.py` on top of the god class, covering four behaviours.

- [x] Scenario 1 — swing joint 1 by plus and minus 20 deg about its
      current angle (PASS on hardware: +20.007 / -20.004 deg, returned
      to start within 0.000012 rad)
- [x] Scenario 2 — shift the TCP by plus and minus 20 mm along base Z
      using `move_l` (PASS on hardware: +19.83 / -19.92 mm, returned to
      start within 0.0221 mm)
- [x] Scenario 3 — open the gripper, hold 3 s, close
      (PASS 2026-08-18)
- [x] Scenario 4 — record 3 s of wrist camera frames to a video file
      (PASS 2026-08-18: 21 frames over 3.10 s at 640x480, written at the
      measured 6.8 fps so the clip length matches the recording)
- [x] Operator confirmation prompt before any scenario that moves the
      hardware, with `--yes` to skip it (CLAUDE.md §5.1 rule 5)

### Wrap-up
- [x] Ruff check and format clean on all Python files
- [x] Update the GitHub issue, push branch, open PR
- [x] Create `LearnedPatterns.md` from completed items (CLAUDE.md §10)

---

## Task 2 — User-facing verification setup (2026-08-18)

**Request**: Make each feature verifiable by the user. Build a conda
environment around `main.py` and write up how to test each feature.

- [x] Add a `status` scenario that reports every interface, the safety
      state and Remote Control without moving anything, so the user has
      a safe first step
- [x] Add `environment.yml` for a conda environment `ur-workcell`,
      with OpenCV from conda-forge for its GUI backend and `ur_rtde`
      via pip
- [x] Create the environment and verify it drives the real robot
      end to end, not just that it imports
- [x] Rewrite `README.md` as a verification guide: setup, the three
      robot prerequisites, one section per feature with the expected
      output, and the error code table
- [x] Fix the camera stalling under back-to-back requests, found while
      checking the documented commands actually run: one retry in the
      fetch and per-frame tolerance in the recording scenario

---

## Task 3 — Verify section 4.4 and record the results (2026-08-18)

**Request**: Record the work so far in the documentation, then commit,
push and merge to `main`.

Before merging, CLAUDE.md §5.1 rule 4 forbids merging a PR containing a
path that was never exercised. The specification's headline feature,
section 4.4 simultaneous motion and gripper, had never run because the
gripper was firewalled off, so it was verified first.

- [x] `claude_test/verify_motion_gripper_sync.py` — V5, covering T03,
      T04, T05, T09 and the non-blocking path of section 4.4 item 3
- [x] Fix the trigger latency measurement: the 50 ms of T03 is measured
      from the moment the move is dispatched, not from entry into the
      call, because the one-off control script upload costs about
      200 ms and the robot does not move during it
- [x] Add `acquire_motion()` so that upload can be paid during setup
- [x] Fix `wait_object` reporting the previous move's gripper state:
      `_collect_gripper_status` had the same PRE echo race that
      `gripper_move` had, now shared through `_wait_gripper_settled()`
- [x] `docs/VerificationReport.md` — conformance against all ten
      section 8 test items, the three deviations from the
      specification, the five bugs found on hardware, and the firewall
      procedure. T06, T07 and T10 are recorded as **not verified**,
      with the reason for each
- [x] Merge to `main`

## Task 4 — Add a servo path for LeRobot integration (2026-12-01)

Request: extend URRobotController so a LeRobot Robot class
(coport-uni/LerobotUR7eAgent `ur7e_follower`) can stream joint targets
at a fixed rate. Spec: LerobotUR7eAgent
`docs/UR7e_LeRobot_agent_개발사양서.md` §2.3. Approved by the user on
2026-12-01; hardware runs may proceed without per-run confirmation.
Backup of the touched files: `/workspace/Archive/URrobotController_backup_20261201/`.

- [x] servo_j(q, time, lookahead, gain) over ur_rtde servoJ
- [x] servo_stop() with deceleration
- [x] Command watchdog: stop the servo after command_timeout_s
      without a new target, plus the controller-side setWatchdog
- [x] unlock_protective_stop() over the Dashboard server
- [x] Public inverse_kinematics() and forward_kinematics()
- [x] Latest-wins gripper worker thread
- [x] claude_test/verify_servo_joint1.py: hold 60 s, move joint 1 by
      10 deg and back, compare camera frames before, after and on
      return (see LP §3, §5)
- [x] Hardware verification on 192.168.1.238
- [ ] PR with the real console output in Testing
- [x] claude_test/verify_gripper_worker.py: latest-wins worker on the
      Hand-E (V7)
- [x] claude_test/verify_protective_unlock.py: stationary protective
      stop, early and late unlock, servo afterwards (V8)
- [x] LearnedPatterns: FK flange gotcha, teardown cost, watchdog
      pairing, probe starvation, documented-vs-measured limit

## ToDo#5 — Update the Software Handbook to SW 5.26 (issue #5)

- [x] Replace docs/UR_e-Series_Software_Handbook_PolyScope5_SW5.19_en.pdf
      with the SW 5.26 edition from universal-robots.com
      (manuals/EN/PDF/SW5_26/Poly5_handbook_online, built 2026-11-26;
      first pages read "SW 5.26")
- [x] Fix the reference in docs/VerificationReport.md

## ToDo#7 — Record PolyScope 5.26 changes and what has run on 5.26.4 (issue #7)

Requested and confirmed by the user on 2026-12-28 (downstream
coport-uni/InnoCORESDL_Sungwoo#82). Documentation only.

- [x] Compare the SW 5.19 handbook (`ef27c98^`) with the SW 5.26
      handbook, sentence by sentence; no 5.25 edition available
- [x] docs/VerificationReport.md: new section 6 "PolyScope 5.26" —
      handbook changes that touch this class, what ran on 5.26.4 in
      InnoCORESDL cell6/cell7, what has not; Sources renumbered to 7
- [x] LearnedPatterns §5: SSH rewrites the block list, the handbook
      does not cover Dashboard/RTDE/URScript, pre-5.25 backups
      (see LP §4 documented-vs-measured limit)
- [ ] Not done: 5.25–5.26.4 release notes; RTDE control, gripper,
      camera and protective-stop unlock on 5.26
