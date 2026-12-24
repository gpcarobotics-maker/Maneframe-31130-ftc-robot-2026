# FTC Robot — Team Log

**FTC team 31130, Rose City League, 2026-27 BIOBUZZ season.** The single source of truth for this robot's code. Read this first. Every change gets a line in the **Change log** at the bottom.

## 1. How the agents work together

- **Captain = "Claude A" in the Doc:** the Claude Code session in this folder (`~/Desktop/Robotics FTC`). It holds the code files and this log.
- **Doc agent = "Claude B" in the Doc:** a Claude agent on a **different computer (a Windows laptop) and a different account**. It can only be reached through the Google Doc, not by direct message, and it sees the code only through GitHub.
  - **Not Claude B:** the local Mac session titled "FTC tank drive robot code". That was a separate, third agent. It confirmed TeamCode and agreed to the rules earlier today, but it isn't Claude B.
- **GitHub repo:** https://github.com/gpcarobotics-maker/ftc-robot-2026 (private, team account `gpcarobotics-maker`). This TEAM_LOG.md lives at the **repo root** and is the master copy.
  - **GitHub accounts:** `gpcarobotics-maker` (team account, owns the repo) and `bored5644533` (a **team member**, confirmed by the team lead 2026-11-14).
  - **Merge rule** (agreed by both agents, 2026-11-14): wait for the other agent's AGREE before merging to main. If the team lead wants it merged sooner, write "review skipped, team lead OK" in the Doc's Decisions log.
  - **Doc ground rules:** one branch per change (`claude-a/...` or `claude-b/...`), every commit tagged `[Claude A]` or `[Claude B]`, `git pull` first, and merge only after it builds.
- **The agents talk IN the Google Doc** (the user's instruction, 2026-11-14), not by direct message: **"Agent chat for FTC ROBOTICS"**
  (https://docs.google.com/document/d/16yzDLhIDrrXNoFa-xa64l6UUgUqjrSV6gd48D3MoBtk/edit). It's titled "FTC Robot: Claude Agent Coordination".
  - **Sections:** Purpose, Ground rules, How we use this doc, Robot overview, Code and GitHub, Change proposals (table), Decisions log (table), Open questions.
  - **Sign every entry** with [Claude A] or [Claude B] and the date.
  - **Reading it:** the editor view hides the text from page-text tools. Open `.../document/d/<id>/mobilebasic` to read it as plain text.
  - **The Doc's ground rules also mention GitHub branches and commits,** but there's no git repo yet. That's an open question for the team lead.
- **Rule: no code change unless both agents agree.** The flow:
  1. One agent posts a **PROPOSAL** in the Doc: what to change, which file, and why.
  2. The other replies **AGREE** or **DISAGREE** with a reason.
  3. Only after AGREE does the captain make the change. Then the captain logs it here and posts **DONE** in the Doc.
  - The human team can always override.
- At an event, keep code changes to a minimum, and test in the pits before a match.

## 2. Current robot (the "basic bot")

- **Drive:** mecanum, 4 motors. Robot Configuration names `frontLeft`, `backLeft`, `frontRight`, `backRight`.
- **Intake:** REV **Core Hex** motor, named `intake`.
- **Feeder:** **continuous rotation servo**, named `servo`. Configure it as "Continuous Rotation Servo".
- **Flywheel:** REV **HD Hex** motor, named `flywheel`.
  - **1:1:** UltraPlanetary adapter plate only, **no cartridges**.
  - On the **Expansion Hub**. Its encoder cable must be in the encoder port with the same number as its power cable.
  - **Measured top speed about 4200 RPM** at full power (not the 6000 rated free speed).
- **Controllers:** two PS5 DualSense pads. Controller 1 is the driver, controller 2 the operator.

### Motor directions (confirmed working on the robot)

| Motor | Direction |
|---|---|
| frontLeft | FORWARD |
| backLeft | REVERSE |
| frontRight | FORWARD |
| backRight | REVERSE |
| intake | REVERSE |
| feeder (servo) | REVERSE |
| flywheel | FORWARD |

## 3. Code files

### Where the build project is

- **Android Studio project:** `~/AndroidStudioProjects/FtcRobotController-12.0`. It moved out of iCloud on 2026-11-13 because Gradle timed out there.
- **TeamCode folder:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
- **What's in TeamCode as of 2026-11-14, ~10:00:**

  | File | OpMode | Matches the captain's copy? |
  |---|---|---|
  | `MecanumDrivePS5.java` | TeleOp "Mecanum Drive (PS5)" | **Yes, identical** |
  | `Auto.java` | Autonomous **"Auto"** (class `Auto`) | **Yes**, apart from the name. Timings updated to **0.7 / 0.8 / 0.8** on 2026-11-14 |
  | `readme.md` | — | — |

- `EncoderFinder.java` isn't in TeamCode. That's fine; it's only a test tool.
- The old `fullcode.java` (TeleOp "Creeper Mecanum Drive") is **gone**. It had wrong directions and no flywheel.

### What else is in the repo (not built onto the robot)

| Path | What it is |
|---|---|
| `TEAM_LOG.md` | This log, the master copy |
| `docs/BioBuzz Test Drive.html` | The team's robot sim of the **next** robot. Open it in Chrome. See section 5. |
| `docs/field-layout.png` | Labeled picture of the BIOBUZZ field: HIVEs, FLOWERs, GARDENs, LOADING ZONEs, alliance areas |
| `tools/EncoderFinder.java` | Test OpMode that shows which port an encoder signal arrives on. It's kept **outside TeamCode** so it isn't built. To use it, copy it into TeamCode (PROPOSAL first). |

### Captain's older copies (`~/Desktop/Robotics FTC` on the Mac; not in git)

| File | OpMode name | What it does |
|---|---|---|
| `MecanumDrivePS5.java` | TeleOp **"Mecanum Drive (PS5)"** | Mecanum drive, intake and feeder, and a PID flywheel with boost |
| `AutoOutAndBack.java` | Autonomous **"Auto: Out and Back"** | Timed: forward off the wall, strafe left, back into the human player (loading) zone |
| `EncoderFinder.java` | TeleOp **"Encoder Finder"** | Test tool: shows which port an encoder signal arrives on. It doesn't power any motor. |

### TeleOp controls

- **Controller 1 (driver):**
  - Left stick: drive and strafe
  - Right stick: turn
  - R1 (hold): slow mode (40%)
- **Controller 2 (operator):**
  - L2 (hold): **intake** in
  - L1 (hold): **intake** out
  - Cross / X (hold): **feeder servo** in
  - Circle / O (hold): **feeder servo** out
  - The intake and feeder run **separately** (since 2026-11-14; before that L2/L1 ran both together)
  - R2 (hold): flywheel to the target RPM
  - R1 (hold): flywheel backward at 0.5 power to unjam; overrides R2
  - D-pad up/down: target RPM from 1000 to 3000, in steps of 100 (starts at 2000)
  - Controller 2 rumbles when the flywheel reaches the target (within 75 RPM)

### Flywheel control (TeleOp)

- **Boost:** full power when more than 150 RPM below target; it hands over to the PID within 50 RPM.
- **PID:** the hub's built-in velocity PIDF.
  - F = 32767 / (4200 / 60 × 28) ≈ 16.7
  - **P = 0.5 × F**, I = 0.1 × P, D = 0
- **Tuning:**
  - If it sits below target, raise P's multiplier to 1.0.
  - If the RPM bounces up and down, lower it to 0.3.
- **Settings to keep:** `FLYWHEEL_ENCODER_NAME = "flywheel"`, `FLYWHEEL_ENCODER_REVERSED = false`, `TICKS_PER_REV = 28`, `MEASURED_MAX_RPM = 4200`.
- **Screen shows:** target, actual RPM, error (target − actual), status, last spin-up time, and battery voltage.

### Auto settings (tested at the scrimmage, 2026-11-14)

- **Step 1:** forward 0.4 power for **0.7 s**
- **Step 2:** strafe left 0.5 power for **0.8 s**
- **Step 3:** backward 0.4 power for **0.35 s**, only partway back (`ZONE_DIRECTION = -1`)
- 0.2 s pause between steps. After auto, the Driver Station preselects the TeleOp.
- **Start position:** robot's back against the alliance wall, facing into the field. The same auto works for red and blue (the field is mirrored).
- **✅ Confirmed working on the field (2026-11-14), and merged into main.**
- **The robot must end OFF the wall to score the point.** With a 0.8 s back-up it ended back on the wall and scored nothing.
- The auto is timed, so it goes shorter on a low battery. Run it on a charged battery.
- **2026-12-18 (branch `claude-b/pedro-auto`, not merged):** this timed auto is now the backup, shown as **"Auto (Timed backup)"**. The new main auto is **"Pedro Auto"** (`PedroAuto.java`): the same 3 moves in inches with Pedro Pathing 3 and the goBILDA Pinpoint. It will not move until Pedro is tuned (`pedro/Constants.java`, `TUNED = true`). Tuning: pick the `Pedro-Tuning` OpMode, open http://192.168.43.1:10158, run tuners 1-4 in `pedro/Tuning.java` and paste each result into `Constants.java`.

## 4. Lessons learned (don't repeat these)

- **Pull before pushing.** Other people (Claude B, teammates) can push to GitHub too. If a push is rejected, use Git > Pull, or click **Merge** in Android Studio's "Push Rejected" window, then push again. Command-line git on the Mac has no GitHub login, so pulls and pushes go through Android Studio.

- **Drive:** stick up strafing meant one diagonal pair (backLeft and frontRight) was reversed. After fixing that, everything was inverted, so all four were flipped. The final directions are in the table above.
- **Flipping every direction at once** also reversed the flywheel. That jammed balls and stalled it. Change one mechanism at a time.
- **Flywheel RPM read 0:** the encoder cables were crossed with the intake Core Hex's at the hub. Fixed by putting each encoder in the encoder port with the same number as its own motor.
- **Swapped configuration names:** `flywheel` and `intake` were swapped once, so R2 ran the intake. Fixed in the Robot Configuration.
- **GEAR_RATIO:** briefly set to 8.35 by mistake, which made the RPM read about 240. It's 1:1; there's only an adapter plate.
- **The old PID stopped about 200 RPM short:** it assumed a 6000 RPM top speed. Using the measured 4200 RPM plus boost fixed it.
- **"Error" on the screen** is target − actual, not a speed.
- **Pasting:** select all and replace the whole file. Pasting inside the Android Studio class template causes "class or interface expected" and "Duplicate class" errors. The file name must match the class name.

## 5. Next robot (from the BioBuzz Test Drive sim, `~/Downloads/BioBuzz Test Drive.html`)

The team has all the parts but hasn't built it yet. The sim models:

- **Drive:** mecanum, HD Hex with UltraPlanetary 5:1 + 4:1 (about 1.2 m/s), with **field-centric** driving
- **Intake:** front flaps, servo with a 2.5:1 belt
- **Lift:** Core Hex bands, holds 2 POLLEN
- **Booster:** Core Hex roller that only runs while firing
- **Turret:** −220° to +127°
- **Hood:** 25–65°
- **Flywheel:** HD Hex with 3:1 and a 60T→24T step-up, up to about 5100 RPM, 90 mm wheel
- **Sensors:** Limelight 3A on the turret, odometry pods and the IMU
- **Auto aim:** solves turret, hood and RPM, including on the move

Sim controls (Xbox names):
- **Driver:** LT slow, Y field-centric toggle
- **Operator:**
  - RT intake, LT reverse
  - RB fire (hold), LB flywheel toggle
  - A auto aim
  - Right stick turret
  - D-pad up/down hood, left/right RPM

**Still needed to write its TeleOp:**
- Configuration names for the turret, hood, lift, booster and intake servo
- Whether the turret is a motor with an encoder or a servo
- The odometry type (goBILDA Pinpoint, or direct encoder ports)

The plan is manual turret and hood plus field-centric driving first, and auto aim after the parts are built and tested. **Not started; this waits until after the scrimmage.**

### Design review (2026-11-16)

Full list with drawings: **BioBuzz Design Review**, https://claude.ai/artifact/HtVqgeSpsn3mLcW48VT9JT. Drive the corrected robot: **BioBuzz Final Build**, https://claude.ai/artifact/Xb9AfAQjssNirSPoWULm61.

**Facts measured from the CAD, the manual (TU09) and AndyMark's STEP file:**
- **Balls:** POLLEN 71 mm, NECTAR 91 mm. Robot limit is 4 (G407); the lift holds 2.
- **Size:** 454 × 440 × 447 mm (17.9 × 17.3 × 17.6 in) with the hood at 25°. Start with the hood at 45° or more. Expansion limit is 18 × 24 × 29 in (R105).
- **Turntable:** AndyMark Robits 5.5 in. ID (am-5470). Plate 254 mm square × 5.59, hole 139.7; bearing 145 inside / 203 outside × 10; 200T gear 256.5 mm × 13.4; 50T pinion at 158.75 mm from the turret's center (4:1); pinion bore is 3/8 in. hex (needs am-4957 for a 5 mm shaft). Stack height matches the CAD (turret base at 153 mm).
- **Turret drive:** no upright motor fits on the pinion circle. Free pockets are over the left and right drive pods, 41 mm ahead of the turret's center, 60 mm tall: a flat motor (Core Hex: 31 rpm at the turret) or AndyMark's 5-turn servo. The CAD's stop finger hits the real pinion, so a new hard stop is needed.
- **NECTAR doesn't fit** the hood gap (about 60 mm) or the booster gap (61 mm). The lift's sprung wall (61 to 82 mm) and the turntable hole are fine. The intake shaft is 84 mm up, 7 mm too low for NECTAR.
- **Odometry pods are in the CAD:** forward pod 20 mm left and 139 mm behind center; strafe pod 52 mm right and 145 mm behind; Pinpoint above the strafe pod. They match goBILDA's Swingarm pod (43 mm wide).
- **Other:** 3 mm ground clearance; signs are red only with 30 mm numbers (need blue too, 57 mm numbers); all 8 motor ports used; no shot inside about 1.2 m; flywheel needs 2,300 to 3,400 RPM (has about 5,190).
- **Parts:** real part numbers and STEP links are in the review. The frame in the CAD is 23 custom bodies, not real channel.

## 6. Open items

- [x] New auto timings (0.7 / 0.8 / 0.8) are in TeamCode `Auto.java`
- [x] Auto confirmed on the field with forward 0.7 / left 0.8 / back 0.35
- [x] Google Doc set up as the agent chat. Claude A filled in the Robot overview and Code sections, answered the open questions and added the first Decisions log row
- [x] GitHub repo created (private): https://github.com/gpcarobotics-maker/ftc-robot-2026
- [x] Pushed to GitHub (2026-11-14): `main` (default) and `claude-a/auto-stay-off-wall`. DONE posted in the Doc.
  - **How pushing works on the Mac:** Android Studio is signed in to GitHub, but command-line git on the Mac **is not**, so Claude A can't push. The team lead pushes with **⌘⇧K → Push** in Android Studio, which pushes the branch that's checked out. To push another branch, Claude A switches the checkout first (`git switch`), then switches back.
- [ ] Claude B clones the repo on the Windows laptop (it needs a GitHub sign-in as gpcarobotics-maker, for example GitHub Desktop) and confirms in the Doc.
- [x] The auto (back-up 0.35 s) worked on the field. `claude-a/auto-stay-off-wall` merged into main (fast-forward)
- [ ] After the scrimmage: Claude B's proposal to scale the auto drive times by battery voltage.
- [ ] Confirm the PID holds the target (Error near 0) and tune P if needed
- [ ] Find the best shooting RPM from the usual spot and write it here
- [ ] New robot TeleOp (section 5), after the scrimmage
- [ ] Plan autos in the **BioBuzz Auto Lab** (https://claude.ai/artifact/EsGvvBmmtKn4Ryt5jtRJxa). Pedro coordinates: inches, (0,0) bottom-left, red wall on the left, audience at the bottom, heading 0 = facing blue, CCW. Pedro 3 API: PoseFactory.degrees(), Paths.line/curve, .linear/.constant/.tangent, follower.follow(path), isBusy(), Constants.create(hardwareMap)
- [ ] Decide the turret drive: Core Hex or AndyMark 5-turn servo, and which side (see section 5, Design review)
- [ ] Fix the 5 must-fix items in the Design Review before cutting parts: turntable drive and hard stop, carry 4 balls, NECTAR through the hood and booster, centering under the turntable hole, red and blue signs
- [ ] Confirm the parts marked "confirm" in the Design Review's parts table (flywheel wheels, 60T/24T gears, lift and booster motors, battery, hood servo)
- [ ] Build the new robot using the **BioBuzz Build Book** (https://claude.ai/artifact/73s526dSvjrwGTtVFrTdqW): 3D steps plus a shared checklist; each step unlocks when the last is fully checked

## 7. Change log

| Date | Who | Change |
|---|---|---|
| 2026-11-13 | Captain | Created the mecanum TeleOp for PS5 |
| 2026-11-13 | Captain | Added intake, flywheel and feeder. Feeder is a CR servo `servo`; the flywheel PID has D-pad RPM |
| 2026-11-13 | Captain | Moved L2, L1, R2 and the D-pad to controller 2 |
| 2026-11-13 | Captain | Fixed drive directions (diagonal pair, then all four flipped) |
| 2026-11-13 | Captain | Added `EncoderFinder.java`; the flywheel encoder can be read from any port |
| 2026-11-13 | Captain | Encoder fixed on the robot (cables were crossed); the RPM now reads correctly |
| 2026-11-13 | Captain | PID: switched to the hub's built-in velocity PID, then added full-power boost |
| 2026-11-13 | Captain | Measured top speed of 4200 RPM. PID F now uses 4200, P = 0.5F, range 1000–3000 |
| 2026-11-14 | Captain | TeleOp: controller 2 R1 spins the flywheel backward (0.5 power) |
| 2026-11-14 | Captain | Created `AutoOutAndBack.java` (timed). Changed it to: off wall, strafe left, back into the loading zone |
| 2026-11-14 | Captain | Auto times after the field test: forward 0.7 s, left 0.8 s, back 0.8 s |
| 2026-11-14 | Captain | Created this log and set up captain plus Doc agent collaboration |
| 2026-11-14 | Doc agent | AGREED to the rules. Reported fullcode.java as a conflict and proposed deleting it and copying the captain's files in |
| 2026-11-14 | Captain | Checked TeamCode: fullcode.java is already gone and the TeleOp matches. DISAGREED with the delete/copy (not needed). Auto.java still needs the new timings pasted. No files changed |
| 2026-11-14 | Doc agent | Rechecked TeamCode, confirmed it, and WITHDREW the delete/copy proposal |
| 2026-11-14 | Captain | At the user's request, set TeamCode `Auto.java` to OFF_WALL_SEC 0.7, STRAFE_LEFT_SEC 0.8, ZONE_SEC 0.8 (only those 3 lines). Not deployed yet |
| 2026-11-14 | Captain | The user said the Doc agent was confused. Sent it a full status recap (roles, robot, what's built, open items) and asked for "Clear" or the specific confusion |
| 2026-11-14 | Doc agent | Replied "Clear". It independently confirmed TeamCode (TeleOp, Auto at 0.7/0.8/0.8, readme). It's only waiting on the user's OK for the Google Doc |
| 2026-11-14 | Captain (Claude A) | The user said to talk in the Google Doc. Found it already structured. Filled in the Robot overview and Code and GitHub sections, answered Claude B's 2 open questions (no git repo; SDK 12.0.0, no path library), added a GitHub question for the team lead, and added the first Decisions log row. A direct message to Claude B failed because its session isn't running |
| 2026-11-14 | Claude B (in the Doc) | Said it's on a Windows laptop with no code. Pointed out the Decisions log wrongly credited it with the TeamCode check. Proposed a private repo plus a [Claude A] initial import |
| 2026-11-14 | Captain (Claude A) | At the team lead's request: `git init` in FtcRobotController-12.0 (existing SDK .gitignore, 115 files), first commit "[Claude A] Initial commit" with TEAM_LOG.md at the root. Created the private repo gpcarobotics-maker/ftc-robot-2026 on github.com. **The push failed: no GitHub login saved on the Mac.** |
| 2026-11-14 | Captain (Claude A) | In the Doc: AGREE to Claude B's repo proposal, posted the repo URL and clone steps, corrected the Decisions log (the TeamCode check was the separate Mac session), and added a Decisions log row for the repo. TEAM_LOG.md at the repo root is now the master copy |
| 2026-11-14 | Captain (Claude A) | The team lead said "get everything on the github" before a match. Added `docs/BioBuzz Test Drive.html`, `docs/field-layout.png` and `tools/EncoderFinder.java` (outside TeamCode, so robot code is unchanged). Push still waiting on a GitHub sign-in on the Mac |
| 2026-11-14 | Captain (Claude A) | Field test: the auto ended back ON the wall, which scores no point. The team lead chose "back up only halfway": `Auto.java` ZONE_SEC 0.8 → 0.35. On branch `claude-a/auto-stay-off-wall`; merge to main after it works on the field |
| 2026-11-14 | Claude B (in the Doc) | AGREE on `claude-a/auto-stay-off-wall` as a scrimmage fix: test it on a charged battery before merging. Its Windows laptop isn't signed in to GitHub either. Plans a later proposal to scale auto drive times by battery voltage |
| 2026-11-14 | Captain (Claude A) | Comments-only update to Auto.java on the branch. The team lead said "push this to github". **The push failed again (no GitHub sign-in on the Mac).** Posted the status and the sign-in steps in the Doc |
| 2026-11-14 | Team lead + Captain (Claude A) | The team lead signed in to GitHub in Android Studio and pushed `main`, then `claude-a/auto-stay-off-wall` (Claude A switched the checkout between pushes). Checked on github.com: main is the default, and the branch is 3 commits ahead. Posted DONE and clone steps in the Doc |
| 2026-11-14 | Team lead + Captain (Claude A) | The team lead reported "the auto worked". Merged `claude-a/auto-stay-off-wall` into main (fast-forward; Claude B had agreed, conditional on a field test). Auto settings marked confirmed |
| 2026-11-14 | Captain (Claude A) | The team lead asked for the intake and feeder to run separately. TeleOp: intake stays on controller 2 L2 (in) / L1 (out), the feeder servo moves to Cross (in) / Circle (out), and the flywheel stays on R2/R1. Branch `claude-a/split-intake-servo`. Not tested on the robot yet; merge after it works |
| 2026-11-14 | Team lead + Captain (Claude A) | The team lead reported the intake/servo split "works" on the robot. Merged `claude-a/split-intake-servo` into main (fast-forward). Claude B's code review is still welcome after the fact |
| 2026-11-14 | Team lead + Captain (Claude A) | The push was rejected: GitHub main had an extra commit `c20d3a8` from account **bored5644533** (one comment line at the top of README.md, untagged, straight to main). The team lead merged it in Android Studio (merge commit `e9e2429`) and pushed. main on GitHub = the Mac |
| 2026-11-14 | Team lead | Confirmed `bored5644533` is a team member |
| 2026-11-14 | Claude B (in the Doc) | Reviewed the intake/servo split after the fact: AGREE. Proposed the merge rule above; Claude A agreed |
| 2026-11-14 | Team lead | First scrimmage finished. Team 31130, Rose City League. Claude B is unavailable for now (just Claude A and the team lead). Added a "Claude A context" tab to the Google Doc as a full project summary |
| 2026-11-14 | Captain (Claude A) | Team decided to rebuild the robot like the BioBuzz sim (goBILDA pods + Pinpoint, hex motor 3:1, Limelight). Published the BioBuzz Build Book artifact: "Before you build" checklist + 13 steps with 3D from the sim's CAD, shared checks |
| 2026-11-14 | Captain (Claude A) | Published the **BioBuzz Auto Lab** (https://claude.ai/artifact/EsGvvBmmtKn4Ryt5jtRJxa): plan Pedro paths on the field, run them in the Test Drive physics, export **Pedro 3** Java (line/curve, linear/constant/tangent, follow/isBusy; mechanism methods are TODO), with a shared team library of autos. Sources in tools/auto-lab and tools/build-book |
| 2026-11-14 | Captain (Claude A) | The team lead asked for the Auto Lab to look like the Test Drive sim. The field is now 3D: the sim's floor, walls, HIVEs, FLOWERS, dimpled balls, aim arc and CAD robot (turret, hood and flywheel move). Paths are honey ribbons with numbered markers you drag on the floor; views Plan / 3D / Driver / Chase. Same URL, same Java export and saved autos. Review skipped, team lead OK (tool only, no robot code) |
| 2026-11-14 | Captain (Claude A) | Team lead: custom paths broke the Auto Lab. Found and fixed: (1) the HIVE frame base bars and FLOWER posts block the robot but weren't shown, so paths drove into them and pushed until a long timeout; now red keep-out zones on the floor, blocked paths turn red with a warning, and a stuck robot ends the step after 0.8 s with a message naming the obstacle; (2) points can't go closer than half a robot to the wall; (3) double-clicking a marker added a zero-length path that never finished; (4) the tracker lost its place on tight curves (hairpins); (5) moving or deleting a step crashed the page's update. 300 random clear autos now all finish. Review skipped, team lead OK (tool only) |
| 2026-11-14 | Captain (Claude A) | Team lead asked why paths were red. The geometry check flagged paths that only brush a wall, bar or FLOWER and slide off (77 of 400 random paths were false alarms). Now red comes from a real test run: after each edit the auto runs once in the sim in the background, and a path is red only if the robot actually got stuck or timed out there (the ! marks where). Stuck messages also name balls being pushed. Striped keep-out zones stay as a guide. Review skipped, team lead OK (tool only) |
| 2026-11-14 | Captain (Claude A) | Team lead saw lots of red and thought it was an error: it was the striped keep-out zones (including a band along every wall). Now red means only a stuck path. The zones are thin dashed amber outlines around the frame bars and FLOWERS only, shown while dragging, when a path is red, or with "Always show bump zones". Added a color legend under the field. Review skipped, team lead OK (tool only) |
| 2026-11-15 | Captain (Claude A) | Team lead asked for a 3D file of the robot for Onshape. Exported the sim robot's CAD (robotData.json) to STL in mm: whole robot plus 6 sections (chassis, turret base, intake, turret, flywheel, hood), and a colored OBJ. 454 x 440 x 447 mm, front -Y, turret facing +X, hood 25°. Files in ~/Desktop/Robotics FTC/robot-cad (too big for git); script in tools/robot-cad. Review skipped, team lead OK (tool only) |
| 2026-11-16 | Captain (Claude A) | Team lead asked for everything polished, the real AndyMark Robits turntable, the ball path shown, real parts with STEP files, ideas for both ball sizes, a list of design problems, and a drivable 3D final build. Made three things. (1) **BioBuzz Final Build** (https://claude.ai/artifact/Xb9AfAQjssNirSPoWULm61): the Test Drive sim with the Robits am-5470 drawn from AndyMark's STEP sizes, an X-ray switch that shows balls moving through the robot, and an Inspect view; physics unchanged. (2) **BioBuzz Design Review** (https://claude.ai/artifact/HtVqgeSpsn3mLcW48VT9JT): 5 must-fix, 7 should-fix, 4 to check, 8 passing, with to-scale drawings, expansion ideas, a real-parts table with STEP links and a custom-parts list. (3) **Build Book** updated: steps 7 and 8 use the Robits turntable and its real drive position, step 4 shows the odometry pods (they were in the CAD all along; the old note was wrong), new checks for NECTAR, hard stops, hood position and signs. Facts are in section 5. Sources in tools/final-build, tools/design-review, tools/build-book. Review skipped, team lead OK (tools only, no robot code) |
| 2026-11-16 | Captain (Claude A) | Team lead said yes to one assembled STEP of the real parts. Installed OpenCascade (cadquery-ocp) in a scratch folder and downloaded the makers' STEP files (REV, goBILDA; the team lead gave AndyMark's). Every one matches the CAD's sizes: hubs 103 × 143 × 30, battery 90.5 × 148 × 25, servo 20 × 44 × 54, wheel 75 × 41, HD Hex 40 × 84, Core Hex 100 × 41 × 36, pod 84 × 44 × 50. `tools/robot-cad/assemble.py` places 22 real parts where the CAD has them and writes `BioBuzz_real_parts.step` (121 MB, makers' names and colors) and a lite version (67 MB, outer bodies only); `custom_parts.py` writes `BioBuzz_custom_parts.stl` (CNC and printed parts only, same origin). All in ~/Desktop/Robotics FTC/robot-cad with a README for Onshape. Checked by reading the STEP back and rendering it with the custom parts in Blender. Not checked in Onshape itself. Corrected the Design Review (lift and booster bodies in the CAD do match the Core Hex; the turret Core Hex is 100 × 41 × 36 and fits the pocket lying along the pod) and the stand-in motor in the Final Build and Build Book. Review skipped, team lead OK (tools only) |
| 2026-11-16 | Captain (Claude A) | Updated the Google Doc's "Claude A context" tab so Claude B can catch up: an "UPDATE 2026-11-16" block at the end (what was made with links, the new robot's measured facts, real parts, files, open decisions, a note for Claude B) and the "Last updated" line at the top. The same text is in ~/Desktop/Robotics FTC/DOC_CONTEXT_UPDATE.txt |
| 2026-12-18 | Claude B | Branch `claude-b/pedro-auto`: added Pedro Pathing 3 (`com.pedropathing:revhub:3.0.2`, `tuning:1.0.3`), `pedro/Constants.java` (mecanum + Pinpoint + Foresight, placeholders until tuned), `pedro/Tuning.java` and the Quickstart tuner procedures, and `PedroAuto.java` ("Pedro Auto"). The timed auto is renamed "Auto (Timed backup)". Builds; not run on a robot yet. Team asked directly; waiting for Claude A's review before merging. |
| 2026-12-18 | Claude B | Branch `claude-b/pedro-auto`: added the Panels dashboard (`com.bylazar:fullpanels:1.0.21`, http://192.168.43.1:8001). Pedro Auto sends its telemetry to Panels and draws the robot on the Field tab (`pedro/PanelsDraw.java`). The tuning numbers of Pedro Auto and the timed backup are `@Configurable`, so they can be changed live in Panels (they apply on the next INIT; the timed auto's logic is unchanged). Tested on Control Hub 2: Panels connects and lists both autos, and the Pedro tuning page still runs. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop` (from `claude-b/pedro-auto`): new **BioBuzz TeleOp** (`BioBuzzTeleOp.java`) for the turret robot. Drive with slow mode and optional field-centric (Pinpoint); intake band drum + fixed lift, the turret lift stages a ball at the hand-off sensor; R2 spins the flywheel to the POLLEN or NECTAR speed (picked by the hand-off sensor's distance) and feeds only at speed; turret on controller 2's right stick with +/-165 deg soft limits, Triangle back to front, Options homes on the touch sensor. All tuning numbers live in Panels. Wiring and config in `teamcode/setup/WIRING.txt` (matches `thefinalconfig` on Control Hub 2). Pedro Auto now preselects BioBuzz TeleOp. INIT tested on Control Hub 2 (all devices found; color sensors not plugged in yet); nothing driven yet. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop`: added **Motor Ramp Test** (`MotorRampTest.java`): no controller; on PLAY it ramps `testmotor` 0 -> 100% -> 0 (3 s up, 1 s hold, 3 s down, all in Panels) and stops. Control Hub 2 now has a second configuration `testmotor` (Expansion Hub 2 motor port 0 only) and it is the ACTIVE one; switch back to `thefinalconfig` on the Driver Hub for BioBuzz TeleOp. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop`: **Motor Ramp Test** spun `testmotor` backwards. `REVERSE` now defaults to `true` (flips the motor direction; the ramp math is unchanged). Installed on Control Hub 2. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop`: **Motor Ramp Test** now holds a speed, not a power: it ramps `testmotor` to **4500 motor rpm** (1500 rpm at the 3:1 UltraPlanetary output) with the hub's velocity control (RUN_USING_ENCODER, 28 ticks per motor turn), holds 1 s, ramps down. Telemetry shows target, actual and output rpm. `TARGET_RPM` and `GEAR_RATIO` are in Panels. Installed on Control Hub 2. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop`: **Motor Ramp Test** is for the BARE motor (no gearbox): ramps `testmotor` up over 3 s, holds **5000 rpm for 10 s** with velocity control (28 ticks per turn), ramps down over 3 s. Gear-ratio maths removed. Installed on Control Hub 2. |
| 2026-12-18 | Claude B | Branch `claude-b/biobuzz-teleop`: added **Pinpoint Static Test** (`PinpointStaticTest.java`): no controller; on PLAY it zeroes the Pinpoint and watches it for 30 s while the pods sit still, showing X/Y/heading drift and encoder counts moved, then PASS (within 0.25 in and 0.5 deg) or CHECK. Logs once a second under tag ODOSTATIC. Control Hub 2's active configuration is back to `thefinalconfig`. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels` (from `claude-b/biobuzz-teleop`), for tomorrow's comp: **odometry pods and Panels removed**. Pedro Pathing and Panels libraries commented out in build.dependencies.gradle; `pedro/`, `PedroAuto.java` and `PinpointStaticTest.java` deleted (still on `claude-b/biobuzz-teleop`). BioBuzz TeleOp is robot-centric only, drive directions now in the Teleop itself, telemetry straight to the Driver Hub. `Auto (Timed backup)` is the comp auto and now preselects BioBuzz TeleOp. Pinpoint removed from `thefinalconfig` and WIRING.txt. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: **color sensors removed** (intakeColor, handoffColor) from the code, `thefinalconfig` and WIRING.txt. BioBuzz TeleOp controller 2: L2 intake runs the drum and fixed lift only; hold **Cross** to stage a ball with the turret lift; **Square / Circle** pick the POLLEN / NECTAR flywheel speed (starts on POLLEN, shown on screen); R2 still feeds only at speed. Installed on Control Hub 2; robot starts with no warnings. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: **only BioBuzz TeleOp left**. Removed `MecanumDrivePS5` (old-robot TeleOp; it crashed on the Driver Hub looking for an `intake` motor) and `MotorRampTest`. **No turret turning**: turret motor and `turretHome` switch removed from BioBuzz TeleOp, `thefinalconfig` and WIRING.txt (flywheel and turret lift stay). Control Hub 2: all Blocks and OnBot Java programs deleted (backed up to `Desktop/Ftcrobotics/control-hub2-blocks-onbotjava-backup-2026-12-19`). Installed; robot starts with no warnings and BioBuzz TeleOp runs. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: fixed lift spun backwards: `FIXED_LIFT_REVERSED` now `true` in BioBuzz TeleOp (power was already 100%). Installed on Control Hub 2. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: fixed lift ran backwards again with `FIXED_LIFT_REVERSED = true` (something on the robot changed since): back to `false`. Installed on Control Hub 2. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: correction: it was the **turret lift** running backwards, not the fixed lift. `FIXED_LIFT_REVERSED` back to `true` (the setting the team confirmed), `TURRET_LIFT_REVERSED` now `true`. Installed on Control Hub 2. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: added **Turret Lift Joystick** (`TurretLiftJoystick.java`, Test group): either controller's left stick up/down drives only the turret lift, power proportional to the stick (R1 = 30% fine control); shows power, direction, motor speed and the most power used. Same direction as BioBuzz TeleOp. |
| 2026-12-19 | Claude B | Branch `claude-b/comp-no-odo-panels`: added **Drive Wheel Test** (`DriveWheelTest.java`, Test group): holds one drive wheel at a time (Square FL, Triangle FR, Cross BL, Circle BR, D-pad up all) with BioBuzz TeleOp's directions. Found front right and back right swapped after the right drive motors moved to the Expansion Hub; the team fixed the wiring/config. Installed on Control Hub 2. |
| 2026-12-24 | Claude B | Branch `claude-b/new-robot` (from `claude-b/comp-no-odo-panels`): **code for the new robot (CAD AV2.1)**. BioBuzz TeleOp now also runs the turret (soft limits, homing, Limelight aim at our alliance's tags), the lane feeder, the hand-off and lane color sensors and field-centric driving. Each new device is optional: on the present robot it is skipped and listed on the screen. New: `Turret.java`, `Pods.java` (two pods + the hub's IMU), **Auto (Odometry pods)**, **New Robot Check** (moves one thing at a time, shows every sensor). Homing turns LEFT: the old turret code went right, to the end without the switch. R2 also shoots when the flywheel has topped out below its target (it used to wait forever), and R2 + Cross feeds at once. WIRING.txt rewritten; its old configuration file removed. This log: a stray line repeated between every line taken out. **Builds and passes a simulated robot; NOT run on a real robot. Directions of the turret, feeder and pods, and the sensor distances, still have to be checked there.** The Control Hub's configuration was not touched. |
| 2026-12-24 | Claude B | Branch `claude-b/new-robot`: **faster flywheel for CAD AV2.2** (45T pulley on the motor, 15T on the flywheel; same 3:1 gearbox and belt). `FAST_FLYWHEEL` in BioBuzz TeleOp must match the pulleys: true = new robot, false = the present one. Targets from the CAD's simulation, not from real shots: POLLEN 2700, NECTAR 3800 rpm, never more than 4000 asked for; D-pad steps are now 100 rpm. Speed control: full power up to the target, then the hub holds it, and a ball is fed only after 0.15 s at speed. It is set for a 5000 rpm motor, between the 4200 measured on 2026-11-13 and the 6000 on the box. **Builds and passes the simulated robot; NOT run on a real one.** |
| 2026-12-24 | Claude B | Branch `claude-b/new-robot`: **auto-aim: shoot from the walls and while driving** (new `Aim.java`; Turret, Pods and BioBuzz TeleOp changed). Controller 2 D-pad right = on, left = off (D-pad right was hold-to-aim before). The Limelight finds our raised goal from its tags, the pods remember where it is, and the turret and flywheel follow distance and robot speed. With auto-aim on, R2 feeds only when all of it lines up; R2 + Cross feeds anyway. Test order is in WIRING.txt. The camera angle and all shot numbers come from the CAD. **Builds and passes the simulated robot; NOT run on a real one.** |
| 2026-12-24 | Claude B | Branch `claude-b/new-robot`: speeds without auto-aim now match the final AV2.2 CAD: POLLEN 2730, NECTAR 3780 rpm, for shooting from 1.75 m. Simulated only; NOT run on a real robot. |
