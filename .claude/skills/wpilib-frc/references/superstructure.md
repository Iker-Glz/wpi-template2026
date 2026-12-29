# Superstructure: how to design it, code it and use it

The worked example is the team's own 2026 superstructure:
`elevator` @ `cc56f3e` (2026-11-19), `src/main/java/frc/robot/subsystems/superstructure/Superstructure.java`
and `SuperstructureConstants.java`. Line numbers below refer to that commit. It replaced
`IntakeCommand`, `ShootCommand`, `AutoFeedCommand`, `AutoallignThenShootCommand` and the state
machine that used to live in `Hood.periodic()`. For comparison, 1678's 2025 superstructure
(C2025-SystemCore) uses the other main style (§ 2).

To start a new one, copy `templates/Superstructure.java.txt`.

## Contents
1. What a superstructure is, and when you need one
2. Two styles: periodic state machine vs. command composition
3. Anatomy of the 6647 superstructure (walkthrough)
4. How to write one for a new robot (step by step)
5. Using it from ControlBoard
6. Using it in autos
7. Rules (review checklist)
8. Debugging: "why isn't it shooting?"
9. Review of the 2026 superstructure: keep, improve
10. 2027 notes (Telemetry, Tunables, Commands v3 state machines)

---

## 1. What a superstructure is, and when you need one

A **superstructure** is one subsystem that owns every decision involving more than one mechanism:
what each mechanism does, when it does it, and what has to be true first. The mechanisms become
"dumb". Each one exposes named `Setpoint`s and its sensors, logs itself, and decides nothing.

You need one as soon as any of these show up. All of them were in the 2026 code before `cc56f3e`:
- A subsystem's `periodic()` reads another subsystem's state (`Hood.periodic()` switched on
  `Shooter.getState()` and even wrote it back).
- Commands that require four mechanisms each (`IntakeCommand`, `ShootCommand`), plus copies of
  the same logic in autos (`AutoFeedCommand`, `AutoallignThenShootCommand`).
- Static flags in another class that commands flip (`DriveConstants.supplierDirection`,
  `pointToPointActive`, `inTolerance()`).
- Teleop and autos doing "shoot" in two different ways.

What a superstructure is **not**:
- **The drivetrain.** It can *ask* the drive for something, such as aiming or X-lock, through one
  clearly named channel (§ 3.9). Driving itself stays in `Drive` and its commands.
- **Robot-wide telemetry.** Battery, PDP and controller status belong in `Robot` or a `RobotTelemetry` class (§ 9).
- **A place for geometry or ballistics.** Shot calculators (`LaunchCalculator`) and field
  constants stay separate. The superstructure only *uses* their answers.

## 2. Two styles: periodic state machine vs. command composition

| | **A. Periodic state machine** (6647, 2026) | **B. Command composition** (1678, 2025) |
|---|---|---|
| Where decisions happen | One method that runs every loop (`periodicAfterScheduler()`) and turns the state into setpoints for every mechanism | Superstructure command factories that chain mechanism commands: `sequence`, `parallel`, `setpointCommandWithWait`, waits on sensors |
| What "state" is | The source of truth (`wantedState` → `state`). It drives the outputs. | A label for telemetry and logic (`setState(State.TUCK)` is a `runOnce` with no requirement) |
| Commands do | Only set `wantedState` or a mode (`startEnd`, `runOnce`) | The real work: move this, wait for that, then move the next thing |
| Best for | Continuous coordination: tracking a moving target, gating feeding on readiness, interlocks checked every loop (hood down in the trench) | Ordered motions and collision avoidance: elevator up *then* pivot (`MotionPlanner.safePivotAndElevatorToPosition`), multi-step scoring |
| Weak at | Long ordered sequences (each step becomes a state plus a timer) | Continuous gating, and knowing "what is the robot doing right now?" (it's whichever command is running) |
| Example | `applyRollers()`: in SHOOT, feed only `if (feeding)` | `tuck()`: parallel(idle intakes, end effector idle, sequence(safe pivot+elevator move, parallel(stow deploys), setState(TUCK))) |

**Use both.** The 2026 superstructure is already a hybrid. The rollers, shooter and hood run
from the state machine (style A), while the intake arm moves with its own timed commands that the
superstructure wraps (`deployIntakeCommand()`, `pulseIntake(...)`: style B).

Default for this team: use **style A** for anything that runs continuously or depends on readiness,
and **style B** for one-shot motions with an order (arm and elevator moves, climbs). If the 2027
robot has an elevator or arm that can hit something, put the collision ordering in style-B
commands, or in a 1678-style `MotionPlanner`, and call them from the state machine's commands.

## 3. Anatomy of the 6647 superstructure (walkthrough)

### 3.1 States: what the robot is doing (`Superstructure.java:59-74`)

```java
public enum State {
	/** Rollers stopped. */
	IDLE,
	/** Intake rollers pull fuel into the hopper. */
	INTAKE,
	/** Intake, indexer and feeder run backwards: fuel leaves through the intake. */
	OUTTAKE,
	/** Only the feeder runs backwards, to clear fuel stuck at the shooter. */
	UNJAM,
	/** Aim at our hub. Feeds once aimed, spun up and our hub is active. */
	SHOOT,
	/** Past the hub line: aim at our alliance zone. Feeds once aimed and spun up. */
	PASS,
	/** Manual backup: feed right now, with no aiming and no checks. */
	FEED
}
```
- States are named from the **driver's** point of view ("shoot"), never a motor's ("feeder at 200π").
- Every state has a one-line javadoc saying what the robot does in it. That doubles as driver documentation.
- There's a **manual backup** state (FEED) that skips every check, for when a sensor or aim fails mid-match.

### 3.2 Orthogonal variables: `ShooterMode` (`:80-87`)

```java
public enum ShooterMode { OFF, SPIN_UP, TUNING }
```
The flywheel and hood can stay spun up **while** you intake. Putting that inside `State` would need
`INTAKE_SPUN_UP`, `IDLE_SPUN_UP`, `OUTTAKE_SPUN_UP`, and so on. **When two things vary independently,
use two variables, not the product of both.** `getShooterMode()` (`:284-287`) then merges them:
SHOOT, PASS and FEED force at least SPIN_UP even if the mode is OFF.

### 3.3 Wanted state vs. actual state (`:89-91`, `updateState()` `:314-326`)

```java
private State wantedState = State.IDLE; // what commands ask for
private State state = State.IDLE;       // what the state machine decided
...
State newState = wantedState;
if (newState == State.SHOOT || newState == State.PASS) {
	newState = shot.passing() ? State.PASS : State.SHOOT;   // one button, the field picks
}
if (newState != state) { state = newState; stateTimer.restart(); spinUpTimer.restart(); spunUp = false; }
```
Commands only write `wantedState`, and only the state machine writes `state`. That gives you one
place for rules like "SHOOT becomes PASS past the hub line", and one place where entry actions
happen (timers restart, latches reset). Log both, so you can see "the driver asked for X, the
robot is doing Y".

### 3.4 The command API (`:132-273`)

The rest of the code uses the superstructure **only** through these factories:

| Factory | Built with | Requires superstructure? | Why |
|---|---|---|---|
| `intakeCommand()`, `outtakeCommand()`, `unjamCommand()`, `feedCommand()` | `holdState(s)` = `startEnd(() -> wantedState = s, () -> wantedState = IDLE)` | **Yes** | One state command at a time. A new one interrupts the old one, and the old one's `end()` runs first (back to IDLE, then the new state). Release the button and you're back to IDLE. |
| `shootCommand()` | `startEnd(SHOOT, IDLE + shooter OFF)` | Yes | Also turns the shooter off on release. |
| `idleCommand()` | `runOnce(() -> wantedState = IDLE)` | Yes | For auto markers: ends at once, and the robot stays IDLE. |
| `shootWithPulseCommand()` | `shootCommand().alongWith(pulseIntake(...))` | Yes + IntakeDeploy | "State + an extra mechanism command" is just composition. |
| `spinUpCommand()`, `tuneShooterCommand()`, `stowShooterCommand()` | `Commands.runOnce(...)` | **No** | A mode change must never interrupt the state (spin up *while* intaking). |
| `aimCommand()` | `Commands.startEnd(aimRequested = true/false)` | No | Can run together with `feedCommand()`. |
| `deployIntakeCommand()`, `retractIntakeCommand()`, `toggleIntakeDeployCommand()` | IntakeDeploy's commands + `beforeStarting(() -> intakeDeployed = ...)` | IntakeDeploy only | Style B (§ 2), wrapped so callers don't need to know IntakeDeploy exists. |
| `zeroHoodCommand()`, `hoodOffsetCommand(deg)` | Hood's command; a calculator offset | Hood / none | Override (§ 3.7) and tuning. |
| `resetToIdle()` | plain method | — | `Robot.autonomousExit()` calls it, so teleop starts clean. |

Every factory returns a **new** command with a **name** (`"Superstructure/SHOOT"`). The names are
what you'll see in the command log.

### 3.5 The loop: `periodicAfterScheduler()` (`:301-312`)

```java
@Override
public void periodicAfterScheduler() {
	LaunchingParameters shot = LaunchCalculator.getInstance().getParameters();
	LaunchParameters tuning = LaunchCalculator.getInstance().interpolation();
	updateState(shot);                 // 1. wanted -> actual state
	updateReadiness(shot);             // 2. every condition, once
	applyShooterAndHood(shot, tuning); // 3. outputs, by mode (+ interlock)
	applyRollers(shot);                // 4. outputs, by state
	applyDrive();                      // 5. requests to the drive
	outputTelemetry(shot);             // 6. log what was decided and why
}
```
- `Superstructure extends FullSubsystem` (6328's utility, in
  `org.littletonrobotics.frc2026.util`). `Robot.robotPeriodic()` calls
  `FullSubsystem.runAllPeriodicAfterScheduler()` **right after** `CommandScheduler.getInstance().run()`.
- Running **after** the scheduler means it sees this loop's button presses, and the commands' `initialize`
  and `end` calls, in the same loop. No 20 ms lag. It also gets the **last word** on the mechanisms.
- The order is fixed: state, then readiness, then outputs, then telemetry. Outputs never read stale readiness.
- The calculator is queried **once** per loop, and the same `shot` object is passed down, so
  every decision in a loop agrees.

### 3.6 Readiness: one boolean per condition (`:96-104`, `updateReadiness()` `:328-348`)

```java
aimed          = Util.epsilonEquals(Drive.mInstance.getHeading(), shotHeading.get(), kAimTolerance);
hubActive      = isHubActive();
shooterAtSpeed = Shooter.mInstance.spunUpWide(kShooterReadyTolerance);
hoodAtAngle    = Robot.isSimulation() || Hood.mInstance.nearPositionSetpoint();
...
if (!isAimingState() || inTrench) { spunUp = false; spinUpTimer.restart(); }
else if ((shooterAtSpeed && hoodAtAngle) || spinUpTimer.hasElapsed(kMaxSpinUpWait.in(Seconds))) { spunUp = true; }

canFire = isAimingState() && aimed && spunUp && !inTrench && (state == State.PASS || hubActive);
feeding = canFire || state == State.FEED;
```
- **Every condition is its own field and is logged** (`Superstructure/Ready/...`). "Why isn't it
  shooting?" then becomes a glance at the dashboard (§ 8).
- **Latch** (`spunUp`): once the flywheel and hood reach their targets, the latch stays set while
  you keep shooting. The flywheel *will* dip when fuel goes through, and without the latch the
  feeder would stutter on and off.
- **Fallback timeout** (`kMaxSpinUpWait`, 1 s): a flywheel that never quite reaches its tolerance
  can't block every shot. This is a deliberate trade (a possibly slow shot vs. no shot), so keep it
  a named constant and tune it on the robot.
- The gate formula is a single readable line.

### 3.7 Overrides: a mechanism's own command wins (`:453-461`)

```java
private static boolean isOverridden(Subsystem mechanism) { return mechanism.getCurrentCommand() != null; }
private static void applyIfNotOverridden(MotorSubsystem<?> mechanism, Setpoint setpoint) {
	if (!isOverridden(mechanism)) mechanism.applySetpoint(setpoint);
}
```
Any command that **requires** a mechanism takes it over. Examples are `Hood.force0Command()`
(zeroing) or a test button. The superstructure stops writing to that mechanism and picks it up again
on the loop after the command ends. This gives you test buttons and recovery routines for free,
without any extra superstructure states.

**Consequence: mechanisms managed this way must not have default commands.** A default command
always occupies the subsystem, so the superstructure would think it's overridden forever. In
`elevator`, only `Drive` and `Rumble` have default commands, which is correct.

### 3.8 Interlocks: safety beats the mode (`:368-377`)

```java
if (inTrench) {
	// The hood has to be down to fit under the trench, whatever the shooter is doing
	Hood.mInstance.applySetpoint(Hood.HOME);
	hoodStatus = "TRENCH";
	return;
}
```
Physical-safety rules are checked **before** the normal per-mode setpoint, live in the
superstructure, and say *why* in a comment. Note the order in the current code: the override
check (§ 3.7) comes first, so a command that takes over the hood also bypasses the trench
interlock. That's fine today, because the only hood override, zeroing, drives the hood *down*. If
you add a hood test command, move the trench check above the override, or keep test commands out
of match bindings.

### 3.9 Asking the drive for something (`applyDrive()` `:436-450`)

```java
DriveConstants.supplierDirection = shotHeading;
DriveConstants.pointToPointActive = isAimingState() || aimRequested;
boolean holdStill = state == State.FEED || (isAimingState() && aimed && (state == State.PASS || hubActive));
boolean driverDriving = Drive.mInstance.getCurrentCommand() == Drive.mInstance.getDefaultCommand();
if (holdStill && driverDriving && ControlBoard.mInstance.untouchedJoystick()) Drive.mInstance.stopWithX();
```
- The superstructure is now the **only writer** of those two `DriveConstants` statics, so nothing fights over them.
- It only X-locks while the driver's default command ("Teleop Drive") is running. A path, or
  PID-to-pose, requires `Drive` and so is never overridden.
- Because it runs after the scheduler, `stopWithX()` replaces that loop's teleop request.
  `teleopRequestUpdater` never returns the request it's given. It picks a request from the sticks
  and the aim flags every loop, so the X-lock stops as soon as `holdStill` turns false.
- Note that `teleopRequestUpdater` **also** X-brakes, when the sticks are released in teleop and
  the robot is aimed (`aimedAndSettled`), whatever the hub. That means two places decide "hold
  still" with different rules (§ 9).
- Better for 2027: replace the public statics with an explicit request object owned by `Drive`,
  for example `Drive.mInstance.setAimRequest(heading, active)`, so the API shows who may write.

### 3.10 Telemetry (`:467-494`)

Log the state, wanted state, shooter mode, time in state, every readiness flag, `canFire` and
`feeding`. The superstructure also republishes the old keys (`4xShooter/...`, `Hood/StringState`)
"because elastic-layout.json uses them". That's a good migration move: the dashboard kept working
through the refactor.

## 4. How to write one for a new robot (step by step)

1. **Make every mechanism dumb first.** Each subsystem gets named `Setpoint`s
   (`Intake.INTAKING`, `Feeder.SHOOTING`), sensor getters (`spunUpWide`,
   `nearPositionSetpoint`), and logging in `periodic()`/`outputTelemetry()`. Comment it:
   `// Superstructure sets the setpoint; periodic only reads sensors and logs` (as in `Shooter`,
   `Hood`, `Intake`, `Indexer`). Give these mechanisms **no default commands** (§ 3.7).
2. **Write the states on paper, from the driver's point of view,** with one sentence each. Find
   the orthogonal variables (§ 3.2) and split them out as modes.
3. **Write the state × mechanism table.** It becomes the code. For 2026:

   | State | Intake | Indexer | Feeder | Shooter / Hood | Drive |
   |---|---|---|---|---|---|
   | IDLE | IDLE | IDLE | IDLE | by `ShooterMode` | driver |
   | INTAKE | INTAKING | IDLE | IDLE | by mode | driver |
   | OUTTAKE | OUTTAKING | OUTTAKING | EXAUSTING | by mode | driver |
   | UNJAM | IDLE | IDLE | EXAUSTING | by mode | driver |
   | SHOOT | IDLE | FUELING *if `canFire`* | SHOOTING / SHOOTINGFAR *if `canFire`* | at least SPIN_UP, tracking the hub | aim; X-lock when aimed + hub active |
   | PASS | IDLE | FUELING *if `canFire`* | same | at least SPIN_UP, tracking the pass | aim; X-lock when aimed |
   | FEED | IDLE | FUELING | SHOOTING / SHOOTINGFAR | at least SPIN_UP | X-lock (no aim unless `aimCommand`) |
   | *any, in trench* | | | | hood forced HOME | |

   Every cell must be filled in. A `switch` over the enum with no `default` branch makes the
   compiler enforce that (`templates/Superstructure.java.txt` does this).
4. **Write the readiness conditions.** One named boolean each, a tolerance constant for each in
   `SuperstructureConstants` (with a javadoc saying what it means), and one gate formula.
5. **Write the command factories** (§ 3.4): `holdState` for hold-to-run, `runOnce` for
   set-and-forget, no requirement for modes, and composition for "state + mechanism command".
   Name all of them.
6. **Add interlocks and overrides** (§ 3.7, § 3.8).
7. **Add telemetry** (§ 3.10), and add the readiness flags to the Elastic layout.
8. **Make sure `Robot` calls `FullSubsystem.runAllPeriodicAfterScheduler()` right after the
   scheduler**, and calls `resetToIdle()` in `autonomousExit()`.
9. **Delete the old multi-subsystem commands.** Point ControlBoard (§ 5) and autos (§ 6) at the factories.
10. **Test in sim:** every state, every readiness flag toggling, both alliances, and every auto.

## 5. Using it from ControlBoard

Real bindings from `elevator`'s `driverControls()`:
```java
driver.leftTrigger(0.25).whileTrue(Superstructure.mInstance.intakeCommand());          // hold = state
driver.leftStick().onTrue(Superstructure.mInstance.toggleIntakeDeployCommand());       // one-shot
driver.povDown().whileTrue(Superstructure.mInstance.outtakeCommand());
driver.rightTrigger(0.1).whileTrue(Superstructure.mInstance.shootWithPulseCommand(0.5));
driver.rightBumper().whileTrue(Superstructure.mInstance.feedWithPulseCommand());       // manual backup
driver.x().onTrue(Superstructure.mInstance.spinUpCommand())                            // mode: hold X
          .onFalse(Superstructure.mInstance.stowShooterCommand());
driver.leftBumper().whileTrue(autoIntakeCommand                                         // drive cmd +
          .alongWith(Superstructure.mInstance.intakeCommand()));                        // state cmd
operator.rightBumper().onTrue(Superstructure.mInstance.hoodOffsetCommand(0.5));
```
Rules:
- Bindings call **superstructure factories only**. They never call `applySetpoint` on a mechanism,
  and they never write a superstructure field.
- `whileTrue` with a hold-state command means "while held". `onTrue` with a `runOnce` means "set
  and forget". Mode commands come in `onTrue`/`onFalse` pairs.
- Drive actions must be commands that **require `Drive`**. For example,
  `driver.button(8).whileTrue(new InstantCommand(() -> Drive.mInstance.stopWithX()))` (in
  `elevator` ControlBoard, line 150) does nothing visible. The `InstantCommand` runs once, has no
  requirement, and the "Teleop Drive" default command replaces the X-lock in the same loop. Use
  `Drive.mInstance.run(Drive.mInstance::stopWithX).withName("Drive/X-Lock")` instead. That
  interrupts the default command while held.
- Keep one bindings method per driver profile (`driverControls`, `miniMauControls`,
  `pitikerControls`), and call exactly one of them from `configureBindings()`. Never bind the same
  button twice in one profile (`pitikerControls` binds `operator.rightBumper()` to both hood zeroing
  and X-lock).
- Every recovery command (zero hood, intake override, unjam, manual FEED) must be bound in the
  profile you actually use. An override nobody can press doesn't help in a match.

## 6. Using it in autos

Real example (`TrenchR1C`, simplified):
```java
path.atTime("intake").onTrue(Superstructure.mInstance.intakeCommand()
		.alongWith(Superstructure.mInstance.deployIntakeCommand()));
path.atTime("stopIntake").onTrue(Superstructure.mInstance.idleCommand());
path.atTime("shoot").onTrue(Superstructure.mInstance.spinUpCommand());   // spin up while driving

prepRoutine(
		AutoHelpers.resetPoseIfWithoutEstimate(startPose),
		cmdWithAccuracy(path),
		new ParallelDeadlineGroup(new WaitCommand(3), Superstructure.mInstance.shootWithPulseCommand()).asProxy(),
		cmdWithAccuracy(path2));
```
- **Autos use the same factories as teleop**, so a shot in auto behaves exactly like a shot in
  teleop: same gates, same telemetry.
- **Event markers** (`atTime`) schedule superstructure commands **next to** the auto's main sequence.
- **Proxy superstructure commands inside the main sequence (`.asProxy()`).** A
  `SequentialCommandGroup` requires the union of everything in it, **for its whole run**. Without
  the proxy, the auto sequence would own the Superstructure from the first path onward. The first
  event marker that schedules a superstructure command would then **cancel the entire auto**,
  because scheduling a command interrupts whatever holds its requirements. `asProxy()` gives the
  step no requirements, and schedules the inner command separately while the step runs.
- A `ParallelCommandGroup` also keeps **all** of its members' requirements until **every** member
  finishes. `intakeCommand().alongWith(deployIntakeCommand())` therefore holds IntakeDeploy for as
  long as the intake state runs, even though the deploy finished long ago. That's harmless here,
  because shooting needs the Superstructure too and replaces the group. When it isn't harmless,
  proxy the long member (`intakeCommand().asProxy().alongWith(...)`, as `TrenchBumpR2C2` does).
- Hold-state commands started by markers end only when something replaces them: another state
  command, `idleCommand()`, or disabling the robot. `resetToIdle()` resets the fields but doesn't
  cancel a running hold command (see § 9).
- `.ignoringDisable(true)` on mode commands in markers isn't needed. They only set a field.

## 7. Rules (review checklist)

- **S1.** Only the superstructure calls `applySetpoint` on the mechanisms it manages. Everything
  else asks through its factories. The exceptions are a mechanism's **own** commands (zeroing,
  tests), which the superstructure yields to (§ 3.7).
- **S2.** Managed mechanisms have **no default commands**.
- **S3.** State commands require the superstructure. Mode and aim commands that must not interrupt
  a state don't.
- **S4.** Decide in one place, once per loop, after the scheduler, in a fixed order: state,
  readiness, outputs, telemetry.
- **S5.** Commands write `wantedState`. Only the state machine writes `state`.
- **S6.** Each readiness condition is a named, logged boolean. Tolerances and timeouts are named
  constants with a javadoc.
- **S7.** Interlocks come before normal setpoints, with a comment saying why. Decide on purpose
  whether overrides may bypass them (§ 3.8).
- **S8.** Every state sets every mechanism (an exhaustive `switch`, no `default`).
- **S9.** Don't special-case simulation in decisions (`Robot.isSimulation() || ...`). Fix the sim
  instead, so sim exercises the real logic.
- **S10.** The superstructure is about mechanisms. Keep battery, PDP and controller telemetry out of it.
- **S11.** Autos and teleop use the same factories. Inside an auto's main sequence, proxy them.
- **S12.** Name every command, and log the state, the wanted state and the readiness flags.

## 8. Debugging: "why isn't it shooting?"

Open the `Superstructure/...` keys in Elastic or AdvantageScope and read them top to bottom:
1. `Wanted State` is SHOOT but `State` is PASS? You're past the hub line (`shot.passing()`).
2. `Ready/Aimed` false? Check the heading against `shotHeading` and `kAimTolerance`, and that
   the drive default command is running (a path or `AutoPassCommand` holds `Drive`).
3. `Ready/Hub Active` false? It's teleop in an inactive shift. "Ignore Shift" on the dashboard
   bypasses it, and `Shift` uses the alliance.
4. `Ready/Shooter At Speed` or `Ready/Hood At Angle` false, and `Spun Up` false? The flywheel
   gains or tolerance are off, or the hood isn't zeroed (`zeroHoodCommand()`). In `cc56f3e` that's
   only bound in the inactive `pitikerControls` profile, so bind it in the profile you use.
   `kMaxSpinUpWait` forces `Spun Up` after 1 s anyway.
5. `Ready/Out Of Trench` false? The hood is held home in the trench by design.
6. `Can Fire` true but nothing moves? A command is overriding the feeder or indexer (check the
   subsystem's `.command` in the scheduler view), or a motor is disconnected (Alerts, `CAN/...`).

## 9. Review of the 2026 superstructure (`elevator` @ `cc56f3e`)

**Keep these.** They're good engineering and the template copies them:
- Wanted vs. actual state, a separate `ShooterMode`, and hold-state commands with `end()` back to IDLE.
- The fixed loop order after the scheduler, a single calculator query per loop, and readiness flags that are all logged.
- The spin-up latch with a fallback timeout, and the trench interlock.
- `applyIfNotOverridden`, which gives you test and zeroing commands for free.
- The superstructure is the single writer of the drive aim flags, and only X-locks while the driver is driving.
- Mechanisms are reduced to setpoints and sensors. IntakeDeploy's dashboard string is now set when
  its command **starts** (`showState` in `beforeStarting`/`initialize`), not when the factory is called.
- It keeps the old dashboard keys, so the Elastic layout survived the refactor.
- Fixed along the way: `autonomousExit()` (now `resetToIdle()`), `Shift.wonAuto()` alliance (now
  the method), `nearPositionSetpoint()` (was always true), and the shared stopwatch in
  `cmdWithAccuracy`.

**Improve these:**
1. **Simulation special case (S9):** `hoodAtAngle = Robot.isSimulation() || ...` exists because
   `HoodConstants.getSimConstants()` has its hard stops swapped (min 40° > max −20°). Fix the sim
   constants and delete the special case.
2. **Robot telemetry inside the superstructure (S10):** `outputRobotTelemetry()` (battery, PDP,
   controllers, `Shift.updateDashboard()`) moved here from `Robot`. Move it to a `RobotTelemetry`
   class. While you're there, `new PowerDistribution(0, ModuleType.kCTRE)` is labeled "PDH". A REV
   PDH needs `ModuleType.kRev`.
3. **`intakeDeployed` is the commanded position, not the measured one.** After
   `overrideIntakeDeployCommand()` lets the arm coast and someone moves it by hand, the flag lies,
   and the toggle goes the wrong way. Derive it from the arm's position
   (`IntakeDeploy.mInstance.nearPosition(kdeployangle)`), or update it in the override too.
4. **`resetToIdle()` doesn't cancel a running hold command.** A marker's `intakeCommand()` can
   still be scheduled when auto hands over to teleop without a disable, as in practice mode or sim.
   It's harmless, because the next state command replaces it, but the command log looks wrong.
   Also cancel the superstructure's current command:
   `Command c = getCurrentCommand(); if (c != null) c.cancel();`.
5. **Overrides bypass the trench interlock** (§ 3.8). That's safe today, so just keep it in mind.
6. **Public static drive flags.** It works now with a single writer, but in 2027 make it an
   explicit request API on `Drive` (§ 3.9).
7. **Two calculators:** the heading comes from `ShootCalculator`, and speed and hood angle come
   from `LaunchCalculator`. If they ever disagree about the target, the robot aims one way and
   shoots another. Use one source.
8. **"Hold still" is decided twice.** `Superstructure.applyDrive()` X-locks only when the hub is
   active (or the state is PASS or FEED). `DriveConstants.teleopRequestUpdater` X-brakes whenever
   the sticks are released in teleop and the heading is within `kCORMinErrorDeg` of the target,
   whatever the hub. The robot X-locks if **either** rule says so, so while aiming in teleop the
   superstructure's hub condition has no effect. Pick one owner: the superstructure decides, and
   the drive just obeys a request.
9. **Recovery commands aren't reachable in a match.** `zeroHoodCommand()`,
   `overrideIntakeDeployCommand()` and `unjamCommand()` are only bound in `pitikerControls`,
   which `configureBindings()` doesn't call. Bind them on the operator side of `driverControls()`.

## 10. 2027 notes

- **The structure carries over unchanged.** Only the APIs change:
  - `SmartDashboard.putX` → `TelemetryTable.log`.
  - "Ignore Shift" → `Tunables.addBoolean("Superstructure/Ignore Shift", false)`.
  - `DriverStation.isTeleop()`/`getMatchTime()` → `RobotState.isTeleop()`/`MatchState.getMatchTime()`.
  - Commands v2 stays in `org.wpilib.command2`.
  
  `templates/Superstructure.java.txt` is written that way.
- `FullSubsystem` is 6328 code (MIT licensed). In the 2027 repo, copy it into `frc.lib.bases` with
  its license header, and keep the `runAllPeriodicAfterScheduler()` call in `Robot` (see
  `templates/Robot2027.java.txt`).
- **Commands v3** (`org.wpilib.command3`) has a declarative state-machine API (WPILib design doc
  `design-docs/commands-v3-state-machines.md`):
  ```java
  StateMachine sm = new StateMachine("Auto With State Machine");
  State aiming = sm.addState(turret.aimAtGoal());
  State scoring = sm.addState(shooter.fireOnce());
  sm.setInitialState(aiming);
  aiming.switchTo(scoring).when(turret::aimedAtGoal);
  ```
  It suits sequenced behaviors (style B) well. Try it on a test bot in the offseason, and keep the
  competition robot on the v2 pattern above unless the whole team has practiced v3.
