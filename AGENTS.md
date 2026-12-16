# AGENTS.md — FRC Robot Codebase (WPILib 2027 / Commands v3)

## Project Overview
- **Framework:** WPILib 2027 — **Commands v3** (Java, coroutine-based)
- **Controller Hardware:** SystemCore
- **Motor Software/Hardware**: CTRE
- **Season / Robot:** 2027 SwerveBase-CTRE
- **Vendor Libraries:** [e.g., CTRE Phoenix 6, Choreo, PhotonVision, DogLog, Commands V3]

## Git Rules
- **NEVER run any `git` commands** (including `git commit`, `git push`, `git checkout`, `git branch`, `git reset`, `git add`, or `git stash`).
- Leave all file edits uncommitted in the working tree on the current branch.
- Only perform Git operations if explicitly instructed to do so in the immediate prompt.
- Do not co-author any commits.
- If asked to open a pull request, end its description with this line, as a large bold heading:
  `## **This pull request was generated using AI.**`

## Architecture & Directory Map
- `src/main/java/frc/robot/Robot.java` — Controller/Trigger bindings, mechanism instantiation, and autonomous chooser.
- `src/main/java/frc/robot/Constants.java` — CAN IDs, ports, physical dimensions, gear ratios, and PID/feedforward gains.
- `src/main/java/frc/robot/commands/` - Commands like Superstructure and Auto.java.
- `src/main/java/frc/robot/generated/` - Tuner Constant generated using CTRE app.
- `src/main/java/frc/robot/mechanisms/` — Hardware interfaces and mechanism command builders (one class per physical mechanism).
- `src/main/java/frc/robot/utils/` - Utility files that are helper files to mechanisms.
- `src/main/java/frc/lib/` — Library Files that are custom made.
- `src/main/deploy/` — Choreo paths, autos, and configuration files deployed to SystemCore.
- `src/test/java/` — Test Checks that are required to pass for the code to deploy.
- `graphify-out/` - Refer to Graphify at all times, and update the graphify if new/changed files

## Build & Verification Commands
Always compile and run tests before completing any task (WPILib's compiler plugin validates coroutine yield rules at build time):
- **Compile & Build:** `./gradlew build` (Windows: `.\gradlew.bat build`)
- **Run Unit Tests:** `./gradlew test`
- **Format / Lint (if Spotless is configured):** `./gradlew spotlessApply`
- **Deploy to SystemCore (only when requested & connected):** `./gradlew deploy`

## WPILib 2027 & Commands v3 Rules (CRITICAL)
AI agents frequently hallucinate Commands v2 patterns. Strictly follow **Commands v3** conventions:
- **NO Commands v2 APIs:** Do NOT use `CommandBase`, `SubsystemBase`, `SequentialCommandGroup`, `ParallelCommandGroup`, `runOnce()`, `.withName()`, or `initialize()`/`execute()`/`isFinished()`/`end()` lifecycle overrides.
- **Use Coroutine Builders:** Write commands as imperative coroutine functions using v3 builders (e.g., `run(coroutine -> { ... }).named("...")`).
- **Cooperative Yielding Required:** Every loop (`while`, `for`) inside a coroutine command MUST explicitly yield control using `coroutine.yield()`, `coroutine.wait(...)`, `coroutine.waitUntil(...)`, `coroutine.await(...)`, `coroutine.awaitAll(...)`, `coroutine.awaitAny(...)`, or `coroutine.park()`. Never write a busy-wait loop without yielding.
- **Compositions via Coroutines:** Orchestrate multi-step or multi-mechanism actions inside a parent coroutine using `coroutine.await(childCmd)` for sequential steps and `coroutine.fork(...)` / `coroutine.awaitAll(...)` for concurrent actions.
- **Cleanup:** Place cleanup/stop logic after the main loop or in `onExit(...)` so mechanisms stop safely if interrupted or canceled.
- **Encapsulation:** Keep motor controller and sensor hardware calls strictly inside `mechanisms/`. Never access hardware objects directly from `commands/` or `RobotContainer`.
- **Units:** Use WPILib's `org.wpilib.units` (`Meters`, `Radians`, `Volts`, `Amps`) or explicitly suffix variable names with units (`kMaxSpeedMetersPerSecond`).

## Hardware Safety & Strict Guardrails
- **NEVER guess CAN IDs or Ports:** Ask the user or leave a clearly marked `TODO` placeholder if a hardware ID is unknown.
- **Current Limits & Soft Limits:** Never remove or bypass motor stator/supply current limits, brake/coast configurations, or software position limits.
- **Do Not Modify `vendordeps/` Manually:** Vendor JSON files must only be updated via WPILib Vendor Dep Manager or Gradle tasks.
- **No Blocking I/O:** Avoid `Thread.sleep()`, synchronous file I/O, or heavy object allocation inside `periodic()` or active coroutine loops.

## Safety
- Do not commit secrets or credentials.
- Do not run destructive commands without explicit approval.
