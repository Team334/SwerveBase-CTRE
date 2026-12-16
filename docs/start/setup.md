# Set up your computer

This page takes you from a fresh computer to building, testing, simulating and deploying this repo.
You install three things: the WPILib 2027 bundle, the FIRST Driver Station and git. Everything else
comes with them or downloads during the first build.

!!! warning "Pre-release software"
    Checked against WPILib `2027.0.0-alpha-8` (the GradleRIO version in `build.gradle`) in
    December 2026. 2027 is still alpha software, so installers, menus and file names can change
    between releases. If something here doesn't match what you see, check the
    [WPILib installation guide](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/wpilib-setup.html)
    and tell a mentor so this page gets fixed.

## What you need

WPILib 2027 supports these systems (from the WPILib installation guide):

- Windows 11, 64-bit. Windows 10 is not blocked, but WPILib warns that a future release may break
  it. For Arm-based Windows laptops the WPILib docs disagree with each other (the install guide
  says unsupported, the Alpha 7 changelog says Arm64 installers were added), so ask a mentor.
- macOS 15 or newer (Intel or Apple silicon).
- Ubuntu 26.04 or Debian 13, 64-bit.

You also need internet for the first build, which downloads the vendor libraries.

## 1. Install the WPILib 2027 bundle

1. Download the installer from the
   [WPILib releases page](https://github.com/wpilibsuite/allwpilib/releases). Pick the release that
   matches `build.gradle` (`2027.0.0-alpha-8` right now), not just the newest one: a different
   alpha can fail to build this code.
2. Windows: right-click the `.iso` file, choose **Mount**, then run `WPILibInstaller.exe`. If
   Windows says "Windows protected your PC", click **More info**, then **Run anyway**.
   macOS: open the `.dmg` and run `WPILibInstaller`.
3. Click **Start**, choose **Everything**, then **Install for this User** (no admin password
   needed).
4. On the VS Code screen choose **Download for this computer only**, wait for it, click **Next**,
   and let the install finish.

The installer puts everything in one folder per release. On Windows that's
`C:\Users\Public\wpilib\2027_alpha7`. Here's what's inside, checked against that folder:

| Folder | What it is |
|---|---|
| `vscode` | A separate copy of VS Code just for robot code, with the WPILib, Java and C++ extensions |
| `jdk` | The Java Development Kit: Eclipse Temurin Java 25. It does **not** change your system `JAVA_HOME` |
| `tools` | Glass, OutlineViewer, SysId, DataLogTool and WPIcal (all `2027.0.0-alpha-8`) |
| `advantagescope` | AdvantageScope `v27.0.0-alpha-6`, for viewing logs and live data |
| `elastic` | Elastic `v2027.0.0-alpha10`, a driver dashboard |
| `maven` | A local copy of WPILib's libraries and the GradleRIO plugin (`settings.gradle` loads GradleRIO from here) |
| `documentation` | Offline copies of the WPILib docs and the Java API docs |
| `wpilibcode` | Launch and environment scripts (`wpilibcode2027_alpha8.cmd`, `wpilibvars2027_alpha8.ps1`) |

The tool versions come from `tools\tools.json` in that folder. Shuffleboard, SmartDashboard,
PathWeaver and RobotBuilder are gone in 2027; WPILib's changelog points to AdvantageScope and
Elastic instead.

??? note "Why is the folder called `2027_alpha7` when the version is alpha-8?"
    The alpha-8 installer separated "the version used for shortcuts" from "the install folder"
    (WPILib changelog, Alpha 8). The folder keeps the project year `2027_alpha7`, which is also
    the `projectYear` in `.wpilib/wpilib_preferences.json` and the `wpilibYear` in
    `settings.gradle`, while the scripts and shortcuts say `alpha8`. Inside the folder,
    `tools\tools.json` and `maven\org\wpilib\GradleRIO\` both show `2027.0.0-alpha-8`. So this is
    expected, not a broken install.

!!! warning "Use WPILib VS Code, not your normal VS Code"
    WPILib installs its own VS Code. Your normal VS Code doesn't have the WPILib extension or the
    Java 25 setup. Don't sync settings between the two copies; WPILib warns it can break either one.

## 2. Install the FIRST Driver Station

The Driver Station (DS) is the app that enables the robot, picks the OpMode and reads controllers.
In 2027 it's the **FIRST Driver Station**, a separate download, not part of the WPILib installer.

1. Go to the [FIRST Driver Station releases page](https://github.com/wpilibsuite/FirstDriverStation-Public/releases/latest).
2. Windows: download and run the `.exe`. macOS: download the `.pkg`. Linux only gets archive files.
3. On macOS, accept the Input Monitoring, Local Network and "access data from other apps" prompts.
   The first launch fails until you accept Input Monitoring; restart the app after that.

You'll use the DS in step 10 to run code on the real robot. It isn't used in simulation (see
step 8).

## 3. Install git and get the code

Install git and set your name and email as shown in [Git basics](../git/basics.md). Then clone the
repo. The 2027 code lives on the `wpilib-2027` branch:

```bash
git clone --branch wpilib-2027 https://github.com/Team334/SwerveBase-CTRE.git
cd SwerveBase-CTRE
```

Check the URL with a mentor if your season repo is a different one. [Team workflow](../git/team-workflow.md)
explains how branches and pull requests work here.

## 4. Open the project in WPILib VS Code

1. Start WPILib VS Code from its desktop or Start menu shortcut. On Windows you can also run
   `C:\Users\Public\wpilib\2027_alpha7\wpilibcode\wpilibcode2027_alpha8.cmd`.
2. **File > Open Folder** and pick the folder you cloned (the one with `build.gradle` in it).
3. If VS Code asks whether you trust the authors of the folder, choose yes so the extensions can run.
4. Wait while the Java extension imports the Gradle project. The first time takes a few minutes.

WPILib commands live in the command palette: click the WPILib logo in the top right, or press
++ctrl+shift+p++ and type `WPILib`.

## 5. Build

A **build** compiles the code, runs the unit tests and checks the formatting. Run it from a
terminal in the repo folder (**Terminal > New Terminal** in VS Code):

=== "Windows (PowerShell)"

    ```powershell
    .\gradlew.bat build
    ```

=== "macOS / Linux / Git Bash"

    ```bash
    ./gradlew build
    ```

`gradlew` is the Gradle wrapper: it downloads the exact Gradle version this repo uses (9.4.1, from
`gradle/wrapper/gradle-wrapper.properties`) and runs it. Or use **WPILib: Build Robot Code** in
the command palette, which runs the same build.

The build ends with `BUILD SUCCESSFUL` or `BUILD FAILED`. Read the first error, not the last one;
later errors are often caused by the first.

### If the terminal can't find Java

Gradle needs Java 25. WPILib VS Code's built-in terminal already sets `JAVA_HOME` and `PATH` to the
WPILib JDK (its user settings set `terminal.integrated.env.windows`), so this only bites in other
terminals. Point `JAVA_HOME` at the WPILib JDK for that terminal session:

=== "Windows (PowerShell)"

    ```powershell
    $env:JAVA_HOME = "C:\Users\Public\wpilib\2027_alpha7\jdk"
    .\gradlew.bat build
    ```

    `C:\Users\Public\wpilib\2027_alpha7\wpilibcode\wpilibvars2027_alpha8.ps1` (and the `.bat`
    next to it) does the same thing and also puts the JDK's `bin` folder on `PATH`.

=== "Git Bash"

    ```bash
    export JAVA_HOME="/c/Users/Public/wpilib/2027_alpha7/jdk"
    ./gradlew build
    ```

=== "macOS / Linux"

    ```bash
    export JAVA_HOME="<your WPILib 2027 install folder>/jdk"
    ./gradlew build
    ```

    Linux installs go under `$XDG_DATA_HOME/wpilib/2027_alpha7` (usually
    `~/.local/share/wpilib/2027_alpha7`). On macOS, find the WPILib 2027 folder in your home
    folder and use the `jdk` folder inside it.

## 6. Run the tests

```bash
./gradlew test
```

Unit tests live in `src/test/java` (for example `frc/robot/VisionPoseEstimatorTest.java` and
`frc/robot/mechanisms/SwerveHeadingGateTest.java`). They use JUnit 5 and run on your computer, not
the robot. `build` already runs them; `test` is quicker when that's all you want. To run one class:

```bash
./gradlew test --tests frc.robot.mechanisms.SwerveHeadingGateTest
```

**WPILib: Test Robot Code** in the command palette does the same as `./gradlew test`.

## 7. Format the code

The team style is enforced by [Spotless](https://github.com/diffplug/spotless), configured at the
bottom of `build.gradle`. Before you commit, let it fix everything:

```bash
./gradlew spotlessApply
```

What it does, from `build.gradle`:

- Java: Google Java Format, removes unused imports, trims trailing spaces, ends files with a newline.
- Gradle and XML files: their own formatters, spaces instead of tabs.
- Markdown (`.md`) and `.gitignore` files: trims trailing spaces, turns leading tabs into spaces,
  ends files with a newline. That includes these docs.

**The build fails on bad formatting.** Spotless hooks its `spotlessCheck` task into Gradle's `check`
task (Spotless does this unless `enforceCheck` is turned off, and `build.gradle` doesn't turn it
off), and `build` runs `check`. So a stray space can fail `./gradlew build`, and CI runs the same
check on pull requests into `main`. The error lists the files and ends by telling you to run
`spotlessApply`.

If a block of Java must keep its hand formatting, wrap it in `// spotless:off` and `// spotless:on`
(`build.gradle` enables this with `toggleOffOn()`). Use it rarely.

## 8. Simulate the robot

Simulation runs the real robot code on your computer, with simulated motors and sensors.

```bash
./gradlew simulateJava
```

Or **WPILib: Simulate Robot Code** in the command palette. The simulation GUI opens because
`build.gradle` sets `wpi.sim.addGui().defaultEnabled = true`.

1. In the GUI's Driver Station panel, pick an alliance station.
2. Pick an OpMode, for example the Teleop **Testing Drive**.
3. Click **Enable**. Nothing moves while disabled or with no OpMode picked.

Joystick port 0 (the driver controller) is mapped to **Keyboard 0** in `simgui-ds.json`, which is
committed so everyone gets the same setup. The GUI shows which keys drive which axis. Plug in a real
controller and drag it to port 0 if you prefer.

Other files the sim writes (`simgui.json`, `simgui-window.json`, `networktables.json`, `logs/` and
CTRE's `ctre_sim/`) are in `.gitignore`, so they stay on your computer.

!!! note "The real Driver Station can't drive the simulator yet"
    WPILib's 2027 changelog (Alpha 6) made the simulator's real-DS connection a no-op and says
    support "will be added in a future release". Still true as of alpha-8. Use the sim GUI's
    Driver Station panel.

To watch the robot on a field, connect AdvantageScope to the simulator. [This codebase](../guides/overview.md)
explains the settings, including the Center/Red field coordinate system this repo uses.

## 9. Deploy to SystemCore

**Deploying** builds the code and copies it to the robot's controller, SystemCore. See
[SystemCore](../systemcore/overview.md) for what it is.

1. Build once with internet first. Deploy itself doesn't download anything, so a fresh clone or a
   changed vendordep must be built while online.
2. Connect your computer to SystemCore: USB, its Wi-Fi access point, or Ethernet through the radio.
3. Deploy:

    ```bash
    ./gradlew deploy
    ```

    Or **WPILib: Deploy Robot Code** (++shift+f5++).

What happens, from `build.gradle` and GradleRIO:

- The team number comes from `.wpilib/wpilib_preferences.json` (`"teamNumber": 334`). Change it with
  **WPILib: Set Team Number**, or for one deploy add `-PteamNumber=<number>`.
- GradleRIO looks for the robot at `robot.local` (that's `useDefaultSystemcoreHostName()`) and at
  addresses it builds from the team number.
- The robot program goes on SystemCore, and everything in `src/main/deploy` (Choreo paths, the test
  tag layout) is copied to `/home/systemcore/deploy`. `deleteOldFiles = false`, so files you delete
  locally stay on the robot until you remove them.
- Code reads those files with `Filesystem.getDeployDirectory()`, which also works in simulation.

!!! warning
    Don't power off the robot while a deploy is running. WPILib warns this can corrupt the
    SystemCore filesystem, and then it has to be re-imaged.

Only deploy when a mentor or the robot lead says the robot is safe to run new code.

## 10. Run the code on the robot

1. Open the FIRST Driver Station. It asks you to press the spacebar once to test the E-Stop.
2. In the **Settings** tab, enter team number `334`.
3. Check that the status indicators for communication and robot code turn green.
4. In the **Operation** tab, pick the robot mode and an OpMode, then click **Enable**. To drive,
   pick a Teleop OpMode: **Testing Drive** for slower, pit-safe speeds, **Comp Drive** for full
   speed. The driver bindings are listed in [Robot loop and OpModes](../guides/robot-loop-and-opmodes.md).

!!! danger "Know the stop keys before you enable"
    **Spacebar** E-Stops the robot, even when the DS window isn't focused. **Enter** disables it.
    On a real field, the DS keys are ignored and you must use the team station E-Stop button.

## Troubleshooting

| Problem | Fix |
|---|---|
| `ERROR: JAVA_HOME is not set and no 'java' command could be found in your PATH.` | You're not in WPILib VS Code's terminal. Set `JAVA_HOME` as in "If the terminal can't find Java" (step 5). |
| Build complains about the Java version or class file version | `JAVA_HOME` points at another Java (17, 21...). Point it at the WPILib JDK; this repo compiles for Java 25. |
| `Could not resolve` or download errors | The first build needs internet for vendor libraries. After one online build, add `--offline` to build without internet (for example at an event). |
| `BUILD FAILED` with "format violations" | Run `./gradlew spotlessApply`, then build again. |
| Formatting fails on a `.md` or `.gitignore` file | Spotless checks those too. Remove trailing spaces and tabs (or run `spotlessApply`). |
| Red underlines everywhere in VS Code, but the build passes | The Java extension is out of date with the project. Run **Java: Clean Java Language Server Workspace** from the command palette. |
| Sim GUI opens but the robot doesn't move | Enable it in the GUI, with an OpMode picked and the controller on port 0. |
| Sim GUI window is off-screen or a mess | Close the sim and delete `simgui-window.json` (it's gitignored, so it's safe to delete). |
| Deploy can't find the robot | Check the cable or Wi-Fi, run `ping robot.local`, and check the team number. |
| Deploy works but the code doesn't start | Open the DS and read the errors; see [Logging and debugging](../logging-and-debugging.md). |
