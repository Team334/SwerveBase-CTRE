# Vendordeps

A **vendordep** (vendor dependency) is a JSON file in the `vendordeps/` folder that tells GradleRIO
which extra libraries to download and build into the robot program. CTRE Phoenix 6, PhotonLib,
ChoreoLib and DogLog all reach this project that way.

!!! note "Checked against"
    GradleRIO `2027.0.0-alpha-8` (its vendordep code lives in WPILib's `native-utils` 2027.14.3)
    and the vendordeps committed on the `wpilib-2027` branch. Everything here is alpha software,
    so file formats and versions can change between releases.

## What GradleRIO does with them

WPILib itself comes with GradleRIO. Anything else is a vendor library. Instead of editing
`build.gradle` for every library, GradleRIO reads every JSON file in `vendordeps/` at build time. For
each one it adds the vendor's Maven repositories (web servers that host library files) and then
downloads:

- **Java jars**: the classes you `import`, like `com.ctre.phoenix6.hardware.TalonFX`.
- **Native libraries**: compiled C++ code (`.so` files on SystemCore, `.dll` files on Windows) that
  the Java classes call through JNI (Java Native Interface). Phoenix 6 does most of its work in
  native code, so it ships several of these per platform.

The hook is already in `build.gradle`. `wpi.java.vendor` means "everything the vendordeps ask for":

```groovy
implementation wpi.java.vendor.java()

systemcoreRelease wpi.java.vendor.jniRelease(wpi.platforms.systemcore)
nativeRelease wpi.java.vendor.jniRelease(wpi.platforms.desktop)
```

So adding a library is adding one JSON file. You never touch `build.gradle` for it.

In 2027, some WPILib parts moved out of the core library into vendordeps of their own: AprilTag,
CameraServer and Commands v3 (see the WPILib 2027 changelog). Their JSON files come with the WPILib
installer and use `"version": "wpilib"`, which GradleRIO replaces with the installed WPILib version.

## Anatomy of a vendordep

Here is `vendordeps/ChoreoLib2027Alpha.json`, with the C++ section cut:

```json
{
    "fileName": "ChoreoLib2027Alpha.json",
    "name": "ChoreoLib",
    "version": "2027.0.0-alpha-3",
    "uuid": "b5e23f0a-dac9-4ad2-8dd6-02767c520aca",
    "wpilibYear": "2027_alpha7",
    "mavenUrls": [
        "https://frcmaven.wpi.edu/artifactory/sleipnirgroup-mvn-release/",
        "https://repo1.maven.org/maven2"
    ],
    "jsonUrl": "https://choreo.autos/lib/ChoreoLib2027Alpha.json",
    "javaDependencies": [
        { "groupId": "choreo", "artifactId": "ChoreoLib-java", "version": "2027.0.0-alpha-3" },
        { "groupId": "com.google.code.gson", "artifactId": "gson", "version": "2.11.0" }
    ],
    "jniDependencies": [],
    "cppDependencies": [ ... ]
}
```

And one native entry from `vendordeps/Phoenix6-26.70.0-alpha-2.json`:

```json
{
    "groupId": "com.ctre.phoenix6",
    "artifactId": "api-cpp",
    "version": "26.70.0-alpha-2",
    "isJar": false,
    "skipInvalidPlatforms": true,
    "validPlatforms": ["windowsx86-64", "linuxx86-64", "linuxarm64", "linuxsystemcore"],
    "simMode": "hwsim"
}
```

| Field | What it does |
|---|---|
| `fileName` | The name the file is saved under in `vendordeps/`. |
| `name`, `version` | Human-readable library name and version. |
| `uuid` | Unique ID for the library. Two files with the same `uuid` fail the build. |
| `wpilibYear` | The WPILib install the library was built for. Must match exactly, or the build fails (see [Version matching](#version-matching)). |
| `mavenUrls` | Where to download from. Empty for the WPILib-bundled ones, which come from the local WPILib install. |
| `jsonUrl` | Where the newest copy of this JSON lives. Update checks use it. Empty for the WPILib-bundled ones. |
| `javaDependencies` | Jars, written as Maven coordinates (`groupId`, `artifactId`, `version`). |
| `jniDependencies` | Native libraries for Java code. `validPlatforms` lists where they exist: `linuxsystemcore` is SystemCore, `windowsx86-64` is a normal Windows laptop for simulation. |
| `simMode` | `swsim` libraries are used in normal desktop simulation. `hwsim` libraries are used on the robot and in hardware sim (`-PhwSim`, the VS Code command **WPILib: Hardware Sim Robot Code**). |
| `cppDependencies` | C++ libraries. Java projects ignore them. |
| `conflictsWith` | Vendordeps that can't be installed together. Commands v3 conflicts with Commands v2, and regular Phoenix 6 conflicts with Phoenix 6 replay. |

## Vendordeps in this repo

Committed versions (`git show HEAD:vendordeps/<file>`):

| File | Library | Version | What it does | What we use from it |
|---|---|---|---|---|
| `Phoenix6-26.70.0-alpha-2.json` | CTRE Phoenix 6 | `26.70.0-alpha-2` | Talks to CTRE devices over CAN: TalonFX (Kraken X60), CANcoder, Pigeon 2. Includes the swerve API and the `.hoot` signal logger. | `com.ctre.phoenix6.hardware` (`TalonFX`, `CANcoder`, `Pigeon2`), `swerve` (`SwerveDrivetrain`, `SwerveRequest`), `configs`, `controls`, `SignalLogger`, `BaseStatusSignal`: in `TunerConstants`, `Swerve`, `CTREUtil`, `FaultLogger` |
| `photonlib.json` | PhotonLib | `dev-v2027.0.0-alpha-2-89-g4b8d9b50` | Robot-side library for PhotonVision cameras: AprilTag results, pose estimates, camera simulation. | `org.photonvision.PhotonCamera`, `PhotonPoseEstimator`, `EstimatedRobotPose`, `simulation.VisionSystemSim`, `PhotonCameraSim`: in `VisionPoseEstimator`, `Swerve`, `FaultLogger` |
| `LimelightLib-alpha7.json` | LimelightLib 2 | `2027.1.6-alpha7` | Limelight's 2027 robot library: reads results (MegaTag1/2 pose estimates, targets) over NetworkTables and sends settings (pipeline, robot orientation). | `com.limelightvision.Limelight`, `PoseEstimate`, `PoseEstimateType`, `LimelightResults`, `FiducialTarget`: in `LimelightCamera` |
| `ChoreoLib2027Alpha.json` | ChoreoLib | `2027.0.0-alpha-3` | Loads paths made in the Choreo app. Also pulls in Gson. | `choreo.Choreo`, `choreo.trajectory.Trajectory`, `SwerveSample`: in `Autos`, `Swerve` |
| `DogLog.json` | DogLog | `2027.4.0` | Logging to NetworkTables and log files, plus tunables and fault counts. Downloaded from Maven Central as `dev.doglog:doglog`. | `dev.doglog.DogLog`: in `Robot`, `Swerve`, `FaultLogger` and more |
| `CommandsV3.json` | Commands v3 | `1.0.0` (WPILib-bundled) | WPILib's coroutine command framework. | `org.wpilib.command3` (`Command`, `Scheduler`, `Mechanism`, `Coroutine`, `sysid.SysIdRoutine`, `button.CommandXboxController`) |
| `AprilTag.json` | AprilTag | `1.0.0` (WPILib-bundled) | WPILib's AprilTag detector, with OpenCV. | Not imported by our code. |
| `CameraServer.json` | CameraServer | `1.0.0` (WPILib-bundled) | Camera streaming (cscore), with OpenCV. | Not imported by our code. |

Why keep AprilTag and CameraServer if nothing imports them? PhotonLib's own classes reference
OpenCV, cscore and AprilTag code, mostly in its simulation classes, and WPILib 2027 no longer ships
those libraries in its core. Removing the two vendordeps hasn't been tested, so leave them in.

!!! note "Field layouts aren't a vendordep"
    `org.wpilib.fields.Field`, which the vision code uses for tag positions, comes with WPILib
    itself (GradleRIO alpha 7 added the fields library). It isn't part of the AprilTag vendordep.

**BLine.** The separate `bline` branch replaces Choreo autos with BLine path following, using the
BLine-Lib `2027.0.0-beta.3` vendordep. This branch (`wpilib-2027`) doesn't use it. Check out the
`bline` branch to see its vendordeps.

## Adding or updating a vendordep

!!! danger "Never hand-edit files in `vendordeps/`"
    `AGENTS.md` makes this a repo rule. A vendordep has to match what the vendor actually
    published. Change a version number by hand and Gradle may download a jar that doesn't match the
    native libraries, or nothing at all. GradleRIO's own error message for a year mismatch says:
    *"Attempting to modify an existing dependency will break at runtime, and will result in loss
    of support from the WPILib team."*

### In VS Code (Dependency Manager)

1. Click the **WPILib logo** in VS Code's activity bar (the left icon strip). The Dependency
   Manager lists installed vendordeps at the top and available ones below.
2. **Install** adds a library. **To Latest** updates one, **Update All** updates everything, and
   the trash icon uninstalls. The version dropdown lets you pick a specific version.
3. The Dependency Manager builds the project automatically when it loses focus.

The older route still exists: the command palette (`Ctrl+Shift+P`) has **WPILib: Manage Vendor
Libraries**, where you can paste a vendor's JSON URL (online) or pick a file a vendor installer put
on your computer (offline).

### From the command line

```bash
./gradlew vendordep --url=https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2027-latest.json
```

On Windows PowerShell, use `.\gradlew.bat` instead of `./gradlew`. The `vendordep` task downloads
the JSON into `vendordeps/` and then renames it to its `fileName`. For the WPILib-bundled ones, use
`FIRSTLOCAL/` to copy from the WPILib install (`C:\Users\Public\wpilib\2027_alpha7\vendordeps` on
Windows):

```bash
./gradlew vendordep --url=FIRSTLOCAL/CommandsV3.json
```

The current `jsonUrl` of each vendor library:

| Library | `jsonUrl` |
|---|---|
| Phoenix 6 | `https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2027-latest.json` |
| PhotonLib | `https://maven.photonvision.org/repository/internal/org/photonvision/photonlib-json/1.0/photonlib-json-1.0.json` |
| ChoreoLib | `https://choreo.autos/lib/ChoreoLib2027Alpha.json` |
| DogLog | `https://doglog.dev/vendordep.json` |

!!! warning "Unverified: check the result of the Gradle task"
    The Dependency Manager is the safer way to add or update a vendordep, especially on Windows.
    If you use the Gradle task:

    - **Check where the file landed.** After running it, confirm the new JSON is in `vendordeps/`
      with the expected name. Reading the task's code suggests the rename step may misplace the
      file on Windows; nobody has tested this.
    - **Check for an old copy.** The task doesn't delete files. Phoenix puts the version in its
      file name (`Phoenix6-26.70.0-alpha-2.json`), so a new version can arrive as a second file
      with the same `uuid`. The build fails until only one is left.
    - **Avoid `--update`.** `./gradlew vendordep --update` re-downloads every file from its
      `jsonUrl`. Our three WPILib-bundled files have an empty `jsonUrl`, and nobody has checked how
      the task handles that. Update one library at a time instead.

### After any change

1. Build while connected to the internet (`./gradlew build`), so Gradle downloads the new jars.
2. Run the tests and the simulator.
3. Read the vendor's changelog for API changes, then re-read the docs pages that use that library.
4. Commit the vendordep change by itself, with the version in the message, so it's easy to revert
   (see [how the team uses git](git/team-workflow.md)).

## Version matching

Mismatched versions are the most common cause of strange build and runtime errors with
vendordeps. There are five rules.

**1. The WPILib year must match.** GradleRIO checks every file's `wpilibYear` against its own. In
this project it's `2027_alpha7`, the name of the WPILib install folder (GradleRIO `alpha-8` still
uses it; see `settings.gradle`). A file built for another year stops the build:

```text
Vendor Dependency <name> has invalid year <year>. Expected to be 2027_alpha7. Reach out to the
vendor to get a new version of the dependency.
```

2026 vendordeps can't work anyway: WPILib 2027 renamed its Java packages from `edu.wpi.first` to
`org.wpilib`, and vendor libraries are compiled against those names.

**2. Update WPILib and vendordeps together.** Each 2027 alpha can change WPILib's API, and vendors
build against a specific alpha. When you move to a new WPILib alpha, update every vendordep to the
build its vendor made for that alpha. A build error, or a runtime `NoSuchMethodError` or
`UnsatisfiedLinkError` right after a WPILib update, usually means a vendordep is out of step.

**3. Phoenix 6 firmware matches the Phoenix 6 library.** The devices run firmware that Phoenix
Tuner X installs. Use the firmware made for the 26.70 (2027) library. See
[Phoenix Tuner X](ctre/tuner-x.md).

**4. PhotonVision on the coprocessor matches `photonlib`.** The camera computer and the robot
code exchange data in a format that changes between versions. Update both together. See
[PhotonVision](guides/vision-photonvision.md).

**5. The Choreo app matches ChoreoLib.** Paths saved by a different Choreo version may not load.
See [Autos with Choreo](guides/autos-choreo.md).

## Working offline (events, school Wi-Fi)

Where the files come from:

- **WPILib's own libraries**, including the WPILib-bundled vendordeps, come from the local Maven
  folder the WPILib installer created (`C:\Users\Public\wpilib\2027_alpha7\maven` on Windows;
  `settings.gradle` points Gradle at it). These work without internet.
- **Vendor libraries** (Phoenix 6, PhotonLib, ChoreoLib, DogLog) are downloaded from the
  `mavenUrls` on the first build, then kept in Gradle's cache (`~/.gradle/caches`). Some vendors
  offer offline installers that put their files in the WPILib Maven folder instead.

What WPILib's docs say:

- **Build** downloads dependencies, **Deploy** doesn't. After a fresh clone or any vendordep
  change, you must build once while connected to the internet before you can deploy.
- *"If installing a vendor dependency via the 'online' mode, make sure to reconnect the computer
  to the internet and rebuild about every 30 days otherwise the cache will clear, completely
  deleting the downloaded library install."*

Before an event, on **every laptop** that might deploy:

1. Pull the branch you'll compete with.
2. Connect to the internet and run `./gradlew build`.
3. Deploy once to a robot or run the simulator, to be sure everything is cached.
4. Don't change vendordeps at the event unless you have internet.

Gradle's standard `--offline` flag (`./gradlew build --offline`) tells Gradle to use only its
cache. If something is missing, it fails right away with a clear error instead of waiting on a dead
network.
