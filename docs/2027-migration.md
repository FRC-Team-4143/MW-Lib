# 2027 migration log

What moved to WPILib 2027, what was cleaned up, and what is left before kickoff. Add to it as work lands.
Started 2026-12-24. All branches named here were local, not pushed, when this was written.

## Where each repo stands

| Repo | Branch | State |
| --- | --- | --- |
| MW-Lib | `feat/wpilib-2027-beta` | On the 2027 beta. 330 tests pass |
| MW-Lib | `fix/logging-keys` | Still WPILib 2026: PascalCase log keys, measured values beside targets |
| MW-Lib | `chore/merge-develop-into-2027` | Resolves PR #179's conflicts with `develop` |
| mainbot-base | `feat/2027-template` | Rebuilt on the 2027 beta. Builds, tests pass, drives in simulation |
| Mariner | `feat/wpilib-2027` | Exports to 2027 projects. 269 unit and 74 app tests pass |
| mainbot-4143-2026 | `feat/2027-architecture` | **Stays on WPILib 2026** as last season's robot |

`mainbot-4143-2026` stays on 2026: its simulation needs PhotonLib and it is the only code proven on that
robot. Start the 2027 robot from `mainbot-base`.

## Versions

| | Before | Now |
| --- | --- | --- |
| WPILib | 2026.2.1 (MW-Lib port: 2027 alpha 8) | 2027.1-1.0-beta |
| Java | 17 | 25 |
| AdvantageKit | 26.x | 27.0.0-beta-1 |
| Phoenix 6 | 26.x | 27.0.0-beta-1 |
| ChoreoLib | 2026 | 2027.0.0-alpha-3 (built for alpha 7) |
| Controller | roboRIO | Systemcore |

ChoreoLib has no beta build, and GradleRIO refuses its alpha vendordep. Every WPILib method it calls still
exists in the beta, so `mainbot-base` names the library directly in `build.gradle` until Choreo releases one.

## Parked: no vendor build yet

Excluded by `parkedFor2027` in `build.gradle`. Delete the entry when the vendor ships, then port the file.

| Class | Waiting for | Until then |
| --- | --- | --- |
| `MwVisionSim` | PhotonLib | No simulated cameras |
| `BatteryLogger` | Playing With Fusion | Battery data isn't logged |
| `PwfTof`, `GrappleTof` | Playing With Fusion, Grapple | No time-of-flight sensors |

## What changed for robot code

- Packages are `org.wpilib.*`. `Units` is `UnitConversions`, `ChassisSpeeds` is `ChassisVelocities`,
  `SwerveModuleState` is `SwerveModuleVelocity`.
- Mode methods are `disabledStart`, `teleopStart`, `utilityStart` and so on. There is no `robotInit`, and
  "test" is now "utility".
- There is no `SmartDashboard`. Values the dashboard reads go through `Telemetry`; anything it can change
  or press goes through `Tunables`. MW-Lib keeps `/Tuning/...` and `/SmartDashboard/...` for tunables.
- Dashboard layouts need rebuilding. `Field`, `Swerve Drive` and `Selected Auto Path` are now under
  `/Telemetry/`.
- Logs are compressed `.wpilogxz` files. AdvantageScope opens them directly.

### Fixed during the port

- **Burn RobotName** couldn't be pressed (it was telemetry). Now a tunable, with a test.
- The auto preview field stayed empty (it was sent once, before the path loaded).

- **Odometry and camera time sync used the wrong clock.** WPILib 2027's `getTime()` is in nanoseconds, not
  microseconds, so times were 1000 times too big. AdvantageKit also freezes that clock for each loop,
  which would give every sample from a background thread the same time. Both now use
  `Timer.getMonotonicTimestamp()`, with tests. Simulation takes another code path, so it never showed this.
- `ProxyServerThread` logged from its own thread, which AdvantageKit's logger doesn't allow. Those values
  are now logged from the robot loop.
- `DashboardBridge` input wasn't in the log, so replay ignored dashboard presses. It is now.
- **Each camera pose was used about 10 times.** `getLatestTagSolutions()` returned the last 20 every loop.
  In the WIMIL Q14 log that was 556,541 solutions, of which 53,918 were different: over a third of the file.
  Each is now returned once, so vision pulls on the pose less and `VISION_STD_DEV` needs retuning. Call it
  from one place only. Last season's code still has the repeats, because it was tuned with them.
- `LoopTime` was always 0, because it was measured with the frozen loop clock. It is now `LoopTimeMs`.
- **Wheel speeds were never limited.** `maxWheelSpeed` was never set. On WPILib 2026 (`develop-2027`) that
  stopped the robot driving at all. Here it still drove, because WPILib 2027's `desaturateWheelVelocities`
  returns the limited speeds and we ignored the result. The limit is now `speedAt12V`, and it is applied.
- The other fixes from MW-Lib #184 (tractor beam direction, `isChassisStationary()`, stale coprocessor
  values, and valid autos that wouldn't load) are merged here too. Each has a test.

## AdvantageKit 2027

Checked against [What's New](https://docs.advantagekit.org/whats-new/) and its migration guide.

| Feature | Status |
| --- | --- |
| Tunables, replayed automatically | In use for tuning values, auto choosers and dashboard buttons |
| Compressed logs (`.wpilogxz`) | On for the robot and simulation. Replay output stays uncompressed, as AdvantageKit advises. Replay reads the robot name from both kinds, even if the log was cut off |
| Vendor logs inside the robot log | On. Phoenix `.hoot` data goes in the same file. AdvantageScope calls this experimental, so check it on the first Systemcore |
| Power distribution logging | Now has to be switched on: `MwLog.enablePowerDistributionLogging`, used by `mainbot-base` |
| Logging alerts | Automatic. `MwLog.hasLoggingFault()` is there for a pit LED |
| Slow-loop warnings | `mainbot-base` warns at 80 ms for both the robot loop and the command scheduler |
| OpModes | Not used. Our autos are picked on the dashboard with a path preview. AdvantageKit's `OpModeChooser` could list them in the Driver Station; worth a trial after kickoff |
| `@GenerateBlank` | Not needed. MW-Lib has no IO interfaces with empty default methods |
| Commands v3 | Not used. Our logic is in state machines, and only buttons use commands |

Log keys that moved (CAN, CPU temperature, brownout, dashboard inputs) are in AdvantageKit's
[migration guide](https://docs.advantagekit.org/whats-new/migration-guide/). Old AdvantageScope layouts need them.

Still not replayed: game piece detections and the coprocessor's own odometry. `ProxyServerThread` logs only
tag solutions as inputs.

## Logging tree

Renamed on 2026-12-24, before anyone built 2027 layouts. Saved AdvantageScope and Elastic layouts need the
new names. Outputs are under `RealOutputs/`, inputs at the top level, with the same path on both sides.

| Folder | Holds |
| --- | --- |
| `Robot/` | `State`, `WantedState`, `MatchTime`, `FieldCentric` |
| `Subsystem/<Name>/` | `State`, `WantedState`, `LoopTimeMs`, and a folder for each mechanism |
| `Vision/` | `TagSolutions`, `Accepted`, `Rejected`, and `Proxy/` for the link to the coprocessor |
| `Game/` | This season's field and match data. Empty until kickoff |
| `Viz/` | 3D model poses. Empty until there is a robot |

| Before | Now |
| --- | --- |
| `Match Time` | `Robot/MatchTime` |
| `Swerve//Module0ModuleTalonFX/` | `Swerve/Module0/` |
| `Swerve/Pigeon2/` | `Swerve/Gyro/` |
| `Swerve/Swerve/ChassisVelocities/Current`, `Setpoint` | `Swerve/Chassis/Measured`, `Setpoint` |
| `Swerve/Swerve/ModuleStates/Current`, `Setpoint` | `Swerve/Modules/Measured`, `Setpoint` |
| `Swerve/Swerve/ModulePositions` | `Swerve/Modules/Positions` |
| `Swerve/Swerve/ChassisYaw`, `ChassisRotation`, `IsSkidding`, `CurrentRequestType` | `Swerve/Chassis/Yaw`, `Rotation`, `IsSkidding`, `RequestType` |
| `Swerve/DesiredChassisSpeeds` | `Swerve/Chassis/Desired` |
| `Swerve/JoystickRaw`, `JoystickFiltered`, `RequestedChassisSpeeds`, `OperatorForwardDirection` | `Swerve/Driver/JoystickRaw`, `JoystickFiltered`, `PovRequest`, `Forward` |
| `Swerve/Choreo/sample/DesiredPose`, `DesiredChassisSpeeds` | `Swerve/Choreo/Sample/Pose`, `Velocities` |
| `Swerve/RotationLock/COR` | `Swerve/RotationLock/CenterOfRotation` |
| `Odometry/SwerveSamples` | `Swerve/OdometrySamples` |
| `Proxy/TagSolutions` | `Vision/TagSolutions` |
| `Proxy/...` | `Vision/Proxy/...` |
| `Localization/Vision/Accepted`, `Rejected` | `Vision/Accepted`, `Rejected` |
| Tunables `Swerve/ChoreoPath/`, `VelocityScalar`, `VelocityRLScalar`, `Swerve/Swerve/...` | `Swerve/Choreo/`, `Driver/VelocityScalar`, `Driver/VelocityRateLimitScalar`, `Swerve/...` |
| `ModuleDeltas`, `LastModulePositions` | Gone. They follow from `Modules/Positions` |

Swerve and Localization rows leave out their `Subsystem/` prefix.

Mechanisms publish tunable gains only for control modes with a gain set in constants. To tune a new mode from
the dashboard, give it a small gain there first.

`LogKeyAudit` keeps it tidy: `LogTreeTest` in MW-Lib and `LogKeysTest` in `mainbot-base` run the code and
fail on spaces, lowercase names, and empty or repeated folders.

## Field coordinates: the centre of the field

**Decided 2026-12-24:** 2027 code uses WPILib's new frame, measured from the centre with +X toward **blue**.
Before, it was the blue corner with +X toward red.

| Part | Status |
| --- | --- |
| Tags and field size | Centre, from WPILib |
| Regions | Centre. Mariner's `feat/wpilib-2027` branch exports to 2027 projects, and `mainbot-base` includes a generated example |
| Driver controls | Blue now faces 180 degrees. `OperatorPerspective.forward(alliance, origin)` gives the heading |
| Alliance flipping | `AllianceFlipUtil.configureFieldGeometry(FieldRegions.FIELD)` |
| **Choreo paths** | **Not usable yet.** Choreo still draws from the blue corner, and will change after kickoff. Until then a path is about half a field off |
| Vision | The coprocessor has to send centre-frame poses. Not checked |

## Pull requests and branches reviewed

| Item | Finding |
| --- | --- |
| MW-Lib #183 `develop-2027` → `develop` (replaced #179) | Merge #184 into it first: without that the robot can't drive. It also sets the release branch to `develop`; otherwise every release after the merge would be marked pre-release |
| MW-Lib `Dead-leader-fix` (no PR, issue #123) | Not ready. When the lead motor drops out, followers take over, but they never go back to following when it returns. Only duty cycle works. It uses the raw connection flag, not the debounced one. There is no alert and no test. Suggest: make it opt-in, restore following, raise an alert, and put the decision in a small tested function |
| mainbot #255 `feat/2027-architecture` | Conflicts with `develop` in `build.gradle`, `BetaBot.json` and `Robot.java` |
| mainbot #254 `feat/swerve-subsystem` | Fully contained in #255. Can be closed |

## Cleaned up

Everything removed was already merged. Restore any branch with `git branch <name> <commit>`.

| Repo | Removed |
| --- | --- |
| MW-Lib worktrees | `MW-Lib-release-wt` (`fix/release-notes-jitpack-link` dee7f2e), `MW-Lib-regions-wt` (`regions-2027` a2cb2e5) |
| MW-Lib branch | `feat/2027-architecture` b9cfeff |
| mainbot branches | `More-tuning-real-robot` a3986bc, `Skid-detection` c45b1cd, `Tune-things-in-sim` 9161b12, `Tuning-real-robot` c9939e1, `adkit` 9e3fdb5, `drive-motor-current-and-elastic` 6a40cfd, `faster-auto-loading` 8ec0425, `feat/behavior-tree` 43a549c, `feat/bt-autos` f88ece0, `feat/super-state-machine` e7ab68a, `feat/swerve-subsystem` c5e7a46 |
| Docs site branches | `docs/2027-architecture` 3ded056, `feat/arborist-docs` bf48443, `feat/labs` 484a499 |

Uncommitted work was committed, not dropped: the alpha 8 port (b648bf2), the log-key work (e68fcf1, original
kept on `backup/logging-keys-2026-12-24`) and mainbot's auto checks (7ed2767).

### Kept because they hold unmerged work

- **MW-Lib:** `add-unit-tests`, `game-piece-dect-sim`, `iri-curr-ctrl-fix`, `live-subsys-disable`,
  `module-pos-calc`, `rpm-based-hood-ang`, `stateless-alliance-flip`, `feat/sim-physics`, `sisyphus/*`,
  one stash.
- **mainbot:** `Layouts`, `auto_paths`, `event_iri`, `flywheel-shoot-start-boost`, `fuel-sim`,
  `module-pos-fix`, `poof-kalman-filter`, `single-source-pose-states`, `state-machine-docs`,
  `stateless-alliance-flip`, `feat/sim-physics`, `sisyphus/*`, four stashes.
- **Docs site:** `docs-recursion-wt` has one unpushed commit; `docs-agents-wt` has uncommitted Claude files.
- **`sisyphus-wt`** (6.8 GB): branches are unpushed and eight sessions hold reports that are not in git.

## Tested, and not tested

| Tested | Not tested |
| --- | --- |
| MW-Lib beta: 338 tests | A real robot, Systemcore or real motors |
| `mainbot-base`: full build and tests | The JitPack build of the beta branch, and CI (both need a push) |
| `mainbot-base` in simulation: auto, teleop driving, brake, utility, choosing an auto and pressing a button over the network, replay of a compressed log runs to the end. The stick drives into the field as blue and as red | Following a Choreo path, vision, a real dashboard or driver station, vendor logs, power board data from a real board |

## Before kickoff

- [ ] Merge #184, then #183, #181 and #182, and publish an MW-Lib pre-release for 2027
- [ ] Point `mainbot-base` at that release, check CI, merge it
- [ ] Update laptops: WPILib 2027 beta, FIRST Driver Station, Phoenix Tuner. The beta asks for Windows 11,
      Ubuntu 26.04 or macOS 15
- [ ] Put the 2027 image on a Systemcore and drive a robot with `mainbot-base`
- [ ] Release Mariner with 2027 support, and add the 2027 field image to it at kickoff
- [ ] Make the vision coprocessor send centre-frame poses
- [ ] After kickoff: update Choreo, then draw the first path
- [ ] On the first Systemcore: check odometry times, the USB log and its `.hoot` data
- [ ] Retune `VISION_STD_DEV` on a real robot, now that each camera pose is used once
- [ ] Rebuild the Elastic layout, with the new log names
- [ ] Move the first items in [mainbot-to-mwlib.md](mainbot-to-mwlib.md)
- [ ] Check again for Choreo, PhotonLib, Playing With Fusion and Grapple releases
