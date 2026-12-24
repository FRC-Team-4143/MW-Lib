# 2027 migration log

What moved to WPILib 2027, what was cleaned up, and what is left before kickoff. Add to it as work lands.
Started 2026-12-24. All branches named here were local, not pushed, when this was written.

## Where each repo stands

| Repo | Branch | State |
| --- | --- | --- |
| MW-Lib | `feat/wpilib-2027-beta` | On the 2027 beta. 298 tests pass |
| MW-Lib | `fix/logging-keys` | Still WPILib 2026: PascalCase log keys, measured values beside targets |
| MW-Lib | `chore/merge-develop-into-2027` | Resolves PR #179's conflicts with `develop` |
| mainbot-base | `feat/2027-template` | Rebuilt on the 2027 beta. Builds, tests pass, drives in simulation |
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
- Logs are still `.wpilog`, not AdvantageKit's new compressed format.

### Fixed during the port

- **Burn RobotName** couldn't be pressed (it was telemetry). Now a tunable, with a test.
- The auto preview field stayed empty (it was sent once, before the path loaded).

## Decision needed: field coordinates

WPILib 2027 measures from the **centre** of the field with +X toward **blue**. Before, it was the blue
corner with +X toward red. Choreo's current release still draws in the blue-corner frame.

`mainbot-base` keeps the blue corner and converts the tags, all in `FieldConstants`. Tags, paths and
regions must share one frame: a mix puts poses about half a field out. Settle it before drawing the first
2027 path.

## Pull requests and branches reviewed

| Item | Finding |
| --- | --- |
| MW-Lib #179 `develop-2027` → `develop` | Good to merge once its conflicts are resolved, which `chore/merge-develop-into-2027` does. It also sets the release branch to `develop`; otherwise every release after the merge would be marked pre-release |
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
| MW-Lib beta: 298 tests | A real robot, Systemcore or real motors |
| `mainbot-base`: full build and tests | The JitPack build of the beta branch, and CI (both need a push) |
| `mainbot-base` in simulation: auto, teleop driving, brake, utility, choosing an auto and pressing a button over the network, replay of that log runs to the end | Following a Choreo path, vision, a real dashboard or driver station |

## Before kickoff

- [ ] Push the branches, merge #179, publish an MW-Lib pre-release for 2027
- [ ] Point `mainbot-base` at that release, check CI, merge it
- [ ] Update laptops: WPILib 2027 beta, FIRST Driver Station, Phoenix Tuner. The beta asks for Windows 11,
      Ubuntu 26.04 or macOS 15
- [ ] Put the 2027 image on a Systemcore and drive a robot with `mainbot-base`
- [ ] Choose the field coordinate frame
- [ ] Rebuild the Elastic layout
- [ ] Move the first items in [mainbot-to-mwlib.md](mainbot-to-mwlib.md)
- [ ] Check again for Choreo, PhotonLib, Playing With Fusion and Grapple releases
