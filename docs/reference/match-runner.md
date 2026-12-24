# Headless match runner (`wpiemu_matchrunner`)

**Read this when:** automating reproducible robot matches, driveability benchmarks, or scripted
physics experiments without the Qt UI.

## Invocation

```text
wpiemu_matchrunner --scenario <scenario.json>
wpiemu_matchrunner --version
```

The runner loads `<projectDir>/robot.json`, applies optional in-memory scenario overrides (without
modifying the project), runs the robot project headlessly, and writes output files into `outputDir`.

## Scenario JSON schema

| Key | Type | Default | Description |
|---|---|---|---|
| `projectDir` | string (required) | - | WPILib robot project directory containing `robot.json`. |
| `outputDir` | string (required) | - | Output directory for `truth.csv`, `hud.csv`, `hud.json`, `meta.json`, `robot.log`. |
| `variant` / `name` | string | `"default"` | Metadata labels echoed into `meta.json`. |
| `mode` | string | `"practice"` | `"practice"` (full season match), `"auto_only"`, `"benchmark"` (open carpet B0-B9), or `"script"` (open carpet with scripted driver). |
| `alliance` | string | `"blue"` | `"blue"` (`Blue1`) or `"red"` (`Red1`). |
| `seed` | integer >= 1 | `1` | Deterministic seed for synthetic driver noise. |
| `launchMode` | string | `"direct"` | `"direct"` (`simulateExternal`) or `"gradle"` (Gradle init script). |
| `timeScale` | number >= 0 | `0.0` | `0.0` runs uncapped lock-step; `> 0` paces ticks at `fixedStepUs / timeScale` (`1.0` = real time). |
| `realtimeClock` | boolean | `false` | When `true`, launches the robot with `WPIEMU_CLOCK=realtime`. |
| `durationS` | number > 0 | mode default | Overrides active-phase duration (s). |
| `tailDisabledS` | number >= 0 | `0.0` | Extra disabled phase (s) appended after the active run (e.g., to measure coast roll-out). |
| `startPose` | object | project config | `{ "xM", "yM", "headingRad" }` overriding spawn placement. |
| `readyFile` / `startedFile` | string | empty | Handshake files for an external NetworkTables companion to configure choosers while paused. |
| `driver` | object | `{ "type": "synthetic" }` | `{ "type": "synthetic" | "script" | "none", "segments": [...] }`. Each segment has `startS`, `endS`, axes (`lx`, `ly`, `rx`, `lt`, `rt`), buttons (`lb`, `rb`, `btnA`, `btnB`, `btnX`, `btnY`, `view`, `menu`), and `phaseLabel`. |
| `disturbances` | array | `[]` | Timed external chassis wrenches: `{ "startS", "durationS", "forceN": [x,y,z], "torqueNm": [x,y,z], "robotRelative": false }`. Active wrenches sum and apply through `ISimController::setExternalWrench`. |
| `worldOverrides` | object | `{}` | In-memory overrides for `tireMu`, `couplingGearRatio`, `massKg`, `comHeightM`, `batteryResistanceOhm`, `batteryNominalV`, `mainBreakerEnabled`, `mainBreakerRatingA`, `cameraPosNoiseM`, `cameraYawNoiseDeg`, `terrainPatches`, and `gamePluginId`. |
| `extraEnv` | object | `{}` | Extra environment variables forwarded to the robot process. |

## Outputs

- `truth.csv`: 50 Hz ground-truth chassis pose/velocities (including `pitch_rad`, `roll_rad`, `wx`, `wy`),
  battery/PDH/breaker telemetry (`pdh_total_a`, `breaker_heat`, `breaker_tripped`), wheel loads, slip,
  forces, drive currents, coasting wheel count (`wheels_coasting`), steer angles (`fl/fr/bl/br_steer_rad`),
  and driver stick state.
- `hud.csv`: 50 Hz time series of every numeric/boolean HUD key emitted by the active game plugin.
- `hud.json`: final snapshot of every HUD key (numbers, booleans, strings) regardless of game plugin.
- `meta.json`: summary metrics (`totalAh`, `driveAh`, `distanceM`, `minBattV`, `brownouts`, `peakBreakerHeat`,
  `breakerTripped`, `scoreOwn`, `scoreOpponent`, `hud`, `speedup`, timing flags).
- `robot.log`: captured robot stdout/stderr and emulator log lines.
