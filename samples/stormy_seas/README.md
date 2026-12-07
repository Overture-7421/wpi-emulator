# STORMY SEAS Sample Robots (WPILib 2027.0.0-alpha-8 + OvertureLib)

Two Java 25 training robots built on **OvertureLib** (`2027-Migration`, published to `mavenLocal` as `2027.0.0-v5`) and **WPILib `2027.0.0-alpha-8`**:

- **`cannoneer/`** — Boulder specialist (intake, cannon launcher, plank-press arm). Plays Red 1 in the demo match.
- **`raider/`** — Doubloon specialist (wide cube intake, over-the-guardrail Vault launcher, plank-press arm). Plays Blue 1 in the demo match.
- **`shared/stormy_seas_apriltags.json`** — WPILib `AprilTagFieldLayout` JSON matching the 16 `game_2027` AprilTags.
- **`demo/run-demo.ps1`** — Builds both robots and launches two `wpiemu_app` instances on localhost Direct IP with automatic host/join/ready/start.

## Prerequisites

1. JDK 25 installed (`java -version`).
2. Publish OvertureLib `2027-Migration` to `mavenLocal`:
   ```powershell
   .\gradlew.bat publishToMavenLocal "-PpubVersion=2027.0.0-v5" --no-daemon
   ```
3. Build `wpi-emulator` with the 2027 extension (`WPIEMU_SEASONS=all` or `WPIEMU_WPILIB_SEASON=2027`).

See [STORMY SEAS demo guide](../../docs/guides/stormy-seas-demo.md) for the expected match timeline and verification checklist.
