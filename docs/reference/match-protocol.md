# Multiplayer Match Protocol and Replication Reference

Read this when changing multiplayer wire messages, cryptography, state replication, or client-side
reconciliation. For the outer UDP relay framing, see [Relay envelope](relay-envelope.md).

## Roles and topology

A match has up to **6 playing robots** (one per WPILib alliance station `Red1`–`Blue3`, uneven
alliances allowed) plus up to **6 watch-only spectators** (toggleable by the host):

- **Host (`MultiplayerHost`):** runs the authoritative `MatchWorld` (field, game pieces, scoring,
  robot-vs-robot contact) and `MatchController` (Practice timeline: Countdown → Auto → Gap → Teleop
  → Ended). The host always plays a robot of its own.
- **Emulator client (`ClientRole::EmulatorPlayer`):** another `wpiemu_app` running its own
  unmodified robot code in local 5 ms lock-step against a local predictive `MatchWorld` replica;
  simulates its own motors, PIDs, drivetrain, and mechanisms locally and streams chassis kinematics,
  wheel angles, and mechanism states at 50 Hz while receiving host Driver Station state and
  host-authoritative world snapshots.
- **Simplified client (`ClientRole::SimplifiedPlayer`):** standalone `wpiemu_client` (no robot
  process, JVM, or WPILib) driving a player-supplied `robot.json` through `ManualBrain` in a local
  predictive `MatchWorld` replica; streams joystick inputs at 50 Hz.
- **Spectator (`ClientRole::Spectator`):** watch-only client rendering smoothly interpolated robot
  and game-piece snapshots without local physics simulation.

## Channels and wire contracts

Data contracts live in `sdk/include/wpiemu/sdk/net/match_messages.h`; bounded hostile-input-safe
codecs live in `net/src/match_codec.cpp`. Exact match on `kMatchProtocolVersion` and `appVersion`
is required to join (no compatibility shims).

- **Reliable-ordered control (RUDP Ch 0, up to 64 KiB fragmented):** `JoinRequest` (carries
  preferred alliance and optional starting pose), `JoinAccept`, `JoinReject`, `RosterUpdate`,
  `RobotSpecSync` (carries resolved starting pose), `ReadyState`, `HostAdmin`, `ClientLobbySetup`
  (lobby alliance and starting-position change request validated against `IGameModule::validateStartPose`
  and teammate separation), `LobbySetupResult`, `MatchControl`, `SoundCueEvent`.
- **Unreliable-sequenced client upstream (RUDP Ch 1, 50 Hz):** `ClientInputFrame`,
  `ClientActuatorFrame`, `ClockPing` / `ClockPong`.
- **Unreliable host-to-room broadcast (50 Hz, MTU-bounded ≤ 1200 B):**
  - `WorldCoreSnapshot`: sequence, host sim time, match phase/remaining time, red/blue scores, FMS
    game message, up to 6 quantized robot poses/velocities/wheels/mechanisms, and numeric HUD summary.
  - `WorldEntityChunk`: priority dirty/moving game pieces first, plus round-robin sleeping-field
    sweep and despawned entity IDs (up to 60 quantized entities per datagram, 0.5 mm position and
    1 mm/s velocity resolution).

## Cryptography and threat model

Implemented privately in `net/src/crypto.cpp` using Monocypher (CC0 / BSD-2) and OS CSPRNG:

- **Invite secret:** 128-bit random secret encoded in Crockford Base32 (`wpiemu://relay/...` or
  `wpiemu://direct/...`). Domain-separated BLAKE2b derives `roomId` (16 B), `hostJoinToken` (32 B),
  `clientJoinToken` (32 B), and `roomPsk` (32 B). The relay never sees the invite secret or `roomPsk`.
- **Unicast links (`PairwiseCipher`):** ephemeral X25519 key exchange authenticated with `roomPsk`
  derives directional XChaCha20-Poly1305 keys with 64-bit monotonic counters and a 2048-bit replay
  window.
- **Broadcast snapshots (`BroadcastCipher`):** encrypted once with a per-room XChaCha20-Poly1305 key
  (for O(1) host upload through relay fanout) and signed with a per-room EdDSA host key so malicious
  room members cannot impersonate the host.

## Hybrid prediction and reconciliation

Every playing client simulates the full world locally (0 ms local input response). The host echoes
each peer's `lastProcessedClientSeq` in `WorldCoreSnapshot`, allowing lag-compensated reconciliation
against the client's historical pose ring buffer (`ownPoseHistory_`) so normal driving, acceleration,
braking, and turning incur zero round-trip pullback:

- **Own robot (`EmulatorPlayer`):** client owns its local drivetrain & mechanism simulation; host
  tracks the robot through its Box3D body (enforcing walls, bumps, fuel, robot-vs-robot contact, and
  FMS disable) and applies clamped mechanism states so game zones (intakes, shooters, hoods, turrets)
  match the client. Client only blends/snaps when genuine host-side collision divergence exceeds
  `0.15 m` / `10°` (`alpha = 0.25`, velocity preserved, snap `> 0.75 m`).
- **Own robot (`SimplifiedPlayer`):** lag-compensated deadband `0.08 m` / `5°`, blend `0.30`, snap
  `0.65 m`.
- **Remote robots:** deadband `0.01 m`, blend `0.35`, snap `0.50 m`, plus synced mechanism positions.
- **Dynamic game pieces (`IGameState::reconcileEntities`):** deadband `0.03 m`, blend `0.35`, snap
  `0.40 m`; spawns and despawns follow the host authoritatively.
- **Scores, match clock, and sound cues** are strictly host-authoritative.

## Disconnects and rejoin

When a playing client drops mid-match, its robot remains on the field disabled while the match
continues. Reconnecting with the `rejoinToken` issued in `JoinAccept` restores the player's exact
`RobotId` and alliance station and resyncs world state.
