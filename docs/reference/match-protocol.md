# Multiplayer Match Protocol and Replication Reference

Read this when changing multiplayer wire messages, cryptography, state replication, or owner-authoritative
multi-robot simulation. For the outer UDP relay framing, see [Relay envelope](relay-envelope.md).

## Roles and topology

A match has up to **6 playing robots** (one per WPILib alliance station `Red1`–`Blue3`, uneven
alliances allowed) plus up to **6 watch-only spectators** (toggleable by the host):

- **Host (`MultiplayerHost`):** runs the authoritative `MatchWorld` (field, game pieces, scoring,
  robot-vs-robot contact) and `MatchController` (Practice timeline: Countdown → Auto → Gap → Teleop
  → Ended, plus untimed free play). The host always plays a robot of its own with exact solo physics
  parity (`buildChassisBody` + `PhysicsCouplingDriver`).
- **Emulator client (`ClientRole::EmulatorPlayer`):** another `wpiemu_app` running its own
  unmodified robot code in event-driven 1:1 5 ms lock-step against its own local robot simulation
  with exact solo physics parity; streams compact `OwnerRobotStateMsg` (pose, velocity, wheels,
  mechanisms, synchronized `clientNetTimeUs`) at 50 Hz.
- **Simplified client (`ClientRole::SimplifiedPlayer`):** standalone `wpiemu_client` (no robot
  process, JVM, or WPILib) driving its robot locally at 200 Hz through `ManualBrain` with exact
  solo physics parity; streams the exact same `OwnerRobotStateMsg` at 50 Hz.
- **Spectator (`ClientRole::Spectator`):** watch-only client rendering smoothly interpolated
  (cubic Hermite + parabolic ballistic) robots and game pieces without local physics simulation.

## Channels and wire contracts (Protocol v2)

Data contracts live in `sdk/include/wpiemu/sdk/net/match_messages.h`; bounded hostile-input-safe
codecs live in `net/src/match_codec.cpp`. Exact match on `kMatchProtocolVersion` (`2`) and
`appVersion` is required to join (no backwards-compatibility shims).

- **Reliable-ordered control (RUDP Ch 0, paced 32-packet sliding window matching 32-bit SACK, up to 64 KiB fragmented):**
  `JoinRequest` (carries preferred alliance, optional starting pose, and stripped compact
  `robotConfigJson`), `JoinAccept` (carries monotonic `hostNetTimeUs`, `poseEpoch`, and game-agnostic
  `ReplicatedEntityGroupDesc` metadata), `JoinReject`, `RosterUpdate`, `RobotSpecSync` (stripped
  remote-proxy spec), `RobotRemoved`, `ReadyState`, `HostAdmin`, `ClientLobbySetup`,
  `LobbySetupResult`, `MatchControl` (with scheduled future `scheduledTransitionNetTimeUs` for
  simultaneous enable across all peers), `RobotTeleport` (discrete authoritative reset/recovery),
  `SoundCueEvent`, and `EntityLifecycle` (reliable entity spawns, despawns, and resets).
- **Unreliable-sequenced client upstream (RUDP Ch 1, 50 Hz):** `OwnerRobotState` (unified for
  both `EmulatorPlayer` and `SimplifiedPlayer`), `ClockPing` / `ClockPong` (tracking strictly
  monotonic `hostNetTimeUs`, RTT, and jitter).
- **Unreliable host-to-room broadcast (MTU-bounded ≤ 1200 B):**
  - `WorldCoreSnapshot` (50 Hz): sequence, monotonic `hostNetTimeUs`, `matchSimTimeUs`, phase,
    `poseEpoch`, red/blue scores, FMS game message, and up to 6 quantized robot poses/velocities/wheels/mechanisms
    (HUD separated so 6 full robots stay well under MTU).
  - `WorldHudUpdate` (10 Hz + immediate on phase/FMS change): field-wide authoritative HUD values
    (numbers, booleans, and strings) and live entity count.
  - `WorldEntityChunk` (50 Hz): dirty/moving game pieces first plus a guaranteed reserved sleeping-sweep
    slice (up to 60 quantized entities per datagram, 0.5 mm position and 1 mm/s velocity resolution).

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

## Owner-authoritative robots, proxies, and game-agnostic replication

Every playing peer simulates **its own robot** locally at 200 Hz with exact solo physics parity
(0 ms input response, zero continuous round-trip pose pullback even at 100+ ms RTT). Authoritative
host overrides happen only via discrete `RobotTeleport` / `MatchControl(resetWorld)` events stamped
with a monotonic `poseEpoch` (lobby placement, match start/reset, or out-of-bounds safety recovery).

- **Remote robots (`isProxy = true`):** represented on other peers and on the host as drivetrain-free
  equal-mass Box3D dynamic hulls (no local 0 V wheel braking), steered by traction-limited horizontal
  forces (~1.15 g) plus upright roll/pitch stabilization and field safety bounds. Remote visuals use
  jitter-adaptive cubic Hermite interpolation (`SnapshotInterpolator`) continuously blended via
  smoothstep toward the contact-resolved proxy during bumper-to-bumper contact, with wheels anchored
  to chassis-local hubs.
- **Game pieces (100% game-agnostic):** Host runs the authoritative `IGameState` (including fair
  earliest-timestamp lag-compensated intake arbitration and owner-pose shoot-on-the-move lead via
  `sdk::RobotView`). Clients do not duplicate hundreds of Box3D game-piece bodies; they render
  smooth Hermite/parabolic-arc interpolated pieces driven by reliable `EntityLifecycle` + 50 Hz
  `WorldEntityChunk` updates and generic `ReplicatedEntityGroupDesc` descriptors.
- **Scores, match clock, held-piece counts, and sound cues** are strictly host-authoritative.

## Disconnects and rejoin

When a playing client drops mid-match, its robot remains on the field disabled while the match
continues. Reconnecting with the `rejoinToken` issued in `JoinAccept` restores the player's exact
`RobotId` and alliance station and resyncs world state.

