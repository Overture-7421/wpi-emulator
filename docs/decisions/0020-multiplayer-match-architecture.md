# 0020: Host-authoritative 3v3 matches and predictive client replicas

Read this when changing multi-robot ownership, client prediction, or match replication.
Prerequisite: [Architecture](../ARCHITECTURE.md), [0004](0004-ipc-lockstep.md), and [0006](0006-single-robot-instance.md).

## Status
Accepted.

## Rationale
WPILib robot code runs in 5 ms lock-step with its local emulator and cannot wait on internet round trips or be rewound. Yet a 3v3 match (up to six robots on stations Red1–Blue3 plus hundreds of game pieces) requires one authoritative world for collisions and scoring while still feeling smooth and immediate to every player.

## Decision
Compose a shared `MatchWorld` in `core` holding one physics world, field, game state, and up to six `RobotInstance`s; single-robot simulation is the `N = 1` case. The hosting player's emulator is authoritative for all robots, game pieces, scoring, and the Practice match clock. Each robot draws actuator commands from a local robot process, a network actuator stream, or a generic manual brain (`robot.json` + input map).

Every playing client—whether another `wpi-emulator` or the standalone simplified desktop client—runs a local predictive replica of the full world (empirical 6-robot + full-field step cost is under 0.3 ms per 5 ms tick) and reconciles against host snapshots using smooth blending for small errors and hard snaps for significant divergence; spectators interpolate without local simulation. Snapshots broadcast at 20 Hz as one MTU-safe core datagram (clock, scores, HUD, sound cues, all robots) plus priority/round-robin entity-chunk datagrams for game pieces.

## Trade-offs
The simplified client links `wpiemu_core` for local prediction (still without robot processes, JVM, or WPILib), and state correction cannot rewind unmodified robot code. In return, input feels local under ~60 ms RTT while scores, contact outcomes, and all game pieces stay consistent with the host.
