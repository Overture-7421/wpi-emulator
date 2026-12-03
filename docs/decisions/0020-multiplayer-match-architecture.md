# 0020: Owner-authoritative robots with host-authoritative 3v3 match world

Read this when changing multi-robot ownership, client simulation, or match replication.
Prerequisite: [Architecture](../ARCHITECTURE.md), [0004](0004-ipc-lockstep.md), and [0006](0006-single-robot-instance.md).

## Status
Accepted (updated for Protocol v2).

## Rationale
WPILib robot code runs in 5 ms lock-step with its local emulator and cannot wait on internet round trips or be rewound. Server-side re-simulation or continuous client pose pullback introduces latency jitter, velocity fighting, and Box3D depenetration spikes — especially under 100+ ms internet relay RTT.

## Decision
Compose a shared `MatchWorld` in `core` holding one physics world, field, game state, and up to six robots. Each playing machine (`wpiemu_app` host, `wpiemu_app` client, or standalone `wpiemu_client`) simulates **its own robot** locally with exact solo physics parity (`buildChassisBody`, `PhysicsCouplingDriver`, full drivetrain and mechanisms, event-driven 1:1 lock-step for WPILib code) and streams validated `OwnerRobotStateMsg` frames to the host at 50 Hz.

The host owns the authoritative match lifecycle (scheduled synchronized enable transitions over a strictly monotonic `hostNetTimeUs` room clock), game pieces, scoring, and sound cues, using validated owner kinematics (`sdk::RobotView`) for fair lag-compensated pickups and accurate remote shoot-on-the-move trajectories. Remote robots on peers and on the host run as drivetrain-free equal-mass dynamic proxies (no local 0 V wheel braking), paired with jitter-adaptive cubic Hermite visual interpolation and reliable game-agnostic `EntityLifecycle` + ballistic entity interpolation.

## Trade-offs
Clients never run a duplicate multi-hundred-body Box3D game-piece simulation and never suffer continuous pose pullback during normal play; discrete `RobotTeleport` events handle lobby placement, match resets, and out-of-bounds safety recovery. In return, both full robot code and lightweight manual clients feel identical to local solo runs even at 100–150 ms RTT, while game rules and scoring remain completely game-agnostic and host-authoritative.
