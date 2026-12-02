# Multiplayer Practice Matches Guide (3v3)

This guide explains how to host a 3v3 practice match, join from another `wpiemu_app` running robot
code, or join with the standalone simplified client (`wpiemu_client`). For protocol details, see
[Match protocol reference](../reference/match-protocol.md); for relay infrastructure, see
[Azure relay guide](relay-azure.md).

## Enabling multiplayer in the main emulator

Multiplayer UI in `wpiemu_app` is behind an **Experimental** toggle (off by default):

1. Open **File > Settings… > General**.
2. Tick **Enable experimental 3v3 multiplayer (Host / Join)**.
3. Optionally choose the **Relay server** (**Official (Production)**, **Development (Testing)**, or
   **Custom server** — the server address field only appears when **Custom server** is chosen).
4. Click **OK**. **File > Multiplayer (3v3)…** now appears.

## Hosting a match

1. Open your robot project in `wpiemu_app` and open **File > Multiplayer (3v3)…**.
2. On the **Host Match** tab, pick the season game or the plain default FRC field, leave
   **Connection** on **Online Relay** (or choose **Custom Relay Server** / **Direct IP**), and
   choose whether watch-only spectators (up to 6) are allowed.
3. Click **Create Room**, then **Copy Code** to share the room code with players (for custom relay
   servers or direct LAN hosting, an invite link is copied instead).
4. Players choose a preferred alliance; the host auto-assigns the first open station (`Red1`–`Blue3`)
   and can reassign stations or kick peers from the roster.
5. Once every player clicks **Ready**, click **Start Match** to run the real-time Practice timeline
   (Countdown → Auto → Gap → Teleop → Ended). Pause, step, time scale, and reset are disabled during
   a live match.

## Joining from another `wpiemu_app` (with robot code)

1. Open your team's robot project and open **File > Multiplayer (3v3)… > Join Match**.
2. Paste the host's room code (or full `wpiemu://...` invite link for direct LAN / custom servers),
   enter a display name and preferred alliance, and click **Join Match**.
3. Click **Ready** when prepared. Your robot code runs unmodified in local 5 ms lock-step against
   your local predictive world while staying synchronized with the host.

## Joining with the simplified client (`wpiemu_client`)

`wpiemu_client` is a lightweight desktop executable that needs no robot project, JVM, or WPILib:

1. Launch `wpiemu_client`.
2. Enter the **Room code** from the host (or a `wpiemu://...` link for direct LAN / custom servers),
   set your display name, and choose **Drive a robot (simplified client)** or **Spectate (watch-only)**.
3. When driving, optionally load any `robot.json` (**Load robot.json…**) and customize drive axes
   and mechanism button bindings (**Configure Controls…**). Out-of-range robot specs are clamped to
   plausible FRC limits.
4. Under **Server**, pick **Official Relay**, **Development Relay**, or **Custom Server** (server
   address and port inputs only appear for **Custom Server**), then click **Join Match**. Gamepad
   (SDL2) and keyboard inputs work out of the box, and all field elements, robots, game pieces, HUD
   values, and sound cues are replicated.
5. If disconnected mid-match, your robot is disabled while the match continues; click **Rejoin** to
   reclaim your exact station.

## Troubleshooting UDP connectivity

Multiplayer uses UDP exclusively for low latency. Some school or corporate firewalls block outbound
UDP port `7777`:

- Use **Check Connection** in `wpiemu_client` (or `WpiEmu.Relay.Probe`) to verify UDP access to the
  relay before a match.
- On a local network where internet UDP is blocked, use **Direct IP (LAN / Localhost)** hosting.
