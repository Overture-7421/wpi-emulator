# Multiplayer Practice Matches Guide (3v3)

This guide explains how to host a 3v3 practice match, join from another `wpiemu_app` running robot
code, or join with the standalone simplified client (`wpiemu_client`). For protocol details, see
[Match protocol reference](../reference/match-protocol.md); for relay infrastructure, see
[Azure relay guide](relay-azure.md).

## Relay server configuration

Remote matches are enabled by default in `wpiemu_app` (**File > Start remote match…**) and connect
to the **Official (Production)** relay server automatically.

To switch servers:

1. Open **File > Settings… > General**.
2. Under **Remote Matches**, release builds use **Official (Automatic)** or **Custom server** (and
   direct LAN / VPN connections are also available directly from the Remote Match dialog).
   Development builds also expose a **Development (Testing)** relay preset.
   The custom server address field only appears when **Custom server** is chosen.
3. Click **OK**.

## Hosting a match

1. Optionally open your robot project in `wpiemu_app` (if no project is open, you can still host
   and drive manually with keyboard or gamepad), then open **File > Start remote match…**.
2. On the **Host Match** tab, pick the season game or the plain default FRC field, leave
   **Connection** on **Online Relay** (or choose **Direct IP (LAN / VPN)** / **Custom Relay Server**),
   and choose whether to allow watch-only spectators (up to 6). If a robot project is open, `wpiemu_app`
   automatically runs its robot code.
3. Click **Create Room**. The lobby window hides automatically and `wpiemu_app` switches straight
   into its normal **Run** view with a compact multiplayer banner at the top. Click **Copy Code** to
   share the room code with players (for custom relay servers or direct LAN hosting, an invite link
   is copied instead).
4. Once inside the match **Lobby**, players choose their **Alliance** and **Starting Position**
   directly from the **Run** view's **BLUE / RED** and **Start position** controls (including
   season-legal presets, legal custom positions from `robot.json`, or a custom pose dialog with live
   legality feedback). The host enforces that year's game plugin starting rules
   (`IGameModule::validateStartPose`, e.g., 2026 REBUILT G303 bumpers overlapping the alliance's
   Robot Starting Line without contacting the Bump, Hub, Trench posts, or another robot) and rejects
   illegal or overlapping placements. Click **Lobby & Roster…** at any time to open the dedicated
   in-match Lobby window for the room code, live roster, station assignment, and kicking peers.
5. From the **Run** view's Driver Station, the host can select **Auto**, **Teleop**, **Test**
   (untimed free play — click **Enable** / **Disable** at any time without waiting for Ready), or
   **Practice** (once every player clicks **Ready**, click **Start Match** to run the real-time
   Practice timeline Countdown → Auto → Gap → Teleop → Ended), and press **E-STOP MATCH** (`Space`)
   to abort. Pause, step, and time scale are disabled during a remote session.

## Joining from another `wpiemu_app` (with robot code)

1. Open your team's robot project and open **File > Start remote match… > Join Match**.
2. Paste the host's room code (or full `wpiemu://...` invite link), enter a display name, choose
   **Online Relay**, **Direct IP (LAN / VPN)** (with the host's IP and port), or **Custom Relay Server**,
   and click **Join Match**. `wpiemu_app` automatically uses the opened robot project and code, and you
   can switch your alliance and legal starting position once inside the live 3D lobby.
3. The lobby hides and `wpiemu_app` reuses its normal **Run** view to show the live 3v3 match while
   your unmodified WPILib robot code runs in local 5 ms lock-step. The Driver Station clearly shows
   **Driver Station controlled by match host (FMS)** with read-only live match status, a **Ready for
   Match** button, and joystick/console access.

## Joining with the simplified client (`wpiemu_client`)

`wpiemu_client` is a lightweight standalone desktop app that needs no robot project, JVM, or WPILib.
Download it standalone from the GitHub release:

- **Windows:** run `wpi-emulator-client-<version>-windows-x64.exe` (adds Start Menu and Desktop
  shortcuts for **WPI Emulator Client**) or unzip `wpi-emulator-client-<version>-windows-x64.zip`
  and run `bin\wpiemu_client.exe`.
- **Linux:** make `wpi-emulator-client-<version>-linux-x86_64.AppImage` executable and launch it.

1. Launch **WPI Emulator Client** (`wpiemu_client`).
2. Enter the **Room code** from the host (or a `wpiemu://...` link for direct LAN / custom servers),
   set your display name, and choose **Drive a robot (simplified client)** or **Spectate (watch-only)**.
3. When driving, optionally load any `robot.json` (**Load robot.json…**) and customize drive axes
   and mechanism button bindings (**Configure Controls…**). Out-of-range robot specs are clamped to
   plausible FRC limits.
4. Under **Server**, release builds use **Official Relay (Automatic)** (or **Custom Server**);
   development builds also include **Development Relay**. Click **Join Match**. The match screen
   shows the live 3D field with a simplified Driver Station bar (**Ready for Match** and **Controls /
   Joysticks…**), gamepad (SDL2) and keyboard driving, and replicated game pieces, HUD, and sounds.
5. If disconnected mid-match, your robot is disabled while the match continues; click **Rejoin** to
   reclaim your exact station.

## Troubleshooting UDP connectivity

Multiplayer uses UDP exclusively for low latency. Some school or corporate firewalls block outbound
UDP port `7777`:

- Use **Check Connection** in `wpiemu_client` (or `WpiEmu.Relay.Probe`) to verify UDP access to the
  relay before a match.
- On a local network where internet UDP is blocked, use **Direct IP (LAN / Localhost)** hosting.
