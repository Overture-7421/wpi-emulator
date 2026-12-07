# STORMY SEAS Demo Match Guide

This guide describes how to launch and verify the two-robot **STORMY SEAS** (`game_2027`) training demo on WPILib `2027.0.0-alpha-8`.

## Launching a local two-robot demo

Use the `--auto-host` / `--auto-join` Direct-IP CLI flags to launch two `wpiemu_app` instances locally with any two 2027 robot projects (see [User guide](../USER_GUIDE.md)):

```powershell
wpiemu_app.exe --project <red_robot> --auto-host 7788 --invite-file $env:TEMP\invite.txt --alliance red --auto-start --expect-players 2
wpiemu_app.exe --project <blue_robot> --auto-join $env:TEMP\invite.txt --alliance blue --auto-ready
```

## Expected match timeline

| Sim window | Period | Expected milestones |
|---|---|---|
| `0:00 – 0:03` | Countdown | Both robots staged on their Starting Lines (Cannoneer Red 1, Raider Blue 1). |
| `0:03 – 0:23` | **AUTO (20 s)** | Both robots cross Starting Lines (`LEAVE +4`), Cannoneer fires Boulders into Red High/Low Targets, Raider launches preloaded stolen Gold into Blue Vault, Crow's Nest Human Players begin tossing reserve Boulders. |
| `0:23 – 0:26` | Gap (3 s) | Robots disabled; AUTO scores preserved. |
| `0:26 – 2:06` | **TELEOP (100 s)** | Cannoneer triggers the external Boulder container (`>= 0.5 s` hold) and cycles Boulders; Raider crosses the Blue Corridor to raid Red Gold Doubloons and raise Power-Up Flags 1–3. |
| `2:06 – 3:06` | **ENDGAME (60 s)** | Shared Steam Whistle (`match.end_game`) plays, Human Player tosses stop (G407), THE PLANK unlocks, robots clear held pieces (G409), press a deck end down, board and balance within ±3° for 2 s (`+15/bot`, Plank turns green), Diamond Doubloons unlock, and Raider retrieves & vaults the Blue Diamond (`+8`). |
| `3:06` | **FINAL** | Match result cue plays and the console logs the `STORMY SEAS FINAL REPORT` with scores, RP, flags, fouls, Plank/Diamond status, and milestone summary. |

## Verification checklist

Watch the **Milestones** HUD widget (`LV HI LO AU F1-3 HP CT EG PL DM`) and the 3D scene:

- Oriented Gold/Diamond cubes tumble when disturbed; THE PLANK visibly tilts when pressed and levels when balanced.
- Practice DS shows `Season: 20 / 3 / 100 + 60 s` with **Reset to season** available when customized.
- Console prints `STORMY SEAS FINAL REPORT` at `FINAL`.
