# 2027 season pack (preview)

The 2027 preview pack pins WPILib `2027.0.0-alpha-8` on the Systemcore ABI (Java 25, `gradlerio-modern`)
and currently ships Team Overture 7421's internal **STORMY SEAS** training game plugin
([`game/`](game/README.md)) until the official 2027 FRC game releases. Everything the emulator knows
about this year is read from [`season.json`](season.json) ([season packs](../../docs/reference/seasons.md)).

- Probe samples for the real-robot end-to-end tests: [2027 samples](../../samples/season_2027/README.md).
- STORMY SEAS training sample robots and two-robot demo match: [STORMY SEAS samples](../../samples/stormy_seas/README.md)
  and [demo guide](../../docs/guides/stormy-seas-demo.md).
- Limits of the pinned preview (C++ PhotonLib, Phoenix coverage): see the
  [bridge compatibility reference](../../docs/reference/bridges.md#photonvision).
- Replacing the training game with the official 2027 game later only requires swapping `game/`; see
  the [game plugin guide](../../docs/guides/game-plugins.md).
