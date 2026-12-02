# 0019: Isolated page demo adapters and host contract tests

Read this when considering merging `IEditorBackend` into `IRuntimeHost` or replacing `FakeRunBackend` with `core` simulation.
Prerequisite: [Architecture](../ARCHITECTURE.md) and [0011](0011-one-host-contract.md).

## Status
Accepted.

## Rationale
[0011](0011-one-host-contract.md) shares `IRuntimeHost` across runtime-facing composition so process state has one authority. However, linking `app/editor` to `app/contract` or linking either `app/editor` or `app/runview` to `core` would pull simulation and Box3D into isolated page targets (`wpiemu_editor_demo`, `wpiemu_runview_demo`) and page tests. Conversely, hiding stateful device reconciliation inside a shell adapter or letting a demo host adapter drift from `RealRuntimeHost` weakens test confidence.

## Decision
Keep `IEditorBackend` as the editor page seam and `FakeRunBackend` as the standalone demo and UI adapter so page targets stay decoupled from `core`. Keep stateful device and warning reconciliation inside `app/editor` rather than in the shell adapter, and lock `IRuntimeHost` invariants with a shared contract test suite run against both `FakeRunBackend` and `RealRuntimeHost`.

## Trade-offs
`FakeRunBackend` retains lightweight demo kinematics that do not prove physical fidelity, and `app/shell` retains a thin persistence and signal adapter for the editor. In return, standalone page demos and fast UI tests remain `core`-free while reconciliation logic and host invariants are verified once.

Current page ownership lives in [Application](../reference/app.md).
