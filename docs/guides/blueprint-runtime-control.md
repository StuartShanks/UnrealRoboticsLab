# Blueprint control of the manager-owned MuJoCo runtime

`UMjRuntimeControlComponent` is a thin reflected adapter over `FMjSimulationRuntime`.
Add it to a persistent director actor, not the imported articulation: the manager can
retire authoring actors after installing the compiled scene.

After manager BeginPlay, call `AcquireControl` and check its Boolean result and
`OutError`. A local session claims exclusive control of the installed generation;
a competing controller is refused. Resolving this component does not create a model,
start a bridge, or introduce a simulation loop.

- `SetRunning`: selects the existing freerun/stepped clock. False pauses automatic advancement.
- `ResetSimulation`: authorized reset of the installed world model.
- `SetActuatorValue`: sets one scalar actuator by its **exact compiled name**, preserving
  all other actuator controls. Existing runtime validation enforces finite values and ranges.
- `ReadBodyPosition`: reads a consistent Cartesian snapshot by exact body name.
  Output is MuJoCo world coordinates: right-handed, metres, Z up; not Unreal centimetres.
- `GetBodyNames` and `GetActuatorNames`: inspect installed names, including articulation prefixes.
- `ReleaseControl`: restores values this component first observed for actuators it wrote,
  then releases its claim. EndPlay/component destruction also release. Stale claims cannot
  mutate a replacement generation or another controller's session.

Callers must check failure outputs and reacquire after model replacement. Reset and pause
are deliberate changes to the shared world; releasing control does not reset the model or
restore the clock mode. Releasing restores the originally observed actuator controls, which
may be nonzero. Read-only queries do not require a control claim.

For a force demo, an ordinary MuJoCo site motor can apply a force to its parent body.
This is authored MJCF content passed through the existing importer/generated bindings,
not a new direct-body-wrench API. The demo uses a torso site and gear `1 0 0 0 0 0`:
scalar control is newtons along site-local X. Other actuators have their own units.

A Blueprint Delay uses game time; a force switched off after a delay is a demonstration,
not an exact impulse/timing guarantee for the runtime's bounded freerun clock. Precise
simulation-step timed wrenches belong in the existing interaction/control infrastructure.

Verified on the isolated UE 5.9 AuditHost: native automation
`URLab.Runtime.BlueprintControl.SessionAndActuator`, followed by MCP-authored PIE push and
no-push trials. No engine patch is needed. Older engine versions have not been built for
this addition.
