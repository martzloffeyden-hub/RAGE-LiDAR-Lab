# Host impulse acknowledgement

`HostAckGate` closes one rigid-host exchange against the existing native token ledger. It uses the original SHVDN port for dispatch and separates a completed native call, a measured host response and the external solver's commit. The gate is single-owner and borrows the `HyExchange`. Maintain one gate and one outstanding host command per exchange.

## Build and reproduce

With the existing hybrid native build and Windows x64 .NET Framework compiler available, run from this directory.

```powershell
.\Build-HostAck.cmd
```

The executable loads `HybridExchange.dll` and compiles the existing fake host together with the same production gate and port source. The ledger calculates the proposed wrenches and checks their eventual disposition. The fixture supplies an independently specified host response. The wrapper and game executable are absent from the running bench.

For the optional managed library, build the existing `RageWrenchPort.dll` and `HybridNative.Interop.dll` first, then pass a separately obtained `ScriptHookVDotNet3.dll` path to the same command. The library compiled against SHVDN 3.7.0.188 and was left unloaded. The portable source and fixture have no binary redistribution requirement.

## Transaction contract

1. Prepare the fixed window using the native ledger. Supply the returned window and host wrench to `Issue` with a fresh capture taken just before dispatch. Keep a single monotone nanosecond clock, use the same calibrated lease and avoid applying the external command before the gate admits it. A token or window mismatch is ignored. A live token rejected before transport is acknowledged as `NotApplied`.
2. `Issue` converts an impulse `J` in N·s and angular impulse `K` in N·m·s into expected changes. The linear prediction is `g * J`. The angular prediction is `R * C * R^T * K`, where `C` has the local calibrated angular-response columns and `R` is the normalized pre-dispatch quaternion. Rotate the local reference-to-COM offset into the same world frame before dispatch. Calibration expires with its entity generation or model.
3. Give `Observe` later captures of that lease. Account for passive and known background motion from the pre-dispatch capture through the new capture, in world units. Set `bounded` only when the observation model and an independently checked noise bound cover that interval. Residuals must fit the absolute linear and angular tolerances together. Each commanded channel must have a predicted magnitude greater than twice its tolerance before it can be issued. This separates the expected-effect and zero-effect balls. Quaternions with opposite signs represent the same orientation. Larger orientation changes break the calibrated comparison.
4. `AwaitingExternal` permits the caller to verify or commit the external-side result, then call `ConfirmExternal`. A matching host sample leaves the native tick unchanged until that confirmation. A zero measurement permits more observations through the deadline. A partial dispatch, an ambiguous observation, an external failure or a missed deadline after possible dispatch faults the native ledger. `Poll` checks the deadline even in the absence of samples.
5. `Reconcile` explicitly follows an owner comparison of both authorities. The native clock reports how many complete fixed steps it discards. Token history survives reconciliation. Treat an interrupted multi-call force application as a potentially applied command throughout recovery.

## Verified controls

The native solver produces a host wrench of −2 N·s along X and +4 N·m·s along Z. A 90° rotation about world Y maps the local X response gain of 0.25 onto world Z. The test therefore expects −1 m/s and +1 rad/s. It deliberately supplies +4 rad/s to exercise the wrong-basis case. An approximately 9 mm/s linear residual and 7.3 mrad/s angular residual both satisfy the 0.02 per-channel bounds in the delayed positive control. The tolerance values are synthetic.

The bench observes zero response after dispatch, later accepts an in-bound response and leaves the ledger pending until the external confirmation. It also checks replay, stale captures, generation changes, lost identity mid-plan, external failure, passive uncertainty and explicit rebase. The CSV includes 27 assertions and measurements, with additional internal checks for native clock state and actual fake-host writes. [Synthetic results](evidence/host-ack.csv)

The gate sees externally supplied measurements. Identical motion from an unmodeled impulse can defeat attribution if the caller marks that observation bounded. Runtime calibration, latency and collision ownership in RAGE remain open. This gate covers one host lease per exchange token. A multi-entity host batch needs to verify each participant before retiring a single combined token.
