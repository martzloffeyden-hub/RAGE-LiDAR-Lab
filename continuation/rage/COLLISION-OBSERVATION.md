# Observing articulated collision through public APIs

The copied SHVDN 3.7.0.188 assembly exposes a world-space bone position and a fragment-group index. The Cfx native definitions expose entity and model collision-streaming queries separately. A completed shape test has no bone, fragment-group, or primitive identifier. Taken together, these interfaces support an observable geometric comparison on an original two-part fixture with isolated rays. They leave per-bone collider mutation, exact collider attribution in overlapping parts, and broad-phase publication unverified.

## Static evidence from the copied assembly

REA inspected managed metadata and CIL without executing the assembly. SHA-256 `3b2cd1a998d278f584c287bb05bbe14d1699ce0e4f117b62038f25fa19427951`, MVID `a32dbbac-1878-4fa9-b84b-f2b122acb91d`. Tokens and IL offsets below are scoped to this build. The calls are shown as dispatch and marshaling evidence.

| Managed member | Build-local token | Observed call or value |
| --- | --- | --- |
| `EntityBone.Position` | `0x060002c5` | Loads native ID `0x44A8FCB8ED227738` at IL 0, owner handle at IL 15, bone index at IL 26, and calls `Function.Call` at IL 36. This is a skeleton-position sample. |
| `EntityBone.FragmentGroupIndex` | `0x060002d4` | Calls `GetFragmentGroupIndexByEntityBoneIndex` at IL 34 after checking the owner's address. This is an index mapping. |
| `Entity.FragmentGroupCount` | `0x06000212` | Calls `GetFragmentGroupCountFromEntity` at IL 13. |
| `Entity.DetachFragmentPart` | `0x06000214` | Calls `DetachFragmentPartByIndex` at IL 14. Detachment changes topology and is unsuitable for observing whether an attached collider tracks its bone. |
| `Entity.DontLoadCollision`, `Entity.AllowsFreezeWaitingOnCollision` | `0x06000218`, `0x0600021a` | Both call `IsBitSet` at IL 24. Treat them as policy flags. |
| `Entity.Matrix` | `0x060001eb` | Calls `MemDataMarshal.ReadMatrix` at IL 28. Use the public `GET_ENTITY_MATRIX` native for the root frame when the probe should rely exclusively on native calls. |
| `Entity.Exists` | `0x060002a6` | Loads `0x7239B21A38F536BA` at IL 0 and calls `Function.Call` at IL 20. |

Public declarations corroborate the [world-space bone position](https://github.com/citizenfx/natives/blob/master/ENTITY/GetWorldPositionOfEntityBone.md) and specify the [entity matrix output order](https://github.com/citizenfx/natives/blob/master/ENTITY/GetEntityMatrix.md). The upstream project publishes the [native hash enum](https://github.com/scripthookvdotnet/scripthookvdotnet/blob/main/source/scripting_v3/GTA.Native/NativeHashes.cs).

## Smallest discriminating runtime experiment

Use the original split fixture. Select a ray through the root, a ray through the child at rest, a ray through the child at the displaced pose, and a negative control. Design the child rays so only one intersects the external mesh at either pose and neither overlaps the root. Select the trace class for the fixture and record the explicit trace and option flags. Keep the root stationary during the pose comparison. Repeat with the root translated and rotated, using the sampled root frame to regenerate the rays. A bone position alone cannot reconstruct the child orientation. For a rotated child, use the known authored pose and verify it with a second landmark, or record a separate orientation observation. [Asynchronous LOS declaration and flags](https://github.com/citizenfx/natives/blob/master/SHAPETEST/StartShapeTestLosProbe.md)

Record a fixture epoch, handle, expected model hash, root frame, bone index and position, and game frame for both start and poll. Resolve bone index again when the fixture is reacquired. Poll status 1 remains pending, status 0 invalidates the trial, and status 2 gives a completion. On a hit, retain coordinates, normal, material, and returned entity. A different entity is an obstruction. A hit with no returned entity has unknown fixture attribution. Record the native outputs only at completion and cancel comparisons if the fixture epoch changes or the pose drifts between issue and completion. Measure position error in fixture space against the same ray on the external mesh. [Bone index declaration](https://github.com/citizenfx/natives/blob/master/ENTITY/GetEntityBoneIndexByName.md) · [Shape result payload and status](https://github.com/citizenfx/natives/blob/master/SHAPETEST/GetShapeTestResultIncludingMaterial.md)

Sample `HAS_COLLISION_FOR_MODEL_LOADED` and `HAS_COLLISION_LOADED_AROUND_ENTITY` separately at issue and completion. Preserve negative readiness, expired queries, and invalidated identities as unclassified trials. Positive flags admit comparison only when the root control hits the current fixture. After a deliberate stream-out and reacquisition, use a new fixture epoch and establish the rest controls again. An unchanging numeric handle alone is insufficient to establish identity. [Model collision readiness](https://github.com/citizenfx/natives/blob/master/STREAMING/HasCollisionForModelLoaded.md) · [Area collision readiness](https://github.com/citizenfx/natives/blob/master/ENTITY/HasCollisionLoadedAroundEntity.md)

Stable root controls plus a reproducible swap from the rest ray to the displaced ray support movement of the queried native collision surface. A persistent rest-ray hit while the externally refitted mesh changes supports a mismatch for that pose, timing, trace configuration, and build. Movement and streaming checks must reproduce the result before relying on native shape tests for the articulated fixture. Solver contact, precise broad-phase publication timing, triangle identity, and writes to collision geometry are outside these observations.

## Operator-invoked snapshot

[`FixtureObservation.cs`](FixtureObservation.cs) records the native root frame, one world-space bone position, the model and surrounding collision readiness flags, and the game frame. It verifies the expected handle/model pair before and after sampling. The caller owns the fixture epoch, the ray lifecycle, and pose comparisons. The adapter registers no script or event handler and invokes no native until explicitly called with valid inputs.

Run `Build-FixtureObservation.cmd` to test against synthetic bindings. Pass a local SHVDN reference as the optional first argument to compile the adapter too. The six controls cover input admission without dispatch, forward/right axis order, independent model and area readiness, non-finite world positions, a reflected basis, a frame change and a recycled handle with a different model. The real adapter compiles against SHVDN 3.7.0.188. The in-game collider comparison remains deferred. [Synthetic controls](evidence/fixture-observation.csv)
