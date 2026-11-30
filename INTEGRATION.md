# Integration contract

The hybrid coordinator is documented in [the hybrid foundation](HYBRID.md). This page continues to describe direct LiDAR and SoftBody ABI integration and the suspension reference.

## Physics state and clock

The SoftBody core owns positions, velocities, constraints and plastic state for simulated nodes. The render and collision surfaces are two bindings evaluated from the same committed node state. The caller owns surface topology, face materials and stable vertex order. Use one owner thread per solver and publish snapshots only after a successful step. Keep the fixed-step accumulator and maximum catch-up policy in the host. Under load, log skipped time explicitly and drop expired sensor requests.

Use a monotonic nanosecond epoch across scanner, pose samples and deforming mesh endpoints. Keep an integer step counter or accumulate the fractional nanosecond remainder when converting a fixed frequency. For scanner shots, use half-open windows `[begin_ns,end_ns)`. A ray at the end is used in the offline assertions to verify endpoint math. The next production window owns that firing time.

Each independently deforming vehicle has its own LiDAR mesh ID. Use a rigid instance pose for the vehicle and convert simulated world vertices back to its local frame at each endpoint. The existing SoftBody chassis fixture has +X forward. The sensor and the GEN8 fixture use +Y forward. Apply the proper +90° Z rotation `(-y,x,z)` to positions, vectors and orientation frames at that boundary. Keep qx, qy, qz, qw order and verify the transform with a ray and a single known offset. Store rigid motion in the instance pose only when the mesh coordinates are already expressed relative to that pose.

Choose a scene generation by asset connectivity. Keep each mesh ID and triangle ordering fixed during a scan window. Refit fixed topology and poses while trace workers are idle. For torn or newly streaming geometry, build a new scene from the next consistent set of topology and instances and swap after current workers complete. A failed writer call leaves its previous state. If multiple updates form one window, hold the trace barrier while you retry the full writer sequence or discard the window.

For continuous synthetic geometry, trace the just-completed interval. Publish a new piece at a solver step boundary when contact, detachment or an applied impulse changes vertex velocities. The .NET test quantifies the effect of missing that boundary. Substep data can share geometry outside the active region and be transmitted only for vehicle IDs that actually deform.

## Compiled x64 evidence

`bridge/Build-Bridge.cmd` compiles an unsafe, blittable C# executable against the Windows .NET Framework compiler. It loads both new DLLs through named C exports. It validates sizes, by-value vectors, copied buffers, failure atomicity per native call, visual versus collision bindings, rigid and local motion, echo identities, and out-of-window flags. It uses a free-moving triangular plate and a stationary wall.

| Shot in a window | Visual return | Background return |
| --- | ---: | ---: |
| Start | 4.025000000 m | 6.000000000 m |
| Midpoint | 4.250000008 m | 6.000000000 m |
| End | 4.475000016 m | 6.000000000 m |

At the end, the local visual and collision rays read 4.225000016 m and 4.175000014 m. The additional 0.25 m in the sensor return is the rigid instance motion. In a second window, one node receives an impulse halfway through. Using only the outer endpoints biases the shot at that boundary by 0.050000004 m. Publishing the matching half-step removes the error within the `1e-8 m` test tolerance. [Interop evidence](evidence/interop.csv)

## Suspension calibration

The vertical quarter-car fixture has a 300 kg sprung body, a 40 kg unsprung mass, an 18 kN/m suspension spring with 1.8 kN·s/m damping, and a linear 180 kN/m tire with 150 N·s/m damping. Gravity settles the chassis for eight seconds. An 80 N·s impulse raises the wheel velocity by 2 m/s. A two-degree-of-freedom spring-damper ODE begins from the measured post-impulse state. Independent RK4 rates check reference convergence within 30 nm. The reported RMSE measures displacement for two seconds.

| Rate and iterations | Static max error | Axle RMSE | Sprung RMSE |
| --- | ---: | ---: | ---: |
| 60 Hz, 1 | 20.438 mm | 20.512 mm | 20.956 mm |
| 60 Hz, 4 | 0.00432 mm | 0.819 mm | 0.274 mm |
| 240 Hz, 4 | ≤0.000001 mm | 0.390 mm | 0.089 mm |
| 480 Hz, 4 | below CSV precision | 0.226 mm | 0.047 mm |

At 240 and 480 Hz, increasing this fixture from 4 to 12 iterations did not change the printed transient metrics. Use 240 Hz with four or more iterations as an initial candidate for this suspension model and measure convergence again for the full cage and contact loads. The experiment covers a linear suspension and a fixed-height spring anchor. Progressive bump stops, wheel contact patches, combined slip, anti-roll and drivetrain coupling still require their own fixtures. [Full sweep](evidence/quarter-car.csv) · [Small Steps in Physics Simulation](https://matthias-research.github.io/pages/publications/smallsteps.pdf) · [BeamNG pressure wheel reference](https://documentation.beamng.com/modding/vehicle/sections/wheels/)

## Host ownership

1. Keep one owner for rigid motion. Begin with a passive observer that reads ordinary story-mode poses and reports where offline geometry disagrees. The active SoftBody branch can own a separate procedural vehicle fixture once render, contact and native telemetry agree well enough to route feedback.
2. Start native LiDAR with stable static tiles, rigid model instances and separately timed deforming mesh endpoints. Use the sparse in-game shape tester to label discrepancies. A poll that is pending or invalid carries no valid distance, material or hit state. Its scheduling and geometry are measured independently of the offline BVH.
3. Keep geometry provenance on every output. Report empirical optical response separately from collision material labels. A gameplay material or shader ID can choose a calibration profile after measurement. It carries no measured spectral reflectance or near-infrared transmission by itself.
4. Use one-way visual bone animation for the first contact-free SoftBody test. Evaluate a separately bound collision proxy before issuing interaction forces. The Blender round-trip in [RAGE.md](RAGE.md) establishes an asset authoring option. Runtime collision updates, broad-phase behavior and damage propagation are open integration questions.
5. Budget physics and LiDAR jointly on the host. The five-sample LiDAR receiver used 12.69 ms p95 on its synthetic workload. Profile scene exchange and game ticks together before choosing a default. Expose scan queues, per-generation acceptance, dropped windows, worker wait time and simulation steps as counters.
