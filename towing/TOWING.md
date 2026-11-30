# Towing chain stability

A synthetic towing chain shows gradual loss of convergence in a hard longitudinal system and a separate trade-off between joint error and contacts during a jackknife. The observation that a solo towing mod becomes unstable above roughly ten vehicles remains a field observation. An engine-level threshold and the cause of the reported crashes remain unverified.

## Reproduce

From this directory, build the original C++17 program and write fresh CSVs to an existing output directory. The tested toolchain was GCC 16.2.0 on Windows x64.

```powershell
rtk proxy g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Werror -static -s tow_chain.cpp -o tow_chain.exe
rtk proxy pwsh -NoProfile -Command 'New-Item -ItemType Directory -Force -Path run | Out-Null'
rtk proxy .\tow_chain.exe run
```

The source depends on the C++17 standard library. RTK is the local command wrapper and can be omitted in other workspaces. The executable expects a single output-directory argument and returns a nonzero exit code for failed controls or writes. [Scalar evidence](scalar.csv) contains 130 data rows. [Planar evidence](planar.csv) contains 248 data rows. Two successive runs produced identical CSV bytes with this compiler. Compare numerical values with tolerance across architectures and standard libraries. A local Windows build accompanies the research workspace. The source and both CSVs are sufficient for reproducing the evidence.

## Model and controls

- The scalar control has `N` freely moving equal masses and `N−1` hard collinear constraints. With unit mass, the constraint matrix is tridiagonal with diagonal 2, off-diagonal −1 and condition number `cot²(π/(2N))`. A unit right-hand side has the analytical solution `λᵢ = i(N−i)/2` for `i = 1…N−1`. It supplies an exact residual check for each length and a one-pass check on the isolated link.
- The planar model uses 4.4 × 1.9 m chassis with 1,500 kg reference mass, front and rear hitch offsets symmetric about the center, and two disks per vehicle with 0.98 m radius. `straight_clearance_m` selects the bumper gap for collinear bodies. The nominal 1.20 m case models a wider separation for comparison with the reported towing setup. Actual collision shapes and hitch work in the game remain unknown. Adjacent contacts can be disabled independently of other pairs. The solver detects discrete overlap and resolves unilateral frictionless normal impulses. Lateral grip and yaw damping use passive velocity decay.
- Each episode lasts 6 s with 60 Hz reporting. The nominal steering episode starts at 8 m/s and applies two lead steering pulses followed by braking. The jackknife episode starts with coincident hitch points and the first trailer bent 85°. This intentionally severe initial state can overlap short-clearance collision disks. Hitches use an implicit damped velocity constraint with `γ = 1/[h(c + hk)]` and position bias `hkγC`. Here `h` is substep time, `C` is the hitch separation vector, and `c = 2ζ√(750 kg × k)`. `ζ` is referenced to the reduced mass of two equal 1,500 kg bodies for axial motion. The actual damping ratio varies by mass and rotation. [Soft Constraints, Erin Catto](https://box2d.org/files/ErinCatto_SoftConstraints_GDC2011.pdf)
- Forward and alternating runs use sequential Gauss–Seidel joint updates. Alternating changes direction on every second iteration within each substep. The block solver factors the linearized 2×2-block tridiagonal joint system with work proportional to chain length. Contacts are then solved in a separate unilateral pass. Contacts and joint linearizations are rebuilt each substep. The fixed-budget sweep equalizes joint sweeps per report frame and leaves different integration and collision-search costs.
- Straight rest and coasting retained hitch gaps below `2.1e-14 m`. A two-body release retained linear momentum to `1.4e-12 kg·m/s` in the single-step control and never exceeded its initial kinetic-plus-spring energy at the sampled times. The largest difference from the damped oscillator solution decreased from 15.97 mm at one substep to 0.62 mm at 32 substeps. The block solver checked the final velocity residual in contact-free substeps to a `1e-9 m/s` tolerance, including bent multi-body cases. A small velocity residual can coexist with finite physical compliance.

## Verified results

| Vehicles in convoy | Hard-system condition number | Hard-system residual after 12 forward sweeps | Nominal steering peak hitch error, mm |
|---:|---:|---:|---:|
| 8 | 25.27 | 0.222 | 9.66 |
| 9 | 32.16 | 0.327 | 10.11 |
| 10 | 39.86 | 0.421 | 10.42 |
| 11 | 48.37 | 0.513 | 10.66 |
| 12 | 57.70 | 0.592 | 10.85 |
| 16 | 103.09 | 0.815 | 11.38 |
| 24 | 232.78 | 0.977 | 23.12 |

The planar column uses 1.20 m clearance, adjacent contacts disabled, one substep and 12 forward sweeps. There were two frames with nonadjacent contact at 24 vehicles, and zero in the other rows. With the same geometry and one block pass at 24 vehicles, peak separation was 93.43 mm over the episode and the maximum velocity residual across contact-free substeps was `4.54e-15 m/s`. Each contact received one update per substep in the block run.

- At 24 vehicles, increasing the sequential solver from 1 to 4 to 12 forward sweeps reduced peak hitch error from 94.88 to 27.99 to 23.12 mm. At 48 sweeps it was 23.11 mm. With 12 sweeps per frame, using 3 substeps with 4 sweeps each gave 22.19 mm, while 12 substeps with one sweep each gave 28.67 mm. This timing sweep depends on the contact solver and integrator. Prior fixed-budget results for XPBD use a different constraint formulation. [Small Steps in Physics Simulation, Macklin et al.](https://mmacklin.com/smallsteps.pdf)
- At 12 vehicles with equal masses, two substeps and nominal geometry, block-solved peak error decreased from 26.17 to 9.00 to 3.38 mm as stiffness increased from 0.30 to 0.90 to 2.70 MN/m. The 0.90 MN/m case with a 0.5 trailer-to-lead mass ratio peaked at 134.29 mm and the 3.0 ratio peaked at 28.48 mm. The mass sweep also changes trajectories and contact encounters. These values are properties of the synthetic cases.
- In the 12-vehicle jackknife with 1.20 m clearance and 12 alternating sweeps, enabling adjacent contacts increased peak hitch error from 56.28 to 154.90 mm and reduced peak relative yaw from 179.9° to 110.5°. The contact distribution changed from 34 frames with nonadjacent contact to 214 frames with adjacent contact. The corresponding 8-vehicle fixture already showed increased hitch error with contacts enabled. These runs demonstrate a competing contact and hitch response under the same initial geometry.

In the CSVs, contact frames count outer frames with a detected overlap in any substep. Peak penetration is measured before impulses. RMS hitch error covers all links at the end of each outer frame. Peak tail excursion is relative to its initial lateral position and includes the intended steering response. Momentum and energy changes in forced episodes include the modeled steering, tires and brake. The planar fixture abstracts terrain, vehicle AI, suspension and continuous collision detection. The engine integrator, native joint parameter mapping and physics budget remain unknown.

## Later solo-game validation

Use a separate local copy and the same vehicle models and initial conditions across variants. Record the exact build, runtime configuration and initial attachment state before each trial. Start with a stationary chain of two vehicles. Repeat straight coasting, a matched brake pulse and a shallow turn over the same flat route at 2, 8, 9, 10, 11, 12 and 16 vehicles. Record five repetitions per setting where trial capacity permits. Game-frame timing is an observable proxy until physics steps can be measured through a supported interface.

1. Record one timestamp and per-link world hitch positions, relative angular and linear velocities, vehicle class, link index, any available contact signal, attachment confirmation, reattachments and detachments. Record signed axis error, peak yaw and error over time, and distinguish adjacent from nonadjacent contact where the API provides that information. Use telemetry-off control runs to estimate instrumentation cost.
2. Change one input per sweep. Compare same-model and mixed-mass arrangements, a wider anchor offset and the documented adjacent-contact switch. Separate a stationary attachment trial from a moving attachment trial so the velocity synchronization at link creation and steady-state motion can be evaluated independently. Record first-event order and exclude runs with unexpected traffic or route deviations.
3. Classify whether the first deviation starts at link creation, tracks a frame-time spike, propagates down the chain, or follows physical contact. Retain timestamps even when a contact signal cannot classify the pair. Native stiffness, damping and substeps remain unverified until a supported setting and observed response establish the mapping. A custom external joint solve would need a single authority for the convoy to avoid simultaneous corrections from two solvers.

## Contributions

Codex main agent coordinated the offline investigation and checked the local towing implementation separately. The Codex towing subagent wrote the analytical and planar fixture, compiled it, ran the controls and prepared this report. Source, parameters and evidence in this directory are synthetic. The game was never launched for this investigation. No artifacts were published.

