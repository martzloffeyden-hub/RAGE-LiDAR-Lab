# Mission 15 · Story-mode pilot and acceptance checks

The offline campaign ends here. The first valid captures determine which timing, streaming or physical mechanism deserves further investigation. Every result through Mission 15 comes from compiled code, offline resources or controlled replays.

## Stage and record the setup

1. Build the staged pilot from a repository checkout on Windows x64. `Build-Pilot.ps1 -Shvdn3 <path-to-ScriptHookVDotNet3.dll> -Output <new-directory>` compiles the probe, copies the four original resources and writes a SHA-256 manifest. The probe-only kit requires the compatible Script Hook V and SHVDN versions in the eventual isolated story-mode profile. Record the GTA executable build, wrapper versions and hashes, resource hashes, graphics settings, frame cap and active scripts. [Pilot builder](Build-Pilot.ps1) · [SHVDN setup](https://github.com/scripthookvdotnet/scripthookvdotnet/wiki/User-Guides)
2. Register each original YFT with its corresponding YTYP in the profile's add-on resource workflow. Confirm one fixture of the desired model. Use a known location with an empty ray volume. Set its initial yaw to zero for the provided ray deck. Generate the fixed world rays from the observed initial root coordinates, using `fixture_trace.py plan plan.csv X Y Z --model lab_articulated_lod`. Copy the plan to `scripts/RageLabCampaign/plan.csv` in the same profile. The example at the origin demonstrates the format.
3. Use **Shift+F7** to begin the bounded run, **Shift+F8** to label a video event and **Shift+F6** to stop issuing and drain. The probe writes a timestamped directory with the actual plan, run receipt, scene samples, ray requests and events. Leave `pulse.csv` absent during the read-only runs. Preserve the originals and perform analysis on copies. A run with missing end receipt, `capture_error` or `pending_at_drain_limit` remains diagnostic evidence.

## Test order

| Order | Experimental contrast | Acceptance and next branch |
| --- | --- | --- |
| 0 · Capture integrity | First acquire empty, wall and stationary original-fixture runs. Include object-only and world masks as separate plans. | Confirm expected static hits, misses and handles, no unnoticed lost records and a complete receipt. Determine the spatial tolerance from object quantization and repeated static residuals. Every run keeps its failed and pending denominators. |
| 1 · Snapshot timing | Balance sync-first and async-first on the same rays. Move the fixture along the ray axis in both directions at two speeds while logging pose. Keep its silhouette inside the ray footprint throughout each comparison. | Use seed runs to choose speeds with predicted frame separation greater than twice the qualified spatial tolerance. Report pose-age ambiguity per observation, along with ready latency p50/p95/p99 and non-ready outcomes. Check claims on subsequent runs with separate initialization. |
| 2 · LOD and streaming | Sweep final rendered camera distance at fixed observer distance, then observer distance at fixed camera distance, where the profile allows this. Repeat approaches and withdrawals with cold and warm residency. Keep empty, root, child and medium-marker rays. Mark the visible LOD shift on video. | Count each valid visual switch and each collision signature by generation and readiness. Any correlated shift requires a repeat with camera and observer separated. If the bone cannot be driven using the selected component or the asset does not load, qualify the static run and keep the affected cell open. |
| 3 · Native impulse and body response | On the original isolated procedural fixture, run a sham for each layout and three fixed forces at mirrored offsets, with independent held-out runs. Use `pulse.csv` containing one line `tick,jx,jy,jz,rx,ry,rz`. The probe accepts ticks 60–419 and caps both vector lengths at 0.5. A zero force is the sham. | Use the first sham and force repetitions to choose an observation lag and a noise tolerance. Check isolated dynamics and sign with further captures, compare timing and fit held-out residuals to the sham noise and the hybrid policy. Treat a buried response as unresolved. Keep units per native impulse until effective mass is measured independently. |
| 4 · Hybrid integration | Replay measured motion with native-ownership baseline, then one-way observation, then a confirmed host response and external update under verified per-pair ownership. Use matched low-speed ramp, wheel drop and oblique contact controls. Record both participants' state and both optical and physical layers. | Require at most one authority to apply each contact response, evidence fresh at commit, validated collision attribution, energy and momentum residuals within calibration, and no stale or half-published geometry. Preserve each rollback and unknown outcome. Reconcile from both authoritative states before resuming after an uncertain command. |

For the pilot, aim for three independently initialized repetitions of each arm and 30 eligible comparisons per arm before selecting thresholds. Preserve the actual opportunity counts and refrain from latency quantiles without sample counts. Quantities such as broad-phase age, hidden collision LOD, impulse units and collision ownership remain open until the corresponding control is observable.

## Analyze and hand off

~~~powershell
$m = 'continuation/campaign-11-15'
python -B "$m/fixture_trace.py" trace '<capture-folder>' '<new-output>' --tolerance <measured-metres> --snapshot-age 3
python -B "$m/impulse_trace.py" '<trials.csv>' '<result.json>' --lag <training-lag> --position-tolerance <measured-metres>
~~~

The impulse manifest uses `group,role,directory`. Three training groups each contain `plus,minus,sham` roles, with equal forces and opposite offsets in each group. Each held-out group has `held,sham`. Capture paths are relative to the manifest. The trace lookback of three sampled frames is a pilot hypothesis to sweep, and the reducer preserves other compatible samples.

Retain the build manifest, capture directories, original clips and marked times, tested contrasts, exclusions and qualified outputs. Return the first anomaly with its matched control. At that point choose the smallest mechanism-specific follow-up supported by the observations. The prepared files leave loading of the GEN8 assets, execution in the selected runtime, and calibration of effective physics and timing for that pilot.
