# Tolerant interface collection across seams and overlaps

Mission 06 showed that the world-plane candidate fails when only one of two coplanar facets is eligible, and that it does not cover rotated instances. Mission 07 tests a collector that does not depend on a lattice. It merges two interfaces of one ray when their ranges agree within a numeric budget and their unit normals are within 2°.

## Experiment

The probe reuses the Mission 06 C ABI fixtures and adds four more. `mixed` has one eligible and one ineligible facet on the same plane. `rotated` and `rotated180` are rotated instances. `f32_overlap` is an overlap whose vertices are rounded to binary32. Five kernels are compared:

- `reference`: the Mission 05 kernel.
- `plane`: the Mission 06 local-plane candidate.
- `world`: the Mission 06 world-plane candidate.
- `hybrid`: merges interfaces with |Δt| ≤ 16·2⁻⁵³·(scale + range) and |n_a·n_b| ≥ cos 2°, through union–find.
- `hybrid_f32`: `hybrid` plus 0.866 binary32 ulp of the vertex scale when all three vertices are binary32-exact.

Each fixture and API has 24,576 observations per kernel. The run covers 10 fixtures, 2 APIs and 5 kernels, for 3,102,720 observations in total. A separate sweep places two genuinely distinct parallel layers 34/√5525·2⁻ᵏ m apart, for k = 3 to 44. The layers sit at offsets 0, 1,000 and 10⁶ m and nominal ranges 0.75 and 1,000 m. The sweep fires 129,024 rays per kernel, and an exact rational oracle classifies every ray.

## Results

Entries give **missed front / attenuation errors** for the ray API. The pulse API gives the same verdicts. In `tee`, the attenuation count includes the 150 missed fronts.

| Fixture | reference | plane | world | hybrid | hybrid_f32 |
|---|---:|---:|---:|---:|---:|
| split | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| near (distinct planes) | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| overlap | 0 / 13,802 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| rebased | 0 / 13,880 | 0 / 15,042 | 0 / 0 | 0 / 0 | 0 / 0 |
| offgrid_rebase | 0 / 13,880 | 0 / 15,042 | 0 / 15,042 | 0 / 0 | 0 / 0 |
| mixed | 0 / 15,738 | 0 / 16,214 | 0 / 15,310 | 0 / 0 | 0 / 0 |
| rotated | 0 / 18,612 | 0 / 18,686 | 0 / 18,686 | 0 / 0 | 0 / 0 |
| rotated180 | 0 / 13,846 | 0 / 0 | 0 / 15,064 | 0 / 0 | 0 / 0 |
| f32_overlap | 0 / 23,780 | 0 / 23,780 | 0 / 23,780 | 0 / 23,780 | 0 / 0 |
| tee | 150 / 310 | 150 / 150 | 150 / 150 | 150 / 150 | 150 / 150 |

Both tolerant kernels correct every same-plane fixture, including mixed eligibility and rotated instances. Only `hybrid_f32` corrects `f32_overlap`, where the reference range gap reaches 0.1526 binary32 ulp. No collector repairs the T seam, because the triangle hit test fails before collection. That case still needs subdivision at the T vertex.

### Cost: false merges of distinct layers

![Share of shots with an incorrect close-layer merge across all five variants](../../../figures/lidar-false-merges.png)

The sweep shows the price of a tolerance. Of 129,024 rays per kernel, 812 are excluded by geometry alone, identically for all kernels. Another 12,288 have layers that collapse in binary64, 7,532 cross a single layer, and 108,392 cross two distinct interfaces.

| Kernel | correct two-interface rays | false merges |
|---|---:|---:|
| reference | 108,018 | 374 |
| plane | 108,160 | 232 |
| world | 108,160 | 232 |
| hybrid | 89,036 | 19,356 |
| hybrid_f32 | 83,920 | 24,472 |

The merge rule predicts the outcome. For `hybrid` the prediction is 19,366 merges, and the 10 differences fall in the 1,362 marginal rays within ±1 budget unit. `hybrid_f32` has 24,482 predicted merges and also 1,362 marginal rays. An independent replay of each merge against the world kernel disagreed 0 times, and no replay was missing. The largest range error is about 2.16×10⁻⁹ m.

First merge in the ray API, as a layer separation of 2⁻ᵏ scale:

| Kernel | offset 0, 0.75 m | offset 0, 1,000 m | offset 1,000, 0.75 m | offset 1,000, 1,000 m | offset 10⁶ |
|---|---:|---:|---:|---:|---:|
| hybrid | none | 2⁻³⁶ | 2⁻³⁷ | 2⁻³⁶ | 2⁻²⁷ |
| hybrid_f32 | 2⁻²³ | 2⁻²³ | 2⁻¹³ | 2⁻¹³ | ≤ 2⁻³ (censored) |

At 10⁶ m, layers closer than 2⁻³⁴ collapse in binary64. There `hybrid_f32` merges at k = 3 and 4, then again from 27 to 33, so its merge zone is not monotone. The sweep starts at k = 3, so the onset there is a bound, not a measurement.

## Candidate and scope

`hybrid` is a candidate for general meshes whose shared surfaces are coplanar to binary64 precision. Within its budget it removes the eligibility and rotation limits of the lattice candidates. `hybrid_f32` also handles binary32-rounded overlaps, but it merges distinct layers up to 2⁻¹³ to 2⁻²³ apart near the origin, and coarser at large offsets. Neither kernel should replace the default before a scene-level evaluation of thin geometry such as decals, glass or stacked panels.

Limitations:

- The pulse rows were replayed against ray-mode world ranges, so the replay is a cross-mode check.
- The study does not test rotated layers at different angles, deformation, or cost in dense scenes.
- `validate()` does not assert that two-interface rays exist or that `hybrid` fails `f32_overlap`. The release check asserts both from the stored evidence.

## Reproduce

From the repository root with Windows x64, MinGW-w64 and Python on PATH, choose an unused output directory.

```powershell
python -B continuation/mission-07/seams/seam_study.py build/m07-seams --source continuation/mission-06/source-m05
```

The runner builds the five kernels from the Mission 06 source snapshot, which it does not modify, and fires every ray. It then writes the environment hashes, aggregate counts, the sweep and selected witnesses. It asserts the expected passes and the presence of the documented counterexamples. [Counts](evidence/summary.json) · [Sweep](evidence/sweep.json) · [Validation](evidence/validation.json) · [Witnesses](evidence/witnesses.json) · [Environment](evidence/environment.json) · [Run log](evidence/run.log)
