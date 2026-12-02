# LiDAR returns across seams and overlapping facets

The Mission 05 ray-space test makes the two uses of a shared edge consistent. A long edge and the two edges meeting it at a T use different endpoints. Separate triangles on a common plane can also estimate two different ranges. The collector can then apply the same material twice, even if the pulse receiver emits a single return. [Ray-space intersection method](https://jcgt.org/published/0002/01/05/)

## Experiment

The C ABI fixture uses the same slanted front surface with a long seam, with just the adjoining face split at the T vertex, and with an overlapping patch of different extent. Other fixtures use two distinct parallel fronts, or place the overlap in a second translated instance. The last translation is displaced by an additional 2⁻²⁸ m in X to take it outside the world variant’s lattice. The world surface itself stays coincident in both translation fixtures. Each front transmits half the signal, and the back screen measures total two-way transmission. An exact rational intersection of the serialized binary64 ray and analytic planes supplies the range and checks that every shot stays inside the intended patches. Power is recovered from the screen return using its range and incidence.

The 884,736 observations cover three kernels, six fixtures, two APIs, and two facet-order and winding choices. Each fixture and API has 24,576 observations per kernel from 12,288 distinct input rays fired through the two orderings. Target translations are 0, 1,000 and 1,000,000 m, with front ranges nominally 0.75 and 1,000 m. Grazing and orthogonal directions, on-edge targets and points on either side are included. The pulse uses a single sub-ray. The parallel-front control separates the planes by 2⁻²² m along X. The receiver can suppress a front echo from this pair while preserving both physical transmission factors.

## Results

Entries give **missed front / one extra attenuation factor** in each API. The extra-interface count has the same value in the pulse and simple-ray APIs. The simple ray reports an extra front echo in these cases. The single-ray pulse can emit one front echo while transmitting only one quarter of the expected screen power.

| Fixture | Mission 05 | Local plane | World plane |
|---|---:|---:|---:|
| Long seam at T | 150 / 160 | 150 / 0 | 150 / 0 |
| Same seam with the incident face split | 0 / 0 | 0 / 0 | 0 / 0 |
| Partial overlap within one local frame | 0 / 13,802 | 0 / 0 | 0 / 0 |
| Same world plane with eligible translation | 0 / 13,880 | 0 / 15,042 | 0 / 0 |
| Same world plane with off-lattice translation | 0 / 13,880 | 0 / 15,042 | 0 / 15,042 |
| Two distinct near planes | 0 / 0 | 0 / 0 | 0 / 0 |

For one overlap ray at nominal range 0.75 m, the two returned distances were 0.75000000000000011 and 0.75000000000000022 m. The two-way transmission at the screen was 0.0625. The rational crossing lies at 0.75 m to binary64 precision and the physical single-interface factor is 0.25. Independent recalculation from the shot and the raw screen result confirmed both. Splitting only the incident face preserves material and coverage and removes both seam failures in the original kernel. [All counts](evidence/summary.json) · [Retained counterexamples](evidence/witnesses.json)

## Candidate and scope

The local candidate reduces the integer triangle cross product by its greatest common divisor on a lattice of spacing 1/1,024 m. The world candidate uses a 2⁻²⁴ m lattice, absolute local coordinates and translations below 2²² m and edge components below 128 m. For an eligible translation it adds the exact integer scalar product of the primitive normal and the translation to the exact plane constant. Triangles with the same eligible world plane then evaluate an identical floating-point ray-plane expression. This produces the same range for the collector, including where face extents differ. Range evaluation still uses floating-point arithmetic. The triangle hit predicate still runs first, so mesh subdivision addresses misses at the T.

Eligibility is per facet and instance. The off-lattice control shows a regression where the world candidate falls back on one facet but evaluates a canonical plane for the other. The experiment establishes corrections for conforming meshes and eligible shared planes, and exposes the need to handle mixed eligibility before changing the general kernel. Rotated instances, continuous deformation, near-parallel cases beyond the recorded rays, and cost in dense scenes need further characterization. Tests of the rebuild strategies use the Mission 05 kernel.

## Reproduce

From the repository root with Windows x64, MinGW-w64 and Python on PATH, choose an unused output directory.

```powershell
$study = 'continuation/mission-06'
python -B "$study/seams/seam_study.py" build/m06-seams
```

The runner compiles the reference and both research variants and retains every ray, plus environment hashes, aggregate counts and selected witnesses. It asserts the expected passes and the presence of the principal counterexamples. A final qualification replay for the world build checked the earlier 49,152 conforming-seam rays, the independent 9,225-ray deformation oracle, the C client and the atomic scan workload. [Native suite](evidence/maturation.log) · [C client](evidence/abi.log) · [Optical controls](evidence/m05-controls.log) · [Scan regression](evidence/scan.log)

To recompile the C client and the earlier native and optical controls against the world build, run these commands after the study.

```powershell
$source = (Resolve-Path "$study/source-m05/lidar").Path
Push-Location build/m06-seams/world
gcc -std=c17 -Wall -Wextra -Werror -Ilidar "$source/exemple_c.c" liblidar_lab.dll.a -o abi.exe
.\abi.exe
g++ -std=c++20 -O3 -ffp-contract=off -Ilidar "$source/lidar_maturation.cpp" liblidar_lab.dll.a -o maturation.exe
.\maturation.exe
g++ -std=c++20 -O3 -ffp-contract=off -Ilidar "$source/controls.cpp" liblidar_lab.dll.a -o m05_controls.exe
.\m05_controls.exe corrected m05-interfaces.csv
Pop-Location
```
