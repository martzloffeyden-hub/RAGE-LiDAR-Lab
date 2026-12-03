# RAGE physics evidence

The offline investigation combines PE structure, managed wrapper metadata, physics resource inspection and a procedural asset round-trip. This supports decisions at public API and asset boundaries. The native constraint solver, in-game collision authority, and internal vehicle damage update remain unobserved.

The hybrid phase located the public force path from its managed signature through the thread-context dispatch and native imports. It also compiled a world-impulse port and exercised its identity, transport and ownership gates against a fake entity. [RAGE host boundary evidence](hybrid/rage/RAGE-HOST.md)

The continued study identifies a build-local mapping from a bone to a fragment-group index and two distinct collision streaming queries. The shape-test result carries an entity identifier and no fragment primitive identifier. The compiled observation probe records a single-frame snapshot to separate pose and streaming evidence from the subsequent ray result. [Articulated collision observation](continuation/rage/COLLISION-OBSERVATION.md)

## Subsequent collision studies

The procedural export and prepared bone-basis work establishes reference geometry and a qualification protocol. Exact time solvers distinguish a single excursion, multiple excursions, errors by lot and a contiguous burst. The guarantees apply to specified observation windows and error models. Static exact and near-coplanar audits use different geometric predicates. Mission 07’s canonical triangle-set key gives 17 distinct geometries and corrects the older exact-decimal counts to 589 positive-area pairs, 270 candidate T vertices and 19 opposite-side vertices. An exact evaluation on the decoded binary32 lattice gives 591 positive-area pairs over the same geometries. [Early evidence](continuation/missions-01-05/README.md#collision-windows-and-export-topology) · [Window guarantees](continuation/mission-06/time/BURSTS.md) · [Geometry identity and limits](continuation/mission-07/rage/GEOMETRY.md)

The later audit measures symmetric planar overlap and exact contacts on the retained exports. The updated boundary probe records separate game and host clocks and the pending model bounds availability. [December revision](continuation/revision-2026-12-03/README.md)

## Static discovery

The earlier inventory contained 91,759 function entries, including 89,420 one-byte bodies. A header-only Ghidra import recovered 91,630 of the historical addresses from its PE metadata processing. This makes the inventory unsuitable as a count of recovered function bodies. A build-specific native physics call graph remains unavailable.

The newer pass looked for nine exact public 64-bit native identifiers spanning line casts, material results, attachment, pair collision and vehicle deformation. An independent parser counted these literals in file-backed sections. Ghidra 12.2 counted them in loaded initialized blocks. Both measured zero for every ID in the sampled Legacy 1.0.3889.0 executable. Both found 22 occurrences across all nine IDs in the managed SHVDN positive control. This rules out direct lookup by those literal patterns in the bytes surveyed. It leaves encoded, transformed or build-specific registrations unresolved.

For reproduction with separately supplied copies, use the Ghidra headless command with the included script and literal list. It does not execute the target during import.

```text
analyzeHeadless <scratch-project-directory> NativeLiterals -import <local-PE-copy> -readOnly -noanalysis -scriptPath <absolute-rage-directory> -postScript NativeLiteralCensus.java <absolute-native_literals.tsv> <report.tsv>
```

The positive control used a 3.7.0.188 SHVDN assembly. In list order, its counts were 5, 2, 2, 2, 2, 2, 3, 1 and 3. REA independently traced `AttachToMatrixPhysically` to the public native ID and confirmed the shape-test wrapper exposes an asynchronous LOS start and material-bearing poll. The CIL evidence describes marshaling and control flow in the managed wrapper. [Public native definitions](https://github.com/citizenfx/natives) · [SHVDN upstream source](https://github.com/scripthookvdotnet/scripthookvdotnet)

## Separating vehicle physics data layers

In a private read-only example, two local vehicle packages provided deflated XML handling and vehicle records from explicitly readable archive branches. The join used model name, handling ID and fragment bone tags. In the two packs, Fragment Physics LOD1 had 13 and 20 child slots that paired with the same numbers of composite bounds. Each contained four distinct wheel bones paired with disc bounds. A reader reported no separate articulated-body table in these resources. This leaves the runtime representation of wheel constraints unknown.

The sum of pristine child mass fields divided by the corresponding handling mass field was 1.03 for one package and 4.76 for the other. Both values were read directly using the declared CodeWalker resource reader and the XML join. The dimensions, units and runtime normalization of these fields require separate confirmation. Use measured total mass and distribution for SoftBody calibration. Keep suspension multipliers, suspension travel, bounds, bone attachments and damage flags available as separate inputs.

The fragment reader in `rage/FragmentProbe.cs` prints LOD slots, group parents, bounds, damage archetypes and an optional joint table. To repeat it with local authorized files, compile it as a Windows x64 .NET Framework 4.8 console program against CodeWalker.Core 1.0.3, SharpDX, SharpDX.Mathematics and the framework's System.Web.Extensions. Pass an output JSON path followed by the standalone RSC7 YFT inputs. Use copies with readable resources. [CodeWalker fragment reader source](https://github.com/dexyfex/CodeWalker/blob/master/CodeWalker.Core/GameFiles/Resources/Frag.cs)

## Procedural split collision

An original two-part GEN8 fragment supplies a direct check of the asset pathway. The procedural script writes two collision children bound to different bones and emits a skinned drawable. Reimport checks the associations and the independently calculated response to a 120 mm translation and an 18° rotation of the child. CodeWalker independently reads two bounds and a root–child physics group. The two render parts and both proxies returned within 1.83 µm of their authored rest positions. The child proxy followed the pose within 0.13 µm, and the root proxy stayed fixed. Author the proxy in bone-local coordinates so the bone transform supplies its offset once.

```powershell
blender -b -t 2 --factory-startup --python-exit-code 9 --python rage/articulated_roundtrip.py -- build/articulated
```

This optional check used Blender 5.2 and Sollumz 2.9.1 with native GEN8 import and export. The authoring result motivates a small per-component collision-proxy experiment in the future runtime. In-game BVH refresh and contact response remain unverified. [Synthetic round-trip evidence](evidence/articulated-roundtrip.json) · [Sollumz source](https://github.com/Sollumz/Sollumz)
## Collision timing and streamed proxies

The final campaign provides paired sync and async telemetry, original fragment and archetype resources, and a controlled runtime sequence. [Missions 11 and 12](continuation/campaign-11-15/README.md)
