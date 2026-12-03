# Mission 12 · Visual LOD, streamed resources and physical geometry

CodeWalker models MapData placements and visual LOD relationships alongside separate world Bounds resources. The vehicle-style fragment pilot has its own drawable and physics LOD group. These are observables at different boundaries. Engine behavior must establish when each becomes resident and which physical surface answers a ray. [CodeWalker architecture](https://github.com/dexyfex/CodeWalker)

## Original witnesses

| Fixture | Drawable | Physical resources observed offline |
| --- | --- | --- |
| `lab_articulated_proxy` | High only | Two bound children, tags 0 and 49422, physical mass fields 20 and 3. |
| `lab_articulated_lod` | High plus medium. The medium child sits 0.30 m higher. Authored drawable distances are 12 m and 40 m. | The same decoded physics LOD metadata and two bound children. |

Both have original GEN8 YFT and matching YTYP registration resources. Blender/Sollumz imported the exported meshes and verified the intended 0.30 m medium marker, with zero measured error on the vertex set in that import. The independent CodeWalker reader identifies the drawable levels and the physical metadata and reads the registration files. The YTYP authoring distance is 100 m and will be treated as configuration in the pilot. [Resources](fixtures) · [Registration and fragment report](evidence/fixture-codewalker.json) · [Blender near/far roundtrip](evidence/fixture-lod-roundtrip.json)

With Blender and Sollumz installed, run the generator from the repository root. Compile the independent probe with the CodeWalker Core and SharpDX assemblies, .NET Framework and System.Web.Extensions. Pass it an output JSON path followed by both YFT and both YTYP paths. [Generator](../../rage/articulated_roundtrip.py) · [Independent reader source](../../rage/FragmentProbe.cs)

~~~powershell
blender -b --python-exit-code 1 --python rage/articulated_roundtrip.py -- build/fixture-static --register
blender -b --python-exit-code 1 --python rage/articulated_roundtrip.py -- build/fixture-lod --register --near-far
~~~

## Identifiability

The analytical ray deck uses the root, rest child, medium silhouette height, displaced-child position and a clear witness. For each of **405 fixed-ray and perturbed-pose cases**, it compares five hypotheses. The test perturbs each position component by up to 8 mm and moves the child 0.32 m for the attachment control. It distinguishes an attached displaced child from a child fixed in the root frame and distinguishes a visible medium marker from either physical child signature. The original resting child and a child fixed in the root frame agree at rest, which makes the displacement control necessary. [Ray deck generator](fixture_trace.py) · [Full outcome matrix](evidence/fixture-matrix.csv)

## First runtime contrast

Keep the target at a known stationary pose while changing the rendered camera distance, then vary observer distance separately while keeping the camera near the witness. Balance approach and retreat, cold and warm starts, and stationary and child-displacement runs when the pose operation is available. Tag the visible marker from video and use Shift+F8 for clock alignment. Record the model and collision readiness flags, the configured object LOD distance, entity generation and final rendered camera position. Rate comparisons require matched coverage and a stable target identity. The active collision resource, physical tick, broad-phase refresh and eviction time remain runtime questions. [Runtime acceptance checks](mission-15.md#test-order)
