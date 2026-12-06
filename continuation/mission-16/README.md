# Mission 16 · Is decompiling RAGE still worth it?

**Decision (December 6, 2026): the decompilation vein is exhausted for this lab.** The executable code of GTA V Legacy 1.0.3889.0 is ciphertext on disk. It only exists in readable form inside the running, protected game process, which the lab's rules keep out of reach. Everything the lab still needs from the engine can be measured more cheaply through the in-game bench or read from the plaintext data layer. The next measurable gain is soft-body realism: [Mission 17, NodeBeam](../../nodebeam/README.md).

French version: [README_FR.md](README_FR.md).

## What was observed

All measurements are read-only, on the local file with SHA-256 `677e4e355cfbdb13273b1d992407e3c261b3a108dc4dd5c8a0c4c1da651802e5` (47,467,128 bytes, file version 1.0.3889.0). Nothing was executed or patched, and no byte of code leaves the file: the evidence holds counters and digests only.

### 1. The code is ciphertext at rest

[`rage/static_surface.py`](../../rage/static_surface.py) → [`rage/evidence/static-surface.json`](../../rage/evidence/static-surface.json)

| Binary | Compiler | Executable bytes | Entropy (bits/byte) | 4 KiB pages ≥ 7.8 | Prologues consistent with unwind data |
|---|---|---|---|---|---|
| **GTA5.exe** `.text` #0 | (Rockstar) | 27,055,616 | **7.9982** | **6,538 / 6,605** | **1 / 90,719** |
| **GTA5.exe** `.text` #10 | | 13,450,240 | **7.9914** | **3,115 / 3,283** | (no exception entries) |
| GFSDK_ShadowLib.win64.dll (game folder) | MSVC | | 6.39 | 0 / 23 | 339 / 344 (98.5 %) |
| GPUPerfAPIDX11-x64.dll (game folder) | MSVC | | 6.11 | 0 / 294 | 958 / 972 (98.6 %) |
| Menyoo.asi (game folder) | MSVC | | 6.45 | 0 / 768 | 13,487 / 13,570 (99.4 %) |
| d3d11.dll (Windows) | MSVC | | 6.23 | 0 / 239 | 6,152 / 6,316 (97.4 %) |
| kernel32.dll (Windows) | MSVC | | 6.26 | 0 / 134 | 1,414 / 1,458 (97.0 %) |
| control.exe (lab) | GCC | | 5.44 | 0 / 2 | 49 / 50 |

GTA5.exe and the five MSVC controls all carry the MSVC linker's `Rich` header; the GCC control does not. The comparison is therefore made within one toolchain family.

The consistency test reads, for each x64 exception-table entry, the prologue operations the unwind data declares (`PUSH_NONVOL`, `ALLOC_SMALL`, `ALLOC_LARGE`) and checks that their canonical encodings sit at the declared offsets. Plaintext compiler output passes 97–99.4 % of the time in five MSVC controls, three of them shipped in the same game folder. GTA5.exe passes **once in 90,719 tested entries**: 304 of 214,617 operations match, about what random bytes give. The single pass is the PE entry point, consistent with a plaintext loader stub that decrypts the rest. Both executable sections sit at 7.99 bits/byte, against 6.1–6.45 for every MSVC control.

This independently reproduces the lab's private December result (entropy 7.998 and 7.991, 0/41 sampled prologues matching) with a different implementation and five MSVC controls instead of one GCC control.

### 2. No static structure survives in the code layer

| Probe | GTA5.exe | Positive control |
|---|---|---|
| MSVC RTTI type descriptors in the whole file | **30**, none in a physics, fragment or vehicle family | Routine in MSVC C++ binaries |
| Public 64-bit native identifiers as literals (9 IDs, earlier mission) | **0** | 22 in ScriptHookVDotNet |
| RIP-relative code references to 72 verified label strings (earlier mission) | **0** | Found in the GCC control |
| Functions recovered by Ghidra 12.2 without analysis | 91,630, all one byte, no instruction at entry | — |

RTTI is stripped, so the class hierarchy and vtable layout of the physics code cannot be enumerated statically. The exception table still gives 91,764 function boundaries, but their bodies are ciphertext.

### 3. The data layer is plaintext, and it already answers part of the questions

[`rage/data_layer_probe.py`](../../rage/data_layer_probe.py) → [`rage/evidence/data-layer.json`](../../rage/evidence/data-layer.json)

- `gameconfig.xml` declares the physics pools: 18,000 physics instances (`phInstGta`), 5,000 fragment instances, 1,450 physics bounds, 46,700 static bounds, 3,000 wheels and 300 vehicles. **No pool name contains "shape" or "probe".** The 10-request async shape-test reserve measured in game ([E1](../../in-game/README.md#measured-in-game)) is therefore not a data-declared pool: it is fixed in code, so a configuration change cannot move it.
- `materials.dat` lists 213 materials with `RAGE_FRICTION`, `RAGE_ELASTICITY`, density and tyre-grip columns (tarmac 1.0 / 0.4, concrete 1.0 / 0.3, car metal 0.4 / 0.1). The coefficients are readable. How the engine combines two materials in a contact lives in the encrypted code, and a bounce/slide protocol in game measures it directly.
- The update archive copy of `materials.dat` decodes. The `common.rpf` copy fails to decompress with PyMateria 0.2.1, and the evidence file records that failure.

## What stays uncertain

- The on-disk bytes are proven unreadable; **how** they are decrypted (packer, anti-tamper, per-page or whole-image) was not investigated, on purpose.
- Whether a decrypted runtime image would decompile cleanly is unknown. Anti-tamper products usually add control-flow obfuscation on top of encryption. This is a hypothesis, not a measurement.
- The entry-point pass and 304 matching operations are compatible with chance and with a plaintext stub. They were not dissected.

## What continuing would cost, and what it would return

The only way to read the physics code is to take it from the memory of the running game after decryption. That means reading or dumping the image of a process protected by anti-tamper. The lab forbids touching anti-cheat and anti-tamper, the output would be Rockstar code that cannot be published, and a public lab could not ship the evidence. Under the lab's rules **the cost is unbounded and the publishable return is zero**.

The remaining engine questions are all answerable without that step:

| Zone | Open question | Cheapest admissible method | Cost | Measurable return |
|---|---|---|---|---|
| Geometry | Does vehicle collision follow a bone pose? | Rays at the posed bonnet ([open item](../../in-game/README.md#still-open)) | 1 bench run | Whether deformed parts can carry their own collision (SoftBody, LiDAR returns) |
| Contacts | Rule combining two materials' friction and elasticity | Drop, bounce and slide on 3–4 materials; compare with the table above | 2 bench runs | Effective restitution and friction per pair, for hybrid coupling |
| Data flow | Which consumer held 1 of 10 async slots in the first hour | `admission rafale64` right after start (protocol exists) | 1 run | Closes the E1 anomaly |
| Data flow | Does `SET_FOCUS_POS_AND_VEL` move streamed collision; city radius | Existing range protocols, cold, player on foot | 2 runs | LiDAR range budget in town |
| Timing | Impulse gain for frames longer than 33 ms; physics substeps per frame | `impulsion_fps` under load; free-fall sampling at several frame times | 2 runs | Validity domain of the ×2 impulse correction |
| Internal state | Spatial resolution and origin of the 27.3 cm dent cap | Grid read-back with the deformation read native after `SET_VEHICLE_DAMAGE` | 1 run | Sharper closed-loop dents in SoftBody V |

The December 5 session ran 15 protocol runs in 41 minutes (15:18–15:59, [results](../../in-game/results/)), so this table is about **one hour of bench time** once a player starts story mode. Each answer sharpens a correction the lab already applies; none of them changes how realistic a crash or a drive feels. That is the argument for spending the next effort on the soft-body model.

## Reproduce

```powershell
python -B rage/static_surface.py rage/evidence/static-surface.json "<GTA V folder>\GTA5.exe" --control "<GTA V folder>\GFSDK_ShadowLib.win64.dll" --control "<GTA V folder>\GPUPerfAPIDX11-x64.dll" --control "<GTA V folder>\Menyoo.asi" --control C:\Windows\System32\d3d11.dll --control C:\Windows\System32\kernel32.dll
& "<Blender>\5.2\python\bin\python.exe" -I rage/data_layer_probe.py "<GTA V folder>" rage/evidence/data-layer.json
```

The first command needs only Python 3.10+. Any MSVC-built x64 DLL works as a control. The game's anti-cheat launcher (`GTA5_BE.exe`) is deliberately left out of the controls. The second command needs PyMateria from the Sollumz add-on. Both only read files.
