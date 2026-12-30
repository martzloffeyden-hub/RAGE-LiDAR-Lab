# In-game validation in GTA V (December 5, 2026)

The offline campaign ended with a staged story-mode pilot. On December 5, 2026 the lab ran it: an automated bench drove experiments inside GTA V Legacy 1.0.3889.0 (story mode, offline, ScriptHookVDotNet 3.7) and returned raw data, analyses and a verdict per hypothesis. These are the lab's first runtime measurements of the RAGE engine.

- **Bench** · [Python driver](bench/ragelab.py) · [Protocols and analyses](bench/ragelab/experiments.py) · [In-game agent (C#)](bench/agent/Agent.cs) · [SoftBody protocols](bench/ragelab/softbody_exp.py)
- **Results** · [Per-run reports and analyses](results/) · [Verdict synthesis](results/SYNTHESE.md) · [French bench notes](README_FR.md)
- **Built on it** · [SoftBody V 2, a playable BeamNG-style crash mod](../softbody-v/README.md)

## How the bench works

```
Python (ragelab.py)                          GTA V (scripts\)
  ragelab/experiments.py  protocols    --->  RageLabAgent.dll  frame-by-frame coroutines
  ragelab/mailbox.py      cmd_<id>.json ---> scripts\RageLab\mailbox\   (atomic writes)
                          res_<id>.json <---
  ragelab/session.py      fingerprint, verdicts   runs\<trial>\*.csv -> results\<trial>\raw\
  ragelab/game.py         process, focus, 2 Hz heartbeat
  ragelab/install.py      reversible deployment (SHA-256 manifest + backup)
```

The agent polls a file mailbox every 50 ms and runs long commands as coroutines, one game frame at a time. Every sample carries `tick, frame, game_ms, qpc`. A scene lock disables ambient population and the wanted level and keeps the player invulnerable. Shape-test buffers are pre-filled with `0xCD` sentinels so the analysis can tell which fields the engine actually wrote. `python ragelab.py hot` recompiles the agent and reloads SHVDN without restarting the game.

```powershell
cd in-game\bench
python ragelab.py install                  # build and deploy the agent (game closed)
python ragelab.py launch                   # start GTA V through Steam, then click Story Mode
python ragelab.py run --list               # available protocols
python ragelab.py run softbody_choc --param grille=true
python ragelab.py run vitesse_choc         # high-speed contacts (E10)
python ragelab.py rollback --all           # remove everything the bench installed (game closed)
```

## Measured in game

Profile "almost vanilla" GTA V on an Intel Iris Xe laptop, about 29 frames per second. Folder names refer to [results/](results/).

| # | Finding | Count | Evidence |
|---|---|---|---|
| E0 | One SHVDN script tick is exactly one RAGE frame. Median frame 34.2 ms (p95 46 ms). Game time and host clock agree within 1.2 ms (median) | 599/599 ticks | `151853_horloge` |
| E1 | **The async shape-test reserve holds 10 requests in flight** (9 during the first hour of the session, cause unknown). The limit is on requests in flight, not per frame | 9/9 bursts at 9, then 6/6 at 10 | `151923`, `152130`, `152144`, `154831_admission` |
| E1 | An async request is **never ready in its own frame**, is **ready the next frame**, and is **destroyed if not read then** | 24/24 per age; 72/72 destroyed; 2,214/2,214 one-frame latencies | `151923_admission` |
| E1 | **Sync probes are refused (handle 0) when the reserve is full.** Read at once, a sync probe frees its slot | 0/72 admitted when full; 64/64 freed | `152130`, `152144` |
| E2 | Sync and async probes see the pose the script read in the same tick: **no pose lag** for moving targets (8 and 20 m/s, car and container) | 341/341 sync, 341/341 async | `152614_age_pose` |
| E2 | **On a miss the engine writes only the hit flag.** Position, normal and entity keep the previous buffer | 9,552/9,552 misses | `152614_age_pose` |
| E3 | Native impulse (`APPLY_FORCE_TO_ENTITY` types 1 and 3): **Δv = J/m** with m = handling mass, linear in J; zero response in the calling tick, complete on the next | m·Δv/J = 0.999–1.000 | `152757`, `153003_impulsion` |
| E3b | **Anomaly: the impulse gain is exactly 0.5 when `GET_FRAME_TIME` ≤ 1/60 s** and 1.0 above. Doubling J below the threshold restores Δv = J/m | 80/80, then 30/30; fix 80/80 | `153131`, `153254`, `153325_impulsion_fps` |
| E4 | Static collision is streamed only within **400–700 m**; beyond, real relief is missing from the centre | 16/16 azimuths; 7/7 points | `153358_portee_collision`, `153544_verite_portee` |
| E5 | **A bone pose (`EntityBone.PoseMatrix`) moves the rendering of one vehicle instance only**, persists without being rewritten and restores exactly | 17,282 changed pixels vs 43 on the twin | `155940_pose_os` |
| E6 | The December 3 LiDAR V revision runs in game: 18/18 autotest steps, 100% valid probes, async benchmark 10 = 10 valid | 18 steps | `154510_lidar_autotest` |
| E7 | **SoftBody V 1**: every controlled crash detected (GTA spreads a crash over 4–5 frames, so Δv is accumulated per event); bumper pushed in 3.0 cm at 30 km/h, 5.8 cm at 50 km/h; damped vibration; mod cost p95 ≤ 0.41 ms | 9/10 hypotheses, 2 final campaigns | `192955`, `193142_softbody_choc` |
| E8 | **`SET_VEHICLE_DAMAGE` depth depends only on P = damage × radius**: nothing below P ≈ 600, 2.75 cm at 2,500, 13 cm at 10,000, 22 cm at 20,000, cap 27.3 cm. Repeated calls add up. The response is ~3× weaker on the side and ~15× on the roof. `DeformationDamageMultiplier = 0` disables it. A radius of 0.6 deforms nothing up to damage 1,600. A real 50 km/h crash leaves 7–11 cm | 29 operations + 6 variants | `194028`, `194335_degats_natifs`, `194123_softbody_choc` |
| E9 | **SoftBody V 2 (BeamNG-style node-beam cage)**: a virtual crash per impact; front crush 1.8 / 21 / 41 cm at 15 / 30 / 50 km/h; bumper back 31 cm and sheet metal 45 cm deep at 50 km/h (GTA alone: 8–11 cm); windscreen and bonnet latch at 50 km/h, nothing at 15 km/h; stable deformation | 6/7; cost p95 0.66–0.91 ms during the dent phase misses its 0.6 ms target | `201549_softbody_choc` |

## High-speed contacts (December 13, 2026)

Question: above 300 km/h, why does a light graze against a wall or a guardrail stop the car dead? The `vitesse_choc` and `glissiere` protocols launch an 1,800 kg car, release it just before contact and record every tick. Setup: GTA V Legacy 1.0.3889.0 with Menyoo and GameplayFixesV installed.

| # | Finding | Count | Evidence |
|---|---|---|---|
| E10.2 | **The engine alone keeps a wall graze physical.** Nobody at the wheel, 292 to 519 km/h, 3° and 10°: 92–99% of the tangential speed is left after 5 ticks, 86–91% after 20 ticks at normal time scale | 5/5 runs | `124228` |
| E10.3 | **With the player driving, every graze is a dead stop** within 5 ticks, slow motion included. Speed reaches zero in the tick where vehicle health jumps to 2000, the signature of Menyoo's automatic repair | 5/5 | `124249` |
| E10.4 | **`SET_VEHICLE_FIXED` sets linear velocity to exactly (0, 0, 0)** in the same tick, on open tarmac as well as against a wall. Position, orientation and rotation are kept. `SET_VEHICLE_DEFORMATION_FIXED` and `SET_VEHICLE_BODY_HEALTH` leave the speed alone (0/2 each) | 9/9 | `124938`, `124946`, `125041`, `125117`; controls `125056`, `125106` |
| E10.5 | **Same stop on a real map guardrail** (Senora Freeway, 296 and 491 km/h). With a corrective script that restores the previous tick's velocity: 97–98% left after 5 ticks, 92–93% after 20 | 4/4 without, 4/4 with | `130725_glissiere` |
| E10.6 | **Rear impact with the player driving: the struck car counts double.** Speed kept is close to m1/(m1 + 2·m2): 0.53 / 0.40 / 0.14 for struck cars of 800 / 1,400 / 5,500 kg, where a plastic impact gives 0.69 / 0.56 / 0.25. Between 24% and 43% of the momentum is missing after 3 ticks. Hitting a moving car shows the same deficit (`130021`) | 3 masses, then 12 more runs | `125855`, `125905`, `125914`, `130258`, `130332`, `130406` |
| E10.7 | **Without the player at the wheel, momentum is conserved** near 295 km/h: 97–99% of it is left after 3 ticks. One run at 490 km/h kept only 86%, and one against a truck 89% | 1 run per case | `130006`, `130014`, `131002`, `131011`, `124044` |

**Who was driving.** The run files do not store the driver setting. It can be read from body health, which jumps to 2000 only in the runs where the player drives and Menyoo repairs the car.

**What remains open.** Whether the doubled mass comes from the engine or from an installed mod: the runs must be repeated without Menyoo and GameplayFixesV. Repairs repeated during one long scrape did not always zero the speed, and the exact condition is unknown.

**Mistakes kept on record.** The [first attempts](results/_echecs_et_premiers_essais/) contain walls laid crosswise or floating one metre above the ground, and a guardrail detector that was too strict. Their notes say which parts are invalid. The corrective script (Élan V) is not part of this repository.

## Still open

| Question | Next test |
|---|---|
| Which consumer held one async slot during the first hour | Measure `admission rafale64` right after game start, then after each change |
| Impulse gain for frames longer than 33 ms | `impulsion_fps` under heavy load |
| Does `SET_FOCUS_POS_AND_VEL` move streamed collision; collision radius in the city | Repeat cold, with the player on the ground |
| Does vehicle collision follow a bone pose | Rays aimed at the top of the bonnet |

## Consequences

1. The async lane cannot feed a LiDAR (10 rays per frame at most); the sync lane is the viable one. Never leave async requests in flight during a sync batch.
2. No motion compensation is needed for targets; every result reader must reset its buffers.
3. Static range is bounded by streaming (400–700 m): a missing return beyond it is data loss, not free space.
4. Any impulse port must compensate frame time (×2 at ≤ 1/60 s). Units are calibrated: J in kg·m/s, m = handling mass.
5. Visual deformation in GTA is shallow and controllable: bones for rigid parts, `SET_VEHICLE_DAMAGE` (P = damage × radius) for sheet metal, both measured, which is what SoftBody V builds on.
