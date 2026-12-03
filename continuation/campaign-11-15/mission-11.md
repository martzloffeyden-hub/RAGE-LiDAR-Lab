# Mission 11 · Collision execution, availability and pose age

## Instrument

The pilot issues identical fixed endpoints with the same mask, options and ignore handle through the synchronous and asynchronous shape APIs. It balances order by fixed ray. It samples before and after submission and every poll, bounds the active request count to eight, stops issuing after 480 script ticks, and records the unresolved count at the end of the drain. The paired log preserves rejected requests, repeated pending polls, ready misses, material and entity when available. Pre/post scene samples and operator marks have the same frame, game-millisecond and host-counter fields. Host time and successive RAGE frame observations constrain timing independently. [Probe source](CampaignProbe.cs)

For execution caused by an issued request, the useful outer interval begins at the submission and ends by a ready read. For geometry input to that execution, the candidate set also includes author-specified older sampled poses. A pending observation constrains when the result was obtainable. The analyzer lists compatible pose and geometry pairs, as well as missing samples. It preserves hits without a target handle as unattributed. It measures latency through the ready read, with quantiles calculated over ready observations and other statuses reported separately. A same-frame observation can contain several scene samples. [Trace analyzer](fixture_trace.py)

## Results demonstrated

~~~mermaid
flowchart LR
    P["6 · Compatible pose"] --> I["7 · Request issued"]
    I --> A["8 · Pending"]
    A --> B["9 · Pending"]
    B --> R["10 · Result read"]
~~~

- The moving control issues at frame 7, sees pending at frames 8 and 9 and reads ready at frame 10. Its known trajectory admits only **sampled frame 6** on the bone-bound hypothesis. The static control admits **frames 4–10** for the same observation schedule. The missing or stale cases retain `RequestFailed` and `unresolved` as distinct outcomes. [Qualification](evidence/temporal-qualification.json) · [Moving trace](evidence/temporal-moving)
- The compiled logger produced **240 ready pairs** using a detached wrapper with streaming loss and recovery. Two pairs legitimately disagreed across residency changes. A stuck-return run drained to a receipt containing **seven unresolved async requests**. Both capture formats passed the same parser. [Normal run](evidence/probe-normal.json) · [Drain run](evidence/probe-blocked.json)
- A missing bone transform keeps its candidate frame unknown while the root-only fit remains available. The wrapper can report a zero quaternion when it cannot read the bone matrix. [SHVDN bone getter](https://github.com/scripthookvdotnet/scripthookvdotnet/blob/main/source/scripting_v3/GTA/Entities/EntityBone.cs#L257) · [Unreadable-bone control](evidence/temporal-qualification.json)

## In-game questions

Compare a moving fixture against a stationary control before interpreting a pending run or choosing a timing guard. A unique sampled-pose fit requires a qualified spatial tolerance, recorded coverage and enough motion between alternatives. The report can leave several compatible ages. Pose reads themselves span time and the engine can interpolate or reuse collision data between samples. Callback phase, broad-phase refresh and build-specific query backlog remain runtime questions. SHVDN exposes game and rendered-frame counters and explicit shape-test states. [SHVDN Game source](https://github.com/scripthookvdotnet/scripthookvdotnet/blob/main/source/scripting_v3/GTA/Game.cs) · [SHVDN release documentation](https://github.com/scripthookvdotnet/scripthookvdotnet/releases)
