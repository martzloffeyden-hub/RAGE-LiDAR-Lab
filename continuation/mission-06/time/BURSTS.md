# Transition guarantees under one burst of corrupt issue frames

The Mission 05 timing model attests one binary sign per qualified lot at an unknown execution frame in its window. Here the true calendar consists of three nonempty constant blocks `A,B,A` on frames `0..H`. Its endpoints are free in alternative explanations. The survey uses issue frames `i` in `0..H-d` with at most one lot per frame. An issue has the maximum closed window `[i-left, i+d+right]`, clipped to the horizon. Each window can choose its own execution frame. The actual journal can contain arbitrary signs inside one interval of `b` consecutive issue frames. An explanation has the same allowance and can place its burst elsewhere.

## Exact guarantee

For each block, collect issues whose entire window lies in that block. **Every compatible calendar has at least two transitions if and only if each of the three sets cannot be covered by two intervals of `b` consecutive issue frames each.**

If an alternative calendar never visits a block's true sign inside that block, it disagrees unavoidably at every issue whose window is contained there. Each disagreement must be in the actual burst or the alternative burst. A set that survives their union therefore forces the alternative to visit the block's sign. Visiting all three signs in order requires two transitions.

Conversely, if a block's issues fit within two bursts, change its sign to the adjacent block's sign. This merge produces at most one transition. A window that crosses the changed block's boundary contains an unchanged state common to both calendars. The issues with disjoint possible signs are exactly those with windows wholly contained in the changed block. Use one covering interval for actual corruptions and the other for the explanation. If both intervals cover the same issue, either can account for it. The resulting journal matches both calendars under their respective allowances.

## Minimum block length and lot count

For an interior block of `L` frames, the possible issue slots form a contiguous run of `L - (d+left+right)` slots when this value is positive. Two bursts suffice to cover that run whenever it has at most `2b` slots. With at least `2b+1` slots, take the earliest slot and the slots `b` and `2b` frames later. Each burst covers at most one of the three lots. Two lots alone can always be covered, so three is the minimum per block. The interior duration threshold is **`L = d + left + right + 2b + 1`**. Horizon clipping can add legal slots to the outer blocks. For three equally long blocks the middle block still sets the duration lower bound, and the same three-slot construction works in each block. This is a fixed-block plan. With unknown block boundaries the exact criterion must hold for every admissible placement.

| Three equal blocks, nominal delay at most 2 | Result |
|---|---|
| 5 frames per block, two-frame burst | Impossible even with all 13 issue slots |
| 6 frames per block, two-frame burst | Impossible even with all 16 slots |
| 7 frames per block, two-frame burst | Nine lots suffice at frames 0, 2, 4, 7, 9, 11, 14, 16, 18 |
| 7 frames per block, up to two independently chosen corrupt lots | That nine-lot plan admits a journal with a one-transition explanation. Fifteen lots suffice with five per block. |
| Expanded one frame on each side, two-frame burst | Eight frames per block are insufficient. With nine per block, issues at 1, 3, 5, 10, 12, 14, 19, 21, 23 suffice. |

With six-frame blocks the true calendar is `AAAAAABBBBBBAAAAAA`, with all issues from 0 to 15. The alternate calendar is A on frames 0–3 and B from frame 4 onward. The journal `AAAABBBBBBBBBBAA` is possible with actual corruption at issues 12 and 13, and an alternative burst at issues 14 and 15. At issues 4 and 5, a window can report B under the true calendar by executing at frame 6 or later. At the second true boundary, issues 10 and 11 can report B by executing before frame 12. This leaves only the four unavoidable mismatches 12 through 15, which the two bursts divide between them.

## Offline oracle

The checker enumerates both initial signs, every single-transition placement and the two constant alternatives. For each alternative it marks every issue with disjoint available sign sets and tests containment in the union of an actual and an explanation burst. Each negative result includes a concrete journal and identifies which issue frames it violates under each calendar. An independent literal enumeration of possible journals checks the mask test and block criterion across 10,656 small instances. A separate grid checks the constructive duration bound and the all-slots counterexample one frame shorter across 64 parameter combinations.

```powershell
python -B burst_guard.py NEW_BURST_RESULTS.json
```

The standard-library program creates one new JSON file with deterministic results. [Oracle output](burst-results.json)

The guarantees are deterministic consequences of a binary window model and a specified failure pattern. Actual execution windows, shared failures within or across lots, collision attribution and the maximum duration of corrupt runs in RAGE remain unmeasured.
