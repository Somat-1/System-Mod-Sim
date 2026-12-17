# F1_pt2 — reversal sweep rerun, with settled turning points

F1 ran on a stroke grid built from placeholder scales (s₉₀ = 3 µm, d_min =
5 nm) with a fixed 0.5 s pause at every turning point. The settled-endpoint
screen (|slope| < 20 nm/s and sd < 50 nm over the last 0.3 s of the pause,
50 ms trailing guard) rejected **330 of 448** P turning points, and every
turning point from 6 to 15 µm at all three positions: the stage was still
creeping at 80–150 nm/s when the pause ended. F1_pt2 reruns the sweep on the
scales F0b measured, with pauses sized to the stroke.

**Status: table generated, firmware compiled. Not run.**

## What changed from F1

| | F1 | F1_pt2 | Why |
|---|---|---|---|
| s₉₀ | 3 µm (placeholder) | **7.534 µm** | F0b, `analysis/f0b/f0b_summary.json` |
| d_min | 5 nm (placeholder) | **2.1 nm** | F0b |
| Stroke grid | 0.15 µm … 3 mm, 14 strokes | 0.156 µm … 3 mm, **15 strokes** | grid scales with s₉₀; factor 0.02 added so the sub-µm end keeps a 4-µstep stroke |
| Turning pause | 0.5 s | **0.5–3.5 s from the move length** | the settling failure |
| Loop cycles per stroke | 3 | **2** | time budget |
| Decreasing pass at B | yes | **no** | F0b: the increasing and decreasing ladders agree to 126 nm |
| Virgin slow ramp | 0.25 µm/s | **0.5 µm/s** | time budget; F0b resolved no speed effect |
| Settle probe | — | **new block S at x_B** | measures the creep curve the pause rule assumes |
| R2 | included | dropped by the gate rule | time budget |
| Firmware | F1 engine | unchanged engine, regenerated header | `CFG_PROVISIONAL = 0` |

## The pause rule

`turn_pause` in [`f1_pt2_config.json`](f1_pt2_config.json). The envelope is
the upper error bar of F1's Fig. b, mean |slope| over 0.15–0.45 s of the pause
against commanded stroke, made monotone. The creep is taken as logarithmic,
x = a·ln t, which fits F1's Fig. a: the 384-µstep turn rises 100 nm in the
first 0.15 s and then 156 nm/s over 0.15–0.45 s, decelerating as log creep
does. That window rise fixes a for each stroke, and the pause is the shortest
0.5 s multiple whose final 0.3 s window (50 ms guard) has a mean slope below
**13 nm/s**, two-thirds of the 20 nm/s limit. The rule uses each half-cycle's
own move length, so the half-stroke "to start" and "return" moves get shorter
pauses than the full-stroke turns.

| Stroke | 0.16 | 0.39 | 0.78 | 1.5 | 2.3 | 3.8–5.3 | 7.5 | ≥ 11 µm |
|---|---|---|---|---|---|---|---|---|
| Pause [s] | 0.5 | 1.0 | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 | 3.5 |

The model is an extrapolation from 0.5 s of data. If the creep decays more
slowly than ln t, as with a power law of small exponent, these pauses are
short. Block S tests this in the same session.

## Block S — settle probe

At x_B after a wipe from below: reversal moves of 1.5, 7.5, 37.5 µm and 1 mm,
each held for **15 s**, down then up, at the loop half-cycle rate. Four
strokes, two directions, 2.7 min. The holds give the creep curve out to 15 s
across the P grid and its 1 mm anchor. They show whether the pauses above
were long enough, and give F2 its relaxation time.

## The session

**766 segments, 51.5 min** against the 52 min gate, 58 min watchdog and
60 min record.

| Block | Contents | Time |
|---|---|---|
| R1 | reference pair | 2.72 min |
| A (25 mm) | V · P · M | 13.85 min |
| B (60 mm) | V · P · M · S · Q | 19.82 min |
| C (100.48 mm) | V · P · M | 13.09 min |
| R3 | reference pair | 2.05 min |

The 0.5 min margin is real but thin. F1's planner overestimated ramp time
by 28 s over its session, so the bench run should come in a little under the
plan.

```sh
python3 f1_pt2_make_table.py   # table, summary, firmware header
```

| Path | Contents |
|---|---|
| `f1_pt2_config.json` | scales, grid, pause rule, settle probe, budget note |
| `f1_pt2_make_table.py` | F1's table builder with the changes above |
| `sequence/f1_pt2_command_table.csv` | the table |
| `sequence/f1_pt2_summary.json` | durations, pauses, hashes, checks |
| `firmware/f1_pt2/f1_pt2_config.h` | generated; do not edit |
| `firmware/f1_pt2/f1_pt2.ino` | the F1 sketch, including the regenerated header |

## Not done

- **No independent second builder.** F1 cross-checked `f1_make_table.py`
  against `f1_sequence.py`. The pause rule exists only in the table builder.
- **The screen is unchanged.** The analysis should apply the same rule as F1
  (20 nm/s, 50 nm, last 0.3 s, 50 ms guard) so that the rejection rates are
  comparable.
- **No figures yet.**
