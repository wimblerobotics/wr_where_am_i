# How wr_where_am_i works

- [1. The problem](#1-the-problem)
- [2. Preparing the map](#2-preparing-the-map)
- [3. Preparing the scan](#3-preparing-the-scan)
- [4. Which headings to try](#4-which-headings-to-try)
- [5. Scoring a pose](#5-scoring-a-pose)
- [6. Search, refine, and find the rival](#6-search-refine-and-find-the-rival)
- [7. Comparing with AMCL: the verdict](#7-comparing-with-amcl-the-verdict)
- [8. When it runs and what it publishes](#8-when-it-runs-and-what-it-publishes)
- [9. Closing the loop with the watchdog](#9-closing-the-loop-with-the-watchdog)
- [10. A real relocalization, step by step](#10-a-real-relocalization-step-by-step)
- [11. Limits](#11-limits)

## 1. The problem

Given one 2D lidar scan and the occupancy map, find the robot's pose with no prior, and
say how sure that answer is. "How sure" matters as much as "where": a house has many
places that look alike to a lidar (two bedrooms, both ends of a hallway, a room and its
mirror image), and the dangerous answer is a confident wrong one.

A brute-force search over every cell and every heading is too slow in Python. The search
uses two facts about buildings to cut it down, and scores poses in a way that keeps
look-alikes apart.

## 2. Preparing the map

Once per map (`/map`, transient local):

- **Cells.** Free is 0-25, occupied is 65-100, everything else (including -1) is unknown.
- **Edge distance map.** Occupied cells that touch a free cell are *edges*. For every
  cell the distance to the nearest edge is computed, up to 0.5 m (beyond that it is
  infinite). This is `EdgeMap` from `wr_localization_watchdog.scan_map_fit`, the same
  code the watchdog uses. Edges rather than occupied cells: a closet or counter drawn as
  a filled block should only match beams that land on its *surface*.
- **Candidate positions.** Free space is shrunk by `robot_clearance_m` (0.20 m) with a
  square erosion, and sampled every `candidate_step_m` (0.15 m). A robot cannot be
  inside a wall, and unknown space is excluded. A 10 × 8 m house gives about 2,600
  candidates.
- **Map wall direction.** The direction of the map's walls, modulo 90°, comes from the
  gradient of the occupied mask. Angles are averaged as 4θ, so 0°, 90°, 180° and 270°
  count as the same direction.

## 3. Preparing the scan

- Beams between 0.25 m and `max_range_m` (10 m) are kept, evenly thinned to `max_beams`
  (240), and placed in the robot's base frame using the lidar's mount pose from TF
  (looked up once; `fallback_scan_*` if TF has none).
- **Scan wall direction.** Between consecutive beam end points less than 0.15 m apart,
  the segment directions are averaged as 4θ, weighted by length. A scan of real walls
  gives a clear direction. A scan of mostly clutter, or with fewer than 5 such segments,
  gives none.

## 4. Which headings to try

Most buildings are built on right angles. If the scan's wall direction is s and the
map's is m, the robot's heading must be close to `m − s + k·90°` for some k in 0..3. The
search tries those four, each at −8°, −6°, …, +8°: **36 headings** instead of 360.

If the scan has no dominant direction, it falls back to every 5° (72 headings), which is
twice the work but still correct.

## 5. Scoring a pose

For a candidate (x, y, θ), each beam end point is placed on the map and scored
`exp(−(d / 0.05 m)²)`, where d is its distance to the nearest edge. The pose's **fit** is
the mean over the beams: 1.0 means every beam ends exactly on a wall surface, and 0 means
none is within about 10 cm.

Why a continuous score? An earlier version counted beams "within 10 cm of an edge". On a
recording from Titania that score saturated at 1.0 for poses several degrees off, and for
the mirror image of a nearly symmetric computer room, so it could not separate them. The
Gaussian rewards being *on* the wall rather than near it. The true pose then wins by a
clear margin, and its mirror image stops tying with it.

A lidar mounted above the furniture works best: it sees walls, which are in the map,
rather than chairs and boxes, which are not. Titania uses its top lidar for this, not the
low one AMCL uses.

## 6. Search, refine, and find the rival

1. Every candidate is scored at every heading. The work is vectorized in chunks of 512
   candidates × all beams.
2. The results are sorted. The best **12 distinct places** are kept; a place within 0.3 m
   of a better one is skipped.
3. Each place is **refined** on a fine grid: ±0.15 m in 2.5 cm steps, ±6° in 1° steps.
4. The refined places are ranked. The best is the **guess**. The **rival** is the best
   place more than `rival_distance_m` (1.0 m) from it, and the **margin** is
   `best fit − rival fit` (1.0 if there is no rival).

The margin is the honesty of the answer. A margin of 0.25 means the scan fits one place
far better than any other. A margin of 0.02 means two places fit the scan equally, and no
amount of searching will separate them from here.

The guess is labelled with the smallest room box containing it, if you provide a rooms
file ([ROOMS.md](ROOMS.md)).

## 7. Comparing with AMCL: the verdict

AMCL's pose comes from `/amcl_pose`, or from the map→base TF if AMCL has not published
since this node started. It is scored with the same fit (`amcl_fit`), and its distance
from the guess is measured.

| Verdict | Rule (defaults) | Meaning |
|---|---|---|
| `ambiguous` | margin < `min_margin` (0.05) | Two places more than 1 m apart fit about equally. No opinion about AMCL |
| `no_amcl` | no AMCL pose | Nothing to compare |
| `agrees` | AMCL within `agree_m` (0.3 m) of the guess | AMCL is where the scan says |
| `amcl_suspect` | guess fits better than AMCL's pose by at least `suspect_gain` (0.25) | AMCL is probably in the wrong place |
| `differs` | otherwise | AMCL is elsewhere, but its pose fits the scan about as well. Clutter or a look-alike; not acted on |

`amcl_ok` is a yes/no summary for mission logic ("may I start on AMCL's pose?"):

- **yes** for `agrees` and `differs`, and for `ambiguous` when AMCL sits on one of the two
  places. AMCL's history has already chosen between them.
- **no** for `amcl_suspect`, while a question to the operator is open, for an ambiguous
  guess near neither place, and without an AMCL pose.

The watchdog only acts on **confident** `amcl_suspect`: fit ≥ 0.60 and margin ≥ 0.10 (its
`global_seed_min_fit` and `global_seed_min_margin`), or an operator's pick.

## 8. When it runs and what it publishes

- Every `period_s` (10 s), unless odometry says the robot is turning faster than
  `max_turn_rate` (0.05 rad/s). A scan taken mid-turn is smeared.
- On demand: the `/where_am_i/guess` service (`std_srvs/Trigger`) runs a search at once,
  and returns and publishes the status. The watchdog calls it when it stops to check.
- Each search publishes `/where_am_i/status` (JSON, see [INTERFACES.md](INTERFACES.md))
  and `/where_am_i/pose`. The pose's covariance is rough: 0.05 m and 3° when the margin
  is ≥ 0.1, otherwise 0.5 m and 30°. It is useful in RViz.
- `amcl_suspect`, `ambiguous` and operator-pick results are also logged as warnings, so a
  plain log shows when the guess and AMCL part ways.

When `ambiguous` repeats and AMCL has not chosen, it publishes a question for an operator
([OPERATOR_QUESTIONS.md](OPERATOR_QUESTIONS.md)).

## 9. Closing the loop with the watchdog

`wr_where_am_i` never touches AMCL. `wr_localization_watchdog` subscribes to
`/where_am_i/status` and does three things with confident `amcl_suspect` verdicts:

1. **Veto.** For 25 s after a confident guess that is more than 0.5 m from AMCL, the
   watchdog will not record AMCL's pose as trusted, and will not finish a recovery on it.
   Its own local check only searches ±0.3 m, so it can "confirm" a wrong pose; the veto
   stops that.
2. **Stop and look again.** If the robot is moving, or this is the first such verdict, the
   watchdog pauses navigation (`/localization/recovery_active = true`). Once the robot is
   still, it calls `/where_am_i/guess` every 2 s. `agrees` resumes at once; 3 unconfirmed
   answers or 30 s also resume. The next stop waits at least 60 s.
3. **Global seed.** Two confident verdicts that agree with each other (within 0.3 m and
   15°), with the robot still, make the watchdog seed AMCL at the guess (0.15 m, 5° std).
   It then runs its normal recovery, which completes only when the scan confirms AMCL's
   new pose. An operator's pick needs only one verdict.

A wrong global seed therefore needs a wrong answer that is confident, unambiguous and
repeated on two separate scans with the robot still. Even then, the local recovery must
converge there.

## 10. A real relocalization, step by step

Titania was started in a bedroom doorway while AMCL was initialized at the charging dock,
9.2 m away:

| Time | Event |
|---|---|
| 0 s | Bringup. AMCL at the dock pose |
| +7 s | Watchdog: "sustained scan/map mismatch". Its local recovery seeds from its anchor (the dock) |
| +11 s | where_am_i: `amcl_suspect`, bedroom (11.10, 10.75, −88°), fit 0.88, margin 0.25 over the hallway. AMCL's fit is 0.25 |
| +12 s | In this run, recorded before the veto existed, the watchdog's local check wrongly "confirmed" the dock pose. The veto (section 9) now prevents that |
| +21 s | Second agreeing confident `amcl_suspect`. The watchdog seeds AMCL at (11.10, 10.75, −88°) with 0.15 m / 5° |
| +25 s | Recovery complete (4.4 s after the seed) |
| +31 s | where_am_i: `agrees`, 3.7 cm from AMCL, AMCL fit 0.80. The patrol starts |

Before the watchdog acted on these verdicts, the same start left AMCL at the dock, while
where_am_i reported `amcl_suspect` 37 times in a row with the same pose.

## 11. Limits

- **Symmetric buildings.** Identical rooms give `ambiguous`, correctly. If AMCL is in one
  of them, `amcl_ok` stays true. If not, the operator is asked. More distinctive geometry
  in view (a different lidar height, or not facing a blank wall) helps.
- **Clutter.** Furniture that is not in the map returns beams that score 0. A cluttered
  view lowers every fit and the margin. Mount the lidar high, keep the map current, and
  expect more `differs` and `ambiguous` in cluttered rooms.
- **Long featureless corridors.** Along a corridor every position fits about equally:
  `ambiguous` again. This is the honest answer.
- **Map quality.** The search can only find places the map draws. Walls missing from the
  map, or doors drawn closed, cost fit.
- **Non-rectilinear buildings.** The square-wall shortcut assumes walls at multiples of
  90°. With few such walls in view, the fallback (every 5°) still works but is coarser
  before refinement. Curved or 45° architecture has not been tested.
- **Motion.** The scan is assumed to be taken from one pose. Periodic searches are skipped
  while turning; slow straight driving is tolerated.
- **Cost.** One search costs about (candidates × headings × beams). On a large building
  consider a larger `candidate_step_m`, fewer `max_beams`, or a longer `period_s`. The
  node is single-threaded, and a search blocks its other callbacks for its duration.
