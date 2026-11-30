# Troubleshooting

Record `/where_am_i/status`, `/where_am_i/pose`, `/amcl_pose`, `/scan`, `/map`, `/tf`,
`/tf_static` and `/diagnostics`. Every search publishes its numbers.

| Symptom | Likely cause | What to do |
|---|---|---|
| No status at all | No map or no scan yet (`map ... candidate spots` never logged), or the robot is turning (periodic searches skip while `|ω| > max_turn_rate`) | Check `map_topic` (transient local) and `scan_topic`; call `/where_am_i/guess` by hand |
| `Rotated map origins are not supported` | Map YAML origin yaw ≠ 0 | Re-save the map with yaw 0 |
| `No TF base_link -> laser ...; using the fallback_scan_* parameters` | TF for the lidar not published yet, or wrong frame names | Fix TF or `base_frame`; set the fallback parameters |
| Fits low everywhere (< 0.4), even when AMCL is right | Wrong lidar mount (yaw especially), wrong map, or a lidar that sees mostly furniture | Compare `/where_am_i/pose` with AMCL in RViz. Check TF; try a higher lidar |
| `amcl_suspect` while AMCL is right | The guess fits a look-alike better, often because of clutter near the true pose, or a map that differs from the building | Look at `fit`, `amcl_fit` and `margin`. A small margin means a look-alike exists; raise the watchdog's `global_seed_min_margin`. Update the map |
| Constant `ambiguous` in one area | Symmetric geometry (identical rooms, corridors) | Expected. Gate missions on `amcl_ok`, which tolerates it when AMCL is on one of the places |
| Guess at the right spot but rotated 90° or 180° | A nearly symmetric rectangular room: a rotated pose fits almost as well. Rivals must be more than `rival_distance_m` away, so a rotation at the same spot does **not** lower the margin | Rare with the continuous score, but not prevented: the watchdog could seed the rotated pose, and its local recovery cannot fix a 90° error. A view with more distinctive features (doorways, a higher or wider lidar) helps. Please report it with a bag |
| Searches slow (log timestamps 2+ s apart) | Big map, many candidates | `candidate_step_m` 0.25, `max_beams` 120, longer `period_s` |
| Questions repeat every few minutes | The ambiguity persists and nobody answers | Answer, or set `ask_operator: false`, or raise `ask_repeat_s` |
| The watchdog never seeds from a correct `amcl_suspect` | Not confident enough (fit < 0.60 or margin < 0.10), the two verdicts disagree by more than 0.3 m / 15°, the robot is moving, or the 30 s cooldown | See the watchdog's `Localization check started` events and its `global_seed_*` parameters |
| `pick_best` fails: "no open where_am_i question (or the robot moved)" | The question expired, or the robot moved more than `pick_hold_m` since it was asked | Wait for the next question with the robot still |
