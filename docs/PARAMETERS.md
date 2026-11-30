# Parameters

All parameters of `where_am_i` with their defaults; `config/where_am_i.yaml` lists the same values (a test keeps them in step). The parameters that decide when the **watchdog** acts on a verdict (`global_seed_min_fit`, `global_seed_min_margin`, `global_seed_count`, ...) belong to `wr_localization_watchdog`; see its PARAMETERS.md.

## Set these for your robot

| Parameter | Default | Meaning |
|---|---|---|
| `scan_topic` | `'/scan'` | The lidar to explain. Best: one that sees walls above the furniture. |
| `map_topic` | `'/map'` | The static map (transient local). |
| `amcl_pose_topic` | `'/amcl_pose'` | AMCL's pose; TF `map_frame` → `base_frame` is used until it publishes. |
| `odom_topic` | `'/odom'` | Odometry: turn rate and distance moved since a question or pick. |
| `map_frame` | `'map'` | Map frame for the published pose and the TF fallback. |
| `base_frame` | `'base_link'` | Robot base frame; the lidar mount is looked up in it. |
| `rooms_file` | `''` | Optional rooms JSON ([ROOMS.md](ROOMS.md)); `''` for coordinates only. |
| `robot_clearance_m` | `0.2` | No candidates closer than this to occupied or unknown cells. About the inscribed radius. |
| `fallback_scan_x_m` | `0.0` | Lidar x in `base_frame` if TF has no transform. |
| `fallback_scan_y_m` | `0.0` | Lidar y in `base_frame` if TF has no transform. |
| `fallback_scan_yaw_rad` | `0.0` | Lidar yaw in `base_frame` if TF has no transform. |

## Search

| Parameter | Default | Meaning |
|---|---|---|
| `period_s` | `10.0` | A whole-map search this often. The watchdog also asks on demand. |
| `max_turn_rate` | `0.05` | rad/s. Periodic searches are skipped while odometry turns faster (smeared scan). |
| `candidate_step_m` | `0.15` | Coarse candidate grid spacing. Cost goes with 1/step². |
| `max_range_m` | `10.0` | Beams longer than this are ignored. |
| `max_beams` | `240` | Beams used, evenly thinned. Cost is linear in this. |

## Verdicts

| Parameter | Default | Meaning |
|---|---|---|
| `min_margin` | `0.05` | Best minus rival fit below this → `ambiguous`. |
| `rival_distance_m` | `1.0` | A rival must be at least this far from the best guess (nearby poses are the same answer). |
| `agree_m` | `0.3` | AMCL within this of the guess → `agrees`; also "AMCL is on one of the places" for questions and `amcl_ok`. |
| `suspect_gain` | `0.25` | Guess fits at least this much better than AMCL's pose → `amcl_suspect` (else `differs`). |

## Operator questions

| Parameter | Default | Meaning |
|---|---|---|
| `ask_operator` | `true` | Publish questions when ambiguity persists and AMCL has not chosen. |
| `ask_after` | `2` | Ambiguous searches in a row before asking. |
| `ask_repeat_s` | `600.0` | At most one question this often. |
| `question_timeout_s` | `900.0` | An unanswered question, and a pick, expire after this. |
| `pick_hold_m` | `0.3` | A question or pick lapses when the robot moves this far (odometry). |

## Interface names

| Parameter | Default | Meaning |
|---|---|---|
| `recovery_active_topic` | `'/localization/recovery_active'` | The watchdog's recovery state; questions are allowed while it relocalizes. |
| `pose_topic` | `'/where_am_i/pose'` | Best guess as PoseWithCovarianceStamped. |
| `status_topic` | `'/where_am_i/status'` | Status JSON after every search ([INTERFACES.md](INTERFACES.md)). |
| `question_topic` | `'/where_am_i/question'` | Operator questions (transient local). |
| `guess_service` | `'/where_am_i/guess'` | Search now (`std_srvs/Trigger`). |
| `pick_best_service` | `'/where_am_i/pick_best'` | Operator answer: place 1. |
| `pick_rival_service` | `'/where_am_i/pick_rival'` | Operator answer: place 2. |
