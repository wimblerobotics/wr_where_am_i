# Interfaces

Names are the defaults; every one is a parameter.

## Subscriptions

| Topic | Type | QoS | Use |
|---|---|---|---|
| `map_topic` (`/map`) | `nav_msgs/OccupancyGrid` | reliable, transient local | The map to search |
| `scan_topic` (`/scan`) | `sensor_msgs/LaserScan` | sensor data | The scan to explain |
| `amcl_pose_topic` (`/amcl_pose`) | `geometry_msgs/PoseWithCovarianceStamped` | depth 10 | AMCL's pose (falls back to TF `map_frame` → `base_frame`) |
| `odom_topic` (`/odom`) | `nav_msgs/Odometry` | sensor data | Turn rate; distance moved since a question or pick |
| `recovery_active_topic` (`/localization/recovery_active`) | `std_msgs/Bool` | reliable, transient local | Ask the operator during a watchdog relocalization |

TF: `base_frame` → the scan's `frame_id` (once), and `map_frame` → `base_frame` (when
there is no AMCL message yet).

## Publications

| Topic | Type | QoS | Content |
|---|---|---|---|
| `status_topic` (`/where_am_i/status`) | `std_msgs/String` | depth 10 | JSON, below, after every search |
| `pose_topic` (`/where_am_i/pose`) | `geometry_msgs/PoseWithCovarianceStamped` | depth 10 | The best guess (map frame, scan stamp); covariance 0.05 m / 3° if margin ≥ 0.1, else 0.5 m / 30° |
| `question_topic` (`/where_am_i/question`) | `std_msgs/String` | reliable, transient local | Operator question JSON ([OPERATOR_QUESTIONS.md](OPERATOR_QUESTIONS.md)) |

## Services

| Service | Type | Effect |
|---|---|---|
| `guess_service` (`/where_am_i/guess`) | `std_srvs/Trigger` | Search now. `message` = status JSON; `success` = a result that is not `ambiguous`. Also published on the status topic |
| `pick_best_service` (`/where_am_i/pick_best`) | `std_srvs/Trigger` | Operator: "place 1" |
| `pick_rival_service` (`/where_am_i/pick_rival`) | `std_srvs/Trigger` | Operator: "place 2" |

## Status JSON

```json
{
  "verdict": "amcl_suspect",
  "amcl_ok": false,
  "asking": false,
  "operator_pick": false,
  "x": 11.1, "y": 10.75, "yaw_deg": -88.0,
  "room": "master_bedroom",
  "fit": 0.88,
  "margin": 0.25,
  "rival": {"x": 9.4, "y": 12.1, "yaw_deg": 2.0, "room": "hall", "fit": 0.63},
  "amcl_fit": 0.25,
  "amcl_distance_m": 9.2
}
```

| Field | Type | Meaning |
|---|---|---|
| `verdict` | string | `agrees`, `differs`, `amcl_suspect`, `ambiguous`, `no_amcl` ([HOW_IT_WORKS.md](HOW_IT_WORKS.md) section 7) |
| `amcl_ok` | bool | A mission may start on AMCL's pose |
| `asking` | bool | An operator question is open |
| `operator_pick` | bool | The result comes from an operator's answer |
| `x`, `y`, `yaw_deg` | number | Best guess, map frame |
| `room` | string | Smallest room box containing it ('' without a rooms file) |
| `fit` | number 0-1 | Mean Gaussian edge score of the guess |
| `margin` | number | `fit` minus the rival's fit (1.0 with no rival) |
| `rival` | object or null | Best place more than `rival_distance_m` away |
| `amcl_fit` | number or null | The same score at AMCL's pose |
| `amcl_distance_m` | number or null | Distance from the guess to AMCL's pose |

New fields may be added; ignore ones you do not know.
