# Adding wr_where_am_i to your robot

This guide assumes the robot already localizes with Nav2 AMCL on a static map.
[wr_localization_watchdog](https://github.com/wimblerobotics/wr_localization_watchdog)
is what acts on the verdicts. Set it up first, following its INTEGRATION.md, then
continue here.

- [1. Requirements](#1-requirements)
- [2. Install](#2-install)
- [3. Configure](#3-configure)
- [4. Launch](#4-launch)
- [5. Watch it work before trusting it](#5-watch-it-work-before-trusting-it)
- [6. Gate missions on the verdict](#6-gate-missions-on-the-verdict)
- [7. Operator questions](#7-operator-questions)
- [8. Test a kidnapping](#8-test-a-kidnapping)
- [9. Starting anywhere](#9-starting-anywhere)

## 1. Requirements

| Needed | Notes |
|---|---|
| A 2D `sensor_msgs/LaserScan` | Ideally from a lidar that sees walls above the furniture. It need not be the one AMCL uses |
| `/map` (`nav_msgs/OccupancyGrid`, transient local) | Unrotated origin. The walls must be in the map |
| TF `base_frame` → lidar frame | Or set the `fallback_scan_*` parameters |
| AMCL (`/amcl_pose` or the map→base TF) | For the verdicts |
| Odometry | Turn rate (skip searches while turning), and how far the robot moved since an operator answered |
| `wr_localization_watchdog` | Package dependency (shared scoring code), and the node that reseeds AMCL |

CPU: about 0.6 s per search on a 10 × 8 m map on one 2.1 GHz core, every 10 s. Cost grows
with free floor area (see section 3).

## 2. Install

```bash
cd ~/ros2_ws/src
git clone https://github.com/wimblerobotics/wr_localization_watchdog.git
git clone https://github.com/wimblerobotics/wr_where_am_i.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select wr_localization_watchdog wr_where_am_i
source install/setup.bash
```

## 3. Configure

Copy `config/where_am_i.yaml` into your bringup package and set the `YOUR ROBOT` section:

- `scan_topic`: your best wall-seeing lidar.
- `robot_clearance_m`: about your robot's inscribed radius. Candidates closer to a wall
  are skipped. Too small wastes time; too large hides poses near walls.
- `rooms_file`: optional; names the guesses ([ROOMS.md](ROOMS.md)).
- `odom_topic`, `amcl_pose_topic`, `map_frame`, `base_frame` if yours differ.

For a large building, keep a search under about 2 s:

| Knob | Effect |
|---|---|
| `candidate_step_m` 0.15 → 0.25 | about 2.8× fewer candidates. The refinement still reaches 2.5 cm, but small rooms get fewer starting points |
| `max_beams` 240 → 120 | 2× faster, slightly less discriminating |
| `period_s` 10 → 20 | Half the average load; relocalization takes longer |

In the watchdog's config, leave `global_seed_enabled: true`. Its `global_seed_topic` and
`where_am_i_guess_service` must match `status_topic` and `guess_service` here (they do by
default).

## 4. Launch

Start both nodes after AMCL and the map server:

```bash
ros2 launch wr_where_am_i localization_recovery.launch.py \
    where_am_i_params:=$(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/config/where_am_i.yaml \
    watchdog_params:=$(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/config/localization_watchdog.yaml
```

or include `where_am_i.launch.py` and `localization_watchdog.launch.py` in your bringup.
Do not run either in SLAM / mapping mode.

## 5. Watch it work before trusting it

Run it for a while with the robot localized, driving your normal routes:

```bash
ros2 topic echo /where_am_i/status --field data
```

- With AMCL right, you should see mostly `agrees`, fits of about 0.6-0.9 in open rooms,
  and margins above 0.1.
- Note where you get `ambiguous` (look-alike places) and `differs` (clutter). That is
  your building's character, not a fault.
- `amcl_suspect` while AMCL is actually right is a problem. See
  [TROUBLESHOOTING.md](TROUBLESHOOTING.md) before letting the watchdog act on it. To
  observe only, set the watchdog's `global_seed_enabled: false`.

In RViz, show `/where_am_i/pose` (PoseWithCovariance) next to AMCL's pose.

## 6. Gate missions on the verdict

Before a mission starts (patrol, delivery), wait for a status with `"amcl_ok": true`.
That is the difference between starting on a pose the scan confirms and starting on
wherever AMCL was initialized.

```python
import json
from std_msgs.msg import String

def on_status(self, msg: String) -> None:
    status = json.loads(msg.data)
    self.localization_confirmed = bool(status.get('amcl_ok'))
    if status.get('asking'):
        self.get_logger().info('Waiting for the operator to say where I am')
```

From C++, `examples/where_am_i_status.hpp` does the same without a JSON library:

```cpp
#include "where_am_i_status.hpp"   // copied into your package
const std::string blocker = wr_where_am_i::whereAmIStartBlocker(msg->data);
if (!blocker.empty()) { RCLCPP_WARN(get_logger(), "%s", blocker.c_str()); return; }
```

During a mission, keep handling `/localization/recovery_active` as a pause, as the
watchdog's INTEGRATION.md describes. The watchdog raises it while it checks or reseeds
on a where_am_i verdict. If `asking` is true, give the operator time to answer before
faulting (Titania waits up to its `operator_wait_s`).

## 7. Operator questions

When two places fit equally, and AMCL is near neither or the watchdog is relocalizing,
the node publishes a question on `/where_am_i/question` and waits for
`/where_am_i/pick_best` or `/where_am_i/pick_rival`. Try it with the terminal example:

```bash
python3 $(ros2 pkg prefix wr_where_am_i)/share/wr_where_am_i/examples/answer_questions.py
```

To build a real interface (phone, web, chat bot), see
[OPERATOR_QUESTIONS.md](OPERATOR_QUESTIONS.md). Without one, set `ask_operator: false`.
The robot then stays paused until AMCL resolves the ambiguity, or someone sets the pose
in RViz.

## 8. Test a kidnapping

With everything running and the robot localized and still:

1. Pick the robot up (or drive it with the watchdog stopped, or teleport it in
   simulation) and put it down in another room, facing a different way.
2. Within one or two periods, `/where_am_i/status` reports `amcl_suspect` with the new
   pose. The watchdog logs `Localization check started`, or seeds directly if the robot
   is still and two verdicts agree.
3. On the second agreeing verdict: `Localization seed published ... propagated by
   where_am_i`, then `Localization recovery complete`.
4. The next status is `agrees`.

Expect 10-30 s with the defaults. A kidnapping to a look-alike place produces
`ambiguous` and a question instead. That is the intended behavior.

## 9. Starting anywhere

With both nodes running, the robot can be started anywhere on the map:

- Initialize AMCL wherever is convenient. Titania initializes it at the dock from a
  database. If the robot is not there, the scan monitor and where_am_i correct it within
  about half a minute.
- Gate the first mission on `amcl_ok` (section 6), so it waits for confirmation instead of
  driving on the initial guess.
