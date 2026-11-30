# wr_where_am_i

**Where am I, really?** A ROS 2 node that searches the **whole map** for the pose that
best explains the current 2D lidar scan, with no prior. Every 10 s it tells you whether
AMCL agrees.

AMCL tracks a pose well once it has one, but it cannot tell that it is in the wrong
room. That happens when the robot is started somewhere other than its expected start
pose, after it has been picked up and carried (the *kidnapped robot*), or after AMCL
drifted to a look-alike corridor. `wr_where_am_i` notices. Together with
[wr_localization_watchdog](https://github.com/wimblerobotics/wr_localization_watchdog),
which reseeds AMCL from its confident verdicts, the robot relocalizes itself.

On Wimble Robotics' Titania, a bringup in a bedroom doorway, with AMCL seeded at the dock
9.2 m away, relocalized in 25 s with no operator and went on to a three-loop patrol.

## How it differs from AMCL's global localization

AMCL's `reinitialize_global_localization` spreads particles over the whole map and lets
them converge. In a building with repeated structure it converges *confidently* on the
wrong look-alike place, and nothing downstream can tell. This package is built the other
way around:

- **It only reports.** A verdict changes nothing by itself.
- **It measures ambiguity.** Every result says how close the best rival place comes. "Two
  places fit equally" is an answer (`ambiguous`), not a coin toss.
- **The watchdog acts only on repeated, confident, unambiguous verdicts with the robot
  still**: two agreeing checks, a fit of at least 0.60, and a lead of at least 0.10 over
  any other place.
- **When it cannot decide, it asks a person.** It publishes both candidate places for an
  operator interface (phone, web page, chat bot) to choose between.

## The search, briefly

1. **Walls are square.** The dominant wall direction in the scan, matched to the map's,
   leaves 4 headings (k·90°), each tried ±8° in 2° steps.
2. **Score every free spot.** Every free map cell on a 0.15 m grid, clear of walls by the
   robot radius, is scored at those headings. The score is the mean of exp(−(d/5 cm)²) over
   240 beams, where d is the distance from the beam's end to the nearest **edge** of an
   occupied region.
3. **Refine and compare.** The best 12 distinct places are refined (2.5 cm, 1°) and
   ranked. The result is the best place, its room name, its fit, and its **margin** over
   the best rival more than 1 m away.

A search takes about 0.6 s on a 10 × 8 m map on one 2.1 GHz core, and scales with free
floor area. [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) has the details and the reasons.

## Quick start

```bash
cd ~/ros2_ws/src
git clone https://github.com/wimblerobotics/wr_localization_watchdog.git
git clone https://github.com/wimblerobotics/wr_where_am_i.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select wr_localization_watchdog wr_where_am_i
source install/setup.bash

# Copy both configs, set their "YOUR ROBOT" sections, then (after AMCL is up):
ros2 launch wr_where_am_i localization_recovery.launch.py \
    where_am_i_params:=/path/to/where_am_i.yaml \
    watchdog_params:=/path/to/localization_watchdog.yaml

ros2 topic echo /where_am_i/status        # a JSON verdict every 10 s
```

`wr_where_am_i` depends on `wr_localization_watchdog` for the shared scan-to-map scoring
code. In practice you want both: the watchdog is what moves AMCL.

## Documentation

| Document | Contents |
|---|---|
| [docs/INTEGRATION.md](docs/INTEGRATION.md) | Step-by-step: requirements, configuration, launch, gating a mission on the verdict, testing a kidnap |
| [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) | The search, the verdicts, and the closed loop with the watchdog, with a real timeline |
| [docs/OPERATOR_QUESTIONS.md](docs/OPERATOR_QUESTIONS.md) | "Which place am I in?": the question, the answer services, writing an operator interface |
| [docs/INTERFACES.md](docs/INTERFACES.md) | Topics, services, and the status JSON schema |
| [docs/PARAMETERS.md](docs/PARAMETERS.md) | Every parameter |
| [docs/ROOMS.md](docs/ROOMS.md) | Optional room names for the guesses |
| [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | When the guesses are wrong, ambiguous or slow |

Examples (installed to `share/wr_where_am_i/examples`):

- `answer_questions.py`: a terminal operator interface.
- `where_am_i_status.hpp`: a C++ helper that blocks a mission start until localization
  is confirmed.
- `rooms.example.json`: a room-name file.

## Tests

```bash
colcon test --packages-select wr_where_am_i && colcon test-result --verbose
```

They ray-cast scans in a synthetic two-room house with a closet block and a counter, and
check that the search finds poses with no prior. They also cover the wall-angle
estimates, the verdicts, when to ask the operator, the question format, and the room
lookup.

## License

Apache-2.0. Copyright 2026 Wimble Robotics. Issues and pull requests are welcome on GitHub.
