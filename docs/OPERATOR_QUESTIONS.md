# Operator questions: "Which place am I in?"

Sometimes the scan honestly fits two places equally well: two similar bedrooms, both
ends of a symmetric hallway. No search can choose from here, and guessing is how robots
get confidently lost. `wr_where_am_i` asks a person instead.

## When it asks

All of these must hold:

1. The verdict was `ambiguous` (the rival's fit within `min_margin` of the best) on
   `ask_after` (2) searches in a row.
2. AMCL is near **neither** of the two places (within `agree_m`), or there is no AMCL
   pose, or the watchdog is relocalizing (`/localization/recovery_active` true). If AMCL
   sits on one of them, its history has already chosen, and no question is needed.
3. No question is open, and the last one was asked more than `ask_repeat_s` (600 s) ago.
4. `ask_operator` is true.

## The question

Published on `/where_am_i/question` (`std_msgs/String`, **reliable, transient local**,
so an interface that starts late still gets the open question):

```json
{
  "open": true,
  "text": "Not sure where I am. Place 1: hall (5.0, 9.5, facing 0 deg), fit 0.70. Place 2: unnamed area (8.0, 9.5, facing 180 deg), fit 0.68. Which place am I in?",
  "place_1": {"x": 5.0, "y": 9.5, "yaw_deg": 0.0, "room": "hall", "fit": 0.7},
  "place_2": {"x": 8.0, "y": 9.5, "yaw_deg": 180.0, "room": "", "fit": 0.68},
  "margin": 0.02
}
```

When the question closes (answered, robot moved more than `pick_hold_m`, or
`question_timeout_s` passed), `{"open": false}` is published. While a question is open,
`/where_am_i/status` carries `"asking": true` and `"amcl_ok": false`.

## Answering

| Service (`std_srvs/Trigger`) | Means |
|---|---|
| `/where_am_i/pick_best` | "I am at place 1" |
| `/where_am_i/pick_rival` | "I am at place 2" |

The reply's `message` is the new status JSON. `success` is false if no question is open
(or the robot has moved since it was asked).

After an answer:

- The pick **holds** while the robot stays within `pick_hold_m` (0.3 m) of where it was
  asked (by odometry), for at most `question_timeout_s`.
- Each search refines the guess **around the picked place** and reports it with
  `"operator_pick": true` and verdict `agrees` or `amcl_suspect`.
- The watchdog treats an operator's `amcl_suspect` as confident at once: no second
  verdict and no cooldowns. It seeds AMCL at the picked place, and the next search says
  `agrees`.

## Writing an interface

Anything that can subscribe to a topic and call a service works. The pattern:

1. Subscribe to `/where_am_i/question` with reliable, transient-local QoS.
2. On `"open": true`, show `text`, or build your own view from `place_1` and `place_2`.
   A snapshot from a camera helps a remote person recognize the place. Titania sends a
   camera still with two buttons over Telegram.
3. On the person's choice, call `pick_best` or `pick_rival`.
4. On `"open": false`, withdraw the question.

`examples/answer_questions.py` is a complete terminal version in about 80 lines. For a
web page, `rosbridge_suite` exposes the topic and services to JavaScript. For a chat bot,
run a small rclpy node like the example that forwards the question and maps the reply to
a service call.

If you have no interface, set `ask_operator: false`. An ambiguous start then waits until
AMCL resolves it on its own, or a person sets the pose in RViz with "2D Pose Estimate".
The watchdog treats that pose as authoritative.
