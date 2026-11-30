# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Guess the robot's pose on the whole map from one lidar scan, with no prior.

This is the kidnapped-robot / start-anywhere half of the localization
recovery. AMCL tracks a pose well once it has one, but it cannot tell that it
is in the wrong room. This node searches the whole map every ``period_s`` and
reports where the scan fits best, how sure it is, and whether AMCL agrees.
It never moves AMCL itself: ``wr_localization_watchdog`` reseeds AMCL from
its confident ``amcl_suspect`` verdicts.

The search (details in docs/HOW_IT_WORKS.md):

1. **Walls are square.** Buildings are mostly right angles, so the dominant
   wall direction in the scan, matched to the map's, leaves four headings
   (k * 90 deg) to try, each refined by a few degrees. A scan without a
   dominant direction falls back to every 5 deg.
2. **Score against wall edges.** Every free map cell (on a coarse grid, clear
   of walls by the robot's radius) is scored at those headings: the mean of
   exp(-(d / sigma)^2) over the beams, d = distance from a beam's end to the
   nearest occupied *edge* (``scan_map_fit.EdgeMap``). A pass/fail "within
   10 cm" score saturated at 1.0 for poses several degrees off and for the
   mirror image of a nearly symmetric room; the continuous score separates
   them. A lidar mounted above the furniture sees more wall and works best.
3. **Refine and report.** The best few are refined on a fine grid, named
   with their room (optional rooms file), and the result reports how close
   the best rival more than ``rival_distance_m`` away comes (ambiguity).

**Asking the operator.** When two places fit the scan about equally
('ambiguous') on ``ask_after`` checks in a row, and AMCL is near neither of
them or the watchdog is relocalizing, the node publishes a question on
``question_topic`` naming both places. An operator interface answers by
calling ``~/pick_best`` or ``~/pick_rival``. While the question is open the
status carries ``"asking": true``. A pick holds while the robot stays within
``pick_hold_m`` of where it was asked (odometry): the guess is refined around
the picked place and reported with ``"operator_pick": true``, so the
watchdog seeds AMCL there at once.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

from wr_localization_watchdog.scan_map_fit import EdgeMap, scan_points


@dataclass
class Hypothesis:
    """One pose guess and its scores."""

    x: float
    y: float
    yaw: float
    fraction: float
    room: str = ''


@dataclass
class Guess:
    """The search result: best pose, the best clearly different rival."""

    best: Hypothesis
    rival: Optional[Hypothesis]
    candidates: int
    headings: list

    @property
    def margin(self) -> float:
        """Score lead over the rival (1.0 when there is none)."""
        return self.best.fraction - (self.rival.fraction if self.rival else 0.0)


def dominant_angle(points: np.ndarray, neighbour_m: float = 0.15) -> Optional[float]:
    """Return the dominant wall direction of ordered 2D points, modulo 90 deg.

    Directions between consecutive points (closer than `neighbour_m`) are
    folded into [0, 90) deg by quadrupling the angle, which makes 0, 90, 180
    and 270 deg the same, then averaged with their lengths as weights.
    """
    if len(points) < 10:
        return None
    steps = np.diff(points, axis=0)
    length = np.hypot(steps[:, 0], steps[:, 1])
    keep = (length > 1e-3) & (length < neighbour_m)
    if keep.sum() < 5:
        return None
    angle = np.arctan2(steps[keep, 1], steps[keep, 0])
    weight = length[keep]
    mean = math.atan2(np.sum(weight * np.sin(4 * angle)), np.sum(weight * np.cos(4 * angle)))
    return (mean / 4.0) % (math.pi / 2)


def map_dominant_angle(occupied: np.ndarray, resolution: float) -> float:
    """Return the dominant direction of the map's walls, modulo 90 deg."""
    gy, gx = np.gradient(occupied.astype(np.float32))
    magnitude = np.hypot(gx, gy)
    keep = magnitude > 0
    # Gradients are perpendicular to walls; modulo 90 deg that is the same set.
    angle = np.arctan2(gy[keep], gx[keep])
    mean = math.atan2(np.sum(magnitude[keep] * np.sin(4 * angle)),
                      np.sum(magnitude[keep] * np.cos(4 * angle)))
    return (mean / 4.0) % (math.pi / 2)


def free_candidates(occupancy: np.ndarray, resolution: float, origin: tuple,
                    step_m: float = 0.15, clearance_m: float = 0.20) -> np.ndarray:
    """Return (N, 2) map points on a grid in known free space, clear of obstacles.

    `occupancy` is row 0 = lowest y, values 0 free, 100 occupied, -1 unknown.
    """
    blocked = occupancy != 0
    radius = int(math.ceil(clearance_m / resolution))
    clear = ~blocked
    # Shrink free space by the clearance with a square erosion (NumPy only).
    for axis in (0, 1):
        shrunk = clear.copy()
        for shift in range(1, radius + 1):
            shrunk &= np.roll(clear, shift, axis) & np.roll(clear, -shift, axis)
        clear = shrunk
    stride = max(1, int(round(step_m / resolution)))
    rows, cols = np.nonzero(clear[::stride, ::stride])
    return np.column_stack((origin[0] + (cols * stride + 0.5) * resolution,
                            origin[1] + (rows * stride + 0.5) * resolution))


SIGMA_M = 0.05


def score_grid(edge_map: EdgeMap, points: np.ndarray, candidates: np.ndarray,
               yaw: float, sigma: float = SIGMA_M) -> np.ndarray:
    """Mean exp(-(d / sigma)^2) over the beams, for every candidate at one heading."""
    c, s = math.cos(yaw), math.sin(yaw)
    bx = c * points[:, 0] - s * points[:, 1]
    by = s * points[:, 0] + c * points[:, 1]
    scores = np.empty(len(candidates), np.float32)
    chunk = 512
    for start in range(0, len(candidates), chunk):
        cand = candidates[start:start + chunk]
        wx = cand[:, :1] + bx[None, :]
        wy = cand[:, 1:2] + by[None, :]
        d = edge_map.lookup(wx, wy)
        scores[start:start + chunk] = np.mean(np.exp(-np.square(d / sigma)), axis=1)
    return scores


def headings(scan_angle: Optional[float], map_angle: float,
             fine_deg: Sequence[float] = (-8, -6, -4, -2, 0, 2, 4, 6, 8)) -> list:
    """Headings to try: the four square-wall matches, or every 5 deg without walls."""
    if scan_angle is None:
        return [math.radians(a) for a in range(-180, 180, 5)]
    base = map_angle - scan_angle
    return [base + k * math.pi / 2 + math.radians(f) for k in range(4) for f in fine_deg]


def search(edge_map: EdgeMap, points: np.ndarray, candidates: np.ndarray,
           map_angle: float, rooms=None, keep: int = 12,
           rival_distance_m: float = 1.0) -> Optional[Guess]:
    """Score all candidates at the plausible headings; refine the best few."""
    if len(points) < 20 or len(candidates) == 0:
        return None
    tried = headings(dominant_angle(points), map_angle)
    scores = np.stack([score_grid(edge_map, points, candidates, yaw) for yaw in tried])
    flat = np.argsort(scores, axis=None)[::-1]
    # Coarse best per location, then refine the top `keep` distinct ones.
    picked = []
    for index in flat:
        h, i = divmod(int(index), len(candidates))
        x, y = candidates[i]
        if all(math.hypot(x - p[0], y - p[1]) > 0.3 for p in picked):
            picked.append((float(x), float(y), tried[h]))
        if len(picked) >= keep:
            break
    refined = []
    for x, y, yaw in picked:
        hyp = refine(edge_map, points, x, y, yaw)
        hyp.room = room_at(rooms, hyp.x, hyp.y) if rooms else ''
        refined.append(hyp)
    if not refined:
        return None
    refined.sort(key=lambda h: -h.fraction)
    best = refined[0]
    rival = next((h for h in refined[1:]
                  if math.hypot(h.x - best.x, h.y - best.y) > rival_distance_m), None)
    return Guess(best, rival, len(candidates), tried)


def refine(edge_map: EdgeMap, points: np.ndarray, x: float, y: float, yaw: float,
           window_m: float = 0.15, step_m: float = 0.025,
           window_deg: float = 6.0, step_deg: float = 1.0) -> Hypothesis:
    """Return the best-scoring pose on a fine grid around (x, y, yaw)."""
    offsets = np.arange(-window_m, window_m + 1e-9, step_m)
    gx, gy = np.meshgrid(x + offsets, y + offsets)
    grid = np.column_stack((gx.ravel(), gy.ravel()))
    best = None
    for dyaw in np.radians(np.arange(-window_deg, window_deg + 1e-9, step_deg)):
        scores = score_grid(edge_map, points, grid, yaw + dyaw)
        i = int(np.argmax(scores))
        if best is None or scores[i] > best[0]:
            best = (float(scores[i]), grid[i], yaw + dyaw)
    score, (bx, by), byaw = best
    return Hypothesis(float(bx), float(by), math.atan2(math.sin(byaw), math.cos(byaw)), score)


def load_rooms(path: Path) -> list:
    """Load (name, bounds) pairs from a rooms JSON file (see docs/ROOMS.md).

    Format: {"rooms": [{"name": "kitchen", "bounds": {"x_min": 0.0,
    "x_max": 4.2, "y_min": 1.0, "y_max": 5.5}}, ...]}, map frame, metres.
    """
    data = json.loads(Path(path).read_text())
    return [(room['name'], room['bounds']) for room in data.get('rooms', [])]


def room_at(rooms: list, x: float, y: float) -> str:
    """Return the name of the smallest room box containing (x, y), or ''."""
    inside = [(b['x_max'] - b['x_min']) * (b['y_max'] - b['y_min']) for _, b in rooms
              if b['x_min'] <= x <= b['x_max'] and b['y_min'] <= y <= b['y_max']]
    names = [name for name, b in rooms
             if b['x_min'] <= x <= b['x_max'] and b['y_min'] <= y <= b['y_max']]
    return names[int(np.argmin(inside))] if names else ''


def scan_to_points(ranges, angle_min, angle_increment, mount_xy_yaw,
                   max_beams: int = 240, max_range: float = 10.0) -> np.ndarray:
    """Scan end points in the base frame, in beam order (needed by dominant_angle)."""
    return scan_points(ranges, angle_min, angle_increment, *mount_xy_yaw,
                       max_range=max_range, max_beams=max_beams)


def verdict(guess: Guess, amcl_score: Optional[float], amcl_distance: Optional[float],
            min_margin: float = 0.05, suspect_gain: float = 0.25,
            agree_m: float = 0.3) -> str:
    """Summarize a guess against AMCL.

    'ambiguous' when a distant rival scores within `min_margin`; otherwise
    'agrees' when AMCL is within `agree_m`, 'amcl_suspect' when the scan fits
    the guess clearly better than AMCL's pose (by `suspect_gain`), else
    'differs'. 'no_amcl' without an AMCL pose.
    """
    if guess.margin < min_margin:
        return 'ambiguous'
    if amcl_score is None or amcl_distance is None:
        return 'no_amcl'
    if amcl_distance <= agree_m:
        return 'agrees'
    if guess.best.fraction - amcl_score >= suspect_gain:
        return 'amcl_suspect'
    return 'differs'


def near(hyp: Hypothesis, x: float, y: float, distance_m: float) -> bool:
    """True when (x, y) is within `distance_m` of the hypothesis."""
    return math.hypot(hyp.x - x, hyp.y - y) <= distance_m


def should_ask(guess: Guess, verdict_name: str, amcl: Optional[tuple],
               recovering: bool, agree_m: float = 0.3) -> bool:
    """Whether an ambiguous guess needs the operator.

    Not when AMCL sits on one of the two places: AMCL's history has already
    chosen, and the patrol carries on. Yes when AMCL is near neither, when
    there is no AMCL pose, or while the watchdog is relocalizing.
    """
    if verdict_name != 'ambiguous' or guess.rival is None:
        return False
    if recovering or amcl is None:
        return True
    return not (near(guess.best, amcl[0], amcl[1], agree_m)
                or near(guess.rival, amcl[0], amcl[1], agree_m))


def amcl_ok(guess: Guess, verdict_name: str, amcl: Optional[tuple], asking: bool,
            agree_m: float = 0.3) -> bool:
    """Whether a patrol may start on AMCL's pose (published as 'amcl_ok').

    Yes for 'agrees', for 'differs' (the scan fits AMCL's pose about as well
    as the guess) and for 'ambiguous' when AMCL sits on one of the two
    places. No for 'amcl_suspect' (the watchdog reseeds), while the operator
    is being asked, for an ambiguous guess near neither place (a question
    follows) and without an AMCL pose.
    """
    if asking or amcl is None:
        return False
    if verdict_name in ('agrees', 'differs'):
        return True
    if verdict_name == 'ambiguous':
        return any(h is not None and near(h, amcl[0], amcl[1], agree_m)
                   for h in (guess.best, guess.rival))
    return False


def question_text(best: Hypothesis, rival: Hypothesis) -> str:
    """One-line question for the operator naming both places."""
    def place(hyp):
        return (f"{hyp.room or 'unnamed area'} ({hyp.x:.1f}, {hyp.y:.1f}, "
                f'facing {math.degrees(hyp.yaw):.0f} deg)')
    return (f'Not sure where I am. Place 1: {place(best)}, fit {best.fraction:.2f}. '
            f'Place 2: {place(rival)}, fit {rival.fraction:.2f}. '
            'Which place am I in?')


def question_json(guess: Guess) -> dict:
    """The question published on question_topic (see docs/OPERATOR_QUESTIONS.md)."""
    def place(hyp):
        return {'x': round(hyp.x, 2), 'y': round(hyp.y, 2),
                'yaw_deg': round(math.degrees(hyp.yaw), 1), 'room': hyp.room,
                'fit': round(hyp.fraction, 3)}
    return {'open': True, 'text': question_text(guess.best, guess.rival),
            'place_1': place(guess.best), 'place_2': place(guess.rival),
            'margin': round(guess.margin, 3)}


def picked_verdict(picked: Hypothesis, amcl_distance: Optional[float],
                   agree_m: float = 0.3) -> str:
    """Verdict for an operator's pick: AMCL agrees with it or is suspect."""
    if amcl_distance is None:
        return 'no_amcl'
    return 'agrees' if amcl_distance <= agree_m else 'amcl_suspect'


def main():  # noqa: C901 - one node wiring function
    """Run the where_am_i node."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformException, TransformListener

    def yaw_of(q) -> float:
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class WhereAmI(Node):
        """Periodic global pose guess from a lidar scan; compares with AMCL."""

        def __init__(self):
            super().__init__('where_am_i')
            p = self.declare_parameter
            self.period = float(p('period_s', 10.0).value)
            self.max_turn = float(p('max_turn_rate', 0.05).value)
            self.min_margin = float(p('min_margin', 0.05).value)
            self.rival_distance = float(p('rival_distance_m', 1.0).value)
            self.agree_m = float(p('agree_m', 0.3).value)
            self.suspect_gain = float(p('suspect_gain', 0.25).value)
            self.candidate_step = float(p('candidate_step_m', 0.15).value)
            self.clearance = float(p('robot_clearance_m', 0.20).value)
            self.max_range = float(p('max_range_m', 10.0).value)
            self.max_beams = int(p('max_beams', 240).value)
            rooms_file = str(p('rooms_file', '').value)
            self.rooms = load_rooms(Path(rooms_file)) if rooms_file else []
            self.ask_enabled = bool(p('ask_operator', True).value)
            self.ask_after = int(p('ask_after', 2).value)
            self.ask_repeat_s = float(p('ask_repeat_s', 600.0).value)
            self.question_timeout_s = float(p('question_timeout_s', 900.0).value)
            self.pick_hold_m = float(p('pick_hold_m', 0.3).value)
            self.map_frame = str(p('map_frame', 'map').value)
            self.base_frame = str(p('base_frame', 'base_link').value)
            # Used only if TF cannot give the lidar's pose in base_frame.
            self.fallback_mount = (float(p('fallback_scan_x_m', 0.0).value),
                                   float(p('fallback_scan_y_m', 0.0).value),
                                   float(p('fallback_scan_yaw_rad', 0.0).value))
            self.mount = None
            self.edge = self.candidates = self.map_angle = None
            self.scan = self.amcl = None
            self.turn_rate = 0.0
            self.odom_xy = None
            self.recovering = False
            self.ambiguous_count = 0
            self.question = None     # (best, rival, odom_xy, time) while asking
            self.last_asked = -math.inf
            self.pick = None         # (Hypothesis, odom_xy, time) after an answer
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, p('map_topic', '/map').value,
                                     self._on_map, latched)
            self.create_subscription(LaserScan, p('scan_topic', '/scan').value,
                                     self._on_scan, qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped,
                                     p('amcl_pose_topic', '/amcl_pose').value,
                                     self._on_amcl, 10)
            self.create_subscription(Odometry, p('odom_topic', '/odom').value,
                                     self._on_odom, qos_profile_sensor_data)
            self.create_subscription(
                Bool, p('recovery_active_topic', '/localization/recovery_active').value,
                self._on_recovery, latched)
            self.pose_pub = self.create_publisher(
                PoseWithCovarianceStamped, p('pose_topic', '/where_am_i/pose').value, 10)
            self.status_pub = self.create_publisher(
                String, p('status_topic', '/where_am_i/status').value, 10)
            self.question_pub = self.create_publisher(
                String, p('question_topic', '/where_am_i/question').value, latched)
            self.create_service(Trigger, p('guess_service', '/where_am_i/guess').value,
                                self._on_request)
            self.create_service(Trigger, p('pick_best_service', '/where_am_i/pick_best').value,
                                lambda _q, r: self._on_pick(r, rival=False))
            self.create_service(Trigger, p('pick_rival_service', '/where_am_i/pick_rival').value,
                                lambda _q, r: self._on_pick(r, rival=True))
            # AMCL publishes amcl_pose only when its filter updates; a node
            # started after that first message would see no AMCL pose until
            # the robot moves, so fall back to the map -> base transform.
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(self.period, self._on_timer)

        def _on_map(self, msg):
            info = msg.info
            if abs(yaw_of(info.origin.orientation)) > 1e-3:
                self.get_logger().error('Rotated map origins are not supported')
                return
            occupancy = np.asarray(msg.data, np.int16).reshape(info.height, info.width)
            origin = (info.origin.position.x, info.origin.position.y)
            self.edge = EdgeMap.from_occupancy(msg.data, info.width, info.height,
                                               info.resolution, *origin)
            # Free (<= 25) -> 0, occupied (>= 65) -> 100, the rest unknown.
            grid = np.full(occupancy.shape, -1, np.int16)
            grid[(occupancy >= 0) & (occupancy <= 25)] = 0
            grid[occupancy >= 65] = 100
            self.candidates = free_candidates(grid, info.resolution, origin,
                                              self.candidate_step, self.clearance)
            self.map_angle = map_dominant_angle(occupancy >= 65, info.resolution)
            self.get_logger().info(
                f'map {info.width}x{info.height}: {len(self.candidates)} candidate spots, '
                f'walls at {math.degrees(self.map_angle):.1f} deg')

        def _on_scan(self, msg):
            self.scan = msg

        def _scan_mount(self, frame_id):
            """Lidar pose (x, y, yaw) in base_frame, from TF once."""
            if self.mount is not None:
                return self.mount
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame_id, Time())
            except TransformException as error:
                self.get_logger().warning(
                    f'No TF {self.base_frame} -> {frame_id} ({error}); using the '
                    'fallback_scan_* parameters', throttle_duration_sec=30.0)
                return self.fallback_mount
            t = tf.transform.translation
            self.mount = (t.x, t.y, yaw_of(tf.transform.rotation))
            self.get_logger().info(
                f'Lidar {frame_id} at ({t.x:.3f}, {t.y:.3f}) m, '
                f'{math.degrees(self.mount[2]):.1f} deg in {self.base_frame}')
            return self.mount

        def _on_amcl(self, msg):
            self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                         yaw_of(msg.pose.pose.orientation))

        def _on_odom(self, msg):
            self.turn_rate = msg.twist.twist.angular.z
            self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

        def _amcl_pose(self):
            if self.amcl is not None:
                return self.amcl
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            except TransformException:
                return None
            t = tf.transform.translation
            return (t.x, t.y, yaw_of(tf.transform.rotation))

        def _on_recovery(self, msg):
            self.recovering = bool(msg.data)

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _moved_from(self, odom_xy):
            if odom_xy is None or self.odom_xy is None:
                return 0.0
            return math.hypot(self.odom_xy[0] - odom_xy[0], self.odom_xy[1] - odom_xy[1])

        def _question_open(self):
            if self.question is None:
                return False
            _, _, odom_xy, asked = self.question
            if (self._now() - asked > self.question_timeout_s
                    or self._moved_from(odom_xy) > self.pick_hold_m):
                self.question = None
                self.question_pub.publish(String(data=json.dumps({'open': False})))
            return self.question is not None

        def _active_pick(self):
            if self.pick is None:
                return None
            hyp, odom_xy, picked = self.pick
            if (self._now() - picked > self.question_timeout_s
                    or self._moved_from(odom_xy) > self.pick_hold_m):
                self.get_logger().info('Operator pick released (robot moved or timed out)')
                self.pick = None
                return None
            return hyp

        def _on_pick(self, response, rival):
            if not self._question_open():
                response.success = False
                response.message = 'no open where_am_i question (or the robot moved)'
                return response
            best, other, _, _ = self.question
            chosen = other if rival else best
            self.pick = (chosen, self.odom_xy, self._now())
            self.question = None
            self.question_pub.publish(String(data=json.dumps({'open': False})))
            self.ambiguous_count = 0
            self.get_logger().warning(
                f'Operator picked place {2 if rival else 1}: {chosen.room} '
                f'({chosen.x:.2f}, {chosen.y:.2f}, {math.degrees(chosen.yaw):.0f} deg)')
            status = self._guess()
            response.success = True
            response.message = json.dumps(status) if status else 'picked; no scan yet'
            return response

        def _ask(self, guess):
            now = self._now()
            if self._question_open() or now - self.last_asked < self.ask_repeat_s:
                return
            self.question = (guess.best, guess.rival, self.odom_xy, now)
            self.last_asked = now
            question = question_json(guess)
            self.question_pub.publish(String(data=json.dumps(question)))
            self.get_logger().warning(f"Asking the operator: {question['text']}")

        def _on_timer(self):
            if abs(self.turn_rate) <= self.max_turn:
                self._guess()

        def _on_request(self, _request, response):
            status = self._guess()
            response.success = status is not None and status['verdict'] != 'ambiguous'
            response.message = json.dumps(status) if status else 'no map or scan yet'
            return response

        def _guess(self):
            if self.edge is None or self.scan is None:
                return None
            scan = self.scan
            points = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                    self._scan_mount(scan.header.frame_id),
                                    self.max_beams, self.max_range)
            guess = search(self.edge, points, self.candidates, self.map_angle, self.rooms,
                           rival_distance_m=self.rival_distance)
            if guess is None:
                return None
            amcl_score = amcl_distance = None
            amcl = self._amcl_pose()
            if amcl is not None:
                ax, ay, ayaw = amcl
                amcl_score = float(score_grid(self.edge, points, np.array([[ax, ay]]), ayaw)[0])
                amcl_distance = math.hypot(guess.best.x - ax, guess.best.y - ay)
            picked = self._active_pick()
            if picked is not None:
                # The operator named the place; refine there and trust it.
                refined = refine(self.edge, points, picked.x, picked.y, picked.yaw)
                refined.room = picked.room
                other = next((h for h in (guess.best, guess.rival)
                              if h is not None
                              and not near(h, refined.x, refined.y, self.rival_distance)),
                             None)
                guess = Guess(refined, other, guess.candidates, guess.headings)
                if amcl is not None:
                    amcl_distance = math.hypot(refined.x - amcl[0], refined.y - amcl[1])
                verdict_name = picked_verdict(refined, amcl_distance, self.agree_m)
            else:
                verdict_name = verdict(guess, amcl_score, amcl_distance, self.min_margin,
                                       self.suspect_gain, self.agree_m)
                self.ambiguous_count = (self.ambiguous_count + 1
                                        if verdict_name == 'ambiguous' else 0)
                if (self.ask_enabled and self.ambiguous_count >= self.ask_after
                        and should_ask(guess, verdict_name, amcl, self.recovering,
                                       self.agree_m)):
                    self._ask(guess)
            best = guess.best
            asking = self._question_open()
            status = {
                'verdict': verdict_name,
                'amcl_ok': amcl_ok(guess, verdict_name, amcl, asking, self.agree_m),
                'asking': asking,
                'operator_pick': picked is not None,
                'x': round(best.x, 3), 'y': round(best.y, 3),
                'yaw_deg': round(math.degrees(best.yaw), 1), 'room': best.room,
                'fit': round(best.fraction, 3), 'margin': round(guess.margin, 3),
                'rival': None if guess.rival is None else {
                    'x': round(guess.rival.x, 2), 'y': round(guess.rival.y, 2),
                    'yaw_deg': round(math.degrees(guess.rival.yaw), 1),
                    'room': guess.rival.room, 'fit': round(guess.rival.fraction, 3)},
                'amcl_fit': None if amcl_score is None else round(amcl_score, 3),
                'amcl_distance_m': None if amcl_distance is None else round(amcl_distance, 3),
            }
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = scan.header.stamp
            pose.pose.pose.position.x = best.x
            pose.pose.pose.position.y = best.y
            pose.pose.pose.orientation.z = math.sin(best.yaw / 2)
            pose.pose.pose.orientation.w = math.cos(best.yaw / 2)
            # Rough spread: tight when the rival is far behind.
            sigma = 0.05 if guess.margin >= 0.1 else 0.5
            pose.pose.covariance[0] = pose.pose.covariance[7] = sigma ** 2
            pose.pose.covariance[35] = math.radians(3 if guess.margin >= 0.1 else 30) ** 2
            self.pose_pub.publish(pose)
            self.status_pub.publish(String(data=json.dumps(status)))
            if status['verdict'] in ('amcl_suspect', 'ambiguous') or picked is not None:
                self.get_logger().warning(f'where_am_i: {status}')
            return status

    rclpy.init()
    node = WhereAmI()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
