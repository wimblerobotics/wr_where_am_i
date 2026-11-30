# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Tests for the where_am_i global pose search."""

import math

import numpy as np
import pytest

from wr_localization_watchdog.scan_map_fit import EdgeMap
from wr_where_am_i import where_am_i as w

RES = 0.05
ORIGIN = (0.0, 0.0)
MOUNT = (-0.177, 0.0, 0.0)


def _house():
    """10 x 8 m: two rooms joined by a door, a closet block and a counter."""
    grid = np.zeros((160, 200), np.int16)          # rows = y, row 0 = lowest y
    grid[:2, :] = grid[-2:, :] = grid[:, :2] = grid[:, -2:] = 100
    grid[:, 118:120] = 100                          # dividing wall at x = 5.9 m
    grid[60:78, 118:120] = 0                        # door 0.9 m wide
    grid[110:158, 150:198] = 100                    # closet block, room B corner
    grid[20:30, 20:80] = 100                        # counter in room A
    return grid


def _scan(grid, pose, beams=360, max_range=8.0):
    """Ray-cast a 360-degree scan from the lidar at `pose` (base_link pose)."""
    x, y, yaw = pose
    lx = x + MOUNT[0] * math.cos(yaw)
    ly = y + MOUNT[0] * math.sin(yaw)
    angles = np.arange(beams) * 2 * math.pi / beams
    ranges = np.full(beams, np.inf)
    for i, a in enumerate(angles):
        for r in np.arange(0.05, max_range, RES / 2):
            cx = int((lx + r * math.cos(yaw + a)) / RES)
            cy = int((ly + r * math.sin(yaw + a)) / RES)
            if not (0 <= cy < grid.shape[0] and 0 <= cx < grid.shape[1]):
                break
            if grid[cy, cx] == 100:
                ranges[i] = r
                break
    return ranges, 0.0, 2 * math.pi / beams


@pytest.fixture(scope='module')
def house():
    grid = _house()
    edge = EdgeMap.from_occupancy(grid.ravel(), grid.shape[1], grid.shape[0], RES, *ORIGIN)
    return grid, edge, w.free_candidates(grid, RES, ORIGIN), w.map_dominant_angle(grid == 100, RES)


ROOMS = [('room_a', {'x_min': 0.0, 'x_max': 5.9, 'y_min': 0.0, 'y_max': 8.0}),
         ('room_b', {'x_min': 5.9, 'x_max': 10.0, 'y_min': 0.0, 'y_max': 8.0})]


@pytest.mark.parametrize('pose', [(2.0, 4.5, math.radians(30)),
                                  (7.5, 2.0, math.radians(-120)),
                                  (4.4, 6.0, math.radians(178))])
def test_search_finds_pose_without_prior(house, pose):
    grid, edge, candidates, map_angle = house
    points = w.scan_to_points(*_scan(grid, pose), MOUNT)
    guess = w.search(edge, points, candidates, map_angle, ROOMS)
    assert math.hypot(guess.best.x - pose[0], guess.best.y - pose[1]) < 0.1
    yaw_error = math.atan2(math.sin(guess.best.yaw - pose[2]), math.cos(guess.best.yaw - pose[2]))
    assert abs(math.degrees(yaw_error)) < 3
    assert guess.best.room == ('room_a' if pose[0] < 5.9 else 'room_b')


def test_map_and_scan_wall_angles(house):
    grid, _, _, map_angle = house
    assert math.degrees(map_angle) == pytest.approx(0.0, abs=0.5) or \
        math.degrees(map_angle) == pytest.approx(90.0, abs=0.5)
    points = w.scan_to_points(*_scan(grid, (2.0, 4.5, math.radians(30))), MOUNT)
    # Walls seen from a robot turned 30 deg run at -30 deg (= 60 deg mod 90).
    assert math.degrees(w.dominant_angle(points)) == pytest.approx(60.0, abs=2.0)


def test_candidates_stay_clear_of_walls(house):
    _, edge, candidates, _ = house
    assert len(candidates) > 100
    assert np.all(edge.lookup(candidates[:, 0], candidates[:, 1]) >= 0.15)


def test_headings_without_walls_cover_the_circle():
    assert len(w.headings(None, 0.0)) == 72
    assert len(w.headings(0.1, 0.0)) == 4 * 9


def test_room_at_prefers_smallest_box():
    rooms = ROOMS + [('closet', {'x_min': 7.5, 'x_max': 9.9, 'y_min': 5.5, 'y_max': 7.9})]
    assert w.room_at(rooms, 8.0, 6.0) == 'closet'
    assert w.room_at(rooms, 1.0, 1.0) == 'room_a'
    assert w.room_at(rooms, -1.0, 1.0) == ''


def test_verdicts():
    best = w.Hypothesis(1.0, 1.0, 0.0, 0.8)
    clear = w.Guess(best, w.Hypothesis(5.0, 5.0, 0.0, 0.5), 100, [])
    close = w.Guess(best, w.Hypothesis(5.0, 5.0, 0.0, 0.78), 100, [])
    assert w.verdict(close, 0.8, 0.0) == 'ambiguous'
    assert w.verdict(clear, None, None) == 'no_amcl'
    assert w.verdict(clear, 0.8, 0.1) == 'agrees'
    assert w.verdict(clear, 0.1, 0.9) == 'amcl_suspect'
    assert w.verdict(clear, 0.7, 0.9) == 'differs'


def test_ask_the_operator_only_when_amcl_has_not_chosen():
    from wr_where_am_i.where_am_i import Guess, Hypothesis, should_ask
    best = Hypothesis(5.0, 9.5, 0.0, 0.70, 'hall')
    rival = Hypothesis(8.0, 9.5, 3.14, 0.68, 'hall')
    guess = Guess(best, rival, 100, [])
    assert should_ask(guess, 'ambiguous', None, recovering=False)        # no AMCL
    assert should_ask(guess, 'ambiguous', (2.0, 2.0, 0.0), recovering=False)
    assert not should_ask(guess, 'ambiguous', (8.1, 9.5, 3.1), recovering=False)
    assert should_ask(guess, 'ambiguous', (8.1, 9.5, 3.1), recovering=True)
    assert not should_ask(guess, 'agrees', None, recovering=True)
    assert not should_ask(Guess(best, None, 100, []), 'ambiguous', None, recovering=True)


def test_question_names_both_places_and_pick_verdict():
    from wr_where_am_i.where_am_i import Hypothesis, picked_verdict, question_text
    text = question_text(Hypothesis(5.0, 9.5, 0.0, 0.70, 'hall'),
                         Hypothesis(8.0, 9.5, 3.14159, 0.68, ''))
    assert 'Place 1: hall (5.0, 9.5, facing 0 deg)' in text
    assert 'Place 2: unnamed area (8.0, 9.5, facing 180 deg)' in text
    picked = Hypothesis(8.0, 9.5, 0.0, 0.7)
    assert picked_verdict(picked, 0.1) == 'agrees'
    assert picked_verdict(picked, 3.0) == 'amcl_suspect'
    assert picked_verdict(picked, None) == 'no_amcl'


def test_amcl_ok_decides_whether_a_patrol_may_start():
    from wr_where_am_i.where_am_i import amcl_ok, Guess, Hypothesis
    best = Hypothesis(5.0, 9.5, 0.0, 0.70, 'hall')
    rival = Hypothesis(8.0, 9.5, 3.14, 0.68, 'hall')
    guess = Guess(best, rival, 100, [])
    assert amcl_ok(guess, 'agrees', (5.0, 9.5, 0.0), asking=False)
    assert amcl_ok(guess, 'differs', (2.0, 2.0, 0.0), asking=False)
    # Ambiguous with AMCL on either place: AMCL's history has chosen.
    assert amcl_ok(guess, 'ambiguous', (8.1, 9.5, 3.1), asking=False)
    assert amcl_ok(guess, 'ambiguous', (5.0, 9.6, 0.0), asking=False)
    # Near neither (a question follows), asking, suspect, or no AMCL pose.
    assert not amcl_ok(guess, 'ambiguous', (2.0, 2.0, 0.0), asking=False)
    assert not amcl_ok(guess, 'ambiguous', (5.0, 9.5, 0.0), asking=True)
    assert not amcl_ok(guess, 'amcl_suspect', (2.0, 2.0, 0.0), asking=False)
    assert not amcl_ok(guess, 'agrees', None, asking=False)


def test_question_json_carries_both_places_for_an_operator_interface():
    from wr_where_am_i.where_am_i import Guess, Hypothesis, question_json
    guess = Guess(Hypothesis(5.0, 9.5, 0.0, 0.70, 'hall'),
                  Hypothesis(8.0, 9.5, 3.14159, 0.68, ''), 100, [])
    question = question_json(guess)
    assert question['open'] is True
    assert question['place_1'] == {'x': 5.0, 'y': 9.5, 'yaw_deg': 0.0, 'room': 'hall',
                                   'fit': 0.7}
    assert question['place_2']['yaw_deg'] == pytest.approx(180.0, abs=0.1)
    assert question['margin'] == pytest.approx(0.02)
    assert 'Which place am I in?' in question['text']


def test_rooms_file_names_the_smallest_containing_room(tmp_path):
    rooms_file = tmp_path / 'rooms.json'
    rooms_file.write_text(
        '{"rooms": [{"name": "house", "bounds": {"x_min": 0, "x_max": 10, "y_min": 0,'
        ' "y_max": 8}}, {"name": "closet", "bounds": {"x_min": 1, "x_max": 2,'
        ' "y_min": 1, "y_max": 2}}]}')
    rooms = w.load_rooms(rooms_file)
    assert w.room_at(rooms, 1.5, 1.5) == 'closet'
    assert w.room_at(rooms, 5.0, 5.0) == 'house'
    assert w.room_at(rooms, 20.0, 5.0) == ''
