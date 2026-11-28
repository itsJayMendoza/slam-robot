import math

from slam_robot_waypoints.patrol import Route


def test_route_runs_once_without_loop():
    r = Route([(0, 0), (1, 0), (1, 1)])
    seen = [r.index]
    while r.advance():
        seen.append(r.index)
    assert seen == [0, 1, 2]


def test_loop_wraps_and_counts_laps():
    r = Route([(0, 0), (1, 0)], loop=True)
    order = [(r.index, r.lap)]
    for _ in range(4):
        assert r.advance()
        order.append((r.index, r.lap))
    assert order == [(0, 1), (1, 1), (0, 2), (1, 2), (0, 3)]


def test_heading_follows_the_leg():
    r = Route([(0, 0), (1, 0), (1, 1)], loop=True)
    assert r.heading(1) == 0.0
    assert math.isclose(r.heading(2), math.pi / 2)
    assert math.isclose(r.heading(0, start=(-1, -1)), math.pi / 4)   # first lap: from the robot
    r.lap = 2
    assert math.isclose(r.heading(0), math.atan2(-1, -1))            # later laps: from the last point


def test_undo_clear_and_save_load(tmp_path):
    r = Route([(0, 0), (1, 2)], loop=True)
    r.add(3, 4)
    r.undo()
    assert r.points == [(0.0, 0.0, None), (1.0, 2.0, None)]
    path = tmp_path / "sub" / "route.yaml"
    r.save(str(path))
    back = Route.load(str(path))
    assert back.points == r.points and back.loop
    r.clear()
    assert r.points == [] and r.index == 0
    assert Route.load(str(tmp_path / "missing.yaml")).points == []


def test_dragged_heading_wins_and_survives_save(tmp_path):
    r = Route([(0, 0), (1, 0, 2.0)])
    assert r.heading(1) == 2.0
    r.add(2, 2, -1.5)
    path = str(tmp_path / "route.yaml")
    r.save(path)
    assert Route.load(path).points == [(0.0, 0.0, None), (1.0, 0.0, 2.0), (2.0, 2.0, -1.5)]
