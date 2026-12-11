import math

from navigation.planner_readiness import (
    evidence_is_fresh,
    map_contains_hits,
    path_clears_hits,
    project_scan,
    scan_for_map,
)


def test_freshness_requires_post_start_scan_and_two_new_map_frames():
    assert evidence_is_fresh(10, 20, 30, 40, 0.1, 2, 2)
    assert not evidence_is_fresh(20, 10, 30, 40, 0.1, 2, 2)
    assert not evidence_is_fresh(10, 30, 20, 40, 0.1, 2, 2)
    assert not evidence_is_fresh(10, 20, 30, 40, 0.1, 1, 2)
    assert not evidence_is_fresh(10, 20, 30, 40, 0.1, 2, 1)
    assert not evidence_is_fresh(10, 20, 30, 2_000_000_040, 0.1, 2, 2)
    assert not evidence_is_fresh(10, 20, 30, 40, 2.0, 2, 2)
    assert not evidence_is_fresh(10, 20, 50, 40, 0.1, 2, 2)


def test_empty_costmap_cannot_hide_a_fresh_lidar_obstacle():
    data = [0] * 100
    args = (10, 10, 0.2, (0.0, 0.0), [(1.0, 1.0)])
    assert not map_contains_hits(data, *args)
    data[55] = 255
    assert not map_contains_hits(data, *args)
    data[55] = 252
    assert not map_contains_hits(data, *args)
    data[55] = 254
    assert map_contains_hits(data, *args)
    assert not map_contains_hits(data, 10, 10, 0.2, (0, 0), [(3.0, 0.0)])
    assert not map_contains_hits([], 10, 10, 0.2, (0, 0), [])


def test_faster_scans_do_not_starve_a_slower_fresh_costmap():
    scans = [(100, 1.0, []), (200, 1.1, []), (300, 1.2, [])]
    assert scan_for_map(scans, 250) == scans[1]
    assert scan_for_map(scans, 50) is None
    assert scan_for_map([], 250) is None


def test_valid_empty_water_scan_and_invalid_sensor_data_are_distinct():
    transform = (0, 0, 0.2, 0, 0, 0, 1)
    assert project_scan([math.inf] * 10, 0.0, 0.1, 0.1, 10.0, transform) == (True, [])
    assert project_scan([math.nan] * 10, 0.0, 0.1, 0.1, 10.0, transform) == (False, [])
    assert project_scan([], 0.0, 0.1, 0.1, 10.0, transform) == (False, [])
    assert project_scan([1.0], 0.0, 0.0, 0.1, 10.0, transform) == (False, [])
    assert project_scan([1.0], 0.0, 0.1, 0.1, math.inf, transform) == (False, [])
    assert project_scan([1.0], 0.0, 0.1, 0.1, 10.0, (math.nan,) * 7) == (False, [])
    valid, hits = project_scan([1.0], 0.0, 0.1, 0.1, 10.0, transform)
    assert valid and hits == [(1.0, 0.0)]


def test_scan_projection_respects_roll_and_obstacle_height():
    # A downward-facing beam ending below the costmap height filter is not a wall.
    transform = (0, 0, 0.2, 0, math.sin(math.pi / 4), 0, math.cos(math.pi / 4))
    assert project_scan([1.0], 0.0, 0.1, 0.1, 10.0, transform) == (True, [])


def test_scan_collision_guard_checks_hull_and_interpolated_path():
    straight = [(0.0, 0.0, 0.0), (8.0, 0.0, 0.0)]
    assert not path_clears_hits(straight, [(1.5, 0.1)])
    assert path_clears_hits(straight, [(1.5, 0.4)])
    assert not path_clears_hits([(0, 0, 0), (math.nan, 0, 0)], [])
    assert not path_clears_hits([], [])
