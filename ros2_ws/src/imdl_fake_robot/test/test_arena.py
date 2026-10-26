"""The arena geometry: a ray stops at a wall, a plan goes round a solid."""

import math

import pytest

from imdl_fake_robot.arena import (
    Box, LASER_MIN_RANGE, build_arena, feed_arena,
)

SILOS = [
    {'id': 'S1', 'x': -0.60, 'y': 1.05},
    {'id': 'S2', 'x': 0.25, 'y': 1.05},
    {'id': 'S3', 'x': 1.10, 'y': 1.05},
    {'id': 'S4', 'x': 1.95, 'y': 1.05},
]


@pytest.fixture(scope='module')
def arena():
    return feed_arena(SILOS)


def test_the_walls_are_on_the_map_and_the_middle_is_free(arena):
    assert not arena.occupied(0.0, 0.0)
    assert arena.occupied(-2.05, 0.0)   # the left wall
    assert arena.occupied(0.0, 3.05)    # the top wall


def test_off_the_grid_reads_as_blocked(arena):
    """Unknown has to count as blocked, or the planner escapes the arena."""
    assert arena.occupied(99.0, 99.0)


def test_each_configured_silo_is_a_solid(arena):
    for silo in SILOS:
        assert arena.occupied(silo['x'], silo['y']), silo['id']


def test_a_ray_at_a_wall_measures_the_distance_to_it():
    arena = build_arena(bounds=(0.0, 0.0, 4.0, 4.0))
    # From (1, 1) facing +x, the inside of the right wall is 3 m away.
    assert arena.cast(1.0, 1.0, 0.0) == pytest.approx(3.0, abs=0.05)


def test_a_ray_stops_at_the_nearer_of_two_obstacles():
    arena = build_arena((Box(2.0, 0.5, 2.2, 1.5),), bounds=(0.0, 0.0, 4.0, 4.0))
    assert arena.cast(1.0, 1.0, 0.0) == pytest.approx(1.0, abs=0.05)


def test_a_ray_never_reports_closer_than_the_lidar_can_see():
    """The C1 cannot see inside 0.1 m, and reporting that it did would make
    slam_toolbox throw the scan away."""
    arena = build_arena(bounds=(0.0, 0.0, 4.0, 4.0))
    assert arena.cast(0.01, 1.0, math.pi) == LASER_MIN_RANGE


def test_a_full_scan_has_one_range_per_beam(arena):
    ranges = arena.scan_from(0.0, 0.0, 0.0, beams=90)
    assert len(ranges) == 90
    assert all(r > 0 for r in ranges)


def test_the_costmap_is_lethal_on_a_wall_and_free_in_the_middle(arena):
    costs = arena.inflated()
    wall = arena.cell_of(-2.05, 0.0)
    middle = arena.cell_of(0.0, 0.0)
    assert costs[wall[1] * arena.width + wall[0]] == 254
    assert costs[middle[1] * arena.width + middle[0]] == 0


def test_the_costmap_falls_off_with_distance_from_an_obstacle():
    arena = build_arena((Box(2.0, 1.9, 2.1, 2.1),), bounds=(0.0, 0.0, 4.0, 4.0))
    costs = arena.inflated()

    def cost_at(x, y):
        col, row = arena.cell_of(x, y)
        return costs[row * arena.width + col]

    assert cost_at(2.05, 2.0) == 254
    assert cost_at(2.25, 2.0) > cost_at(2.45, 2.0)


def test_a_plan_reaches_a_free_goal(arena):
    path = arena.plan((0.0, 0.0), (1.80, 0.40))
    assert path
    assert path[0] == (0.0, 0.0)
    assert math.hypot(path[-1][0] - 1.80, path[-1][1] - 0.40) < 0.1


def test_a_plan_to_a_silo_stops_outside_it(arena):
    """A silo's outlet is inside the silo, so the goal is always in a solid.
    The plan has to end next to it rather than giving up."""
    path = arena.plan((0.0, 0.0), (1.95, 1.05))
    assert path
    assert not arena.occupied(*path[-1])


def test_no_waypoint_on_a_plan_sits_in_a_solid(arena):
    for x, y in arena.plan((-1.50, 0.20), (3.40, 0.20)):
        assert not arena.occupied(x, y), (x, y)


def test_a_plan_round_a_post_is_longer_than_the_straight_line():
    arena = build_arena((Box(1.9, 0.0, 2.1, 3.0),), bounds=(0.0, 0.0, 4.0, 4.0))
    path = arena.plan((1.0, 1.5), (3.0, 1.5))
    assert path
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                 for a, b in zip(path, path[1:]))
    assert length > 2.0


def test_an_unreachable_goal_gives_no_plan_rather_than_a_wrong_one():
    """A fake that teleports through a wall teaches nobody anything."""
    arena = build_arena((Box(1.9, 0.0, 2.1, 4.0),), bounds=(0.0, 0.0, 4.0, 4.0))
    assert arena.plan((1.0, 1.5), (3.0, 1.5)) == []
