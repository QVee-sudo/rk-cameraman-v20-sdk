"""窄道必须有通向参考前方的已观测路径，不能因空白或过窄伪造通道。"""
import math

import numpy as np
import pytest

from rk_cameraman_nav2.path_guidance import Grid, local_guide
from rk_cameraman_nav2.velocity_safety import passage_monitor_allowed


def guide(width, angle=0., *, unknown=False, side=0, single=False):
    grid = Grid(np.zeros((160, 160), dtype=np.int16), (-8., -8.), .10)
    y, x = np.indices(grid.costs.shape)
    x, y = (x-79.5)*.1, (y-79.5)*.1
    inside = (x >= 1.) & (x <= 2.)
    grid.costs[inside & (y > width/2)] = 100
    if not single:
        grid.costs[inside & (y < -width/2)] = 100
    if unknown:
        grid.costs[inside & (grid.costs == 0)] = -1
    path = np.array([[0., 0.], [1.5, .2], [4., 0.]])
    return local_guide(grid, path, (0., 0.), side, clearance=.72, visual_speed=2.,
                       yaw=angle, measured_speed=.25, yaw_limit=1.2)


@pytest.mark.parametrize('angle,side', [(0., 0.), (.35, -1.), (-.35, 1.)])
def test_passage_reconnects_reference(angle, side):
    status, path = guide(1.16, angle, side=side)
    assert status == 'PASSAGE'
    assert path[-1, 0] > 2. and abs(path[:, 1]).max() < .23


def test_no_shortcut():
    assert guide(.64)[0] != 'PASSAGE'
    assert guide(1.16, unknown=True)[0] != 'PASSAGE'
    assert guide(1.16, single=True)[0] != 'PASSAGE'
    assert guide(2.20)[0] == 'REFERENCE_CLEAR'


def test_passage_gate():
    assert passage_monitor_allowed('PASSAGE', .64, .68)
    for v, raw in [(1.2, .2), (.2, 1.2), (math.nan, .3), (0., 0.)]:
        assert not passage_monitor_allowed('PASSAGE', v, raw)
    assert not passage_monitor_allowed('DETOUR', .3, .4)


@pytest.mark.parametrize('barrier', [100, -1])
def test_short_blind_alley_cannot_use_passage_monitor(barrier):
    """入口足够宽，但已观测的可行区止于两墙之间，不得以窄道名义驶入。"""
    grid = Grid(np.zeros((160, 160), dtype=np.int16), (-8., -8.), .10)
    y, x = np.indices(grid.costs.shape)
    x, y = (x-79.5)*.1, (y-79.5)*.1
    grid.costs[(x >= .75) & (x <= 2.1) & (abs(y) > .55)] = 100
    grid.costs[(x >= 1.8) & (x <= 2.1)] = barrier
    status, _ = local_guide(grid, np.array([[0., 0.], [4., 0.]]), (0., 0.),
                            clearance=.72, visual_speed=2., yaw=0., yaw_limit=1.2)
    assert status != 'PASSAGE'


@pytest.mark.parametrize("side", [-1, 1])
def test_distant_gap_does_not_reverse_reference_turn(side):
    """近端可走且有余量时，远端射线更长不应导致反向绕门。"""
    grid = Grid(np.zeros((160, 160), dtype=np.int16), (-8.05, -8.05), .1)
    y, x = np.indices(grid.costs.shape)
    x, y = (x - 80) / 10, side * (y - 80) / 10
    grid.costs[(x >= 5.4) & (x <= 5.8) & (y >= -1.2) & (y <= -1.)] = 100
    grid.costs[(x == 6.3) & (y >= -.4) & (y <= 1.1)] = 100
    yaw = .08 * side
    reference = np.array([[0., 0.], [2., -.1 * side], [3.8, -1.4 * side]])
    previous = np.array([[0., 0.], [4., .32 * side]])
    status, path = local_guide(grid, reference, (0., 0.), clearance=.72,
                               visual_speed=2.31, yaw=yaw, previous=previous,
                               yaw_limit=1.2, measured_speed=2.28)
    assert status == "DETOUR_VISIBLE"
    assert side * (math.atan2(path[-1, 1], path[-1, 0]) - yaw) < 0.
    assert np.linalg.norm(path[-1] - path[0]) >= 3.44


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("barrier", [-1, 100])
def test_only_observed_exit_can_turn_away_from_reference(side, barrier):
    """参考侧遇墙或缺少观测，仍应向相反方向绕行。"""
    grid = Grid(np.zeros((160, 160), dtype=np.int16), (-8.05, -8.05), .1)
    y, x = np.indices(grid.costs.shape)
    x, y = (x - 80) / 10, side * (y - 80) / 10
    wall = (x >= 1.7) & (x < 2.5)
    grid.costs[wall & (y <= .2)] = barrier
    grid.costs[wall & (abs(y) < .11)] = 100
    reference = np.array([[0., 0.], [2., -.25 * side], [4., -1. * side]])
    status, path = local_guide(grid, reference, (0., 0.), clearance=.72,
                               visual_speed=2., yaw=0., previous=np.array([[0., 0.], [4., 0.]]),
                               yaw_limit=1.2, measured_speed=1.5)
    assert status == "DETOUR_VISIBLE"
    assert path[-1, 0] > 2.5 and side * path[-1, 1] > 0.
    assert (grid.costs[tuple(grid.indices(path).T)] == 0).all()
