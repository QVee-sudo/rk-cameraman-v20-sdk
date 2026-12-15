"""窄道必须有通向参考前方的已观测路径，不能因空白或过窄伪造通道。"""
import math

import numpy as np
import pytest

from rk_cameraman_nav2.local_path_guide import Grid, local_guide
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
