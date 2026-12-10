"""在 Nav2 滚动代价地图的已观测区域内规划短绕行。"""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .velocity_safety import NAV2_LETHAL_COST, ROTATION_STOP_RADIUS_M


@dataclass(frozen=True)
class Grid:
    costs: np.ndarray
    origin: tuple[float, float]
    resolution: float

    def indices(self, xy):
        ij = np.floor((np.asarray(xy) - self.origin)/self.resolution).astype(int)
        return ij[..., ::-1]

    def centers(self, indices):
        return (np.asarray(indices)[..., ::-1]+.5)*self.resolution+self.origin


def sample_path(points, spacing):
    length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    distances = np.linspace(0., length[-1], max(2, int(np.ceil(length[-1]/spacing))+1))
    return np.column_stack([np.interp(distances, length, points[:, i]) for i in (0, 1)])


def distances(cost, safe, start):
    height, width = safe.shape
    index = np.arange(cost.size).reshape(safe.shape)
    sources, destinations, weights = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        wa, wb = max(0, -dx), min(width, width-dx)
        a = slice(0, height-dy), slice(wa, wb)
        b = slice(dy, height), slice(wa+dx, wb+dx)
        connected = safe[a] & safe[b]
        if dx and dy:
            connected &= safe[a[0], b[1]] & safe[b[0], a[1]]
        sources.append(index[a][connected])
        destinations.append(index[b][connected])
        weights.append(np.hypot(dx, dy)*(1.+(cost[a][connected]+cost[b][connected])*.025))
    graph = csr_matrix((np.concatenate(weights), (np.concatenate(sources),
                       np.concatenate(destinations))), shape=(cost.size, cost.size))
    return dijkstra(graph, directed=False, indices=int(index[tuple(start)]), return_predecessors=True)


def simplify(grid, safe, points):
    short = [points[0]]
    begin = 0
    while begin < len(points)-1:
        for end in range(len(points)-1, begin, -1):
            segment = sample_path(np.array((points[begin], points[end])), grid.resolution*.35)
            cells = grid.indices(segment)
            if safe[tuple(cells.T)].all():
                break
        short.append(points[end])
        begin = end
    return sample_path(np.array(short), .07)


def clearance_exit(grid, padding, position, anchor, clearance):
    """从绕行余量内退出，只使用已知且离障碍不更近的格子。"""
    start_clearance = padding[tuple(anchor)]
    if start_clearance < ROTATION_STOP_RADIUS_M + grid.resolution/math.sqrt(2.):
        return None
    known = grid.costs >= 0
    targets = grid.centers(np.argwhere(known & (padding >= clearance+.12)))
    distances_m = np.linalg.norm(targets-position, axis=1)
    near = np.flatnonzero(distances_m <= .8)
    for index in near[np.argsort(distances_m[near])]:
        segment = np.array((position, targets[index]))
        cells = tuple(grid.indices(sample_path(segment, grid.resolution*.35)).T)
        if (known[cells] & (padding[cells] >= start_clearance)).all():
            return sample_path(segment, .07)
    return None


def preferred_detour_side(grid, safe, occupied, remaining, first, last, side):
    """优先保留路线选定的侧向，只在障碍附近限制跨侧。"""
    # 多个障碍时从最近的一段提取方向，避免为后续障碍锁住整条走廊。
    length = min(last-first, math.ceil(.90/grid.resolution/.50))
    center = remaining[first+length//2]
    tangent = remaining[min(len(remaining)-1, first+length+1)]-remaining[max(0, first-1)]
    norm = np.linalg.norm(tangent)
    if norm < .01:
        return safe
    tangent /= norm
    normal = np.array((-tangent[1], tangent[0]))
    occupied_xy = grid.centers(np.argwhere(occupied))
    closest = occupied_xy[np.argmin(np.linalg.norm(occupied_xy-center, axis=1))]
    if not side:
        offset = float((center-closest)@normal)
        if abs(offset) < max(.06, grid.resolution):
            return safe
        side = math.copysign(1., offset)

    y, x = np.indices(safe.shape)
    centers = grid.centers(np.stack((y, x), axis=-1))
    along = (centers-closest)@tangent
    lateral = (centers-center)@normal
    wrong_side = (np.abs(along) <= .30) & (side*lateral < -grid.resolution)
    return safe & ~wrong_side


def local_guide(grid, path, position, side=0., lookahead=5., clearance=.34):
    """返回路径状态及已观测区域内的绕行路径，保留接回原路径的路段。"""
    position = np.asarray(position)
    path = np.asarray(path)
    start = int(np.argmin(np.linalg.norm(path-position, axis=1)))
    remaining = sample_path(np.vstack((position, path[start:])), grid.resolution*.50)
    nearby = np.linalg.norm(remaining-position, axis=1) <= lookahead
    occupied = grid.costs >= NAV2_LETHAL_COST
    if not occupied.any():
        return "REFERENCE_CLEAR", None
    padding = distance_transform_edt(~occupied)*grid.resolution
    safe = (grid.costs >= 0) & (padding >= clearance)
    cells = grid.indices(remaining)
    in_map = ((cells >= 0) & (cells < grid.costs.shape)).all(axis=1)
    blocked = np.zeros(len(cells), dtype=bool)
    blocked[in_map] = padding[tuple(cells[in_map].T)] < clearance
    if not (blocked & nearby).any():
        return "REFERENCE_CLEAR", None

    first, last = np.flatnonzero(blocked & nearby)[[0, -1]]
    anchor = grid.indices(position)
    if not ((anchor >= 0) & (anchor < grid.costs.shape)).all() or grid.costs[tuple(anchor)] < 0:
        return "PATH_BLOCKED", None
    if not safe[tuple(anchor)]:
        exit_path = clearance_exit(grid, padding, position, anchor, clearance)
        return ("CLEARANCE_EXIT", exit_path) if exit_path is not None else ("PATH_BLOCKED", None)
    shape = grid.costs.shape
    rows = np.flatnonzero((np.arange(len(cells)) > last) & in_map & nearby)
    preferred = preferred_detour_side(grid, safe, occupied, remaining, first, last, side)
    corridors = (preferred, safe) if preferred is not safe and preferred[tuple(anchor)] else (safe,)
    for corridor in corridors:
        best, previous = distances(grid.costs, corridor, anchor)
        for index in rows[::-1]:
            if np.linalg.norm(remaining[index]-remaining[last]) < .38:
                break
            goal = np.ravel_multi_index(cells[index], shape)
            if np.isfinite(best[goal]):
                return "DETOUR", recovery_path(grid, corridor, previous, goal, position,
                                                remaining[index:])

    # 前向相机可能看不到箱体后方。先到箱体侧面的已观测位置，
    # 获得更多视野后，再规划如何接回原路径。
    view = np.argwhere(np.isfinite(best.reshape(shape)))
    centers = grid.centers(view)
    toward = remaining[first] - position
    norm = np.linalg.norm(toward)
    if norm < .10:
        return "PATH_BLOCKED", None
    toward /= norm
    across = np.array((-toward[1], toward[0]))
    advance = (centers-position) @ toward
    lateral = (centers-position) @ across
    viable = ((advance >= min(.35, .5*norm)) & (advance <= norm+.55)
              & (np.abs(lateral) >= .60) & (np.abs(lateral) <= 2.3))
    if side:
        viable &= side*lateral > 0.
    if not viable.any():
        return "PATH_BLOCKED", None
    candidates = np.ravel_multi_index(view[viable].T, shape)
    scores = (1.9*advance[viable] - 1.0*np.abs(np.abs(lateral[viable])-1.15)
              - .035*best[candidates])
    goal = candidates[np.argmax(scores)]
    return "DETOUR_VISIBLE", recovery_path(grid, safe, previous, goal, position)


def recovery_path(grid, safe, previous, node, position, tail=()):
    route = []
    while node >= 0:
        route.append(np.unravel_index(node, safe.shape))
        node = previous[node]
    coordinates = grid.centers(route[::-1])
    coordinates[0] = position
    approach = simplify(grid, safe, coordinates)
    return approach if not len(tail) else np.vstack((approach, tail))
