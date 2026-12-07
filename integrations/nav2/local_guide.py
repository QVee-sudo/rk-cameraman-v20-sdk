"""Short detours in the observed part of the rolling Nav2 costmap."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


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


def local_guide(grid, path, position, side=0., lookahead=5., clearance=.34):
    """Return path status and an observed detour, preserving the original rejoin."""
    position = np.asarray(position)
    path = np.asarray(path)
    start = int(np.argmin(np.linalg.norm(path-position, axis=1)))
    remaining = sample_path(np.vstack((position, path[start:])), grid.resolution*.50)
    nearby = np.linalg.norm(remaining-position, axis=1) <= lookahead
    occupied = grid.costs >= 99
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
    if not ((anchor >= 0) & (anchor < grid.costs.shape)).all() or not safe[tuple(anchor)]:
        return "PATH_BLOCKED", None
    best, previous = distances(grid.costs, safe, anchor)
    shape = grid.costs.shape
    rows = np.flatnonzero((np.arange(len(cells)) > last) & in_map & nearby)
    for index in rows[::-1]:
        if np.linalg.norm(remaining[index]-remaining[last]) < .38:
            break
        goal = np.ravel_multi_index(cells[index], shape)
        if np.isfinite(best[goal]):
            return "DETOUR", recovery_path(grid, safe, previous, goal, position,
                                            remaining[index:])

    # A front camera can leave the far side of a box unobserved. Approach an
    # observed point to one side, then plan the rejoin as more space comes into view.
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
