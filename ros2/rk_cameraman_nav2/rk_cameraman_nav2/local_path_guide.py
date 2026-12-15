"""在 Nav2 滚动代价地图的已观测区域内规划短绕行。"""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .velocity_safety import (GUIDED_STOP_HALF_WIDTH_M, PASSAGE_HALF_WIDTH_M, NAV2_LETHAL_COST, NAV_LATERAL_ACCEL_M_S2,
                              NEAR_STOP_M, ROTATION_STOP_RADIUS_M, braking_distance_m)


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
    route = sample_path(np.asarray(short), .07)
    if safe[tuple(grid.indices(route).T)].all():
        return route
    # 重采样可能在折角处切掉已验证顶点。改用逐段检查过的原始采样点。
    dense = [sample_path(np.array((a,b)),grid.resolution*.35)[:-1] for a,b in zip(short,short[1:])]
    checked = np.vstack([*dense,short[-1]])
    return checked if safe[tuple(grid.indices(checked).T)].all() else np.asarray(points)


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


def forward_exit(grid, padding, remaining, start_clearance, clearance, *, after_retreat=False):
    """沿已选侧走出余量区，只有观测完整且不再逼近障碍时才保留前向路径。"""
    position = remaining[0]
    reach = np.linalg.norm(remaining-position, axis=1)
    if reach.max() < 1.:
        return None
    # 取近处路径切向，避免弯道远端跨过障碍，把出口拉到另一侧。
    direction = remaining[np.argmax(reach >= .75)] - position
    yaw = math.atan2(direction[1], direction[0])
    # 以约一格为角分辨率。每条线段同时检查已知区域、起始间距及出口余量。
    length = min(1.4, reach.max())
    count = math.ceil(length*math.pi/(3.*grid.resolution))
    span = math.pi/2 if after_retreat else math.pi/3
    angles = yaw + np.linspace(-span, span, 2*count+1)
    steps = np.linspace(0., length, math.ceil(length/(.30*grid.resolution))+1)
    rays = position + steps[:,None]*np.stack((np.cos(angles),np.sin(angles)),axis=1)[:,None,:]
    cells = grid.indices(rays)
    inside = ((cells >= 0) & (cells < grid.costs.shape)).all(axis=(1,2))
    if not inside.any():
        return None
    index = tuple(np.moveaxis(cells[inside], -1, 0))
    gaps = padding[index]
    valid = ((grid.costs[index] >= 0).all(axis=1) & (gaps.min(axis=1) >= start_clearance)
             & (gaps[:,-1] >= clearance+.12))
    if not valid.any():
        return None
    if after_retreat:
        # 旧绕行侧在失锁时可能已清空。优先找车头转到出口后前向监督器也能放行的射线。
        # 栅格仅用于选择朝向，实时点云和 DWB 仍独立裁决是否可走。
        obs = grid.centers(np.argwhere(grid.costs >= NAV2_LETHAL_COST))-position
        radius = ROTATION_STOP_RADIUS_M + grid.resolution/math.sqrt(2.)
        obs = obs[np.linalg.norm(obs,axis=1) <= length + radius]
        directions = np.stack((np.cos(angles[inside]), np.sin(angles[inside])),axis=1)
        along = directions @ obs.T
        lateral = directions @ np.stack((obs[:,1], -obs[:,0]))
        # 保留半格对角线余量，以连续线段到占用格中心的最近距离检查整段扫掠。
        nearest = np.clip(along, 0., length)
        valid &= ((along-nearest)**2 + lateral**2 >= radius**2).all(axis=1)
        if not valid.any():
            return None
        constrained = ((along >= -.20) & (along <= NEAR_STOP_M)
                       & (np.abs(lateral) <= GUIDED_STOP_HALF_WIDTH_M)).any(axis=1)
        if (valid & ~constrained).any():
            valid &= ~constrained
    best = np.argmin(np.abs(angles[inside][valid]-yaw))
    return rays[inside][valid][best]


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


def curve_exit(grid, safe, padding, checked, heading, course, goal, clearance, speed, yaw_limit):
    """在已选通道内比较直行和回弯，把可用的曲率传给现有 DWB。"""
    delta = math.remainder(course-heading, math.tau)
    end_delta = math.remainder(goal-heading, math.tau)
    if abs(delta) < .32 or delta*end_delta <= 0. or yaw_limit <= 0.:
        return None
    # vκ 和 v²κ 分别为角速度与横向加速度。速度取较大者，避免减速尚未执行就切弯。
    cap = min(yaw_limit / speed, NAV_LATERAL_ACCEL_M_S2 / speed**2)
    length = np.linalg.norm(checked[-1]-checked[0])
    ds = length/(len(checked)-1)
    # 第 0 条保留直行基准。到达来向后沿切线继续，同一行程内比较有效推进量。
    k = np.linspace(0., cap, 7)[:, None]
    arc = (np.arange(len(checked)-1)+.5)*ds
    correction = np.minimum(k*arc, min(abs(delta),abs(end_delta))) * np.sign(delta)
    tangent = heading+correction
    offsets = ds*np.stack((np.cos(tangent),np.sin(tangent)),axis=2)
    routes = checked[0]+np.cumsum(offsets,axis=1)
    ij = grid.indices(routes)
    inside = ((ij>=0)&(ij<safe.shape)).all(axis=2)
    cells = tuple(np.moveaxis(np.where(inside[...,None],ij,0),-1,0))
    valid = np.all(inside & safe[cells],axis=1)
    gap = np.min(padding[cells],axis=1)
    progress = np.cos(delta-correction).mean(axis=1)
    # 保持原有软间距代价。终点朝向接近时优先少弯、留量更大的路线。
    cost = (1.-progress + .4*np.abs(delta-correction[:,-1])
            + 1.15*np.maximum(0.,clearance+.24-gap) + .04*k[:,0])
    best = int(np.argmin(np.where(valid,cost,np.inf)))
    return np.vstack((checked[0],routes[best])) if best and cost[best]<cost[0] else None


def passing_line(grid, safe, padding, occupied, remaining, yaw, previous, blocked, clearance, speed, yaw_limit, measured_speed):
    """沿已观测通道先越过最近障碍，尽量不给 DWB 一个落在拐点上的临时终点。"""
    start = remaining[0]
    target = remaining[-1] - start
    goal = math.atan2(target[1],target[0])
    prior = yaw
    if previous is not None:
        # 上一条若已回弯，保留入弯侧。远端切线不能代替当前通道方向。
        carry = previous[-1] - start
        if len(previous)>2:
            chord = previous[-1]-previous[0]
            mid = previous[len(previous)//2]-previous[0]
            if abs(chord[0]*mid[1]-chord[1]*mid[0]) > .04*np.linalg.norm(chord):
                carry = previous[1]-previous[0]
                carry = carry / max(1e-6, np.linalg.norm(carry))
        if np.linalg.norm(carry) < .35:
            previous = None
        else:
            prior = math.atan2(carry[1],carry[0])
    wrap = lambda angle: (angle + math.pi) % math.tau - math.pi
    if abs(wrap(goal - yaw)) > 1.25 or abs(wrap(goal - prior)) > 1.18:
        return None
    # 参考变短并不意味着已经过箱。只在前方仍能看见相应占用时保留原方向。
    obstacles = grid.centers(np.argwhere(occupied)) - start
    tangent = np.array((math.cos(prior),math.sin(prior)))
    x = obstacles @ tangent
    y = obstacles @ np.array((-tangent[1], tangent[0]))
    ahead = x[(x > -.12) & (x < 5.7) & (np.abs(y) < clearance + .61)]
    # 视觉路径可能在下一处障碍之前就结束。若回到目标方向需要横跨障碍
    # 方位，先看当前同侧通道是否能覆盖障碍远端。仅用已观测栅格和里程计。
    crossing = None
    turn = wrap(goal - yaw)
    if previous is not None and measured_speed > 0. and yaw_limit > 0. and abs(turn) < math.pi/2:
        direction = np.array((math.cos(yaw), math.sin(yaw)))
        forward = obstacles @ direction
        lateral = (obstacles[:,1]*direction[0] - obstacles[:,0]*direction[1])*np.sign(turn)
        # 出弯时实速可能还低，目标速度已经回升。按较大者预看制动行程和
        # 换向响应期间的前进量，避免等车头转向下一处障碍才重选通道。
        # 此处只决定看多远，不放宽 DWB 的制动检查，也不增加运动指令。
        velocity = max(speed, measured_speed)
        bearing = np.arctan2(lateral, forward)
        reach = min(7.5, braking_distance_m(velocity) + .60*velocity)
        between = (forward > clearance) & (forward <= reach) & (lateral > 0.) & (bearing < abs(turn))
        if between.any():
            crossing = float(forward[between].min())
            ahead = np.append(ahead, crossing)
    if not blocked and (previous is None or not len(ahead)):
        return None
    horizon = min(5.8, max(3., 1.7*speed+.55))
    if len(ahead):
        horizon = min(5.8, max(horizon, ahead.min()+1.15))
    route_horizon = horizon
    if crossing is not None:
        # 只有实际观测到跨侧障碍才延长检查。保留原引导长度，不把未知当成通道。
        horizon = max(horizon, crossing + clearance + grid.resolution)
    # 从当前估计轮轴重新发射射线。每条只允许走到第一个不满足条件的格子以前。
    angles = yaw + np.linspace(-1.12,1.12,129)
    steps = np.linspace(0., horizon, math.ceil(horizon/(.32*grid.resolution))+1)
    dirs = np.column_stack((np.cos(angles), np.sin(angles)))
    rays = start + steps[None,:,None]*dirs[:,None,:]
    cells = grid.indices(rays)
    inside = ((cells>=0)&(cells<safe.shape)).all(axis=2)
    ij = tuple(np.moveaxis(np.where(inside[...,None],cells,0),-1,0))
    usable = inside & safe[ij]
    count = np.argmin(np.column_stack((usable,np.zeros(len(angles),dtype=bool))),axis=1)
    distance = steps[np.maximum(0,count-1)]
    valid = distance>=min(horizon,max(1.45,speed*.90))
    if not valid.any():
        return None
    gap = np.min(np.where(steps[None,:]<=distance[:,None],padding[ij],np.inf),axis=1)
    # 参考线可能在远端折向下一障碍。先追踪约一秒后的来向，防止跨越近侧通道。
    look = min(2.2, max(1.35, speed*.85))
    near = remaining[np.argmin(np.abs(np.linalg.norm(remaining-start,axis=1)-look))]-start
    course = math.atan2(near[1], near[0])
    # 达到短时行驶所需长度后仅微弱偏好长射线，避免为追求远端可见距离绕到门外。
    needed = min(horizon, 4.1, 1.25*speed+.55)
    # 续接已选通道时，短指令可能把车头引到两团占用之间。
    # 对到不了下一处障碍侧面的射线增加代价。未知仍不通行，不外推路线。
    beyond = min(horizon, ahead.min()+clearance) if len(ahead) else horizon
    if previous is not None and len(ahead):
        # 只有能近似直行通过才做此偏好，不能为了看得远而绕到门外。
        if np.any((np.abs(angles-yaw)<.25) & (distance>=beyond)):
            needed = max(needed, beyond)
    deficit = np.maximum(0., needed-distance)
    cost = (.75*np.abs(wrap(angles-course)) + .22*np.abs(wrap(angles-goal))
            + .32*np.abs(angles-yaw) + .55*deficit + .11*(horizon-distance)
            + 1.15*np.maximum(0.,clearance+.24-gap))
    if previous is not None:
        change = np.abs(wrap(angles-prior))
        cost += .43*change
        # 两个可通行角区之间夹着箱体时，立即换边意味着横穿不可通行区域。
        # 仅在原方向复核可用且底盘正沿该方向运动时，给跨区切换计入转向代价。
        if len(ahead) and abs(wrap(prior-yaw)) < .35:
            reach = distance >= beyond
            center = int(np.argmin(change))
            if reach[center]:
                sector = np.cumsum(~reach)
                cost += np.where(sector != sector[center], .65*change, 0.)
    keep_side = False
    if crossing is not None and horizon >= crossing + clearance:
        # 从车头出发的连续可行角区才算同侧。直行不通时仍交给原选择逻辑。
        long_enough = valid & (distance >= crossing + clearance)
        middle = len(angles)//2
        if long_enough[middle]:
            sector = np.cumsum(~long_enough)
            valid = long_enough & (sector == sector[middle])
            keep_side = True
    best = np.argmin(np.where(valid,cost,np.inf))
    end = min(count[best], np.searchsorted(steps, route_horizon, side="right"))
    checked = rays[best,:end]
    # 只在障碍已经到达回弯一侧、直行引导足以覆盖当前制动包络时再比较回弯。
    # 保留原通道的切入方向，不把尚在接近的障碍当作已经绕过。
    velocity = max(speed, abs(measured_speed))
    bend = wrap(course-angles[best])
    if (not keep_side and yaw_limit > 0. and abs(angles[best]-yaw) < .26 and abs(wrap(course-yaw)) > .34
            and steps[end-1] >= braking_distance_m(velocity)):
        forward = dirs[best]
        lateral = obstacles @ np.array((-forward[1], forward[0])) * np.sign(bend)
        beside = (np.abs(obstacles @ forward) <= clearance) & (lateral > 0.) & (lateral < clearance+.61)
        if beside.any():
            arc = curve_exit(grid, safe, padding, checked, angles[best], course, goal,
                             clearance, velocity, yaw_limit)
            if arc is not None:
                return arc
    route = sample_path(checked[[0,-1]],.065)
    # 插值后的点可能进入擦过的网格角，此时直接发已复核的射线采样点。
    return route if safe[tuple(grid.indices(route).T)].all() else checked


def passage_path(grid, padding, remaining, clearance, *, moving_target=False):
    """沿已知空间穿过窄道，或从常规余量不足的位置向前退出。"""
    start = remaining[0]
    span = np.linalg.norm(remaining-start, axis=1)
    end = remaining[np.argmin(abs(span-2.5))]
    length = np.linalg.norm(end-start)
    if length < .65:
        return None
    forward = (end-start)/length
    lateral = np.array((-forward[1], forward[0]))
    # 低速停止区半宽 + 半个栅格对角线 + 跟踪余量。不能穿越未知格。
    margin = PASSAGE_HALF_WIDTH_M + grid.resolution/math.sqrt(2.) + .04
    anchor = tuple(grid.indices(start))
    start_gap = padding[anchor]
    if start_gap < margin:
        return None
    # 进入通道后，侧后方的障碍可能已离开相机视野。允许低速向前离开余量区，
    # 不让一条来自身后的短退出路线反复请求掉头。
    exiting = moving_target and start_gap < clearance
    entry = 0.
    if not exiting:
        delta = grid.centers(np.argwhere(padding == 0.))-start
        along, across = delta@forward, delta@lateral
        nearby = (along >= -.5) & (along <= length+.3) & (abs(across) < 2.*clearance)
        left = nearby & (across > 0.)
        right = nearby & (across < 0.)
        if not left.any() or not right.any():
            return None
        # 单侧箱角不能触发收窄。两侧实占点须在同一横截面夹出可容纳车身的间隙。
        dl = along[left, None] - along[right]
        width = across[left, None] - across[right]
        pairs = (abs(dl) < .35) & (width >= 2.*margin) & (width <= 2.*clearance+grid.resolution)
        if not pairs.any():
            return None
        entry = np.min(((along[left, None]+along[right])*.5)[pairs])
    cells = grid.centers(np.moveaxis(np.indices(padding.shape), 0, -1))-start
    advance, offset = cells@forward, cells@lateral
    safe = ((grid.costs >= 0) & (padding >= margin) & (abs(offset) <= clearance)
            & (advance >= -.1) & (advance <= length+.1))
    if not safe[anchor]:
        return None
    # 靠近两侧时优先走中间，避免擦着一个角前进。必须能越过入口，不能只探到门前。
    cost = grid.costs.astype(float) + 180.*np.maximum(0., clearance-padding)
    best, previous = distances(cost, safe, anchor)
    goals = (safe & np.isfinite(best.reshape(safe.shape)) & (advance >= max(.60, entry+.30)))
    # 不能仅因能驶入门口就选窄道。路径需接回宽区，或在长通道中走满当前前视段。
    # 末端留两格给栅格中心取整和斜向投影，不把墙前或未知边缘的短路径当作出口。
    goals &= (padding >= clearance) | (advance >= length - 2.*grid.resolution)
    if exiting:
        goals &= padding >= min(clearance, start_gap+.10)
    if not goals.any():
        return None
    score = advance - 1.2*abs(offset) - 2.*np.maximum(0., clearance-padding)
    goal = np.argmax(np.where(goals, score, -np.inf))
    route = recovery_path(grid, safe, previous, goal, start)
    indices = tuple(grid.indices(sample_path(route, grid.resolution*.25)).T)
    if not safe[indices].all() or np.min(padding[indices]) >= clearance:
        return None
    return route


def local_guide(grid, path, position, side=0., lookahead=5., clearance=.34, *, visual_speed=0., after_retreat=False, yaw=None, previous=None,
                yaw_limit=0., measured_speed=0.):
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
    conflict = (blocked & nearby).any()
    anchor = grid.indices(position)
    if (conflict and not after_retreat and clearance >= .60
            and ((anchor >= 0) & (anchor < grid.costs.shape)).all()):
        route = passage_path(grid, padding, remaining, clearance, moving_target=visual_speed > 0.)
        if route is not None:
            return "PASSAGE", route
    if (yaw is not None and visual_speed >= .55 and not after_retreat
            and (conflict or previous is not None)
            and ((anchor >= 0) & (anchor < grid.costs.shape)).all() and safe[tuple(anchor)]):
        # 视觉参考只在末端探进膨胀边缘时，先执行当前能确认的前缀。
        # 还没有绕行承诺且有足够前视才允许裁短。下一帧仍检查全部占用。
        if conflict and previous is None and in_map.all():
            first = int(np.flatnonzero(blocked)[0])
            prefix = remaining[:max(0, first-1)]
            # 采样间隔为半格，末端最多裁去两个栅格，额外留一拍采样余量。
            if (len(prefix) and np.linalg.norm(prefix[-1]-position) >= max(2., 1.25*visual_speed)
                    and len(remaining)-first <= 5
                    and np.all(safe[tuple(cells[:len(prefix)].T)])):
                return "REFERENCE_TRIMMED", prefix
        line = passing_line(grid, safe, padding, occupied, remaining, yaw, previous,
                            conflict, clearance, visual_speed, yaw_limit, measured_speed)
        if line is not None:
            return "DETOUR_VISIBLE", line
    if not conflict:
        return "REFERENCE_CLEAR", None

    first, last = np.flatnonzero(blocked & nearby)[[0, -1]]
    anchor = grid.indices(position)
    if not ((anchor >= 0) & (anchor < grid.costs.shape)).all() or grid.costs[tuple(anchor)] < 0:
        return "PATH_BLOCKED", None
    if not safe[tuple(anchor)]:
        start_clearance = padding[tuple(anchor)]
        radius = ROTATION_STOP_RADIUS_M + grid.resolution/math.sqrt(2.)
        # 短退后车轴不一定位于栅格中心。按实际估计坐标检查，出口仍要求沿途已知。
        if after_retreat:
            delta = grid.centers(np.argwhere(occupied)) - position
            if np.linalg.norm(delta, axis=1).min() < radius:
                return "PATH_BLOCKED", None
        if after_retreat or (side and start_clearance >= radius):
            ahead = forward_exit(grid, padding, remaining, start_clearance, clearance, after_retreat=after_retreat)
            if ahead is not None:
                # 侵入制动走廊半宽时仍执行原低速退出，不能因有引导点放宽保护。
                return ("DETOUR_VISIBLE" if start_clearance >= GUIDED_STOP_HALF_WIDTH_M
                        else "CLEARANCE_EXIT"), ahead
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
                route = recovery_path(grid, corridor, previous, goal, position, remaining[index:])
                if side:
                    segment = corner_preview(route)
                    if len(segment) < len(route):
                        route = extend_visible_segment(grid, corridor, segment, remaining[-1]-position, visual_speed)
                return "DETOUR", route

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
    # 首次选侧要留出绕行余量。已经沿一侧前进时，从已验证安全的格子里选偏离最小的前进点。
    # 若每次仍相对车身横移 1.15 m，引导点会不断向箱外移动，车头也会持续偏离人物。
    offset = .60 if side else 1.15
    scores = (1.9*advance[viable] - np.abs(np.abs(lateral[viable])-offset)
              - .035*best[candidates])
    goal = candidates[np.argmax(scores)]
    route = recovery_path(grid, safe, previous, goal, position)
    return "DETOUR_VISIBLE", extend_visible_segment(grid, safe, route, remaining[-1]-position, visual_speed) if side else route


def extend_visible_segment(grid, safe, route, direction, visual_speed):
    """只对仍在前向追随的移动目标补充预览。目标横穿时保留转向所需的余量。"""
    if visual_speed <= 0.:
        return route
    span = np.linalg.norm(np.diff(route, axis=0), axis=1).sum()
    # 预览与 DWB 的时间窗匹配。参考收速时同步收回，单次延长不超过一米半。
    extra = min(1.5, 1.7*min(visual_speed, 2.) - span)
    if extra < grid.resolution:
        return route
    tangent = route[-1]-route[-min(5, len(route))]
    norm = np.linalg.norm(tangent)
    target = np.linalg.norm(direction)
    if norm < .1 or target < .1 or tangent@direction < math.cos(math.pi/6.)*norm*target:
        return route
    steps = np.linspace(0., extra, math.ceil(extra/(.30*grid.resolution))+1)[1:]
    points = route[-1]+steps[:,None]*(tangent/norm)
    cells = grid.indices(points)
    valid = ((cells>=0)&(cells<safe.shape)).all(axis=1)
    valid[valid] = safe[tuple(cells[valid].T)]
    limit = int(np.cumprod(valid).sum())
    return np.vstack((route,points[:limit])) if limit else route


def corner_preview(route):
    """从原绕行路径截取第一处急弯前的引导段，避免终端评分把车头拉向箱后。"""
    segments = np.diff(route, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    if lengths.sum() <= 1.:
        return route
    # 累计弧长约一米是最低预览长度。靠近拐点后自然把下一段交给 DWB。
    stations = np.cumsum(lengths)
    heading = route[np.searchsorted(stations, .40)+1]-route[0]
    dot = segments @ heading
    corners = np.flatnonzero((lengths > .01) & (dot < math.cos(math.pi/4)*lengths*np.linalg.norm(heading)))
    if len(corners) and stations[corners[0]] > 1.:
        return route[:corners[0]+1]
    return route


def recovery_path(grid, safe, previous, node, position, tail=()):
    route = []
    while node >= 0:
        route.append(np.unravel_index(node, safe.shape))
        node = previous[node]
    coordinates = grid.centers(route[::-1])
    coordinates[0] = position
    approach = simplify(grid, safe, coordinates)
    return approach if not len(tail) else np.vstack((approach, tail))
