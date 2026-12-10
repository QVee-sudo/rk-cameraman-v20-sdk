"""Observation age diagnostics; never extends or refreshes source timestamps."""
class VisionHealth:
    def __init__(self, sim_budget_ms, wall_budget_ms, *, ros_time=False):
        self.ros_time = ros_time
        self.sim_budget_ms = sim_budget_ms
        self.wall_budget_ms = wall_budget_ms
        self.frames = self.stale = self.consecutive = 0
        self.first_wall_ms = None
        self.first_fresh = None
        self.last = None

    def observe(self, source_sim, received_sim, source_wall, received_wall):
        sim_ms = (received_sim - source_sim) / 1e6
        wall_ms = (received_wall - source_wall) / 1e6
        fresh = 0 <= sim_ms <= self.sim_budget_ms and (self.ros_time or 0 <= wall_ms <= self.wall_budget_ms)
        self.frames += 1
        self.stale += not fresh
        self.consecutive = 0 if fresh else self.consecutive + 1
        if self.first_wall_ms is None:
            self.first_wall_ms = wall_ms
            self.first_fresh = fresh
        reasons = []
        if not 0 <= sim_ms <= self.sim_budget_ms:
            reasons.append('SIM_AGE_OUT_OF_BUDGET')
        if not self.ros_time and not 0 <= wall_ms <= self.wall_budget_ms:
            reasons.append('WALL_AGE_OUT_OF_BUDGET')
        self.last = dict(fresh=fresh, simAgeMs=sim_ms, captureToReceiveMs=wall_ms,
                         runtimeBudgetExceeded=not 0 <= wall_ms <= self.wall_budget_ms, ageAuthority="ros_time" if self.ros_time else "dual_clock",
                         reasons=reasons, consecutiveStale=self.consecutive)
        return dict(self.last, warn=not fresh and (self.consecutive == 1 or self.consecutive % 3 == 0))

    def summary(self):
        return dict(frames=self.frames, staleFrames=self.stale,
                    firstCaptureToReceiveMs=self.first_wall_ms,
                    firstResultWithinBudget=self.first_fresh,
                    consecutiveStale=self.consecutive, last=self.last,
                    simBudgetMs=self.sim_budget_ms, wallBudgetMs=self.wall_budget_ms, ageAuthority="ros_time" if self.ros_time else "dual_clock")
