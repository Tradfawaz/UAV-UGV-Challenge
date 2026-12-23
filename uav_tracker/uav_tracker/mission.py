import math

class Mission:
    def __init__(self, hover_alt=5.0, stale_time=1.0, hold_time=2.0,
                 stop_speed=0.3, stop_time=3.0, assist_alt=2.0, assist_time=5.0,
                 land_offset=1.0, search_step=4.0, alt_tol=0.3):
        self.hover_alt = hover_alt      # tracking altitude (m)
        self.stale_time = stale_time    # pose older than this is stale (s)
        self.hold_time = hold_time      # how long to hold before searching (s)
        self.stop_speed = stop_speed    # UGV slower than this counts as stopped (m/s)
        self.stop_time = stop_time      # ...for this long (s)
        self.assist_alt = assist_alt    # altitude over the stopped UGV (m)
        self.assist_time = assist_time  # how long to hover there (s)
        self.land_offset = land_offset  # land this far north of the UGV (m)
        self.search_step = search_step  # spacing of the search spiral (m)
        self.alt_tol = alt_tol          # "at altitude" tolerance (m)

        self.state = TAKEOFF
        self.t_state = None             # time we entered the current state
        self.home = None                # where we took off from
        self.hold_pos = None            # where we hold during a dropout
        self.last_ugv = None            # last known UGV position (north, east)
        self.spiral = []                # remaining search waypoints
        self.track_history = []         # recent (t, north, east) of the UGV, for stop detection
        self.land_spot = None           # fixed landing point beside the UGV
        self.at_land_spot = False


    def update(self, t, uav, armed, offboard, landed, ugv, ugv_age):
        if self.t_state is None:
            self.t_state = t
        fresh = ugv_age is not None and ugv_age <= self.stale_time
        if ugv is not None:
            self.last_ugv = (ugv[0], ugv[1])

        handler = {TAKEOFF: self._takeoff, SEARCH: self._search, TRACK: self._track,
                   HOLD: self._hold, ASSIST: self._assist, LAND: self._land,
                   DONE: self._done}[self.state]
        return handler(t, uav, armed, offboard, landed, ugv, fresh)


    def _takeoff(self, t, uav, armed, offboard, landed, ugv, fresh):
        if self.home is None:
            self.home = (uav[0], uav[1])
        sp = (self.home[0], self.home[1], self.hover_alt, 0.0, 0.0)
        if not (armed and offboard):
            return sp, ARM_OFFBOARD
        if uav[2] >= self.hover_alt - self.alt_tol:
            self._go(TRACK if fresh else SEARCH, t)
        return sp, None

    def _search(self, t, uav, armed, offboard, landed, ugv, fresh):
        if fresh:
            self.spiral = []
            self._go(TRACK, t)
            return self._track(t, uav, armed, offboard, landed, ugv, fresh)
        if not self.spiral:
            centre = self.last_ugv if self.last_ugv else (uav[0], uav[1])
            self.spiral = self._make_spiral(centre)
        n, e = self.spiral[0]
        if math.hypot(uav[0] - n, uav[1] - e) < 1.0:
            self.spiral.pop(0)         
        return (n, e, self.hover_alt, 0.0, 0.0), None

    def _track(self, t, uav, armed, offboard, landed, ugv, fresh):
        if not fresh:
            self.hold_pos = (uav[0], uav[1])
            self.track_history = []         # restart stop detection after a dropout
            self._go(HOLD, t)
            return (uav[0], uav[1], self.hover_alt, 0.0, 0.0), None

        n, e, vn, ve = ugv
        self.track_history.append((t, n, e))
        while t - self.track_history[0][0] > self.stop_time:
            old = self.track_history.pop(0)
            moved = math.hypot(n - old[1], e - old[2])
            if moved < self.stop_speed * self.stop_time:
                self._go(ASSIST, t)
                break
        return (n, e, self.hover_alt, vn, ve), None

    def _hold(self, t, uav, armed, offboard, landed, ugv, fresh):
        if fresh:
            self._go(TRACK, t)
            return self._track(t, uav, armed, offboard, landed, ugv, fresh)
        if t - self.t_state > self.hold_time:
            self.spiral = []
            self._go(SEARCH, t)
        return (self.hold_pos[0], self.hold_pos[1], self.hover_alt, 0.0, 0.0), None

    def _assist(self, t, uav, armed, offboard, landed, ugv, fresh):
        n, e = self.last_ugv            # UGV is stopped: its last position 
        if abs(uav[2] - self.assist_alt) > self.alt_tol:
            self.t_state = t            # start the hover timer once at altitude
        elif t - self.t_state >= self.assist_time:
            self._go(LAND, t)
        return (n, e, self.assist_alt, 0.0, 0.0), None

    def _land(self, t, uav, armed, offboard, landed, ugv, fresh):
        if self.land_spot is None:
            self.land_spot = (self.last_ugv[0] + self.land_offset, self.last_ugv[1])
        n, e = self.land_spot
        if not self.at_land_spot:
            if math.hypot(uav[0] - n, uav[1] - e) < 0.3:
                self.at_land_spot = True
            return (n, e, self.assist_alt, 0.0, 0.0), None
        if not landed:
            return None, LAND_CMD       # PX4 land mode takes over
        if armed:
            return None, DISARM
        self._go(DONE, t)
        return None, None

    def _done(self, t, uav, armed, offboard, landed, ugv, fresh):
        return None, None


    def _go(self, new_state, t):
        self.state = new_state
        self.t_state = t

    def _make_spiral(self, centre):
        pts, n, e = [], centre[0], centre[1]
        directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        for leg in range(12):
            length = (leg // 2 + 1) * self.search_step
            dn, de = directions[leg % 4]
            n, e = n + dn * length, e + de * length
            pts.append((n, e))
        return pts
    