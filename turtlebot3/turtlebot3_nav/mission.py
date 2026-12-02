"""Drive the stock Nav2 behavior tree through the mission goals."""

from math import dist
from time import monotonic, perf_counter, time
from typing import NamedTuple, Sequence

from raio_navigation2.live import Event, LiveNav2, Recovery, Stage

from .frames import NS, ZERO
from .results import ABORTED, SUCCEEDED, write_mission


class NavigationSample(NamedTuple):
    """Local names for the values received from the layered costmap node."""

    sequence: int
    now_ns: int
    odom: Sequence[float]
    speed: Sequence[float]
    scan: Sequence
    map_pose: Sequence[float]
    map_from_odom: Sequence[float]
    local_map: Sequence
    global_map: Sequence
    published_local_map: Sequence


class NavigateToPose:
    def __init__(self, route, parameters, output):
        self.nav = LiveNav2(parameters)
        self.goals = route["goals"]
        self.output = output
        self.grid_resolution = self.nav.costmap_config(False)["resolution"]
        self.local_resolution = self.nav.costmap_config(True)["resolution"]
        behavior_params = parameters["behavior_server"]["ros__parameters"]
        try:
            self.recovery = Recovery(behavior_params, self.nav.costmap_config(True))
        except Exception:
            self.nav.close()
            raise
        self.recovery_period = 1 / behavior_params["cycle_frequency"]
        self.next_recovery = 0.0
        self.clears = False, False
        self.interval = 1 / parameters["controller_server"]["ros__parameters"]["controller_frequency"]
        self.next_follow = 0.0
        self.plan = ()
        self.path_changed = False
        self.results = []
        self.active = False
        self.command = None
        self.init_at = None
        self.sample = None
        self.started_at = None
        self.path = []
        self.scan_count = 0
        self.last_scan = None
        self.odom_distance = 0.0
        self.last_odom = None
        self.follow_calls = 0
        self.commands = 0

    def close(self):
        self.recovery.close()
        self.nav.close()

    def dispatch(self, stage, event, length, recovery_speed):
        if stage is Stage.PLAN:
            return self._plan(event)
        if stage is Stage.FOLLOW:
            return self._follow_path(event)
        if stage in (Stage.CLEAR_LOCAL, Stage.CLEAR_GLOBAL):
            if event is Event.START:
                self.clears = stage is Stage.CLEAR_LOCAL, stage is Stage.CLEAR_GLOBAL
                return 0, 0
            return 1, 0
        return self._recover(stage, event, length, recovery_speed)

    def _plan(self, event):
        if event is Event.HALT:
            return 0, 0
        sample = self.sample
        costs, size, origin = sample.global_map
        code, plan = self.nav.plan(
            costs, size, origin, self.grid_resolution, sample.map_pose, self.goals[len(self.results)],
        )
        if code:
            print(f"NavFn failed at {sample.now_ns / NS:.2f} s with code {code}", flush=True)
            return -1, {-1: 200, -2: 203, -3: 204, -4: 206, -5: 208}[code]
        self.plan, self.path_changed = plan, True
        return 1, 0

    def _follow_path(self, event):
        if event is Event.HALT:
            self.command = ZERO
            self.nav.reset()
            return 0, 0
        sample = self.sample
        costs, size, origin = sample.local_map
        wall = monotonic()
        if self.path_changed or event is Event.START:
            self.nav.set_path(self.plan, event is Event.START, sample.now_ns, size)
            self.path_changed = False
        if wall < self.next_follow and event is not Event.START:
            return 0, 0
        if event is Event.START:
            self.next_follow = wall + self.interval
        else:
            self.next_follow = max(self.next_follow + self.interval, wall + 0.001)
        code, command = self.nav.follow(
            sample.now_ns, sample.odom, sample.map_from_odom, sample.speed, costs, size, origin,
        )
        self.follow_calls += 1
        if code:
            self.command = ZERO
            self.nav.reset()
            if code == 2:
                return 1, 0
            print(f"FollowPath failed at {sample.now_ns / NS:.2f} s with code {code}", flush=True)
            return -1, {1: 106, 3: 105, 4: 103, 5: 102}[code]
        self.command = command
        return 0, 0

    def _recover(self, stage, event, length, recovery_speed):
        if event is Event.HALT:
            self.command = ZERO
            return 0, 0
        wall = monotonic()
        if event is Event.POLL and wall < self.next_recovery:
            return 0, 0
        self.next_recovery = wall + self.recovery_period
        sample = self.sample
        status, error, command = self.recovery.step(
            stage, event is Event.START, length, recovery_speed, 10.0, sample.now_ns / NS,
            sample.odom, sample.published_local_map, self.local_resolution,
        )
        self.command = command
        return status, error

    def tick(self, sample, tree):
        self.sample = sample
        now, odom, scan, pose = sample.now_ns, sample.odom, sample.scan, sample.map_pose
        self.command = None
        self.clears = False, False
        if self.init_at is None:
            self.init_at = now
        if now - self.init_at < NS:
            return None, False
        if not self.active:
            self.started_at = perf_counter(), now, time()
            self.path, self.scan_count, self.follow_calls, self.commands = [], 0, 0, 0
            self.active, self.odom_distance = True, 0.0
            self.last_scan, self.last_odom = None, None
        self.path.append([pose[0], pose[1]])
        if self.last_odom is not None:
            self.odom_distance += dist(self.last_odom[:2], odom[:2])
        self.last_odom = odom
        if scan[0] != self.last_scan:
            self.scan_count += 1
            self.last_scan = scan[0]
        status = tree.tick(len(self.results) + 1)
        self.commands += self.command is not None
        if not status:
            return self.command, False
        wall_start, sim_start, epoch = self.started_at
        goal = self.goals[len(self.results)]
        result = {
            "goal": goal, "status": SUCCEEDED if status > 0 else ABORTED,
            "wall_s": perf_counter() - wall_start, "sim_s": (now - sim_start) / NS,
            "wall_started_epoch": epoch, "wall_finished_epoch": time(),
            "scan_count": self.scan_count, "controller_calls": self.follow_calls,
            "command_count": self.commands, "odom_distance_m": self.odom_distance,
            "feedback_path_m": self.path,
        }
        self.results.append(result)
        write_mission(self.output, "raio", self.results)
        print({key: value for key, value in result.items() if key != "feedback_path_m"}, flush=True)
        if status < 0:
            raise RuntimeError(f"Stock Nav2 tree failed the goal {goal}")
        self.active = False
        return ZERO, len(self.results) == len(self.goals)
