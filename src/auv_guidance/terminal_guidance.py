"""Final stage of each task: touch the buoy, centre the dropper, aim the torpedo, clear the bar.

No ROS here, so every rule can be tested on its own. Conventions: `right` and `down` are
metres in the camera's view, z is depth (positive down), `yaw_sign` and `sway_sign` turn
"to the right" into the vehicle's yaw and sway directions.
"""
import math
from dataclasses import dataclass
from statistics import median
from typing import List, Optional, Tuple


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def wrap(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class State:
    """Vehicle state for one control step."""

    now: float
    x: float
    y: float
    z: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    dvl_locked: bool = True


@dataclass
class Sighting:
    """One detection, with pixel errors turned into angles (tan) from the image centre."""

    stamp: float
    tan_right: float
    tan_down: float
    range_m: Optional[float] = None  # None if the object's real size is not configured
    turn_right: Optional[float] = None  # turn needed to face a flat target squarely
    size_ok: bool = False  # looks large enough; used only when the range is unknown


@dataclass
class Step:
    vx: float = 0.0
    vy: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    outcome: str = ""  # empty while still working
    error: float = 0.0


class TouchTarget:
    """Drive slowly into the target, detect contact, then back off.

    Contact is either the vehicle being stopped where the target should be, or the vehicle
    having driven through the target's measured position while centred on it (a tethered
    buoy moves aside and may hardly slow the vehicle).
    """

    FREEZE_RANGE_M = 0.5  # closer than this the target overfills the image and range is wrong
    STALL_SEC = 0.3
    BACK_OFF_TIMEOUT_SEC = 8.0

    def __init__(self, cfg: dict, cruise_z: float, yaw_sign: float, lost_timeout: float) -> None:
        self._cfg = cfg
        self._cruise_z = cruise_z
        self._yaw_sign = yaw_sign
        self._lost_timeout = lost_timeout
        self._start: Optional[State] = None
        self._last: Optional[Sighting] = None
        self._last_seen = 0.0
        self._fix: Optional[Tuple[float, float, float, float]] = None  # x, y, distance, offset
        self._yaw = 0.0
        self._z = cruise_z
        self._top_speed = 0.0
        self._stall_since: Optional[float] = None
        self._result = ""
        self._back_off_from: Optional[State] = None
        self.evidence = ""

    def step(self, state: State, sighting: Optional[Sighting]) -> Step:
        if self._start is None:
            self._start = state
            self._last_seen = state.now
            self._yaw = state.yaw
            self._z = state.z
        if self._back_off_from is not None:
            return self._back_off(state)

        if sighting is not None and sighting is not self._last and (
            self._last is None or sighting.stamp != self._last.stamp
        ):
            self._last = sighting
            self._last_seen = state.now
            self._update_aim(state, sighting)

        travelled = self._progress(state, self._start.x, self._start.y)
        remaining = None
        if self._fix is not None:
            remaining = self._fix[2] - self._progress(state, self._fix[0], self._fix[1])

        slow = remaining is None or remaining < self._cfg["slow_within_m"]
        speed = self._cfg["contact_speed_mps"] if slow else self._cfg["approach_speed_mps"]

        if self._stopped_by_contact(state, speed, travelled, remaining):
            return self._finish(state, "REACHED", "stopped at the target")
        if remaining is not None:
            if remaining <= -self._cfg["push_through_m"]:
                if self._fix[3] <= self._cfg["max_offset_m"]:
                    return self._finish(state, "REACHED", "drove through the target's position")
                return self._finish(state, "TARGET_MISSED", f"passed {self._fix[3]:.2f} m to the side")
            lost = remaining > self._cfg["blind_within_m"]
        else:
            lost = True
            if travelled > self._cfg["max_travel_m"]:
                return self._finish(state, "TARGET_MISSED", "no contact within the travel limit")
        if lost and state.now - self._last_seen > self._lost_timeout:
            return Step(z=self._z, yaw=self._yaw, outcome="TARGET_LOST")
        return Step(vx=speed, z=self._z, yaw=self._yaw, error=max(0.0, remaining or 0.0))

    def _update_aim(self, state: State, sighting: Sighting) -> None:
        distance = sighting.range_m
        if distance is not None and distance < self.FREEZE_RANGE_M:
            return
        self._yaw = wrap(state.yaw + self._yaw_sign * math.atan(sighting.tan_right))
        depth_range = distance if distance is not None else 1.0
        band = self._cfg["max_depth_change_m"]
        self._z = clamp(
            state.z + sighting.tan_down * depth_range,
            max(0.2, self._cruise_z - band), self._cruise_z + band,
        )
        if distance is not None:
            offset = distance * math.hypot(sighting.tan_right, sighting.tan_down)
            self._fix = (state.x, state.y, distance - self._cfg["nose_ahead_of_camera_m"], offset)

    def _progress(self, state: State, x: float, y: float) -> float:
        return (state.x - x) * math.cos(self._yaw) + (state.y - y) * math.sin(self._yaw)

    def _stopped_by_contact(
        self, state: State, speed: float, travelled: float, remaining: Optional[float]
    ) -> bool:
        if not state.dvl_locked:  # speed is not measured, so a stop means nothing
            self._stall_since = None
            return False
        self._top_speed = max(self._top_speed, state.vx)
        near = remaining <= self._cfg["contact_window_m"] if remaining is not None else travelled > 0.3
        was_moving = self._top_speed >= 0.6 * self._cfg["contact_speed_mps"]
        if not (near and was_moving and state.vx < 0.35 * speed):
            self._stall_since = None
            return False
        if self._stall_since is None:
            self._stall_since = state.now
        return state.now - self._stall_since >= self.STALL_SEC

    def _finish(self, state: State, result: str, evidence: str) -> Step:
        """Back off after a miss too, so that a retry has the target in view again."""
        self._result = result
        self.evidence = evidence
        self._back_off_from = state
        return self._back_off(state)

    def _back_off(self, state: State) -> Step:
        origin = self._back_off_from
        distance = self._cfg["back_off_m"] + self._progress(state, origin.x, origin.y)
        timed_out = state.now - origin.now > self.BACK_OFF_TIMEOUT_SEC
        if distance <= 0.0 or timed_out:
            return Step(z=self._z, yaw=self._yaw, outcome=self._result)
        return Step(vx=-self._cfg["back_off_speed_mps"], z=self._z, yaw=self._yaw, error=distance)


class AlignShot:
    """Line the torpedo launcher up with the heart, square to the board, and hold."""

    def __init__(
        self, cfg: dict, cruise_z: float, board_yaw: float,
        yaw_sign: float, sway_sign: float, hold_sec: float, lost_timeout: float,
    ) -> None:
        self._cfg = cfg
        self._cruise_z = cruise_z
        self._yaw_sign = yaw_sign
        self._sway_sign = sway_sign
        self._hold_sec = hold_sec
        self._lost_timeout = lost_timeout
        self._yaw = board_yaw  # used unless the board's angle is seen in the image
        self._yaw_measured = False
        self._stamp: Optional[float] = None
        self._last_seen: Optional[float] = None
        self._right = self._range_err = 0.0
        self._z = cruise_z
        self._size_ok = False
        self._ready_since: Optional[float] = None
        self.blocked_by: List[str] = ["no detection"]

    def step(self, state: State, sighting: Optional[Sighting]) -> Step:
        if self._last_seen is None:
            self._last_seen = state.now
            self._z = state.z
        if sighting is None:
            self._ready_since = None
            self.blocked_by = ["no detection"]
            if state.now - self._last_seen > self._lost_timeout:
                return Step(z=self._z, yaw=self._yaw, outcome="TARGET_LOST")
            return Step(z=self._z, yaw=state.yaw)
        if sighting.stamp != self._stamp:
            self._stamp = sighting.stamp
            self._last_seen = state.now
            self._measure(state, sighting)

        cfg = self._cfg
        yaw_err = wrap(self._yaw - state.yaw)
        down = self._z - state.z
        checks = {
            "sideways": abs(self._right) <= cfg["side_tol_m"],
            "height": abs(down) <= cfg["height_tol_m"],
            "range": abs(self._range_err) <= cfg["range_tol_m"] and self._size_ok,
            "angle": abs(yaw_err) <= math.radians(cfg["angle_tol_deg"]),
            "speed": math.hypot(state.vx, state.vy) <= cfg["max_speed_mps"],
            "DVL": state.dvl_locked,
        }
        self.blocked_by = [name for name, ok in checks.items() if not ok]
        outcome = ""
        if self.blocked_by:
            self._ready_since = None
        elif self._ready_since is None:
            self._ready_since = state.now
        elif state.now - self._ready_since >= self._hold_sec:
            outcome = "REACHED"

        top = cfg["align_speed_mps"]
        # Turn first: closing in at an angle would carry the vehicle past the board
        vx = 0.0 if abs(yaw_err) > math.radians(20.0) else clamp(0.5 * self._range_err, -top, top)
        vy = self._sway_sign * clamp(0.6 * self._right, -top, top)
        if outcome:
            vx = vy = 0.0
        return Step(vx=vx, vy=vy, z=self._z, yaw=self._yaw, outcome=outcome, error=abs(self._right))

    def _measure(self, state: State, sighting: Sighting) -> None:
        cfg = self._cfg
        if sighting.range_m is not None:
            distance = sighting.range_m
            self._range_err = distance - cfg["range_m"]
            self._size_ok = True
        else:
            # Size not configured: use apparent size for the range, as the approach did
            distance = cfg["range_m"]
            self._size_ok = sighting.size_ok
            self._range_err = 0.0 if sighting.size_ok else 0.3
        self._right = sighting.tan_right * distance - cfg["launcher_right_m"]
        band = cfg["max_depth_change_m"]
        self._z = clamp(
            state.z + sighting.tan_down * distance - cfg["launcher_below_m"],
            max(0.2, self._cruise_z - band), self._cruise_z + band,
        )
        if sighting.turn_right is not None:
            measured = wrap(state.yaw + self._yaw_sign * sighting.turn_right)
            if self._yaw_measured:  # smooth: the angle comes from edge lengths a few pixels apart
                measured = wrap(self._yaw + 0.3 * wrap(measured - self._yaw))
            self._yaw = measured
            self._yaw_measured = True


class HoldPosition:
    """Stay on a point (e.g. over the bin after the drop) for hold_sec, then REACHED.

    World x/y as the Pi reports them (DVL convention: +y is to the right of +x, yaw clockwise),
    so the error is turned into forward and right for vx/vy.
    """

    def __init__(self, x: float, y: float, z: float, yaw: float, hold_sec: float,
                 gain: float = 0.5, top_speed: float = 0.15) -> None:
        self._x, self._y, self._z, self._yaw = x, y, z, yaw
        self._hold_sec = hold_sec
        self._gain = gain
        self._top = top_speed
        self._start: Optional[float] = None

    def step(self, state: State, sighting: Optional[Sighting]) -> Step:
        if self._start is None:
            self._start = state.now
        dx, dy = self._x - state.x, self._y - state.y
        forward = math.cos(state.yaw) * dx + math.sin(state.yaw) * dy
        right = -math.sin(state.yaw) * dx + math.cos(state.yaw) * dy
        done = state.now - self._start >= self._hold_sec
        return Step(
            vx=clamp(self._gain * forward, -self._top, self._top),
            vy=clamp(self._gain * right, -self._top, self._top),
            z=self._z, yaw=self._yaw, outcome="REACHED" if done else "", error=math.hypot(dx, dy),
        )


class LookAround:
    """Turn once on the spot; stop and watch as soon as the target is seen."""

    LEAD_RAD = math.radians(20.0)
    FULL_TURN_RAD = math.radians(370.0)

    def __init__(self, z: float, hold_sec: float) -> None:
        self._z = z
        self._hold_sec = hold_sec
        self._last_yaw: Optional[float] = None
        self._turned = 0.0
        self._seen_since: Optional[float] = None
        self._hold_yaw = 0.0

    def step(self, state: State, sighting: Optional[Sighting]) -> Step:
        if self._last_yaw is not None:
            self._turned += wrap(state.yaw - self._last_yaw)
        self._last_yaw = state.yaw
        if sighting is not None:
            if self._seen_since is None:
                self._seen_since = state.now
                self._hold_yaw = state.yaw
            done = state.now - self._seen_since >= self._hold_sec
            return Step(z=self._z, yaw=self._hold_yaw, outcome="REACHED" if done else "")
        self._seen_since = None
        if abs(self._turned) >= self.FULL_TURN_RAD:
            return Step(z=self._z, yaw=state.yaw, outcome="NOT_FOUND")
        return Step(z=self._z, yaw=wrap(state.yaw + self.LEAD_RAD),
                    error=self.FULL_TURN_RAD - abs(self._turned))


class BarHeight:
    """Measure the highest point of the L-bar and choose a depth that passes over it."""

    MIN_SAMPLES = 8

    def __init__(self, cfg: dict) -> None:
        self._cfg = cfg
        self._tops: List[float] = []
        self._range: Optional[Tuple[float, float, float]] = None  # range, x, y
        self._stamp: Optional[float] = None

    def add(self, state: State, sighting: Sighting, tan_top: float, tilt_rad: float) -> None:
        """Add one sighting; tan_top is the bar's top edge, positive below the image centre."""
        if sighting.range_m is None or sighting.stamp == self._stamp:
            return
        self._stamp = sighting.stamp
        # Nose-up or nose-down shifts the apparent height by about 9 cm per 5 degrees per metre
        if tilt_rad > math.radians(self._cfg["max_tilt_deg"]):
            return
        self._tops.append(state.z + tan_top * sighting.range_m)
        self._range = (sighting.range_m, state.x, state.y)

    @property
    def ready(self) -> bool:
        return len(self._tops) >= self.MIN_SAMPLES

    def crossing_depth(self, cruise_z: float) -> Tuple[float, bool]:
        """Return (depth to cross at, whether the full clearance fits below the surface)."""
        wanted = median(self._tops[-30:]) - self._cfg["clearance_m"]
        return clamp(wanted, self._cfg["min_depth_m"], cruise_z), wanted >= self._cfg["min_depth_m"]

    def distance_to_clear(self, minimum: float) -> float:
        """Distance to drive from the last sighting so that the whole vehicle is past the bar."""
        if self._range is None:
            return minimum
        return max(minimum, self._range[0] + self._cfg["past_bar_m"])


def drop_error(
    tan_right: float, tan_down: float, altitude: float, cfg: dict
) -> Tuple[float, float]:
    """Metres (forward, right) the vehicle must move to put the dropper over the target.

    The top of the downward image is forward, so a target below the centre is behind.
    """
    height = max(0.2, altitude + cfg["camera_above_dvl_m"] - cfg["target_height_m"])
    return (
        -tan_down * height - cfg["dropper_forward_m"],
        tan_right * height - cfg["dropper_right_m"],
    )
