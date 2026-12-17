"""Final-stage rules, run against a simple simulated vehicle (no ROS)."""
import math

import pytest

from guidance_servo_server import TERMINAL_DEFAULTS
from terminal_guidance import AlignShot, BarHeight, HoldPosition, LookAround, Sighting, State, TouchTarget, drop_error, wrap

DT = 1.0 / 30.0


class Vehicle:
    """First-order vehicle. World: x ahead, y left, z depth; yaw positive to the left."""

    def __init__(self, yaw=0.0):
        self.now, self.x, self.y, self.z, self.yaw = 100.0, 0.0, 0.0, 1.0, yaw
        self.vx = self.vy = 0.0
        self.wall_x = math.inf
        self.dvl = True

    def state(self):
        return State(self.now, self.x, self.y, self.z, self.yaw, self.vx, self.vy, self.dvl)

    def move(self, step):
        self.now += DT
        self.vx += (step.vx - self.vx) * DT / 0.4
        self.vy += (step.vy - self.vy) * DT / 0.4
        self.yaw = wrap(self.yaw + 1.5 * wrap(step.yaw - self.yaw) * DT)
        self.z += max(-0.15, min(0.15, step.z - self.z)) * DT * 3
        self.x += (self.vx * math.cos(self.yaw) + self.vy * math.sin(self.yaw)) * DT  # vy is to the right
        self.y += (self.vx * math.sin(self.yaw) - self.vy * math.cos(self.yaw)) * DT
        if self.x > self.wall_x:
            self.x, self.vx = self.wall_x, 0.0

    def look_at(self, x, y, z, board_yaw=None, min_range=0.3, ranged=True):
        dx, dy = x - self.x, y - self.y
        ahead = dx * math.cos(self.yaw) + dy * math.sin(self.yaw)
        right = dx * math.sin(self.yaw) - dy * math.cos(self.yaw)
        if ahead < min_range or abs(right / ahead) > 0.5:
            return None
        turn = None if board_yaw is None else -wrap(board_yaw - self.yaw)
        return Sighting(self.now, right / ahead, (z - self.z) / ahead, ahead if ranged else None, turn)


def run(controller, vehicle, see, seconds=60.0):
    """Run until the controller finishes; return the outcome and every step."""
    steps = []
    for _ in range(int(seconds / DT)):
        step = controller.step(vehicle.state(), see())
        steps.append(step)
        if step.outcome:
            return step.outcome, steps
        vehicle.move(step)
    return "TIMEOUT", steps


def touch(**changes):
    return TouchTarget({**TERMINAL_DEFAULTS["touch"], **changes}, 1.0, -1.0, 3.0)


def shot(board_yaw=0.0, **changes):
    return AlignShot({**TERMINAL_DEFAULTS["shot"], **changes}, 1.0, board_yaw, -1.0, 1.0, 1.0, 3.0)


# ---- Buoy ----

def test_firm_buoy_is_detected_by_the_stop_then_backs_off():
    vehicle, controller = Vehicle(), touch()
    vehicle.wall_x = 1.5
    outcome, steps = run(controller, vehicle, lambda: vehicle.look_at(1.5, 0.1, 1.1))
    assert outcome == "REACHED" and "stopped" in controller.evidence
    assert vehicle.x == pytest.approx(0.9, abs=0.1)
    assert steps[-2].vx < 0.0


def test_soft_buoy_counts_after_driving_through_its_position():
    vehicle, controller = Vehicle(), touch()
    furthest = []

    def see():
        furthest.append(vehicle.x)
        return vehicle.look_at(1.5, 0.1, 1.1)

    outcome, _ = run(controller, vehicle, see)
    assert outcome == "REACHED" and "drove through" in controller.evidence
    assert max(furthest) >= 1.75


def test_nose_offset_shortens_the_drive():
    vehicle = Vehicle()
    controller = touch(nose_ahead_of_camera_m=0.4)
    run(controller, vehicle, lambda: vehicle.look_at(1.5, 0.0, 1.0))
    assert "drove through" in controller.evidence
    assert controller._back_off_from.x == pytest.approx(1.4, abs=0.1)


def test_being_stopped_short_of_the_buoy_is_not_contact():
    vehicle, controller = Vehicle(), touch()
    vehicle.wall_x = 0.6  # obstacle about 0.9 m in front of the buoy
    outcome, _ = run(controller, vehicle, lambda: vehicle.look_at(1.5, 0.0, 1.0), seconds=20.0)
    assert outcome == "TIMEOUT"


def test_stop_caused_by_dvl_loss_is_not_contact():
    vehicle, controller = Vehicle(), touch()

    def see():
        if vehicle.x > 1.2:
            vehicle.dvl, vehicle.vx, vehicle.wall_x = False, 0.0, vehicle.x
        return vehicle.look_at(1.5, 0.0, 1.0)

    assert run(controller, vehicle, see, seconds=20.0)[0] == "TIMEOUT"


def test_passing_beside_the_buoy_is_a_miss_and_still_backs_off():
    vehicle, controller = Vehicle(), touch()
    vehicle.move = lambda step, move=vehicle.move: (move(step), setattr(vehicle, "yaw", 0.0))  # cannot turn
    outcome, steps = run(controller, vehicle, lambda: vehicle.look_at(1.5, 0.35, 1.0))
    assert outcome == "TARGET_MISSED"
    assert steps[-2].vx < 0.0


def test_buoy_lost_far_away_is_reported():
    vehicle, controller = Vehicle(), touch()
    outcome, _ = run(controller, vehicle, lambda: vehicle.look_at(2.5, 0.0, 1.0) if vehicle.x < 0.2 else None)
    assert outcome == "TARGET_LOST"


# ---- Torpedo ----

@pytest.mark.parametrize("board_deg, start_deg", [(0, 0), (12, 0), (-12, 0), (20, 12)])
def test_squares_up_to_the_board_before_firing(board_deg, start_deg):
    vehicle, controller = Vehicle(math.radians(start_deg)), shot()
    board = math.radians(board_deg)
    outcome, _ = run(controller, vehicle, lambda: vehicle.look_at(2.2, 0.1, 1.2, board))
    assert outcome == "REACHED"
    assert math.degrees(abs(wrap(vehicle.yaw - board))) < 8.5
    seen = vehicle.look_at(2.2, 0.1, 1.2)
    assert seen.range_m == pytest.approx(1.5, abs=0.27)
    assert abs(seen.tan_right * seen.range_m) < 0.07 and abs(seen.tan_down * seen.range_m) < 0.07


def test_launcher_offset_is_corrected():
    vehicle = Vehicle()
    controller = shot(launcher_right_m=0.12, launcher_below_m=0.15)
    assert run(controller, vehicle, lambda: vehicle.look_at(2.0, 0.0, 1.2, 0.0))[0] == "REACHED"
    seen = vehicle.look_at(2.0, 0.0, 1.2)
    assert seen.tan_right * seen.range_m == pytest.approx(0.12, abs=0.07)
    assert seen.tan_down * seen.range_m == pytest.approx(0.15, abs=0.07)


def test_uses_the_configured_heading_when_the_board_angle_is_not_visible():
    vehicle, controller = Vehicle(), shot(board_yaw=math.radians(15))
    assert run(controller, vehicle, lambda: vehicle.look_at(2.0, 0.0, 1.0))[0] == "REACHED"
    assert math.degrees(vehicle.yaw) == pytest.approx(15, abs=8.5)


@pytest.mark.parametrize("change, reason", [
    ({"vy": 0.2}, "speed"), ({"dvl_locked": False}, "DVL"), ({"yaw": 0.3}, "angle"),
    ({"z": 0.8}, "height"),
])
def test_does_not_fire_while_any_limit_is_exceeded(change, reason):
    controller = shot()
    for i in range(100):
        now = 100.0 + i * DT
        state = State(**{**dict(now=now, x=0.0, y=0.0, z=1.0, yaw=0.0), **change})
        down = (1.0 - state.z) / 1.5
        step = controller.step(state, Sighting(now, 0.0, down, 1.5))
        assert step.outcome == ""
    assert controller.blocked_by == [reason]


def test_unknown_board_size_needs_a_large_enough_view():
    controller = shot()
    for i in range(100):
        now = 100.0 + i * DT
        step = controller.step(State(now, 0, 0, 1.0, 0.0), Sighting(now, 0.0, 0.0, size_ok=i > 50))
        assert not (step.outcome and i <= 50)
    assert controller.blocked_by == []


# ---- L-bar ----

def bar(**changes):
    return BarHeight({**TERMINAL_DEFAULTS["bar"], "clearance_m": 0.45, **changes})


def test_crossing_depth_clears_the_measured_top_and_ignores_outliers():
    height = bar()
    for i in range(12):
        tan_top = 0.1 if i != 5 else -0.4
        height.add(State(i, 0, 0, 1.0, 0.0), Sighting(i, 0, 0, 3.0), tan_top, 0.0)
    depth, fits = height.crossing_depth(1.2)
    assert (depth, fits) == (pytest.approx(0.85), True)  # top at 1.30 m
    assert height.distance_to_clear(1.8) == pytest.approx(4.0)


def test_never_goes_below_cruise_depth_or_above_the_minimum():
    deep, shallow = bar(), bar()
    for i in range(10):
        deep.add(State(i, 0, 0, 1.0, 0.0), Sighting(i, 0, 0, 2.0), 0.5, 0.0)
        shallow.add(State(i, 0, 0, 1.0, 0.0), Sighting(i, 0, 0, 2.0), -0.2, 0.0)
    assert deep.crossing_depth(1.0) == (1.0, True)
    assert shallow.crossing_depth(1.0) == (0.3, False)


def test_height_is_not_measured_while_tilted_or_twice_from_one_frame():
    height = bar()
    for i in range(20):
        height.add(State(i, 0, 0, 1.0, 0.0), Sighting(i, 0, 0, 2.0), 0.1, math.radians(4))
    assert height._tops == []
    for i in range(20):
        height.add(State(i, 0, 0, 1.0, 0.0), Sighting(50.0, 0, 0, 2.0), 0.1, 0.0)
    assert len(height._tops) == 1 and not height.ready


# ---- Bin and octagon ----

def test_drop_error_is_in_metres_and_includes_the_dropper_offset():
    cfg = {**TERMINAL_DEFAULTS["drop"], "dropper_forward_m": 0.1, "dropper_right_m": -0.05, "target_height_m": 0.3}
    # 1.8 m above the floor, so 1.5 m above the target; it is ahead (up in the image) and right
    assert drop_error(0.1, -0.2, 1.8, cfg) == (pytest.approx(0.2), pytest.approx(0.2))


def test_look_around_stops_on_sight_or_after_one_turn():
    vehicle = Vehicle()
    outcome, steps = run(LookAround(1.0, 1.0), vehicle, lambda: None)
    assert outcome == "NOT_FOUND" and all(s.vx == s.vy == 0.0 for s in steps)

    vehicle = Vehicle()
    outcome, _ = run(LookAround(1.0, 1.0), vehicle, lambda: vehicle.look_at(-1.0, 2.0, 1.0))
    assert outcome == "REACHED"
    assert vehicle.look_at(-1.0, 2.0, 1.0) is not None


@pytest.mark.parametrize("yaw_deg, here, vx, vy", [
    (0.0, (0.1, 0.0), -0.05, 0.0),    # 10 cm past the point: back up
    (0.0, (0.0, -0.1), 0.0, 0.05),    # 10 cm to its left (+y is right): sway right
    (90.0, (0.0, 0.1), -0.05, 0.0),   # facing +y, 10 cm past it: back up
    (0.0, (-1.0, 0.0), 0.15, 0.0),    # far away: limited to the top speed
])
def test_hold_position_steers_back_to_the_point(yaw_deg, here, vx, vy):
    hold = HoldPosition(0.0, 0.0, 0.5, math.radians(yaw_deg), hold_sec=10.0, gain=0.5, top_speed=0.15)
    step = hold.step(State(0.0, *here, 0.5, math.radians(yaw_deg)), None)
    assert (step.vx, step.vy) == (pytest.approx(vx, abs=1e-9), pytest.approx(vy, abs=1e-9))
    assert (step.z, step.outcome) == (0.5, "")


def test_hold_position_ends_after_the_hold_time():
    hold = HoldPosition(0.0, 0.0, 0.5, 0.0, hold_sec=10.0)
    assert hold.step(State(100.0, 0.0, 0.0, 0.5, 0.0), None).outcome == ""
    assert hold.step(State(109.9, 0.0, 0.0, 0.5, 0.0), None).outcome == ""
    assert hold.step(State(110.0, 0.0, 0.0, 0.5, 0.0), None).outcome == "REACHED"
