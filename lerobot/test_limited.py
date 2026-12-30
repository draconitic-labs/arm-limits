"""The plugin against a stand-in for the motor bus. Run with pytest after `lake build`."""
import math
import random
from dataclasses import dataclass
from pathlib import Path
from unittest.mock import patch

import draccus
import pytest
from lerobot.robots import RobotConfig, make_robot_from_config
from lerobot.utils.import_utils import register_third_party_plugins

HERE = Path(__file__).resolve().parent
LIMITS = {r[0]: [float(x) for x in r[1:]] for r in
          (l.split() for l in (HERE / "so101.txt").read_text().splitlines()) if r and r[0] != "#"}
FPS = 30


@dataclass
class Loop:
    robot: RobotConfig


class Bus:
    """An arm that goes straight to each position it is sent."""

    def __init__(self, port, motors, **_):
        self.motors, self.at, self.sent, self.is_connected = motors, dict.fromkeys(motors, 10.0), [], False

    def connect(self):
        self.is_connected = True

    def disconnect(self, *_):
        self.is_connected = False

    def sync_read(self, *_, **__):
        return dict(self.at)

    def sync_write(self, name, values):
        assert name == "Goal_Position" and set(values) == set(self.motors)
        self.at = dict(values)
        self.sent.append(self.at)


def make(**extra):
    register_third_party_plugins()
    args = {"type": "so_follower_limited", "port": "none", "fps": FPS, "limits": HERE / "so101.txt",
            "filter": HERE.parent / ".lake/build/bin/arm-limits", **extra}
    config = draccus.parse(Loop, args=[f"--robot.{k}={v}" for k, v in args.items()]).robot
    with patch("lerobot.robots.so_follower.so_follower.SerialMotorsBus", Bus):
        robot = make_robot_from_config(config)
    robot.configure = lambda: None
    robot.calibration = {}
    return robot


@pytest.fixture(autouse=True)
def calibrated():
    with patch("lerobot.robots.so_follower.so_follower.SOFollower.is_calibrated", True):
        yield


def test_every_position_sent_is_inside_the_limits():
    robot, r = make(), random.Random(3)
    robot.connect()
    start = dict(robot.bus.at)
    for _ in range(300):
        want = {f"{n}.pos": r.choice([1e9, -1e9, r.uniform(-300, 300), math.nan, math.inf]) for n in LIMITS}
        for name in r.sample(list(want), r.choice([0, 0, 0, 2])):
            del want[name]
        for _ in range(r.randint(1, 40)):
            assert robot.send_action(want) == {f"{n}.pos": p for n, p in robot.bus.at.items()}
    last, moved, top = start, dict.fromkeys(LIMITS, 0.0), dict.fromkeys(LIMITS, 0.0)
    for sent in robot.bus.sent:
        for name, (low, high, speed, accel) in LIMITS.items():
            step = sent[name] - last[name]
            assert low <= sent[name] <= high
            assert abs(step) <= speed / FPS + 1e-6
            assert abs(step - moved[name]) <= accel / FPS**2 + 1e-6
            moved[name], top[name] = step, max(top[name], abs(step))
        last = sent
    assert all(top[n] > 0.99 * LIMITS[n][2] / FPS for n in LIMITS)  # it did reach full speed
    robot.disconnect()


def test_it_goes_where_it_is_asked():
    robot = make()
    robot.connect()
    for _ in range(200):
        robot.send_action({f"{n}.pos": 42.0 for n in LIMITS})
    assert all(p == 42.0 for p in robot.bus.at.values())
    robot.disconnect()


def test_an_arm_outside_the_limits_is_refused():
    robot = make()
    robot.bus.at["elbow_flex"] = LIMITS["elbow_flex"][1] + 1
    with pytest.raises(RuntimeError, match="elbow_flex: starts at"):
        robot.connect()
    assert not robot.bus.is_connected and not robot.bus.sent


def test_nothing_is_sent_once_the_filter_is_gone():
    robot = make()
    robot.connect()
    robot._filter.kill()
    robot._filter.wait()
    with pytest.raises(RuntimeError, match="arm-limits stopped"):
        robot.send_action({f"{n}.pos": 0.0 for n in LIMITS})
    assert not robot.bus.sent


def test_a_second_limiter_is_refused():
    with pytest.raises(Exception) as caught:
        make(max_relative_target=5.0)
    assert "max_relative_target" in str(caught.value.__context__)
