"""An SO-100 or SO-101 arm for LeRobot whose positions all pass through arm-limits first."""
import math
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path

from lerobot.robots.config import RobotConfig
from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

MICRO = 1_000_000  # the filter counts in whole millionths of LeRobot's own unit


@RobotConfig.register_subclass("so_follower_limited")
@dataclass
class LimitedSOFollowerConfig(SOFollowerRobotConfig):
    limits: str = ""  # file with a line for each joint: NAME LOW HIGH SPEED ACCELERATION
    fps: int = 0  # how often the control loop sends an action
    filter: str = "arm-limits"  # the program that `lake build` makes

    def __post_init__(self):
        super().__post_init__()
        if not self.limits or self.fps <= 0:
            raise ValueError("so_follower_limited needs a limits file and the loop's fps")
        if self.max_relative_target is not None:
            raise ValueError("max_relative_target would change positions after the filter, so leave it out")


class LimitedSOFollower(SOFollower):
    config_class = LimitedSOFollowerConfig
    name = "so_follower"  # shares the plain arm's calibration
    _filter = None

    def connect(self, calibrate: bool = True) -> None:
        super().connect(calibrate)
        try:
            self._start_filter()
        except Exception:
            self.disconnect()
            raise

    def _start_filter(self) -> None:
        rows = {}
        for line in Path(self.config.limits).read_text().splitlines():
            if line.strip() and not line.startswith("#"):
                name, *numbers = line.split()
                rows[name] = [float(n) for n in numbers]
        if set(rows) != set(self.bus.motors):
            raise ValueError(f"{self.config.limits} must have one line for each of {', '.join(self.bus.motors)}")
        now = self.bus.sync_read("Present_Position", num_retry=self.config.num_read_retries)
        self._joints, fps, text = list(rows), self.config.fps, ""
        for name, (low, high, speed, accel) in rows.items():
            text += (f"{name} {math.ceil(low * MICRO)} {math.floor(high * MICRO)} {math.floor(speed * MICRO / fps)} "
                     f"{math.floor(accel * MICRO / fps**2)} {round(now[name] * MICRO)}\n")
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            f.write(text)
            f.flush()
            self._filter = subprocess.Popen([self.config.filter, f.name], text=True, stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self._ask({})  # it has read the file once it answers, and no request means no movement

    def _ask(self, wanted: dict[str, float]) -> dict[str, float]:
        fields = (wanted.get(name, math.nan) for name in self._joints)
        line = ",".join(str(round(v * MICRO)) if math.isfinite(v) else "" for v in fields)
        try:
            self._filter.stdin.write(line + "\n")
            self._filter.stdin.flush()
            answer = self._filter.stdout.readline()
        except BrokenPipeError:
            answer = ""
        if not answer:
            raise RuntimeError(f"arm-limits stopped: {self._filter.stderr.read().strip()}")
        return {name: int(p) / MICRO for name, p in zip(self._joints, answer.split(","), strict=True)}

    def send_action(self, action):
        safe = self._ask({k.removesuffix(".pos"): float(v) for k, v in action.items() if k.endswith(".pos")})
        return super().send_action({f"{name}.pos": p for name, p in safe.items()})

    def disconnect(self) -> None:
        if self._filter is not None:
            self._filter.kill()
            self._filter.communicate()
            self._filter = None
        super().disconnect()
