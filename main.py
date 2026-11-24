"""Joint check: a first-run check for a new arm. Each joint turns 2 degrees and back, one at a time.

For a lab's first run on an arm whose driver is new to it: the arm moves as little as a move can
and still show that each joint answers. From the pose the arm is in, joint by joint from the wrist
to the base, the joint turns ``STEP_DEG`` and comes back, slowly, every other joint held. After each
move the app reads the joints back and says how far the joint ended from its target. At the end it
says which joints answered.

Which way each joint turns: the way that keeps the tool at least as high, by the arm's own
description (forward kinematics, the arm's base level on a table). When the description can't be
read, only the base and the last joint turn, which never lower the tool of an arm standing on a
table. A joint too near its limit turns the other way, or is left out when that way would lower the
tool more than ``LOWER_MAX_M``.

Each move blocks until the arm is there, so it runs on a thread of its own and ``loop()`` only
checks on it: a Stop lands on any tick. The arm ends on the pose it started in.
"""

from __future__ import annotations

import logging
import math
import sys
import threading
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

from monorobot.sdk.app import App

log = logging.getLogger("joint-check")

UR_TYPES = frozenset(f"universal_robots_{m}" for m in ("ur3e", "ur5e", "ur10e", "ur16e", "ur20", "ur30",
                                                        "ur3", "ur5", "ur10"))
KINDS: dict[str, str] = {
    **dict.fromkeys(sorted(UR_TYPES), "ur"),
    "kinova_gen3_7dof": "kinova7",
    "kinova_gen3_6dof": "kinova6",
    "franka_panda": "franka",
    "franka_fr3": "franka",
}
# The ``speed`` each driver's ``move_joints`` gets: a tenth of the UR's slowest joint's top speed (at
# most 18 degrees a second), 0.6 of the Franka driver's speed (times its ``dynamics`` of 0.1), and
# 0.6 of the Kinova driver's cap (itself half the maker's top joint speed).
SPEEDS: dict[str, float] = {"ur": 0.1, "kinova7": 0.6, "kinova6": 0.6, "franka": 0.6}
JOINT_NAMES: dict[str, tuple[str, ...]] = {
    "ur": ("shoulder pan", "shoulder lift", "elbow", "wrist 1", "wrist 2", "wrist 3"),
    "kinova7": tuple(f"joint {i}" for i in range(1, 8)),
    "kinova6": tuple(f"joint {i}" for i in range(1, 7)),
    "franka": tuple(f"joint {i}" for i in range(1, 8)),
}
# The Kinova joints that turn without end. Its driver times a move that takes one across 0 as almost a
# full turn, since which way round the arm then turns is not confirmed: no move here takes one across 0.
CONTINUOUS: dict[str, frozenset[int]] = {"kinova7": frozenset({0, 2, 4, 6}), "kinova6": frozenset({0, 3, 5})}
STEP_DEG = 2.0
LIMIT_MARGIN_DEG = 2.0       # a target stays this far inside the joint's limits
LOWER_MAX_M = 0.001          # a turn may lower the tool by at most this
OFF_WARN_DEG = 0.5           # a joint ending further than this from its target is reported
FRANKA_NEAR_DEG = 1.0        # a Franka move that ends this close to its target counts as done
SHUTDOWN_JOIN_S = 30.0
AT_START_DEG = 0.05          # closer than this to the start pose on every joint: nothing to undo

Limits = list[tuple[float, float]]


def kind_of(robot_type: str) -> str | None:
    """The kind of arm ``robot_type`` is, or None. A simulated type counts as the arm it stands in for."""
    if robot_type in KINDS:
        return KINDS[robot_type]
    try:
        from monorobot.detect.types import stands_in_for

        real = stands_in_for(robot_type)
    except Exception:  # noqa: BLE001 - an engine without simulated types
        real = None
    return KINDS.get(real) if real else None


def limits_deg(robot: Any, robot_type: str) -> Limits:
    """The joint limits the arm reports (its ``CAPABILITIES``), in degrees. A proxy carries none: its class does."""
    caps = getattr(robot, "CAPABILITIES", None)
    if not isinstance(caps, Mapping) or not caps.get("joint_limits_lo"):
        from monorobot.hal.registry import get_adapter_class

        caps = get_adapter_class(robot_type).CAPABILITIES
    lo, hi = caps.get("joint_limits_lo") or [], caps.get("joint_limits_hi") or []
    return [(math.degrees(float(a)), math.degrees(float(b))) for a, b in zip(lo, hi)]


def tool_height(kind: str) -> Callable[[Sequence[float]], float] | None:
    """The tool's height above the base for joints in degrees, by the arm's description; None without one.

    The UR5e's description stands in for every UR (they share their joint layout), and the FR3's for the
    Panda (the same layout). Heights are only compared, never used as distances to anything.
    """
    try:
        if kind == "ur":
            from monorobot.hal.adapters.sim_arms.twin import kinematics
            from monorobot.hal.adapters.sim_arms.twins import UR5E

            chain = kinematics(UR5E)
        elif kind == "franka":
            from monorobot.hal.adapters.sim_arms.twin import kinematics
            from monorobot.hal.adapters.sim_arms.twins import FR3

            chain = kinematics(FR3)
        else:
            from monorobot.hal.adapters.kinova_gen3.adapter import GEN3_6DOF, GEN3_7DOF, kinematics

            chain = kinematics(GEN3_7DOF if kind == "kinova7" else GEN3_6DOF)
    except Exception:  # noqa: BLE001 - an engine without these descriptions: the safe joints only
        return None

    def height(joints_deg: Sequence[float]) -> float:
        return float(chain.fk([math.radians(v) for v in joints_deg])[2, 3])

    return height


@dataclass
class Check:
    """One joint's check: turn ``joint`` (0-based) to ``target`` and back to ``start``."""

    joint: int
    start: list[float]
    target: list[float]
    direction: str


def crosses_zero(a_deg: float, b_deg: float) -> bool:
    """Whether a turn from ``a_deg`` to ``b_deg`` takes a joint that turns without end across 0 (mod 360)."""
    return abs(((b_deg % 360.0) - (a_deg % 360.0)) - (b_deg - a_deg)) > 1e-9


def plan(start_deg: Sequence[float], limits: Limits, height: Callable[[Sequence[float]], float] | None,
         continuous: frozenset[int] = frozenset()) -> tuple[list[Check], list[tuple[int, str]]]:
    """The checks, from the last joint to the first, and the joints left out with why."""
    start = [float(v) for v in start_deg]
    n = len(start)
    checks: list[Check] = []
    skipped: list[tuple[int, str]] = []
    here = height(start) if height is not None else None
    for joint in reversed(range(n)):
        lo, hi = limits[joint]
        options = []
        for sign in (1.0, -1.0):
            pose = list(start)
            pose[joint] += sign * STEP_DEG
            if not lo + LIMIT_MARGIN_DEG <= pose[joint] <= hi - LIMIT_MARGIN_DEG:
                continue
            if joint in continuous and crosses_zero(start[joint], pose[joint]):
                continue
            drop = 0.0 if here is None or height is None else here - height(pose)
            options.append((drop, -sign, pose, sign))
        if height is None and joint not in (0, n - 1):
            skipped.append((joint, "the arm's description isn't there to tell which way keeps the tool up"))
            continue
        if not options:
            skipped.append((joint, "it is too near its limits"))
            continue
        drop, _, pose, sign = min(options)
        if drop > LOWER_MAX_M:
            skipped.append((joint, "both ways would lower the tool"))
            continue
        checks.append(Check(joint, start, pose, "+" if sign > 0 else "-"))
    return checks, skipped


class Mover:
    """Runs one blocking robot call at a time on a thread of its own, so ``loop()`` never waits for it."""

    def __init__(self) -> None:
        self._thread: threading.Thread | None = None
        self.result: Any = None
        self.error: BaseException | None = None

    @property
    def busy(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self, call: Callable[[], Any]) -> None:
        if self.busy:
            raise RuntimeError("one robot call at a time")
        self.result, self.error = None, None

        def run() -> None:
            try:
                self.result = call()
            except BaseException as exc:  # noqa: BLE001 - handed back to loop(), which raises it
                self.error = exc

        self._thread = threading.Thread(target=run, daemon=True, name="joint-check-move")
        self._thread.start()

    def join(self, timeout_s: float) -> bool:
        """Wait for the call in flight; True when none is left running."""
        if self._thread is not None:
            self._thread.join(timeout_s)
        return not self.busy


class JointCheck(App):
    def setup(self) -> None:
        robot_type = self.config.robot.type
        self.kind = kind_of(robot_type)
        if self.kind is None:
            raise RuntimeError(f"Joint check doesn't know this arm ({robot_type}).")
        self.names = JOINT_NAMES[self.kind]
        self.speed = SPEEDS[self.kind]
        self.phase = "setup"
        self.mover = Mover()
        self.start_deg = [math.degrees(v) for v in self.robot.get_joint_positions()]
        limits = limits_deg(self.robot, robot_type)
        if len(limits) < len(self.start_deg) or len(self.start_deg) != len(self.names):
            raise RuntimeError("Joint check can't read this arm's joints and limits.")
        for i, (v, (lo, hi)) in enumerate(zip(self.start_deg, limits)):
            if not lo - 1e-6 <= v <= hi + 1e-6:
                raise RuntimeError(f"Joint check can't start: {self.names[i]} is at {v:.1f} degrees, outside the "
                                   f"{lo:.1f} to {hi:.1f} its driver allows. Move it inside with the arm's own "
                                   "tools first.")
        height = tool_height(self.kind)
        self.checks, skipped = plan(self.start_deg, limits, height, CONTINUOUS.get(self.kind, frozenset()))
        for joint, why in skipped:
            log.warning("Leaving out %s: %s.", self.names[joint], why)
        self.results: dict[int, float] = {}
        self.refused: int | None = None
        self.queue: list[tuple[Check, str]] = [(c, way) for c in self.checks for way in ("out", "back")]
        self.current: tuple[Check, str] | None = None
        self.phase = "check"
        self._done = False
        log.info("Checking %d joints, %.0f degrees each, one at a time.", len(self.checks), STEP_DEG)

    def loop(self) -> None:
        if self._done:
            return
        if self.mover.busy:
            return
        if self.current is not None:
            self._finished_move()
            if self._done:
                return
        if not self.queue:
            self._report()
            return
        self.current = self.queue.pop(0)
        check, way = self.current
        pose = check.target if way == "out" else check.start
        target = [math.radians(v) for v in pose]
        self.mover.start(lambda: self.robot.move_joints(target, speed=self.speed))

    def _finished_move(self) -> None:
        assert self.current is not None
        check, way = self.current
        self.current = None
        if self.mover.error is not None:
            raise self.mover.error
        if self.mover.result is False and self.kind == "franka" and self._near_enough(check, way):
            self.mover.result = True
        if self.mover.result is False:
            log.warning("The arm didn't finish the move of %s, so the check ends here.", self.names[check.joint])
            self.refused = check.joint
            self._end()
            return
        now = [math.degrees(v) for v in self.robot.get_joint_positions()]
        aim = check.target if way == "out" else check.start
        off = max(abs(a - b) for a, b in zip(now, aim))
        if way == "back":
            off = max(off, self.results.get(check.joint, 0.0))
            self.results[check.joint] = off
            name = self.names[check.joint]
            if off > OFF_WARN_DEG:
                log.warning("%s: turned %s%.0f degrees and back, but ended %.2f degrees from its target.",
                            name.capitalize(), check.direction, STEP_DEG, off)
            else:
                log.info("%s: turned %s%.0f degrees and back, within %.2f degrees.",
                         name.capitalize(), check.direction, STEP_DEG, off)
        else:
            self.results[check.joint] = off

    def _near_enough(self, check: Check, way: str) -> bool:
        """A Franka arm is compliant: its driver answers False when a move ends more than 0.01 rad from its
        target. Within ``FRANKA_NEAR_DEG`` the check goes on and the joint's result says how far off it was."""
        aim = check.target if way == "out" else check.start
        now = [math.degrees(v) for v in self.robot.get_joint_positions()]
        off = max(abs(a - b) for a, b in zip(now, aim))
        if off > FRANKA_NEAR_DEG:
            return False
        log.info("The arm stopped %.2f degrees short of its target, as a compliant arm can; going on.", off)
        return True

    def _report(self) -> None:
        good = [j for j, off in self.results.items() if off <= OFF_WARN_DEG]
        if len(good) == len(self.checks):
            log.info("Done: all %d joints checked answered.", len(self.checks))
        else:
            far = ", ".join(self.names[j] for j in sorted(self.results) if j not in good)
            log.warning("Done: %d of %d joints answered within %.1f degrees; check %s.",
                        len(good), len(self.checks), OFF_WARN_DEG, far)
        self._end()

    def _end(self) -> None:
        self._done = True
        self.phase = "done"
        self.finish()

    def on_shutdown(self) -> None:
        mover = getattr(self, "mover", None)
        if mover is None:
            return
        if not mover.join(SHUTDOWN_JOIN_S):
            log.warning("The arm's last move is still running.")
            return
        if self.phase == "done" or mover.error is not None or mover.result is False:
            return
        now = [math.degrees(v) for v in self.robot.get_joint_positions()]
        if max(abs(a - b) for a, b in zip(now, self.start_deg)) > AT_START_DEG:
            # Stopped part way (Ctrl+C): back to where the arm started. After a Stop from the window the
            # driver refuses this, and the arm holds where it stopped.
            log.info("Stopped, going back.")
            self.robot.move_joints([math.radians(v) for v in self.start_deg], speed=self.speed)

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.exit(JointCheck.from_config("robot.yaml").run())
