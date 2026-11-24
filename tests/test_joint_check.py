"""Joint check: one joint at a time, 2 degrees and back, the tool never lowered, on doubles and on the engine's
simulated UR5e and FR3; refusals, a Stop, and the built package."""

from __future__ import annotations

import logging
import math
import threading

import pytest
from conftest import built_manifest, make_app, run_steps, run_ticks

VERSION = "0.1.0"
STARTS = {
    "universal_robots_ur10e": [10.0, -80.0, 70.0, -80.0, -90.0, 30.0],
    "universal_robots_ur5": [0.0, -90.0, 0.0, -90.0, 0.0, 0.0],
    "franka_panda": [0.0, -45.0, 0.0, -135.0, 0.0, 90.0, 45.0],
    "franka_fr3": [0.0, -45.0, 0.0, -135.0, 0.0, 90.0, 45.0],
    "kinova_gen3_7dof": [0.0, 15.0, 170.0, -130.0, 0.0, -50.0, 90.0],
    "kinova_gen3_6dof": [0.0, 15.0, -130.0, 0.0, -50.0, 90.0],
}
ROBOTS = [
    "universal_robots_ur10e", "universal_robots_ur3e", "universal_robots_ur5e", "universal_robots_ur16e",
    "universal_robots_ur20", "universal_robots_ur30", "universal_robots_ur3", "universal_robots_ur5",
    "universal_robots_ur10", "kinova_gen3_7dof", "kinova_gen3_6dof", "franka_panda", "franka_fr3",
]


class FakeArm:
    """An arm that takes one blocking ``move_joints`` at a time: records each target, with the real limits."""

    def __init__(self, robot_type: str, start_deg: list[float], *, answer: bool = True, off_deg: float = 0.0,
                 error: BaseException | None = None, fail_at: int | None = None) -> None:
        from monorobot.hal.registry import get_adapter_class

        self.CAPABILITIES = get_adapter_class(robot_type).CAPABILITIES
        self.joints_deg = [float(v) for v in start_deg]
        self.moves: list[tuple[list[float], float]] = []
        self.answer, self.off_deg, self.error, self.fail_at = answer, off_deg, error, fail_at
        self.devices: dict = {}

    def get_joint_positions(self) -> list[float]:
        return [math.radians(v) for v in self.joints_deg]

    def move_joints(self, joints: list[float], speed: float = 0.5) -> bool:
        if self.fail_at is not None and len(self.moves) == self.fail_at:
            raise self.error
        target = [math.degrees(v) for v in joints]
        self.moves.append((target, speed))
        if self.answer:
            self.joints_deg = [v + self.off_deg for v in target]
        return self.answer


def lines(caplog) -> list[str]:
    return [r.getMessage() for r in caplog.records if r.name == "joint-check"]


@pytest.mark.parametrize("slug", sorted(STARTS))
def test_each_joint_turns_two_degrees_and_back_never_lowering_the_tool(main, slug, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")
    start = STARTS[slug]
    arm = FakeArm(slug, start)
    app = run_steps(make_app(main, arm, slug))
    assert len(app.finish_calls) == 1 and app.phase == "done"
    kind = main.kind_of(slug)
    height = main.tool_height(kind)
    assert height is not None
    checked = []
    for i in range(0, len(arm.moves), 2):
        out, back = arm.moves[i][0], arm.moves[i + 1][0]
        moved = [j for j, (a, b) in enumerate(zip(out, start)) if abs(a - b) > 1e-9]
        assert len(moved) == 1
        j = moved[0]
        assert abs(out[j] - start[j]) == pytest.approx(main.STEP_DEG)
        assert back == pytest.approx(start)
        assert height(out) >= height(start) - main.LOWER_MAX_M
        checked.append(j)
    assert checked == sorted(checked, reverse=True), "from the wrist to the base"
    assert {s for _, s in arm.moves} == {main.SPEEDS[kind]}
    assert arm.joints_deg == pytest.approx(start)
    assert lines(caplog)[-1] == f"Done: all {len(checked)} joints checked answered."


def test_the_kinova_joints_that_turn_without_end_never_cross_zero(main):
    from monorobot.hal.adapters.kinova_gen3.adapter import CONTINUOUS_6DOF, CONTINUOUS_7DOF

    assert main.CONTINUOUS["kinova7"] == frozenset(CONTINUOUS_7DOF)
    assert main.CONTINUOUS["kinova6"] == frozenset(CONTINUOUS_6DOF)
    for slug, start in (("kinova_gen3_7dof", [0.0] * 7), ("kinova_gen3_7dof", [1.0, 0, -1.0, 0, 0.5, 0, -0.5]),
                        ("kinova_gen3_6dof", [0.0, 15.0, -130.0, 1.0, -50.0, -1.0])):
        arm = FakeArm(slug, start)
        run_steps(make_app(main, arm, slug))
        cont = main.CONTINUOUS[main.kind_of(slug)]
        for target, _ in arm.moves:
            for j in cont:
                assert not main.crosses_zero(start[j], target[j]), (slug, j, start[j], target[j])
        moved = {next(j for j, (a, b) in enumerate(zip(t, start)) if abs(a - b) > 1e-9) for t, _ in arm.moves[::2]}
        assert moved == set(range(len(start))), "every joint still gets checked, the way that doesn't cross 0"


def test_without_the_arms_description_only_the_base_and_last_joint_turn(main, monkeypatch, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")
    monkeypatch.setattr(main, "tool_height", lambda kind: None)
    arm = FakeArm("universal_robots_ur10e", STARTS["universal_robots_ur10e"])
    run_steps(make_app(main, arm, "universal_robots_ur10e"))
    moved = {next(j for j, (a, b) in enumerate(zip(t, STARTS["universal_robots_ur10e"])) if abs(a - b) > 1e-9)
             for t, _ in arm.moves[::2]}
    assert moved == {0, 5}
    assert sum("Leaving out" in line for line in lines(caplog)) == 4


def test_a_joint_at_its_limit_turns_the_other_way(main):
    start = list(STARTS["franka_panda"])
    start[6] = math.degrees(2.8473) - 1.0     # 1 degree inside joint 7's limit: only the way inward fits
    arm = FakeArm("franka_panda", start)
    run_steps(make_app(main, arm, "franka_panda"))
    first = arm.moves[0][0]
    assert first[6] == pytest.approx(start[6] - main.STEP_DEG)


def test_a_joint_too_far_off_is_reported(main, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")
    arm = FakeArm("kinova_gen3_6dof", STARTS["kinova_gen3_6dof"], off_deg=0.8)
    run_steps(make_app(main, arm, "kinova_gen3_6dof"))
    assert any("ended 0.80 degrees from its target" in line for line in lines(caplog))
    assert lines(caplog)[-1].startswith("Done: 0 of 6 joints answered")


def test_a_move_the_arm_refuses_ends_the_check(main, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")
    arm = FakeArm("universal_robots_ur5", STARTS["universal_robots_ur5"], answer=False)
    app = run_steps(make_app(main, arm, "universal_robots_ur5"))
    assert len(arm.moves) == 1 and len(app.finish_calls) == 1
    app.on_shutdown()
    assert len(arm.moves) == 1, "no move back after a refusal"
    assert any("didn't finish the move" in line for line in lines(caplog))


def test_a_franka_move_a_hair_short_goes_on_and_is_reported(main, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")

    class Compliant(FakeArm):
        def move_joints(self, joints, speed=0.5):
            super().move_joints(joints, speed)
            self.joints_deg = [v - 0.2 for v in self.joints_deg]
            return False

    arm = Compliant("franka_panda", STARTS["franka_panda"])
    app = run_steps(make_app(main, arm, "franka_panda"))
    assert len(arm.moves) == 14 and app.phase == "done"
    assert any("short of its target" in line for line in lines(caplog))
    assert all(off == pytest.approx(0.2) for off in app.results.values())


def test_a_franka_move_far_short_ends_the_check(main):
    arm = FakeArm("franka_panda", STARTS["franka_panda"], answer=False)
    app = run_steps(make_app(main, arm, "franka_panda"))
    assert len(arm.moves) == 1 and len(app.finish_calls) == 1
    app.on_shutdown()
    assert len(arm.moves) == 1


def test_the_fake_matches_the_real_adapters():
    import inspect

    from monorobot.hal.registry import get_adapter_class

    for slug in ("universal_robots_ur10e", "kinova_gen3_7dof", "franka_panda", "franka_fr3"):
        cls = get_adapter_class(slug)
        assert list(inspect.signature(FakeArm.move_joints).parameters) == \
            list(inspect.signature(cls.move_joints).parameters)
        assert hasattr(cls, "get_joint_positions")


def test_a_stop_by_the_user_reaches_the_sdk(main):
    from monorobot.hal.rpc_protocol import StoppedByUser

    arm = FakeArm("franka_fr3", STARTS["franka_fr3"], fail_at=3, error=StoppedByUser("not run: stopped by the user"))
    app = make_app(main, arm, "franka_fr3")
    with pytest.raises(StoppedByUser):
        run_steps(app)
    app.on_shutdown()
    assert len(arm.moves) == 3


def test_stopped_part_way_it_goes_back_to_its_start(main):
    arm = FakeArm("universal_robots_ur10e", STARTS["universal_robots_ur10e"])
    app = make_app(main, arm, "universal_robots_ur10e")
    run_ticks(app, 1)
    app.mover.join(5.0)
    assert arm.joints_deg != pytest.approx(STARTS["universal_robots_ur10e"])
    app.on_shutdown()
    assert arm.joints_deg == pytest.approx(STARTS["universal_robots_ur10e"])


def test_a_joint_outside_its_drivers_range_moves_nothing(main):
    start = list(STARTS["kinova_gen3_7dof"])
    start[2] = 179.5
    arm = FakeArm("kinova_gen3_7dof", start)
    app = make_app(main, arm, "kinova_gen3_7dof")
    with pytest.raises(RuntimeError, match="joint 3 is at 179.5 degrees"):
        app.setup()
    app.on_shutdown()
    assert arm.moves == []


def test_loop_never_waits_for_a_move(main):
    import time

    gate = threading.Event()

    class Slow(FakeArm):
        def move_joints(self, joints, speed=0.5):
            gate.wait(5.0)
            return super().move_joints(joints, speed)

    app = make_app(main, Slow("franka_panda", STARTS["franka_panda"]), "franka_panda")
    app.setup()
    t0 = time.monotonic()
    for _ in range(20):
        app.loop()
        app.tick += 1
    assert time.monotonic() - t0 < 1.0 and app.mover.busy
    gate.set()
    app.mover.join(5.0)


def test_refuses_an_arm_it_does_not_know(main):
    app = make_app(main, FakeArm("universal_robots_ur5", STARTS["universal_robots_ur5"]), "hf_so101_follower")
    with pytest.raises(RuntimeError, match="doesn't know this arm"):
        app.setup()


@pytest.mark.parametrize("slug", ["sim_universal_robots_ur5e", "sim_franka_fr3"])
def test_on_a_simulated_twin(main, slug, tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="joint-check")
    from monorobot.hal.registry import load_adapter

    arm = load_adapter(slug, isolate=False, robot_id=f"{slug}-1", state_dir=tmp_path / "sim", time_scale=20.0)
    assert arm.connect()
    try:
        start = [math.degrees(v) for v in arm.get_joint_positions()]
        app = run_steps(make_app(main, arm, slug))
        assert len(app.finish_calls) == 1
        assert [math.degrees(v) for v in arm.get_joint_positions()] == pytest.approx(start, abs=0.05)
        assert lines(caplog)[-1].startswith("Done: all ")
    finally:
        arm.disconnect()


def test_built_manifest(tmp_path):
    manifest, names = built_manifest(tmp_path)
    assert manifest["name"] == "joint-check"
    assert manifest["version"] == VERSION
    assert manifest["author"] == {"handle": "grand-wizard-create"}
    assert manifest["compat"]["robots"] == ROBOTS
    assert manifest["devices"] == {"required": [], "optional": []}
    assert sorted(names) == [".gitignore", "LICENSE", "NOTICE", "README.md", "main.py", "manifest.json",
                             "pyproject.toml", "robot.yaml"]
