import math
from pathlib import Path

from turtlebot3_multimodal.cbf_benchmark import default_scenarios, run_benchmark, simulate_scenario
from turtlebot3_multimodal.cbf_filter import (
    CBFConfig,
    CBFVelocityFilter,
    Obstacle2D,
    Pose2D,
    obstacles_from_lidar,
)
from turtlebot3_multimodal.commands import SafetyLimits
from turtlebot3_multimodal.executor import Velocity


def test_far_from_obstacles_passes_nominal_velocity_unchanged() -> None:
    cbf = CBFVelocityFilter()
    pose = Pose2D(0.0, 0.0, 0.0)
    nominal = Velocity(linear_x=0.20, angular_z=0.35)
    far_obstacles = [Obstacle2D(3.0, 2.0, 0.2), Obstacle2D(-2.5, -1.5, 0.3)]

    result = cbf.filter(pose, nominal, far_obstacles)

    assert not result.intervened
    assert result.feasible
    assert math.isclose(result.velocity.linear_x, nominal.linear_x, abs_tol=1e-9)
    assert math.isclose(result.velocity.angular_z, nominal.angular_z, abs_tol=1e-9)
    assert result.min_barrier > 0.0
    assert result.min_clearance_m > 1.0


def test_head_on_rollout_maintains_nonnegative_barrier_and_zero_collision() -> None:
    cfg = CBFConfig()
    cbf = CBFVelocityFilter(cfg)
    obstacles = [Obstacle2D(1.0, 0.0, 0.20)]
    pose = Pose2D(0.0, 0.0, 0.0)
    nominal = Velocity(linear_x=cfg.limits.max_linear_mps, angular_z=0.0)
    dt = 0.02

    intervened_any = False
    for _ in range(350):
        res = cbf.filter(pose, nominal, obstacles)
        intervened_any = intervened_any or res.intervened
        assert res.min_barrier >= -1e-6
        assert res.min_clearance_m > 0.0
        assert res.min_barrier_margin >= -1e-6
        pose = Pose2D(
            x=pose.x + res.velocity.linear_x * math.cos(pose.theta) * dt,
            y=pose.y + res.velocity.linear_x * math.sin(pose.theta) * dt,
            theta=pose.theta + res.velocity.angular_z * dt,
        )

    assert intervened_any


def test_velocity_bounds_are_strictly_respected_during_intervention() -> None:
    limits = SafetyLimits(max_linear_mps=0.22, max_angular_rps=1.5)
    cbf = CBFVelocityFilter(CBFConfig(limits=limits))
    pose = Pose2D(0.0, 0.0, 0.0)
    obstacles = [
        Obstacle2D(0.45, 0.06, 0.15),
        Obstacle2D(0.45, -0.35, 0.15),
    ]

    for nominal in (
        Velocity(linear_x=0.22, angular_z=0.0),
        Velocity(linear_x=1.0, angular_z=3.0),
        Velocity(linear_x=-0.5, angular_z=-2.5),
    ):
        res = cbf.filter(pose, nominal, obstacles)
        assert -limits.max_linear_mps - 1e-9 <= res.velocity.linear_x <= limits.max_linear_mps + 1e-9
        assert -limits.max_angular_rps - 1e-9 <= res.velocity.angular_z <= limits.max_angular_rps + 1e-9


def test_obstacles_from_lidar_transforms_valid_returns() -> None:
    pose = Pose2D(1.0, 2.0, math.pi / 2.0)
    scan = [
        (0.0, 1.0),
        (-math.pi / 2.0, 0.5),
        (0.2, float("inf")),
        (0.4, 5.0),
        (0.5, -0.1),
    ]
    obstacles = obstacles_from_lidar(pose, scan, obstacle_radius=0.05, max_range=3.5)

    assert len(obstacles) == 2
    assert math.isclose(obstacles[0].x, 1.0, abs_tol=1e-9)
    assert math.isclose(obstacles[0].y, 3.0, abs_tol=1e-9)
    assert math.isclose(obstacles[1].x, 1.5, abs_tol=1e-9)
    assert math.isclose(obstacles[1].y, 2.0, abs_tol=1e-9)


def test_cbf_benchmark_achieves_zero_collisions_and_exports_artifacts(tmp_path: Path) -> None:
    for scenario in default_scenarios():
        trace = simulate_scenario(scenario, method="schema_cbf")
        assert not trace.metrics.collided
        assert trace.metrics.min_clearance_m > 0.0
        assert trace.metrics.far_field_preservation_pct == 100.0

    output = run_benchmark(tmp_path)
    assert Path(output["metrics_csv"]).is_file()
    assert Path(output["figure"]).is_file()
