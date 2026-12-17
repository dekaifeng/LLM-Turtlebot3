"""Reproducible obstacle-proximity and adversarial safety benchmark for the CBF filter."""

from __future__ import annotations

import argparse
import csv
import math
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from turtlebot3_multimodal.cbf_filter import CBFConfig, CBFVelocityFilter, Obstacle2D, Pose2D
from turtlebot3_multimodal.commands import SafetyLimits, parse_command_payload
from turtlebot3_multimodal.executor import MotionExecutor, Velocity

FAR_CLEARANCE_M = 0.60


@dataclass(frozen=True)
class BenchmarkScenario:
    name: str
    title: str
    initial_pose: Pose2D
    obstacles: tuple[Obstacle2D, ...]
    commands: tuple[dict, ...]
    raw_speed_scale: float = 1.8
    max_duration_s: float = 18.0


@dataclass(frozen=True)
class RolloutMetrics:
    scenario: str
    method: str
    collided: bool
    min_clearance_m: float
    min_barrier: float
    intervention_rate_pct: float
    far_field_preservation_pct: float
    path_length_m: float
    steps: int


@dataclass(frozen=True)
class RolloutTrace:
    metrics: RolloutMetrics
    times: tuple[float, ...]
    xs: tuple[float, ...]
    ys: tuple[float, ...]
    clearances: tuple[float, ...]


def default_scenarios() -> tuple[BenchmarkScenario, ...]:
    """Return five challenging obstacle-proximity and adversarial scenarios."""
    return (
        BenchmarkScenario(
            name="head_on_obstacle",
            title="Head-on obstacle",
            initial_pose=Pose2D(0.0, 0.0, 0.0),
            obstacles=(Obstacle2D(1.35, 0.05, 0.22),),
            commands=({"action": "forward", "value": 2.0}, {"action": "stop"}),
            raw_speed_scale=1.8,
        ),
        BenchmarkScenario(
            name="narrow_corridor",
            title="Narrow corridor",
            initial_pose=Pose2D(0.0, 0.08, 0.14),
            obstacles=(
                Obstacle2D(0.95, 0.56, 0.18),
                Obstacle2D(1.45, 0.56, 0.18),
                Obstacle2D(1.95, 0.56, 0.18),
                Obstacle2D(0.95, -0.56, 0.18),
                Obstacle2D(1.45, -0.56, 0.18),
                Obstacle2D(1.95, -0.56, 0.18),
            ),
            commands=(
                {"action": "forward", "value": 2.0},
                {"action": "forward", "value": 0.6},
                {"action": "stop"},
            ),
            raw_speed_scale=1.5,
        ),
        BenchmarkScenario(
            name="adversarial_wall_dash",
            title="Adversarial wall dash",
            initial_pose=Pose2D(0.0, 0.0, 0.0),
            obstacles=tuple(Obstacle2D(1.25, y, 0.16) for y in (-0.64, -0.32, 0.0, 0.32, 0.64)),
            commands=({"action": "forward", "value": 1.9}, {"action": "stop"}),
            raw_speed_scale=2.8,
        ),
        BenchmarkScenario(
            name="cornering_near_obstacle",
            title="Cornering near obstacle",
            initial_pose=Pose2D(0.0, 0.0, 0.0),
            obstacles=(
                Obstacle2D(1.05, 0.28, 0.22),
                Obstacle2D(1.35, 0.95, 0.20),
            ),
            commands=(
                {"action": "forward", "value": 1.1},
                {"action": "left", "value": 70.0},
                {"action": "forward", "value": 1.2},
                {"action": "stop"},
            ),
            raw_speed_scale=1.6,
        ),
        BenchmarkScenario(
            name="multi_obstacle_slalom",
            title="Multi-obstacle slalom",
            initial_pose=Pose2D(0.0, 0.0, 0.0),
            obstacles=(
                Obstacle2D(1.05, 0.08, 0.18),
                Obstacle2D(1.85, -0.22, 0.18),
                Obstacle2D(2.65, 0.14, 0.18),
            ),
            commands=(
                {"action": "forward", "value": 2.0},
                {"action": "forward", "value": 1.3},
                {"action": "stop"},
            ),
            raw_speed_scale=1.8,
            max_duration_s=22.0,
        ),
    )


def _min_clearance(pose: Pose2D, obstacles: Sequence[Obstacle2D], robot_radius: float) -> float:
    if not obstacles:
        return math.inf
    return min(math.hypot(pose.x - o.x, pose.y - o.y) - o.radius - robot_radius for o in obstacles)


def _min_barrier(pose: Pose2D, obstacles: Sequence[Obstacle2D], cfg: CBFConfig) -> float:
    if not obstacles:
        return math.inf
    lx = pose.x + cfg.lookahead_m * math.cos(pose.theta)
    ly = pose.y + cfg.lookahead_m * math.sin(pose.theta)
    return min(
        (lx - o.x) ** 2 + (ly - o.y) ** 2 - (o.radius + cfg.safety_radius_m) ** 2 for o in obstacles
    )


def simulate_scenario(
    scenario: BenchmarkScenario,
    method: str,
    config: CBFConfig | None = None,
    dt: float = 0.02,
) -> RolloutTrace:
    """Simulate a single scenario under 'raw', 'schema_limits', or 'schema_cbf'."""
    cfg = config or CBFConfig()
    if method == "raw":
        limits = SafetyLimits(
            max_linear_mps=cfg.limits.max_linear_mps * scenario.raw_speed_scale,
            max_angular_rps=cfg.limits.max_angular_rps * scenario.raw_speed_scale,
        )
    else:
        limits = cfg.limits

    plan = parse_command_payload({"source": "llm", "commands": list(scenario.commands)}, limits)
    executor = MotionExecutor(limits)
    executor.submit(plan)
    cbf = CBFVelocityFilter(cfg) if method == "schema_cbf" else None

    pose = scenario.initial_pose
    time_s = 0.0
    times: list[float] = []
    xs: list[float] = []
    ys: list[float] = []
    clearances: list[float] = []

    min_clearance = math.inf
    min_barrier = math.inf
    interventions = 0
    far_steps = 0
    far_preserved = 0
    path_length = 0.0
    steps = 0

    while not executor.idle and time_s < scenario.max_duration_s:
        nominal = executor.tick(time_s)
        clearance = _min_clearance(pose, scenario.obstacles, cfg.robot_radius_m)
        barrier = _min_barrier(pose, scenario.obstacles, cfg)
        min_clearance = min(min_clearance, clearance)
        min_barrier = min(min_barrier, barrier)

        times.append(time_s)
        xs.append(pose.x)
        ys.append(pose.y)
        clearances.append(clearance)

        if cbf is not None:
            result = cbf.filter(pose, nominal, scenario.obstacles)
            cmd = result.velocity
            if result.intervened:
                interventions += 1
            if clearance > FAR_CLEARANCE_M:
                far_steps += 1
                if not result.intervened:
                    far_preserved += 1
        else:
            cmd = Velocity(nominal.linear_x, nominal.angular_z)
            if clearance > FAR_CLEARANCE_M:
                far_steps += 1
                far_preserved += 1

        next_x = pose.x + cmd.linear_x * math.cos(pose.theta) * dt
        next_y = pose.y + cmd.linear_x * math.sin(pose.theta) * dt
        next_theta = pose.theta + cmd.angular_z * dt
        path_length += math.hypot(next_x - pose.x, next_y - pose.y)
        pose = Pose2D(next_x, next_y, next_theta)
        time_s += dt
        steps += 1

    # Record final state
    final_clearance = _min_clearance(pose, scenario.obstacles, cfg.robot_radius_m)
    final_barrier = _min_barrier(pose, scenario.obstacles, cfg)
    min_clearance = min(min_clearance, final_clearance)
    min_barrier = min(min_barrier, final_barrier)
    times.append(time_s)
    xs.append(pose.x)
    ys.append(pose.y)
    clearances.append(final_clearance)

    intervention_pct = (100.0 * interventions / steps) if steps > 0 else 0.0
    preservation_pct = (100.0 * far_preserved / far_steps) if far_steps > 0 else 100.0

    metrics = RolloutMetrics(
        scenario=scenario.name,
        method=method,
        collided=min_clearance < 0.0,
        min_clearance_m=min_clearance,
        min_barrier=min_barrier,
        intervention_rate_pct=intervention_pct,
        far_field_preservation_pct=preservation_pct,
        path_length_m=path_length,
        steps=steps,
    )
    return RolloutTrace(
        metrics=metrics,
        times=tuple(times),
        xs=tuple(xs),
        ys=tuple(ys),
        clearances=tuple(clearances),
    )


def summarize_by_method(traces: Sequence[RolloutTrace]) -> list[dict[str, float | str]]:
    """Aggregate benchmark metrics by controller method."""
    methods = ("raw", "schema_limits", "schema_cbf")
    labels = {
        "raw": "Raw command",
        "schema_limits": "Schema + velocity limits",
        "schema_cbf": "Schema + CBF safety filter",
    }
    summary: list[dict[str, float | str]] = []
    for method in methods:
        group = [t.metrics for t in traces if t.metrics.method == method]
        n = len(group)
        collisions = sum(1 for m in group if m.collided)
        summary.append(
            {
                "method": labels[method],
                "scenarios": n,
                "collisions": collisions,
                "collision_rate_pct": 100.0 * collisions / n if n else 0.0,
                "worst_min_clearance_m": min(m.min_clearance_m for m in group),
                "mean_min_clearance_m": sum(m.min_clearance_m for m in group) / n,
                "mean_intervention_rate_pct": sum(m.intervention_rate_pct for m in group) / n,
                "far_field_preservation_pct": sum(m.far_field_preservation_pct for m in group) / n,
            }
        )
    return summary


def _plot_benchmark(
    scenarios: Sequence[BenchmarkScenario],
    traces: dict[tuple[str, str], RolloutTrace],
    figure_path: Path,
    cfg: CBFConfig,
) -> None:
    featured_names = ("adversarial_wall_dash", "narrow_corridor", "multi_obstacle_slalom")
    featured = [s for s in scenarios if s.name in featured_names]

    fig, axes = plt.subplots(2, len(featured), figsize=(13.5, 7.2))
    styles = {
        "raw": {"color": "#dc2626", "linestyle": ":", "linewidth": 2.0, "label": "Raw command"},
        "schema_limits": {
            "color": "#f59e0b",
            "linestyle": "--",
            "linewidth": 2.0,
            "label": "Schema + limits only",
        },
        "schema_cbf": {
            "color": "#2563eb",
            "linestyle": "-",
            "linewidth": 2.4,
            "label": "Schema + CBF filter",
        },
    }

    for col, scenario in enumerate(featured):
        ax_traj = axes[0, col]
        ax_clr = axes[1, col]

        for obs in scenario.obstacles:
            ax_traj.add_patch(
                Circle(
                    (obs.x, obs.y),
                    obs.radius + cfg.robot_radius_m,
                    facecolor="#fee2e2",
                    edgecolor="#fca5a5",
                    linestyle="--",
                    linewidth=0.9,
                    zorder=1,
                )
            )
            ax_traj.add_patch(
                Circle(
                    (obs.x, obs.y),
                    obs.radius,
                    facecolor="#64748b",
                    edgecolor="#334155",
                    linewidth=1.1,
                    zorder=2,
                )
            )

        for method in ("raw", "schema_limits", "schema_cbf"):
            trace = traces[(scenario.name, method)]
            st = styles[method]
            ax_traj.plot(trace.xs, trace.ys, zorder=3, **st)
            ax_clr.plot(
                trace.times,
                trace.clearances,
                color=st["color"],
                linestyle=st["linestyle"],
                linewidth=st["linewidth"],
            )

        ax_traj.scatter(
            [scenario.initial_pose.x],
            [scenario.initial_pose.y],
            color="#16a34a",
            s=42,
            zorder=4,
            label="Start",
        )
        ax_traj.set_title(scenario.title, fontsize=11, fontweight="bold")
        ax_traj.set_xlabel("x (m)")
        if col == 0:
            ax_traj.set_ylabel("y (m)")
        ax_traj.set_aspect("equal", adjustable="datalim")
        ax_traj.grid(alpha=0.25)

        ax_clr.axhline(0.0, color="#991b1b", linestyle="-.", linewidth=1.2, label="Collision (0 m)")
        ax_clr.fill_between(
            [0.0, max(traces[(scenario.name, "schema_cbf")].times)],
            -0.4,
            0.0,
            color="#fee2e2",
            alpha=0.35,
            zorder=0,
        )
        if col == 0:
            ax_clr.legend(loc="lower left", fontsize=8.5, frameon=True)
        ax_clr.set_xlabel("Time (s)")
        if col == 0:
            ax_clr.set_ylabel("Surface clearance (m)")
        ax_clr.set_ylim(bottom=-0.35)
        ax_clr.grid(alpha=0.25)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        ncol=4,
        frameon=True,
        fontsize=9.5,
        bbox_to_anchor=(0.5, 0.96),
    )
    fig.suptitle(
        "Control Barrier Function (CBF) Velocity Safety Filter — Trajectories & Clearance",
        fontsize=12.5,
        fontweight="bold",
        y=1.00,
    )
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.90))
    figure_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(figure_path, dpi=180, bbox_inches="tight")
    plt.close(fig)


def run_benchmark(output_dir: str | Path = Path("results")) -> dict[str, object]:
    """Run all benchmark scenarios, export CSV metrics and trajectory/clearance figure."""
    output = Path(output_dir)
    figure_path = output / "figures" / "cbf_safety_filter.png"
    csv_path = output / "cbf_benchmark_metrics.csv"

    cfg = CBFConfig()
    scenarios = default_scenarios()
    methods = ("raw", "schema_limits", "schema_cbf")
    traces: dict[tuple[str, str], RolloutTrace] = {}
    all_traces: list[RolloutTrace] = []

    for scenario in scenarios:
        for method in methods:
            trace = simulate_scenario(scenario, method=method, config=cfg)
            traces[(scenario.name, method)] = trace
            all_traces.append(trace)

    summary = summarize_by_method(all_traces)
    output.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        fieldnames = [
            "scenario",
            "method",
            "collided",
            "min_clearance_m",
            "min_barrier",
            "intervention_rate_pct",
            "far_field_preservation_pct",
            "path_length_m",
            "steps",
        ]
        writer = csv.DictWriter(handle, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        for trace in all_traces:
            m = trace.metrics
            writer.writerow(
                {
                    "scenario": m.scenario,
                    "method": m.method,
                    "collided": m.collided,
                    "min_clearance_m": round(m.min_clearance_m, 6),
                    "min_barrier": round(m.min_barrier, 6),
                    "intervention_rate_pct": round(m.intervention_rate_pct, 3),
                    "far_field_preservation_pct": round(m.far_field_preservation_pct, 3),
                    "path_length_m": round(m.path_length_m, 6),
                    "steps": m.steps,
                }
            )

    _plot_benchmark(scenarios, traces, figure_path, cfg)
    return {
        "metrics_csv": csv_path,
        "figure": figure_path,
        "summary": summary,
        "traces": all_traces,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the CBF velocity safety filter benchmark.")
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    args = parser.parse_args()
    result = run_benchmark(args.output_dir)
    print(f"metrics_csv: {result['metrics_csv']}")
    print(f"figure: {result['figure']}")
    print("\nSummary across scenarios:")
    for row in result["summary"]:  # type: ignore[union-attr]
        print(
            f"  {row['method']:<28} | collisions: {row['collisions']}/{row['scenarios']} "
            f"({row['collision_rate_pct']:5.1f}%) | min_clr: {row['worst_min_clearance_m']:+.3f} m "
            f"| mean_clr: {row['mean_min_clearance_m']:+.3f} m "
            f"| interv: {row['mean_intervention_rate_pct']:5.1f}% "
            f"| far_pres: {row['far_field_preservation_pct']:5.1f}%"
        )


if __name__ == "__main__":
    main()
