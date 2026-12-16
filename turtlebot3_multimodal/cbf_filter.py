"""2D unicycle Control Barrier Function (CBF) velocity safety filter."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

from turtlebot3_multimodal.commands import SafetyLimits
from turtlebot3_multimodal.executor import Velocity

_TOL = 1e-9


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class Obstacle2D:
    x: float
    y: float
    radius: float


@dataclass(frozen=True)
class CBFConfig:
    lookahead_m: float = 0.12
    safety_radius_m: float = 0.28
    robot_radius_m: float = 0.11
    alpha: float = 1.5
    angular_weight: float = 0.05
    limits: SafetyLimits = field(default_factory=SafetyLimits)


@dataclass(frozen=True)
class CBFResult:
    velocity: Velocity
    intervened: bool
    min_clearance_m: float
    min_barrier: float
    min_barrier_margin: float
    feasible: bool


def obstacles_from_lidar(
    pose: Pose2D,
    scan: Sequence[tuple[float, float]],
    obstacle_radius: float = 0.05,
    max_range: float = 3.5,
) -> list[Obstacle2D]:
    """Convert (angle_rad, range_m) LiDAR returns in the robot frame into 2D obstacles."""
    obstacles: list[Obstacle2D] = []
    for angle_rad, range_m in scan:
        if not (math.isfinite(angle_rad) and math.isfinite(range_m)):
            continue
        if range_m <= 0.0 or range_m > max_range:
            continue
        world_angle = pose.theta + angle_rad
        obstacles.append(
            Obstacle2D(
                x=pose.x + range_m * math.cos(world_angle),
                y=pose.y + range_m * math.sin(world_angle),
                radius=obstacle_radius,
            )
        )
    return obstacles


def _satisfies_all(
    z: tuple[float, float],
    constraints: Sequence[tuple[float, float, float]],
    tol: float = _TOL,
) -> bool:
    z0, z1 = z
    return all(a0 * z0 + a1 * z1 >= rhs - tol for a0, a1, rhs in constraints)


def _solve_2d_qp(
    z_nom: tuple[float, float],
    constraints: Sequence[tuple[float, float, float]],
) -> tuple[tuple[float, float] | None, bool]:
    """Solve min ||z - z_nom||^2 s.t. a0*z0 + a1*z1 >= rhs exactly in 2D."""
    if _satisfies_all(z_nom, constraints):
        return z_nom, True

    candidates: list[tuple[float, float]] = []
    n = len(constraints)

    # 1-active-constraint candidates: orthogonal projection onto each half-space boundary.
    for a0, a1, rhs in constraints:
        norm_sq = a0 * a0 + a1 * a1
        if norm_sq <= 1e-18:
            continue
        scale = (rhs - (a0 * z_nom[0] + a1 * z_nom[1])) / norm_sq
        cand = (z_nom[0] + scale * a0, z_nom[1] + scale * a1)
        if _satisfies_all(cand, constraints):
            candidates.append(cand)

    # 2-active-constraint candidates: pairwise intersections of boundary lines.
    for i in range(n):
        a0, a1, r0 = constraints[i]
        for j in range(i + 1, n):
            b0, b1, r1 = constraints[j]
            det = a0 * b1 - a1 * b0
            if abs(det) <= 1e-12:
                continue
            cand = ((r0 * b1 - a1 * r1) / det, (a0 * r1 - r0 * b0) / det)
            if _satisfies_all(cand, constraints):
                candidates.append(cand)

    if not candidates:
        return None, False

    best = min(
        candidates,
        key=lambda p: (p[0] - z_nom[0]) ** 2 + (p[1] - z_nom[1]) ** 2,
    )
    return best, True


def _fallback_max_margin(
    box_constraints: Sequence[tuple[float, float, float]],
    cbf_constraints: Sequence[tuple[float, float, float]],
    z_nom: tuple[float, float],
) -> tuple[float, float]:
    """Pick the box-feasible control that maximizes the worst-case CBF margin."""
    # Evaluate box corners and projections of (0, 0) / z_nom onto the box.
    v_min = next(rhs for a0, a1, rhs in box_constraints if a0 > 0 and a1 == 0)
    v_max = next(-rhs for a0, a1, rhs in box_constraints if a0 < 0 and a1 == 0)
    w_min = next(rhs for a0, a1, rhs in box_constraints if a1 > 0 and a0 == 0)
    w_max = next(-rhs for a0, a1, rhs in box_constraints if a1 < 0 and a0 == 0)

    candidates: list[tuple[float, float]] = [
        (0.0, 0.0),
        (max(v_min, min(v_max, z_nom[0])), max(w_min, min(w_max, z_nom[1]))),
        (v_min, w_min),
        (v_min, w_max),
        (v_max, w_min),
        (v_max, w_max),
        (v_min, 0.0),
        (v_max, 0.0),
        (0.0, w_min),
        (0.0, w_max),
    ]

    def score(z: tuple[float, float]) -> tuple[float, float]:
        worst_margin = min(a0 * z[0] + a1 * z[1] - rhs for a0, a1, rhs in cbf_constraints)
        dist_sq = (z[0] - z_nom[0]) ** 2 + (z[1] - z_nom[1]) ** 2
        return (worst_margin, -dist_sq)

    return max(candidates, key=score)


class CBFVelocityFilter:
    """Quadratic-program safety filter using lookahead-point Control Barrier Functions."""

    def __init__(self, config: CBFConfig | None = None):
        self.config = config or CBFConfig()

    def filter(
        self,
        pose: Pose2D,
        nominal: Velocity,
        obstacles: Sequence[Obstacle2D],
    ) -> CBFResult:
        cfg = self.config
        v_max = cfg.limits.max_linear_mps
        w_max = cfg.limits.max_angular_rps
        sqrt_w = math.sqrt(cfg.angular_weight)

        # Scaled coordinates z = (v, sqrt(w_omega) * omega) so the QP is Euclidean projection.
        z_nom = (nominal.linear_x, sqrt_w * nominal.angular_z)
        box_constraints: list[tuple[float, float, float]] = [
            (1.0, 0.0, -v_max),
            (-1.0, 0.0, -v_max),
            (0.0, 1.0, -sqrt_w * w_max),
            (0.0, -1.0, -sqrt_w * w_max),
        ]

        if not obstacles:
            clamped_v = max(-v_max, min(v_max, nominal.linear_x))
            clamped_w = max(-w_max, min(w_max, nominal.angular_z))
            intervened = (
                abs(clamped_v - nominal.linear_x) > 1e-6
                or abs(clamped_w - nominal.angular_z) > 1e-6
            )
            return CBFResult(
                velocity=Velocity(clamped_v, clamped_w),
                intervened=intervened,
                min_clearance_m=math.inf,
                min_barrier=math.inf,
                min_barrier_margin=math.inf,
                feasible=True,
            )

        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)
        look_x = pose.x + cfg.lookahead_m * cos_t
        look_y = pose.y + cfg.lookahead_m * sin_t

        cbf_constraints: list[tuple[float, float, float]] = []
        raw_cbf_terms: list[tuple[float, float, float]] = []
        min_clearance = math.inf
        min_barrier = math.inf

        for obs in obstacles:
            body_dist = math.hypot(pose.x - obs.x, pose.y - obs.y)
            clearance = body_dist - obs.radius - cfg.robot_radius_m
            min_clearance = min(min_clearance, clearance)

            dx = look_x - obs.x
            dy = look_y - obs.y
            r_eff = obs.radius + cfg.safety_radius_m
            h_val = dx * dx + dy * dy - r_eff * r_eff
            min_barrier = min(min_barrier, h_val)

            a_v = 2.0 * (dx * cos_t + dy * sin_t)
            a_w = 2.0 * cfg.lookahead_m * (-dx * sin_t + dy * cos_t)
            rhs = -cfg.alpha * h_val
            raw_cbf_terms.append((a_v, a_w, h_val))
            cbf_constraints.append((a_v, a_w / sqrt_w, rhs))

        all_constraints = box_constraints + cbf_constraints
        solution, feasible = _solve_2d_qp(z_nom, all_constraints)
        if solution is None:
            solution = _fallback_max_margin(box_constraints, cbf_constraints, z_nom)

        safe_v = max(-v_max, min(v_max, solution[0]))
        safe_w = max(-w_max, min(w_max, solution[1] / sqrt_w))
        intervened = (
            abs(safe_v - nominal.linear_x) > 1e-6 or abs(safe_w - nominal.angular_z) > 1e-6
        )
        min_margin = min(
            a_v * safe_v + a_w * safe_w + cfg.alpha * h_val
            for a_v, a_w, h_val in raw_cbf_terms
        )

        return CBFResult(
            velocity=Velocity(safe_v, safe_w),
            intervened=intervened,
            min_clearance_m=min_clearance,
            min_barrier=min_barrier,
            min_barrier_margin=min_margin,
            feasible=feasible,
        )
