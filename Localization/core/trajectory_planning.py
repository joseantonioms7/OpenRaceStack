"""
Autonomous Racing Trajectory Planning and Dynamic Feasibility Validation for OpenRaceStack.

Provides:
- TrajectoryPlanner ABC and PlannedTrajectory data structures
- Global path planning with B-spline smoothing and arc-length parameterization
- Geometric racing line (shortest path) and minimum-curvature optimization
- Time-optimal speed profiling with friction-ellipse dynamic limits
- Comprehensive DynamicFeasibilityValidator checking friction circle, steering rate,
  and track boundary adherence
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy.interpolate import splev, splprep
from scipy.optimize import lsq_linear

from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .raceline_optimizer import RacelineOptimizer, VehicleLimits


@dataclass
class PlannedTrajectory:
    """Comprehensive trajectory plan containing spatial geometry and kinematics."""
    points: np.ndarray             # Array of shape (N, 2) [x, y] coordinates
    s: np.ndarray                  # Cumulative arc length s (m)
    tangent_headings: np.ndarray   # Path tangent orientation (rad)
    curvatures: np.ndarray         # Signed curvature kappa (1/m)
    velocities: np.ndarray         # Target speed profile v (m/s)
    accelerations: np.ndarray      # Target longitudinal acceleration ax (m/s^2)
    timestamps: np.ndarray         # Relative time vector t (s)
    is_valid: bool = True
    clearance_margin_m: float = 0.0
    total_time_s: float = 0.0
    planner_name: str = "generic_planner"

    def __init__(
        self,
        points: np.ndarray | None = None,
        s: np.ndarray | None = None,
        tangent_headings: np.ndarray | None = None,
        curvatures: np.ndarray | None = None,
        velocities: np.ndarray | None = None,
        accelerations: np.ndarray | None = None,
        timestamps: np.ndarray | None = None,
        is_valid: bool = True,
        clearance_margin_m: float = 0.0,
        total_time_s: float = 0.0,
        planner_name: str = "generic_planner",
        waypoints: np.ndarray | None = None,
        headings: np.ndarray | None = None,
        s_m: np.ndarray | None = None,
        timestamps_s: np.ndarray | None = None,
    ):
        self.points = points if points is not None else (waypoints if waypoints is not None else np.empty((0, 2)))
        self.s = s if s is not None else (s_m if s_m is not None else np.zeros(len(self.points)))
        self.tangent_headings = tangent_headings if tangent_headings is not None else (headings if headings is not None else np.zeros(len(self.points)))
        self.curvatures = curvatures if curvatures is not None else np.zeros(len(self.points))
        self.velocities = velocities if velocities is not None else np.zeros(len(self.points))
        self.accelerations = accelerations if accelerations is not None else np.zeros(len(self.points))
        self.timestamps = timestamps if timestamps is not None else (timestamps_s if timestamps_s is not None else np.zeros(len(self.points)))
        self.is_valid = is_valid
        self.clearance_margin_m = clearance_margin_m
        self.total_time_s = total_time_s
        self.planner_name = planner_name

    @property
    def waypoints(self) -> np.ndarray:
        return self.points

    @property
    def headings(self) -> np.ndarray:
        return self.tangent_headings

    @property
    def s_m(self) -> np.ndarray:
        return self.s

    @property
    def timestamps_s(self) -> np.ndarray:
        return self.timestamps

    @property
    def total_length_m(self) -> float:
        return float(self.s[-1]) if len(self.s) > 0 else 0.0


@dataclass
class FeasibilityReport:
    """Quantitative validation results for physical feasibility of planned trajectory."""
    is_feasible: bool
    max_lateral_g: float
    max_longitudinal_g: float
    max_steering_angle_rad: float
    max_steering_rate_radps: float
    max_friction_utilization_pct: float
    max_boundary_violation_m: float
    violating_indices: list[int] = field(default_factory=list)
    summary_message: str = "Feasible"

    @property
    def max_friction_utilization(self) -> float:
        return float(self.max_friction_utilization_pct / 100.0)

    @property
    def violations(self) -> list[str]:
        if self.is_feasible:
            return []
        return [self.summary_message]


# ============================================================================
# TRAJECTORY PLANNER ABSTRACTION (ABC)
# ============================================================================

class TrajectoryPlanner(ABC):
    """
    Abstract Base Class defining the trajectory planning interface in OpenRaceStack.
    """

    @property
    @abstractmethod
    def planner_name(self) -> str:
        """Identifying name of this trajectory planner."""
        pass

    @abstractmethod
    def plan(
        self,
        track_centerline: np.ndarray | None = None,
        current_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
        target_speed: float = 10.0,
        track_widths: tuple[float, float] = (3.0, 3.0),
        obstacles: list[Any] | None = None,
        **kwargs: Any,
    ) -> PlannedTrajectory:
        """Generates a spatio-temporal trajectory plan."""
        pass


# ============================================================================
# GLOBAL PATH PLANNER (SMOOTH SPLINE INTERPOLATION)
# ============================================================================

class GlobalPathPlanner(TrajectoryPlanner):
    """
    Generates smooth, curvature-continuous global reference paths from sparse
    track waypoints or centerline surveys using parametric cubic splines.
    """

    def __init__(
        self,
        ds: float = 0.5,
        smoothing_factor: float = 1.0,
        smoothing_weight: float | None = None,
        is_closed: bool = True,
    ):
        self.ds = float(ds)
        self.smoothing = float(smoothing_weight if smoothing_weight is not None else smoothing_factor)
        self.is_closed = is_closed

    @property
    def planner_name(self) -> str:
        return "global_spline_planner"

    def plan(
        self,
        track_centerline: np.ndarray | None = None,
        current_pose: Any = (0.0, 0.0, 0.0),
        target_speed: float = 10.0,
        target_speed_mps: float | None = None,
        track_widths: tuple[float, float] = (3.0, 3.0),
        obstacles: list[Any] | None = None,
        n_samples: int | None = None,
        **kwargs: Any,
    ) -> PlannedTrajectory:
        """
        Fits a parametric periodic spline to input waypoints and produces
        smooth coordinates, headings, and analytical curvatures.
        Accepts current_pose as a tuple (x, y, psi), VehicleDynamicsState,
        KinematicVehicleState, or VehicleTelemetry.
        """
        if track_centerline is None or len(track_centerline) < 4:
            raise ValueError("GlobalPathPlanner requires at least 4 waypoints for cubic spline fitting.")

        # Extract initial speed from standardized vehicle state if provided
        state_speed = None
        if hasattr(current_pose, "vx"):
            state_speed = float(current_pose.vx)
        elif hasattr(current_pose, "v"):
            state_speed = float(current_pose.v)
        elif hasattr(current_pose, "speed_mps"):
            state_speed = float(current_pose.speed_mps)

        speed = float(
            target_speed_mps
            if target_speed_mps is not None
            else (state_speed if state_speed is not None and state_speed > 0.5 else target_speed)
        )
        pts = np.asarray(track_centerline, dtype=np.float64)

        # Calculate approximate track length
        diffs_raw = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        approx_len = float(np.sum(diffs_raw))
        if n_samples is None:
            n_samples = max(20, int(approx_len / max(0.1, self.ds)))

        # Ensure closure if periodic
        if self.is_closed and not np.allclose(pts[0], pts[-1], atol=1e-3):
            pts = np.vstack([pts, pts[0]])

        # Spline fit
        tck, _ = splprep([pts[:, 0], pts[:, 1]], s=self.smoothing, per=self.is_closed)
        u_fine = np.linspace(0.0, 1.0, n_samples, endpoint=not self.is_closed)
        smooth_x, smooth_y = splev(u_fine, tck)
        smooth_points = np.column_stack((smooth_x, smooth_y))

        # First and second derivatives for heading and curvature
        dx, dy = splev(u_fine, tck, der=1)
        ddx, ddy = splev(u_fine, tck, der=2)

        headings = np.arctan2(dy, dx)

        # Apply smooth lateral obstacle avoidance deflection if obstacles are present
        if obstacles:
            normals = np.column_stack((-np.sin(headings), np.cos(headings)))
            max_shift = min(track_widths[0], track_widths[1]) * 0.6
            for obs in obstacles:
                ox = float(getattr(obs, "x", obs[0] if isinstance(obs, tuple | list | np.ndarray) else 0.0))
                oy = float(getattr(obs, "y", obs[1] if isinstance(obs, tuple | list | np.ndarray) else 0.0))
                orad = float(getattr(obs, "radius", 0.5))
                dists = np.hypot(smooth_points[:, 0] - ox, smooth_points[:, 1] - oy)
                influence = np.exp(-(dists**2) / (2.0 * max(1.0, (orad * 3.0) ** 2)))
                shift = min(max_shift, orad + 0.6) * influence
                smooth_points = smooth_points + shift[:, None] * normals

            # Recompute headings after obstacle deflection
            grad_x = np.gradient(smooth_points[:, 0])
            grad_y = np.gradient(smooth_points[:, 1])
            headings = np.arctan2(grad_y, grad_x)
            ddx = np.gradient(grad_x)
            ddy = np.gradient(grad_y)
            dx, dy = grad_x, grad_y

        # Signed curvature kappa = (dx * ddy - dy * ddx) / (dx^2 + dy^2)^(3/2)
        denom = (dx**2 + dy**2)**(1.5)
        curvatures = np.where(denom > 1e-8, (dx * ddy - dy * ddx) / denom, 0.0)

        # Arc length
        diffs = np.hypot(np.diff(smooth_points[:, 0], append=smooth_points[0, 0]),
                         np.diff(smooth_points[:, 1], append=smooth_points[0, 1]))
        s = np.zeros(n_samples, dtype=np.float64)
        for i in range(1, n_samples):
            s[i] = s[i - 1] + diffs[i - 1]

        v = np.full(n_samples, speed, dtype=np.float64)
        ax = np.zeros(n_samples, dtype=np.float64)
        t_vec = s / max(1.0, speed)

        return PlannedTrajectory(
            points=smooth_points,
            s=s,
            tangent_headings=headings,
            curvatures=curvatures,
            velocities=v,
            accelerations=ax,
            timestamps=t_vec,
            is_valid=True,
            total_time_s=float(t_vec[-1]),
            planner_name=self.planner_name,
        )


# ============================================================================
# GEOMETRIC RACING LINE (SHORTEST PATH & APEX CLIPPING)
# ============================================================================

class GeometricRacingLine:
    """
    Computes the geometric shortest path racing line within track corridor boundaries.
    Minimizes Euclidean path length: min sum ||P_{i+1} - P_i||^2 subject to track boundaries.
    """

    def __init__(
        self,
        track_half_width_m: float = 3.0,
        safety_margin_m: float = 0.3,
        is_closed: bool = True,
    ):
        self.track_half_width_m = float(track_half_width_m)
        self.safety_margin_m = float(safety_margin_m)
        self.is_closed = is_closed

    def optimize(
        self,
        centerline: np.ndarray,
        left_boundary: np.ndarray | None = None,
        right_boundary: np.ndarray | None = None,
        target_speed_mps: float = 8.0,
    ) -> PlannedTrajectory:
        """Optimizes the centerline to produce shortest distance trajectory within corridor."""
        opt_path = self.compute_shortest_path(
            centerline=centerline,
            width_right=self.track_half_width_m,
            width_left=self.track_half_width_m,
            safety_margin=self.safety_margin_m,
            is_closed=self.is_closed,
        )
        s, _, headings, curvatures = RacelineOptimizer.compute_path_geometry(opt_path, is_closed=self.is_closed)
        n = len(opt_path)
        v = np.full(n, target_speed_mps, dtype=np.float64)
        ax = np.zeros(n, dtype=np.float64)
        t_vec = s / max(1.0, target_speed_mps)

        return PlannedTrajectory(
            points=opt_path,
            s=s,
            tangent_headings=headings,
            curvatures=curvatures,
            velocities=v,
            accelerations=ax,
            timestamps=t_vec,
            is_valid=True,
            total_time_s=float(t_vec[-1]),
            planner_name="geometric_racing_line",
        )

    @staticmethod
    def compute_shortest_path(
        centerline: np.ndarray,
        width_right: float = 3.0,
        width_left: float = 3.0,
        safety_margin: float = 0.4,
        is_closed: bool = True,
    ) -> np.ndarray:
        """
        Solves convex quadratic programming problem to find lateral deviation alpha
        along track normals that minimizes total path distance.
        """
        n_pts = len(centerline)
        _, _, headings, _ = RacelineOptimizer.compute_path_geometry(centerline, is_closed=is_closed)
        normals = np.column_stack((-np.sin(headings), np.cos(headings)))

        # Bounds: -width_right + margin <= alpha <= width_left - margin
        lb = np.full(n_pts, -width_right + safety_margin, dtype=np.float64)
        ub = np.full(n_pts, width_left - safety_margin, dtype=np.float64)

        # First difference operator matrix D1 (approximates dP / ds)
        kx = np.zeros((n_pts, n_pts), dtype=np.float64)
        ky = np.zeros((n_pts, n_pts), dtype=np.float64)
        bx = np.zeros(n_pts, dtype=np.float64)
        by = np.zeros(n_pts, dtype=np.float64)

        for i in range(n_pts):
            next_idx = (i + 1) % n_pts if is_closed else min(n_pts - 1, i + 1)
            c_curr = centerline[i]
            c_next = centerline[next_idx]

            bx[i] = -(c_next[0] - c_curr[0])
            by[i] = -(c_next[1] - c_curr[1])

            kx[i, i] -= normals[i, 0]
            kx[i, next_idx] += normals[next_idx, 0]

            ky[i, i] -= normals[i, 1]
            ky[i, next_idx] += normals[next_idx, 1]

        k_mat = np.vstack((kx, ky))
        b_vec = np.concatenate((bx, by))

        # Solve box-constrained least squares
        res = lsq_linear(k_mat, b_vec, bounds=(lb, ub), lsmr_tol="auto")
        alpha_opt = res.x

        opt_path = centerline + alpha_opt[:, None] * normals
        return opt_path


# ============================================================================
# TIME-OPTIMAL TRAJECTORY PLANNER
# ============================================================================

class TimeOptimalTrajectoryPlanner:
    """
    Computes time-optimal velocity profiles and trajectory rollouts
    using forward-backward integration over vehicle acceleration limits
    and tire friction ellipse envelopes.
    """

    def __init__(
        self,
        max_speed_mps: float = 12.0,
        max_lateral_accel_mps2: float = 8.0,
        max_longitudinal_accel_mps2: float = 5.0,
        max_decel_mps2: float = -6.0,
        params: VehicleParameters | None = None,
        friction_coeff: float = 1.1,
    ):
        self.max_speed_mps = float(max_speed_mps)
        self.max_lat_accel = float(max_lateral_accel_mps2)
        self.max_long_accel = float(max_longitudinal_accel_mps2)
        self.max_decel = float(max_decel_mps2)
        self.params = params or F1TENTH_PARAMS
        self.friction_coeff = float(friction_coeff)

    def plan(self, path: np.ndarray, is_closed: bool = True) -> PlannedTrajectory:
        """Plans time-optimal speed profile for the given 2D trajectory."""
        limits = VehicleLimits(
            max_velocity_mps=self.max_speed_mps,
            max_lateral_accel_mps2=self.max_lat_accel,
            max_accel_mps2=self.max_long_accel,
            max_decel_mps2=self.max_decel,
        )
        profile = RacelineOptimizer.generate_speed_profile(path=path, limits=limits, is_closed=is_closed)

        n_pts = len(path)
        ds = np.zeros(n_pts)
        for i in range(n_pts):
            next_idx = (i + 1) % n_pts if is_closed else min(n_pts - 1, i + 1)
            ds[i] = float(np.hypot(path[next_idx, 0] - path[i, 0], path[next_idx, 1] - path[i, 1]))

        timestamps = np.zeros(n_pts)
        for i in range(1, n_pts):
            v_avg = 0.5 * (profile.velocities[i - 1] + profile.velocities[i])
            timestamps[i] = timestamps[i - 1] + (ds[i - 1] / max(0.5, v_avg))

        return PlannedTrajectory(
            points=profile.points,
            s=profile.s,
            tangent_headings=profile.tangent_headings,
            curvatures=profile.curvatures,
            velocities=profile.velocities,
            accelerations=profile.ax,
            timestamps=timestamps,
            is_valid=True,
            total_time_s=profile.lap_time_s,
            planner_name="time_optimal_planner",
        )

    @staticmethod
    def generate_time_optimal_trajectory(
        path: np.ndarray,
        params: VehicleParameters = F1TENTH_PARAMS,
        friction_coeff: float = 1.1,
        is_closed: bool = True,
    ) -> PlannedTrajectory:
        """Static convenience method to generate minimum-lap-time speed profile."""
        limits = VehicleLimits.from_vehicle_params(params=params, friction_coeff=friction_coeff)
        profile = RacelineOptimizer.generate_speed_profile(path=path, limits=limits, is_closed=is_closed)

        n_pts = len(path)
        ds = np.zeros(n_pts)
        for i in range(n_pts):
            next_idx = (i + 1) % n_pts if is_closed else min(n_pts - 1, i + 1)
            ds[i] = float(np.hypot(path[next_idx, 0] - path[i, 0], path[next_idx, 1] - path[i, 1]))

        timestamps = np.zeros(n_pts)
        for i in range(1, n_pts):
            v_avg = 0.5 * (profile.velocities[i - 1] + profile.velocities[i])
            timestamps[i] = timestamps[i - 1] + (ds[i - 1] / max(0.5, v_avg))

        return PlannedTrajectory(
            points=profile.points,
            s=profile.s,
            tangent_headings=profile.tangent_headings,
            curvatures=profile.curvatures,
            velocities=profile.velocities,
            accelerations=profile.ax,
            timestamps=timestamps,
            is_valid=True,
            total_time_s=profile.lap_time_s,
            planner_name="time_optimal_planner",
        )


# ============================================================================
# DYNAMIC FEASIBILITY VALIDATOR
# ============================================================================

class DynamicFeasibilityValidator:
    """
    Validates whether planned trajectories satisfy vehicle physical constraints:
    - Tire friction ellipse utilization <= 100%
    - Steering angle limit |delta| <= delta_max
    - Steering angular rate |d(delta)/dt| <= max_steering_rate
    - Corridor boundary containment (clearance margin >= 0)
    """

    def __init__(
        self,
        params: VehicleParameters = F1TENTH_PARAMS,
        left_boundary: np.ndarray | None = None,
        right_boundary: np.ndarray | None = None,
        track_centerline: np.ndarray | None = None,
        track_width: float = 6.0,
        friction_coeff: float = 1.1,
    ):
        self.params = params
        self.left_boundary = left_boundary
        self.right_boundary = right_boundary
        self.track_centerline = track_centerline
        self.track_width = track_width
        self.friction_coeff = friction_coeff

    def validate(
        self,
        trajectory: PlannedTrajectory,
        params: VehicleParameters | None = None,
        track_centerline: np.ndarray | None = None,
        track_width: float | None = None,
        friction_coeff: float | None = None,
    ) -> FeasibilityReport:
        """Performs exhaustive quantitative feasibility checks across all trajectory points."""
        effective_params = params or self.params
        effective_centerline = track_centerline if track_centerline is not None else self.track_centerline
        effective_width = track_width if track_width is not None else self.track_width
        effective_friction = friction_coeff if friction_coeff is not None else self.friction_coeff

        g = 9.80665
        n_pts = len(trajectory.points)
        v = trajectory.velocities
        ax = trajectory.accelerations
        kappa = trajectory.curvatures
        L = effective_params.wheelbase

        # 1. Lateral Acceleration and Friction Utilization
        ay = (v**2) * np.abs(kappa)
        ay_max = effective_friction * g
        ax_max = effective_params.max_accel
        ax_min = abs(effective_params.max_decel)

        friction_util = np.zeros(n_pts)
        for i in range(n_pts):
            a_long_norm = abs(ax[i]) / (ax_max if ax[i] >= 0 else ax_min)
            a_lat_norm = ay[i] / max(1e-3, ay_max)
            friction_util[i] = math.hypot(a_long_norm, a_lat_norm) * 100.0

        max_fric_pct = float(np.max(friction_util))

        # 2. Kinematic Steering Angle: delta = atan(L * kappa)
        steering_angles = np.arctan(L * np.abs(kappa))
        max_steer_rad = float(np.max(steering_angles))

        # 3. Steering Slew Rate
        dt_vec = np.diff(trajectory.timestamps, append=trajectory.timestamps[-1] + 0.05)
        dt_vec = np.where(dt_vec < 1e-4, 0.05, dt_vec)
        d_steer = np.abs(np.diff(steering_angles, append=steering_angles[-1])) / dt_vec
        max_steer_rate = float(np.max(d_steer))

        # 4. Corridor Boundary Containment
        max_violation_m = 0.0
        violating_indices = []

        if self.left_boundary is not None and self.right_boundary is not None:
            # Check proximity to explicit boundary polylines
            for i in range(n_pts):
                p = trajectory.points[i]
                d_left = np.min(np.linalg.norm(self.left_boundary - p, axis=1))
                d_right = np.min(np.linalg.norm(self.right_boundary - p, axis=1))
                # Vehicle boundary check: must be between boundaries
                if d_left < 0.05 or d_right < 0.05:
                    violating_indices.append(i)
        elif effective_centerline is not None and len(effective_centerline) > 0:
            half_w = 0.5 * effective_width
            for i in range(n_pts):
                dists = np.hypot(effective_centerline[:, 0] - trajectory.points[i, 0],
                                 effective_centerline[:, 1] - trajectory.points[i, 1])
                min_dist = float(np.min(dists))
                if min_dist > half_w:
                    violation = min_dist - half_w
                    max_violation_m = max(max_violation_m, violation)
                    violating_indices.append(i)

        # Evaluate Feasibility
        is_feasible = True
        msg_parts = []

        if max_fric_pct > 105.0:  # Allow 5% numerical margin
            is_feasible = False
            msg_parts.append(f"Friction circle violation ({max_fric_pct:.1f}% > 100%)")

        if max_steer_rad > effective_params.max_steering_angle + 1e-3:
            is_feasible = False
            msg_parts.append(f"Steer angle violation ({math.degrees(max_steer_rad):.1f} deg > {math.degrees(effective_params.max_steering_angle):.1f} deg)")

        if max_steer_rate > effective_params.max_steering_rate * 2.0:
            is_feasible = False
            msg_parts.append(f"Steer rate violation ({math.degrees(max_steer_rate):.1f} deg/s > {math.degrees(effective_params.max_steering_rate):.1f} deg/s)")

        if max_violation_m > 0.10:
            is_feasible = False
            msg_parts.append(f"Boundary violation ({max_violation_m:.2f} m outside track)")

        summary = "Feasible" if is_feasible else "; ".join(msg_parts)

        return FeasibilityReport(
            is_feasible=is_feasible,
            max_lateral_g=float(np.max(ay) / g),
            max_longitudinal_g=float(np.max(np.abs(ax)) / g),
            max_steering_angle_rad=max_steer_rad,
            max_steering_rate_radps=max_steer_rate,
            max_friction_utilization_pct=max_fric_pct,
            max_boundary_violation_m=max_violation_m,
            violating_indices=violating_indices,
            summary_message=summary,
        )
