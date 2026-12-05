"""
Discrete-Time Linear Quadratic Regulator (LQR) for OpenRaceStack.

Solves the Discrete Algebraic Riccati Equation (DARE) for optimal lateral path
following with kinematic curvature feedforward compensation.
"""

import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_discrete_are

from .controller_interface import ControlCommand, Controller
from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .types import wrap_angle


@dataclass
class LQRConfig:
    """State weights and actuator penalties for LQR path tracking."""
    q_y: float = 12.0            # Penalty on lateral cross-track error e_y
    q_psi: float = 8.0           # Penalty on heading orientation error e_psi
    r_steer: float = 2.0         # Penalty on steering actuation effort
    kp_v: float = 2.5            # Proportional velocity tracking gain
    eps_are: float = 1e-4        # Convergence tolerance for Riccati solver
    max_are_iter: int = 150      # Maximum value iteration steps
    q_ey: float | None = None
    q_epsi: float | None = None

    def __post_init__(self):
        if self.q_ey is not None:
            self.q_y = float(self.q_ey)
        if self.q_epsi is not None:
            self.q_psi = float(self.q_epsi)


class LQRController(Controller):
    """
    Linear Quadratic Regulator with Curvature Feedforward for autonomous path following.
    """

    def __init__(self, config: LQRConfig | None = None, params: VehicleParameters = F1TENTH_PARAMS):
        super().__init__(params=params)
        self.config = config or LQRConfig()

    @property
    def controller_name(self) -> str:
        return "lqr"

    def _compute_lqr_gain(self, v: float, dt: float = 0.05) -> np.ndarray:
        """Computes optimal state-feedback gain matrix K solving discrete ARE."""
        v_eff = max(abs(v), 0.5)
        L = self.params.wheelbase
        A_d = np.array([
            [1.0, v_eff * dt],
            [0.0, 1.0],
        ], dtype=np.float64)

        B_d = np.array([
            [0.0],
            [(v_eff * dt) / L],
        ], dtype=np.float64)

        Q = np.diag([self.config.q_y, self.config.q_psi])
        R = np.array([[self.config.r_steer]], dtype=np.float64)

        try:
            P = solve_discrete_are(A_d, B_d, Q, R)
            K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)
        except Exception:
            P = Q.copy()
            for _ in range(self.config.max_are_iter):
                P_next = Q + A_d.T @ P @ A_d - A_d.T @ P @ B_d @ np.linalg.inv(R + B_d.T @ P @ B_d) @ B_d.T @ P @ A_d
                if np.max(np.abs(P_next - P)) < self.config.eps_are:
                    break
                P = P_next
            K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)

        return K

    def compute_control(
        self,
        vehicle_x: float,
        vehicle_y: float,
        vehicle_theta: float,
        vehicle_v: float,
        reference_path: np.ndarray,
        reference_velocities: np.ndarray | None = None,
        reference_headings: np.ndarray | None = None,
        reference_curvatures: np.ndarray | None = None,
        dt: float = 0.05,
    ) -> ControlCommand:
        t0 = time.perf_counter()

        if not self.validate_inputs(vehicle_x, vehicle_y, vehicle_theta, vehicle_v, reference_path):
            return self.fallback_emergency_command("LQR received invalid/corrupt inputs.")

        n_pts = len(reference_path)
        dists = np.hypot(reference_path[:, 0] - vehicle_x, reference_path[:, 1] - vehicle_y)
        closest_idx = int(np.argmin(dists))

        p_ref = reference_path[closest_idx]

        # 1. Path Reference Heading
        if reference_headings is not None:
            path_psi = float(reference_headings[closest_idx])
        else:
            p_next = reference_path[(closest_idx + 1) % n_pts]
            path_psi = math.atan2(p_next[1] - p_ref[1], p_next[0] - p_ref[0])

        # Lateral and heading errors
        dx = vehicle_x - p_ref[0]
        dy = vehicle_y - p_ref[1]
        e_y = -dx * math.sin(path_psi) + dy * math.cos(path_psi)
        e_psi = wrap_angle(vehicle_theta - path_psi)

        # 2. Compute LQR Gain
        K = self._compute_lqr_gain(vehicle_v, dt=dt)

        # 3. State Feedback + Kinematic Curvature Feedforward
        L = self.params.wheelbase
        x_err = np.array([[e_y], [e_psi]])
        u_feedback = float(-(K @ x_err).item())

        kappa = float(reference_curvatures[closest_idx]) if reference_curvatures is not None else 0.0
        steer_ff = math.atan(L * kappa)
        raw_steer = u_feedback + steer_ff

        # 5. Longitudinal Velocity Control
        target_v = float(reference_velocities[closest_idx]) if reference_velocities is not None else 5.0
        e_v = target_v - vehicle_v
        raw_accel = self.config.kp_v * e_v

        # 6. Clamping
        final_steer, final_accel = self.clamp_actuators(raw_steer, raw_accel, dt=dt)
        solve_time = (time.perf_counter() - t0) * 1000.0

        return ControlCommand(
            steering_angle_rad=final_steer,
            acceleration_mps2=final_accel,
            target_velocity_mps=target_v,
            cross_track_error_m=e_y,
            heading_error_rad=e_psi,
            is_valid=True,
            solve_time_ms=solve_time,
            diagnostics={
                "K_matrix": K.flatten().tolist(),
                "u_feedback": u_feedback,
                "steer_ff": steer_ff,
                "e_v": e_v,
            },
        )
