"""
Dual-Axis PID Trajectory Tracking Controller for OpenRaceStack.

Implements decoupled lateral cross-track steering control and longitudinal
velocity tracking with anti-windup integrator clamping and slew-rate limiting.
"""

import math
import time
from dataclasses import dataclass

import numpy as np

from .controller_interface import ControlCommand, Controller
from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .types import wrap_angle


@dataclass
class PIDConfig:
    """Gains and limits for dual-axis PID tracking."""
    # Longitudinal Velocity Control
    kp_v: float = 2.0
    ki_v: float = 0.20
    kd_v: float = 0.05
    windup_limit_v: float = 4.0

    # Lateral Path Following Control
    kp_lat: float = 1.20
    ki_lat: float = 0.05
    kd_lat: float = 0.30
    k_yaw: float = 1.0
    windup_limit_lat: float = 1.5
    lookahead_distance_m: float = 0.60


class PIDController(Controller):
    """
    Combined Lateral & Longitudinal PID Controller for autonomous racing.
    """

    def __init__(self, config: PIDConfig | None = None, params: VehicleParameters = F1TENTH_PARAMS):
        super().__init__(params=params)
        self.config = config or PIDConfig()

        # Longitudinal integrator state
        self._int_err_v: float = 0.0
        self._prev_err_v: float = 0.0

        # Lateral integrator state
        self._int_err_lat: float = 0.0
        self._prev_err_lat: float = 0.0

    @property
    def controller_name(self) -> str:
        return "pid"

    def reset(self) -> None:
        super().reset()
        self._int_err_v = 0.0
        self._prev_err_v = 0.0
        self._int_err_lat = 0.0
        self._prev_err_lat = 0.0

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
            return self.fallback_emergency_command("PID received invalid/corrupt inputs.")

        n_pts = len(reference_path)
        dists = np.hypot(reference_path[:, 0] - vehicle_x, reference_path[:, 1] - vehicle_y)
        closest_idx = int(np.argmin(dists))

        # Lookahead target point for smooth steering
        cum_dist = 0.0
        target_idx = closest_idx
        for i in range(closest_idx, closest_idx + n_pts):
            idx = i % n_pts
            next_idx = (i + 1) % n_pts
            seg_len = float(np.hypot(
                reference_path[next_idx, 0] - reference_path[idx, 0],
                reference_path[next_idx, 1] - reference_path[idx, 1],
            ))
            cum_dist += seg_len
            if cum_dist >= self.config.lookahead_distance_m:
                target_idx = next_idx
                break

        p_ref = reference_path[closest_idx]
        p_target = reference_path[target_idx]

        # 1. Lateral Cross-Track Error
        # Vector from path to vehicle
        dx = vehicle_x - p_ref[0]
        dy = vehicle_y - p_ref[1]

        # Path heading
        if reference_headings is not None:
            path_psi = float(reference_headings[closest_idx])
        else:
            p_next = reference_path[(closest_idx + 1) % n_pts]
            path_psi = math.atan2(p_next[1] - p_ref[1], p_next[0] - p_ref[0])

        # Cross track error e_y: positive when vehicle is to the left of path
        e_y = -dx * math.sin(path_psi) + dy * math.cos(path_psi)
        e_psi = wrap_angle(vehicle_theta - path_psi)

        # Lateral PID terms
        self._int_err_lat = float(np.clip(
            self._int_err_lat + e_y * dt,
            -self.config.windup_limit_lat,
            self.config.windup_limit_lat,
        ))
        d_err_lat = (e_y - self._prev_err_lat) / max(dt, 1e-4)
        self._prev_err_lat = e_y

        steer_p = -self.config.kp_lat * e_y
        steer_i = -self.config.ki_lat * self._int_err_lat
        steer_d = -self.config.kd_lat * d_err_lat
        steer_yaw = -self.config.k_yaw * e_psi

        raw_steer = steer_p + steer_i + steer_d + steer_yaw

        # Curvature feedforward
        if reference_curvatures is not None:
            kappa = float(reference_curvatures[closest_idx])
            steer_ff = math.atan(self.params.wheelbase * kappa)
            raw_steer += steer_ff

        # 2. Longitudinal Velocity Error
        target_v = float(reference_velocities[closest_idx]) if reference_velocities is not None else 5.0
        e_v = target_v - vehicle_v

        self._int_err_v = float(np.clip(
            self._int_err_v + e_v * dt,
            -self.config.windup_limit_v,
            self.config.windup_limit_v,
        ))
        d_err_v = (e_v - self._prev_err_v) / max(dt, 1e-4)
        self._prev_err_v = e_v

        accel_p = self.config.kp_v * e_v
        accel_i = self.config.ki_v * self._int_err_v
        accel_d = self.config.kd_v * d_err_v
        raw_accel = accel_p + accel_i + accel_d

        # 3. Actuator Clamping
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
            predicted_trajectory=np.array([[vehicle_x, vehicle_y], [p_target[0], p_target[1]]]),
            diagnostics={
                "e_y": e_y,
                "e_psi": e_psi,
                "e_v": e_v,
                "int_v": self._int_err_v,
                "int_lat": self._int_err_lat,
            },
        )
