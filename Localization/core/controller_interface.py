"""
Standardized Autonomous Racing Controller Interface for OpenRaceStack.

Defines the polymorphic Controller abstraction and standardized ControlCommand
consumed by low-level vehicle interfaces and hardware bridges.
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .vehicle_interface import VehicleControlCommand


@dataclass
class ControlCommand:
    """Standardized actuator demands and telemetry produced by any racing controller."""
    steering_angle_rad: float = 0.0       # Front wheel steer angle demand (rad)
    steering_angle_deg: float = 0.0       # Steer angle in degrees
    acceleration_mps2: float = 0.0        # Longitudinal acceleration / deceleration command (m/s^2)
    target_velocity_mps: float = 0.0      # Target tracking velocity (m/s)
    cross_track_error_m: float = 0.0      # Lateral error e_y relative to reference path (m)
    heading_error_rad: float = 0.0        # Heading orientation error e_psi (rad)
    is_valid: bool = True                 # True if optimization/control succeeded
    solve_time_ms: float = 0.0            # Execution compute latency in milliseconds
    predicted_trajectory: np.ndarray | None = None # Predicted trajectory (Np, 2)
    diagnostics: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self):
        self.steering_angle_deg = math.degrees(self.steering_angle_rad)

    def to_vehicle_command(
        self,
        max_accel: float = 6.5,
        max_decel: float = -8.5,
        emergency_stop: bool = False,
    ) -> VehicleControlCommand:
        """Converts high-level ControlCommand into a hardware-abstraction VehicleControlCommand."""
        estop = emergency_stop or (not self.is_valid)
        throttle = max(0.0, min(1.0, self.acceleration_mps2 / max(1e-3, max_accel))) if self.acceleration_mps2 > 0 else 0.0
        brake = max(0.0, min(1.0, abs(self.acceleration_mps2) / max(1e-3, abs(max_decel)))) if self.acceleration_mps2 < 0 else 0.0
        return VehicleControlCommand(
            steering_angle_rad=0.0 if estop else self.steering_angle_rad,
            acceleration_mps2=max_decel if estop else self.acceleration_mps2,
            target_speed_mps=0.0 if estop else self.target_velocity_mps,
            throttle=0.0 if estop else throttle,
            brake=1.0 if estop else brake,
            emergency_stop=estop,
        )


class Controller(ABC):
    """
    Abstract Base Class for autonomous racing trajectory tracking and path-following controllers.

    Ensures interchangeability across geometric, state-space, and optimization-based controllers
    (PID, Pure Pursuit, Stanley, LQR, linear MPC, nonlinear MPC, adaptive MPC).
    """

    def __init__(self, params: VehicleParameters = F1TENTH_PARAMS):
        self.params = params
        self._prev_steer = 0.0
        self._prev_accel = 0.0
        self._last_cmd: ControlCommand | None = None

    @property
    @abstractmethod
    def controller_name(self) -> str:
        """Identifying name of this control algorithm."""
        pass

    @abstractmethod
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
        """
        Computes steering and acceleration actuation demands given vehicle state
        and target reference path.
        """
        pass

    def reset(self) -> None:
        """Resets internal state, integrators, and previous commands."""
        self._prev_steer = 0.0
        self._prev_accel = 0.0
        self._last_cmd = None

    def validate_inputs(
        self,
        vehicle_x: float,
        vehicle_y: float,
        vehicle_theta: float,
        vehicle_v: float,
        reference_path: np.ndarray,
    ) -> bool:
        """Checks for NaNs, Infs, or empty reference trajectories."""
        if not math.isfinite(vehicle_x) or not math.isfinite(vehicle_y):
            return False
        if not math.isfinite(vehicle_theta) or not math.isfinite(vehicle_v):
            return False
        if reference_path is None or len(reference_path) < 2:
            return False
        return not (np.isnan(reference_path).any() or np.isinf(reference_path).any())

    def clamp_actuators(
        self,
        steering_demand: float,
        accel_demand: float,
        dt: float = 0.05,
    ) -> tuple[float, float]:
        """
        Enforces physical actuator angle bounds, rate limits, and acceleration limits.
        """
        # 1. Steering angle clamping
        steer = float(np.clip(
            steering_demand,
            -self.params.max_steering_angle,
            self.params.max_steering_angle,
        ))

        # 2. Steering slew rate clamping
        if dt > 0:
            max_delta = self.params.max_steering_rate * dt
            steer = float(np.clip(
                steer,
                self._prev_steer - max_delta,
                self._prev_steer + max_delta,
            ))

        # 3. Longitudinal acceleration clamping
        accel = float(np.clip(
            accel_demand,
            self.params.max_decel,
            self.params.max_accel,
        ))

        self._prev_steer = steer
        self._prev_accel = accel
        return steer, accel

    def fallback_emergency_command(
        self,
        description: str = "Invalid input or solver failure",
    ) -> ControlCommand:
        """Returns safe default braking command when inputs are corrupt or solver fails."""
        return ControlCommand(
            steering_angle_rad=0.0,
            acceleration_mps2=self.params.max_decel * 0.5,
            is_valid=False,
            diagnostics={"error": description, "fallback_triggered": True},
        )
