"""
Adaptive Model Predictive Control (AMPC) for OpenRaceStack.

Re-linearizes state-space dynamics and adapts friction ellipse limits, lateral tracking
penalties, and velocity bounds in real time based on surface friction and tire stiffness estimates.
"""

import math
import time
from dataclasses import dataclass

import numpy as np

from .controller_interface import ControlCommand, Controller
from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .frenet_mpc import FrenetMPCConfig, FrenetMPCController
from .sys_id import SysIdEstimate


@dataclass
class AdaptiveMPCConfig:
    """Nominal parameters for Adaptive MPC."""
    wheelbase_m: float = 0.33
    horizon_steps: int = 12
    dt: float = 0.05
    nominal_mu: float = 1.0
    nominal_q_y: float = 12.0
    nominal_q_psi: float = 8.0
    nominal_q_v: float = 2.0
    nominal_r_delta: float = 2.0
    nominal_r_a: float = 0.5
    safety_factor: float = 0.85
    N: int | None = None
    max_iter: int | None = None

    def __post_init__(self):
        if self.N is not None:
            self.horizon_steps = int(self.N)


class AdaptiveMPCController(Controller):
    """
    Adaptive Model Predictive Controller adjusting optimization constraints
    and state penalties in real-time as tire-road friction changes.
    """

    def __init__(self, config: AdaptiveMPCConfig | None = None, params: VehicleParameters = F1TENTH_PARAMS):
        super().__init__(params=params)
        self.config = config or AdaptiveMPCConfig(wheelbase_m=params.wheelbase)
        self.current_mu = self.config.nominal_mu
        self.current_c_alpha = 50.0

        # Internal Frenet MPC controller instance
        self._mpc = FrenetMPCController(
            config=FrenetMPCConfig(
                wheelbase_m=self.params.wheelbase,
                horizon_steps=self.config.horizon_steps,
                dt=self.config.dt,
                max_steering_rad=self.params.max_steering_angle,
                max_steering_rate_radps=self.params.max_steering_rate,
                max_accel_mps2=self.params.max_accel,
                max_decel_mps2=self.params.max_decel,
                max_lateral_accel_mps2=self.current_mu * 9.81 * self.config.safety_factor,
                q_y=self.config.nominal_q_y,
                q_psi=self.config.nominal_q_psi,
                q_v=self.config.nominal_q_v,
                r_delta=self.config.nominal_r_delta,
                r_a=self.config.nominal_r_a,
            )
        )

    @property
    def controller_name(self) -> str:
        return "adaptive_mpc"

    def reset(self) -> None:
        super().reset()
        self._mpc.reset()

    def update_from_sysid(self, estimate: SysIdEstimate) -> None:
        """
        Updates internal friction and tire stiffness estimates from system identification.
        """
        mu = float(np.clip(estimate.mu_peak, 0.25, 2.0))
        c_avg = 0.5 * (estimate.c_alpha_f + estimate.c_alpha_r)
        self.current_mu = mu
        self.current_c_alpha = c_avg

        # Friction scaling ratio
        ratio = float(np.clip(mu / self.config.nominal_mu, 0.3, 1.2))

        # Under lower friction: higher penalty on lateral deviation to tighten containment
        adapted_q_y = self.config.nominal_q_y * (1.0 / ratio)
        adapted_max_ay = mu * 9.81 * self.config.safety_factor
        adapted_max_accel = self.params.max_accel * ratio
        adapted_max_decel = self.params.max_decel * ratio

        # Reconfigure internal MPC parameters
        self._mpc.config = FrenetMPCConfig(
            wheelbase_m=self.params.wheelbase,
            horizon_steps=self.config.horizon_steps,
            dt=self.config.dt,
            max_steering_rad=self.params.max_steering_angle,
            max_steering_rate_radps=self.params.max_steering_rate,
            max_accel_mps2=adapted_max_accel,
            max_decel_mps2=adapted_max_decel,
            max_lateral_accel_mps2=adapted_max_ay,
            q_y=adapted_q_y,
            q_psi=self.config.nominal_q_psi,
            q_v=self.config.nominal_q_v,
            r_delta=self.config.nominal_r_delta,
            r_a=self.config.nominal_r_a,
        )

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
            return self.fallback_emergency_command("Adaptive MPC received invalid/corrupt inputs.")

        # Adapt speed profile dynamically based on current grip
        adapted_speeds = None
        if reference_velocities is not None and reference_curvatures is not None:
            max_ay = self.current_mu * 9.81 * self.config.safety_factor
            adapted_speeds = np.copy(reference_velocities)
            for i in range(len(adapted_speeds)):
                k = max(abs(float(reference_curvatures[i])), 1e-4)
                v_grip = math.sqrt(max_ay / k)
                adapted_speeds[i] = min(adapted_speeds[i], v_grip)

        # Delegate to internal QP Frenet MPC
        cmd = self._mpc.compute_control(
            vehicle_x=vehicle_x,
            vehicle_y=vehicle_y,
            vehicle_theta=vehicle_theta,
            vehicle_v=vehicle_v,
            reference_path=reference_path,
            reference_headings=reference_headings,
            reference_curvatures=reference_curvatures,
            reference_velocities=adapted_speeds if adapted_speeds is not None else reference_velocities,
        )

        final_steer, final_accel = self.clamp_actuators(cmd.steering_angle_rad, cmd.acceleration_mps2, dt=dt)
        solve_time = (time.perf_counter() - t0) * 1000.0

        return ControlCommand(
            steering_angle_rad=final_steer,
            acceleration_mps2=final_accel,
            target_velocity_mps=cmd.target_velocity_mps,
            cross_track_error_m=cmd.cross_track_error_m,
            heading_error_rad=cmd.heading_error_rad,
            is_valid=True,
            solve_time_ms=solve_time,
            predicted_trajectory=cmd.predicted_trajectory,
            diagnostics={
                "current_mu": self.current_mu,
                "adapted_mu": self.current_mu,
                "current_c_alpha": self.current_c_alpha,
                "adapted_q_y": self._mpc.config.q_y,
                "adapted_max_ay": self._mpc.config.max_lateral_accel_mps2,
            },
        )

    # Alias for method naming convention
    update_from_sys_id = update_from_sysid
