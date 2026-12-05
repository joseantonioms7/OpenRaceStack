"""
Quantitative Performance Evaluation and Benchmarking Suite for Racing Controllers.

Computes tracking precision (cross-track RMSE, max deviation), heading accuracy,
steering smoothness, lateral G loading, and execution latency across closed-loop simulations.
"""

from dataclasses import dataclass
from typing import Any

import numpy as np

from .dynamics import DynamicBicycleModel, DynamicControlInput, VehicleDynamicsState


@dataclass
class ControllerScorecard:
    """Quantitative performance scorecard summarizing controller tracking fidelity."""
    controller_name: str
    vehicle_name: str
    mean_cross_track_m: float
    rmse_cross_track_m: float
    max_cross_track_m: float
    mean_heading_error_rad: float
    rmse_heading_error_rad: float
    velocity_rmse_mps: float
    max_lateral_g: float
    mean_lateral_g: float
    steering_smoothness: float             # Total variation of steering angles sum(|delta_k - delta_{k-1}|)
    mean_solve_time_ms: float
    max_solve_time_ms: float
    completed_lap: bool = True
    diagnostics: dict[str, Any] = None

    @property
    def max_cross_track_error_m(self) -> float:
        return self.max_cross_track_m

    @property
    def is_stable(self) -> bool:
        return self.max_cross_track_m < 5.0 and self.completed_lap


class ControllerEvaluator:
    """
    Simulates closed-loop trajectory tracking and benchmarks controllers.
    """

    def __init__(self, model: DynamicBicycleModel | None = None):
        self.model = model

    def evaluate(
        self,
        controller: Any = None,
        reference_path: np.ndarray | None = None,
        reference_velocities: np.ndarray | None = None,
        reference_headings: np.ndarray | None = None,
        reference_curvatures: np.ndarray | None = None,
        initial_state: VehicleDynamicsState | None = None,
        duration_s: float = 6.0,
        dt: float = 0.05,
        model: DynamicBicycleModel | None = None,
    ) -> ControllerScorecard:
        """
        Executes a closed-loop simulation rollout and returns a comprehensive scorecard.
        """
        # Support calling as ControllerEvaluator.evaluate(controller, model, reference_path, ...)
        if not isinstance(self, ControllerEvaluator):
            # self was actually the controller
            actual_ctrl = self
            actual_model = controller
            ref_path = reference_path
        else:
            actual_ctrl = controller
            actual_model = model or self.model
            ref_path = reference_path

        if actual_model is None:
            raise ValueError("DynamicBicycleModel must be provided to ControllerEvaluator.")
        if ref_path is None or len(ref_path) < 2:
            raise ValueError("Reference path with at least 2 points is required.")

        actual_ctrl.reset()
        n_steps = int(duration_s / dt)
        p0 = ref_path[0]
        v_init = float(reference_velocities[0]) if reference_velocities is not None else 5.0
        psi_init = float(reference_headings[0]) if reference_headings is not None else 0.0

        state = initial_state or VehicleDynamicsState(
            x=p0[0],
            y=p0[1],
            psi=psi_init,
            vx=v_init,
            vy=0.0,
            omega_z=0.0,
        )

        ey_list = []
        epsi_list = []
        ev_list = []
        solve_times = []
        steer_history = []
        lat_g_list = []

        g = 9.80665
        for _ in range(n_steps):
            # Compute control command
            cmd = actual_ctrl.compute_control(
                vehicle_x=state.x,
                vehicle_y=state.y,
                vehicle_theta=state.psi,
                vehicle_v=state.vx,
                reference_path=ref_path,
                reference_velocities=reference_velocities,
                reference_headings=reference_headings,
                reference_curvatures=reference_curvatures,
                dt=dt,
            )

            solve_times.append(cmd.solve_time_ms)
            ey_list.append(abs(cmd.cross_track_error_m))
            epsi_list.append(abs(cmd.heading_error_rad))
            target_v = cmd.target_velocity_mps
            ev_list.append(abs(target_v - state.vx))
            steer_history.append(cmd.steering_angle_rad)

            # Step physical dynamic bicycle model
            dyn_cmd = DynamicControlInput(steering_angle=cmd.steering_angle_rad, acceleration=cmd.acceleration_mps2)
            state = actual_model.step_rk4(state, dyn_cmd, dt=dt)

            # Compute lateral G
            ay = abs(state.speed * state.omega_z)
            lat_g_list.append(ay / g)

        # Compute summary metrics
        ey_arr = np.array(ey_list, dtype=np.float64)
        epsi_arr = np.array(epsi_list, dtype=np.float64)
        ev_arr = np.array(ev_list, dtype=np.float64)
        g_arr = np.array(lat_g_list, dtype=np.float64)
        steer_arr = np.array(steer_history, dtype=np.float64)
        solves = np.array(solve_times, dtype=np.float64)

        # Steering smoothness: sum of absolute deltas
        smoothness = float(np.sum(np.abs(np.diff(steer_arr))))

        rmse_ey = float(np.sqrt(np.mean(ey_arr**2)))
        max_ey = float(np.max(ey_arr))
        mean_ey = float(np.mean(ey_arr))

        completed = max_ey < 3.0  # Kept vehicle within track boundary

        return ControllerScorecard(
            controller_name=actual_ctrl.controller_name,
            vehicle_name=actual_model.params.vehicle_name,
            mean_cross_track_m=mean_ey,
            rmse_cross_track_m=rmse_ey,
            max_cross_track_m=max_ey,
            mean_heading_error_rad=float(np.mean(epsi_arr)),
            rmse_heading_error_rad=float(np.sqrt(np.mean(epsi_arr**2))),
            velocity_rmse_mps=float(np.sqrt(np.mean(ev_arr**2))),
            max_lateral_g=float(np.max(g_arr)),
            mean_lateral_g=float(np.mean(g_arr)),
            steering_smoothness=smoothness,
            mean_solve_time_ms=float(np.mean(solves)),
            max_solve_time_ms=float(np.max(solves)),
            completed_lap=completed,
        )
