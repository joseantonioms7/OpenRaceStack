"""
Nonlinear Model Predictive Control (NMPC) for OpenRaceStack.

Solves non-convex constrained receding horizon trajectory tracking over nonlinear
bicycle kinematics using Sequential Least Squares Programming (SLSQP).
"""

import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from .controller_interface import ControlCommand, Controller
from .dynamics import F1TENTH_PARAMS, VehicleParameters
from .types import wrap_angle


@dataclass
class NMPCConfig:
    """Hyperparameters and optimization penalties for Nonlinear MPC."""
    horizon_steps: int = 8                # Prediction horizon Np
    dt: float = 0.05                      # Optimization time step (sec)
    q_pos: float = 15.0                   # Penalty on 2D position tracking error
    q_heading: float = 8.0                # Penalty on heading orientation error
    q_v: float = 2.0                      # Penalty on velocity error
    r_steer: float = 1.5                  # Penalty on steering angle effort
    r_accel: float = 0.5                  # Penalty on acceleration effort
    r_d_steer: float = 3.0                # Penalty on steering slew rate
    max_iter: int = 25                    # Maximum SQP optimizer iterations
    N: int | None = None

    def __post_init__(self):
        if self.N is not None:
            self.horizon_steps = int(self.N)


class NonlinearMPCController(Controller):
    """
    Nonlinear Model Predictive Tracking Controller with warm-started sequential optimization.
    """

    def __init__(self, config: NMPCConfig | None = None, params: VehicleParameters = F1TENTH_PARAMS):
        super().__init__(params=params)
        self.config = config or NMPCConfig()
        self.np_steps = self.config.horizon_steps
        self._prev_solution: np.ndarray | None = None

    @property
    def controller_name(self) -> str:
        return "nmpc"

    def reset(self) -> None:
        super().reset()
        self._prev_solution = None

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
            return self.fallback_emergency_command("NMPC received invalid/corrupt inputs.")

        n_pts = len(reference_path)
        dists = np.hypot(reference_path[:, 0] - vehicle_x, reference_path[:, 1] - vehicle_y)
        closest_idx = int(np.argmin(dists))

        # Extract horizon reference window
        ref_x = np.zeros(self.np_steps)
        ref_y = np.zeros(self.np_steps)
        ref_psi = np.zeros(self.np_steps)
        ref_v = np.zeros(self.np_steps)

        v_curr = max(vehicle_v, 1.0)
        idx_float = float(closest_idx)

        for k in range(self.np_steps):
            idx = int(idx_float) % n_pts
            ref_x[k] = reference_path[idx, 0]
            ref_y[k] = reference_path[idx, 1]

            if reference_headings is not None:
                ref_psi[k] = float(reference_headings[idx])
            else:
                next_pt = reference_path[(idx + 1) % n_pts]
                ref_psi[k] = math.atan2(next_pt[1] - ref_y[k], next_pt[0] - ref_x[k])

            ref_v[k] = float(reference_velocities[idx]) if reference_velocities is not None else 6.0

            # Advance index along path by step distance
            ds = v_curr * self.config.dt
            idx_float += max(1.0, ds / 0.5)

        # Optimization decision variables: u = [delta_0, a_0, delta_1, a_1, ..., delta_{N-1}, a_{N-1}]
        n_vars = self.np_steps * 2

        # Warm start from shifted previous solution or zeros
        if self._prev_solution is not None and len(self._prev_solution) == n_vars:
            x0 = np.zeros(n_vars)
            x0[:-2] = self._prev_solution[2:]
            x0[-2:] = self._prev_solution[-2:]
        else:
            x0 = np.zeros(n_vars)

        # Bounds on actuation
        bounds = []
        for _ in range(self.np_steps):
            bounds.append((-self.params.max_steering_angle, self.params.max_steering_angle))
            bounds.append((self.params.max_decel, self.params.max_accel))

        L = self.params.wheelbase
        lr = self.params.lr
        dt_opt = self.config.dt
        prev_steer = self._prev_steer

        # Objective function evaluating nonlinear trajectory rollout
        def objective(u_vec: np.ndarray) -> float:
            cost = 0.0
            x_k = vehicle_x
            y_k = vehicle_y
            psi_k = vehicle_theta
            v_k = vehicle_v
            last_delta = prev_steer

            for i in range(self.np_steps):
                delta_i = u_vec[2 * i]
                a_i = u_vec[2 * i + 1]

                # Nonlinear kinematic bicycle motion
                beta = math.atan((lr / L) * math.tan(delta_i))
                x_k += v_k * math.cos(psi_k + beta) * dt_opt
                y_k += v_k * math.sin(psi_k + beta) * dt_opt
                psi_k += (v_k * math.cos(beta) / L) * math.tan(delta_i) * dt_opt
                v_k += a_i * dt_opt

                # Tracking error penalties
                err_pos = (x_k - ref_x[i])**2 + (y_k - ref_y[i])**2
                err_psi = wrap_angle(psi_k - ref_psi[i])**2
                err_v = (v_k - ref_v[i])**2

                # Actuation and slew penalties
                d_delta = (delta_i - last_delta) / dt_opt
                last_delta = delta_i

                cost += (
                    self.config.q_pos * err_pos
                    + self.config.q_heading * err_psi
                    + self.config.q_v * err_v
                    + self.config.r_steer * (delta_i**2)
                    + self.config.r_accel * (a_i**2)
                    + self.config.r_d_steer * (d_delta**2)
                )
            return cost

        # Solve nonlinear program
        res = minimize(
            objective,
            x0,
            method="SLSQP",
            bounds=bounds,
            options={"maxiter": self.config.max_iter, "ftol": 1e-3, "disp": False},
        )

        opt_u = res.x if res.success else x0
        self._prev_solution = opt_u.copy()

        raw_steer = float(opt_u[0])
        raw_accel = float(opt_u[1])

        # Clamping
        final_steer, final_accel = self.clamp_actuators(raw_steer, raw_accel, dt=dt)
        solve_time = (time.perf_counter() - t0) * 1000.0

        # Rollout predicted trajectory
        pred_traj = np.zeros((self.np_steps, 2))
        px, py, ppsi, pv = vehicle_x, vehicle_y, vehicle_theta, vehicle_v
        for i in range(self.np_steps):
            d_i = opt_u[2 * i]
            a_i = opt_u[2 * i + 1]
            b_i = math.atan((lr / L) * math.tan(d_i))
            px += pv * math.cos(ppsi + b_i) * dt_opt
            py += pv * math.sin(ppsi + b_i) * dt_opt
            ppsi += (pv * math.cos(b_i) / L) * math.tan(d_i) * dt_opt
            pv += a_i * dt_opt
            pred_traj[i] = [px, py]

        p_ref = reference_path[closest_idx]
        e_y = float(-math.sin(ref_psi[0]) * (vehicle_x - p_ref[0]) + math.cos(ref_psi[0]) * (vehicle_y - p_ref[1]))
        e_psi = float(wrap_angle(vehicle_theta - ref_psi[0]))

        return ControlCommand(
            steering_angle_rad=final_steer,
            acceleration_mps2=final_accel,
            target_velocity_mps=ref_v[0],
            cross_track_error_m=e_y,
            heading_error_rad=e_psi,
            is_valid=res.success,
            solve_time_ms=solve_time,
            predicted_trajectory=pred_traj,
            diagnostics={"sqp_success": res.success, "iterations": res.nit, "cost": float(res.fun)},
        )
