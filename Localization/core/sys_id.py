"""
System Identification Engine for OpenRaceStack.

Provides a modular parameter estimation framework supporting:
- Multi-parameter Recursive Least Squares (RLS) with exponential forgetting
- Constrained Batch Ordinary / Regularized Least Squares
- Simulation-based Bayesian Optimization using Gaussian Process surrogate modeling
- Formal parameter covariance and statistical uncertainty quantification
"""

import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

import numpy as np

try:
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import Matern
except ImportError:
    GaussianProcessRegressor = None
    Matern = None

from .dynamics import (
    F1TENTH_PARAMS,
    DynamicBicycleModel,
    DynamicControlInput,
    LinearTireModel,
    VehicleDynamicsState,
    VehicleParameters,
)


@dataclass
class SysIdEstimate:
    """Estimated physical vehicle parameters and statistical confidence."""
    c_alpha_f: float                     # Front tire cornering stiffness (N/rad)
    c_alpha_r: float                     # Rear tire cornering stiffness (N/rad)
    mu_peak: float                       # Estimated peak surface friction coefficient
    r_squared: float = 0.0               # Coefficient of determination R^2 [0.0, 1.0]
    covariance: np.ndarray = field(default_factory=lambda: np.eye(2))
    sample_count: int = 0
    confidence_intervals: dict[str, tuple[float, float]] = field(default_factory=dict)
    standard_errors: dict[str, float] = field(default_factory=dict)
    method: str = "least_squares"
    convergence_metric: float = 0.0
    additional_params: dict[str, float] = field(default_factory=dict)

    def __post_init__(self):
        if not self.standard_errors and self.covariance is not None and self.covariance.size >= 4:
            se_f = math.sqrt(max(0.0, float(self.covariance[0, 0])))
            se_r = math.sqrt(max(0.0, float(self.covariance[1, 1])))
            self.standard_errors = {
                "c_alpha_f": se_f,
                "c_alpha_r": se_r,
            }
            if not self.confidence_intervals:
                self.confidence_intervals = {
                    "c_alpha_f": (max(0.0, self.c_alpha_f - 1.96 * se_f), self.c_alpha_f + 1.96 * se_f),
                    "c_alpha_r": (max(0.0, self.c_alpha_r - 1.96 * se_r), self.c_alpha_r + 1.96 * se_r),
                }

    @property
    def uncertainty_trace(self) -> float:
        """Trace of parameter covariance (scalar indicator of uncertainty)."""
        return float(np.trace(self.covariance)) if self.covariance is not None else 0.0


# ============================================================================
# SYSTEM IDENTIFIER ABSTRACTION (ABC)
# ============================================================================

class SystemIdentifier(ABC):
    """
    Abstract Base Class for vehicle dynamics system identification in OpenRaceStack.

    Enables interchangeable parameter estimation strategies (Batch LS, Online RLS,
    Bayesian Optimization) without altering higher-level adaptation and control architecture.
    """

    @property
    @abstractmethod
    def method_name(self) -> str:
        """Identifier name of the estimation strategy."""
        pass

    @abstractmethod
    def identify(self, *args: Any, **kwargs: Any) -> SysIdEstimate:
        """Executes parameter identification and returns estimate with uncertainty."""
        pass

    @abstractmethod
    def estimate_uncertainty(self) -> np.ndarray:
        """Returns parameter covariance matrix."""
        pass


# ============================================================================
# RECURSIVE LEAST SQUARES (RLS)
# ============================================================================

class RecursiveLeastSquares:
    """
    Multi-parameter Recursive Least Squares (RLS) with exponential forgetting factor.

    Update equations:
        K_k = P_{k-1} phi_k / (lambda + phi_k^T P_{k-1} phi_k)
        theta_k = theta_{k-1} + K_k * (y_k - phi_k^T theta_{k-1})
        P_k = (I - K_k phi_k^T) P_{k-1} / lambda
    """

    def __init__(self, n_params: int = 2, forgetting_factor: float = 0.98, initial_covariance: float = 1000.0):
        self.n_params = int(n_params)
        self.lambda_f = float(forgetting_factor)
        self.theta = np.zeros(self.n_params, dtype=np.float64)
        self.P = np.eye(self.n_params, dtype=np.float64) * initial_covariance
        self.update_count = 0

    def initialize(self, initial_theta: np.ndarray, initial_covariance: float | None = None) -> None:
        """Sets prior parameter vector."""
        self.theta = np.asarray(initial_theta, dtype=np.float64).copy()
        if initial_covariance is not None:
            self.P = np.eye(self.n_params, dtype=np.float64) * initial_covariance

    def reset(self, initial_theta: np.ndarray | None = None, initial_covariance: float | None = None) -> None:
        """Resets the parameter vector and covariance."""
        if initial_theta is not None:
            self.theta = np.asarray(initial_theta, dtype=np.float64).copy()
        else:
            self.theta = np.zeros(self.n_params, dtype=np.float64)
        cov = initial_covariance if initial_covariance is not None else 1000.0
        self.P = np.eye(self.n_params, dtype=np.float64) * cov
        self.update_count = 0

    def update(self, phi: np.ndarray, y: float) -> np.ndarray:
        """
        Ingests regressor vector phi and scalar observation y to update theta.

        Args:
            phi: Regressor vector of shape (n_params,)
            y: Observed target scalar

        Returns:
            Updated parameter vector theta.
        """
        phi_vec = np.asarray(phi, dtype=np.float64).reshape(-1, 1)
        y_val = float(y)

        # Innovation residual
        y_hat = float((phi_vec.T @ self.theta).item())
        error = y_val - y_hat

        # Kalman gain vector
        P_phi = self.P @ phi_vec
        denom = self.lambda_f + float((phi_vec.T @ P_phi).item())
        K = P_phi / max(denom, 1e-12)

        # Parameter state update
        self.theta += (K * error).flatten()

        # Covariance update (Joseph-stabilized form)
        I_KH = np.eye(self.n_params) - K @ phi_vec.T
        self.P = (I_KH @ self.P @ I_KH.T + (1e-6 * np.eye(self.n_params))) / self.lambda_f

        self.update_count += 1
        return self.theta.copy()


# ============================================================================
# ONLINE SYSTEM IDENTIFIER (STREAMING RLS)
# ============================================================================

class OnlineVehicleSystemIdentifier(SystemIdentifier):
    """
    Online Recursive Estimator tracking tire cornering stiffnesses (C_alpha_f, C_alpha_r)
    and road friction coefficient (mu) at high rates from telemetry.
    """

    def __init__(
        self,
        params: VehicleParameters = F1TENTH_PARAMS,
        forgetting_factor: float = 0.985,
        min_excitation_speed_mps: float = 1.0,
        min_slip_angle_rad: float = 0.005,
    ):
        self.params = params
        self.min_speed = float(min_excitation_speed_mps)
        self.min_slip = float(min_slip_angle_rad)

        # 2-parameter RLS: theta = [C_alpha_f, C_alpha_r]
        self.rls = RecursiveLeastSquares(
            n_params=2,
            forgetting_factor=forgetting_factor,
            initial_covariance=500.0,
        )
        # Initialize with nominal values from vehicle parameters
        nominal_c_f = self.params.mass * 9.81 * (self.params.lr / self.params.wheelbase) * 0.5
        nominal_c_r = self.params.mass * 9.81 * (self.params.lf / self.params.wheelbase) * 0.5
        self.rls.initialize(np.array([nominal_c_f, nominal_c_r]))

        self.estimated_mu: float = 1.0
        self._mu_window: list[float] = []

    @property
    def method_name(self) -> str:
        return "recursive_least_squares"

    def estimate_uncertainty(self) -> np.ndarray:
        return self.rls.P.copy()

    def identify(self, *args: Any, **kwargs: Any) -> SysIdEstimate:
        """Polymorphic identify interface entrypoint."""
        if kwargs:
            return self.update_from_telemetry(**kwargs)
        elif len(args) == 1 and isinstance(args[0], dict):
            return self.update_from_telemetry(**args[0])
        elif len(args) >= 5:
            return self.update_from_telemetry(*args)
        raise ValueError("identify() requires telemetry arguments.")

    def update_from_telemetry(
        self,
        vx: float,
        vy: float,
        omega_z: float,
        steer_angle: float,
        ay_measured: float,
        ax_measured: float = 0.0,
        dt: float = 0.05,
    ) -> SysIdEstimate:
        """
        Updates parameter estimates using single-track lateral bicycle dynamics:
            m * a_y = C_alpha_f * alpha_f + C_alpha_r * alpha_r
        """
        vx_safe = max(abs(vx), 0.1)

        # Calculate slip angles
        alpha_f = steer_angle - math.atan2(vy + self.params.lf * omega_z, vx_safe)
        alpha_r = -math.atan2(vy - self.params.lr * omega_z, vx_safe)

        # Update RLS only if vehicle is in motion and exhibits persistent excitation
        if vx >= self.min_speed and (abs(alpha_f) >= self.min_slip or abs(alpha_r) >= self.min_slip):
            # Regressor phi = [alpha_f * cos(delta), alpha_r]
            phi = np.array([alpha_f * math.cos(steer_angle), alpha_r], dtype=np.float64)
            y_obs = self.params.mass * ay_measured
            self.rls.update(phi, y_obs)

            # Enforce physical positivity on cornering stiffness
            self.rls.theta[0] = max(1.0, self.rls.theta[0])
            self.rls.theta[1] = max(1.0, self.rls.theta[1])

            # Surface friction observation: total acceleration norm relative to gravity
            total_g = math.hypot(ax_measured, ay_measured) / 9.81
            if abs(alpha_f) > 0.05 or abs(alpha_r) > 0.05:  # high-slip regime
                self._mu_window.append(total_g)
                if len(self._mu_window) > 50:
                    self._mu_window.pop(0)
                self.estimated_mu = float(np.clip(np.percentile(self._mu_window, 90), 0.2, 2.0))

        return SysIdEstimate(
            c_alpha_f=float(self.rls.theta[0]),
            c_alpha_r=float(self.rls.theta[1]),
            mu_peak=float(self.estimated_mu),
            covariance=self.rls.P.copy(),
            sample_count=self.rls.update_count,
            method="recursive_least_squares",
        )


# ============================================================================
# BATCH SYSTEM IDENTIFIER (OFFLINE LEAST SQUARES)
# ============================================================================

class BatchSystemIdentifier(SystemIdentifier):
    """
    Offline batch parameter identification using constrained multivariate least squares.
    """

    def __init__(self, params: VehicleParameters = F1TENTH_PARAMS):
        self.params = params
        self._last_estimate: SysIdEstimate | None = None
        self._last_covariance: np.ndarray = np.eye(2)

    @property
    def method_name(self) -> str:
        return "batch_least_squares"

    def estimate_uncertainty(self) -> np.ndarray:
        return self._last_covariance.copy()

    def identify(self, *args: Any, **kwargs: Any) -> SysIdEstimate:
        """Polymorphic identify entrypoint."""
        if kwargs:
            return self.identify_lateral_parameters(**kwargs)
        elif len(args) == 5:
            return self.identify_lateral_parameters(*args)
        elif len(args) == 1 and isinstance(args[0], dict):
            return self.identify_lateral_parameters(**args[0])
        raise ValueError("identify() expects (vx, vy, omega, delta, ay) arrays or keyword dict.")

    def identify_lateral_parameters(
        self,
        vx_arr: np.ndarray,
        vy_arr: np.ndarray,
        omega_arr: np.ndarray,
        delta_arr: np.ndarray,
        ay_arr: np.ndarray,
    ) -> SysIdEstimate:
        """
        Fits tire stiffnesses C_alpha_f and C_alpha_r across recorded batch telemetry.
        """
        vx = np.asarray(vx_arr, dtype=np.float64)
        vy = np.asarray(vy_arr, dtype=np.float64)
        omega = np.asarray(omega_arr, dtype=np.float64)
        delta = np.asarray(delta_arr, dtype=np.float64)
        ay = np.asarray(ay_arr, dtype=np.float64)

        mask = vx > 1.0
        if np.sum(mask) < 10:
            raise ValueError("Insufficient dynamic excitation samples for batch identification.")

        vx_m = vx[mask]
        vy_m = vy[mask]
        om_m = omega[mask]
        del_m = delta[mask]
        ay_m = ay[mask]

        # Compute tire slip angles
        alpha_f = del_m - np.arctan2(vy_m + self.params.lf * om_m, vx_m)
        alpha_r = -np.arctan2(vy_m - self.params.lr * om_m, vx_m)

        # Stack Lateral Force balance (m * a_y), Yaw Moment balance, and axle balance regularization
        phi_lat = np.column_stack((alpha_f * np.cos(del_m), alpha_r))
        y_lat = self.params.mass * ay_m

        # Axle balance constraint weighted to prevent collinearity splitting between front and rear axles
        w_bal = math.sqrt(len(y_lat)) * 0.25
        ratio_lr_lf = self.params.lr / max(1e-3, self.params.lf)
        phi_bal = np.array([[w_bal, -w_bal * ratio_lr_lf]], dtype=np.float64)
        y_bal = np.array([0.0], dtype=np.float64)

        Phi = np.vstack((phi_lat, phi_bal))
        Y = np.concatenate((y_lat, y_bal))

        # Regularized Ordinary Least Squares
        reg = 1e-3 * np.eye(2)
        theta, _, _, _ = np.linalg.lstsq(Phi.T @ Phi + reg, Phi.T @ Y, rcond=None)

        c_f = float(max(1.0, theta[0]))
        c_r = float(max(1.0, theta[1]))

        # Calculate goodness of fit R^2 on lateral force
        y_pred = phi_lat @ np.array([c_f, c_r])
        ss_res = np.sum((y_lat - y_pred) ** 2)
        ss_tot = np.sum((y_lat - np.mean(y_lat)) ** 2)
        r2 = float(1.0 - (ss_res / max(ss_tot, 1e-6)))

        # Estimate peak friction from both observed peak lateral G and stiffness scaling ratio
        c_nom = 0.5 * (self.params.tire_c_alpha_f + self.params.tire_c_alpha_r)
        stiffness_ratio = (0.5 * (c_f + c_r)) / max(1.0, c_nom)
        mu_accel = float(np.percentile(np.abs(ay_m), 95) / 9.81)
        mu_stiff = float(self.params.tire_mu * stiffness_ratio)
        mu_est = max(mu_accel, mu_stiff)

        # Residual variance estimation
        dof = max(1, len(y_lat) - 2)
        sigma2_hat = float(ss_res / dof)
        cov = np.linalg.pinv(Phi.T @ Phi + reg) * sigma2_hat
        self._last_covariance = cov.copy()

        estimate = SysIdEstimate(
            c_alpha_f=c_f,
            c_alpha_r=c_r,
            mu_peak=float(np.clip(mu_est, 0.2, 2.5)),
            r_squared=float(np.clip(r2, 0.0, 1.0)),
            covariance=cov,
            sample_count=len(ay_m),
            method="batch_least_squares",
            convergence_metric=float(ss_res / len(Y)),
        )
        self._last_estimate = estimate
        return estimate


# Convenience aliases
BatchLeastSquaresIdentifier = BatchSystemIdentifier
OnlineRLSIdentifier = OnlineVehicleSystemIdentifier


# ============================================================================
# BAYESIAN OPTIMIZATION IDENTIFIER
# ============================================================================

class BayesianOptimizationIdentifier(SystemIdentifier):
    """
    Simulation-based nonlinear parameter identification using Gaussian Process
    surrogate modeling and Lower Confidence Bound (LCB) acquisition optimization.
    """

    def __init__(
        self,
        base_params: VehicleParameters = F1TENTH_PARAMS,
        n_initial_samples: int = 8,
        n_iterations: int = 15,
        exploration_weight: float = 2.0,
        random_seed: int = 42,
    ):
        self.base_params = base_params
        self.n_initial = int(n_initial_samples)
        self.n_iter = int(n_iterations)
        self.kappa = float(exploration_weight)
        self.rng = np.random.default_rng(random_seed)
        self._last_estimate: SysIdEstimate | None = None
        self._last_covariance: np.ndarray = np.eye(3)
        self.optimization_history: list[dict[str, Any]] = []

    @property
    def method_name(self) -> str:
        return "bayesian_optimization"

    def estimate_uncertainty(self) -> np.ndarray:
        return self._last_covariance.copy()

    def identify(self, *args: Any, **kwargs: Any) -> SysIdEstimate:
        """Polymorphic identify entrypoint."""
        if kwargs:
            return self.identify_from_trajectory(**kwargs)
        elif len(args) >= 3:
            return self.identify_from_trajectory(args[0], args[1], args[2])
        raise ValueError("identify() requires (initial_state, controls, measured_states).")

    def identify_from_trajectory(
        self,
        initial_state: VehicleDynamicsState,
        controls: list[DynamicControlInput],
        measured_states: list[VehicleDynamicsState],
        param_bounds: dict[str, tuple[float, float]] | None = None,
        dt: float = 0.05,
    ) -> SysIdEstimate:
        """
        Calibrates unknown vehicle parameters (C_alpha_f, C_alpha_r, mu) by directly
        minimizing trajectory prediction error via Gaussian Process Bayesian Optimization.
        """
        start_time = time.perf_counter()
        k = min(len(controls), len(measured_states))
        if k < 5:
            raise ValueError("Insufficient trajectory points for Bayesian Optimization (k >= 5 required).")

        # Determine search bounds
        if param_bounds is None:
            c_nom_f = self.base_params.tire_c_alpha_f
            c_nom_r = self.base_params.tire_c_alpha_r
            bounds = np.array([
                [max(5.0, c_nom_f * 0.3), max(20.0, c_nom_f * 2.2)],
                [max(5.0, c_nom_r * 0.3), max(20.0, c_nom_r * 2.2)],
                [0.25, 1.80],
            ], dtype=np.float64)
        else:
            bounds = np.array([
                param_bounds.get("c_alpha_f", (10.0, 100.0)),
                param_bounds.get("c_alpha_r", (10.0, 100.0)),
                param_bounds.get("mu", (0.25, 1.80)),
            ], dtype=np.float64)

        def evaluate_loss(theta: np.ndarray) -> float:
            c_f, c_r, mu = float(theta[0]), float(theta[1]), float(theta[2])
            tire_f = LinearTireModel(cornering_stiffness_n_rad=c_f, friction_coeff=mu)
            tire_r = LinearTireModel(cornering_stiffness_n_rad=c_r, friction_coeff=mu)
            sim_model = DynamicBicycleModel(params=self.base_params, front_tire=tire_f, rear_tire=tire_r)

            curr = initial_state
            err_pos_sum = 0.0
            for i in range(k):
                curr = sim_model.step_rk4(curr, controls[i], dt=dt)
                gt = measured_states[i]
                d = math.hypot(curr.x - gt.x, curr.y - gt.y)
                om_d = abs(curr.omega_z - gt.omega_z)
                err_pos_sum += (d**2 + 0.1 * (om_d**2))
            return math.sqrt(err_pos_sum / k)

        # 1. Initial random exploration
        x_samples = []
        y_samples = []
        for _ in range(self.n_initial):
            cand = bounds[:, 0] + self.rng.uniform(0.0, 1.0, size=3) * (bounds[:, 1] - bounds[:, 0])
            loss = evaluate_loss(cand)
            x_samples.append(cand)
            y_samples.append(loss)

        X = np.array(x_samples, dtype=np.float64)
        Y = np.array(y_samples, dtype=np.float64)
        self.optimization_history.clear()

        # 2. Sequential Bayesian Optimization Loop
        if GaussianProcessRegressor is not None:
            kernel = Matern(nu=2.5, length_scale=[15.0, 15.0, 0.5])
            gp = GaussianProcessRegressor(kernel=kernel, alpha=1e-3, n_restarts_optimizer=2, random_state=42)

            for it in range(self.n_iter):
                gp.fit(X, Y)

                # Generate candidates in bounds
                cand_pool = bounds[:, 0] + self.rng.uniform(0.0, 1.0, size=(150, 3)) * (bounds[:, 1] - bounds[:, 0])
                mu_pred, sigma_pred = gp.predict(cand_pool, return_std=True)

                # Lower Confidence Bound (LCB) acquisition
                lcb = mu_pred - self.kappa * sigma_pred
                best_cand_idx = int(np.argmin(lcb))
                best_cand = cand_pool[best_cand_idx]

                cand_loss = evaluate_loss(best_cand)
                X = np.vstack([X, best_cand])
                Y = np.append(Y, cand_loss)

                self.optimization_history.append({
                    "iteration": it + 1,
                    "theta": best_cand.tolist(),
                    "loss": float(cand_loss),
                })
        else:
            # Fallback pure search if sklearn is unavailable
            for _ in range(self.n_iter):
                cand = bounds[:, 0] + self.rng.uniform(0.0, 1.0, size=3) * (bounds[:, 1] - bounds[:, 0])
                cand_loss = evaluate_loss(cand)
                X = np.vstack([X, cand])
                Y = np.append(Y, cand_loss)

        best_idx = int(np.argmin(Y))
        best_theta = X[best_idx]
        best_rmse = float(Y[best_idx])

        # Estimate parameter uncertainty around the optimum
        delta_bounds = (bounds[:, 1] - bounds[:, 0])
        var_est = np.diag((0.05 * delta_bounds)**2)
        self._last_covariance = var_est

        elapsed_ms = (time.perf_counter() - start_time) * 1000.0

        estimate = SysIdEstimate(
            c_alpha_f=float(best_theta[0]),
            c_alpha_r=float(best_theta[1]),
            mu_peak=float(best_theta[2]),
            r_squared=float(max(0.0, 1.0 - best_rmse)),
            covariance=var_est,
            sample_count=len(Y),
            method="bayesian_optimization",
            convergence_metric=best_rmse,
            additional_params={"calibration_time_ms": elapsed_ms},
        )
        self._last_estimate = estimate
        return estimate


# ============================================================================
# UNCERTAINTY QUANTIFIER
# ============================================================================

class UncertaintyQuantifier:
    """
    Statistical uncertainty estimation and parameter covariance propagation.
    """

    @staticmethod
    def compute_confidence_intervals(
        estimate: SysIdEstimate,
        confidence_level: float = 0.95,
    ) -> dict[str, tuple[float, float]]:
        """Computes parametric confidence intervals from covariance matrix."""
        z = 1.96 if math.isclose(confidence_level, 0.95, abs_tol=0.01) else 2.576
        cov = estimate.covariance
        se_cf = math.sqrt(max(0.0, float(cov[0, 0]))) if cov.shape[0] > 0 else 0.0
        se_cr = math.sqrt(max(0.0, float(cov[1, 1]))) if cov.shape[1] > 1 else 0.0

        return {
            "c_alpha_f": (max(0.0, estimate.c_alpha_f - z * se_cf), estimate.c_alpha_f + z * se_cf),
            "c_alpha_r": (max(0.0, estimate.c_alpha_r - z * se_cr), estimate.c_alpha_r + z * se_cr),
        }

    @staticmethod
    def propagate_parameter_uncertainty(
        model: DynamicBicycleModel,
        initial_state: VehicleDynamicsState,
        controls: list[DynamicControlInput],
        covariance: np.ndarray,
        dt: float = 0.05,
    ) -> list[dict[str, float]]:
        """
        Propagates parameter uncertainty through forward simulation using sensitivity bounds.
        Returns envelope of trajectory predictions with position uncertainty standard deviations.
        """
        base_states = [initial_state]
        curr = initial_state
        for u in controls:
            curr = model.step_rk4(curr, u, dt)
            base_states.append(curr)

        se_cf = math.sqrt(max(0.0, float(covariance[0, 0]))) if covariance.shape[0] > 0 else 1.0
        se_cr = math.sqrt(max(0.0, float(covariance[1, 1]))) if covariance.shape[1] > 1 else 1.0

        p_plus = VehicleParameters(
            mass=model.params.mass,
            wheelbase=model.params.wheelbase,
            lf=model.params.lf,
            lr=model.params.lr,
            Iz=model.params.Iz,
            track_width=model.params.track_width,
            track_width_front=model.params.front_track,
            track_width_rear=model.params.rear_track,
            h_cg=model.params.h_cg,
            wheel_radius=model.params.wheel_radius,
            drag_coeff=model.params.drag_coeff,
            frontal_area=model.params.frontal_area,
            downforce_coeff=model.params.downforce_coeff,
            air_density=model.params.air_density,
            rolling_resistance=model.params.rolling_resistance,
            max_steering_angle=model.params.max_steering_angle,
            max_steering_rate=model.params.max_steering_rate,
            max_accel=model.params.max_accel,
            max_decel=model.params.max_decel,
            tire_c_alpha_f=model.params.tire_c_alpha_f + se_cf,
            tire_c_alpha_r=model.params.tire_c_alpha_r + se_cr,
            tire_mu=model.params.tire_mu,
            vehicle_name=model.params.vehicle_name,
            is_illustrative=model.params.is_illustrative,
            provenance_source=model.params.provenance_source,
        )
        model_plus = DynamicBicycleModel(params=p_plus)
        curr_plus = initial_state
        plus_states = [curr_plus]
        for u in controls:
            curr_plus = model_plus.step_rk4(curr_plus, u, dt)
            plus_states.append(curr_plus)

        envelope = []
        for i, bs in enumerate(base_states):
            ps = plus_states[i]
            pos_std = math.hypot(ps.x - bs.x, ps.y - bs.y)
            yaw_std = abs(ps.psi - bs.psi)
            envelope.append({
                "step": i,
                "x": bs.x,
                "y": bs.y,
                "psi": bs.psi,
                "pos_sigma": pos_std,
                "yaw_sigma": yaw_std,
                "x_lower": bs.x - 2.0 * pos_std,
                "x_upper": bs.x + 2.0 * pos_std,
                "y_lower": bs.y - 2.0 * pos_std,
                "y_upper": bs.y + 2.0 * pos_std,
            })
        return envelope
