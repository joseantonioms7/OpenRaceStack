"""
Unit Tests for Cross-Platform Vehicle Dynamics Adaptation, Bayesian Optimization,
Uncertainty Quantification, and Model Mismatch Detection.
"""

import math

import numpy as np

from Localization.core.adaptation import (
    CrossPlatformAdaptationManager,
    MismatchSeverity,
    ModelMismatchDetector,
    run_adaptation_comparison_experiment,
)
from Localization.core.dynamics import (
    F1TENTH_PARAMS,
    DynamicBicycleModel,
    DynamicControlInput,
    LinearTireModel,
    VehicleDynamicsState,
)
from Localization.core.frenet_mpc import FrenetMPCConfig
from Localization.core.pure_pursuit import PurePursuitConfig
from Localization.core.stanley import StanleyConfig
from Localization.core.sys_id import (
    BatchSystemIdentifier,
    BayesianOptimizationIdentifier,
    OnlineVehicleSystemIdentifier,
    SysIdEstimate,
    SystemIdentifier,
    UncertaintyQuantifier,
)

# ============================================================================
# SYSTEM IDENTIFIER ABSTRACTION (ABC) POLYMORPHISM
# ============================================================================

def test_system_identifier_polymorphism():
    """Verify swappable system identification algorithms implement common interface."""
    batch_id: SystemIdentifier = BatchSystemIdentifier(F1TENTH_PARAMS)
    online_id: SystemIdentifier = OnlineVehicleSystemIdentifier(F1TENTH_PARAMS)
    bo_id: SystemIdentifier = BayesianOptimizationIdentifier(F1TENTH_PARAMS, n_initial_samples=3, n_iterations=3)

    assert batch_id.method_name == "batch_least_squares"
    assert online_id.method_name == "recursive_least_squares"
    assert bo_id.method_name == "bayesian_optimization"

    # Covariance uncertainty matrices
    assert batch_id.estimate_uncertainty().shape == (2, 2)
    assert online_id.estimate_uncertainty().shape == (2, 2)
    assert bo_id.estimate_uncertainty().shape == (3, 3)


# ============================================================================
# BAYESIAN OPTIMIZATION IDENTIFICATION
# ============================================================================

def test_bayesian_optimization_parameter_identification():
    """Verify Bayesian Optimization minimizes trajectory simulation error to estimate parameters."""
    c_true = 25.0
    mu_true = 0.60
    true_tire = LinearTireModel(cornering_stiffness_n_rad=c_true, friction_coeff=mu_true)
    true_model = DynamicBicycleModel(params=F1TENTH_PARAMS, front_tire=true_tire, rear_tire=true_tire)

    init_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=5.0, vy=0.0, omega_z=0.0)
    dt = 0.05
    controls = [
        DynamicControlInput(steering_angle=0.10 * math.sin(i * 0.2), acceleration=0.1)
        for i in range(12)
    ]

    measured_states = []
    st = init_state
    for u in controls:
        st = true_model.step_rk4(st, u, dt=dt)
        measured_states.append(st)

    bo_id = BayesianOptimizationIdentifier(
        base_params=F1TENTH_PARAMS,
        n_initial_samples=4,
        n_iterations=6,
        random_seed=42,
    )
    estimate = bo_id.identify_from_trajectory(
        initial_state=init_state,
        controls=controls,
        measured_states=measured_states,
        param_bounds={
            "c_alpha_f": (15.0, 50.0),
            "c_alpha_r": (15.0, 50.0),
            "mu": (0.3, 1.2),
        },
        dt=dt,
    )

    assert isinstance(estimate, SysIdEstimate)
    assert estimate.method == "bayesian_optimization"
    assert 15.0 <= estimate.c_alpha_f <= 50.0
    assert 0.3 <= estimate.mu_peak <= 1.2
    assert len(bo_id.optimization_history) == 6
    assert estimate.uncertainty_trace > 0.0


# ============================================================================
# UNCERTAINTY QUANTIFICATION AND ENVELOPE PROPAGATION
# ============================================================================

def test_uncertainty_quantifier_confidence_intervals_and_envelope():
    """Verify confidence interval bounds and sensitivity trajectory envelope propagation."""
    cov = np.diag([4.0, 9.0])  # sigma_f = 2.0, sigma_r = 3.0
    est = SysIdEstimate(c_alpha_f=40.0, c_alpha_r=40.0, mu_peak=1.0, covariance=cov)

    ci = UncertaintyQuantifier.compute_confidence_intervals(est, confidence_level=0.95)
    assert "c_alpha_f" in ci
    assert "c_alpha_r" in ci
    # 40 - 1.96 * 2.0 ~ 36.08, 40 + 1.96 * 2.0 ~ 43.92
    assert math.isclose(ci["c_alpha_f"][0], 40.0 - 1.96 * 2.0, abs_tol=0.1)
    assert math.isclose(ci["c_alpha_f"][1], 40.0 + 1.96 * 2.0, abs_tol=0.1)

    # Trajectory uncertainty envelope
    model = DynamicBicycleModel(params=F1TENTH_PARAMS)
    init_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=5.0, vy=0.0, omega_z=0.0)
    controls = [DynamicControlInput(steering_angle=0.08, acceleration=0.0) for _ in range(10)]

    envelope = UncertaintyQuantifier.propagate_parameter_uncertainty(
        model=model,
        initial_state=init_state,
        controls=controls,
        covariance=cov,
        dt=0.05,
    )

    assert len(envelope) == 11
    assert envelope[0]["pos_sigma"] == 0.0
    # Positional uncertainty should grow over the prediction horizon
    assert envelope[-1]["pos_sigma"] > envelope[1]["pos_sigma"]
    assert envelope[-1]["x_upper"] > envelope[-1]["x"] > envelope[-1]["x_lower"]


# ============================================================================
# MODEL MISMATCH DETECTOR
# ============================================================================

def test_model_mismatch_detector_outlier_persistence():
    """Verify detector escalates from nominal to warning and critical mismatch on persistent errors."""
    detector = ModelMismatchDetector(
        pos_error_warning_m=0.20,
        pos_error_critical_m=0.50,
        persistence_steps=3,
    )

    pred = VehicleDynamicsState(x=10.0, y=2.0, psi=0.0, vx=5.0, vy=0.0, omega_z=0.0)

    # 1. Matching state -> Nominal
    obs_nominal = VehicleDynamicsState(x=10.05, y=2.02, psi=0.0, vx=5.0, vy=0.0, omega_z=0.0)
    ev1 = detector.check(pred, obs_nominal)
    assert ev1.severity == MismatchSeverity.NOMINAL

    # 2. Single moderate deviation -> Warning
    obs_warn = VehicleDynamicsState(x=10.25, y=2.0, psi=0.0, vx=5.0, vy=0.0, omega_z=0.0)
    ev2 = detector.check(pred, obs_warn)
    assert ev2.severity == MismatchSeverity.WARNING

    # 3. Persistent deviations -> Escalates to Critical Mismatch
    detector.check(pred, obs_warn)
    ev4 = detector.check(pred, obs_warn)  # 3rd consecutive outlier
    assert ev4.severity == MismatchSeverity.CRITICAL_MISMATCH
    assert len(detector.mismatch_history) > 0


# ============================================================================
# CROSS-PLATFORM ADAPTATION MANAGER
# ============================================================================

def test_cross_platform_adaptation_manager_multi_vehicle():
    """Verify cross-platform adaptation handles F1TENTH and RoboRacer configurations."""
    # F1TENTH
    mgr = CrossPlatformAdaptationManager(vehicle_config="f1tenth", nominal_mu=1.0)
    assert mgr.params.mass == 3.50
    assert mgr.params.wheelbase == 0.33

    # Swap to RoboRacer
    mgr.load_vehicle("roboracer")
    assert mgr.params.mass == 1.85
    assert mgr.params.wheelbase == 0.165

    # Update model with newly identified degraded parameters
    est = SysIdEstimate(c_alpha_f=16.0, c_alpha_r=18.0, mu_peak=0.55, method="recursive_least_squares")
    updated_model = mgr.update_vehicle_model(est)

    assert updated_model.params.tire_c_alpha_f == 16.0
    assert updated_model.params.tire_mu == 0.55

    # Adapt controllers
    pp_base = PurePursuitConfig(wheelbase_m=0.165, max_accel_mps2=4.0, min_lookahead_m=0.3)
    stanley_base = StanleyConfig(k_e=1.5, k_soft=1.0)
    mpc_base = FrenetMPCConfig(wheelbase_m=0.165, max_accel_mps2=4.0, max_decel_mps2=-6.0)

    mgr.adaptation_manager.update_from_estimate(est)
    pp_adapted = mgr.adapt_pure_pursuit(pp_base)
    stanley_adapted = mgr.adapt_stanley(stanley_base)
    mpc_adapted = mgr.adapt_mpc(mpc_base)

    # Controller limits should derate under degraded friction
    assert pp_adapted.max_accel_mps2 < pp_base.max_accel_mps2
    assert pp_adapted.min_lookahead_m > pp_base.min_lookahead_m
    assert stanley_adapted.k_e < stanley_base.k_e
    assert mpc_adapted.max_accel_mps2 < mpc_base.max_accel_mps2


# ============================================================================
# REPRODUCIBLE EXPERIMENT VERIFICATION (F1TENTH & ROBORACER)
# ============================================================================

def test_run_adaptation_comparison_experiment_f1tenth_and_roboracer():
    """Verify reproducible 4-regime adaptation benchmarks on F1TENTH and RoboRacer."""
    for vehicle in ["f1tenth", "roboracer"]:
        results = run_adaptation_comparison_experiment(
            vehicle_name=vehicle,
            true_friction_drop=0.45,
            sim_time_s=1.5,
            dt=0.02,
            random_seed=123,
        )

        assert "baseline" in results
        assert "manual" in results
        assert "automatic_sysid" in results
        assert "adaptive" in results

        b = results["baseline"]
        auto = results["automatic_sysid"]
        ad = results["adaptive"]

        # 1. Baseline must have highest parameter error (122.2% from assuming nominal 1.0 vs true 0.45)
        assert b.parameter_error_pct > 100.0

        # 2. Adaptive model and Automatic SysId must reduce prediction RMSE below baseline
        assert ad.final_rmse_pos_m < b.final_rmse_pos_m
        assert ad.rmse_reduction_pct > 30.0
        assert auto.final_rmse_pos_m < b.final_rmse_pos_m
        assert auto.rmse_reduction_pct > 25.0

        # 3. Automatic SysId calibration time must be sub-50 ms
        assert auto.calibration_time_ms < 50.0

        # 4. Computational cost per step must be sub-millisecond (< 1000 microseconds)
        assert ad.computation_cost_us < 1000.0
        assert b.computation_cost_us < 1000.0


def test_update_vehicle_model_rejects_invalid_estimate():
    """Verify CrossPlatformAdaptationManager safely rejects non-physical or NaN estimates."""
    import pytest

    mgr = CrossPlatformAdaptationManager("f1tenth")
    bad_est = SysIdEstimate(c_alpha_f=-10.0, c_alpha_r=45.0, mu_peak=0.8)
    with pytest.raises(ValueError, match="Rejected invalid or non-physical SysIdEstimate"):
        mgr.update_vehicle_model(bad_est, reject_invalid=True)

    # When reject_invalid=False, preserves existing model without crashing
    prev_model = mgr.current_model
    returned_model = mgr.update_vehicle_model(bad_est, reject_invalid=False)
    assert returned_model is prev_model

