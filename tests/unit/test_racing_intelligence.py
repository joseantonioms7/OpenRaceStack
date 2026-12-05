"""
Unit and integration test suite for OpenRaceStack Autonomous Racing Intelligence.

Verifies:
1. Trajectory Planning (GlobalPathPlanner, GeometricRacingLine, TimeOptimalTrajectoryPlanner).
2. Dynamic Feasibility Validation (DynamicFeasibilityValidator).
3. Lateral and Longitudinal Controllers (PID, Pure Pursuit, Stanley, LQR, Frenet MPC, NMPC, Adaptive MPC).
4. Closed-loop evaluation and benchmarking across dynamic bicycle models.
"""

import numpy as np
import pytest

from Localization.core.adaptive_mpc import AdaptiveMPCConfig, AdaptiveMPCController
from Localization.core.controller_evaluation import ControllerEvaluator, ControllerScorecard
from Localization.core.controller_interface import ControlCommand
from Localization.core.dynamics import F1TENTH_PARAMS, DynamicBicycleModel
from Localization.core.frenet_mpc import FrenetMPCConfig, FrenetMPCController
from Localization.core.lqr import LQRConfig, LQRController
from Localization.core.nmpc import NMPCConfig, NonlinearMPCController
from Localization.core.pid import PIDConfig, PIDController
from Localization.core.pure_pursuit import PurePursuitConfig, PurePursuitController
from Localization.core.stanley import StanleyConfig, StanleyController
from Localization.core.sys_id import SysIdEstimate
from Localization.core.trajectory_planning import (
    DynamicFeasibilityValidator,
    FeasibilityReport,
    GeometricRacingLine,
    GlobalPathPlanner,
    PlannedTrajectory,
    TimeOptimalTrajectoryPlanner,
)


@pytest.fixture
def circular_track_data():
    """Generates a synthetic oval race track with inner/outer boundaries."""
    n_pts = 100
    angles = np.linspace(0, 2 * np.pi, n_pts, endpoint=False)
    # Oval: semi-major a=20, semi-minor b=10
    a, b = 25.0, 15.0
    cx = a * np.cos(angles)
    cy = b * np.sin(angles)
    centerline = np.column_stack([cx, cy])

    track_half_width = 1.5
    # Calculate normals
    dx = -a * np.sin(angles)
    dy = b * np.cos(angles)
    norm = np.sqrt(dx**2 + dy**2)
    nx = -dy / norm
    ny = dx / norm

    left_bound = np.column_stack([cx + nx * track_half_width, cy + ny * track_half_width])
    right_bound = np.column_stack([cx - nx * track_half_width, cy - ny * track_half_width])

    return centerline, left_bound, right_bound


# -------------------------------------------------------------------------
# 1. Trajectory Planning & Racing Line Tests
# -------------------------------------------------------------------------

def test_global_path_planner_spline(circular_track_data):
    """Verifies cubic B-spline smoothing and arc-length parameterization."""
    centerline, _, _ = circular_track_data
    planner = GlobalPathPlanner(ds=0.5, smoothing_weight=1.0)
    traj = planner.plan(centerline, target_speed_mps=6.0)

    assert isinstance(traj, PlannedTrajectory)
    assert len(traj.waypoints) > len(centerline)
    assert len(traj.headings) == len(traj.waypoints)
    assert len(traj.curvatures) == len(traj.waypoints)
    assert len(traj.velocities) == len(traj.waypoints)
    assert traj.total_length_m > 50.0
    assert (traj.velocities == 6.0).all()
    # Check curvature is bounded for an ellipse
    assert np.all(np.abs(traj.curvatures) < 2.0)


def test_geometric_racing_line_optimization(circular_track_data):
    """Verifies geometric racing line lateral displacement optimization."""
    centerline, left_bound, right_bound = circular_track_data
    optimizer = GeometricRacingLine(track_half_width_m=1.4)
    raceline = optimizer.optimize(centerline, left_boundary=left_bound, right_boundary=right_bound)

    assert isinstance(raceline, PlannedTrajectory)
    assert len(raceline.waypoints) == len(centerline)
    # Check lateral offsets stay strictly within bounds
    lateral_offsets = np.linalg.norm(raceline.waypoints - centerline, axis=1)
    assert np.all(lateral_offsets <= 1.45)


def test_time_optimal_trajectory_planner(circular_track_data):
    """Verifies forward-backward velocity profiling respecting friction circle limits."""
    centerline, _, _ = circular_track_data
    planner = TimeOptimalTrajectoryPlanner(
        max_speed_mps=12.0,
        max_lateral_accel_mps2=8.0,
        max_longitudinal_accel_mps2=5.0,
        max_decel_mps2=-6.0,
    )
    traj = planner.plan(centerline)

    assert isinstance(traj, PlannedTrajectory)
    assert len(traj.velocities) == len(centerline)
    # Velocities must never exceed max_speed_mps
    assert np.all(traj.velocities <= 12.0 + 1e-5)
    # Speeds in high-curvature sections must be throttled down
    max_curv_idx = int(np.argmax(np.abs(traj.curvatures)))
    assert traj.velocities[max_curv_idx] < 12.0
    # Times must be strictly monotonically increasing
    assert np.all(np.diff(traj.timestamps_s) > 0.0)


def test_dynamic_feasibility_validator(circular_track_data):
    """Verifies detection of dynamic feasibility and physical constraint violations."""
    centerline, left_bound, right_bound = circular_track_data
    planner = TimeOptimalTrajectoryPlanner(max_speed_mps=5.0)
    traj = planner.plan(centerline)

    validator = DynamicFeasibilityValidator(
        params=F1TENTH_PARAMS,
        left_boundary=left_bound,
        right_boundary=right_bound,
    )
    report = validator.validate(traj)

    assert isinstance(report, FeasibilityReport)
    assert report.is_feasible
    assert len(report.violations) == 0
    assert report.max_friction_utilization < 1.0

    # Intentionally violate speed to test friction exceedance detection
    traj_overspeed = PlannedTrajectory(
        waypoints=traj.waypoints,
        velocities=np.full_like(traj.velocities, 50.0),  # Extreme speed
        headings=traj.headings,
        curvatures=traj.curvatures,
        s_m=traj.s_m,
    )
    report_bad = validator.validate(traj_overspeed)
    assert not report_bad.is_feasible
    assert any("Friction circle" in v for v in report_bad.violations)


# -------------------------------------------------------------------------
# 2. Control Algorithms Unit Tests
# -------------------------------------------------------------------------

def test_pid_controller_tracking():
    """Verifies PID controller tracking, anti-windup, and input validation."""
    pid = PIDController(config=PIDConfig(kp_lat=1.5, ki_lat=0.05, kd_lat=0.2), params=F1TENTH_PARAMS)
    assert pid.controller_name == "pid"

    path = np.column_stack([np.linspace(0, 50, 50), np.zeros(50)])
    # Vehicle placed at y = 0.5 (positive lateral error)
    cmd = pid.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.5,
        vehicle_theta=0.0,
        vehicle_v=3.0,
        reference_path=path,
        reference_velocities=np.full(50, 4.0),
        dt=0.05,
    )

    assert isinstance(cmd, ControlCommand)
    assert cmd.is_valid
    # Steering should steer right (negative angle) to correct positive offset
    assert cmd.steering_angle_rad < 0.0
    # Acceleration should be positive to reach target speed 4.0 from 3.0
    assert cmd.acceleration_mps2 > 0.0
    assert cmd.solve_time_ms >= 0.0

    # Input validation fallback
    bad_cmd = pid.compute_control(
        vehicle_x=float("nan"),
        vehicle_y=0.0,
        vehicle_theta=0.0,
        vehicle_v=3.0,
        reference_path=path,
    )
    assert not bad_cmd.is_valid
    assert bad_cmd.acceleration_mps2 == F1TENTH_PARAMS.max_decel * 0.5


def test_pure_pursuit_conformance():
    """Verifies PurePursuitController produces compliant telemetry and lookahead scaling."""
    pp = PurePursuitController(config=PurePursuitConfig(wheelbase_m=0.33, min_lookahead_m=0.8))
    assert pp.controller_name == "pure_pursuit"

    path = np.column_stack([np.linspace(0, 30, 30), np.zeros(30)])
    cmd = pp.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.2,
        vehicle_theta=0.0,
        vehicle_v=2.0,
        reference_path=path,
        reference_velocities=np.full(30, 3.0),
    )

    assert cmd.steering_angle_rad < 0.0
    assert cmd.target_velocity_mps == 3.0
    assert cmd.solve_time_ms >= 0.0


def test_stanley_conformance():
    """Verifies StanleyController computes front-axle non-linear steering correction."""
    stanley = StanleyController(config=StanleyConfig(k_e=1.5, k_yaw=1.0), wheelbase_m=0.33)
    assert stanley.controller_name == "stanley"

    path = np.column_stack([np.linspace(0, 30, 30), np.zeros(30)])
    cmd = stanley.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.3,
        vehicle_theta=0.0,
        vehicle_v=2.5,
        reference_path=path,
        reference_velocities=np.full(30, 4.0),
    )

    assert cmd.steering_angle_rad < 0.0
    assert cmd.cross_track_error_m != 0.0
    assert cmd.target_velocity_mps == 4.0


def test_lqr_controller_riccati_stability():
    """Verifies LQR gain calculation via discrete ARE and stable closed-loop pole placement."""
    lqr = LQRController(
        config=LQRConfig(q_ey=4.0, q_epsi=2.0, r_steer=1.0),
        params=F1TENTH_PARAMS,
    )
    assert lqr.controller_name == "lqr"

    # Verify discrete ARE gain matrix computation
    K = lqr._compute_lqr_gain(v=4.0, dt=0.05)
    assert K.shape == (1, 2)
    assert K[0, 0] > 0.0  # Positive gain on lateral cross-track error
    assert K[0, 1] > 0.0  # Positive gain on heading error

    # Closed-loop tracking execution
    path = np.column_stack([np.linspace(0, 30, 30), np.zeros(30)])
    cmd = lqr.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.4,
        vehicle_theta=0.0,
        vehicle_v=4.0,
        reference_path=path,
        reference_velocities=np.full(30, 4.0),
    )

    assert cmd.is_valid
    assert cmd.steering_angle_rad < 0.0


def test_nonlinear_mpc_controller_convergence():
    """Verifies Nonlinear MPC optimization rollout and constraint adherence."""
    nmpc = NonlinearMPCController(
        config=NMPCConfig(N=6, dt=0.05, max_iter=20),
        params=F1TENTH_PARAMS,
    )
    assert nmpc.controller_name == "nmpc"

    path = np.column_stack([np.linspace(0, 30, 50), np.sin(np.linspace(0, 3, 50))])
    cmd = nmpc.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.2,
        vehicle_theta=0.0,
        vehicle_v=3.0,
        reference_path=path,
        reference_velocities=np.full(50, 3.5),
        dt=0.05,
    )

    assert cmd.is_valid
    assert abs(cmd.steering_angle_rad) <= F1TENTH_PARAMS.max_steering_angle
    assert cmd.acceleration_mps2 <= F1TENTH_PARAMS.max_accel
    assert cmd.predicted_trajectory is not None
    assert len(cmd.predicted_trajectory) == 6  # N horizon states


def test_adaptive_mpc_parameter_adaptation():
    """Verifies Adaptive MPC dynamic update with estimated parameters and friction limits."""
    ampc = AdaptiveMPCController(
        config=AdaptiveMPCConfig(N=6, dt=0.05),
        params=F1TENTH_PARAMS,
    )
    assert ampc.controller_name == "adaptive_mpc"

    # Provide updated SysId estimate with low tire friction
    low_mu_estimate = SysIdEstimate(
        c_alpha_f=45.0,
        c_alpha_r=50.0,
        mu_peak=0.55,
        method="Recursive Least Squares",
    )
    ampc.update_from_sys_id(low_mu_estimate)
    assert ampc.current_mu == 0.55

    path = np.column_stack([np.linspace(0, 30, 50), np.zeros(50)])
    cmd = ampc.compute_control(
        vehicle_x=0.0,
        vehicle_y=0.2,
        vehicle_theta=0.0,
        vehicle_v=4.0,
        reference_path=path,
        reference_velocities=np.full(50, 4.0),
    )
    assert cmd.is_valid
    assert cmd.diagnostics.get("adapted_mu") == 0.55


# -------------------------------------------------------------------------
# 3. Closed-Loop Evaluation & Benchmarking Tests
# -------------------------------------------------------------------------

@pytest.mark.parametrize("controller_type", ["pid", "pure_pursuit", "stanley", "lqr", "nmpc", "adaptive_mpc"])
def test_controller_closed_loop_rollout(circular_track_data, controller_type):
    """Tests closed-loop simulation rollout with dynamic bicycle model for all controllers."""
    centerline, _, _ = circular_track_data
    planner = GlobalPathPlanner(ds=0.5)
    traj = planner.plan(centerline, target_speed_mps=3.5)

    params = F1TENTH_PARAMS
    dyn_model = DynamicBicycleModel(params)
    evaluator = ControllerEvaluator(dyn_model)

    if controller_type == "pid":
        ctrl = PIDController(params=params)
    elif controller_type == "pure_pursuit":
        ctrl = PurePursuitController(PurePursuitConfig(wheelbase_m=params.wheelbase))
    elif controller_type == "stanley":
        ctrl = StanleyController(wheelbase_m=params.wheelbase)
    elif controller_type == "lqr":
        ctrl = LQRController(params=params)
    elif controller_type == "nmpc":
        ctrl = NonlinearMPCController(config=NMPCConfig(N=5, max_iter=15), params=params)
    elif controller_type == "adaptive_mpc":
        ctrl = AdaptiveMPCController(config=AdaptiveMPCConfig(N=5, max_iter=15), params=params)

    scorecard = evaluator.evaluate(
        controller=ctrl,
        reference_path=traj.waypoints,
        reference_velocities=traj.velocities,
        reference_headings=traj.headings,
        reference_curvatures=traj.curvatures,
        duration_s=2.0,  # Short rollout for fast unit test
        dt=0.05,
    )

    assert isinstance(scorecard, ControllerScorecard)
    assert scorecard.is_stable
    assert scorecard.mean_solve_time_ms >= 0.0
    assert scorecard.max_cross_track_error_m < 3.0
    assert scorecard.rmse_cross_track_m >= 0.0


def test_frenet_mpc_closed_loop_rollout(circular_track_data):
    """Tests FrenetMPCController tracking performance."""
    centerline, _, _ = circular_track_data
    planner = GlobalPathPlanner(ds=0.5)
    traj = planner.plan(centerline, target_speed_mps=3.0)

    params = F1TENTH_PARAMS
    dyn_model = DynamicBicycleModel(params)
    evaluator = ControllerEvaluator(dyn_model)

    ctrl = FrenetMPCController(config=FrenetMPCConfig(horizon_steps=6, dt=0.05))
    scorecard = evaluator.evaluate(
        controller=ctrl,
        reference_path=traj.waypoints,
        reference_velocities=traj.velocities,
        reference_headings=traj.headings,
        reference_curvatures=traj.curvatures,
        duration_s=2.0,
        dt=0.05,
    )
    assert scorecard.is_stable
    assert scorecard.mean_solve_time_ms > 0.0


def test_global_path_planner_state_interfaces_and_obstacle_avoidance(circular_track_data):
    """Verifies GlobalPathPlanner accepts VehicleDynamicsState and deflects path around obstacles."""
    from Localization.core.dynamics import VehicleDynamicsState
    from Localization.core.frenet_planner import Obstacle

    centerline, _, _ = circular_track_data
    planner = GlobalPathPlanner(ds=0.5)
    veh_state = VehicleDynamicsState(x=centerline[0, 0], y=centerline[0, 1], psi=0.0, vx=7.5, vy=0.0, omega_z=0.0)

    baseline_traj = planner.plan(centerline, current_pose=veh_state)
    assert np.allclose(baseline_traj.velocities, 7.5)

    obs_pt = baseline_traj.waypoints[25]
    obs = Obstacle(x=float(obs_pt[0]), y=float(obs_pt[1]), radius=0.6)
    deflected_traj = planner.plan(centerline, current_pose=veh_state, obstacles=[obs])

    # Waypoints near the obstacle must deflect laterally away from the obstacle center
    min_dist_baseline = float(np.min(np.hypot(baseline_traj.waypoints[:, 0] - obs.x, baseline_traj.waypoints[:, 1] - obs.y)))
    min_dist_deflected = float(np.min(np.hypot(deflected_traj.waypoints[:, 0] - obs.x, deflected_traj.waypoints[:, 1] - obs.y)))
    assert min_dist_deflected > min_dist_baseline + 0.3


def test_full_8_stage_autonomous_racing_pipeline(circular_track_data):
    """
    Validates the complete end-to-end 8-stage v2.0 execution path:
    1. Vehicle Configuration (YAML load via VehicleParameterManager)
    2. Vehicle Abstraction (SimulatedVehicleInterface HAL)
    3. Vehicle Dynamics Model (DynamicBicycleModel)
    4. System Identification (OnlineVehicleSystemIdentifier)
    5. Model Adaptation (CrossPlatformAdaptationManager)
    6. Trajectory Planning (GlobalPathPlanner + TimeOptimalTrajectoryPlanner)
    7. Autonomous Controller (AdaptiveMPCController)
    8. Vehicle Command Execution (ControlCommand.to_vehicle_command -> HAL send_command)
    """
    from pathlib import Path

    from Localization.core.adaptation import CrossPlatformAdaptationManager
    from Localization.core.dynamics import VehicleDynamicsState, VehicleParameterManager
    from Localization.core.sys_id import OnlineVehicleSystemIdentifier
    from Localization.core.vehicle_interface import SimulatedVehicleInterface, VehicleStatus

    centerline, _, _ = circular_track_data

    # Stage 1 & 2: Load YAML config and initialize HAL & Dynamics
    param_mgr = VehicleParameterManager()
    params = param_mgr.load_from_file(Path("configs/vehicles/f1tenth.yaml"))
    hal = SimulatedVehicleInterface(params=params, initial_speed_mps=4.0, seed=42)
    assert hal.connect() is True
    assert hal.status == VehicleStatus.READY

    init_heading = float(np.arctan2(centerline[1, 1] - centerline[0, 1], centerline[1, 0] - centerline[0, 0]))
    hal.reset(
        initial_state=VehicleDynamicsState(
            x=float(centerline[0, 0]),
            y=float(centerline[0, 1]),
            psi=init_heading,
            vx=4.0,
            vy=0.0,
            omega_z=0.0,
        )
    )

    # Stage 4 & 5: System Identification & Model Adaptation Layer
    sys_id = OnlineVehicleSystemIdentifier(params=params, forgetting_factor=0.98)
    adapt_mgr = CrossPlatformAdaptationManager(vehicle_config=params, identifier=sys_id)

    # Stage 6: Trajectory Planning consuming VehicleDynamicsState
    global_planner = GlobalPathPlanner(ds=0.5)
    coarse_traj = global_planner.plan(centerline, current_pose=hal.state)
    speed_planner = TimeOptimalTrajectoryPlanner(max_speed_mps=7.0, params=params)
    planned_traj = speed_planner.plan(coarse_traj.waypoints)

    # Stage 7: Adaptive Controller
    controller = AdaptiveMPCController(config=AdaptiveMPCConfig(N=6, dt=0.05), params=params)

    # Stage 8: Closed-loop execution over 25 steps
    for _ in range(25):
        telemetry = hal.receive_telemetry()
        st = hal.state

        # Update SysId & Adaptation from live telemetry
        est = sys_id.update_from_telemetry(
            vx=st.vx,
            vy=st.vy,
            omega_z=telemetry.yaw_rate_radps,
            steer_angle=telemetry.steering_angle_rad,
            ay_measured=telemetry.accel_y_mps2,
            ax_measured=telemetry.accel_x_mps2,
            dt=0.02,
        )
        adapt_mgr.update_vehicle_model(est)
        controller.update_from_sys_id(est)

        # Compute control action from planned trajectory
        ctrl_cmd = controller.compute_control(
            vehicle_x=st.x,
            vehicle_y=st.y,
            vehicle_theta=st.psi,
            vehicle_v=st.vx,
            reference_path=planned_traj.waypoints,
            reference_velocities=planned_traj.velocities,
            reference_headings=planned_traj.headings,
            reference_curvatures=planned_traj.curvatures,
            dt=0.02,
        )
        assert ctrl_cmd.is_valid

        # Convert to HAL VehicleControlCommand and dispatch to vehicle
        veh_cmd = ctrl_cmd.to_vehicle_command(max_accel=params.max_accel, max_decel=params.max_decel)
        assert hal.send_command(veh_cmd) is True
        assert hal.status == VehicleStatus.ARMED_AUTONOMOUS
        assert abs(ctrl_cmd.cross_track_error_m) < 2.0

    hal.disconnect()
    assert hal.status == VehicleStatus.DISCONNECTED

