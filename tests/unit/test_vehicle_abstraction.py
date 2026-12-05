"""
Unit Tests for Vehicle Abstraction Interface, Dynamics Decomposition,
Parameter Management, and Validation Suite.
"""

import math
from pathlib import Path

from Localization.core.dynamics import (
    AV21_PARAMS,
    F1TENTH_PARAMS,
    ROBORACER_PARAMS,
    DynamicBicycleModel,
    DynamicControlInput,
    KinematicBicycleModel,
    KinematicVehicleState,
    VehicleDynamicsState,
    VehicleModel,
    VehicleModelValidator,
    VehicleParameterManager,
    VehicleParameters,
)

# ============================================================================
# VEHICLE PARAMETERS AND PROVENANCE
# ============================================================================

def test_vehicle_parameters_provenance_and_tracks():
    """Verify provenance metadata, illustrative flags, and distinct front/rear tracks."""
    # F1TENTH is verified physical spec
    assert F1TENTH_PARAMS.is_illustrative is False
    assert "F1TENTH" in F1TENTH_PARAMS.provenance_source
    assert F1TENTH_PARAMS.front_track == 0.20
    assert F1TENTH_PARAMS.rear_track == 0.20

    # RoboRacer is explicitly illustrative with distinct front/rear tracks
    assert ROBORACER_PARAMS.is_illustrative is True
    assert "Illustrative" in ROBORACER_PARAMS.provenance_source
    assert ROBORACER_PARAMS.front_track == 0.140
    assert ROBORACER_PARAMS.rear_track == 0.145
    assert ROBORACER_PARAMS.wheelbase == 0.165
    assert math.isclose(ROBORACER_PARAMS.wheelbase, ROBORACER_PARAMS.lf + ROBORACER_PARAMS.lr, abs_tol=1e-4)

    # AV21 IndyCar verified spec with asymmetric track
    assert AV21_PARAMS.is_illustrative is False
    assert AV21_PARAMS.front_track == 1.60
    assert AV21_PARAMS.rear_track == 1.58


def test_vehicle_parameters_validation_errors():
    """Verify physical sanity validation catches impossible dimensions and dynamics."""
    # Negative mass
    bad_mass = VehicleParameters(
        mass=-1.0, wheelbase=0.33, lf=0.16, lr=0.17, Iz=0.04
    )
    errors = bad_mass.validate()
    assert any("Mass must be positive" in e for e in errors)

    # Inconsistent wheelbase
    bad_wb = VehicleParameters(
        mass=3.5, wheelbase=0.50, lf=0.16, lr=0.17, Iz=0.04  # lf + lr = 0.33 != 0.50
    )
    errors = bad_wb.validate()
    assert any("does not match lf + lr" in e for e in errors)

    # Invalid deceleration (positive deceleration value)
    bad_decel = VehicleParameters(
        mass=3.5, wheelbase=0.33, lf=0.165, lr=0.165, Iz=0.04, max_decel=5.0
    )
    errors = bad_decel.validate()
    assert any("deceleration must be negative" in e for e in errors)


def test_vehicle_parameters_serialization_roundtrip():
    """Verify dictionary serialization and deserialization preserves all fields."""
    d = ROBORACER_PARAMS.to_dict()
    assert d["vehicle_name"] == "roboracer"
    assert d["is_illustrative"] is True
    assert d["track_width_front"] == 0.140
    assert d["track_width_rear"] == 0.145

    reconstructed = VehicleParameters.from_dict(d)
    assert reconstructed.mass == ROBORACER_PARAMS.mass
    assert reconstructed.wheelbase == ROBORACER_PARAMS.wheelbase
    assert reconstructed.front_track == ROBORACER_PARAMS.front_track
    assert reconstructed.rear_track == ROBORACER_PARAMS.rear_track
    assert reconstructed.is_illustrative == ROBORACER_PARAMS.is_illustrative


# ============================================================================
# VEHICLE MODEL ABSTRACTION (ABC) POLYMORPHISM
# ============================================================================

def test_vehicle_model_polymorphism():
    """Verify planning/control algorithms can use VehicleModel polymorphically."""
    kin_model: VehicleModel = KinematicBicycleModel(F1TENTH_PARAMS)
    dyn_model: VehicleModel = DynamicBicycleModel(F1TENTH_PARAMS)

    assert kin_model.model_name == "kinematic_bicycle"
    assert kin_model.state_dim == 4
    assert kin_model.control_dim == 2

    assert dyn_model.model_name == "dynamic_bicycle"
    assert dyn_model.state_dim == 6
    assert dyn_model.control_dim == 2

    # Step polymorphic models
    kin_state = KinematicVehicleState(x=0.0, y=0.0, psi=0.0, v=3.0)
    dyn_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=3.0, vy=0.0, omega_z=0.0)
    cmd = DynamicControlInput(steering_angle=0.05, acceleration=1.0)

    next_kin = kin_model.step(kin_state, cmd, dt=0.02)
    next_dyn = dyn_model.step(dyn_state, cmd, dt=0.02)

    assert isinstance(next_kin, KinematicVehicleState)
    assert isinstance(next_dyn, VehicleDynamicsState)
    assert next_kin.x > 0.0
    assert next_dyn.x > 0.0


def test_vehicle_model_forward_simulate():
    """Verify open-loop trajectory rollout across multiple control steps."""
    model: VehicleModel = KinematicBicycleModel(F1TENTH_PARAMS)
    init_state = KinematicVehicleState(x=0.0, y=0.0, psi=0.0, v=2.0)
    controls = [
        DynamicControlInput(steering_angle=0.05, acceleration=0.5) for _ in range(10)
    ]

    trajectory = model.forward_simulate(init_state, controls, dt=0.05)
    assert len(trajectory) == 11
    assert trajectory[0].x == 0.0
    assert trajectory[-1].x > trajectory[0].x
    assert trajectory[-1].y > trajectory[0].y
    assert trajectory[-1].v > trajectory[0].v


def test_vehicle_model_control_validation_and_clamping():
    """Verify actuator constraint enforcement (angle limits, rate limits, accel limits)."""
    model = DynamicBicycleModel(F1TENTH_PARAMS)
    max_steer = F1TENTH_PARAMS.max_steering_angle
    max_accel = F1TENTH_PARAMS.max_accel

    # Within limits
    assert model.validate_control(DynamicControlInput(steering_angle=0.1, acceleration=2.0))

    # Over steering limit
    assert not model.validate_control(DynamicControlInput(steering_angle=max_steer + 0.1, acceleration=2.0))

    # Over acceleration limit
    assert not model.validate_control(DynamicControlInput(steering_angle=0.0, acceleration=max_accel + 2.0))

    # Clamping angle and acceleration
    excessive_cmd = DynamicControlInput(steering_angle=1.5, acceleration=20.0)
    clamped = model.clamp_control(excessive_cmd)
    assert math.isclose(clamped.steering_angle, max_steer, abs_tol=1e-5)
    assert math.isclose(clamped.acceleration, max_accel, abs_tol=1e-5)

    # Clamping rate limit
    prev_cmd = DynamicControlInput(steering_angle=0.0, acceleration=0.0)
    high_rate_cmd = DynamicControlInput(steering_angle=0.3, acceleration=0.0)
    dt = 0.02
    max_rate = F1TENTH_PARAMS.max_steering_rate
    rate_clamped = model.clamp_control(high_rate_cmd, prev_control=prev_cmd, dt=dt)
    expected_steer = max_rate * dt
    assert math.isclose(rate_clamped.steering_angle, expected_steer, abs_tol=1e-5)


# ============================================================================
# LONGITUDINAL AND LATERAL DYNAMICS MODULARITY
# ============================================================================

def test_longitudinal_dynamics_decomposition():
    """Verify aerodynamic drag, downforce, rolling resistance, and acceleration computation."""
    model = DynamicBicycleModel(AV21_PARAMS)
    vx = 50.0  # 50 m/s (~180 km/h)
    ax_demand = 4.0

    f_drag, f_down, f_roll, dot_vx = model.compute_longitudinal_dynamics(
        vx=vx, ax=ax_demand, delta=0.0, fy_f=0.0, vy=0.0, omega_z=0.0
    )

    # Aerodynamic forces should be substantial at 50 m/s on AV-21
    assert f_drag > 500.0  # Significant drag
    assert f_down > 2000.0 # High downforce package
    assert f_roll > 0.0

    # Net forward acceleration dot_vx should be lower than raw ax demand due to drag & resistance
    assert dot_vx < ax_demand


def test_lateral_dynamics_decomposition():
    """Verify tire slip angles, lateral forces, body lateral accel, and yaw moment."""
    model = DynamicBicycleModel(F1TENTH_PARAMS)
    vx = 4.0
    vy = 0.1
    omega_z = 0.5
    delta = 0.1
    f_zf = 15.0
    f_zr = 20.0

    alpha_f, alpha_r, fy_f, fy_r, dot_vy, dot_omega_z = model.compute_lateral_dynamics(
        vx=vx, vy=vy, omega_z=omega_z, delta=delta, f_zf=f_zf, f_zr=f_zr
    )

    # Tire slip angles should be real numbers
    assert not math.isnan(alpha_f)
    assert not math.isnan(alpha_r)
    # Lateral forces should be non-zero
    assert abs(fy_f) > 0.0
    assert abs(fy_r) > 0.0
    # Accelerations should be finite
    assert not math.isnan(dot_vy)
    assert not math.isnan(dot_omega_z)


# ============================================================================
# VEHICLE PARAMETER MANAGER
# ============================================================================

def test_vehicle_parameter_manager_builtins():
    """Verify default registry contains all standard racing scale presets."""
    mgr = VehicleParameterManager()
    vehicles = mgr.list_vehicles()

    assert "f1tenth" in vehicles
    assert "roboracer" in vehicles
    assert "av21" in vehicles
    assert "go_kart" in vehicles
    assert "passenger_gt" in vehicles

    f1 = mgr.get("F1TENTH")
    assert f1.mass == 3.50

    robo = mgr.get("RoboRacer")
    assert robo.mass == 1.85


def test_vehicle_parameter_manager_yaml_configs():
    """Verify loading official YAML configurations for F1TENTH and RoboRacer."""
    mgr = VehicleParameterManager()
    config_dir = Path(__file__).resolve().parents[2] / "configs" / "vehicles"

    f1_yaml = config_dir / "f1tenth.yaml"
    robo_yaml = config_dir / "roboracer.yaml"
    av21_yaml = config_dir / "av21.yaml"

    assert f1_yaml.exists()
    assert robo_yaml.exists()
    assert av21_yaml.exists()

    f1_loaded = mgr.load_from_yaml(f1_yaml)
    assert f1_loaded.vehicle_name == "f1tenth"
    assert f1_loaded.is_illustrative is False
    assert f1_loaded.mass == 3.50

    robo_loaded = mgr.load_from_yaml(robo_yaml)
    assert robo_loaded.vehicle_name == "roboracer"
    assert robo_loaded.is_illustrative is True
    assert robo_loaded.front_track == 0.140
    assert robo_loaded.rear_track == 0.145

    av21_loaded = mgr.load_from_file(av21_yaml)
    assert av21_loaded.vehicle_name == "av21"
    assert av21_loaded.downforce_coeff == 2.85


def test_vehicle_parameter_manager_save_and_reload(tmp_path):
    """Verify saving configuration to YAML and JSON and reloading accurately."""
    mgr = VehicleParameterManager()
    custom_params = VehicleParameters(
        vehicle_name="custom_kart",
        mass=120.0,
        wheelbase=1.00,
        lf=0.50,
        lr=0.50,
        Iz=25.0,
        track_width=0.80,
        track_width_front=0.82,
        track_width_rear=0.80,
        is_illustrative=True,
    )

    yaml_file = tmp_path / "custom.yaml"
    json_file = tmp_path / "custom.json"

    mgr.save_to_yaml(custom_params, yaml_file)
    mgr.save_to_json(custom_params, json_file)

    assert yaml_file.exists()
    assert json_file.exists()

    reloaded_yaml = mgr.load_from_file(yaml_file)
    assert reloaded_yaml.vehicle_name == "custom_kart"
    assert reloaded_yaml.front_track == 0.82

    reloaded_json = mgr.load_from_file(json_file)
    assert reloaded_json.vehicle_name == "custom_kart"
    assert reloaded_json.front_track == 0.82


# ============================================================================
# VEHICLE MODEL VALIDATOR
# ============================================================================

def test_validator_understeer_gradient():
    """Verify understeer gradient and handling characteristic evaluation."""
    report = VehicleModelValidator.validate_parameters(F1TENTH_PARAMS)
    assert report["valid"] is True
    assert "understeer_gradient_rad_per_mps2" in report
    assert "understeer_gradient_deg_per_g" in report
    assert report["handling_characteristic"] in ("understeer", "neutral", "oversteer")
    assert report["is_illustrative"] is False


def test_validator_load_transfer():
    """Verify normal load conservation and pitch transfer matches theoretical formula."""
    report = VehicleModelValidator.validate_load_transfer(F1TENTH_PARAMS, ax=3.5)
    assert report["load_conserved"] is True
    assert report["transfer_matches"] is True
    assert report["front_load_n"] < report["rear_load_n"]
    assert math.isclose(
        report["front_load_n"] + report["rear_load_n"],
        report["total_weight_n"],
        rel_tol=1e-5,
    )


def test_validator_kinematic_dynamic_consistency():
    """Verify dynamic model matches kinematic bicycle model under mild steering."""
    report = VehicleModelValidator.validate_kinematic_dynamic_consistency(
        params=F1TENTH_PARAMS,
        speed_mps=1.5,
        steer_rad=0.03,
        sim_time_s=0.4,
        dt=0.01,
    )
    assert report["passed"] is True
    assert report["lateral_accel_mps2"] < 1.0  # Low lateral acceleration regime
    assert report["position_error_m"] < 0.05


def test_vehicle_parameter_manager_create_model_and_max_velocity():
    """Verify max_velocity, default_model_fidelity, and model factory selection."""
    mgr = VehicleParameterManager()
    assert F1TENTH_PARAMS.max_velocity == 20.0
    assert ROBORACER_PARAMS.max_velocity == 12.0
    assert AV21_PARAMS.max_velocity == 90.0

    dyn_model = mgr.create_model("f1tenth")
    assert isinstance(dyn_model, DynamicBicycleModel)
    assert dyn_model.model_name == "dynamic_bicycle"

    kin_model = mgr.create_model("roboracer", fidelity="kinematic")
    assert isinstance(kin_model, KinematicBicycleModel)
    assert kin_model.model_name == "kinematic_bicycle"

    yaml_model = mgr.create_model(Path("configs/vehicles/f1tenth.yaml"))
    assert isinstance(yaml_model, DynamicBicycleModel)

