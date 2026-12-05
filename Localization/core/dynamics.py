"""
Vehicle Dynamics and Simulation Layer for OpenRaceStack.

Provides high-fidelity single-track bicycle models (Kinematic & Dynamic) with
Pacejka Magic Formula tire curves, normal load transfer (longitudinal acceleration
and aerodynamic downforce), and Runge-Kutta 4th order (RK4) numerical integration.
Includes vehicle parameter presets for 1:10 F1TENTH, 1:18 RoboRacer, Go-Karts,
Dallara AV-21, and full-size GT racing vehicles.
"""

import json
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import numpy as np

try:
    import yaml
except ImportError:
    yaml = None

from .types import wrap_angle


@dataclass(frozen=True)
class VehicleParameters:
    """
    Physical parameters defining race vehicle mass, geometry, aerodynamics,
    and actuator physical constraints.
    """
    mass: float                # Total vehicle mass m (kg)
    wheelbase: float           # Wheelbase L = lf + lr (m)
    lf: float                  # Distance from CG to front axle (m)
    lr: float                  # Distance from CG to rear axle (m)
    Iz: float                  # Yaw moment of inertia around CG Iz (kg*m^2)
    track_width: float = 0.20  # Average axle track width (m)
    h_cg: float = 0.08         # Center of gravity height above ground (m)
    wheel_radius: float = 0.05 # Dynamic rolling wheel radius (m)
    drag_coeff: float = 0.35   # Aerodynamic drag coefficient Cd
    frontal_area: float = 0.10 # Frontal cross-sectional area A (m^2)
    downforce_coeff: float = 0.0 # Aerodynamic downforce coefficient Cl
    air_density: float = 1.225 # Air density rho (kg/m^3)
    rolling_resistance: float = 0.015 # Dimensionless coefficient of rolling resistance Crr
    max_steering_angle: float = math.radians(24.0) # Maximum front wheel steer angle (rad)
    max_steering_rate: float = math.radians(120.0) # Maximum steering angular velocity (rad/s)
    max_accel: float = 6.0     # Maximum longitudinal traction acceleration (m/s^2)
    max_decel: float = -8.0    # Maximum longitudinal braking deceleration (m/s^2)
    track_width_front: float | None = None # Front axle track width (m)
    track_width_rear: float | None = None  # Rear axle track width (m)
    tire_c_alpha_f: float = 45.0           # Front cornering stiffness (N/rad)
    tire_c_alpha_r: float = 45.0           # Rear cornering stiffness (N/rad)
    tire_mu: float = 1.1                   # Peak tire friction coefficient
    max_velocity: float = 25.0             # Maximum longitudinal velocity (m/s)
    default_model_fidelity: str = "dynamic" # Default model selection ("kinematic" or "dynamic")
    vehicle_name: str = "generic"          # Vehicle model identification tag
    is_illustrative: bool = True           # True if parameters are estimated/illustrative
    provenance_source: str = "illustrative_estimate" # Documentation / measurement reference

    def __post_init__(self):
        if self.track_width_front is None:
            object.__setattr__(self, "track_width_front", self.track_width)
        if self.track_width_rear is None:
            object.__setattr__(self, "track_width_rear", self.track_width)

    @property
    def front_track(self) -> float:
        """Effective front axle track width (m)."""
        return self.track_width_front if self.track_width_front is not None else self.track_width

    @property
    def rear_track(self) -> float:
        """Effective rear axle track width (m)."""
        return self.track_width_rear if self.track_width_rear is not None else self.track_width

    def validate(self) -> list[str]:
        """
        Validates physical plausibility of vehicle parameter values.
        Returns a list of error strings; an empty list indicates full compliance.
        """
        errors: list[str] = []
        if self.mass <= 0:
            errors.append(f"Mass must be positive (got {self.mass} kg).")
        if self.wheelbase <= 0:
            errors.append(f"Wheelbase must be positive (got {self.wheelbase} m).")
        if self.lf <= 0 or self.lr <= 0:
            errors.append(f"CG distances lf ({self.lf}) and lr ({self.lr}) must be positive.")
        if abs((self.lf + self.lr) - self.wheelbase) > 2e-3:
            errors.append(
                f"Wheelbase ({self.wheelbase:.3f} m) does not match lf + lr "
                f"({self.lf + self.lr:.3f} m)."
            )
        if self.Iz <= 0:
            errors.append(f"Yaw moment of inertia Iz must be positive (got {self.Iz}).")
        if self.track_width <= 0:
            errors.append(f"Track width must be positive (got {self.track_width}).")
        if self.h_cg <= 0:
            errors.append(f"CG height h_cg must be positive (got {self.h_cg}).")
        if self.wheel_radius <= 0:
            errors.append(f"Wheel radius must be positive (got {self.wheel_radius}).")
        if self.max_steering_angle <= 0:
            errors.append(f"Max steering angle must be positive (got {self.max_steering_angle}).")
        if self.max_accel <= 0:
            errors.append(f"Max acceleration must be positive (got {self.max_accel}).")
        if self.max_decel >= 0:
            errors.append(f"Max deceleration must be negative (got {self.max_decel}).")
        if self.tire_c_alpha_f <= 0 or self.tire_c_alpha_r <= 0:
            errors.append("Tire cornering stiffnesses must be positive.")
        if self.tire_mu <= 0:
            errors.append(f"Tire friction coefficient mu must be positive (got {self.tire_mu}).")
        if self.max_velocity <= 0:
            errors.append(f"Maximum velocity must be positive (got {self.max_velocity} m/s).")
        if self.default_model_fidelity not in ("kinematic", "dynamic"):
            errors.append(
                f"Unsupported default_model_fidelity '{self.default_model_fidelity}'. Expected 'kinematic' or 'dynamic'."
            )
        return errors

    def to_dict(self) -> dict[str, Any]:
        """Serializes vehicle parameters to a Python dictionary."""
        return {
            "vehicle_name": self.vehicle_name,
            "mass": float(self.mass),
            "wheelbase": float(self.wheelbase),
            "lf": float(self.lf),
            "lr": float(self.lr),
            "Iz": float(self.Iz),
            "track_width": float(self.track_width),
            "track_width_front": float(self.front_track),
            "track_width_rear": float(self.rear_track),
            "h_cg": float(self.h_cg),
            "wheel_radius": float(self.wheel_radius),
            "drag_coeff": float(self.drag_coeff),
            "frontal_area": float(self.frontal_area),
            "downforce_coeff": float(self.downforce_coeff),
            "air_density": float(self.air_density),
            "rolling_resistance": float(self.rolling_resistance),
            "max_steering_angle": float(self.max_steering_angle),
            "max_steering_rate": float(self.max_steering_rate),
            "max_accel": float(self.max_accel),
            "max_decel": float(self.max_decel),
            "tire_c_alpha_f": float(self.tire_c_alpha_f),
            "tire_c_alpha_r": float(self.tire_c_alpha_r),
            "tire_mu": float(self.tire_mu),
            "max_velocity": float(self.max_velocity),
            "default_model_fidelity": str(self.default_model_fidelity),
            "is_illustrative": bool(self.is_illustrative),
            "provenance_source": str(self.provenance_source),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "VehicleParameters":
        """Instantiates VehicleParameters from a dictionary, filtering unknown keys."""
        known_field_names = {f.name for f in fields(cls)}
        filtered = {k: v for k, v in data.items() if k in known_field_names}
        return cls(**filtered)


# Standard Vehicle Profiles across racing scales
F1TENTH_PARAMS = VehicleParameters(
    vehicle_name="f1tenth",
    mass=3.50,
    wheelbase=0.33,
    lf=0.158,
    lr=0.172,
    Iz=0.0471,
    track_width=0.20,
    track_width_front=0.20,
    track_width_rear=0.20,
    h_cg=0.074,
    wheel_radius=0.052,
    drag_coeff=0.45,
    frontal_area=0.08,
    downforce_coeff=0.0,
    max_steering_angle=math.radians(24.0),
    max_steering_rate=math.radians(120.0),
    max_accel=6.5,
    max_decel=-8.5,
    tire_c_alpha_f=45.0,
    tire_c_alpha_r=45.0,
    tire_mu=1.1,
    max_velocity=20.0,
    default_model_fidelity="dynamic",
    is_illustrative=False,
    provenance_source="F1TENTH System Specification & Traxxas Slash 4x4 CAD measurements",
)

ROBORACER_PARAMS = VehicleParameters(
    vehicle_name="roboracer",
    mass=1.85,
    wheelbase=0.165,
    lf=0.082,
    lr=0.083,
    Iz=0.012,
    track_width=0.142,
    track_width_front=0.140,
    track_width_rear=0.145,
    h_cg=0.055,
    wheel_radius=0.033,
    drag_coeff=0.50,
    frontal_area=0.045,
    downforce_coeff=0.0,
    max_steering_angle=math.radians(30.0),
    max_steering_rate=math.radians(150.0),
    max_accel=4.0,
    max_decel=-6.0,
    tire_c_alpha_f=28.0,
    tire_c_alpha_r=30.0,
    tire_mu=1.0,
    max_velocity=12.0,
    default_model_fidelity="dynamic",
    is_illustrative=True,
    provenance_source="Illustrative RoboRacer / AWS DeepRacer 1:18 chassis estimate",
)

GO_KART_PARAMS = VehicleParameters(
    vehicle_name="go_kart",
    mass=165.0,
    wheelbase=1.045,
    lf=0.55,
    lr=0.495,
    Iz=35.0,
    track_width=0.85,
    track_width_front=0.85,
    track_width_rear=0.85,
    h_cg=0.22,
    wheel_radius=0.14,
    drag_coeff=0.65,
    frontal_area=0.55,
    downforce_coeff=0.0,
    max_steering_angle=math.radians(20.0),
    max_steering_rate=math.radians(80.0),
    max_accel=5.5,
    max_decel=-9.0,
    tire_c_alpha_f=2400.0,
    tire_c_alpha_r=2600.0,
    tire_mu=1.2,
    max_velocity=35.0,
    default_model_fidelity="dynamic",
    is_illustrative=True,
    provenance_source="Illustrative electric racing go-kart estimate",
)

AV21_PARAMS = VehicleParameters(
    vehicle_name="av21",
    mass=750.0,
    wheelbase=2.97,
    lf=1.55,
    lr=1.42,
    Iz=850.0,
    track_width=1.60,
    track_width_front=1.60,
    track_width_rear=1.58,
    h_cg=0.30,
    wheel_radius=0.32,
    drag_coeff=0.92,
    frontal_area=1.45,
    downforce_coeff=2.85, # IndyCar aerodynamic downforce package
    max_steering_angle=math.radians(15.0),
    max_steering_rate=math.radians(45.0),
    max_accel=12.0,
    max_decel=-25.0,
    tire_c_alpha_f=38000.0,
    tire_c_alpha_r=42000.0,
    tire_mu=1.6,
    max_velocity=90.0,
    default_model_fidelity="dynamic",
    is_illustrative=False,
    provenance_source="Indy Autonomous Challenge Dallara AV-21 Technical Specification",
)

PASSENGER_GT_PARAMS = VehicleParameters(
    vehicle_name="passenger_gt",
    mass=1350.0,
    wheelbase=2.65,
    lf=1.25,
    lr=1.40,
    Iz=1950.0,
    track_width=1.65,
    track_width_front=1.65,
    track_width_rear=1.65,
    h_cg=0.42,
    wheel_radius=0.33,
    drag_coeff=0.38,
    frontal_area=2.10,
    downforce_coeff=0.85,
    max_steering_angle=math.radians(30.0),
    max_steering_rate=math.radians(60.0),
    max_accel=8.0,
    max_decel=-14.0,
    tire_c_alpha_f=48000.0,
    tire_c_alpha_r=52000.0,
    tire_mu=1.3,
    max_velocity=70.0,
    default_model_fidelity="dynamic",
    is_illustrative=True,
    provenance_source="Illustrative FIA GT4 class touring sports vehicle estimate",
)


# ============================================================================
# TIRE MODELS
# ============================================================================

class TireModel(ABC):
    """Abstract base class for lateral tire force modeling."""

    @abstractmethod
    def compute_lateral_force(self, slip_angle_rad: float, normal_force_n: float) -> float:
        """
        Calculates tire lateral force Fy (N) given tire slip angle alpha (rad)
        and normal wheel load Fz (N).
        """
        pass


class LinearTireModel(TireModel):
    """
    Linear cornering stiffness tire model with Coulomb friction saturation.
    Fy = clip(C_alpha * alpha, -mu * Fz, mu * Fz)
    """

    def __init__(self, cornering_stiffness_n_rad: float = 40.0, friction_coeff: float = 1.0):
        self.c_alpha = float(cornering_stiffness_n_rad)
        self.friction_coeff = float(friction_coeff)

    def compute_lateral_force(self, slip_angle_rad: float, normal_force_n: float) -> float:
        if normal_force_n <= 1e-3:
            return 0.0
        max_fy = self.friction_coeff * normal_force_n
        fy_linear = self.c_alpha * slip_angle_rad
        return float(np.clip(fy_linear, -max_fy, max_fy))


class PacejkaTireModel(TireModel):
    """
    Pacejka Magic Formula lateral tire model (Bakker, Nyborg, Pacejka '87 / '96).
    Fy = D * sin(C * arctan(B * alpha - E * (B * alpha - arctan(B * alpha))))
    where:
      D = mu * Fz (peak force)
      C = shape factor (~1.3 - 1.65)
      B = stiffness factor (B = C_alpha / (C * D))
      E = curvature factor (~ -1.0 to 0.0)
    """

    def __init__(
        self,
        cornering_stiffness_n_rad: float = 45.0,
        friction_coeff: float = 1.1,
        shape_c: float = 1.35,
        curvature_e: float = -0.10,
    ):
        self.c_alpha = float(cornering_stiffness_n_rad)
        self.friction_coeff = float(friction_coeff)
        self.shape_c = float(shape_c)
        self.curvature_e = float(curvature_e)

    def compute_lateral_force(self, slip_angle_rad: float, normal_force_n: float) -> float:
        if normal_force_n <= 1e-3:
            return 0.0

        # Peak lateral force D
        d = self.friction_coeff * normal_force_n
        if d <= 1e-6:
            return 0.0

        # Cornering stiffness C_alpha scales with normal load or stays at nominal
        # B * C * D = C_alpha => B = C_alpha / (C * D)
        # Avoid division by zero
        b = self.c_alpha / (self.shape_c * d)

        # Magic Formula evaluation
        bx = b * slip_angle_rad
        inner = bx - self.curvature_e * (bx - math.atan(bx))
        fy = d * math.sin(self.shape_c * math.atan(inner))
        return float(fy)


# ============================================================================
# STATE AND CONTROL DATA STRUCTURES
# ============================================================================

@dataclass
class VehicleDynamicsState:
    """High-fidelity state vector and diagnostic metrics for vehicle dynamics."""
    x: float             # Global inertial X position (m)
    y: float             # Global inertial Y position (m)
    psi: float           # Inertial heading yaw angle (rad)
    vx: float            # Body-fixed longitudinal velocity (m/s)
    vy: float            # Body-fixed lateral velocity (m/s)
    omega_z: float       # Body-fixed yaw rate (rad/s)

    # Diagnostic outputs (evaluated at current state)
    speed: float = 0.0           # Total speed norm (m/s)
    beta: float = 0.0            # Vehicle center-of-gravity side-slip angle (rad)
    alpha_f: float = 0.0         # Front tire slip angle (rad)
    alpha_r: float = 0.0         # Rear tire slip angle (rad)
    fz_f: float = 0.0            # Front axle normal load (N)
    fz_r: float = 0.0            # Rear axle normal load (N)
    fy_f: float = 0.0            # Front tire lateral force (N)
    fy_r: float = 0.0            # Rear tire lateral force (N)

    def __post_init__(self):
        self.speed = math.hypot(self.vx, self.vy)
        self.beta = math.atan2(self.vy, self.vx) if abs(self.vx) > 1e-3 else 0.0
        self.psi = wrap_angle(self.psi)


@dataclass
class KinematicVehicleState:
    """State vector for kinematic bicycle model."""
    x: float
    y: float
    psi: float
    v: float

    def __post_init__(self):
        self.psi = wrap_angle(self.psi)


@dataclass
class DynamicControlInput:
    """Actuator commands into vehicle dynamics models."""
    steering_angle: float  # Front wheel steer angle delta (rad)
    acceleration: float    # Longitudinal acceleration demand (m/s^2)


# ============================================================================
# VEHICLE MODEL ABSTRACTION INTERFACE
# ============================================================================

class VehicleModel(ABC):
    """
    Abstract Base Class defining the vehicle dynamics modeling interface in OpenRaceStack.

    Enables planning, control, and validation components to evaluate and simulate
    vehicle models across multiple fidelities (kinematic, dynamic, multi-body)
    without coupling to specific state representations.
    """

    def __init__(self, params: VehicleParameters):
        self.params = params

    @property
    @abstractmethod
    def model_name(self) -> str:
        """Identifying name of this vehicle model fidelity."""
        pass

    @property
    @abstractmethod
    def state_dim(self) -> int:
        """Dimensionality of the state vector."""
        pass

    @property
    @abstractmethod
    def control_dim(self) -> int:
        """Dimensionality of the control command vector."""
        pass

    @abstractmethod
    def step(self, state: Any, control: DynamicControlInput, dt: float) -> Any:
        """
        Integrates the model forward in time by dt seconds under control command.
        Returns the updated vehicle state.
        """
        pass

    @abstractmethod
    def compute_derivatives(self, state: Any, control: DynamicControlInput) -> Any:
        """Computes continuous time derivatives at the current state and control."""
        pass

    def forward_simulate(
        self,
        initial_state: Any,
        controls: list[DynamicControlInput],
        dt: float,
    ) -> list[Any]:
        """
        Simulates an open-loop sequence of control commands starting from initial_state.
        Returns the full trajectory of states [s_0, s_1, ..., s_N].
        """
        trajectory = [initial_state]
        curr = initial_state
        for u in controls:
            curr = self.step(curr, u, dt)
            trajectory.append(curr)
        return trajectory

    def validate_control(self, control: DynamicControlInput) -> bool:
        """
        Checks whether steering and acceleration demands satisfy physical limits.
        """
        if abs(control.steering_angle) > self.params.max_steering_angle + 1e-6:
            return False
        if control.acceleration > self.params.max_accel + 1e-6:
            return False
        return control.acceleration >= self.params.max_decel - 1e-6

    def clamp_control(
        self,
        control: DynamicControlInput,
        prev_control: DynamicControlInput | None = None,
        dt: float | None = None,
    ) -> DynamicControlInput:
        """
        Clamps steering angle, steering rate (if prev_control and dt given),
        and longitudinal acceleration to vehicle physical bounds.
        """
        steer = float(np.clip(
            control.steering_angle,
            -self.params.max_steering_angle,
            self.params.max_steering_angle,
        ))
        if prev_control is not None and dt is not None and dt > 0:
            max_delta = self.params.max_steering_rate * dt
            steer = float(np.clip(
                steer,
                prev_control.steering_angle - max_delta,
                prev_control.steering_angle + max_delta,
            ))
        accel = float(np.clip(
            control.acceleration,
            self.params.max_decel,
            self.params.max_accel,
        ))
        return DynamicControlInput(steering_angle=steer, acceleration=accel)


# ============================================================================
# DYNAMIC BICYCLE MODEL
# ============================================================================

class DynamicBicycleModel(VehicleModel):
    """
    Nonlinear Dynamic Single-Track Bicycle Model with Pacejka tires,
    longitudinal dynamic weight transfer, aerodynamic downforce & drag,
    and Runge-Kutta 4th order (RK4) integration.

    State vector: x = [x, y, psi, vx, vy, omega_z]
    Control vector: u = [delta, ax]
    """

    def __init__(
        self,
        params: VehicleParameters = F1TENTH_PARAMS,
        front_tire: TireModel | None = None,
        rear_tire: TireModel | None = None,
        low_speed_threshold_mps: float = 0.5,
    ):
        super().__init__(params=params)
        self.front_tire = front_tire or PacejkaTireModel(
            cornering_stiffness_n_rad=params.tire_c_alpha_f,
            friction_coeff=params.tire_mu,
        )
        self.rear_tire = rear_tire or PacejkaTireModel(
            cornering_stiffness_n_rad=params.tire_c_alpha_r,
            friction_coeff=params.tire_mu,
        )
        self.low_speed_thresh = float(low_speed_threshold_mps)
        self.g = 9.80665

    @property
    def model_name(self) -> str:
        return "dynamic_bicycle"

    @property
    def state_dim(self) -> int:
        return 6

    @property
    def control_dim(self) -> int:
        return 2

    def compute_normal_loads(
        self,
        ax: float,
        f_aero_down: float = 0.0,
    ) -> tuple[float, float]:
        """
        Computes dynamic normal loads on front and rear axles including
        longitudinal acceleration pitch load transfer and aerodynamic downforce.

        Returns (f_zf, f_zr) in Newtons, clamped >= 0.
        """
        m = self.params.mass
        l_f = self.params.lf
        l_r = self.params.lr
        wb = self.params.wheelbase
        h = self.params.h_cg

        f_zf = (m * self.g * l_r - m * ax * h + 0.5 * f_aero_down * l_r) / wb
        f_zr = (m * self.g * l_f + m * ax * h + 0.5 * f_aero_down * l_f) / wb
        return max(0.0, f_zf), max(0.0, f_zr)

    def compute_longitudinal_dynamics(
        self,
        vx: float,
        ax: float,
        delta: float = 0.0,
        fy_f: float = 0.0,
        vy: float = 0.0,
        omega_z: float = 0.0,
    ) -> tuple[float, float, float, float]:
        """
        Computes longitudinal aerodynamic drag, downforce, rolling resistance,
        and body-frame longitudinal acceleration d(vx)/dt.

        Returns (f_aero_drag, f_aero_down, f_roll, dot_vx).
        """
        f_aero_drag = (
            0.5 * self.params.air_density
            * self.params.drag_coeff
            * self.params.frontal_area
            * (vx**2) * float(np.sign(vx))
        )
        f_aero_down = (
            0.5 * self.params.air_density
            * self.params.downforce_coeff
            * self.params.frontal_area
            * (vx**2)
        )
        f_roll = (
            self.params.mass * self.g * self.params.rolling_resistance * float(np.sign(vx))
            if abs(vx) > 0.05 else 0.0
        )
        dot_vx = ax + vy * omega_z - (fy_f * math.sin(delta) + f_aero_drag + f_roll) / self.params.mass
        return f_aero_drag, f_aero_down, f_roll, dot_vx

    def compute_lateral_dynamics(
        self,
        vx: float,
        vy: float,
        omega_z: float,
        delta: float,
        f_zf: float,
        f_zr: float,
    ) -> tuple[float, float, float, float, float, float]:
        """
        Computes front/rear slip angles, tire lateral forces, body lateral
        acceleration d(vy)/dt, and yaw angular acceleration d(omega_z)/dt.

        Returns (alpha_f, alpha_r, fy_f, fy_r, dot_vy, dot_omega_z).
        """
        vx_eff = math.sqrt(vx**2 + (0.35)**2)
        alpha_f = delta - math.atan((vy + self.params.lf * omega_z) / vx_eff)
        alpha_r = -math.atan((vy - self.params.lr * omega_z) / vx_eff)

        fy_f = self.front_tire.compute_lateral_force(alpha_f, f_zf)
        fy_r = self.rear_tire.compute_lateral_force(alpha_r, f_zr)

        dot_vy = -vx * omega_z + (fy_f * math.cos(delta) + fy_r) / self.params.mass
        dot_omega_z = (self.params.lf * fy_f * math.cos(delta) - self.params.lr * fy_r) / self.params.Iz
        return alpha_f, alpha_r, fy_f, fy_r, dot_vy, dot_omega_z

    def compute_derivatives(
        self,
        state: VehicleDynamicsState,
        control: DynamicControlInput,
    ) -> tuple[np.ndarray, dict[str, float]]:
        """
        Computes state derivatives d/dt [x, y, psi, vx, vy, omega_z].
        Returns (derivatives_vector, diagnostic_dict).
        """
        delta = float(np.clip(
            control.steering_angle,
            -self.params.max_steering_angle,
            self.params.max_steering_angle,
        ))
        ax = float(np.clip(
            control.acceleration,
            self.params.max_decel,
            self.params.max_accel,
        ))

        vx = state.vx
        vy = state.vy
        omega_z = state.omega_z
        psi = state.psi

        # 1. Aerodynamic downforce for normal load
        f_aero_down = (
            0.5 * self.params.air_density
            * self.params.downforce_coeff
            * self.params.frontal_area
            * (vx**2)
        )

        # 2. Dynamic Normal Load Transfer (Static + Accel transfer + Aero)
        f_zf, f_zr = self.compute_normal_loads(ax, f_aero_down)

        # 3. Lateral dynamics (tire slip angles and lateral forces)
        alpha_f, alpha_r, fy_f, fy_r, dot_vy, dot_omega_z = self.compute_lateral_dynamics(
            vx, vy, omega_z, delta, f_zf, f_zr
        )

        # 4. Longitudinal dynamics (drag, downforce, rolling resistance, dot_vx)
        _, _, _, dot_vx = self.compute_longitudinal_dynamics(
            vx, ax, delta, fy_f, vy, omega_z
        )

        # 5. Kinematic coordinate transformation to Global Inertial Frame
        dot_x = vx * math.cos(psi) - vy * math.sin(psi)
        dot_y = vx * math.sin(psi) + vy * math.cos(psi)
        dot_psi = omega_z

        # 6. Smooth kinematic blending at low speeds (< low_speed_thresh)
        speed = math.hypot(vx, vy)
        if speed < self.low_speed_thresh:
            blend = speed / self.low_speed_thresh
            kin_omega_z = (vx / self.params.wheelbase) * math.tan(delta)
            dot_omega_z = blend * dot_omega_z + (1.0 - blend) * (kin_omega_z - omega_z) * 10.0
            dot_vy = blend * dot_vy + (1.0 - blend) * 0.0

        derivatives = np.array([dot_x, dot_y, dot_psi, dot_vx, dot_vy, dot_omega_z], dtype=np.float64)
        diagnostics = {
            "alpha_f": alpha_f,
            "alpha_r": alpha_r,
            "fz_f": f_zf,
            "fz_r": f_zr,
            "fy_f": fy_f,
            "fy_r": fy_r,
        }
        return derivatives, diagnostics

    def step(
        self,
        state: VehicleDynamicsState,
        control: DynamicControlInput,
        dt: float,
    ) -> VehicleDynamicsState:
        """Polymorphic integration step using 4th-order Runge-Kutta."""
        return self.step_rk4(state, control, dt)

    def step_rk4(
        self,
        state: VehicleDynamicsState,
        control: DynamicControlInput,
        dt: float,
    ) -> VehicleDynamicsState:
        """
        Integrates the dynamic single-track equations of motion using
        4th-order Runge-Kutta (RK4) numerical scheme.
        """
        def state_to_vec(s: VehicleDynamicsState) -> np.ndarray:
            return np.array([s.x, s.y, s.psi, s.vx, s.vy, s.omega_z], dtype=np.float64)

        def vec_to_state(v: np.ndarray) -> VehicleDynamicsState:
            return VehicleDynamicsState(
                x=float(v[0]),
                y=float(v[1]),
                psi=float(v[2]),
                vx=float(v[3]),
                vy=float(v[4]),
                omega_z=float(v[5]),
            )

        y0 = state_to_vec(state)

        # k1
        k1, diag = self.compute_derivatives(state, control)

        # k2
        y1 = y0 + 0.5 * dt * k1
        s1 = vec_to_state(y1)
        k2, _ = self.compute_derivatives(s1, control)

        # k3
        y2 = y0 + 0.5 * dt * k2
        s2 = vec_to_state(y2)
        k3, _ = self.compute_derivatives(s2, control)

        # k4
        y3 = y0 + dt * k3
        s3 = vec_to_state(y3)
        k4, _ = self.compute_derivatives(s3, control)

        # Combine RK4 stages
        y_next = y0 + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

        new_state = vec_to_state(y_next)
        new_state.alpha_f = diag["alpha_f"]
        new_state.alpha_r = diag["alpha_r"]
        new_state.fz_f = diag["fz_f"]
        new_state.fz_r = diag["fz_r"]
        new_state.fy_f = diag["fy_f"]
        new_state.fy_r = diag["fy_r"]
        return new_state

    def step_euler(
        self,
        state: VehicleDynamicsState,
        control: DynamicControlInput,
        dt: float,
    ) -> VehicleDynamicsState:
        """First-order Forward Euler integration step (baseline comparison)."""
        derivatives, diag = self.compute_derivatives(state, control)
        new_state = VehicleDynamicsState(
            x=state.x + dt * derivatives[0],
            y=state.y + dt * derivatives[1],
            psi=state.psi + dt * derivatives[2],
            vx=state.vx + dt * derivatives[3],
            vy=state.vy + dt * derivatives[4],
            omega_z=state.omega_z + dt * derivatives[5],
        )
        new_state.alpha_f = diag["alpha_f"]
        new_state.alpha_r = diag["alpha_r"]
        new_state.fz_f = diag["fz_f"]
        new_state.fz_r = diag["fz_r"]
        new_state.fy_f = diag["fy_f"]
        new_state.fy_r = diag["fy_r"]
        return new_state


# ============================================================================
# KINEMATIC BICYCLE MODEL
# ============================================================================

class KinematicBicycleModel(VehicleModel):
    """
    Standard kinematic bicycle model with CG side-slip angle beta.
    Suitable for low-to-medium speeds or real-time optimization when tire slip is negligible.
    """

    def __init__(self, params: VehicleParameters = F1TENTH_PARAMS):
        super().__init__(params=params)

    @property
    def model_name(self) -> str:
        return "kinematic_bicycle"

    @property
    def state_dim(self) -> int:
        return 4

    @property
    def control_dim(self) -> int:
        return 2

    def compute_derivatives(
        self,
        state: KinematicVehicleState,
        control: DynamicControlInput,
    ) -> np.ndarray:
        delta = float(np.clip(
            control.steering_angle,
            -self.params.max_steering_angle,
            self.params.max_steering_angle,
        ))
        accel = float(np.clip(
            control.acceleration,
            self.params.max_decel,
            self.params.max_accel,
        ))

        # Side slip angle at center of gravity
        # tan(beta) = (lr / (lf + lr)) * tan(delta)
        beta = math.atan((self.params.lr / self.params.wheelbase) * math.tan(delta))

        dot_x = state.v * math.cos(state.psi + beta)
        dot_y = state.v * math.sin(state.psi + beta)
        dot_psi = (state.v * math.cos(beta) / self.params.wheelbase) * math.tan(delta)
        dot_v = accel

        return np.array([dot_x, dot_y, dot_psi, dot_v], dtype=np.float64)

    def step(
        self,
        state: KinematicVehicleState,
        control: DynamicControlInput,
        dt: float,
    ) -> KinematicVehicleState:
        """Polymorphic integration step using 4th-order Runge-Kutta."""
        return self.step_rk4(state, control, dt)

    def step_rk4(
        self,
        state: KinematicVehicleState,
        control: DynamicControlInput,
        dt: float,
    ) -> KinematicVehicleState:
        y0 = np.array([state.x, state.y, state.psi, state.v], dtype=np.float64)

        def to_state(arr: np.ndarray) -> KinematicVehicleState:
            return KinematicVehicleState(x=float(arr[0]), y=float(arr[1]), psi=float(arr[2]), v=float(arr[3]))

        k1 = self.compute_derivatives(state, control)
        k2 = self.compute_derivatives(to_state(y0 + 0.5 * dt * k1), control)
        k3 = self.compute_derivatives(to_state(y0 + 0.5 * dt * k2), control)
        k4 = self.compute_derivatives(to_state(y0 + dt * k3), control)

        y_next = y0 + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return to_state(y_next)


# ============================================================================
# VEHICLE PARAMETER MANAGER
# ============================================================================

class VehicleParameterManager:
    """
    Central manager and registry for vehicle configurations in OpenRaceStack.
    Supports preset lookup, custom registration, YAML/JSON loading, serialization,
    and parameter validation.
    """

    def __init__(self):
        self._registry: dict[str, VehicleParameters] = {}
        self.register("f1tenth", F1TENTH_PARAMS)
        self.register("roboracer", ROBORACER_PARAMS)
        self.register("av21", AV21_PARAMS)
        self.register("go_kart", GO_KART_PARAMS)
        self.register("passenger_gt", PASSENGER_GT_PARAMS)

    def register(self, name: str, params: VehicleParameters) -> None:
        """Registers a vehicle parameter configuration under a key name."""
        errors = params.validate()
        if errors:
            raise ValueError(
                f"Cannot register invalid VehicleParameters for '{name}': {', '.join(errors)}"
            )
        self._registry[name.lower()] = params

    def get(self, name: str) -> VehicleParameters:
        """Retrieves vehicle parameters by preset name (case-insensitive)."""
        key = name.lower()
        if key not in self._registry:
            available = ", ".join(sorted(self._registry.keys()))
            raise KeyError(f"Vehicle '{name}' not found. Available presets: {available}")
        return self._registry[key]

    def list_vehicles(self) -> list[str]:
        """Returns sorted list of registered vehicle configuration names."""
        return sorted(self._registry.keys())

    def create_model(
        self,
        vehicle_config: str | Path | VehicleParameters,
        fidelity: str | None = None,
    ) -> VehicleModel:
        """
        Instantiates a VehicleModel (KinematicBicycleModel or DynamicBicycleModel)
        from a preset name, YAML/JSON path, or VehicleParameters instance.
        """
        if isinstance(vehicle_config, VehicleParameters):
            params = vehicle_config
        else:
            str_cfg = str(vehicle_config)
            if str_cfg.endswith((".yaml", ".yml", ".json")):
                params = self.load_from_file(vehicle_config)
            else:
                params = self.get(str_cfg)

        selected_fidelity = (fidelity or params.default_model_fidelity).lower()
        if selected_fidelity == "kinematic":
            return KinematicBicycleModel(params=params)
        elif selected_fidelity == "dynamic":
            return DynamicBicycleModel(params=params)
        else:
            raise ValueError(
                f"Unknown model fidelity '{selected_fidelity}'. Expected 'kinematic' or 'dynamic'."
            )

    def load_from_yaml(self, path: str | Path) -> VehicleParameters:
        """Loads vehicle parameters from a YAML file."""
        if yaml is None:
            raise ImportError("PyYAML is required for loading YAML configuration files.")
        p = Path(path)
        if not p.exists():
            raise FileNotFoundError(f"Configuration file not found: {p}")
        with open(p, encoding="utf-8") as f:
            data = yaml.safe_load(f)
        if not isinstance(data, dict):
            raise ValueError(f"YAML content in {p} must be a dictionary")
        if "vehicle" in data and isinstance(data["vehicle"], dict):
            data = data["vehicle"]
        params = VehicleParameters.from_dict(data)
        errors = params.validate()
        if errors:
            raise ValueError(f"Invalid vehicle parameters loaded from {p}: {', '.join(errors)}")
        return params

    def load_from_json(self, path: str | Path) -> VehicleParameters:
        """Loads vehicle parameters from a JSON file."""
        p = Path(path)
        if not p.exists():
            raise FileNotFoundError(f"Configuration file not found: {p}")
        with open(p, encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            raise ValueError(f"JSON content in {p} must be a dictionary")
        if "vehicle" in data and isinstance(data["vehicle"], dict):
            data = data["vehicle"]
        params = VehicleParameters.from_dict(data)
        errors = params.validate()
        if errors:
            raise ValueError(f"Invalid vehicle parameters loaded from {p}: {', '.join(errors)}")
        return params

    def load_from_file(self, path: str | Path) -> VehicleParameters:
        """Loads vehicle parameters auto-detecting YAML or JSON by extension."""
        p = Path(path)
        ext = p.suffix.lower()
        if ext in (".yaml", ".yml"):
            return self.load_from_yaml(p)
        elif ext == ".json":
            return self.load_from_json(p)
        else:
            raise ValueError(
                f"Unsupported file format '{ext}' for {p}. Expected .yaml, .yml, or .json"
            )

    def save_to_yaml(self, params: VehicleParameters, path: str | Path) -> None:
        """Saves vehicle parameters to a YAML file."""
        if yaml is None:
            raise ImportError("PyYAML is required for saving YAML configuration files.")
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            yaml.dump({"vehicle": params.to_dict()}, f, default_flow_style=False, sort_keys=False)

    def save_to_json(self, params: VehicleParameters, path: str | Path, indent: int = 2) -> None:
        """Saves vehicle parameters to a JSON file."""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            json.dump({"vehicle": params.to_dict()}, f, indent=indent)


# ============================================================================
# VEHICLE MODEL VALIDATOR
# ============================================================================

class VehicleModelValidator:
    """
    Validation and diagnostic suite for vehicle models and parameter sets.
    Computes understeer gradient, verifies dynamic load transfer conservation,
    and assesses low-speed kinematic-dynamic consistency.
    """

    @staticmethod
    def validate_parameters(params: VehicleParameters) -> dict[str, Any]:
        """
        Validates geometric and physical parameter sanity, weight distribution,
        and understeer gradient.
        """
        errors = params.validate()
        g = 9.80665
        f_zf_static = (params.mass * g * params.lr) / params.wheelbase
        f_zr_static = (params.mass * g * params.lf) / params.wheelbase
        front_ratio = params.lr / params.wheelbase
        rear_ratio = params.lf / params.wheelbase

        # Understeer gradient Kus = (m / L) * (lr / C_alpha_f - lf / C_alpha_r)  [rad / (m/s^2)]
        c_af = max(1e-3, params.tire_c_alpha_f)
        c_ar = max(1e-3, params.tire_c_alpha_r)
        kus_rad_per_mps2 = (params.mass / params.wheelbase) * (params.lr / c_af - params.lf / c_ar)
        kus_deg_per_g = math.degrees(kus_rad_per_mps2) * g

        if kus_rad_per_mps2 > 1e-4:
            handling = "understeer"
        elif kus_rad_per_mps2 < -1e-4:
            handling = "oversteer"
        else:
            handling = "neutral"

        return {
            "valid": len(errors) == 0,
            "errors": errors,
            "static_f_zf_n": f_zf_static,
            "static_f_zr_n": f_zr_static,
            "weight_distribution_front": front_ratio,
            "weight_distribution_rear": rear_ratio,
            "understeer_gradient_rad_per_mps2": kus_rad_per_mps2,
            "understeer_gradient_deg_per_g": kus_deg_per_g,
            "handling_characteristic": handling,
            "is_illustrative": params.is_illustrative,
            "provenance_source": params.provenance_source,
        }

    @staticmethod
    def validate_load_transfer(params: VehicleParameters, ax: float = 3.0) -> dict[str, Any]:
        """
        Verifies dynamic normal load conservation and pitch load transfer magnitude.
        """
        g = 9.80665
        total_weight = params.mass * g
        delta_fz_theoretical = (params.mass * ax * params.h_cg) / params.wheelbase

        f_zf = (params.mass * g * params.lr - params.mass * ax * params.h_cg) / params.wheelbase
        f_zr = (params.mass * g * params.lf + params.mass * ax * params.h_cg) / params.wheelbase

        total_dynamic = f_zf + f_zr
        load_conserved = math.isclose(total_dynamic, total_weight, rel_tol=1e-5)
        transfer_front = ((params.mass * g * params.lr) / params.wheelbase) - f_zf
        transfer_rear = f_zr - ((params.mass * g * params.lf) / params.wheelbase)
        transfer_matches = (
            math.isclose(transfer_front, delta_fz_theoretical, rel_tol=1e-4)
            and math.isclose(transfer_rear, delta_fz_theoretical, rel_tol=1e-4)
        )

        return {
            "load_conserved": load_conserved,
            "transfer_matches": transfer_matches,
            "delta_fz_theoretical": delta_fz_theoretical,
            "front_load_n": f_zf,
            "rear_load_n": f_zr,
            "total_weight_n": total_weight,
        }

    @staticmethod
    def validate_kinematic_dynamic_consistency(
        params: VehicleParameters,
        speed_mps: float = 2.0,
        steer_rad: float = 0.05,
        sim_time_s: float = 0.5,
        dt: float = 0.01,
        rel_tol: float = 0.15,
    ) -> dict[str, Any]:
        """
        Validates that dynamic bicycle model matches kinematic bicycle model
        at low lateral acceleration where tire slip is minimal.
        """
        dyn_model = DynamicBicycleModel(params=params)
        kin_model = KinematicBicycleModel(params=params)

        dyn_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=speed_mps, vy=0.0, omega_z=0.0)
        kin_state = KinematicVehicleState(x=0.0, y=0.0, psi=0.0, v=speed_mps)
        control = DynamicControlInput(steering_angle=steer_rad, acceleration=0.0)

        steps = int(sim_time_s / dt)
        for _ in range(steps):
            dyn_state = dyn_model.step(dyn_state, control, dt)
            kin_state = kin_model.step(kin_state, control, dt)

        pos_error = math.hypot(dyn_state.x - kin_state.x, dyn_state.y - kin_state.y)
        heading_error = abs(dyn_state.psi - kin_state.psi)
        expected_yaw_rate = (speed_mps / params.wheelbase) * math.tan(steer_rad)
        yaw_rate_error = abs(dyn_state.omega_z - expected_yaw_rate)
        lateral_accel = speed_mps * expected_yaw_rate

        passed = bool(
            yaw_rate_error <= (expected_yaw_rate * rel_tol + 0.08)
            and heading_error <= 0.15
        )

        return {
            "passed": passed,
            "speed_mps": speed_mps,
            "steer_rad": steer_rad,
            "lateral_accel_mps2": lateral_accel,
            "position_error_m": pos_error,
            "heading_error_rad": heading_error,
            "yaw_rate_error_radps": yaw_rate_error,
            "expected_yaw_rate_radps": expected_yaw_rate,
            "dynamic_final_yaw_rate": dyn_state.omega_z,
        }
