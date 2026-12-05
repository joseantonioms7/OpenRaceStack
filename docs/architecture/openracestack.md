# OpenRaceStack v2.0 — Cross-Platform Autonomous Racing Architecture

OpenRaceStack is the modular, cross-platform autonomous racing core of the ApexPathAI platform. It enables researchers and racing engineers to develop, adapt, and benchmark autonomous racing algorithms across vehicle scales (1:18 RoboRacer, 1:10 F1TENTH, Electric Go-Kart, Full-Scale Dallara AV-21 IndyCar, and Passenger GT) without modifying higher-level planning and control logic.

---

## 1. End-to-End Cross-Platform Data Flow

```mermaid
flowchart LR
    CFG["Vehicle Configs<br/>(configs/vehicles/*.yaml)"] --> MGR["VehicleParameterManager<br/>(Validation & Model Factory)"]
    MGR --> HAL["VehicleInterface (HAL)<br/>(Sim, F1TENTH VESC, AV-21 CAN)"]
    MGR --> DYN["VehicleModel (ABC)<br/>(Kinematic & Dynamic RK4)"]
    DYN --> SYSID["SystemIdentifier (ABC)<br/>(Batch LS, Online RLS, BayesOpt)"]
    SYSID --> ADAPT["CrossPlatformAdaptationManager<br/>(Mismatch NIS & Model Update)"]
    ADAPT --> PLAN["TrajectoryPlanner (ABC)<br/>(B-Spline, Geometric QP, Time-Optimal)"]
    ADAPT --> CTRL["Controller (ABC)<br/>(PID, PP, Stanley, LQR, MPC, NMPC, AdaptiveMPC)"]
    PLAN --> CTRL
    CTRL --> CMD["ControlCommand.to_vehicle_command()"]
    CMD --> HAL
```

---

## 2. Pillar 1: Vehicle Abstraction & Dynamics (`Localization/core/dynamics.py`, `vehicle_interface.py`)

- **`VehicleParameters` & `VehicleParameterManager`**: Declarative YAML/JSON configuration management supporting mass, wheelbase, front/rear track widths, CG location ($l_f, l_r, h_{\text{cg}}$), yaw inertia $I_z$, aerodynamics ($C_d, C_l, A$), tire stiffness ($C_{\alpha,f}, C_{\alpha,r}, \mu$), actuator limits ($\delta_{\max}, \dot{\delta}_{\max}, a_{\max}, a_{\min}, v_{\max}$), and model fidelity selection (`create_model()`).
- **`VehicleModel(ABC)`**:
  - `KinematicBicycleModel`: 4-DOF planar model with center-of-gravity slip angle $\beta = \arctan(\frac{l_r}{L}\tan\delta)$.
  - `DynamicBicycleModel`: 6-DOF non-linear single-track model with RK4 integration, longitudinal pitch load transfer, aerodynamic downforce, `LinearTireModel`, `PacejkaTireModel`, and low-speed kinematic blending ($v_x < 1.5\,\text{m/s}$).
- **`VehicleInterface(ABC)`**: Hardware Abstraction Layer providing `SimulatedVehicleInterface`, `F1TenthVehicleInterface` (ERPM/PWM), and `DallaraAV21VehicleInterface` (CAN FD hydraulic brake pressure).

---

## 3. Pillar 2: System Identification & Cross-Platform Adaptation (`Localization/core/sys_id.py`, `adaptation.py`)

- **`SystemIdentifier(ABC)`**:
  - `BatchSystemIdentifier`: Stacked lateral force ($m a_y$) and yaw moment ($I_z \dot{\omega}_z$) regularized Ordinary Least Squares.
  - `OnlineVehicleSystemIdentifier`: Streaming `RecursiveLeastSquares` (RLS) with exponential forgetting factor $\lambda$.
  - `BayesianOptimizationIdentifier`: Gaussian Process surrogate modeling with Lower Confidence Bound (LCB) acquisition over multi-step RK4 rollouts.
- **`UncertaintyQuantifier`**: Computes parameter covariance trace, standard errors, 95% confidence intervals, and convergence status.
- **`ModelMismatchDetector` & `CrossPlatformAdaptationManager`**: Monitors 2-DOF $\chi^2$ Normalized Innovation Squared (NIS) residuals, validates and gates parameter updates, updates `DynamicBicycleModel`, and adapts controller parameters (`PurePursuit`, `Stanley`, `FrenetMPC`, `AdaptiveMPC`).

---

## 4. Pillar 3: Autonomous Racing Intelligence (`Localization/core/trajectory_planning.py`, `controller_interface.py`)

- **Trajectory Planning & Raceline Optimization**:
  - `GlobalPathPlanner`: Periodic cubic B-spline interpolation with analytical curvature $\kappa(s)$ and smooth lateral obstacle deflection.
  - `GeometricRacingLine` & `RacelineOptimizer`: Box-constrained convex QPs for shortest-path apex clipping and minimum-curvature optimization.
  - `TimeOptimalTrajectoryPlanner`: Coupled longitudinal/lateral friction-ellipse forward-backward velocity profiler.
  - `DynamicFeasibilityValidator`: Verifies friction circle utilization, steering angle, steering slew rate, and track corridor containment.
- **7 Interchangeable Tracking Controllers**:
  - `PIDController`, `PurePursuitController`, `StanleyController`, `LQRController` (Discrete Algebraic Riccati Equation + curvature feedforward), `FrenetMPCController` (condensed QP), `NonlinearMPCController` (SLSQP horizon rollout), and `AdaptiveMPCController` (online friction-scaled constraints).
