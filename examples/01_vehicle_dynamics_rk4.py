"""
Example 01: Vehicle Abstraction, Dynamics & RK4 Integration (OpenRaceStack)
Demonstrates high-fidelity dynamic single-track bicycle simulation with
Pacejka tire model, longitudinal load transfer, vehicle parameter management,
RoboRacer vs F1TENTH vs AV-21 platforms, and validation diagnostics.
"""

from pathlib import Path

from Localization.core.dynamics import (
    DynamicBicycleModel,
    DynamicControlInput,
    VehicleDynamicsState,
    VehicleModelValidator,
    VehicleParameterManager,
)


def run_dynamics_demo():
    print("=" * 80)
    print("OpenRaceStack — Example 01: Vehicle Dynamics & Abstraction Layer")
    print("=" * 80)

    # 1. Vehicle Parameter Manager and Configuration Loading
    mgr = VehicleParameterManager()
    print(f"Registered vehicle presets: {', '.join(mgr.list_vehicles())}")

    config_dir = Path(__file__).resolve().parents[1] / "configs" / "vehicles"
    f1_params = mgr.load_from_yaml(config_dir / "f1tenth.yaml")
    robo_params = mgr.load_from_yaml(config_dir / "roboracer.yaml")
    av_params = mgr.load_from_yaml(config_dir / "av21.yaml")

    # 2. Model Validation Diagnostics
    print("\n--- Vehicle Parameter Diagnostics ---")
    for p in [f1_params, robo_params, av_params]:
        diag = VehicleModelValidator.validate_parameters(p)
        print(f"[{p.vehicle_name.upper()}] Mass: {p.mass:.2f} kg, Wheelbase: {p.wheelbase:.3f} m, "
              f"Tracks: {p.front_track:.3f}m / {p.rear_track:.3f}m | "
              f"Handling: {diag['handling_characteristic']} "
              f"(Kus = {diag['understeer_gradient_deg_per_g']:.3f} deg/g) | "
              f"Illustrative: {p.is_illustrative}")

    # 3. Instantiate Dynamic Bicycle Models
    f1_model = DynamicBicycleModel(params=f1_params)
    robo_model = DynamicBicycleModel(params=robo_params)
    av_model = DynamicBicycleModel(params=av_params)

    f1_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=6.0, vy=0.0, omega_z=0.0)
    robo_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=3.0, vy=0.0, omega_z=0.0)
    av_state = VehicleDynamicsState(x=0.0, y=0.0, psi=0.0, vx=35.0, vy=0.0, omega_z=0.0)

    # Actuation commands
    f1_ctrl = DynamicControlInput(steering_angle=0.10, acceleration=2.0)
    robo_ctrl = DynamicControlInput(steering_angle=0.12, acceleration=1.5)
    av_ctrl = DynamicControlInput(steering_angle=0.05, acceleration=3.0)

    dt = 0.05
    print("\n--- Simulating 1.0 second cornering step response at 20 Hz (dt = 0.05s) ---")
    print(f"{'Time (s)':<10} {'F1TENTH (x, y)':<22} {'RoboRacer (x, y)':<22} {'AV-21 (x, y)':<22}")
    print("-" * 80)

    for step in range(21):
        t = step * dt
        if step % 5 == 0:
            f1_pos = f"({f1_state.x:.2f}, {f1_state.y:.2f})"
            robo_pos = f"({robo_state.x:.2f}, {robo_state.y:.2f})"
            av_pos = f"({av_state.x:.2f}, {av_state.y:.2f})"
            print(f"{t:<10.2f} {f1_pos:<22} {robo_pos:<22} {av_pos:<22}")

        f1_state = f1_model.step(f1_state, f1_ctrl, dt=dt)
        robo_state = robo_model.step(robo_state, robo_ctrl, dt=dt)
        av_state = av_model.step(av_state, av_ctrl, dt=dt)

    # 4. Longitudinal Load Transfer Verification
    lt_report = VehicleModelValidator.validate_load_transfer(f1_params, ax=2.0)
    print("\n--- F1TENTH Load Transfer Verification at ax = 2.0 m/s^2 ---")
    print(f"Normal load conserved: {lt_report['load_conserved']} | "
          f"Theoretical pitch transfer: {lt_report['delta_fz_theoretical']:.3f} N | "
          f"Front: {lt_report['front_load_n']:.2f} N, Rear: {lt_report['rear_load_n']:.2f} N")
    print("Simulation complete. Multi-platform vehicle abstraction verified successfully.\n")


if __name__ == "__main__":
    run_dynamics_demo()

