"""
Reproducible Vehicle Dynamics Adaptation Experiment for OpenRaceStack.

Compares four regimes across two distinct vehicle configurations (F1TENTH and RoboRacer):
  1. Baseline Model without Adaptation (uncalibrated nominal parameters).
  2. Conventional Manual Recalibration (static scalar derating heuristic).
  3. Automatic Parameter Identification (offline batch least squares).
  4. Adaptive Model Approach (online recursive estimation + real-time control adaptation).

Measures:
  - Model prediction error (RMSE pos in meters).
  - Calibration time (ms).
  - Parameter convergence error (%).
  - Robustness (max cross-track deviation and stability flag).
  - Computational cost (per-step runtime in microseconds).
"""

import json
from dataclasses import asdict
from pathlib import Path

from Localization.core.adaptation import run_adaptation_comparison_experiment


def run_full_adaptation_benchmarks(output_json: str | Path | None = "adaptation_experiment_results.json"):
    print("=" * 95)
    print("OpenRaceStack — Reproducible Cross-Platform Dynamics Adaptation Experiment")
    print("=" * 95)

    platforms = ["f1tenth", "roboracer"]
    all_results = {}

    for vehicle in platforms:
        print(f"\n>>> Running 4-Regime Adaptation Benchmark for: {vehicle.upper()} <<<")
        results = run_adaptation_comparison_experiment(
            vehicle_name=vehicle,
            true_friction_drop=0.45,  # 55% surface grip loss (wet transition)
            sim_time_s=2.0,
            dt=0.05,
            random_seed=42,
        )
        all_results[vehicle] = {k: asdict(v) for k, v in results.items()}

        print(f"\n{'Regime':<35} {'RMSE Pos (m)':<14} {'Param Err (%)':<15} {'Calib Time':<14} {'Cost (us/step)':<16}")
        print("-" * 95)
        for _, report in results.items():
            calib_str = f"{report.calibration_time_ms:.1f} ms" if report.calibration_time_ms < 1000 else f"{report.calibration_time_ms/1000:.1f} s"
            print(
                f"{report.regime_name:<35} "
                f"{report.final_rmse_pos_m:<14.3f} "
                f"{report.parameter_error_pct:<15.1f} "
                f"{calib_str:<14} "
                f"{report.computation_cost_us:<16.1f}"
            )

    if output_json:
        out_p = Path(output_json)
        with open(out_p, "w", encoding="utf-8") as f:
            json.dump(all_results, f, indent=2)
        print(f"\nAll benchmark results successfully saved to: {out_p.resolve()}")

    return all_results


if __name__ == "__main__":
    run_full_adaptation_benchmarks()
