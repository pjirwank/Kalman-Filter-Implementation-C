import csv
from math import sqrt
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    data_path = Path("kalman_results.csv")
    if not data_path.is_file():
        raise SystemExit("Run the C++ simulation first to create kalman_results.csv.")

    with data_path.open(newline="") as data_file:
        reader = csv.DictReader(data_file)
        if not {"position_variance", "velocity_variance"}.issubset(reader.fieldnames or []):
            raise SystemExit("Rebuild and run the C++ simulation to export covariance data.")
        rows = list(reader)

    time = [float(row["time"]) for row in rows]
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 6), layout="constrained")
    uncertainty_figure, uncertainty_axes = plt.subplots(
        2, 1, sharex=True, figsize=(8, 6), layout="constrained"
    )

    for axis, uncertainty_axis, quantity in zip(axes, uncertainty_axes, ("position", "velocity")):
        true_values = [float(row[f"true_{quantity}"]) for row in rows]
        estimates = [float(row[f"estimated_{quantity}"]) for row in rows]
        axis.plot(time, true_values, label="True")
        axis.plot(time, estimates, "--", label="Kalman estimate")
        axis.set_ylabel(quantity.capitalize())
        axis.grid(alpha=0.25)
        axis.legend()

        errors = [estimate - truth for estimate, truth in zip(estimates, true_values)]
        bounds = [1.96 * sqrt(float(row[f"{quantity}_variance"])) for row in rows]
        uncertainty_axis.fill_between(
            time, [-bound for bound in bounds], bounds, alpha=0.25, label="±1.96σ"
        )
        uncertainty_axis.plot(time, errors, color="tab:orange", label="Estimate − true value")
        uncertainty_axis.axhline(0, color="0.5", linewidth=0.8)
        uncertainty_axis.set_ylabel(f"{quantity.capitalize()} error")
        uncertainty_axis.grid(alpha=0.25)
        uncertainty_axis.legend()
        uncertainty_axis.set_yscale("symlog", linthresh=0.1)

    axes[-1].set_xlabel("Time (s)")
    output_path = Path("kalman_results.png")
    figure.savefig(output_path, dpi=180)
    print(f"Saved {output_path}")
    uncertainty_axes[-1].set_xlabel("Time (s)")
    uncertainty_path = Path("kalman_uncertainty.png")
    uncertainty_figure.savefig(uncertainty_path, dpi=180)
    print(f"Saved {uncertainty_path}")


if __name__ == "__main__":
    main()
