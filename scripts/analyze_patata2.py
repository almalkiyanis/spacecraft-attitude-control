from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# --- Load data -------------------------------------------------------------

results_dir = Path("build/results")
plots_dir = results_dir / "plots"
plots_dir.mkdir(parents=True, exist_ok=True)

truth = pd.read_csv(results_dir / "patata2_truth.csv")
sensors = pd.read_csv(results_dir / "patata2_sensors.csv")

t = truth["time_s"].to_numpy()

if len(truth) != len(sensors) or not np.allclose(
    t, sensors["time_s"].to_numpy(), rtol=0, atol=1e-8
):
    raise ValueError("Truth and sensor timestamps do not match.")

mu = 3.986e14
r = 7e6
T = 2 * np.pi * np.sqrt(r**3 / mu)

orbits = t / T


def vector(df, prefix):
    return df[
        [f"{prefix}_{axis}" for axis in "xyz"]
    ].to_numpy()


# --- Ground truth ---------------------------------------------------------

omega_true = vector(truth, "omega_B")

w, x, y, z = truth[["q0", "q1", "q2", "q3"]].to_numpy().T

R_BI = np.stack([
    1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y),
    2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x),
    2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)
], axis=1).reshape(-1, 3, 3)

B_I = vector(sensors, "B_I")
sun_I = vector(sensors, "sun_I")

B_true = np.einsum("nij,nj->ni", R_BI, B_I)

sun_I = sun_I / np.linalg.norm(sun_I, axis=1, keepdims=True)
sun_true = np.einsum("nij,nj->ni", R_BI, sun_I)

# --- Sensor measurements --------------------------------------------------

omega_measured = vector(sensors, "gyro_measured_B")
B_measured = vector(sensors, "mag_measured_B")
sun_measured = vector(sensors, "sun_measured_B")

gyro_bias = vector(sensors, "gyro_bias_true_B")
mag_bias = vector(sensors, "mag_bias_true_B")

# --- Measurement errors ---------------------------------------------------

gyro_error = omega_measured - omega_true
mag_error = B_measured - B_true

gyro_noise = gyro_error - gyro_bias
mag_noise = mag_error - mag_bias

sun_error_deg = np.rad2deg(np.arctan2(
    np.linalg.norm(np.cross(sun_true, sun_measured), axis=1),
    np.sum(sun_true * sun_measured, axis=1)
))

# --- Numerical diagnostics ------------------------------------------------

print(f"Samples: {len(t)}")
print(f"Orbital revolutions: {orbits[-1]:.3f}")

print("\nGyroscope noise standard deviation [rad/s]:")
print(np.std(gyro_noise, axis=0, ddof=1))

print("\nMagnetometer noise standard deviation [T]:")
print(np.std(mag_noise, axis=0, ddof=1))

print("\nSun sensor angular RMS error [deg]:")
print(np.sqrt(np.mean(sun_error_deg**2)))

print("\nMaximum sun sensor norm error:")
print(np.max(np.abs(
    np.linalg.norm(sun_measured, axis=1) - 1.0
)))

# --- Figure 1: Truth vs measurements ---------------------------------------

colors = ["#dc5050", "#279968", "#367dcc"]

fig, axes = plt.subplots(
    3, 3, figsize=(15, 10), sharex=True,
    constrained_layout=True
)

datasets = [
    ("Gyroscope", omega_true, omega_measured, 1e3, "mrad/s"),
    ("Magnetometer", B_true, B_measured, 1e6, "µT"),
    ("Sun sensor", sun_true, sun_measured, 1.0, "Direction")
]

for row, (name, actual, measured, scale, unit) in enumerate(datasets):
    for axis in range(3):
        ax = axes[row, axis]

        ax.plot(
            orbits, measured[:, axis] * scale,
            color=colors[axis], alpha=0.65,
            linewidth=0.8, label="Measured"
        )

        ax.plot(
            orbits, actual[:, axis] * scale,
            color="black", linewidth=1.3, label="Truth"
        )

        ax.set_title(f"{name} · {'XYZ'[axis]}")
        ax.set_ylabel(unit)
        ax.grid(alpha=0.2)

        if row == 2:
            ax.set_xlabel("Orbital revolutions")

axes[0, 0].legend()

fig.suptitle("PATATA-2 | Instrument measurements", fontsize=16)

fig.savefig(
    plots_dir / "patata2_measurements.png",
    dpi=180
)

plt.close(fig)

# --- Figure 2: Measurement errors and bias drift --------------------------

fig, axes = plt.subplots(
    3, 1, figsize=(13, 10), sharex=True,
    constrained_layout=True
)

for axis, label in enumerate("XYZ"):
    axes[0].plot(
        orbits, gyro_error[:, axis] * 1e3,
        color=colors[axis], alpha=0.35, linewidth=0.7
    )

    axes[0].plot(
        orbits, gyro_bias[:, axis] * 1e3,
        color=colors[axis], linewidth=1.7, label=f"Bias {label}"
    )

    axes[1].plot(
        orbits, mag_error[:, axis] * 1e6,
        color=colors[axis], alpha=0.35, linewidth=0.7
    )

    axes[1].plot(
        orbits, mag_bias[:, axis] * 1e6,
        color=colors[axis], linewidth=1.7, label=f"Bias {label}"
    )

axes[0].set_title("Gyroscope measurement error and bias drift")
axes[0].set_ylabel("Error [mrad/s]")
axes[0].legend()

axes[1].set_title("Magnetometer measurement error and bias drift")
axes[1].set_ylabel("Error [µT]")
axes[1].legend()

axes[2].plot(
    orbits, sun_error_deg,
    color="#d99b28", linewidth=0.7
)

axes[2].set_title("Sun sensor angular error")
axes[2].set_ylabel("Angular error [deg]")
axes[2].set_xlabel("Orbital revolutions")

for ax in axes:
    ax.grid(alpha=0.25)

fig.suptitle("PATATA-2 | Sensor error characterization", fontsize=16)

fig.savefig(
    plots_dir / "patata2_errors.png",
    dpi=180
)

plt.close(fig)