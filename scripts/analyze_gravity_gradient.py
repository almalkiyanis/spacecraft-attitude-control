import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("build/results/gravity_gradient_motion.csv")

t = df["time_s"].to_numpy()

mu = 3.986e14
r = 7.0e6

n = np.sqrt(mu / r**3)
T = 2 * np.pi / n

# Inertial attitude angle
theta_B = np.unwrap(
    -2 * np.arctan2(df["q3"], df["q0"])
)

# Orbital frame angle
theta_O = n * t

# Relative attitude and angular velocity
delta = theta_B - theta_O
omega_rel = df["omega_B_z"] - n

# Analytical garvity-gradient torque for planar motion
Ix = 2.0
Iy = 3.0

torque_z = -1.5 * n**2 * (Iy - Ix) * np.sin(2 * delta)

fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

axes[0].plot(t / T, np.rad2deg(delta))
axes[0].set_ylabel("Relative attitude [deg]")

axes[1].plot(t / T, omega_rel * 1e3)
axes[1].set_ylabel("Relative rate [mrad/s]")

axes[2].plot(t / T, torque_z * 1e6)
axes[2].set_ylabel("Torque [µN·m]")
axes[2].set_xlabel("Orbital periods")

for ax in axes:
    ax.grid(True, alpha=0.3)


Iz = 4.0

energy = (
    0.5 * Iz * omega_rel**2
    + 1.5 * n**2 * (Iy - Ix) * np.sin(delta)**2
)

relative_error = np.abs(energy - energy[0]) / energy[0]

print(f"Maximum relative energy error: {relative_error.max():.3e}")

plt.tight_layout()
plt.show()
