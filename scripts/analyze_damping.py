import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Load the simulated trajectory.
trajectory = pd.read_csv("build/results/angular_velocity_damping.csv")

# Extract the simulation time.
t = trajectory["time_s"].to_numpy()


# Extract body-frame angular velocity components.
columns = ["omega_B_x", "omega_B_y", "omega_B_z"]

omega_B = trajectory[columns].to_numpy()

# Create three vertically stacked plots sharing the time axis.
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

# Angular velocity components.
for i, component in enumerate(["x", "y", "z"]):
    ax = axes[i]

    ax.plot(t, omega_B[:, i], color="royalblue")

    ax.set_ylabel(rf"$\omega_{component}$ [rad/s]")
    ax.grid(alpha=0.3)

axes[-1].set_xlabel("Time [s]")

fig.suptitle("Torque-dependent rigid-body motion")
fig.tight_layout()
fig.savefig("docs/figures/damping_angular_velocity.png", bbox_inches="tight")



# --- Rotational kinetic energy --------------------------------------------

inertia_B = np.diag([2.0, 3.0, 4.0])


def kinetic_energy(omega, inertia):
    """Compute rotational kinetic energy at each trajectory sample."""
    H_B = omega @ inertia.T
    return 0.5 * np.sum(omega * H_B, axis=1)


# Compute kinetic energy.
T = kinetic_energy(omega_B, inertia_B)


# --- Kinetic energy plot ---------------------------------------------------

fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, T, color="royalblue")

ax.set_xlabel("Time [s]")
ax.set_ylabel(r"Kinetic energy $T$ [J]")
ax.set_title("Torque-dependent rigid-body kinetic energy")
ax.grid(alpha=0.3)

fig.tight_layout()
fig.savefig("docs/figures/damping_kinetic_energy.png", bbox_inches="tight")



# --- Angular Velocity Magnitude ----------------------------------------------

omega_mag = np.linalg.norm(omega_B, axis=1)

fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, omega_mag, color="royalblue")

ax.set_xlabel("Time [s]")
ax.set_ylabel(r"Angular velocity magnitude $||\omega_B||$ [rad/s]")
ax.set_title("Torque-dependent rigid-body angular velocity magnitude")
ax.semilogy()
ax.grid(alpha=0.3)

fig.tight_layout()
fig.savefig("docs/figures/damping_angular_speed.png", bbox_inches="tight")

plt.plot()

