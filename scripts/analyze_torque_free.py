import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Load the simulated trajectories.
euler = pd.read_csv("build/results/torque_free_euler.csv")
rk4 = pd.read_csv("build/results/torque_free_rk4.csv")

# Extract the common simulation time.
t = euler["time_s"].to_numpy()

# Ensure that both trajectories use the same timestamps.
assert np.array_equal(t, rk4["time_s"].to_numpy())

# Extract body-frame angular velocity components.
columns = ["omega_B_x", "omega_B_y", "omega_B_z"]

omega_euler = euler[columns].to_numpy()
omega_rk4 = rk4[columns].to_numpy()

# Create three vertically stacked plots sharing the time axis.
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

# Compare both integrators for each angular velocity component.
for i, component in enumerate(["x", "y", "z"]):
    ax = axes[i]

    ax.plot(t, omega_euler[:, i], label="Euler", color="royalblue")
    ax.plot(t, omega_rk4[:, i], label="RK4", color="darkorange")

    ax.set_ylabel(rf"$\omega_{component}$ [rad/s]")
    ax.legend()
    ax.grid(alpha=0.3)

axes[-1].set_xlabel("Time [s]")

fig.suptitle("Torque-free rigid-body motion")
fig.tight_layout()
fig.savefig("docs/figures/angular_velocity.png", bbox_inches="tight")



# --- Rotational kinetic energy --------------------------------------------

inertia_B = np.diag([2.0, 3.0, 4.0])


def kinetic_energy(omega, inertia):
    """Compute rotational kinetic energy at each trajectory sample."""
    H_B = omega @ inertia.T
    return 0.5 * np.sum(omega * H_B, axis=1)


# Compute kinetic energy along both trajectories.
T_euler = kinetic_energy(omega_euler, inertia_B)
T_rk4 = kinetic_energy(omega_rk4, inertia_B)

# Use the initial energy as the reference value.
T_0 = T_euler[0]

# Compute absolute relative energy errors in percentage.
err_euler = 100.0 * np.abs((T_euler - T_0) / T_0)
err_rk4 = 100.0 * np.abs((T_rk4 - T_0) / T_0)


# --- Kinetic energy plot ---------------------------------------------------

fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, T_euler, label="Euler", color="royalblue")
ax.plot(t, T_rk4, label="RK4", color="darkorange")

ax.set_xlabel("Time [s]")
ax.set_ylabel(r"Kinetic energy $T$ [J]")
ax.set_title("Torque-free rigid-body kinetic energy")
ax.legend()
ax.grid(alpha=0.3)

fig.tight_layout()
fig.savefig("build/results/plots/kinetic_energy.pdf", bbox_inches="tight")


# --- Relative energy error plot --------------------------------------------

# Mask zero errors, which cannot be represented on a logarithmic scale.
err_euler_plot = np.where(err_euler > 0.0, err_euler, np.nan)
err_rk4_plot = np.where(err_rk4 > 0.0, err_rk4, np.nan)

fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, err_euler_plot, label="Euler", color="royalblue")
ax.plot(t, err_rk4_plot, label="RK4", color="darkorange")

ax.set_xlabel("Time [s]")
ax.set_ylabel("Absolute relative energy error [%]")
ax.set_title("Rotational kinetic energy conservation")
ax.set_yscale("log")
ax.legend()
ax.grid(alpha=0.3, which="both")

fig.tight_layout()
fig.savefig("docs/figures/kinetic_energy_err.png", bbox_inches="tight")


# --- Angular Momentum --------------------------------------------------------

# Extract quaternion components.

q_columns = ["q0", "q1", "q2", "q3"]

q_euler = euler[q_columns].to_numpy()
q_rk4 = rk4[q_columns].to_numpy()

# Compute body-frame angular momentum components.

H_B_euler = omega_euler @ inertia_B.T
H_B_rk4  = omega_rk4 @ inertia_B.T 

# Compute inertial angular momentum components
def inertial_angular_momentum(q, H_B):
    q0 = q[:, :1]
    qv = q[:, 1:]
    res = []

    for i in range(len(q)):
        res.append(
            (q0[i]**2 - np.dot(qv[i], qv[i])) * H_B[i]
            + 2 * qv[i] * np.dot(qv[i], H_B[i])
            - 2 * q0[i] * np.cross(qv[i], H_B[i])
        )

    return np.array(res)

H_I_euler = inertial_angular_momentum(q_euler, H_B_euler)
H_I_rk4 = inertial_angular_momentum(q_rk4, H_B_rk4)


# Create three vertically stacked plots sharing the time axis.
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

# Compare both integrators for each angular velocity component.
for i, component in enumerate(["x", "y", "z"]):
    ax = axes[i]

    ax.plot(t, H_I_euler[:, i], label="Euler", color="royalblue")
    ax.plot(t, H_I_rk4[:, i], label="RK4", color="darkorange")

    ax.set_ylabel(rf"$H_{component}$ [kg m$^2$/s]")
    ax.legend()
    ax.grid(alpha=0.3)

axes[-1].set_xlabel("Time [s]")

fig.suptitle("Torque-free inertial angular momentum")
fig.tight_layout()
fig.savefig("build/results/plots/angular_momentum.pdf", bbox_inches="tight")

# --- Relative momentum error plot --------------------------------------------

# Use the initial inertial angular momentum as the reference.
H_0 = H_B_euler[0]
H_0_norm = np.linalg.norm(H_0)

# Compute relative angular momentum errors in percentage.
err_H_euler = 100.0 * np.linalg.norm((H_I_euler - H_0), axis=1) / H_0_norm
err_H_rk4 = 100.0 * np.linalg.norm((H_I_rk4 - H_0), axis=1) / H_0_norm

# Mask zero errors, which cannot be represented on a logarithmic scale.
err_H_euler_plot = np.where(err_H_euler > 0.0, err_H_euler, np.nan)
err_H_rk4_plot = np.where(err_H_rk4 > 0.0, err_H_rk4, np.nan)


fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, err_H_euler_plot, label="Euler", color="royalblue")
ax.plot(t, err_H_rk4_plot, label="RK4", color="darkorange")

ax.set_xlabel("Time [s]")
ax.set_ylabel("Absolute relative angular momentum error [%]")
ax.set_title("Inertial angular momentum conservation")
ax.set_yscale("log")
ax.legend()
ax.grid(alpha=0.3, which="both")

fig.tight_layout()
fig.savefig("docs/figures/angular_momentum_err.png", bbox_inches="tight")

plt.close('all')

# --- Absolute quaternion error plot percentage ------------------------------------------

# Compute absolute quaterniorn norm errors in percentage.
err_q_euler =  100 * np.abs(np.linalg.norm(q_euler, axis=1) - 1)
err_q_rk4 = 100 * np.abs(np.linalg.norm(q_rk4, axis=1) - 1)

# Mask zero errors, which cannot be represented on a logarithmic scale.
err_q_euler_plot = np.where(err_q_euler > 0.0, err_q_euler, np.nan)
err_q_rk4_plot = np.where(err_q_rk4 > 0.0, err_q_rk4, np.nan)


fig, ax = plt.subplots(figsize=(10, 5))

ax.plot(t, err_q_euler_plot, label="Euler", color="royalblue")
ax.plot(t, err_q_rk4_plot, label="RK4", color="darkorange")

ax.set_xlabel("Time [s]")
ax.set_ylabel("Absolute quaternion unitariy norm error [%]")
ax.set_title("Unit quaternion norm")
ax.set_yscale("log")
ax.legend()
ax.grid(alpha=0.3, which="both")

fig.tight_layout()
fig.savefig("build/results/plots/quaternion_norm_err.pdf", bbox_inches="tight")

plt.close('all')

