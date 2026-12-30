import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("build/results/environmental_perturbations.csv")

t = df["time_s"].to_numpy()

mu = 3.986e14
r = 7.0e6
n = np.sqrt(mu / r**3)
T = 2 * np.pi / n

inertia_B = np.diag([2.0, 3.0, 4.0])

tilt = np.deg2rad(15.0)

earth_dipole_I = 8e22 * np.array([
    np.sin(tilt), 0.0, -np.cos(tilt)
])

spacecraft_dipole_B = np.array([0.05, 0.0, 0.0])

# Quaternion to passive rotation matrix R_BI
w, x, y, z = df[["q0", "q1", "q2", "q3"]].to_numpy().T

R_BI = np.stack([
    1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y),
    2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x),
    2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)
], axis=1).reshape(-1, 3, 3)

# Orbital frame
c = np.cos(n * t)
s = np.sin(n * t)
zeros = np.zeros_like(t)
ones = np.ones_like(t)

R_OI = np.stack([
     c,     s,     zeros,
    -s,     c,     zeros,
     zeros, zeros, ones
], axis=1).reshape(-1, 3, 3)

# Orbital-to-body rotation
R_BO = R_BI @ R_OI.transpose(0, 2, 1)

# Total attitude misalignment
trace = np.trace(R_BO, axis1=1, axis2=2)

alpha = np.arccos(
    np.clip((trace - 1.0) / 2.0, -1.0, 1.0)
)

# Relative angular velocity
omega_B = df[
    ["omega_B_x", "omega_B_y", "omega_B_z"]
].to_numpy()

omega_rel_B = omega_B - n * R_BI[:, :, 2]

# Radial unit vector
r_hat_I = np.column_stack([c, s, zeros])

r_hat_B = np.einsum(
    "nij,nj->ni", R_BI, r_hat_I
)

# Gravity-gradient torque
torque_gg = 3 * n**2 * np.cross(
    r_hat_B,
    r_hat_B @ inertia_B.T
)

# Magnetic field
projection = r_hat_I @ earth_dipole_I

B_I = (1e-7 / r**3) * (
    3 * projection[:, None] * r_hat_I
    - earth_dipole_I
)

B_B = np.einsum("nij,nj->ni", R_BI, B_I)

# Magnetic and total torques
torque_mag = np.cross(spacecraft_dipole_B, B_B)
torque_total = torque_gg + torque_mag

print("Initial reconstructed torque:", torque_total[0])

# Visualization
fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)

axes[0].plot(t / T, np.rad2deg(alpha))
axes[0].set_ylabel("RTN misalignment [deg]")

for i, label in enumerate(["X", "Y", "Z"]):
    axes[1].plot(
        t / T,
        omega_rel_B[:, i] * 1e3,
        label=label
    )

axes[1].set_ylabel("Relative rate [mrad/s]")
axes[1].legend()

for torque, label in [
    (torque_gg, "Gravity gradient"),
    (torque_mag, "Magnetic"),
    (torque_total, "Total")
]:
    axes[2].plot(
        t / T,
        np.linalg.norm(torque, axis=1) * 1e6,
        label=label
    )

axes[2].set_ylabel("Torque magnitude [µN·m]")
axes[2].set_xlabel("Orbital periods")
axes[2].legend()

for ax in axes:
    ax.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig(
    "build/results/plots/environmental_perturbations.pdf",
    dpi=160
)

plt.savefig(
    "build/results/plots/environmental_perturbations.pdf",
    dpi=160
)


energy = 0.5 * np.einsum(
    "ni,ij,nj->n", omega_B, inertia_B, omega_B
)

power = np.sum(omega_B * torque_total, axis=1)

work = np.concatenate((
    [0.0],
    np.cumsum(
        0.5 * (power[1:] + power[:-1]) * np.diff(t)
    )
))

residual = energy - energy[0] - work

print(
    "Maximum relative work-energy residual:",
    np.max(np.abs(residual)) / energy[0]
)

plt.close('all')