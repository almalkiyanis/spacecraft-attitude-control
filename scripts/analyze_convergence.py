import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Load the convergence_study file.
df = pd.read_csv("build/results/convergence_study.csv")


# Extract the simulation data.
dt = df["dt_s"].to_numpy()
err_euler = df["error_euler"].to_numpy()
err_rk4 = df["error_rk4"].to_numpy()

# Estimate both convergence slopes.
slope_euler, euler_origin = np.polyfit(np.log10(dt), np.log10(err_euler), 1)
slope_rk4, rk4_origin = np.polyfit(np.log10(dt), np.log10(err_rk4), 1)

# Create plots.
fig, ax = plt.subplots(figsize=(7, 6))

ax.loglog(dt, err_euler, marker="o", label=f"Euler (slope = {slope_euler:.2f})", color="royalblue")
ax.loglog(dt, err_rk4, marker="o", label=f"RK-4 (slope = {slope_rk4:.2f})", color="darkorange")
ax.legend()
ax.grid(alpha=0.3)
ax.set_xlabel(r"Time step $\Delta t$ [s]")
ax.set_ylabel("Quaternion error [-]")
ax.set_title("Attitude propagation convergence")

fig.tight_layout()
fig.savefig("docs/figures/convergence_study.png", bbox_inches="tight")

print(f"Convergence slope (Euler): {slope_euler:.2f}")
print(f"Convergence slope (RK4): {slope_rk4:.2f}")

plt.plot()