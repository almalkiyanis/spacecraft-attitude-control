# Spacecraft Attitude Control

A C++17 spacecraft **Attitude Determination and Control System (ADCS)** simulator built from first principles, with Python numerical validation and an interactive Svelte/Three.js trajectory viewer.

The goal is a complete, reproducible closed-loop ADCS encompassing dynamics, the orbital environment, sensors, attitude determination and estimation, guidance, actuators and control. Each subsystem is derived, implemented, tested and documented before integration.

> **Current status (2026-12-31):** Milestones 0-9 and both visualization checkpoints are complete. **Next: Milestone 10 (TRIAD, Wahba and QUEST).** The latest reported local runs passed **19/19 CTest targets** and **16/16 viewer JavaScript tests**; the viewer production build succeeded. The [v0.1.0 release](https://github.com/almalkiyanis/spacecraft-attitude-control/releases/tag/v0.1.0) is the original propagation core. Environment, sensors and estimation will form v0.2.0.

![PATATA-1 orbital replay with reference frames and synchronized spacecraft telemetry](docs/figures/orbital_viewer.png)

*PATATA-1 Mission Control: replay of the coupled environmental perturbations trajectory. Earth textures by Solar System Scope ([credits and license](viewer/README.md#texture-credits)).*

## Implemented capabilities

- **Attitude math and kinematics:** SO(3), passive rotation matrices, scalar-first Hamilton quaternions, axis-angle and ZYX Euler conversions, analytical constant-rate propagation and double-cover-aware comparison.
- **Rigid-body dynamics and propagation:** inertia validation, Euler's equations, angular momentum and energy, Euler/RK4 integrators, stage-dependent body torques and precision-preserving trajectory CSV export.
- **Orbital environment:** prescribed circular orbits, RTN rotation, gravity-gradient and idealized centered magnetic dipole disturbances; both torques evaluated and summed in B at integration stages.
- **Sensor simulation (PATATA-2):** gyro, magnetometer, Sun sensor, constant bias, Gaussian measurement noise, bias random walk, explicit RNG and state, synchronized timestamped sampling after truth propagation.
- **Reproducible validation:** analytical solutions, conservation and work-energy diagnostics, convergence, statistical sensor tests and standalone examples.
- **3D replay (PATATA-1):** textured Earth, four scenarios, spacecraft tracking, body and RTN frames, orbital and attitude telemetry, interpolation and playback speeds from ×1 to ×1000. The browser does not integrate dynamics or estimate attitude.

## Progress

| Stage | Status |
|---|---|
| M0-7: Attitude math, dynamics, numerical propagation | ✅ Complete |
| M8: Orbital environment | ✅ Complete |
| Visualization checkpoints 7.5 and II | ✅ Complete |
| M9: Sensor models and PATATA-2 | ✅ Complete |
| M10: Attitude determination | ⏳ Next |
| M11: State estimation / MEKF | Planned |
| M12-18: Guidance, control, actuators, integrated ADCS | Planned |

See the [roadmap](docs/ROADMAP.md) for the upcoming work and the [completed milestone record](docs/MILESTONES.md) for the detailed technical history.

## Numerical validation

| Benchmark | Reported result |
|---|---|
| Analytical attitude convergence | Euler order 1.00; RK4 order 4.00 |
| Planar gravity-gradient libration | Period ≈ 1.19 orbits; max relative libration-energy error 1.037 × 10⁻¹² |
| Combined environmental perturbations | Max relative work-energy residual 8.347 × 10⁻⁷ (includes post-processing quadrature error) |
| PATATA-2 gyroscope and magnetometer noise | Sample standard deviations within 1.29% of configured values |
| PATATA-2 Sun sensor | Angular RMS 0.2423° (small-angle expectation ≈ 0.2431°); max unit-norm error 3.33 × 10⁻¹⁶ |

These are results of specific numerical experiments, not general accuracy guarantees. Full assumptions, figures, metrics and reproduction instructions are in the [validation report](docs/VALIDATION.md).

### Latest experiment: PATATA-2

The three-orbit environmental trajectory now drives a sensor suite with 6,001 samples (seed 42). Measurements include white noise and slowly varying biases; the Sun observation is renormalized. The new sensor module contains 55 GoogleTest cases across six CTest targets.

![PATATA-2 sensor residuals, bias drift and Sun direction error over three orbits](docs/figures/patata2_errors.png)

[Measurement comparison, instrument configuration and full results](docs/VALIDATION.md#patata-2-sensor-characterization). All sensor parameters are illustrative; the model assumes always-visible fixed inertial Sun direction, common sampling timestamps and simplified environment. The current 3D viewer still displays truth, not sensor outputs or estimates.

## Build and test

Requirements: C++17 compiler, CMake ≥ 3.20, Eigen 3 and GoogleTest.

Ubuntu / WSL2:

```bash
sudo apt install build-essential cmake libeigen3-dev libgtest-dev
git clone https://github.com/almalkiyanis/spacecraft-attitude-control.git
cd spacecraft-attitude-control
./scripts/exec_tests.sh
```

The script configures the project, builds and runs CTest. To run a particular CTest target, e.g. `./scripts/exec_tests.sh -R test_sensor_suite`.

To reproduce PATATA-2 from the repository root:

```bash
sudo apt install python3-venv
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy pandas matplotlib
./build/patata2
MPLBACKEND=Agg python scripts/analyze_patata2.py
```

Outputs are in `build/results/`, with the plots in `build/results/plots/`. See [all experiments](docs/VALIDATION.md#reproduce-the-numerical-experiments) and [viewer setup and playback](viewer/README.md#run-the-viewer).

## Project structure

| Path | Purpose |
|---|---|
| [include/sac](include/sac/) and [src](src/) | C++ interfaces and implementations: attitude, dynamics, propagation, environment, sensors |
| [tests](tests/) | GoogleTest unit and integration tests |
| [examples](examples/) | Standalone reproducible simulations and convergence experiments |
| [scripts](scripts/) | Python analysis and test workflow |
| [viewer](viewer/) | Svelte/Three.js attitude replay and Node.js tests |
| [docs](docs/) | Mathematical conventions, plan, milestone history, validation and figures |

## Documentation

| Document | Contents |
|---|---|
| [Roadmap](docs/ROADMAP.md) | Current status, future milestones and next task |
| [Completed milestones](docs/MILESTONES.md) | Detailed implementation and testing history |
| [Numerical validation](docs/VALIDATION.md) | Benchmark results, figures and instructions to reproduce them |
| [Conventions](docs/conventions.md) | Reference frames, equations, quaternion signs, units and sensor interfaces |
| [Viewer README](viewer/README.md) | Replay setup, controls, telemetry, validation and texture attribution |

The simulation uses the passive convention `v_B = R_BI v_I`, Hamilton scalar-first `q_BI` and body angular velocity relative to I expressed in B. Internal quantities use SI units; q and −q represent the same attitude. See [conventions](docs/conventions.md) before adding new dynamics, sensor or estimation code.

## References

- H. Schaub, *Attitude Dynamics Fundamentals*
- K. Lynch & F. Park, *Modern Robotics*, ch. 3
- F. L. Markley & J. L. Crassidis, *Fundamentals of Spacecraft Attitude Determination and Control* (upcoming phases)

## Author

**Yanis Al Malki**

- Physics graduate (Magistère de Physique Fondamentale, Université Paris-Saclay).
- MSc student in Space Science and Technology at Universidad de Alcalá, focusing on GNC/AOCS.
