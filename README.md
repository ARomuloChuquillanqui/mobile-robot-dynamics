# Differential-Drive Robot: Dynamic Modeling and Prototype Validation

Dynamic model of a two-wheel differential-drive robot (2 TT 1:48 DC motors, TB6612FNG driver, caster ball) built three ways — **Simscape Multibody**, **Euler–Lagrange in Simulink** and a **classical Newton–Euler** formulation — and compared with a physical prototype tracked on video.

> Labs 4.2 and 4.3, **Rigid-Body Dynamics (MT2001)**, Universidad de Ingeniería y Tecnología (UTEC), Lima, Peru — 2026-2.

📄 [Report (PDF)](docs/report.pdf) · 🌐 [Project page](https://aromulochuquillanqui.github.io/projects/5_mobile_robots/)

| Trajectory 2 in Simscape | 3D animation |
| :---: | :---: |
| ![trajectory](docs/figures/robot_trajectory.png) | ![strobe](docs/figures/robot_strobe.png) |

## Model

States: `s = [x, y, psi, wR, wL, iR, iL]` — position and heading of the axle midpoint, wheel speeds and motor currents. Both motors are driven open loop with the same phase-based PWM (duty) profile in every model.

Lagrange form used in `modelo_analitico.m` and in the Simulink model:

```
Mbar * dw/dt + Vbar * w = tau - tau_rr
```

| Simscape model | Lagrange model in Simulink |
| :---: | :---: |
| ![simscape](docs/figures/robot_simscape.png) | ![lagrange](docs/figures/robot_lagrange.png) |

## Files

| File | What it does |
| --- | --- |
| `src/init_robot_diferencial.m` | Creates the parameter structure `P` and the PWM profile for the selected trajectory. **Run first.** |
| `src/modelo_analitico.m` | Analytical model, `'lagrange'` or `'clasica'` (Newton–Euler), solved with `ode45`. |
| `src/crear_modelo_lagrange.m` | Builds `robot_diferencial_lagrange.slx` automatically (Simulink blocks + MATLAB Functions). |
| `src/parametros_lagrange.m` | Numeric parameters for the MATLAB Function blocks. |
| `src/simular_lagrange_simulink.m` | Simulates the Lagrange model for trajectories 1 and 2 and validates it against `modelo_analitico.m`. |
| `src/graficas_experimentales.m` | Prototype variables from Tracker data: speed, wheel speeds (measured) and torque and current (estimated). |
| `src/postproceso_lab4.m` | Compares Simscape vs. Lagrange vs. classical vs. prototype. |
| `src/carcasa_simscape.m`, `src/figura_carcasa.m` | XY trajectory plots with the robot body drawn along the path. |

## How to run

```matlab
cd src
TRAY_SEL = 2;                 % trajectory 1 or 2
init_robot_diferencial        % parameters and PWM profile
simular_lagrange_simulink     % builds and simulates the Lagrange model
```

Not included in this repository: the Simscape model `robot_diferencial_simscape.slx` and the Tracker data files (`.txt`), so `carcasa_simscape.m`, `postproceso_lab4.m` and `graficas_experimentales.m` need them to run.

## Authors

Group 1 — Mauricio Paro Alvarez · Jesus Abanto Romero · Nadia Bances Nuñez · Abel Romulo Chuquillanqui Maraví · Ronald Oliden Serrato

Instructor: Walter Barrutia — UTEC.
