# Energy-Efficient Distillation Column Using Improved Process Control

MATLAB/Simulink code for the project. A tray-by-tray model of Skogestad's Column A is validated and identified as FOPDT transfer functions. The RGA is used to choose the loop pairing. Two IMC-tuned PI controllers (base case) are then compared with PI + feed-flow feedforward (improved case), and the energy saving from operating closer to the product specifications is estimated.

Author: Khushal Durand · December 2026

## Requirements

- MATLAB R2020a or newer, with Simulink (no other toolboxes)
- All files in one folder, with that folder as MATLAB's current folder

## Files

| File | What it does |
|---|---|
| `main.m` | **Run this.** Calls every step in order, saves figures and results, prints a summary |
| `column_parameters.m` | All fixed numbers: Column A data, control settings, tests, energy and cost assumptions |
| `column_dynamics.m` | The nonlinear column model (82 states). Used by MATLAB and by the Simulink model |
| `column_analysis.m` | Steady state and validation, ±1 % and ±0.01 % step tests, FOPDT fits, steady-state gains, RGA |
| `controller_design.m` | IMC-based PI settings for both loops, and the feedforward gains and lag |
| `build_simulink_model.m` | Builds `column_control.slx` (run automatically by `main.m` the first time) |
| `simulate_column.m` | Runs one Simulink case (sets the workspace variables, then calls `sim`) |
| `closed_loop_tests.m` | Setpoint test, four disturbance tests for both control systems, robustness test |
| `energy_analysis.m` | Purity vs boilup, setpoint back-off search, reboiler duty, annual energy and cost |
| `make_plots.m` | Draws all figures and saves them in `figures/` |

## How to run

1. Open MATLAB and set the project folder as the current folder.
2. Type `main` and press Enter.

The first run builds `column_control.slx`. The whole run takes about 15–20 minutes, most of it the energy back-off search. To skip that search, set `run_energy = false` at the top of `main.m` (about 3 minutes).

**Outputs**
- Command Window: results of every step, ending with a *this run vs report* summary table
- `figures/`: profile, step tests, FOPDT fits, setpoint test, disturbance responses, flows, energy
- `results.mat`: all results (structures `p`, `A`, `ctrl`, `CL`, `E`)
- `column_control.slx`: the Simulink model

## Using the Simulink model by hand

One model covers both control systems:

- `ff_on = 0`: base case (two PI loops)
- `ff_on = 1`: improved case (PI + feedforward from the feed flow)

After `main` has finished, the workspace is ready (improved case). Open `column_control.slx` and press **Run**. To try other cases, change these variables in the Command Window first:

```matlab
ff_on  = 0;      % 0 = base PI, 1 = PI + feedforward
dF     = 0.10;   % feed flow step (+10 %) at t = 10 min
dzF    = 0;      % relative feed composition step (0.10 = zF 0.5 -> 0.55)
dxD_sp = 0;      % xD setpoint step [mole fraction]
eL = 0;  eV = 0; % actuator errors (robustness test: eL = -0.2, eV = 0.2)
```

If MATLAB was restarted, set up the workspace again without running everything:

```matlab
p = column_parameters();  A = column_analysis(p);  ctrl = controller_design(p, A);
simulate_column(p, ctrl, A.op, struct('ff_on', 1), false);
```

## Expected key results

| Quantity | Value |
|---|---|
| Steady state x_D / x_B | 0.990000 / 0.010000 |
| RGA λ11, Niederlinski index | 35.94, 0.0277 |
| PI settings (τc = 5 min) | Kc1 = 35.60, τI1 = 24.91 min; Kc2 = −29.44, τI2 = 24.00 min |
| Feedforward | ΔL = 2.706 ΔF; ΔV = 3.206 ΔF / (1.26 s + 1) |
| IAE x_D, F +10 % | 0.1892 (base) → 0.0148 (PI + FF) |
| Worst off-spec deviation x_D / x_B | 0.00192 → 0.00123 / 0.00296 → 0.00196 |
| Reboiler duty saving | 33.8 kW (1.95 %), about 975 GJ and Rs 5.34 lakh per year |

## Notes

- `column_dynamics.m` keeps its own copy of the Column A numbers because the Simulink MATLAB Function block calls it directly. If you change the column data, change it in both `column_parameters.m` and `column_dynamics.m`.
- The PI blocks have zero-crossing detection switched off. With the error at round-off level, the anti-windup logic otherwise makes the solver stall.
- Energy and cost assumptions: latent heat 30,700 kJ/kmol (benzene, NIST WebBook); 5-bar saturated steam (Engineering ToolBox); coal 4,500 kcal/kg at Rs 7,000/t; boiler efficiency 0.75; 8,000 h/yr. The percentage saving does not depend on these.
- Main references: Skogestad (1997) for Column A; Stephanopoulos (1984) for the control concepts; Rivera et al. (1986) and Skogestad (2003) for IMC tuning.

The project details, results, plots, and references are available in [Report.pdf](./Report.pdf).
