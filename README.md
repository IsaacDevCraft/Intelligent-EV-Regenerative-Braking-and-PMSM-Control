# Intelligent EV Regenerative Braking and PMSM Control

**Isaac Oguns · Control systems, electric drives and power electronics**  
MATLAB and Simulink R2024b · Engineering portfolio · Simulation study

![Recovery Switching measurements, vehicle and drive architecture, FOC loop, and startup voltage equations](figures/recovery-switching-engineering-overview.png)

## Engineering problem

An EV brake controller must meet the driver’s deceleration demand while recovering energy within axle adhesion, motor capability and battery charge limits. The inverter faces a separate problem at high speed. Back EMF, available voltage, phase current and DC-link energy determine whether the drive can synchronize and deliver torque. These constraints matter in EV brake blending, vehicle control, traction-inverter firmware and electric-drive validation.

I implemented six brake-blending strategies, compared two fuzzy-rule optimizers with equal search budgets, and audited the vehicle results. I then built a separate motor bench to follow current, torque and DC-link behavior through motoring, regeneration, synchronization and injected faults.

## System architecture

![The separate vehicle brake-blending environment and PMSM inverter protection bench](figures/system-architecture.png)

Phase 1 uses a longitudinal front-wheel-drive EV and an efficiency-map motor. Phase 2 uses the published DOE motor emulator on a prescribed-speed dynamometer. A read-only analysis can replay archived vehicle shaft speed and torque in the separate motor bench. The two phases do not form a closed-loop vehicle–inverter simulation.

[Control block diagrams and equations](docs/Control_Design.md)

## Phase 1 · Regenerative braking and fuzzy optimization

The vehicle model allocates braking force to the front and rear axles, limits front-axle regenerative torque, and supplies the remaining demand with friction brakes. The Mamdani controller uses braking intensity and battery SOC as inputs. PSO and GWO used the same objective, constraints, 25-member populations, 20 iterations and 20 seeded runs each. Both selected the same final fuzzy rule table in this experiment.

| Strategy on the UDDS training cycle | Gross recovery (kWh) | Net modeled battery use (Wh/km) |
| --- | ---: | ---: |
| Friction only | 0.000 | 194.44 |
| Fixed 50% regeneration | 0.278 | 171.31 |
| Conventional regen first | **0.555** | **148.28** |
| Baseline Mamdani fuzzy | 0.339 | 166.29 |
| PSO-tuned fuzzy | 0.492 | 153.50 |
| GWO-tuned fuzzy | 0.492 | 153.50 |

Relative to baseline fuzzy on UDDS, tuning increased gross regenerative energy by **45.44%** and reduced modeled net battery use by **7.69%**. **Conventional regen first recovered more energy than both optimized fuzzy strategies.** Its larger front-axle regenerative request explains the difference in this model. NEDC, WLTC Class 3b and HWFET are separate evaluation profiles. The supplementary FTP-75 trace overlaps UDDS. [UDDS result table](results/UDDS_Strategy_Comparison.csv) · [Standard-cycle comparison](results/Standard_Cycle_Comparison.csv)

![MATLAB-exported cumulative regenerative energy on UDDS. The PSO and GWO traces coincide.](figures/udds-regenerative-energy.png)

[Optimizer convergence across seeded runs](figures/optimizer-convergence.png)

## Phase 2 · PMSM control and inverter protection

The interior PMSM model uses d–q PI current control with cross-coupling compensation, anti-windup, maximum torque per ampere (MTPA), field weakening and space-vector PWM. The averaged and ideal switching inverter variants share the same plant. The DC link includes a capacitor, capped charger sink and hysteretic brake chopper. The supervisor monitors phase-current peaks separately from the d–q reference ceiling, inhibits torque when a fault latches, and isolates only after the measured phase current has cleared the opening criterion.

At **9,000 rpm and 350 V DC**, zero-current back EMF is **212.28 V phase peak**, above the **202.07 V** linear modulation limit. The revised supervisor rejects the connection. After an externally imposed speed reduction to 7,000 rpm, the drive synchronizes from the measured state, then builds field current as speed rises. At 9,000 rpm the switching model tracks **+39.97 and −40.08 N·m** against the ±40 N·m commands.

| Motor-drive evidence | Recorded result |
| --- | --- |
| Four published DOE motoring points | AC inverter output power differed by at most 3.46%. |
| Charger rejection with working chopper | 362.83 V DC-link peak. |
| Charger rejection with chopper disabled | 419.09 V peak, overvoltage latch and isolation after current rundown. |
| Protection checks | **126/126 passed across eight simulated fixtures.** |
| MATLAB and Simulink protection parity | **77 channels matched across 29,950 intervals.** |
| Original dynamometer checks | 113/118 passed. The five forced-start failures remain in the evidence. |

![MATLAB traces of speed reduction, field current, torque reversal and phase current](figures/high-speed-recovery.png)

[Original and protected startup](figures/cold-start-before-after.png) · [Charge and fault traces](figures/charge-rejection-and-faults.png) · [Protection checks](results/Protection_Checks.csv) · [Parity table](results/Native_Protection_Parity.csv)

## Native model views

| Vehicle brake blending | PMSM FOC bench | Protected PMSM bench |
| --- | --- | --- |
| [Stored model preview](figures/simulink-previews/EV_Regenerative_Braking.png) | [Stored model preview](figures/simulink-previews/PMSM_FOC_Bench.png) | [Stored model preview](figures/simulink-previews/PMSM_FOC_Protection_Bench.png) |

The model views are the original previews stored by Simulink in the native model files. The graphs above are archived MATLAB outputs. The protected model has nine native scopes covering torque, current, DC-link behavior, speed, and fault state. [Simulink models and setup](simulink/README.md) · [75-second recorded-trace demo](docs/simulation-demo.html) · [Technical case study](docs/Technical_Case_Study.pdf)

## Simulation, validation and reproduction

Phase 1 audits speed tracking, force and energy balance, constraints, time-step sensitivity, and other standard-cycle profiles. Phase 2 exercises forced startup, synchronized recovery, torque reversal, charge rejection, overcurrent and overvoltage. MATLAB and Simulink execute the same discrete drive kernel at a 100 µs controller period. Parity therefore verifies numerical and scheduling consistency.

| Folder | Contents |
| --- | --- |
| [docs](docs/) | Case study, reproduction, validation evidence and third-party notices. |
| [matlab](matlab/) | Vehicle and motor-drive source with a run-folder setup function. |
| [simulink](simulink/) | Three native models and opening instructions. |
| [results](results/) | Comparison tables, named checks and selected time traces. |
| [figures](figures/) | Architecture, MATLAB plots and native model previews. |
| [tests](tests/) | Evidence verification script. |

Run **python tests/verify_evidence.py** with Python 3.8+ to recompute the headline results. The [reproduction guide](docs/Reproduction.md) lists MATLAB commands and data dependencies. The [validation evidence](docs/Validation_Evidence.md) records which checks were run on the staged repository.

## Limitations and future work

The vehicle assumes longitudinal motion and uses simplified battery behavior and a chart-derived motor efficiency map. The motor bench uses a different, constant-parameter PMSM and idealized power electronics. The 250 A phase-current comparator is a simulation fixture assumption. The failed-chopper case demonstrates a latch and controlled isolation. Hardware voltage withstand, thermal limits, switching losses, pack dynamics, contactor interruption and compliance remain unverified.

Next engineering steps include measured motoring and regenerative maps, calibrated protection thresholds, and model-in-the-loop or hardware-in-the-loop tests with a characterized inverter, motor and battery.

## References

- Li et al., GWO-optimized fuzzy regenerative braking. [DOI](https://doi.org/10.3390/wevj17080399)
- Anh, Chen and Liu, fuzzy regenerative braking. [DOI](https://doi.org/10.3390/vehicles6030071)
- Zuo et al., fuzzy regenerative braking with PSO. [DOI](https://doi.org/10.3389/fmech.2025.1697447)
- Kennedy and Eberhart, particle swarm optimization. [DOI](https://doi.org/10.1109/ICNN.1995.488968)
- Mirjalili, Mirjalili and Lewis, grey wolf optimizer. [DOI](https://doi.org/10.1016/j.advengsoft.2013.12.007)
- Jahns and Caliskan, uncontrolled IPM generation following inverter shutdown. [DOI](https://doi.org/10.1109/28.806049)
- U.S. DOE, FY 2017 Electrification Annual Progress Report, §I.6, Tables I.6-1 and I.6-2. [Report](https://www.energy.gov/eere/vehicles/articles/electrification-fy2017-annual-progress-report)
- U.S. EPA, dynamometer drive schedules. [Official traces](https://www.epa.gov/vehicle-and-fuel-emissions-testing/dynamometer-drive-schedules)

See [licensing](LICENSING.md) and [third-party notices](docs/Third_Party_Notices.md).
