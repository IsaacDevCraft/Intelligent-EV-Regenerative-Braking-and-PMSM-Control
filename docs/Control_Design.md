# Control design

## Phase 1 · Vehicle brake blending

~~~mermaid
flowchart LR
    U[Reference speed] --> D[Driver and braking demand]
    Y[Vehicle speed] --> D
    D --> A[Front and rear force allocation]
    A --> M[Motor torque request]
    S[Braking intensity and SOC] --> F[Mamdani allocator]
    T[PSO and GWO offline rule search] -. selected rules .-> F
    F --> M
    B[Charge acceptance, motor limit and axle adhesion] --> M
    A --> H[Friction remainder]
    M --> H
    M --> V[Longitudinal plant]
    H --> V
    V --> Y
    M --> K[Map efficiency and battery energy ledger]
    K --> S
~~~

The longitudinal plant relates net wheel demand and road load to acceleration. The controller apportions braking between axles and clips the regenerative request to the modeled available front-axle motor force, adhesion and charge acceptance. Friction braking supplies the remaining feasible demand. Gross regenerative energy is the time integral of generated electrical power. The net battery energy separately includes battery losses and auxiliary consumption in the vehicle model.

For the UDDS comparison, ratios use unrounded archived values.

~~~
Recovery gain = 100 × (E_regen,tuned / E_regen,baseline − 1)
Net use reduction = 100 × (1 − E_batt,tuned / E_batt,baseline)
~~~

The 20-seed searches used the same objective and constraints. PSO and GWO selected the same optimized rules in this experiment. Conventional regen first remains a stronger comparator on gross energy under the modeled conditions.

## Phase 2 · PMSM current control, DC link and protection

~~~mermaid
flowchart LR
    R[Bench torque and externally imposed speed] --> G[Synchronization and torque gate]
    B[Charger acceptance and DC voltage] --> G
    G --> L[MTPA and voltage-constrained field weakening]
    L --> PI[d–q PI and decoupling]
    PI --> PWM[Voltage limiting and SVPWM]
    PWM --> INV[Averaged or ideal switching inverter]
    INV <--> P[Separate DOE PMSM plant]
    P --> FB[Phase currents and rotor angle]
    FB --> PI
    INV <--> DC[DC-link capacitor]
    DC --> CS[Capped charger sink]
    DC --> CH[Hysteretic chopper and resistor]
    DC --> PRT[DC voltage and phase-peak protection]
    FB --> PRT
    PRT --> G
    PRT --> ISO[Controlled rundown and isolation]
    ISO --> G
~~~

For constant inductances, with electrical speed ωₑ, the stator equations used for the motor are:

~~~
v_d = R_s i_d + L_d di_d/dt − ω_e L_q i_q
v_q = R_s i_q + L_q di_q/dt + ω_e (L_d i_d + λ_PM)
T_e = (3/2) p [λ_PM i_q + (L_d − L_q) i_d i_q]
E_DC = (1/2) C V_DC²
~~~

At zero current and 9,000 rpm, the calculated phase-peak back EMF is 212.28 V. A 350 V DC bus gives a linear phase-peak SVPWM ceiling of 350/√3 = 202.07 V. The protected bench leaves the motor isolated at that initial condition. Its recovery sequence relies on imposed speed reduction and known rotor position. The field-weakening ramp comes from simulated winding dynamics after reconnection.

The 216.57 A d–q reference norm constrains the command. A separate 250 A measured-phase comparator tests actuation on a sampled phase peak. Chopper dissipation and accepted charger power are tracked separately in the energy balance. The fault tests establish simulated detection, inhibit and rundown behavior under the fixture assumptions. [DOE motor-emulator reference](https://www.energy.gov/eere/vehicles/articles/electrification-fy2017-annual-progress-report)
