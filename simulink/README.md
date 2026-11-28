# Native Simulink models

| Model | Simulation environment |
| --- | --- |
| [EV_Regenerative_Braking.slx](vehicle/EV_Regenerative_Braking.slx) | Front-wheel-drive longitudinal vehicle and brake blending. |
| [PMSM_FOC_Bench.slx](motor_drive/PMSM_FOC_Bench.slx) | Prescribed-speed motor dynamometer with averaged or switching inverter. |
| [PMSM_FOC_Protection_Bench.slx](motor_drive/PMSM_FOC_Protection_Bench.slx) | Motor dynamometer plus synchronization, charger, DC link and fault logic. |

Prepare a run folder before opening a model so its native callbacks resolve the local MATLAB functions. Follow the [reproduction commands](../docs/Reproduction.md).

The protected model defaults to the switching recovery fixture. After running it, open the requested and delivered torque scope to see inhibit, restart and torque reversal. Other scopes show phase peak, d–q current, DC-link behavior, speed, protection state and the synchronization voltage test.
