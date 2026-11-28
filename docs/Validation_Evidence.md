# Validation evidence

## Vehicle

The supplied UDDS table comes from the archived six-strategy vehicle run. The underlying vehicle result CSV used to store a local path in its Cycle column. This release replaces it with the label **UDDS** and preserves the reported numerical values. Relative recovery uses gross generated electrical energy before battery loss and auxiliaries. Relative net use uses the modeled net battery energy under the same cycle. The data support **45.44% more gross recovery** and **7.69% less net battery use** versus the baseline fuzzy controller. Conventional regen first remains the highest-recovery strategy on UDDS. The tuned controllers selected the same rule table. The result says nothing about the algorithms agreeing in general.

The standard-cycle comparison includes NEDC, WLTC Class 3b and HWFET as separate evaluation traces. FTP-75 includes a segment from UDDS and is supplementary. Cycle trace labels do not imply a completed regulatory certification procedure.

## Motor and protection

- Four published DOE motoring outputs match the model’s AC inverter output power within 3.46%. The comparison covers those operating points and that measurement boundary.
- The legacy checks retain their five failures at forced 9,000 rpm zero-current startup. The protected fixture separately rejects the condition while leaving modeled phase current at zero.
- The recovery trace is the original switching case with external speed reduction, reset and field-weakening ramp. The reported +39.97 and −40.08 N·m are settled means computed at 9,000 rpm with ±40 N·m demand.
- The 126 named protection checks passed in R2024b. Native parity covered eight fixtures, 77 logged channels, and 29,950 intervals using the same MATLAB step kernel in both execution paths.
- At charge rejection, the healthy chopper case stays below the overvoltage trigger. The intentionally disabled chopper crosses the voltage threshold, latches the fault and isolates after current rundown. The recorded 419.09 V peak is a simulated fault outcome, with no device withstand conclusion.

## Publication checks

The release keeps archived numerical values, strips private paths from the evidence tables, stages MATLAB files and native SLX archives, and includes stored Simulink preview images. The Python evidence audit recomputes the headline statistics and verifies the model package containers. A fresh MATLAB run of this staged copy was blocked by MathWorks licensing error 5202. The provided native model views are stored previews and the demo replays archived traces. No new hardware test or screen recording was made.

The cycle extractor was executed in a scratch folder against the archived official inputs. It reproduced the published UDDS, FTP-75, HWFET, NEDC and WLTC Class 3b CSVs byte for byte. The offline demo advanced through all six chapters and stopped at 75 seconds in an automated playback test. Restart and seek also passed.
