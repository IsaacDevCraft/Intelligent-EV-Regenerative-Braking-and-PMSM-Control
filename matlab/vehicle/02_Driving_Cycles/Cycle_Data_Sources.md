# Standard driving-cycle provenance

All cycle CSVs contain 1 Hz target speed data with columns `time_s` and `speed_kmh`. `Extract_Official_Cycles.py` regenerates the files from the source extracts in `02_Driving_Cycles/official_source/`. `Cycle_Statistics.csv` records sample count, timestamp duration, trapezoidal distance and maximum speed calculated from the resulting traces.

## EPA UDDS and FTP-75

Source: US EPA, [Dynamometer Drive Schedules](https://www.epa.gov/vehicle-and-fuel-emissions-testing/dynamometer-drive-schedules), linked one-hertz driver traces [UDDS](https://www.epa.gov/sites/default/files/2015-10/uddscol.txt) and [Federal Test Procedure](https://www.epa.gov/sites/default/files/2015-10/ftpcol.txt). Source speeds are mph and are converted using exactly 1.609344 km/h per mph.

- `UDDS.csv` is the standalone Urban Dynamometer Driving Schedule, retained as the distinguishable first urban portion of the FTP test: 1,370 samples at times 0 through 1,369 s; trapezoidal target distance 11.990 km; maximum target speed 91.25 km/h.
- `FTP75.csv` is the full EPA dynamometer target-speed trace: 1,875 samples at times 0 through 1,874 s; distance 17.769 km; maximum target speed 91.25 km/h. Its velocity trace contains the initial UDDS followed by the hot-start transient. The EPA procedure includes a 600 s hot-start soak between these portions; the soak is a procedural delay at rest and is not included in the moving dynamometer trace or its 1,874 s driving duration.

All 1,370 initial FTP-75 samples at times 0 through 1,369 s match the standalone UDDS file. With the 600 s soak removed, the 505 s hot-start portion has 506 samples from FTP time 1,369 through 1,874 s, including the shared boundary at 1,369 s. The samples equal UDDS times 0 through 505 s. The resulting FTP-75 trace is a supplementary protocol check with direct overlap with UDDS training.

The EPA page identifies UDDS as the 1,372 s transient speed schedule and describes FTP as the UDDS, a 10-minute soak, and a repeat of the first 505 seconds. The supplied one-hertz files have inclusive time stamps 0..1369 and 0..1874, respectively; this project reports elapsed timestamp span separately from sample count.

## EPA HWFET

The independent highway validation uses the US EPA [one-hertz HWFET target-speed file](https://www.epa.gov/sites/default/files/2015-10/hwycol.txt), stored as `02_Driving_Cycles/official_source/epa_hwycol.txt`. Its SHA-256 is `e48e278a40312dfe84d31b5f448b601e7046c72487a6a20d3db1d4f85fb3e10a`. The file supplies 766 samples at seconds 0 through 765. Multiplying each speed by 1.609344 yields a peak of 96.3997056 km/h and an integrated distance of 16.506549664 km (approximately 10.26 mi). The audit compares every converted sample with the EPA source. The file represents one driving schedule.

## NEDC

The authoritative cycle definition is UN/ECE Regulation No. 83, Annex 4a, which defines the urban and extra-urban portions; the UNECE-hosted [Regulation 83 revision 4](https://unece.org/fileadmin/DAM/trans/main/wp29/wp29regs/r083r4e.pdf) provides the cycle description and speed-time diagrams. The 1 Hz samples used here are from the EPA-published [ECE](https://www.epa.gov/sites/default/files/2015-10/ececol.txt) and [EUDC](https://www.epa.gov/sites/default/files/2015-10/eudccol.txt) source traces. Four urban profiles are stitched at 195 s intervals, omitting each repeated zero-time row; the 400 s extra-urban profile is then appended with the boundary zero-time row omitted. The published source speeds are km/h. The resulting trace has 1,181 samples at 0..1,180 s, 10.931 km trapezoidal target distance and 120 km/h maximum.

## WLTC Class 3b

Source data: the official Australian legislation publication of the UN WLTP schedule, [Vehicle Standard (Australian Design Rule 79/05 - Emission Control for Light Vehicles) 2024, Schedule 4, Annex 1](https://www.legislation.gov.au/F2024L00446/asmade/2024-04-15/text/original/epub/OEBPS/document_1/document_1.html). The Class 3b 1 Hz trace is assembled from Tables A1/7 (Low3), A1/9 (Medium3b), A1/11 (High3b), and A1/12 (Extra High3). Phase tables have contiguous time ranges 0..589, 590..1022, 1023..1477, and 1478..1800 s. Extracted speed sums match the published Class 3b phase checksums in Table A1/13 to 0.1 km/h. `WLTC_Phase_Checksums.csv` stores those check results. The output has 1,801 samples, duration 1,800 s, 23.266 km trapezoidal distance and maximum speed 131.3 km/h.

The WLTC class depends on rated power-to-mass and maximum speed. The project selects Class 3b for broad-vehicle portfolio coverage; its modeled theoretical speed from the assumed 12,000 rpm limit, 0.32 m tire radius and 8:1 final drive is about 181 km/h. The supplied lead paper does not identify motor rated versus peak power or give an independently validated vehicle maximum speed, so the subclass selection remains conditional on these model assumptions and is not a type-approval classification.

## Use and time-step handling

Standardized cycle traces are never rescaled to the vehicle's achieved speed. `EV_Simulate` linearly interpolates the 1 Hz target trace to the chosen simulation step. UDDS is the optimization cycle. NEDC, WLTC Class 3b (the driving cycle within WLTP) and HWFET are independent validation profiles. The full FTP-75 trace is supplementary because its first portion repeats the UDDS training trace.
