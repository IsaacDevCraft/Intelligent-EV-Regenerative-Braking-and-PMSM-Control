# Third-party material

| Material | Source and treatment |
| --- | --- |
| UDDS, HWFET and FTP-75 numerical inputs | EPA chassis dynamometer schedules formatted as speed-time CSV. The FTP input is a dynamometer speed trace. The project adds no EPA branding. [EPA](https://www.epa.gov/vehicle-and-fuel-emissions-testing/dynamometer-drive-schedules) |
| NEDC and WLTC Class 3b | The repo includes the resulting simulation metrics. For a complete rerun, supply speed-time CSVs named NEDC.csv and WLTC_Class3b.csv with columns time_s and speed_kmh. [Cycle sources, phase tables and conversion details](Cycle_Data_Sources.md) |
| Vehicle data and motor efficiency map | The CSV adapts approximate chart-derived values from Shihao Li, Kuiyang Wang, Yuqian Zhang and Jianan Zhang, §2.1.2, Fig. 2. It contains reconstructed points and project interpolation. The cited paper is available under CC BY 4.0. [Article and license](https://doi.org/10.3390/wevj17080399) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| DOE motor emulator | Parameter values and four reported motoring points are attributed. The full DOE report is linked. [DOE report](https://www.energy.gov/eere/vehicles/articles/electrification-fy2017-annual-progress-report) |
| MATLAB and Simulink | Separate MathWorks software licenses are required. The project distributes its simulation source and model files. MATLAB installers, third-party reference PDFs, downloaded regulatory web pages and MathWorks libraries are excluded. |

Academic articles are linked by DOI. All third-party terms remain with their respective content.
