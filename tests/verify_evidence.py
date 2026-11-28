"""Verify the headline publication metrics from the archived numerical results."""
import csv
import math
from pathlib import Path
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results'


def rows(path):
    with (RESULTS / path).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def number(row, column):
    return float(row[column])


def between(trace, start, end):
    return [row for row in trace if start <= number(row, 'Time_s') < end]


def mean(trace, field):
    return math.fsum(number(row, field) for row in trace) / len(trace)


def verify():
    vehicles = {row['Strategy']: row for row in rows('UDDS_Strategy_Comparison.csv')}
    assert len(vehicles) == 6 and all(row['Cycle'] == 'UDDS' for row in vehicles.values())
    baseline = vehicles['Mamdani fuzzy baseline']
    pso = vehicles['PSO-optimized fuzzy']
    gwo = vehicles['GWO-optimized fuzzy']
    energy = 'RecoveredEnergy_kWh'
    net = 'NetBatteryEnergy_kWh'
    assert round(100 * (number(pso, energy) / number(baseline, energy) - 1), 2) == 45.44
    assert round(100 * (1 - number(pso, net) / number(baseline, net)), 2) == 7.69
    assert number(pso, energy) == number(gwo, energy)
    assert number(pso, net) == number(gwo, net)
    assert max(vehicles.values(), key=lambda x: number(x, energy))['Strategy'] == 'Conventional regen-first'

    cycles = rows('Standard_Cycle_Comparison.csv')
    assert all(any(name in r['Cycle'] for r in cycles) for name in ['NEDC','WLTC','HWFET','FTP-75'])
    original = rows('Legacy_Bench_Checks.csv')
    assert len(original) == 118 and sum(r['Pass'] == '1' for r in original) == 113
    assert all('FieldWeakening_Cold_Averaged' in r['Check'] for r in original if r['Pass']=='0')
    protection = rows('Protection_Checks.csv')
    assert len(protection) == 126 and all(r['Pass'] == '1' for r in protection)
    parity = rows('Native_Protection_Parity.csv')
    assert len(parity) == 8 and all(int(r['Channels']) == 77 and r['Pass'] == '1' for r in parity)
    assert sum(int(r['Intervals']) for r in parity) == 29950
    assert all(number(r, 'MaxAbsoluteDifference') == 0 for r in parity)
    assert len(rows('Dashboard_Smoke_Test.csv')) == 8
    assert all(r['Pass'] == '1' for r in rows('Dashboard_Smoke_Test.csv'))
    doe = rows('DOE_Measured_Comparison.csv')
    assert len(doe) == 4
    assert round(max(abs(number(r, 'ModelVsMeasuredAC_pct')) for r in doe), 2) == 3.46

    recovery = rows('traces/Recovery_Switching.csv')
    pos = between(recovery, .500, .520)
    neg = between(recovery, .565, .590)
    assert all(number(r, 'ShaftSpeed_rpm') == 9000 for r in pos + neg)
    assert round(mean(pos, 'MeanTorque_Nm'), 2) == 39.97
    assert round(mean(neg, 'MeanTorque_Nm'), 2) == -40.08
    rejected = rows('traces/Cold_Reject_Averaged.csv')
    assert all(number(r, 'CurrentPeakPhase_A') == 0 and number(r, 'MeanTorque_Nm') == 0 for r in rejected)
    before = rows('traces/Original_Cold_Startup.csv')
    assert round(max(number(r, 'ActualPhasePeak_A') for r in before), 2) == 892.94
    cases = {r['Case']: r for r in rows('Protection_Summary.csv')}
    assert round(number(cases['Charge_Rejection_Switching'], 'PeakBus_V'), 2) == 362.83
    assert round(number(cases['Overvoltage_Chopper_Failed'], 'PeakBus_V'), 2) == 419.09
    assert cases['Overvoltage_Chopper_Failed']['FirstFaultCode'] == '2'

    models = sorted((ROOT / 'simulink').rglob('*.slx'))
    assert len(models) == 3
    for model in models:
        with ZipFile(model) as container:
            assert container.testzip() is None
            assert b'Isaac Oguns' in container.read('metadata/coreProperties.xml')
            assert 'simulink/blockdiagram.xml' in container.namelist()
            assert (ROOT / 'figures' / 'simulink-previews' / (model.stem + '.png')).is_file()
    print('PASS: six UDDS strategies, 45.44% gross recovery gain, 7.69% net battery use reduction, regen-first lead')
    print('PASS: original 113/118 record, 126/126 protected checks, eight scenario traces in parity')
    print('PASS: 77 channels, 29,950 control intervals, 9,000 rpm torque reversal and charger rejection')
    print('PASS: four DOE comparison points, eight dashboard smoke rows, three native model archives')


if __name__ == '__main__':
    verify()
