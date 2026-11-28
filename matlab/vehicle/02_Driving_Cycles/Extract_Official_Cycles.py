"""Extract official 1 Hz drive-cycle tables into project CSV files.

Inputs are the EPA tab-delimited schedules and an official regulatory HTML
publication of the WLTC tables. This script does not synthesize cycle points.
"""
from __future__ import annotations

import csv
import math
import re
from html.parser import HTMLParser
from pathlib import Path


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "official_source"


class Tables(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.tables: list[tuple[str, list[list[str]]]] = []
        self.in_table = False
        self.paragraph: list[str] | None = None
        self.last_paragraph = ""
        self.table_rows: list[list[str]] = []
        self.row: list[str] | None = None
        self.cell: list[str] | None = None

    def handle_starttag(self, tag: str, attrs) -> None:
        if tag == "p" and not self.in_table:
            self.paragraph = []
        if tag == "table":
            self.in_table = True
            self.table_rows = []
            self.tables.append((self.last_paragraph, self.table_rows))
        elif self.in_table and tag == "tr":
            self.row = []
        elif self.in_table and tag in ("td", "th"):
            self.cell = []

    def handle_endtag(self, tag: str) -> None:
        if self.in_table and tag in ("td", "th") and self.cell is not None:
            self.row.append(" ".join("".join(self.cell).split()))
            self.cell = None
        elif self.in_table and tag == "tr" and self.row is not None:
            self.table_rows.append(self.row)
            self.row = None
        elif tag == "table" and self.in_table:
            self.in_table = False
        if tag == "p" and self.paragraph is not None:
            self.last_paragraph = " ".join("".join(self.paragraph).split())
            self.paragraph = None

    def handle_data(self, data: str) -> None:
        if self.in_table and self.cell is not None:
            self.cell.append(data)
        elif self.paragraph is not None:
            self.paragraph.append(data)


def read_epa(path: Path) -> list[tuple[float, float]]:
    rows: list[tuple[float, float]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        cells = re.split(r"[\t, ]+", line.strip())
        if len(cells) < 2:
            continue
        try:
            rows.append((float(cells[0]), float(cells[1])))
        except ValueError:
            continue
    if not rows:
        raise ValueError(f"No numeric time/speed rows found in {path}")
    return rows


def write_cycle(path: Path, rows: list[tuple[float, float]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "speed_kmh"])
        writer.writerows((f"{t:.0f}", f"{v:.6f}") for t, v in rows)


def parse_wltc(html_path: Path) -> tuple[list[tuple[float, float]], dict[str, float]]:
    parser = Tables()
    parser.feed(html_path.read_text(encoding="utf-8"))
    wanted = {
        "low": "WLTC, Class 3 cycle, phase Low3",
        "medium": "WLTC, Class 3b cycle, phase Medium3b",
        "high": "WLTC, Class 3b cycle, phase High3b",
        "extra_high": "WLTC, Class 3 cycle, phase Extra High3",
    }
    found: dict[str, list[tuple[float, float]]] = {}
    for name, needle in wanted.items():
        candidates = [(caption, rows) for caption, rows in parser.tables if needle in caption]
        if len(candidates) != 1:
            raise ValueError(f"Expected one WLTC {name} table; found {len(candidates)}")
        points: list[tuple[float, float]] = []
        for row in candidates[0][1][1:]:
            for i in range(0, len(row) - 1, 2):
                if not row[i].strip() or not row[i + 1].strip():
                    continue
                try:
                    points.append((float(row[i]), float(row[i + 1])))
                except ValueError:
                    continue
        found[name] = points

    combined: dict[int, float] = {}
    phase_sums: dict[str, float] = {}
    for phase, points in found.items():
        if not points:
            raise ValueError(f"No data parsed for WLTC {phase}")
        phase_sums[phase] = sum(v for _, v in points)
        for t, v in points:
            ti = int(t)
            if ti in combined:
                raise ValueError(f"Duplicate WLTC time {ti} s")
            combined[ti] = v
    times = sorted(combined)
    if times != list(range(1801)):
        raise ValueError(f"WLTC time axis is not complete 0..1800 s: {times[0]}..{times[-1]}, {len(times)} points")
    expected = {"low": 11140.3, "medium": 17121.2, "high": 25782.2, "extra_high": 29714.9}
    for phase, expected_sum in expected.items():
        if not math.isclose(phase_sums[phase], expected_sum, abs_tol=0.051):
            raise ValueError(f"WLTC {phase} checksum mismatch: {phase_sums[phase]:.1f} != {expected_sum:.1f}")
    return [(float(t), combined[t]) for t in times], phase_sums


def stats(name: str, rows: list[tuple[float, float]], source: str) -> dict[str, str | float | int]:
    dist_m = sum((rows[i][1] + rows[i + 1][1]) / 7.2 * (rows[i + 1][0] - rows[i][0]) for i in range(len(rows) - 1))
    return {
        "cycle": name,
        "source": source,
        "samples": len(rows),
        "start_time_s": rows[0][0],
        "end_time_s": rows[-1][0],
        "duration_s": rows[-1][0] - rows[0][0],
        "distance_km_trapezoidal": dist_m / 1000.0,
        "max_speed_kmh": max(v for _, v in rows),
    }


def main() -> None:
    for required in ("uddscol.txt", "ftpcol.txt", "ececol.txt", "eudccol.txt", "aus_wltp.html", "epa_hwycol.txt"):
        if not (SOURCE / required).is_file():
            raise FileNotFoundError(f"Required official source missing: {SOURCE / required}")

    # EPA publishes both target-speed traces in mph. Keep the full FTP trace
    # and the standalone UDDS as separate named files.
    udds_raw = read_epa(SOURCE / "uddscol.txt")
    ftp_raw = read_epa(SOURCE / "ftpcol.txt")
    udds = [(t, mph * 1.609344) for t, mph in udds_raw]
    ftp = [(t, mph * 1.609344) for t, mph in ftp_raw]
    hwfet_raw = read_epa(SOURCE / "epa_hwycol.txt")
    if [t for t, _ in hwfet_raw] != list(range(766)):
        raise ValueError("EPA HWFET must contain seconds 0 through 765")
    hwfet = [(t, mph * 1.609344) for t, mph in hwfet_raw]
    if udds[0][0] != 0 or udds[-1][0] != 1369 or len(udds) != 1370:
        raise ValueError("EPA UDDS duration/sample count differs from expected source trace")
    if ftp[0][0] != 0 or ftp[-1][0] != 1874 or len(ftp) != 1875:
        raise ValueError("EPA FTP75 duration/sample count differs from expected source trace")
    if any(abs(udds[i][1] - ftp[i][1]) > 1e-8 for i in range(len(udds))):
        raise ValueError("FTP trace does not begin with the standalone EPA UDDS trace")

    ece = read_epa(SOURCE / "ececol.txt")
    eudc = read_epa(SOURCE / "eudccol.txt")
    nedc: list[tuple[float, float]] = []
    for repetition in range(4):
        nedc.extend((t + 195 * repetition, v) for t, v in (ece if repetition == 0 else ece[1:]))
    nedc.extend((t + 780, v) for t, v in eudc[1:])
    if len(nedc) != 1181 or nedc[-1][0] != 1180:
        raise ValueError("EPA ECE/EUDC concatenation does not yield the 1180 s NEDC")

    wltc, checksums = parse_wltc(SOURCE / "aus_wltp.html")
    write_cycle(ROOT / "UDDS.csv", udds)
    write_cycle(ROOT / "FTP75.csv", ftp)
    write_cycle(ROOT / "NEDC.csv", nedc)
    write_cycle(ROOT / "WLTC_Class3b.csv", wltc)
    write_cycle(ROOT / "HWFET.csv", hwfet)

    cycle_stats = [
        stats("UDDS (standalone urban schedule)", udds, "US EPA uddscol.txt; mph converted to km/h"),
        stats("FTP-75 dynamometer trace", ftp, "US EPA ftpcol.txt; mph converted to km/h; excludes 600 s procedural soak"),
        stats("NEDC", nedc, "US EPA ececol.txt repeated 4x + eudccol.txt; source km/h"),
        stats("WLTC Class 3b", wltc, "ADR 79/05 2024 consolidated text, Annex 1 Tables A1/7, A1/9, A1/11, A1/12"),
        stats("HWFET", hwfet, "US EPA hwycol.txt; mph converted to km/h"),
    ]
    with (ROOT / "Cycle_Statistics.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(cycle_stats[0]))
        writer.writeheader()
        writer.writerows(cycle_stats)
    with (ROOT / "WLTC_Phase_Checksums.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["phase", "extracted_sum_kmh", "published_checksum_kmh"])
        for phase, expected in (("low",11140.3),("medium",17121.2),("high",25782.2),("extra_high",29714.9)):
            writer.writerow([phase, f"{checksums[phase]:.1f}", f"{expected:.1f}"])
    print("Extracted 1 Hz cycles and verified WLTC phase checksums.")
    for row in cycle_stats:
        print(row)


if __name__ == "__main__":
    main()
