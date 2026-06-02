# plot_imped_1859_1857_1861.py
import re
from typing import Optional

import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path


def sensor_from_filename(csv_path: Path) -> Optional[str]:
    """Parse chip id from filenames like '1862 tag_readings_20260530_154244.csv'."""
    match = re.match(r"^(\d{4})\b", csv_path.stem)
    return match.group(1) if match else None


def epc_matches_sensor(epc: str, sensor: str) -> bool:
    sensor = str(sensor).strip()
    epc = str(epc).strip()
    if epc.endswith(sensor):
        return True
    if epc.endswith(sensor.zfill(4)):
        return True
    return epc.endswith(f"0000{sensor.zfill(4)}")


def resolve_file_entry(entry, default_sensor: Optional[str] = None):
    if isinstance(entry, dict):
        path = Path(entry["path"])
        sensor = entry.get("sensor", default_sensor)
    else:
        path = Path(entry)
        sensor = default_sensor

    if sensor is None:
        sensor = sensor_from_filename(path)
    return path, sensor


def parse_elapsed_seconds(timestamps: pd.Series) -> pd.Series:
    """Support full datetimes and MM:SS.f elapsed timestamps from older CSVs."""
    ts = timestamps.astype(str).str.strip()

    if ts.str.match(r"^\d{4}-\d{2}-\d{2}").any():
        dt = pd.to_datetime(ts, errors="coerce")
        return (dt - dt.iloc[0]).dt.total_seconds()

    def mmss_to_seconds(value: str) -> float:
        match = re.match(r"^(\d+):(\d+(?:\.\d+)?)$", value)
        if not match:
            return float("nan")
        minutes = int(match.group(1))
        seconds = float(match.group(2))
        return minutes * 60.0 + seconds

    elapsed = ts.apply(mmss_to_seconds)
    return elapsed - elapsed.iloc[0]


def load_series(csv_path: Path, data_type: str, sensor: Optional[str] = None):
    df = pd.read_csv(csv_path)
    if sensor is not None:
        mask = df["EPC"].astype(str).apply(lambda epc: epc_matches_sensor(epc, sensor))
        df = df[mask]
        if df.empty:
            print(f"[warn] {csv_path.name}: no rows for sensor {sensor}")
            return None, None

    d = df[df["DataType"] == data_type].copy()
    d["Data"] = pd.to_numeric(d["Data"], errors="coerce")
    d = d.dropna(subset=["Data"])

    if d.empty:
        return None, None

    t = parse_elapsed_seconds(d["Timestamp"])
    d = d.assign(_t=t).dropna(subset=["_t"]).sort_values("_t")
    if d.empty:
        return None, None

    y = d["Data"].to_numpy()
    return d["_t"], y


def imped_to_imag_positive(imped_values):
    # Step 1: c = 2.1 + imped / 511
    c = 2.1 + imped_values / 511.0
    # Step 2: z = COMPLEX(0, -1 / (2*3.14*915000000*c*1e-12))
    imag = -1.0 / (2 * 3.14 * 915000000 * c * 1e-12)
    # 结果理论上为负，按你的需求画成正值
    return -imag


def main():
    base = Path(r"c:\RFID\RFID_temp_reading-main\RFID_temp_reading\code_output\Test")
    sample_step = 15  # 每隔 sample_step 个点取 1 个
    # path only: sensor auto-parsed from filename prefix (e.g. "1862 tag_...").
    # use {"path": ..., "sensor": "1864"} when filename has no chip id.
    files = {
        "commercial": {
            "path": base / "tag_readings_20260529_121530.csv",
            "sensor": "1864",
        },
        "1862 with epoxy": base / "1862 tag_readings_20260530_154244.csv",
        "1862 without epoxy": base / "1862 with hydrogel tag_readings_20260429_165224.csv",
        "1857 with hydrogel": base / "1857 without hydrogel tag_readings_20260530_155415.csv",
        "1857 without hydrogel": base / "1857 tag_readings_20260506_162013.csv",
    }

    fig, ax_left = plt.subplots(figsize=(10, 5))
    ax_right = ax_left.twinx()
    colors = {
        "commercial": "gold",
        "1862 with epoxy": "tab:orange",
        "1862 without epoxy": "tab:red",
        "1857 with hydrogel": "tab:blue",
        "1857 without hydrogel": "tab:green",
    }

    for label, entry in files.items():
        path, sensor = resolve_file_entry(entry)
        color = colors.get(label, None)

        t_imped, y_imped = load_series(path, "imped", sensor=sensor)
        if t_imped is not None:
            t_imped = t_imped.to_numpy()[::sample_step]
            y_imped = y_imped[::sample_step]
            y_imag_pos = imped_to_imag_positive(y_imped)
            ax_left.plot(
                t_imped,
                y_imag_pos,
                marker="o",
                linewidth=1.6,
                color=color,
                label=f"{label} imag",
            )

        t_rssi, y_rssi = load_series(path, "rssi", sensor=sensor)
        if t_rssi is not None:
            t_rssi = t_rssi.to_numpy()[::sample_step]
            y_rssi = y_rssi[::sample_step]
            ax_right.plot(
                t_rssi,
                y_rssi,
                linestyle="--",
                marker="x",
                linewidth=1.4,
                color=color,
                label=f"{label} rssi",
            )

    # 你说“按照0-30画”，这里默认理解为横轴 0~30 秒
    #ax_left.set_xlim(6, 1800)

    ax_left.set_xlabel("Time(s)")
    ax_left.set_ylabel("Imaginary part of Ztotal/Ohm")
    ax_right.set_ylabel("rssi (Data)")
    #ax_left.set_title("Imaginary part of Ztotal-t")
    ax_left.grid(True, alpha=0.3)

    lines_left, labels_left = ax_left.get_legend_handles_labels()
    lines_right, labels_right = ax_right.get_legend_handles_labels()
    ax_left.legend(lines_left + lines_right, labels_left + labels_right, loc="best")

    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()