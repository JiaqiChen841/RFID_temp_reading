from pathlib import Path
from typing import Optional

import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


# Folder where your C program writes CSVs
WATCH_DIR = Path(r"c:\RFID\RFID_temp_reading-main\RFID_temp_reading\code_output\Test")

# CSV filename pattern produced by your program
PATTERN = "tag_readings_*.csv"

# Your current CSV rows have 5 fields even though the header shows 4:
# EPC, (blank), Timestamp, Data, DataType
COLUMNS = ["EPC", "Blank", "Timestamp", "Data", "DataType"]

# Optional: filter unrealistic temperatures (edit or set to None)
TEMP_MIN_C = -50.0
TEMP_MAX_C = 150.0


def newest_csv(watch_dir: Path, pattern: str) -> Optional[Path]:
    files = sorted(watch_dir.glob(pattern), key=lambda p: p.stat().st_mtime, reverse=True)
    return files[0] if files else None


def read_temp_rows(csv_path: Path) -> pd.DataFrame:
    df = pd.read_csv(csv_path, header=0, names=COLUMNS)

    df["DataType"] = df["DataType"].astype(str).str.strip()
    df = df[df["DataType"] == "temp"].copy()

    df["Timestamp"] = pd.to_datetime(df["Timestamp"], errors="coerce")
    df["Data"] = pd.to_numeric(df["Data"], errors="coerce")
    df = df.dropna(subset=["Timestamp", "Data"])

    if TEMP_MIN_C is not None:
        df = df[df["Data"] >= TEMP_MIN_C]
    if TEMP_MAX_C is not None:
        df = df[df["Data"] <= TEMP_MAX_C]

    return df


fig, ax = plt.subplots()
current_file: Optional[Path] = None
last_seen_mtime: Optional[float] = None


def update(_frame: int) -> None:
    global current_file, last_seen_mtime

    csv_path = newest_csv(WATCH_DIR, PATTERN)
    if csv_path is None:
        ax.clear()
        ax.set_title(f"No CSV files matching {PATTERN} in {WATCH_DIR}")
        return

    try:
        mtime = csv_path.stat().st_mtime
    except OSError:
        return

    # Switch automatically if a newer CSV appears
    if current_file != csv_path:
        current_file = csv_path
        last_seen_mtime = None

    # Skip redraw if file hasn't changed
    if last_seen_mtime is not None and mtime == last_seen_mtime:
        return
    last_seen_mtime = mtime

    ax.clear()
    try:
        df = read_temp_rows(csv_path)
        if df.empty:
            ax.set_title(f"{csv_path.name} (no temp rows yet)")
            return

        for epc, group in df.groupby("EPC"):
            ax.plot(group["Timestamp"], group["Data"], marker="o", label=epc)

        ax.set_title(f"Real-time Temperature ({csv_path.name})")
        ax.set_xlabel("Time")
        ax.set_ylabel("Temperature (°C)")
        ax.grid(True)
        ax.legend(loc="best")
        fig.autofmt_xdate()
    except Exception as e:
        ax.set_title(f"Read error on {csv_path.name}: {e}")


# Keep a reference to the animation object, otherwise updates may never run.
ani = FuncAnimation(fig, update, interval=1000, cache_frame_data=False)
update(0)
plt.tight_layout()
plt.show()

