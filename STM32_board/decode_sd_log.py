"""Convert STM32 SD logger .BIN files (LogRecord structs) into CSV."""

import argparse
import csv
import math
import struct
from pathlib import Path

# Matches LogRecord in CustomFC/system/sdLogger.h (packed, little-endian, 52 bytes):
#   uint32_t timestampUs
#   float    accelX, accelY, accelZ
#   float    gyroX, gyroY, gyroZ
#   float    imuTemp
#   uint16_t motorPwm[4]
#   float    roll, pitch, yaw   [rad] (written out in degrees)
RECORD_FORMAT = "<IfffffffHHHHfff"
RECORD_SIZE = struct.calcsize(RECORD_FORMAT)

CSV_HEADERS = [
    "timestamp_us",
    "time_s",
    "accel_x_mps2",
    "accel_y_mps2",
    "accel_z_mps2",
    "gyro_x_rads",
    "gyro_y_rads",
    "gyro_z_rads",
    "imu_temp_c",
    "motor1_us",
    "motor2_us",
    "motor3_us",
    "motor4_us",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
]


def convert_bin_to_csv(bin_path: Path, csv_path: Path) -> None:
    raw = bin_path.read_bytes()
    num_records = len(raw) // RECORD_SIZE
    remainder = len(raw) % RECORD_SIZE

    if num_records == 0:
        raise ValueError(f"{bin_path} contains 0 complete {RECORD_SIZE}-byte records (file size: {len(raw)} bytes).")

    first_ts = None
    last_ts = None

    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADERS)

        for offset in range(0, num_records * RECORD_SIZE, RECORD_SIZE):
            ts_us, ax, ay, az, gx, gy, gz, temp, m1, m2, m3, m4, roll, pitch, yaw = struct.unpack_from(
                RECORD_FORMAT, raw, offset
            )
            if first_ts is None:
                first_ts = ts_us
            last_ts = ts_us
            time_s = (ts_us - first_ts) * 1e-6

            writer.writerow([
                ts_us,
                f"{time_s:.6f}",
                f"{ax:.6f}",
                f"{ay:.6f}",
                f"{az:.6f}",
                f"{gx:.6f}",
                f"{gy:.6f}",
                f"{gz:.6f}",
                f"{temp:.3f}",
                m1,
                m2,
                m3,
                m4,
                f"{math.degrees(roll):.3f}",
                f"{math.degrees(pitch):.3f}",
                f"{math.degrees(yaw):.3f}",
            ])

    duration_s = (last_ts - first_ts) * 1e-6 if first_ts is not None else 0.0
    print(f"Converted {num_records} records ({duration_s:.2f} s) -> {csv_path}")
    if remainder:
        print(f"Note: ignored {remainder} trailing incomplete byte(s).")


def main() -> None:
    parser = argparse.ArgumentParser(description="Decode STM32 flight controller .BIN SD log to .CSV")
    parser.add_argument("input", type=Path, help="Path to input .BIN file (e.g. LOG0001.BIN)")
    parser.add_argument("-o", "--output", type=Path, default=None, help="Output .CSV path (default: same name with .csv)")
    args = parser.parse_args()

    out_path = args.output if args.output is not None else args.input.with_suffix(".csv")
    convert_bin_to_csv(args.input, out_path)


if __name__ == "__main__":
    main()
