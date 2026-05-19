"""
ESP32 Photodiode ADC - Maximum-Efficiency Binary Recorder
Headless console script. Writes raw 12-bit ADC samples to .bin file.
Records cv2.getTickCount() at start for offline clock correlation.
For preview use pc_receiver.py, for analysis use analyze_marks.py.
"""
import sys
import os
import time
import signal
import struct
import argparse
from datetime import datetime

import serial
import serial.tools.list_ports
import cv2

SYNC_DATA = 0xAA
SYNC_MARK = 0xBB
BAUD = 921600

# Write buffer: flush every N samples or T seconds
FLUSH_INTERVAL = 10000  # samples (~1 second at 10kHz)


def list_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No COM ports found.")
        sys.exit(1)
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    return ports


def record(port, outdir):
    os.makedirs(outdir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bin_path = os.path.join(outdir, f"adc_{stamp}.bin")
    meta_path = os.path.join(outdir, f"adc_{stamp}.meta")

    ser = serial.Serial(port, BAUD, timeout=0.1)
    # Flush stale bytes
    ser.reset_input_buffer()

    # Record cv2 tick at start for clock correlation
    cv2_tick_start = cv2.getTickCount()
    cv2_freq = cv2.getTickFrequency()
    t0 = time.perf_counter()

    # Write metadata
    with open(meta_path, "w") as f:
        f.write(f"port={port}\n")
        f.write(f"baud={BAUD}\n")
        f.write(f"sample_rate_hz=10000\n")
        f.write(f"bits=12\n")
        f.write(f"cv2_tick_start={cv2_tick_start}\n")
        f.write(f"cv2_tick_freq={cv2_freq}\n")
        f.write(f"start_time={stamp}\n")
        f.write(f"format=uint16_le\n")

    print(f"Recording to: {bin_path}")
    print(f"Metadata:     {meta_path}")
    print(f"cv2 tick:     {cv2_tick_start} (freq={cv2_freq:.0f})")
    print("Press Ctrl+C to stop.\n")

    running = True

    def on_sigint(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, on_sigint)

    sample_count = 0
    error_count = 0
    mark_count = 0
    buf = bytearray()

    with open(bin_path, "wb") as fout:
        while running:
            # Read available bytes in bulk for efficiency
            waiting = ser.in_waiting
            if waiting < 1:
                raw = ser.read(1)
            else:
                raw = ser.read(min(waiting, 4096))

            if not raw:
                continue

            buf.extend(raw)

            # Parse frames from buffer
            while len(buf) >= 4:
                # Find next sync byte
                if buf[0] == SYNC_DATA:
                    if len(buf) < 4:
                        break
                    hi, lo, chk = buf[1], buf[2], buf[3]
                    if (SYNC_DATA ^ hi ^ lo) == chk:
                        adc = (hi << 4) | (lo >> 4)
                        fout.write(struct.pack("<H", adc))
                        sample_count += 1
                        del buf[:4]
                    else:
                        error_count += 1
                        del buf[:1]
                elif buf[0] == SYNC_MARK:
                    if len(buf) < 5:
                        break
                    # Skip mark frames (will be re-detected offline)
                    mark_count += 1
                    del buf[:5]
                else:
                    # Unknown byte, skip (re-sync)
                    del buf[:1]

                # Periodic flush
                if sample_count % FLUSH_INTERVAL == 0 and sample_count > 0:
                    fout.flush()

            # Status line
            elapsed = time.perf_counter() - t0
            rate = sample_count / elapsed if elapsed > 0 else 0
            sys.stdout.write(
                f"\r  {sample_count:,} samples | {elapsed:.1f}s | "
                f"{rate:.0f} Hz | err={error_count} | marks={mark_count}  "
            )
            sys.stdout.flush()

    # Final stats
    elapsed = time.perf_counter() - t0
    cv2_tick_end = cv2.getTickCount()
    ser.close()

    # Append end info to metadata
    with open(meta_path, "a") as f:
        f.write(f"cv2_tick_end={cv2_tick_end}\n")
        f.write(f"total_samples={sample_count}\n")
        f.write(f"duration_s={elapsed:.3f}\n")
        f.write(f"errors={error_count}\n")
        f.write(f"marks_received={mark_count}\n")

    size_mb = os.path.getsize(bin_path) / (1024 * 1024)
    print(f"\n\nDone. {sample_count:,} samples in {elapsed:.1f}s ({size_mb:.2f} MB)")
    print(f"File: {bin_path}")


def main():
    parser = argparse.ArgumentParser(description="ESP32 ADC binary recorder")
    parser.add_argument("-p", "--port", help="COM port (auto-select if omitted)")
    parser.add_argument("-o", "--outdir", default="recordings",
                        help="Output directory (default: recordings)")
    args = parser.parse_args()

    if args.port:
        port = args.port
    else:
        print("Available ports:")
        ports = list_ports()
        if len(ports) == 1:
            port = ports[0].device
            print(f"\nAuto-selected: {port}")
        else:
            idx = input("\nSelect port number: ").strip()
            port = ports[int(idx)].device

    record(port, args.outdir)


if __name__ == "__main__":
    main()
